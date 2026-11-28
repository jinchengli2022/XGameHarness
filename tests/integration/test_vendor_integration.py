"""Execute selected real vendor functions with mocked I/O, never import ROS.

Set BRIGHT2_VENDOR_ROOT to a read-only source snapshot. AST extraction excludes
module imports/initializers, including x2robot_client's file logging side effects.
"""
import ast
from copy import deepcopy
import hashlib
import json
import logging
import os
from pathlib import Path
import sys
import tempfile
import threading
from types import ModuleType
from types import SimpleNamespace
from typing import Any
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial import transform

from bright2.adapters.wallx.trajectory import execution_prefix
from bright2.adapters.wallx.offline import OfflineClient
from tools.dev.prepare_overlay import patched_state_machine
from tools.dev.prepare_overlay import prepare
from tools.dev.prepare_overlay import STATE_MACHINE

ROOT = Path(__file__).resolve().parents[2]
VENDOR = os.environ.get("BRIGHT2_VENDOR_ROOT")


def extract(path, names, namespace, class_name=None):
    tree = ast.parse(path.read_text())
    body = tree.body
    if class_name:
        body = next(n for n in body if isinstance(n, ast.ClassDef) and n.name == class_name).body
    nodes = [n for n in body if isinstance(n, ast.FunctionDef) and n.name in names]
    if {n.name for n in nodes} != set(names):
        raise AssertionError("vendor function missing")
    for node in nodes:
        node.decorator_list = []
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), namespace)


@unittest.skipUnless(VENDOR, "set BRIGHT2_VENDOR_ROOT for real vendor-function checks")
class VendorIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vendor = Path(VENDOR)
        manifest = json.loads((ROOT / "bright2/adapters/wallx/config/vendor-source-sha256.json").read_text())
        for relative, expected in manifest["files"].items():
            if hashlib.sha256((cls.vendor / relative).read_bytes()).hexdigest() != expected:
                raise AssertionError(f"unreviewed vendor source: {relative}")

    def test_real_decoder_prefix_and_executor_interpolation(self):
        namespace = {"np": np, "Any": Any, "transform": transform,
                     "R": transform.Rotation, "Slerp": transform.Slerp,
                     "logger": logging.getLogger("vendor-offline"),
                     "InvalidModelActionError": ValueError,
                     "__package__": "x2robot_client",
                     "RESPONSE_CONSUMED_KEYS": {"actions", "embodiment", "normalization"},
                     "apply_execute_body_gate": lambda outputs, cfg: None,
                     "get_task_execute_body_config": lambda: None}
        # Pure utility module has only standard-library imports, no I/O.
        exec(compile((self.vendor / "x2robot_client/interp_multiplier.py").read_text(),
                     "interp_multiplier.py", "exec"), namespace)
        extract(self.vendor / "x2robot_client/utils.py",
                ["quat_series_slerp", "interpolate_end_pose_to_quat_trajectory"], namespace)
        extract(self.vendor / "x2robot_client/public_api_codec.py", ["decode_form2"], namespace)
        names = ["_execute_actions", "_select_action_outputs", "_validate_arm_action_pair",
                 "_decode_arm_actions", "_decode_split_end_pose_actions", "_decode_auxiliary_actions",
                 "_interpolate_arm_actions"]
        extract(self.vendor / "x2robot_client/ex001_client.py", names, namespace, "EX001Client")
        inference_module = ModuleType("x2robot_client.inference_client")
        inference_module.ModelServerResponseError = ValueError
        codec_module = ModuleType("x2robot_client.public_api_codec")
        codec_module.get_task_public_api_config = lambda: {"api_schema": "public_v2"}
        mock_modules = {"x2robot_client": ModuleType("x2robot_client"),
                        "x2robot_client.inference_client": inference_module,
                        "x2robot_client.public_api_codec": codec_module}
        left = np.zeros((32, 7))
        left[:, 0] = np.arange(1, 33) * .001
        left[:, 5] = np.arange(1, 33) * .01
        left[:, 6] = np.arange(1, 33) * .02
        right = left.copy()
        right[:, 1] = .1
        def public(arm):
            return {"position": arm[:, :3], "rotation_rpy": arm[:, 3:6], "gripper": arm[:, 6]}
        response = {"embodiment": "quanta_x1_pro/gripper-g",
                    "actions": {"left_ee": public(left), "right_ee": public(right)}}
        observation = {"state": {"follow1_pos": np.zeros(7), "follow2_pos": np.zeros(7)}}
        with patch.dict(sys.modules, mock_modules):
            decoded = namespace["decode_form2"](response, observation, {})
            self.assertEqual(decoded["action_pred"].shape, (33, 14))
            methods = {name: namespace[name] for name in names}
            methods["_select_action_outputs"] = staticmethod(namespace["_select_action_outputs"])
            harness_type = type("OfflineVendorExecutor", (), methods)
            executor = harness_type()
            executor.control_mode = "end_pose"
            executor.interpolate_multiplier = 7
            executor.camera_capture_hz = 30
            executor.save_debug_plot = False
            executor._decode_ndarray = lambda a: a
            executor._log_sync_action_summary = lambda *a: None
            executor._chassis_velocity_path = lambda a: False
            executor._prepare_chassis_trajectory = lambda *a, **k: None
            executor._send_chassis_trajectory = lambda a: None
            executor._latency_mark_prepare_done = lambda: None
            dispatched = []
            executor._execute_control_loop = lambda steps, a, b, *other, **kw: dispatched.append((steps, a, b))
            executor._execute_actions(execution_prefix(decoded))
            count, actual_left, actual_right = dispatched[-1]
            self.assertEqual(count, 57)  # 8 intervals * 7 interpolation ticks + anchor
            self.assertAlmostEqual(actual_left[-1, 0], left[7, 0])
            self.assertAlmostEqual(actual_right[-1, 1], right[7, 1])
            self.assertAlmostEqual(actual_left[-1, 7], left[7, 6])
            np.testing.assert_allclose(actual_left[-1, 3:7],
                                       transform.Rotation.from_euler("xyz", left[7, 3:6]).as_quat())
            self.assertLess(actual_left[:, 0].max(), left[8, 0])
            for execute_steps in (1, 6, 32):
                executor._execute_actions(execution_prefix(decoded, execute_steps=execute_steps))
                self.assertEqual(dispatched[-1][0], execute_steps * 7 + 1)
                self.assertAlmostEqual(dispatched[-1][1][-1, 0], left[execute_steps - 1, 0])
            executor._execute_actions(decoded)
            self.assertEqual(dispatched[-1][0], 225)  # Ordinary sync still consumes all 32.
            self.assertAlmostEqual(dispatched[-1][1][-1, 0], left[-1, 0])

    def test_overlay_is_inert_and_does_not_modify_underlay(self):
        source = (self.vendor / STATE_MACHINE).read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            output = prepare(self.vendor, Path(folder) / "overlay")
            modified = (output / STATE_MACHINE).read_text()
            self.assertIn("bright2_options = validate_manual_profile(eff_model_info)", modified)
            self.assertIn("RobotClient = adapt_sync_client(RobotClient, bright2_options)", modified)
            self.assertTrue((output / "bright2/adapters/wallx/runtime.py").exists())
            self.assertFalse((output / "x2robot_client").exists())
            with self.assertRaises(ValueError):
                prepare(self.vendor, output)
        self.assertEqual((self.vendor / STATE_MACHINE).read_bytes(), source)

    def test_normal_and_manual_loop_exit_lifecycle(self):
        patched = patched_state_machine((self.vendor / STATE_MACHINE).read_text())
        tree = ast.parse(patched)
        state_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "InferStateMachine")
        method = next(n for n in state_class.body if isinstance(n, ast.FunctionDef) and n.name == "_infer_once")
        namespace = {"logger": logging.getLogger("vendor-offline")}
        exec(compile(ast.Module(body=[method], type_ignores=[]), "patched-state-machine", "exec"), namespace)
        events = []
        client = SimpleNamespace(execute_model=lambda: events.append("execute"))
        machine = SimpleNamespace(client=client,
                                  _client_lock=threading.RLock(),
                                  stop_infer=lambda: events.append("stop") or True,
                                  close_infer=lambda: events.append("close") or True)
        namespace["_infer_once"](machine)
        self.assertEqual(events, ["execute"])
        events.clear()
        client._bright2_operator_closed = True
        namespace["_infer_once"](machine)
        self.assertEqual(events, ["execute", "stop", "close"])
        # Failure must still close; a failed STOP must not short-circuit CLOSE.
        for stop_failure in (False, True):
            events.clear()
            def failed_execute():
                events.append("execute")
                raise ValueError("invalid trajectory")
            def stop():
                events.append("stop")
                return not stop_failure
            client.execute_model = failed_execute
            machine.stop_infer = stop
            with self.assertRaises(RuntimeError if stop_failure else ValueError):
                namespace["_infer_once"](machine)
            self.assertEqual(events, ["execute", "stop", "close"])
        events.clear()
        def failed_stop():
            events.append("stop")
            raise RuntimeError("stop failed")
        machine.stop_infer = failed_stop
        with self.assertRaisesRegex(RuntimeError, "stop failed"):
            namespace["_infer_once"](machine)
        self.assertEqual(events, ["execute", "stop", "close"])
        # An INIT that replaces the client must never be closed by an old gate.
        events.clear()
        client.execute_model = lambda: setattr(machine, "client", object())
        namespace["_infer_once"](machine)
        self.assertEqual(events, [])

    def test_real_pause_and_shutdown_keep_dispatcher_alive_until_close(self):
        # Execute the reviewed lifecycle functions; only hardware/worker I/O
        # is replaced. A publisher rejects any reset after destruction.
        ns = {"logger": logging.getLogger("vendor-offline"), "Any": Any}
        methods = ["pause_for_remote_control", "safe_stop", "shutdown_inference_session"]
        extract(self.vendor / "x2robot_client/robot_client_base.py", methods, ns, "RobotClientBase")
        ns["ReviewedBase"] = type("ReviewedBase", (), {name: ns[name] for name in methods})
        tree = ast.parse((self.vendor / "x2robot_client/ex001_client.py").read_text())
        original = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "EX001Client")
        original.bases = [ast.Name(id="ReviewedBase", ctx=ast.Load())]
        original.decorator_list = []
        original.body = [n for n in original.body if isinstance(n, ast.FunctionDef)
                         and n.name in {"safe_stop", "_pause_background_workers"}]
        exec(compile(ast.fix_missing_locations(ast.Module(body=[original], type_ignores=[])),
                     "reviewed-lifecycle", "exec"), ns)
        reviewed = ns["EX001Client"]
        dispatch = ["_publish_sync_dispatch_reset", "_destroy_sync_dispatch_subscription",
                    "_close_sync_cpp_dispatcher"]
        extract(self.vendor / "x2robot_client/sync_cpp_dispatch_mixin.py", dispatch, ns,
                "SyncCppDispatchMixin")
        for name in dispatch:
            setattr(reviewed, name, ns[name])
        ns["ReviewedBase"]._pause_background_workers = lambda self: None
        class Harness(OfflineClient, reviewed):
            pause_for_remote_control = reviewed.pause_for_remote_control
            safe_stop = reviewed.safe_stop
        class Publisher:
            closed = False
            def publish_dispatch_reset_safe(self):
                if self.closed:
                    raise RuntimeError("RosPublisher is already shut down")
            def shutdown(self):
                self.closed = True
        for failed in (False, True):
            with self.subTest(failed=failed):
                c = Harness("/unused/offline-only")
                publisher = c._ros_pub = Publisher()
                c._shutdown_complete = False
                c._sync_cpp_dispatcher_enabled = True
                c._sync_model_cmd = None
                c._sync_dispatch_publish_lock = threading.RLock()
                c._action_dispatch_lock = threading.RLock()
                c._takeover_guard_session_lock = threading.RLock()
                c.robot_controller = None
                c.wait_for_control_loop_idle = lambda timeout: not c._control_loop_active.is_set()
                c.wait_for_inference_idle = lambda timeout: True
                for name in ("invalidate_pending_instruction_update", "_reset_inference_ready",
                             "_advance_takeover_guard_observation_epoch", "_clear_actions_for_control_transition",
                             "_stop_takeover_guard_workers", "_stop_background_workers",
                             "_close_takeover_guard", "_stop_velocity_chassis"):
                    setattr(c, name, lambda *args, **kwargs: None)
                c.client.close_sync = lambda: None
                from unittest.mock import MagicMock
                gate = MagicMock()
                gate.__enter__.return_value = gate
                gate.__exit__.return_value = False
                gate.next_step.side_effect = ValueError("bad response") if failed else None
                gate.next_step.return_value = None
                with patch("bright2.adapters.wallx.runtime.ManualGate", return_value=gate):
                    if failed:
                        with self.assertRaises(ValueError):
                            c.execute_model()
                    else:
                        c.execute_model()
                self.assertTrue(c.remote_control)
                self.assertFalse(publisher.closed)
                self.assertTrue(c._bright2_operator_closed)
                c.shutdown_inference_session()
                self.assertTrue(c._shutdown_complete)
                self.assertTrue(publisher.closed)
                c.shutdown_inference_session()  # Repeated CLOSE is idempotent.

    def test_changed_patch_anchor_rejected(self):
        with self.assertRaises(ValueError):
            patched_state_machine("# different vendor source")

    def test_vendor_homing_only_after_successful_start_stop_and_close(self):
        # Run the real launcher control flow with fake ROS service responses.
        # No signal handlers, sleeping, hardware services or imports are real.
        from unittest.mock import MagicMock
        for enabled, fail_at in ((True, None), (False, None), (True, "start"),
                                 (True, "stop"), (True, "close"), (True, "home")):
            with self.subTest(enabled=enabled, fail_at=fail_at):
                events = []
                args = SimpleNamespace(home_on_stop=enabled, record=False, bag_name=None,
                                       dry_run=False, check=False, attach=True,
                                       wait_timeout=1, robot_mode="end_pose")
                def infer_cmd(command, *_):
                    name = {1: "init", 2: "start", 3: "stop", 4: "close"}[command]
                    events.append(name)
                    return name != fail_at
                def home():
                    events.append("home")
                    return fail_at != "home"
                services = SimpleNamespace(infer=SimpleNamespace(wait_for_service=lambda **kw: True),
                                           enable_hardware=lambda: True,
                                           teleop_forwarding=lambda _: True,
                                           switch_mode=lambda _: True,
                                           infer_cmd=infer_cmd, home=home,
                                           destroy=lambda: events.append("destroy"))
                fake_time = MagicMock()
                fake_time.sleep.side_effect = KeyboardInterrupt
                ns = {"Any": Any, "build_parser": lambda _: SimpleNamespace(parse_args=lambda _: args),
                      "build_model_info": lambda *a: {}, "validate_model_info": lambda _: None,
                      "_model_info_for_log": lambda _: "redacted", "log": lambda _: None,
                      "_Services": lambda: services, "subprocess": SimpleNamespace(Popen=object),
                      "signal": MagicMock(), "time": fake_time, "RECORD_CHECK_S": 5,
                      "MODE_IDLE": 1, "MODE_JOINT_INFERENCE": 4, "MODE_END_INFERENCE": 6,
                      "INIT": 1, "START": 2, "STOP": 3, "CLOSE": 4,
                      "_stop_stack": lambda _: None}
                extract(self.vendor / "scripts/infer_session.py", ["run"], ns)
                result = ns["run"]("EX001", [])
                self.assertEqual(events[:4], ["init", "start", "stop", "close"])
                should_home = enabled and fail_at not in ("start", "stop", "close")
                self.assertEqual(events[4:], ["home", "destroy"] if should_home else ["destroy"])
                self.assertEqual(result, 0 if fail_at is None else 1)

    def test_manual_options_stay_local_history_fields_reach_api(self):
        path = self.vendor / "x2robot_client/public_api_codec.py"
        namespace = {"np": np, "deepcopy": deepcopy, "BASE64": "base64",
                     "NORMALIZATION_ALIASES": {"catalog": "provided"},
                     "resolve_image_wire_format": lambda fmt, **kw: fmt,
                     "normalize_views": lambda views, fmt: views,
                     "validate_views": lambda views, fmt: None}
        # Read the real field allowlists; mock only image encoding/validation.
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id in
                {"REQUEST_OPTION_KEYS", "MAPPED_STATE_KEYS", "EXTRA_STATE_KEY"}
                for t in node.targets
            ):
                exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), namespace)
        extract(path, ["session_config", "encode_form2"], namespace)
        config = json.loads((ROOT / "bright2/adapters/wallx/config/manual-sync.example.json").read_text())["async_params"]
        config["session_id"] = "offline-episode"
        observation = {"instruction": "new instruction", "reset_history": True,
                       "state": {"follow1_pos": np.zeros(7), "follow2_pos": np.zeros(7)},
                       "views": {"camera_front": b"offline", "camera_left": b"offline",
                                 "camera_right": b"offline"}}
        wire = namespace["encode_form2"](observation, config, image_wire_format="jpeg")
        self.assertEqual(wire["instruction"], "new instruction")
        self.assertTrue(wire["reset_history"])
        self.assertTrue(wire["use_history"])
        self.assertEqual(wire["session_id"], "offline-episode")
        self.assertNotIn("bright2_manual", wire)
        self.assertNotIn("execute_horizon", wire)
        self.assertNotIn("prev_action_chunk", wire)


if __name__ == "__main__":
    unittest.main()
