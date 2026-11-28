import copy
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from bright2.core.frames import pose_from_xyzrpy
from bright2.adapters.posebridge.validation import convert_object
from bright2.adapters.posebridge.validation import validate_result
from experiments.calibration.pose_preview import ReadOnlyRobot
from experiments.calibration.pose_preview import check_stationary
from experiments.calibration.pose_preview import check_age
from experiments.calibration.pose_preview import match_capture
from experiments.calibration.pose_preview import ARM_NAMES
from experiments.calibration.pose_preview import HOME_BODY
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from bright2.adapters.posebridge.settings import validate_posebridge
from bright2.adapters.posebridge.settings import load_posebridge_settings
from bright2.adapters.posebridge.client import request_pose
from bright2.adapters.posebridge.client import main
from bright2.adapters.wallx.settings import load_settings
from bright2.adapters.wallx.settings import native_config
import bright2.adapters.wallx.run_robot as run_robot
import experiments.calibration.pose_preview as worker


def response():
    return {"request_id": "test-123", "object": "骰盅", "status": "estimated",
            "frame_id": DEFAULT_POSEBRIDGE["frame_id"], "timestamp_ms": 12000.,
            "capture_to_result_ms": 2500., "width": 1280, "height": 720,
            "object_to_opencv_camera_m": pose_from_xyzrpy([.1, -.2, .7, 0, 0, np.pi / 2]).tolist()}


def solution():
    return {"reference_snapshot": {"views": {"head": {"K": np.eye(3).tolist(), "D": [0.] * 5}}},
            "pairs": {s: {"robot_mapping_candidate": {
                "T_head_neutral_candidate": pose_from_xyzrpy([x, 0, 0, 0, .2, 0]).tolist()}}
                for s, x in (("left", -.3), ("right", .3))}}


def message(t, **kwargs):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=round((t % 1) * 1e9)),
                                                 frame_id=DEFAULT_POSEBRIDGE["frame_id"]), **kwargs)


class PoseBridgeTests(unittest.TestCase):
    def test_roundtrip_full_pose_and_no_implicit_tcp_target(self):
        result = convert_object(response(), DEFAULT_POSEBRIDGE, solution())
        self.assertEqual(result["target"], {"status": "not_configured"})
        for side in ("left", "right"):
            a = np.array(solution()["pairs"][side]["robot_mapping_candidate"]["T_head_neutral_candidate"])
            b = np.array(result["object_frames"][side + "_neutral"]["matrix"])
            np.testing.assert_allclose(a @ b, response()["object_to_opencv_camera_m"], atol=1e-12)

    def test_offset_rotates_in_object_frame_without_commanding_object_orientation(self):
        settings = dict(DEFAULT_POSEBRIDGE, target_offset_object_m=[.1, 0, 0], arm="right")
        result = convert_object(response(), settings, solution())
        np.testing.assert_allclose(result["target"]["head_xyz_m"], [.1, -.1, .7], atol=1e-12)
        self.assertEqual(result["target"]["arm"], "right")
        self.assertIn("position_priority", result["target"]["orientation_policy"])

    def test_invalid_stale_malformed_or_wrong_frame_rejected(self):
        invalid = [{"status": "ok"}, {"request_id": "../old"}, {"frame_id": "base_link"},
                   {"object": "other"}, {"timestamp_ms": float("nan")},
                   {"capture_to_result_ms": 16000}, {"capture_to_result_ms": -1},
                   {"inliers": float("inf")}, {"object_to_opencv_camera_m": np.eye(3).tolist()}]
        reflection = np.eye(4); reflection[0, 0] = -1
        invalid.append({"object_to_opencv_camera_m": reflection.tolist()})
        for change in invalid:
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_result(dict(response(), **change), DEFAULT_POSEBRIDGE)

    def test_negative_status_cannot_carry_or_reuse_old_pose(self):
        for status in ("not_detected", "pose_unavailable"):
            result = dict(response(), status=status, object_to_opencv_camera_m=None)
            converted = convert_object(result, DEFAULT_POSEBRIDGE, solution())
            self.assertEqual(converted["object_frames"], {})
            self.assertEqual(converted["target"]["status"], "no_valid_observation")
            with self.assertRaises(ValueError):
                validate_result(dict(response(), status=status), DEFAULT_POSEBRIDGE)

    def test_config_validation_and_host_only_manual_compatibility(self):
        for change in ({"timeout_s": float("inf")}, {"timeout_s": True}, {"max_pose_age_s": 0},
                       {"arm": "both"}, {"target_offset_object_m": [0, 0]},
                       {"target_offset_object_m": [0, 0, float("nan")]},
                       {"server": "http://secret:SECRET@host/"}, {"server": 123}):
            with self.assertRaises(ValueError) as caught:
                validate_posebridge(change)
            self.assertNotIn("SECRET", str(caught.exception))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "config.json"
            path.write_text(json.dumps({"api_key": "SECRET", "posebridge": {"arm": "right"}}))
            settings = load_settings(path)
            self.assertEqual(settings["posebridge"]["arm"], "right")
            self.assertNotIn("posebridge", native_config(settings)["async_params"])
            uploaded = []
            def run(command, **kwargs):
                if "input" in kwargs:
                    uploaded.append(json.loads(kwargs["input"]))
                    return SimpleNamespace(stdout=b"/tmp/bright2-settings-test.json\n", returncode=0)
                return SimpleNamespace(stdout=b"", returncode=0)
            child = SimpleNamespace(wait=lambda: 0)
            with patch.object(run_robot.subprocess, "run", side_effect=run), \
                 patch.object(run_robot.subprocess, "Popen", return_value=child):
                run_robot.launch("container", settings, dry_run=True)
            self.assertNotIn("posebridge", uploaded[0])
            self.assertEqual(uploaded[0]["api_key"], "")

    def test_client_subprocess_failure_timeout_and_strict_json(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for name in ("scripts/request_pose.py", "src/pos3r/onetime_client.py", "src/pos3r/robot_rgb_sender.py"):
                path = root / name; path.parent.mkdir(exist_ok=True, parents=True); path.write_text("# test\n")
            cfg = dict(DEFAULT_POSEBRIDGE, client_root=str(root))
            good = SimpleNamespace(returncode=0, stdout=json.dumps(response()).encode(), stderr=b"")
            with patch("bright2.adapters.posebridge.client.subprocess.run", return_value=good) as run:
                self.assertEqual(request_pose(cfg, root)["request_id"], "test-123")
                self.assertNotIn("shell", run.call_args.kwargs)
                self.assertIn("--timeout", run.call_args.args[0])
            # A failed request in a new run does not create a response artifact.
            out = root / "new"; out.mkdir()
            bad = SimpleNamespace(returncode=1, stdout=b"", stderr=b"HTTP 503: SECRET")
            with patch("bright2.adapters.posebridge.client.subprocess.run", return_value=bad), self.assertRaises(RuntimeError) as caught:
                request_pose(cfg, out)
            self.assertIn("HTTP 503", str(caught.exception)); self.assertNotIn("SECRET", str(caught.exception))
            self.assertFalse((out / "response.json").exists())
            for data in (b"[]", b"log\n{}", b'{"bad": NaN}'):
                with patch("bright2.adapters.posebridge.client.subprocess.run", return_value=SimpleNamespace(returncode=0, stdout=data)), \
                     self.assertRaises(ValueError):
                    request_pose(cfg, out)
            with patch("bright2.adapters.posebridge.client.subprocess.run", side_effect=subprocess.TimeoutExpired("cmd", 10)), \
                 self.assertRaises(TimeoutError):
                request_pose(cfg, out)

    def test_readonly_worker_blocks_all_inherited_motion_methods(self):
        robot = ReadOnlyRobot.__new__(ReadOnlyRobot)
        for name in ("switch", "enable_test", "execute"):
            with self.assertRaisesRegex(RuntimeError, "motion is unavailable"):
                getattr(robot, name)()

    def test_body_arm_movement_and_age_rejected(self):
        initial = dict.fromkeys(ARM_NAMES, 0.); initial.update(HOME_BODY)
        check_stationary(initial, initial)
        for name in ("left_arm_joint1", "right_arm_joint6", "head_pitch_joint", "lift_joint"):
            q = dict(initial); q[name] += .02
            with self.assertRaises(RuntimeError):
                check_stationary(q, initial)
        with patch("experiments.calibration.pose_preview.time.monotonic", return_value=20):
            with self.assertRaises(RuntimeError):
                check_age({"camera_received_monotonic": 1}, DEFAULT_POSEBRIDGE)

    def test_capture_timestamp_intrinsics_and_frame_checks(self):
        initial = dict.fromkeys(ARM_NAMES, 0.); initial.update(HOME_BODY)
        info = message(12, k=np.eye(3).ravel().tolist(), d=[0.] * 5, width=1280, height=720,
                       distortion_model="rational_polynomial")
        joints = message(12.01, name=list(initial), position=list(initial.values()))
        messages = {"info": [(10., info)], "joints": [(10., joints)]}
        for side in ("left", "right"):
            p = message(12.01, pose=SimpleNamespace(position=SimpleNamespace(x=0, y=0, z=0),
                                                   orientation=SimpleNamespace(x=0, y=0, z=0, w=1)))
            p.header.frame_id = side + "_arm_neutral"
            messages[side] = [(10., p)]
        robot = SimpleNamespace(messages=messages, initial=initial)
        matched = match_capture(robot, response(), solution(), DEFAULT_POSEBRIDGE, 11)
        self.assertAlmostEqual(matched["skew_ms"]["joints"], 10)
        with self.assertRaises(RuntimeError):
            match_capture(robot, response(), solution(), DEFAULT_POSEBRIDGE, 13)
        for bad in (dict(response(), timestamp_ms=12500), dict(response(), width=640)):
            with self.assertRaises(RuntimeError):
                match_capture(robot, bad, solution(), DEFAULT_POSEBRIDGE, 11)
        info.k[0] = 2
        with self.assertRaises(RuntimeError):
            match_capture(robot, response(), solution(), DEFAULT_POSEBRIDGE, 11)

    def test_config_check_never_launches_worker_or_requests_pose(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "settings.json"; path.write_text("{}")
            with patch("bright2.adapters.posebridge.client.run_preview") as run, redirect_stdout(io.StringIO()):
                self.assertEqual(main(["--config", str(path), "--check-config"]), 0)
            run.assert_not_called()

    def test_perception_does_not_require_valid_wallx_settings(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "settings.json"
            path.write_text(json.dumps({"embodiment": "unrelated", "api_key": "SECRET"}))
            cfg = load_posebridge_settings(path)
            self.assertEqual(cfg, DEFAULT_POSEBRIDGE)
            self.assertNotIn("SECRET", json.dumps(cfg))

    def test_worker_default_and_expiry_never_enable_or_plan(self):
        for expire in (False, True):
            with self.subTest(expire=expire), tempfile.TemporaryDirectory() as d:
                work = Path(d)
                (work / "settings.json").write_text(json.dumps(DEFAULT_POSEBRIDGE))
                sol = solution(); sol["status"] = "static_camera_pairs_candidate"
                sol["reference_snapshot"]["source_sha256"] = {}
                (work / "solution.json").write_text(json.dumps(sol))
                (work / "input.json").write_text(json.dumps(response()))
                joints = dict.fromkeys(ARM_NAMES, 0.); joints.update(HOME_BODY)
                robot = SimpleNamespace(snapshot=lambda: {"stamp": 11.}, mode=SimpleNamespace(mode=1, ready=True),
                    mode_received=100, check_body=lambda: joints, spin=lambda: None,
                    state=lambda: joints, close=lambda: None)
                capture = {"stamp": 12., "joints": joints, "poses": {"left": np.eye(4), "right": np.eye(4)},
                           "camera_received_monotonic": 99., "skew_ms": {"joints": 1.}}
                ages = [1., RuntimeError("expired")] if expire else [1., 1.]
                with patch.object(worker, "ReadOnlyRobot", return_value=robot), \
                     patch.object(worker, "match_capture", return_value=capture), \
                     patch.object(worker, "check_age", side_effect=ages), \
                     patch.object(worker.time, "monotonic", return_value=100), \
                     patch.object(worker, "prepare_target") as plan, redirect_stdout(io.StringIO()):
                    self.assertEqual(worker.main(["--work", str(work)]), 1 if expire else 0)
                plan.assert_not_called()
                report = json.loads((work / "result/preview.json").read_text())
                self.assertFalse(report["executed"])
                self.assertFalse(report["motion_authorized"])
                self.assertEqual(report["target"]["status"], "invalidated" if expire else "not_configured")


if __name__ == "__main__":
    unittest.main()
