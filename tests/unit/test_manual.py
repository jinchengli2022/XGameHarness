import copy
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

import numpy as np

from bright2.adapters.wallx.config import ManualOptions
from bright2.adapters.wallx.config import validate_manual_profile
from bright2.adapters.wallx.offline import OfflineClient
from bright2.adapters.wallx.offline import synthetic_chunk
from bright2.adapters.wallx.protocol import Channel
from bright2.adapters.wallx.protocol import GateClosed
from bright2.adapters.wallx.protocol import ManualGate
from bright2.adapters.wallx.protocol import connect_gate
from bright2.adapters.wallx.runtime import adapt_sync_client
from bright2.adapters.wallx.terminal import interact
from bright2.adapters.wallx.trajectory import execution_prefix

ROOT = Path(__file__).resolve().parents[2]


def model_info():
    return SimpleNamespace(infer_type="sync", robot_type="ex001", robot_mode="end_pose",
                           infer_params=json.loads((ROOT / "bright2/adapters/wallx/config/manual-sync.example.json").read_text()))


class ProfileTests(unittest.TestCase):
    def test_enabled_and_disabled(self):
        info = model_info()
        self.assertEqual(validate_manual_profile(info).execute_steps, 8)
        info.infer_params["async_params"].pop("bright2_manual")
        self.assertIsNone(validate_manual_profile(info))
        # Even a completely unrelated legacy mode retains exactly its class.
        self.assertIs(adapt_sync_client(OfflineClient, None), OfflineClient)
        info.infer_params["async_params"]["bright2_manual"] = {"enabled": False}
        self.assertIsNone(validate_manual_profile(info))

    def test_incompatible_profiles_fail(self):
        for field, value in (("infer_type", "async"), ("robot_type", "desktop"),
                             ("robot_mode", "joints")):
            with self.subTest(field=field):
                info = model_info()
                setattr(info, field, value)
                with self.assertRaises(ValueError):
                    validate_manual_profile(info)
        for key, value in (("algorithm", "training_time_rtc"), ("api_schema", "internal"),
                           ("execute_horizon", 8), ("use_rtc", False), ("takeover_guard", {}),
                           ("use_agent", True), ("return_body", {}), ("cb_history", "on")):
            with self.subTest(key=key):
                info = model_info()
                info.infer_params["async_params"][key] = value
                with self.assertRaises(ValueError):
                    validate_manual_profile(info)

    def test_invalid_options_fail(self):
        for raw in ({}, {"enabled": 1}, {"enabled": False, "execute_steps": 8},
                    {"enabled": True, "socket_path": "relative.sock"},
                    {"enabled": True, "socket_path": "/tmp/test", "execute_steps": 33},
                    {"enabled": True, "socket_path": "/tmp/test", "execute_steps": True}):
            with self.subTest(raw=raw):
                info = model_info()
                info.infer_params["async_params"]["bright2_manual"] = raw
                with self.assertRaises(ValueError):
                    validate_manual_profile(info)

    def test_refuse_unreviewed_client(self):
        with self.assertRaises(ValueError):
            adapt_sync_client(OfflineClient, ManualOptions("/tmp/example/test.sock"))


class PrefixTests(unittest.TestCase):
    def test_negative_closed_feedback_and_predictions_preserved(self):
        source = synthetic_chunk()
        source["follow1_pos"][:3, 6] = [-.0223, -.0063, 0]
        source["follow2_pos"][:3, 6] = [-.1, 1.526, .0024]
        source["action_pred"] = np.concatenate((source["follow1_pos"], source["follow2_pos"]), axis=1)
        result = execution_prefix(source)
        for key in ("follow1_pos", "follow2_pos", "action_pred"):
            np.testing.assert_array_equal(result[key], source[key][:9])

    def test_gripper_error_identifies_anchor_prediction_and_discarded_tail(self):
        for row in (0, 1, 32):
            for value in (-.1001, 1.5261):
                source = synthetic_chunk()
                source["follow2_pos"][row, 6] = value
                source["action_pred"][row, 13] = value
                origin = "anchor" if row == 0 else f"prediction step {row}"
                with self.subTest(row=row, value=value):
                    with self.assertRaisesRegex(ValueError, f"follow2_pos, {origin}="):
                        execution_prefix(source)

    def test_keep_anchor_and_exact_first_eight_without_mutation(self):
        source = synthetic_chunk()
        source["server_timing"] = {"inference_ms": 10}
        previous = copy.deepcopy(source)
        result = execution_prefix(source)
        for key in ("follow1_pos", "follow2_pos", "action_pred"):
            self.assertEqual(result[key].shape[0], 9)
            np.testing.assert_array_equal(result[key], previous[key][:9])
            np.testing.assert_array_equal(source[key], previous[key])
            self.assertFalse(np.shares_memory(result[key], source[key]))
        self.assertEqual(result["server_timing"], source["server_timing"])
        self.assertAlmostEqual(result["follow1_pos"][-1, 0], .008)

    def test_full_tail_is_validated(self):
        for key, modification in (
            ("follow1_pos", lambda a: a[:-1]),
            ("follow2_pos", lambda a: np.full_like(a, np.nan)),
            ("action_pred", lambda a: a + 1),
        ):
            with self.subTest(key=key):
                outputs = synthetic_chunk()
                outputs[key] = modification(outputs[key])
                with self.assertRaises(ValueError):
                    execution_prefix(outputs)
        outputs = synthetic_chunk()
        outputs["follow1_pos"][-1, 0] = np.inf  # Even discarded step 32 must be valid.
        with self.assertRaises(ValueError):
            execution_prefix(outputs)

    def test_bad_gripper_and_unsupported_envelopes_rejected(self):
        for extra in ({"error": {"code": "failure"}}, {"pred": {}},
                      {"action": {}}, {"head_pos": np.zeros((33, 2))},
                      {"follow_left_position": np.zeros((33, 3))}):
            with self.subTest(extra=list(extra)):
                with self.assertRaises(ValueError):
                    execution_prefix({**synthetic_chunk(), **extra})
        outputs = synthetic_chunk()
        outputs["follow1_pos"][-1, 6] = 1.6
        outputs["action_pred"][-1, 6] = 1.6
        with self.assertRaises(ValueError):
            execution_prefix(outputs)


class LoopTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(prefix="bright2-test-")
        self.path = Path(self.folder.name) / "gate.sock"
        self.client = OfflineClient(self.path)
        self.worker = None
        self.sock = None

    def start(self):
        self.worker = threading.Thread(target=self.client.run, daemon=True)
        self.worker.start()
        deadline = time.monotonic() + 3
        while not self.path.exists():
            if self.client.failure or time.monotonic() > deadline:
                self.fail(f"gate failed to start: {self.client.failure}")
            time.sleep(.005)
        self.sock = connect_gate(self.path)
        self.channel = Channel(self.sock)
        return self.receive("ready")

    def receive(self, kind):
        deadline = time.monotonic() + 3
        event = self.channel.receive(lambda: time.monotonic() > deadline)
        self.assertEqual(event["event"], kind)
        return event

    def send(self, ready, command="step", instruction=""):
        self.channel.send({"token": ready["token"], "command": command, "instruction": instruction})

    def quit(self, ready):
        self.send(ready, command="quit")
        self.receive("closed")
        self.worker.join(2)
        self.assertFalse(self.worker.is_alive())

    def tearDown(self):
        if self.sock:
            self.sock.close()
        self.client.action_terminator = True
        if self.worker:
            self.worker.join(3)
            self.assertFalse(self.worker.is_alive(), "worker leaked")
        self.folder.cleanup()

    def test_wait_before_capture_repeat_and_new_episode(self):
        ready = self.start()
        time.sleep(.03)
        self.assertEqual(self.client.events, [])
        self.send(ready)  # First blank must not use startup's placeholder instruction.
        self.receive("invalid")
        ready = self.receive("ready")
        self.assertEqual(self.client.events, [])
        self.send(ready, instruction="pick up the dice")
        self.receive("accepted")
        self.receive("done")
        ready = self.receive("ready")
        self.assertEqual([e["event"] for e in self.client.events],
                         ["instruction", "collect", "mock_api", "mock_execute"])
        self.assertEqual(self.client.full_outputs[0]["action_pred"].shape, (33, 14))
        self.assertEqual(self.client.executed[0]["action_pred"].shape, (9, 14))
        self.send(ready)
        self.receive("accepted")
        self.receive("done")
        ready = self.receive("ready")
        requests = [e for e in self.client.events if e["event"] == "mock_api"]
        self.assertEqual([e["instruction"] for e in requests], ["pick up the dice"] * 2)
        self.assertNotEqual(requests[0]["sample_id"], requests[1]["sample_id"])
        self.assertTrue(all(e["max_attempts"] == 1 and "reset_history" not in e for e in requests))
        self.send(ready, command="new")
        ready = self.receive("ready")
        self.assertTrue(ready["reset_pending"])
        self.send(ready)
        self.receive("invalid")
        ready = self.receive("ready")
        self.send(ready, instruction="roll the dice")
        self.receive("accepted")
        self.receive("done")
        ready = self.receive("ready")
        self.assertFalse(ready["reset_pending"])
        request = [e for e in self.client.events if e["event"] == "mock_api"][-1]
        self.assertTrue(request["reset_history"])
        self.assertEqual(self.client.client._public_history_reset_done_epoch, 1)
        self.quit(ready)
        self.assertEqual(self.client.max_retries, 3)
        self.assertFalse(self.client._control_loop_active.is_set())
        self.assertFalse(self.path.exists())

    def test_disconnect_waiting_does_not_call_api(self):
        self.start()
        self.sock.close()
        self.worker.join(2)
        self.assertEqual(self.client.events, [{"event": "mock_stop"}])
        self.assertTrue(self.client._bright2_operator_closed)

    def test_disconnect_during_inference_discards_result(self):
        entered, release = threading.Event(), threading.Event()
        original = self.client._inference_with_retry
        def inference(inputs):
            entered.set()
            release.wait(2)
            return original(inputs)
        self.client._inference_with_retry = inference
        ready = self.start()
        self.send(ready, instruction="test")
        self.receive("accepted")
        self.assertTrue(entered.wait(2))
        self.sock.close()
        release.set()
        self.worker.join(2)
        self.assertEqual(len(self.client.executed), 0)
        self.assertTrue(self.client.remote_control)

    def test_external_stop_interrupts_human_wait(self):
        self.start()
        self.client.remote_control = True
        self.client._control_epoch += 1
        self.worker.join(2)
        self.assertFalse(self.worker.is_alive())
        self.assertFalse(self.client._bright2_operator_closed)
        self.assertEqual(self.client.events, [])

    def test_epoch_change_before_execution_discards_result(self):
        original = self.client._inference_with_retry
        def inference(inputs):
            result = original(inputs)
            self.client._control_epoch += 1
            return result
        self.client._inference_with_retry = inference
        ready = self.start()
        self.send(ready, instruction="test")
        self.receive("accepted")
        self.worker.join(2)
        self.assertEqual(len(self.client.executed), 0)

    def test_error_stops_once_without_retry_or_execution(self):
        attempts = []
        def failure(inputs):
            attempts.append(inputs)
            raise TimeoutError("offline failure with FAKE_SECRET")
        self.client._inference_with_retry = failure
        ready = self.start()
        self.send(ready, instruction="test")
        self.receive("accepted")
        error = self.receive("error")
        self.assertIn("TimeoutError", error["message"])
        self.assertNotIn("FAKE_SECRET", error["message"])
        self.assertTrue(self.client.remote_control)  # Pause BEFORE launcher is notified.
        self.worker.join(2)
        self.assertEqual(len(attempts), 1)
        self.assertEqual(len(self.client.executed), 0)
        self.assertIsInstance(self.client.failure, TimeoutError)
        self.assertEqual(self.client.max_retries, 3)

    def test_quit_notifies_only_after_pause_without_destroying_publisher(self):
        paused, release = threading.Event(), threading.Event()
        original = self.client.pause_for_remote_control
        def pause():
            paused.set()
            self.assertTrue(release.wait(2))
            original()
        self.client.pause_for_remote_control = pause
        self.client.safe_stop = lambda: self.fail("premature publisher shutdown")
        ready = self.start()
        self.send(ready, command="quit")
        self.assertTrue(paused.wait(2))
        self.sock.settimeout(.03)
        try:
            with self.assertRaises(socket.timeout):
                self.sock.recv(1)
        finally:
            release.set()
        self.receive("closed")
        self.worker.join(2)
        self.assertTrue(self.client.remote_control)
        self.assertIsNone(self.client.failure)

    def test_duplicate_old_token_cannot_run_again(self):
        ready = self.start()
        self.send(ready, instruction="test")
        self.receive("accepted")
        self.receive("done")
        self.receive("ready")
        self.send(ready, instruction="stale command")
        self.worker.join(2)
        self.assertEqual(len(self.client.executed), 1)
        self.assertTrue(self.client._bright2_operator_closed)

    def test_bad_response_never_executes(self):
        def bad_response(inputs):
            result = synthetic_chunk()
            result["follow2_pos"][-1, 0] = np.nan
            return result
        self.client._inference_with_retry = bad_response
        ready = self.start()
        self.send(ready, instruction="test")
        self.receive("accepted")
        self.receive("error")
        self.worker.join(2)
        self.assertEqual(len(self.client.executed), 0)

    def test_configured_steps_reach_executor_and_terminal(self):
        self.client._bright2_options = ManualOptions(str(self.path), execute_steps=6)
        ready = self.start()
        self.assertEqual(ready["execute_steps"], 6)
        self.send(ready, instruction="test")
        self.receive("accepted")
        event = self.receive("done")
        self.assertEqual(event["executed_model_steps"], 6)
        self.assertEqual(event["discarded_model_steps"], 26)
        self.assertEqual(len(self.client.executed[0]["action_pred"]), 7)
        self.quit(self.receive("ready"))

    def test_reset_is_acknowledged_only_after_success_same_connection(self):
        original = self.client._inference_with_retry
        def reconnect(inputs):
            result = original(inputs)
            self.client.client.connection_epoch += 1
            return result
        self.client._inference_with_retry = reconnect
        ready = self.start()
        self.send(ready, command="new")
        ready = self.receive("ready")
        self.send(ready, instruction="test")
        self.receive("accepted")
        self.worker.join(2)
        self.assertIsNone(self.client.client._public_history_reset_done_epoch)
        self.assertEqual(len(self.client.executed), 0)


class SocketAndTerminalTests(unittest.TestCase):
    def test_connect_handles_bind_before_listen(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "gate.sock"
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
                listener.bind(str(path))
                timer = threading.Timer(.03, lambda: listener.listen(1))
                timer.start()
                try:
                    with connect_gate(path, timeout=1):
                        peer, _ = listener.accept()
                        peer.close()
                finally:
                    timer.join()

    def test_existing_socket_is_not_deleted(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "gate.sock"
            with ManualGate(path):
                with self.assertRaises(OSError):
                    with ManualGate(path):
                        pass
                self.assertTrue(path.exists())
            self.assertFalse(path.exists())

    def test_insecure_socket_directory_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            Path(folder).chmod(0o755)
            with self.assertRaises(ValueError):
                with ManualGate(Path(folder) / "gate.sock"):
                    pass

    def test_terminal_eof_quits_and_blank_is_step(self):
        class StubChannel:
            def __init__(self):
                self.messages = []
                self.responses = iter([{"event": "ready", "token": "1"},
                                       {"event": "ready", "token": "2"}, {"event": "closed"}])
            def receive(self):
                return next(self.responses)
            def send(self, message):
                self.messages.append(message)
        stub = StubChannel()
        entries = iter([""])
        def read(_):
            try:
                return next(entries)
            except StopIteration:
                raise EOFError
        self.assertEqual(interact(stub, read=read, write=lambda _: None), 0)
        self.assertEqual(stub.messages[0]["command"], "step")
        self.assertEqual(stub.messages[0]["instruction"], "")
        self.assertEqual(stub.messages[1]["command"], "quit")


if __name__ == "__main__":
    unittest.main()
