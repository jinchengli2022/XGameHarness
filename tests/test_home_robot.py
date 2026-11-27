from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bright2 import home_robot


class HomingTests(unittest.TestCase):
    def test_order_and_failures(self):
        vendor = SimpleNamespace(STOP=3, CLOSE=4, MODE_IDLE=1)
        for failure in (None, "stop", "close", "teleop", "idle", "enable", "home", "interrupt"):
            with self.subTest(failure=failure):
                events = []
                def step(name):
                    events.append(name)
                    if name == "home" and failure == "interrupt":
                        raise KeyboardInterrupt
                    return name != failure
                services = SimpleNamespace(
                    infer_cmd=lambda cmd: step({3: "stop", 4: "close"}[cmd]),
                    teleop_forwarding=lambda enabled: step("teleop") if enabled is False else self.fail(),
                    switch_mode=lambda mode: step("idle") if mode == 1 else self.fail(),
                    enable_hardware=lambda: step("enable"), home=lambda: step("home"))
                with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                    if failure:
                        with self.assertRaises(KeyboardInterrupt if failure == "interrupt" else RuntimeError):
                            home_robot.home(services, vendor)
                    else:
                        home_robot.home(services, vendor)
                sequence = ["stop", "close", "teleop", "idle", "enable", "home"]
                if failure in ("stop", "close"):
                    expected = sequence[:2]
                elif failure in ("home", "interrupt"):
                    expected = sequence + ["idle"]
                elif failure:
                    expected = sequence[:sequence.index(failure) + 1]
                else:
                    expected = sequence
                self.assertEqual(events, expected)

    def test_dry_run_does_not_create_services_or_inspect_running_sessions(self):
        with patch.object(home_robot, "load_vendor") as load, \
             patch.object(home_robot, "require_no_launcher") as guard, \
             redirect_stdout(io.StringIO()):
            self.assertEqual(home_robot.main(["--dry-run"]), 0)
            load.return_value._Services.assert_not_called()
            guard.assert_not_called()

    def test_active_session_refused_before_services_created(self):
        with tempfile.TemporaryDirectory() as folder:
            gate = Path(folder) / "gate.sock"
            gate.touch()
            with patch.object(home_robot, "GATE", gate), \
                 patch.object(home_robot, "load_vendor") as load, \
                 redirect_stderr(io.StringIO()):
                self.assertEqual(home_robot.main([]), 1)
                load.return_value._Services.assert_not_called()

    def test_vendor_digest_matches_manifest_and_refuses_changed_script(self):
        manifest = json.loads((Path(__file__).resolve().parents[1] / "config/vendor-source-sha256.json").read_text())
        self.assertEqual(home_robot.VENDOR_SHA, manifest["files"]["scripts/infer_session.py"])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "changed.py"
            path.write_text('raise AssertionError("must not execute")')
            with self.assertRaisesRegex(RuntimeError, "版本"):
                home_robot.load_vendor(path)
