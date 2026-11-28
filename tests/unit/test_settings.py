from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock
from unittest.mock import patch

import bright2.adapters.wallx.robot_session as robot_session
import bright2.adapters.wallx.run_robot as run_robot
from bright2.adapters.wallx.config import validate_manual_profile
from bright2.adapters.wallx.settings import DEFAULT_PATH
from bright2.adapters.wallx.settings import DEFAULTS
from bright2.adapters.wallx.settings import load_settings
from bright2.adapters.wallx.settings import native_config
from bright2.adapters.wallx.settings import summarize


class SettingsTests(unittest.TestCase):
    def test_init_private_and_never_overwrites_saved_key(self):
        self.assertEqual(DEFAULT_PATH, Path(__file__).resolve().parents[2] / "config.local.json")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "settings/robot.json"
            self.assertTrue(run_robot.init_settings(path))
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)
            saved = dict(DEFAULTS, api_key="TEST_SECRET", execute_steps=6, use_history=False)
            path.write_text(json.dumps(saved))
            self.assertFalse(run_robot.init_settings(path))
            settings = load_settings(path, require_key=True)
            self.assertEqual(settings, saved)
            config = native_config(settings)
            options = validate_manual_profile(SimpleNamespace(infer_params=config, infer_type="sync",
                                                             robot_type="ex001", robot_mode="end_pose"))
            self.assertEqual(options.execute_steps, 6)
            self.assertEqual(settings["robot_type"], "ex001")
            self.assertEqual(config["async_params"]["embodiment"], settings["embodiment"])
            self.assertIs(config["async_params"]["use_history"], False)
            self.assertNotIn("TEST_SECRET", summarize(settings))

    def test_invalid_values_and_missing_key_rejected_without_echoing_secrets(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "settings.json"
            for changed in ({"robot_type": "desktop"}, {"robot_type": None},
                            {"embodiment": "quanta_x1_pro/gripper-h"},
                            {"execute_steps": 0}, {"execute_steps": 33}, {"execute_steps": True},
                            {"use_history": "false"}, {"home_on_stop": "true"},
                            {"home_on_stop": 1}, {"prediction_steps": 8},
                            {"control_dt": float("nan")}, {"interpolate_multiplier": 0},
                            {"model_address": "wss://user:TEST_SECRET@example.test"},
                            {"model_address": "wss://example.test?key=TEST_SECRET"}):
                with self.subTest(changed=list(changed)):
                    path.write_text(json.dumps(dict(DEFAULTS, **changed)))
                    with self.assertRaises(ValueError) as caught:
                        load_settings(path)
                    self.assertNotIn("TEST_SECRET", str(caught.exception))
            path.write_text("{}")
            with self.assertRaisesRegex(ValueError, "api_key"):
                load_settings(path, require_key=True)
            self.assertEqual(load_settings(path)["execute_steps"], 8)
            self.assertTrue(load_settings(path)["home_on_stop"])

    def test_settings_dry_run_uses_configured_values_but_placeholder_key(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "settings.json"
            path.write_text(json.dumps(dict(DEFAULTS, api_key="TEST_SECRET", execute_steps=6,
                                            use_history=False, home_on_stop=False)))
            snapshots = []
            def call(command):
                self.assertIn("--dry-run", command)
                self.assertNotIn("--home-on-stop", command)
                self.assertEqual(command[command.index("--embodiment") + 1], "quanta_x1_pro/gripper-g")
                cfg_path = Path(command[command.index("--infer-params") + 1][1:])
                cfg = json.loads(cfg_path.read_text())
                self.assertEqual(cfg["async_params"]["api_key"], "OFFLINE_PLACEHOLDER")
                self.assertEqual(cfg["async_params"]["bright2_manual"]["execute_steps"], 6)
                self.assertIs(cfg["async_params"]["use_history"], False)
                snapshots.append(cfg_path)
                return 0
            output = io.StringIO()
            with patch.object(robot_session.subprocess, "call", side_effect=call), redirect_stdout(output):
                self.assertEqual(robot_session.main(["--settings", str(path), "--dry-run"]), 0)
            self.assertNotIn("TEST_SECRET", output.getvalue())
            self.assertFalse(snapshots[0].exists())

    def test_host_transfer_not_in_arguments_and_cleanup_even_when_launch_fails(self):
        for dry_run in (True, False):
            for failure in (False, True):
                with self.subTest(dry_run=dry_run, failure=failure):
                    calls = []
                    def run(command, **kwargs):
                        calls.append((command, kwargs))
                        self.assertNotIn("TEST_SECRET", " ".join(command))
                        if "input" in kwargs:
                            payload = json.loads(kwargs["input"])
                            self.assertNotIn('case1', payload)
                            self.assertNotIn('posebridge', payload)
                            self.assertEqual(payload["api_key"], "" if dry_run else "TEST_SECRET")
                            return SimpleNamespace(returncode=0, stdout=b"/tmp/bright2-settings-test.json\n")
                        return SimpleNamespace(returncode=0, stdout=b"")
                    child = MagicMock()
                    child.wait.return_value = 0
                    with patch.object(run_robot.subprocess, "run", side_effect=run), \
                         patch.object(run_robot.subprocess, "Popen", side_effect=OSError("failed") if failure else None,
                                      return_value=child):
                        if failure:
                            with self.assertRaises(OSError):
                                run_robot.launch("test-container", dict(DEFAULTS, api_key="TEST_SECRET"), dry_run=dry_run)
                        else:
                            self.assertEqual(run_robot.launch("test-container", dict(DEFAULTS, api_key="TEST_SECRET"),
                                                              dry_run=dry_run), 0)
                    self.assertIn("os.unlink", " ".join(calls[-1][0]))

    def test_case1_geometry_is_host_only_and_does_not_change_native_inference(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'settings.json'
            path.write_text(json.dumps(dict(DEFAULTS, case1={'calibration_id':'a'*64})))
            loaded = load_settings(path)
            self.assertEqual(loaded['case1'], {'calibration_id':'a'*64})
            self.assertEqual(native_config(loaded), native_config(DEFAULTS))

    def test_old_overlay_stops_before_upload_or_hardware(self):
        with patch.object(run_robot.subprocess, "run", return_value=SimpleNamespace(returncode=1)) as run, \
             patch.object(run_robot.subprocess, "Popen") as child:
            with self.assertRaisesRegex(RuntimeError, "--install"):
                run_robot.launch("test-container", dict(DEFAULTS, api_key="TEST_SECRET"))
            run.assert_called_once()
            child.assert_not_called()


if __name__ == "__main__":
    unittest.main()
