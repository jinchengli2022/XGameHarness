import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import bright2.adapters.wallx.live_node as live_node
import bright2.adapters.wallx.robot_session as robot_session

ROOT = Path(__file__).resolve().parents[2]


class LiveEntrypointTests(unittest.TestCase):
    def test_dry_run_cannot_start_hardware_and_cleans_private_config(self):
        config_paths = []
        def fake_call(command):
            self.assertIn("--dry-run", command)
            self.assertIn("--home-on-stop", command)
            path = Path(command[command.index("--infer-params") + 1][1:])
            config_paths.append(path)
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)
            config = json.loads(path.read_text())
            self.assertEqual(config["async_params"]["api_key"], "OFFLINE_PLACEHOLDER")
            self.assertEqual(config["async_params"]["bright2_manual"]["execute_steps"], 8)
            return 0
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "manual-sync.example.json").write_bytes((ROOT / "bright2/adapters/wallx/config/manual-sync.example.json").read_bytes())
            with patch.object(robot_session, "overlay_root", return_value=root), \
                 patch.object(robot_session.subprocess, "call", side_effect=fake_call), \
                 patch.object(robot_session, "verify_running") as verify:
                self.assertEqual(robot_session.main(["--dry-run"]), 0)
                verify.assert_not_called()
        self.assertFalse(config_paths[0].exists())

    def test_live_session_refuses_unadapted_node_before_key_or_launcher(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "manual-sync.example.json").write_bytes((ROOT / "bright2/adapters/wallx/config/manual-sync.example.json").read_bytes())
            settings = root / "settings.json"
            settings.write_text(json.dumps({"api_key": "FAKE_TEST_KEY"}))
            with patch.object(robot_session, "overlay_root", return_value=root), \
                 patch.object(robot_session.sys.stdin, "isatty", return_value=True), \
                 patch.object(robot_session, "verify_running", side_effect=RuntimeError("unadapted")), \
                 patch.object(robot_session.subprocess, "Popen") as popen:
                with self.assertRaisesRegex(RuntimeError, "unadapted"):
                    robot_session.main(["--settings", str(settings)])
                popen.assert_not_called()

    def test_running_marker_checks_pid_generation_and_overlay(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            marker = root / "node.json"
            data = {"pid": os.getpid(), "start": live_node.process_start(os.getpid()), "overlay": str(root)}
            with patch.object(live_node, "MARKER", marker), patch.object(live_node, "overlay_root", return_value=root):
                marker.write_text(json.dumps(data))
                self.assertEqual(live_node.verify_running(), data)
                marker.write_text(json.dumps(dict(data, start="stale")))
                with self.assertRaisesRegex(RuntimeError, "stale"):
                    live_node.verify_running()
                marker.write_text(json.dumps(dict(data, overlay="/wrong/overlay")))
                with self.assertRaisesRegex(RuntimeError, "another overlay"):
                    live_node.verify_running()

    def test_node_entrypoint_marks_loaded_overlay_and_cleans_on_exit(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            marker = root / "node.json"
            def fake_vendor_entry(*args, **kwargs):
                self.assertTrue(marker.exists())
                self.assertEqual(live_node.verify_running()["pid"], os.getpid())
                self.assertEqual(marker.stat().st_mode & 0o777, 0o600)
            with patch.object(live_node, "MARKER", marker), \
                 patch.object(live_node, "overlay_root", return_value=root), \
                 patch.object(live_node, "probe_import") as probe, \
                 patch.object(live_node.runpy, "run_path", side_effect=fake_vendor_entry):
                live_node.main("/fake/vendor_entry")
                probe.assert_called_once()
                self.assertFalse(marker.exists())


if __name__ == "__main__":
    unittest.main()
