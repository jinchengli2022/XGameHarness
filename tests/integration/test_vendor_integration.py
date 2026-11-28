"""Reviewed vendor lifecycle with mocked I/O; never connects to ROS."""
import ast
import hashlib
import os
from pathlib import Path
from types import SimpleNamespace
from typing import Any
import unittest
from bright2.adapters.ex001.vendor import VENDOR_SHA

VENDOR = os.environ.get('BRIGHT2_VENDOR_ROOT')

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

@unittest.skipUnless(VENDOR, 'set BRIGHT2_VENDOR_ROOT for real vendor-function checks')
class VendorIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vendor = Path(VENDOR)
        actual = hashlib.sha256((cls.vendor / 'scripts/infer_session.py').read_bytes()).hexdigest()
        if actual != VENDOR_SHA:
            raise AssertionError('unreviewed vendor homing source')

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
