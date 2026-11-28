from contextlib import redirect_stdout
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import tools.dev.home as home_robot
from bright2.adapters.ex001 import vendor


class HomingTests(unittest.TestCase):
    def test_order_and_failures(self):
        from bright2.adapters.ex001.home_trial import execute_home
        sequence = ["enable", "arms", "idle", "lift", "head", "idle", "verify"]
        for failure in (None, "enable", "arms", "lift", "head", "verify"):
            with self.subTest(failure=failure):
                events = []
                def step(name, *args):
                    events.append(name)
                    if name == failure:
                        raise RuntimeError(name)
                    return {"complete": True}
                robot = SimpleNamespace(
                    enable_test=lambda: step("enable"),
                    execute=lambda *args: step("arms"),
                    idle=lambda: step("idle"),
                    move_lift=lambda: step("lift"),
                    move_head=lambda: step("head"),
                    wait_body=lambda *args: step("verify"))
                stage = dict(trajectory=None, start={}, goal={})
                if failure:
                    with self.assertRaises(RuntimeError):
                        execute_home(robot, stage, lambda _: None)
                    self.assertEqual(events, sequence[:sequence.index(failure) + 1])
                else:
                    self.assertEqual(execute_home(robot, stage, lambda _: None), {"complete": True})
                    self.assertEqual(events, sequence)

    def test_initial_body_can_be_away_from_home_but_must_stay_fixed_during_arms(self):
        from bright2.adapters.ex001.home_trial import HomeRobot
        q = dict(lift_joint=.25, head_pitch_joint=.1, head_yaw_joint=.2)
        robot = HomeRobot.__new__(HomeRobot)
        robot.body_hold = None
        robot.state = lambda: dict(q)
        robot.check_body()
        self.assertEqual(robot.body_hold, q)
        q['lift_joint'] += .01
        with self.assertRaises(RuntimeError):
            robot.check_body()

    def test_body_wait_checks_feedback_drift_and_timeout(self):
        from bright2.adapters.ex001.home_trial import HomeRobot
        from bright2.adapters.ex001.home_trial import HOME_BODY
        from bright2.adapters.ex001.home_trial import ARM_NAMES
        robot = HomeRobot.__new__(HomeRobot)
        now = [0.]
        q = {**HOME_BODY, **dict.fromkeys(ARM_NAMES, 0.)}
        robot.state = lambda: dict(q)
        robot.check_idle = lambda: None
        robot.spin = lambda: now.__setitem__(0, now[0] + .1)
        with patch('bright2.adapters.ex001.home_trial.time.monotonic', side_effect=lambda: now[0]):
            self.assertEqual(robot.wait_body(HOME_BODY, {}, timeout=2), q)
            q['lift_joint'] = .3
            with self.assertRaises(TimeoutError):
                robot.wait_body(HOME_BODY, {}, timeout=1)
            q['left_arm_joint1'] = .1
            with self.assertRaisesRegex(RuntimeError, 'left_arm_joint1'):
                robot.wait_body(HOME_BODY, {}, timeout=1)
            q['left_arm_joint1'] = 0.
            with self.assertRaisesRegex(RuntimeError, 'lift_joint'):
                robot.wait_body({'head_pitch_joint': .24}, {'lift_joint': .4}, timeout=1)

    def test_cleanup_attempts_all_stops_even_when_one_fails(self):
        from bright2.adapters.ex001.home_trial import HomeRobot
        robot = HomeRobot.__new__(HomeRobot)
        robot.head_pending = robot.lift_active = True
        events = []
        robot.state = lambda: dict(head_pitch_joint=.1, head_yaw_joint=.2)
        def head(*args):
            events.append(('head', args))
            raise RuntimeError('head unavailable')
        robot.send_head = head
        robot.switch_lift = lambda enabled: events.append(('lift', enabled))
        robot.idle = lambda: events.append(('idle',))
        errors = robot.stop_home()
        self.assertEqual(events, [('head', (.1, .2)), ('lift', False), ('idle',)])
        self.assertEqual(len(errors), 1)

    def test_preview_and_execution_failure_cleanup(self):
        import sys
        import types
        from unittest.mock import MagicMock
        import bright2.adapters.ex001.home_trial as desktop_home
        convert = types.ModuleType('rosidl_runtime_py.convert')
        convert.message_to_ordereddict = lambda _: {}
        for preview in (True, False):
            with self.subTest(preview=preview), tempfile.TemporaryDirectory() as folder:
                root = Path(folder)
                solution = root / 'solution.json'
                solution.write_text(json.dumps({'status': 'static_camera_pairs_candidate',
                                               'reference_snapshot': {'source_sha256': {}}}))
                args = SimpleNamespace(solution=solution, output=root / 'result', preview=preview)
                robot = MagicMock()
                robot.description.return_value = '<robot/>'
                robot.mode_diagnostics.return_value = {}
                robot.stop_home.return_value = []
                stage = dict(start={}, goal={}, trajectory=object())
                with patch.dict(sys.modules, {'rosidl_runtime_py.convert': convert}), \
                     patch.object(desktop_home, 'HomeRobot', return_value=robot), \
                     patch.object(desktop_home, 'prepare_home', return_value=([stage], None, {})), \
                     patch.object(desktop_home, 'execute_home', side_effect=RuntimeError('arm failed')) as execute, \
                     redirect_stdout(io.StringIO()):
                    self.assertEqual(desktop_home.run(args), 0 if preview else 1)
                result = json.loads((args.output / 'home.json').read_text())
                if preview:
                    execute.assert_not_called()
                    robot.stop_home.assert_not_called()
                    robot.enable_test.assert_not_called()
                    robot.switch.assert_not_called()
                    self.assertFalse(result['executed'])
                else:
                    robot.stop_home.assert_called_once()
                    self.assertEqual(result['error'], 'arm failed')
                robot.close.assert_called_once()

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
            with patch.object(vendor, "GATE", gate), \
                 patch.object(home_robot, "load_vendor") as load, \
                 redirect_stderr(io.StringIO()):
                self.assertEqual(home_robot.main([]), 1)
                load.return_value._Services.assert_not_called()

    def test_vendor_digest_matches_manifest_and_refuses_changed_script(self):
        manifest = json.loads((Path(__file__).resolve().parents[2] / "src/bright2/adapters/ex001/vendor-source-sha256.json").read_text())
        self.assertEqual(vendor.VENDOR_SHA, manifest["files"]["scripts/infer_session.py"])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "changed.py"
            path.write_text('raise AssertionError("must not execute")')
            with self.assertRaisesRegex(RuntimeError, "版本"):
                vendor.load_vendor(path)
