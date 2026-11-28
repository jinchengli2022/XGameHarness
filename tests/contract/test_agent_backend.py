from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from unittest.mock import patch

import numpy as np

from bright2.adapters.ex001.context import RosBackend
from bright2.contracts import CapabilityError
from experiments.aruco_reach import ARM_NAMES
from experiments.aruco_reach import HOME_BODY
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from tests.unit.test_posebridge import response
from tests.unit.test_posebridge import solution


class BackendTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.backend = RosBackend.__new__(RosBackend)
        self.backend.work = Path(self.temp.name)
        self.backend.solution = solution()
        self.backend.calibration_id = 'a' * 64
        self.backend.check_calibration = Mock()
        self.state = dict.fromkeys(ARM_NAMES, 0.)
        self.state.update(HOME_BODY)
        self.backend.current = Mock(return_value=self.state)
        self.backend.robot = SimpleNamespace(spin=Mock(), check_body=Mock(return_value=self.state),
            check_idle=Mock(), stop_home=Mock(return_value=[]), active=False, enable_test=Mock(), close=Mock())
        self.backend.gripper = SimpleNamespace(pending=False, stop=Mock(), cleanup=Mock(return_value={}))
        self.backend.enabled = False
        self.backend.load_may_be_held = False
        self.backend.observation = None
        self.backend.refresh_state = Mock()

    def test_frame_roundtrip_and_reject_calibration_or_body_mismatch(self):
        def transform(source, target, point):
            return self.backend.read('frames.transform', {'from_frame': source, 'to_frame': target,
                'point_m': point, 'calibration_id': 'a' * 64})['point_m']
        initial = [.13, -.04, .6]
        actual = transform('left_neutral', 'head_camera', transform('head_camera', 'left_neutral', initial))
        np.testing.assert_allclose(actual, initial, atol=1e-12)
        with self.assertRaisesRegex(CapabilityError, 'calibration_id'):
            self.backend.read('frames.transform', {'from_frame': 'head_camera', 'to_frame': 'left_neutral',
                'point_m': initial, 'calibration_id': 'b' * 64})
        self.state['lift_joint'] += .01
        with self.assertRaisesRegex(CapabilityError, 'lift='):
            transform('head_camera', 'left_neutral', initial)

    def context(self, **changes):
        return dict({'initial': self.state.copy(), 'expires': time.monotonic() + 30,
            'initial_stamp': 11., 'object': 'white_die', 'require_depth': True,
            'settings': dict(DEFAULT_POSEBRIDGE), 'token': 'o-test'}, **changes)

    def test_perception_rejects_missing_depth_expiry_and_wrong_identity(self):
        white = dict(response(), object='白色大骰子')
        with self.assertRaisesRegex(CapabilityError, 'Depth-supported'):
            self.backend.finish_observation(self.context(), white)
        with self.assertRaisesRegex(CapabilityError, 'new observation'):
            self.backend.finish_observation(self.context(expires=0), white)
        with self.assertRaises(ValueError):
            self.backend.finish_observation(self.context(), response())

    def test_verified_white_pose_has_no_implicit_grasp_or_pip_result(self):
        white = dict(response(), object='白色大骰子', pose_validation={'status': 'accepted'})
        self.backend.robot.messages = {}
        with patch('bright2.adapters.ex001.observation.match_capture', return_value={}), \
             patch('bright2.adapters.ex001.observation.check_age', return_value=.5):
            result = self.backend.finish_observation(self.context(), white)
        self.assertTrue(result['depth_verified'])
        self.assertFalse(result['motion_authorized'])
        self.assertEqual(result['target']['status'], 'not_configured')
        self.assertNotIn('pips', result)
        self.assertTrue((self.backend.work / 'observations/o-test/pose.json').is_file())

    def test_readonly_stop_does_not_switch_mode_or_cleanup_gripper(self):
        stopped = self.backend.stop()
        self.assertTrue(stopped['idle_confirmed'])
        self.assertFalse(stopped['control_changed'])
        self.backend.robot.stop_home.assert_not_called()
        self.backend.gripper.cleanup.assert_not_called()
        self.backend.robot.check_idle.side_effect = RuntimeError('another controller')
        self.assertFalse(self.backend.stop()['idle_confirmed'])
        self.backend.robot.stop_home.assert_not_called()

    def test_motion_stop_preserves_gripper_and_reports_unconfirmed_idle(self):
        self.backend.enabled = True
        self.backend.gripper.pending = True
        stopped = self.backend.stop()
        self.assertFalse(stopped['load_hold_confirmed'])
        self.backend.gripper.stop.assert_called_once()
        self.backend.gripper.cleanup.assert_not_called()
        self.backend.robot.stop_home.return_value = ['idle timeout']
        with self.assertRaisesRegex(RuntimeError, 'idle timeout'):
            self.backend.stop()

    def test_failed_close_command_keeps_possible_load_and_blocks_session_close(self):
        self.backend.enable = Mock()
        self.backend.gripper.execute = Mock(side_effect=RuntimeError('lost feedback'))
        with self.assertRaises(RuntimeError):
            self.backend.gripper_command({'command': 'close'})
        self.assertTrue(self.backend.load_may_be_held)
        with self.assertRaises(CapabilityError):
            self.backend.close()
        self.backend.gripper.cleanup.assert_not_called()

    def test_task_record_write_failure_cannot_prevent_hardware_stop(self):
        self.backend.enabled = True
        self.backend.case1 = {'state': 'executing'}
        with patch('bright2.capabilities.task.save', side_effect=OSError('disk full')):
            stopped = self.backend.stop()
        self.backend.robot.stop_home.assert_called_once()
        self.assertTrue(stopped['idle_confirmed'])
        self.assertEqual(stopped['task_persistence_error'], 'OSError')
        self.assertEqual(self.backend.case1['state'], 'blocked')

    def test_next_motion_reenables_after_home_even_if_session_enabled_before(self):
        self.backend.enabled = True
        self.backend.enable(self.state)
        self.backend.robot.enable_test.assert_called_once()
        self.assertTrue(self.backend.robot.active)
        self.backend.enable(self.state)
        self.backend.robot.enable_test.assert_called_once()


if __name__ == '__main__': unittest.main()
