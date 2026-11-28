"""Agent sessions rely on controller tracking, without keyboard drift trips."""
from threading import Event
import unittest
from unittest.mock import Mock, patch

from bright2.adapters.ex001.context import SessionRobot
from bright2.adapters.ex001.robot import Robot
from bright2.contracts import Cancelled
from bright2.core.motion.constants import ARM_NAMES, HOME_BODY


class SessionMonitoringTests(unittest.TestCase):
    def setUp(self):
        self.robot = SessionRobot.__new__(SessionRobot)
        self.q = dict.fromkeys(ARM_NAMES, 0.)
        self.q.update(HOME_BODY)
        self.robot.state = Mock(side_effect=lambda: dict(self.q))
        self.robot.body_hold = None
        self.robot.stationary_arm_hold = {ARM_NAMES[-1]: 0.}
        self.robot.fixed_step = None
        self.robot.motion_observer = None
        self.robot.cancel = Event()
        self.robot.stopping = False
        self.robot.guard = True
        self.robot.active = False
        self.robot.check_mode = Mock()
        self.robot.check_idle = Mock(side_effect=RuntimeError('idle changed'))

    def test_hold_drift_is_observed_without_canceling_motion(self):
        self.robot.check_body()
        self.q['lift_joint'] += .002
        self.q['head_pitch_joint'] += .005
        self.q[ARM_NAMES[-1]] += .02
        self.assertEqual(self.robot.check_body(), self.q)
        self.assertAlmostEqual(self.robot.drift_diagnostics['body_delta']['lift_joint'], .002)
        self.assertAlmostEqual(self.robot.drift_diagnostics['inactive_joint_delta_rad'][ARM_NAMES[-1]], .02)

    def test_invalid_feedback_and_path_observer_still_fail(self):
        self.robot.state.side_effect = RuntimeError('stale joint state')
        with self.assertRaisesRegex(RuntimeError, 'stale joint state'):
            self.robot.check_body()
        self.robot.state.side_effect = lambda: dict(self.q)
        self.robot.motion_observer = Mock(side_effect=RuntimeError('held gripper drift'))
        with self.assertRaisesRegex(RuntimeError, 'held gripper drift'):
            self.robot.check_body()

    def test_spin_keeps_active_mode_and_user_cancel_without_idle_guard(self):
        with patch.object(Robot, 'spin') as spin:
            self.robot.spin()
            spin.assert_called_once()
            self.robot.check_idle.assert_not_called()
            self.robot.check_mode.assert_not_called()
            self.robot.active = True
            self.robot.check_mode.side_effect = RuntimeError('controller not ready')
            with self.assertRaisesRegex(RuntimeError, 'controller not ready'):
                self.robot.spin()
            self.robot.cancel.set()
            with self.assertRaises(Cancelled):
                self.robot.spin()
