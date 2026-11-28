import math
from pathlib import Path
import types
import unittest
from unittest.mock import patch

import numpy as np

import tools.dev.keyboard as kb
import bright2.core.motion.orientation as orient
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.frames import pose_from_xyzrpy
from tests.unit.test_robot_motion import urdf


class TargetOrientationTests(unittest.TestCase):
    def scene(self):
        # Six independent coordinates isolate pose semantics from a particular
        # arm's workspace. Real EX001 geometry is checked with read-only previews.
        class CartesianKin:
            names = ARM_NAMES[:6]
            zero = np.eye(4)
            lower = np.full(6, -3.); upper = np.full(6, 3.)
            chain = [(np.eye(4), np.array([0., 0., 1.]), 4)]
            def fk(self, q): return pose_from_xyzrpy(q)
        kin = CartesianKin()
        tcp = pose_from_xyzrpy([.07, .03, -.02, .1, .2, -.3])
        base = pose_from_xyzrpy([.3, -.2, .5, 0., 0., .4])
        seed = np.array([.25, -.1, .2, .4, -.3, .2])
        point = np.array([.55, .15, .35])
        state = dict.fromkeys(ARM_NAMES, 0.); state.update(zip(kin.names, seed))
        return kin, tcp, base, point, state

    def test_auto_changes_orientation_and_preserves_tcp_point_with_wrist_margin(self):
        kin, tcp, base, point, state = self.scene()
        goal, info = kb.make_absolute_goal({'left': (kin, tcp)}, base, state, point)
        q = np.array([goal[n] for n in kin.names]); actual = base @ kin.fk(q) @ tcp
        target = np.array(info['target_tcp_base'])
        self.assertEqual(set(goal), set(ARM_NAMES[:6]))
        self.assertEqual(info['orientation_policy'], 'auto')
        self.assertGreater(info['orientation_change_deg'], 10.)
        np.testing.assert_allclose(target[:3, 3], (base @ kin.zero @ np.r_[point, 1.])[:3], atol=1e-12)
        self.assertLess(np.linalg.norm(actual[:3, 3]-target[:3, 3]), .001)
        self.assertLess(np.linalg.norm(target[:3, :3]-actual[:3, :3]), .001)
        gripper_rotation = target[:3, :3] @ tcp[:3, :3].T
        direction = target[:2, 3]-np.array(info['start_tcp_base'])[:2, 3]
        np.testing.assert_allclose(gripper_rotation[:, 0], np.r_[direction/np.linalg.norm(direction), 0.], atol=1e-12)
        np.testing.assert_allclose(gripper_rotation[:, 2], [0., 0., 1.], atol=1e-12)
        self.assertLessEqual(info['ik']['axis_tilt_deg'], 5.)
        self.assertTrue(np.all(q >= kin.lower+orient.JOINT_MARGIN_RAD-1e-8))
        self.assertTrue(np.all(q <= kin.upper-orient.JOINT_MARGIN_RAD+1e-8))
        self.assertGreaterEqual(q[4]-math.radians(7), kin.lower[4]+orient.JOINT_MARGIN_RAD-1e-8)
        self.assertLessEqual(q[4]+math.radians(7), kin.upper[4]-orient.JOINT_MARGIN_RAD+1e-8)

    def test_arrival_uses_selected_orientation_instead_of_start_orientation(self):
        kin, tcp, base, point, state = self.scene(); models = {'left': (kin, tcp)}
        goal, info = kb.make_absolute_goal(models, base, state, point)
        reached = dict(state, **goal)
        robot = types.SimpleNamespace(spin=lambda: None, check_body=lambda: reached)
        ticks = iter([0., .01, .02, .10, .11, .25, .26])
        with patch.object(kb.time, 'monotonic', side_effect=lambda: next(ticks)):
            result = kb.wait_arrival(robot, models, base, goal, info, 5, 1)
        self.assertLess(result['orientation_error_deg'], .01)
        self.assertEqual(result['arrival']['limits']['orientation_error_deg'], 3.)
        self.assertLessEqual(result['axis_tilt_deg'], info['arrival_axis_tilt_limit_deg'])

    def test_unreachable_target_and_insufficient_swing_range_reject(self):
        kin, tcp, base, point, state = self.scene(); seed = np.array([state[n] for n in kin.names])
        with self.assertRaisesRegex(ValueError, '水平连线朝向无合格逆解'):
            orient.solve(kin, tcp, base, [10., 10., 10.], seed, 7.)
        kin.lower[4] = -.1; kin.upper[4] = .1
        with self.assertRaisesRegex(ValueError, '余量'):
            orient.solve(kin, tcp, base, point, seed, 7.)

    def test_invalid_policy_or_values_cannot_fall_back_to_a_motion(self):
        kin, tcp, base, point, state = self.scene()
        with self.assertRaises(ValueError):
            kb.make_absolute_goal({'left': (kin, tcp)}, base, state, point, orientation='typo')
        with self.assertRaises(ValueError):
            orient.solve(kin, tcp, base, [float('nan'), 0, 0], np.zeros(6), 7.)

    def test_heading_quadrants_height_independence_and_rotated_tcp(self):
        tcp = pose_from_xyzrpy([.2, 0., 0., .4, -.2, .3])
        start = pose_from_xyzrpy([1., 2., 3., .7, .3, -.4])
        for xy in ((2., 3.), (0., 3.), (0., 1.), (2., 1.)):
            low, info = orient.horizontal_target(start, [*xy, -1.], tcp)
            high, _ = orient.horizontal_target(start, [*xy, 8.], tcp)
            np.testing.assert_allclose(low[:3, :3], high[:3, :3])
            self.assertEqual(low[2, 3], -1.)
            direction = np.array(xy)-start[:2, 3]; direction /= np.linalg.norm(direction)
            tool = low[:3, :3] @ tcp[:3, :3].T
            np.testing.assert_allclose(tool[:, 0], np.r_[direction, 0.], atol=1e-12)
            np.testing.assert_allclose(tool[:, 2], [0., 0., 1.], atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(low[:3, :3]), 1.)

    def test_short_horizontal_distance_rejects_and_start_changes_heading(self):
        for point in ([0., 0., 1.], [.0009, 0., 3.]):
            with self.assertRaisesRegex(ValueError, '水平距离不足'):
                orient.horizontal_target(np.eye(4), point, np.eye(4))
        first, _ = orient.horizontal_target(np.eye(4), [1., 1., 0.], np.eye(4))
        second, _ = orient.horizontal_target(pose_from_xyzrpy([0., 2., 0., 0., 0., 0.]), [1., 1., 0.], np.eye(4))
        self.assertGreater(first[1, 0], 0.); self.assertLess(second[1, 0], 0.)

    def test_ex001_model_reaches_level_forward_heading(self):
        kin = ArmKinematics((Path(__file__).parent.parent/'fixtures/ex001_left_arm.urdf').read_text(), 'left')
        tcp = pose_from_xyzrpy([.21408, 0., -.00593, 0., 0., 0.])
        seed = np.array([0., .5, -1., .5, 0., 0.])
        known_goal = np.array([0., .4, -.8, .4, 0., 0.])
        point = (kin.neutral_pose(known_goal) @ tcp)[:3, 3]
        goal, info = orient.solve(kin, tcp, np.eye(4), point, seed, 7.)
        actual = kin.fk(goal) @ tcp
        self.assertAlmostEqual(info['heading_deg'], 0.)
        self.assertLess(info['position_error_m'], .001)
        self.assertLess(info['orientation_error_deg'], .5)
        np.testing.assert_allclose(actual[:3, :3], np.eye(3), atol=1e-5)
        self.assertLess(info['axis_tilt_deg'], .01)
