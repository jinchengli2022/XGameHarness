import math
import types
import unittest
from unittest.mock import patch
import numpy as np
from scipy.interpolate import BPoly

from bright2.core.kinematics import ArmKinematics
from experiments.aruco_reach import ARM_NAMES
from experiments.shake.wrist_shake import wave
from experiments.shake.wrist_shake import build
from experiments.shake.wrist_shake import verify_sweep
from experiments.shake.wrist_shake import assess
from experiments.shake.wrist_shake import WristRobot
from experiments.shake.wrist_shake import horizontal_geometry
from tests.unit.test_aruco_reach import urdf
from tests.unit.test_aruco_reach import Trajectory
from tests.unit.test_aruco_reach import Point


class WristShakeTests(unittest.TestCase):
    def test_explicit_budgets_and_manufacturer_limits(self):
        self.models['left'].velocity[4] = 6.77
        *_, maxed = build(self.start, self.models, 'left', 7., 1.5, 3, self.limits,
                          max_velocity=1.2, max_acceleration=6.77)
        *_, high_velocity = build(self.start, self.models, 'left', 7., 1.5, 3, self.limits,
                                  max_velocity=6.77, max_acceleration=6.77)
        self.assertEqual(maxed['limiting_constraint'], 'acceleration')
        self.assertAlmostEqual(maxed['actual_cruise_frequency_hz'], high_velocity['actual_cruise_frequency_hz'])
        self.assertGreater(maxed['actual_cruise_frequency_hz'], 1.12)
        self.assertLess(maxed['actual_cruise_frequency_hz'], 1.14)
        for kwargs in ({'max_velocity': 6.78}, {'max_acceleration': 6.78},
                       {'max_velocity': float('nan')}, {'max_acceleration': 0.}):
            with self.assertRaises(ValueError):
                build(self.start, self.models, 'left', 7., 1.5, 3, self.limits, **kwargs)
        self.models['left'].velocity[4] = .5
        with self.assertRaisesRegex(ValueError, 'manufacturer/URDF'):
            build(self.start, self.models, 'left', 7., 1.5, 3, self.limits, max_velocity=.6)

    def test_invalid_manufacturer_limits_cannot_hide_behind_local_cap(self):
        for field in ('max_velocity', 'max_acceleration'):
            with self.subTest(field=field):
                limits = {k: dict(v) for k, v in self.limits.items()}
                limits['left_arm_joint5'][field] = float('nan')
                with self.assertRaises(ValueError):
                    build(self.start, self.models, 'left', 7., 1.2, 3, limits)

    def test_smaller_stroke_increases_cadence_without_raising_limits(self):
        self.models['left'].velocity[4] = 6.77
        *_, baseline = build(self.start, self.models, 'left', 10., 1., 3, self.limits)
        t, q, v, a, smaller = build(self.start, self.models, 'left', 7., 1.2, 3, self.limits)
        curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
        grid = np.linspace(t[0], t[-1], 4001)
        self.assertGreater(smaller['actual_cruise_frequency_hz'], baseline['actual_cruise_frequency_hz']*1.18)
        self.assertEqual(smaller['acceleration_limit_rad_s2'], baseline['acceleration_limit_rad_s2'])
        self.assertLessEqual(max(abs(curve(grid)[:, 4])), math.radians(7.) + 1e-8)
        self.assertLessEqual(max(abs(curve.derivative(2)(grid)[:, 4])), 6.5/1.1 + 1e-8)
        np.testing.assert_equal(np.delete(q, 4, axis=1), 0.)

    def test_faster_wrist_retains_manufacturer_acceleration_cap(self):
        self.models['left'].velocity[4] = 6.77
        with patch('bright2.core.motion.shake.WRIST_ACCELERATION_LIMIT', 5.):
            *_, old = build(self.start, self.models, 'left', 10., 1., 3, self.limits)
        *_, faster = build(self.start, self.models, 'left', 10., 1., 3, self.limits)
        self.assertGreater(faster['actual_cruise_frequency_hz'], old['actual_cruise_frequency_hz']*1.1)
        self.assertLessEqual(faster['acceleration_bound_rad_s2'], 6.5/1.1 + 1e-10)
        self.limits['left_arm_joint5']['max_acceleration'] = 5.
        *_, capped = build(self.start, self.models, 'left', 10., 1., 3, self.limits)
        self.assertAlmostEqual(capped['actual_cruise_frequency_hz'], old['actual_cruise_frequency_hz'])

    def test_horizontal_check_uses_rotated_axis_not_joint_name(self):
        kin = types.SimpleNamespace(chain=[(np.eye(4), np.array([0., 0., 1.]), 4)])
        result = horizontal_geometry(kin, np.eye(4), np.zeros(6))
        self.assertAlmostEqual(result['axis_tilt_from_base_vertical_deg'], 0.)
        from scipy.spatial.transform import Rotation
        tilted = np.eye(4); tilted[:3, :3] = Rotation.from_euler('x', 20, degrees=True).as_matrix()
        with self.assertRaisesRegex(ValueError, 'not a horizontal'):
            horizontal_geometry(kin, tilted, np.zeros(6))

    def setUp(self):
        self.models = {s: ArmKinematics(urdf(s), s) for s in ('left', 'right')}
        self.start = dict.fromkeys(ARM_NAMES, 0.)
        self.limits = {s+'_arm_joint5': {'has_velocity_limits': True, 'has_acceleration_limits': True,
                                      'max_velocity': 6.77, 'max_acceleration': 6.77} for s in ('left', 'right')}

    def test_widened_axis_tilt_accepts_current_posture_but_keeps_upper_bound(self):
        kin = types.SimpleNamespace(chain=[(np.eye(4), np.array([0., 0., 1.]), 4)])
        from scipy.spatial.transform import Rotation
        for degrees in (6.54, 6.57, 10., 10.01):
            base = np.eye(4); base[:3, :3] = Rotation.from_euler('x', degrees, degrees=True).as_matrix()
            if degrees <= 10:
                result = horizontal_geometry(kin, base, np.zeros(6))
                self.assertAlmostEqual(result['axis_tilt_from_base_vertical_deg'], degrees)
                self.assertEqual(result['axis_tilt_limit_deg'], 10.)
            else:
                with self.assertRaisesRegex(ValueError, 'limit 10'):
                    horizontal_geometry(kin, base, np.zeros(6))
            with self.assertRaises(ValueError):
                horizontal_geometry(kin, base, np.zeros(6), max_tilt_deg=5.)

    def test_phase_ramp_derivatives_rest_endpoints_and_moving_reversals(self):
        t, q, v, a = wave(math.radians(10), 1., 3, dt=.001)
        np.testing.assert_equal(q[[0, -1]], 0.)
        np.testing.assert_equal(v[[0, -1]], 0.)
        np.testing.assert_equal(a[[0, -1]], 0.)
        np.testing.assert_allclose(np.gradient(q, t)[2:-2], v[2:-2], atol=1e-5)
        np.testing.assert_allclose(np.gradient(v, t)[2:-2], a[2:-2], atol=1e-4)
        peak = np.argmin(abs(t-1.25))
        self.assertAlmostEqual(abs(q[peak]), math.radians(10), places=8)
        self.assertGreater(abs(a[peak]), 6.)

    def test_only_joint_five_moves_and_continuous_bounds_respect_all_limits(self):
        self.limits['left_arm_joint5']['max_acceleration'] = 2.
        t, q, v, a, info = build(self.start, self.models, 'left', 10., 1., 3, self.limits)
        for array in (q, v, a): np.testing.assert_equal(np.delete(array, 4, axis=1), 0.)
        curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
        grid = np.linspace(t[0], t[-1], 4001)
        self.assertLessEqual(max(abs(curve.derivative()(grid)[:, 4])), 1.)  # synthetic URDF speed
        self.assertLessEqual(max(abs(curve.derivative(2)(grid)[:, 4])), 2.)
        self.assertLess(info['actual_cruise_frequency_hz'], 1.)
        self.assertAlmostEqual(t[-1], info['duration_s'])

    def test_invalid_input_and_joint_bound_rejected(self):
        for amp, freq, cycles in ((0, 1, 3), (.1, float('nan'), 3), (.1, 1, 1), (.1, 1, 20)):
            with self.assertRaises(ValueError): wave(amp, freq, cycles)
        self.start['left_arm_joint5'] = 1.3
        with self.assertRaisesRegex(ValueError, 'position limits'):
            build(self.start, self.models, 'left', 10, 1, 3, self.limits)

    def test_sweep_rejects_movement_of_other_joints(self):
        class Planner:
            extra = 0.
            def plan(self, group, start, goal):
                result = Trajectory(); result.joint_names = ['left_arm_joint1', 'left_arm_joint5']
                for pos in (start['left_arm_joint5'], goal['left_arm_joint5']):
                    point = Point(); point.positions = [self.extra, pos]; result.points.append(point)
                return result
        planner = Planner(); verify_sweep(planner, self.start, 'left', .1)
        planner.extra = .001
        with self.assertRaisesRegex(ValueError, 'other joints'):
            verify_sweep(planner, self.start, 'left', .1)

    def test_feedback_counts_full_positive_negative_cycles(self):
        samples = []
        for value in [0, 8, -8, 0]*3:
            q = [0.]*12; q[4] = math.radians(value); samples.append({'joints': q})
        result = assess(samples, self.start, 'left', 10)
        self.assertEqual(result['observed_cycles'], 3)
        self.assertEqual(result['max_other_joint_drift_rad'], 0.)
        result = assess([{'joints': [0.]*12}]*10, self.start, 'left', 10)
        self.assertEqual(result['observed_cycles'], 0)

    def test_nonwrist_drift_is_checked_during_execution(self):
        robot = WristRobot.__new__(WristRobot)
        robot.record_motion = True; robot.fixed_arm_joints = {'left_arm_joint1': 0.}
        with patch('experiments.shake.wrist_shake.ReciprocatingRobot.check_body', return_value={'left_arm_joint1': .016}):
            with self.assertRaisesRegex(RuntimeError, 'non-wrist'): robot.check_body()


if __name__ == '__main__': unittest.main()
