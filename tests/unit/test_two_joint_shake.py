import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import numpy as np
from scipy.interpolate import BPoly

from bright2.core.kinematics import ArmKinematics
from experiments.aruco_reach import ARM_NAMES
from experiments.shake.two_joint_shake import make_profile
from experiments.shake.two_joint_shake import verify_sweep
from experiments.shake.two_joint_shake import assess
from experiments.shake.two_joint_shake import complete
from experiments.shake.two_joint_shake import CoupledRobot
from experiments.shake.two_joint_shake import run
from experiments.shake.two_joint_shake import delay_joint1
from experiments.shake.two_joint_shake import verify_compensated_path
from tests.unit.test_aruco_reach import urdf
from tests.unit.test_aruco_reach import Trajectory
from tests.unit.test_aruco_reach import Point


class TwoJointTests(unittest.TestCase):
    def setUp(self):
        self.start = dict.fromkeys(ARM_NAMES, 0.)
        self.models = {s: ArmKinematics(urdf(s), s) for s in ('left', 'right')}
        self.limits = {f'left_arm_joint{i}': {'has_velocity_limits': True, 'has_acceleration_limits': True,
                       'max_velocity': 6.77, 'max_acceleration': 4.188 if i == 1 else 6.77} for i in (1, 5)}

    def test_single_timeline_preserves_ratio_and_limits_between_waypoints(self):
        self.limits['left_arm_joint1']['max_acceleration'] = .5
        t, q, v, a, info = make_profile(self.start, self.models, np.eye(4), 'left', self.limits)
        curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
        grid = np.linspace(t[0], t[-1], 4001)
        for order in (0, 1, 2):
            values = curve(grid, nu=order)
            np.testing.assert_allclose(values[:, 0]/3, values[:, 4]/5, atol=1e-12)
            np.testing.assert_equal(np.delete(values, [0, 4], axis=1), 0.)
        self.assertLessEqual(max(abs(curve(grid, nu=2)[:, 0])), .5/1.1+1e-10)
        self.assertLessEqual(max(abs(curve(grid, nu=1)[:, 4])), 1./1.1+1e-10)
        self.assertLessEqual(info['sampled_tcp_peak_m_s'], .4/1.1+1e-10)
        self.assertLess(info['actual_cruise_frequency_hz'], 1.3)
        np.testing.assert_allclose(q[[0,-1]], 0, atol=1e-12)
        np.testing.assert_allclose(v[[0,-1]], 0, atol=1e-12)
        np.testing.assert_allclose(a[[0,-1]], 0, atol=1e-12)

    def test_joint_limits_and_invalid_manufacturer_values_rejected(self):
        self.start['left_arm_joint5'] = 1.39
        with self.assertRaisesRegex(ValueError, 'limits'):
            make_profile(self.start, self.models, np.eye(4), 'left', self.limits)
        self.start['left_arm_joint5'] = 0
        self.limits['left_arm_joint1']['max_acceleration'] = float('nan')
        with self.assertRaises(ValueError): make_profile(self.start, self.models, np.eye(4), 'left', self.limits)

    def test_compensation_preserves_waveform_and_smooth_holds(self):
        profile = make_profile(self.start, self.models, np.eye(4), 'left', self.limits)
        t, q, v, a, info = profile
        original = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
        shifted = delay_joint1(profile, self.models, np.eye(4), 'left', .028)
        ts, qs, vs, acs, metrics = shifted
        actual = BPoly.from_derivatives(ts, np.stack((qs, vs, acs), axis=1))
        grid = np.linspace(ts[0], ts[-1], 3001)
        for order in (0, 1, 2):
            expected = original(np.clip(grid, t[0], t[-1]), nu=order)
            if order: expected[grid > t[-1]] = 0
            expected[:,0] = original(np.clip(grid-.028, t[0], t[-1]), nu=order)[:,0]
            if order: expected[(grid-.028 < t[0]) | (grid-.028 > t[-1]),0] = 0
            np.testing.assert_allclose(actual(grid, nu=order), expected, atol=1e-8)
        np.testing.assert_allclose(qs[[0,-1]], 0, atol=1e-12)
        np.testing.assert_allclose(vs[[0,-1]], 0, atol=1e-12)
        np.testing.assert_allclose(acs[[0,-1]], 0, atol=1e-12)
        self.assertEqual(metrics['actual_cruise_frequency_hz'], info['actual_cruise_frequency_hz'])
        self.assertAlmostEqual(metrics['duration_s']-info['duration_s'], .028)
        for invalid in (-.001, .041, float('nan')):
            with self.assertRaises(ValueError): delay_joint1(profile, self.models, np.eye(4), 'left', invalid)

    def test_compensated_path_checks_changed_geometry(self):
        profile = delay_joint1(make_profile(self.start, self.models, np.eye(4), 'left', self.limits),
                               self.models, np.eye(4), 'left', .028)
        class Planner:
            detour = 0.; calls = 0
            def plan(self, group, start, goal):
                self.calls += 1
                path = Trajectory(); path.joint_names = list(ARM_NAMES)
                for fraction in (0, .5, 1):
                    point = Point()
                    point.positions = [start[n]+fraction*(goal.get(n,start[n])-start[n]) for n in ARM_NAMES]
                    if fraction == .5: point.positions[4] += self.detour
                    path.points.append(point)
                return path
        robot = Planner()
        result = verify_compensated_path(robot, self.start, 'left', profile)
        self.assertGreaterEqual(result['checked_edges'], 190)
        self.assertEqual(robot.calls, result['checked_edges'])
        robot.detour = .01
        with self.assertRaisesRegex(ValueError, 'detoured'):
            verify_compensated_path(robot, self.start, 'left', profile)

    def test_planner_must_validate_coupled_line_not_only_endpoints(self):
        class Planner:
            detour = 0.; held = 0.
            def plan(self, group, start, goal):
                path = Trajectory(); path.joint_names = ['left_arm_joint1','left_arm_joint5','left_arm_joint2']
                for fraction in (0, .5, 1):
                    p = Point();p.positions = [start[n]+fraction*(goal[n]-start[n]) for n in path.joint_names[:2]] + [self.held]
                    if fraction == .5: p.positions[0] += self.detour
                    path.points.append(p)
                return path
        robot = Planner(); verify_sweep(robot, self.start, 'left')
        robot.detour = .001
        with self.assertRaisesRegex(ValueError, 'synchronized'): verify_sweep(robot, self.start, 'left')
        robot.detour = 0.;robot.held = .001
        with self.assertRaisesRegex(ValueError, 'held joint'): verify_sweep(robot, self.start, 'left')

    def test_feedback_requires_both_cycles_ratio_and_rest(self):
        samples = []
        for x in [0,1,-1,0]*3:
            q = [0.]*12;q[0] = math.radians(3*x);q[4] = math.radians(5*x)
            samples.append({'joints':q})
        feedback = assess(samples, self.start, 'left')
        self.assertTrue(complete(feedback, 'left', 3))
        for sample in samples: sample['joints'][0] = 0
        self.assertFalse(complete(assess(samples, self.start, 'left'), 'left', 3))

    def test_runtime_desynchronization_stops_after_bounded_interval(self):
        robot = CoupledRobot.__new__(CoupledRobot); robot.record_motion = True
        robot.coupled_reference = ('left', self.start); robot.sync_bad_since = None
        moved = dict(self.start); moved['left_arm_joint1'] = math.radians(3)
        with patch('experiments.shake.two_joint_shake.WristRobot.check_body', return_value=moved), \
                patch('experiments.shake.two_joint_shake.time.monotonic', side_effect=[1.,1.,1.11]):
            robot.check_body()
            with self.assertRaisesRegex(RuntimeError, 'synchronization'): robot.check_body()

    def test_preview_and_failed_execution_lifecycle(self):
        for execute in (False, True):
            calls = []; start = self.start
            class Robot:
                body_hold = {}; motion_samples = []
                def description(self): return '<robot/>'
                def verify_execution_interfaces(self): calls.append('verify')
                def spin(self): pass
                def check_body(self): return start
                def enable_test(self): calls.append('enable')
                def execute(self, *args): calls.append('execute'); raise RuntimeError('tracking failure')
                def idle(self): calls.append('idle')
                def close(self): calls.append('close')
            modules = {n: types.ModuleType(n) for n in ('yaml','rosidl_runtime_py','rosidl_runtime_py.convert')}
            modules['yaml'].safe_load = lambda _: {'joint_limits':{}}
            modules['rosidl_runtime_py.convert'].message_to_ordereddict = lambda _: {}
            info = {'motion':{'actual_cruise_frequency_hz':1.2,'duration_s':3.5,
                             'sampled_tcp_peak_m_s':.3,'limiting_constraint':'tcp'},'geometry':{}}
            with tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp); solution = root/'solution.json'; limits = root/'limits.yaml'
                solution.write_text(json.dumps({'status':'static_camera_pairs_candidate','reference_snapshot':{'source_sha256':{}}}))
                limits.write_text('{}')
                args = types.SimpleNamespace(solution=solution,joint_limits=limits,output=root/'result',arm='left',
                                             frequency_hz=1.3,cycles=3,execute=execute)
                with patch.dict(sys.modules, modules), patch('experiments.shake.two_joint_shake.CoupledRobot', Robot), \
                        patch('experiments.shake.two_joint_shake.prepare', return_value=(Trajectory(), start, info)):
                    result = run(args)
                report = json.loads((args.output/'two_joint_shake.json').read_text())
            self.assertEqual(calls, ['verify','enable','execute','idle','close'] if execute else ['verify','close'])
            self.assertEqual(result, 1 if execute else 0)
            self.assertEqual(report['status'], 'failed' if execute else 'preview_ready')
            if execute: self.assertTrue(report['cleanup_idle_confirmed'])


if __name__ == '__main__': unittest.main()
