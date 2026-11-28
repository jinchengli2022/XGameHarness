import copy
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import numpy as np
from scipy.interpolate import BPoly

from experiments.shake.reciprocate import repeated
from experiments.shake.reciprocate import arrays
from experiments.shake.reciprocate import base_to_arm
from experiments.shake.reciprocate import inspect_path
from experiments.shake.reciprocate import assess_feedback
from experiments.shake.reciprocate import ARM_NAMES
from experiments.shake.reciprocate import run
from tests.unit.test_aruco_reach import Trajectory
from tests.unit.test_aruco_reach import Point


def source():
    result = Trajectory(); result.joint_names = [str(i) for i in range(12)]
    for t, x, speed, acceleration in ((0, 0, 0, 0), (1, .005, .006, .001), (2, .01, 0, 0)):
        p = Point(); p.time_from_start.sec = t
        p.positions = [x] + [0.] * 11
        p.velocities = [speed] + [0.] * 11
        p.accelerations = [acceleration] + [0.] * 11
        result.points.append(p)
    return result


class ReciprocateTests(unittest.TestCase):
    def exercise_entry(self, execute):
        calls = []; start = dict.fromkeys(ARM_NAMES, 0.)
        class FakeRobot:
            body_hold = {}; motion_samples = []
            def description(self): return '<robot/>'
            def verify_execution_interfaces(self): calls.append('verify')
            def spin(self): pass
            def check_body(self): return start
            def enable_test(self): calls.append('enable')
            def execute(self, *args):
                calls.append('execute'); raise RuntimeError('tracking failed')
            def idle(self): calls.append('idle')
            def close(self): calls.append('close')
        modules = {n: types.ModuleType(n) for n in ('rosidl_runtime_py', 'rosidl_runtime_py.convert')}
        modules['rosidl_runtime_py.convert'].message_to_ordereddict = lambda _: {}
        metrics = {'actual_period_s': 4., 'duration_s': 12.2, 'displacement_base_m': [0, .01, 0]}
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); solution = root/'solution.json'
            solution.write_text(json.dumps({'status': 'static_camera_pairs_candidate', 'reference_snapshot': {'source_sha256': {}}}))
            args = types.SimpleNamespace(solution=solution, output=root/'result', execute=execute,
                stroke_mm=10., period_s=4., cycles=3, arm='left', axis='y')
            with patch.dict(sys.modules, modules), patch('experiments.shake.reciprocate.ReciprocatingRobot', FakeRobot), \
                    patch('experiments.shake.reciprocate.prepare', return_value=(source(), start, metrics)):
                result = run(args)
            report = json.loads((args.output/'reciprocate.json').read_text())
        return calls, result, report

    def test_preview_never_enables_executes_or_switches_mode(self):
        calls, result, report = self.exercise_entry(False)
        self.assertEqual(calls, ['verify', 'close']); self.assertEqual(result, 0)
        self.assertFalse(report['executed']); self.assertEqual(report['status'], 'preview_ready')

    def test_failed_execution_requests_idle_and_does_not_report_success(self):
        calls, result, report = self.exercise_entry(True)
        self.assertEqual(calls, ['verify', 'enable', 'execute', 'idle', 'close'])
        self.assertEqual(result, 1); self.assertEqual(report['status'], 'failed')
        self.assertTrue(report['cleanup_idle_confirmed'])

    def test_feedback_counts_real_excursions_not_just_final_arrival(self):
        class LinearKin:
            def fk(self, q):
                pose = np.eye(4); pose[0, 3] = q[0]; return pose
        start = dict.fromkeys(ARM_NAMES, 0.)
        for progress, expected in (([0, .008, .001]*3, 3), ([0]*10, 0), ([0, .005, 0], 0)):
            samples = [{'joints': [p]+[0.]*11} for p in progress]
            result = assess_feedback(samples, start, LinearKin(), np.eye(4), np.eye(4), 'left', np.array([.01, 0, 0]))
            self.assertEqual(result['observed_cycles'], expected)

    def test_reversal_is_same_path_with_correct_derivatives_and_no_dwell(self):
        original = source(); untouched = copy.deepcopy(original)
        result, info = repeated(original, 3, 8.)
        t, q, v, a = arrays(result)
        curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
        original_t, original_q, original_v, original_a = arrays(original)
        expected = BPoly.from_derivatives(original_t, np.stack((original_q, original_v, original_a), axis=1))
        for half in range(6):
            local = np.linspace(0, 4, 101)
            mapped = (4-local)/2 if half % 2 else local/2
            for derivative in range(3):
                sign = -1 if half % 2 and derivative % 2 else 1
                np.testing.assert_allclose(curve(.2 + half*4 + local, nu=derivative),
                    sign*expected(mapped, nu=derivative)/2**derivative, atol=1e-12)
        np.testing.assert_allclose(q[-1], q[0]); np.testing.assert_equal(q[:, 6:], 0)
        self.assertTrue(np.all(np.diff(t) > 0))
        self.assertEqual(info['actual_period_s'], 8.)
        self.assertAlmostEqual(info['duration_s'], 24.2)
        for left, right in zip(arrays(original), arrays(untouched)): np.testing.assert_equal(left, right)

    def test_does_not_speed_up_or_accept_nonrest_endpoints(self):
        result, info = repeated(source(), 1, 2.)
        self.assertEqual(info['actual_period_s'], 4.)
        for field in ('velocities', 'accelerations'):
            value = source(); getattr(value.points[-1], field)[0] = .001
            with self.assertRaisesRegex(ValueError, 'rest'): repeated(value, 1, 4.)
        for cycles, period in ((0, 4), (11, 4), (True, 4), (1, float('nan')), (1, 1)):
            with self.assertRaises(ValueError): repeated(source(), cycles, period)

    def test_body_transform_includes_lift_and_rotated_mount(self):
        xml = '''<robot><joint name="lift" type="prismatic"><parent link="base_link"/>
        <child link="lift_link"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint>
        <joint name="mount" type="fixed"><parent link="lift_link"/><child link="left_arm_base_link"/>
        <origin xyz="0 .2 0" rpy="0 0 1.5707963267948966"/></joint></robot>'''
        pose = base_to_arm(xml, 'left', {'lift': .4})
        np.testing.assert_allclose(pose[:3, 3], [1, .2, .4])
        np.testing.assert_allclose(pose[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)
        with self.assertRaises(ValueError): base_to_arm(xml, 'right', {'lift': .4})

    def test_samples_curved_path_and_rejects_hidden_height_drift(self):
        class Kinematics:
            drift = False
            def fk(self, q):
                pose = np.eye(4); pose[0, 3] = q[0]
                if self.drift: pose[2, 3] = .004*np.sin(np.pi*q[0]/.01)
                return pose
        kin = Kinematics(); trajectory = source()
        result = inspect_path(trajectory, kin, np.eye(4), np.eye(4), 'left', np.array([.01, 0, 0]))
        self.assertAlmostEqual(result['max_transverse_m'], 0.)
        kin.drift = True
        with self.assertRaisesRegex(ValueError, 'straight'):
            inspect_path(trajectory, kin, np.eye(4), np.eye(4), 'left', np.array([.01, 0, 0]))


if __name__ == '__main__': unittest.main()
