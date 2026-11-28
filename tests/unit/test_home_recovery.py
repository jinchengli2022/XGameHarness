"""Offline regression for the -0.001342 rad home failure; no ROS runtime."""
import copy
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly

from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.home import HOME_ZERO_RECOVERY_RAD, home_planning_start
from bright2.core.motion.reach import prepare_home
from bright2.core.motion.trajectory import retime
from bright2.adapters.ex001.body import HomeRobot
from tests.unit.test_aruco_reach import urdf, Point, Trajectory


class HomeRecoveryTests(unittest.TestCase):
    def setUp(self):
        root = ET.fromstring(urdf('left'))
        root.extend(list(ET.fromstring(urdf('right'))))
        self.xml = ET.tostring(root, encoding='unicode')
        self.models = {s: (ArmKinematics(self.xml, s), np.eye(4)) for s in ('left', 'right')}
        self.state = dict.fromkeys(ARM_NAMES, 0.)
        self.state.update(left_arm_joint1=-.004410, left_arm_joint2=-.001342,
                          left_arm_joint3=-.016682, left_arm_joint4=.026894,
                          left_arm_joint5=-.000191, left_arm_joint6=-.007057,
                          right_arm_joint1=-.004026, right_arm_joint2=.002876,
                          right_arm_joint3=-.010546, right_arm_joint4=.006294,
                          right_arm_joint5=-.002480, right_arm_joint6=.033761)
        self.solution = {'pairs': {s: {'robot_mapping_candidate': {
            'T_link6_tcp_assumed': np.eye(4)}} for s in ('left', 'right')}}

    def recovery(self, state=None):
        diagnostics = {}
        result = home_planning_start(self.state if state is None else state, self.models, diagnostics,
                                     allow_zero_recovery=True)
        return result, diagnostics

    def test_logged_failure_projects_planner_only_and_keeps_measured_state(self):
        original = dict(self.state)
        planning, info = self.recovery()
        self.assertEqual(planning['left_arm_joint2'], 0.)
        self.assertEqual(self.state, original)
        self.assertEqual(info['measured_start'], original)
        self.assertEqual([v['joint'] for v in info['recovery']], ['left_arm_joint2'])
        self.assertEqual(info['joint_limits']['left_arm_joint2']['lower_rad'], 0.)

    def test_threshold_both_zero_boundaries_and_valid_feedback(self):
        for name, value in [('left_arm_joint2', -HOME_ZERO_RECOVERY_RAD),
                            ('right_arm_joint3', HOME_ZERO_RECOVERY_RAD)]:
            state = dict.fromkeys(ARM_NAMES, 0.); state[name] = value
            plan, info = self.recovery(state)
            self.assertEqual(plan[name], 0.)
            self.assertEqual(len(info['recovery']), 1)
            state[name] = -value
            plan, info = self.recovery(state)
            self.assertEqual(plan, state)
            self.assertEqual(info['recovery'], [])

    def test_large_or_nonzero_boundary_violation_is_refused_with_values(self):
        for name, value in [('left_arm_joint2', -.00200001), ('right_arm_joint3', .01),
                            ('left_arm_joint1', -2.793)]:
            state = dict.fromkeys(ARM_NAMES, 0.); state[name] = value
            info = {}
            with self.assertRaisesRegex(ValueError, name + '.*measured=.*limits=.*excess='):
                home_planning_start(state, self.models, info, allow_zero_recovery=True)
            self.assertEqual(info['violations'][0]['measured_rad'], value)
        for value in (float('nan'), float('inf')):
            state = dict(self.state); state['left_arm_joint2'] = value
            with self.assertRaisesRegex(ValueError, 'invalid joint/model'):
                self.recovery(state)

    def test_complete_home_planning_keeps_actual_first_point_and_checks_spline(self):
        robot = MagicMock()
        robot.messages = {'joints': [True]}
        robot.check_body.return_value = dict(self.state)
        def plan(group, start, goal):
            self.assertEqual(group, 'dual_arm')
            self.assertEqual(start['left_arm_joint2'], 0.)
            output = Trajectory(); output.joint_names = list(ARM_NAMES)
            for seconds, positions in ((0, start), (2, goal)):
                point = Point(); point.positions = [positions[n] for n in ARM_NAMES]
                point.velocities = [0.] * 12; point.accelerations = [0.] * 12
                point.time_from_start.sec = seconds; output.points.append(point)
            return output
        robot.plan.side_effect = plan
        messages = ModuleType('trajectory_msgs.msg')
        messages.JointTrajectory = Trajectory; messages.JointTrajectoryPoint = Point
        info = {}
        with patch.dict(sys.modules, {'trajectory_msgs.msg': messages}), redirect_stdout(io.StringIO()):
            sequence, _, _ = prepare_home(robot, self.solution, self.xml, diagnostics=info,
                                          allow_zero_recovery=True)
        stage = sequence[0]; points = stage['trajectory'].points
        self.assertEqual(stage['start'], self.state)
        self.assertEqual(points[0].positions[1], -.001342)
        self.assertEqual(info['stage'], 'validated')
        self.assertTrue(all(x == 0 for x in points[-1].positions))
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points]
        curve = BPoly.from_derivatives(times, np.array([
            [p.positions, p.velocities, p.accelerations] for p in points]))
        grid = np.linspace(times[0], times[-1], 1001)
        self.assertTrue((np.diff(curve(grid)[:, 1]) >= -1e-12).all())
        self.assertLessEqual(np.abs(curve.derivative()(grid)).max(), .5)
        self.assertLessEqual(np.abs(curve.derivative(2)(grid)).max(), .5)
        robot.enable_test.assert_not_called(); robot.execute.assert_not_called()

    def test_other_entrypoints_do_not_implicitly_enable_recovery(self):
        robot = MagicMock(); robot.messages = {'joints': [True]}
        robot.check_body.return_value = dict(self.state)
        with self.assertRaisesRegex(ValueError, 'not enabled for this entrypoint'):
            prepare_home(robot, self.solution, self.xml)
        robot.plan.assert_not_called(); robot.execute.assert_not_called()

    def test_recovery_does_not_relax_ordinary_trajectory_or_later_segments(self):
        _, info = self.recovery()
        q = np.zeros((3, 12)); q[0] = [self.state[n] for n in ARM_NAMES]
        zero = np.zeros_like(q)
        with self.assertRaisesRegex(ValueError, 'joint limit violation'):
            retime([0, 1, 2], q, zero, zero, self.models)
        retime([0, 1, 2], q, zero, zero, self.models, home_start_recovery=info['recovery'])
        for index in (1, 2):
            bad = q.copy(); bad[index, 1] = -.0001
            with self.assertRaises(ValueError):
                retime([0, 1, 2], bad, zero, zero, self.models, home_start_recovery=info['recovery'])
        # A legal waypoint with outward velocity must not create a recovery overshoot.
        velocity = zero.copy(); velocity[1, 1] = -.001
        with self.assertRaisesRegex(ValueError, 'monotonically'):
            retime([0, 1, 2], q, velocity, zero, self.models, home_start_recovery=info['recovery'])

    def test_upper_boundary_recovery_and_tampered_metadata(self):
        state = dict.fromkeys(ARM_NAMES, 0.); state['right_arm_joint3'] = .001
        _, info = self.recovery(state)
        q = np.zeros((2, 12)); q[0, 8] = .001; zero = np.zeros_like(q)
        retime([0, 1], q, zero, zero, self.models, home_start_recovery=info['recovery'])
        bad = copy.deepcopy(info['recovery']); bad[0]['measured_rad'] = 0.
        with self.assertRaisesRegex(ValueError, 'invalid zero-boundary'):
            retime([0, 1], q, zero, zero, self.models, home_start_recovery=bad)

    def test_execution_rechecks_drift_and_worsening_before_action_submission(self):
        _, info = self.recovery()
        robot = HomeRobot.__new__(HomeRobot); robot.home_start_recovery = info['recovery']
        robot.check_execution_start(dict(self.state), self.state)
        for name, offset, message in [('left_arm_joint2', -.00001, 'worsened'),
                                      ('right_arm_joint1', .001, 'drift')]:
            state = dict(self.state); state[name] += offset
            with self.assertRaisesRegex(RuntimeError, message + '.*' + name):
                robot.check_execution_start(state, self.state)

    def test_failure_before_motion_persists_diagnostic_evidence(self):
        import bright2.adapters.ex001.home_trial as trial
        for failure in ('bounds', 'planner'):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as folder:
                solution = dict(self.solution, status='static_camera_pairs_candidate',
                                reference_snapshot={'source_sha256': {}})
                path = Path(folder) / 'solution.json'
                path.write_text(json.dumps(solution, default=lambda x: x.tolist()))
                args = SimpleNamespace(solution=path, output=Path(folder) / 'result', preview=False)
                robot = MagicMock(); robot.description.return_value = self.xml
                robot.messages = {'joints': [True]}; robot.mode_diagnostics.return_value = {}
                state = dict(self.state)
                if failure == 'bounds': state['left_arm_joint2'] = -.01
                robot.check_body.return_value = state
                robot.plan.side_effect = RuntimeError('dual_arm planning failed: error_code=-26')
                with patch.object(trial, 'HomeRobot', return_value=robot), redirect_stdout(io.StringIO()):
                    self.assertEqual(trial.run(args), 1)
                report = json.loads((args.output / 'home.json').read_text())
                self.assertFalse(report['executed']); self.assertEqual(report['events'], [])
                self.assertEqual(report['planning']['measured_start'], state)
                self.assertIn('no motion sent', report['error'])
                self.assertEqual(report['planning']['stage'],
                                 'start_validation' if failure == 'bounds' else 'native_planning')
                if failure == 'bounds': robot.plan.assert_not_called()
                robot.enable_test.assert_not_called(); robot.execute.assert_not_called()
                robot.stop_home.assert_not_called(); robot.close.assert_called_once()
