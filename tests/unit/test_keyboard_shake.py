from bright2.core.motion import shake as ws
from experiments.shake import wrist_shake as wrist_cli
import math
from contextlib import nullcontext
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

import bright2.adapters.ex001.held_shake as ks
import experiments.keyboard as kb
from bright2.core.kinematics import ArmKinematics
from experiments.aruco_reach import ARM_NAMES
from tests.unit.test_aruco_reach import Trajectory
from tests.unit.test_aruco_reach import Point
from tests.unit.test_aruco_reach import urdf


class KeyboardShakeTests(unittest.TestCase):
    def setUp(self):
        self.models = {s: (ArmKinematics(urdf(s), s), np.eye(4)) for s in ('left', 'right')}
        self.start = dict.fromkeys(ARM_NAMES, 0.)
        self.limits = {'left_arm_joint5': {'has_velocity_limits': True, 'has_acceleration_limits': True,
                                         'max_velocity': 6.77, 'max_acceleration': 6.77}}

    def test_same_complete_trajectory_as_standalone_with_shared_budgets(self):
        modules = {n: types.ModuleType(n) for n in ('trajectory_msgs', 'trajectory_msgs.msg')}
        modules['trajectory_msgs.msg'].JointTrajectory = Trajectory
        modules['trajectory_msgs.msg'].JointTrajectoryPoint = Point
        class Planner:
            def plan(self, group, start, goal):
                self.group = group
                t = Trajectory(); t.joint_names = list(goal)
                for state in (start, goal):
                    p = Point(); p.positions = [state[n] for n in t.joint_names]; t.points.append(p)
                return t
        robot = Planner(); base = np.eye(4)
        base[:3, :3] = Rotation.from_euler('x', 90, degrees=True).as_matrix()
        with patch.dict(sys.modules, modules):
            trajectory, info = ks.prepare(robot, self.models, base, self.start, self.limits, 7., 1.2, 3,
                                           lambda robot, function: function())
            expected = ws.build(self.start, {s:m[0] for s,m in self.models.items()},
                                'left', 7., 1.2, 3, self.limits)
            self.limits['left_arm_joint5']['max_acceleration'] = .4
            _, lower = ks.prepare(robot, self.models, base, self.start, self.limits, 7., 1.2, 3,
                                   lambda robot, function: function())
        self.assertEqual(robot.group, 'left_arm')
        self.assertEqual(info['motion']['acceleration_limit_rad_s2'], ws.WRIST_ACCELERATION_LIMIT)
        self.assertEqual(info['motion'], expected[-1])
        for p, t, q, v, a in zip(trajectory.points, *expected[:4]):
            self.assertAlmostEqual(p.time_from_start.sec+p.time_from_start.nanosec*1e-9, t, places=8)
            np.testing.assert_array_equal(p.positions, q)
            np.testing.assert_array_equal(p.velocities, v)
            np.testing.assert_array_equal(p.accelerations, a)
        self.assertLessEqual(info['motion']['acceleration_bound_rad_s2'], ws.WRIST_ACCELERATION_LIMIT/1.1 + 1e-8)
        self.assertEqual(lower['motion']['acceleration_limit_rad_s2'], .4)
        self.assertFalse(info['grasp_confirmed'])
        for p in trajectory.points:
            np.testing.assert_equal(np.delete(p.positions, 4), 0.)
            np.testing.assert_equal(np.delete(p.velocities, 4), 0.)
        self.assertAlmostEqual(trajectory.points[-1].positions[4], 0.)

    def test_settings_use_standalone_ranges(self):
        for params in ((21., .5, 3), (7., 1.6, 3), (7., .5, 9), (float('nan'), .5, 3), (7., .5, True)):
            with self.assertRaises(ValueError): ws.validate_settings(*params)

    def test_both_cli_defaults_follow_shared_source_including_future_changes(self):
        def parse(module, extra=()):
            argv = ['test', '--joint-limits', '/unused', '--output', '/unused']
            if module is kb: argv += ['--solution', '/unused']
            with patch.object(sys, 'argv', argv+list(extra)), patch.object(module, 'run', side_effect=lambda a: a):
                return module.main()
        for overrides in ({}, {'DEFAULT_AMPLITUDE_DEG': 9., 'DEFAULT_FREQUENCY_HZ': .8, 'DEFAULT_CYCLES': 4}):
            with patch.multiple(ws, **overrides) if overrides else nullcontext():
                standalone, keyboard = parse(wrist_cli), parse(kb)
                for name in ('amplitude_deg', 'frequency_hz', 'cycles', 'max_velocity_rad_s', 'max_acceleration_rad_s2'):
                    self.assertEqual(getattr(standalone, name), getattr(keyboard, 'shake_'+name))
                self.assertEqual(keyboard.shake_frequency_hz, ws.DEFAULT_FREQUENCY_HZ)
        self.assertEqual(parse(kb, ['--shake-max-acceleration-rad-s2', '2']).shake_max_acceleration_rad_s2, 2.)

    def test_keyboard_uses_current_shared_planner_and_forwards_explicit_budgets(self):
        sentinel = object(); info = {'motion': {'future_waveform': True}, 'geometry': {}}
        with patch.object(ws, 'prepare_motion', return_value=(sentinel, info)) as shared:
            trajectory, result = ks.prepare(object(), self.models, np.eye(4), self.start, self.limits,
                7., 1.2, 3, None, max_velocity=1.1, max_acceleration=2.)
        self.assertIs(trajectory, sentinel)
        self.assertEqual(result['motion'], info['motion'])
        self.assertEqual(shared.call_args.kwargs['max_velocity'], 1.1)
        self.assertEqual(shared.call_args.kwargs['max_acceleration'], 2.)

    def test_closed_intent_and_active_controller_required_without_commands(self):
        robot = types.SimpleNamespace(check_mode=lambda: None,
                                      controllers=lambda: {'left_gripper_controller': 'active'})
        gripper = types.SimpleNamespace(pending=False, last_completed_key='c', state=lambda: {'position_rad': .6})
        self.assertEqual(ks.require_closed_session(robot, gripper)['position_rad'], .6)
        for key in (None, 'o'):
            gripper.last_completed_key = key
            with self.assertRaises(ValueError): ks.require_closed_session(robot, gripper)
        gripper.last_completed_key = 'c'; gripper.pending = True
        with self.assertRaises(ValueError): ks.require_closed_session(robot, gripper)
        gripper.pending = False; robot.controllers = lambda: {'left_gripper_controller': 'inactive'}
        with self.assertRaises(RuntimeError): ks.require_closed_session(robot, gripper)

    def exercise_execution(self, failure=None):
        start = self.start; current = dict(start); calls = []; position = [.6]
        gripper = types.SimpleNamespace(pending=False, last_completed_key='c', state=lambda: {'position_rad': position[0]})
        class Robot:
            messages = {'joints': [(0., None)]}
            motion_observer = None; fixed_step = None
            def check_mode(self): pass
            def controllers(self): return {'left_gripper_controller': 'active'}
            def check_body(self): return dict(current)
            def spin(self): pass
            def execute(self, trajectory, before, after):
                calls.append('execute'); self.asserted_fixed = dict(self.fixed_step)
                if failure == 'interrupt': raise KeyboardInterrupt('space')
                sequence = [0, 5, -5, 0]*3 if failure != 'cycles' else [0]*12
                for index, value in enumerate(sequence):
                    self.messages['joints'] = [(float(index+1), None)]
                    current['left_arm_joint5'] = math.radians(value)
                    if failure == 'gripper': position[0] = .66
                    if failure == 'other_joint': current['right_arm_joint1'] = .02
                    self.motion_observer(current)
        robot = Robot(); event = {}; info = {'motion': {'amplitude_deg': 7., 'cycles': 3}}
        if failure is None:
            ks.execute(robot, gripper, object(), start, info, event)
            self.assertEqual(event['feedback']['observed_cycles'], 3)
            self.assertEqual(event['feedback']['gripper_final']['position_rad'], .6)
        elif failure == 'interrupt':
            with self.assertRaises(KeyboardInterrupt): ks.execute(robot, gripper, object(), start, info, event)
        else:
            with self.assertRaises(RuntimeError): ks.execute(robot, gripper, object(), start, info, event)
        self.assertEqual(calls, ['execute'])
        self.assertIsNone(robot.motion_observer); self.assertIsNone(robot.fixed_step)
        self.assertNotIn('left_arm_joint5', robot.asserted_fixed)
        self.assertIn('motion_samples', event)
        self.assertEqual(gripper.last_completed_key, 'c')
        self.assertFalse(gripper.pending)

    def test_success_stays_in_same_session_without_gripper_write_or_idle(self): self.exercise_execution()

    def test_gripper_and_other_joint_drift_stop(self):
        self.exercise_execution('gripper'); self.exercise_execution('other_joint')

    def test_missing_cycles_and_interrupt_preserve_evidence_and_clear_observer(self):
        self.exercise_execution('cycles'); self.exercise_execution('interrupt')
