import json
import math
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from contextlib import contextmanager
from unittest.mock import patch

import numpy as np

import tools.dev.keyboard as kb
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
from bright2.core.frames import pose_from_xyzrpy
from tests.unit.test_robot_motion import Point
from tests.unit.test_robot_motion import Trajectory
from tests.unit.test_robot_motion import urdf


class KeyboardArmTests(unittest.TestCase):
    def setUp(self):
        self.models = {s: (ArmKinematics(urdf(s), s), np.eye(4)) for s in ('left', 'right')}
        self.start = dict.fromkeys(ARM_NAMES, 0.)

    def test_joint_key_only_commands_selected_left_joint_and_checks_bounds(self):
        goal, info = kb.make_goal(self.models, np.eye(4), self.start, ']', 5, 5, 1)
        self.assertEqual(list(goal), ['left_arm_joint5'])
        self.assertAlmostEqual(goal['left_arm_joint5'], math.radians(1))
        self.assertEqual(info['kind'], 'joint')
        self.start['left_arm_joint5'] = self.models['left'][0].upper[4]
        with self.assertRaisesRegex(ValueError, '限位'):
            kb.make_goal(self.models, np.eye(4), self.start, ']', 5, 5, 1)
        with self.assertRaisesRegex(ValueError, 'joint must'):
            kb.make_goal(self.models, np.eye(4), self.start, ']', 7, 5, 1)

    def test_translation_uses_base_rotation_and_full_tcp(self):
        class LinearKin:
            names = ARM_NAMES[:6]
            lower = np.full(6, -1.); upper = np.full(6, 1.)
            def fk(self, q): return pose_from_xyzrpy(list(q))
        tcp = pose_from_xyzrpy([.2, .05, 0., 0., 0., 0.])
        models = {'left': (LinearKin(), tcp)}
        base = pose_from_xyzrpy([.7, .4, .3, 0., 0., math.pi/2])
        goal, info = kb.make_goal(models, base, self.start, 'w', 5, 5, 1)
        self.assertEqual(set(goal), set(ARM_NAMES[:6]))
        self.assertAlmostEqual(goal[ARM_NAMES[1]], -.005, places=7)
        displacement = np.array(info['target_tcp_base'])[:3, 3] - np.array(info['start_tcp_base'])[:3, 3]
        np.testing.assert_allclose(displacement, [.005, 0., 0.], atol=1e-7)
        self.assertLess(info['ik_orientation_deg'], .001)

    def test_absolute_target_uses_neutral_transform_and_tcp_without_offset(self):
        kin = self.models['left'][0]
        tcp = pose_from_xyzrpy([.08, .02, 0., 0., 0., 0.])
        self.models['left'] = kin, tcp
        seed = np.array([.1, .3, -.6, .1, .1, .1])
        self.start.update(zip(kin.names, seed))
        desired_q = seed.copy(); desired_q[0] += .02
        point = (kin.neutral_pose(desired_q) @ tcp)[:3, 3]
        base = pose_from_xyzrpy([.1, -.2, .5, .3, .1, .4])
        goal, info = kb.make_absolute_goal(self.models, base, self.start, point, orientation='keep')
        self.assertEqual(set(goal), set(ARM_NAMES[:6])); self.assertEqual(info['offset_m'], [0., 0., 0.])
        np.testing.assert_allclose(np.array(info['target_tcp_base'])[:3, 3], (base @ kin.zero @ np.r_[point, 1.])[:3])
        self.assertLess(np.linalg.norm((kin.neutral_pose([goal[n] for n in kin.names]) @ tcp)[:3, 3] - point), .001)
        np.testing.assert_allclose(np.array(info['target_tcp_base'])[:3, :3], np.array(info['start_tcp_base'])[:3, :3])
        self.assertEqual(info['arrival_tcp_tolerance_m'], .010)
        for bad in ([1, 2], [1, 2, 3, 4], [1, float('nan'), 2], [float('inf'), 0, 0]):
            with self.assertRaises(ValueError): kb.validate_absolute_target(bad)

    def test_absolute_target_arrival_uses_explicit_reach_tolerance_not_jog_tolerance(self):
        target = self.models['left'][0].fk(np.zeros(6)); target[0, 3] += .005
        info = {'kind': 'absolute_target', 'target_tcp_base': target.tolist(), 'start_tcp_base': np.eye(4).tolist()}
        robot = types.SimpleNamespace(spin=lambda: None, check_body=lambda: dict(self.start))
        ticks = iter([0., .01, .02, .10, .11, .25, .26])
        with patch.object(kb.time, 'monotonic', side_effect=lambda: next(ticks)):
            result = kb.wait_arrival(robot, self.models, np.eye(4), self.start, info, 5, 1)
        self.assertEqual(result['arrival']['limits']['tcp_error_m'], .010)
        self.assertEqual(result['arrival']['limits']['orientation_error_deg'], 10.)

    def test_unreachable_translation_is_rejected_without_large_branch_change(self):
        class FixedKin:
            names = ARM_NAMES[:6]; lower = np.full(6, -1.); upper = np.full(6, 1.)
            def fk(self, q): return np.eye(4)
        with self.assertRaisesRegex(ValueError, '局部逆解'):
            kb.make_goal({'left': (FixedKin(), np.eye(4))}, np.eye(4), self.start, 'w', 5, 5, 1)
        for step, angle in [(0, 1), (11, 1), (5, 0), (5, 3), (float('nan'), 1), (5, float('inf'))]:
            with self.assertRaises(ValueError): kb.validate_steps(step, angle)

    def test_stale_feedback_aborts_and_joint_drift_is_recorded(self):
        robot = kb.KeyboardRobot.__new__(kb.KeyboardRobot)
        robot.held_joint_peaks = {}
        robot.stationary_arm_hold = {'right_arm_joint1': 0.}; robot.fixed_step = {'left_arm_joint1': 0.}
        for joint in ('right_arm_joint1', 'left_arm_joint1'):
            state = dict(self.start); state[joint] = .016
            with patch.object(kb.HomeRobot, 'check_body', return_value=state):
                self.assertEqual(robot.check_body(), state)
                self.assertEqual(robot.held_joint_peaks[joint], .016)
        with patch.object(kb.HomeRobot, 'check_body', side_effect=RuntimeError('stale')):
            with self.assertRaisesRegex(RuntimeError, 'stale'): robot.check_body()
        current = dict(self.start); current['left_arm_joint5'] = .004
        self.assertEqual(kb.start_drift(current, self.start)['max_abs_delta_rad'], .004)

    def test_busy_keys_discard_direction_but_stop_and_eof_abort(self):
        read_fd, write_fd = os.pipe()
        try:
            keys = kb.Keys(read_fd)
            os.write(write_fd, b'wwww'); keys.discard(); self.assertEqual(keys.read(), b'')
            for stop in (b' ', b'q', b'\x03', b'\x1b[A'):
                os.write(write_fd, stop)
                with self.assertRaises(KeyboardInterrupt): keys.discard()
            os.close(write_fd); write_fd = None
            with self.assertRaisesRegex(KeyboardInterrupt, '终端断开'): keys.read()
        finally:
            os.close(read_fd)
            if write_fd is not None: os.close(write_fd)

    def test_dense_path_rejects_detour_and_long_step(self):
        goal, info = kb.make_goal(self.models, np.eye(4), self.start, ']', 5, 5, 1)
        trajectory = Trajectory(); trajectory.joint_names = ARM_NAMES
        for t, value in [(0, 0.), (1, .02), (2, goal['left_arm_joint5'])]:
            p = Point(); p.time_from_start.sec = t
            p.positions = [0.]*12; p.positions[4] = value
            p.velocities = [0.]*12; p.accelerations = [0.]*12
            trajectory.points.append(p)
        kb.inspect_jog(trajectory, self.models, np.eye(4), self.start, info)
        trajectory.points[1].positions[0] = .2
        with self.assertRaisesRegex(ValueError, '绕行'): kb.inspect_jog(trajectory, self.models, np.eye(4), self.start, info)
        trajectory.points[-1].time_from_start.sec = 6
        with self.assertRaisesRegex(ValueError, '5 秒'): kb.inspect_jog(trajectory, self.models, np.eye(4), self.start, info)

    def test_arrival_does_not_accept_no_motion_for_small_jog(self):
        robot = types.SimpleNamespace(spin=lambda: None, check_body=lambda: dict(self.start))
        target = self.models['left'][0].fk(np.zeros(6)); target[0, 3] += .005
        info = {'kind': 'translation', 'target_tcp_base': target.tolist(), 'start_tcp_base': np.eye(4).tolist()}
        ticks = iter([0., .1, .2, 1., 1.1, 2., 2.1, 4.])
        with patch.object(kb.time, 'monotonic', side_effect=lambda: next(ticks)):
            with self.assertRaisesRegex(kb.ArrivalNotReached, '5.00 mm（允许 2.00 mm）') as caught:
                kb.wait_arrival(robot, self.models, np.eye(4), self.start, info, 5, 1)
        feedback = caught.exception.feedback
        self.assertEqual(len(feedback['samples']), 3)
        self.assertAlmostEqual(feedback['latest']['tcp_error_m'], .005)
        self.assertEqual(feedback['latest']['worst_joint'], ARM_NAMES[0])

    def test_arrival_diagnostics_distinguish_orientation_and_joint_failures(self):
        target = self.models['left'][0].fk(np.zeros(6)); actual = dict(self.start)
        actual['left_arm_joint4'] = math.radians(1.3)
        info = {'kind': 'translation', 'start_tcp_base': target.tolist(), 'target_tcp_base': target.tolist()}
        sample = kb.arrival_sample(self.models, np.eye(4), self.start, info, actual)
        self.assertEqual(sample['worst_joint'], 'left_arm_joint4')
        self.assertAlmostEqual(math.degrees(sample['joint_error_rad']), 1.3)
        self.assertAlmostEqual(sample['orientation_error_deg'], 1.3)
        error = kb.ArrivalNotReached({'kind': 'joint', 'latest': sample,
            'limits': {'joint_error_rad': math.radians(.4)}})
        self.assertIn('关节误差 1.30°（允许 0.40°）', str(error))

    def test_arrival_requires_stable_feedback_and_keeps_pre_idle_evidence(self):
        target = self.models['left'][0].fk(np.zeros(6))
        info = {'kind': 'translation', 'start_tcp_base': target.tolist(), 'target_tcp_base': target.tolist()}
        robot = types.SimpleNamespace(spin=lambda: None, check_body=lambda: dict(self.start))
        ticks = iter([0., .01, .02, .10, .11, .25, .26])
        with patch.object(kb.time, 'monotonic', side_effect=lambda: next(ticks)):
            result = kb.wait_arrival(robot, self.models, np.eye(4), self.start, info, 5, 1)
        self.assertAlmostEqual(result['tcp_error_m'], 0.)
        self.assertGreater(result['elapsed_s'], .2)
        self.assertEqual(len(result['arrival']['samples']), 3)

    def test_stop_during_action_requests_cancellation(self):
        calls = []
        class Future:
            def __init__(self, value=None, done=True): self.value = value; self.ready = done
            def done(self): return self.ready
            def result(self): return self.value
        class Handle:
            accepted = True
            def get_result_async(self): return Future(done=False)
            def cancel_goal_async(self): calls.append('cancel'); return Future()
        class Client:
            def __init__(self, *args): pass
            def wait_for_server(self, **kwargs): return True
            def send_goal_async(self, request, feedback_callback): calls.append('send'); return Future(Handle())
            def destroy(self): calls.append('destroy')
        class Goal:
            def __init__(self):
                self.path_tolerance = []; self.goal_tolerance = []
                self.goal_time_tolerance = types.SimpleNamespace(sec=0)
        modules = {n: types.ModuleType(n) for n in ('rclpy', 'rclpy.action', 'control_msgs', 'control_msgs.action', 'control_msgs.msg')}
        modules['rclpy.action'].ActionClient = Client
        modules['control_msgs.action'].FollowJointTrajectory = types.SimpleNamespace(Goal=Goal)
        modules['control_msgs.msg'].JointTolerance = types.SimpleNamespace
        robot = kb.KeyboardRobot.__new__(kb.KeyboardRobot); robot.node = object()
        robot.check_body = lambda: dict(self.start); robot.check_mode = lambda: None
        def stop(*args): raise KeyboardInterrupt('space')
        robot.spin = stop
        trajectory = Trajectory(); point = Point(); point.time_from_start.sec = 1
        trajectory.points = [point]
        with patch.dict(sys.modules, modules):
            with self.assertRaises(KeyboardInterrupt): robot.execute(trajectory, self.start, self.start)
        self.assertEqual(calls, ['send', 'cancel', 'destroy'])

    def test_execute_refuses_piped_input_before_reading_config_or_connecting(self):
        args = types.SimpleNamespace(step_mm=5., joint_deg=1., execute=True)
        with patch.object(kb.sys.stdin, 'isatty', return_value=False), patch.object(kb, 'KeyboardRobot') as robot:
            with self.assertRaisesRegex(ValueError, '交互终端'): kb.run(args)
            robot.assert_not_called()

    def exercise_run(self, execute=False, failure=None, keys=('p',), target=None):
        calls = []; state = dict(self.start, **HOME_BODY)
        class FakeRobot:
            messages = {'joints': [True]}; mode = object(); body_hold = HOME_BODY
            def __init__(self): self.active = False
            def description(self): return '<robot>' + ''.join(f'<joint name="{n}"/>' for n in state) + '</robot>'
            def check_idle(self): calls.append('check_idle')
            def check_body(self): return dict(state)
            def state(self): return dict(state)
            def verify_execution_interfaces(self): calls.append('verify')
            def spin(self): pass
            def enable_test(self):
                calls.append('enable')
                if failure == 'enable': raise RuntimeError('enable failed')
            def execute(self, trajectory, start, end):
                calls.append('execute')
                if failure == 'execute': raise RuntimeError('tracking failed')
                state.update(end)
            def idle(self):
                calls.append('idle')
                if failure == 'idle': raise RuntimeError('idle failed')
            def close(self): calls.append('close')
        class FakeGripper:
            pending = False
            def __init__(self, robot): self.robot = robot; self.last_completed_key = None
            def verify(self): return {'verified': True}
            def state(self): return {'position_rad': 0.}
            def execute(self, key, feedback):
                calls.append('gripper_'+key); self.pending = True
                if failure == 'gripper': raise KeyboardInterrupt('stop')
                feedback['status'] = 'open_reached' if key == 'o' else 'closed_reached'
                feedback['grasp_confirmed'] = False; self.pending = False
                self.last_completed_key = key
            def stop(self): calls.append('gripper_stop'); self.pending = False; return {'hold_command_sent': True}
            def cleanup(self): return {'deactivation_needed': False}
        @contextmanager
        def fake_terminal():
            inputs = iter(keys)
            def next_key(robot):
                try: return next(inputs)
                except StopIteration: raise KeyboardInterrupt('quit')
            yield types.SimpleNamespace(next=next_key)
        def planned(robot, models, base_arm, start, key, joint, args):
            calls.append('plan')
            if failure == 'plan': raise ValueError('bad target')
            goal = {'left_arm_joint5': math.radians(1)}; end = dict(state, **goal)
            return Trajectory(), goal, end, {'kind': 'joint', 'target_tcp_base': np.eye(4).tolist()}
        def arrival(*args):
            if failure == 'arrival':
                raise kb.ArrivalNotReached({'kind': 'joint', 'latest': None, 'samples': [], 'limits': {}})
            return {'confirmed': True}
        def absolute(robot, models, base, state, values, **kwargs):
            calls.append('absolute_plan')
            goal = {'left_arm_joint5': math.radians(1)}; end = dict(state, **goal)
            return Trajectory(), goal, end, {'kind': 'absolute_target', 'target_tcp_base': np.eye(4).tolist()}
        def shake_prepare(*args, **kwargs):
            calls.append('shake_plan')
            return Trajectory(), {'motion': {'amplitude_deg': 7., 'cycles': 3}}
        def shake_execute(robot, gripper, trajectory, start, info, event):
            calls.append('shake_execute')
            if failure == 'shake': raise KeyboardInterrupt('space')
            event['feedback'] = {'observed_cycles': 3}
        def shake_check(robot, gripper):
            self.assertEqual(gripper.last_completed_key, 'c')
            return {'position_rad': 0.}
        modules = {n: types.ModuleType(n) for n in ('rosidl_runtime_py', 'rosidl_runtime_py.convert')}
        modules['rosidl_runtime_py.convert'].message_to_ordereddict = lambda _: {}
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); solution = root/'solution.json'
            solution.write_text(json.dumps({'status': 'static_camera_pairs_candidate', 'reference_snapshot': {'source_sha256': {}},
                'pairs': {s: {'robot_mapping_candidate': {'T_link6_tcp_assumed': np.eye(4).tolist()}} for s in ('left', 'right')}}))
            args = types.SimpleNamespace(solution=solution, output=root/'result', execute=execute,
                step_mm=5., joint_deg=1., joint=5, preview_key=None if execute or target else ']', target_left_neutral=target)
            with patch.dict(sys.modules, modules), patch.object(kb, 'KeyboardRobot', FakeRobot), \
                patch.object(kb, 'Gripper', FakeGripper), \
                patch.object(kb, 'ArmKinematics', side_effect=lambda xml, side: self.models[side][0]), \
                patch.object(kb, 'base_to_arm', return_value=np.eye(4)), patch.object(kb, 'show_pose'), \
                patch.object(kb, 'plan_step', side_effect=planned), patch.object(kb, 'terminal', fake_terminal), \
                patch.object(kb, 'plan_absolute_target', side_effect=absolute), patch.object(kb, 'show_target'), \
                patch.object(kb.keyboard_shake, 'require_closed_session', side_effect=shake_check), \
                patch.object(kb.keyboard_shake, 'load_limits', return_value=({}, 'test-digest')), \
                patch.object(kb.keyboard_shake, 'prepare', side_effect=shake_prepare), \
                patch.object(kb.keyboard_shake, 'execute', side_effect=shake_execute), \
                patch.object(kb.keyboard_shake, 'show_preview'), \
                patch.object(kb.sys.stdin, 'isatty', return_value=True), patch.object(kb.sys.stdout, 'isatty', return_value=True), \
                patch.object(kb, 'wait_arrival', side_effect=arrival):
                code = kb.run(args)
            report = json.loads((args.output/'keyboard.json').read_text())
        return calls, code, report

    def test_preview_cannot_enable_move_or_idle(self):
        calls, code, report = self.exercise_run()
        self.assertEqual(calls, ['check_idle', 'verify', 'plan', 'close'])
        self.assertEqual(code, 0); self.assertFalse(report['executed'])
        self.assertEqual(report['status'], 'preview_ready')

    def test_interactive_position_query_and_quit_do_not_enable(self):
        calls, code, report = self.exercise_run(True)
        self.assertNotIn('enable', calls); self.assertNotIn('idle', calls)
        self.assertFalse(report['executed']); self.assertEqual(code, 0)

    def test_execution_failure_and_partial_enable_both_clean_up(self):
        for failure in ('enable', 'execute', 'idle'):
            calls, code, report = self.exercise_run(True, failure=failure, keys=(']',))
            self.assertIn('enable', calls); self.assertIn('idle', calls); self.assertEqual(calls[-1], 'close')
            self.assertEqual(code, 1)
            self.assertEqual(report['cleanup_idle_confirmed'], failure != 'idle')
            if failure == 'enable': self.assertNotIn('execute', calls)

    def test_plan_rejection_never_enables_and_success_retains_position(self):
        calls, code, report = self.exercise_run(True, failure='plan', keys=(']',))
        self.assertNotIn('enable', calls); self.assertEqual(report['events'][0]['status'], 'rejected')
        calls, code, report = self.exercise_run(True, keys=(']',))
        self.assertEqual(code, 0); self.assertEqual(report['events'][0]['status'], 'complete')
        self.assertTrue(report['cleanup_idle_confirmed']); self.assertFalse(report['home_on_exit'])
        self.assertAlmostEqual(report['final_joints']['left_arm_joint5'], math.radians(1))

    def test_arrival_failure_persists_evidence_then_idles_without_retry(self):
        calls, code, report = self.exercise_run(True, failure='arrival', keys=(']', ']'))
        self.assertEqual(code, 1); self.assertEqual(calls.count('execute'), 1)
        self.assertTrue(report['cleanup_idle_confirmed'])
        self.assertEqual(report['events'][0]['status'], 'arrival_failed')
        self.assertIn('samples', report['events'][0]['feedback'])

    def test_absolute_preview_and_cancel_do_not_enable(self):
        point = [.486096, -.150752, -.088895]
        calls, code, report = self.exercise_run(target=point)
        self.assertEqual(code, 0); self.assertIn('absolute_plan', calls)
        self.assertNotIn('enable', calls); self.assertFalse(report['executed'])
        calls, code, report = self.exercise_run(True, keys=('g', 'n'), target=point)
        self.assertNotIn('enable', calls); self.assertEqual(report['events'][0]['status'], 'cancelled')
        calls, code, report = self.exercise_run(True, keys=('g',), target=point)
        self.assertNotIn('enable', calls); self.assertFalse(report['executed'])

    def test_absolute_target_requires_fresh_confirmation_and_then_supports_jog(self):
        calls, code, report = self.exercise_run(True, keys=('g', 'y', ']'), target=[.486096, -.150752, -.088895])
        self.assertEqual(code, 0); self.assertEqual(calls.count('execute'), 2)
        self.assertEqual(calls.count('enable'), 1); self.assertTrue(report['cleanup_idle_confirmed'])
        self.assertEqual([e['kind'] for e in report['events']], ['absolute_target', 'joint'])
        calls, code, report = self.exercise_run(True, keys=('g', 'y'))
        self.assertNotIn('enable', calls); self.assertNotIn('absolute_plan', calls)

    def test_gripper_keys_only_move_gripper_and_keep_keyboard_session(self):
        calls, code, report = self.exercise_run(True, keys=('o', 'c'))
        self.assertEqual(code, 0); self.assertEqual(calls.count('enable'), 1)
        self.assertIn('gripper_o', calls); self.assertIn('gripper_c', calls)
        self.assertNotIn('execute', calls); self.assertNotIn('plan', calls)
        self.assertEqual([e['status'] for e in report['events']], ['open_reached', 'closed_reached'])
        self.assertTrue(all(not e['feedback']['grasp_confirmed'] for e in report['events']))

    def test_stop_mid_gripper_sends_hold_before_idle_and_never_next_key(self):
        calls, code, report = self.exercise_run(True, failure='gripper', keys=('o', 'c'))
        self.assertLess(calls.index('gripper_stop'), calls.index('idle'))
        self.assertNotIn('gripper_c', calls)
        self.assertEqual(report['events'][0]['status'], 'interrupted')
        self.assertTrue(report['gripper_stop']['hold_command_sent'])

    def test_shake_requires_close_and_confirmation_then_returns_to_gripper_controls(self):
        calls, code, report = self.exercise_run(True, keys=('k', 'c', 'k', 'n', 'k', 'y', 'o'))
        self.assertEqual(code, 0); self.assertEqual(calls.count('enable'), 1)
        self.assertEqual(calls.count('shake_plan'), 2); self.assertEqual(calls.count('shake_execute'), 1)
        self.assertLess(calls.index('shake_execute'), calls.index('gripper_o'))
        self.assertLess(calls.index('gripper_o'), calls.index('idle'))
        self.assertEqual([e['status'] for e in report['events']],
                         ['closed_reached', 'cancelled', 'shake_complete', 'open_reached'])
        calls, code, report = self.exercise_run(True, keys=('c', 'o', 'k', 'y'))
        self.assertNotIn('shake_plan', calls); self.assertNotIn('shake_execute', calls)

    def test_shake_interrupt_does_not_auto_retry_or_open(self):
        calls, code, report = self.exercise_run(True, failure='shake', keys=('c', 'k', 'y', 'o'))
        self.assertEqual(calls.count('shake_execute'), 1)
        self.assertNotIn('gripper_o', calls)
        self.assertEqual(report['events'][-1]['status'], 'interrupted')


if __name__ == '__main__': unittest.main()
