import sys
import types
import unittest
from unittest.mock import patch

import bright2.adapters.ex001.gripper as g


class GripperTests(unittest.TestCase):
    def test_raw_g_parameters_reject_normalization_wrong_limits_and_auto_home(self):
        values = {'gripper_joint_name': g.JOINT, 'normalize_command': False,
                  'initial_joint_position_enabled': False,
                  'joint_position_limit_lower': 0., 'joint_position_limit_upper': 1.53}
        self.assertEqual(g.validate_parameters(values)['open_position'], 1.526)
        for change in ({'normalize_command': True}, {'initial_joint_position_enabled': True},
                       {'gripper_joint_name': 'right_arm_gripper'}, {'joint_position_limit_upper': 4.6},
                       {'joint_position_limit_upper': float('nan')}, {'joint_position_limit_lower': -.1}):
            with self.assertRaises(RuntimeError): g.validate_parameters(dict(values, **change))

    def test_feedback_records_age_and_validates_position_and_joint(self):
        msg = types.SimpleNamespace(name=[g.JOINT], position=[-.001], effort=[.2])
        self.assertEqual(g.decode_feedback(1., msg, 1.1)['position_rad'], -.001)
        for now in (.5, 1.31, 36.):
            sample = g.decode_feedback(1., msg, now)
            self.assertEqual(sample['position_rad'], -.001)
            self.assertAlmostEqual(sample['feedback_age_s'], now - 1.)
        for value in (float('nan'), float('inf'), 4.6):
            msg.position = [value]
            with self.assertRaises(RuntimeError): g.decode_feedback(1., msg, 1.1)
        msg.position = [0.]; msg.name = ['right_arm_gripper']
        with self.assertRaises(RuntimeError): g.decode_feedback(1., msg, 1.1)

    def exercise(self, key, initial, blocked=False, interrupt=False, invalid=False):
        now = [0.]; position = [initial]; sent = []; ticks = [0]
        grip = g.Gripper.__new__(g.Gripper); grip.pending = False
        def spin():
            now[0] += .02; ticks[0] += 1
            if interrupt and ticks[0] == 5: raise KeyboardInterrupt('space')
        grip.robot = types.SimpleNamespace(spin=spin)
        grip.activate = lambda: None
        def state():
            if invalid and ticks[0] >= 5: raise RuntimeError('invalid gripper joint')
            return {'position_rad': position[0], 'effort': .1, 'received_monotonic_s': now[0]}
        def send(command):
            sent.append(command)
            if not blocked: position[0] = command
        grip.state = state; grip.send = send; report = {}
        with patch.object(g.time, 'monotonic', side_effect=lambda: now[0]):
            if interrupt:
                with self.assertRaises(KeyboardInterrupt): grip.execute(key, report)
                self.assertTrue(grip.pending); grip.stop()
            elif invalid:
                with self.assertRaisesRegex(RuntimeError, 'invalid gripper joint'): grip.execute(key, report)
                self.assertTrue(grip.pending)
                with self.assertRaises(RuntimeError): grip.stop()
            elif blocked and key == 'o':
                with self.assertRaisesRegex(RuntimeError, '张开未到位'): grip.execute(key, report)
                grip.stop()
            else: grip.execute(key, report)
        return grip, sent, report

    def test_open_close_ramp_bounded_and_does_not_claim_grasp(self):
        for key, initial, target, status in [('o', -.001, 1.526, 'open_reached'), ('c', 1.526, 0., 'closed_reached')]:
            grip, sent, report = self.exercise(key, initial)
            self.assertAlmostEqual(sent[-1], target)
            self.assertTrue(all(0 <= p <= 1.526 for p in sent))
            self.assertTrue(all(abs(b-a) <= g.RATE*g.PERIOD+1e-9 for a, b in zip(sent, sent[1:])))
            self.assertEqual(report['status'], status); self.assertFalse(report['grasp_confirmed'])
            self.assertFalse(grip.pending)
            self.assertEqual(grip.last_completed_key, key)

    def test_obstructed_close_is_not_reported_as_full_close_or_grasp(self):
        grip, sent, report = self.exercise('c', .6, blocked=True)
        self.assertEqual(sent[-1], 0.)
        self.assertEqual(report['status'], 'close_not_fully_reached')
        self.assertFalse(report['grasp_confirmed']); self.assertFalse(grip.pending)
        self.assertAlmostEqual(report['final']['position_rad'], .6)
        self.assertEqual(grip.last_completed_key, 'c')

    def test_open_obstruction_and_stop_hold_actual_not_opposite_endpoint(self):
        grip, sent, report = self.exercise('o', .6, blocked=True)
        self.assertAlmostEqual(sent[-1], .6); self.assertFalse(grip.pending)
        grip, sent, report = self.exercise('o', 0., interrupt=True)
        self.assertEqual(sent[-1], sent[-2]); self.assertLess(sent[-1], 1.526)
        self.assertFalse(grip.pending)
        self.assertIsNone(grip.last_completed_key)

    def test_invalid_joint_feedback_cannot_supply_a_hold_position(self):
        grip, sent, report = self.exercise('o', 0., invalid=True)
        self.assertLess(sent[-1], .2)

    def test_sender_only_uses_one_scalar_with_range_check(self):
        modules = {n: types.ModuleType(n) for n in ('std_msgs', 'std_msgs.msg')}
        modules['std_msgs.msg'].Float64MultiArray = lambda **kw: types.SimpleNamespace(**kw)
        sent = []; grip = g.Gripper.__new__(g.Gripper)
        grip.publisher = types.SimpleNamespace(publish=lambda message: sent.append(message.data))
        with patch.dict(sys.modules, modules):
            grip.send(1.526); grip.send(0.)
            for value in (-.1, 1.53, float('nan'), float('inf')):
                with self.assertRaises(ValueError): grip.send(value)
        self.assertEqual(sent, [[1.526], [0.]])

    def exercise_activation(self, lose_reply=False):
        modules = {n: types.ModuleType(n) for n in ('std_msgs', 'std_msgs.msg', 'controller_manager_msgs', 'controller_manager_msgs.srv')}
        modules['std_msgs.msg'].Float64MultiArray = object
        class Request:
            STRICT = 2
            def __init__(self): self.timeout = types.SimpleNamespace(sec=0)
        modules['controller_manager_msgs.srv'].SwitchController = types.SimpleNamespace(Request=Request)
        states = {g.CONTROLLER: 'inactive', 'left_gripper_auto_zero_controller': 'inactive', 'right_gripper_controller': 'inactive'}
        requests = []; topics = []
        def call(kind, name, request):
            requests.append(request)
            for n in request.activate_controllers: states[n] = 'active'
            for n in request.deactivate_controllers: states[n] = 'inactive'
            if lose_reply and request.activate_controllers: raise TimeoutError('lost activation reply')
            return types.SimpleNamespace(ok=True)
        def publisher(kind, topic, depth):
            topics.append(topic); return types.SimpleNamespace(get_subscription_count=lambda: 1)
        grip = g.Gripper.__new__(g.Gripper)
        grip.publisher = None; grip.activated_by_us = False
        grip.state = lambda: {'position_rad': 0.}
        grip.robot = types.SimpleNamespace(check_mode=lambda: None, controllers=lambda: dict(states), call=call,
            node=types.SimpleNamespace(create_publisher=publisher))
        with patch.dict(sys.modules, modules):
            if lose_reply:
                with self.assertRaises(TimeoutError): grip.activate()
            else: grip.activate()
            self.assertTrue(grip.activated_by_us)
            result = grip.cleanup()
        self.assertTrue(result['inactive_confirmed']); self.assertFalse(grip.activated_by_us)
        self.assertEqual(requests[0].activate_controllers, [g.CONTROLLER])
        self.assertEqual(requests[0].deactivate_controllers, [])
        self.assertEqual(requests[1].activate_controllers, [])
        self.assertEqual(requests[1].deactivate_controllers, [g.CONTROLLER])
        self.assertEqual(states['right_gripper_controller'], 'inactive')
        self.assertEqual(topics, [] if lose_reply else [g.TOPIC])

    def test_activation_and_cleanup_touch_only_left_controller(self): self.exercise_activation()

    def test_lost_activation_reply_still_cleans_up(self): self.exercise_activation(True)


if __name__ == '__main__': unittest.main()
