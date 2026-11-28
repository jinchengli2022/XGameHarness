"""Offline full supervised loop with simulated native planner/controller and real gates.

No ROS, SSH, services, external perception or physical success claims.
"""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from unittest.mock import Mock, patch
import numpy as np
from scipy.interpolate import BPoly

from bright2.adapters.ex001.context import RosBackend
from bright2.capabilities import task
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.motion.case1 import STEPS
from bright2.core.motion.constants import ARM_NAMES, HOME_BODY
from bright2.core.motion.reciprocate import arrays
from bright2.execution.dispatcher import Engine
from bright2.contracts import CapabilityError
from tests.contract.test_agent_session import request
from tests.unit.test_aruco_reach import Point, Trajectory
from tests.unit.test_case1_geometry import profile


class LinearKin:
    zero = np.eye(4); lower = np.full(6, -2.); upper = np.full(6, 2.); velocity = np.ones(6)
    def __init__(self, side): self.names = [side+'_arm_joint'+str(i) for i in range(1,7)]
    def fk(self, values): return pose_from_xyzrpy(list(values))
    def tcp_jacobian(self, q, tcp): return np.column_stack((np.eye(3), np.zeros((3,3))))


class Case1Tests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.b = b = RosBackend.__new__(RosBackend)
        b.work = Path(self.temp.name); b.case1 = None; b.object_observations = {}
        b.calibration_id = 'a'*64; b.model_id = 'b'*64; b.limits_id = 'c'*64; b.base_arm = np.eye(4); b.check_calibration = Mock()
        b.models = {s: (LinearKin(s), np.eye(4)) for s in ('left','right')}
        b.load_may_be_held = False; b.observation = None; b.enabled = False; b.closed = False
        self.q = dict.fromkeys(ARM_NAMES, 0.); self.q.update(HOME_BODY)
        self.q.update(zip(ARM_NAMES[:3], [0., -.2, .2]))
        b.names = set(self.q); b.current = lambda: dict(self.q)
        self.grip = 1.526; self.native_plans = 0; self.motions = 0; self.frames = 0
        b.robot = types.SimpleNamespace(spin=Mock(), check_body=lambda: dict(self.q),
            check_idle=Mock(), check_mode=Mock(), active=False, guard=True, fixed_step=None,
            motion_observer=None, plan=self.native_plan, execute=self.move, stop_home=Mock(return_value=[]),
            stopping=False, close=Mock())
        b.gripper = types.SimpleNamespace(state=lambda: {'position_rad': self.grip}, verify=Mock(),
            execute=self.gripper_move, pending=False, cleanup=Mock(return_value={}), last_completed_key=None)
        b.enable = lambda start: setattr(b, 'enabled', True)
        b.refresh_state = Mock(return_value={}); b.capture = self.capture
        self.engine = Engine(b, allow_motion=True)
        msg = types.ModuleType('trajectory_msgs.msg'); msg.JointTrajectory = Trajectory; msg.JointTrajectoryPoint = Point
        convert = types.ModuleType('rosidl_runtime_py.convert'); convert.message_to_ordereddict = lambda t: {'test': True}
        patcher = patch.dict('sys.modules', {'trajectory_msgs': types.ModuleType('trajectory_msgs'),
            'trajectory_msgs.msg': msg, 'rosidl_runtime_py': types.ModuleType('rosidl_runtime_py'),
            'rosidl_runtime_py.convert': convert})
        patcher.start(); self.addCleanup(patcher.stop)
        output = contextlib.redirect_stdout(io.StringIO()); output.__enter__(); self.addCleanup(output.__exit__, None, None, None)
        self.observe('cup', 'dice_cup', [-.15,0,0]); self.observe('die', 'white_die', [.15,0,.008])

    def observe(self, token, obj, xyz):
        self.b.object_observations[token] = {'object': obj, 'initial': dict(self.q), 'expires': time.monotonic()+15,
            'data': {'observation_id': token, 'calibration_id': self.b.calibration_id, 'depth_verified': True,
                     'object_frames': {'left_neutral': {'matrix': pose_from_xyzrpy(xyz+[0,0,0]).tolist()}}}}

    def native_plan(self, group, state, goal):
        self.native_plans += 1
        trajectory = Trajectory(); trajectory.joint_names = list(goal)
        for index, values in enumerate(([state[n] for n in goal], list(goal.values()))):
            point = Point(); point.positions = values; point.velocities = [0.]*6; point.accelerations = [0.]*6
            point.time_from_start.sec = index; trajectory.points.append(point)
        return trajectory

    def move(self, trajectory, start, goal):
        self.motions += 1; t,q,v,a = arrays(trajectory)
        curve = BPoly.from_derivatives(t, np.stack((q,v,a),axis=1))
        for values in curve(np.linspace(t[0],t[-1],30)):
            self.q.update(zip(ARM_NAMES, values))
            if self.b.robot.motion_observer: self.b.robot.motion_observer(self.q)
        self.q.update(goal)

    def gripper_move(self, key, event):
        self.motions += 1; self.grip = .5 if key == 'c' else 1.526
        self.b.gripper.last_completed_key = key
        event.update(status='close_not_fully_reached' if key == 'c' else 'open_reached', final={'position_rad':self.grip})

    def capture(self):
        self.frames += 1
        return {'observation_id':'image-'+str(self.frames), 'image_artifact':'observations/image-'+str(self.frames)+'/head.jpg'}

    def call(self, name, inputs=None, execute=False):
        return self.engine.dispatch(request(name, inputs, execute=execute))

    def setup_task(self):
        selected = self.call('dice.select_white', {'observation_id':'die', 'operator':'tester', 'white_confirmed':True})
        self.assertEqual(selected['status'], 'observed', selected)
        result = self.call('task.case1.start', {'calibration_id':self.b.calibration_id, 'horizontal_support_confirmed':True, 'cup_observation_id':'cup',
            'die_observation_id':'die', 'profile':profile(), 'operator':'tester', 'scene_confirmed':True, 'hands_empty':True})
        self.assertEqual(result['status'], 'observed', result)
        self.tid = result['data']['task_id']
        preview = self.call('task.case1.preview', {'task_id':self.tid, 'operator':'tester', 'scene_unchanged':True})
        self.assertEqual(preview['status'], 'observed', preview)
        self.assertEqual(preview['data']['segments'], 9)
        self.assertFalse(preview['data']['executable'])
        self.assertEqual(self.motions, 0)
        return result

    def plan(self):
        result = self.call('task.case1.plan', {'task_id':self.tid, 'operator':'tester', 'scene_unchanged':True})
        self.assertEqual(result['status'], 'planned', result)
        return result['data']['plan_id']

    def execute(self, token): return self.call('task.case1.execute', {'plan_id':token}, execute=True)

    def confirm(self, passed=True):
        t = self.b.case1
        return self.call('grasp.verify' if t['step'] in ('close','lift') else 'task.case1.confirm',
            {'task_id':self.tid, 'step':t['step'], 'check':t['required_check'], 'operator':'tester', 'passed':passed})

    def test_complete_loop_never_advances_on_execution_without_human_check(self):
        self.setup_task()
        for index, (step, executor, check) in enumerate(STEPS):
            self.assertEqual(self.b.case1['step'], step)
            result = self.execute(self.plan())
            self.assertEqual(result['status'], 'unknown' if step == 'close' else 'succeeded', result)
            self.assertFalse(result['data']['grasp_confirmed'])
            self.assertEqual(self.b.case1['state'], 'awaiting_confirmation')
            denied = self.call('task.case1.plan', {'task_id':self.tid,'operator':'tester','scene_unchanged':True})
            self.assertEqual(denied['error']['code'], 'TASK_NOT_READY')
            self.assertEqual(self.confirm()['status'], 'observed')
        self.assertEqual(self.motions, 12)
        self.assertEqual(self.b.case1['state'], 'complete')
        self.assertNotIn('table', self.b.case1['geometry'])
        self.assertEqual(self.b.case1['geometry']['frame'], 'left_neutral')
        self.assertTrue(self.b.case1['task_success'])
        self.assertFalse(self.b.case1['autonomous_task_verified'])
        self.assertFalse(self.b.load_may_be_held)
        self.assertEqual(self.frames, 12)
        disk = json.loads((self.b.work/self.b.case1['artifact']).read_text())
        self.assertEqual(len(disk['events']), 24)
        self.assertEqual({x['source'] for x in disk['events'] if 'source' in x}, {'human_operator'})

    def test_readonly_may_prepare_plan_but_cannot_execute(self):
        self.setup_task(); token = self.plan(); self.engine.allow_motion = False
        self.assertEqual(self.execute(token)['error']['code'], 'READ_ONLY_SESSION')
        self.assertEqual(self.motions, 0)

    def test_no_bypass_no_wrong_executor_no_plan_replay(self):
        self.setup_task()
        for name, inp in [('gripper.command', {'command':'open'}), ('motion.plan_jog', {'key':'r'})]:
            result = self.call(name, inp, execute=name=='gripper.command')
            self.assertEqual(result['error']['code'], 'TASK_OWNS_MOTION')
        token = self.plan()
        self.assertEqual(self.call('cup.reveal', {'plan_id':token}, True)['error']['code'], 'WRONG_PLAN_EXECUTOR')
        self.assertEqual(self.execute(token)['error']['code'], 'PLAN_INVALID')
        token = self.plan(); self.execute(token)
        self.assertEqual(self.execute(token)['error']['code'], 'PLAN_INVALID')
        self.assertEqual(self.motions, 1)

    def test_negative_operator_check_blocks_release_and_following_moves(self):
        self.setup_task(); self.execute(self.plan())
        self.assertEqual(self.confirm(False)['status'], 'rejected')
        self.assertEqual(self.b.case1['state'], 'blocked')
        self.assertEqual(self.call('task.case1.plan', {'task_id':self.tid,'operator':'tester','scene_unchanged':True})['error']['code'], 'TASK_NOT_READY')
        self.assertEqual(self.motions, 1)

    def test_wrong_or_premature_confirmation_cannot_skip_steps(self):
        self.setup_task()
        self.assertEqual(self.confirm()['error']['code'], 'CHECKPOINT_MISMATCH')
        self.execute(self.plan())
        result = self.call('task.case1.confirm', {'task_id':self.tid,'step':'lower','check':'cup_supported_at_original_parking',
                                               'operator':'tester','passed':True})
        self.assertEqual(result['error']['code'], 'CHECKPOINT_MISMATCH')
        self.assertEqual(self.b.case1['index'], 0)

    def test_stale_or_wrong_object_pose_rejected_without_motion(self):
        self.b.object_observations['die']['expires'] = 0
        result = self.call('dice.select_white', {'observation_id':'die','operator':'tester','white_confirmed':True})
        self.assertEqual(result['error']['code'], 'OBSERVATION_EXPIRED')
        result = self.call('dice.select_white', {'observation_id':'cup','operator':'tester','white_confirmed':True})
        self.assertEqual(result['error']['code'], 'OBSERVATION_NOT_FOUND')
        self.assertEqual(self.motions, 0)

    def test_missing_level_support_confirmation_is_rejected_without_table(self):
        self.call('dice.select_white', {'observation_id':'die','operator':'tester','white_confirmed':True})
        result = self.call('task.case1.start', {'calibration_id':self.b.calibration_id,
            'horizontal_support_confirmed':False, 'cup_observation_id':'cup', 'die_observation_id':'die',
            'profile':profile(),'operator':'tester','scene_confirmed':True,'hands_empty':True})
        self.assertEqual(result['error']['code'], 'SUPPORT_UNCONFIRMED')
        self.assertEqual(self.motions, 0)

    def test_standalone_linear_plan_uses_explicit_base_or_neutral_axes(self):
        self.b.base_arm = pose_from_xyzrpy([.2,.1,.3,.4,0,.5])
        for frame in ('base_link', 'left_neutral'):
            result = self.call('motion.plan_linear', {'frame':frame,'calibration_id':self.b.calibration_id,'delta_m':[0,0,.005]})
            self.assertEqual(result['status'], 'planned', result)
            info = result['data']['summary']
            delta = np.array(info['target_tcp_base'])[:3,3]-np.array(info['start_tcp_base'])[:3,3]
            expected = np.array([0,0,.005]) if frame == 'base_link' else self.b.base_arm[:3,:3] @ [0,0,.005]
            np.testing.assert_allclose(delta, expected, atol=1e-9)
        self.assertEqual(self.motions, 0)

    def test_controller_failure_latches_fault_and_preserves_load_intent(self):
        self.setup_task()
        for _ in range(3): self.execute(self.plan()); self.confirm()
        self.b.gripper.execute = Mock(side_effect=RuntimeError('feedback lost'))
        failed = self.execute(self.plan())
        self.assertEqual(failed['status'], 'failed', failed)
        self.assertTrue(self.b.load_may_be_held)
        self.assertEqual(self.b.case1['state'], 'blocked')
        self.assertIsNotNone(self.engine.fault)
        self.assertEqual(self.call('task.case1.status', {'task_id':self.tid})['status'], 'observed')
        self.assertEqual(self.call('session.close')['error']['code'], 'OBJECT_SUPPORT_REQUIRED')

    def test_joint_or_gripper_drift_prevents_operator_confirmation(self):
        self.setup_task(); self.execute(self.plan()); self.grip += .1
        result = self.confirm()
        self.assertEqual(result['error']['code'], 'GRIPPER_CHANGED')
        self.assertEqual(self.b.case1['index'], 0)

    def test_negative_scene_declaration_does_not_plan(self):
        self.setup_task()
        prior = self.native_plans
        result = self.call('task.case1.plan', {'task_id':self.tid,'operator':'tester','scene_unchanged':False})
        self.assertEqual(result['error']['code'], 'SCENE_CHANGED')
        self.assertEqual(self.native_plans, prior)

    def test_missing_preflight_blocks_first_plan_and_failed_preview_invalidates_old_one(self):
        self.setup_task(); self.b.case1.pop('preflight')
        result = self.call('task.case1.plan', {'task_id':self.tid,'operator':'tester','scene_unchanged':True})
        self.assertEqual(result['error']['code'], 'PREFLIGHT_REQUIRED')
        self.b.case1['preflight'] = {'old':True}
        self.b.robot.plan = Mock(side_effect=ValueError('unreachable'))
        failed = self.call('task.case1.preview', {'task_id':self.tid,'operator':'tester','scene_unchanged':True})
        self.assertEqual(failed['status'], 'rejected')
        self.assertNotIn('preflight', self.b.case1)
        self.assertEqual(self.motions, 0)

    def test_native_planner_detour_is_rejected_before_any_effect(self):
        self.setup_task()
        def detour(group, state, goal):
            tr = self.native_plan(group, state, goal)
            mid = Point(); mid.positions = ((np.array(tr.points[0].positions)+tr.points[1].positions)/2).tolist()
            mid.positions[1] += .02
            mid.velocities = [0.]*6; mid.accelerations = [0.]*6; mid.time_from_start.nanosec = 500000000
            tr.points.insert(1, mid)
            return tr
        self.b.robot.plan = detour
        failed = self.call('task.case1.preview', {'task_id':self.tid,'operator':'tester','scene_unchanged':True})
        self.assertEqual(failed['status'], 'rejected', failed)
        self.assertNotIn('preflight', self.b.case1)
        self.assertEqual(self.motions, 0)

    def test_live_path_deviation_stops_task_without_release(self):
        self.setup_task()
        for _ in range(4): self.execute(self.plan()); self.confirm()
        token = self.plan()
        def deviate(*args):
            self.q[ARM_NAMES[0]] += .02
            self.b.robot.motion_observer(self.q)
        self.b.robot.execute = deviate
        failed = self.execute(token)
        self.assertEqual(failed['status'], 'failed', failed)
        self.assertEqual(self.b.case1['state'], 'blocked')
        self.assertTrue(self.b.load_may_be_held)
        self.assertEqual(self.grip, .5)
        self.assertIsNotNone(self.engine.fault)


if __name__ == '__main__': unittest.main()
