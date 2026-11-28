"""Arm routing and isolation using real kernels with offline planners/controllers."""
import copy
import math
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError
from bright2.core.motion import arm as motion, cartesian
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.kinematics import ArmKinematics
from bright2.core.frames import pose_from_xyzrpy
from bright2.adapters.ex001 import gripper as grip, held_shake
from tests.contract import robot_fixture as c1
from tests.unit.test_robot_motion import urdf


class ArmContractTests(unittest.TestCase):
    def test_arm_is_required_and_execution_cannot_override_it(self):
        cases = [('motion.plan_jog', {'key':'r'}), ('motion.plan_wrist_shake', {}),
                 ('motion.plan_cup', {'position_m':[0,0,0], 'opening_direction':[0,0,-1], 'frame':'right_neutral','calibration_id':'a'*64}),
                 ('motion.plan_linear', {'delta_m':[0,0,.005], 'frame':'right_neutral','calibration_id':'a'*64}),
                 ('gripper.command', {'command':'open'})]
        for name, args in cases:
            execute = name == 'gripper.command'
            for side in (None, 'both', 'auto', ''):
                bad = dict(args) if side is None else dict(args, arm=side)
                with self.subTest(name=name, side=side), self.assertRaises(CapabilityError):
                    validate_call(name, bad, execute)
            for side in ('left','right'):
                validate_call(name, dict(args, arm=side), execute)
        with self.assertRaises(CapabilityError):
            validate_call('motion.execute', {'plan_id':'p-valid','arm':'right'}, True)
        validate_call('motion.plan_home', {'load':'empty'})
        with self.assertRaises(CapabilityError):
            validate_call('motion.plan_home', {'load':'empty','arm':'right'})

    def test_absolute_target_uses_selected_neutral_model_and_arrival_feedback(self):
        models = {s:(ArmKinematics(urdf(s),s), pose_from_xyzrpy([.08,.02,0,0,0,0])) for s in ('left','right')}
        for side in ('left','right'):
            state = dict.fromkeys(ARM_NAMES,0.); kin,tcp = models[side]
            seed = np.array([.1,.3,-.6,.1,.1,.1]); state.update(zip(kin.names,seed))
            target_q=seed.copy(); target_q[0]+=.02
            point=(kin.neutral_pose(target_q) @ tcp)[:3,3]
            base=pose_from_xyzrpy([.1,-.2,.5,.3,.1,.4])
            goal,info=motion.make_absolute_goal(models,base,state,point,orientation='keep',arm=side)
            self.assertEqual(set(goal),set(kin.names)); self.assertEqual(info['frame'],side+'_neutral')
            actual=dict(state);actual.update(goal)
            feedback=motion.arrival_sample(models,base,goal,info,actual)
            self.assertLess(feedback['tcp_error_m'],.001)
            self.assertTrue(feedback['worst_joint'].startswith(side+'_'))

    def test_gripper_parameters_and_feedback_reject_the_other_arm(self):
        for side in ('left','right'):
            values={'gripper_joint_name':side+'_arm_gripper','normalize_command':False,
                    'initial_joint_position_enabled':False,'joint_position_limit_lower':0.,'joint_position_limit_upper':1.53}
            grip.validate_parameters(values,side)
            message=types.SimpleNamespace(name=[side+'_arm_gripper'],position=[.5],effort=[])
            self.assertEqual(grip.decode_feedback(1.,message,1.1,side)['position_rad'],.5)
            other='right' if side=='left' else 'left'
            with self.assertRaises(RuntimeError): grip.validate_parameters(values,other)
            with self.assertRaises(RuntimeError): grip.decode_feedback(1.,message,1.1,other)

    def test_right_gripper_only_activates_publishes_and_cleans_right_controller(self):
        calls=[]; published=[]; states={'left_gripper_controller':'active','right_gripper_controller':'inactive'}
        class Request:
            STRICT=2
            def __init__(self): self.timeout=types.SimpleNamespace(sec=0)
        kind=types.SimpleNamespace(Request=Request)
        msgs=types.ModuleType('std_msgs.msg');msgs.Float64MultiArray=lambda **kw:kw
        services=types.ModuleType('controller_manager_msgs.srv');services.SwitchController=kind
        publisher=types.SimpleNamespace(get_subscription_count=lambda:1,publish=published.append)
        def call(kind,name,request):
            calls.append((list(request.activate_controllers),list(request.deactivate_controllers)))
            for controller in request.activate_controllers: states[controller]='active'
            for controller in request.deactivate_controllers: states[controller]='inactive'
            return types.SimpleNamespace(ok=True)
        node=types.SimpleNamespace(create_publisher=Mock(return_value=publisher))
        g=grip.Gripper.__new__(grip.Gripper);g.arm='right';g.activated_by_us=False;g.publisher=None
        g.state=lambda:{'position_rad':.5}
        g.robot=types.SimpleNamespace(check_mode=Mock(),controllers=lambda:states,call=call,node=node)
        with patch.dict('sys.modules',{'std_msgs.msg':msgs,'controller_manager_msgs.srv':services}):
            g.activate();g.send(.6);g.cleanup()
        self.assertEqual(node.create_publisher.call_args.args[1],'/right_gripper_controller/commands')
        self.assertEqual(calls,[(['right_gripper_controller'],[]),([],['right_gripper_controller'])])
        self.assertEqual(states['left_gripper_controller'],'active');self.assertEqual(published,[{'data':[.6]}])


class ArmBackendTests(unittest.TestCase):
    native_plan=c1.RobotFixture.native_plan
    observe=c1.RobotFixture.observe
    move=c1.RobotFixture.move
    gripper_move=c1.RobotFixture.gripper_move
    capture=c1.RobotFixture.capture

    def setUp(self):
        c1.RobotFixture.setUp(self)
        self.b.xml='offline model supplied through patched base transform'
        self.b.grippers['left'].arm='left'
        self.b.grippers['right']=copy.copy(self.b.gripper)
        self.b.grippers['right'].arm='right'
        self.b.grippers['right'].verify=Mock()
        self.b.grippers['right'].cleanup=Mock(return_value={})
        self.b.grippers['right'].execute=Mock(side_effect=self.gripper_move)
        patcher=patch('bright2.adapters.ex001.context.base_to_arm',return_value=np.eye(4))
        patcher.start();self.addCleanup(patcher.stop)
        self.groups=[]
        def native(group,state,goal):
            self.groups.append(group)
            return self.native_plan(group,state,goal)
        self.b.robot.plan=native
        for record in self.b.object_observations.values():
            record['data']['object_frames']['right_neutral']=copy.deepcopy(record['data']['object_frames']['left_neutral'])
        self.q.update(zip(ARM_NAMES[6:9],[0.,-.2,.2]))
        for record in self.b.object_observations.values():record['initial']=dict(self.q)

    def call(self,name,inputs=None,execute=False):
        # Shared left regression scenarios explicitly run against right-arm contracts here.
        inputs=copy.deepcopy(inputs)
        if inputs and 'arm' in inputs: inputs['arm']='right'
        return c1.RobotFixture.call(self,name,inputs,execute)




    def test_right_jog_and_linear_plan_execute_and_keep_other_arm(self):
        before={n:self.q[n] for n in ARM_NAMES[:6]}
        for capability,inputs in [('motion.plan_jog',{'arm':'right','key':'r'}),
                                  ('motion.plan_linear',{'arm':'right','frame':'right_neutral','delta_m':[0,0,.005],
                                                        'calibration_id':self.b.calibration_id})]:
            result=self.call(capability,inputs)
            self.assertEqual(result['status'],'planned',result)
            self.assertEqual(result['data']['summary']['arm'],'right')
            execution=self.call('motion.execute',{'plan_id':result['data']['plan_id']},True)
            self.assertEqual(execution['status'],'succeeded',execution)
            self.assertEqual({n:self.q[n] for n in ARM_NAMES[:6]},before)
        self.assertEqual(set(self.groups),{'right_arm'})
        self.assertAlmostEqual(self.q['right_arm_joint3'],.21,places=6)

    def test_frame_mismatch_and_plan_arm_mismatch_have_no_effects(self):
        for capability,inputs in [('motion.plan_cup',{'position_m':[0,0,0],'opening_direction':[0,0,-1]}),
                                  ('motion.plan_linear',{'delta_m':[0,0,.005]})]:
            result=self.call(capability,dict(inputs,arm='right',frame='left_neutral',calibration_id=self.b.calibration_id))
            self.assertEqual(result['error']['code'],'ARM_FRAME_MISMATCH')
        result=self.call('motion.plan_jog',{'arm':'right','key':'r'})
        self.b.select_arm('left')
        rejected=self.call('motion.execute',{'plan_id':result['data']['plan_id']},True)
        self.assertEqual(rejected['error']['code'],'PLAN_ARM_MISMATCH')
        self.assertFalse(rejected['executed']);self.assertEqual(self.motions,0)

    def test_load_and_task_pin_arm_and_stop_preserves_both_controllers(self):
        result=self.call('gripper.command',{'arm':'right','command':'close'},True)
        self.assertEqual(result['status'],'unknown',result)
        self.assertTrue(self.b.load_may_be_held)
        with self.assertRaisesRegex(CapabilityError,'Release'):self.b.select_arm('left')
        with self.assertRaises(CapabilityError):self.b.close()
        self.b.stop()
        for g in self.b.grippers.values():g.cleanup.assert_not_called()
        self.b.load_may_be_held=False
        self.b.select_arm('left')
        self.assertEqual(self.b.selected_arm,'left')

    def test_gripper_stop_error_does_not_prevent_arm_stop(self):
        self.b.enabled=True
        for g in self.b.grippers.values():g.pending=True;g.stop=Mock()
        self.b.grippers['left'].stop.side_effect=RuntimeError('feedback lost')
        with self.assertRaisesRegex(RuntimeError,'feedback lost'):self.b.stop()
        self.b.grippers['right'].stop.assert_called_once()
        self.b.robot.stop_home.assert_called_once()

    def test_right_shake_requires_right_close_and_checks_right_controller(self):
        self.b.select_arm('right')
        right=self.b.gripper
        self.b.robot.controllers=lambda:{'left_gripper_controller':'active','right_gripper_controller':'inactive'}
        self.b.grippers['left'].last_completed_key='c'
        with self.assertRaises(ValueError):held_shake.require_closed_session(self.b.robot,right)
        right.last_completed_key='c';right.controller='right_gripper_controller'
        with self.assertRaises(RuntimeError):held_shake.require_closed_session(self.b.robot,right)
        self.b.robot.controllers=lambda:{'right_gripper_controller':'active'}
        held_shake.require_closed_session(self.b.robot,right)

    def test_right_spline_uses_right_joint_columns_and_detects_detour(self):
        start=self.q.copy();target=np.eye(4);target[:3,3]=[0.,-.2,.205]
        trajectory,goal,end,info=cartesian.plan_pose(self.b.robot,self.b.models,np.eye(4),start,target,arm='right')
        self.assertEqual(set(goal),set(ARM_NAMES[6:]))
        list(cartesian.sample_poses(trajectory,self.b.models,np.eye(4),arm='right'))
        trajectory.points[-1].positions[7]+=.02
        _, report = cartesian.inspect(trajectory,self.b.models,np.eye(4),np.array(info['start_tcp_base']),target,linear=True,arm='right')
        self.assertGreater(report['max_lateral_error_m'], .019)

    def test_state_reports_both_tcp_frames_and_grippers_after_switch(self):
        self.b.robot.mode_diagnostics=lambda:{'mode':1}
        for kin, _ in self.b.models.values():
            kin.neutral_pose=lambda q, k=kin: np.linalg.inv(k.zero) @ k.fk(q)
        self.b.select_arm('right')
        from bright2.adapters.ex001.context import RosBackend
        result=RosBackend.refresh_state(self.b)
        self.assertEqual(result['selected_arm'],'right')
        for side in ('left','right'):
            self.assertIn(side+'_tcp_base',result)
            self.assertIn(side+'_tcp_neutral',result)
            self.assertIn(side,result['grippers'])
        self.assertFalse(result['load_may_be_held'])

    def test_right_wrist_trajectory_and_feedback_do_not_move_left(self):
        models={s:(ArmKinematics(urdf(s),s),np.eye(4)) for s in ('left','right')}
        start=dict.fromkeys(ARM_NAMES,0.)
        limits={'right_arm_joint5':{'has_velocity_limits':True,'has_acceleration_limits':True,
                                  'max_velocity':6.77,'max_acceleration':6.77}}
        base=pose_from_xyzrpy([0,0,0,math.pi/2,0,0])
        trajectory,info=held_shake.prepare(self.b.robot,models,base,start,limits,7.,1.2,3,
            lambda robot,fn:fn(),arm='right')
        self.assertEqual(self.groups,['right_arm']);self.assertEqual(info['arm'],'right')
        for point in trajectory.points:
            np.testing.assert_array_equal(np.delete(point.positions,10),0.)
        state=dict(start)
        gripper=types.SimpleNamespace(arm='right',controller='right_gripper_controller',pending=False,
            last_completed_key='c',state=lambda:{'position_rad':.6})
        self.b.robot.controllers=lambda:{'right_gripper_controller':'active'}
        self.b.robot.messages={'joints':[(0.,None)]}
        self.b.robot.check_body=lambda:dict(state)
        def execute(trajectory,before,after, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            self.assertNotIn('right_arm_joint5',self.b.robot.fixed_step)
            self.assertTrue(set(ARM_NAMES[:6])<=self.b.robot.fixed_step.keys())
            for index,value in enumerate([0,5,-5,0]*3):
                state['right_arm_joint5']=math.radians(value)
                self.b.robot.messages['joints']=[(float(index+1),None)]
                self.b.robot.motion_observer(state)
        self.b.robot.execute=execute
        event={}
        held_shake.execute(self.b.robot,gripper,trajectory,start,info,event)
        self.assertEqual(event['feedback']['observed_cycles'],3)
        gripper.arm='left'
        with self.assertRaisesRegex(ValueError,'mismatch'):
            held_shake.execute(self.b.robot,gripper,trajectory,start,info,{})
