import copy
from pathlib import Path
import sys
import types
import time
import xml.etree.ElementTree as ET
import unittest
from unittest.mock import patch
import numpy as np

from bright2.core.kinematics import ArmKinematics
from bright2.core.kinematics import InverseKinematicsError
from bright2.core.kinematics import target_link6
from bright2.core.kinematics import target_tcp_point
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.trajectory import prepare_trajectory
from bright2.adapters.ex001.robot import Robot
from bright2.adapters.ex001.robot import check_mode_status
from bright2.core.motion.home import prepare_home
from bright2.core.frames import pose_from_xyzrpy


def urdf(side):
    links=[f'{side}_arm_base_link']+[f'{side}_arm_link{i}' for i in range(1,7)]
    axes=['0 0 1','0 1 0','0 1 0','1 0 0','0 1 0','1 0 0']
    return '<robot name="test">'+''.join(
        f'<joint name="{side}_arm_joint{i+1}" type="revolute"><parent link="{links[i]}"/>'
        f'<child link="{links[i+1]}"/><origin xyz="0.1 0 0" rpy="0 0 0"/><axis xyz="{axes[i]}"/>'
        '<limit lower="-3.14" upper="3.14" velocity="1.0"/></joint>' for i in range(6))+'</robot>'


class Trajectory:
    def __init__(self):self.joint_names=[];self.points=[]


class Point:
    def __init__(self):
        self.positions=[];self.velocities=[];self.accelerations=[]
        self.time_from_start=types.SimpleNamespace(sec=0,nanosec=0)


class RobotMotionTests(unittest.TestCase):
    def test_position_priority_constrains_tool_center_and_caps_rotation(self):
        # A fixed flange with a rotating offset tool: link-origin IK cannot
        # satisfy this request, whereas the TCP point must travel on a circle.
        k=ArmKinematics.__new__(ArmKinematics)
        k.zero=np.eye(4);k.lower=np.full(6,-.5);k.upper=np.full(6,.5)
        k.names=[f'joint{i}' for i in range(6)]
        k.fk=lambda q:pose_from_xyzrpy([0,0,0,0,0,float(q[0])])
        tcp=pose_from_xyzrpy([.214,0,-.006,0,0,0]);seed=np.zeros(6)
        desired=(k.fk([np.deg2rad(6),0,0,0,0,0])@tcp)[:3,3]
        answer,quality=k.inverse_tcp(desired,tcp,seed,10.)
        self.assertLess(np.linalg.norm((k.fk(answer)@tcp)[:3,3]-desired),.001)
        self.assertGreater(np.degrees(quality['rotation_error_rad']),5.)
        self.assertLessEqual(np.degrees(quality['rotation_error_rad']),10.)
        with self.assertRaises(InverseKinematicsError) as caught:
            k.inverse_tcp(desired,tcp,seed,2.)
        self.assertEqual(caught.exception.diagnostics['orientation_limit_deg'],2.)
        self.assertTrue(np.isfinite(caught.exception.diagnostics['position_error_m']))

    def test_tcp_target_frame_conversion_and_invalid_orientation_limit(self):
        transform=pose_from_xyzrpy([.2,.1,.3,.1,.2,.3]);point=np.array([.3,-.1,.6])
        neutral=target_tcp_point({'T_head_neutral_candidate':transform},point)
        np.testing.assert_allclose((transform@np.r_[neutral,1.])[:3],point,atol=1e-12)
        k=ArmKinematics(urdf('left'),'left')
        for limit in (0.,11.,float('nan')):
            with self.assertRaises(ValueError):k.inverse_tcp(neutral,np.eye(4),np.zeros(6),limit)

    def test_fk_and_inverse_with_nonzero_target(self):
        k=ArmKinematics(urdf('left'),'left')
        np.testing.assert_allclose(k.zero[:3,3],[.6,0,0])
        desired=k.neutral_pose([.1,.4,-.6,.1,.1,-.1])
        result,quality=k.inverse(desired,np.array([0.,.2,-.3,0.,0.,0.]))
        np.testing.assert_allclose(k.neutral_pose(result),desired,atol=1e-4)
        self.assertLess(quality['position_error_m'],.001)

    def test_zero_offset_tcp_and_orientation_preserved(self):
        a=pose_from_xyzrpy([.2,.1,.3,.1,.2,.3]);tcp=pose_from_xyzrpy([.214,0,-.006,0,0,0])
        current=pose_from_xyzrpy([.1,.2,.1,.2,.1,.3]);point=[.15,-.1,.65]
        target=target_link6({'T_head_neutral_candidate':a,'T_link6_tcp_assumed':tcp},point,current)
        np.testing.assert_allclose((a@target@tcp)[:3,3],point,atol=1e-12)
        np.testing.assert_allclose((target@tcp)[:3,:3],(current@tcp)[:3,:3],atol=1e-12)



    def test_prepared_trajectory_holds_inactive_arm_and_rejects_bad_planner_output(self):
        msgs = types.ModuleType('trajectory_msgs.msg')
        msgs.JointTrajectory = Trajectory; msgs.JointTrajectoryPoint = Point
        parent = types.ModuleType('trajectory_msgs'); parent.msg = msgs
        models = {side: (ArmKinematics(urdf(side), side), np.eye(4)) for side in ('left', 'right')}
        start = dict.fromkeys(ARM_NAMES, 0.)
        for side in ('left', 'right'):
            goal = {n: (.1 if n.endswith('1') else 0.) for n in models[side][0].names}
            def source():
                t = Trajectory(); t.joint_names = list(ARM_NAMES)
                for seconds, state in ((0, start), (1, {**start, **goal})):
                    point = Point(); point.positions = [state[n] for n in t.joint_names]
                    point.velocities = [0.] * 12; point.accelerations = [0.] * 12
                    point.time_from_start.sec = seconds; t.points.append(point)
                return t
            with patch.dict(sys.modules, {'trajectory_msgs': parent, 'trajectory_msgs.msg': msgs}):
                output = prepare_trajectory(source(), start, goal, models)
                inactive = slice(6, 12) if side == 'left' else slice(0, 6)
                for point in output.points:
                    np.testing.assert_equal(point.positions[inactive], [0.] * 6)
                for field in ('positions', 'velocities', 'accelerations'):
                    bad = source(); index = 6 if side == 'left' else 0
                    getattr(bad.points[-1], field)[index] = .1
                    metrics = {}
                    adjusted = prepare_trajectory(bad, start, goal, models, diagnostics=metrics)
                    key = {'positions': 'max_position_delta_rad', 'velocities': 'max_velocity_rad_s',
                           'accelerations': 'max_acceleration_rad_s2'}[field]
                    self.assertAlmostEqual(metrics['inactive_planner_motion'][key], .1)
                    self.assertTrue(all(getattr(p, field)[index] == 0. for p in adjusted.points))
                shifted = source()
                name = models[side][0].names[0]
                index = ARM_NAMES.index(name)
                shifted.points[0].positions[index] += .01
                shifted.points[-1].positions[index] += .02
                metrics = {}
                prepare_trajectory(shifted, start, goal, models, diagnostics=metrics)
                endpoints = metrics['native_endpoints'][0]
                self.assertAlmostEqual(endpoints['start_delta_rad'][name], .01)
                self.assertAlmostEqual(endpoints['goal_delta_rad'][name], .02)
                bad = source(); bad.points[-1].time_from_start.sec = 0
                with self.assertRaisesRegex(RuntimeError, 'timing'):
                    prepare_trajectory(bad, start, goal, models)

    def exercise_action(self,success, *, verify_final_joints=True):
        class Future:
            def __init__(self,value):self.value=value
            def done(self):return True
            def result(self):return self.value
        class Handle:
            accepted=True
            canceled=False
            def get_result_async(self):return Future(types.SimpleNamespace(status=4 if success else 6,result=types.SimpleNamespace(error_code=0 if success else -4)))
            def cancel_goal_async(self):self.canceled=True;return Future(None)
        handle=Handle();sent=[]
        class Client:
            def __init__(self,*a):pass
            def wait_for_server(self,**kw):return True
            def send_goal_async(self, request, feedback_callback):
                sent.append(request)
                feedback_callback(types.SimpleNamespace(feedback=types.SimpleNamespace(
                    joint_names=[ARM_NAMES[0]], error=types.SimpleNamespace(positions=[.12]))))
                return Future(handle)
            def destroy(self):pass
        class Goal:
            def __init__(self):self.path_tolerance=[];self.goal_tolerance=[];self.goal_time_tolerance=types.SimpleNamespace(sec=0)
        modules={n:types.ModuleType(n) for n in ('rclpy','rclpy.action','control_msgs','control_msgs.action','control_msgs.msg')}
        modules['rclpy.action'].ActionClient=Client
        modules['control_msgs.action'].FollowJointTrajectory=types.SimpleNamespace(Goal=Goal)
        modules['control_msgs.msg'].JointTolerance=types.SimpleNamespace
        robot=Robot.__new__(Robot);robot.node=object();robot.spin=lambda *a:None
        robot.mode=types.SimpleNamespace(mode=29,ready=True);robot.mode_received=time.monotonic()
        start={n:0. for n in ARM_NAMES};end=dict(start);end[ARM_NAMES[0]]=.1
        measured = end if verify_final_joints else start
        reads=iter([start,measured]);robot.check_body=lambda:next(reads)
        trajectory=Trajectory();point=Point();point.time_from_start.sec=2;trajectory.points=[point]
        with patch.dict(sys.modules,modules):
            if success:robot.execute(trajectory,start,end,verify_final_joints=verify_final_joints)
            else:
                with self.assertRaises(RuntimeError):robot.execute(trajectory,start,end,verify_final_joints=verify_final_joints)
        self.assertEqual(handle.canceled,not success)
        for tolerances in (sent[0].path_tolerance, sent[0].goal_tolerance):
            self.assertEqual([tol.name for tol in tolerances], ARM_NAMES)
            self.assertTrue(all(tol.position == -1. for tol in tolerances))
        self.assertEqual(robot.execution_tracking['max_abs_path_error_rad'][ARM_NAMES[0]], .12)
        if success:
            self.assertAlmostEqual(robot.execution_tracking['final_goal_error_rad'][ARM_NAMES[0]],
                                   end[ARM_NAMES[0]] - measured[ARM_NAMES[0]])

    def test_successful_action_verifies_feedback(self):self.exercise_action(True)

    def test_controller_completion_mode_still_requires_success(self):
        self.exercise_action(True, verify_final_joints=False)
        self.exercise_action(False, verify_final_joints=False)

    def test_failed_action_cancels_goal(self):self.exercise_action(False)

    def test_one_hz_status_jitter_does_not_abort(self):
        ready=types.SimpleNamespace(mode=29,ready=True)
        # 150 seconds of 1 Hz publication with delayed delivery, sampled at 50 Hz.
        last_received=0.
        for now in np.arange(0.,150.,.02):
            if now-last_received>=1.08:last_received=float(now)
            check_mode_status(ready,float(now)-last_received)
        check_mode_status(ready,1.000144176010508)  # Observed production interval.

    def test_actual_mode_loss_and_status_outage_still_abort(self):
        for mode,age,message in [
            (types.SimpleNamespace(mode=1,ready=True),.01,'mode changed'),
            (types.SimpleNamespace(mode=29,ready=False),.01,'not ready'),
            (types.SimpleNamespace(mode=29,ready=True),3.01,'status stale'),
            (None,0.,'status missing'),
        ]:
            with self.subTest(message=message):
                with self.assertRaisesRegex(RuntimeError,message):check_mode_status(mode,age)

    def test_home_recovery_plans_current_pose_without_camera(self):
        msgs=types.ModuleType('trajectory_msgs.msg');msgs.JointTrajectory=Trajectory;msgs.JointTrajectoryPoint=Point
        parent=types.ModuleType('trajectory_msgs');parent.msg=msgs
        root=ET.fromstring(urdf('left'))
        root.extend(list(ET.fromstring(urdf('right'))));xml=ET.tostring(root,encoding='unicode')
        state={n:0. for n in ARM_NAMES};state['left_arm_joint1']=.5
        class HomeRobot:
            messages={'joints':[True]}
            def check_body(self):return dict(state)
            def plan(self,group,start,goal):
                self.group=group
                t=Trajectory();t.joint_names=list(goal)
                for seconds,q in ((0,start),(2,goal)):
                    p=Point();p.positions=[q[n] for n in t.joint_names];p.velocities=[0.]*len(t.joint_names);p.accelerations=[0.]*len(t.joint_names);p.time_from_start.sec=seconds;t.points.append(p)
                return t
        solution={'pairs':{s:{'robot_mapping_candidate':{'T_link6_tcp_assumed':np.eye(4)}} for s in ('left','right')}}
        robot=HomeRobot()
        with patch.dict(sys.modules,{'trajectory_msgs':parent,'trajectory_msgs.msg':msgs}):
            sequence,target,report=prepare_home(robot,solution,xml)
        self.assertIsNone(target)
        self.assertEqual(robot.group,'dual_arm')
        self.assertEqual(len(sequence),1)
        self.assertEqual(sequence[0]['start']['left_arm_joint1'],.5)
        self.assertTrue(all(sequence[0]['goal'][n]==0 for n in ARM_NAMES))
        self.assertEqual(sequence[0]['trajectory'].joint_names,ARM_NAMES)


if __name__=='__main__':unittest.main()
