import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from bright2.core.frames import pose_from_xyzrpy
from scipy.spatial.transform import Rotation
from bright2.core.motion.direct import PoseRamp, target_pose, command_pose, pose_error
from bright2.adapters.ex001.direct import run
from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError
from bright2.execution.dispatcher import Engine


class DirectMotionTests(unittest.TestCase):
    def test_tcp_compensation_roundtrip_in_rotated_neutral_frame(self):
        base = pose_from_xyzrpy([.2,.1,.8,.1,-.3,.7])
        tcp = pose_from_xyzrpy([.2,0,.01,.2,0,.1])
        start = base @ pose_from_xyzrpy([.1,.2,.3,.4,.1,-.2]) @ tcp
        quaternion = Rotation.from_matrix((np.linalg.inv(base)@start)[:3,:3]).as_quat()
        target = target_pose(base,[.3,-.2,.1],quaternion)
        command = command_pose(target,base,tcp)
        np.testing.assert_allclose(base@command@tcp,target,atol=1e-12)
        np.testing.assert_allclose((np.linalg.inv(base)@target)[:3,3],[.3,-.2,.1],atol=1e-12)
        self.assertGreater(np.linalg.norm(command[:3,3]-np.array([.3,-.2,.1])),.1)

    def test_explicit_orientation_has_no_cup_policy(self):
        quaternion=Rotation.from_euler('xyz',[.4,-.3,.7]).as_quat()
        target=target_pose(np.eye(4),[0.,0.,.2],quaternion)
        np.testing.assert_allclose(target[:3,:3],Rotation.from_quat(quaternion).as_matrix())
        for invalid in ([0,0,0,0],[0,0,0,2],[0,0,float('nan'),1],[0,0,1]):
            with self.assertRaises(ValueError):target_pose(np.eye(4),[.1,0,0],invalid)
        np.testing.assert_allclose(target_pose(np.eye(4),[0,0,.2],-quaternion),target)

    def test_ramp_endpoints_and_speed_bound(self):
        start=np.eye(4); end=pose_from_xyzrpy([.1,.02,.03,0,0,.2]); ramp=PoseRamp(start,end,.02)
        np.testing.assert_allclose(ramp.at(0),start,atol=1e-12)
        np.testing.assert_allclose(ramp.at(ramp.duration),end,atol=1e-12)
        times=np.linspace(0,ramp.duration,501)
        points=np.array([ramp.at(t)[:3,3] for t in times])
        self.assertLessEqual(np.linalg.norm(np.diff(points,axis=0),axis=1).max()/(times[1]-times[0]),.020001)
        for speed in (0,float('nan'),.1):
            with self.assertRaises(ValueError):PoseRamp(start,end,speed)

    def args(self):return dict(arm='left',frame='left_neutral',position_m=[.1,0,0],quaternion_xyzw=[0,0,0,1],calibration_id='a'*64)

    def test_direct_motion_requires_execute_and_allow_motion(self):
        with self.assertRaises(CapabilityError):validate_call('motion.move_target',self.args(),False)
        backend=Mock(); backend.observation_pending=False; engine=Engine(backend,allow_motion=False)
        answer=engine.dispatch(dict(capability='motion.move_target',input=self.args(),execute=True,request_id='direct'))
        self.assertEqual(answer['error']['code'],'READ_ONLY_SESSION')
        backend.prepare_direct.assert_not_called()

    def test_direct_dispatch_bypasses_plan_and_stops_after_failure(self):
        backend=Mock(); backend.observation_pending=False
        backend.move_target.side_effect=RuntimeError('direct feedback timeout')
        backend.stop.return_value={'idle_confirmed':True}
        engine=Engine(backend,allow_motion=True)
        answer=engine.dispatch(dict(capability='motion.move_target',input=self.args(),execute=True,request_id='direct'))
        self.assertEqual(answer['error']['code'],'EXECUTION_FAILED')
        backend.plan.assert_not_called(); backend.stop.assert_called_once()

    def exercise_run(self, reaches):
        start=np.eye(4); target=pose_from_xyzrpy([.01,0,0,0,0,0]); ramp=PoseRamp(start,target)
        clock=[0.]; stream=SimpleNamespace(commands={'left':start.copy(),'right':start.copy()},publish=Mock())
        robot=SimpleNamespace(pose_stream=stream, spin=lambda seconds: clock.__setitem__(0,clock[0]+.02),
                              check_body=Mock(), controllers=lambda:{'dual_arm_cartesian_controller':'active'})
        backend=SimpleNamespace(robot=robot,enable=Mock(),load_may_be_held=False,selected_arm="left")
        prepared=dict(arm='left',start={},commands={'left':start.copy(),'right':start.copy()},ramp=ramp,
                      base_neutral=np.eye(4),tcp=np.eye(4),target_command=target,gripper_start=1.)
        actual=lambda *a: stream.commands['left'] if reaches else pose_from_xyzrpy([-.1,0,0,0,0,0])
        with patch('bright2.adapters.ex001.direct.time.monotonic',side_effect=lambda:clock[0]), \
             patch('bright2.adapters.ex001.direct.feedback',side_effect=actual):
            if reaches:
                result=run(backend,prepared,{})
                self.assertLess(result['position_error_m'],1e-12)
            else:
                with self.assertRaisesRegex(RuntimeError,'not reached'):run(backend,prepared,{})
        np.testing.assert_array_equal(stream.commands['right'],start)
        backend.enable.assert_called_once_with({},mode=6)

    def test_run_holds_other_arm_and_checks_arrival(self):self.exercise_run(True)
    def test_no_arrival_is_failure_not_publish_success(self):self.exercise_run(False)

    def test_gripper_enable_retains_direct_mode_and_stream(self):
        from bright2.adapters.ex001.context import RosBackend
        backend=RosBackend.__new__(RosBackend)
        stream=Mock()
        backend.robot=SimpleNamespace(active=True,expected_mode=6,pose_stream=stream,spin=Mock(),
                                      check_body=Mock(),enable_test=Mock(),activate_motion_mode=Mock())
        backend.enable({})
        backend.robot.enable_test.assert_not_called()
        backend.robot.activate_motion_mode.assert_not_called()
        stream.close.assert_not_called()

    def test_switch_to_trajectory_releases_direct_stream(self):
        from bright2.adapters.ex001.context import RosBackend
        from bright2.core.motion.constants import ARM_NAMES
        backend=RosBackend.__new__(RosBackend); q=dict.fromkeys(ARM_NAMES,0.); stream=Mock()
        backend.robot=SimpleNamespace(active=True,expected_mode=6,pose_stream=stream,spin=Mock(),
                                      check_body=Mock(return_value=q),enable_test=Mock(),activate_motion_mode=Mock())
        backend.enable(q,mode=29)
        stream.close.assert_called_once(); self.assertIsNone(backend.robot.pose_stream)
        backend.robot.activate_motion_mode.assert_called_once_with(29)

    def test_pose_stream_publishes_both_arms_with_same_stamp(self):
        import sys, types
        from bright2.adapters.ex001.direct import PoseStream
        def message():return SimpleNamespace(header=SimpleNamespace(stamp=None,frame_id=''),
                         pose=SimpleNamespace(position=SimpleNamespace(),orientation=SimpleNamespace()))
        messages=types.ModuleType('geometry_msgs.msg'); messages.PoseStamped=message
        pubs={}; stamp=object()
        def publisher(kind,topic,depth):
            pubs[topic]=Mock();return pubs[topic]
        node=SimpleNamespace(create_publisher=publisher,
             get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:stamp)),destroy_publisher=Mock())
        with patch.dict(sys.modules,{'geometry_msgs.msg':messages}):
            stream=PoseStream(SimpleNamespace(node=node),{'left':np.eye(4),'right':pose_from_xyzrpy([.2,0,0,0,0,.1])})
            stream.publish(force=True)
            sent=[p.publish.call_args.args[0] for p in pubs.values()]
            self.assertEqual(len(sent),2)
            self.assertTrue(all(m.header.stamp is stamp for m in sent))
            self.assertAlmostEqual(sent[1].pose.position.x,.2)
            stream.close();self.assertEqual(node.destroy_publisher.call_count,2)
