from collections import deque
import math
import time
from bright2.adapters.wallx.home_entry import require_no_launcher
from bright2.adapters.wallx.home_entry import load_vendor
from bright2.core.calibration import quaternion_pose
from bright2.core.motion.trajectory import PLANNER_VELOCITY_SCALE
from bright2.core.motion.trajectory import PLANNER_ACCELERATION_SCALE
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
from bright2.core.motion.constants import MODE_STATUS_TIMEOUT_S

def check_mode_status(mode,age_s,expected_mode=29):
    if mode is None:raise RuntimeError('control status missing')
    details=f'mode={mode.mode}, ready={mode.ready}, age={age_s:.3f}s, timeout={MODE_STATUS_TIMEOUT_S:.1f}s'
    if mode.mode!=expected_mode:raise RuntimeError('control mode changed: '+details)
    if not mode.ready:raise RuntimeError('controller not ready: '+details)
    if not math.isfinite(age_s) or age_s<0 or age_s>MODE_STATUS_TIMEOUT_S:
        raise RuntimeError('control status stale: '+details)


class Robot:
    def __init__(self):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from sensor_msgs.msg import CompressedImage
        from sensor_msgs.msg import CameraInfo
        from geometry_msgs.msg import PoseStamped
        from protocol.msg import ModeControllerEnabledStatus
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.ros=rclpy;self.node=rclpy.create_node('bright2_aruco_reach')
        self.messages={n:deque(maxlen=100) for n in ('joints','left','right','image','info')}
        self.mode=None;self.mode_received=0.;self.mode_history=deque(maxlen=32);self.mode_max_gap_s=0.;self.subs=[]
        for name,kind,topic in [('joints',JointState,'/joint_states'),('left',PoseStamped,'/left_arm/end_pose'),
             ('right',PoseStamped,'/right_arm/end_pose'),('image',CompressedImage,'/camera_head_front/color/image_raw/compressed'),
             ('info',CameraInfo,'/camera_head_front/color/camera_info')]:
            self.subs.append(self.node.create_subscription(kind,topic,
                lambda msg,name=name:self.messages[name].append((time.monotonic(),msg)),qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(ModeControllerEnabledStatus,
            '/realtime_controller_manager/mode_controller_enabled_status',self.on_mode,10))

    def on_mode(self,msg):
        now=time.monotonic()
        if self.mode is not None:self.mode_max_gap_s=max(self.mode_max_gap_s,now-self.mode_received)
        self.mode=msg;self.mode_received=now
        self.mode_history.append({'unix_time':time.time(),'mode':int(msg.mode),'ready':bool(msg.ready),
                                  'planner_status':int(msg.motion_planner_status)})

    def mode_diagnostics(self):
        return {'mode':None if self.mode is None else int(self.mode.mode),
                'ready':None if self.mode is None else bool(self.mode.ready),
                'age_s':None if self.mode is None else time.monotonic()-self.mode_received,
                'timeout_s':MODE_STATUS_TIMEOUT_S,'maximum_received_gap_s':self.mode_max_gap_s,
                'recent_status':list(self.mode_history)}

    def check_mode(self):
        check_mode_status(self.mode,time.monotonic()-self.mode_received)

    def spin(self,seconds=.02):self.ros.spin_once(self.node,timeout_sec=seconds)

    def call(self,kind,name,request,timeout=15):
        client=self.node.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('service unavailable: '+name)
            future=client.call_async(request);end=time.monotonic()+timeout
            while not future.done() and time.monotonic()<end:self.spin()
            if not future.done():raise TimeoutError('service timeout: '+name)
            answer=future.result()
            if answer is None:raise RuntimeError('empty service reply: '+name)
            return answer
        finally:self.node.destroy_client(client)

    def description(self):
        from rcl_interfaces.srv import GetParameters
        req=GetParameters.Request();req.names=['robot_description']
        response=self.call(GetParameters,'/robot_state_publisher/get_parameters',req)
        xml=response.values[0].string_value
        if '<robot' not in xml:raise RuntimeError('robot_description unavailable')
        return xml

    def state(self):
        if not self.messages['joints']:raise RuntimeError('missing joint state')
        received,msg=self.messages['joints'][-1]
        if time.monotonic()-received>.3:raise RuntimeError('stale joint state')
        q=dict(zip(msg.name,msg.position))
        if any(n not in q or not math.isfinite(q[n]) for n in ARM_NAMES+list(HOME_BODY)):
            raise RuntimeError('invalid joint feedback')
        return q

    def check_body(self):
        q=self.state()
        for name,value in HOME_BODY.items():
            tolerance=.001 if name=='lift_joint' else math.radians(.2)
            if abs(q[name]-value)>tolerance:raise RuntimeError(f'{name}={q[name]:.6f}, must remain at {value}')
        return q

    def snapshot(self):
        def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        end=time.monotonic()+15
        while time.monotonic()<end:
            self.spin()
            if not all(self.messages.values()):continue
            arrival,image=self.messages['image'][-1]
            if time.monotonic()-arrival>.3:continue
            target=stamp(image)
            matched={n:min(self.messages[n],key=lambda item:abs(stamp(item[1])-target))
                     for n in ('joints','left','right')}
            if max(abs(stamp(m)-target) for _,m in matched.values())>.08:continue
            self.check_body()
            info=self.messages['info'][-1][1]
            if info.header.frame_id!=image.header.frame_id:raise RuntimeError('camera info/image frame mismatch')
            joints=matched['joints'][1]
            poses={}
            for side in ('left','right'):
                m=matched[side][1]
                if m.header.frame_id!=side+'_arm_neutral':raise RuntimeError('unexpected feedback frame')
                p=m.pose.position;r=m.pose.orientation
                poses[side]=quaternion_pose([p.x,p.y,p.z],[r.x,r.y,r.z,r.w])
            return {'stamp':target,'joints':dict(zip(joints.name,joints.position)),
                    'poses':poses,'image':image,'info':info}
        raise RuntimeError('no synchronized observation within 15 seconds')

    def plan(self,group,start,goal):
        from x2robot_msgs.srv import TrajectoryPlanRequest
        request=TrajectoryPlanRequest.Request();request.group_name=group
        request.start_state_joint_names=list(start);request.start_states=[float(v) for v in start.values()]
        request.goal_state_joint_names=list(goal);request.goal_states=[float(v) for v in goal.values()]
        request.tolerance_above=[.0001]*len(goal);request.tolerance_below=[.0001]*len(goal)
        request.num_planning_attempts=3;request.allowed_planning_time=5.
        request.max_velocity_scaling_factor=PLANNER_VELOCITY_SCALE
        request.max_acceleration_scaling_factor=PLANNER_ACCELERATION_SCALE
        answer=self.call(TrajectoryPlanRequest,'/trajectory_planning',request,timeout=25)
        if answer.error_code!=1 or not answer.trajectory.points:
            raise RuntimeError(f'{group} planning failed: error_code={answer.error_code}')
        return answer.trajectory

    def switch(self,mode):
        from protocol.srv import SwitchControllerMode
        req=SwitchControllerMode.Request();req.mode=mode
        if self.call(SwitchControllerMode,'/realtime_controller_manager/switch_controller_mode',req,60).status!=1:
            raise RuntimeError(f'mode {mode} refused')

    def enable_test(self):
        from protocol.srv import InferenceControl
        from protocol.srv import HardwareEnabled
        from std_srvs.srv import SetBool
        vendor=load_vendor();require_no_launcher()
        for command in (vendor.STOP,vendor.CLOSE):
            req=InferenceControl.Request();req.infer_cmd=command;req.model_info_json=''
            if hasattr(req,'model_trigger_enabled'):req.model_trigger_enabled=False
            if not self.call(InferenceControl,vendor.INFER_SERVICE,req).success:raise RuntimeError('inference STOP/CLOSE failed')
        req=SetBool.Request();req.data=False
        if not self.call(SetBool,vendor.DATABRIDGE_SERVICE,req).success:raise RuntimeError('teleop forwarding disable failed')
        self.switch(1)
        req=HardwareEnabled.Request();req.enabled=True
        if not self.call(HardwareEnabled,'/realtime_controller_manager/hardware_enabled',req).res:
            raise RuntimeError('hardware enable failed')
        requested_at=time.monotonic();self.switch(29)
        end=time.monotonic()+10
        while time.monotonic()<end:
            self.spin()
            if self.mode is not None and self.mode_received>=requested_at and self.mode.mode==29 and self.mode.ready:
                self.check_mode();return
        raise RuntimeError('MoveIt mode did not become ready')

    def verify_execution_interfaces(self):
        # Resolve command types and services while still strictly read-only.
        from protocol.srv import InferenceControl
        from protocol.srv import HardwareEnabled
        from protocol.srv import SwitchControllerMode
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTolerance
        from rclpy.action import ActionClient
        from protocol.msg import EnumControllerMode
        from std_srvs.srv import SetBool
        vendor=load_vendor();require_no_launcher()
        if EnumControllerMode.CONTROLLER_MODE_MOVEIT!=29:raise RuntimeError('controller mode definitions changed')
        expected={vendor.INFER_SERVICE:'protocol/srv/InferenceControl',
                  vendor.HARDWARE_SERVICE:'protocol/srv/HardwareEnabled',
                  vendor.MODE_SERVICE:'protocol/srv/SwitchControllerMode',
                  vendor.DATABRIDGE_SERVICE:'std_srvs/srv/SetBool'}
        available=dict(self.node.get_service_names_and_types())
        for name,kind in expected.items():
            if kind not in available.get(name,[]):raise RuntimeError('missing execution interface: '+name)
        from rcl_interfaces.srv import GetParameters
        req=GetParameters.Request();req.names=['interpolation_method']
        reply=self.call(GetParameters,'/dual_arm_joint_trajectory_controller/get_parameters',req)
        if not reply.values or reply.values[0].string_value!='splines':
            raise RuntimeError('trajectory controller must use splines interpolation')
        client=ActionClient(self.node,FollowJointTrajectory,'/dual_arm_joint_trajectory_controller/follow_joint_trajectory')
        try:
            if not client.wait_for_server(timeout_sec=5):raise RuntimeError('trajectory action server unavailable')
        finally:client.destroy()

    def check_execution_start(self,q,start):
        if max(abs(q[n]-start[n]) for n in ARM_NAMES)>.03:
            raise RuntimeError('arm moved since planning')

    def execute(self,trajectory,start,goal):
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTolerance
        client=ActionClient(self.node,FollowJointTrajectory,'/dual_arm_joint_trajectory_controller/follow_joint_trajectory')
        handle=None;finished=False
        try:
            q=self.check_body()
            self.check_mode()
            self.check_execution_start(q,start)
            if not client.wait_for_server(timeout_sec=5):raise RuntimeError('trajectory action unavailable')
            request=FollowJointTrajectory.Goal();request.trajectory=trajectory
            for name in ARM_NAMES:
                path=JointTolerance();path.name=name;path.position=.08
                goal_tolerance=JointTolerance();goal_tolerance.name=name;goal_tolerance.position=.03
                request.path_tolerance.append(path);request.goal_tolerance.append(goal_tolerance)
            request.goal_time_tolerance.sec=3
            future=client.send_goal_async(request)
            end=time.monotonic()+5
            while not future.done() and time.monotonic()<end:self.spin()
            if not future.done():raise RuntimeError('trajectory acceptance timeout')
            handle=future.result()
            if not handle.accepted:raise RuntimeError('trajectory rejected')
            result=handle.get_result_async()
            duration=trajectory.points[-1].time_from_start.sec+trajectory.points[-1].time_from_start.nanosec*1e-9
            deadline=time.monotonic()+duration+10
            while not result.done() and time.monotonic()<deadline:
                self.spin();self.check_body()
                self.check_mode()
            if not result.done():raise TimeoutError('trajectory execution timeout')
            answer=result.result()
            if answer.status!=4 or answer.result.error_code!=0:raise RuntimeError(f'trajectory failed: {answer.status}/{answer.result.error_code}')
            deadline=time.monotonic()+3
            while time.monotonic()<deadline:
                self.spin();q=self.check_body();self.check_mode()
                if max(abs(q[n]-goal[n]) for n in ARM_NAMES)<.03:
                    finished=True;return
            raise RuntimeError('trajectory action ended but joint target not reached')
        finally:
            if handle is not None and not finished:
                try:
                    future=handle.cancel_goal_async();end=time.monotonic()+2
                    while not future.done() and time.monotonic()<end:self.spin()
                except Exception:pass
            client.destroy()

    def close(self):
        self.node.destroy_node();self.ros.shutdown()
