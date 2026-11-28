"""EX001 ArUco zero-offset TCP reach sequence; preview unless --execute is set."""
import argparse
from collections import deque
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .arm_kinematics import ArmKinematics, InverseKinematicsError, target_tcp_point
from .camera_pair_analysis import pose_delta
from .coordinate_frames import rigid
from .home_robot import require_no_launcher, load_vendor
from .table_calibration import fit_marker, quaternion_pose
from .smooth_trajectory import (retime,MAX_TCP_SPEED,MAX_JOINT_SPEED,MAX_JOINT_ACCELERATION,
                                PLANNER_VELOCITY_SCALE,PLANNER_ACCELERATION_SCALE)

ARM_NAMES=[f'{side}_arm_joint{i}' for side in ('left','right') for i in range(1,7)]
HOME_BODY={'lift_joint':.4,'head_pitch_joint':.24,'head_yaw_joint':0.}
MODE_STATUS_TIMEOUT_S=3.0  # Measured publisher cadence is 1 Hz, with normal jitter.
TCP_TARGET_TOLERANCE_M=.010  # Shared left/right arrival tolerance: 10 mm.
TCP_MAX_ORIENTATION_CHANGE_DEG=10.  # Position priority, relative to each starting TCP.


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
        from sensor_msgs.msg import JointState,CompressedImage,CameraInfo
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
        from protocol.srv import InferenceControl,HardwareEnabled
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
        from protocol.srv import InferenceControl,HardwareEnabled,SwitchControllerMode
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

    def execute(self,trajectory,start,goal):
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTolerance
        client=ActionClient(self.node,FollowJointTrajectory,'/dual_arm_joint_trajectory_controller/follow_joint_trajectory')
        handle=None;finished=False
        try:
            q=self.check_body()
            self.check_mode()
            if max(abs(q[n]-start[n]) for n in ARM_NAMES)>.03:raise RuntimeError('arm moved since planning')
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


def decode_marker(snapshot,solution):
    import cv2
    info=snapshot['info'];view=solution['reference_snapshot']['views']['head']
    k=np.array(info.k).reshape(3,3);d=np.array(info.d)
    if not np.allclose(k,view['K'],atol=1e-6) or not np.allclose(d,view['D'],atol=1e-6):raise RuntimeError('head camera intrinsics changed')
    image=cv2.imdecode(np.frombuffer(bytes(snapshot['image'].data),dtype=np.uint8),cv2.IMREAD_COLOR)
    if image is None or image.shape[:2]!=(info.height,info.width):raise RuntimeError('invalid head image')
    params=cv2.aruco.DetectorParameters();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),params)
    corners,ids,_=detector.detectMarkers(image)
    matches=[] if ids is None else np.flatnonzero(ids.ravel()==0)
    if len(matches)!=1:raise RuntimeError('头部相机没有看到唯一完整的 50 mm ArUco ID 0')
    pts=corners[int(matches[0])].reshape(4,2)
    pose,errors=fit_marker(pts,k,d,.05)
    if errors[0]>1.5:raise RuntimeError('marker reprojection error too high')
    return pose,image,pts


def prepare_trajectory(source,start,goal,models,max_tcp_speed=MAX_TCP_SPEED,
                       max_joint_speed=MAX_JOINT_SPEED,diagnostics=None):
    from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
    if len(source.joint_names)!=len(set(source.joint_names)) or not set(source.joint_names)<=set(ARM_NAMES):
        raise RuntimeError('planner returned unexpected joint names')
    if not set(goal)<=set(source.joint_names):raise RuntimeError('planner omitted commanded joints')
    output=JointTrajectory();output.joint_names=ARM_NAMES
    samples=[];times=[];velocities=[];accelerations=[]
    for p in source.points:
        if len(p.positions)!=len(source.joint_names) or not np.isfinite(p.positions).all():raise RuntimeError('invalid planned point')
        if any(len(values)!=len(source.joint_names) or not np.isfinite(values).all()
               for values in (p.velocities,p.accelerations)):
            raise RuntimeError('planner must supply finite velocities and accelerations')
        q=dict(start);q.update(zip(source.joint_names,p.positions))
        v=dict(zip(source.joint_names,p.velocities));a=dict(zip(source.joint_names,p.accelerations))
        if any(abs(q[n]-start[n])>1e-6 for n in ARM_NAMES if n not in goal):
            raise RuntimeError('planner attempted to move the inactive arm')
        if any(abs(v.get(n,0.))>1e-8 or abs(a.get(n,0.))>1e-8 for n in ARM_NAMES if n not in goal):
            raise RuntimeError('planner supplied motion derivatives for the inactive arm')
        samples.append(np.array([q[n] for n in ARM_NAMES]))
        velocities.append([v.get(n,0.) for n in ARM_NAMES]);accelerations.append([a.get(n,0.) for n in ARM_NAMES])
        times.append(p.time_from_start.sec+p.time_from_start.nanosec*1e-9)
    if len(samples)<2 or any(b<=a for a,b in zip(times,times[1:])):raise RuntimeError('invalid trajectory timing')
    if max(abs(samples[0][i]-start[n]) for i,n in enumerate(ARM_NAMES))>.005:raise RuntimeError('planner start differs from requested start')
    if max(abs(samples[-1][ARM_NAMES.index(n)]-goal[n]) for n in goal)>.002:raise RuntimeError('planner missed joint goal')
    # Begin at the requested resting pose; never insert an unverified 0.2 s move.
    samples[0]=np.array([start[n] for n in ARM_NAMES])
    times,samples,velocities,accelerations,metrics=retime(times,samples,velocities,accelerations,models,
        max_tcp_speed=max_tcp_speed,max_joint_speed=max_joint_speed,max_joint_acceleration=MAX_JOINT_ACCELERATION)
    if diagnostics is not None:diagnostics.update(metrics)
    print(f"轨迹预计 {metrics['duration_s']:.1f} 秒；中间点连续通过，末端停稳。",flush=True)
    for q,t,v,a in zip(samples,times,velocities,accelerations):
        p=JointTrajectoryPoint();p.positions=q.tolist()
        p.velocities=v.tolist();p.accelerations=a.tolist()
        ns=round(float(t)*1e9);p.time_from_start.sec=ns//1000000000;p.time_from_start.nanosec=ns%1000000000
        output.points.append(p)
    return output


def make_sequence(robot,models,joints,goals):
    state=dict(joints);sequence=[]
    for label,group,active_goal in [
        ('left_target','left_arm',goals['left']),
        ('left_home','left_arm',{n:0. for n in models['left'][0].names}),
        ('right_target','right_arm',goals['right']),
        ('both_home','dual_arm',{n:0. for n in ARM_NAMES})]:
        print('规划：'+label,flush=True)
        source=robot.plan(group,state,active_goal)
        metrics={};trajectory=prepare_trajectory(source,state,active_goal,models,diagnostics=metrics)
        end=dict(state);end.update(active_goal)
        sequence.append({'label':label,'trajectory':trajectory,'start':dict(state),'goal':end,'motion':metrics})
        state=end
    return sequence


def prepare_reach(robot,solution,xml,output):
    report={}
    snapshots=[];poses=[]
    for _ in range(5):
        snap=robot.snapshot();pose,image,corners=decode_marker(snap,solution)
        if snapshots and snap['stamp']<=snapshots[-1]['stamp']:continue
        snapshots.append(snap);poses.append(pose)
        end=time.monotonic()+.2
        while time.monotonic()<end:robot.spin()
    if len(poses)<3:raise RuntimeError('insufficient distinct marker samples')
    positions=np.array([v[:3,3] for v in poses]);target=positions.mean(axis=0)
    if np.max(np.linalg.norm(positions-target,axis=1))>.003:raise RuntimeError('marker moved or pose is unstable (>3 mm)')
    import cv2
    cv2.polylines(image,[corners.round().astype(np.int32)],True,(0,255,0),2)
    cv2.imwrite(str(output/'target.jpg'),image)
    snapshot=snapshots[-1];joints=snapshot['joints'];models={};goals={};details={}
    observation={'target_head_xyz_m':target.tolist(),'marker_samples_head_xyz_m':positions.tolist(),
                 'joints':joints,'neutral_feedback':{s:p.tolist() for s,p in snapshot['poses'].items()},'arms':details,
                 'orientation_policy':'position_priority','max_orientation_change_deg':TCP_MAX_ORIENTATION_CHANGE_DEG}
    def save_observation():
        (output/'observation.json').write_text(json.dumps(observation,ensure_ascii=False,indent=2)+'\n')
    save_observation()
    if max(abs(joints[n]) for n in ARM_NAMES)>.04:raise RuntimeError('开始前双臂需位于 home 附近（各关节 ±0.04 rad）')
    urdf_names={j.get('name') for j in ET.fromstring(xml).findall('joint')}
    joints={n:v for n,v in joints.items() if n in urdf_names}
    failures=[]
    for side in ('left','right'):
        mapping=solution['pairs'][side]['robot_mapping_candidate'];kin=ArmKinematics(xml,side)
        q=np.array([joints[n] for n in kin.names]);fk=kin.neutral_pose(q)
        delta=pose_delta(snapshot['poses'][side],fk)
        if delta['translation_mm']>1. or delta['rotation_deg']>.2:
            raise RuntimeError(f'{side}: URDF neutral FK disagrees with feedback: {delta}')
        tcp=rigid(mapping['T_link6_tcp_assumed']);models[side]=(kin,tcp)
        desired=target_tcp_point(mapping,target)
        details[side]={'neutral_tcp_target_xyz_m':desired.tolist(),'fk_feedback_error':delta,'ik_status':'solving',
                       'reference_neutral_tcp_rotation':(fk@tcp)[:3,:3].tolist()}
        save_observation()
        try:angles,error=kin.inverse_tcp(desired,tcp,q,TCP_MAX_ORIENTATION_CHANGE_DEG)
        except InverseKinematicsError as exc:
            details[side].update(ik_status='failed',ik_best_candidate=exc.diagnostics);save_observation()
            failures.append(f'{side}: {exc}');continue
        goals[side]=dict(zip(kin.names,angles.tolist()))
        details[side].update(ik_status='solved',goal_joints=angles.tolist(),ik_error=error);save_observation()
        print(f"{side} 逆解：夹爪中心误差 {error['position_error_m']*1000:.3f} mm，朝向调整 {math.degrees(error['rotation_error_rad']):.2f}°",flush=True)
    if failures:raise RuntimeError('; '.join(failures))
    report.update(target_head_xyz_m=target.tolist(),arms=details,robot_model_sha256=hashlib.sha256(xml.encode()).hexdigest(),
                  limitations=['Manufacturer hand-eye/TCP assumptions require physical validation.',
                               'Planner collision scene may not include the table, marker support or other external obstacles.'])
    sequence=make_sequence(robot,models,joints,goals)
    return sequence,target,report


def prepare_home(robot,solution,xml):
    deadline=time.monotonic()+5
    while not robot.messages["joints"] and time.monotonic()<deadline:robot.spin()
    joints=robot.check_body()
    names={j.get("name") for j in ET.fromstring(xml).findall("joint")}
    joints={n:v for n,v in joints.items() if n in names}
    models={side:(ArmKinematics(xml,side),rigid(solution["pairs"][side]["robot_mapping_candidate"]["T_link6_tcp_assumed"])) for side in ("left","right")}
    goal={n:0. for n in ARM_NAMES}
    print("规划：从当前位置双臂回 home，保持头部和升降",flush=True)
    metrics={};trajectory=prepare_trajectory(robot.plan("dual_arm",joints,goal),joints,goal,models,diagnostics=metrics)
    end=dict(joints);end.update(goal)
    sequence=[{"label":"both_home","start":joints,"goal":end,"trajectory":trajectory,"motion":metrics}]
    return sequence,None,{"task":"home_only","robot_model_sha256":hashlib.sha256(xml.encode()).hexdigest()}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--solution',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--execute',action='store_true',help='实际执行左到码→左home→右到码→双臂home；默认仅预览')
    p.add_argument('--home-only',action='store_true',help='仅规划双臂从当前位置回零；不需要看见码，搭配 --execute 才运动')
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    raw=args.solution.read_bytes();solution=json.loads(raw)
    if solution['status']!='static_camera_pairs_candidate':raise ValueError('unsupported calibration')
    for name,expected in solution['reference_snapshot']['source_sha256'].items():
        actual=hashlib.sha256((Path('/opt/xr/config/calibration')/name).read_bytes()).hexdigest()
        if actual!=expected:raise RuntimeError('manufacturer calibration changed: '+name)
    robot=None;enabled=False;report={'status':'preparing','executed':False,'target_offset_m':0.,
        'solution_sha256':hashlib.sha256(raw).hexdigest(),'home_body':HOME_BODY,
        'tcp_target_tolerance_m':TCP_TARGET_TOLERANCE_M,
        'orientation_policy':'position_priority','max_orientation_change_deg':TCP_MAX_ORIENTATION_CHANGE_DEG,'events':[]}
    previous=signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    def save(): (args.output/'reach.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    try:
        robot=Robot();xml=robot.description()
        (args.output/'robot.urdf').write_text(xml)
        if args.home_only:
            sequence,target,prepared=prepare_home(robot,solution,xml)
        else:
            sequence,target,prepared=prepare_reach(robot,solution,xml,args.output)
        report.update(prepared)
        from rosidl_runtime_py.convert import message_to_ordereddict
        report['sequence']=[{'label':s['label'],'start':s['start'],'goal':s['goal'],
                             'trajectory':message_to_ordereddict(s['trajectory']),'motion':s['motion']} for s in sequence]
        robot.verify_execution_interfaces()
        report['status']='preview_ready';save()
        if target is not None:print('头部相机目标 XYZ（米）：'+str(target.tolist()),flush=True)
        print('home：lift=0.40，head pitch=0.24/yaw=0，双臂关节=0。',flush=True)
        if args.home_only:print('仅从当前位置回双臂；不需要看见码，头部和升降保持不动。',flush=True)
        else:print(f'目标为夹爪中心到码中心、零偏移；位置优先，到位朝向相对起始最多调整 {TCP_MAX_ORIENTATION_CHANGE_DEG:g}°。',flush=True)
        if not args.execute:
            print('预览完成；未使能硬件、未切换模式、未发送运动命令。',flush=True);return 0
        # Reobserve immediately before hardware activation; never execute a moved target.
        if not args.home_only:
            latest=robot.snapshot();latest_pose,_,_=decode_marker(latest,solution)
            if np.linalg.norm(latest_pose[:3,3]-target)>.005:raise RuntimeError('marker moved since planning')
        enabled=True;robot.enable_test();report['executed']=True;save()
        for stage in sequence:
            report['current_stage']=stage['label'];report['mode_status']=robot.mode_diagnostics();save()
            print('执行：'+stage['label'],flush=True)
            robot.execute(stage['trajectory'],stage['start'],stage['goal'])
            event={'stage':stage['label'],'joint_goal_confirmed':True}
            if stage['label'].endswith('target'):
                side=stage['label'].split('_')[0];state=robot.snapshot()
                mapping=solution['pairs'][side]['robot_mapping_candidate']
                measured=rigid(mapping['T_head_neutral_candidate'])@state['poses'][side]@rigid(mapping['T_link6_tcp_assumed'])
                error=float(np.linalg.norm(measured[:3,3]-target));event['feedback_tcp_error_m']=error
                reference=np.array(report['arms'][side]['reference_neutral_tcp_rotation'])
                measured_rotation=(state['poses'][side]@rigid(mapping['T_link6_tcp_assumed']))[:3,:3]
                angle=math.degrees(float(Rotation.from_matrix(reference.T@measured_rotation).magnitude()))
                event['feedback_orientation_change_deg']=angle
                if error>TCP_TARGET_TOLERANCE_M:
                    raise RuntimeError(f'{side}: TCP feedback target error {error*1000:.1f} mm (limit {TCP_TARGET_TOLERANCE_M*1000:.1f} mm)')
                if angle>TCP_MAX_ORIENTATION_CHANGE_DEG:
                    raise RuntimeError(f'{side}: TCP orientation change {angle:.2f} deg (limit {TCP_MAX_ORIENTATION_CHANGE_DEG:g} deg)')
            event['mode_status']=robot.mode_diagnostics()
            report['events'].append(event);save()
            end=time.monotonic()+2
            while time.monotonic()<end:robot.spin();robot.check_body();robot.check_mode()
        robot.switch(1)
        end=time.monotonic()+.5
        while time.monotonic()<end:robot.spin()
        final=robot.check_body()
        if max(abs(final[n]) for n in ARM_NAMES)>.03:raise RuntimeError('final home feedback not confirmed')
        enabled=False;report['status']='sequence_complete';report['final_joints']=final;save()
        print('顺序测试完成，双臂 home，头部和升降保持指定零位。',flush=True);return 0
    except (Exception,KeyboardInterrupt) as exc:
        report['status']='interrupted' if isinstance(exc,KeyboardInterrupt) else 'failed'
        report['error']=str(exc)
        if robot is not None:
            report['failure_mode_status']=robot.mode_diagnostics()
            try:report['failure_joints']=robot.state()
            except RuntimeError:pass
        save();print('已停止：'+str(exc),flush=True);return 1
    finally:
        if enabled and robot is not None:
            try:
                robot.switch(1);report['cleanup']={'idle_request_succeeded':True}
            except Exception as exc:
                report['cleanup']={'idle_request_succeeded':False,'error':str(exc)}
                print('未确认切回空闲，请使用现场急停：'+str(exc),flush=True)
            save()
        if robot is not None:robot.close()
        signal.signal(signal.SIGTERM,previous)


if __name__=='__main__':raise SystemExit(main())
