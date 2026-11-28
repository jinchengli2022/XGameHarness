import hashlib
import json
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from bright2.core.kinematics import ArmKinematics
from bright2.core.kinematics import InverseKinematicsError
from bright2.core.kinematics import target_tcp_point
from bright2.core.calibration import pose_delta
from bright2.core.frames import rigid
from bright2.core.calibration import fit_marker
from bright2.core.motion.trajectory import retime
from bright2.core.motion.trajectory import MAX_TCP_SPEED
from bright2.core.motion.trajectory import MAX_JOINT_SPEED
from bright2.core.motion.trajectory import MAX_JOINT_ACCELERATION
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import TCP_MAX_ORIENTATION_CHANGE_DEG
from bright2.core.motion.home import home_planning_start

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
                       max_joint_speed=MAX_JOINT_SPEED,diagnostics=None,home_start_recovery=None):
    from trajectory_msgs.msg import JointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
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
        max_tcp_speed=max_tcp_speed,max_joint_speed=max_joint_speed,max_joint_acceleration=MAX_JOINT_ACCELERATION,
        home_start_recovery=home_start_recovery)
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


def prepare_home(robot,solution,xml,diagnostics=None,*,allow_zero_recovery=False):
    diagnostics = {} if diagnostics is None else diagnostics
    deadline=time.monotonic()+5
    while not robot.messages["joints"] and time.monotonic()<deadline:robot.spin()
    joints=robot.check_body()
    names={j.get("name") for j in ET.fromstring(xml).findall("joint")}
    joints={n:v for n,v in joints.items() if n in names}
    models={side:(ArmKinematics(xml,side),rigid(solution["pairs"][side]["robot_mapping_candidate"]["T_link6_tcp_assumed"])) for side in ("left","right")}
    goal={n:0. for n in ARM_NAMES}
    planning_start=home_planning_start(joints,models,diagnostics,allow_zero_recovery=allow_zero_recovery)
    for item in diagnostics['recovery']:
        print(f"零位微小越界恢复：{item['joint']}，反馈={item['measured_rad']:.6f} rad，"
              f"限位=[{item['lower_rad']:.6f}, {item['upper_rad']:.6f}]，"
              f"规划器起点={item['boundary_rad']:.6f}；执行轨迹保留真实起点。", flush=True)
    print("规划：从当前位置双臂回 home，保持头部和升降",flush=True)
    diagnostics['stage']='native_planning'
    try:
        source=robot.plan("dual_arm",planning_start,goal)
    except Exception as exc:
        raise RuntimeError(f'home dual_arm planning rejected: {exc}; '
                           'measured start, projected start and joint-limit recovery are recorded in home.json planning; '
                           '-26 indicates invalid start in the observed vendor planner; no motion sent') from exc
    diagnostics['stage']='trajectory_validation'
    metrics={};trajectory=prepare_trajectory(source,joints,goal,models,diagnostics=metrics,
                                            home_start_recovery=diagnostics['recovery'])
    diagnostics['stage']='validated'
    end=dict(joints);end.update(goal)
    sequence=[{"label":"both_home","start":joints,"goal":end,"trajectory":trajectory,"motion":metrics,
               "home_start_recovery":diagnostics['recovery']}]
    return sequence,None,{"task":"home_only","robot_model_sha256":hashlib.sha256(xml.encode()).hexdigest()}
