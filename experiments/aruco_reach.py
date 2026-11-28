import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import numpy as np
from scipy.spatial.transform import Rotation
from bright2.core.frames import rigid
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
from bright2.core.motion.constants import MODE_STATUS_TIMEOUT_S
from bright2.core.motion.constants import TCP_TARGET_TOLERANCE_M
from bright2.core.motion.constants import TCP_MAX_ORIENTATION_CHANGE_DEG
from bright2.adapters.ex001.robot import check_mode_status
from bright2.adapters.ex001.robot import Robot
from bright2.core.motion.reach import decode_marker
from bright2.core.motion.reach import prepare_trajectory
from bright2.core.motion.reach import make_sequence
from bright2.core.motion.reach import prepare_reach
from bright2.core.motion.reach import prepare_home

"""EX001 ArUco zero-offset TCP reach sequence; preview unless --execute is set."""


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
