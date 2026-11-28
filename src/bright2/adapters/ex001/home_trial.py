from bright2.core.calibration import validate_urdf_model, validate_fixed_body
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
import hashlib
import json
import signal
import time
from pathlib import Path
from bright2.core.motion.constants import HOME_BODY
from bright2.core.motion.home import prepare_home
from bright2.adapters.ex001.body import LIFT_CONTROLLER
from bright2.adapters.ex001.body import LIFT_OTHERS
from bright2.adapters.ex001.body import HEAD_SERVICE
from bright2.adapters.ex001.body import lift_request
from bright2.adapters.ex001.body import head_request
from bright2.adapters.ex001.body import tolerance
from bright2.adapters.ex001.body import require_positions
from bright2.adapters.ex001.body import HomeRobot
from bright2.core.motion.home import execute_home

"""Project home: retract arms, then set lift and head with feedback checks."""


def run(args):
    raw = args.solution.read_bytes()
    solution = json.loads(raw)
    if solution['status'] not in ('static_camera_pairs_candidate', 'urdf_fixed_camera'):
        raise ValueError('unsupported calibration')
    # Only reuse the gripper TCP for speed retiming; no camera target detection.
    for name, expected in solution['reference_snapshot']['source_sha256'].items():
        if hashlib.sha256((Path('/opt/xr/config/calibration') / name).read_bytes()).hexdigest() != expected:
            raise RuntimeError('manufacturer calibration changed: ' + name)
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'home_body': HOME_BODY,
              'solution_sha256': hashlib.sha256(raw).hexdigest(), 'events': [], 'planning': {}}
    def save():
        (args.output / 'home.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    def event(name):
        report['current_stage'] = name
        report['events'].append({'stage': name, 'unix_time': time.time()})
        save(); print('执行：' + name, flush=True)
    robot = None; enabled = False
    previous = signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        robot = HomeRobot()
        xml = robot.description()
        validate_urdf_model(solution, xml)
        (args.output / 'robot.urdf').write_text(xml)
        sequence, _, _ = prepare_home(robot, solution, xml, diagnostics=report['planning'],
                                      allow_zero_recovery=True)
        robot.verify_home_interfaces()
        stage = sequence[0]
        from rosidl_runtime_py.convert import message_to_ordereddict
        report.update(status='preview_ready', initial_joints=stage['start'],
                      arm_trajectory=message_to_ordereddict(stage['trajectory']),arm_motion=stage.get('motion'))
        save()
        print('项目 home：先双臂关节=0 → lift=0.40 m → head pitch=0.24/yaw=0 → 空闲。', flush=True)
        if args.preview:
            print('只读预览通过；未使能、未切换控制器、未发送运动命令。', flush=True)
            return 0
        enabled = True; report['executed'] = True
        report['final_joints'] = execute_home(robot, stage, event)
        enabled = False; report['status'] = 'home_complete'; save()
        print('项目 home 已到位：双臂=0，升降=0.40 m，头部 pitch=0.24/yaw=0；空闲。', flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        report['status'] = 'interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed'
        report['error'] = str(exc)
        if robot is not None:
            report['mode_status'] = robot.mode_diagnostics()
        save(); print('回零未完成：' + str(exc), flush=True)
        return 1
    finally:
        if enabled and robot is not None:
            errors = robot.stop_home()
            report['cleanup_errors'] = errors; save()
            if errors:
                print('停止未完全确认，请现场检查：' + '; '.join(errors), flush=True)
        if robot is not None:
            robot.close()
        signal.signal(signal.SIGTERM, previous)
