import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import numpy as np
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.frames import rigid
from bright2.adapters.ex001.body import HomeRobot
from bright2.core.motion.reciprocate import assess_feedback
from bright2.core.motion.reciprocate import base_to_arm
from bright2.core.motion.reciprocate import arrays
from bright2.core.motion.reciprocate import repeated
from bright2.core.motion.reciprocate import inspect_path
from bright2.core.motion.reciprocate import prepare

"""Small, free-space reciprocation test; preview by default, no gripper commands."""


class ReciprocatingRobot(HomeRobot):
    def __init__(self):
        super().__init__()
        self.record_motion = False
        self.motion_samples = []

    def check_body(self):
        state = super().check_body()
        if self.record_motion:
            received = self.messages['joints'][-1][0]
            if not self.motion_samples or received > self.motion_samples[-1]['received_monotonic_s']:
                self.motion_samples.append({'received_monotonic_s': received,
                                            'joints': [state[n] for n in ARM_NAMES]})
        return state


def run(args):
    if not math.isfinite(args.stroke_mm) or not .5 <= abs(args.stroke_mm) <= 20:
        raise ValueError('signed stroke must be 0.5..20 mm')
    if not 1 <= args.cycles <= 10 or not math.isfinite(args.period_s) or not 2 <= args.period_s <= 30:
        raise ValueError('cycles must be 1..10 and period 2..30 seconds')
    raw = args.solution.read_bytes(); solution = json.loads(raw)
    if solution['status'] != 'static_camera_pairs_candidate': raise ValueError('unsupported calibration')
    for name, expected in solution['reference_snapshot']['source_sha256'].items():
        if hashlib.sha256((Path('/opt/xr/config/calibration') / name).read_bytes()).hexdigest() != expected:
            raise ValueError('manufacturer calibration changed: ' + name)
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'scope': 'empty_gripper_free_space_only',
              'arm': args.arm, 'solution_sha256': hashlib.sha256(raw).hexdigest()}
    def save(): (args.output / 'reciprocate.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    robot = None; enabled = False
    previous = signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        robot = ReciprocatingRobot(); xml = robot.description()
        (args.output / 'robot.urdf').write_text(xml)
        trajectory, start, metrics = prepare(robot, solution, xml, args)
        robot.verify_execution_interfaces()
        from rosidl_runtime_py.convert import message_to_ordereddict
        report.update(status='preview_ready', start=start, body_hold=robot.body_hold,
                      trajectory=message_to_ordereddict(trajectory), **metrics)
        save()
        print(f"{args.arm} 臂沿 base_link {args.axis} 移动 {args.stroke_mm:g} mm 后原路返回；"
              f"{args.cycles} 次，实际周期 {metrics['actual_period_s']:.2f} 秒，总计 {metrics['duration_s']:.2f} 秒。", flush=True)
        print('仅供空夹爪、无接触、路径空旷测试；base_link 平面不是已标定桌面。夹爪不控制，退出不回 home。', flush=True)
        if not args.execute:
            print('只读预览完成，没有使能或发送运动。', flush=True); return 0
        robot.spin(); current = robot.check_body()
        if max(abs(current[n] - start[n]) for n in ARM_NAMES) > .005:
            raise RuntimeError('robot moved since preview; replan required')
        enabled = True; report['status'] = 'enabling'; save()
        robot.enable_test()
        robot.spin(); current = robot.check_body()
        if max(abs(current[n] - start[n]) for n in ARM_NAMES) > .005:
            raise RuntimeError('robot moved while enabling; replan required')
        report['executed'] = True; report['status'] = 'executing'; save()
        robot.record_motion = True
        try: robot.execute(trajectory, start, start)
        finally: robot.record_motion = False
        kin = ArmKinematics(xml, args.arm)
        feedback = assess_feedback(robot.motion_samples, start, kin,
            rigid(solution['pairs'][args.arm]['robot_mapping_candidate']['T_link6_tcp_assumed']),
            base_to_arm(xml, args.arm, start), args.arm, np.array(metrics['displacement_base_m']))
        report['feedback'] = feedback; save()
        if (feedback['observed_cycles'] != args.cycles or abs(feedback['final_progress']) > .25
                or feedback['max_transverse_m'] > .005 or feedback['max_orientation_deg'] > 2.):
            raise RuntimeError('action finished but reciprocation feedback did not meet acceptance: ' + str(feedback))
        robot.idle(); report['final_joints'] = robot.check_body()
        enabled = False; report['status'] = 'reciprocation_complete'; save()
        print('往复轨迹执行完成并返回起点，已确认空闲。', flush=True); return 0
    except (Exception, KeyboardInterrupt) as exc:
        report.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
        save(); print('往复测试未完成：' + str(exc), flush=True); return 1
    finally:
        if robot is not None:
            report['motion_samples'] = robot.motion_samples
            save()
        if enabled and robot is not None:
            try: robot.idle(); report['cleanup_idle_confirmed'] = True
            except Exception as exc:
                report['cleanup_idle_confirmed'] = False; report['cleanup_error'] = str(exc)
                print('未确认停止，请现场使用急停：' + str(exc), flush=True)
            save()
        if robot is not None: robot.close()
        signal.signal(signal.SIGTERM, previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solution', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--arm', choices=('left', 'right'), default='left')
    parser.add_argument('--axis', choices=('x', 'y'), default='y', help='base_link axis; not camera/table axes')
    parser.add_argument('--stroke-mm', type=float, default=10., help='signed endpoint displacement; not +/- amplitude')
    parser.add_argument('--cycles', type=int, default=3)
    parser.add_argument('--period-s', type=float, default=4., help='minimum full out-and-back period')
    parser.add_argument('--execute', action='store_true', help='empty gripper, free-space physical execution')
    return run(parser.parse_args())


if __name__ == '__main__': raise SystemExit(main())
