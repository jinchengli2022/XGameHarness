import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import xml.etree.ElementTree as ET
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from experiments.shake.reciprocate import ReciprocatingRobot
from bright2.core.motion.reciprocate import base_to_arm
from bright2.core.motion.shake import DEFAULT_AMPLITUDE_DEG
from bright2.core.motion.shake import DEFAULT_FREQUENCY_HZ
from bright2.core.motion.shake import DEFAULT_CYCLES
from bright2.core.motion.shake import WRIST_SPEED_LIMIT
from bright2.core.motion.shake import WRIST_ACCELERATION_LIMIT
from bright2.core.motion.shake import WRIST_AXIS_TILT_LIMIT_DEG
from bright2.core.motion.shake import horizontal_geometry
from bright2.core.motion.shake import add_motion_arguments
from bright2.core.motion.shake import validate_settings
from bright2.core.motion.shake import wave
from bright2.core.motion.shake import positive_limit
from bright2.core.motion.shake import build
from bright2.core.motion.shake import verify_sweep
from bright2.core.motion.shake import prepare_motion
from bright2.core.motion.shake import assess
from bright2.core.motion.shake import moving_joint_names
from bright2.core.motion.shake import assess_motion
from bright2.core.motion.shake import feedback_complete

"""Empty-gripper horizontal wrist test: only joint 5 moves; preview by default."""


class WristRobot(ReciprocatingRobot):
    fixed_arm_joints = None

    def check_body(self):
        state = super().check_body()
        if self.record_motion and self.fixed_arm_joints is not None:
            if any(abs(state[n]-value) > .015 for n, value in self.fixed_arm_joints.items()):
                raise RuntimeError('non-wrist joint drift exceeded 0.015 rad')
        return state


def run(args):
    import yaml
    # Validate requested parameters before connecting to ROS.
    wave(math.radians(args.amplitude_deg), args.frequency_hz, args.cycles)
    for value in (args.max_velocity_rad_s, args.max_acceleration_rad_s2):
        if value is not None: positive_limit(value)
    raw = args.joint_limits.read_bytes(); limits = yaml.safe_load(raw)['joint_limits']
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'scope': 'empty_gripper_horizontal_wrist_joint5_only',
              'manufacturer_limits_sha256': hashlib.sha256(raw).hexdigest()}
    def save(): (args.output/'wrist_shake.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    robot = None; enabled = False
    previous = signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        robot = WristRobot(); xml = robot.description(); (args.output/'robot.urdf').write_text(xml)
        deadline = time.monotonic()+10
        while not robot.messages['joints'] and time.monotonic() < deadline: robot.spin()
        state = robot.check_body(); names = {j.get('name') for j in ET.fromstring(xml).findall('joint')}
        start = {n: v for n, v in state.items() if n in names}
        models = {s: ArmKinematics(xml, s) for s in ('left', 'right')}
        trajectory, info = prepare_motion(robot, models, base_to_arm(xml, args.arm, start), start,
            args.arm, limits, args.amplitude_deg, args.frequency_hz, args.cycles,
            max_velocity=args.max_velocity_rad_s, max_acceleration=args.max_acceleration_rad_s2)
        metrics = info['motion']; geometry = info['geometry']
        robot.verify_execution_interfaces()
        from rosidl_runtime_py.convert import message_to_ordereddict
        report.update(status='preview_ready', start=start, body_hold=robot.body_hold, motion=metrics, geometry=geometry,
                      trajectory=message_to_ordereddict(trajectory)); save()
        print(f"仅 {metrics['joint']}：±{args.amplitude_deg:g}°，巡航 {metrics['actual_cruise_frequency_hz']:.2f} Hz，"
              f"{args.cycles} 周期，含起停 {metrics['duration_s']:.2f} 秒。第1～4、6关节、另一臂和身体保持。", flush=True)
        print(f"第5关节转轴相对基座竖直方向偏差 {geometry['axis_tilt_from_base_vertical_deg']:.2f}°。", flush=True)
        print(f"速度/加速度限值 {metrics['velocity_limit_rad_s']:g} rad/s / "
              f"{metrics['acceleration_limit_rad_s2']:g} rad/s²；当前约束：{metrics['limiting_constraint']}。", flush=True)
        if not args.execute:
            print('仅预览；无硬件使能、模式切换或运动。', flush=True); return 0
        for enabling in (True, False):
            robot.spin(); current = robot.check_body()
            if max(abs(current[n]-start[n]) for n in ARM_NAMES) > .005: raise RuntimeError('start changed; replan required')
            if enabling: enabled = True; robot.enable_test()
        moving = moving_joint_names(metrics, args.arm)
        robot.fixed_arm_joints = {n: start[n] for n in ARM_NAMES if n not in moving}
        report.update(status='executing', executed=True); save(); robot.record_motion = True
        print('执行甩腕。', flush=True)
        try: robot.execute(trajectory, start, start)
        finally: robot.record_motion = False
        feedback = assess_motion(robot.motion_samples, start, args.arm, metrics); report['feedback'] = feedback; save()
        if not feedback_complete(feedback, metrics):
            raise RuntimeError('wrist feedback did not confirm cycles and final position')
        robot.idle(); enabled = False; report['status'] = 'wrist_shake_complete'; save()
        print('甩腕完成，已回到起始腕角并确认空闲。', flush=True); return 0
    except (Exception, KeyboardInterrupt) as exc:
        report.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
        save(); print('甩腕测试已停止：'+str(exc), flush=True); return 1
    finally:
        if enabled and robot is not None:
            try: robot.idle(); report['cleanup_idle_confirmed'] = True
            except Exception as exc:
                report['cleanup_idle_confirmed'] = False; report['cleanup_error'] = str(exc)
                print('未确认停止，请使用现场急停：'+str(exc), flush=True)
        if robot is not None:
            report['motion_samples'] = robot.motion_samples; save(); robot.close()
        signal.signal(signal.SIGTERM, previous)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--joint-limits', type=Path, required=True); p.add_argument('--output', type=Path, required=True)
    p.add_argument('--arm', choices=('left', 'right'), default='left')
    add_motion_arguments(p)
    p.add_argument('--execute', action='store_true')
    return run(p.parse_args())


if __name__ == '__main__': raise SystemExit(main())
