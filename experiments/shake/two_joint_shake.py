import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time
from bright2.core.motion.constants import ARM_NAMES
from experiments.shake.wrist_shake import WristRobot
from bright2.core.motion.shake import wave
from bright2.core.motion.coupled_shake import AMPLITUDES
from bright2.core.motion.coupled_shake import SPEED_BUDGET
from bright2.core.motion.coupled_shake import ACCELERATION_BUDGETS
from bright2.core.motion.coupled_shake import TCP_SPEED_BUDGET
from bright2.core.motion.coupled_shake import MARGIN
from bright2.core.motion.coupled_shake import DEFAULT_JOINT1_DELAY_MS
from bright2.core.motion.coupled_shake import moving_names
from bright2.core.motion.coupled_shake import make_profile
from bright2.core.motion.coupled_shake import verify_sweep
from bright2.core.motion.coupled_shake import delay_joint1
from bright2.core.motion.coupled_shake import verify_compensated_path
from bright2.core.motion.coupled_shake import assess
from bright2.core.motion.coupled_shake import complete
from bright2.core.motion.coupled_shake import prepare

"""Explicit empty-hand joint-1/joint-5 synchronous trial; preview by default."""


class CoupledRobot(WristRobot):
    coupled_reference = None
    sync_bad_since = None

    def __init__(self):
        super().__init__()
        from control_msgs.msg import JointTrajectoryControllerState
        self.controller_samples = []
        self.subs.append(self.node.create_subscription(JointTrajectoryControllerState,
            '/dual_arm_joint_trajectory_controller/controller_state', self.on_controller_state, 10))

    def on_controller_state(self, msg):
        if not self.record_motion or not set(ARM_NAMES) <= set(msg.joint_names): return
        indices = [msg.joint_names.index(n) for n in ARM_NAMES]
        entry = {'received_monotonic_s': time.monotonic(),
                 'stamp_s': msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9}
        for key in ('reference', 'feedback', 'output'):
            values = getattr(msg, key).positions
            entry[key] = [values[i] for i in indices] if len(values) == len(msg.joint_names) else []
        self.controller_samples.append(entry)

    def check_body(self):
        state = super().check_body()
        if self.record_motion and self.coupled_reference is not None:
            side, start = self.coupled_reference
            p = [(state[n]-start[n])/math.radians(d) for n, d in zip(moving_names(side), AMPLITUDES.values())]
            if abs(p[0]-p[1]) > .4:
                if self.sync_bad_since is None: self.sync_bad_since = time.monotonic()
                if time.monotonic()-self.sync_bad_since >= .1: raise RuntimeError('joint 1/5 synchronization lost')
            else: self.sync_bad_since = None
        return state


def run(args):
    import yaml
    wave(math.radians(1), args.frequency_hz, args.cycles)
    delay_s = getattr(args, 'joint1_delay_ms', DEFAULT_JOINT1_DELAY_MS)/1000
    if not math.isfinite(delay_s) or not 0 <= delay_s <= .04:
        raise ValueError('joint 1 delay must be 0..40 ms')
    raw = args.solution.read_bytes(); solution = json.loads(raw)
    if solution['status'] != 'static_camera_pairs_candidate': raise ValueError('unsupported calibration')
    for name, expected in solution['reference_snapshot']['source_sha256'].items():
        if hashlib.sha256((Path('/opt/xr/config/calibration')/name).read_bytes()).hexdigest() != expected:
            raise ValueError('TCP/calibration source changed: '+name)
    limits_raw = args.joint_limits.read_bytes(); limits = yaml.safe_load(limits_raw)['joint_limits']
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'scope': 'empty_hand_coupled_joint1_joint5',
              'solution_sha256': hashlib.sha256(raw).hexdigest(), 'limits_sha256': hashlib.sha256(limits_raw).hexdigest()}
    def save(): (args.output/'two_joint_shake.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    robot = None; enabled = False
    previous = signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        robot = CoupledRobot(); xml = robot.description(); (args.output/'robot.urdf').write_text(xml)
        trajectory, start, info = prepare(robot, xml, solution, limits, args.arm, args.frequency_hz, args.cycles,
                                         delay_s)
        robot.verify_execution_interfaces()
        from rosidl_runtime_py.convert import message_to_ordereddict
        report.update(info, status='preview_ready', start=start, body_hold=robot.body_hold,
                      trajectory=message_to_ordereddict(trajectory)); save()
        motion = info['motion']
        print(f"{args.arm} J1 ±3° + J5 ±5° 同向同步；{args.cycles} 周期，"
              f"巡航 {motion['actual_cruise_frequency_hz']:.3f} Hz，含起停 {motion['duration_s']:.2f} s。", flush=True)
        print(f"TCP 采样峰值 {motion['sampled_tcp_peak_m_s']:.3f} m/s；"
              f"空手专用预算 {TCP_SPEED_BUDGET:g} m/s 并保留 10% 余量；限速项 {motion['limiting_constraint']}。", flush=True)
        if motion.get('joint1_command_delay_s'):
            print(f"第1关节命令延后 {motion['joint1_command_delay_s']*1000:.1f} ms，补偿两轴反馈跟随差异。", flush=True)
        if not args.execute:
            print('仅预览；未使能、未切模式、未运动。', flush=True); return 0
        for enabling in (True, False):
            robot.spin(); current = robot.check_body()
            if max(abs(current[n]-start[n]) for n in ARM_NAMES) > .005: raise RuntimeError('start changed; replan required')
            if enabling: enabled = True; robot.enable_test()
        robot.fixed_arm_joints = {n: start[n] for n in ARM_NAMES if n not in moving_names(args.arm)}
        robot.coupled_reference = (args.arm, start); robot.record_motion = True
        report.update(status='executing', executed=True); save(); print('执行双关节同步空手测试。', flush=True)
        try: robot.execute(trajectory, start, start)
        finally: robot.record_motion = False
        feedback = assess(robot.motion_samples, start, args.arm); report['feedback'] = feedback; save()
        if not complete(feedback, args.arm, args.cycles): raise RuntimeError('coupled feedback acceptance failed: '+str(feedback))
        robot.idle(); enabled = False; report['status'] = 'coupled_shake_complete'; save()
        print('双关节同步测试完成，已确认空闲。', flush=True); return 0
    except (Exception, KeyboardInterrupt) as exc:
        report.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
        save(); print('双关节测试停止：'+str(exc), flush=True); return 1
    finally:
        if enabled and robot is not None:
            try: robot.idle(); report['cleanup_idle_confirmed'] = True
            except Exception as exc:
                report['cleanup_idle_confirmed'] = False; report['cleanup_error'] = str(exc)
                print('停止未确认，请使用现场急停：'+str(exc), flush=True)
        if robot is not None:
            report['motion_samples'] = robot.motion_samples
            report['controller_samples'] = getattr(robot, 'controller_samples', [])
            save(); robot.close()
        signal.signal(signal.SIGTERM, previous)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--solution', type=Path, required=True); p.add_argument('--joint-limits', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True); p.add_argument('--arm', choices=('left', 'right'), default='left')
    p.add_argument('--frequency-hz', type=float, default=1.3); p.add_argument('--cycles', type=int, default=3)
    p.add_argument('--joint1-delay-ms', type=float, default=DEFAULT_JOINT1_DELAY_MS,
                   help='0..40 ms command lag; default 28 ms measured for left-arm empty-hand trial')
    p.add_argument('--execute', action='store_true')
    return run(p.parse_args())


if __name__ == '__main__': raise SystemExit(main())
