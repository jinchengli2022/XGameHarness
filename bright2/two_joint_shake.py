"""Explicit empty-hand joint-1/joint-5 synchronous trial; preview by default."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly

from .arm_kinematics import ArmKinematics
from .aruco_reach import ARM_NAMES
from .coordinate_frames import rigid
from .reciprocate import base_to_arm
from .wrist_shake import WristRobot, horizontal_geometry, positive_limit, wave

AMPLITUDES = {0: 3., 4: 5.}
SPEED_BUDGET = 1.2
ACCELERATION_BUDGETS = {0: 4., 4: 6.5}
# This independent, explicitly requested EMPTY-HAND trial has a separate budget.
# The existing general arm/TCP and loaded-session defaults are not changed.
TCP_SPEED_BUDGET = .4
MARGIN = 1.1
# Measured on the left arm, empty handed, at 1.3 Hz on 2026-11-28.
# This compensates observed tracking lag; it is not a manufacturer setting.
DEFAULT_JOINT1_DELAY_MS = 28.


def moving_names(side):
    return tuple(f'{side}_arm_joint{i+1}' for i in AMPLITUDES)


def make_profile(start, models, tcp, side, limits, frequency=1.3, cycles=3):
    kin = models[side]; first = 0 if side == 'left' else 6
    initial = np.array([start[n] for n in ARM_NAMES])
    t, unit, rate, acceleration = wave(math.radians(1), frequency, cycles)
    weights = np.zeros(12)
    velocity_limits = {}; acceleration_limits = {}
    for i, degrees in AMPLITUDES.items():
        name = kin.names[i]; configured = limits[name]
        if not configured.get('has_velocity_limits') or not configured.get('has_acceleration_limits'):
            raise ValueError('manufacturer limits disabled: ' + name)
        velocity_limits[i] = min(SPEED_BUDGET, positive_limit(configured['max_velocity']), positive_limit(kin.velocity[i]))
        acceleration_limits[i] = min(ACCELERATION_BUDGETS[i], positive_limit(configured['max_acceleration']))
        weights[first+i] = degrees
        if initial[first+i]-math.radians(degrees) < kin.lower[i] or initial[first+i]+math.radians(degrees) > kin.upper[i]:
            raise ValueError('joint sweep exceeds limits: ' + name)
    q = initial + unit[:, None]*weights
    v = rate[:, None]*weights; a = acceleration[:, None]*weights
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    vb = np.max(abs(curve.derivative().c), axis=(0, 1))
    ab = np.max(abs(curve.derivative(2).c), axis=(0, 1))
    factors = {'requested_timing': 1.}
    for i in AMPLITUDES:
        index = first+i
        if curve.c[:, :, index].min() < kin.lower[i] or curve.c[:, :, index].max() > kin.upper[i]:
            raise ValueError('interpolated joint sweep exceeds limits')
        factors[f'joint{i+1}_velocity'] = MARGIN*vb[index]/velocity_limits[i]
        factors[f'joint{i+1}_acceleration'] = math.sqrt(MARGIN*ab[index]/acceleration_limits[i])
    # Reconstruct the exact controller polynomial; sample every <=2 ms and at
    # least 10 intervals per segment. This is a numeric TCP estimate, not proof.
    grid = np.concatenate([np.linspace(lo, hi, max(10, math.ceil((hi-lo)/.002))+1)
                           for lo, hi in zip(t, t[1:])])
    qs = curve(grid)[:, first:first+6]; vs = curve.derivative()(grid)[:, first:first+6]
    tcp_peak = max(float(np.linalg.norm(kin.tcp_jacobian(angles, tcp) @ speed)) for angles, speed in zip(qs, vs))
    factors['sampled_tcp_velocity'] = MARGIN*tcp_peak/TCP_SPEED_BUDGET
    scale = max(factors.values())
    metrics = {'moving_joints': list(moving_names(side)), 'amplitudes_deg': {kin.names[i]: x for i, x in AMPLITUDES.items()},
               'cycles': cycles, 'requested_frequency_hz': frequency, 'actual_cruise_frequency_hz': frequency/scale,
               'duration_s': float(t[-1]*scale+.2), 'time_scale': scale, 'retime_factors': factors,
               'limiting_constraint': max(factors, key=factors.get), 'tcp_speed_budget_m_s': TCP_SPEED_BUDGET,
               'sampled_tcp_peak_m_s': tcp_peak/scale, 'tcp_sample_count': len(grid),
               'velocity_bounds_rad_s': {kin.names[i]: float(vb[first+i]/scale) for i in AMPLITUDES},
               'acceleration_bounds_rad_s2': {kin.names[i]: float(ab[first+i]/scale**2) for i in AMPLITUDES},
               'velocity_limits_rad_s': {kin.names[i]: velocity_limits[i] for i in AMPLITUDES},
               'acceleration_limits_rad_s2': {kin.names[i]: acceleration_limits[i] for i in AMPLITUDES}}
    return t*scale+.2, q, v/scale, a/scale**2, metrics


def verify_sweep(robot, start, side):
    """Planner must find the same 3:5 line, not just reachable endpoints."""
    moving = moving_names(side); low = dict(start); high = {}
    for name, degrees in zip(moving, AMPLITUDES.values()):
        low[name] -= math.radians(degrees); high[name] = start[name]+math.radians(degrees)
    path = robot.plan(side+'_arm', low, high); names = path.joint_names
    if len(set(names)) != len(names) or not set(names) <= set(ARM_NAMES) or not set(moving) <= set(names) or len(path.points) < 2:
        raise ValueError('invalid coupled sweep plan')
    for point in path.points:
        if len(point.positions) != len(names) or not np.isfinite(point.positions).all():
            raise ValueError('invalid sweep positions')
        state = dict(zip(names, point.positions)); progress = []
        for name, value in state.items():
            if name not in moving and abs(value-start[name]) > 1e-6:
                raise ValueError('planner moved a held joint')
        for name, degrees in zip(moving, AMPLITUDES.values()):
            progress.append((state[name]-start[name])/math.radians(degrees))
        if max(abs(x) for x in progress) > 1.0002 or abs(progress[0]-progress[1]) > .0002:
            raise ValueError('planner left the synchronized 3:5 path')
    for point, expected in ((path.points[0], low), (path.points[-1], high)):
        state = dict(zip(names, point.positions))
        if any(abs(state[name]-expected[name]) > .0002 for name in moving):
            raise ValueError('planner missed sweep endpoints')


def delay_joint1(profile, models, tcp, side, delay_s):
    """Delay the faster joint, preserving each axis's exact waveform and C2 holds."""
    if not math.isfinite(delay_s) or not 0 <= delay_s <= .04:
        raise ValueError('joint 1 delay must be 0..40 ms')
    t, q, v, a, metrics = profile
    metrics = dict(metrics, joint1_command_delay_s=delay_s)
    if delay_s == 0: return t, q, v, a, metrics
    first = 0 if side == 'left' else 6
    # Retain every original polynomial boundary for both time shifts. Rebuilding
    # from values/derivatives at this union exactly subdivides the old splines.
    original = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    grid = np.unique(np.r_[t, t+delay_s])
    out = []
    for order in (0, 1, 2):
        values = original(np.clip(grid, t[0], t[-1]), nu=order)
        if order: values[grid > t[-1]] = 0.
        shifted = grid-delay_s
        values[:, first] = original(np.clip(shifted, t[0], t[-1]), nu=order)[:, first]
        if order: values[(shifted < t[0]) | (shifted > t[-1]), first] = 0.
        out.append(values)
    q, v, a = out
    curve = BPoly.from_derivatives(grid, np.stack((q, v, a), axis=1))
    kin = models[side]; sample = np.linspace(grid[0], grid[-1], math.ceil((grid[-1]-grid[0])/.001)+1)
    peak = max(float(np.linalg.norm(kin.tcp_jacobian(angles[first:first+6], tcp) @ rate[first:first+6]))
               for angles, rate in zip(curve(sample), curve.derivative()(sample)))
    if MARGIN*peak > TCP_SPEED_BUDGET: raise ValueError('compensated path exceeds TCP budget; not executed')
    for i in AMPLITUDES:
        idx = first+i; name = kin.names[i]
        if curve.c[:,:,idx].min() < kin.lower[i] or curve.c[:,:,idx].max() > kin.upper[i]:
            raise ValueError('compensation violates joint bounds')
        if (MARGIN*abs(curve.derivative().c[:,:,idx]).max() > metrics['velocity_limits_rad_s'][name]+1e-8
                or MARGIN*abs(curve.derivative(2).c[:,:,idx]).max() > metrics['acceleration_limits_rad_s2'][name]+1e-8):
            raise ValueError('compensation violates derivative bounds')
    metrics.update(duration_s=float(grid[-1]), sampled_tcp_peak_m_s=peak,
                   compensation_tcp_sample_count=len(sample))
    return grid, q, v, a, metrics


def verify_compensated_path(robot, start, side, profile):
    """Numerically check the changed command path through short planner edges.

    Time compensation no longer follows the original 3:5 joint-space line.
    Validate its own sampled path instead of reusing the old sweep as evidence.
    """
    t, q, v, a, _ = profile
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    velocity_bound = float(abs(curve.derivative().c).max())
    count = max(200, math.ceil((t[-1]-t[0])*velocity_bound/.005))
    if count > 2000: raise ValueError('compensated path check exceeds sample budget')
    samples = curve(np.linspace(t[0], t[-1], count+1))
    moving = moving_names(side); indices = [ARM_NAMES.index(n) for n in moving]
    checked = 0
    for before, after in zip(samples, samples[1:]):
        if np.max(abs(after-before)) < 1e-8: continue
        initial = dict(start); initial.update(zip(ARM_NAMES, before.tolist()))
        goal = {n: float(after[i]) for n, i in zip(moving, indices)}
        path = robot.plan(side+'_arm', initial, goal)
        if not path.points or len(set(path.joint_names)) != len(path.joint_names) or not set(path.joint_names) <= set(ARM_NAMES) or not set(moving) <= set(path.joint_names):
            raise ValueError('invalid compensated path plan')
        line = after[indices]-before[indices]; length2 = float(line@line)
        for point in path.points:
            if len(point.positions) != len(path.joint_names) or not np.isfinite(point.positions).all():
                raise ValueError('invalid compensated path position')
            state = dict(zip(path.joint_names, point.positions))
            if any(abs(value-start[n]) > 1e-6 for n, value in state.items() if n not in moving):
                raise ValueError('compensated planner moved a held joint')
            delta = np.array([state[n] for n in moving])-before[indices]
            u = np.clip(float(delta@line)/length2, 0., 1.)
            if np.linalg.norm(delta-u*line) > .0002:
                raise ValueError('compensated planner detoured from sampled path')
        for point, expected in ((path.points[0], before), (path.points[-1], after)):
            state = dict(zip(path.joint_names, point.positions))
            if any(abs(state[n]-expected[i]) > .0002 for n, i in zip(moving, indices)):
                raise ValueError('compensated planner missed endpoint')
        checked += 1
        if checked % 50 == 0: print(f'只读校验补偿路径：{checked}/{count} 段', flush=True)
    return {'checked_edges': checked, 'max_joint_travel_bound_per_interval_rad': .005,
            'scope': 'dense sampled planner checks; not continuous-time external obstacle proof'}


def assess(samples, start, side):
    if not samples: raise ValueError('no coupled motion feedback')
    q = np.array([s['joints'] for s in samples]); moving = moving_names(side)
    initial = np.array([start[n] for n in ARM_NAMES]); delta = q-initial
    progress = []; results = {}
    for name, degrees in zip(moving, AMPLITUDES.values()):
        i = ARM_NAMES.index(name); values = delta[:, i]/math.radians(degrees); progress.append(values)
        stage = 0; cycles = 0
        for value in values:
            if stage == 0 and value >= .65: stage = 1
            elif stage == 1 and value <= -.65: stage = 2
            elif stage == 2 and value >= -.15: cycles += 1; stage = 0
        results[name] = {'observed_cycles': cycles, 'observed_offset_deg': np.degrees([delta[:, i].min(), delta[:, i].max()]).tolist(),
                         'final_error_deg': math.degrees(float(delta[-1, i]))}
    difference = progress[0]-progress[1]
    held = [i for i, name in enumerate(ARM_NAMES) if name not in moving]
    return {'joints': results, 'max_normalized_sync_error': float(max(abs(difference))),
            'rms_normalized_sync_error': float(np.sqrt(np.mean(difference**2))),
            'max_held_joint_drift_rad': float(abs(delta[:, held]).max()), 'sample_count': len(samples)}


def complete(feedback, side, cycles):
    return (all(feedback['joints'][name]['observed_cycles'] == cycles
                and abs(feedback['joints'][name]['final_error_deg']) <= degrees*.25
                for name, degrees in zip(moving_names(side), AMPLITUDES.values()))
            and feedback['max_normalized_sync_error'] <= .35
            and feedback['max_held_joint_drift_rad'] <= .015)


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


def prepare(robot, xml, solution, limits, side, frequency, cycles, joint1_delay_s=0.):
    deadline = time.monotonic()+10
    while not robot.messages['joints'] and time.monotonic() < deadline: robot.spin()
    state = robot.check_body(); names = {j.get('name') for j in ET.fromstring(xml).findall('joint')}
    start = {n: v for n, v in state.items() if n in names}
    models = {s: ArmKinematics(xml, s) for s in ('left', 'right')}; kin = models[side]
    base = base_to_arm(xml, side, start)
    # The single-wrist allowance was widened separately; retain this trial's reviewed posture range.
    geometry = horizontal_geometry(kin, base, np.array([start[n] for n in kin.names]), max_tilt_deg=5.)
    # EX001's first moving axis is checked independently, rather than assumed.
    pose = base.copy()
    for origin, axis, index in kin.chain:
        pose = pose @ origin
        if index is not None:
            if index != 0: raise ValueError('unexpected first joint index')
            direction = pose[:3, :3] @ axis
            tilt = math.degrees(math.acos(float(np.clip(abs(direction[2]), 0., 1.))))
            if tilt > 5: raise ValueError('joint 1 axis is not near vertical')
            geometry['joint1_axis_tilt_deg'] = tilt; break
    tcp = rigid(solution['pairs'][side]['robot_mapping_candidate']['T_link6_tcp_assumed'])
    profile = make_profile(start, models, tcp, side, limits, frequency, cycles)
    verify_sweep(robot, start, side)
    profile = delay_joint1(profile, models, tcp, side, joint1_delay_s)
    if joint1_delay_s:
        geometry['compensated_path_check'] = verify_compensated_path(robot, start, side, profile)
    t, q, v, a, metrics = profile
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    trajectory = JointTrajectory(); trajectory.joint_names = ARM_NAMES
    for at, positions, velocities, accelerations in zip(t, q, v, a):
        point = JointTrajectoryPoint(); point.positions = positions.tolist()
        point.velocities = velocities.tolist(); point.accelerations = accelerations.tolist()
        ns = round(float(at)*1e9); point.time_from_start.sec = ns//1000000000; point.time_from_start.nanosec = ns%1000000000
        trajectory.points.append(point)
    return trajectory, start, {'motion': metrics, 'geometry': geometry}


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
