"""Empty-gripper horizontal wrist test: only joint 5 moves; preview by default."""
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
from scipy.spatial.transform import Rotation

from .arm_kinematics import ArmKinematics
from .aruco_reach import ARM_NAMES
from .reciprocate import ReciprocatingRobot, base_to_arm

DEFAULT_AMPLITUDE_DEG = 7.
DEFAULT_FREQUENCY_HZ = 1.2
DEFAULT_CYCLES = 3
WRIST_SPEED_LIMIT = 1.2
WRIST_ACCELERATION_LIMIT = 6.5  # Shared profile; loaded behavior has not been validated.
WRIST_AXIS_TILT_LIMIT_DEG = 10.  # User-requested posture allowance; not a hardware/load rating.


def horizontal_geometry(kin, base_arm, angles, *, max_tilt_deg=None):
    """Check joint 5's actual axis in base_link at this arm posture."""
    limit = WRIST_AXIS_TILT_LIMIT_DEG if max_tilt_deg is None else max_tilt_deg
    if not math.isfinite(limit) or not 0 < limit <= 90:
        raise ValueError('axis tilt limit must be finite and within (0, 90] degrees')
    pose = base_arm.copy()
    for origin, axis, index in kin.chain:
        pose = pose @ origin
        if index == 4:
            direction = pose[:3, :3] @ axis
            tilt = math.degrees(math.acos(float(np.clip(abs(direction[2]), 0., 1.))))
            if tilt > limit + 1e-9:
                raise ValueError(f'joint 5 axis is {tilt:.2f} degrees from base vertical (limit {limit:g}); not a horizontal wrist swing at this posture')
            return {'joint_axis_base': direction.tolist(), 'axis_tilt_from_base_vertical_deg': tilt,
                    'axis_tilt_limit_deg': limit,
                    'reference_frame': 'base_link; not a measured tabletop normal'}
        if index is not None:
            rotation = np.eye(4)
            rotation[:3, :3] = Rotation.from_rotvec(axis * angles[index]).as_matrix()
            pose = pose @ rotation
    raise ValueError('joint 5 axis not found')


def add_motion_arguments(parser, prefix=''):
    """Both launchers use these defaults; shell wrappers must not override them."""
    parser.add_argument('--'+prefix+'amplitude-deg', type=float, default=DEFAULT_AMPLITUDE_DEG)
    parser.add_argument('--'+prefix+'frequency-hz', type=float, default=DEFAULT_FREQUENCY_HZ)
    parser.add_argument('--'+prefix+'cycles', type=int, default=DEFAULT_CYCLES)
    parser.add_argument('--'+prefix+'max-velocity-rad-s', type=float,
                        help='velocity budget; cannot exceed manufacturer/URDF limits')
    parser.add_argument('--'+prefix+'max-acceleration-rad-s2', type=float,
                        help='acceleration budget; cannot exceed manufacturer limits')


def validate_settings(amplitude_deg, frequency, cycles):
    if not math.isfinite(amplitude_deg) or not 1 <= amplitude_deg <= 20:
        raise ValueError('amplitude must be 1..20 degrees')
    if not math.isfinite(frequency) or not .2 <= frequency <= 1.5:
        raise ValueError('frequency must be 0.2..1.5 Hz')
    if type(cycles) is not int or not 2 <= cycles <= 8:
        raise ValueError('cycles must be 2..8')


def wave(amplitude, frequency, cycles, dt=.01):
    """Sine of a smoothly ramped phase; nonzero acceleration at reversals."""
    validate_settings(math.degrees(amplitude), frequency, cycles)
    ramp = 1 / frequency; total = (cycles + 1) / frequency
    t = np.linspace(0, total, math.ceil(total / dt) + 1)
    phase = np.empty_like(t); speed = np.empty_like(t); acceleration = np.empty_like(t)
    for i, value in enumerate(t):
        if value < ramp or value > total-ramp:
            reverse = value > total-ramp
            u = ((total-value) if reverse else value) / ramp
            integral = 2.5*u**4 - 3*u**5 + u**6
            rate = 10*u**3 - 15*u**4 + 6*u**5
            derivative = 30*u**2 - 60*u**3 + 30*u**4
            phase[i] = 2*math.pi*(cycles-frequency*ramp*integral) if reverse else 2*math.pi*frequency*ramp*integral
            speed[i] = 2*math.pi*frequency*rate
            acceleration[i] = (-1 if reverse else 1)*2*math.pi*frequency*derivative/ramp
        else:
            phase[i] = 2*math.pi*frequency*(value-ramp/2)
            speed[i] = 2*math.pi*frequency; acceleration[i] = 0
    q = amplitude*np.sin(phase)
    v = amplitude*np.cos(phase)*speed
    a = amplitude*(-np.sin(phase)*speed**2 + np.cos(phase)*acceleration)
    q[[0, -1]] = 0.; v[[0, -1]] = 0.; a[[0, -1]] = 0.
    return t, q, v, a


def positive_limit(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError('motion limits must be finite and positive')
    return value


def build(start, models, side, amplitude_deg, frequency, cycles, configured_limits,
          *, max_velocity=None, max_acceleration=None):
    index = ARM_NAMES.index(side + '_arm_joint5'); kin = models[side]
    configured = configured_limits[side + '_arm_joint5']
    if not configured.get('has_velocity_limits') or not configured.get('has_acceleration_limits'):
        raise ValueError('manufacturer wrist limits must be enabled')
    manufacturer_velocity = min(positive_limit(configured['max_velocity']), positive_limit(kin.velocity[-2]))
    manufacturer_acceleration = positive_limit(configured['max_acceleration'])
    requested_velocity = positive_limit(WRIST_SPEED_LIMIT if max_velocity is None else max_velocity)
    requested_acceleration = positive_limit(WRIST_ACCELERATION_LIMIT if max_acceleration is None else max_acceleration)
    if max_velocity is not None and requested_velocity > manufacturer_velocity:
        raise ValueError(f'requested velocity exceeds manufacturer/URDF limit {manufacturer_velocity:g} rad/s')
    if max_acceleration is not None and requested_acceleration > manufacturer_acceleration:
        raise ValueError(f'requested acceleration exceeds manufacturer limit {manufacturer_acceleration:g} rad/s²')
    velocity_limit = min(requested_velocity, manufacturer_velocity)
    acceleration_limit = min(requested_acceleration, manufacturer_acceleration)
    t, offset, speed, acceleration = wave(math.radians(amplitude_deg), frequency, cycles)
    initial = np.array([start[n] for n in ARM_NAMES])
    if (initial[index]-math.radians(amplitude_deg) < kin.lower[-2]
            or initial[index]+math.radians(amplitude_deg) > kin.upper[-2]):
        raise ValueError('wrist sweep exceeds position limits')
    q = np.tile(initial, (len(t), 1)); q[:, index] += offset
    v = np.zeros_like(q); v[:, index] = speed
    a = np.zeros_like(q); a[:, index] = acceleration
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    lower = np.concatenate([models[s].lower for s in ('left', 'right')])
    upper = np.concatenate([models[s].upper for s in ('left', 'right')])
    # Nonmoving joints may have small feedback offsets beyond nominal limits;
    # never clamp them or command a correction during this single-joint test.
    if np.min(curve.c[:, :, index]) < lower[index] or np.max(curve.c[:, :, index]) > upper[index]:
        raise ValueError('wrist sweep exceeds position limits')
    v_bound = float(np.max(abs(curve.derivative().c[:, :, index])))
    a_bound = float(np.max(abs(curve.derivative(2).c[:, :, index])))
    factors = {'requested_timing': 1., 'velocity': 1.1*v_bound/velocity_limit,
               'acceleration': math.sqrt(1.1*a_bound/acceleration_limit)}
    scale = max(factors.values())
    metrics = {'joint': ARM_NAMES[index], 'moving_joints': [ARM_NAMES[index]],
               'amplitude_deg': amplitude_deg, 'cycles': cycles,
               'requested_frequency_hz': frequency, 'actual_cruise_frequency_hz': frequency/scale,
               'duration_s': float(t[-1]*scale + .2), 'ramp_s': scale/frequency,
               'time_scale': scale, 'velocity_bound_rad_s': v_bound/scale,
               'acceleration_bound_rad_s2': a_bound/scale**2,
               'velocity_limit_rad_s': velocity_limit, 'acceleration_limit_rad_s2': acceleration_limit,
               'requested_velocity_limit_rad_s': requested_velocity,
               'requested_acceleration_limit_rad_s2': requested_acceleration,
               'manufacturer_velocity_limit_rad_s': manufacturer_velocity,
               'manufacturer_acceleration_limit_rad_s2': manufacturer_acceleration,
               'retime_factors': factors, 'limiting_constraint': max(factors, key=factors.get)}
    return t*scale+.2, q, v/scale, a/scale**2, metrics


def verify_sweep(robot, start, side, amplitude):
    """Ask existing planner to check the same one-dimensional joint sweep."""
    joint = side + '_arm_joint5'; low = dict(start); low[joint] -= amplitude
    high = start[joint] + amplitude
    trajectory = robot.plan(side + '_arm', low, {joint: high})
    names = trajectory.joint_names
    if joint not in names or len(set(names)) != len(names) or not set(names) <= set(ARM_NAMES) or len(trajectory.points) < 2:
        raise ValueError('invalid wrist sweep plan')
    for point in trajectory.points:
        if len(point.positions) != len(names) or not np.isfinite(point.positions).all():
            raise ValueError('invalid wrist sweep positions')
        state = dict(zip(names, point.positions))
        if any(abs(value-start[name]) > 1e-6 for name, value in state.items() if name != joint):
            raise ValueError('planner needed other joints to move; wrist-only sweep refused')
        if not low[joint]-1e-6 <= state[joint] <= high+1e-6:
            raise ValueError('planner left wrist sweep range')
    i = names.index(joint)
    if abs(trajectory.points[0].positions[i]-low[joint]) > .002 or abs(trajectory.points[-1].positions[i]-high) > .002:
        raise ValueError('planner missed wrist sweep endpoints')


def prepare_motion(robot, models, base_arm, start, side, limits, amplitude, frequency, cycles,
                   *, max_velocity=None, max_acceleration=None, compute=None):
    """Shared motion entry for standalone and keyboard; no lifecycle or gripper writes.

    Change motion planning here (including future waveforms), not in shell wrappers
    or keyboard_shake. Both callers serialize and execute this exact trajectory.
    """
    validate_settings(amplitude, frequency, cycles)
    kin = models[side]
    geometry = horizontal_geometry(kin, base_arm, np.array([start[n] for n in kin.names]))
    def generate():
        return build(start, models, side, amplitude, frequency, cycles, limits,
                     max_velocity=max_velocity, max_acceleration=max_acceleration)
    t, q, v, a, metrics = generate() if compute is None else compute(robot, generate)
    verify_sweep(robot, start, side, math.radians(amplitude))
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    trajectory = JointTrajectory(); trajectory.joint_names = ARM_NAMES
    for at, position, speed, acceleration in zip(t, q, v, a):
        point = JointTrajectoryPoint()
        point.positions = position.tolist(); point.velocities = speed.tolist(); point.accelerations = acceleration.tolist()
        ns = round(float(at)*1e9); point.time_from_start.sec = ns//1000000000; point.time_from_start.nanosec = ns%1000000000
        trajectory.points.append(point)
    return trajectory, {'motion': metrics, 'geometry': geometry}


def assess(samples, start, side, amplitude_deg):
    index = ARM_NAMES.index(side + '_arm_joint5'); initial = np.array([start[n] for n in ARM_NAMES])
    if not samples: raise ValueError('missing wrist feedback')
    q = np.array([s['joints'] for s in samples]); delta = q-initial
    progress = delta[:, index]/math.radians(amplitude_deg)
    stage = 0; cycles = 0
    for value in progress:
        if stage == 0 and value >= .65: stage = 1
        elif stage == 1 and value <= -.65: stage = 2
        elif stage == 2 and value >= -.15: cycles += 1; stage = 0
    return {'observed_cycles': cycles, 'observed_offset_deg': np.degrees([min(delta[:, index]), max(delta[:, index])]).tolist(),
            'final_error_deg': float(math.degrees(delta[-1, index])),
            'max_other_joint_drift_rad': float(np.max(abs(np.delete(delta, index, axis=1)))),
            'sample_count': len(samples)}


def moving_joint_names(motion, side):
    """Motion/feedback contract shared by both session lifecycle adapters."""
    return tuple(motion.get('moving_joints', [side + '_arm_joint5']))


def assess_motion(samples, start, side, motion):
    # Future changes to the motion's completion criteria belong here too.
    return assess(samples, start, side, motion['amplitude_deg'])


def feedback_complete(feedback, motion):
    return feedback['observed_cycles'] == motion['cycles'] and abs(feedback['final_error_deg']) <= 2.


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
