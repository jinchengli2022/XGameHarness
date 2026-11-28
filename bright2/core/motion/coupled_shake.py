import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.interpolate import BPoly
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.frames import rigid
from bright2.core.motion.reciprocate import base_to_arm
from bright2.core.motion.shake import horizontal_geometry
from bright2.core.motion.shake import positive_limit
from bright2.core.motion.shake import wave

AMPLITUDES = {0: 3., 4: 5.}


SPEED_BUDGET = 1.2


ACCELERATION_BUDGETS = {0: 4., 4: 6.5}


TCP_SPEED_BUDGET = .4


MARGIN = 1.1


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
    from trajectory_msgs.msg import JointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    trajectory = JointTrajectory(); trajectory.joint_names = ARM_NAMES
    for at, positions, velocities, accelerations in zip(t, q, v, a):
        point = JointTrajectoryPoint(); point.positions = positions.tolist()
        point.velocities = velocities.tolist(); point.accelerations = accelerations.tolist()
        ns = round(float(at)*1e9); point.time_from_start.sec = ns//1000000000; point.time_from_start.nanosec = ns%1000000000
        trajectory.points.append(point)
    return trajectory, start, {'motion': metrics, 'geometry': geometry}
