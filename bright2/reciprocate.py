"""Small, free-space reciprocation test; preview by default, no gripper commands."""
import argparse
import copy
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
from .aruco_reach import ARM_NAMES, prepare_trajectory
from .coordinate_frames import pose_from_xyzrpy, rigid
from .desktop_home import HomeRobot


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


def assess_feedback(samples, start, kin, tcp, base_arm, side, displacement):
    """Count observed out-and-back strokes with 25/75 percent hysteresis."""
    sl = slice(0, 6) if side == 'left' else slice(6, 12)
    reference = base_arm @ kin.fk(np.array([start[n] for n in ARM_NAMES])[sl]) @ tcp
    length = np.linalg.norm(displacement); direction = displacement / length
    progress = []; transverse = []; angles = []; completed = 0; returning = False
    for sample in samples:
        pose = base_arm @ kin.fk(np.array(sample['joints'])[sl]) @ tcp
        delta = pose[:3, 3] - reference[:3, 3]; along = float(delta @ direction)
        progress.append(along / length)
        transverse.append(float(np.linalg.norm(delta - along*direction)))
        angles.append(float(np.linalg.norm(Rotation.from_matrix(reference[:3, :3].T @ pose[:3, :3]).as_rotvec())))
        if not returning and progress[-1] >= .75: returning = True
        elif returning and progress[-1] <= .25: completed += 1; returning = False
    if not progress: raise ValueError('no motion feedback samples')
    return {'observed_cycles': completed, 'progress_range': [min(progress), max(progress)],
            'final_progress': progress[-1], 'max_transverse_m': max(transverse),
            'max_orientation_deg': math.degrees(max(angles)), 'sample_count': len(samples),
            'measurement': 'URDF FK from joint feedback; not independent physical measurement'}


def base_to_arm(xml, side, state):
    """Resolve the frozen body chain; do not confuse neutral with base_link."""
    joints = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
    chain = []; link = side + '_arm_base_link'
    while link != 'base_link':
        if link not in joints or len(chain) > len(joints):
            raise ValueError('missing/cyclic base_link to arm chain')
        joint = joints[link]; chain.append(joint); link = joint.find('parent').get('link')
    result = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.] * 3
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.] * 3
        result = result @ pose_from_xyzrpy(xyz + rpy)
        kind = joint.get('type'); motion = np.eye(4)
        if kind != 'fixed':
            axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
            value = state[joint.get('name')]
            if not np.isfinite(value) or not np.isclose(np.linalg.norm(axis), 1):
                raise ValueError('invalid body joint')
            if kind == 'prismatic': motion[:3, 3] = axis * value
            elif kind in ('revolute', 'continuous'): motion[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
            else: raise ValueError('unsupported body joint')
        result = result @ motion
    return rigid(result)


def arrays(trajectory):
    return (np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in trajectory.points]),
            *[np.array([getattr(p, field) for p in trajectory.points], dtype=float)
              for field in ('positions', 'velocities', 'accelerations')])


def repeated(trajectory, cycles, period_s):
    """Time reverse a resting path: velocity changes sign, acceleration does not."""
    if type(cycles) is not int or not 1 <= cycles <= 10:
        raise ValueError('cycles must be 1..10')
    if not math.isfinite(period_s) or not 2 <= period_s <= 30:
        raise ValueError('period must be 2..30 seconds')
    t, q, v, a = arrays(trajectory)
    if (len(t) < 2 or any(x.shape != (len(t), 12) for x in (q, v, a))
            or not all(np.isfinite(x).all() for x in (t, q, v, a)) or np.any(np.diff(t) <= 0)):
        raise ValueError('invalid source trajectory')
    if not np.allclose(v[[0, -1]], 0, atol=1e-12) or not np.allclose(a[[0, -1]], 0, atol=1e-12):
        raise ValueError('source must start and finish at rest with zero acceleration')
    t = t - t[0]; scale = max(1., period_s / (2 * t[-1]))
    t *= scale; v /= scale; a /= scale ** 2
    output = copy.deepcopy(trajectory); output.points = []
    elapsed = .2
    for half in range(2 * cycles):
        reverse = half % 2 == 1
        indices = list(range(len(t) - 1, -1, -1)) if reverse else list(range(len(t)))
        for ordinal, index in enumerate(indices):
            if half and ordinal == 0: continue
            point = copy.deepcopy(trajectory.points[index])
            point.velocities = ((-1 if reverse else 1) * v[index]).tolist()
            point.accelerations = a[index].tolist()
            offset = t[-1] - t[index] if reverse else t[index]
            ns = round((elapsed + offset) * 1e9)
            point.time_from_start.sec = ns // 1000000000
            point.time_from_start.nanosec = ns % 1000000000
            output.points.append(point)
        elapsed += t[-1]
    return output, {'cycles': cycles, 'actual_period_s': float(2 * t[-1]),
                    'requested_period_s': period_s, 'duration_s': float(elapsed)}


def inspect_path(trajectory, kin, tcp, base_arm, side, displacement):
    """Sample the actual controller spline, not only planner waypoints."""
    t, q, v, a = arrays(trajectory)
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    grid = np.concatenate([np.linspace(lo, hi, max(10, math.ceil((hi-lo)/.01)) + 1)
                           for lo, hi in zip(t, t[1:])])
    sl = slice(0, 6) if side == 'left' else slice(6, 12)
    reference = base_arm @ kin.fk(q[0, sl]) @ tcp
    points = []; angles = []
    for values in curve(grid):
        if max(abs(values - q[0])) > .20:
            raise ValueError('planned joint excursion exceeds 0.20 rad')
        pose = base_arm @ kin.fk(values[sl]) @ tcp
        points.append(pose[:3, 3] - reference[:3, 3])
        angles.append(np.linalg.norm(Rotation.from_matrix(reference[:3, :3].T @ pose[:3, :3]).as_rotvec()))
    points = np.array(points); length = np.linalg.norm(displacement); direction = displacement / length
    along = points @ direction
    transverse = np.linalg.norm(points - along[:, None] * direction, axis=1)
    result = {'sample_count': len(grid), 'max_transverse_m': float(max(transverse)),
              'max_orientation_deg': float(math.degrees(max(angles))),
              'max_base_z_drift_m': float(max(abs(points[:, 2]))),
              'along_range_m': [float(min(along)), float(max(along))],
              'endpoint_error_m': float(np.linalg.norm(points[-1] - displacement))}
    if (max(transverse) > .002 or max(angles) > math.radians(1)
            or min(along) < -.002 or max(along) > length + .002 or result['endpoint_error_m'] > .0015):
        raise ValueError('planned path is not a sufficiently straight fixed-orientation stroke: ' + str(result))
    return result


def prepare(robot, solution, xml, args):
    deadline = time.monotonic() + 10
    while not robot.messages['joints'] and time.monotonic() < deadline: robot.spin()
    state = robot.check_body()
    names = {j.get('name') for j in ET.fromstring(xml).findall('joint')}
    start = {n: v for n, v in state.items() if n in names}
    models = {s: (ArmKinematics(xml, s), rigid(solution['pairs'][s]['robot_mapping_candidate']['T_link6_tcp_assumed']))
              for s in ('left', 'right')}
    kin, tcp = models[args.arm]; q = np.array([start[n] for n in kin.names])
    base_arm = base_to_arm(xml, args.arm, start)
    displacement = np.zeros(3); displacement['xy'.index(args.axis)] = args.stroke_mm / 1000
    target = kin.fk(q) @ tcp
    target[:3, 3] += base_arm[:3, :3].T @ displacement
    desired = np.linalg.inv(kin.zero) @ target @ np.linalg.inv(tcp)
    goal_q, ik = kin.inverse(desired, q)
    if max(abs(goal_q - q)) > .20:
        raise ValueError('small stroke requires excessive joint excursion; choose a different starting pose')
    goal = dict(zip(kin.names, goal_q.tolist())); diagnostics = {}
    forward = prepare_trajectory(robot.plan(args.arm + '_arm', start, goal), start, goal, models,
                                 max_tcp_speed=.10, diagnostics=diagnostics)
    path = inspect_path(forward, kin, tcp, base_arm, args.arm, displacement)
    trajectory, timing = repeated(forward, args.cycles, args.period_s)
    return trajectory, start, {'ik': ik, 'forward_motion': diagnostics, 'path': path, **timing,
                               'displacement_base_m': displacement.tolist(), 'frame': 'base_link'}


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
