"""Plan an open-gripper approach through the supplied grasp reference point."""
import math
import sys

import numpy as np
from scipy.optimize import least_squares, minimize
from scipy.special import expit, logit
from scipy.spatial.transform import Rotation

from bright2.core.frames import unit_direction
from bright2.core.interfaces import NoPlannedTrajectory
from bright2.core.motion.arm import checked_compute
from bright2.core.motion.cartesian import inspect, plan_pose
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.orientation import JOINT_MARGIN_RAD, cup_target
from bright2.core.motion.trajectory import prepare_trajectory, stage_timing


ENTRY_STANDOFF_M = .010
DEPTH_M = .020


def radial_geometry(center, opening, reference_forward):
    """All vectors are in the selected physical arm-base frame."""
    line = unit_direction(center)
    normal = unit_direction(opening)
    projected = line - normal * np.dot(line, normal)
    if np.linalg.norm(projected) < 1e-9:
        # All headings are perpendicular to the line. Use a stable azimuth origin.
        projected = reference_forward - normal * np.dot(reference_forward, normal)
        if np.linalg.norm(projected) < 1e-9:
            axis = np.eye(3)[np.argmin(np.abs(normal))]
            projected = axis - normal * np.dot(axis, normal)
    forward = unit_direction(projected)
    return line, normal, forward


def select_grasp(kin, tcp, center, opening, seed, report=None, *, down_in_arm=None):
    """Solve both endpoints with one heading and, on fallback, one downward pitch."""
    line, normal, preferred = radial_geometry(center, opening, kin.fk(seed)[:3, 0])
    tangent = np.cross(normal, preferred)
    low = kin.lower + JOINT_MARGIN_RAD
    high = kin.upper - JOINT_MARGIN_RAD

    def poses(angle, down_pitch=None):
        forward = math.cos(angle)*preferred + math.sin(angle)*tangent
        rotation = np.column_stack((forward, np.cross(-normal, forward), -normal))
        if down_pitch is not None:
            # Pitch about a world-horizontal axis. Positive pitch descends even
            # when the observed cup axis or the arm mounting frame is tilted.
            up = -down_in_arm
            lateral = np.cross(up, forward)
            horizontal_length = math.hypot(*lateral)
            elevation = math.atan2(forward @ up, horizontal_length)
            if horizontal_length == 0.:
                lateral = np.cross(up, rotation[:, 1])
                horizontal_length = math.hypot(*lateral)
            turn = Rotation.from_rotvec((lateral / horizontal_length) * (elevation + down_pitch))
            rotation = turn.as_matrix() @ rotation
            forward = rotation[:, 0]
        entry = np.eye(4)
        entry[:3, :3] = rotation @ tcp[:3, :3]
        entry[:3, 3] = center - ENTRY_STANDOFF_M*forward
        closing = entry.copy()
        closing[:3, 3] = center + DEPTH_M*forward
        return forward, entry, closing

    def emit(angles, role, attempt):
        if report is not None and np.isfinite(angles).all():
            _, entry, closing = poses(*angles)
            pitch = math.degrees(angles[1]) if len(angles) == 2 else None
            report(role, attempt, math.degrees(angles[0]), pitch, entry, closing)

    def pose_error(q, target):
        actual = kin.fk(q) @ tcp
        rotation = Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).as_rotvec()
        return np.r_[1000*(actual[:3, 3]-target[:3, 3]), rotation]

    def constraints(x):
        _, entry, closing = poses(*x[12:])
        return np.r_[pose_error(x[:6], entry), pose_error(x[6:12], closing)]

    def valid(x):
        joints = x[:12].reshape(2, 6)
        if not np.isfinite(x).all() or np.any(joints < low-1e-10) or np.any(joints > high+1e-10):
            return False
        for values in constraints(x).reshape(2, 6):
            if np.linalg.norm(values[:3]) > .30 or np.linalg.norm(values[3:]) > math.radians(.3):
                return False
        return True

    def fixed(seed, target):
        return least_squares(lambda q: pose_error(q, target) * [1, 1, 1, 15, 15, 15],
                             np.clip(seed, low, high), bounds=(low, high), max_nfev=120).x

    rng = np.random.default_rng(929)
    starts = [np.clip(seed, low, high), (low+high)/2, *rng.uniform(low, high, size=(6, 6))]
    # Ten degrees is a first candidate. The coupled search can vary the pitch.
    initial_angles = [0.] if down_in_arm is None else [0., math.radians(10.)]
    _, entry, closing = poses(*initial_angles)
    candidates = []
    for attempt, start in enumerate(starts, 1):
        q = fixed(start, entry)
        error = pose_error(q, entry)
        if np.linalg.norm(error[:3]) > .30 or np.linalg.norm(error[3:]) > math.radians(.3):
            emit(initial_angles, 'rejected', attempt)
            continue
        x = np.r_[q, fixed(q, closing), initial_angles]
        accepted = valid(x)
        emit(initial_angles, 'feasible' if accepted else 'rejected', attempt)
        if accepted:
            candidates.append(x)
            break

    if not candidates:
        # Search either side of the cup under the same two endpoint constraints.
        # For an inclined grasp, fit the pitch as well as the azimuth.
        bounds = list(zip(low, high))*2 + [(-math.pi, math.pi)]
        def physical_parameters(x):
            if down_in_arm is None:
                return x
            # Parametrize the downward hemisphere smoothly, without an angle cutoff.
            return np.r_[x[:13], (math.pi/2) * expit(x[13])]

        def objective(params):
            x = physical_parameters(params)
            cost = x[12]**2
            if down_in_arm is not None:
                cost += (x[13] - initial_angles[1])**2
            return .5*cost

        if down_in_arm is not None:
            bounds.append((None, None))
        for i, start in enumerate(starts):
            angle = 2*math.pi*((i+.5)/len(starts)-.5)
            angles = [angle, *initial_angles[1:]]
            if down_in_arm is None:
                x0 = np.r_[start, start, angles]
            else:
                _, entry, closing = poses(*angles)
                q = fixed(start, entry)
                x0 = np.r_[q, fixed(q, closing), angle, logit(initial_angles[1] / (math.pi/2))]
            fit = minimize(objective, x0, method='SLSQP', bounds=bounds,
                           constraints=[dict(type='eq', fun=lambda p: constraints(physical_parameters(p)))],
                           options=dict(maxiter=100, ftol=1e-9))
            candidate = physical_parameters(fit.x)
            accepted = valid(candidate)
            emit(candidate[12:], 'feasible' if accepted else 'rejected', len(starts)+i+1)
            if accepted:
                candidates.append(candidate)
    if not candidates:
        mode = '水平侧向' if down_in_arm is None else '斜向下'
        raise ValueError(f'{mode}抓握未找到同时可达的进近与深入姿态')
    def rank(x):
        forward, _, _ = poses(*x[12:])
        angle = math.acos(float(np.clip(line @ forward, -1., 1.)))
        return (round(angle, 12), np.linalg.norm(x[:6]-seed) + np.linalg.norm(x[6:12]-x[:6]))
    x = min(candidates, key=rank)
    emit(x[12:], 'selected', None)
    forward, entry, closing = poses(*x[12:])
    tcp_to_side = None
    if down_in_arm is not None:
        _, _, side_closing = poses(x[12])
        tcp_to_side = np.linalg.inv(closing) @ side_closing
    return (x[:6], x[6:12], entry, closing, forward, math.degrees(x[12]),
            math.degrees(rank(x)[0]), tcp_to_side)


def plan_radial_cup(robot, models, base_arm, start, point, opening_direction, arm, report=None):
    args = (robot, models, base_arm, start, point, opening_direction, arm, report)
    try:
        return _plan_radial_path(*args, downward=False)
    except (ValueError, NoPlannedTrajectory) as exc:
        horizontal_error = exc
    print(f'水平侧向抓握规划失败（{horizontal_error}），尝试斜向下抓握。', file=sys.stderr, flush=True)
    try:
        return _plan_radial_path(*args, downward=True)
    except (ValueError, NoPlannedTrajectory) as exc:
        message = f'水平侧向抓握：{horizontal_error}；斜向下抓握：{exc}'
        if isinstance(horizontal_error, NoPlannedTrajectory) or isinstance(exc, NoPlannedTrajectory):
            raise NoPlannedTrajectory(message) from exc
        raise ValueError(message) from exc


def _plan_radial_path(robot, models, base_arm, start, point, opening_direction, arm, report, *, downward):
    kin, tcp = models[arm]
    center = (kin.zero @ np.r_[point, 1.])[:3]
    opening = kin.zero[:3, :3] @ unit_direction(opening_direction)
    seed = np.array([start[n] for n in kin.names])
    mode = 'downward' if downward else 'side'
    def emit(role, attempt, angle, pitch, entry, closing):
        report(dict(role=role, attempt=attempt, angle_deg=angle, grasp_mode=mode, pitch_down_deg=pitch, arm=arm,
                    entry=(base_arm @ entry).tolist(), closing=(base_arm @ closing).tolist()))

    down = -base_arm[2, :3] if downward else None  # base_link -Z in the physical arm frame
    q_entry, q_close, entry, closing, forward, azimuth, bearing, tcp_to_side = checked_compute(
        robot, lambda: select_grasp(kin, tcp, center, opening, seed, emit if report else None, down_in_arm=down))
    entry = base_arm @ entry
    closing = base_arm @ closing
    goal = dict(zip(kin.names, q_entry.tolist()))
    source = robot.plan(arm+'_arm', start, goal)
    planner_segments = {}
    approach = checked_compute(robot, lambda: prepare_trajectory(
        source, start, goal, models, **stage_timing(robot), max_tcp_speed=.02, max_joint_speed=.10,
        segment_diagnostics=planner_segments))
    # The planner can end a little away from its requested goal. Start the
    # insertion at that actual polynomial endpoint so both segments join at rest.
    at_entry = dict(start)
    at_entry.update(zip(ARM_NAMES, approach.points[-1].positions))
    actual_entry = base_arm @ kin.fk([at_entry[n] for n in kin.names]) @ tcp
    if np.linalg.norm(actual_entry[:3, 3]-entry[:3, 3]) > .001:
        raise ValueError('进近轨迹未到达抓取基准点前的直线起点')
    goal = dict(zip(kin.names, q_close.tolist()))
    source = robot.plan(arm+'_arm', at_entry, goal)
    insert = checked_compute(robot, lambda: prepare_trajectory(
        source, at_entry, goal, models, **stage_timing(robot), max_tcp_speed=.01, max_joint_speed=.08,
        segment_diagnostics=planner_segments))
    try:
        _, insert_line = checked_compute(robot, lambda: inspect(insert, models, base_arm, entry, closing, linear=True, arm=arm))
    except ValueError:
        # Retry an invalid native spline through Cartesian waypoints.
        insert, goal, _, replacement = plan_pose(robot, models, base_arm, at_entry, closing, arm=arm)
        planner_segments['inactive_planner_motion'][-1]['replanned'] = True
        for key in planner_segments:
            planner_segments[key].extend(replacement[key])
        _, insert_line = checked_compute(robot, lambda: inspect(insert, models, base_arm, entry, closing, linear=True, arm=arm))
    actual_q = dict(zip(ARM_NAMES, insert.points[-1].positions))
    final = np.array([actual_q[n] for n in kin.names])
    if np.any(final < kin.lower+JOINT_MARGIN_RAD-1e-8) or np.any(final > kin.upper-JOINT_MARGIN_RAD+1e-8):
        raise ValueError('深入终点不满足关节限位余量')
    actual_close = base_arm @ kin.fk(final) @ tcp
    if np.linalg.norm(actual_close[:3, 3]-closing[:3, 3]) > .001:
        raise ValueError(f'深入轨迹未到达抓取基准点后 {1000*DEPTH_M:g} mm 的闭爪目标')

    def nanoseconds(p):
        return p.time_from_start.sec*1_000_000_000 + p.time_from_start.nanosec
    shift = nanoseconds(approach.points[-1]) - nanoseconds(insert.points[0])
    for p in insert.points[1:]:
        p.time_from_start.sec, p.time_from_start.nanosec = divmod(nanoseconds(p)+shift, 1_000_000_000)
        approach.points.append(p)
    duration = nanoseconds(approach.points[-1])*1e-9
    if duration > 120. and getattr(robot, "stage_joint_limits", None) is None:
        raise ValueError('抓取轨迹超过 120 秒')
    center_base = (base_arm @ np.r_[center, 1.])[:3]
    forward_base = base_arm[:3, :3] @ forward
    # Rectification uses the selected closing transform, including its offset.
    _, ik = cup_target(base_arm, center_base, tcp, base_arm[:3, :3] @ opening)
    upright = np.asarray(ik['upright_reference_tcp_base'])
    upright[:3, 3] += DEPTH_M*np.asarray(ik['upright_heading_base'])
    if tcp_to_side is not None:
        # The upright reference is a cup pose. Preserve the inclined grasp on the cup.
        upright = upright @ np.linalg.inv(tcp_to_side)
    pitch_down = math.degrees(math.atan2(-forward_base[2], np.linalg.norm(forward_base[:2])))
    ik.update(method='radial_grasp_reference_opening_axis', approach_policy='downward' if downward else 'closest_to_base_line',
              preferred_approach_policy='base_to_cup', grasp_mode=mode, pitch_down_deg=pitch_down,
              opening_direction_tcp=(closing[:3,:3].T @ base_arm[:3,:3] @ opening).tolist(),
              approach_direction_base=forward_base.tolist(), cup_azimuth_deg=azimuth,
              angle_to_base_line_deg=bearing, desired_tcp_base=closing.tolist(),
              upright_reference_tcp_base=upright.tolist(),
              rigid_transform_to_upright_base=(upright @ np.linalg.inv(closing)).tolist())
    info = dict(arm=arm, kind='absolute_target', orientation_policy='cup', grasp_policy='radial_insert',
                input_xyz_m=list(point), grasp_reference_base_m=center_base.tolist(),
                center_base_m=center_base.tolist(),  # historical name for the radial reference point
                insertion_depth_m=DEPTH_M, offset_base_m=(DEPTH_M*forward_base).tolist(),
                start_tcp_base=(base_arm @ kin.fk(seed) @ tcp).tolist(),
                entry_tcp_base=entry.tolist(), target_tcp_base=closing.tolist(), ik=ik,
                duration_s=duration, planned_lines=[insert_line], **planner_segments)
    if tcp_to_side is not None:
        info['tcp_to_side_grasp'] = tcp_to_side.tolist()
    return approach, goal, dict(start, **goal), info
