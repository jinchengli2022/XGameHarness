"""Horizontal cup transfer and side regrasp for the two-joint shake."""
import copy
import math
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from bright2.core.frames import unit_direction
from bright2.core.interfaces import NoPlannedTrajectory
from bright2.core.motion.arm import checked_compute
from bright2.core.motion import cover
from bright2.core.motion.cartesian import plan_pose, solve_pose
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.radial_cup import DEPTH_M
from bright2.core.motion.two_joint_shake import AMPLITUDES
from bright2.core.motion.trajectory import prepare_trajectory, stage_timing

# Preserve the previous final pregrasp distance from the cup grasp reference.
SIDE_STANDOFF_M = cover.RADIUS + .025
# TCP lift before the constant-height centering transfer.
CENTER_LIFT_M = .004
# TCP lift after the side regrasp, before shaking.
SHAKE_LIFT_M = .005
# A commanded clearance above the closed cup bottom, not an acceptance gate.
REGRASP_TOP_CLEARANCE_M = .060


def centerline(left_base, right_base, mouth, *, forward_distance_m=None):
    lateral = unit_direction(np.r_[left_base[:2, 3] - right_base[:2, 3], 0.])
    forward = np.array([lateral[1], -lateral[0], 0.])
    midpoint = (left_base[:3, 3] + right_base[:3, 3]) / 2
    target = mouth - lateral * ((mouth - midpoint) @ lateral)
    if forward_distance_m is not None:
        # Set the horizontal distance from the base-to-base line as well as
        # centering laterally. The placement planner determines table height.
        target[:2] = midpoint[:2] + forward_distance_m * forward[:2]
    return target, forward


def plan_segments(robot, models, base, start, side, segments):
    """Join native, checked segments at their actual controller endpoints."""
    kin, tcp = models[side]
    state = dict(start)
    initial = base @ kin.fk([state[n] for n in kin.names]) @ tcp
    output = None
    segment_records = {key: [] for key in ('inactive_planner_motion', 'native_endpoints',
                                           'ik_position_errors_m', 'planned_lines')}
    def stamp(point):
        return point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec
    for target, linear in segments:
        part, goal, _, info = plan_pose(robot, models, base, state, target,
                                        linear=linear, arm=side)
        for key, records in segment_records.items():
            records.extend(info[key])
        if output is None:
            output = part
        else:
            shift = stamp(output.points[-1]) - stamp(part.points[0])
            for point in part.points[1:]:
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(stamp(point)+shift, 1_000_000_000)
                output.points.append(point)
        state.update(zip(ARM_NAMES, part.points[-1].positions))
    info.update(start_tcp_base=initial.tolist(), duration_s=stamp(output.points[-1])*1e-9,
                **segment_records)
    return output, goal, state, info


def plan_center(robot, models, base, start, arm, plane, mouth_target, offset, tcp_to_side=None):
    kin, tcp = models[arm]
    initial = base @ kin.fk([start[n] for n in kin.names]) @ tcp
    to_side = np.eye(4) if tcp_to_side is None else np.asarray(tcp_to_side)
    _, mouth, _ = cover.cup_geometry(initial @ to_side, tcp[:3, :3], offset)
    delta_xy = mouth_target[:2] - mouth[:2]
    has_transfer = bool(np.any(delta_xy))
    transfer_lift_m = CENTER_LIFT_M if has_transfer else 0.
    lifted = initial.copy()
    lifted[2, 3] += transfer_lift_m
    slide = lifted.copy()
    slide[:2, 3] += delta_xy
    seat = slide.copy()
    low, _, _ = cover.rim_heights(slide @ to_side, tcp[:3, :3], plane, offset)
    seat[2, 3] -= low
    segments = []
    if has_transfer:
        # Keep the lifted base-frame Z throughout the horizontal transfer.
        segments.extend([(lifted, True), (slide, True)])
    if low != 0.:
        segments.append((seat, True))
    if segments:
        trajectory, goal, end, info = plan_segments(robot, models, base, start, arm, segments)
    else:
        # At the commanded pose. Execution records the measured rim heights.
        from trajectory_msgs.msg import JointTrajectory
        trajectory, goal, end = JointTrajectory(), {}, dict(start)
        info = dict(start_tcp_base=initial.tolist(), target_tcp_base=seat.tolist(), planned_lines=[],
                    ik_position_errors_m=[], native_endpoints=[], inactive_planner_motion=[])

    planned_pose = base @ kin.fk([end[n] for n in kin.names]) @ tcp
    info.update(table_plane=list(plane), shake_gap_m=SHAKE_LIFT_M,
                transfer_height_policy='constant_base_z',
                transfer_lift_m=transfer_lift_m, lifted_tcp_base=lifted.tolist(), transfer_tcp_base=slide.tolist(),
                mouth_target_xy_m=mouth_target[:2].tolist(),
                grasp_to_center_m=offset, planned_rim_height_range_m=list(cover.rim_heights(
                    planned_pose @ to_side, tcp[:3,:3], plane, offset)[:2]))
    return trajectory, goal, end, info


def regrasp_segments(seated, tool_rotation, angle):
    """Keep only the former arc endpoint and its final straight approach."""
    axes = seated[:3, :3] @ tool_rotation.T
    origin = seated[:3, 3] - DEPTH_M * axes[:, 0]
    basis = Rotation.from_rotvec(angle * axes[:, 2]).as_matrix() @ axes
    targets = []
    for distance, linear in ((-SIDE_STANDOFF_M, False), (DEPTH_M, True)):
        pose = np.eye(4)
        pose[:3, :3] = basis @ tool_rotation
        pose[:3, 3] = origin + distance * basis[:, 0]
        targets.append((pose, linear))
    return targets


def regrasp_candidates(seated, tool_rotation, forward, tcp_to_side=None):
    """Prefer the centerline heading, without imposing an angular cutoff."""
    side_pose = seated if tcp_to_side is None else seated @ tcp_to_side
    axes = side_pose[:3, :3] @ tool_rotation.T
    heading = unit_direction(forward - axes[:, 2] * (axes[:, 2] @ forward))
    desired = math.atan2(axes[:, 1] @ heading, axes[:, 0] @ heading)
    steps = max(1, math.ceil(abs(desired)/math.radians(2.)))
    for angle in np.linspace(desired, 0., steps+1):
        segments = regrasp_segments(side_pose, tool_rotation, angle)
        yield segments, dict(
            heading_error_from_forward_deg=math.degrees(angle-desired),
            pregrasp_tcp_base=segments[0][0].tolist(),
            grasp_tcp_base=segments[1][0].tolist(),
            route='raise_home_pregrasp_approach')


def plan_joint_goal(robot, models, base, start, side, goal):
    """Use the existing native planner and normal stage timing for one arm."""
    source = robot.plan(side + '_arm', start, goal)
    records = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(
        source, start, goal, models, **stage_timing(robot), segment_diagnostics=records))
    end = dict(start)
    end.update(zip(trajectory.joint_names, trajectory.points[-1].positions))
    kin, tcp = models[side]
    target = base @ kin.fk([end[name] for name in kin.names]) @ tcp
    return trajectory, goal, end, dict(arm=side, kind='absolute_target',
        target_tcp_base=target.tolist(), ik_position_errors_m=[], planned_lines=[], **records)


def plan_pregrasp(robot, models, base, start, side, target):
    """Move directly from arm home to a pregrasp goal, allowing joint-space routing."""
    kin, tcp = models[side]
    seed = np.array([start[name] for name in kin.names])
    solutions = []
    # The home pose lies on several joint boundaries. Also seed the solve from
    # the joint-range midpoint so it can find a bent-arm solution from home.
    for guess in (seed, (kin.lower + kin.upper) / 2):
        angles = checked_compute(robot, lambda: solve_pose(
            kin, tcp, np.linalg.inv(base) @ target, guess, local=False))
        actual = base @ kin.fk(angles) @ tcp
        position_error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        rotation_error = float(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())
        rank = (round(100 * position_error + 2 * rotation_error, 9), float(np.linalg.norm(angles-seed)))
        solutions.append((rank, angles))
    failures = []
    for _, angles in sorted(solutions, key=lambda item: item[0]):
        goal = dict(zip(kin.names, angles.tolist()))
        try:
            trajectory, goal, end, info = plan_joint_goal(robot, models, base, start, side, goal)
        except NoPlannedTrajectory as exc:
            failures.append(str(exc))
            continue
        actual = base @ kin.fk([end[name] for name in kin.names]) @ tcp
        info.update(target_tcp_base=target.tolist(),
                    ik_position_errors_m=[float(np.linalg.norm(actual[:3, 3]-target[:3, 3]))])
        return trajectory, goal, end, info
    raise NoPlannedTrajectory('单臂零位至预抓点无原生路径：' + '；'.join(failures))


def join_regrasp_plans(phases, initial):
    """Join the already planned phases while retaining their stopped endpoints."""
    output = None
    records = {key: [] for key in ('inactive_planner_motion', 'native_endpoints',
                                   'ik_position_errors_m', 'planned_lines')}
    timeline = []

    def stamp(point):
        return point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec

    for label, (part, goal, end, info) in phases:
        for key in records:
            records[key].extend(info.get(key, []))
        start_ns = stamp(output.points[-1]) if output is not None else stamp(part.points[0])
        if output is None:
            output = copy.deepcopy(part)
        else:
            shift = start_ns - stamp(part.points[0])
            for source_point in part.points[1:]:
                point = copy.deepcopy(source_point)
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(
                    stamp(point) + shift, 1_000_000_000)
                output.points.append(point)
        timeline.append(dict(action=label, start_s=start_ns*1e-9,
                             end_s=stamp(output.points[-1])*1e-9))
    summary = dict(info, start_tcp_base=initial.tolist(), duration_s=stamp(output.points[-1])*1e-9)
    summary.update(records, regrasp_phases=timeline)
    return output, goal, end, summary


def plan_regrasp(robot, models, base, start, side, seated, forward, center_offset_m,
                 tcp_to_side=None):
    """Raise clear of the cup, home only this arm, then reach and approach."""
    kin, tcp = models[side]
    initial = base @ kin.fk([start[name] for name in kin.names]) @ tcp
    side_pose = seated if tcp_to_side is None else seated @ tcp_to_side
    center, _, axes = cover.cup_geometry(side_pose, tcp[:3, :3], center_offset_m)
    closed_bottom = center + cover.HALF_HEIGHT * axes[:, 2]
    bottom_top_z = float(closed_bottom[2] + cover.RADIUS * math.hypot(axes[2, 0], axes[2, 1]))
    raised = initial.copy()
    raised[2, 3] = max(initial[2, 3], bottom_top_z) + REGRASP_TOP_CLEARANCE_M
    print(f'重抓规划：保持当前朝向竖直抬升至 TCP Z={raised[2, 3]:.4f} m，'
          f'杯底最高点 Z={bottom_top_z:.4f} m。', file=sys.stderr, flush=True)
    lift = plan_pose(robot, models, base, start, raised, linear=True, arm=side)
    print(f'重抓规划：仅 {side} 臂按正常阶段速度回六轴零位。', file=sys.stderr, flush=True)
    home_goal = {name: 0. for name in kin.names}
    home = plan_joint_goal(robot, models, base, lift[2], side, home_goal)

    rejected = []
    for segments, candidate in regrasp_candidates(seated, tcp[:3, :3], forward, tcp_to_side):
        pregrasp, approach = segments[0][0], segments[1][0]
        print('重抓规划：从单臂零位到原侧向预抓点，再直线逼近；'
              f'朝向偏离中轴线 {candidate["heading_error_from_forward_deg"]:.1f}°。',
              file=sys.stderr, flush=True)
        try:
            transfer = plan_pregrasp(robot, models, base, home[2], side, pregrasp)
            closing = plan_pose(robot, models, base, transfer[2], approach, linear=True, arm=side)
        except (NoPlannedTrajectory, ValueError) as exc:
            rejected.append(dict(heading_error_from_forward_deg=candidate['heading_error_from_forward_deg'],
                                 error=str(exc)))
            print(f'该重抓朝向未取得完整路径：{exc}', file=sys.stderr, flush=True)
            continue
        result = join_regrasp_plans([
            ('raise_above_cup', lift), ('arm_home', home),
            ('move_to_pregrasp', transfer), ('approach_cup', closing),
        ], initial)
        trajectory, goal, end, info = result
        q = np.array([end[name] for name in kin.names])
        candidate['shake_travel_deg'] = {
            kin.names[i]: dict(negative_deg=math.degrees(q[i]-kin.lower[i]),
                              positive_deg=math.degrees(kin.upper[i]-q[i]),
                              requested_amplitude_deg=amplitude)
            for i, amplitude in AMPLITUDES.items()
        }
        info.update(regrasp_route='raise_home_pregrasp_approach',
                    cup_closed_bottom_top_z_m=bottom_top_z,
                    regrasp_top_clearance_m=REGRASP_TOP_CLEARANCE_M,
                    raised_tcp_base=raised.tolist(), home_joint_target=home_goal,
                    pregrasp_tcp_base=pregrasp.tolist(), regrasp_candidate=candidate,
                    heading_error_from_forward_deg=candidate['heading_error_from_forward_deg'],
                    regrasp_candidates_rejected=rejected)
        return trajectory, goal, end, info
    raise NoPlannedTrajectory('抬升和单臂复位已规划，但没有找到完整的预抓与逼近路径：' +
                              '；'.join(item['error'] for item in rejected))
