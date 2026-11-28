"""Table-following cup transfer and side regrasp for the two-joint shake."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from bright2.core.frames import unit_direction
from bright2.core.motion import cover
from bright2.core.motion.cartesian import plan_pose, solve_pose
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.radial_cup import DEPTH_M
from bright2.core.motion.two_joint_shake import AMPLITUDES

# Withdraw beyond the mouth radius before changing the open gripper's azimuth.
SIDE_STANDOFF_M = cover.RADIUS + .025


def centerline(left_base, right_base, mouth):
    lateral = unit_direction(np.r_[left_base[:2, 3] - right_base[:2, 3], 0.])
    forward = np.array([lateral[1], -lateral[0], 0.])
    midpoint = (left_base[:3, 3] + right_base[:3, 3]) / 2
    target = mouth - lateral * ((mouth - midpoint) @ lateral)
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
    slide = initial.copy()
    delta_xy = mouth_target[:2] - mouth[:2]
    slide[:3, 3] += np.r_[delta_xy, plane[:2] @ delta_xy]
    seat = slide.copy()
    low, _, _ = cover.rim_heights(slide @ to_side, tcp[:3, :3], plane, offset)
    seat[2, 3] -= low
    segments = []
    if np.linalg.norm(delta_xy) > 1e-6:
        segments.append((slide, True))
    if abs(low) > 1e-6:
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
    info.update(table_plane=list(plane), shake_gap_m=cover.RIM_GAP, mouth_target_xy_m=mouth_target[:2].tolist(),
                grasp_to_center_m=offset, planned_rim_height_range_m=list(cover.rim_heights(
                    planned_pose @ to_side, tcp[:3,:3], plane, offset)[:2]))
    return trajectory, goal, end, info


def regrasp_segments(seated, tool_rotation, angle):
    axes = seated[:3, :3] @ tool_rotation.T
    origin = seated[:3, 3] - DEPTH_M * axes[:, 0]
    up = axes[:, 2]
    def target(rad, distance):
        basis = Rotation.from_rotvec(rad * up).as_matrix() @ axes
        pose = np.eye(4)
        pose[:3, :3] = basis @ tool_rotation
        pose[:3, 3] = origin + distance * basis[:, 0]
        return pose
    # Retreat straight back before rotating. Every arc waypoint faces the cup.
    segments = [(target(0., -SIDE_STANDOFF_M), True)]
    count = math.ceil(abs(angle)/math.radians(5))
    for step in range(1, count+1):
        segments.append((target(angle*step/count, -SIDE_STANDOFF_M), False))
    segments.append((target(angle, DEPTH_M), True))
    return segments

def choose_regrasp(kin, tcp, base, seed, seated, forward, tcp_to_side=None):
    """Prefer the forward heading, with reachable side approaches ranked by yaw error."""
    side_pose = seated if tcp_to_side is None else seated @ tcp_to_side
    axes = side_pose[:3, :3] @ tcp[:3, :3].T
    withdrawal = []
    if tcp_to_side is not None:
        # Open at the actual inclined pose, back out on the insertion line, then
        # reorient clear of the cup before following the normal side-grasp arc.
        retreat = seated.copy()
        gripper = seated[:3, :3] @ tcp[:3, :3].T
        retreat[:3, 3] -= (DEPTH_M + SIDE_STANDOFF_M) * gripper[:, 0]
        withdrawal.append((retreat, True))
    heading = unit_direction(forward - axes[:, 2] * (axes[:, 2] @ forward))
    desired = math.atan2(axes[:, 1] @ heading, axes[:, 0] @ heading)
    inv_base = np.linalg.inv(base)
    # Only rotate as far as needed. Always include the existing side approach.
    steps = max(1, math.ceil(abs(desired)/math.radians(2.)))
    for angle in np.linspace(desired, 0., steps+1):
        segments = regrasp_segments(side_pose, tcp[:3, :3], angle)
        if withdrawal:
            segments[0] = (segments[0][0], False)  # Reorient outside the cup.
            segments = withdrawal + segments
        q, previous = seed, seated
        ik_errors = []
        try:
            for target, linear in segments:
                count = max(1, math.ceil(np.linalg.norm(target[:3, 3]-previous[:3, 3])/.01)) if linear else 1
                for i in range(1, count+1):
                    waypoint = target.copy()
                    waypoint[:3, 3] = previous[:3, 3] + (target[:3, 3]-previous[:3, 3]) * i/count
                    q = solve_pose(kin, tcp, inv_base @ waypoint, q, local=linear, position_errors=ik_errors)
                previous = target
            lifted = previous.copy()
            lifted[2, 3] += cover.RIM_GAP
            q = solve_pose(kin, tcp, inv_base @ lifted, q, position_errors=ik_errors)
        except ValueError:
            continue
        travel = {kin.names[i]: {'negative_deg': math.degrees(q[i] - kin.lower[i]),
                                 'positive_deg': math.degrees(kin.upper[i] - q[i]),
                                 'requested_amplitude_deg': amp}
                  for i, amp in AMPLITUDES.items()}
        return segments, dict(heading_error_from_forward_deg=math.degrees(angle-desired),
                              shake_travel_deg=travel, ik_position_errors_m=ik_errors)
    raise ValueError('该位置未能生成侧退、重抓和抬升的关节姿态')
