"""Carry the cup by its body centre and lower its open rim over a die."""
import math
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from bright2.core.motion.arm import checked_compute
from bright2.core.motion.cartesian import sample_poses, solve_pose
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.radial_cup import DEPTH_M
from bright2.core.motion.trajectory import prepare_trajectory

HALF_HEIGHT = .0465
RADIUS = .035
RIM_GAP = .007
ARC_RISE = .060


def cup_geometry(pose, tool_rotation, center_offset_m=0.):
    # The TCP is past the grasp point along link6 +X. The cup opens along link6 -Z.
    axes = pose[:3, :3] @ tool_rotation.T
    center = pose[:3, 3] - DEPTH_M*axes[:, 0] - center_offset_m*axes[:, 2]
    return center, center - HALF_HEIGHT*axes[:, 2], axes


def cup_end_heights(pose, tool_rotation, plane, center_offset_m=0.):
    center, mouth, axes = cup_geometry(pose, tool_rotation, center_offset_m)
    normal = np.array([-plane[0], -plane[1], 1.])
    spread = RADIUS*np.linalg.norm(normal @ axes[:, :2])
    height = float(normal @ mouth - plane[2])
    bottom = float(normal @ (2*center-mouth) - plane[2])
    return height-spread, height+spread, bottom-spread


def rim_heights(pose, tool_rotation, plane, center_offset_m=0.):
    low, high, closed_end = cup_end_heights(pose, tool_rotation, plane, center_offset_m)
    return low, high, min(low, closed_end)


def record_closed_end(report, pose, tool_rotation, plane, center_offset_m):
    height = cup_end_heights(pose, tool_rotation, plane, center_offset_m)[2]
    report['closed_end_height_m'] = height
    report['min_closed_end_height_m'] = min(report.get('min_closed_end_height_m', height), height)


def cover_targets(initial, tool_rotation, plane, die, center_offset_m=0.):
    center, _, axes = cup_geometry(initial, tool_rotation, center_offset_m)
    normal = np.array([-plane[0], -plane[1], 1.])
    normal /= np.linalg.norm(normal)
    # Rotate about the cup centre while it is raised, preserving grasp azimuth.
    heading = axes[:, 0] - normal*(normal @ axes[:, 0])
    if np.linalg.norm(heading) < 1e-6:
        heading = np.cross(axes[:, 1], normal)
    heading /= np.linalg.norm(heading)
    upright = np.column_stack((heading, np.cross(normal, heading), normal))
    rotations = Rotation.from_matrix(np.stack([axes, upright]))
    orient = Slerp([0., 1.], rotations)
    table_z = float(np.dot(plane[:2], die[:2]) + plane[2])
    final_mouth = np.array([die[0], die[1], table_z+RIM_GAP])
    final_center = final_mouth + HALF_HEIGHT*normal
    above = final_center.copy()
    above[2] += .030
    def target(point, rotation):
        pose = np.eye(4)
        pose[:3, :3] = rotation @ tool_rotation
        pose[:3, 3] = point + DEPTH_M*rotation[:, 0] + center_offset_m*rotation[:, 2]
        return pose
    # Break contact vertically before translating or rotating a resting cup.
    lift = max(0., .010-rim_heights(initial, tool_rotation, plane, center_offset_m)[2])
    if lift > 0:
        for dz in np.linspace(0., lift, max(1, math.ceil(lift/.01))+1)[1:]:
            yield target(center + [0., 0., dz], axes)
        center = center + [0., 0., lift]
    count = max(12, math.ceil(np.linalg.norm(above-center)/.012),
                math.ceil((rotations[0].inv()*rotations[1]).magnitude()/math.radians(4)))
    for t in np.linspace(0., 1., count+1)[1:]:
        point = center + t*(above-center)
        point[2] += 4.*ARC_RISE*t*(1.-t)
        u = float(np.clip((t-.15)/.7, 0., 1.))
        yield target(point, orient(u).as_matrix())
    for t in (1/3, 2/3, 1.):
        yield target(above+t*(final_center-above), upright)


def plan_cover(robot, models, base, start, arm, plane, die, manufacturer_limits, center_offset_m=0., tcp_to_side=None):
    kin, tcp = models[arm]
    state = dict(start)
    seed = np.array([start[n] for n in kin.names])
    initial = base @ kin.fk(seed) @ tcp
    tool_rotation = tcp[:3, :3]
    to_side = np.eye(4) if tcp_to_side is None else np.asarray(tcp_to_side)
    to_actual = np.linalg.inv(to_side)
    side_start = initial @ to_side
    bottom = {}
    record_closed_end(bottom, side_start, tool_rotation, plane, center_offset_m)
    debug_speed = getattr(robot, "debug_speed", False)
    trajectory = None
    max_deviation = 0.
    planner_segments = {}
    ik_errors = []
    for side_target in cover_targets(side_start, tool_rotation, plane, die, center_offset_m):
        desired = side_target @ to_actual
        angles = checked_compute(robot, lambda: solve_pose(
            kin, tcp, np.linalg.inv(base) @ desired, seed, position_errors=ik_errors))
        goal = dict(zip(kin.names, angles.tolist()))
        source = robot.plan(arm+'_arm', state, goal)
        segment = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
                                      manufacturer_limits=manufacturer_limits, debug_speed=debug_speed,
                                      max_tcp_speed=.01, max_joint_speed=.08, segment_diagnostics=planner_segments))
        previous = base @ kin.fk(seed) @ tcp
        chord = desired[:3, 3] - previous[:3, 3]
        length_squared = float(chord @ chord)
        def inspect_segment():
            peak = 0.
            for pose in sample_poses(segment, models, base, arm=arm):
                record_closed_end(bottom, pose @ to_side, tool_rotation, plane, center_offset_m)
                offset = pose[:3, 3] - previous[:3, 3]
                along = np.clip(offset @ chord / length_squared, 0., 1.) if length_squared > 1e-12 else 0.
                peak = max(peak, float(np.linalg.norm(offset-along*chord)))
            return peak
        max_deviation = max(max_deviation, checked_compute(robot, inspect_segment))
        if trajectory is None:
            trajectory = segment
        else:
            def stamp(p):
                return p.time_from_start.sec*1_000_000_000 + p.time_from_start.nanosec
            shift = stamp(trajectory.points[-1])-stamp(segment.points[0])
            for point in segment.points[1:]:
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(stamp(point)+shift, 1_000_000_000)
                trajectory.points.append(point)
        state.update(zip(ARM_NAMES, segment.points[-1].positions))
        seed = np.array([state[n] for n in kin.names])
    final = base @ kin.fk(seed) @ tcp
    final_geometry = cover_measurements(final @ to_side, tool_rotation, plane, die, center_offset_m)
    return trajectory, goal, state, dict(arm=arm, kind='absolute_target',
        **planner_segments, ik_position_errors_m=ik_errors, planned_cover=dict(final_geometry, **bottom),
        max_waypoint_deviation_m=max_deviation,
        die_height_above_table_m=float(die[2] - (np.dot(plane[:2],die[:2]) + plane[2])),
        start_tcp_base=initial.tolist(), target_tcp_base=desired.tolist(), die_base_m=die.tolist(),
        table_plane=plane, arc_rise_m=ARC_RISE, rim_gap_m=RIM_GAP,
        tcp_speed_limit_m_s=.01 if debug_speed else None, joint_speed_limit_rad_s=.08 if debug_speed else None)


def cover_measurements(pose, tool_rotation, plane, die, center_offset_m=0.):
    _, mouth, _ = cup_geometry(pose, tool_rotation, center_offset_m)
    low, high, closed_end = cup_end_heights(pose, tool_rotation, plane, center_offset_m)
    return dict(rim_height_range_m=[low, high], closed_end_height_m=closed_end,
                mouth_die_xy_distance_m=float(np.linalg.norm(mouth[:2]-die[:2])))
