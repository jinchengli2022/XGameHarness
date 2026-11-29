"""Carry the cup along an arc or a lift-transfer-lower path, then cover the die."""
import math
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

from bright2.core.interfaces import NoPlannedTrajectory
from bright2.core.motion.arm import checked_compute
from bright2.core.motion.cartesian import sample_poses, solve_pose
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.radial_cup import DEPTH_M
from bright2.core.motion.trajectory import prepare_trajectory

HALF_HEIGHT = .0465
RADIUS = .035
RIM_GAP = .007
ARC_RISE = .060

# Motion preferences, not rejection or execution thresholds.
KEEP_HEADING_DISTANCE_M = .10
FACE_DIE_DISTANCE_M = .25


def cup_geometry(pose, tool_rotation, center_offset_m=0.):
    # The TCP is past the grasp point along link6 +X. The cup opens along link6 -Z.
    axes = pose[:3, :3] @ tool_rotation.T
    center = pose[:3, 3] - DEPTH_M*axes[:, 0] - center_offset_m*axes[:, 2]
    return center, center - HALF_HEIGHT*axes[:, 2], axes


def solve_cup_axis(kin, tcp, base, to_side, mouth_target, axis_target,
                   guess, reference, center_offset_m, joint_travel_weights):
    """Fit the cup mouth and axis, leaving rotation about that axis free."""
    tool_rotation = tcp[:3, :3]

    def task_error(angles):
        side_pose = base @ kin.fk(angles) @ tcp @ to_side
        _, mouth, axes = cup_geometry(side_pose, tool_rotation, center_offset_m)
        # A vector difference distinguishes aligned and inverted cup axes.
        return np.r_[100. * (mouth - mouth_target), 2. * (axes[:, 2] - axis_target)]

    def preferred_error(angles):
        travel = np.sqrt(joint_travel_weights) * (angles - reference)
        return np.r_[task_error(angles), .02 * travel]

    initial = np.clip(guess, kin.lower + 1e-9, kin.upper - 1e-9)
    preferred = least_squares(
        preferred_error, initial, bounds=(kin.lower, kin.upper),
        max_nfev=300, ftol=1e-10, xtol=1e-10, gtol=1e-10,
    )
    # Remove the posture penalty for the final fit, so it does not leave a
    # deliberate mouth-position or cup-axis error in exchange for less travel.
    solved = least_squares(
        task_error, preferred.x, bounds=(kin.lower, kin.upper),
        max_nfev=300, ftol=1e-10, xtol=1e-10, gtol=1e-10,
    )
    return solved.x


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
    if plane is None:
        return  # A return to a saved cup pose does not measure a new table plane.
    height = cup_end_heights(pose, tool_rotation, plane, center_offset_m)[2]
    report['closed_end_height_m'] = height
    report['min_closed_end_height_m'] = min(report.get('min_closed_end_height_m', height), height)


def table_aligned_axes(axes, plane):
    """Align the cup axis with the table normal, preserving grasp azimuth."""
    normal = np.array([-plane[0], -plane[1], 1.])
    normal /= np.linalg.norm(normal)
    heading = axes[:, 0] - normal*(normal @ axes[:, 0])
    if np.linalg.norm(heading) < 1e-6:
        heading = np.cross(axes[:, 1], normal)
    heading /= np.linalg.norm(heading)
    return np.column_stack((heading, np.cross(normal, heading), normal))


def settled_side_pose(side_pose, tool_rotation, plane, center_offset_m=0.):
    """Estimate the side-grasp reference after a cup rests rim-flat on the table.

    Keep its estimated mouth XY and seat the rim on the measured plane. This is
    a support assumption for the next grasp, not a new observation or check.
    """
    _, mouth, axes = cup_geometry(side_pose, tool_rotation, center_offset_m)
    upright = table_aligned_axes(axes, plane)
    mouth[2] = np.dot(plane[:2], mouth[:2]) + plane[2]
    seated = np.eye(4)
    seated[:3, :3] = upright @ tool_rotation
    seated[:3, 3] = (mouth + (HALF_HEIGHT + center_offset_m)*upright[:, 2]
                    + DEPTH_M*upright[:, 0])
    return seated


def cover_heading_options(initial, tool_rotation, plane, die, base, center_offset_m):
    """Prefer translation nearby and turn toward the die over a longer transfer."""
    center, _, axes = cup_geometry(initial, tool_rotation, center_offset_m)
    upright = table_aligned_axes(axes, plane)
    travel = np.asarray(die)[:2] - center[:2]
    distance = float(np.linalg.norm(travel))
    blend = float(np.clip((distance - KEEP_HEADING_DISTANCE_M) /
                          (FACE_DIE_DISTANCE_M - KEEP_HEADING_DISTANCE_M), 0., 1.))
    blend = blend * blend * (3. - 2. * blend)
    direction = np.r_[travel, 0.]
    toward_die = math.atan2(direction @ upright[:, 1], direction @ upright[:, 0])
    radial = np.asarray(die) - base[:3, 3]
    radial_yaw = math.atan2(radial @ upright[:, 1], radial @ upright[:, 0])
    options = []
    if blend == 0.:
        options.append(('keep_heading', upright, False, 0.))
    # If the nearby translation has no native path, allow an alternative heading.
    turn = toward_die * (blend if blend > 0. else 1.)
    headings = [('face_die', turn), ('radial_to_die', radial_yaw),
                ('face_die_left', turn + math.pi / 3),
                ('face_die_right', turn - math.pi / 3),
                ('keep_heading_free_path', 0.)]
    for name, yaw in headings:
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        rotation = Rotation.from_rotvec(upright[:, 2] * yaw).as_matrix() @ upright
        options.append((name, rotation, True, yaw))
    return options, distance, blend


def cover_waypoints(initial, tool_rotation, plane, die, center_offset_m=0., *,
                    final_axes=None, flexible=False, path_style='lift_translate_lower', lift_height_m=.10):
    center, _, axes = cup_geometry(initial, tool_rotation, center_offset_m)
    upright = table_aligned_axes(axes, plane) if final_axes is None else final_axes
    normal = upright[:, 2]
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

    if path_style == 'lift_translate_lower':
        raised = center + [0., 0., lift_height_m]
        over_die = final_center.copy()
        over_die[2] = raised[2]
        # Only the three task milestones are prescribed. The native planner
        # supplies the intervening joint trajectory and its derivatives.
        yield target(raised, axes), 'lift'
        yield target(over_die, upright), 'transfer'
        yield target(final_center, upright), 'lower'
        return

    # Break contact vertically before translating or rotating a resting cup.
    lift = max(0., .010-rim_heights(initial, tool_rotation, plane, center_offset_m)[2])
    if lift > 0:
        for dz in np.linspace(0., lift, max(1, math.ceil(lift/.01))+1)[1:]:
            yield target(center + [0., 0., dz], axes), 'lift'
        center = center + [0., 0., lift]
    if flexible:
        # Keep the raised midpoint and the point above the die. Let the native
        # joint planner choose the intervening wrist/elbow motion and detours.
        fractions = (.5, 1.)
    else:
        count = max(12, math.ceil(np.linalg.norm(above-center)/.012),
                    math.ceil((rotations[0].inv()*rotations[1]).magnitude()/math.radians(4)))
        fractions = np.linspace(0., 1., count+1)[1:]
    for t in fractions:
        point = center + t*(above-center)
        point[2] += 4.*ARC_RISE*t*(1.-t)
        u = float(np.clip((t-.15)/.7, 0., 1.))
        yield target(point, orient(u).as_matrix()), 'transfer'
    for t in (1/3, 2/3, 1.):
        yield target(above+t*(final_center-above), upright), 'lower'


def cover_targets(initial, tool_rotation, plane, die, center_offset_m=0.):
    """The original translation targets, retained for callers needing that geometry."""
    for pose, _ in cover_waypoints(initial, tool_rotation, plane, die, center_offset_m):
        yield pose


def plan_cover(robot, models, base, start, arm, plane, die, manufacturer_limits,
               center_offset_m=0., tcp_to_side=None, *, motion_preference='distance_heading',
               path_style='lift_translate_lower', lift_height_m=.10, orientation_policy='free_cup_axis',
               joint4_motion_weight=1.5):
    kin, tcp = models[arm]
    initial = base @ kin.fk([start[name] for name in kin.names]) @ tcp
    to_side = np.eye(4) if tcp_to_side is None else np.asarray(tcp_to_side)
    free_axis = orientation_policy == 'free_cup_axis'
    if free_axis:
        center, _, axes = cup_geometry(initial @ to_side, tcp[:3, :3], center_offset_m)
        options = [('free_cup_axis', table_aligned_axes(axes, plane), True, None)]
        distance = float(np.linalg.norm(np.asarray(die)[:2] - center[:2]))
        blend = None
    else:
        options, distance, blend = cover_heading_options(
            initial @ to_side, tcp[:3, :3], plane, die, base, center_offset_m)
        if path_style == 'lift_translate_lower':
            nearby_keep_heading = options[0][0] == 'keep_heading'
            options = [(name, axes, True, yaw) for name, axes, _, yaw in options
                       if not (nearby_keep_heading and name == 'keep_heading_free_path')]
    joint_travel_weights = np.ones(len(kin.names))
    joint_travel_weights[kin.names.index(arm + '_arm_joint4')] = joint4_motion_weight
    if motion_preference == 'minimize_joint4' and not free_axis:
        # A round cup does not need to face its travel direction. Try the
        # existing heading-preserving paths before introducing a large yaw.
        options.sort(key=lambda option: not option[0].startswith('keep_heading'))
        # Soft IK ranking preference only: all joints remain available and
        # pose fit still comes first. J3 and J4 cannot be exchanged directly.
        joint_travel_weights[kin.names.index(arm + '_arm_joint4')] = 4.
    attempts = []
    last_error = None
    for name, final_axes, flexible, yaw in options:
        yaw_deg = None if yaw is None else math.degrees(yaw)
        heading_text = '绕杯轴旋转自由求解' if free_axis else f'相对原朝向转角 {yaw_deg:.1f}°'
        print(f'罩骰规划：{path_style} / {name}，平移 {distance * 1000:.1f} mm，'
              f'{heading_text}', file=sys.stderr, flush=True)
        try:
            trajectory, goal, state, info = plan_cover_path(
                robot, models, base, start, arm, plane, die, manufacturer_limits,
                center_offset_m, tcp_to_side, final_axes=final_axes, flexible=flexible,
                joint_travel_weights=joint_travel_weights,
                path_style=path_style, lift_height_m=lift_height_m, orientation_policy=orientation_policy)
        except NoPlannedTrajectory as exc:
            last_error = exc
            attempts.append(dict(strategy=name, yaw_deg=yaw_deg, error=str(exc)))
            print(f'该罩骰朝向没有原生可行路径：{exc}', file=sys.stderr, flush=True)
            continue
        info.update(cover_strategy=name, transfer_distance_m=distance, heading_blend=blend,
                    heading_change_deg=yaw_deg, flexible_transfer=flexible,
                    heading_candidates_rejected=attempts, motion_preference=motion_preference,
                    joint_travel_weights=dict(zip(kin.names, joint_travel_weights.tolist())))
        return trajectory, goal, state, info
    raise NoPlannedTrajectory('罩骰的候选朝向均未取得原生可行路径；' +
                              '；'.join(item['strategy'] + ': ' + item['error'] for item in attempts)) from last_error


def plan_cover_path(robot, models, base, start, arm, plane, die, manufacturer_limits,
                    center_offset_m, tcp_to_side, *, final_axes, flexible, joint_travel_weights=None,
                    path_style='lift_translate_lower', lift_height_m=.10,
                    orientation_policy='free_cup_axis', waypoints=None):
    kin, tcp = models[arm]
    travel_weights = np.ones(len(kin.names)) if joint_travel_weights is None else np.asarray(joint_travel_weights)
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
    ik_orientation_errors = []
    joint_travel = np.zeros(len(kin.names))
    phase_targets = {}
    cup_task_targets = {}
    free_axis = orientation_policy == 'free_cup_axis'
    if waypoints is None:
        waypoints = cover_waypoints(side_start, tool_rotation, plane, die, center_offset_m,
                                   final_axes=final_axes, flexible=flexible,
                                   path_style=path_style, lift_height_m=lift_height_m)
    for index, (side_target, phase) in enumerate(waypoints, 1):
        desired = side_target @ to_actual
        _, mouth_target, target_axes = cup_geometry(side_target, tool_rotation, center_offset_m)
        free_ik = free_axis or path_style == 'lift_translate_lower' or (flexible and phase == 'transfer')
        seeds = [seed, (kin.lower + kin.upper) / 2] if free_ik else [seed]
        solutions = []
        for guess in seeds:
            if free_axis:
                angles = checked_compute(robot, lambda: solve_cup_axis(
                    kin, tcp, base, to_side, mouth_target, target_axes[:, 2],
                    guess, seed, center_offset_m, travel_weights))
            else:
                angles = checked_compute(robot, lambda: solve_pose(
                    kin, tcp, np.linalg.inv(base) @ desired, guess, local=not free_ik))
            solved = base @ kin.fk(angles) @ tcp
            if free_axis:
                _, mouth, axes = cup_geometry(solved @ to_side, tool_rotation, center_offset_m)
                position_error = float(np.linalg.norm(mouth - mouth_target))
                rotation_error = math.atan2(float(np.linalg.norm(np.cross(target_axes[:, 2], axes[:, 2]))),
                                           float(target_axes[:, 2] @ axes[:, 2]))
            else:
                position_error = float(np.linalg.norm(solved[:3, 3] - desired[:3, 3]))
                rotation_error = float(Rotation.from_matrix(
                    desired[:3, :3].T @ solved[:3, :3]).magnitude())
            travel = float(np.linalg.norm(np.sqrt(travel_weights) * (angles - seed)))
            # Rank by pose fit, then weighted travel to break numerical ties.
            rank = (round(100 * position_error + 2 * rotation_error, 9), travel)
            solutions.append((rank, angles, position_error, rotation_error))
        last_error = None
        for _, angles, position_error, rotation_error in sorted(solutions, key=lambda item: item[0]):
            goal = dict(zip(kin.names, angles.tolist()))
            try:
                source = robot.plan(arm+'_arm', state, goal)
            except NoPlannedTrajectory as exc:
                last_error = exc
                continue
            ik_errors.append(position_error)
            ik_orientation_errors.append(rotation_error)
            break
        else:
            raise NoPlannedTrajectory(
                f'路点 {index}（{phase}），TCP={desired[:3, 3].tolist()}，'
                f'关节目标={goal}：{last_error}') from last_error
        if free_axis:
            # The task did not prescribe TCP yaw or its offset-dependent XYZ.
            # Report the full TCP target chosen by the mouth/axis IK instead.
            desired = base @ kin.fk(angles) @ tcp
        phase_targets[phase] = desired.tolist()
        cup_task_targets[phase] = dict(mouth_base_m=mouth_target.tolist(),
                                       axis_base=target_axes[:, 2].tolist())
        segment = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
                                      manufacturer_limits=manufacturer_limits, debug_speed=debug_speed,
                                      max_tcp_speed=.01, max_joint_speed=.08, segment_diagnostics=planner_segments))
        indices = [segment.joint_names.index(name) for name in kin.names]
        positions = np.asarray([point.positions for point in segment.points])[:, indices]
        joint_travel += np.abs(np.diff(positions, axis=0)).sum(axis=0)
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
    final_geometry = (cover_measurements(final @ to_side, tool_rotation, plane, die, center_offset_m)
                      if plane is not None and die is not None else {})
    return trajectory, goal, state, dict(arm=arm, kind='absolute_target',
        **planner_segments, ik_position_errors_m=ik_errors, planned_cover=dict(final_geometry, **bottom),
        ik_orientation_errors_rad=ik_orientation_errors,
        ik_position_reference='cup_mouth' if free_axis else 'tcp',
        ik_orientation_reference='cup_axis' if free_axis else 'full_tcp_orientation',
        planned_joint_travel_deg=dict(zip(kin.names, np.degrees(joint_travel).tolist())),
        max_waypoint_deviation_m=max_deviation,
        die_height_above_table_m=(float(die[2] - (np.dot(plane[:2],die[:2]) + plane[2]))
                                  if plane is not None and die is not None else None),
        start_tcp_base=initial.tolist(), target_tcp_base=desired.tolist(),
        die_base_m=die.tolist() if die is not None else None,
        table_plane=plane, path_style=path_style, orientation_policy=orientation_policy,
        cover_lift_height_m=lift_height_m if path_style == 'lift_translate_lower' else None,
        cover_phase_targets_tcp_base=phase_targets,
        cover_cup_task_targets=cup_task_targets, planned_segment_count=len(ik_errors),
        motion_steps=['vertical_lift', 'horizontal_transfer', 'vertical_lower']
                     if path_style == 'lift_translate_lower' else ['lift', 'arc_transfer', 'lower'],
        arc_rise_m=ARC_RISE if path_style == 'arc' else 0., rim_gap_m=RIM_GAP,
        tcp_speed_limit_m_s=.01 if debug_speed else None, joint_speed_limit_rad_s=.08 if debug_speed else None)


def cover_measurements(pose, tool_rotation, plane, die, center_offset_m=0.):
    _, mouth, _ = cup_geometry(pose, tool_rotation, center_offset_m)
    low, high, closed_end = cup_end_heights(pose, tool_rotation, plane, center_offset_m)
    return dict(rim_height_range_m=[low, high], closed_end_height_m=closed_end,
                mouth_die_xy_distance_m=float(np.linalg.norm(mouth[:2]-die[:2])))
