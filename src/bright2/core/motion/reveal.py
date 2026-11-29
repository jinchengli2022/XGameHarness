"""Reveal in one native move; replace through key cup targets with free axial rotation."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from bright2.core.motion.cartesian import plan_pose
from bright2.core.motion.geometry import base_to_arm


def reveal(backend, start, height_m, tilt_deg, lateral_m=.1):
    side = backend.selected_arm
    kin, tcp = backend.models[side]
    initial = backend.base_arm @ kin.fk([start[n] for n in kin.names]) @ tcp

    # Match the dashboard basis: +Y from the right base toward the left base,
    # +Z upward, and +X forward. Positive lateral_m moves toward the held arm.
    left = base_to_arm(backend.xml, 'left', start)
    right = base_to_arm(backend.xml, 'right', start)
    view_y = np.r_[left[:2, 3] - right[:2, 3], 0.]
    view_y /= np.linalg.norm(view_y)
    view_x = np.cross(view_y, [0., 0., 1.])
    arm_sign = 1. if side == 'left' else -1.
    offset_y = arm_sign * lateral_m

    # Lean the closed cup bottom toward the translation direction.
    # The mouth points the other way; this reverses the previous roll.
    roll_sign = -arm_sign * math.copysign(1., lateral_m)
    axis = roll_sign * view_x
    target = initial.copy()
    target[:3, 3] += offset_y * view_y + [0., 0., height_m]
    target[:3, :3] = Rotation.from_rotvec(axis * math.radians(tilt_deg)).as_matrix() @ initial[:3, :3]

    # A single combined pose uses the native planner's continuous motion;
    # there are no separate lift, translation or rotation stopping points.
    trajectory, goal, end, info = plan_pose(
        backend.robot, backend.models, backend.base_arm, start, target,
        arm=side, linear=False)
    info.update(restore_tcp_base=initial.tolist(), height_m=height_m, tilt_deg=tilt_deg,
                lateral_m=lateral_m, lateral_offset_view_m=[0., offset_y, 0.],
                view_y_axis_base=view_y.tolist(), tilt_axis_base=axis.tolist(),
                tilt_about_view_x_deg=roll_sign * tilt_deg,
                calibration_id=backend.calibration_id,
                motion_steps=['combined_lift_translate_roll'],
                motion_coordination='single_native_pose_trajectory')
    return trajectory, goal, end, info


def place_center(backend, start, target_cup_center_base_m):
    """Move the held cup to one center target, leaving axial rotation free."""
    from bright2.core.motion import cover

    side = backend.selected_arm
    kin, tcp = backend.models[side]
    current = backend.base_arm @ kin.fk([start[name] for name in kin.names]) @ tcp
    grasp = getattr(backend, 'tcp_to_side_grasp', None)
    to_side = np.eye(4) if grasp is None else np.asarray(grasp)
    origin = getattr(backend, 'grasp_origin_offset_m', None)
    offset = 0. if origin is None else cover.HALF_HEIGHT - origin
    target = current @ to_side
    center, _, axes = cover.cup_geometry(target, tcp[:3, :3], offset)
    target[:3, 3] += np.asarray(target_cup_center_base_m, dtype=float) - center
    weights = np.ones(len(kin.names))
    weights[kin.names.index(side + '_arm_joint4')] = 1.5
    trajectory, goal, end, info = cover.plan_cover_path(
        backend.robot, backend.models, backend.base_arm, start, side,
        None, None, backend.limits, offset, grasp,
        final_axes=axes, flexible=True, joint_travel_weights=weights,
        path_style='cup_center_target', orientation_policy='free_cup_axis',
        waypoints=[(target, 'cup_target')],
    )
    info.update(target_cup_center_base_m=list(target_cup_center_base_m),
                motion_steps=['cup_center_target'],
                motion_coordination='single_native_cup_target',
                joint_travel_weights=dict(zip(kin.names, weights.tolist())),
                rim_gap_m=None, calibration_id=backend.calibration_id)
    return trajectory, goal, end, info


def replace(backend, start, *, restore_position=True, target_position_base_m=None,
            target_die_base_m=None):
    saved = backend.revealed_cup
    target = np.asarray(saved['restore_tcp_base']).copy()
    if target_die_base_m is not None or (restore_position and target_position_base_m is None):
        from bright2.core.motion import cover

        side = backend.selected_arm
        kin, tcp = backend.models[side]
        current = backend.base_arm @ kin.fk([start[name] for name in kin.names]) @ tcp
        grasp = getattr(backend, 'tcp_to_side_grasp', None)
        to_side = np.eye(4) if grasp is None else np.asarray(grasp)
        origin = getattr(backend, 'grasp_origin_offset_m', None)
        offset = 0. if origin is None else cover.HALF_HEIGHT - origin
        current_center, _, _ = cover.cup_geometry(current @ to_side, tcp[:3, :3], offset)
        covered = target @ to_side
        if target_die_base_m is not None:
            _, mouth, _ = cover.cup_geometry(covered, tcp[:3, :3], offset)
            covered[:2, 3] += np.asarray(target_die_base_m)[:2] - mouth[:2]
        final_center, _, axes = cover.cup_geometry(covered, tcp[:3, :3], offset)
        above = covered.copy()
        above[2, 3] += current_center[2] - final_center[2]
        weights = np.ones(len(kin.names))
        weights[kin.names.index(side + '_arm_joint4')] = 1.5
        # The cup is already raised. Use the selected mouth XY and saved cover
        # height/axis through two key targets, leaving axial rotation free.
        trajectory, goal, end, info = cover.plan_cover_path(
            backend.robot, backend.models, backend.base_arm, start, side,
            None, None, backend.limits, offset, grasp,
            final_axes=axes, flexible=True, joint_travel_weights=weights,
            path_style='return_lower', orientation_policy='free_cup_axis',
            waypoints=[(above, 'transfer'), (covered, 'lower')],
        )
        info.update(restore_tcp_base=saved['restore_tcp_base'], restore_position=True,
                    motion_steps=['return_above_cup', 'lower_to_cover'],
                    motion_coordination='native_trajectories_through_key_targets',
                    joint_travel_weights=dict(zip(kin.names, weights.tolist())),
                    rim_gap_m=None, calibration_id=backend.calibration_id)
        if target_die_base_m is not None:
            _, target_mouth, _ = cover.cup_geometry(covered, tcp[:3, :3], offset)
            info.update(target_die_base_m=list(target_die_base_m),
                        target_mouth_base_m=target_mouth.tolist(),
                        replace_position_source='scored_frame_die_xy',
                        replace_height_policy='pre_reveal_cover_height')
        return trajectory, goal, end, info
    if not restore_position:
        kin, tcp = backend.models[backend.selected_arm]
        current = backend.base_arm @ kin.fk([start[name] for name in kin.names]) @ tcp
        target[:3, 3] = current[:3, 3]
    if target_position_base_m is not None:
        target[:3, 3] = target_position_base_m
        motion_step = 'combined_translate_and_restore_orientation'
    else:
        motion_step = 'restore_orientation_at_current_position'
    trajectory, goal, end, info = plan_pose(
        backend.robot, backend.models, backend.base_arm, start,
        target, arm=backend.selected_arm, linear=False)
    info.update(restore_tcp_base=saved['restore_tcp_base'],
                restore_position=restore_position,
                motion_steps=[motion_step],
                motion_coordination='single_native_pose_trajectory')
    if target_position_base_m is not None:
        info['target_position_base_m'] = target[:3, 3].tolist()
    return trajectory, goal, end, info
