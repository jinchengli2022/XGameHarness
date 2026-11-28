"""Cup-axis rigid grasp and legacy keyboard heading, with bounded TCP IK."""
import math

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from bright2.core.frames import rigid, unit_direction
import bright2.core.motion.shake as wrist_shake

JOINT_MARGIN_RAD = math.radians(2.)
ARRIVAL_ORIENTATION_TOLERANCE_DEG = 3.
IK_ORIENTATION_TOLERANCE_DEG = .5
MIN_HORIZONTAL_DISTANCE_M = .001
CUP_VERTICAL_CONE_DEG = 5.


def axis_direction(kin, base_arm, q):
    pose = base_arm.copy()
    for origin, axis, index in kin.chain:
        pose = pose @ origin
        if index == 4:
            return pose[:3, :3] @ axis
        if index is not None:
            rotation = np.eye(4)
            rotation[:3, :3] = Rotation.from_rotvec(axis*q[index]).as_matrix()
            pose = pose @ rotation
    raise ValueError('joint 5 axis not found')


def horizontal_target(reference_tcp_base, target_xyz_base, tcp):
    """EX001 G gripper: link6 +X points to fingertips, +Z is its up axis.

    The checked URDF has an identity link6-to-gripper rotation. Account for
    the TCP frame rotation separately rather than assuming its axes are the tool axes.
    """
    reference = rigid(reference_tcp_base); tcp = rigid(tcp)
    target = np.asarray(target_xyz_base, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('目标坐标必须是三个有限米数')
    delta = target[:2]-reference[:2, 3]
    distance = float(np.linalg.norm(delta))
    if distance < MIN_HORIZONTAL_DISTANCE_M:
        raise ValueError('起终点水平距离不足 1 mm，无法确定水平连线朝向；请换目标或显式使用 keep')
    forward = np.r_[delta/distance, 0.]
    up = np.array([0., 0., 1.]); left = np.cross(up, forward)
    gripper_rotation = np.column_stack((forward, left, up))
    desired = np.eye(4); desired[:3, 3] = target
    desired[:3, :3] = gripper_rotation @ tcp[:3, :3]
    return desired, {'method': 'horizontal_start_to_target',
        'start_tcp_base_xyz_m': reference[:3, 3].tolist(),
        'horizontal_direction_base': forward.tolist(), 'horizontal_distance_m': distance,
        'heading_deg': math.degrees(math.atan2(forward[1], forward[0])),
        'gripper_forward_axis': 'link6 +X', 'gripper_up_axis': 'link6 +Z',
        'desired_tcp_base': desired.tolist()}


def cup_target(base_arm, target_xyz_base, tcp, opening_direction_base, *, azimuth_rad=0.):
    """TCP at cup center; physical gripper +Z opposes the opening axis.

    World up is base_link +Z, NOT the rotated neutral/arm base +Z.
    Outside the vertical cone, +X is world down projected perpendicular to
    the cup axis. Near either pole, project the arm-origin radial heading.
    The cup is axially symmetric; its unobserved axial spin is not inferred.
    """
    base_arm, tcp = rigid(base_arm), rigid(tcp)
    target = np.asarray(target_xyz_base, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('Cup target must contain three finite metres')
    opening = unit_direction(opening_direction_base)
    down = np.array([0., 0., -1.])
    radial = target - base_arm[:3, 3]; radial[2] = 0.
    distance = float(np.linalg.norm(radial))
    heading_source = 'arm_origin_to_center'
    if distance < MIN_HORIZONTAL_DISTANCE_M:
        # The radial azimuth is undefined directly above the base. A fixed
        # world heading is sufficient for a rotationally symmetric cup.
        radial = np.array([1., 0., 0.]); heading_source = 'base_link_positive_x'
    radial = unit_direction(radial)
    vertical_angle = math.degrees(math.acos(float(np.clip(abs(opening[2]), 0., 1.))))
    if vertical_angle <= CUP_VERTICAL_CONE_DEG:
        forward = unit_direction(radial - np.dot(radial, opening)*opening)
        approach = 'radial_near_vertical'
    else:
        forward = unit_direction(down - np.dot(down, opening)*opening)
        approach = 'world_down_projection'
    if azimuth_rad:
        forward = Rotation.from_rotvec(azimuth_rad * opening).apply(forward)
    up = -opening
    gripper = np.column_stack((forward, unit_direction(np.cross(up, forward)), up))
    desired = np.eye(4); desired[:3, 3] = target
    desired[:3, :3] = gripper @ tcp[:3,:3]
    level_gripper = np.column_stack((radial, np.cross(-down, radial), -down))
    upright = desired.copy(); upright[:3,:3] = level_gripper @ tcp[:3,:3]
    rectify = upright @ np.linalg.inv(desired)
    return desired, dict(method='cup_center_opening_axis', reference_frame='base_link',
        approach_policy=approach if azimuth_rad == 0. else 'cup_axis_search',
        preferred_approach_policy=approach, cup_azimuth_deg=math.degrees(azimuth_rad),
        vertical_cone_deg=CUP_VERTICAL_CONE_DEG,
        angle_from_vertical_deg=vertical_angle, heading_source=heading_source,
        arm_base_origin_base_xyz_m=base_arm[:3,3].tolist(),
        opening_direction_base=opening.tolist(), approach_direction_base=forward.tolist(),
        opening_direction_tcp=(desired[:3,:3].T @ opening).tolist(),
        upright_heading_base=radial.tolist(), horizontal_distance_m=distance,
        heading_deg=math.degrees(math.atan2(radial[1], radial[0])),
        gripper_forward_axis='link6 +X', gripper_up_axis='link6 +Z', desired_tcp_base=desired.tolist(),
        upright_reference_tcp_base=upright.tolist(), rigid_transform_to_upright_base=rectify.tolist(),
        upright_reference_only=True)


def solve(kin, tcp, base_arm, point, seed, amplitude_deg, *, cup=False, opening_direction=None):
    """Try the preferred heading first, then allow spin about the cup opening axis."""
    tcp = rigid(tcp); base_arm = rigid(base_arm)
    point = np.asarray(point, dtype=float); seed = np.asarray(seed, dtype=float)
    if point.shape != (3,) or seed.shape != (6,) or not np.isfinite(point).all() or not np.isfinite(seed).all():
        raise ValueError('自动朝向需要有效的 TCP 坐标和六关节反馈')
    lower = kin.lower + JOINT_MARGIN_RAD; upper = kin.upper - JOINT_MARGIN_RAD
    allowed_tilt = None
    if not cup:
        wrist_shake.validate_settings(amplitude_deg, wrist_shake.DEFAULT_FREQUENCY_HZ, wrist_shake.DEFAULT_CYCLES)
        allowed_tilt = wrist_shake.WRIST_AXIS_TILT_LIMIT_DEG-ARRIVAL_ORIENTATION_TOLERANCE_DEG
        if allowed_tilt <= 0: raise ValueError('摇动姿态门限不足以预留朝向到位容差')
        lower[4] += math.radians(amplitude_deg); upper[4] -= math.radians(amplitude_deg)
    if np.any(lower >= upper): raise ValueError('关节范围不足以保留限位余量' if cup else '关节范围不足以保留摇动幅度及限位余量')
    reference = base_arm @ kin.fk(seed) @ tcp
    target_xyz = (base_arm @ kin.zero @ np.r_[point, 1.])[:3]
    if cup:
        opening_base = (base_arm @ kin.zero)[:3,:3] @ unit_direction(opening_direction)
        desired, heading = cup_target(base_arm, target_xyz, tcp, opening_base)
    else:
        desired, heading = horizontal_target(reference, target_xyz, tcp)
    rng = np.random.default_rng(929)
    starts = [np.clip(seed, lower+1e-8, upper-1e-8), (lower+upper)/2]
    starts += [np.clip(seed+rng.normal(0, .4, 6), lower+1e-8, upper-1e-8) for _ in range(3)]
    starts += [rng.uniform(lower+1e-8, upper-1e-8) for _ in range(5)]

    def fit(free_axis):
        # The seventh variable rotates the preferred TCP frame about the measured
        # opening axis at the same TCP position. It has no joint limit or wrap boundary.
        def target_rotation(x):
            if free_axis:
                return Rotation.from_rotvec(opening_base*x[6]).as_matrix() @ desired[:3, :3]
            return desired[:3, :3]

        def errors(x):
            actual = base_arm @ kin.fk(x[:6]) @ tcp
            rotation = Rotation.from_matrix(target_rotation(x).T @ actual[:3, :3]).as_rotvec()
            return actual[:3, 3]-desired[:3, 3], rotation

        def residual(x):
            q = x[:6]
            position, rotation = errors(x)
            terms = np.r_[1000*position, 10*rotation, .003*(q-seed)]
            if free_axis:
                # Prefer room at both joint stops when several azimuths fit. This
                # is a soft preference; acceptance uses the original pose tolerances.
                clearance = np.minimum(q-lower, upper-q)
                terms = np.r_[terms, .1*np.maximum(0., math.radians(10.)-clearance)]
            return terms

        bounds = (np.r_[lower, -np.inf], np.r_[upper, np.inf]) if free_axis else (lower, upper)
        accepted = []
        best = None
        for i, start in enumerate(starts):
            initial = np.r_[start, 2*math.pi*i/len(starts)] if free_axis else start
            x = least_squares(residual, initial, bounds=bounds, max_nfev=200,
                              ftol=1e-9, xtol=1e-9, gtol=1e-9).x
            q = x[:6]
            position, rotation = errors(x)
            error = float(np.linalg.norm(position))
            angle = math.degrees(float(np.linalg.norm(rotation)))
            tilt = None if cup else math.degrees(math.acos(float(np.clip(abs(axis_direction(kin, base_arm, q)[2]), 0., 1.))))
            score = np.linalg.norm([1000*error, 10*math.radians(angle), .003*np.linalg.norm(q-seed)])
            if best is None or score < best[0]:
                best = (score, error, angle, tilt)
            if error > .001 or angle > IK_ORIENTATION_TOLERANCE_DEG or (not cup and tilt > allowed_tilt):
                continue
            azimuth = math.remainder(float(x[6]), 2*math.pi) if free_axis else 0.
            clearance = float(np.min(np.minimum(q-lower, upper-q)))
            travel = float(np.linalg.norm(q-seed))
            rank = (-clearance, travel) if free_axis else (travel,)
            accepted.append((rank, q, azimuth, error, angle, tilt, travel, clearance))
            if not free_axis and len(accepted) >= 3 and min(c[0][0] for c in accepted) < .5:
                break
        return accepted, best

    candidates, best = fit(False)
    if cup and not candidates:
        candidates, best = fit(True)
    if not candidates:
        if cup:
            raise ValueError(f'沿杯口轴搜索抓取方位后无合格逆解：最佳候选位置误差 {best[1]*1000:.2f} mm、'
                             f'朝向误差 {best[2]:.2f}°')
        raise ValueError(f'水平连线朝向无合格逆解：最佳位置误差 {best[1]*1000:.2f} mm、'
                         f'朝向误差 {best[2]:.2f}°、转轴倾斜 {best[3]}；不会改用其他朝向')
    _, q, azimuth, error, angle, tilt, travel, clearance = min(candidates, key=lambda c: c[0])
    if azimuth:
        desired, heading = cup_target(base_arm, target_xyz, tcp, opening_base, azimuth_rad=azimuth)
    change = Rotation.from_matrix(reference[:3, :3].T @ desired[:3, :3]).magnitude()
    quality = dict(heading, position_error_m=error, orientation_error_deg=angle,
                   rotation_change_from_start_deg=math.degrees(change), axis_tilt_deg=tilt,
                   axis_target_limit_deg=allowed_tilt, joint_travel_norm_rad=travel,
                   joint_margin_deg=math.degrees(JOINT_MARGIN_RAD),
                   extra_joint_margin_deg=math.degrees(clearance), candidate_count=len(candidates),
                   reserved_shake_amplitude_deg=0. if cup else amplitude_deg)
    if not cup:
        wrist_shake.horizontal_geometry(kin, base_arm, q)
    return q, quality
