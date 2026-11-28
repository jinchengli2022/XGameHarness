"""TCP IK with a level gripper facing the horizontal start-to-target direction."""
import math

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from bright2.core.frames import rigid
import bright2.core.motion.shake as wrist_shake

JOINT_MARGIN_RAD = math.radians(2.)
ARRIVAL_ORIENTATION_TOLERANCE_DEG = 3.
IK_ORIENTATION_TOLERANCE_DEG = .5
MIN_HORIZONTAL_DISTANCE_M = .001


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


def solve(kin, tcp, base_arm, point, seed, amplitude_deg):
    """Find a joint solution for the specified position AND horizontal heading.

    No object rotation is consumed and the heading is never replaced by an
    easier orientation. The caller must still obtain a checked motion path.
    """
    tcp = rigid(tcp); base_arm = rigid(base_arm)
    point = np.asarray(point, dtype=float); seed = np.asarray(seed, dtype=float)
    if point.shape != (3,) or seed.shape != (6,) or not np.isfinite(point).all() or not np.isfinite(seed).all():
        raise ValueError('自动朝向需要有效的 TCP 坐标和六关节反馈')
    wrist_shake.validate_settings(amplitude_deg, wrist_shake.DEFAULT_FREQUENCY_HZ, wrist_shake.DEFAULT_CYCLES)
    allowed_tilt = wrist_shake.WRIST_AXIS_TILT_LIMIT_DEG-ARRIVAL_ORIENTATION_TOLERANCE_DEG
    if allowed_tilt <= 0: raise ValueError('摇动姿态门限不足以预留朝向到位容差')
    lower = kin.lower + JOINT_MARGIN_RAD; upper = kin.upper - JOINT_MARGIN_RAD
    lower[4] += math.radians(amplitude_deg); upper[4] -= math.radians(amplitude_deg)
    if np.any(lower >= upper): raise ValueError('关节范围不足以保留摇动幅度及限位余量')
    reference = base_arm @ kin.fk(seed) @ tcp
    target_xyz = (base_arm @ kin.zero @ np.r_[point, 1.])[:3]
    desired, heading = horizontal_target(reference, target_xyz, tcp)
    def errors(q):
        pose = base_arm @ kin.fk(q) @ tcp
        rotation = Rotation.from_matrix(desired[:3, :3].T @ pose[:3, :3]).as_rotvec()
        return pose[:3, 3]-desired[:3, 3], rotation
    def residual(q):
        position, rotation = errors(q)
        return np.r_[1000*position, 10*rotation, .003*(q-seed)]
    rng = np.random.default_rng(929)
    seeds = [np.clip(seed, lower+1e-8, upper-1e-8), (lower+upper)/2]
    seeds += [np.clip(seed+rng.normal(0, .4, 6), lower+1e-8, upper-1e-8) for _ in range(3)]
    seeds += [rng.uniform(lower+1e-8, upper-1e-8) for _ in range(5)]
    candidates = []; best = None
    for initial in seeds:
        answer = least_squares(residual, initial, bounds=(lower, upper), max_nfev=200,
                               ftol=1e-9, xtol=1e-9, gtol=1e-9)
        q = answer.x; position, rotation = errors(q)
        error = float(np.linalg.norm(position)); orientation_error = math.degrees(float(np.linalg.norm(rotation)))
        tilt = math.degrees(math.acos(float(np.clip(abs(axis_direction(kin, base_arm, q)[2]), 0., 1.))))
        score = float(np.linalg.norm(residual(q)))
        if best is None or score < best[0]: best = (score, error, orientation_error, tilt)
        if error > .001 or orientation_error > IK_ORIENTATION_TOLERANCE_DEG or tilt > allowed_tilt: continue
        change = float(Rotation.from_matrix(reference[:3, :3].T @ desired[:3, :3]).magnitude())
        travel = float(np.linalg.norm(q-seed))
        candidates.append((travel, q, dict(heading, position_error_m=error,
            orientation_error_deg=orientation_error,
            rotation_change_from_start_deg=math.degrees(change), axis_tilt_deg=tilt,
            axis_target_limit_deg=allowed_tilt, joint_travel_norm_rad=travel,
            joint_margin_deg=math.degrees(JOINT_MARGIN_RAD), reserved_shake_amplitude_deg=amplitude_deg)))
        if len(candidates) >= 3 and min(c[0] for c in candidates) < .5: break
    if not candidates:
        raise ValueError(f'水平连线朝向无合格逆解：最佳位置误差 {best[1]*1000:.2f} mm、'
                         f'朝向误差 {best[2]:.2f}°、转轴倾斜 {best[3]:.2f}°；不会改用其他朝向')
    _, q, quality = min(candidates, key=lambda candidate: candidate[0])
    quality['candidate_count'] = len(candidates)
    wrist_shake.horizontal_geometry(kin, base_arm, q)
    return q, quality
