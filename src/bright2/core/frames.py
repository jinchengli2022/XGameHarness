"""Geometry only: fixed head/arm bases and timestamped moving wrist frames.

T_A_B maps B coordinates into A. Never publishes commands or claims motion
feasibility. The imported historical calibration remains physically unverified.
"""
import math
import numpy as np


def unit_direction(value):
    """Normalize a finite nonzero 3-vector; a direction never has translation."""
    if np.asarray(value).dtype.kind not in 'fiu':
        raise ValueError('direction must contain numbers')
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError('direction must contain three finite numbers')
    if any(isinstance(v, (bool, np.bool_)) for v in value):
        raise ValueError('direction must contain numbers, not booleans')
    scale = float(np.max(np.abs(vector)))
    if scale < 1e-12:
        raise ValueError('direction must be nonzero')
    vector = vector / scale
    return vector / np.linalg.norm(vector)


def rigid(value):
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise ValueError("expected finite 4x4 transform")
    rotation = value[:3, :3]
    if (not np.allclose(value[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6)):
        raise ValueError("transform must be a proper rigid transform")
    return value.copy()


def pose_from_xyzrpy(values):
    values = np.asarray(values, dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("xyzrpy must contain six finite values in meters/radians")
    x, y, z, roll, pitch, yaw = values
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                      [-sp, cp*sr, cp*cr]]
    result[:3, 3] = [x, y, z]
    return result


def xyzrpy_from_pose(pose):
    pose = rigid(pose)
    r = pose[:3, :3]
    pitch = math.asin(float(np.clip(-r[2, 0], -1, 1)))
    if abs(math.cos(pitch)) > 1e-7:
        roll, yaw = math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0])
    else:
        roll, yaw = 0., math.atan2(-r[0, 1], r[1, 1])
    return [*pose[:3, 3].tolist(), roll, pitch, yaw]


class FrameSnapshot:
    """One synchronized snapshot; query times must match the snapshot epoch.

    Named frames: head_camera, left/right_camera, left/right_neutral,
    left/right_link6, left/right_tcp. Cameras use optical coordinates.
    """
    def __init__(self, merged, tcp_offset, arm_poses, arm_stamps, image_stamp, max_skew_s=.08):
        if (not math.isfinite(image_stamp) or not math.isfinite(max_skew_s)
                or max_skew_s < 0):
            raise ValueError("invalid snapshot timestamp/tolerance")
        offset = np.asarray(tcp_offset, dtype=float)
        if offset.shape != (3,) or not np.isfinite(offset).all():
            raise ValueError("invalid TCP offset")
        self.stamp = image_stamp
        self.max_skew_s = max_skew_s
        self.T_link6_tcp = np.eye(4)
        self.T_link6_tcp[:3, 3] = offset
        self._frames = {"head_camera": np.eye(4)}
        for side, suffix in (("left", "L"), ("right", "R")):
            if not math.isfinite(arm_stamps[side]) or abs(arm_stamps[side]-image_stamp) > max_skew_s:
                raise ValueError(f"{side} state is not synchronized with image")
            # Exactly the historical vendor projection convention. M_side_to_head
            # is inverted here; names alone do not encode the true direction.
            camera_link6 = rigid(merged[f"M_gripper_to_cam{suffix}"])
            head_neutral = np.linalg.inv(rigid(merged[f"M_{side}_to_head"])) @ camera_link6
            head_link6 = head_neutral @ rigid(arm_poses[side])
            self._frames[f"{side}_neutral"] = head_neutral
            self._frames[f"{side}_link6"] = head_link6
            self._frames[f"{side}_tcp"] = head_link6 @ self.T_link6_tcp
            self._frames[f"{side}_camera"] = head_link6 @ np.linalg.inv(camera_link6)

    def matrix(self, from_frame, to_frame, *, timestamp):
        if not math.isfinite(timestamp) or abs(timestamp-self.stamp) > 1e-6:
            raise ValueError("use the snapshot captured for this image timestamp")
        if from_frame not in self._frames or to_frame not in self._frames:
            raise ValueError("unknown frame; available: " + ", ".join(self._frames))
        return np.linalg.inv(self._frames[to_frame]) @ self._frames[from_frame]

    def transform_point(self, point, from_frame, to_frame, *, timestamp):
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError("expected finite XYZ point in meters; pixels are not XYZ")
        return (self.matrix(from_frame, to_frame, timestamp=timestamp) @ np.r_[point, 1])[:3]

    def transform_pose(self, pose, from_frame, to_frame, *, timestamp):
        return self.matrix(from_frame, to_frame, timestamp=timestamp) @ rigid(pose)

    def preview_tcp_target(self, pose, from_frame, arm, *, timestamp):
        if arm not in ("left", "right"):
            raise ValueError("arm must be left or right")
        neutral_tcp = self.transform_pose(pose, from_frame, f"{arm}_neutral", timestamp=timestamp)
        return neutral_tcp @ np.linalg.inv(self.T_link6_tcp)

    def as_dict(self):
        return {name: matrix.tolist() for name, matrix in self._frames.items()}
