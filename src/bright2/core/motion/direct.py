"""TCP target construction and smooth Cartesian setpoints; no IK or planner."""
import math
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from bright2.core.frames import rigid


def target_pose(base_frame, position, quaternion_xyzw):
    """Explicit TCP pose in the requested frame; no object-specific policy."""
    point = np.asarray(position, dtype=float)
    quaternion = np.asarray(quaternion_xyzw, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('Target must contain three finite metres')
    if (quaternion.shape != (4,) or not np.isfinite(quaternion).all()
            or abs(float(np.linalg.norm(quaternion))-1.) > .001):
        raise ValueError('quaternion_xyzw must be a finite unit quaternion')
    target = np.eye(4)
    target[:3, 3] = point
    target[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return rigid(base_frame) @ target


class PoseRamp:
    """Quintic time law and shortest-arc rotation, bounded command speeds."""
    def __init__(self, start, target, speed=.02, angular_speed=.15):
        self.start, self.target = rigid(start), rigid(target)
        if not math.isfinite(speed) or not .001 <= speed <= .05:
            raise ValueError('speed_m_s must be 0.001..0.05')
        distance = np.linalg.norm(self.target[:3, 3] - self.start[:3, 3])
        angle = Rotation.from_matrix(self.start[:3, :3].T @ self.target[:3, :3]).magnitude()
        self.duration = max(1., 1.875 * distance / speed, 1.875 * angle / angular_speed)
        if self.duration > 120.:
            raise ValueError('Direct motion duration exceeds 120 seconds')
        self.rotation = Slerp([0., 1.], Rotation.from_matrix([self.start[:3, :3], self.target[:3, :3]]))

    def at(self, elapsed):
        u = float(np.clip(elapsed / self.duration, 0., 1.))
        s = u**3 * (10. - 15.*u + 6.*u*u)
        result = np.eye(4)
        result[:3, 3] = self.start[:3, 3] + s*(self.target[:3, 3]-self.start[:3, 3])
        result[:3, :3] = self.rotation(s).as_matrix()
        return result


def command_pose(tcp_base, base_neutral, link_tcp):
    """EX001 feedback/command convention: neutral-to-link6, not TCP."""
    return np.linalg.inv(rigid(base_neutral)) @ rigid(tcp_base) @ np.linalg.inv(rigid(link_tcp))


def pose_error(actual, target):
    actual, target = rigid(actual), rigid(target)
    return {'position_error_m': float(np.linalg.norm(actual[:3, 3]-target[:3, 3])),
            'orientation_error_deg': math.degrees(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())}
