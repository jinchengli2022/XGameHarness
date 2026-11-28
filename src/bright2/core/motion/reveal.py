"""Raise and tilt the held cup for the camera, then restore its saved covering pose."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from bright2.core.motion import cover
from bright2.core.motion.shake_setup import plan_segments


def reveal(backend, start, height_m, tilt_deg):
    side = backend.selected_arm
    kin, tcp = backend.models[side]
    initial = backend.base_arm @ kin.fk([start[n] for n in kin.names]) @ tcp
    raised = initial.copy()
    raised[2, 3] += height_m

    origin_offset = getattr(backend, 'grasp_origin_offset_m', None)
    center_offset = 0. if origin_offset is None else cover.HALF_HEIGHT - origin_offset
    to_side = getattr(backend, 'tcp_to_side_grasp', None)
    side_pose = initial if to_side is None else initial @ np.asarray(to_side)
    _, mouth, _ = cover.cup_geometry(side_pose, tcp[:3, :3], center_offset)
    camera = np.asarray(backend.solution['T_base_head'])[:3, 3]
    away = mouth[:2] - camera[:2]
    bearing = math.atan2(away[1], away[0])
    axis = np.array([math.sin(bearing), -math.cos(bearing), 0.])
    tilted = raised.copy()
    tilted[:3, :3] = Rotation.from_rotvec(axis * math.radians(tilt_deg)).as_matrix() @ raised[:3, :3]

    trajectory, goal, end, info = plan_segments(
        backend.robot, backend.models, backend.base_arm, start, side,
        [(raised, True), (tilted, False)])
    info.update(restore_tcp_base=initial.tolist(), raised_tcp_base=raised.tolist(),
                height_m=height_m, tilt_deg=tilt_deg, tilt_axis_base=axis.tolist(),
                camera_base_m=camera.tolist(), calibration_id=backend.calibration_id,
                motion_steps=['raise', 'tilt_away_from_camera'])
    return trajectory, goal, end, info


def replace(backend, start):
    saved = backend.revealed_cup
    trajectory, goal, end, info = plan_segments(
        backend.robot, backend.models, backend.base_arm, start, backend.selected_arm,
        [(np.asarray(saved['raised_tcp_base']), False),
         (np.asarray(saved['restore_tcp_base']), True)])
    info.update(restore_tcp_base=saved['restore_tcp_base'],
                raised_tcp_base=saved['raised_tcp_base'],
                motion_steps=['restore_orientation', 'lower_to_saved_cover_pose'])
    return trajectory, goal, end, info
