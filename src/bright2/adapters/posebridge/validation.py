"""Pure geometry and validation for read-only object observations."""
import math
import re
import numpy as np
from bright2.core.frames import rigid, unit_direction
from bright2.core.frames import xyzrpy_from_pose


def finite_number(value, name, minimum=0):
    if type(value) not in (int, float) or not math.isfinite(value) or value < minimum:
        raise ValueError("invalid " + name)
    return float(value)


def validate_result(result, settings, *, expected_object="骰盅"):
    if not isinstance(result, dict):
        raise ValueError("PoseBridge response must be an object")
    request_id = result.get("request_id")
    if not isinstance(request_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", request_id):
        raise ValueError("invalid request_id")
    status = result.get("status")
    if status not in ("estimated", "not_detected", "pose_unavailable"):
        raise ValueError("unknown PoseBridge status")
    if expected_object not in ("骰盅", "白色大骰子") or result.get("object") != expected_object:
        raise ValueError("unexpected object (expected " + expected_object + ")")
    if result.get("frame_id") != settings["frame_id"]:
        raise ValueError("unexpected head optical frame")
    finite_number(result.get("timestamp_ms"), "timestamp_ms", 1)
    age = finite_number(result.get("capture_to_result_ms"), "capture_to_result_ms") / 1000
    if age > settings["max_pose_age_s"]:
        raise ValueError("pose is stale at receipt")
    for name in ("inliers", "median_reprojection_px", "detection_score", "queue_ms", "inference_ms"):
        if result.get(name) is not None:
            finite_number(result[name], name)
    matrix = result.get("object_to_opencv_camera_m")
    if status != "estimated":
        if any(result.get(key) is not None for key in ('object_to_opencv_camera_m',
                'center_camera_m', 'cup_center_camera_m', 'cup_opening_direction_camera',
                'cup_opening_axis_angles_camera_deg')):
            raise ValueError("non-estimated response contains a pose or center")
        return None
    result_type = result.get("result_type", "pose")
    if result_type not in ("center", "pose"):
        raise ValueError("unknown result_type")
    if result_type == "center":
        if expected_object != "白色大骰子" or matrix is not None:
            raise ValueError("center result must be a white die without a pose")
        cup_pose_metadata(result, expected_object)
        point = validate_center(result.get("center_camera_m"))
        pixel = result.get("center_pixel")
        if (not isinstance(pixel, list) or len(pixel) != 2
                or any(type(v) is not int or v < 0 for v in pixel)):
            raise ValueError("invalid center_pixel")
        quality = result.get("pose_validation")
        if not isinstance(quality, dict) or quality.get("method") != "mask_center_depth" or quality.get("status") != "accepted":
            raise ValueError("center requires accepted mask_center_depth")
        return point
    if result.get("center_camera_m") is not None:
        validate_center(result["center_camera_m"])
    center, opening = cup_geometry(result, expected_object)
    cup_pose_metadata(result, expected_object)
    if matrix is None and center is not None and opening is not None:
        return center
    pose = rigid(matrix)
    if pose[2, 3] <= 0:
        raise ValueError("object is behind the camera")
    return pose


def validate_center(value):
    if (not isinstance(value, list) or len(value) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError("invalid center_camera_m")
    point = np.asarray(value, dtype=float)
    if point[2] <= 0:
        raise ValueError("center is behind the camera")
    return point


def cup_geometry(result, expected_object):
    """Read explicit cup geometry only; never infer center/axis from model pose."""
    if expected_object != '骰盅':
        if any(result.get(k) is not None for k in ('cup_center_camera_m', 'cup_opening_direction_camera')):
            raise ValueError('cup geometry is only valid for a cup')
        return None, None
    center = result.get('cup_center_camera_m')
    if center is None:
        center = result.get('center_camera_m')
    if center is not None:
        center = validate_center(center)
    opening = result.get('cup_opening_direction_camera')
    if opening is not None:
        opening = unit_direction(opening)
    return center, opening


def cup_pose_metadata(result, expected_object):
    """Preserve upstream origin semantics; never shift the supplied matrix."""
    keys = ('cup_origin_offset_from_base_m', 'cup_opening_axis_angles_camera_deg')
    if expected_object != '骰盅':
        if any(result.get(k) is not None for k in keys):
            raise ValueError('cup pose metadata is only valid for a cup')
        return {}
    data = {}
    if 'cup_origin_offset_from_base_m' in result:
        data[keys[0]] = finite_number(result[keys[0]], keys[0])
    elif result.get('object_to_opencv_camera_m') is not None:
        # README defines historical matrices without this field at the closed base.
        data[keys[0]] = 0.0
    if keys[0] in data:
        data['cup_origin_reference'] = 'closed_base_center_along_positive_local_z'
    angles = result.get(keys[1])
    if angles is not None:
        if (not isinstance(angles, list) or len(angles) != 3
                or any(type(v) not in (int, float) or not math.isfinite(v)
                       or not 0 <= v <= 180 for v in angles)):
            raise ValueError('invalid cup_opening_axis_angles_camera_deg')
        data[keys[1]] = list(angles)
    return data


def cup_geometry_frames(center, opening, solution):
    frames = {'head_camera': dict(position_m=center.tolist(), opening_direction=opening.tolist())}
    for side in ('left', 'right'):
        mapping = solution['pairs'][side]['robot_mapping_candidate']
        neutral_head = np.linalg.inv(rigid(mapping['T_head_neutral_candidate']))
        frames[side+'_neutral'] = dict(position_m=(neutral_head @ np.r_[center, 1.])[:3].tolist(),
                                      opening_direction=(neutral_head[:3,:3] @ opening).tolist())
    return frames


def describe_pose(matrix):
    matrix = rigid(matrix)
    values = xyzrpy_from_pose(matrix)
    return {"matrix": matrix.tolist(), "xyz_m": values[:3], "rpy_rad": values[3:]}


def convert_object(result, settings, solution, *, expected_object="骰盅"):
    pose = validate_result(result, settings, expected_object=expected_object)
    if pose is None:
        return {"status": result["status"], "object_frames": {},
                "target": {"status": "no_valid_observation"}}
    center, opening = cup_geometry(result, expected_object)
    cup_data = cup_pose_metadata(result, expected_object)
    if center is not None:
        cup_data['cup_center_camera_m'] = center.tolist()
    if opening is not None:
        cup_data['cup_opening_direction_camera'] = opening.tolist()
    if center is not None and opening is not None:
        cup_data['cup_geometry_frames'] = cup_geometry_frames(center, opening, solution)
        cup_data['cup_geometry_semantics'] = dict(position='cup_body_center', direction='toward_open_mouth')
    if expected_object == '骰盅' and pose.shape == (3,):
        if settings['target_offset_object_m'] is not None:
            raise ValueError('object-frame offset requires an observed full orientation')
        return dict(cup_data, status='observed', result_type='cup_geometry',
                    position_semantics='cup_body_center', orientation_available=False,
                    opening_direction_available=True, object_frames={}, target={'status':'not_configured'})
    if result.get("result_type") == "center":
        if settings["target_offset_object_m"] is not None:
            raise ValueError("object-frame offset requires an observed orientation")
        frames = {"head_camera": {"xyz_m": pose.tolist()}}
        for side in ("left", "right"):
            mapping = solution["pairs"][side]["robot_mapping_candidate"]
            point = np.linalg.inv(rigid(mapping["T_head_neutral_candidate"])) @ np.r_[pose, 1.]
            frames[side + "_neutral"] = {"xyz_m": point[:3].tolist()}
        return {"status": "observed", "result_type": "center",
                "position_semantics": "visible_surface_sample", "orientation_available": False,
                "center_camera_m": pose.tolist(), "center_pixel": result["center_pixel"],
                "object_frames": frames, "target": {"status": "not_configured"}}
    frames = {"head_camera": describe_pose(pose)}
    for side in ("left", "right"):
        mapping = solution["pairs"][side]["robot_mapping_candidate"]
        frames[side + "_neutral"] = describe_pose(
            np.linalg.inv(rigid(mapping["T_head_neutral_candidate"])) @ pose)
    target = {"status": "not_configured"}
    offset = settings["target_offset_object_m"]
    if offset is not None:
        # Position-only target. Object orientation rotates the offset, not the tool.
        point = pose @ np.r_[offset, 1.]
        target = {"status": "geometry_ready", "arm": settings["arm"],
                  "offset_object_m": list(offset), "head_xyz_m": point[:3].tolist(),
                  "orientation_policy": "position_priority_current_tcp_within_10_deg",
                  "neutral_xyz_m": (np.array(frames[settings["arm"] + "_neutral"]["matrix"])
                                     @ np.r_[offset, 1.])[:3].tolist()}
    data = {**cup_data, "status": "observed", "result_type": "pose",
            "position_semantics": "model_origin", "orientation_available": True,
            "object_frames": frames, "target": target}
    if result.get("center_camera_m") is not None:
        data["center_camera_m"] = validate_center(result["center_camera_m"]).tolist()
    return data
