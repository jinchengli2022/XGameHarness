"""Pure geometry and validation for read-only object observations."""
import math
import re
import numpy as np
from bright2.core.frames import rigid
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
        if matrix is not None:
            raise ValueError("non-estimated response contains a pose")
        return None
    pose = rigid(matrix)
    if pose[2, 3] <= 0:
        raise ValueError("object is behind the camera")
    return pose


def describe_pose(matrix):
    matrix = rigid(matrix)
    values = xyzrpy_from_pose(matrix)
    return {"matrix": matrix.tolist(), "xyz_m": values[:3], "rpy_rad": values[3:]}


def convert_object(result, settings, solution, *, expected_object="骰盅"):
    pose = validate_result(result, settings, expected_object=expected_object)
    if pose is None:
        return {"status": result["status"], "object_frames": {},
                "target": {"status": "no_valid_observation"}}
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
    return {"status": "observed", "object_frames": frames, "target": target}
