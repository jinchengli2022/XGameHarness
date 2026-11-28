from concurrent.futures import ThreadPoolExecutor
import hashlib
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
from bright2.core.motion.trajectory import prepare_trajectory
from bright2.core.motion.constants import TCP_MAX_ORIENTATION_CHANGE_DEG
from bright2.core.kinematics import ArmKinematics
from bright2.core.kinematics import InverseKinematicsError
from bright2.core.calibration import pose_delta
from bright2.core.frames import rigid
from bright2.core.calibration import quaternion_pose

def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def check_stationary(joints, initial):
    for name in ARM_NAMES + list(HOME_BODY):
        tolerance = .015 if name in ARM_NAMES else (.001 if name == "lift_joint" else math.radians(.2))
        if name not in joints or not math.isfinite(joints[name]) or abs(joints[name] - initial[name]) > tolerance:
            raise RuntimeError("robot moved during observation/preview: " + name)


def checked_compute(robot, function):
    # Numerical IK/retiming must not starve the read-only ROS monitor.
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(function)
        while not future.done():
            robot.spin()
        return future.result()


def check_camera_info(info, solution):
    view = solution["reference_snapshot"]["views"]["head"]
    k, d = np.array(info.k).reshape(3, 3), np.array(info.d)
    if (d.shape != np.array(view["D"]).shape or not np.allclose(k, view["K"], rtol=0, atol=1e-6)
            or not np.allclose(d, view["D"], rtol=0, atol=1e-6)
            or info.width != view.get("width", info.width) or info.height != view.get("height", info.height)
            or info.header.frame_id != view.get("frame_id", info.header.frame_id)
            or info.distortion_model != view.get("distortion_model", info.distortion_model)
            or info.distortion_model not in ("plumb_bob", "rational_polynomial")):
        raise RuntimeError("head camera calibration/model changed")


def match_capture(robot, result, solution, settings, initial_stamp):
    capture_stamp = result["timestamp_ms"] / 1000
    if capture_stamp <= initial_stamp:
        raise RuntimeError("response is not from a new frame in this request")
    matched = {}
    for name in ("joints", "left", "right"):
        received, msg = min(robot.messages[name], key=lambda pair: abs(stamp(pair[1]) - capture_stamp))
        skew = abs(stamp(msg) - capture_stamp)
        if skew > .08:
            raise RuntimeError("missing capture-time synchronized feedback: " + name)
        matched[name] = (received, msg, skew)
    if not robot.messages["info"]:
        raise RuntimeError("no CameraInfo available for fixed camera")
    _, info = robot.messages["info"][-1]
    check_camera_info(info, solution)
    if info.header.frame_id != settings["frame_id"]:
        raise RuntimeError("capture CameraInfo frame differs from response")
    if result.get("width") != info.width or result.get("height") != info.height:
        raise RuntimeError("response image size differs from capture CameraInfo")
    joint_received, joint_msg, _ = matched["joints"]
    capture_received = joint_received + (capture_stamp - stamp(joint_msg))
    joints = dict(zip(joint_msg.name, joint_msg.position))
    check_stationary(joints, robot.initial)
    poses = {}
    for side in ("left", "right"):
        msg = matched[side][1]
        if msg.header.frame_id != side + "_arm_neutral":
            raise RuntimeError("unexpected arm feedback frame")
        p, q = msg.pose.position, msg.pose.orientation
        poses[side] = quaternion_pose([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
    return {"stamp": capture_stamp, "joints": joints, "poses": poses,
            "camera_received_monotonic": capture_received,
            "skew_ms": {name: item[2] * 1000 for name, item in matched.items()},
            "camera": {"K": np.asarray(info.k).reshape(3, 3).tolist(), "D": list(info.d), "width": info.width,
                       "height": info.height, "model": info.distortion_model}}


def check_age(capture, settings):
    age = time.monotonic() - capture["camera_received_monotonic"]
    if age < 0 or age > settings["max_pose_age_s"]:
        raise RuntimeError("observation expired during preview; request a new observation")
    return age


def prepare_target(robot, solution, capture, target, output):
    xml = robot.description()
    (output / "robot.urdf").write_text(xml)
    models = {}
    for side in ("left", "right"):
        mapping = solution["pairs"][side]["robot_mapping_candidate"]
        kin = ArmKinematics(xml, side)
        q = np.array([capture["joints"][n] for n in kin.names])
        delta = pose_delta(capture["poses"][side], kin.neutral_pose(q))
        if delta["translation_mm"] > 1 or delta["rotation_deg"] > .2:
            raise RuntimeError("URDF neutral FK differs from feedback: " + side)
        models[side] = (kin, rigid(mapping["T_link6_tcp_assumed"]))
    side = target["arm"]
    kin, tcp = models[side]
    q = np.array([capture["joints"][n] for n in kin.names])
    try:
        angles, error = checked_compute(robot, lambda: kin.inverse_tcp(
            target["neutral_xyz_m"], tcp, q, TCP_MAX_ORIENTATION_CHANGE_DEG))
    except InverseKinematicsError as exc:
        target.update(status="ik_unavailable", diagnostics=exc.diagnostics)
        return
    names = {j.get("name") for j in ET.fromstring(xml).findall("joint")}
    start = {n: v for n, v in capture["joints"].items() if n in names}
    goal = dict(zip(kin.names, angles.tolist()))
    source = robot.plan(side + "_arm", start, goal)
    metrics = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(source, start, goal, models,
                                                                   diagnostics=metrics))
    from rosidl_runtime_py.convert import message_to_ordereddict
    target.update(status="preview_ready", ik_error=error, goal_joints=goal, motion=metrics,
                  trajectory=message_to_ordereddict(trajectory),
                  robot_model_sha256=hashlib.sha256(xml.encode()).hexdigest())
