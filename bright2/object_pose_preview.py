"""Container worker: subscriptions, geometry and optional planning; never motion."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import time
import xml.etree.ElementTree as ET

import numpy as np
from .aruco_reach import (Robot, ARM_NAMES, HOME_BODY, check_mode_status,
                          prepare_trajectory, TCP_MAX_ORIENTATION_CHANGE_DEG)
from .arm_kinematics import ArmKinematics, InverseKinematicsError
from .camera_pair_analysis import pose_delta
from .coordinate_frames import rigid
from .object_pose import convert_object
from .posebridge_settings import validate_posebridge
from .table_calibration import quaternion_pose


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def check_stationary(joints, initial):
    for name in ARM_NAMES + list(HOME_BODY):
        tolerance = .015 if name in ARM_NAMES else (.001 if name == "lift_joint" else math.radians(.2))
        if name not in joints or not math.isfinite(joints[name]) or abs(joints[name] - initial[name]) > tolerance:
            raise RuntimeError("robot moved during observation/preview: " + name)


class ReadOnlyRobot(Robot):
    def __init__(self):
        super().__init__()
        self.initial = None
        # Keep timestamped feedback across the bounded HTTP request. Images stay short.
        for name in ("joints", "left", "right", "info"):
            self.messages[name] = deque(maxlen=40000 if name != "info" else 8192)

    def spin(self, seconds=.02):
        super().spin(seconds)
        if self.initial is not None:
            check_stationary(self.check_body(), self.initial)
            check_mode_status(self.mode, time.monotonic() - self.mode_received, expected_mode=1)

    def switch(self, *args, **kwargs):
        raise RuntimeError("motion is unavailable in the object-pose preview")

    enable_test = switch
    execute = switch


def checked_compute(robot, function):
    # Numerical IK/retiming must not starve the read-only ROS monitor.
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(function)
        while not future.done():
            robot.spin()
        return future.result()


def match_capture(robot, result, solution, settings, initial_stamp):
    capture_stamp = result["timestamp_ms"] / 1000
    if capture_stamp <= initial_stamp:
        raise RuntimeError("response is not from a new frame in this request")
    matched = {}
    for name in ("info", "joints", "left", "right"):
        received, msg = min(robot.messages[name], key=lambda pair: abs(stamp(pair[1]) - capture_stamp))
        skew = abs(stamp(msg) - capture_stamp)
        if skew > (1e-5 if name == "info" else .08):
            raise RuntimeError("missing capture-time synchronized feedback: " + name)
        matched[name] = (received, msg, skew)
    info_received, info, _ = matched["info"]
    if info.header.frame_id != settings["frame_id"]:
        raise RuntimeError("capture CameraInfo frame differs from response")
    view = solution["reference_snapshot"]["views"]["head"]
    k, d = np.array(info.k).reshape(3, 3), np.array(info.d)
    if (d.shape != np.array(view["D"]).shape or not np.allclose(k, view["K"], rtol=0, atol=1e-6)
            or not np.allclose(d, view["D"], rtol=0, atol=1e-6)
            or info.distortion_model not in ("plumb_bob", "rational_polynomial")):
        raise RuntimeError("head camera calibration/model changed")
    if result.get("width") != info.width or result.get("height") != info.height:
        raise RuntimeError("response image size differs from capture CameraInfo")
    joint_msg = matched["joints"][1]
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
            "camera_received_monotonic": info_received,
            "skew_ms": {name: item[2] * 1000 for name, item in matched.items()},
            "camera": {"K": k.tolist(), "D": d.tolist(), "width": info.width,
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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work", type=Path, required=True)
    args = parser.parse_args(argv)
    work = args.work
    output = work / "result"
    output.mkdir()
    (work / "worker.pid").write_text(str(os.getpid()))
    report = {"schema_version": 1, "status": "preparing", "executed": False,
              "motion_authorized": False,
              "limitations": ["Calibration and object-model accuracy require physical validation.",
                              "Preview is a timestamped observation, not a live or executable target.",
                              "Planning scene may omit real table/cup obstacles."]}
    robot = None
    def save():
        (output / "preview.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        settings = validate_posebridge(json.loads((work / "settings.json").read_text()))
        raw = (work / "solution.json").read_bytes()
        solution = json.loads(raw)
        if solution["status"] != "static_camera_pairs_candidate":
            raise ValueError("unsupported calibration")
        for name, expected in solution["reference_snapshot"]["source_sha256"].items():
            actual = hashlib.sha256((Path("/opt/xr/config/calibration") / name).read_bytes()).hexdigest()
            if actual != expected:
                raise RuntimeError("manufacturer calibration changed: " + name)
        report.update(solution_sha256=hashlib.sha256(raw).hexdigest(), settings=settings)
        robot = ReadOnlyRobot()
        initial = robot.snapshot()
        end = time.monotonic() + 5
        while robot.mode is None and time.monotonic() < end:
            robot.spin()
        check_mode_status(robot.mode, time.monotonic() - robot.mode_received, expected_mode=1)
        robot.initial = robot.check_body()
        report["initial_joints"] = robot.initial
        print("BRIGHT2_POSE_READY", flush=True)
        deadline = time.monotonic() + settings["timeout_s"] + 45
        while not (work / "input.json").exists():
            robot.spin()
            if time.monotonic() > deadline:
                raise TimeoutError("PoseBridge input timeout")
        result = json.loads((work / "input.json").read_text())
        report["request_id"] = result.get("request_id")
        converted = convert_object(result, settings, solution)
        report.update(converted)
        if result["status"] != "estimated":
            save()
            return 2
        capture = match_capture(robot, result, solution, settings, initial["stamp"])
        report["capture"] = {k: v for k, v in capture.items() if k not in ("poses", "camera_received_monotonic")}
        report["capture"]["neutral_feedback"] = {s: p.tolist() for s, p in capture["poses"].items()}
        report["observation_age_s"] = check_age(capture, settings)
        save()
        if report["target"]["status"] == "geometry_ready":
            prepare_target(robot, solution, capture, report["target"], output)
        robot.spin()
        report["observation_age_s"] = check_age(capture, settings)
        report["status"] = "preview_ready" if report["target"]["status"] == "preview_ready" else "observed"
        report["final_joints"] = robot.state()
        save()
        return 2 if report["target"]["status"] == "ik_unavailable" else 0
    except (Exception, KeyboardInterrupt) as exc:
        report["status"] = "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
        report["error"] = str(exc)
        # Geometry from a rejected run must never look like a usable target.
        report["target"] = {"status": "invalidated"}
        save()
        return 1
    finally:
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    raise SystemExit(main())
