"""ROS adapter reusing reviewed BRIGHT2 kernels, with no terminal/TTY dependency.

All methods are called on the server's main thread. Planning computations use
the existing checked_compute helper so ROS guards remain live while solving IK.
"""
from collections import deque
import hashlib
import math
from pathlib import Path
import time
from types import SimpleNamespace
import uuid
import xml.etree.ElementTree as ET

import numpy as np

from .. import keyboard_arm as arm
from .. import keyboard_shake, wrist_shake
from ..aruco_reach import ARM_NAMES, HOME_BODY, prepare_home
from ..arm_kinematics import ArmKinematics
from ..coordinate_frames import rigid
from ..desktop_home import execute_home
from ..left_gripper import LeftGripper
from ..object_pose import convert_object, describe_pose, validate_result
from ..object_pose_preview import check_age, check_stationary, match_capture, stamp
from ..posebridge_settings import validate_posebridge
from ..reciprocate import base_to_arm
from .catalog import BOOL, ID, enum, obj
from .contracts import Cancelled, CapabilityError, atomic_json, loads, validate


class SessionRobot(arm.KeyboardRobot):
    def __init__(self, cancel):
        super().__init__()
        self.cancel = cancel
        self.stopping = False
        for name in ("joints", "left", "right", "info"):
            self.messages[name] = deque(maxlen=40000 if name != "info" else 8192)

    def spin(self, seconds=.02):
        if self.cancel.is_set() and not self.stopping:
            raise Cancelled("Session stop requested")
        super().spin(seconds)


class RosBackend:
    def __init__(self, work, cancel):
        self.work = Path(work)
        self.cancel = cancel
        self.robot = None
        self.gripper = None
        self.enabled = False
        self.load_may_be_held = False
        self.observation = None
        self.last_state = {}
        self.last_state_at = None
        self.closed = False
        raw = (self.work / "solution.json").read_bytes()
        self.solution = loads(raw)
        if self.solution.get("status") != "static_camera_pairs_candidate":
            raise ValueError("unsupported calibration")
        self.calibration_id = hashlib.sha256(raw).hexdigest()
        self.check_calibration()
        self.limits, self.limits_id = keyboard_shake.load_limits(self.work / "joint_limits.yaml")
        try:
            self.robot = SessionRobot(cancel)
            self.gripper = LeftGripper(self.robot)
            self.xml = self.robot.description()
            self.model_id = hashlib.sha256(self.xml.encode()).hexdigest()
            (self.work / "robot.urdf").write_text(self.xml)
            deadline = time.monotonic() + 10
            while (not self.robot.messages["joints"] or self.robot.mode is None) and time.monotonic() < deadline:
                self.robot.spin()
            initial = self.robot.check_body()
            self.robot.check_idle()
            self.robot.right_hold = {n: initial[n] for n in ARM_NAMES[6:]}
            self.robot.guard = True
            self.names = {j.get("name") for j in ET.fromstring(self.xml).findall("joint")}
            self.models = {s: (ArmKinematics(self.xml, s), rigid(self.solution["pairs"][s]["robot_mapping_candidate"]["T_link6_tcp_assumed"]))
                           for s in ("left", "right")}
            self.base_arm = base_to_arm(self.xml, "left", initial)
            self.robot.verify_execution_interfaces()
            self.gripper.verify()
            self.refresh_state()
        except BaseException:
            if self.robot is not None:
                self.robot.close()  # Initialization has made no control changes.
            raise

    @property
    def observation_pending(self):
        return self.observation is not None

    def check_calibration(self):
        for name, expected in self.solution["reference_snapshot"]["source_sha256"].items():
            if hashlib.sha256((Path("/opt/xr/config/calibration") / name).read_bytes()).hexdigest() != expected:
                raise CapabilityError("CALIBRATION_CHANGED", "Manufacturer calibration changed; end session and review")

    def check_calibrated_body(self, state):
        for name, expected in HOME_BODY.items():
            tolerance = .001 if name == "lift_joint" else math.radians(.2)
            if abs(state[name] - expected) > tolerance:
                raise CapabilityError("BODY_OUTSIDE_CALIBRATION", "Perception/frames require lift=0.40, head pitch=0.24/yaw=0")

    def refresh_state(self):
        q = self.robot.check_body()
        kin, tcp = self.models["left"]
        pose = self.base_arm @ kin.fk([q[n] for n in kin.names]) @ tcp
        self.last_state = {"joints": q, "mode": self.robot.mode_diagnostics(),
                           "left_tcp_base": describe_pose(pose), "gripper": self.gripper.state(),
                           "last_gripper_command": self.gripper.last_completed_key,
                           "grasp_confirmed": False, "load_may_be_held": self.load_may_be_held,
                           "calibration_id": self.calibration_id,
                           "robot_model_id": self.model_id, "joint_limits_id": self.limits_id}
        self.last_state_at = time.monotonic()
        return self.cached_state()

    def cached_state(self):
        return dict(self.last_state, feedback_cache_age_s=None if self.last_state_at is None else time.monotonic() - self.last_state_at)

    def tick(self, *, monitor=True):
        self.robot.guard = monitor
        self.robot.spin()
        if monitor:
            if self.observation is not None:
                check_stationary(self.robot.check_body(), self.observation["initial"])
                if time.monotonic() > self.observation["expires"]:
                    self.observation = None  # Expired read-only lease cannot be completed/reused.
            self.refresh_state()

    def current(self):
        self.robot.spin()
        return {n: v for n, v in self.robot.check_body().items() if n in self.names}

    def fresh_snapshot(self):
        previous = stamp(self.robot.messages["image"][-1][1]) if self.robot.messages["image"] else -math.inf
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            snap = self.robot.snapshot()
            if snap["stamp"] <= previous:
                continue
            _, info = min(self.robot.messages["info"], key=lambda entry: abs(stamp(entry[1]) - snap["stamp"]))
            if abs(stamp(info) - snap["stamp"]) > 1e-5:
                continue
            snap["info"] = info
            return snap
        raise CapabilityError("NO_FRESH_IMAGE", "No new synchronized image/CameraInfo")

    def capture(self):
        snap = self.fresh_snapshot()
        observation_id = "o-" + uuid.uuid4().hex
        directory = self.work / "observations" / observation_id
        directory.mkdir(parents=True)
        raw = bytes(snap["image"].data)
        if not raw.startswith(b"\xff\xd8"):
            raise CapabilityError("IMAGE_FORMAT_CHANGED", "Expected head-camera JPEG")
        (directory / "head.jpg").write_bytes(raw)
        info = snap["info"]
        data = {"observation_id": observation_id, "timestamp_s": snap["stamp"],
                "frame_id": info.header.frame_id, "calibration_id": self.calibration_id,
                "camera": {"K": list(info.k), "D": list(info.d), "width": info.width, "height": info.height,
                           "distortion_model": info.distortion_model}, "joints": snap["joints"],
                "neutral_feedback": {s: p.tolist() for s, p in snap["poses"].items()},
                "image_artifact": str(directory.relative_to(self.work) / "head.jpg"), "motion_authorized": False}
        atomic_json(directory / "observation.json", data)
        return data

    def read(self, name, args):
        if name == "robot.state":
            self.robot.spin()
            return self.refresh_state()
        if name == "observation.capture":
            return self.capture()
        if name == "frames.transform":
            if ("point_m" in args) == ("pose" in args):
                raise CapabilityError("INVALID_INPUT", "Provide exactly one of point_m and pose")
            self.check_calibration()
            self.check_calibrated_body(self.current())
            if args["calibration_id"] != self.calibration_id:
                raise CapabilityError("CALIBRATION_MISMATCH", "Use this session's calibration_id")
            frames = {"head_camera": np.eye(4)}
            frames.update({s + "_neutral": rigid(self.solution["pairs"][s]["robot_mapping_candidate"]["T_head_neutral_candidate"])
                           for s in ("left", "right")})
            matrix = np.linalg.inv(frames[args["to_frame"]]) @ frames[args["from_frame"]]
            value = {"point_m": (matrix @ np.r_[args["point_m"], 1.])[:3].tolist()} if "point_m" in args else {
                "pose": (matrix @ rigid(args["pose"])).tolist()}
            return dict(value, from_frame=args["from_frame"], to_frame=args["to_frame"],
                        calibration_id=self.calibration_id, motion_authorized=False)
        if name == "_perception.begin":
            validate(args, obj({"object": enum("dice_cup", "white_die"), "require_depth": BOOL,
                                "settings": {"type": "object", "additionalProperties": True}}, ["object", "require_depth", "settings"]))
            settings = validate_posebridge(args["settings"])
            settings["target_offset_object_m"] = None
            self.check_calibration()
            initial = self.current()
            self.check_calibrated_body(initial)
            snap = self.fresh_snapshot()
            token = "o-" + uuid.uuid4().hex
            self.observation = {"token": token, "initial": initial, "initial_stamp": snap["stamp"],
                                "settings": settings, "object": args["object"], "require_depth": args["require_depth"],
                                "expires": time.monotonic() + settings["timeout_s"] + 45}
            return {"observation_token": token, "calibration_id": self.calibration_id}
        if name in ("_perception.abort", "_perception.finish"):
            schema = obj({"token": ID, "response": {"type": "object", "additionalProperties": True}}, ["token"])
            validate(args, schema)
            if not self.observation or self.observation["token"] != args["token"]:
                raise CapabilityError("OBSERVATION_INVALID", "Observation lease expired, failed or belongs to another request")
            context, self.observation = self.observation, None
            if name == "_perception.abort":
                return {"aborted": True}
            if "response" not in args:
                raise CapabilityError("INVALID_INPUT", "Missing response")
            return self.finish_observation(context, args["response"])
        raise CapabilityError("UNKNOWN_CAPABILITY", "Unsupported session read")

    def finish_observation(self, context, response):
        self.robot.spin()
        if time.monotonic() > context["expires"]:
            raise CapabilityError("OBSERVATION_EXPIRED", "Request a new observation")
        check_stationary(self.robot.check_body(), context["initial"])
        self.check_calibration()
        expected = {"dice_cup": "骰盅", "white_die": "白色大骰子"}[context["object"]]
        settings = context["settings"]
        pose = validate_result(response, settings, expected_object=expected)
        if pose is None:
            raise CapabilityError("NO_VALID_POSE", "PoseBridge did not return an estimated pose",
                                  data={"observation_status": response["status"], "request_id": response["request_id"]})
        quality = response.get("pose_validation")
        depth_verified = isinstance(quality, dict) and quality.get("status") == "accepted"
        if context["require_depth"] and not depth_verified:
            raise CapabilityError("POSE_QUALITY_UNVERIFIED", "Depth-supported accepted pose required; no motion target produced",
                                  data={"request_id": response["request_id"], "pose_validation": quality})
        monitor = SimpleNamespace(messages=self.robot.messages, initial=context["initial"])
        capture = match_capture(monitor, response, self.solution, settings, context["initial_stamp"])
        age = check_age(capture, settings)
        data = convert_object(response, settings, self.solution, expected_object=expected)
        data.update(observation_id=context["token"], request_id=response["request_id"],
                    timestamp_ms=response["timestamp_ms"], observation_age_s=age,
                    calibration_id=self.calibration_id, depth_verified=depth_verified,
                    pose_validation=quality, motion_authorized=False, frame_id=response["frame_id"])
        for key in ("cup_center_camera_m", "cup_opening_direction_camera"):
            if key in response:
                values = np.asarray(response[key], dtype=float)
                if values.shape != (3,) or not np.isfinite(values).all():
                    raise CapabilityError("INVALID_CUP_GEOMETRY", "Invalid cup center/opening direction")
                if key.endswith("direction_camera") and abs(np.linalg.norm(values) - 1) > .01:
                    raise CapabilityError("INVALID_CUP_GEOMETRY", "Cup opening direction is not a unit vector")
                data[key] = values.tolist()
        atomic_json(self.work / "observations" / context["token"] / "pose.json", data)
        return data

    def plan(self, name, args):
        self.check_calibration()
        start = self.current()
        grip = self.gripper.state()["position_rad"]
        if name == "motion.plan_target":
            if args["calibration_id"] != self.calibration_id:
                raise CapabilityError("CALIBRATION_MISMATCH", "Use this session's calibration_id")
            trajectory, goal, end, info = arm.plan_absolute_target(self.robot, self.models, self.base_arm,
                start, args["position_m"], orientation=args.get("orientation", "auto"))
        elif name == "motion.plan_jog":
            parameters = SimpleNamespace(step_mm=args.get("step_mm", 5.), joint_deg=args.get("joint_deg", 1.))
            trajectory, goal, end, info = arm.plan_step(self.robot, self.models, self.base_arm, start,
                args["key"], args.get("joint", 5), parameters)
            info["jog_parameters"] = vars(parameters)
        elif name == "motion.plan_wrist_shake":
            trajectory, info = keyboard_shake.prepare(self.robot, self.models, self.base_arm, start, self.limits,
                args.get("amplitude_deg", wrist_shake.DEFAULT_AMPLITUDE_DEG),
                args.get("frequency_hz", wrist_shake.DEFAULT_FREQUENCY_HZ),
                args.get("cycles", wrist_shake.DEFAULT_CYCLES), arm.checked_compute)
            goal, end = start, start
        elif name == "motion.plan_home":
            if self.load_may_be_held:
                raise CapabilityError("LOAD_NOT_RELEASED", "Release/support the held object before home")
            sequence, _, _ = prepare_home(self.robot, self.solution, self.xml)
            self.robot.verify_home_interfaces()
            stage = sequence[0]
            trajectory, start, end, goal = stage["trajectory"], stage["start"], stage["goal"], stage["goal"]
            info = {"kind": "project_home", "motion": stage.get("motion"), "home_body": HOME_BODY,
                    "load_declaration": "empty", "home_on_session_exit": False}
        else:
            raise CapabilityError("UNKNOWN_CAPABILITY", "Unsupported motion plan")
        self.robot.spin()
        arm.require_same_start(self.robot.check_body(), start)
        from rosidl_runtime_py.convert import message_to_ordereddict
        artifact = "plans/" + uuid.uuid4().hex + ".json"
        atomic_json(self.work / artifact, {"capability": name, "summary": info,
            "trajectory": message_to_ordereddict(trajectory), "start": start, "goal": goal,
            "calibration_id": self.calibration_id, "robot_model_id": self.model_id, "joint_limits_id": self.limits_id})
        return {"kind": name, "trajectory": trajectory, "start": start, "goal": goal, "end": end,
                "summary": info, "gripper_start": grip, "artifact": artifact}

    def check_plan(self, plan):
        self.check_calibration()
        self.robot.spin()
        arm.require_same_start(self.robot.check_body(), plan["start"])
        if abs(self.gripper.state()["position_rad"] - plan["gripper_start"]) > .05:
            raise CapabilityError("GRIPPER_CHANGED", "Gripper moved since planning; inspect and replan")
        if plan["kind"] == "motion.plan_wrist_shake":
            keyboard_shake.require_closed_session(self.robot, self.gripper)
        if plan["kind"] == "motion.plan_home" and self.load_may_be_held:
            raise CapabilityError("LOAD_NOT_RELEASED", "Home cannot follow an unreleased close command")

    def enable(self, start):
        if not self.robot.active:
            self.enabled = True
            self.robot.guard = False
            self.robot.enable_test()
            self.robot.active = True
            self.robot.guard = True
        self.robot.spin()
        arm.require_same_start(self.robot.check_body(), start)

    def execute(self, plan):
        event = {"kind": plan["kind"], "plan_artifact": plan["artifact"]}
        artifact = "executions/" + uuid.uuid4().hex + ".json"
        try:
            if plan["kind"] == "motion.plan_home":
                self.enabled = True
                self.robot.guard = False
                self.robot.right_hold = None
                def home_event(stage):
                    event["stage"] = stage
                    atomic_json(self.work / artifact, event)
                stage = {"trajectory": plan["trajectory"], "start": plan["start"], "goal": plan["end"]}
                feedback = execute_home(self.robot, stage, home_event)
                self.robot.active = False
                self.robot.body_hold = None
                self.robot.right_hold = {n: feedback[n] for n in ARM_NAMES[6:]}
                self.base_arm = base_to_arm(self.xml, "left", feedback)
                self.robot.guard = True
                event["feedback"] = {"final_joints": feedback}
            else:
                self.enable(plan["start"])
                if plan["kind"] == "motion.plan_wrist_shake":
                    keyboard_shake.execute(self.robot, self.gripper, plan["trajectory"], plan["start"], plan["summary"], event)
                else:
                    self.robot.fixed_step = {n: plan["start"][n] for n in ARM_NAMES if n not in plan["goal"]}
                    try:
                        self.robot.execute(plan["trajectory"], plan["start"], plan["end"])
                        parameters = plan["summary"].get("jog_parameters", {"step_mm": 5., "joint_deg": 1.})
                        event["feedback"] = arm.wait_arrival(self.robot, self.models, self.base_arm,
                            plan["goal"], plan["summary"], parameters["step_mm"], parameters["joint_deg"])
                    except arm.ArrivalNotReached as exc:
                        event["feedback"] = exc.feedback
                        raise
                    finally:
                        self.robot.fixed_step = None
            self.refresh_state()
            event["status"] = "motion_complete"
            feedback = event.get("feedback", {})
            return {"artifact": artifact, "motion_complete": True, "task_success": None,
                    "grasp_confirmed": False, "feedback": {k: v for k, v in feedback.items() if k not in ("arrival", "samples")}}
        except Exception as exc:
            event.update(status="failed", error=str(exc))
            raise
        finally:
            atomic_json(self.work / artifact, event)

    def check_gripper_command(self, args):
        self.gripper.verify()
        self.current()

    def gripper_command(self, args):
        start = self.current()
        self.enable(start)
        self.robot.fixed_step = {n: start[n] for n in ARM_NAMES}
        if "right_arm_gripper" in start:
            self.robot.fixed_step["right_arm_gripper"] = start["right_arm_gripper"]
        event = {}
        artifact = "executions/" + uuid.uuid4().hex + ".json"
        try:
            if args["command"] == "close":
                self.load_may_be_held = True
            self.gripper.execute("o" if args["command"] == "open" else "c", event)
            if args["command"] == "open" and event.get("status") == "open_reached":
                self.load_may_be_held = False
            status = "unknown" if event["status"] == "close_not_fully_reached" else "succeeded"
            self.refresh_state()
            return {"result_status": status, "artifact": artifact, "gripper_status": event["status"],
                    "grasp_confirmed": False, "feedback": event.get("final")}
        finally:
            self.robot.fixed_step = None
            atomic_json(self.work / artifact, event)

    def stop(self):
        self.observation = None
        self.robot.stopping = True
        self.robot.guard = False
        self.robot.fixed_step = None
        self.robot.motion_observer = None
        try:
            if self.gripper.pending:
                self.gripper.stop()
            errors = self.robot.stop_home() if self.enabled else []
            idle_confirmed = True
            if not self.enabled:
                try:
                    self.robot.check_idle()
                except RuntimeError:
                    idle_confirmed = False  # Read-only owner must not stop another controller to close.
            self.robot.active = False
            if errors:
                raise RuntimeError("; ".join(errors))
            return {"idle_confirmed": idle_confirmed, "control_changed": self.enabled,
                    "gripper_controller_preserved": True, "load_hold_confirmed": False, "home_executed": False}
        finally:
            self.robot.stopping = False

    def close(self, *, object_supported=False):
        if self.load_may_be_held and not object_supported:
            raise CapabilityError("OBJECT_SUPPORT_REQUIRED", "Close may deactivate gripper; confirm object is supported before closing")
        stopped = self.stop()
        cleanup = self.gripper.cleanup()
        self.robot.close()
        self.closed = True
        return dict(stopped, gripper_cleanup=cleanup, closed=True)
