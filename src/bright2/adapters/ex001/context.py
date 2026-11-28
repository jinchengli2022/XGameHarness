from bright2.core.calibration import validate_urdf_model, validate_fixed_body
"""ROS adapter reusing reviewed BRIGHT2 kernels, with no terminal/TTY dependency.

All methods are called on the server's main thread. Planning computations use
the existing checked_compute helper so ROS guards remain live while solving IK.
"""
from collections import deque
import hashlib
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET


import bright2.core.motion.arm as arm
import bright2.adapters.ex001.held_shake as keyboard_shake
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
from bright2.core.kinematics import ArmKinematics
from bright2.core.frames import rigid
from bright2.adapters.ex001.gripper import Gripper
from bright2.adapters.posebridge.validation import describe_pose
from bright2.adapters.ex001.observation import check_stationary
from bright2.core.motion.geometry import base_to_arm
from bright2.contracts import Cancelled
from bright2.contracts import CapabilityError
from bright2.contracts import loads


from bright2.adapters.ex001.arm import GuardedArmRobot
from bright2.adapters.ex001.robot import Robot


class SessionRobot(GuardedArmRobot):
    def __init__(self, cancel):
        super().__init__()
        self.cancel = cancel
        self.stopping = False
        self.drift_diagnostics = {}
        for name in ("joints", "left", "right", "info"):
            self.messages[name] = deque(maxlen=40000 if name != "info" else 8192)

    def spin(self, seconds=.02):
        if self.cancel.is_set() and not self.stopping:
            raise Cancelled("Session stop requested")
        Robot.spin(self, seconds)
        if getattr(self, "pose_stream", None) is not None:
            self.pose_stream.publish()
        if self.guard and self.active:
            self.check_mode()

    def check_body(self):
        """Record hold drift; retain valid/fresh feedback and motion observers."""
        state = self.state()
        if self.body_hold is None:
            self.body_hold = {n: state[n] for n in HOME_BODY}
        self.drift_diagnostics = {
            "body_delta": {n: state[n] - value for n, value in self.body_hold.items()},
            "inactive_joint_delta_rad": {
                n: state[n] - value
                for fixed in (self.stationary_arm_hold, self.fixed_step)
                for n, value in (fixed or {}).items()},
        }
        if self.motion_observer is not None:
            self.motion_observer(state)
        return state


class RosBackend:
    def __init__(self, work, cancel, *, verify_commands=True, require_idle=True):
        self.work = Path(work)
        self.cancel = cancel
        self.robot = None
        self.gripper = None
        self.grippers = {}
        self.selected_arm = 'left'
        self.enabled = False
        self.load_may_be_held = False
        self.observation = None
        self.last_state = {}
        self.last_state_at = None
        self.closed = False
        self.object_observations = {}
        raw = (self.work / "solution.json").read_bytes()
        self.solution = loads(raw)
        if self.solution.get("status") not in ("static_camera_pairs_candidate", "urdf_fixed_camera"):
            raise ValueError("unsupported calibration")
        self.calibration_id = hashlib.sha256(raw).hexdigest()
        self.check_calibration()
        self.limit_config, self.limits_id = keyboard_shake.load_limit_config(self.work / "joint_limits.yaml")
        self.limits = self.limit_config["joint_limits"]
        try:
            self.robot = SessionRobot(cancel)
            self.grippers = {side: Gripper(self.robot, side) for side in ('left', 'right')}
            self.gripper = self.grippers[self.selected_arm]
            self.xml = self.robot.description()
            validate_urdf_model(self.solution, self.xml)
            self.model_id = hashlib.sha256(self.xml.encode()).hexdigest()
            (self.work / "robot.urdf").write_text(self.xml)
            deadline = time.monotonic() + 10
            while (not self.robot.messages["joints"] or self.robot.mode is None) and time.monotonic() < deadline:
                self.robot.spin()
            initial = self.robot.check_body()
            if self.solution.get("status") == "urdf_fixed_camera":
                self.check_calibrated_body(initial)
            if require_idle:
                self.robot.check_idle()
            self.robot.stationary_arm_hold = {n: initial[n] for n in ARM_NAMES[6:]}
            self.robot.guard = True
            self.names = {j.get("name") for j in ET.fromstring(self.xml).findall("joint")}
            self.models = {s: (ArmKinematics(self.xml, s), rigid(self.solution["pairs"][s]["robot_mapping_candidate"]["T_link6_tcp_assumed"]))
                           for s in ("left", "right")}
            self.base_arm = base_to_arm(self.xml, "left", initial)
            if verify_commands:
                self.robot.verify_execution_interfaces()
                for gripper in self.grippers.values():
                    gripper.verify()
            self.refresh_state()
        except BaseException:
            if self.robot is not None:
                self.robot.close()  # Initialization has made no control changes.
            raise

    @property
    def observation_pending(self):
        return self.observation is not None

    def select_arm(self, side):
        """Read-only selection. A held load pins its arm."""
        from bright2.core.motion.constants import require_arm
        require_arm(side)
        if side == self.selected_arm:
            return
        if self.load_may_be_held:
            raise CapabilityError('LOAD_ARM_LOCKED', 'Release the held load before changing arms')
        state = self.current()
        base = base_to_arm(self.xml, side, state)
        self.robot.stationary_arm_hold = {n: state[n] for n in ARM_NAMES if not n.startswith(side+'_')}
        self.base_arm = base
        self.gripper = self.grippers[side]
        self.selected_arm = side

    def use_stage_timing(self, *, debug_speed=False):
        from bright2.core.motion.trajectory import PLANNER_VELOCITY_SCALE, PLANNER_ACCELERATION_SCALE
        configuration = self.limit_config
        scaling = tuple(float(configuration['default_'+axis+'_scaling_factor']) for axis in ('velocity', 'acceleration'))
        if not all(0 < value <= 1 for value in scaling):
            raise ValueError('invalid manufacturer planner scaling factors')
        self.robot.debug_speed = debug_speed
        if debug_speed:
            scaling = (min(scaling[0], PLANNER_VELOCITY_SCALE), min(scaling[1], PLANNER_ACCELERATION_SCALE))
        self.robot.planner_scaling = scaling
        self.robot.stage_joint_limits = self.limits

    def require_plan_arm(self, plan):
        if plan['arm'] != ('both' if plan['kind'] == 'motion.plan_home' else self.selected_arm):
            raise CapabilityError('PLAN_ARM_MISMATCH', 'Arm selection changed; make a fresh plan')

    def check_calibration(self):
        for name, expected in self.solution["reference_snapshot"]["source_sha256"].items():
            if hashlib.sha256((Path("/opt/xr/config/calibration") / name).read_bytes()).hexdigest() != expected:
                raise CapabilityError("CALIBRATION_CHANGED", "Manufacturer calibration changed; end session and review")

    def check_calibrated_body(self, state):
        if self.solution.get("status") == "urdf_fixed_camera":
            try:
                validate_fixed_body(self.solution, state)
            except ValueError as exc:
                raise CapabilityError("BODY_OUTSIDE_CALIBRATION", str(exc)) from exc
            return
        for name, expected in HOME_BODY.items():
            tolerance = .001 if name == "lift_joint" else math.radians(.2)
            if abs(state[name] - expected) > tolerance:
                raise CapabilityError("BODY_OUTSIDE_CALIBRATION", "Perception/frames require lift=0.40, head pitch=0.24/yaw=0")

    def refresh_state(self):
        q = self.robot.check_body()
        self.last_state = {"joints": q, "mode": self.robot.mode_diagnostics(),
                           "hold_drift": getattr(self.robot, "drift_diagnostics", {}),
                           "gripper": self.gripper.state(),
                           "last_gripper_command": self.gripper.last_completed_key,
                           "grasp_confirmed": False, "load_may_be_held": self.load_may_be_held,
                           "calibration_id": self.calibration_id,
                           "calibration_source": self.solution.get("source", "camera_pairs_fit"),
                           "robot_model_id": self.model_id, "joint_limits_id": self.limits_id}
        for side, (kin, tcp) in self.models.items():
            base = base_to_arm(self.xml, side, q)
            self.last_state[side+'_tcp_base'] = describe_pose(base @ kin.fk([q[n] for n in kin.names]) @ tcp)
            self.last_state[side+'_tcp_neutral'] = describe_pose(kin.neutral_pose([q[n] for n in kin.names]) @ tcp)
        self.last_state['selected_arm'] = self.selected_arm
        self.last_state['grippers'] = {side: dict(g.state(), last_completed_command=g.last_completed_key)
                                       for side, g in self.grippers.items()}
        self.last_state_at = time.monotonic()
        return self.cached_state()

    def cached_state(self):
        return dict(self.last_state, feedback_cache_age_s=None if self.last_state_at is None else time.monotonic() - self.last_state_at)

    def tick(self, *, monitor=True, cache_state=True):
        self.robot.guard = monitor
        self.robot.spin()
        if monitor:
            if self.observation is not None:
                check_stationary(self.robot.check_body(), self.observation["initial"])
                if time.monotonic() > self.observation["expires"]:
                    self.observation = None  # Expired read-only lease cannot be completed/reused.
            if cache_state:
                self.refresh_state()

    def current(self):
        self.robot.spin()
        return {n: v for n, v in self.robot.check_body().items() if n in self.names}

    def fresh_snapshot(self):
        from bright2.capabilities.observation import fresh_snapshot
        return fresh_snapshot(self)

    def capture(self):
        from bright2.capabilities.observation import capture
        return capture(self)

    def read(self, name, args):
        from bright2.capabilities import robot
        from bright2.capabilities import observation
        from bright2.capabilities import frames
        from bright2.capabilities import perception
        if name == 'robot.state': return robot.read_state(self, args)
        if name == 'observation.capture': return observation.capture(self)
        if name == 'frames.transform': return frames.transform(self, args)
        return perception.read(self, name, args)

    def finish_observation(self, context, response):
        from bright2.capabilities.perception import finish_observation
        return finish_observation(self ,context, response)

    def plan(self, name, args):
        from bright2.capabilities.motion import plan
        return plan(self ,name, args)

    def check_plan(self, plan):
        from bright2.capabilities.motion import check_plan
        return check_plan(self ,plan)

    def enable(self, start, mode=None):
        desired = (getattr(self.robot, 'expected_mode', 29) if self.robot.active else 29) if mode is None else mode
        if not self.robot.active or getattr(self.robot, 'expected_mode', 29) != desired:
            self.enabled = True
            self.robot.guard = False
            if desired != 6 and getattr(self.robot, 'pose_stream', None) is not None:
                stream = self.robot.pose_stream
                self.robot.pose_stream = None
                stream.close()
            if not self.robot.active:
                self.robot.enable_test(mode=desired)
            else:
                self.robot.activate_motion_mode(desired)
            self.robot.active = True
            self.robot.guard = True
        self.robot.spin()
        if desired != 6:
            return arm.start_drift(self.robot.check_body(), start)

    def prepare_direct(self, args):
        from bright2.capabilities.motion import prepare_direct
        return prepare_direct(self, args)

    def move_target(self, prepared):
        from bright2.capabilities.motion import move_target
        return move_target(self, prepared)

    def execute(self, plan):
        from bright2.capabilities.motion import execute
        return execute(self ,plan)

    def check_gripper_command(self, args):
        from bright2.capabilities.gripper import check_gripper_command
        return check_gripper_command(self ,args)

    def gripper_command(self, args):
        from bright2.capabilities.gripper import gripper_command
        return gripper_command(self ,args)

    def stop(self):
        self.observation = None
        self.robot.stopping = True
        self.robot.guard = False
        self.robot.fixed_step = None
        self.robot.motion_observer = None
        stream = getattr(self.robot, "pose_stream", None)
        self.robot.pose_stream = None
        if stream is not None:
            stream.close()
        try:
            errors = []
            for side, gripper in self.grippers.items():
                try:
                    if gripper.pending:
                        gripper.stop()
                except Exception as exc:
                    errors.append(side+' gripper stop: '+str(exc))
            errors.extend(self.robot.stop_home() if self.enabled else [])
            idle_confirmed = True
            if not self.enabled:
                try:
                    self.robot.check_idle()
                except RuntimeError:
                    idle_confirmed = False  # Read-only owner must not stop another controller to close.
            self.robot.active = False
            if errors:
                raise RuntimeError("; ".join(errors))
            result = {"idle_confirmed": idle_confirmed, "control_changed": self.enabled,
                    "gripper_controller_preserved": True, "load_hold_confirmed": False, "home_executed": False}
            return result
        finally:
            self.robot.stopping = False

    def close(self, *, object_supported=False):
        if self.load_may_be_held and not object_supported:
            raise CapabilityError("OBJECT_SUPPORT_REQUIRED", "Close may deactivate gripper; confirm object is supported before closing")
        stopped = self.stop()
        cleanup = {side: gripper.cleanup() for side, gripper in self.grippers.items()}
        self.robot.close()
        self.closed = True
        return dict(stopped, gripper_cleanup=cleanup, closed=True)
