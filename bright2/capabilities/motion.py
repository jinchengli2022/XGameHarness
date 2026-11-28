"""motion capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'motion.plan_target',
  'description': '规划左夹爪 TCP 到 left_neutral 绝对点',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'position_m': {'type': 'array',
                                                 'items': {'type': 'number'},
                                                 'minItems': 3,
                                                 'maxItems': 3},
                                  'frame': {'type': 'string', 'enum': ['left_neutral']},
                                  'orientation': {'type': 'string', 'enum': ['auto', 'keep']},
                                  'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'}},
                   'required': ['position_m', 'frame', 'calibration_id'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'keyboard_arm.plan_absolute_target',
  'success_checks': ['existing IK, MoveIt and retiming checks',
                     'single-use plan bound to start state, session and 60s lifetime'],
  'limitations': ['zero offset; no grasp',
                  'auto: horizontal start-to-target heading; endpoint constraint only',
                  'not a straight Cartesian path; table/cup may be absent from collision scene'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_jog',
  'description': '规划左臂一个小步平移或一个关节点动',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'key': {'type': 'string',
                                          'enum': ['w', 's', 'a', 'd', 'r', 'f', '[', ']']},
                                  'joint': {'type': 'integer', 'minimum': 1, 'maximum': 6},
                                  'step_mm': {'type': 'number', 'minimum': 1, 'maximum': 10},
                                  'joint_deg': {'type': 'number', 'minimum': 0.2, 'maximum': 2}},
                   'required': ['key'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'keyboard_arm.plan_step',
  'success_checks': ['existing small-step limits and arrival checks'],
  'limitations': ['translation axes are base_link; not camera or measured tabletop axes'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_wrist_shake',
  'description': '规划会话内左 J5 摇动；复用现有共享参数',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'amplitude_deg': {'type': 'number', 'minimum': 1, 'maximum': 20},
                                  'frequency_hz': {'type': 'number', 'minimum': 0.2, 'maximum': 1.5},
                                  'cycles': {'type': 'integer', 'minimum': 2, 'maximum': 8}},
                   'required': [],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'keyboard_shake.prepare / wrist_shake.prepare_motion',
  'success_checks': ['existing sweep and derivative limits',
                     "execute requires this session's completed close command",
                     'gripper/held-joint drift and observed cycles'],
  'limitations': ['grasp not confirmed', 'no tabletop contact control or roll-compliance check'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_home',
  'description': '规划项目 home：双臂零位，再升降和头部',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'load': {'type': 'string', 'enum': ['empty']}},
                   'required': ['load'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'desktop_home.execute_home / aruco_reach.prepare_home',
  'success_checks': ['existing project-home interfaces and feedback checks',
                     'caller declares empty hands'],
  'limitations': ['explicit independent home only; not automatic session exit',
                  'load declaration is not a grasp sensor'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.execute',
  'description': '执行本会话未过期的 plan_id，检查反馈后返回',
  'implementation': 'available',
  'effect': 'motion',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'plan_id': {'type': 'string',
                                              'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['plan_id'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': True,
  'source': 'keyboard_arm.wait_arrival / keyboard_shake.execute / desktop_home.execute_home',
  'success_checks': ['session allow_motion and request execute=true',
                     'unchanged start and gripper',
                     'plan consumed before effects'],
  'limitations': ['motion success is not task success',
                  'request ID is required; query after transport uncertainty'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_linear',
  'description': '沿指定坐标系方向保持姿态直线运动',
  'implementation': 'not_implemented',
  'effect': 'plan',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'frame': {'type': 'string', 'enum': ['table']},
                                  'delta_m': {'type': 'array',
                                              'items': {'type': 'number'},
                                              'minItems': 3,
                                              'maxItems': 3}},
                   'required': ['frame', 'delta_m'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['现有到点不约束完整笛卡尔直线'],
  'validation': 'not_implemented'},
 {'name': 'legacy.two_joint_shake',
  'description': '已有空手 J1/J5 同步摇动；独立进程完成后切空闲',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/test_two_joint_shake.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'},
 {'name': 'legacy.reciprocate',
  'description': '已有独立平移往复试验',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/test_reciprocate.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'},
 {'name': 'legacy.aruco_reach',
  'description': '已有双臂顺序到码/回零测试',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/test_aruco_reach.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'},
 {'name': 'legacy.table_survey',
  'description': '已有只读 ArUco 桌面测量',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/calibrate_table.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'},
 {'name': 'legacy.camera_calibration',
  'description': '已有多位置相机采集和标定求解',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/capture_camera_pairs.sh / tools/dev/solve_camera_pairs.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'},
 {'name': 'legacy.wallx_manual',
  'description': '已有 Wall-X 人工同步入口；活动 overlay 需另行核对',
  'implementation': 'legacy_entrypoint',
  'effect': 'read',
  'handler': 'legacy',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'tools/dev/run_manual_robot.sh',
  'success_checks': [],
  'limitations': ['not callable through agent call; close session before independent motion tools',
                  'read the corresponding runbook; defaults differ'],
  'validation': 'see STATUS and native run artifacts'}]

def plan(self, name, args):
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.reach import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.reciprocate import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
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
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.reach import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.reciprocate import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    self.check_calibration()
    self.robot.spin()
    arm.require_same_start(self.robot.check_body(), plan["start"])
    if abs(self.gripper.state()["position_rad"] - plan["gripper_start"]) > .05:
        raise CapabilityError("GRIPPER_CHANGED", "Gripper moved since planning; inspect and replan")
    if plan["kind"] == "motion.plan_wrist_shake":
        keyboard_shake.require_closed_session(self.robot, self.gripper)
    if plan["kind"] == "motion.plan_home" and self.load_may_be_held:
        raise CapabilityError("LOAD_NOT_RELEASED", "Home cannot follow an unreleased close command")

def execute(self, plan):
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.reach import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.reciprocate import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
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
