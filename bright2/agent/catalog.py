"""The authoritative, machine-readable inventory. No ROS imports or side effects."""
from .contracts import CapabilityError, ID_PATTERN, validate


def obj(properties=None, required=()):
    return {"type": "object", "properties": properties or {}, "required": list(required), "additionalProperties": False}


def enum(*values):
    return {"type": "string", "enum": list(values)}


NUMBER = {"type": "number"}
POINT = {"type": "array", "items": NUMBER, "minItems": 3, "maxItems": 3}
MATRIX = {"type": "array", "items": {"type": "array", "items": NUMBER, "minItems": 4, "maxItems": 4}, "minItems": 4, "maxItems": 4}
ID = {"type": "string", "pattern": ID_PATTERN}
BOOL = {"type": "boolean"}
FRAME = enum("head_camera", "left_neutral", "right_neutral")
SHA = {"type": "string", "pattern": "[a-f0-9]{64}"}
CATALOG = {}


def add(name, description, schema=None, *, effect="read", handler="session", implementation="available",
        source="", checks=(), limitations=(), evidence="existing_kernel; adapter evidence and limits: docs/STATUS.md"):
    CATALOG[name] = {"name": name, "description": description, "implementation": implementation,
                     "effect": effect, "handler": handler, "input_schema": schema or obj(),
                     "requires_session": handler == "session", "requires_execute": effect == "motion",
                     "source": source, "success_checks": list(checks), "limitations": list(limitations),
                     "validation": evidence}


add("robot.state", "读取模式、关节、TCP、夹爪及会话状态", source="keyboard_arm.KeyboardRobot / left_gripper.LeftGripper",
    checks=["fresh joint/mode/gripper feedback", "body and inactive-joint hold"])
add("observation.capture", "保存新头部 JPEG、内参与同步双臂状态", source="aruco_reach.Robot.snapshot",
    checks=["new image after request", "image/state skew <=80 ms", "matching CameraInfo"],
    limitations=["head camera only; no object interpretation"])
add("perception.locate_object", "通过外部 PoseBridge 定位骰盅或白骰，并转换到双臂 neutral", obj({
    "object": enum("dice_cup", "white_die"), "require_depth": BOOL}, ["object"]), handler="perception",
    source="posebridge.request_pose / object_pose / object_pose_preview.match_capture",
    checks=["new timestamped observation", "stationary body and arms", "calibration fingerprints",
            "object/frame/rigid transform", "require_depth defaults true: pose_validation.status=accepted"],
    limitations=["object pose is not a grasp target", "no pip-count result", "physical accuracy not certified",
                 "requires lift=0.40, head pitch=0.24/yaw=0", "observation expires; no motion authorization"])
CATALOG["perception.locate_object"]["requires_session"] = True
add("frames.transform", "在当前会话同一候选标定中换算三维点或位姿", obj({
    "from_frame": FRAME, "to_frame": FRAME, "point_m": POINT, "pose": MATRIX,
    "calibration_id": SHA}, ["from_frame", "to_frame", "calibration_id"]),
    source="coordinate_frames.rigid / calibration/head-camera-pairs-20261127.json",
    checks=["exactly one of point_m/pose", "matching calibration_id", "fixed calibrated body pose"],
    limitations=["geometry only; does not establish object freshness or motion feasibility", "no legacy FrameSnapshot mixing"])
add("motion.plan_target", "规划左夹爪 TCP 到 left_neutral 绝对点", obj({
    "position_m": POINT, "frame": enum("left_neutral"), "orientation": enum("auto", "keep"),
    "calibration_id": SHA}, ["position_m", "frame", "calibration_id"]), effect="plan",
    source="keyboard_arm.plan_absolute_target",
    checks=["existing IK, MoveIt and retiming checks", "single-use plan bound to start state, session and 60s lifetime"],
    limitations=["zero offset; no grasp", "auto: horizontal start-to-target heading; endpoint constraint only",
                 "not a straight Cartesian path; table/cup may be absent from collision scene"])
add("motion.plan_jog", "规划左臂一个小步平移或一个关节点动", obj({
    "key": enum("w", "s", "a", "d", "r", "f", "[", "]"),
    "joint": {"type": "integer", "minimum": 1, "maximum": 6},
    "step_mm": {"type": "number", "minimum": 1, "maximum": 10},
    "joint_deg": {"type": "number", "minimum": .2, "maximum": 2}}, ["key"]), effect="plan",
    source="keyboard_arm.plan_step", checks=["existing small-step limits and arrival checks"],
    limitations=["translation axes are base_link; not camera or measured tabletop axes"])
add("motion.plan_wrist_shake", "规划会话内左 J5 摇动；复用现有共享参数", obj({
    "amplitude_deg": {"type": "number", "minimum": 1, "maximum": 20},
    "frequency_hz": {"type": "number", "minimum": .2, "maximum": 1.5},
    "cycles": {"type": "integer", "minimum": 2, "maximum": 8}}), effect="plan",
    source="keyboard_shake.prepare / wrist_shake.prepare_motion",
    checks=["existing sweep and derivative limits", "execute requires this session's completed close command",
            "gripper/held-joint drift and observed cycles"],
    limitations=["grasp not confirmed", "no tabletop contact control or roll-compliance check"])
add("motion.plan_home", "规划项目 home：双臂零位，再升降和头部", obj({"load": enum("empty")}, ["load"]), effect="plan",
    source="desktop_home.execute_home / aruco_reach.prepare_home",
    checks=["existing project-home interfaces and feedback checks", "caller declares empty hands"],
    limitations=["explicit independent home only; not automatic session exit", "load declaration is not a grasp sensor"])
add("motion.execute", "执行本会话未过期的 plan_id，检查反馈后返回", obj({"plan_id": ID}, ["plan_id"]), effect="motion",
    source="keyboard_arm.wait_arrival / keyboard_shake.execute / desktop_home.execute_home",
    checks=["session allow_motion and request execute=true", "unchanged start and gripper", "plan consumed before effects"],
    limitations=["motion success is not task success", "request ID is required; query after transport uncertainty"])
add("gripper.command", "左夹爪张开或闭合，保留本会话控制器", obj({"command": enum("open", "close")}, ["command"]),
    effect="motion", source="left_gripper.LeftGripper.execute",
    checks=["existing controller/feedback checks", "body and both arms held"],
    limitations=["close_not_fully_reached is not grasp success", "grasp_confirmed always false"])
add("session.status", "查询会话缓存状态及当前请求（不声称反馈仍新鲜）", source="agent.server")
add("request.status", "查询本会话 request_id 的持久结果；不重新执行", obj({"request_id": ID}, ["request_id"]), source="agent.server")
add("session.stop", "请求取消并切空闲，保留会话及夹爪控制器；必须查询停止结果", effect="stop", source="agent.server / backend.stop",
    limitations=["no automatic open or home", "software stop and load holding are not guaranteed after communication loss"])
add("session.close", "关闭空闲会话；闭合意图存在时须明确物体已被支撑", obj({"object_supported": BOOL}), effect="lifecycle",
    source="agent.backend.close", limitations=["may deactivate this session's gripper controller", "never homes"])

for name, description, schema, effect, blockers in [
    ("table.estimate", "获取可供任务使用的桌面法线和有效边界", obj(), "read", "已有 ArUco 测量，尚未接入任务几何及边界验收"),
    ("dice.select_white", "选择白骰、排除红骰并维护目标身份", obj({"observation_id": ID}, ["observation_id"]), "read", "尚无颜色/身份检查"),
    ("cup.plan_grasp", "生成骰盅抓取姿态、预抓点和路径", obj({"observation_id": ID}, ["observation_id"]), "plan", "缺物体到夹爪的抓取定义和验证"),
    ("cup.grasp", "执行抓盅并确认抓持", obj({"grasp_plan_id": ID}, ["grasp_plan_id"]), "motion", "缺抓取计划及抓持判据"),
    ("grasp.verify", "验证抓住、稳定保持和无滑脱", obj({"object_id": ID}, ["object_id"]), "read", "夹爪位置不等于抓稳"),
    ("cup.upright", "扶正侧倒骰盅", obj({"observation_id": ID}, ["observation_id"]), "motion", "缺重定向技能及杯口朝向检查"),
    ("motion.plan_linear", "沿指定坐标系方向保持姿态直线运动", obj({"frame": enum("table"), "delta_m": POINT}, ["frame", "delta_m"]), "plan", "现有到点不约束完整笛卡尔直线"),
    ("cup.cover_die", "杯口罩住白骰且不压骰", obj({"cup_observation_id": ID, "die_observation_id": ID}, ["cup_observation_id", "die_observation_id"]), "motion", "缺杯口几何、覆盖余量及接触检查"),
    ("cup.shake_on_table", "贴桌往复摇骰至少两次", obj({"roll_id": ID, "cycles": {"type": "integer", "minimum": 2, "maximum": 8}}, ["roll_id", "cycles"]), "motion", "摇动内核已有；贴桌、负载和投掷合规未验收"),
    ("cup.reveal", "垂直提盅揭示骰子", obj({"roll_id": ID}, ["roll_id"]), "motion", "缺桌面法线直线提升及骰子保持检查"),
    ("cup.place", "放回记录的停放位置并释放、撤离", obj({"parking_pose_id": ID}, ["parking_pose_id"]), "motion", "缺物体放置和支撑验证"),
    ("dice.read_top_face", "读取静止白骰朝上点数", obj({"observation_id": ID}, ["observation_id"]), "read", "位姿响应没有点数接口；缺多帧一致性检查"),
    ("roll.verify", "核验整轮投掷合规", obj({"roll_id": ID}, ["roll_id"]), "read", "缺贴桌和未飞出等过程证据"),
    ("game.commit_roll", "按 roll_id 去重累计点数", obj({"episode_id": ID, "roll_id": ID, "reading_id": ID}, ["episode_id", "roll_id", "reading_id"]), "state", "游戏账本尚未实现，不能用动作日志代替"),
    ("game.decide", "按明确版本的 13 点策略决定继续/停止", obj({"episode_id": ID}, ["episode_id"]), "read", "缺游戏状态及 8..12 分策略约定"),
    ("speech.announce", "播报已确认的本轮及总分", obj({"episode_id": ID, "roll_id": ID}, ["episode_id", "roll_id"]), "state", "未接通任务账本和播报"),
    ("task.recover", "从业务检查点核对现场后恢复", obj({"episode_id": ID}, ["episode_id"]), "state", "会话请求查询不等于游戏恢复"),
]:
    add(name, description, schema, effect=effect, implementation="not_implemented", handler="placeholder",
        limitations=[blockers], evidence="not_implemented")

# Kept discoverable without pretending their one-shot lifecycles are session primitives.
for name, source, description in [
    ("legacy.two_joint_shake", "tools/test_two_joint_shake.sh", "已有空手 J1/J5 同步摇动；独立进程完成后切空闲"),
    ("legacy.reciprocate", "tools/test_reciprocate.sh", "已有独立平移往复试验"),
    ("legacy.aruco_reach", "tools/test_aruco_reach.sh", "已有双臂顺序到码/回零测试"),
    ("legacy.table_survey", "tools/calibrate_table.sh", "已有只读 ArUco 桌面测量"),
    ("legacy.camera_calibration", "tools/capture_camera_pairs.sh / tools/solve_camera_pairs.sh", "已有多位置相机采集和标定求解"),
    ("legacy.wallx_manual", "tools/run_manual_robot.sh", "已有 Wall-X 人工同步入口；活动 overlay 需另行核对"),
]:
    add(name, description, implementation="legacy_entrypoint", handler="legacy", source=source,
        limitations=["not callable through agent call; close session before independent motion tools",
                     "read the corresponding runbook; defaults differ"], evidence="see STATUS and native run artifacts")


def describe(name):
    if name not in CATALOG:
        raise CapabilityError("UNKNOWN_CAPABILITY", "Unknown capability; use list")
    return CATALOG[name]


def validate_call(name, arguments, execute=False):
    capability = describe(name)
    validate(arguments, capability["input_schema"])
    if capability["implementation"] == "not_implemented":
        raise CapabilityError("NOT_IMPLEMENTED", capability["limitations"][0], status="not_implemented",
                              data={"capability": capability})
    if capability["implementation"] == "legacy_entrypoint":
        raise CapabilityError("LEGACY_ENTRYPOINT", "Use documented native entrypoint outside an agent session",
                              data={"capability": capability})
    if capability["effect"] == "motion" and not execute:
        raise CapabilityError("EXECUTE_REQUIRED", "This operation requires --execute and an allow-motion session")
    if execute and capability["effect"] != "motion":
        raise CapabilityError("UNEXPECTED_EXECUTE", "This capability does not accept --execute")
    return capability
