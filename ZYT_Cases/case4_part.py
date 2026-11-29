#!/usr/bin/env python3
"""Temporarily grasp a mouth-up cup, flip it, and release it mouth-down."""

import argparse
import math
import os
from pathlib import Path
import queue
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid


IN_CONTAINER = "--container" in sys.argv
SCRIPT_PATH = Path(__file__).resolve()
CASE_ROOT = SCRIPT_PATH.parent
HARNESS_ROOT = Path(os.environ.get("ZYT_HARNESS_ROOT", Path.home() / "code" / "harness")).expanduser()

# Figure-2 return pose, expressed from the selected arm base in base_link.
RETURN_FORWARD_FROM_ARM_BASE_M = 0.458
RETURN_INWARD_FROM_ARM_BASE_M = 0.166
RETURN_HEIGHT_FROM_ARM_BASE_M = 0.120
STAGING_HEIGHT_FROM_ARM_BASE_M = 0.170

if not IN_CONTAINER:
    sys.path.insert(0, str(HARNESS_ROOT / "src"))
    sys.path.insert(0, str(HARNESS_ROOT))


def parser():
    command = argparse.ArgumentParser(description=__doc__)
    command.add_argument("operation_id", nargs="?", help="本次运行的唯一操作 ID")
    command.add_argument("arm", nargs="?", choices=("auto", "left", "right"),
                         help="auto 按杯子位置选臂，或指定 left/right")
    command.add_argument("--execute", action="store_true", help="授权本次脚本执行真机动作")
    command.add_argument("--debug", action="store_true", help="使用 harness 的单次调试限速")
    command.add_argument("--lift-height-m", type=float, default=0.05,
                         help="抓住后先沿 base_link +Z 脱桌的距离，默认 0.05 m")
    command.add_argument("--cup-height-m", type=float, default=0.093,
                         help="杯子从封闭底到杯口的高度，默认 0.093 m")
    command.add_argument("--cup-radius-m", type=float, default=0.035,
                         help="杯口半径，用于部分翻转后的落桌高度，默认 0.035 m")
    command.add_argument("--cup-result-file",
                         help="直接使用已成功的 perception.locate_object 请求 JSON")
    command.add_argument("--container", action="store_true", help=argparse.SUPPRESS)
    return command


def checked_arguments(argv=None):
    args = parser().parse_args(argv)
    if args.container:
        return args
    if not args.execute:
        parser().error("真机 Case 4 临时脚本必须显式传入 --execute")
    if args.operation_id is None:
        args.operation_id = "case4-part-" + uuid.uuid4().hex
    if args.arm is None:
        if not sys.stdin.isatty():
            parser().error("非交互调用必须指定 auto、left 或 right")
        args.arm = input("使用哪一侧机械臂？输入 auto、left 或 right：").strip()
        if args.arm not in ("auto", "left", "right"):
            parser().error("机械臂必须是 auto、left 或 right")
    from bright2.contracts import identifier

    identifier(args.operation_id)
    return args


def host_io(event, directory, remote, settings):
    from case1 import host_io as case_host_io

    return case_host_io(event, directory, remote, settings)


def run_host(args):
    from bright2 import PACKAGE_DIR
    from bright2.adapters.docker import run
    from bright2.adapters.posebridge.settings import DEFAULT_PATH
    from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
    from bright2.adapters.posebridge.settings import load_posebridge_settings
    from bright2.agent.client import CONTAINER, LIMITS_CONTAINER, LIMITS_PATH
    from bright2.agent.foreground import record_progress, terminal_signals
    from bright2.contracts import CapabilityError, atomic_json, dumps, loads

    cup = None
    if args.cup_result_file:
        cup_reply = loads(Path(args.cup_result_file).read_bytes())
        cup = cup_reply["data"]
    directory = HARNESS_ROOT / ".build/stages" / args.operation_id
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None

    settings = load_posebridge_settings(DEFAULT_PATH) if DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    remote = run([
        "docker", "exec", CONTAINER, "mktemp", "-d", "/tmp/zyt-case4-part-XXXXXXXX",
    ]).stdout.decode().strip()
    if not re.fullmatch(r"/tmp/zyt-case4-part-[A-Za-z0-9]+", remote):
        raise RuntimeError("机器人容器返回了非预期的临时目录")

    owner = Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19]
    job = {
        "task": "case4_part",
        "operation": args.operation_id,
        "arm": args.arm,
        "execute": True,
        "debug_speed": args.debug,
        "lift_height_m": args.lift_height_m,
        "cup_height_m": args.cup_height_m,
        "cup_radius_m": args.cup_radius_m,
        "cup": cup,
        "settings": settings,
    }
    atomic_json(directory / "run.json", {
        "case": "4_part",
        "operation_id": args.operation_id,
        "arm": args.arm,
        "remote": remote,
        "debug_speed": args.debug,
        "lift_height_m": args.lift_height_m,
        "cup_height_m": args.cup_height_m,
        "cup_radius_m": args.cup_radius_m,
        "cup_result_file": args.cup_result_file,
        "pid": os.getpid(),
        "process_start": owner,
        "started": time.time(),
    })

    progress = {"observations": {}}
    with tempfile.TemporaryDirectory() as temporary:
        bundle = Path(temporary) / "package"
        inputs = bundle / "inputs"
        inputs.mkdir(parents=True, mode=0o755)
        atomic_json(bundle / "job.json", job)
        shutil.copytree(PACKAGE_DIR, bundle / "bright2", ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copytree(HARNESS_ROOT / "atomic", bundle / "atomic", ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copyfile(HARNESS_ROOT / "tools/go_up_home.py", bundle / "go_up_home.py")
        shutil.copyfile(SCRIPT_PATH, bundle / "case4_part.py")
        shutil.copyfile(CASE_ROOT / "case1.py", bundle / "case1.py")
        shutil.copyfile(HARNESS_ROOT / "calibration/urdf-fixed.json", inputs / "solution.json")
        (inputs / "joint_limits.yaml").write_bytes(
            run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
        )
        run(["docker", "cp", "-a", str(bundle), f"{CONTAINER}:{remote}/"])

    shell = (
        'source /opt/xr/setup.bash >&2 && cd "$1" && mkdir run '
        '&& cp package/inputs/* run/ && cd package '
        '&& export PYTHONPATH="$PWD:${PYTHONPATH:-}" '
        '&& exec python3 -u case4_part.py --container'
    )
    command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "case4_part", remote]
    reply = None
    process = None
    try:
        with terminal_signals():
            with subprocess.Popen(
                command,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
                start_new_session=True,
            ) as process:
                try:
                    for line in process.stdout:
                        event = loads(line)
                        if event["event"] == "progress":
                            record_progress(directory, progress, event["update"])
                            continue
                        if event["event"] == "result":
                            reply = event["reply"]
                            record_progress(directory, progress, {
                                "next_action": None,
                                "current_action": None,
                                "outcome": reply.get("status"),
                                "error": reply.get("error"),
                                "result": reply.get("data", {}),
                            })
                            continue
                        try:
                            response = {"data": host_io(event, directory, remote, settings)}
                        except CapabilityError as exc:
                            response = {"error": {
                                "code": exc.code,
                                "message": str(exc),
                                "status": exc.status,
                            }}
                        except (OSError, ValueError, RuntimeError) as exc:
                            response = {"error": {
                                "code": "HOST_IO_FAILED",
                                "message": str(exc),
                                "status": "failed",
                            }}
                        process.stdin.write(dumps(response) + "\n")
                        process.stdin.flush()
                finally:
                    try:
                        process.stdin.close()
                    except BrokenPipeError:
                        pass
                    for _ in process.stdout:
                        pass
                    process.wait()
    finally:
        run(["docker", "cp", f"{CONTAINER}:{remote}/run/.", str(directory)])
        run(["docker", "exec", CONTAINER, "rm", "-rf", "--", remote])

    if reply is None or process is None or process.returncode:
        code = None if process is None else process.returncode
        raise RuntimeError(f"Case 4 临时脚本前台 ROS 程序退出（{code}），运行记录在 {directory}")
    return reply, directory


def report_action(controller, current_action, next_action, **progress):
    from case1 import report_action as case_report_action

    case_report_action(controller, current_action, next_action, **progress)


def prepare_task_mode(controller):
    from case1 import prepare_task_mode as case_prepare_task_mode

    case_prepare_task_mode(controller)


def select_task_arm(controller, job):
    import numpy as np

    from atomic.grasp_cup.actions import locate_cup

    backend = controller.backend
    cup = job.get("cup")
    arm = job["arm"]
    if arm == "auto":
        report_action(controller, "定位杯口朝上的杯子", "选择距杯子较近的机械臂")
        if cup is None:
            cup = locate_cup(controller, job["operation"] + "-select-cup")["data"]
        centers = {}
        distances = {}
        for side in ("left", "right"):
            center = cup["cup_geometry_frames"][side + "_neutral"]["position_m"]
            kin, _ = backend.models[side]
            in_base = (kin.zero @ np.r_[center, 1.0])[:3]
            centers[side] = in_base.tolist()
            distances[side] = float(np.linalg.norm(in_base))
        arm = min(distances, key=distances.get)
        selection = {
            "arm": arm,
            "method": "nearest_arm_base_to_cup_center",
            "cup_observation_id": cup["observation_id"],
            "timestamp_ms": cup["timestamp_ms"],
            "cup_center_in_arm_base_m": centers,
            "distance_to_arm_base_m": distances,
        }
        controller.host("case.select_arm", monitor=backend, arm=arm, selection=selection)
        job["arm"] = arm
        job["arm_selection"] = selection
        label = "左臂" if arm == "left" else "右臂"
        print(f"[{job['operation']}] 杯子距左基座 {distances['left']:.3f} m、"
              f"距右基座 {distances['right']:.3f} m，选择{label}。", file=sys.stderr, flush=True)
    backend.select_arm(arm)
    return arm, cup


def staging_target(backend, arm):
    import numpy as np
    from scipy.spatial.transform import Rotation

    from bright2.core.motion.geometry import base_to_arm

    state = backend.current()
    kin, tcp = backend.models[arm]
    base_arm = base_to_arm(backend.xml, arm, state)
    neutral_base = base_arm @ kin.zero
    current_tcp = base_arm @ kin.fk([state[name] for name in kin.names]) @ tcp
    inward = -math.copysign(RETURN_INWARD_FROM_ARM_BASE_M, base_arm[1, 3])
    target_tcp = current_tcp.copy()
    target_tcp[:3, 3] = base_arm[:3, 3] + np.array([
        RETURN_FORWARD_FROM_ARM_BASE_M,
        inward,
        STAGING_HEIGHT_FROM_ARM_BASE_M,
    ])
    target_neutral = np.linalg.inv(neutral_base) @ target_tcp
    return {
        "arm": arm,
        "frame": arm + "_neutral",
        "position_m": target_neutral[:3, 3].tolist(),
        "quaternion_xyzw": Rotation.from_matrix(target_neutral[:3, :3]).as_quat().tolist(),
        "target_tcp_base": target_tcp.tolist(),
    }


def select_return_target(backend, arm, opening_base):
    import numpy as np
    from scipy.optimize import least_squares

    from bright2.core.motion.arm import checked_compute
    from bright2.core.motion.geometry import base_to_arm
    from bright2.core.motion.orientation import JOINT_MARGIN_RAD

    state = backend.current()
    kin, tcp = backend.models[arm]
    seed = np.asarray([state[name] for name in kin.names], dtype=float)
    base_arm = base_to_arm(backend.xml, arm, state)
    inward = -math.copysign(RETURN_INWARD_FROM_ARM_BASE_M, base_arm[1, 3])
    target_position = base_arm[:3, 3] + np.array([
        RETURN_FORWARD_FROM_ARM_BASE_M,
        inward,
        RETURN_HEIGHT_FROM_ARM_BASE_M,
    ])
    down = np.array([0.0, 0.0, -1.0])
    lower = kin.lower + JOINT_MARGIN_RAD
    upper = kin.upper - JOINT_MARGIN_RAD

    def solve():
        def residual(joints):
            link6 = base_arm @ kin.fk(joints)
            target_tcp = link6 @ tcp
            return np.r_[
                1000.0 * (target_tcp[:3, 3] - target_position),
                2.0 * (link6[:3, 2] - down),
                0.001 * (joints - seed),
            ]

        random = np.random.default_rng(929)
        starts = [np.clip(seed, lower, upper), (lower + upper) / 2.0]
        starts.extend(random.uniform(lower, upper, size=(18, 6)))
        candidates = []
        for start in starts:
            answer = least_squares(
                residual,
                start,
                bounds=(lower, upper),
                max_nfev=400,
                ftol=1e-11,
                xtol=1e-11,
                gtol=1e-11,
            )
            link6 = base_arm @ kin.fk(answer.x)
            target_tcp = link6 @ tcp
            position_error = float(np.linalg.norm(target_tcp[:3, 3] - target_position))
            if position_error >= 0.001:
                continue
            down_error = math.acos(float(np.clip(link6[:3, 2] @ down, -1.0, 1.0)))
            candidates.append((down_error, float(np.linalg.norm(answer.x - seed)), answer.x, link6, target_tcp))
        if not candidates:
            raise ValueError("图二收臂位置没有可用的右臂关节姿势")
        return min(candidates, key=lambda item: (round(item[0], 9), item[1]))

    down_error, _, joints, link6, target_tcp = checked_compute(backend.robot, solve)
    opening = np.asarray(opening_base, dtype=float)
    opening /= np.linalg.norm(opening)
    selected_angle = math.degrees(math.acos(float(np.clip(opening @ link6[:3, 2], -1.0, 1.0))))
    return {
        "joint_target_rad": joints.tolist(),
        "target_tcp_base": target_tcp.tolist(),
        "gripper_forward_base": link6[:3, 0].tolist(),
        "cup_opening_direction_base": link6[:3, 2].tolist(),
        "requested_angle_deg": 180.0,
        "selected_angle_deg": selected_angle,
        "axis_down_error_deg": math.degrees(down_error),
        "full_flip_reachable": selected_angle >= 179.0,
    }


def horizontal_grasp_targets(backend, arm, position_m, opening_direction):
    import numpy as np
    from scipy.spatial.transform import Rotation

    from bright2.core.motion.geometry import base_to_arm

    state = backend.current()
    kin, tcp = backend.models[arm]
    neutral_base = base_to_arm(backend.xml, arm, state) @ kin.zero
    center_arm = (kin.zero @ np.r_[position_m, 1.0])[:3]
    up = kin.zero[:3, :3] @ np.asarray(opening_direction, dtype=float)
    up /= np.linalg.norm(up)
    forward = center_arm - up * np.dot(center_arm, up)
    forward /= np.linalg.norm(forward)
    left = np.cross(up, forward)
    left /= np.linalg.norm(left)
    grasp_rotation_arm = np.column_stack((forward, left, up)) @ tcp[:3, :3]

    def target(offset_m, rotation_arm):
        target_tcp_arm = np.eye(4)
        target_tcp_arm[:3, :3] = rotation_arm
        target_tcp_arm[:3, 3] = center_arm + offset_m * forward
        target_tcp_neutral = np.linalg.inv(kin.zero) @ target_tcp_arm
        return target_tcp_neutral

    entry = target(-0.010, grasp_rotation_arm)
    above_entry = entry.copy()
    # Raise along base_link +Z, expressed in the arm-neutral target frame.
    above_entry[:3, 3] += neutral_base[:3, :3].T @ np.array([0.0, 0.0, 0.020])
    closing = target(0.020, grasp_rotation_arm)
    def motion_input(pose):
        return {
            "arm": arm,
            "frame": arm + "_neutral",
            "position_m": pose[:3, 3].tolist(),
            "quaternion_xyzw": Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
        }

    return {
        "above_entry": motion_input(above_entry),
        "entry": motion_input(entry),
        "closing": motion_input(closing),
        "forward_arm": forward.tolist(),
    }


def plan_native_targets(controller, request_id, arm, targets):
    import uuid

    import numpy as np
    from rosidl_runtime_py.convert import message_to_ordereddict
    from scipy.spatial.transform import Rotation

    from bright2.contracts import atomic_json, result
    from bright2.core.motion.geometry import base_to_arm
    from bright2.core.motion.shake_setup import plan_segments

    backend = controller.backend
    backend.check_calibration()
    backend.select_arm(arm)
    start = backend.current()
    gripper_start = backend.gripper.state()
    backend.check_calibrated_body(start)
    backend.base_arm = base_to_arm(backend.xml, arm, start)
    kin, _ = backend.models[arm]
    neutral_base = backend.base_arm @ kin.zero
    segments = []
    for target, linear in targets:
        pose = np.eye(4)
        pose[:3, 3] = target["position_m"]
        pose[:3, :3] = Rotation.from_quat(target["quaternion_xyzw"]).as_matrix()
        segments.append((neutral_base @ pose, linear))
    trajectory, goal, end, summary = plan_segments(
        backend.robot,
        backend.models,
        backend.base_arm,
        start,
        arm,
        segments,
    )
    summary.update(
        arm=arm,
        frame=arm + "_neutral",
        kind="absolute_target",
        gripper_feedback_at_plan=gripper_start,
        timing_policy="case3_native_stage_timing",
    )
    artifact = "plans/" + uuid.uuid4().hex + ".json"
    atomic_json(
        backend.work / artifact,
        {
            "capability": "case4_part.plan_native_targets",
            "summary": summary,
            "trajectory": message_to_ordereddict(trajectory),
            "start": start,
            "goal": goal,
            "calibration_id": backend.calibration_id,
            "robot_model_id": backend.model_id,
            "joint_limits_id": backend.limits_id,
        },
    )
    plan = {
        "kind": "motion.plan_linear",
        "arm": arm,
        "trajectory": trajectory,
        "start": start,
        "goal": goal,
        "end": end,
        "summary": summary,
        "gripper_start": gripper_start["position_rad"],
        "artifact": artifact,
    }
    controller.engine.plans.clear()
    plan_id = controller.engine.plans.issue(plan, controller.engine.revision)
    planned = result(
        {"request_id": request_id, "capability": "case4_part.plan_native_targets"},
        "planned",
        data={"plan_id": plan_id, "summary": summary, "artifact": artifact},
        checks={"planning": "passed", "task": "unknown"},
    )
    atomic_json(backend.work / "requests" / (request_id + ".json"), planned)
    return planned


def plan_native_joint_goal(controller, request_id, arm, joint_target):
    import uuid

    from rosidl_runtime_py.convert import message_to_ordereddict

    from bright2.contracts import atomic_json, result
    from bright2.core.motion.geometry import base_to_arm
    from bright2.core.motion.shake_setup import plan_joint_goal

    backend = controller.backend
    backend.check_calibration()
    backend.select_arm(arm)
    start = backend.current()
    gripper_start = backend.gripper.state()
    backend.check_calibrated_body(start)
    backend.base_arm = base_to_arm(backend.xml, arm, start)
    kin, tcp = backend.models[arm]
    goal = dict(zip(kin.names, joint_target))
    trajectory, goal, end, summary = plan_joint_goal(
        backend.robot,
        backend.models,
        backend.base_arm,
        start,
        arm,
        goal,
    )
    summary.update(
        start_tcp_base=(backend.base_arm @ kin.fk([start[name] for name in kin.names]) @ tcp).tolist(),
        gripper_feedback_at_plan=gripper_start,
        timing_policy="case3_native_stage_timing",
    )
    artifact = "plans/" + uuid.uuid4().hex + ".json"
    atomic_json(
        backend.work / artifact,
        {
            "capability": "case4_part.plan_return_pose",
            "summary": summary,
            "trajectory": message_to_ordereddict(trajectory),
            "start": start,
            "goal": goal,
            "calibration_id": backend.calibration_id,
            "robot_model_id": backend.model_id,
            "joint_limits_id": backend.limits_id,
        },
    )
    plan = {
        "kind": "motion.plan_linear",
        "arm": arm,
        "trajectory": trajectory,
        "start": start,
        "goal": goal,
        "end": end,
        "summary": summary,
        "gripper_start": gripper_start["position_rad"],
        "artifact": artifact,
    }
    controller.engine.plans.clear()
    plan_id = controller.engine.plans.issue(plan, controller.engine.revision)
    planned = result(
        {"request_id": request_id, "capability": "case4_part.plan_return_pose"},
        "planned",
        data={"plan_id": plan_id, "summary": summary, "artifact": artifact},
        checks={"planning": "passed", "task": "unknown"},
    )
    atomic_json(backend.work / "requests" / (request_id + ".json"), planned)
    return planned


def execute_case(work, job, cancelled, host, publish):
    import numpy as np

    from atomic.common import StepFailed, execute_plan, plan_linear
    from atomic.grasp_cup.actions import locate_cup, set_gripper
    from atomic.release_and_home.__main__ import release_and_home
    from bright2.adapters.ex001.context import RosBackend
    from bright2.contracts import CapabilityError, failure, result
    from bright2.core.motion.cover import HALF_HEIGHT
    from bright2.core.motion.geometry import base_to_arm
    from bright2.execution.foreground import StageController

    request = {"request_id": job["operation"], "capability": "case4_part"}
    backend = None
    reply = None
    try:
        backend = RosBackend(work, cancelled, verify_commands=True, require_idle=False)
    except Exception as exc:
        return failure(request, CapabilityError("CASE_START_FAILED", str(exc)))

    try:
        operation = job["operation"]
        backend.use_stage_timing(debug_speed=job.get("debug_speed", False))
        controller = StageController(backend, job, host, publish)
        prepare_task_mode(controller)
        arm, cup = select_task_arm(controller, job)
        frame = arm + "_neutral"

        if cup is None:
            report_action(controller, "定位杯口朝上的杯子", "张开夹爪")
            cup = locate_cup(controller, operation + "-cup")["data"]
        matrix = cup["object_frames"][frame]["matrix"]
        model_origin = np.asarray([row[3] for row in matrix[:3]], dtype=float)
        cup_center = np.asarray(cup["cup_geometry_frames"][frame]["position_m"], dtype=float)
        cup_opening = np.asarray(cup["cup_geometry_frames"][frame]["opening_direction"], dtype=float)
        cup_opening /= np.linalg.norm(cup_opening)
        calibration_id = cup["calibration_id"]
        origin_offset_m = float(cup["cup_origin_offset_from_base_m"])
        side_grasp_lift_m = HALF_HEIGHT - origin_offset_m
        grasp_reference = cup_center + side_grasp_lift_m * cup_opening
        grasp_reference_offset_m = origin_offset_m + float(
            np.dot(grasp_reference - model_origin, cup_opening)
        )

        state = backend.current()
        kin, tcp = backend.models[arm]
        neutral_base = base_to_arm(backend.xml, arm, state) @ kin.zero
        opening_base = neutral_base[:3, :3] @ cup_opening
        if opening_base[2] <= 0.0:
            raise CapabilityError("CUP_NOT_MOUTH_UP", "定位到的杯子杯口方向不朝上")
        cup_closed_base = model_origin - origin_offset_m * cup_opening
        table_z = float((neutral_base @ np.r_[cup_closed_base, 1.0])[2])

        controller.grasp_origin_offset_m = grasp_reference_offset_m
        report_action(controller, "张开夹爪", "计算水平侧向夹取位姿")
        set_gripper(controller, operation + "-open", arm, "open", execute=True)

        grasp = horizontal_grasp_targets(
            backend,
            arm,
            grasp_reference.tolist(),
            cup_opening.tolist(),
        )
        controller.tcp_to_side_grasp = None

        report_action(controller, "移到抓取入口上方 20 mm，再下降并前进到夹取位置", "闭爪夹住杯子")
        grasp_plan = plan_native_targets(
            controller,
            operation + "-grasp-plan",
            arm,
            [
                (grasp["above_entry"], False),
                (grasp["entry"], True),
                (grasp["closing"], True),
            ],
        )["data"]
        grasp_motion = execute_plan(
            controller,
            operation + "-grasp",
            grasp_plan["plan_id"],
            execute=True,
        )
        closed = set_gripper(controller, operation + "-close", arm, "close", execute=True)
        backend.grasp_origin_offset_m = controller.grasp_origin_offset_m
        backend.tcp_to_side_grasp = controller.tcp_to_side_grasp
        backend.held_close_position = closed["data"]["feedback"]["position_rad"]

        report_action(controller, "垂直抬高杯子脱离桌面", "移动到翻转工作位")
        lift_plan = plan_linear(
            controller,
            operation + "-lift-plan",
            arm,
            calibration_id,
            [0.0, 0.0, job["lift_height_m"]],
        )["data"]
        lift_motion = execute_plan(
            controller,
            operation + "-lift",
            lift_plan["plan_id"],
            execute=True,
        )

        staging = staging_target(backend, arm)
        staging_plan = plan_native_targets(
            controller,
            operation + "-staging-plan",
            arm,
            [(staging, True)],
        )["data"]
        staging_motion = execute_plan(
            controller,
            operation + "-staging",
            staging_plan["plan_id"],
            execute=True,
        )

        return_target = select_return_target(
            backend,
            arm,
            opening_base,
        )
        report_action(
            controller,
            f"在工作位翻转杯子 {return_target['selected_angle_deg']:.1f}°",
            "沿 base_link -Z 下降 30 mm",
        )
        return_plan = plan_native_joint_goal(
            controller,
            operation + "-return-plan",
            arm,
            return_target["joint_target_rad"],
        )["data"]
        return_motion = execute_plan(
            controller,
            operation + "-return",
            return_plan["plan_id"],
            execute=True,
        )

        return_state = backend.current()
        return_base = base_to_arm(backend.xml, arm, return_state)
        return_link6 = return_base @ kin.fk([return_state[name] for name in kin.names])
        return_tcp = return_link6 @ tcp
        return_opening = return_link6[:3, 2]
        return_forward = return_link6[:3, 0]
        return_target["selected_angle_deg"] = math.degrees(math.acos(float(np.clip(
            opening_base / np.linalg.norm(opening_base) @ return_opening,
            -1.0,
            1.0,
        ))))
        return_target["axis_down_error_deg"] = math.degrees(math.acos(float(np.clip(
            return_opening @ np.array([0.0, 0.0, -1.0]),
            -1.0,
            1.0,
        ))))
        return_target["full_flip_reachable"] = return_target["selected_angle_deg"] >= 179.0
        lower_distance_m = 0.03
        lower_plan = plan_linear(
            controller,
            operation + "-lower-plan",
            arm,
            calibration_id,
            [0.0, 0.0, -lower_distance_m],
        )["data"]
        lower_motion = execute_plan(
            controller,
            operation + "-lower",
            lower_plan["plan_id"],
            execute=True,
        )

        report_action(controller, "下降 30 mm", "张爪释放并回到 home")
        finished = release_and_home(controller, operation + "-finish", arm)
        reply = result(
            request,
            "succeeded",
            executed=True,
            checks={
                "cup_localization": "mouth_up",
                "cup_grasp": "horizontal_side",
                "lift": "motion_completed",
                "staging": "motion_completed",
                "return_and_flip": "motion_completed",
                "lower": "motion_completed",
                "release": "open_reached",
                "home": "motion_completed",
                "task": "case4_part_completed",
            },
            data={
                "case": "4_part",
                "operation_id": operation,
                "arm": arm,
                "calibration_id": calibration_id,
                "cup_observation_id": cup["observation_id"],
                "cup_opening_direction_base": opening_base.tolist(),
                "cup_origin_offset_from_base_m": origin_offset_m,
                "side_grasp_lift_m": side_grasp_lift_m,
                "grasp_reference_offset_from_base_m": grasp_reference_offset_m,
                "cup_height_m": job["cup_height_m"],
                "cup_radius_m": job["cup_radius_m"],
                "lift_height_m": job["lift_height_m"],
                "staging_tcp_target_base": staging["target_tcp_base"],
                "table_z_m": table_z,
                "requested_flip_angle_deg": return_target["requested_angle_deg"],
                "selected_flip_angle_deg": return_target["selected_angle_deg"],
                "axis_down_error_deg": return_target["axis_down_error_deg"],
                "full_flip_reachable": return_target["full_flip_reachable"],
                "return_tcp_target_base": return_target["target_tcp_base"],
                "cup_opening_direction_after_return_base": return_opening.tolist(),
                "lower_distance_m": lower_distance_m,
                "grasp_mode": "horizontal_side_opening_aligned",
                "grasp_forward_arm": grasp["forward_arm"],
                "gripper_status_after_grasp": closed["data"]["gripper_status"],
                "gripper_status_after_release": finished["gripper_status"],
                "grasp_feedback": grasp_motion["data"].get("feedback"),
                "lift_feedback": lift_motion["data"].get("feedback"),
                "staging_feedback": staging_motion["data"].get("feedback"),
                "return_feedback": return_motion["data"].get("feedback"),
                "lower_feedback": lower_motion["data"].get("feedback"),
                "home_feedback": finished["home"].get("feedback"),
            },
        )
    except StepFailed as exc:
        failed = exc.reply
        error = failed.get("error") or {
            "code": "CASE_STEP_FAILED",
            "message": f"子步骤状态为 {failed.get('status')}",
        }
        reply = failure(
            request,
            CapabilityError(
                error.get("code", "CASE_STEP_FAILED"),
                error.get("message", "Case 4 临时脚本子步骤失败"),
                status=failed.get("status", "failed"),
                data={"failed_step": failed},
            ),
            executed=failed.get("executed"),
        )
    except CapabilityError as exc:
        reply = failure(request, exc)
    except Exception as exc:
        reply = failure(
            request,
            CapabilityError("CASE_FAILED", str(exc), status="unknown"),
            executed=None,
        )
    finally:
        try:
            stopped = backend.stop()
        except Exception as exc:
            if reply is None or reply.get("status") == "succeeded":
                reply = failure(
                    request,
                    CapabilityError("CASE_STOP_UNCONFIRMED", str(exc), status="unknown"),
                    executed=None,
                )
        finally:
            backend.robot.close()
    return reply


def run_container():
    from bright2.contracts import Cancelled, CapabilityError, dumps, failure, loads

    job = loads(Path("job.json").read_bytes())
    work = Path("../run").resolve()
    os.umask(0o077)
    wire = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)
    cancelled = threading.Event()
    replies = queue.SimpleQueue()

    def read_host():
        try:
            with os.fdopen(os.dup(0), "rb") as stream:
                for line in stream:
                    replies.put(loads(line))
        finally:
            cancelled.set()
            replies.put(None)

    def host(event, *, monitor=None, **data):
        wire.write(dumps({"event": event, **data}) + "\n")
        while not cancelled.is_set():
            try:
                response = replies.get() if monitor is None else replies.get_nowait()
            except queue.Empty:
                monitor.tick(cache_state=False)
                continue
            if response is None:
                break
            if "error" in response:
                raise CapabilityError(**response["error"])
            return response["data"]
        raise Cancelled("终端连接已关闭")

    def cancel(*_):
        cancelled.set()
        replies.put(None)

    for item in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(item, cancel)
    threading.Thread(target=read_host, daemon=True).start()

    request = {"request_id": job["operation"], "capability": "case4_part"}
    try:
        def publish(update):
            wire.write(dumps({"event": "progress", "update": update}) + "\n")

        reply = execute_case(work, job, cancelled, host, publish)
    except Exception as exc:
        if isinstance(exc, CapabilityError):
            reply = failure(request, exc)
        else:
            reply = failure(
                request,
                CapabilityError("CASE_FAILED", str(exc), status="unknown"),
                executed=None,
            )
    wire.write(dumps({"event": "result", "reply": reply}) + "\n")


def main(argv=None):
    args = checked_arguments(argv)
    if args.container:
        run_container()
        return 0

    from bright2.contracts import CapabilityError, dumps, failure

    request = {"request_id": args.operation_id, "capability": "case4_part"}
    directory = None
    try:
        reply, directory = run_host(args)
    except KeyboardInterrupt:
        reply = failure(
            request,
            CapabilityError(
                "CLIENT_INTERRUPTED",
                "终端已中断，请按操作记录核对最后一步和机器人现场",
                status="unknown",
            ),
            executed=None,
        )
    except CapabilityError as exc:
        reply = failure(request, exc, executed=None if exc.status == "unknown" else False)
    except (OSError, RuntimeError) as exc:
        reply = failure(
            request,
            CapabilityError("CASE_IO_FAILED", str(exc), status="unknown"),
            executed=None,
        )
    if directory is not None:
        reply["data"].setdefault("record_directory", str(directory))
    print(dumps(reply))
    return {
        "succeeded": 0,
        "rejected": 2,
        "unknown": 3,
    }.get(reply["status"], 1)


if __name__ == "__main__":
    raise SystemExit(main())
