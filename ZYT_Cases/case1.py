#!/usr/bin/env python3
"""Case 1: cover, settle and regrasp, reveal the die, then return the cup to its start."""

import argparse
from itertools import count
import json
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

if not IN_CONTAINER:
    sys.path.insert(0, str(HARNESS_ROOT / "src"))
    sys.path.insert(0, str(HARNESS_ROOT))


class CaseCompleted(Exception):
    def __init__(self, reply):
        super().__init__(reply.get("status"))
        self.reply = reply


def parser():
    command = argparse.ArgumentParser(description=__doc__)
    command.add_argument("operation_id", nargs="?", help="本次运行的唯一操作 ID")
    command.add_argument("arm", nargs="?", choices=("auto", "left", "right"), help="auto 按骰盅位置选臂，或指定 left/right")
    command.add_argument("--execute", action="store_true", help="授权本次脚本执行真机动作")
    command.add_argument("--debug", action="store_true", help="使用 harness 的单次调试限速")
    command.add_argument(
        "--lift-height-m",
        type=float,
        default=0.10,
        help="罩骰搬运、展示及放盅后空手撤离的抬升距离，默认 0.10 m",
    )
    command.add_argument(
        "--lateral-m",
        type=float,
        default=0.10,
        help="展示时向持盅臂一侧移动的距离，默认 0.10 m；负数反向",
    )
    command.add_argument(
        "--tilt-deg",
        type=float,
        default=45.0,
        help="展示时与上抬、侧移同步完成的侧倾角度，默认 45°",
    )
    command.add_argument(
        "--resume-from",
        help="使用原 Case 1 的抓取位姿，从当前位置执行返回原位",
    )
    command.add_argument("--container", action="store_true", help=argparse.SUPPRESS)
    return command


def checked_arguments(argv=None):
    args = parser().parse_args(argv)
    if args.container:
        return args
    if not args.execute:
        parser().error("真机 Case 1 必须显式传入 --execute")
    if args.operation_id is None:
        args.operation_id = "case1-" + uuid.uuid4().hex
    if args.arm is None:
        if not sys.stdin.isatty():
            parser().error("非交互调用必须指定 left 或 right")
        args.arm = input("使用哪一侧机械臂？输入 auto、left 或 right：").strip()
        if args.arm not in ("auto", "left", "right"):
            parser().error("机械臂必须是 auto、left 或 right")
    from bright2.contracts import identifier

    identifier(args.operation_id)
    if args.resume_from is not None:
        identifier(args.resume_from)
        if args.resume_from == args.operation_id:
            parser().error("恢复运行必须使用新的操作 ID")
    return args


def load_grasp_geometry(source_operation, *, side_grasp=False):
    """Read geometry from the requested run, independently of held-arm.json."""
    from bright2.contracts import loads

    requests = HARNESS_ROOT / ".build/stages" / source_operation / "requests"
    cup_path = requests / f"{source_operation}-cup.json"
    cup = loads(cup_path.read_bytes()).get("data", {}) if cup_path.is_file() else {}
    suffix = "shake-regrasp-plan" if side_grasp else "grasp-plan"
    plan_path = requests / f"{source_operation}-{suffix}.json"
    plan = loads(plan_path.read_bytes()) if plan_path.is_file() else {}
    summary = plan.get("data", {}).get("summary", {})
    return {
        "grasp_origin_offset_m": cup.get("cup_origin_offset_from_base_m"),
        "tcp_to_side_grasp": summary.get("tcp_to_side_grasp"),
    }


def load_resume_record(source_operation, arm):
    from bright2.contracts import CapabilityError, loads

    source = HARNESS_ROOT / ".build/stages" / source_operation
    grasp_path = source / "requests" / f"{source_operation}-grasp-plan.json"
    if not grasp_path.is_file():
        raise CapabilityError("RESUME_RECORD_MISSING", "恢复所需的原抓取位姿记录缺失")
    source_calibration = source / "solution.json"
    current_calibration = HARNESS_ROOT / "calibration/urdf-fixed.json"
    if not source_calibration.is_file() or source_calibration.read_bytes() != current_calibration.read_bytes():
        raise CapabilityError("RESUME_CALIBRATION_CHANGED", "原 Case 1 与当前标定不一致")
    grasp = loads(grasp_path.read_bytes())
    original_tcp = grasp.get("data", {}).get("summary", {}).get("target_tcp_base")
    if original_tcp is None:
        raise CapabilityError("RESUME_GEOMETRY_MISSING", "原记录缺少返回位姿")
    geometry = load_grasp_geometry(source_operation)
    return_path = source / "case1-return.json"
    return_geometry = loads(return_path.read_bytes()) if return_path.is_file() else {}
    geometry.update({key: return_geometry[key] for key in
                     ("grasp_origin_offset_m", "tcp_to_side_grasp") if key in return_geometry})
    close_path = source / "requests" / f"{source_operation}-settle-close.json"
    if not close_path.is_file():
        close_path = source / "requests" / f"{source_operation}-close.json"
    close = loads(close_path.read_bytes()) if close_path.is_file() else {}

    # Resume only the return. Use the pre-display orientation as the return
    # target, combining restoration with translation rather than rotating here.
    requests = source / "requests"
    reveal_path = requests / f"{source_operation}-display-reveal-plan.json"
    lift_path = requests / f"{source_operation}-display-lift.json"
    lift = loads(lift_path.read_bytes()) if lift_path.is_file() else {}
    restore_pose = None
    if reveal_path.is_file():
        # A missing terminal reply can also mean that display motion started.
        if not lift or lift.get("executed") is not False:
            reveal = loads(reveal_path.read_bytes())
            restore_pose = reveal.get("data", {}).get("summary", {}).get("restore_tcp_base")
    return {
        "source_operation": source_operation,
        "original_tcp_base": original_tcp,
        "held_close_position": (close.get("data", {}).get("feedback") or {}).get("position_rad"),
        **geometry,
        "original_cup_center_base_m": return_geometry.get("original_cup_center_base_m"),
        "display_restore_tcp_base": restore_pose,
    }


def run_host(args):
    from bright2 import PACKAGE_DIR
    from bright2.adapters.docker import run
    from bright2.adapters.posebridge.settings import DEFAULT_PATH
    from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
    from bright2.adapters.posebridge.settings import load_posebridge_settings
    from bright2.agent.client import CONTAINER, LIMITS_CONTAINER, LIMITS_PATH
    from bright2.agent.foreground import record_progress, terminal_signals
    from bright2.contracts import CapabilityError, atomic_json, dumps, loads

    args.arm = resume_arm(args.arm, args.resume_from)
    resume = load_resume_record(args.resume_from, args.arm) if args.resume_from else None
    directory = HARNESS_ROOT / ".build/stages" / args.operation_id
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None

    settings = load_posebridge_settings(DEFAULT_PATH) if DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    remote = run([
        "docker", "exec", CONTAINER, "mktemp", "-d", "/tmp/zyt-case1-XXXXXXXX",
    ]).stdout.decode().strip()
    if not re.fullmatch(r"/tmp/zyt-case1-[A-Za-z0-9]+", remote):
        raise RuntimeError("机器人容器返回了非预期的临时目录")

    owner = Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19]
    job = {
        "task": "case1",
        "operation": args.operation_id,
        "arm": args.arm,
        "execute": True,
        "debug_speed": args.debug,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "settings": settings,
        "resume": resume,
    }
    atomic_json(directory / "run.json", {
        "case": 1,
        "operation_id": args.operation_id,
        "arm": args.arm,
        "remote": remote,
        "debug_speed": args.debug,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "resume_from": args.resume_from,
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
        shutil.copyfile(SCRIPT_PATH, bundle / "case1.py")
        shutil.copyfile(HARNESS_ROOT / "calibration/urdf-fixed.json", inputs / "solution.json")
        (inputs / "joint_limits.yaml").write_bytes(
            run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
        )
        run(["docker", "cp", "-a", str(bundle), f"{CONTAINER}:{remote}/"])

    shell = (
        'source /opt/xr/setup.bash >&2 && cd "$1" && mkdir run '
        '&& cp package/inputs/* run/ && cd package '
        '&& export PYTHONPATH="$PWD:${PYTHONPATH:-}" '
        '&& exec python3 -u case1.py --container'
    )
    command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "case1", remote]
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
        raise RuntimeError(f"Case 1 前台 ROS 程序退出（{code}），运行记录在 {directory}")
    return reply, directory


def resume_arm(arm, source_operation):
    """A continuation retains the arm already chosen for its original run."""
    if arm != "auto" or source_operation is None:
        return arm
    from bright2.contracts import loads

    record = HARNESS_ROOT / ".build/stages" / source_operation / "run.json"
    return loads(record.read_bytes())["arm"]


def host_io(event, directory, remote, settings):
    from bright2.agent.foreground import host_io as harness_host_io
    from bright2.contracts import atomic_json, loads

    if event["event"] != "case.select_arm":
        return harness_host_io(event, directory, remote, settings)
    record = loads((directory / "run.json").read_bytes())
    record.update(arm=event["arm"], arm_selection=event["selection"])
    atomic_json(directory / "run.json", record)
    return event["selection"]


def prepare_task_mode(controller):
    """Prepare control and raise both arms before a fresh Case's observations."""
    from bright2.adapters.ex001.vendor import load_vendor
    from bright2.contracts import atomic_json
    from bright2.core.motion.constants import ARM_NAMES

    backend = controller.backend
    robot = backend.robot
    previous_mode = None if robot.mode is None else int(robot.mode.mode)
    next_action = "定位骰盅并自动选臂" if controller.job["arm"] == "auto" else "准备任务"
    print(f"[{controller.job['operation']}] 准备控制模式：mode {previous_mode} → mode 1（空闲）。",
          file=sys.stderr, flush=True)
    if controller.publish:
        controller.publish({
            "step": "case.prepare_mode", "phase": "running",
            "request": controller.job["operation"],
            "current_action": "停止推理和遥操作转发，切换到空闲模式",
            "next_action": next_action,
            "details": {"from_mode": previous_mode, "to_mode": 1},
        })

    vendor = load_vendor()
    # From the first control request onward, existing Case cleanup owns the mode.
    backend.enabled = True
    robot.stop_external_control(vendor)
    robot.idle()
    if controller.publish:
        controller.publish({
            "step": "case.prepare_mode", "phase": "completed",
            "request": controller.job["operation"],
            "current_action": "空闲模式切换命令已完成", "next_action": next_action,
            "details": {"from_mode": previous_mode, "to_mode": 1, "ready": None if robot.mode is None else bool(robot.mode.ready)},
        })
    print(f"[{controller.job['operation']}] mode 1 切换命令已完成，动作执行器将按需切换运动模式。",
          file=sys.stderr, flush=True)

    # Continuations preserve the current grasp/display pose. Only a new Case
    # (including each fresh Case 4 phase) performs the pre-observation motion.
    if any(controller.job.get(key) is not None for key in ("resume", "read_current", "recovery")):
        return

    from go_up_home import move_arms_up

    report_action(controller, "双臂移到 Home 上方 30 cm，避开观测视野", "开始拍照定位")
    record = {"script": "tools/go_up_home.py", "status": "running", "arm": "both"}
    record_path = backend.work / "case-up-home.json"
    atomic_json(record_path, record)
    try:
        record.update(move_arms_up(backend, "both", execute=True))
        record["stop"] = backend.stop()
        # select_arm is a no-op when the chosen arm is already selected. Refresh
        # the other arm's hold from the new pose even in that case.
        state = backend.current()
        robot.stationary_arm_hold = {
            name: state[name] for name in ARM_NAMES
            if not name.startswith(backend.selected_arm + "_")
        }
        backend.refresh_state()
    except Exception as exc:
        record.update(status="unknown", error=str(exc))
        atomic_json(record_path, record)
        raise
    atomic_json(record_path, record)
    report_action(controller, "观测前双臂上抬完成", next_action, pre_observation_home=record)


def select_task_arm(controller, job, *, cup=None, operation=None):
    """Choose the nearer real arm base from a fresh cup-center observation."""
    import numpy as np

    from atomic.grasp_cup.actions import locate_cup

    backend = controller.backend
    arm = job["arm"]
    if arm == "auto":
        report_action(controller, "定位骰盅以选择机械臂", "选择离骰盅较近的机械臂")
        if cup is None:
            cup = locate_cup(controller, (operation or job["operation"]) + "-select-cup")["data"]
        centers = {}
        distances = {}
        for side in ("left", "right"):
            center = cup["cup_geometry_frames"][side + "_neutral"]["position_m"]
            # neutral is the zero-joint end frame; kin.zero maps it to the arm base.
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
        print(f"[{job['operation']}] 骰盅距左基座 {distances['left']:.3f} m、"
              f"距右基座 {distances['right']:.3f} m，选择{label}。", file=sys.stderr, flush=True)
        report_action(controller, f"已自动选择{label}", "定位白骰",
                      selected_arm=arm, arm_selection=selection)
    backend.select_arm(arm)
    return arm


def report_action(controller, current_action, next_action, **progress):
    """Publish the chosen flow without changing motion or branching decisions."""
    if controller.publish:
        controller.publish({
            "step": "case.action",
            "phase": "running",
            "current_action": current_action,
            "next_action": next_action,
            **progress,
        })


def current_tcp_position(backend, arm):
    import numpy as np

    state = backend.current()
    kinematics, tcp = backend.models[arm]
    pose = backend.base_arm @ kinematics.fk([state[name] for name in kinematics.names]) @ tcp
    return np.asarray(pose[:3, 3], dtype=float)


def current_cup_center(backend, arm):
    import numpy as np

    from bright2.core.motion import cover

    state = backend.current()
    kin, tcp = backend.models[arm]
    pose = backend.base_arm @ kin.fk([state[name] for name in kin.names]) @ tcp
    grasp = backend.tcp_to_side_grasp
    to_side = np.eye(4) if grasp is None else np.asarray(grasp)
    origin = backend.grasp_origin_offset_m
    offset = 0. if origin is None else cover.HALF_HEIGHT - origin
    return cover.cup_geometry(pose @ to_side, tcp[:3, :3], offset)[0]


def move_to_position(controller, backend, operation, arm, calibration_id, target, *,
                     interpolate_cartesian=True, cup_center_target=False):
    import numpy as np

    from atomic.common import StepFailed, call, execute_plan, plan_linear

    target = np.asarray(target, dtype=float)
    target_field = "target_cup_center_base_m" if cup_center_target else "target_tcp_base_m"
    for retry in count():
        request = operation if retry == 0 else f"{operation}-retry{retry}"
        try:
            current = current_cup_center(backend, arm) if cup_center_target else current_tcp_position(backend, arm)
            delta = target - current
            if np.array_equal(target, current):
                return {
                    "skipped": True,
                    target_field: target.tolist(),
                    "feedback_retry_count": retry,
                }
            if cup_center_target:
                planned = call(controller, request + "-plan", "motion.plan_replace_cup", {
                    "arm": arm, "target_cup_center_base_m": target.tolist(),
                })["data"]
            else:
                planned = plan_linear(
                    controller,
                    request + "-plan",
                    arm,
                    calibration_id,
                    delta.tolist(),
                    interpolate_cartesian=interpolate_cartesian,
                )["data"]
            executed = execute_plan(controller, request, planned["plan_id"], execute=True)
            return {
                "skipped": False,
                target_field: target.tolist(),
                "feedback_retry_count": retry,
                "feedback": executed["data"].get("feedback"),
            }
        except StepFailed as exc:
            error = exc.reply.get("error") or {}
            stale = (
                exc.reply.get("status") == "rejected"
                and exc.reply.get("executed") is False
                and error.get("code") == "CHECK_FAILED"
                and "stale joint state" in error.get("message", "")
            )
            if not stale:
                raise
            # The rejected request is known not to have executed. Consume a new
            # joint sample, then make a fresh plan for the same absolute target.
            backend.current()


def return_cup(controller, backend, job, original_tcp, calibration_id, *,
               original_cup_center=None, interpolate_cartesian=True, return_from_display=False,
               free_cup_axis=False):
    import numpy as np

    from atomic.common import call, execute_plan
    from atomic.grasp_cup.actions import set_gripper
    from atomic.reveal_and_read_dice.lift_cup import replace_cup
    from bright2.adapters.ex001.coupled_shake import check_gripper
    from bright2.contracts import CapabilityError
    from bright2.core.motion import cover

    operation = job["operation"]
    arm = job["arm"]
    if check_gripper(backend) != "active":
        report_action(controller, "重新闭爪持盅",
                      "移回起始位置上方并同时摆正" if return_from_display else "抬起骰盅")
        resumed_close = set_gripper(
            controller,
            operation + "-return-resume-close",
            arm,
            "close",
            execute=True,
        )
        backend.held_close_position = resumed_close["data"]["feedback"]["position_rad"]
    reference_tcp = np.asarray(original_tcp, dtype=float)
    kinematics, tcp = backend.models[arm]
    state = backend.current()
    current_tcp = backend.base_arm @ kinematics.fk([state[name] for name in kinematics.names]) @ tcp
    to_side = np.eye(4) if backend.tcp_to_side_grasp is None else np.asarray(backend.tcp_to_side_grasp)
    center_offset = (0. if backend.grasp_origin_offset_m is None
                     else cover.HALF_HEIGHT - backend.grasp_origin_offset_m)
    original_center = (
        cover.cup_geometry(reference_tcp @ to_side, tcp[:3, :3], center_offset)[0]
        if original_cup_center is None else np.asarray(original_cup_center, dtype=float)
    )
    # Combine the pre-display orientation with the current rigid cup/TCP offset
    # to place the cup center at its original position after settling/regrasping.
    placement_tcp = (
        np.asarray(backend.revealed_cup["restore_tcp_base"], dtype=float).copy()
        if return_from_display else current_tcp.copy()
    )
    placement_center = cover.cup_geometry(placement_tcp @ to_side, tcp[:3, :3], center_offset)[0]
    placement_tcp[:3, 3] += original_center - placement_center
    if return_from_display:
        lifted = {"skipped": True, "reason": "direct_return_from_display"}
    else:
        raised_target = current_cup_center(backend, arm) if free_cup_axis else current_tcp_position(backend, arm)
        raised_target[2] += job["lift_height_m"]
        report_action(controller, "抬起骰盅", "平移回起始位置")
        lifted = move_to_position(
            controller,
            backend,
            operation + "-return-lift",
            arm,
            calibration_id,
            raised_target,
            interpolate_cartesian=interpolate_cartesian,
            cup_center_target=free_cup_axis,
        )

    translated_target = current_cup_center(backend, arm) if free_cup_axis else current_tcp_position(backend, arm)
    translated_target[:2] = original_center[:2] if free_cup_axis else placement_tcp[:2, 3]
    if return_from_display:
        report_action(controller, "移回起始位置上方并同时摆正", "下降放回骰盅")
        restored = replace_cup(
            controller, operation + "-return-translate", arm, execute=True,
            target_position_base_m=translated_target.tolist(),
        )
        translated = {
            "skipped": False,
            "target_tcp_base_m": translated_target.tolist(),
            "orientation_restored_during_return": True,
            "feedback": restored["data"].get("feedback"),
        }
        # Use the measured orientation after the combined return for the final
        # placement, just as the previous separate restoration did.
        state = backend.current()
        placement_tcp = backend.base_arm @ kinematics.fk([state[name] for name in kinematics.names]) @ tcp
        placement_center = cover.cup_geometry(placement_tcp @ to_side, tcp[:3, :3], center_offset)[0]
        placement_tcp[:3, 3] += original_center - placement_center
    else:
        report_action(controller, "平移回起始位置", "下降放回骰盅")
        translated = move_to_position(
            controller,
            backend,
            operation + "-return-translate",
            arm,
            calibration_id,
            translated_target,
            interpolate_cartesian=interpolate_cartesian,
            cup_center_target=free_cup_axis,
        )
    report_action(controller, "下降放回骰盅", "松爪释放骰盅")
    lowered = move_to_position(
        controller,
        backend,
        operation + "-return-lower",
        arm,
        calibration_id,
        original_center if free_cup_axis else placement_tcp[:3, 3],
        interpolate_cartesian=interpolate_cartesian,
        cup_center_target=free_cup_axis,
    )
    if free_cup_axis:
        state = backend.current()
        placement_tcp = backend.base_arm @ kinematics.fk([state[name] for name in kinematics.names]) @ tcp

    report_action(controller, "松爪释放骰盅", "空手撤离骰盅")
    opened = set_gripper(controller, operation + "-release", arm, "open", execute=True)
    retreat_target = current_tcp_position(backend, arm)
    retreat_target[2] += job["lift_height_m"]
    report_action(controller, "空手撤离骰盅", "闭合空夹爪")
    retreated = move_to_position(
        controller,
        backend,
        operation + "-return-retreat",
        arm,
        calibration_id,
        retreat_target,
        interpolate_cartesian=interpolate_cartesian,
    )
    report_action(controller, "闭合空夹爪", "规划回零")
    home_closed = set_gripper(
        controller,
        operation + "-home-close",
        arm,
        "close",
        execute=True,
    )
    home_gripper_status = home_closed["data"].get("gripper_status")
    # A close command conservatively creates a held-load record. Here the cup
    # was already released and the empty gripper retreated before closing, so
    # clear that temporary record before declaring the load empty for home.
    controller.host("release", monitor=backend)
    backend.load_may_be_held = False
    backend.held_close_position = None
    report_action(controller, "规划回零", "空手回零")
    home_plan = call(
        controller,
        operation + "-home-plan",
        "motion.plan_home",
        {"load": "empty"},
    )["data"]
    report_action(controller, "空手回零", None)
    home = execute_plan(
        controller,
        operation + "-home-execute",
        home_plan["plan_id"],
        execute=True,
    )
    if home["data"].get("motion_complete") is not True:
        raise ValueError("未收到回零完成反馈，请按原请求 ID 查询状态。")
    return {
        "return_tcp_target_base": placement_tcp.tolist(),
        "return_cup_center_base_m": original_center.tolist(),
        "return_orientation_policy": "free_cup_axis" if free_cup_axis else "fixed_tcp_orientation",
        "return_interpolate_cartesian": interpolate_cartesian,
        "gripper_status_after_release": opened["data"]["gripper_status"],
        "gripper_status_before_home": home_gripper_status,
        "home": home["data"],
        "return_motion": {
            "lift": lifted,
            "translate": translated,
            "lower": lowered,
            "retreat": retreated,
        },
    }


def execute_case(work, job, cancelled, host, publish):
    import numpy as np

    from atomic.common import StepFailed, execute_plan
    from atomic.cover_dice.actions import plan_cover
    from atomic.grasp_cup.actions import locate_cup, locate_die, plan_grasp, set_gripper
    from atomic.replace_cup.actions import settle_and_regrasp
    from atomic.reveal_and_read_dice.lift_cup import lift_cup
    from bright2.adapters.ex001.context import RosBackend
    from bright2.contracts import CapabilityError, atomic_json, failure, result, validate, ID, POINT
    from bright2.core.motion import cover
    from bright2.execution.foreground import StageController

    request = {"request_id": job["operation"], "capability": "case1"}
    backend = None
    reply = None
    resume = job.get("resume")
    try:
        backend = RosBackend(work, cancelled, verify_commands=True, require_idle=False)
    except Exception as exc:
        return failure(request, CapabilityError("CASE_START_FAILED", str(exc)))

    try:
        operation = job["operation"]
        backend.use_stage_timing(debug_speed=job.get("debug_speed", False))
        controller = StageController(backend, job, host, publish)
        prepare_task_mode(controller)
        arm = select_task_arm(controller, job)
        frame = arm + "_neutral"
        report_action(controller, "准备任务", None, dice_value=None, cumulative_total=None)

        if resume is not None:
            backend.load_may_be_held = True
            backend.held_close_position = resume["held_close_position"]
            backend.grasp_origin_offset_m = resume.get("grasp_origin_offset_m")
            backend.tcp_to_side_grasp = resume.get("tcp_to_side_grasp")
            controller.grasp_origin_offset_m = backend.grasp_origin_offset_m
            controller.tcp_to_side_grasp = backend.tcp_to_side_grasp
            return_from_display = resume.get("display_restore_tcp_base") is not None
            if return_from_display:
                backend.revealed_cup = {
                    "arm": arm,
                    "restore_tcp_base": resume["display_restore_tcp_base"],
                }
            returned = return_cup(
                controller,
                backend,
                job,
                resume["original_tcp_base"],
                backend.calibration_id,
                original_cup_center=resume.get("original_cup_center_base_m"),
                interpolate_cartesian=False,
                return_from_display=return_from_display,
            )
            reply = result(
                request,
                "succeeded",
                executed=True,
                checks={
                    "vertical_lift": "skipped" if return_from_display else "motion_completed",
                    "cup_orientation_restore": "completed_during_return" if return_from_display else "not_requested",
                    "cup_return": "motion_completed",
                    "cup_release": "open_reached",
                    "home_gripper": returned["gripper_status_before_home"],
                    "home": "motion_completed",
                    "task": "case1_completed_from_resume",
                },
                data={
                    "case": 1,
                    "operation_id": operation,
                    "arm": arm,
                    "calibration_id": backend.calibration_id,
                    "resumed_from": resume["source_operation"],
                    "lift_height_m": job["lift_height_m"],
                    "display_orientation_restore_feedback": (
                        returned["return_motion"]["translate"].get("feedback") if return_from_display else None
                    ),
                    **returned,
                },
            )
            raise CaseCompleted(reply)

        report_action(controller, "定位白骰", "定位骰盅")
        die = locate_die(controller, operation + "-die")["data"]
        die_point = die.get("object_frames", {}).get(frame, {}).get("xyz_m")
        validate(die_point, POINT, f"白骰 {frame} 坐标")
        validate(die.get("observation_id"), ID, "白骰观测 ID")

        report_action(controller, "定位骰盅", "张开夹爪")
        cup = locate_cup(controller, operation + "-cup")["data"]
        cup_matrix = cup.get("object_frames", {}).get(frame, {}).get("matrix")
        calibration_id = cup.get("calibration_id")
        if cup_matrix is None or not calibration_id:
            raise CapabilityError("CUP_POSE_MISSING", f"本次定位缺少 {frame} 下的骰盅完整位姿")
        if die.get("calibration_id") != calibration_id:
            raise CapabilityError("CALIBRATION_MISMATCH", "白骰与骰盅观测使用了不同标定")

        cup_origin = [row[3] for row in cup_matrix[:3]]
        cup_opening = [row[2] for row in cup_matrix[:3]]
        controller.grasp_origin_offset_m = cup["cup_origin_offset_from_base_m"]
        report_action(controller, "张开夹爪", "规划抓取骰盅")
        set_gripper(controller, operation + "-open", arm, "open", execute=True)

        report_action(controller, "规划抓取骰盅", "移动到抓取位置")
        grasp_plan = plan_grasp(
            controller,
            operation + "-grasp-plan",
            arm,
            calibration_id,
            cup_origin,
            cup_opening,
        )["data"]
        grasp_summary = grasp_plan["summary"]
        controller.tcp_to_side_grasp = grasp_summary.get("tcp_to_side_grasp")
        report_action(controller, "移动到抓取位置", "闭爪抓住骰盅")
        execute_plan(controller, operation + "-grasp", grasp_plan["plan_id"], execute=True)
        report_action(controller, "闭爪抓住骰盅", "规划罩骰")
        closed = set_gripper(controller, operation + "-close", arm, "close", execute=True)

        backend.grasp_origin_offset_m = controller.grasp_origin_offset_m
        backend.tcp_to_side_grasp = controller.tcp_to_side_grasp
        backend.held_close_position = closed["data"]["feedback"]["position_rad"]

        report_action(controller, "规划抬起、到白骰上方、罩骰三个目标", "执行三段罩骰搬运")
        cover_plan = plan_cover(
            controller,
            operation + "-cover-plan",
            arm,
            die_point,
            calibration_id,
            path_style="lift_translate_lower",
            lift_height_m=job["lift_height_m"],
            orientation_policy="free_cup_axis",
            joint4_motion_weight=1.5,
        )["data"]
        cover_summary = cover_plan["summary"]
        report_action(controller, "抬起骰盅、移动到白骰上方、下降罩骰",
                      "松爪让骰盅自然落桌，再原位夹持",
                      cover_path_style=cover_summary["path_style"],
                      cover_orientation_policy=cover_summary["orientation_policy"],
                      cover_lift_height_m=job["lift_height_m"])
        cover_motion = execute_plan(
            controller,
            operation + "-cover",
            cover_plan["plan_id"],
            execute=True,
        )

        original_tcp = np.asarray(grasp_summary["target_tcp_base"], dtype=float)
        initial_to_side = np.asarray(grasp_summary.get("tcp_to_side_grasp", np.eye(4)))
        center_offset = (0.0 if backend.grasp_origin_offset_m is None
                         else cover.HALF_HEIGHT - backend.grasp_origin_offset_m)
        original_center = cover.cup_geometry(
            original_tcp @ initial_to_side, backend.models[arm][1][:3, :3], center_offset,
        )[0]
        return_geometry = {
            "original_cup_center_base_m": original_center.tolist(),
            "grasp_origin_offset_m": backend.grasp_origin_offset_m,
            "tcp_to_side_grasp": backend.tcp_to_side_grasp,
        }
        atomic_json(backend.work / "case1-return.json", return_geometry)

        report_action(controller, "松爪让骰盅自然落桌，再原位夹持", "抬盅侧移并侧倾展示")
        try:
            regrasp = settle_and_regrasp(
                controller, operation + "-settle", arm, cover_summary["table_plane"],
            )
        finally:
            # Settling changes the cup/TCP relation, including when the close
            # reply fails after the new relation has already been recorded.
            backend.grasp_origin_offset_m = controller.grasp_origin_offset_m
            backend.tcp_to_side_grasp = controller.tcp_to_side_grasp
            return_geometry.update(
                grasp_origin_offset_m=backend.grasp_origin_offset_m,
                tcp_to_side_grasp=backend.tcp_to_side_grasp,
            )
            atomic_json(backend.work / "case1-return.json", return_geometry)
        backend.held_close_position = regrasp["close"]["feedback"]["position_rad"]

        report_action(controller, "抬盅侧移并侧倾展示", "移回起始位置上方并同时摆正")
        displayed = lift_cup(
            controller, operation + "-display", arm, job["lift_height_m"], calibration_id,
            execute=True, lateral_m=job["lateral_m"], tilt_deg=job["tilt_deg"],
        )
        returned = return_cup(
            controller, backend, job, original_tcp, calibration_id,
            original_cup_center=original_center,
            interpolate_cartesian=False,
            return_from_display=True,
        )

        cover_rotation = np.asarray(cover_summary["target_tcp_base"], dtype=float)[:3, :3]
        original_rotation = original_tcp[:3, :3]
        cosine = float(np.clip((np.trace(original_rotation.T @ cover_rotation) - 1) / 2, -1, 1))
        orientation_difference_deg = math.degrees(math.acos(cosine))
        reply = result(
            request,
            "succeeded",
            executed=True,
            checks={
                "cup_grasp": "command_completed",
                "die_cover": "motion_completed",
                "cup_settle_and_regrasp": "commands_completed",
                "cup_display": "motion_completed",
                "cup_orientation_restore": "completed_during_return",
                "vertical_lift": "skipped",
                "cup_return": "motion_completed",
                "cup_release": "open_reached",
                "home_gripper": returned["gripper_status_before_home"],
                "home": "motion_completed",
                "task": "case1_completed",
            },
            data={
                "case": 1,
                "operation_id": operation,
                "arm": arm,
                "calibration_id": calibration_id,
                "white_die_observation_id": die["observation_id"],
                "cup_observation_id": cup["observation_id"],
                "lift_height_m": job["lift_height_m"],
                "lateral_m": job["lateral_m"],
                "tilt_deg": job["tilt_deg"],
                "regrasp": regrasp,
                "display_feedback": displayed["data"].get("feedback"),
                "display_orientation_restore_feedback": returned["return_motion"]["translate"].get("feedback"),
                "cover_to_return_orientation_difference_deg": orientation_difference_deg,
                "gripper_status_after_grasp": closed["data"]["gripper_status"],
                "cover_path_style": cover_summary["path_style"],
                "cover_orientation_policy": cover_summary["orientation_policy"],
                "cover_joint_travel_weights": cover_summary["joint_travel_weights"],
                "cover_planned_segment_count": cover_summary["planned_segment_count"],
                "cover_lift_height_m": job["lift_height_m"],
                "cover_feedback": cover_motion["data"].get("feedback"),
                **returned,
            },
        )
    except CaseCompleted as exc:
        reply = exc.reply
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
                error.get("message", "Case 1 子步骤失败"),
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

    request = {"request_id": job["operation"], "capability": "case1"}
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

    request = {"request_id": args.operation_id, "capability": "case1"}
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
