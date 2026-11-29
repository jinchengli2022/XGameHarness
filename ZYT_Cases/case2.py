#!/usr/bin/env python3
"""Case 2: cover and shake the white die, reveal it, then report its top value."""

import argparse
from itertools import count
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


from case1 import host_io, load_grasp_geometry, prepare_task_mode, report_action, resume_arm, select_task_arm


SHAKE_CENTER_FORWARD_DISTANCE_M = 0.500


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


def cover_table_record(*, plane, die_base_m, calibration_id, cover_operation):
    """Build the complete table record required by post-cover capabilities."""
    return {
        "plane": plane,
        "die_base_m": die_base_m,
        "calibration_id": calibration_id,
        "cover_operation": cover_operation,
    }


def parser():
    command = argparse.ArgumentParser(description=__doc__)
    command.add_argument("operation_id", nargs="?", help="本次运行的唯一操作 ID")
    command.add_argument("arm", nargs="?", choices=("auto", "left", "right"), help="auto 按骰盅位置选臂，或指定 left/right")
    command.add_argument("--execute", action="store_true", help="授权本次脚本执行真机动作")
    command.add_argument(
        "--lift-height-m",
        type=float,
        default=0.10,
        help="摇骰后提盅高度，默认 0.10 m",
    )
    command.add_argument(
        "--lateral-m",
        type=float,
        default=0.10,
        help="提盅时沿网页 Y 轴向持盅臂一侧移动的距离，默认 0.10 m；负数反向",
    )
    command.add_argument(
        "--tilt-deg",
        type=float,
        default=45.0,
        help="提盅、侧移时同步侧倾的角度，默认 45°",
    )
    command.add_argument(
        "--resume-from",
        help="使用原 Case 2 的桌面记录，从当前位置继续移中摇骰读点",
    )
    command.add_argument(
        "--read-current-from",
        help="沿用原任务几何，对当前已露出的骰子拍照读点",
    )
    command.add_argument("--container", action="store_true", help=argparse.SUPPRESS)
    return command


def checked_arguments(argv=None):
    args = parser().parse_args(argv)
    if args.container:
        return args
    if not args.execute:
        parser().error("真机 Case 2 必须显式传入 --execute")
    if args.operation_id is None:
        args.operation_id = "case2-" + uuid.uuid4().hex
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
    if args.read_current_from is not None:
        identifier(args.read_current_from)
        if args.read_current_from == args.operation_id:
            parser().error("只读续接必须使用新的操作 ID")
    if args.resume_from is not None and args.read_current_from is not None:
        parser().error("--resume-from 与 --read-current-from 不能同时使用")
    return args


def load_resume_record(source_operation, arm):
    from bright2.contracts import CapabilityError, loads

    source = HARNESS_ROOT / ".build/stages" / source_operation
    cover_path = source / "requests" / f"{source_operation}-cover-plan.json"
    if not cover_path.is_file():
        raise CapabilityError("RESUME_RECORD_MISSING", "恢复所需的罩骰桌面记录缺失")
    source_calibration = source / "solution.json"
    current_calibration = HARNESS_ROOT / "calibration/urdf-fixed.json"
    if not source_calibration.is_file() or source_calibration.read_bytes() != current_calibration.read_bytes():
        raise CapabilityError("RESUME_CALIBRATION_CHANGED", "原 Case 2 与当前标定不一致")
    summary = loads(cover_path.read_bytes()).get("data", {}).get("summary", {})
    if summary.get("table_plane") is None or summary.get("die_base_m") is None:
        raise CapabilityError("RESUME_GEOMETRY_MISSING", "原记录缺少罩骰桌面几何")
    close_path = source / "requests" / f"{source_operation}-close.json"
    close = loads(close_path.read_bytes()) if close_path.is_file() else {}
    settle_path = source / "case2-cover-settle.json"
    settle_record = loads(settle_path.read_bytes()) if settle_path.is_file() else {}
    geometry = load_grasp_geometry(source_operation)
    geometry.update({key: settle_record[key] for key in
                     ("grasp_origin_offset_m", "tcp_to_side_grasp") if key in settle_record})
    settle_close_path = source / "requests" / f"{source_operation}-settle-close.json"
    if settle_close_path.is_file():
        close = loads(settle_close_path.read_bytes())
    return {
        "source_operation": source_operation,
        "held_close_position": (close.get("data", {}).get("feedback") or {}).get("position_rad"),
        **geometry,
        "cover_table": {
            "plane": summary["table_plane"],
            "die_base_m": summary["die_base_m"],
            "cover_operation": source_operation,
        },
    }


def load_read_current_record(source_operation, arm):
    from bright2.contracts import loads

    source = HARNESS_ROOT / ".build/stages" / source_operation
    close_path = source / "requests" / f"{source_operation}-shake-close.json"
    close = loads(close_path.read_bytes()) if close_path.is_file() else {}
    return {
        "source_operation": source_operation,
        "held_close_position": (close.get("data", {}).get("feedback") or {}).get("position_rad"),
        **load_grasp_geometry(source_operation, side_grasp=True),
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

    args.arm = resume_arm(args.arm, args.resume_from or args.read_current_from)
    resume = load_resume_record(args.resume_from, args.arm) if args.resume_from else None
    read_current = (
        load_read_current_record(args.read_current_from, args.arm)
        if args.read_current_from
        else None
    )
    directory = HARNESS_ROOT / ".build/stages" / args.operation_id
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None

    settings = load_posebridge_settings(DEFAULT_PATH) if DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    remote = run([
        "docker", "exec", CONTAINER, "mktemp", "-d", "/tmp/zyt-case2-XXXXXXXX",
    ]).stdout.decode().strip()
    if not re.fullmatch(r"/tmp/zyt-case2-[A-Za-z0-9]+", remote):
        raise RuntimeError("机器人容器返回了非预期的临时目录")

    owner = Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19]
    job = {
        "task": "case2",
        "operation": args.operation_id,
        "arm": args.arm,
        "execute": True,
        "debug_speed": False,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "settings": settings,
        "resume": resume,
        "read_current": read_current,
    }
    atomic_json(directory / "run.json", {
        "case": 2,
        "operation_id": args.operation_id,
        "arm": args.arm,
        "remote": remote,
        "debug_speed": False,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "resume_from": args.resume_from,
        "read_current_from": args.read_current_from,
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
        shutil.copyfile(CASE_ROOT / "case1.py", bundle / "case1.py")
        shutil.copyfile(SCRIPT_PATH, bundle / "case2.py")
        shutil.copyfile(HARNESS_ROOT / "calibration/urdf-fixed.json", inputs / "solution.json")
        (inputs / "joint_limits.yaml").write_bytes(
            run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
        )
        run(["docker", "cp", "-a", str(bundle), f"{CONTAINER}:{remote}/"])

    shell = (
        'source /opt/xr/setup.bash >&2 && cd "$1" && mkdir run '
        '&& cp package/inputs/* run/ && cd package '
        '&& export PYTHONPATH="$PWD:${PYTHONPATH:-}" '
        '&& exec python3 -u case2.py --container'
    )
    command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "case2", remote]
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
        raise RuntimeError(f"Case 2 前台 ROS 程序退出（{code}），运行记录在 {directory}")
    return reply, directory


def shake_covered_die(controller, backend, operation, arm, *, original_cup_center=None,
                      center_forward_distance_m=SHAKE_CENTER_FORWARD_DISTANCE_M):
    """Move the covered die to the shake position, side-regrasp, and shake three cycles."""
    from atomic.common import call, execute_plan, plan_linear
    from atomic.grasp_cup.actions import set_gripper
    from atomic.replace_cup.actions import settle_and_regrasp
    from atomic.shake_cup.actions import plan_two_joint_shake
    from bright2.contracts import atomic_json

    center_inputs = {"arm": arm}
    center_action = "等高水平移到中轴线"
    if center_forward_distance_m is not None:
        center_inputs["forward_distance_m"] = center_forward_distance_m
        center_action = f"等高水平移到中轴线上距基座连线向前 {center_forward_distance_m * 1000:g} mm 的位置"

    settled = None
    if controller.job["task"] in ("case2", "case3", "case4"):
        report_action(controller, "松爪让骰盅自然落桌，再原位夹持", center_action)
        settle_record = {}
        if original_cup_center is not None:
            settle_record["original_cup_center_base_m"] = original_cup_center.tolist()
        try:
            settled = settle_and_regrasp(
                controller, operation + "-settle", arm, backend.cover_table["plane"],
            )
            settle_record["settle_and_regrasp"] = settled
        finally:
            # Keep the settled cup/TCP relation even if the close reply fails.
            backend.grasp_origin_offset_m = controller.grasp_origin_offset_m
            backend.tcp_to_side_grasp = controller.tcp_to_side_grasp
            settle_record.update(
                grasp_origin_offset_m=backend.grasp_origin_offset_m,
                tcp_to_side_grasp=backend.tcp_to_side_grasp,
            )
            atomic_json(backend.work / (controller.job["task"] + "-cover-settle.json"), settle_record)
        backend.held_close_position = settled["close"]["feedback"]["position_rad"]

    shake_operation = operation + "-shake"
    report_action(controller, "规划移到摇骰位置", center_action)
    centered = call(
        controller,
        shake_operation + "-center-plan",
        "motion.plan_center_cup",
        center_inputs,
    )["data"]
    center_summary = centered["summary"]
    report_action(controller, center_action, "松爪")
    execute_plan(
        controller,
        shake_operation + "-center",
        centered["plan_id"],
        execute=True,
    )

    report_action(controller, "松爪", "规划抬高复位后重抓")
    opened = set_gripper(
        controller,
        shake_operation + "-open",
        arm,
        "open",
        execute=True,
        open_feedback_only=True,
    )
    report_action(controller, "规划抬高复位后重抓", "抬高、单臂复位并重新进近")
    regrasp = call(
        controller,
        shake_operation + "-regrasp-plan",
        "motion.plan_side_regrasp",
        {"arm": arm},
    )["data"]
    report_action(controller, "抬高、单臂复位并重新进近", "闭爪抓住骰盅")
    execute_plan(
        controller,
        shake_operation + "-regrasp",
        regrasp["plan_id"],
        execute=True,
    )

    # The new TCP is the canonical side grasp. Do not carry the transform from
    # the initial inclined grasp into the shake or later reveal plan.
    controller.tcp_to_side_grasp = None
    report_action(controller, "闭爪抓住骰盅", "抬起骰盅准备摇骰")
    closed = set_gripper(
        controller,
        shake_operation + "-close",
        arm,
        "close",
        execute=True,
    )
    backend.tcp_to_side_grasp = None
    backend.held_close_position = closed["data"]["feedback"]["position_rad"]

    report_action(controller, "规划抬盅", "抬起骰盅准备摇骰")
    lift_plan = plan_linear(
        controller,
        shake_operation + "-lift-plan",
        arm,
        center_summary["calibration_id"],
        [0.0, 0.0, center_summary["shake_gap_m"]],
    )["data"]
    report_action(controller, "抬起骰盅准备摇骰", "规划摇骰")
    lift_motion = execute_plan(
        controller,
        shake_operation + "-lift",
        lift_plan["plan_id"],
        execute=True,
    )

    report_action(controller, "规划摇骰", "摇骰", dice_value=None)
    shake_plan = plan_two_joint_shake(
        controller,
        shake_operation + "-plan",
        arm,
    )["data"]
    report_action(controller, "摇骰", "抬盅侧移并倾斜")
    shake_motion = execute_plan(
        controller,
        shake_operation,
        shake_plan["plan_id"],
        execute=True,
    )
    motion = shake_plan["summary"]["motion"]
    return {
        **({"cup_settle_and_regrasp": settled} if settled is not None else {}),
        "cycles_requested": motion["cycles"],
        "actual_cruise_frequency_hz": motion["actual_cruise_frequency_hz"],
        "joint1_command_delay_s": motion["joint1_command_delay_s"],
        "center_summary": center_summary,
        "regrasp_summary": regrasp["summary"],
        "gripper_open_status": opened["data"]["gripper_status"],
        "regrasp_close_status": closed["data"]["gripper_status"],
        "lift_feedback": lift_motion["data"].get("feedback"),
        "shake_feedback": shake_motion["data"].get("feedback"),
    }


def read_dice_until_certain(controller, operation):
    """Use a new camera observation for each retry; never replay an uncertain read."""
    from atomic.common import StepFailed
    from bright2.contracts import Cancelled
    from atomic.reveal_and_read_dice.recognize_dice import recognize_dice

    records = []
    for attempt in count(1):
        if controller.backend.cancel.is_set():
            raise Cancelled("点数读取已取消")
        attempt_operation = f"{operation}-read{attempt}"
        error = None
        status = "observed"
        try:
            report_action(controller, "拍照读取白骰点数", "待读点结果确定", dice_value=None)
            reply = recognize_dice(controller, attempt_operation)
            data = {
                key: value
                for key, value in reply["data"].items()
                if key != "annotated_image_base64"
            }
        except StepFailed as exc:
            status = exc.reply.get("status", "failed")
            error = exc.reply.get("error") or {
                "code": "DICE_READ_FAILED",
                "message": f"点数读取状态为 {status}",
            }
            data = {
                key: value
                for key, value in (exc.reply.get("data") or {}).items()
                if key != "annotated_image_base64"
            }

        dice = data.get("dice")
        if not isinstance(dice, list):
            dice = []
        certain = (
            error is None
            and len(dice) == 1
            and type(dice[0].get("value")) is int
        )
        record = {
            "attempt": attempt,
            "request_id": attempt_operation,
            "outcome": "certain" if certain else ("read_error" if error else "uncertain"),
            "status": status,
            "error": error,
            "data": dict(data, dice=dice),
        }
        records.append(record)
        if controller.publish:
            controller.publish({
                "step": "case2.read_dice",
                "phase": "observed" if certain else "unknown",
                "request": attempt_operation,
                "read_attempt": record,
                "dice_value": dice[0]["value"] if certain else None,
                "cumulative_total": dice[0]["value"] if certain else 0,
                "next_action": "保持提盅，任务结束" if certain else "重新拍照读取白骰点数",
            })

        if certain:
            value = dice[0]["value"]
            print(
                f"[{operation}] 第 {attempt} 次读取确认白骰点数 {value}",
                file=sys.stderr,
                flush=True,
            )
            return value, records
        print(
            f"[{operation}] 第 {attempt} 次点数不确定，换用下一张新图。",
            file=sys.stderr,
            flush=True,
        )


def finish_after_cover(controller, backend, job, operation, arm, calibration_id):
    shake = shake_covered_die(controller, backend, operation, arm)

    arm_sign = 1.0 if arm == "left" else -1.0
    offset_y = arm_sign * job["lateral_m"]
    roll_deg = -arm_sign * math.copysign(1.0, job["lateral_m"]) * job["tilt_deg"]
    print(
        f"[{operation}] 同步上抬 {job['lift_height_m'] * 1000:g} mm、"
        f"沿网页 Y 轴侧移 {offset_y * 1000:+g} mm、绕网页 X 轴侧倾 {roll_deg:+g}°",
        file=sys.stderr,
        flush=True,
    )
    from atomic.reveal_and_read_dice.lift_cup import lift_cup

    report_action(controller, "抬盅侧移并倾斜", "拍照读取白骰点数")
    reveal_motion = lift_cup(
        controller,
        operation,
        arm,
        job["lift_height_m"],
        calibration_id,
        execute=True,
        tilt_deg=job["tilt_deg"],
        lateral_m=job["lateral_m"],
    )

    dice_value, read_attempts = read_dice_until_certain(
        controller,
        operation,
    )
    read_complete = dice_value is not None
    shake_feedback = shake.get("shake_feedback") or {}
    return {
        "read_complete": read_complete,
        "checks": {
            "tabletop_shake": "motion_completed",
            "shake_cycles": (
                "observed"
                if shake_feedback.get("cycles_and_return_observed") is True
                else "recorded"
            ),
            "cup_reveal": "motion_completed",
            "dice_read": "completed" if read_complete else "unknown",
            "task": "case2_completed" if read_complete else "case2_read_unknown",
        },
        "data": {
            "shake": shake,
            "lift_height_m": job["lift_height_m"],
            "lateral_m": job["lateral_m"],
            "tilt_deg": job["tilt_deg"],
            "reveal_feedback": reveal_motion["data"].get("feedback"),
            "cup_held_raised": True,
            "dice_value": dice_value,
            "read_complete": read_complete,
            "read_attempt_count": len(read_attempts),
            "read_attempts": read_attempts,
        },
    }


def execute_case(work, job, cancelled, host, publish):
    from atomic.common import StepFailed, execute_plan
    from atomic.cover_dice.actions import plan_cover
    from atomic.grasp_cup.actions import locate_cup, locate_die, plan_grasp, set_gripper
    from bright2.adapters.ex001.context import RosBackend
    from bright2.contracts import CapabilityError, failure, result, validate, ID, POINT
    from bright2.execution.foreground import StageController

    request = {"request_id": job["operation"], "capability": "case2"}
    backend = None
    reply = None
    resume = job.get("resume")
    read_current = job.get("read_current")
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
        report_action(controller, "准备任务", None, dice_value=None, cumulative_total=0)

        if read_current is not None:
            backend.load_may_be_held = True
            backend.held_close_position = read_current["held_close_position"]
            backend.grasp_origin_offset_m = read_current.get("grasp_origin_offset_m")
            backend.tcp_to_side_grasp = read_current.get("tcp_to_side_grasp")
            controller.grasp_origin_offset_m = backend.grasp_origin_offset_m
            controller.tcp_to_side_grasp = backend.tcp_to_side_grasp
            dice_value, read_attempts = read_dice_until_certain(
                controller,
                operation,
            )
            read_complete = dice_value is not None
            reply = result(
                request,
                "succeeded" if read_complete else "unknown",
                executed=False,
                checks={
                    "cup_grasp": "completed_before_read",
                    "die_cover": "completed_before_read",
                    "tabletop_shake": "completed_before_read",
                    "cup_reveal": "not_replayed_after_terminal_execution",
                    "dice_read": "completed" if read_complete else "unknown",
                    "task": "case2_completed" if read_complete else "case2_read_unknown",
                },
                data={
                    "case": 2,
                    "operation_id": operation,
                    "arm": arm,
                    "calibration_id": backend.calibration_id,
                    "read_current_from": read_current["source_operation"],
                    "dice_value": dice_value,
                    "read_complete": read_complete,
                    "read_attempt_count": len(read_attempts),
                    "read_attempts": read_attempts,
                },
            )
            raise CaseCompleted(reply)

        if resume is not None:
            backend.load_may_be_held = True
            backend.held_close_position = resume["held_close_position"]
            backend.grasp_origin_offset_m = resume.get("grasp_origin_offset_m")
            backend.tcp_to_side_grasp = resume.get("tcp_to_side_grasp")
            controller.grasp_origin_offset_m = backend.grasp_origin_offset_m
            controller.tcp_to_side_grasp = backend.tcp_to_side_grasp
            backend.cover_table = cover_table_record(
                plane=resume["cover_table"]["plane"],
                die_base_m=resume["cover_table"]["die_base_m"],
                calibration_id=backend.calibration_id,
                cover_operation=resume["cover_table"]["cover_operation"],
            )
            completed = finish_after_cover(
                controller,
                backend,
                job,
                operation,
                arm,
                backend.calibration_id,
            )
            reply = result(
                request,
                "succeeded" if completed["read_complete"] else "unknown",
                executed=True,
                checks={
                    "cup_grasp": "completed_before_resume",
                    "die_cover": "completed_before_resume",
                    **completed["checks"],
                },
                data={
                    "case": 2,
                    "operation_id": operation,
                    "arm": arm,
                    "calibration_id": backend.calibration_id,
                    "resumed_from": resume["source_operation"],
                    **completed["data"],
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

        report_action(controller, "规划罩骰", "罩住白骰")
        cover_plan = plan_cover(
            controller,
            operation + "-cover-plan",
            arm,
            die_point,
            calibration_id,
            lift_height_m=job["lift_height_m"],
        )["data"]
        cover_summary = cover_plan["summary"]
        report_action(controller, "罩住白骰", "松爪让骰盅自然落桌，再原位夹持")
        cover_motion = execute_plan(
            controller,
            operation + "-cover",
            cover_plan["plan_id"],
            execute=True,
        )
        backend.cover_table = cover_table_record(
            plane=cover_summary["table_plane"],
            die_base_m=cover_summary["die_base_m"],
            calibration_id=calibration_id,
            cover_operation=operation,
        )

        completed = finish_after_cover(
            controller,
            backend,
            job,
            operation,
            arm,
            calibration_id,
        )
        reply = result(
            request,
            "succeeded" if completed["read_complete"] else "unknown",
            executed=True,
            checks={
                "cup_grasp": "command_completed",
                "die_cover": "motion_completed",
                **completed["checks"],
            },
            data={
                "case": 2,
                "operation_id": operation,
                "arm": arm,
                "calibration_id": calibration_id,
                "white_die_observation_id": die["observation_id"],
                "cup_observation_id": cup["observation_id"],
                "gripper_status_after_grasp": closed["data"]["gripper_status"],
                "cover_feedback": cover_motion["data"].get("feedback"),
                **completed["data"],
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
                error.get("message", "Case 2 子步骤失败"),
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

    request = {"request_id": job["operation"], "capability": "case2"}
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

    request = {"request_id": args.operation_id, "capability": "case2"}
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
