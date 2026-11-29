#!/usr/bin/env python3
"""Case 6: score only the white die amid red-die and wood-grain distractors."""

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
from dice_policy import (
    FORCED_CONTINUE_MAX, POLICY, TARGET_TOTAL, decide_after_roll, finish_held_reply,
)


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
        help="每轮提盅高度和结束返回时的安全抬升距离，默认 0.10 m",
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
        "--recover-from",
        help="使用原 Case 6 的几何继续返回；按记录进度选择释放后撤离",
    )
    command.add_argument("--container", action="store_true", help=argparse.SUPPRESS)
    return command


def checked_arguments(argv=None):
    args = parser().parse_args(argv)
    if args.container:
        return args
    if not args.execute:
        parser().error("真机 Case 6 必须显式传入 --execute")
    if args.operation_id is None:
        args.operation_id = "case6-" + uuid.uuid4().hex
    if args.arm is None:
        if not sys.stdin.isatty():
            parser().error("非交互调用必须指定 left 或 right")
        args.arm = input("使用哪一侧机械臂？输入 auto、left 或 right：").strip()
        if args.arm not in ("auto", "left", "right"):
            parser().error("机械臂必须是 auto、left 或 right")
    from bright2.contracts import identifier

    identifier(args.operation_id)
    if args.recover_from is not None:
        identifier(args.recover_from)
        if args.recover_from == args.operation_id:
            parser().error("恢复运行必须使用新的操作 ID")
    return args


def load_recovery_record(source_operation, arm):
    """Use recorded progress and geometry without matching held state or failure codes."""
    from bright2.contracts import CapabilityError, loads

    source = HARNESS_ROOT / ".build/stages" / source_operation
    request_dir = source / "requests"
    paths = {
        "cup": request_dir / f"{source_operation}-cup.json",
        "grasp_plan": request_dir / f"{source_operation}-grasp-plan.json",
    }
    if any(not path.is_file() for path in paths.values()):
        raise CapabilityError("RECOVERY_RECORD_MISSING", "恢复所需的骰盅及抓取位姿记录缺失")
    source_calibration = source / "solution.json"
    current_calibration = HARNESS_ROOT / "calibration/urdf-fixed.json"
    if not source_calibration.is_file() or source_calibration.read_bytes() != current_calibration.read_bytes():
        raise CapabilityError("RECOVERY_CALIBRATION_CHANGED", "原任务与当前标定不一致")
    records = {name: loads(path.read_bytes()) for name, path in paths.items()}
    grasp_summary = (records["grasp_plan"].get("data") or {}).get("summary") or {}
    initial_tcp = grasp_summary.get("target_tcp_base")
    if initial_tcp is None:
        raise CapabilityError("RECOVERY_GEOMETRY_MISSING", "原记录缺少初始骰盅位姿")
    cup_data = records["cup"].get("data") or {}
    for name in ("die", "close", "cover-plan", "cover-align-plan", "shake-close",
                 "return-lower", "release", "return-retreat"):
        path = request_dir / f"{source_operation}-{name}.json"
        if path.is_file():
            records[name] = loads(path.read_bytes())

    # Progress selects the remaining actions; it is not a recovery admission check.
    released = records.get("release", {})
    post_release = "return-retreat" in records or released.get("status") == "succeeded"
    previous = records.get("return-retreat") or records.get("return-lower") or {}
    close = records.get("shake-close") or records.get("close") or {}
    return {
        "source_operation": source_operation,
        "recovery_stage": "post_release" if post_release else "pre_release",
        "failed_request_id": previous.get("request_id"),
        "held_close_position": (close.get("data", {}).get("feedback") or {}).get("position_rad"),
        **load_grasp_geometry(source_operation, side_grasp="shake-close" in records),
        "initial_tcp_base": initial_tcp,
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

    args.arm = resume_arm(args.arm, args.recover_from)
    recovery = load_recovery_record(args.recover_from, args.arm) if args.recover_from else None
    directory = HARNESS_ROOT / ".build/stages" / args.operation_id
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None

    settings = load_posebridge_settings(DEFAULT_PATH) if DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    remote = run([
        "docker", "exec", CONTAINER, "mktemp", "-d", "/tmp/zyt-case6-XXXXXXXX",
    ]).stdout.decode().strip()
    if not re.fullmatch(r"/tmp/zyt-case6-[A-Za-z0-9]+", remote):
        raise RuntimeError("机器人容器返回了非预期的临时目录")

    owner = Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19]
    job = {
        "task": "case6",
        "operation": args.operation_id,
        "arm": args.arm,
        "execute": True,
        "debug_speed": args.debug,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "settings": settings,
        "recovery": recovery,
    }
    atomic_json(directory / "run.json", {
        "case": 6,
        "operation_id": args.operation_id,
        "arm": args.arm,
        "remote": remote,
        "debug_speed": args.debug,
        "target_total": TARGET_TOTAL,
        "forced_continue_max": FORCED_CONTINUE_MAX,
        "policy": POLICY,
        "lift_height_m": args.lift_height_m,
        "lateral_m": args.lateral_m,
        "tilt_deg": args.tilt_deg,
        "recover_from": args.recover_from,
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
        shutil.copyfile(CASE_ROOT / "case2.py", bundle / "case2.py")
        shutil.copyfile(SCRIPT_PATH, bundle / "case6.py")
        shutil.copyfile(CASE_ROOT / "dice_policy.py", bundle / "dice_policy.py")
        shutil.copyfile(HARNESS_ROOT / "calibration/urdf-fixed.json", inputs / "solution.json")
        (inputs / "joint_limits.yaml").write_bytes(
            run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
        )
        run(["docker", "cp", "-a", str(bundle), f"{CONTAINER}:{remote}/"])

    shell = (
        'source /opt/xr/setup.bash >&2 && cd "$1" && mkdir run '
        '&& cp package/inputs/* run/ && cd package '
        '&& export PYTHONPATH="$PWD:${PYTHONPATH:-}" '
        '&& exec python3 -u case6.py --container'
    )
    command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "case6", remote]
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
        raise RuntimeError(f"Case 6 前台 ROS 程序退出（{code}），运行记录在 {directory}")
    return reply, directory


def shake_again(controller, operation, arm, roll_number):
    from atomic.common import execute_plan
    from atomic.shake_cup.actions import plan_two_joint_shake

    request = f"{operation}-roll{roll_number:02d}-shake"
    report_action(controller, "规划摇骰", "摇骰", roll_number=roll_number, dice_value=None)
    planned = plan_two_joint_shake(controller, request + "-plan", arm)["data"]
    report_action(controller, "摇骰", "抬盅侧移并倾斜")
    executed = execute_plan(controller, request, planned["plan_id"], execute=True)
    motion = planned["summary"]["motion"]
    return {
        "cycles_requested": motion["cycles"],
        "actual_cruise_frequency_hz": motion["actual_cruise_frequency_hz"],
        "joint1_command_delay_s": motion["joint1_command_delay_s"],
        "shake_feedback": executed["data"].get("feedback"),
    }


def shake_evidence(shake):
    """Record the shake feedback without a Case-level cycle-count gate."""
    feedback = shake.get("shake_feedback") or {}
    return {
        "cycles_requested": shake.get("cycles_requested"),
        "cycles_and_return_observed": feedback.get("cycles_and_return_observed"),
        "motion_completion_source": feedback.get("completion_source"),
        "observed_cycles": feedback.get("observed_cycles"),
    }


def shake_covered_die(controller, backend, operation, arm):
    """Run the Case 2 shake sequence without re-estimating height after cover."""
    from bright2.adapters.ex001 import tabletop
    from case2 import shake_covered_die as run_case2_shake

    original_verify_height = tabletop.verify_height

    def keep_cover_geometry(*_args, **_kwargs):
        return {"height_delta_m": None}

    tabletop.verify_height = keep_cover_geometry
    try:
        return run_case2_shake(controller, backend, operation, arm)
    finally:
        tabletop.verify_height = original_verify_height


def cup_return_target(backend, arm, original_cup_center):
    """Build a TCP target that restores the cup center after the side regrasp."""
    import numpy as np

    from bright2.core.motion import cover

    state = backend.current()
    kinematics, tcp = backend.models[arm]
    current_tcp = backend.base_arm @ kinematics.fk(
        [state[name] for name in kinematics.names]
    ) @ tcp
    origin_offset = backend.grasp_origin_offset_m
    grasp_to_center = 0.0 if origin_offset is None else cover.HALF_HEIGHT - origin_offset
    current_cup_center, _, _ = cover.cup_geometry(
        current_tcp,
        tcp[:3, :3],
        grasp_to_center,
    )
    cup_center_from_tcp = current_cup_center - current_tcp[:3, 3]
    target = np.asarray(current_tcp, dtype=float).copy()
    target[:3, 3] = np.asarray(original_cup_center, dtype=float) - cup_center_from_tcp
    return target


def validate_pixel(pixel):
    """Decode the white-die image point without a coordinate-range gate."""
    x, y = pixel
    return [float(x), float(y)]


def select_white_die(dice, white_pixel):
    """Associate the white-die location with its containing recognition box.

    Containment identifies the object; there is no pixel-distance tolerance or
    nearest-box fallback that could select a separate red die.
    """
    x, y = validate_pixel(white_pixel)
    candidates = []
    for index, item in enumerate(dice):
        x1, y1, x2, y2 = map(float, item["bbox_xyxy"])
        if x1 <= x <= x2 and y1 <= y <= y2:
            candidates.append((index, item))
    evidence = {
        "method": "white_center_inside_recognition_bbox",
        "white_center_pixel": [x, y],
        "candidate_count": len(candidates),
        "candidate_indices": [index for index, _ in candidates],
        "red_dice_policy": "never_score_boxes_not_identified_as_the_white_die",
    }
    if len(candidates) != 1:
        evidence["outcome"] = "no_unique_white_match"
        return None, evidence
    index, item = candidates[0]
    value = item.get("value")
    status = item.get("status")
    certain = type(value) is int and value in (1, 2, 3, 4, 5, 6) and status in (None, "ok")
    evidence.update({
        "matched_index": index,
        "matched_status": status,
        "matched_value": value,
        "outcome": "certain" if certain else "matched_but_uncertain",
    })
    return (item if certain else None), evidence


def read_dice_until_certain(
    controller,
    operation,
    calibration_id,
    roll_number,
    total,
):
    """Associate scoring and white-die position within the same saved RGB-D frame."""
    from atomic.common import StepFailed
    from bright2.contracts import Cancelled
    from atomic.reveal_and_read_dice.scored_die import locate_scored_die
    from atomic.reveal_and_read_dice.recognize_dice import recognize_dice
    from bright2.contracts import CapabilityError, validate, ID

    records = []
    for attempt in count(1):
        if controller.backend.cancel.is_set():
            raise Cancelled("点数读取已取消")
        attempt_operation = f"{operation}-roll{roll_number:02d}-read{attempt}"
        white_request = attempt_operation + "-white"
        white_data = {}
        white_error = None
        white_status = "observed"
        read_error = None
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
            read_error = exc.reply.get("error") or {
                "code": "DICE_READ_FAILED",
                "message": f"点数读取状态为 {status}",
            }
            failed_data = exc.reply.get("data") or {}
            if not isinstance(failed_data, dict):
                read_error = {
                    "code": "DICE_READ_RESPONSE_INVALID",
                    "message": "失败的读点回执 data 不是对象",
                }
                failed_data = {}
            data = {
                key: value
                for key, value in failed_data.items()
                if key != "annotated_image_base64"
            }
        except (KeyError, AttributeError, TypeError, ValueError) as exc:
            status = "failed"
            read_error = {
                "code": "DICE_READ_RESPONSE_INVALID",
                "message": str(exc),
            }
            data = {}

        if read_error is None:
            try:
                report_action(controller, "用读点原图定位白骰", "关联本轮白骰读数")
                bbox = data["dice"][0].get("bbox_xyxy") if len(data.get("dice", [])) == 1 else None
                white_data = locate_scored_die(
                    controller, white_request, data["observation_id"], bbox=bbox,
                )
                if not isinstance(white_data, dict):
                    raise TypeError("白骰定位数据不是对象")
                validate(white_data.get("observation_id"), ID, "白骰观测 ID")
                if white_data.get("calibration_id") != calibration_id:
                    raise CapabilityError(
                        "CALIBRATION_MISMATCH",
                        "本轮白骰与初始骰盅观测使用了不同标定",
                    )
                white_pixel = white_data.get("center_pixel")
                white_pixel = validate_pixel(white_pixel)
            except StepFailed as exc:
                white_status = exc.reply.get("status", "failed")
                white_error = exc.reply.get("error") or {
                    "code": "WHITE_DIE_POSE_FAILED",
                    "message": f"白骰定位状态为 {white_status}",
                }
                failed_data = exc.reply.get("data") or {}
                white_data = failed_data if isinstance(failed_data, dict) else {}
                white_pixel = None
            except (CapabilityError, KeyError, AttributeError, TypeError, ValueError) as exc:
                white_status = "failed"
                white_error = {
                    "code": getattr(exc, "code", "WHITE_DIE_POSE_INVALID"),
                    "message": str(exc),
                }
                white_data = {}
                white_pixel = None

        else:
            white_status = "skipped"
            white_pixel = None

        dice = data.get("dice")
        if not isinstance(dice, list):
            dice = []
        if white_error is None and read_error is None:
            selected, selection = select_white_die(
                dice,
                white_pixel,
            )
        else:
            selected = None
            selection = {
                "method": "white_center_inside_recognition_bbox",
                "outcome": "unavailable",
                "red_dice_policy": "never_score_without_unique_white_match",
            }
        certain = selected is not None
        error = white_error or read_error
        if certain:
            outcome = "certain"
        elif white_error is not None and read_error is not None:
            outcome = "multiple_read_errors"
        elif white_error is not None:
            outcome = "white_pose_error"
        elif read_error is not None:
            outcome = "dice_read_error"
        else:
            outcome = "uncertain"
        record = {
            "attempt": attempt,
            "request_id": attempt_operation,
            "white_pose_request_id": white_request,
            "white_pose": white_data,
            "white_pose_observation_id": white_data.get("observation_id"),
            "white_pose_center_pixel": white_pixel,
            "white_pose_status": white_status,
            "white_pose_error": white_error,
            "outcome": outcome,
            "status": status,
            "error": error,
            "dice_read_error": read_error,
            "selection": selection,
            "data": dict(data, dice=dice),
        }
        records.append(record)
        if controller.publish:
            controller.publish({
                "step": "case6.read_white_die",
                "phase": "observed" if certain else "unknown",
                "request": attempt_operation,
                "roll_number": roll_number,
                "read_attempt": record,
                "dice_value": selected["value"] if certain else None,
                "cumulative_total": total + selected["value"] if certain else total,
                "next_action": "按累计点数决定继续或收尾" if certain else "重新定位白骰",
            })

        if certain:
            value = selected["value"]
            print(
                f"[{operation}] 第 {roll_number} 次投掷，第 {attempt} 轮新观测确认白骰 "
                f"{value} 点；未匹配框（含红骰候选）不计分。",
                file=sys.stderr,
                flush=True,
            )
            return value, records
        print(
            f"[{operation}] 第 {roll_number} 次投掷的第 {attempt} 次白骰关联不确定，"
            "换用下一轮新观测。",
            file=sys.stderr,
            flush=True,
        )


def reveal_read_and_replace(controller, job, operation, arm, calibration_id, roll_number, total):
    from atomic.reveal_and_read_dice.lift_cup import lift_cup
    from atomic.reveal_and_read_dice.scored_die import replace_over_scored_die

    report_action(controller, "抬盅侧移并倾斜", "重新定位白骰", roll_number=roll_number, dice_value=None)
    reveal = lift_cup(
        controller,
        f"{operation}-roll{roll_number:02d}",
        arm,
        job["lift_height_m"],
        calibration_id,
        execute=True,
        tilt_deg=job["tilt_deg"],
        lateral_m=job["lateral_m"],
    )
    value, attempts = read_dice_until_certain(
        controller,
        operation,
        calibration_id,
        roll_number,
        total,
    )
    decision, decision_reason = decide_after_roll(total + value)
    if decision != "continue":
        report_action(controller, "累计超过 7，保持当前持盅姿态并结束", None,
                      dice_value=value, cumulative_total=total + value,
                      decision=decision, decision_reason=decision_reason)
        return {
            "dice_value": value, "read_complete": True,
            "read_attempt_count": len(attempts), "read_attempts": attempts,
            "reveal_feedback": reveal["data"].get("feedback"),
            "replace_feedback": None, "cup_replaced": False,
        }
    next_action = "再次摇骰"
    report_action(controller, "从读点原图定位白骰并盖回", next_action,
                  dice_value=value, cumulative_total=total + value,
                  decision=decision, decision_reason=decision_reason)
    scored = attempts[-1]["data"]
    selected, _ = select_white_die(scored["dice"], attempts[-1]["white_pose_center_pixel"])
    replaced, cover_die = replace_over_scored_die(
        controller,
        f"{operation}-roll{roll_number:02d}",
        arm,
        scored["observation_id"],
        bbox=selected.get("bbox_xyxy"),
        pose=attempts[-1]["white_pose"],
    )
    return {
        "dice_value": value,
        "read_complete": value is not None,
        "read_attempt_count": len(attempts),
        "read_attempts": attempts,
        "reveal_feedback": reveal["data"].get("feedback"),
        "replace_feedback": replaced["data"].get("feedback"),
        "cover_die_pose": cover_die,
        "score_observation_id": scored["observation_id"],
        "cup_replaced": True,
    }


def finish_post_release_recovery(
    controller,
    backend,
    job,
    return_target,
    calibration_id,
):
    """After confirmed release, retreat empty and home without touching the cup again."""
    import numpy as np

    from atomic.common import StepFailed, call, execute_plan
    from atomic.grasp_cup.actions import set_gripper
    from bright2.contracts import CapabilityError
    from case1 import current_tcp_position, move_to_position

    backend.load_may_be_held = False
    backend.held_close_position = None
    retreat_target = current_tcp_position(backend, job["arm"])
    retreat_target[2] = float(np.asarray(return_target, dtype=float)[2, 3]) + job["lift_height_m"]

    retreated = None
    for retry in count():
        request = f"{job['operation']}-pr{retry}"
        try:
            report_action(controller, "空手撤离骰盅", "闭合空夹爪")
            retreated = move_to_position(
                controller,
                backend,
                request,
                job["arm"],
                calibration_id,
                retreat_target,
            )
            break
        except StepFailed as exc:
            error = exc.reply.get("error") or {}
            stale_terminal = (
                exc.reply.get("executed") is True
                and error.get("code") == "EXECUTION_FAILED"
                and "stale joint state" in error.get("message", "")
            )
            if not stale_terminal:
                raise
            print(
                f"[{job['operation']}] 释放后撤离反馈过期；读取最新关节反馈后"
                f"继续绝对目标撤离（第 {retry + 1} 次恢复）。",
                file=sys.stderr,
                flush=True,
            )
            backend.current()

    report_action(controller, "闭合空夹爪", "规划回零")
    home_closed = set_gripper(
        controller,
        job["operation"] + "-home-close",
        job["arm"],
        "close",
        execute=True,
    )
    home_gripper_status = home_closed["data"].get("gripper_status")
    controller.host("release", monitor=backend)
    backend.load_may_be_held = False
    backend.held_close_position = None

    home = None
    for retry in count():
        request = job["operation"] + ("-home" if retry == 0 else f"-home-r{retry}")
        report_action(controller, "规划回零", "空手回零")
        plan = call(
            controller,
            request + "-plan",
            "motion.plan_home",
            {"load": "empty"},
        )["data"]
        try:
            report_action(controller, "空手回零", None)
            home = execute_plan(
                controller,
                request + "-execute",
                plan["plan_id"],
                execute=True,
            )
            break
        except StepFailed as exc:
            error = exc.reply.get("error") or {}
            stale_terminal = (
                exc.reply.get("executed") is True
                and error.get("code") == "EXECUTION_FAILED"
                and "stale joint state" in error.get("message", "")
            )
            if not stale_terminal:
                raise
            backend.current()
    if home is None or home["data"].get("motion_complete") is not True:
        raise CapabilityError("HOME_NOT_CONFIRMED", "未收到空手回零完成反馈")
    return {
        "return_tcp_target_base": np.asarray(return_target, dtype=float).tolist(),
        "gripper_status_after_release": "open_reached",
        "gripper_status_before_home": home_gripper_status,
        "home": home["data"],
        "return_motion": {
            "lift": None,
            "translate": None,
            "lower": None,
            "retreat": retreated,
        },
        "post_release_recovery": True,
    }


def return_cup_with_recovery(
    controller,
    backend,
    job,
    original_cup_center,
    calibration_id,
):
    """Finish returning the cup after terminal stale-feedback motion results."""
    from atomic.common import StepFailed
    from case1 import return_cup

    for attempt in count():
        attempt_job = dict(job)
        if attempt:
            attempt_job["operation"] = f"{job['operation']}-rr{attempt}"
        target = cup_return_target(backend, job["arm"], original_cup_center)
        try:
            returned = return_cup(
                controller,
                backend,
                attempt_job,
                target,
                calibration_id,
            )
            returned["return_feedback_recovery_count"] = attempt
            return returned
        except StepFailed as exc:
            failed = exc.reply
            error = failed.get("error") or {}
            request_id = failed.get("request_id", "")
            stale_terminal_motion = (
                failed.get("executed") is True
                and error.get("code") == "EXECUTION_FAILED"
                and "stale joint state" in error.get("message", "")
            )
            if stale_terminal_motion and "-return-retreat" in request_id:
                print(
                    f"[{job['operation']}] {request_id} 在确认释放后反馈过期；"
                    "只恢复空手撤离和回零。",
                    file=sys.stderr,
                    flush=True,
                )
                backend.current()
                return finish_post_release_recovery(
                    controller,
                    backend,
                    job,
                    target,
                    calibration_id,
                )
            pre_release_stale = stale_terminal_motion and any(
                stage in request_id
                for stage in ("-return-lift", "-return-translate", "-return-lower")
            )
            if not pre_release_stale:
                raise
            print(
                f"[{job['operation']}] {request_id} 反馈过期；原请求已终结，"
                f"按当前反馈重新执行完整返回流程（第 {attempt + 1} 次恢复）。",
                file=sys.stderr,
                flush=True,
            )
            backend.current()


def finish_reply(
    request,
    controller,
    backend,
    job,
    original_cup_center,
    calibration_id,
    rolls,
    total,
    *,
    status,
    stop_reason,
    extra_checks=None,
    extra_data=None,
):
    from bright2.contracts import result

    returned = return_cup_with_recovery(
        controller,
        backend,
        job,
        original_cup_center,
        calibration_id,
    )
    complete = status == "succeeded"
    checks = {
        "all_shakes": "motion_completed" if complete else "unknown",
        "all_reads": "completed" if complete else "unknown",
        "white_die_selection": (
            "pose3r_center_uniquely_matched_to_recognition_bbox"
            if complete
            else "unknown"
        ),
        "red_dice": "excluded_from_scoring" if complete else "never_scored_without_match",
        "decision": "stop_above_7_policy_followed" if complete else "stopped_on_unknown_evidence",
        "total": "calculated_from_confirmed_reads",
        "cup_return": "motion_completed",
        "cup_release": "open_reached",
        "home": "motion_completed",
        "task": "case6_completed" if complete else "case6_incomplete",
    }
    if extra_checks:
        checks.update(extra_checks)
    data = {
        "case": 6,
        "operation_id": job["operation"],
        "arm": job["arm"],
        "calibration_id": calibration_id,
        "target_total": TARGET_TOTAL,
        "forced_continue_max": FORCED_CONTINUE_MAX,
        "policy": POLICY,
        "distractor_policy": (
            "locate white_die with Pose3R for every read attempt; score only the unique "
            "recognition bbox containing the white-die pixel; never score unmatched "
            "boxes, including red dice or wood-grain false positives"
        ),
        "roll_evidence_scope": (
            "shake execution completed with feedback recorded and one valid read uniquely associated "
            "with a fresh white-die Pose3R pixel center; no force/contact sensing"
        ),
        "roll_values": [roll["dice_value"] for roll in rolls],
        "roll_count": len(rolls),
        "rolls": rolls,
        "final_total": total,
        "target_reached": total == TARGET_TOTAL,
        "target_exceeded": total > TARGET_TOTAL,
        "distance_to_target": TARGET_TOTAL - total,
        "stop_reason": stop_reason,
        **returned,
    }
    if extra_data:
        data.update(extra_data)
    return result(request, status, executed=True, checks=checks, data=data)


def execute_case(work, job, cancelled, host, publish):
    import numpy as np

    from atomic.common import StepFailed, execute_plan
    from atomic.cover_dice.actions import plan_cover
    from atomic.grasp_cup.actions import locate_cup, locate_die, plan_grasp, set_gripper
    from bright2.adapters.ex001.context import RosBackend
    from bright2.contracts import CapabilityError, failure, result, validate, ID, POINT
    from bright2.execution.foreground import StageController
    from case2 import cover_table_record

    request = {"request_id": job["operation"], "capability": "case6"}
    backend = None
    reply = None
    keep_current_pose = False
    recovery = job.get("recovery")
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

        if recovery is not None:
            post_release = recovery.get("recovery_stage") == "post_release"
            backend.load_may_be_held = not post_release
            backend.held_close_position = (
                None if post_release else recovery["held_close_position"]
            )
            backend.grasp_origin_offset_m = recovery.get("grasp_origin_offset_m")
            backend.tcp_to_side_grasp = recovery.get("tcp_to_side_grasp")
            controller.grasp_origin_offset_m = backend.grasp_origin_offset_m
            controller.tcp_to_side_grasp = backend.tcp_to_side_grasp
            if not post_release:
                controller.host(
                    "hold",
                    monitor=backend,
                    arm=arm,
                    request_id=operation + "-resume-hold",
                    grasp_origin_offset_m=backend.grasp_origin_offset_m,
                    tcp_to_side_grasp=backend.tcp_to_side_grasp,
                )

            initial_tcp = np.asarray(recovery["initial_tcp_base"], dtype=float)
            initial_to_side = np.asarray(
                recovery.get("tcp_to_side_grasp") or np.eye(4),
                dtype=float,
            )
            if initial_tcp.shape != (4, 4) or initial_to_side.shape != (4, 4):
                raise CapabilityError("RECOVERY_GEOMETRY_MISSING", "恢复记录缺少初始骰盅位姿")
            from bright2.core.motion import cover

            grasp_to_center = (
                0.0
                if backend.grasp_origin_offset_m is None
                else cover.HALF_HEIGHT - backend.grasp_origin_offset_m
            )
            original_cup_center, _, _ = cover.cup_geometry(
                initial_tcp @ initial_to_side,
                backend.models[arm][1][:3, :3],
                grasp_to_center,
            )
            if post_release:
                return_target = cup_return_target(backend, arm, original_cup_center)
                returned = finish_post_release_recovery(
                    controller,
                    backend,
                    job,
                    return_target,
                    backend.calibration_id,
                )
            else:
                returned = return_cup_with_recovery(
                    controller,
                    backend,
                    job,
                    original_cup_center,
                    backend.calibration_id,
                )
            reply = result(
                request,
                "succeeded",
                executed=True,
                checks={
                    "cup_return": "motion_completed",
                    "cup_release": "open_reached",
                    "home": "motion_completed",
                    "task": "case6_return_recovered",
                },
                data={
                    "case": 6,
                    "operation_id": operation,
                    "arm": arm,
                    "calibration_id": backend.calibration_id,
                    "recovered_from": recovery["source_operation"],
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

        initial_tcp = np.asarray(grasp_summary["target_tcp_base"], dtype=float)
        initial_to_side = np.asarray(
            grasp_summary.get("tcp_to_side_grasp") or np.eye(4),
            dtype=float,
        )
        if initial_tcp.shape != (4, 4) or initial_to_side.shape != (4, 4):
            raise CapabilityError("RETURN_GEOMETRY_MISSING", "初始抓取记录缺少返回骰盅所需的 4×4 位姿")
        original_side_tcp = initial_tcp @ initial_to_side
        from bright2.core.motion import cover

        grasp_to_center = (
            0.0
            if controller.grasp_origin_offset_m is None
            else cover.HALF_HEIGHT - controller.grasp_origin_offset_m
        )
        original_cup_center, _, _ = cover.cup_geometry(
            original_side_tcp,
            backend.models[arm][1][:3, :3],
            grasp_to_center,
        )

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
        report_action(controller, "罩住白骰", "移动到摇骰位置")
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

        print(
            f"[{operation}] 开始 {TARGET_TOTAL} 点挑战：只累计与白骰 Pose3R 位置唯一关联的读点；"
            f"红骰和未匹配框不计分。累计不超过 {FORCED_CONTINUE_MAX} 必须继续；"
            f"累计超过 {FORCED_CONTINUE_MAX} 后立即结束，保持当前持盅姿态。",
            file=sys.stderr,
            flush=True,
        )
        current_shake = shake_covered_die(controller, backend, operation, arm)
        rolls = []
        total = 0

        for roll_number in count(1):
            compliance = shake_evidence(current_shake)

            observed = reveal_read_and_replace(
                controller,
                job,
                operation,
                arm,
                calibration_id,
                roll_number,
                total,
            )
            value = observed["dice_value"]
            if value is None:
                reply = finish_reply(
                    request,
                    controller,
                    backend,
                    job,
                    original_cup_center,
                    calibration_id,
                    rolls,
                    total,
                    status="unknown",
                    stop_reason="dice_read_unknown",
                    extra_checks={"current_dice_read": "unknown"},
                    extra_data={
                        "unscored_roll_number": roll_number,
                        "unscored_shake": current_shake,
                        "unscored_shake_compliance": compliance,
                        "unscored_read": observed,
                    },
                )
                raise CaseCompleted(reply)

            total += value
            decision, decision_reason = decide_after_roll(total)
            roll = {
                "roll_number": roll_number,
                "dice_value": value,
                "cumulative_total": total,
                "decision": decision,
                "decision_reason": decision_reason,
                "shake": current_shake,
                "shake_compliance": compliance,
                **observed,
            }
            rolls.append(roll)
            print(
                f"[{operation}] 第 {roll_number} 次投掷报数 {value}，累计 {total}；{decision_reason}",
                file=sys.stderr,
                flush=True,
            )
            if publish:
                publish({
                    "step": "case6.decision",
                    "phase": "completed",
                    "request": operation,
                    "roll_number": roll_number,
                    "dice_value": value,
                    "cumulative_total": total,
                    "decision": decision,
                    "decision_reason": decision_reason,
                    "next_action": "再次摇骰" if decision == "continue" else None,
                })

            if decision == "continue":
                current_shake = shake_again(controller, operation, arm, roll_number + 1)
                continue

            print(
                f"[{operation}] 13 点挑战结束：投掷 "
                f"{[item['dice_value'] for item in rolls]}，总分 {total}。",
                file=sys.stderr,
                flush=True,
            )
            reply = finish_held_reply(request, job, calibration_id, rolls, total)
            keep_current_pose = True
            raise CaseCompleted(reply)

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
                error.get("message", "Case 6 子步骤失败"),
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
        if backend is not None:
            try:
                if not keep_current_pose:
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

    request = {"request_id": job["operation"], "capability": "case6"}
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

    request = {"request_id": args.operation_id, "capability": "case6"}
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
