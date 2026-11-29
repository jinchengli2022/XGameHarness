#!/usr/bin/env python3
"""Demo 4 / Case 4: flip a mouth-up cup, then run the dice challenge."""

from contextlib import redirect_stdout
from copy import copy
import io
import os
from pathlib import Path
import sys
import time
import uuid

import case3
from dice_policy import FORCED_CONTINUE_MAX, POLICY


TARGET_TOTAL = 15


def parser():
    command = case3.parser(case_number=4)
    command.set_defaults(arm="right", target_total=TARGET_TOTAL)
    command.add_argument("--describe", action="store_true",
                         help="输出完整 Case 4 的接口说明，不连接机器人")
    command.add_argument("--flip-lift-height-m", type=float, default=0.05,
                         help="倒扣阶段抓盅后的抬升高度，默认 0.05 m")
    command.add_argument("--cup-height-m", type=float, default=0.093)
    command.add_argument("--cup-radius-m", type=float, default=0.035)
    command.add_argument("--cup-result-file",
                         help="仅倒扣阶段复用已成功的骰盅定位 JSON；挑战阶段重新定位")
    return command


def interface_description():
    return {
        "schema_version": 1,
        "entrypoint": "case4.py",
        "case": 4,
        "source": "03_爱打匹克球队.pdf, page 4, Demo 4 / Case 4",
        "default_arm": "right",
        "target_total": TARGET_TOTAL,
        "forced_continue_max": FORCED_CONTINUE_MAX,
        "policy": POLICY,
        "stop_rule": "按用户要求：累计不超过 7 继续，超过 7 停投并保持开盅姿态",
        "paper_box_handling": "excluded_by_user",
        "workflow": [
            "raise_both_arms_above_home_before_observation",
            "cup.flip_mouth_down",
            "raise_both_arms_above_home_before_challenge_observation",
            "fresh_die_and_cup_localization",
            "grasp_and_cover_white_die",
            "release_settle_and_regrasp_in_place",
            "center_side_regrasp_and_shake",
            "reveal_read_and_accumulate",
            "replace_and_shake_again_if_total_at_or_below_7",
            "report_total_and_hold_revealed_cup",
        ],
        "execution": "python3 -u case4.py OPERATION_ID right --execute",
        "phase_records": {
            "workflow": ".build/stages/<operation_id>",
            "flip": ".build/stages/<operation_id>-flip",
            "challenge": ".build/stages/<operation_id>-game",
        },
        "result": {
            "stdout": "exactly_one_json_object",
            "progress": "stderr",
            "capability": "case4",
            "exit_codes": {"0": "succeeded", "1": "failed", "2": "rejected_or_cli_error", "3": "unknown"},
        },
        "replay_policy": "失败或 unknown 后不自动重放；保留原运行 ID 和子请求记录核对现场。",
        "resume_supported": False,
    }


def reveal_read_and_replace(controller, job, operation, arm, calibration_id, roll_number, total):
    return case3.reveal_read_and_replace(
        controller, job, operation, arm, calibration_id, roll_number, total,
        return_to_start=False,
    )


def finish_held_reply(request, job, calibration_id, rolls, total):
    from dice_policy import finish_held_reply as finish_shared_challenge

    reply = finish_shared_challenge(request, job, calibration_id, rolls, total)
    reply["data"].update(
        target_total=TARGET_TOTAL,
        target_reached=total == TARGET_TOTAL,
        target_exceeded=total > TARGET_TOTAL,
        distance_to_target=TARGET_TOTAL - total,
    )
    return reply


def run_case(args):
    from bright2.agent.foreground import record_progress, terminal_signals
    from bright2.contracts import CapabilityError, atomic_json, failure, loads
    from case4_flip_cup import run_flip_cup

    operation = args.operation_id
    request = {"request_id": operation, "capability": "case4"}
    directory = case3.HARNESS_ROOT / ".build/stages" / operation
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None

    flip_operation = operation + "-flip"
    game_operation = operation + "-game"
    phase_records = {
        "flip": str(directory.parent / flip_operation),
        "challenge": str(directory.parent / game_operation),
    }
    atomic_json(directory / "run.json", {
        "case": 4, "operation_id": operation, "arm": args.arm,
        "target_total": TARGET_TOTAL, "forced_continue_max": FORCED_CONTINUE_MAX,
        "policy": POLICY, "paper_box_handling": "excluded_by_user",
        "phase_records": phase_records, "pid": os.getpid(),
        "process_start": Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19],
        "started": time.time(),
    })
    progress = {"observations": {}}
    phase = "flip"
    flip_reply = None
    flip_completed = False
    try:
        with terminal_signals():
            record_progress(directory, progress, {
                "step": "case4.flip", "phase": "running", "request": flip_operation,
                "current_action": "倒扣杯口朝上的骰盅", "next_action": "重新定位并开始骰子挑战",
            })
            captured = io.StringIO()
            try:
                with redirect_stdout(captured):
                    flip_exit = run_flip_cup(
                        execute=True, operation_id=flip_operation, arm=args.arm,
                        debug=args.debug, lift_height_m=args.flip_lift_height_m,
                        cup_height_m=args.cup_height_m, cup_radius_m=args.cup_radius_m,
                        cup_result_file=args.cup_result_file,
                    )
            finally:
                (directory / "flip.stdout").write_text(captured.getvalue())
            flip_reply = loads(captured.getvalue())
            atomic_json(directory / "flip-result.json", flip_reply)
            reply = flip_reply
            if flip_exit == 0 and flip_reply["status"] == "succeeded":
                flip_completed = True
                phase = "challenge"
                record_progress(directory, progress, {
                    "step": "case4.flip", "phase": "completed", "request": flip_operation,
                    "current_action": "骰盅倒扣完成", "next_action": "重新定位白骰和骰盅",
                })
                print(f"[{operation}] 倒扣完成；重新定位白骰和骰盅，开始 {TARGET_TOTAL} 点挑战。",
                      file=sys.stderr, flush=True)
                game_args = copy(args)
                game_args.operation_id = game_operation
                record_progress(directory, progress, {
                    "step": "case4.challenge", "phase": "running", "request": game_operation,
                    "current_action": "抓盅罩骰、摇骰并累计点数", "next_action": "累计超过 7 后报总分",
                })
                reply, _ = case3.run_host(game_args)
                atomic_json(directory / "challenge-result.json", reply)
            elif flip_reply["status"] == "succeeded":
                raise CapabilityError("FLIP_RESULT_INCONSISTENT", "倒扣退出码与结果不一致",
                                      status="unknown")
    except KeyboardInterrupt:
        reply = failure(request, CapabilityError(
            "CLIENT_INTERRUPTED", "Case 4 已中断，请核对原阶段记录和机器人现场；不会自动重放。",
            status="unknown"), executed=None)
    except CapabilityError as exc:
        reply = failure(request, exc, executed=None)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError) as exc:
        reply = failure(request, CapabilityError("CASE4_IO_FAILED", str(exc), status="unknown"),
                        executed=None)

    reply = dict(reply, request_id=operation, capability="case4",
                 data=dict(reply.get("data") or {}), checks=dict(reply.get("checks") or {}))
    if flip_completed and reply.get("executed") is not None:
        reply["executed"] = True
    reply["checks"].update(
        cup_flip="completed" if flip_completed else "not_confirmed",
        task="case4_completed" if flip_completed and reply["status"] == "succeeded" else "case4_incomplete",
    )
    reply["data"].update(
        case=4, operation_id=operation, record_directory=str(directory),
        target_total=TARGET_TOTAL, forced_continue_max=FORCED_CONTINUE_MAX, policy=POLICY,
        phase_records=phase_records, last_phase=phase, paper_box_handled=False,
        flip_result=flip_reply,
    )
    atomic_json(directory / "result.json", reply)
    record_progress(directory, progress, {
        "outcome": reply["status"], "error": reply.get("error"), "result": reply["data"],
        "current_action": None, "next_action": None,
        "cumulative_total": reply["data"].get("final_total"),
    })
    return reply


def main(argv=None):
    command = parser()
    args = command.parse_args(argv)
    if args.describe:
        if args.execute or args.container:
            command.error("--describe 不能与 --execute 或 --container 同时使用")
        import json

        print(json.dumps(interface_description(), ensure_ascii=False, indent=2))
        return 0
    if args.container:
        case3.run_container()
        return 0
    if not args.execute:
        command.error("真机 Case 4 必须显式传入 --execute")
    args.operation_id = args.operation_id or "case4-" + uuid.uuid4().hex

    from bright2.contracts import CapabilityError, dumps, failure, identifier

    request = {"request_id": args.operation_id, "capability": "case4"}
    try:
        identifier(args.operation_id)
        reply = run_case(args)
    except CapabilityError as exc:
        reply = failure(request, exc, executed=None if exc.status == "unknown" else False)
    except (OSError, RuntimeError) as exc:
        reply = failure(request, CapabilityError("CASE4_IO_FAILED", str(exc), status="unknown"),
                        executed=None)
    print(dumps(reply))
    return {"succeeded": 0, "rejected": 2, "unknown": 3}.get(reply["status"], 1)


if __name__ == "__main__":
    raise SystemExit(main())
