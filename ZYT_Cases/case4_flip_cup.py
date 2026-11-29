#!/usr/bin/env python3
"""Stable Agent-facing entry point for the Case 4 cup-flip workflow."""

import argparse
import json
import sys
import uuid


INTERFACE_NAME = "cup.flip_mouth_down"
INTERFACE_VERSION = 1


def interface_description():
    return {
        "schema_version": 1,
        "interface": INTERFACE_NAME,
        "interface_version": INTERFACE_VERSION,
        "entrypoint": "case4_flip_cup.py",
        "implementation": "case4_part.py",
        "effects": ["robot_motion", "gripper_motion", "home_motion"],
        "summary": "定位杯口朝上的骰盅，水平侧抓，翻转后下降 30 mm，松爪并回到 home。",
        "arguments": {
            "--execute": {
                "type": "boolean",
                "required_for_run": True,
                "description": "授权本次调用执行真机动作。",
            },
            "--operation-id": {
                "type": "string",
                "required": False,
                "default": "case4-flip-<uuid>",
                "description": "本次运行的唯一 ID；不得复用已有记录目录的 ID。",
            },
            "--arm": {
                "type": "string",
                "enum": ["auto", "left", "right"],
                "default": "right",
            },
            "--lift-height-m": {"type": "number", "default": 0.05},
            "--cup-height-m": {"type": "number", "default": 0.093},
            "--cup-radius-m": {"type": "number", "default": 0.035},
            "--cup-result-file": {
                "type": "path",
                "required": False,
                "description": "复用已成功的 perception.locate_object JSON；省略时自动定位。",
            },
            "--debug": {"type": "boolean", "default": False},
        },
        "workflow": [
            "raise_both_arms_above_home_before_observation",
            "locate_mouth_up_cup",
            "horizontal_side_grasp",
            "lift_clear",
            "move_to_flip_staging_pose",
            "rotate_to_maximum_reachable_inversion",
            "lower_0.03_m",
            "open_gripper",
            "home",
        ],
        "result": {
            "stdout": "exactly_one_json_object",
            "progress": "stderr",
            "capability": "case4_part",
            "statuses": ["succeeded", "failed", "rejected", "unknown"],
            "exit_codes": {
                "0": "succeeded",
                "1": "failed",
                "2": "rejected_or_cli_argument_error",
                "3": "unknown",
            },
        },
        "records": "/home/xr/code/harness/.build/stages/<operation_id>",
        "replay_policy": (
            "unknown 或中断后保留原 operation_id/request_id 核对记录和现场；"
            "不得换新 ID 盲目重放可能已经执行的动作。"
        ),
        "integration_scope": "ZYT Case workflow facade; not registered as a shared atomic capability",
    }


def parser():
    command = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = command.add_mutually_exclusive_group(required=True)
    mode.add_argument("--describe", action="store_true",
                      help="输出机器可读接口描述，不连接机器人")
    mode.add_argument("--execute", action="store_true",
                      help="授权执行真机倒扣流程")
    command.add_argument("--operation-id", help="省略时自动生成唯一运行 ID")
    command.add_argument("--arm", choices=("auto", "left", "right"), default="right",
                         help="默认 right；auto 按定位结果选臂")
    command.add_argument("--debug", action="store_true",
                         help="使用 harness 的单次调试限速")
    command.add_argument("--lift-height-m", type=float, default=0.05,
                         help="抓住后沿 base_link +Z 脱桌的距离，默认 0.05 m")
    command.add_argument("--cup-height-m", type=float, default=0.093,
                         help="骰盅从封闭底到杯口的高度，默认 0.093 m")
    command.add_argument("--cup-radius-m", type=float, default=0.035,
                         help="杯口半径，默认 0.035 m")
    command.add_argument("--cup-result-file",
                         help="复用已成功的 perception.locate_object 请求 JSON")
    return command


def run_flip_cup(*, execute, operation_id=None, arm="right", debug=False,
                 lift_height_m=0.05, cup_height_m=0.093, cup_radius_m=0.035,
                 cup_result_file=None):
    """Run the existing workflow and return its process-style exit code.

    Progress remains on stderr. The delegated workflow writes exactly one final
    harness result object to stdout.
    """
    if not execute:
        raise ValueError("run_flip_cup requires execute=True")

    operation = operation_id or "case4-flip-" + uuid.uuid4().hex
    case_arguments = [
        operation,
        arm,
        "--execute",
        "--lift-height-m", str(lift_height_m),
        "--cup-height-m", str(cup_height_m),
        "--cup-radius-m", str(cup_radius_m),
    ]
    if debug:
        case_arguments.append("--debug")
    if cup_result_file is not None:
        case_arguments.extend(("--cup-result-file", str(cup_result_file)))

    print(
        f"[{operation}] {INTERFACE_NAME} -> case4_part，arm={arm}",
        file=sys.stderr,
        flush=True,
    )
    from case4_part import main as run_case4_part

    return run_case4_part(case_arguments)


def main(argv=None):
    args = parser().parse_args(argv)
    if args.describe:
        print(json.dumps(interface_description(), ensure_ascii=False, indent=2))
        return 0
    return run_flip_cup(
        execute=args.execute,
        operation_id=args.operation_id,
        arm=args.arm,
        debug=args.debug,
        lift_height_m=args.lift_height_m,
        cup_height_m=args.cup_height_m,
        cup_radius_m=args.cup_radius_m,
        cup_result_file=args.cup_result_file,
    )


if __name__ == "__main__":
    raise SystemExit(main())
