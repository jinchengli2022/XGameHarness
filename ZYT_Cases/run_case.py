#!/usr/bin/env python3
"""Run this local copy of Case 1/2/3/5/6 using the robot's existing harness."""

import argparse
import importlib
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import uuid


CASE_ROOT = Path(__file__).resolve().parent
CASES = (1, 2, 3, 5, 6)


def main(argv=None):
    command = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    command.add_argument("case", type=int, choices=CASES)
    command.add_argument("arm", choices=("auto", "left", "right"))
    command.add_argument("--execute", action="store_true", required=True,
                         help="执行所选 Case 的真机动作")
    command.add_argument("--operation-id", help="省略时自动生成新的操作 ID")
    command.add_argument("--host", default=os.environ.get(
        "ZYT_ROBOT_HOST", "xr@40.tcp.vip.cpolar.cn"))
    command.add_argument("--port", type=int, default=int(os.environ.get(
        "ZYT_ROBOT_PORT", "14895")))
    command.add_argument("--harness-root", default=os.environ.get(
        "ZYT_HARNESS_ROOT", "/home/xr/code/harness"))
    args, case_options = command.parse_known_args(argv)
    operation = args.operation_id or f"case{args.case}-{uuid.uuid4().hex}"
    case_args = [operation, args.arm, "--execute", *case_options]

    # Parse Case options locally. Importing a Case does not load ROS or move hardware.
    module = importlib.import_module(f"case{args.case}")
    parsed = module.parser().parse_args(case_args)
    if parsed.container:
        command.error("--container 是机器人容器内部入口")

    ssh = ["ssh", "-p", str(args.port), "-o", "BatchMode=yes"]
    remote = subprocess.check_output(
        [*ssh, args.host, "mktemp -d /tmp/posebridge-zyt-XXXXXXXX"], text=True,
    ).strip()
    if not re.fullmatch(r"/tmp/posebridge-zyt-[A-Za-z0-9]+", remote):
        raise RuntimeError("机器人返回的临时目录格式不符")

    interrupted = False
    try:
        subprocess.run([
            "scp", "-P", str(args.port), "-o", "BatchMode=yes",
            *(str(CASE_ROOT / f"case{number}.py") for number in CASES),
            str(CASE_ROOT / "dice_policy.py"),
            f"{args.host}:{remote}/",
        ], check=True)
        remote_command = (
            "cd " + shlex.quote(args.harness_root) + " && exec "
            + shlex.join([
                "env", f"ZYT_HARNESS_ROOT={args.harness_root}",
                "python3", "-u", f"{remote}/case{args.case}.py", *case_args,
            ])
        )
        print(f"Case {args.case}: operation_id={operation}, arm={args.arm}",
              file=sys.stderr, flush=True)
        # A foreground PTY preserves the host runner's existing SIGHUP/TERM handling.
        return subprocess.call([*ssh, "-tt", args.host, remote_command])
    except KeyboardInterrupt:
        interrupted = True
        print(f"已中断连接；运行记录：{args.harness_root}/.build/stages/{operation}",
              file=sys.stderr)
        return 130
    finally:
        if not interrupted:
            subprocess.run(
                [*ssh, args.host, shlex.join(["rm", "-rf", "--", remote])],
                check=False,
            )


if __name__ == "__main__":
    raise SystemExit(main())
