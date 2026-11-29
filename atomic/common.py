"""Stage arguments and checked calls into the foreground ROS worker."""
import argparse
import json
import os
from pathlib import Path
import time
import re
import sys
import uuid

class StepFailed(Exception):
    def __init__(self, reply):
        super().__init__(reply.get("error") or reply["status"])
        self.reply = reply


def launch(task, args, **inputs):
    from bright2.agent.foreground import run_job
    from bright2.contracts import CapabilityError, failure, result
    try:
        reply = run_job(task, args.operation_id, args.arm, inputs, execute=True, debug_speed=args.debug)
    except KeyboardInterrupt:
        print(json.dumps({"stage": task, "operation_id": args.operation_id, "status": "unknown",
                          "error": "终端已中断，请按操作记录核对最后一步。"}, ensure_ascii=False), flush=True)
        raise SystemExit(130) from None
    except CapabilityError as exc:
        reply = failure({"request_id": args.operation_id, "capability": task}, exc,
                        executed=None if exc.status == "unknown" else False)
    except (RuntimeError, OSError) as exc:
        reply = result({"request_id": args.operation_id, "capability": task}, "unknown", executed=None,
                       error={"code": "STAGE_IO_FAILED", "message": str(exc)})
    print(json.dumps(reply, ensure_ascii=False), flush=True)
    if reply["status"] in ("failed", "unknown", "rejected"):
        raise SystemExit({"unknown": 3, "rejected": 2}.get(reply["status"], 1))
    return reply


def call(controller, request_id, capability, inputs, *, execute=False, accept_unknown=None):
    reply = controller.invoke(request_id, capability, inputs, execute)
    if reply["status"] in ("succeeded", "planned", "observed"):
        return reply
    if accept_unknown is not None and accept_unknown(reply):
        return reply
    raise StepFailed(reply)


def plan_linear(controller, request_id, arm, calibration_id, delta_m, *, interpolate_cartesian=True):
    inputs = {
        "arm": arm, "frame": "base_link", "delta_m": delta_m, "calibration_id": calibration_id,
    }
    if not interpolate_cartesian:
        inputs["interpolate_cartesian"] = False
    return call(controller, request_id, "motion.plan_linear", inputs)


def execute_plan(controller, request_id, plan_id, *, execute):
    return call(controller, request_id, "motion.execute", {"plan_id": plan_id}, execute=execute)


def display_status(filename, **data):
    """Send optional terminal status to the workspace display."""
    folder = Path(__file__).resolve().parents[1] / ".build/dashboard"
    dest = folder / filename
    try:
        if folder.is_dir():
            tmp = dest.with_suffix(f".{os.getpid()}.tmp")
            tmp.write_text(json.dumps(dict(data, started=time.time())))
            tmp.replace(dest)
    except OSError:
        pass
    return dest


def arm_stage_args(*, description, prompt, prefix, longest_suffix, lift=False):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--debug", action="store_true", help="本次执行使用原 harness 速度上限")
    parser.add_argument("--execute", action="store_true", required=True)
    parser.add_argument("operation_id", help="本次操作 ID")
    parser.add_argument("arm", choices=("left", "right"))
    if lift:
        import hashlib
        calibration = Path(__file__).resolve().parents[1] / "calibration/urdf-fixed.json"
        parser.add_argument("height_m", type=float, nargs="?", default=.1)
        parser.add_argument("calibration_id", nargs="?", default=hashlib.sha256(calibration.read_bytes()).hexdigest())
        parser.add_argument("--tilt-deg", type=float, default=45., help="与上抬和侧移同时完成的侧倾角度，封闭杯底朝侧移方向倾斜")
        parser.add_argument("--lateral-m", type=float, default=.1, help="沿网页 Y 轴向持盅臂一侧移动的距离，单位米；负数反向")
    argv = sys.argv[1:]
    if not argv or argv == ["--debug"]:
        if not sys.stdin.isatty():
            parser.error("非交互调用需要 --execute OPERATION_ID ARM")
        print(description, file=sys.stderr)
        print(prompt, end="", file=sys.stderr, flush=True)
        operation = prefix + "-" + uuid.uuid4().hex
        pid = os.getpid()
        status = display_status(f"prompt-{pid}.json", task={"reset":"release_and_home","grasp":"grasp_cup","cover":"cover_dice","shake":"shake_cup","reveal":"reveal_and_read_dice","replace":"replace_cup"}[prefix],
                                operation=operation, pid=pid, process_start=Path("/proc/self/stat").read_text().rsplit(")",1)[1].split()[19])
        try:
            argv = [*argv, "--execute", operation, input().strip()]
            if lift:
                print("提盅高度 mm，回车使用 100：", end="", file=sys.stderr, flush=True)
                height = input().strip()
                print("向持盅臂一侧侧移 mm，回车使用 100：", end="", file=sys.stderr, flush=True)
                lateral = input().strip()
                print("同步侧倾角度 °，回车使用 45：", end="", file=sys.stderr, flush=True)
                tilt = input().strip()
                argv.extend((str(float(height) / 1000 if height else .1), "--tilt-deg", tilt or "45",
                             "--lateral-m", str(float(lateral) / 1000 if lateral else .1)))
        finally:
            try:
                status.unlink(missing_ok=True)
            except OSError:
                pass
    args = parser.parse_args(argv)
    if len(args.operation_id) > 80 - len(longest_suffix) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", args.operation_id):
        parser.error("操作 ID 长度或字符无效")
    print(f"operation={args.operation_id} arm={args.arm}", file=sys.stderr, flush=True)
    if args.debug:
        print("本次使用 harness 调试限速。", file=sys.stderr, flush=True)
    return args


if __name__ == "__main__":
    task, message = sys.argv[1:]
    display_status("placeholder.json", task=task, message=message)
    print(message, file=sys.stderr)
    raise SystemExit(78)
