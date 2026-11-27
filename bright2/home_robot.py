"""Standalone EX001 homing, streamed by tools/home_robot.sh into the container."""
import argparse
import hashlib
from pathlib import Path
import signal
import sys
from types import ModuleType

VENDOR_SCRIPT = Path("/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/infer_session.py")
VENDOR_SHA = "2395efbc7f013e647e3714346760119ef73cc9e9948a7f87d580d952801c25a3"
GATE = Path("/tmp/bright2-manual/control.sock")


def load_vendor(path=VENDOR_SCRIPT):
    source = path.read_bytes()
    if hashlib.sha256(source).hexdigest() != VENDOR_SHA:
        raise RuntimeError("厂商回零脚本版本已变化，需要重新核对；未发送机器人命令")
    module = ModuleType("bright2_reviewed_homing_vendor")
    exec(compile(source, str(path), "exec"), module.__dict__)
    return module  # Definitions only; _Services() is the first ROS operation.


def require_no_launcher():
    # An attached launcher may home on exit itself. Do not race its cleanup
    # or send a second home when this script's STOP closes its manual gate.
    if GATE.exists():
        raise RuntimeError("手动会话仍在运行，请先 /quit 并等待退出完成，再运行回零脚本")
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = path.read_bytes().split(b"\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if any(arg.endswith((b"/start_ex001.py", b"/start_desktop.py", b"/infer_session.py"))
               for arg in args):
            raise RuntimeError("推理启动器尚未退出，请先结束会话并等待清理/回零完成")


def home(services, vendor):
    print("STOP → CLOSE → 全关节回零（mode 11）→ 空闲（mode 1）", flush=True)
    failures = []
    for command, name in ((vendor.STOP, "STOP"), (vendor.CLOSE, "CLOSE")):
        try:
            if not services.infer_cmd(command):
                failures.append(name)
        except Exception:
            failures.append(name)
    if failures:
        raise RuntimeError(" / ".join(failures) + " 未成功；未执行回零")
    if not services.teleop_forwarding(False):
        raise RuntimeError("关闭遥操作转发失败；未执行回零")
    if not services.switch_mode(vendor.MODE_IDLE):
        raise RuntimeError("切换空闲模式失败；未执行回零")
    if not services.enable_hardware():
        raise RuntimeError("硬件使能失败；未执行回零")
    finished = False
    try:
        if not services.home():
            raise RuntimeError("回零失败或超时，未确认 FINISH/空闲状态")
        finished = True
    finally:
        if not finished:
            # Vendor home() leaves mode 11 on planner timeout/error. Request
            # IDLE on failure/interruption rather than leaving it running.
            try:
                if not services.switch_mode(vendor.MODE_IDLE):
                    raise RuntimeError("IDLE returned false")
                print("已请求切回空闲模式；本次回零未成功。", file=sys.stderr)
            except Exception:
                print("切回空闲模式未确认成功，请检查机器人停止状态。", file=sys.stderr)
    print("回零完成，已切回空闲模式。", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="EX001 独立全关节回零；无需 API Key 或 install")
    parser.add_argument("--dry-run", action="store_true", help="只校验厂商脚本，不创建 ROS 节点或发送命令")
    args = parser.parse_args(argv)
    services = None
    previous_term = None
    try:
        vendor = load_vendor()
        if args.dry_run:
            print("预检通过：mode 11 全关节回零；未调用 ROS/API，未启动运动。")
            return 0
        require_no_launcher()
        def interrupt(_signum, _frame):
            raise KeyboardInterrupt
        previous_term = signal.signal(signal.SIGTERM, interrupt)
        services = vendor._Services()
        home(services, vendor)
        return 0
    except KeyboardInterrupt:
        print("回零流程被中断，未确认完成。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"回零失败：{exc}", file=sys.stderr)
        return 1
    finally:
        try:
            if services is not None:
                services.destroy()
        finally:
            if previous_term is not None:
                signal.signal(signal.SIGTERM, previous_term)


if __name__ == "__main__":
    raise SystemExit(main())
