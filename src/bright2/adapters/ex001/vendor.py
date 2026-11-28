"""Reviewed vendor loader and control-session collision guards."""
import hashlib
from pathlib import Path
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
