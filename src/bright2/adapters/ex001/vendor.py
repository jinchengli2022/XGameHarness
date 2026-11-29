"""Reviewed vendor loader."""
import hashlib
from pathlib import Path
from types import ModuleType

VENDOR_SCRIPT = Path("/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/infer_session.py")
VENDOR_SHA = "2395efbc7f013e647e3714346760119ef73cc9e9948a7f87d580d952801c25a3"


def load_vendor(path=VENDOR_SCRIPT):
    source = path.read_bytes()
    if hashlib.sha256(source).hexdigest() != VENDOR_SHA:
        raise RuntimeError("厂商回零脚本版本已变化，需要重新核对；未发送机器人命令")
    module = ModuleType("bright2_reviewed_homing_vendor")
    exec(compile(source, str(path), "exec"), module.__dict__)
    return module  # Definitions only; _Services() is the first ROS operation.

