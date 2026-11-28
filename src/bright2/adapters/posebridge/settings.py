"""Host-only PoseBridge settings. No ROS, NumPy or credentials required."""
import math
import json
from pathlib import Path
from bright2 import ROOT

DEFAULT_PATH = ROOT / "config.local.json"
from urllib.parse import urlsplit


DEFAULT_POSEBRIDGE = {
    "client_root": "/home/xr/code/PoseBridge_OneTime",
    "server": "http://127.0.0.1:8766",
    "timeout_s": 90,
    "max_pose_age_s": 15,
    "frame_id": "camera_head_front_color_optical_frame",
    "arm": "left",
    "target_offset_object_m": None,
}


def load_posebridge_settings(path):
    """Read only the perception subsection; Wall-X settings are independent."""
    try:
        raw = json.loads(Path(path).read_text())
    except json.JSONDecodeError:
        raise ValueError("根目录配置 JSON 格式无效") from None
    if not isinstance(raw, dict):
        raise ValueError("根目录配置必须为 JSON 对象")
    return validate_posebridge(raw.get("posebridge", {}))


def validate_posebridge(raw):
    if not isinstance(raw, dict) or set(raw) - set(DEFAULT_POSEBRIDGE):
        raise ValueError("posebridge 配置字段无效，请参照 config.example.json")
    cfg = {**DEFAULT_POSEBRIDGE, **raw}
    for key in ("client_root", "frame_id"):
        if not isinstance(cfg[key], str) or not cfg[key].strip():
            raise ValueError("posebridge." + key + " 必须为非空字符串")
    for key, limit in (("timeout_s", 120), ("max_pose_age_s", 60)):
        v = cfg[key]
        if type(v) not in (int, float) or not math.isfinite(v) or not 0 < v <= limit:
            raise ValueError(f"posebridge.{key} 必须在 (0, {limit}] 范围内")
    if cfg["arm"] not in ("left", "right"):
        raise ValueError("posebridge.arm 必须为 left 或 right")
    offset = cfg["target_offset_object_m"]
    if offset is not None and (not isinstance(offset, list) or len(offset) != 3 or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in offset)):
        raise ValueError("posebridge.target_offset_object_m 必须为 null 或三个有限数值（米）")
    try:
        url = urlsplit(cfg["server"])
        valid = (url.scheme in ("http", "https") and url.hostname and not url.username
                 and not url.password and not url.query and not url.fragment)
        url.port
    except (ValueError, TypeError, AttributeError):
        valid = False
    if not valid:
        raise ValueError("posebridge.server 必须为不含凭据的 HTTP(S) 地址")
    return cfg
