from bright2 import ROOT
"""Persistent host settings -> native client config; no ROS or network imports."""
import json
import math
from pathlib import Path
from urllib.parse import urlsplit
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from bright2.adapters.posebridge.settings import validate_posebridge

SETTINGS_VERSION = 4  # Includes persistent exit-homing support.
DEFAULT_PATH = ROOT / "config.local.json"
DEFAULTS = {
    "robot_type": "ex001",
    "embodiment": "quanta_x1_pro/gripper-g",
    "api_key": "",
    "model_address": "wss://maas-api.x2robot.com/v1/vla/wallx",
    "prediction_steps": 32,
    "execute_steps": 8,
    "use_history": True,
    "home_on_stop": True,
    "control_dt": 0.005,
    "interpolate_multiplier": 7,
    "posebridge": DEFAULT_POSEBRIDGE,
    "case1": None,  # Ignored legacy field; retained only to read existing local configurations.
}


def load_settings(path, *, require_key=False):
    try:
        raw = json.loads(Path(path).read_text())
    except FileNotFoundError:
        raise ValueError(f"配置不存在：{path}；先运行 bash tools/dev/run_manual_robot.sh --init-config") from None
    except json.JSONDecodeError as exc:
        raise ValueError(f"配置 JSON 格式错误：第 {exc.lineno} 行，第 {exc.colno} 列") from None
    if not isinstance(raw, dict) or set(raw) - set(DEFAULTS):
        raise ValueError("配置必须是 JSON 对象，字段请参照 config.example.json")
    settings = {**DEFAULTS, **raw}
    if settings['case1'] is not None and not isinstance(settings['case1'], dict):
        raise ValueError('case1 必须是 null 或主机任务配置对象')
    settings["posebridge"] = validate_posebridge(settings["posebridge"])
    if settings["robot_type"] != "ex001":
        raise ValueError("当前实机适配只支持 robot_type=ex001；其他机型尚未实现")
    if settings["embodiment"] != "quanta_x1_pro/gripper-g":
        raise ValueError("当前 EX001 双 G 夹爪要求 embodiment=quanta_x1_pro/gripper-g")
    if not isinstance(settings["api_key"], str):
        raise ValueError("api_key 必须是字符串")
    settings["api_key"] = settings["api_key"].strip()
    if require_key and not settings["api_key"]:
        raise ValueError(f"请先在 {path} 填写 api_key；保存后无需重复输入")
    if type(settings["prediction_steps"]) is not int or settings["prediction_steps"] != 32:
        raise ValueError("当前 API 预测段固定按 32 步校验；请保持 prediction_steps=32")
    if type(settings["execute_steps"]) is not int or not 1 <= settings["execute_steps"] <= 32:
        raise ValueError("execute_steps 必须是 1..32 的整数")
    for name in ("use_history", "home_on_stop"):
        if type(settings[name]) is not bool:
            raise ValueError(f"{name} 必须为 true 或 false")
    for name in ("control_dt", "interpolate_multiplier"):
        value = settings[name]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} 必须是有限正数")
    if settings["interpolate_multiplier"] < 1:
        raise ValueError("interpolate_multiplier 必须 >= 1")
    address = settings["model_address"]
    if not isinstance(address, str):
        raise ValueError("model_address 必须是 WebSocket 地址")
    try:
        url = urlsplit(address)
        valid = (url.scheme in ("ws", "wss") and url.hostname and not url.username
                 and not url.password and not url.query and not url.fragment)
        url.port  # Validate numeric/range without including the input in errors.
    except ValueError:
        valid = False
    if not valid:
        raise ValueError("model_address 必须是 ws/wss 地址；密钥单独放 api_key")
    return settings


def native_config(settings):
    return {
        "control_dt": settings["control_dt"], "action_horizon": settings["prediction_steps"],
        "interpolate_multiplier": settings["interpolate_multiplier"],
        "async_params": {
            "algorithm": "sync", "api_schema": "public_v2",
            "embodiment": settings["embodiment"], "normalization": "provided",
            "return_body": {"car_pose": False, "head_pose": False, "lift": False},
            "use_history": settings["use_history"],
            "api_key": settings["api_key"],
            "bright2_manual": {"enabled": True, "execute_steps": settings["execute_steps"],
                               "socket_path": "/tmp/bright2-manual/control.sock"},
        },
    }


def summarize(settings):
    return (f"机器人 {settings['robot_type']}（{settings['embodiment']}）；"
            f"预测 {settings['prediction_steps']} 步，每轮执行 {settings['execute_steps']} 步；"
            f"history={'开启' if settings['use_history'] else '关闭'}；"
            f"退出回零={'开启（mode 11 全关节）' if settings['home_on_stop'] else '关闭'}；"
            f"control_dt={settings['control_dt']}，插值倍率={settings['interpolate_multiplier']}")
