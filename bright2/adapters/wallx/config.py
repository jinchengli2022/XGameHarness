"""Validate the opt-in profile before the vendor constructs a robot client."""
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class ManualOptions:
    socket_path: str
    execute_steps: int = 8
    prediction_steps: int = 32


def validate_manual_profile(model_info):
    params = model_info.infer_params
    ap = params.get("async_params", {})
    raw = ap.get("bright2_manual")
    if raw is None:
        return None
    if not isinstance(raw, dict) or type(raw.get("enabled")) is not bool:
        raise ValueError("bright2_manual requires a boolean enabled field")
    if not raw["enabled"]:
        if set(raw) != {"enabled"}:
            raise ValueError("disabled bright2_manual cannot carry options")
        return None
    if set(raw) - {"enabled", "socket_path", "execute_steps"}:
        raise ValueError("unknown bright2_manual option")
    if (model_info.infer_type != "sync" or ap.get("algorithm") != "sync"
            or str(model_info.robot_type).lower() != "ex001"
            or model_info.robot_mode != "end_pose"):
        raise ValueError("manual mode requires EX001 end_pose sync + algorithm=sync")
    if (ap.get("api_schema") != "public_v2"
            or ap.get("embodiment") != "quanta_x1_pro/gripper-g"
            or ap.get("normalization") != "provided"):
        raise ValueError("manual mode requires public_v2 quanta_x1_pro/gripper-g provided")
    if ap.get("return_body") != {"car_pose": False, "head_pose": False, "lift": False}:
        raise ValueError("initial manual mode requires all return_body fields false")
    execute_steps = raw.get("execute_steps", 8)
    if (params.get("action_horizon") != 32 or type(params.get("action_horizon")) is not int
            or type(execute_steps) is not int or not 1 <= execute_steps <= 32):
        raise ValueError("manual mode requires 32 predicted / 1..32 executed model steps")
    if type(ap.get("use_history", True)) is not bool:
        raise ValueError("use_history must be a boolean")
    forbidden = {"use_rtc", "rtc_mode", "prev_action_chunk", "inference_delay",
                 "execute_horizon", "takeover_guard", "history_sync", "dualhead_sync",
                 "b7_sync", "b7_continuous_rtc", "continuous_rtc", "history"}
    if forbidden.intersection(ap) or params.get("ar_stream") or ap.get("use_agent"):
        raise ValueError("manual mode cannot use RTC, streaming, B7, guard or agent profiles")
    if params.get("cb_history", "off") != "off" or ap.get("cb_history", "off") != "off":
        raise ValueError("manual mode requires cb_history=off")
    path = raw.get("socket_path")
    if (not isinstance(path, str) or not Path(path).is_absolute()
            or len(path.encode()) > 100 or "\x00" in path):
        raise ValueError("socket_path must be an absolute Unix socket path of <=100 bytes")
    return ManualOptions(path, execute_steps=execute_steps)
