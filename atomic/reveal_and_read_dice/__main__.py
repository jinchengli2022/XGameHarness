"""阶段 4 保持夹持，同步上抬、侧移和侧倾，拍照读点后停留，等待阶段 5 重新罩骰。"""
import math
import sys

from atomic.common import StepFailed, arm_stage_args, call, launch
from bright2.contracts import result
from .lift_cup import lift_cup
from .recognize_dice import recognize_dice


def reveal(controller, operation, arm, height_m, calibration_id, tilt_deg=45., lateral_m=.1):
    arm_sign = 1. if arm == 'left' else -1.
    offset_y = arm_sign * lateral_m
    roll_deg = -arm_sign * math.copysign(1., lateral_m) * tilt_deg
    print(f"[{operation}] 同步上抬 {height_m*1000:g} mm、沿网页 Y 轴侧移 {offset_y*1000:+g} mm、绕网页 X 轴侧倾 {roll_deg:+g}°，连续完成",
          file=sys.stderr, flush=True)
    lift_cup(controller, operation, arm, height_m, calibration_id,
             execute=True, tilt_deg=tilt_deg, lateral_m=lateral_m)
    position_error = None
    try:
        call(controller, operation + "-die", "perception.locate_object", {"object": "white_die"})
    except StepFailed as exc:
        position_error = exc.reply.get("error")
        print(f"[{operation}] 白骰位置未刷新，继续拍照读点。", file=sys.stderr, flush=True)

    read_error = None
    try:
        reading = recognize_dice(controller, operation)
        data = {k: v for k, v in reading["data"].items() if k != "annotated_image_base64"}
    except StepFailed as exc:
        read_error = exc.reply.get("error")
        data = dict(exc.reply.get("data") or {}, dice=[])
    dice = data.get("dice", [])
    values = [str(d["value"]) if d.get("value") is not None else "未读出" for d in dice]
    print(f"[{operation}] 骰子点数 {'、'.join(values) if values else '未读出'}", file=sys.stderr, flush=True)
    data.update(read_error=read_error, position_error=position_error, cup_replaced=False, awaiting_replace=True)
    if controller.publish:
        controller.publish(dict(step="perception.recognize_dice", phase="unknown" if read_error else "observed",
                                dice_result=data, request=operation + "-read"))
    complete = bool(dice) and all(d.get("value") is not None for d in dice) and read_error is None
    data.update(read_complete=complete)
    reply = result(dict(request_id=operation, capability="reveal_and_read_dice"),
                   "succeeded" if complete else "unknown", executed=True, data=data,
                   checks={"motion": "completed", "dice_read": "completed" if complete else "unknown"})
    reply["completion"] = "dice_read_cup_raised" if complete else "cup_raised_read_unknown"
    if controller.publish:
        controller.publish(dict(dice_result=data, completion=reply["completion"]))
    print(f"[{operation}] 骰盅保持抬起和侧移后的姿态，夹爪保持夹持；阶段 5 将重新定位白骰并罩骰。", file=sys.stderr, flush=True)
    return reply


def main():
    args = arm_stage_args(description=__doc__, prompt="持盅臂 left 或 right：",
                          prefix="reveal", longest_suffix="-reveal-plan", lift=True)
    launch("reveal_and_read_dice", args, height_m=args.height_m,
           tilt_deg=args.tilt_deg, lateral_m=args.lateral_m, calibration_id=args.calibration_id)


if __name__ == "__main__":
    main()
