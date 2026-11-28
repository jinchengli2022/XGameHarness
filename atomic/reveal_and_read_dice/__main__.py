"""阶段 4 保持夹持，提盅并稍作旋转，读点后输出日志，再盖回原位。"""
import sys

from atomic.common import StepFailed, arm_stage_args, call, launch
from bright2.contracts import result
from .lift_cup import lift_cup, replace_cup
from .recognize_dice import recognize_dice


def reveal(controller, operation, arm, height_m, calibration_id, tilt_deg=20.):
    lift_cup(controller, operation, arm, height_m, calibration_id, execute=True, tilt_deg=tilt_deg)
    position_error = None
    try:
        call(controller, operation + "-die", "perception.locate_object", {"object": "white_die"})
    except StepFailed as exc:
        position_error = exc.reply.get("error")
        print(f"[{operation}] 白骰位置未刷新，继续拍照读点。", file=sys.stderr, flush=True)

    read_error = None
    try:
        reading = recognize_dice(controller, operation)
        data = dict(reading["data"])
    except StepFailed as exc:
        read_error = exc.reply.get("error")
        data = {"dice": []}
    dice = data.get("dice", [])
    values = [str(d["value"]) if d.get("value") is not None else "未读出" for d in dice]
    print(f"[{operation}] 骰子点数 {'、'.join(values) if values else '未读出'}", file=sys.stderr, flush=True)
    data.update(read_error=read_error, position_error=position_error)
    if controller.publish:
        controller.publish(dict(step="perception.recognize_dice", phase="observed",
                                dice_result=data, request=operation + "-read"))
    # Recognition uncertainty is recorded before replacing the cup.
    try:
        replace_cup(controller, operation, arm, execute=True)
    except StepFailed as exc:
        exc.reply["data"].update(dice_result=data, cup_replaced=False)
        raise
    complete = bool(dice) and all(d.get("value") is not None for d in dice) and read_error is None
    data.update(cup_replaced=True, read_complete=complete)
    reply = result(dict(request_id=operation, capability="reveal_and_read_dice"),
                   "succeeded" if complete else "unknown", executed=True, data=data,
                   checks={"motion": "completed", "dice_read": "completed" if complete else "unknown"})
    reply["completion"] = "dice_read_and_recovered" if complete else "cup_recovered_read_unknown"
    if controller.publish:
        controller.publish(dict(dice_result=data, completion=reply["completion"]))
    print(f"[{operation}] 骰盅已盖回提盅前的位置，夹爪保持夹持。", file=sys.stderr, flush=True)
    return reply


def main():
    args = arm_stage_args(description=__doc__, prompt="持盅臂 left 或 right：",
                          prefix="reveal", longest_suffix="-replace-plan", lift=True)
    launch("reveal_and_read_dice", args, height_m=args.height_m,
           tilt_deg=args.tilt_deg, calibration_id=args.calibration_id)


if __name__ == "__main__":
    main()
