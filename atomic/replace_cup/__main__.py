"""阶段 5 重新定位白底黑点骰子，罩骰后松爪让杯沿自然落桌，再原位夹紧。"""
import sys

from atomic.common import arm_stage_args, launch
from atomic.cover_dice.__main__ import cover
from atomic.grasp_cup.actions import locate_die
from .actions import settle_and_regrasp


def replace(controller, operation, arm):
    print(f"[{operation}] 重新定位白底黑点骰子，红底白字骰子不作为目标。",
          file=sys.stderr, flush=True)
    # white_die selects the white body / black pips target in PoseBridge.
    # Every invocation captures a new observation; old coordinates are not used.
    observed = locate_die(controller, operation + "-die")["data"]
    frame = arm + "_neutral"
    white_die = dict(frame=frame, position_m=observed["object_frames"][frame]["xyz_m"],
                     observation_id=observed["observation_id"], calibration_id=observed["calibration_id"])
    reply = cover(controller, operation, arm, white_die, stage="05_replace_cup")
    regrasp = settle_and_regrasp(controller, operation, arm, reply['table']['plane'])
    reply.update(completion="cup_replaced_and_regrasped", cup_replaced=True, white_die=white_die,
                 regrasp=regrasp, gripper_status=regrasp['close']['gripper_status'], grasp_check='not_performed',
                 grasp=dict(arm=arm, operation_id=operation, request_id=operation + '-close'))
    if controller.publish:
        controller.publish(dict(completion=reply["completion"], cup_replaced=True))
    print(f"[{operation}] 罩骰、松爪等待与二次闭爪命令已完成，夹爪保持闭合。", file=sys.stderr, flush=True)
    return reply


def main():
    args = arm_stage_args(description=__doc__, prompt="持盅臂 left 或 right：",
                          prefix="replace", longest_suffix="-cover")
    launch("replace_cup", args)


if __name__ == "__main__":
    main()
