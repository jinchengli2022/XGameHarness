"""Run the grasp stage up to completion of the close command."""

import sys

from atomic.common import arm_stage_args, launch, execute_plan
from bright2.contracts import CapabilityError, ID, POINT, validate
from .actions import locate_cup, locate_die, plan_grasp, set_gripper


def grasp(controller, operation, arm):
    frame = arm + "_neutral"
    die = locate_die(controller, operation + "-die")["data"]
    point = die.get("object_frames", {}).get(frame, {}).get("xyz_m")
    validate(point, POINT, f"白骰 {frame} 坐标")
    validate(die.get("observation_id"), ID, "白骰观测 ID")
    data = locate_cup(controller, operation + "-locate")["data"]
    matrix = data.get("object_frames", {}).get(frame, {}).get("matrix")
    calibration = data.get("calibration_id")
    if matrix is None or not calibration:
        raise CapabilityError("CUP_POSE_MISSING", f"本次定位缺少 {frame} 下的骰盅完整位姿或标定 ID。")
    if die.get("calibration_id") != calibration:
        raise CapabilityError("CALIBRATION_MISMATCH", "白骰与骰盅观测使用了不同的标定。")
    white_die = dict(frame=frame, position_m=point, observation_id=die["observation_id"],
                     calibration_id=calibration)
    origin = [row[3] for row in matrix[:3]]
    opening = [row[2] for row in matrix[:3]]
    controller.grasp_origin_offset_m = data["cup_origin_offset_from_base_m"]

    print(f"[{operation}] {frame} 骰盅位姿原点 {origin} m，杯口方向 {opening}", file=sys.stderr, flush=True)
    set_gripper(controller, operation + "-open", arm, "open", execute=True)
    plan = plan_grasp(controller, operation + "-plan", arm, calibration, origin, opening)
    summary = plan["data"].get("summary", {})
    ik = summary.get("ik", {})
    controller.tcp_to_side_grasp = summary.get("tcp_to_side_grasp")
    if ik.get("grasp_mode") == "downward":
        print(f"[{operation}] 选用斜向下抓握，相对水平面向下 {ik['pitch_down_deg']:.2f}°", file=sys.stderr, flush=True)
    if "angle_to_base_line_deg" in ik:
        print(f"[{operation}] 进近方向与臂基座→位姿原点夹角 {ik['angle_to_base_line_deg']:.2f}°，"
              f"绕杯轴偏转 {ik['cup_azimuth_deg']:+.2f}°，沿该方向过位姿原点 {1000*summary['insertion_depth_m']:g} mm 后闭爪",
              file=sys.stderr, flush=True)
    execute_plan(controller, operation + "-approach", plan["data"]["plan_id"], execute=True)
    close = set_gripper(controller, operation + "-close", arm, "close", execute=True)
    return {
        "stage": "01_grasp_cup", "status": "completed", "completion": "close_command_completed",
        "operation_id": operation, "arm": arm, "calibration_id": calibration, "grasp_reference": "model_origin",
        "white_die": white_die, "gripper_status": close["data"]["gripper_status"], "grasp_check": "not_performed",
    }


def main():
    args = arm_stage_args(
        description="阶段 1 先定位白骰和骰盅，再打开所选空夹爪、规划进近并闭合夹爪。",
        prompt="使用哪一侧空夹爪？输入 left 或 right：", prefix="grasp", longest_suffix="-approach",
    )
    launch("grasp_cup", args)


if __name__ == "__main__":
    main()
