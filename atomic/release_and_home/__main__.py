"""Release one gripper, then execute the empty-load project home."""

from atomic.common import arm_stage_args, launch, call, execute_plan
from atomic.grasp_cup.actions import set_gripper


def release_and_home(controller, operation, arm):
    opened = set_gripper(controller, operation + "-release", arm, "open", execute=True)
    feedback = opened["data"]
    if feedback.get("arm") != arm or feedback.get("gripper_status") != "open_reached":
        raise ValueError("未收到所选夹爪张开到位反馈，已在回零前停止。")

    plan = call(controller, operation + "-home-plan", "motion.plan_home", {"load": "empty"})
    home = execute_plan(controller, operation + "-home-execute", plan["data"]["plan_id"], execute=True)
    if home["data"].get("motion_complete") is not True:
        raise ValueError("未收到回零完成反馈，请按原请求 ID 查询状态。")
    return {
        "stage": "00_release_and_home", "status": "completed",
        "operation_id": operation, "opened_gripper": arm, "gripper_status": "open_reached",
        "home": home["data"],
    }


def main():
    args = arm_stage_args(
        description="松开所选夹爪，按空载流程将双臂、升降和头部复位。",
        prompt="选择要松开的夹爪（另一侧应空载）。输入 left 或 right：",
        prefix="reset", longest_suffix="-home-execute",
    )
    launch("release_and_home", args)


if __name__ == "__main__":
    main()
