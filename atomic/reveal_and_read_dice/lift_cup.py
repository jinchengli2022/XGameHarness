"""Raise and tilt the held cup, retaining its original pose for replacement."""
from atomic.common import call, execute_plan


def lift_cup(controller, request_id, arm, height_m, calibration_id, *, execute, tilt_deg=20.):
    plan = call(controller, request_id + "-reveal-plan", "motion.plan_reveal_cup", {
        "arm": arm, "height_m": height_m, "tilt_deg": tilt_deg, "calibration_id": calibration_id,
    })
    return execute_plan(controller, request_id + "-lift", plan["data"]["plan_id"], execute=execute)


def replace_cup(controller, request_id, arm, *, execute):
    plan = call(controller, request_id + "-replace-plan", "motion.plan_replace_cup", {"arm": arm})
    return execute_plan(controller, request_id + "-replace", plan["data"]["plan_id"], execute=execute)
