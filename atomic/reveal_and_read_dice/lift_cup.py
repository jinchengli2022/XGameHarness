"""Raise and tilt the held cup, retaining its original pose for replacement."""
from atomic.common import call, execute_plan


def lift_cup(controller, request_id, arm, height_m, calibration_id, *, execute, tilt_deg=45., lateral_m=.1):
    plan = call(controller, request_id + "-reveal-plan", "motion.plan_reveal_cup", {
        "arm": arm, "height_m": height_m, "tilt_deg": tilt_deg, "lateral_m": lateral_m, "calibration_id": calibration_id,
    })
    return execute_plan(controller, request_id + "-lift", plan["data"]["plan_id"], execute=execute)


def replace_cup(controller, request_id, arm, *, execute, restore_position=True,
                target_position_base_m=None, target_die_base_m=None):
    inputs = {"arm": arm}
    if not restore_position:
        inputs["restore_position"] = False
    if target_position_base_m is not None:
        inputs["target_position_base_m"] = target_position_base_m
    if target_die_base_m is not None:
        inputs["target_die_base_m"] = target_die_base_m
    plan = call(controller, request_id + "-replace-plan", "motion.plan_replace_cup", inputs)
    return execute_plan(controller, request_id + "-replace", plan["data"]["plan_id"], execute=execute)
