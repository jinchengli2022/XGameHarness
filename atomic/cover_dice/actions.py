"""Atoms for planning motion of the held cup."""
from atomic.common import call, plan_linear


def plan_cup_translation(controller, request_id, arm, calibration_id, delta_m):
    """Plan one displacement supplied by the caller in base_link, preserving orientation."""
    return plan_linear(controller, request_id, arm, calibration_id, delta_m)


def plan_cover(controller, request_id, arm, point, calibration_id, *,
               motion_preference="distance_heading", path_style="lift_translate_lower", lift_height_m=.10,
               orientation_policy="free_cup_axis", joint4_motion_weight=1.5):
    inputs = dict(arm=arm, frame=arm+"_neutral", position_m=point, calibration_id=calibration_id,
                  path_style=path_style, lift_height_m=lift_height_m,
                  orientation_policy=orientation_policy, joint4_motion_weight=joint4_motion_weight)
    if motion_preference != "distance_heading":
        inputs["motion_preference"] = motion_preference
    return call(controller, request_id, "motion.plan_cover", inputs)
