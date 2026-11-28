"""Atoms for planning motion of the held cup."""
from atomic.common import call, plan_linear


def plan_cup_translation(controller, request_id, arm, calibration_id, delta_m):
    """Plan one displacement supplied by the caller in base_link, preserving orientation."""
    return plan_linear(controller, request_id, arm, calibration_id, delta_m)


def plan_cover(controller, request_id, arm, point, calibration_id):
    return call(controller, request_id, "motion.plan_cover", dict(
        arm=arm, frame=arm+"_neutral", position_m=point, calibration_id=calibration_id))
