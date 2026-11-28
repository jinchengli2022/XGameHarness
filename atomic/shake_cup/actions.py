"""EX001 wrist-shake planning for a held cup."""
from atomic.common import call


def plan_wrist_shake(controller, request_id, arm, amplitude_deg, frequency_hz, cycles):
    return call(controller, request_id, "motion.plan_wrist_shake", {
        "arm": arm, "amplitude_deg": amplitude_deg, "frequency_hz": frequency_hz, "cycles": cycles,
    })


def plan_two_joint_shake(controller, request_id, arm):
    return call(controller, request_id, "motion.plan_two_joint_shake", {"arm": arm})
