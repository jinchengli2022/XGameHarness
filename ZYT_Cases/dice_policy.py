"""Shared scoring rule for the dice challenge Cases."""

TARGET_TOTAL = 13
FORCED_CONTINUE_MAX = 7
POLICY = "continue_at_or_below_7_stop_above_7_holding_pose"


def decide_after_roll(total):
    """Decide from the cumulative score, before preparing another roll."""
    if total <= FORCED_CONTINUE_MAX:
        return "continue", f"累计 {total}，不超过 {FORCED_CONTINUE_MAX}，按规则必须继续"

    return "stop_above_7", (
        f"累计 {total}，超过 {FORCED_CONTINUE_MAX}，立即结束并保持当前持盅姿态"
    )


def finish_held_reply(request, job, calibration_id, rolls, total):
    """Report the completed game without issuing any robot commands."""
    from bright2.contracts import result

    return result(request, "succeeded", executed=True, checks={
        "task": job["task"] + "_completed",
        "decision": "stop_above_7_policy_followed",
        "total": "calculated_from_recognized_reads",
        "post_read_commands": "not_sent",
    }, data={
        "case": int(job["task"][4:]), "operation_id": job["operation"], "arm": job["arm"],
        "calibration_id": calibration_id, "policy": POLICY,
        "forced_continue_max": FORCED_CONTINUE_MAX,
        "roll_values": [roll["dice_value"] for roll in rolls], "roll_count": len(rolls),
        "rolls": rolls, "final_total": total, "stop_reason": "stop_above_7",
        "cup_held_raised": True, "cup_released": False,
        "home_executed": False, "controller_mode_preserved": True,
    })
