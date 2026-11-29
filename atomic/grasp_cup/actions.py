"""Atoms for locating the die and cup, approaching the grasp and commanding the gripper."""
from atomic.common import call


def locate_die(controller, request_id):
    """Locate only the white body / black pips die; red dice are distractors."""
    return call(controller, request_id, "perception.locate_object", {"object": "white_die"})


def locate_cup(controller, request_id):
    return call(controller, request_id, "perception.locate_object", {"object": "dice_cup"})


def plan_grasp(controller, request_id, arm, calibration_id, position_m, opening_direction):
    return call(controller, request_id, "motion.plan_cup", {
        "arm": arm, "frame": arm + "_neutral", "calibration_id": calibration_id,
        "position_m": position_m, "opening_direction": opening_direction, "grasp_policy": "radial_insert",
    })


def set_gripper(controller, request_id, arm, command, *, execute, open_feedback_only=False):
    inputs = {"arm": arm, "command": command}
    if open_feedback_only:
        inputs["open_feedback_only"] = True

    def completed_close(reply):
        return (
            reply.get("status") == "unknown" and reply.get("error") is None
            and reply.get("executed") is True
            and reply.get("checks", {}).get("gripper_command") == "completed"
            and reply["data"].get("gripper_status") == "close_not_fully_reached"
        )

    return call(controller, request_id, "gripper.command", inputs, execute=execute,
                accept_unknown=completed_close if command == "close" else None)
