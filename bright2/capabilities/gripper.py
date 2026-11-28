"""gripper capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'gripper.command',
  'description': '左夹爪张开或闭合，保留本会话控制器',
  'implementation': 'available',
  'effect': 'motion',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'command': {'type': 'string', 'enum': ['open', 'close']}},
                   'required': ['command'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': True,
  'source': 'left_gripper.LeftGripper.execute',
  'success_checks': ['existing controller/feedback checks', 'body and both arms held'],
  'limitations': ['close_not_fully_reached is not grasp success', 'grasp_confirmed always false'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def check_gripper_command(self, args):
    import uuid
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.contracts import atomic_json
    self.gripper.verify()
    self.current()

def gripper_command(self, args):
    import uuid
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.contracts import atomic_json
    start = self.current()
    self.enable(start)
    self.robot.fixed_step = {n: start[n] for n in ARM_NAMES}
    if "right_arm_gripper" in start:
        self.robot.fixed_step["right_arm_gripper"] = start["right_arm_gripper"]
    event = {}
    artifact = "executions/" + uuid.uuid4().hex + ".json"
    try:
        if args["command"] == "close":
            self.load_may_be_held = True
        self.gripper.execute("o" if args["command"] == "open" else "c", event)
        if args["command"] == "open" and event.get("status") == "open_reached":
            self.load_may_be_held = False
        status = "unknown" if event["status"] == "close_not_fully_reached" else "succeeded"
        self.refresh_state()
        return {"result_status": status, "artifact": artifact, "gripper_status": event["status"],
                "grasp_confirmed": False, "feedback": event.get("final")}
    finally:
        self.robot.fixed_step = None
        atomic_json(self.work / artifact, event)
