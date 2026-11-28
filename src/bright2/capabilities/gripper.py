"""gripper capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'gripper.command',
  'description': '所选左/右夹爪张开或闭合，保留夹爪控制器',
  'implementation': 'available',
  'effect': 'motion',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']},
                                  'command': {'type': 'string', 'enum': ['open', 'close']},
                                  'open_feedback_only': {'type': 'boolean'}},
                   'required': ['arm', 'command'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': True,
  'source': 'bright2.adapters.ex001.gripper.Gripper.execute',
  'success_checks': ['existing controller/feedback checks', 'body and both arms held'],
  'limitations': ['close_not_fully_reached is not grasp success', 'grasp_confirmed always false'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def check_gripper_command(self, args):
    import uuid
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.contracts import atomic_json
    self.select_arm(args['arm'])
    self.gripper.verify()
    self.current()

def gripper_command(self, args):
    import uuid
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.contracts import atomic_json
    if args['arm'] != self.selected_arm:
        from bright2.contracts import CapabilityError
        raise CapabilityError('PLAN_ARM_MISMATCH', 'Gripper must match checked arm')
    start = self.current()
    enable_drift = self.enable(start)
    self.robot.fixed_step = {n: start[n] for n in ARM_NAMES}
    other = ('right' if self.selected_arm == 'left' else 'left')+'_arm_gripper'
    if other in start:
        self.robot.fixed_step[other] = start[other]
    event = {'arm': self.selected_arm, 'after_enable_start_drift': enable_drift}
    artifact = "executions/" + uuid.uuid4().hex + ".json"
    try:
        if args["command"] == "close":
            self.load_may_be_held = True
        if args["command"] == "open" and args.get("open_feedback_only"):
            self.gripper.execute("o", event, open_feedback_only=True)
        else:
            self.gripper.execute("o" if args["command"] == "open" else "c", event)
        if args["command"] == "open" and event["status"] in ("open_reached", "open_command_completed"):
            self.load_may_be_held = False
        status = "unknown" if event["status"] == "close_not_fully_reached" else "succeeded"
        self.refresh_state()
        return {"arm": self.selected_arm, "result_status": status, "artifact": artifact, "gripper_status": event["status"],
                "grasp_confirmed": False, "feedback": event.get("final"), "target_feedback": event.get("target_feedback")}
    finally:
        self.robot.fixed_step = None
        atomic_json(self.work / artifact, event)
