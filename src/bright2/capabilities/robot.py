"""robot capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'robot.state',
  'description': '读取模式、关节、双臂 TCP、双夹爪及当前选臂状态',
  'implementation': 'available',
  'effect': 'read',
  'handler': 'session',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.adapters.ex001.context.RosBackend / bright2.adapters.ex001.gripper.Gripper',
  'success_checks': ['fresh joint/mode/gripper feedback', 'hold drift reported as diagnostics'],
  'limitations': [],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def read_state(self, args):
    import time
    import uuid
    import numpy as np
    from bright2.core.frames import rigid
    from bright2.adapters.posebridge.settings import validate_posebridge
    from bright2.contracts import BOOL
    from bright2.contracts import ID
    from bright2.contracts import enum
    from bright2.contracts import obj
    from bright2.contracts import CapabilityError
    from bright2.contracts import validate
    self.robot.spin()
    return self.refresh_state()
