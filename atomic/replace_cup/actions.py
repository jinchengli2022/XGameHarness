"""Release the cup over the die, let it settle, and close the same gripper."""
import sys
import time

import numpy as np

from atomic.grasp_cup.actions import set_gripper
from bright2.core.motion import cover

# Action timing only; no height, tilt or contact acceptance check.
SETTLE_SECONDS = .5


def settle_and_regrasp(controller, operation, arm, plane):
    backend = controller.backend
    kin, tcp = backend.models[arm]
    state = backend.current()
    before_release = backend.base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp
    previous_grasp = getattr(backend, 'tcp_to_side_grasp', None)
    to_side = np.eye(4) if previous_grasp is None else np.asarray(previous_grasp)
    origin_offset = getattr(backend, 'grasp_origin_offset_m', None)
    center_offset = 0. if origin_offset is None else cover.HALF_HEIGHT - origin_offset
    seated = cover.settled_side_pose(before_release @ to_side, tcp[:3, :3], plane, center_offset)

    print(f"[{operation}] 罩骰轨迹完成，张开同侧夹爪，让骰盅自然落到桌面。", file=sys.stderr, flush=True)
    opened = set_gripper(controller, operation + '-open', arm, 'open',
                         execute=True, open_feedback_only=True)
    print(f"[{operation}] 张爪命令完成，等待 {SETTLE_SECONDS:g} 秒后原位闭爪。", file=sys.stderr, flush=True)
    if controller.publish:
        controller.publish(dict(step='cup.settle', phase='running',
                                details={'duration_s': SETTLE_SECONDS}))
    deadline = time.monotonic() + SETTLE_SECONDS
    while time.monotonic() < deadline:
        backend.tick(cache_state=False)
    if controller.publish:
        controller.publish(dict(step='cup.settle', phase='completed',
                                details={'duration_s': SETTLE_SECONDS}))

    # The cup settles while the arm stays put. Record the inferred new relation
    # before closing so future stages do not reuse the earlier suspended grasp.
    state = backend.current()
    before_close = backend.base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp
    controller.grasp_origin_offset_m = origin_offset
    controller.tcp_to_side_grasp = (np.linalg.inv(before_close) @ seated).tolist()
    closed = set_gripper(controller, operation + '-close', arm, 'close', execute=True)
    return dict(open=opened['data'], close=closed['data'], settle_duration_s=SETTLE_SECONDS,
                geometry_source='assumed_table_support', support_verified=False,
                seated_side_tcp_base=seated.tolist(), tcp_to_side_grasp=controller.tcp_to_side_grasp)
