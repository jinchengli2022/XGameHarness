

ARM_NAMES=[f'{side}_arm_joint{i}' for side in ('left','right') for i in range(1,7)]


HOME_BODY={'lift_joint':.4,'head_pitch_joint':.24,'head_yaw_joint':0.}


MODE_STATUS_TIMEOUT_S=3.0  # Measured publisher cadence is 1 Hz, with normal jitter.


TCP_TARGET_TOLERANCE_M=.010  # Shared left/right arrival tolerance: 10 mm.


TCP_MAX_ORIENTATION_CHANGE_DEG=10.  # Position priority, relative to each starting TCP.


def require_arm(arm):
    if arm not in ('left', 'right'):
        raise ValueError('arm must be left or right')
    return arm
