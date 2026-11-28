from bright2.adapters.ex001.body import HomeRobot

class GuardedArmRobot(HomeRobot):
    def __init__(self):
        super().__init__()
        self.keys = None; self.busy = False; self.guard = False; self.active = False
        self.stationary_arm_hold = None; self.fixed_step = None
        self.motion_observer = None
        self.held_joint_peaks = {}

    def check_body(self):
        state = super().check_body()
        for fixed in (self.stationary_arm_hold, self.fixed_step):
            for name, value in (fixed or {}).items():
                self.held_joint_peaks[name] = max(self.held_joint_peaks.get(name, 0.), abs(state[name]-value))
        if getattr(self, 'motion_observer', None) is not None: self.motion_observer(state)
        return state

    def spin(self, seconds=.02):
        super().spin(seconds)
        if self.busy and self.keys is not None:
            self.keys.discard()
        if self.guard:
            self.check_body()
            if self.active: self.check_mode()
            else: self.check_idle()

# Compatibility name used by the existing keyboard experiment.
KeyboardRobot = GuardedArmRobot
