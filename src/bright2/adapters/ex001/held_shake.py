"""In-session selected-arm joint-5 trial; does not enable, idle, or command a gripper."""
import hashlib
from bright2.core.motion.constants import ARM_NAMES, require_arm
import bright2.core.motion.shake as wrist_shake
from bright2.adapters.ex001.gripper import CONTROLLER, record_gripper_drift


def load_limit_config(path):
    if path is None: raise ValueError('缺少实时厂家 joint_limits 文件，请使用 tools/dev/keyboard_left_arm.sh')
    import yaml
    raw = path.read_bytes()
    return yaml.safe_load(raw), hashlib.sha256(raw).hexdigest()


def load_limits(path):
    configuration, digest = load_limit_config(path)
    return configuration['joint_limits'], digest


def require_closed_session(robot, gripper):
    # A close command is a user intent, not proof of successful grasp.
    if gripper.pending or getattr(gripper, 'last_completed_key', None) != 'c':
        raise ValueError('请先在本会话按 c 闭合所选夹爪，再现场确认夹稳；摇动不会自动夹取')
    robot.check_mode()
    if robot.controllers().get(getattr(gripper, 'controller', CONTROLLER)) != 'active':
        raise RuntimeError('所选夹爪控制器未保持 active，拒绝摇动')
    return gripper.state()


def prepare(robot, models, base_arm, start, limits, amplitude, frequency, cycles, compute,
            *, max_velocity=None, max_acceleration=None, arm='left'):
    require_arm(arm)
    trajectory, info = wrist_shake.prepare_motion(robot, {s: m[0] for s, m in models.items()},
        base_arm, start, arm, limits, amplitude, frequency, cycles,
        max_velocity=max_velocity, max_acceleration=max_acceleration, compute=compute)
    return trajectory, dict(info, arm=arm, scope='loaded_trial_not_physically_validated', grasp_confirmed=False)


def show_preview(info):
    motion = info['motion']
    joints = ', '.join(wrist_shake.moving_joint_names(motion, info.get('arm', 'left')))
    print(f"会话内试摇：{joints} ±{motion['amplitude_deg']:g}°，"
          f"巡航 {motion['actual_cruise_frequency_hz']:.2f} Hz，{motion['cycles']} 次，约 {motion['duration_s']:.1f} 秒。", flush=True)
    print('保持当前闭合目标；不退出、不回零、不自动松爪。带盅负载/抓稳尚未验证，未实现贴桌力控。', flush=True)
    print('现场确认夹稳且扫掠空间无接触后，按 y 执行；其他普通键取消。', flush=True)


class Feedback:
    def __init__(self, robot, gripper, start, moving):
        self.robot = robot; self.gripper = gripper; self.start = start
        self.held = [n for n in ARM_NAMES if n not in moving]
        self.drift = {}
        self.gripper_start = gripper.state()['position_rad']
        self.samples = []; self.last_stamp = None

    def __call__(self, state):
        grip = self.gripper.state()
        record_gripper_drift(self.drift, grip, self.gripper_start)
        held_delta = max((abs(state[n]-self.start[n]) for n in self.held), default=0.)
        self.drift['max_held_joint_drift_rad'] = max(self.drift.get('max_held_joint_drift_rad', 0.), held_delta)
        received = self.robot.messages['joints'][-1][0]
        if received != self.last_stamp:
            self.last_stamp = received
            self.samples.append({'received_monotonic_s': received, 'joints': [state[n] for n in ARM_NAMES],
                                 'gripper': grip})


def execute(robot, gripper, trajectory, start, info, event):
    require_closed_session(robot, gripper)
    arm = require_arm(info.get('arm', 'left'))
    if getattr(gripper, 'arm', 'left') != arm: raise ValueError('Shake plan/gripper arm mismatch')
    moving = wrist_shake.moving_joint_names(info['motion'], arm)
    observer = Feedback(robot, gripper, start, moving)
    event['shake_drift'] = observer.drift
    robot.motion_observer = observer
    robot.fixed_step = {n: start[n] for n in ARM_NAMES if n not in moving}
    other_gripper = ('right' if arm == 'left' else 'left')+'_arm_gripper'
    if other_gripper in start: robot.fixed_step[other_gripper] = start[other_gripper]
    try:
        robot.execute(trajectory, start, {n: start[n] for n in moving}, verify_final_joints=False)
        robot.spin(); observer(robot.check_body())
        feedback = wrist_shake.assess_motion(observer.samples, start, arm, info['motion'])
        feedback['gripper_start_rad'] = observer.gripper_start
        feedback['gripper_final'] = require_closed_session(robot, gripper)
        feedback.update(observer.drift)
        feedback['cycles_and_return_observed'] = wrist_shake.feedback_complete(feedback, info['motion'])
        feedback['completion_source'] = 'trajectory_controller'
        event['feedback'] = feedback
    finally:
        robot.motion_observer = None
        robot.fixed_step = None
        event['motion_samples'] = observer.samples
    # Deliberately keep mode 29 and the existing active gripper controller.
