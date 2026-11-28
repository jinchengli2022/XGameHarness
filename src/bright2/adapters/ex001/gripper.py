"""EX001 G selected gripper, raw angle commands; never commands the other gripper."""
import math
import time
from bright2.core.motion.constants import require_arm

CONTROLLER = 'left_gripper_controller'
TOPIC = '/left_gripper_controller/commands'
STATE_TOPIC = '/left_gripper/joint_states'
JOINT = 'left_arm_gripper'
OPEN_POSITION = 1.526
CLOSED_POSITION = 0.
TARGETS = {'o': OPEN_POSITION, 'c': CLOSED_POSITION}
RATE = .8  # Command ramp rad/s; not a measured hardware speed bound.
PERIOD = .04
TOLERANCE = .05


def validate_parameters(values, arm='left'):
    joint = require_arm(arm)+'_arm_gripper'
    if values.get('gripper_joint_name') != joint or values.get('normalize_command') is not False:
        raise RuntimeError('所选夹爪必须为所选 arm 的原始角度接口，拒绝归一化接口')
    if values.get('initial_joint_position_enabled') is not False:
        raise RuntimeError('夹爪启用时自动归位已开启，拒绝接管')
    lo, hi = values.get('joint_position_limit_lower'), values.get('joint_position_limit_upper')
    if not all(type(v) in (int, float) and math.isfinite(v) for v in (lo, hi)):
        raise RuntimeError('夹爪限位参数无效')
    if abs(lo) > 1e-6 or not OPEN_POSITION <= hi <= 1.54:
        raise RuntimeError('当前限位不是已核对的 G 夹爪 0～1.53 rad')
    return dict(values, open_position=OPEN_POSITION, closed_position=CLOSED_POSITION)


def decode_feedback(received, message, now, arm='left'):
    joint = require_arm(arm)+'_arm_gripper'
    if list(message.name) != [joint] or len(message.position) != 1:
        raise RuntimeError('所选夹爪反馈关节/维度错误')
    position = float(message.position[0])
    if not math.isfinite(position) or not -.1 <= position <= 1.6:
        raise RuntimeError('所选夹爪反馈越界/无效')
    effort = float(message.effort[0]) if len(message.effort) == 1 else None
    if effort is not None and not math.isfinite(effort): effort = None
    return {'position_rad': position, 'effort': effort, 'received_monotonic_s': received,
            'feedback_age_s': now - received}


def record_gripper_age(report, reading):
    age = reading.get('feedback_age_s')
    if age is not None:
        report['gripper_feedback_age_s'] = age
        report['max_gripper_feedback_age_s'] = max(report.get('max_gripper_feedback_age_s', age), age)


def record_gripper_drift(report, reading, reference):
    record_gripper_age(report, reading)
    delta = reading['position_rad'] - reference
    report['gripper_delta_rad'] = delta
    report['max_gripper_drift_rad'] = max(report.get('max_gripper_drift_rad', 0.), abs(delta))


def record_gripper_target(report, reading, target):
    record_gripper_age(report, reading)
    position = reading['position_rad']
    delta = position - target
    report.update(position_rad=position, target_rad=target, error_rad=delta, within_tolerance=abs(delta) <= TOLERANCE)
    report['max_abs_error_rad'] = max(report.get('max_abs_error_rad', 0.), abs(delta))


class Gripper:
    arm = 'left'  # Legacy keyboard entrypoint retains its explicit left-arm behavior.

    @property
    def controller(self): return self.arm+'_gripper_controller'

    @property
    def topic(self): return '/'+self.controller+'/commands'

    @property
    def auto_zero_controller(self): return self.arm+'_gripper_auto_zero_controller'

    def __init__(self, robot, arm='left'):
        self.arm = require_arm(arm)
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data
        self.robot = robot; self.latest = None; self.publisher = None; self.pending = False
        self.activated_by_us = False
        self.last_completed_key = None
        self.subscription = robot.node.create_subscription(JointState, '/'+self.arm+'_gripper/joint_states', self.on_state, qos_profile_sensor_data)

    def on_state(self, message):
        self.latest = time.monotonic(), message

    def state(self):
        if self.latest is None: raise RuntimeError('缺少所选夹爪反馈')
        return decode_feedback(*self.latest, time.monotonic(), self.arm)

    def verify(self):
        """Read-only, including at startup and before each explicit gripper key."""
        from rcl_interfaces.srv import GetParameters
        names = ['gripper_joint_name', 'normalize_command', 'initial_joint_position_enabled',
                 'joint_position_limit_lower', 'joint_position_limit_upper']
        request = GetParameters.Request(); request.names = names
        answer = self.robot.call(GetParameters, '/' + self.controller + '/get_parameters', request)
        expected_types = [4, 1, 1, 3, 3]
        if len(answer.values) != len(names) or [v.type for v in answer.values] != expected_types:
            raise RuntimeError('所选夹爪控制器缺少所需参数/参数类型改变')
        fields = ['string_value', 'bool_value', 'bool_value', 'double_value', 'double_value']
        values = validate_parameters({n: getattr(v, f) for n, v, f in zip(names, answer.values, fields)}, self.arm)
        states = self.robot.controllers()
        if states.get(self.controller) not in ('active', 'inactive') or states.get(self.auto_zero_controller) == 'active':
            raise RuntimeError('所选夹爪控制器不可用或正在自动归零')
        topics = dict(self.robot.node.get_topic_names_and_types())
        if 'std_msgs/msg/Float64MultiArray' not in topics.get(self.topic, []):
            raise RuntimeError('所选夹爪命令接口不匹配')
        deadline = time.monotonic() + 3
        while self.latest is None and time.monotonic() < deadline: self.robot.spin()
        return dict(values, feedback=self.state(), controller_state=states[self.controller])

    def activate(self):
        from std_msgs.msg import Float64MultiArray
        from controller_manager_msgs.srv import SwitchController
        self.robot.check_mode()
        states = self.robot.controllers()
        if states.get(self.auto_zero_controller) == 'active':
            raise RuntimeError('所选夹爪正在自动归零')
        if states.get(self.controller) == 'inactive':
            request = SwitchController.Request()
            request.activate_controllers = [self.controller]; request.deactivate_controllers = []
            request.strictness = SwitchController.Request.STRICT
            request.activate_asap = True; request.timeout.sec = 5
            self.activated_by_us = True  # Include a lost activation reply in cleanup.
            reply = self.robot.call(SwitchController, '/controller_manager/switch_controller', request)
            if not reply.ok: raise RuntimeError('所选夹爪控制器启用失败：' + reply.message)
        if self.robot.controllers().get(self.controller) != 'active':
            raise RuntimeError('所选夹爪控制器未确认 active')
        if self.publisher is None:
            self.publisher = self.robot.node.create_publisher(Float64MultiArray, self.topic, 1)
        deadline = time.monotonic() + 3
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline: self.robot.spin()
        if self.publisher.get_subscription_count() == 0: raise RuntimeError('所选夹爪命令没有订阅者')
        self.robot.check_mode(); self.state()

    def cleanup(self):
        """Restore a controller explicitly activated by this tool, after idle."""
        if not self.activated_by_us: return {'deactivation_needed': False}
        from controller_manager_msgs.srv import SwitchController
        if self.robot.controllers().get(self.controller) == 'active':
            request = SwitchController.Request()
            request.activate_controllers = []; request.deactivate_controllers = [self.controller]
            request.strictness = SwitchController.Request.STRICT
            request.activate_asap = True; request.timeout.sec = 5
            reply = self.robot.call(SwitchController, '/controller_manager/switch_controller', request)
            if not reply.ok: raise RuntimeError('所选夹爪控制器停用失败：' + reply.message)
        if self.robot.controllers().get(self.controller) != 'inactive':
            raise RuntimeError('未确认所选夹爪控制器停用')
        self.activated_by_us = False
        return {'deactivation_needed': True, 'inactive_confirmed': True}

    def send(self, position):
        from std_msgs.msg import Float64MultiArray
        if not math.isfinite(position) or not CLOSED_POSITION <= position <= OPEN_POSITION:
            raise ValueError('所选夹爪命令必须在 0～1.526 rad')
        if self.publisher is None: raise RuntimeError('夹爪 publisher 尚未准备')
        self.publisher.publish(Float64MultiArray(data=[float(position)]))

    def stop(self):
        """Override an unfinished target with fresh actual position; never auto-open."""
        if self.pending:
            self.last_completed_key = None
            position = self.state()['position_rad']
            self.send(max(CLOSED_POSITION, min(OPEN_POSITION, position)))
            self.pending = False
            return {'hold_command_sent': True, 'position_rad': position,
                    'physical_hold_confirmed': False}
        return {'hold_command_sent': False}

    def execute(self, key, report, *, open_feedback_only=False):
        if key not in TARGETS: raise ValueError('只支持 o 张开 / c 闭合')
        self.last_completed_key = None
        self.activate()
        initial = self.state(); target = TARGETS[key]
        command = max(CLOSED_POSITION, min(OPEN_POSITION, initial['position_rad']))
        report.update(arm=self.arm, target_rad=target, initial=initial, samples=[], grasp_confirmed=False)
        self.pending = True
        # A bounded command ramp with no catch-up burst after a scheduling delay.
        self.send(command)
        next_send = time.monotonic() + PERIOD
        ramp_deadline = time.monotonic() + 10
        while abs(command-target) > 1e-9:
            self.robot.spin(); current = self.state()
            if time.monotonic() > ramp_deadline: raise TimeoutError('夹爪命令渐变超时')
            if time.monotonic() < next_send: continue
            command += max(-RATE*PERIOD, min(RATE*PERIOD, target-command))
            self.send(command)
            report['samples'].append(dict(current, commanded_rad=command))
            next_send = time.monotonic() + PERIOD
        if key == 'o' and open_feedback_only:
            self.robot.spin()
            final = self.state()
            measured = {}
            record_gripper_target(measured, final, target)
            report.update(final=final, target_feedback=measured, status='open_command_completed')
            self.pending = False
            self.last_completed_key = key
            return

        deadline = time.monotonic() + 3; stable = None
        while time.monotonic() < deadline:
            self.robot.spin(); current = self.state(); report['final'] = current
            record_gripper_target(report.setdefault('target_feedback', {}), current, target)
            if report['target_feedback']['within_tolerance']:
                if stable is None: stable = time.monotonic()
                if time.monotonic()-stable >= .2:
                    self.pending = False; report['status'] = 'open_reached' if key == 'o' else 'closed_reached'
                    self.last_completed_key = key
                    return
            else: stable = None
        if key == 'o':
            raise RuntimeError(f"所选夹爪张开未到位：反馈 {current['position_rad']:.3f}，目标 {target:.3f} rad")
        self.pending = False
        self.last_completed_key = key
        report['status'] = 'close_not_fully_reached'
