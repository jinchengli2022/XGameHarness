"""Project home: retract arms, then set lift and head with feedback checks."""
import hashlib
import json
import math
import signal
import time
from pathlib import Path

from .aruco_reach import ARM_NAMES, HOME_BODY, Robot, check_mode_status, prepare_home

LIFT_CONTROLLER = 'lift_absolute_movej_controller'
LIFT_OTHERS = ['lift_relative_movej_controller', 'lift_joint_trajectory_controller']
HEAD_SERVICE = '/hal/head/pan_tilt_control'


def lift_request(enabled):
    from controller_manager_msgs.srv import SwitchController
    req = SwitchController.Request()
    req.activate_controllers = [LIFT_CONTROLLER] if enabled else []
    req.deactivate_controllers = LIFT_OTHERS if enabled else [LIFT_CONTROLLER]
    req.strictness = SwitchController.Request.BEST_EFFORT
    req.activate_asap = True
    req.timeout.sec = 5
    return req


def head_request(pitch, yaw):
    from protocol.srv import HeadPanTiltControl
    req = HeadPanTiltControl.Request()
    req.pitch_position = float(pitch); req.yaw_position = float(yaw)
    req.pitch_velocity = .24; req.yaw_velocity = .24
    return req


def tolerance(name):
    return .001 if name == 'lift_joint' else math.radians(.2)


def require_positions(q, target):
    for name, value in target.items():
        limit = .03 if name in ARM_NAMES else tolerance(name)
        if abs(q[name] - value) > limit:
            raise RuntimeError(f'{name}={q[name]:.6f}, target={value:.6f}')


class HomeRobot(Robot):
    def __init__(self):
        super().__init__()
        self.body_hold = None
        self.lift_active = False
        self.head_pending = False

    def check_body(self):
        q = self.state()
        if self.body_hold is None:
            self.body_hold = {n: q[n] for n in HOME_BODY}
        require_positions(q, self.body_hold)
        return q

    def controllers(self):
        from controller_manager_msgs.srv import ListControllers
        reply = self.call(ListControllers, '/controller_manager/list_controllers', ListControllers.Request())
        return {c.name: c.state for c in reply.controller}

    def verify_home_interfaces(self):
        self.verify_execution_interfaces()
        from protocol.srv import HeadPanTiltControl
        from controller_manager_msgs.srv import SwitchController, ListControllers
        from std_msgs.msg import Float64MultiArray
        # Validate generated request field types without sending commands.
        lift_request(True); lift_request(False)
        head_request(HOME_BODY['head_pitch_joint'], HOME_BODY['head_yaw_joint'])
        available = dict(self.node.get_service_names_and_types())
        for name, kind in {
            HEAD_SERVICE: 'protocol/srv/HeadPanTiltControl',
            '/controller_manager/list_controllers': 'controller_manager_msgs/srv/ListControllers',
            '/controller_manager/switch_controller': 'controller_manager_msgs/srv/SwitchController',
        }.items():
            if kind not in available.get(name, []):
                raise RuntimeError('missing home interface: ' + name)
        states = self.controllers()
        for name in [LIFT_CONTROLLER] + LIFT_OTHERS:
            if states.get(name) not in ('active', 'inactive'):
                raise RuntimeError('lift controller unavailable: ' + name)
        topics = dict(self.node.get_topic_names_and_types())
        if 'std_msgs/msg/Float64MultiArray' not in topics.get('/lift_position_controller/commands', []):
            raise RuntimeError('lift command topic unavailable')

    def idle(self):
        requested = time.monotonic()
        self.switch(1)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.spin()
            if self.mode is not None and self.mode_received >= requested and self.mode.mode == 1 and self.mode.ready:
                self.check_idle()
                return
        raise RuntimeError('idle mode did not become ready')

    def check_idle(self):
        check_mode_status(self.mode, time.monotonic() - self.mode_received, expected_mode=1)

    def switch_lift(self, enabled):
        from controller_manager_msgs.srv import SwitchController
        req = lift_request(enabled)
        if enabled:
            self.lift_active = True  # Also clean up if the response is lost.
        reply = self.call(SwitchController, '/controller_manager/switch_controller', req)
        if not reply.ok:
            raise RuntimeError('lift controller switch failed: ' + reply.message)
        states = self.controllers()
        if states.get(LIFT_CONTROLLER) != ('active' if enabled else 'inactive'):
            raise RuntimeError('lift controller state not confirmed')
        if enabled and any(states.get(n) == 'active' for n in LIFT_OTHERS):
            raise RuntimeError('conflicting lift controller active')
        if not enabled:
            self.lift_active = False

    def wait_body(self, target, fixed, timeout=60):
        deadline = time.monotonic() + timeout
        stable_since = None
        while time.monotonic() < deadline:
            self.spin()
            self.check_idle()
            q = self.state()
            require_positions(q, {n: 0. for n in ARM_NAMES})
            require_positions(q, fixed)
            reached = all(abs(q[n] - v) <= tolerance(n) for n, v in target.items())
            if reached:
                if stable_since is None:
                    stable_since = time.monotonic()
                if time.monotonic() - stable_since >= .5:
                    return q
            else:
                stable_since = None
        raise TimeoutError('home target feedback timeout: ' + str(target))

    def move_lift(self):
        from std_msgs.msg import Float64MultiArray
        self.check_idle()
        q = self.state()
        require_positions(q, {n: 0. for n in ARM_NAMES})
        fixed = {n: q[n] for n in ('head_pitch_joint', 'head_yaw_joint')}
        target = {'lift_joint': HOME_BODY['lift_joint']}
        if abs(q['lift_joint'] - target['lift_joint']) <= tolerance('lift_joint'):
            self.wait_body(target, fixed)
            return
        publisher = self.node.create_publisher(Float64MultiArray, '/lift_position_controller/commands', 10)
        try:
            self.switch_lift(True)
            deadline = time.monotonic() + 5
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                self.spin(); self.check_idle()
            if publisher.get_subscription_count() == 0:
                raise RuntimeError('no lift command subscriber')
            msg = Float64MultiArray(); msg.data = [target['lift_joint']]
            publisher.publish(msg)
            self.wait_body(target, fixed)
            self.switch_lift(False)
        finally:
            self.node.destroy_publisher(publisher)

    def send_head(self, pitch, yaw):
        from protocol.srv import HeadPanTiltControl
        req = head_request(pitch, yaw)
        if not self.call(HeadPanTiltControl, HEAD_SERVICE, req).res:
            raise RuntimeError('head command refused')

    def move_head(self):
        self.check_idle()
        q = self.state()
        require_positions(q, {**{n: 0. for n in ARM_NAMES}, 'lift_joint': .4})
        target = {n: HOME_BODY[n] for n in ('head_pitch_joint', 'head_yaw_joint')}
        if any(abs(q[n] - v) > tolerance(n) for n, v in target.items()):
            self.head_pending = True
            self.send_head(target['head_pitch_joint'], target['head_yaw_joint'])
        self.wait_body(target, {'lift_joint': .4})
        self.head_pending = False

    def stop_home(self):
        errors = []
        if self.head_pending:
            try:
                q = self.state()
                self.send_head(q['head_pitch_joint'], q['head_yaw_joint'])
                self.head_pending = False
            except Exception as exc:
                errors.append('head hold: ' + str(exc))
        if self.lift_active:
            try:
                self.switch_lift(False)
            except Exception as exc:
                errors.append('lift stop: ' + str(exc))
        try:
            self.idle()
        except Exception as exc:
            errors.append('idle: ' + str(exc))
        return errors


def execute_home(robot, stage, event):
    # Retract at the current body pose before moving lift/head.
    event('arms_home')
    robot.enable_test()
    robot.execute(stage['trajectory'], stage['start'], stage['goal'])
    robot.idle()
    event('lift_home')
    robot.move_lift()
    event('head_home')
    robot.move_head()
    robot.idle()
    return robot.wait_body(HOME_BODY, {})


def run(args):
    raw = args.solution.read_bytes()
    solution = json.loads(raw)
    if solution['status'] != 'static_camera_pairs_candidate':
        raise ValueError('unsupported calibration')
    # Only reuse the gripper TCP for speed retiming; no camera target detection.
    for name, expected in solution['reference_snapshot']['source_sha256'].items():
        if hashlib.sha256((Path('/opt/xr/config/calibration') / name).read_bytes()).hexdigest() != expected:
            raise RuntimeError('manufacturer calibration changed: ' + name)
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'home_body': HOME_BODY,
              'solution_sha256': hashlib.sha256(raw).hexdigest(), 'events': []}
    def save():
        (args.output / 'home.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    def event(name):
        report['current_stage'] = name
        report['events'].append({'stage': name, 'unix_time': time.time()})
        save(); print('执行：' + name, flush=True)
    robot = None; enabled = False
    previous = signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        robot = HomeRobot()
        xml = robot.description()
        (args.output / 'robot.urdf').write_text(xml)
        sequence, _, _ = prepare_home(robot, solution, xml)
        robot.verify_home_interfaces()
        stage = sequence[0]
        from rosidl_runtime_py.convert import message_to_ordereddict
        report.update(status='preview_ready', initial_joints=stage['start'],
                      arm_trajectory=message_to_ordereddict(stage['trajectory']),arm_motion=stage.get('motion'))
        save()
        print('项目 home：先双臂关节=0 → lift=0.40 m → head pitch=0.24/yaw=0 → 空闲。', flush=True)
        if args.preview:
            print('只读预览通过；未使能、未切换控制器、未发送运动命令。', flush=True)
            return 0
        enabled = True; report['executed'] = True
        report['final_joints'] = execute_home(robot, stage, event)
        enabled = False; report['status'] = 'home_complete'; save()
        print('项目 home 已到位：双臂=0，升降=0.40 m，头部 pitch=0.24/yaw=0；空闲。', flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        report['status'] = 'interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed'
        report['error'] = str(exc)
        if robot is not None:
            report['mode_status'] = robot.mode_diagnostics()
        save(); print('回零未完成：' + str(exc), flush=True)
        return 1
    finally:
        if enabled and robot is not None:
            errors = robot.stop_home()
            report['cleanup_errors'] = errors; save()
            if errors:
                print('停止未完全确认，请现场检查：' + '; '.join(errors), flush=True)
        if robot is not None:
            robot.close()
        signal.signal(signal.SIGTERM, previous)
