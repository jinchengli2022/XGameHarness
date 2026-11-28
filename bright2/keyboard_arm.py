"""Left-arm bounded keyboard jogging. Read-only unless --execute, never home."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import termios
import time
import tty
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .arm_kinematics import ArmKinematics
from .aruco_reach import (ARM_NAMES, prepare_trajectory, TCP_TARGET_TOLERANCE_M,
                          TCP_MAX_ORIENTATION_CHANGE_DEG)
from .coordinate_frames import rigid
from .desktop_home import HomeRobot
from .reciprocate import arrays, base_to_arm
from .wrist_shake import horizontal_geometry
from .left_gripper import LeftGripper, TARGETS as GRIPPER_KEYS
from . import keyboard_shake, wrist_shake, target_orientation

TRANSLATION_KEYS = {'w': (0, 1), 's': (0, -1), 'a': (1, 1),
                    'd': (1, -1), 'r': (2, 1), 'f': (2, -1)}
JOINT_KEYS = {'[': -1, ']': 1}
STOP_KEYS = b' \x03\x1bq'
HELP = """左臂键盘点动（每按一次走一步，完成后松键再按；不连续遥控）
  w/s: base_link X +/-（前/后）   a/d: Y +/-（左/右）
  r/f: Z +/-（上/下）            1～6: 选择左臂关节
  [/]: 所选关节 -/+             p: 显示当前位置及甩腕方向检查
  g: 规划 --target-left-neutral 指定的绝对目标，预览后按 y 才执行
  o: 左夹爪张开                  c: 左夹爪闭合（不代表已夹稳）
  k: 会话内试摇，预览后按 y 执行；先按 c 并现场确认夹稳
  h: 帮助                       空格 / q / Esc / Ctrl+C: 停止并退出
右臂、头部、升降保持；只有 o/c 操作左夹爪。退出切空闲、不回零。
运动/规划期间的方向键全部丢弃；按住键不会排队。软件停止不能替代现场急停。
"""


def validate_steps(step_mm, joint_deg):
    if not math.isfinite(step_mm) or not 1 <= step_mm <= 10:
        raise ValueError('step-mm must be 1..10')
    if not math.isfinite(joint_deg) or not .2 <= joint_deg <= 2:
        raise ValueError('joint-deg must be 0.2..2')


def validate_absolute_target(values):
    if values is None: return None
    point = np.asarray(values, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('left_neutral 目标必须是三个有限的米数')
    return point


def make_absolute_goal(models, base_arm, start, values, orientation='auto', shake_amplitude=None):
    """Explicit left_neutral TCP point; never interpret it as head/base/link6."""
    point = validate_absolute_target(values)
    if point is None: raise ValueError('未设置 --target-left-neutral X Y Z')
    kin, tcp = models['left']; q = np.array([start[n] for n in kin.names])
    reference = base_arm @ kin.fk(q) @ tcp
    desired = reference.copy()
    desired[:3, 3] = (base_arm @ kin.zero @ np.r_[point, 1.])[:3]
    if orientation == 'auto':
        amplitude = wrist_shake.DEFAULT_AMPLITUDE_DEG if shake_amplitude is None else shake_amplitude
        angles, quality = target_orientation.solve(kin, tcp, base_arm, point, q, amplitude)
        desired[:3, :3] = np.array(quality['desired_tcp_base'])[:3, :3]
        orientation_tolerance = target_orientation.ARRIVAL_ORIENTATION_TOLERANCE_DEG
    elif orientation == 'keep':
        angles, quality = kin.inverse_tcp(point, tcp, q, TCP_MAX_ORIENTATION_CHANGE_DEG)
        orientation_tolerance = TCP_MAX_ORIENTATION_CHANGE_DEG
    else:
        raise ValueError('target-orientation 必须是 auto 或 keep')
    goal = dict(zip(kin.names, angles.tolist()))
    return goal, {'kind': 'absolute_target', 'frame': 'left_neutral', 'target_point': 'TCP center',
                  'input_xyz_m': point.tolist(), 'offset_m': [0., 0., 0.],
                  'start_tcp_base': reference.tolist(), 'target_tcp_base': desired.tolist(),
                  'ik_endpoint_tcp_base': (base_arm @ kin.fk(angles) @ tcp).tolist(), 'ik': quality,
                  'distance_m': float(np.linalg.norm(desired[:3, 3] - reference[:3, 3])),
                  'orientation_policy': orientation,
                  'target_rpy_base_deg': Rotation.from_matrix(desired[:3, :3]).as_euler('xyz', degrees=True).tolist(),
                  'orientation_change_deg': math.degrees(float(Rotation.from_matrix(reference[:3, :3].T @ desired[:3, :3]).magnitude())),
                  'arrival_axis_tilt_limit_deg': wrist_shake.WRIST_AXIS_TILT_LIMIT_DEG if orientation == 'auto' else None,
                  'arrival_tcp_tolerance_m': TCP_TARGET_TOLERANCE_M,
                  'arrival_orientation_limit_deg': orientation_tolerance}


def plan_absolute_target(robot, models, base_arm, state, values, orientation='auto', shake_amplitude=None):
    goal, info = checked_compute(robot, lambda: make_absolute_goal(models, base_arm, state, values, orientation, shake_amplitude))
    source = robot.plan('left_arm', state, goal)
    metrics = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
        max_tcp_speed=.02, max_joint_speed=.10, diagnostics=metrics))
    if metrics['duration_s'] > 120.:
        raise ValueError('绝对目标轨迹超过 120 秒，拒绝执行')
    end = dict(state); end.update(goal)
    return trajectory, goal, end, dict(info, motion=metrics)


def show_target(info):
    print('绝对目标：left_neutral XYZ(m)=' + str(info['input_xyz_m']) + '；夹爪中心，零偏移，不抓取。', flush=True)
    print(f"距当前 TCP {info['distance_m']*1000:.1f} mm，预计 {info['motion']['duration_s']:.1f} 秒；"
          f"到位门限 {info['arrival_tcp_tolerance_m']*1000:g} mm、相对目标朝向 {info['arrival_orientation_limit_deg']:g}°。", flush=True)
    if info['orientation_policy'] == 'auto':
        print(f"水平连线朝向：航向 {info['ik']['heading_deg']:.2f}°，RPY(base_link, °)={np.round(info['target_rpy_base_deg'], 2).tolist()}，"
              f"相对当前旋转 {info['orientation_change_deg']:.1f}°，第5轴倾斜 {info['ik']['axis_tilt_deg']:.2f}°。", flush=True)
        print('夹爪前向沿当前 TCP→目标点的水平投影，上方向保持竖直；不使用物体朝向，不自动夹取。', flush=True)
    else:
        print('保留原朝向策略：允许相对起始朝向最多调整 10°。', flush=True)
    print('这是关节规划路径，不保证末端走直线；请核对路径空间。坐标不会随物体移动更新。', flush=True)


def require_same_start(current, start):
    if any(abs(current[n] - start[n]) > .003 for n in ARM_NAMES):
        raise RuntimeError('规划后机械臂位置变化，停止；请重新启动以重新采样')


def make_goal(models, base_arm, start, key, joint, step_mm, joint_deg):
    """Local IK only: no distant solution branch for a small Cartesian jog."""
    validate_steps(step_mm, joint_deg)
    if joint not in range(1, 7):
        raise ValueError('joint must be 1..6')
    kin, tcp = models['left']
    q = np.array([start[n] for n in kin.names])
    reference = kin.fk(q) @ tcp
    info = {'key': key, 'joint': joint, 'start_tcp_base': (base_arm @ reference).tolist()}
    if key in JOINT_KEYS:
        target = q.copy(); target[joint - 1] += JOINT_KEYS[key] * math.radians(joint_deg)
        info['kind'] = 'joint'
    elif key in TRANSLATION_KEYS:
        axis, direction = TRANSLATION_KEYS[key]
        delta = np.zeros(3); delta[axis] = direction * step_mm / 1000
        desired = reference.copy(); desired[:3, 3] += base_arm[:3, :3].T @ delta
        lower = np.maximum(kin.lower, q - .10)
        upper = np.minimum(kin.upper, q + .10)
        if np.any(upper - lower < 1e-8):
            raise ValueError('当前位置没有局部逆解空间')
        def residual(values):
            pose = kin.fk(values) @ tcp
            return np.r_[100 * (pose[:3, 3] - desired[:3, 3]),
                         Rotation.from_matrix(desired[:3, :3].T @ pose[:3, :3]).as_rotvec()]
        answer = least_squares(residual, np.clip(q, lower + 1e-9, upper - 1e-9),
                               bounds=(lower, upper), max_nfev=150,
                               ftol=1e-10, xtol=1e-10, gtol=1e-10)
        target = answer.x; actual = kin.fk(target) @ tcp
        error = float(np.linalg.norm(actual[:3, 3] - desired[:3, 3]))
        angle = float(Rotation.from_matrix(reference[:3, :3].T @ actual[:3, :3]).magnitude())
        if error > min(.0005, step_mm / 1000 * .1) or angle > math.radians(.5):
            raise ValueError(f'局部逆解不满足平移/朝向要求（{error*1000:.2f} mm / {math.degrees(angle):.2f}°）；可换方向或单关节微调')
        info.update(kind='translation', displacement_base_m=delta.tolist(), ik_error_m=error,
                    ik_orientation_deg=math.degrees(angle))
    else:
        raise ValueError('unsupported motion key')
    if np.any(target < kin.lower) or np.any(target > kin.upper) or not np.isfinite(target).all():
        raise ValueError('目标超出关节限位')
    info['target_tcp_base'] = (base_arm @ kin.fk(target) @ tcp).tolist()
    goal = dict(zip(kin.names, target.tolist())) if key in TRANSLATION_KEYS else {kin.names[joint - 1]: float(target[joint - 1])}
    return goal, info


def inspect_jog(trajectory, models, base_arm, start, info):
    t, q, v, a = arrays(trajectory)
    if t[-1] > 5.:
        raise ValueError('单步规划超过 5 秒；拒绝长时间点动')
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    initial = np.array([start[n] for n in ARM_NAMES])
    if np.max(abs(curve.c - initial)) > .105:
        raise ValueError('规划绕行超过单步关节范围，拒绝执行')
    kin, tcp = models['left']
    reference = np.array(info['start_tcp_base'])
    target = np.array(info['target_tcp_base'])
    # Bound each interval to <= 0.005 rad of possible travel; sample TCP path.
    velocity = curve.derivative()
    for i, (lo, hi) in enumerate(zip(t, t[1:])):
        count = max(10, math.ceil(float(np.max(abs(velocity.c[:, i]))) * (hi-lo) / .005))
        if count > 10000:
            raise ValueError('规划采样范围过大')
        for values in curve(np.linspace(lo, hi, count+1)):
            pose = base_arm @ kin.fk(values[:6]) @ tcp
            if info['kind'] == 'translation':
                delta = np.array(info['displacement_base_m']); length = np.linalg.norm(delta)
                change = pose[:3, 3] - reference[:3, 3]
                along = float(change @ (delta / length))
                transverse = float(np.linalg.norm(change - along * delta / length))
                angle = float(Rotation.from_matrix(reference[:3, :3].T @ pose[:3, :3]).magnitude())
                if transverse > .001 or not -.0005 <= along <= length + .0005 or angle > math.radians(.75):
                    raise ValueError('规划路径偏离小步直线/保持朝向要求')
            elif np.linalg.norm(pose[:3, 3] - reference[:3, 3]) > .025:
                raise ValueError('单关节点动造成 TCP 位移超过 25 mm；减小 joint-deg')
    if info['kind'] == 'translation' and np.linalg.norm(target[:3, 3] - reference[:3, 3]) < .0005:
        raise ValueError('规划没有产生有效位移')


def checked_compute(robot, function):
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(function)
        while not future.done():
            robot.spin()
        return future.result()


class Keys:
    def __init__(self, fd):
        self.fd = fd

    def read(self):
        if not select.select([self.fd], [], [], 0)[0]:
            return b''
        data = os.read(self.fd, 1024)
        if not data:
            raise KeyboardInterrupt('终端断开')
        if any(key in data for key in STOP_KEYS):
            raise KeyboardInterrupt('键盘停止')
        return data

    def discard(self):
        self.read()  # Stop keys remain active while other input is discarded.

    def next(self, robot):
        # Require release/quiet before accepting a fresh, single key. Reject paste.
        quiet = time.monotonic()
        while time.monotonic() - quiet < .30:
            robot.spin()
            if self.read(): quiet = time.monotonic()
        print('key> ', end='', flush=True)
        while True:
            robot.spin()
            data = self.read()
            if len(data) == 1:
                key = data.decode('ascii', errors='ignore').lower()
                print(key, flush=True); return key
            if data:
                print('\n已丢弃连续/粘贴输入；松键后重试。', flush=True)
                return ''


@contextmanager
def terminal():
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise ValueError('--execute 必须在交互终端运行；不接受管道输入')
    fd = sys.stdin.fileno(); previous = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        yield Keys(fd)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


class KeyboardRobot(HomeRobot):
    def __init__(self):
        super().__init__()
        self.keys = None; self.busy = False; self.guard = False; self.active = False
        self.right_hold = None; self.fixed_step = None
        self.motion_observer = None

    def check_body(self):
        state = super().check_body()
        for fixed in (self.right_hold, self.fixed_step):
            if fixed and any(abs(state[n] - value) > .015 for n, value in fixed.items()):
                raise RuntimeError('非活动关节漂移超过 0.015 rad，停止')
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


def show_pose(models, base_arm, state):
    kin, tcp = models['left']; q = np.array([state[n] for n in kin.names])
    print('左臂关节角(°)：' + str(np.round(np.degrees(q), 2).tolist()), flush=True)
    print('TCP base_link XYZ(m)：' + str(np.round((base_arm @ kin.fk(q) @ tcp)[:3, 3], 4).tolist()), flush=True)
    try:
        geometry = horizontal_geometry(kin, base_arm, q)
        print(f"第5关节转轴偏离基座竖直 {geometry['axis_tilt_from_base_vertical_deg']:.2f}°"
              f"（允许 ≤{geometry['axis_tilt_limit_deg']:g}°）；甩腕方向检查通过。", flush=True)
    except ValueError as exc:
        print('当前姿态不能用于现有水平甩腕：' + str(exc), flush=True)


class ArrivalNotReached(RuntimeError):
    def __init__(self, feedback):
        self.feedback = feedback
        if not feedback.get('latest'):
            super().__init__('动作结束但小步到位反馈未确认：没有有效采样；停止，不自动补步')
            return
        latest = feedback['latest']; limits = feedback['limits']
        if feedback['kind'] in ('translation', 'absolute_target'):
            reason = (f"TCP 误差 {latest['tcp_error_m']*1000:.2f} mm（允许 {limits['tcp_error_m']*1000:.2f} mm），"
                      f"朝向误差 {latest['orientation_error_deg']:.2f}°（允许 {limits['orientation_error_deg']:.2f}°）")
        else:
            reason = (f"关节误差 {math.degrees(latest['joint_error_rad']):.2f}°"
                      f"（允许 {math.degrees(limits['joint_error_rad']):.2f}°）")
        super().__init__('动作结束但小步到位反馈未确认：' + reason +
                         f"；最大关节偏差 {latest['worst_joint']} {math.degrees(latest['joint_error_rad']):.2f}°。停止，不自动补步")


def arrival_sample(models, base_arm, goal, info, state):
    kin, tcp = models['left']; target = np.array(info['target_tcp_base'])
    actual = base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp
    error_vector = actual[:3, 3] - target[:3, 3]
    joint_errors = {n: float(state[n] - goal[n]) for n in goal}
    worst = max(joint_errors, key=lambda n: abs(joint_errors[n]))
    return {'joints': dict(state), 'tcp_base_xyz_m': actual[:3, 3].tolist(),
            'tcp_error_m': float(np.linalg.norm(error_vector)), 'tcp_error_base_m': error_vector.tolist(),
            'observed_delta_base_m': (actual[:3, 3] - np.array(info['start_tcp_base'])[:3, 3]).tolist(),
            'orientation_error_deg': math.degrees(float(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())),
            'joint_error_rad': abs(joint_errors[worst]), 'worst_joint': worst,
            'joint_errors_rad': joint_errors}


def wait_arrival(robot, models, base_arm, goal, info, step_mm, joint_deg):
    limits = {'tcp_error_m': min(.002, step_mm / 1000 * .4), 'orientation_error_deg': 1.,
              'joint_error_rad': math.radians(joint_deg * .4), 'timeout_s': 3., 'stable_s': .2}
    if info['kind'] == 'absolute_target':
        limits.update(tcp_error_m=TCP_TARGET_TOLERANCE_M,
                      orientation_error_deg=info.get('arrival_orientation_limit_deg', TCP_MAX_ORIENTATION_CHANGE_DEG))
        if info.get('arrival_axis_tilt_limit_deg') is not None:
            limits['axis_tilt_deg'] = info['arrival_axis_tilt_limit_deg']
    feedback = {'kind': info['kind'], 'limits': limits, 'latest': None, 'samples': [],
                'measurement': 'joint feedback FK before idle; not external physical measurement'}
    began = time.monotonic(); stable = None; last_saved = -1.
    while time.monotonic() - began < limits['timeout_s']:
        robot.spin(); state = robot.check_body()
        sample = arrival_sample(models, base_arm, goal, info, state)
        axis_limit = info.get('arrival_axis_tilt_limit_deg')
        if axis_limit is not None:
            kin = models['left'][0]
            axis = target_orientation.axis_direction(kin, base_arm, np.array([state[n] for n in kin.names]))
            sample['axis_tilt_deg'] = math.degrees(math.acos(float(np.clip(abs(axis[2]), 0., 1.))))
        now = time.monotonic(); sample['elapsed_s'] = now - began
        feedback['latest'] = sample
        # Keep bounded, timestamped pre-idle evidence even when arrival fails.
        if sample['elapsed_s'] - last_saved >= .05:
            feedback['samples'].append(sample); last_saved = sample['elapsed_s']
        reached = ((sample['tcp_error_m'] <= limits['tcp_error_m'] and
                    sample['orientation_error_deg'] <= limits['orientation_error_deg'])
                   if info['kind'] in ('translation', 'absolute_target') else sample['joint_error_rad'] <= limits['joint_error_rad'])
        if axis_limit is not None: reached = reached and sample['axis_tilt_deg'] <= axis_limit
        if reached:
            if stable is None: stable = now
            if now - stable >= limits['stable_s']:
                return dict(sample, arrival=feedback)
        else:
            stable = None
    raise ArrivalNotReached(feedback)


def plan_step(robot, models, base_arm, state, key, joint, args):
    goal, info = checked_compute(robot, lambda: make_goal(models, base_arm, state, key, joint, args.step_mm, args.joint_deg))
    source = robot.plan('left_arm', state, goal)
    metrics = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
        max_tcp_speed=.02, max_joint_speed=.10, diagnostics=metrics))
    checked_compute(robot, lambda: inspect_jog(trajectory, models, base_arm, state, info))
    end = dict(state); end.update(goal)
    return trajectory, goal, end, dict(info, motion=metrics)


def run(args):
    validate_steps(args.step_mm, args.joint_deg)
    shake_settings = (getattr(args, 'shake_amplitude_deg', wrist_shake.DEFAULT_AMPLITUDE_DEG),
                      getattr(args, 'shake_frequency_hz', wrist_shake.DEFAULT_FREQUENCY_HZ),
                      getattr(args, 'shake_cycles', wrist_shake.DEFAULT_CYCLES))
    wrist_shake.validate_settings(*shake_settings)
    shake_budgets = {'max_velocity': getattr(args, 'shake_max_velocity_rad_s', None),
                     'max_acceleration': getattr(args, 'shake_max_acceleration_rad_s2', None)}
    for value in shake_budgets.values():
        if value is not None: wrist_shake.positive_limit(value)
    preview_shake = getattr(args, 'preview_shake', False)
    target = validate_absolute_target(getattr(args, 'target_left_neutral', None))
    if preview_shake and (args.execute or target is not None or args.preview_key):
        raise ValueError('--preview-shake 仅用于独立只读试摇预览，不能与执行/其他目标预览同用')
    if target is not None and args.preview_key:
        raise ValueError('--target-left-neutral 不能与 --preview-key 同用')
    if args.execute and (not sys.stdin.isatty() or not sys.stdout.isatty()):
        raise ValueError('--execute 必须在交互终端运行')
    if args.execute and args.preview_key:
        raise ValueError('--preview-key 不能与 --execute 同用')
    raw = args.solution.read_bytes(); solution = json.loads(raw)
    if solution['status'] != 'static_camera_pairs_candidate':
        raise ValueError('unsupported calibration')
    for name, expected in solution['reference_snapshot']['source_sha256'].items():
        if hashlib.sha256((Path('/opt/xr/config/calibration') / name).read_bytes()).hexdigest() != expected:
            raise ValueError('manufacturer calibration changed: ' + name)
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'status': 'preparing', 'executed': False, 'events': [],
              'solution_sha256': hashlib.sha256(raw).hexdigest(), 'step_mm': args.step_mm,
              'joint_deg': args.joint_deg, 'home_on_exit': False,
              'target_orientation': getattr(args, 'target_orientation', 'auto'),
              'target_left_neutral_m': None if target is None else target.tolist()}
    def save():
        (args.output / 'keyboard.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    def interrupted(*_): raise KeyboardInterrupt('signal / terminal disconnected')
    signals = {s: signal.signal(s, interrupted) for s in (signal.SIGTERM, signal.SIGHUP)}
    robot = None; gripper = None; enabled = False; result = 0
    try:
        robot = KeyboardRobot(); gripper = LeftGripper(robot); xml = robot.description()
        (args.output / 'robot.urdf').write_text(xml)
        deadline = time.monotonic() + 10
        while (not robot.messages['joints'] or robot.mode is None) and time.monotonic() < deadline: robot.spin()
        initial = robot.check_body(); robot.check_idle()
        names = {j.get('name') for j in ET.fromstring(xml).findall('joint')}
        robot.right_hold = {n: initial[n] for n in ARM_NAMES[6:]}
        robot.guard = True
        models = {s: (ArmKinematics(xml, s), rigid(solution['pairs'][s]['robot_mapping_candidate']['T_link6_tcp_assumed'])) for s in ('left', 'right')}
        base_arm = base_to_arm(xml, 'left', initial)
        robot.verify_execution_interfaces()
        report.update(initial=initial, body_hold=robot.body_hold, status='ready', gripper=gripper.verify()); save()
        show_pose(models, base_arm, initial)
        from rosidl_runtime_py.convert import message_to_ordereddict
        if not args.execute:
            if preview_shake:
                state = {n: v for n, v in robot.check_body().items() if n in names}
                limits, digest = keyboard_shake.load_limits(getattr(args, 'joint_limits', None))
                trajectory, info = keyboard_shake.prepare(robot, models, base_arm, state, limits,
                                                          *shake_settings, checked_compute, **shake_budgets)
                report['shake_preview'] = dict(info, manufacturer_limits_sha256=digest,
                                               trajectory=message_to_ordereddict(trajectory))
                keyboard_shake.show_preview(info)
                print('当前为只读模式；不会接受执行确认，也不要求夹爪闭合。', flush=True)
            elif target is not None:
                state = {n: v for n, v in robot.check_body().items() if n in names}
                trajectory, _, _, info = plan_absolute_target(robot, models, base_arm, state, target,
                    orientation=getattr(args, 'target_orientation', 'auto'), shake_amplitude=shake_settings[0])
                report['preview'] = dict(info, trajectory=message_to_ordereddict(trajectory))
                show_target(info)
            elif args.preview_key:
                state = {n: v for n, v in robot.check_body().items() if n in names}
                trajectory, _, _, info = plan_step(robot, models, base_arm, state, args.preview_key, args.joint, args)
                report['preview'] = dict(info, trajectory=message_to_ordereddict(trajectory))
            report['status'] = 'preview_ready'; save()
            print('只读检查完成；未使能、切模式或运动。加 --execute 才进入键盘控制。', flush=True)
        else:
            print(HELP, flush=True)
            print(f'平移 {args.step_mm:g} mm/步，关节 {args.joint_deg:g}°/步；第一个运动键触发使能。', flush=True)
            if target is not None:
                print(f'已设置左夹爪中心目标 left_neutral XYZ(m)={target.tolist()}。按 g 规划，预览后按 y 执行。', flush=True)
            joint = args.joint
            with terminal() as keys:
                robot.keys = keys
                while True:
                    robot.busy = False
                    key = keys.next(robot)
                    if key in '123456' and key:
                        joint = int(key); print(f'已选择左臂关节 {joint}', flush=True); continue
                    if key == 'h': print(HELP, flush=True); continue
                    if key == 'p':
                        show_pose(models, base_arm, robot.check_body())
                        print(f"左夹爪反馈 {gripper.state()['position_rad']:.3f} rad（0 闭合，1.526 张开）。", flush=True)
                        continue
                    if key == 'k':
                        if not enabled or getattr(gripper, 'last_completed_key', None) != 'c':
                            print('请先在本会话按 c 闭合并现场确认夹稳，再按 k；不会自动闭合或使能试摇。', flush=True)
                            continue
                        robot.busy = True
                        state = {n: v for n, v in robot.check_body().items() if n in names}
                        event = {'key': key, 'kind': 'wrist_shake', 'start': state, 'status': 'planning'}
                        report['events'].append(event); save()
                        try:
                            grip_start = keyboard_shake.require_closed_session(robot, gripper)
                            limits, digest = keyboard_shake.load_limits(getattr(args, 'joint_limits', None))
                            trajectory, info = keyboard_shake.prepare(robot, models, base_arm, state, limits,
                                                                      *shake_settings, checked_compute, **shake_budgets)
                        except ValueError as exc:
                            event.update(status='rejected', error=str(exc)); save()
                            print('本次试摇未执行：' + str(exc), flush=True); continue
                        event.update(info, status='planned', gripper_before=grip_start,
                                     manufacturer_limits_sha256=digest, trajectory=message_to_ordereddict(trajectory)); save()
                        keyboard_shake.show_preview(info)
                        robot.busy = False; confirmation = keys.next(robot); robot.busy = True
                        if confirmation != 'y':
                            event['status'] = 'cancelled'; save()
                            print('已取消试摇，保持当前夹爪命令。', flush=True); continue
                        try:
                            robot.spin(); require_same_start(robot.check_body(), state)
                            grip_now = keyboard_shake.require_closed_session(robot, gripper)
                            if abs(grip_now['position_rad']-grip_start['position_rad']) > keyboard_shake.GRIPPER_DRIFT_LIMIT:
                                raise RuntimeError('规划后夹爪位置变化，拒绝试摇，请现场检查抓持')
                            event['status'] = 'executing'; report['executed'] = True; save()
                            keyboard_shake.execute(robot, gripper, trajectory, state, info, event)
                        except (Exception, KeyboardInterrupt) as exc:
                            event.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
                            save(); raise
                        event['status'] = 'shake_complete'; save()
                        print('试摇完成，已回到起始腕角；夹爪保持闭合命令，继续键盘操作。', flush=True)
                        continue
                    if key in GRIPPER_KEYS:
                        robot.busy = True
                        state = robot.check_body()
                        event = {'key': key, 'kind': 'left_gripper', 'status': 'preparing',
                                 'action': 'open' if key == 'o' else 'close', 'start': state, 'feedback': {}}
                        report['events'].append(event); save()
                        event['interfaces'] = gripper.verify()
                        robot.spin(); require_same_start(robot.check_body(), state)
                        if not enabled:
                            enabled = True; robot.guard = False
                            robot.enable_test(); robot.active = True; robot.guard = True
                        robot.spin(); require_same_start(robot.check_body(), state)
                        robot.fixed_step = {n: state[n] for n in ARM_NAMES}
                        # Include right gripper in the drift guard when available.
                        if 'right_arm_gripper' in state:
                            robot.fixed_step['right_arm_gripper'] = state['right_arm_gripper']
                        report['executed'] = True; event['status'] = 'executing'; save()
                        print('左夹爪' + ('张开……' if key == 'o' else '闭合……'), flush=True)
                        try:
                            gripper.execute(key, event['feedback'])
                        except (Exception, KeyboardInterrupt) as exc:
                            event.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
                            save(); raise
                        robot.fixed_step = None; event['status'] = event['feedback']['status']; save()
                        if event['status'] == 'close_not_fully_reached':
                            print('闭合命令已发送，未到全闭位置（可能接触物体）；未确认夹稳。可按 o 张开。', flush=True)
                        else:
                            print('左夹爪' + ('张开到位。' if key == 'o' else '闭合到位；不代表已夹稳物体。'), flush=True)
                        continue
                    if key == 'g' and target is None:
                        print('请启动时添加 --target-left-neutral X Y Z（米）；当前没有绝对目标。', flush=True); continue
                    if key not in TRANSLATION_KEYS and key not in JOINT_KEYS and key != 'g': continue
                    robot.busy = True
                    state = {n: v for n, v in robot.check_body().items() if n in names}
                    event = {'key': key, 'joint': joint, 'start': state, 'status': 'planning'}
                    report['events'].append(event); save()
                    # A rejected plan is recoverable; failures after enabling stop the session.
                    try:
                        if key == 'g':
                            trajectory, goal, end, info = plan_absolute_target(robot, models, base_arm, state, target,
                                orientation=getattr(args, 'target_orientation', 'auto'), shake_amplitude=shake_settings[0])
                        else:
                            trajectory, goal, end, info = plan_step(robot, models, base_arm, state, key, joint, args)
                    except ValueError as exc:
                        event.update(status='rejected', error=str(exc)); save()
                        print('本步未执行：' + str(exc), flush=True); continue
                    event.update(info, trajectory=message_to_ordereddict(trajectory), status='planned'); save()
                    if key == 'g':
                        show_target(info)
                        print('按 y 执行刚显示的目标，其他普通键取消本次规划；空格/q/Esc/Ctrl+C 停止退出。', flush=True)
                        robot.busy = False
                        confirmation = keys.next(robot)
                        robot.busy = True
                        if confirmation != 'y':
                            event['status'] = 'cancelled'; save()
                            print('已取消本次绝对目标，没有发送轨迹。', flush=True); continue
                    robot.spin(); require_same_start(robot.check_body(), state)
                    if not enabled:
                        enabled = True; robot.guard = False
                        robot.enable_test()
                        robot.active = True; robot.guard = True
                    robot.spin(); require_same_start(robot.check_body(), state)
                    robot.fixed_step = {n: state[n] for n in ARM_NAMES if n not in goal}
                    report['executed'] = True; event['status'] = 'executing'; save()
                    robot.execute(trajectory, state, end)
                    try:
                        event['feedback'] = wait_arrival(robot, models, base_arm, goal, info, args.step_mm, args.joint_deg)
                    except ArrivalNotReached as exc:
                        event.update(status='arrival_failed', feedback=exc.feedback, error=str(exc))
                        save()
                        raise
                    robot.fixed_step = None; event['status'] = 'complete'; save()
                    show_pose(models, base_arm, robot.check_body())
    except KeyboardInterrupt as exc:
        report.update(status='stopped', stop_reason=str(exc)); print('\n已请求停止，退出时不回零。', flush=True)
    except Exception as exc:
        report.update(status='failed', error=str(exc)); result = 1
        print('键盘控制停止：' + str(exc), flush=True)
    finally:
        if robot is not None:
            robot.keys = None; robot.guard = False
            if gripper is not None and gripper.pending:
                try: report['gripper_stop'] = gripper.stop()
                except Exception as exc:
                    result = 1; report['gripper_stop'] = {'hold_command_sent': False, 'error': str(exc)}
                    print('左夹爪中止保持命令未确认：' + str(exc), flush=True)
            if enabled:
                try:
                    robot.idle(); report['cleanup_idle_confirmed'] = True
                    print('已确认空闲，保留当前位置。', flush=True)
                except Exception as exc:
                    result = 1; report.update(cleanup_idle_confirmed=False, cleanup_error=str(exc))
                    print('未确认停止，请现场使用急停：' + str(exc), flush=True)
            if gripper is not None:
                try: report['gripper_cleanup'] = gripper.cleanup()
                except Exception as exc:
                    result = 1; report['gripper_cleanup'] = {'error': str(exc)}
                    print('未确认左夹爪控制器停用，请现场检查：' + str(exc), flush=True)
            try: report['final_joints'] = robot.state()
            except RuntimeError: pass
            robot.close()
        save()
        for s, handler in signals.items(): signal.signal(s, handler)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--solution', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--preview-key', choices=list(TRANSLATION_KEYS) + list(JOINT_KEYS))
    p.add_argument('--joint-limits', type=Path, help='启动脚本复制的厂家关节限制，仅用于试摇')
    p.add_argument('--preview-shake', action='store_true', help='只读预览当前姿态的会话试摇')
    wrist_shake.add_motion_arguments(p, prefix='shake-')
    p.add_argument('--target-left-neutral', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                   help='左夹爪中心绝对目标，left_neutral 坐标，单位米；默认只读规划，--execute 后按 g/y 执行')
    p.add_argument('--target-orientation', choices=('auto', 'keep'), default='auto',
                   help='绝对到点朝向：auto 夹爪沿起终点水平连线并保持水平；keep 保留原朝向策略')
    p.add_argument('--joint', type=int, choices=range(1, 7), default=5)
    p.add_argument('--step-mm', type=float, default=5.)
    p.add_argument('--joint-deg', type=float, default=1.)
    return run(p.parse_args())


if __name__ == '__main__': raise SystemExit(main())
