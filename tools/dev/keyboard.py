from bright2.core.calibration import validate_urdf_model, validate_fixed_body
from bright2.adapters.ex001.body import HomeRobot
import argparse
from contextlib import contextmanager
import hashlib
import json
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
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.frames import rigid
from bright2.core.motion.geometry import base_to_arm
from bright2.core.motion.shake import horizontal_geometry
from bright2.adapters.ex001.gripper import Gripper
from bright2.adapters.ex001.gripper import TARGETS as GRIPPER_KEYS
import bright2.adapters.ex001.held_shake as keyboard_shake
import bright2.core.motion.shake as wrist_shake
from bright2.core.motion.arm import TRANSLATION_KEYS
from bright2.core.motion.arm import JOINT_KEYS
from bright2.core.motion.arm import validate_steps
from bright2.core.motion.arm import validate_absolute_target
from bright2.core.motion.arm import make_absolute_goal
from bright2.core.motion.arm import plan_absolute_target
from bright2.core.motion.arm import start_drift
from bright2.core.motion.arm import make_goal
from bright2.core.motion.arm import inspect_jog
from bright2.core.motion.arm import checked_compute
from bright2.adapters.ex001.arm import KeyboardRobot
from bright2.core.motion.arm import ArrivalNotReached
from bright2.core.motion.arm import arrival_sample
from bright2.core.motion.arm import wait_arrival
from bright2.core.motion.arm import plan_step

"""Left-arm bounded keyboard jogging. Read-only unless --execute, never home."""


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
    if solution['status'] not in ('static_camera_pairs_candidate', 'urdf_fixed_camera'):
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
        if robot is not None and report['events']:
            event = report['events'][-1]
            event['max_held_joint_delta_rad'] = dict(robot.held_joint_peaks)
            if getattr(robot, 'execution_start_drift', None) is not None:
                event['controller_start_drift'] = robot.execution_start_drift
        (args.output / 'keyboard.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    def interrupted(*_): raise KeyboardInterrupt('signal / terminal disconnected')
    signals = {s: signal.signal(s, interrupted) for s in (signal.SIGTERM, signal.SIGHUP)}
    robot = None; gripper = None; enabled = False; result = 0
    try:
        robot = KeyboardRobot(); gripper = Gripper(robot); xml = robot.description()
        validate_urdf_model(solution, xml)
        (args.output / 'robot.urdf').write_text(xml)
        deadline = time.monotonic() + 10
        while (not robot.messages['joints'] or robot.mode is None) and time.monotonic() < deadline: robot.spin()
        initial = robot.check_body(); robot.check_idle()
        names = {j.get('name') for j in ET.fromstring(xml).findall('joint')}
        robot.stationary_arm_hold = {n: initial[n] for n in ARM_NAMES[6:]}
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
                        robot.held_joint_peaks.clear()
                        robot.execution_start_drift = None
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
                            robot.spin()
                            event['pre_execution_drift'] = start_drift(robot.check_body(), state)
                            grip_now = keyboard_shake.require_closed_session(robot, gripper)
                            event['pre_execution_drift']['gripper_delta_rad'] = grip_now['position_rad']-grip_start['position_rad']
                            event['status'] = 'executing'; report['executed'] = True; save()
                            keyboard_shake.execute(robot, gripper, trajectory, state, info, event)
                        except (Exception, KeyboardInterrupt) as exc:
                            event.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=str(exc))
                            save(); raise
                        event['status'] = 'shake_complete'; save()
                        print('试摇轨迹执行完成，周期数和返回腕角已记录，继续键盘操作。', flush=True)
                        continue
                    if key in GRIPPER_KEYS:
                        robot.busy = True
                        state = robot.check_body()
                        robot.held_joint_peaks.clear()
                        robot.execution_start_drift = None
                        event = {'key': key, 'kind': 'left_gripper', 'status': 'preparing',
                                 'action': 'open' if key == 'o' else 'close', 'start': state, 'feedback': {}}
                        report['events'].append(event); save()
                        event['interfaces'] = gripper.verify()
                        robot.spin()
                        event['pre_execution_drift'] = start_drift(robot.check_body(), state)
                        if not enabled:
                            enabled = True; robot.guard = False
                            robot.enable_test(); robot.active = True; robot.guard = True
                        robot.spin()
                        event['after_enable_start_drift'] = start_drift(robot.check_body(), state)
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
                    robot.held_joint_peaks.clear()
                    robot.execution_start_drift = None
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
                    robot.spin()
                    event['pre_execution_drift'] = start_drift(robot.check_body(), state)
                    if not enabled:
                        enabled = True; robot.guard = False
                        robot.enable_test()
                        robot.active = True; robot.guard = True
                    robot.spin()
                    event['after_enable_start_drift'] = start_drift(robot.check_body(), state)
                    robot.fixed_step = {n: state[n] for n in ARM_NAMES if n not in goal}
                    report['executed'] = True; event['status'] = 'executing'; save()
                    robot.execute(trajectory, state, {n: end[n] for n in goal})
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
