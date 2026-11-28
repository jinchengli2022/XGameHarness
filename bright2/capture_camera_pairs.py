"""Keyboard-driven, host-side read-only camera calibration recorder (stdlib only)."""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import termios
import tty


def save_json(path, data):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def read_key(stream=sys.stdin):
    """Single key, with terminal settings restored even on Ctrl-C."""
    fd = stream.fileno()
    previous = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        return stream.read(1).lower()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


def pose_difference(a, b):
    distance = math.sqrt(sum((a[i][3] - b[i][3]) ** 2 for i in range(3)))
    # trace(Ra.T Rb) is the Frobenius inner product.
    cosine = (sum(a[i][j] * b[i][j] for i in range(3) for j in range(3)) - 1) / 2
    return distance, math.degrees(math.acos(max(-1., min(1., cosine))))


def assess(data, reference, previous_stamps):
    """Accept each camera pair separately; reject incompatible static setups."""
    reasons = []
    views = data['views']
    stamps = {name: view['image_stamp'] for name, view in views.items()}
    if not all(math.isfinite(value) for value in stamps.values()):
        reasons.append('图像时间戳无效')
    if previous_stamps and any(stamps[n] <= previous_stamps[n] for n in stamps):
        reasons.append('图像时间戳未更新')
    skews = [v['skew_ms'] for v in views.values()] + list(data['image_state_skews_ms'].values())
    if any(not math.isfinite(v) or v < 0 or v > 80 for v in skews):
        reasons.append('图像/机械臂时间差超过 80 ms 或无效')
    joint_skews = {name: abs(state['stamp'] - data['stamp']) * 1000
                   for name, state in data['robot_configuration'].items()}
    if any(not math.isfinite(v) or v > 200 for v in joint_skews.values()):
        reasons.append('头部/升降反馈不够新鲜（超过 200 ms）')
    if reference:
        if data['source_sha256'] != reference['source_sha256']:
            reasons.append('标定文件发生变化')
        for name in ('head', 'left', 'right'):
            if any(views[name][k] != reference['views'][name][k] for k in ('K', 'D', 'model')):
                reasons.append(f'{name} 相机内参发生变化')
        for side in ('left', 'right'):
            distance, angle = pose_difference(data['T_head_frame'][side + '_link6'],
                                              reference['T_head_frame'][side + '_link6'])
            if not math.isfinite(distance + angle) or distance > .002 or angle > .5:
                reasons.append(f'{side} 臂相对本轮起点发生变化（>2 mm 或 >0.5°）')
        for name, tolerance in (('head', math.radians(.2)), ('lift', .001)):
            now = data['robot_configuration'][name]
            old = reference['robot_configuration'][name]
            if now['names'] != old['names'] or len(now['position']) != len(old['position']):
                reasons.append(f'{name} 反馈格式发生变化')
            elif any(not math.isfinite(x - y) or abs(x - y) > tolerance
                     for x, y in zip(now['position'], old['position'])):
                reasons.append(f'{name} 相对本轮起点发生变化')
    visible = {name: bool(views[name]['marker_id_0_detected']) for name in ('head', 'left', 'right')}
    if visible['head']:
        errors = data.get('marker', {}).get('candidate_errors_px', [])
        if not errors or not math.isfinite(errors[0]) or errors[0] > 1.5:
            reasons.append('头部标记姿态拟合误差过大或缺失')
    valid = {side: not reasons and visible['head'] and visible[side] for side in ('left', 'right')}
    return {'visible': visible, 'valid_pairs': valid, 'reasons': reasons,
            'joint_skews_ms': joint_skews}, stamps


def totals(session):
    result = {role: {side: 0 for side in ('left', 'right')} for role in ('fit', 'validation')}
    for position in session['positions']:
        if position.get('excluded') or position['status'] != 'complete':
            continue
        for side in ('left', 'right'):
            if position['valid_counts'][side] >= session['min_valid']:
                result[position['role']][side] += 1
    return result


def run_snapshot(command, *, timeout, **kwargs):
    # Stop the shell/docker subprocess group too when the host UI is interrupted.
    with subprocess.Popen(command, start_new_session=True, **kwargs) as process:
        try:
            process.wait(timeout=timeout)
        except BaseException:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            raise
        return subprocess.CompletedProcess(command, process.returncode)


def capture_position(session, output, root, role, reference, previous_stamps, runner=run_snapshot):
    index = len(session['positions']) + 1
    folder = output / f'position-{index:03d}'
    folder.mkdir()
    position = {'index': index, 'role': role, 'status': 'capturing', 'excluded': False,
                'frames': [], 'valid_counts': {'left': 0, 'right': 0}}
    session['positions'].append(position)
    save_json(output / 'session.json', session)
    try:
        for number in range(1, session['frames_per_position'] + 1):
            destination = folder / f'frame-{number:02d}'
            entry = {'path': str(destination.relative_to(output)), 'status': 'failed'}
            position['frames'].append(entry)
            env = dict(os.environ, BRIGHT2_FRAME_OUTPUT=str(destination))
            with (folder / f'frame-{number:02d}.log').open('w') as log:
                process = runner(['bash', str(root / 'tools/inspect_frames.sh')], cwd=root,
                                 env=env, stdout=log, stderr=subprocess.STDOUT, timeout=45)
            if process.returncode:
                entry['reason'] = f'采集进程失败，退出码 {process.returncode}；见本位置日志'
            else:
                try:
                    data = json.loads((destination / 'frames.json').read_text())
                    quality, stamps = assess(data, reference, previous_stamps)
                    entry.update(status='recorded', **quality)
                    if not quality['reasons']:
                        if reference is None:
                            reference = data
                            session['reference_frame'] = entry['path']
                        previous_stamps = stamps
                    for side in ('left', 'right'):
                        position['valid_counts'][side] += int(quality['valid_pairs'][side])
                    visible = quality['visible']
                    print(f"  {number}/{session['frames_per_position']} 头 {'✓' if visible['head'] else '×'} "
                          f"左 {'✓' if visible['left'] else '×'} 右 {'✓' if visible['right'] else '×'}",
                          flush=True)
                    if quality['reasons']:
                        print('    不计入有效样本：' + '；'.join(quality['reasons']), flush=True)
                except (ValueError, KeyError, TypeError, OSError) as exc:
                    entry['reason'] = f'样本文件检查失败：{type(exc).__name__}'
            if 'reason' in entry:
                print('  ' + entry['reason'], flush=True)
            save_json(output / 'session.json', session)
        position['status'] = 'complete'
    except (KeyboardInterrupt, subprocess.TimeoutExpired):
        position['status'] = 'interrupted'
        raise
    except Exception:
        position['status'] = 'failed'
        raise
    finally:
        save_json(output / 'session.json', session)
    return reference, previous_stamps


def main():
    parser = argparse.ArgumentParser(description='空格/回车采集多位置相机标定数据；不控制机器人。')
    parser.add_argument('--frames', type=int, default=5, help='每个位置的帧数，默认 5')
    parser.add_argument('--min-valid', type=int, default=3, help='一侧有效位置至少需要的帧数，默认 3')
    parser.add_argument('--validation-every', type=int, default=4, help='每几个位置留出验证，默认 4')
    parser.add_argument('--output', type=Path, help='新建结果目录，不覆盖已有目录')
    args = parser.parse_args()
    if not 1 <= args.min_valid <= args.frames <= 30 or args.validation_every < 2:
        parser.error('要求 1 <= min-valid <= frames <= 30，validation-every >= 2')
    if not sys.stdin.isatty():
        parser.error('需要交互终端；远程运行请用 ssh -t xr，然后执行脚本')
    root = Path(__file__).resolve().parents[1]
    output = (args.output or root / '.build/camera-pair-sessions' /
              datetime.now().strftime('session-%Y%m%d-%H%M%S-%f')).resolve()
    output.mkdir(parents=True, exist_ok=False)
    session = {'schema_version': 1, 'status': 'recording', 'motion_authorized': False,
               'purpose': 'static_camera_pairs', 'created_at_utc': datetime.now(timezone.utc).isoformat(),
               'marker': {'dictionary': 'DICT_4X4_50', 'id': 0, 'size_m': .05},
               'frames_per_position': args.frames, 'min_valid': args.min_valid,
               'validation_every': args.validation_every, 'positions': [],
               'limitations': ['No joint fitting or automatic calibration application.',
                              'Visibility/feedback checks do not certify geometric accuracy or spatial diversity.']}
    save_json(output / 'session.json', session)
    print(f'结果目录：{output}\n保持头部和双臂不动；每次移动 50 mm / ID 0 标记的位置或朝向。', flush=True)
    print('空格/回车：采集；v：切换下一位置拟合/验证；u：撤销上一有效记录；q：保存退出。', flush=True)
    reference = previous_stamps = None
    override = None
    try:
        while True:
            index = len(session['positions']) + 1
            role = override or ('validation' if index % args.validation_every == 0 else 'fit')
            print(f"\n位置 {index}（{'验证留出' if role == 'validation' else '拟合'}），摆好码后按空格/回车：", end='', flush=True)
            key = read_key()
            print()
            if key in ('q', '\x04', ''):
                break
            if key == 'v':
                override = 'fit' if role == 'validation' else 'validation'
            elif key == 'u':
                previous = next((p for p in reversed(session['positions']) if not p['excluded']), None)
                if previous:
                    previous['excluded'] = True
                    save_json(output / 'session.json', session)
                    print(f"位置 {previous['index']} 已排除，原始文件保留。", flush=True)
            elif key in (' ', '\n', '\r'):
                print(f"正在采集 {args.frames} 帧，请保持码静止；采集期间的按键不会排队。", flush=True)
                reference, previous_stamps = capture_position(session, output, root, role, reference, previous_stamps)
                override = None
                counts = session['positions'][-1]['valid_counts']
                print(f"本位置有效帧：左 {counts['left']}/{args.frames}，右 {counts['right']}/{args.frames}；"
                      f'每侧至少 {args.min_valid} 帧才计为有效位置。', flush=True)
                print('累计有效位置：' + json.dumps(totals(session), ensure_ascii=False), flush=True)
                print('本位置采完，可以移动标记。', flush=True)
    except KeyboardInterrupt:
        print('\n已中断，保留已采集数据。', flush=True)
    except subprocess.TimeoutExpired:
        print('\n采集超时，已保留数据与日志，本次会话结束。', flush=True)
    finally:
        session['status'] = 'closed'
        session['counts'] = totals(session)
        save_json(output / 'session.json', session)
        print(f'数据已保存：{output / "session.json"}\n仅完成采集，尚未联合拟合或应用标定。', flush=True)


if __name__ == '__main__':
    main()
