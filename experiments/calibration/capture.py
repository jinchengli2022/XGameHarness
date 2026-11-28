from bright2 import ROOT
import argparse
from datetime import datetime
from datetime import timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import termios
import tty
from bright2.core.calibration import save_json
from bright2.core.calibration import pose_difference
from bright2.core.calibration import assess
from bright2.core.calibration import totals

"""Keyboard-driven, host-side read-only camera calibration recorder (stdlib only)."""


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
                process = runner(['bash', str(root / 'tools/dev/inspect_frames.sh')], cwd=root,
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
    root = ROOT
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
