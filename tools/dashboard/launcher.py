"""Launch foreground state scripts and deployed evaluation Cases."""
import hashlib
import math
import os
import re
import signal
import subprocess
import threading
import time

from bright2.contracts import atomic_json
from tools.dashboard.replay import read


# Script, terminal operation prefix, display label.
STAGES = {
    'release_and_home': ('00_release_and_home.sh', 'reset', '00 松爪复位'),
    'grasp_cup': ('01_grasp_cup.sh', 'grasp', '01 抓取骰盅'),
    'cover_dice': ('02_cover_dice.sh', 'cover', '02 罩住骰子'),
    'shake_cup': ('03_shake_cup.sh', 'shake', '03 摇盅'),
    'reveal_and_read_dice': ('04_reveal_and_read_dice.sh', 'reveal', '04 揭盅读点'),
    'replace_cup': ('05_replace_cup.sh', 'replace', '05 重新定位并罩骰'),
}

CASE_NAMES = {
    'case1': 'Case 1 · 基础完成',
    'case2': 'Case 2 · 摇骰读数',
    'case3': 'Case 3 · 点数挑战',
    'case4': 'Case 4 · 加难与位置泛化',
    'case5': 'Case 5 · 人为干扰',
    'case6': 'Case 6 · 相似物与背景',
}
CASES = dict(CASE_NAMES)


class StageBusy(Exception):
    pass


class StageLauncher:
    def __init__(self, root):
        self.root = root
        self.logs = root / '.build/dashboard/launches'
        self.lock = threading.Lock()
        self.processes = {}
        latest = max(self.logs.glob('*/launch.json'), key=lambda p: p.stat().st_mtime, default=None)
        self.last = read(latest, {}) if latest else {}

    def status(self):
        with self.lock:
            if self.processes:
                _, meta = max(self.processes.values(), key=lambda entry: entry[1]['started'])
                return dict(meta, running=True, active_operations=list(self.processes))
            return dict(self.last, running=False, active_operations=[]) if self.last else None

    def start(self, data):
        if not isinstance(data, dict) or not isinstance(data.get('task'), str) or data['task'] not in STAGES:
            raise ValueError('请选择阶段 00–05')
        task, arm = data['task'], data.get('arm')
        script, prefix, name = STAGES[task]
        token = data.get('token')
        if not isinstance(token, str) or not re.fullmatch('[0-9a-f]{32}', token):
            raise ValueError('无效的本次启动编号')
        keys = {'task', 'arm', 'debug', 'token'}
        if task == 'reveal_and_read_dice':
            keys.add('height_m')
            keys.update(key for key in ('tilt_deg', 'lateral_m') if key in data)
        if set(data) != keys or arm not in ('left', 'right') or type(data['debug']) is not bool:
            raise ValueError('请核对手臂及阶段参数')
        operation = prefix + '-' + token
        args = ['/usr/bin/bash', str(self.root / 'state' / script), '--execute', operation, arm]
        if task == 'reveal_and_read_dice':
            height = data['height_m']
            tilt = data.get('tilt_deg', 45.)
            lateral = data.get('lateral_m', .1)
            if any(type(value) not in (int, float) or not math.isfinite(value) for value in (height, tilt, lateral)):
                raise ValueError('抬升高度、侧移距离和侧倾角度需要填写数字')
            calibration = self.root / 'calibration/urdf-fixed.json'
            args.extend((str(height), hashlib.sha256(calibration.read_bytes()).hexdigest(),
                         '--tilt-deg', str(tilt), '--lateral-m', str(lateral)))
        if data['debug']:
            args.append('--debug')
        return self._launch(data, operation, name, args)

    def start_case(self, data):
        if not isinstance(data, dict):
            raise ValueError('请提供评测命令、手臂及启动编号')
        keys = {'task', 'arm', 'token'}
        if data.get('task') == 'case5' and 'fast_mode' in data:
            keys.add('fast_mode')
        if set(data) != keys:
            raise ValueError('请提供评测命令、手臂及启动编号')
        task, arm, token = data['task'], data['arm'], data['token']
        if not isinstance(task, str) or task not in CASES:
            raise ValueError('请选择 Case 1–6')
        if arm not in ('auto', 'left', 'right'):
            raise ValueError('请选择自动选臂、左臂或右臂')
        if not isinstance(token, str) or not re.fullmatch('[0-9a-f]{32}', token):
            raise ValueError('无效的本次启动编号')
        fast_mode = data.get('fast_mode', False)
        if type(fast_mode) is not bool:
            raise ValueError('快速模式需要使用布尔值')
        operation = task + '-' + token
        script = self.root / 'ZYT_Cases' / (task + '.py')
        args = ['/usr/bin/python3', '-u', str(script), operation, arm, '--execute']
        if fast_mode:
            args.append('--fast-mode')
        name = CASES[task] + (' · 快速模式' if fast_mode else '')
        return self._launch(data, operation, name, args)

    def _launch(self, data, operation, name, args):
        task, arm = data['task'], data['arm']
        folder = self.logs / operation
        with self.lock:
            if folder.exists():
                saved = read(folder / 'launch.json', {})
                if saved.get('inputs') != data:
                    raise StageBusy('启动编号已被使用，请核对原记录')
                return dict(saved, running=operation in self.processes)
            if (self.root / '.build/stages' / operation).exists():
                raise StageBusy('该运行编号已有阶段记录')
            folder.mkdir(mode=0o700, parents=True, exist_ok=False)
            meta = dict(operation=operation, task=task, name=name, arm=arm, inputs=data,
                        started=time.time(), returncode=None)
            atomic_json(folder / 'launch.json', meta)
            env = dict(os.environ, VIRTUAL_ENV=str(self.root / '.venv'), PYTHONUNBUFFERED='1',
                       ZYT_HARNESS_ROOT=str(self.root))
            env['PATH'] = str(self.root / '.venv/bin') + os.pathsep + os.environ.get('PATH', os.defpath)
            with (folder / 'console.log').open('xb') as output:
                try:
                    child = subprocess.Popen(args, cwd=self.root, env=env, stdin=subprocess.DEVNULL,
                                             stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
                except OSError as exc:
                    output.write((str(exc) + '\n').encode())
                    meta['launch_error'] = str(exc)
                    self.last = meta
                    atomic_json(folder / 'launch.json', meta)
                    raise
            self.processes[operation] = (child, meta)
            self.last = meta
            threading.Thread(target=self._wait, args=(child, folder, meta), daemon=True).start()
            return dict(meta, running=True)

    def _wait(self, child, folder, meta):
        code = child.wait()
        with self.lock:
            self.processes.pop(meta['operation'], None)
            meta.update(returncode=code, finished=time.time())
            atomic_json(folder / 'launch.json', meta)

    def interrupt(self, operation):
        with self.lock:
            entry = self.processes.get(operation)
            if entry is None:
                return dict(operation=operation, interrupt_requested=False, running=False)
            entry[0].send_signal(signal.SIGINT)
            return dict(operation=operation, interrupt_requested=True)
