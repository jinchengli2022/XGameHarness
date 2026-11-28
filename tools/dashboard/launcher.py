"""Launch the same foreground state scripts used by terminal operators."""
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
}


class StageBusy(Exception):
    pass


class StageLauncher:
    def __init__(self, root):
        self.root = root
        self.logs = root / '.build/dashboard/launches'
        self.lock = threading.Lock()
        self.process = None
        latest = max(self.logs.glob('*/launch.json'), key=lambda p: p.stat().st_mtime, default=None)
        self.last = read(latest, {}) if latest else {}

    def status(self):
        with self.lock:
            return dict(self.last, running=self.process is not None) if self.last else None

    def start(self, data, busy):
        if not isinstance(data, dict) or not isinstance(data.get('task'), str) or data['task'] not in STAGES:
            raise ValueError('请选择阶段 00–04')
        task, arm = data['task'], data.get('arm')
        script, prefix, name = STAGES[task]
        token = data.get('token')
        if not isinstance(token, str) or not re.fullmatch('[0-9a-f]{32}', token):
            raise ValueError('无效的本次启动编号')
        keys = {'task', 'arm', 'debug', 'token'}
        if task == 'reveal_and_read_dice':
            keys.add('height_m')
        if set(data) != keys or arm not in ('left', 'right') or type(data['debug']) is not bool:
            raise ValueError('请核对手臂及阶段参数')
        operation = prefix + '-' + token
        args = ['/usr/bin/bash', str(self.root / 'state' / script), '--execute', operation, arm]
        if task == 'reveal_and_read_dice':
            height = data['height_m']
            if type(height) not in (int, float) or not math.isfinite(height) or height <= 0:
                raise ValueError('请填写正的有限抬升高度')
            calibration = self.root / 'calibration/urdf-fixed.json'
            args.extend((str(height), hashlib.sha256(calibration.read_bytes()).hexdigest()))
        if data['debug']:
            args.append('--debug')
        folder = self.logs / operation
        with self.lock:
            if folder.exists():
                saved = read(folder / 'launch.json', {})
                if saved.get('inputs') != data:
                    raise StageBusy('启动编号已被使用，请核对原记录')
                return dict(saved, running=self.process is not None and self.last['operation'] == operation)
            if self.process is not None or busy():
                raise StageBusy('已有阶段或物体定位正在运行')
            if (self.root / '.build/stages' / operation).exists():
                raise StageBusy('该运行编号已有阶段记录')
            folder.mkdir(mode=0o700, parents=True, exist_ok=False)
            meta = dict(operation=operation, task=task, name=name, arm=arm, inputs=data,
                        started=time.time(), returncode=None)
            atomic_json(folder / 'launch.json', meta)
            env = dict(os.environ, VIRTUAL_ENV=str(self.root / '.venv'), PYTHONUNBUFFERED='1')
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
            self.process, self.last = child, meta
            threading.Thread(target=self._wait, args=(child, folder, meta), daemon=True).start()
            return dict(meta, running=True)

    def _wait(self, child, folder, meta):
        code = child.wait()
        with self.lock:
            self.process = None
            meta.update(returncode=code, finished=time.time())
            atomic_json(folder / 'launch.json', meta)

    def interrupt(self, operation):
        with self.lock:
            if not self.process or self.last['operation'] != operation:
                raise StageBusy('该网页阶段已经结束或已切换')
            self.process.send_signal(signal.SIGINT)
            return dict(operation=operation, interrupt_requested=True)
