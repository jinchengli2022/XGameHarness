"""Update the fixed head-camera/arm transforms from the running URDF, read-only."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import uuid
from bright2 import ROOT
from bright2.contracts import atomic_json

CONTAINER = 'ex001_client-robot_client-1'


def run(*command):
    subprocess.run(command, check=True, timeout=45)


def update():
    archive = ROOT / '.build/urdf-calibration'
    archive.mkdir(parents=True, exist_ok=True)
    # Serialize file replacement only; no robot controller/session is acquired.
    with (archive / 'update.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        work = Path(tempfile.mkdtemp(prefix='update-', dir=archive))
        remote = '/tmp/bright2-urdf-' + uuid.uuid4().hex
        shutil.copytree(ROOT / 'src/bright2', work / 'bright2',
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        run('docker', 'exec', CONTAINER, 'mkdir', '-m', '700', remote)
        run('docker', 'cp', str(work / 'bright2'), CONTAINER + ':' + remote + '/bright2')
        shell = ('source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; '
                 'exec python3 -m bright2.adapters.ex001.calibration --output "$1/result"')
        run('docker', 'exec', CONTAINER, 'bash', '-c', shell, 'bright2-urdf-update', remote)
        run('docker', 'cp', CONTAINER + ':' + remote + '/result', str(work / 'result'))
        raw = (work / 'result/solution.json').read_bytes()
        solution = json.loads(raw)
        if solution.get('status') != 'urdf_fixed_camera' or solution.get('hardware_commands_sent') is not False:
            raise ValueError('invalid read-only snapshot')
        destination = ROOT / 'calibration/urdf-fixed.json'
        destination.parent.mkdir(exist_ok=True)
        if destination.exists():
            shutil.copy2(destination, work / 'previous-solution.json')
        atomic_json(destination, solution)
        print('已更新：' + str(destination))
        print('来源：运行中的 robot_description；未使能、未发送运动命令。')
        print('固定身体姿态：' + json.dumps(solution['fixed_body'], ensure_ascii=False))
        print('calibration_id：' + hashlib.sha256(destination.read_bytes()).hexdigest())
        print('记录：' + str(work / 'result'))
        print('后续新会话使用此快照；头部/升降姿态或 URDF 改变后重新运行本命令。')
        return destination


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    update()


if __name__ == '__main__':
    main()
