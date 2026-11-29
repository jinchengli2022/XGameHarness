"""Host I/O for reusing one RGB-D capture for dice scoring and localization."""
import json
from pathlib import Path
import struct
import subprocess

from bright2.contracts import atomic_json, CapabilityError


def capture_rgbd(settings, folder):
    """Keep the existing PoseBridge sender's RGB, depth and camera metadata."""
    client = Path(settings['client_root']).expanduser()
    sender = client / 'src/pos3r/robot_rgb_sender.py'
    try:
        with sender.open('rb') as source:
            captured = subprocess.run(
                ['docker', 'exec', '-i', 'ex001_client-robot_client-1', 'bash', '-lc',
                 'source /opt/xr/bot/setup.bash && exec python3 -u - --rgbd-once'],
                stdin=source, capture_output=True, timeout=30,
            )
    except subprocess.TimeoutExpired:
        raise CapabilityError('DICE_FRAME_CAPTURE_FAILED', '读点 RGB-D 图像采集超时') from None
    if captured.returncode:
        raise CapabilityError('DICE_FRAME_CAPTURE_FAILED', '读点 RGB-D 图像采集失败')
    size, = struct.unpack_from('!I', captured.stdout)
    meta = json.loads(captured.stdout[4:4 + size])
    payload = captured.stdout[4 + size:]
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'head.jpg').write_bytes(payload[:meta['payload_bytes']])
    if 'depth' in meta:
        (folder / 'depth.png').write_bytes(payload[meta['payload_bytes']:])
    atomic_json(folder / 'rgbd.json', meta)
    return meta


def segment_saved_frame(settings, folder, prompt, output, bbox=None):
    """Use the installed SAM 3 client; never acquire another image here."""
    client = Path(settings['client_root']).expanduser()
    # The client uses system Pillow and its private NumPy fallback. The dashboard
    # prepends harness/.venv/bin to PATH; that environment does not include Pillow.
    command = ['/usr/bin/python3', str(client / 'scripts/request_sam3.py'),
               '--image', str(folder / 'head.jpg'), '--text', prompt,
               '--top1', '--output', str(output), '--timeout', str(settings['timeout_s'])]
    if bbox is not None:
        command.extend(['--box', *map(str, bbox)])
    try:
        completed = subprocess.run(command, cwd=client, capture_output=True,
                                   timeout=settings['timeout_s'] + 40)
    except subprocess.TimeoutExpired:
        raise CapabilityError('DICE_FRAME_SEGMENT_FAILED', f'读点原图分割超时：{prompt}') from None
    stderr = completed.stderr.decode(errors='replace').strip()
    atomic_json(output.with_suffix('.client.json'), dict(
        command=command, returncode=completed.returncode,
        stdout=completed.stdout.decode(errors='replace'), stderr=stderr,
    ))
    if completed.returncode:
        reason = stderr.splitlines()[-1] if stderr else '客户端未提供错误输出'
        raise CapabilityError('DICE_FRAME_SEGMENT_FAILED',
            f'读点原图分割失败：{prompt}；客户端退出码 {completed.returncode}；{reason}')
