"""Attach the terminal to one ROS stage. Only host I/O is serviced here."""
from contextlib import contextmanager
import re
import math
import os
import time
import shutil
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

from bright2 import PACKAGE_DIR, ROOT
from bright2.adapters.docker import run
from bright2.adapters.dice_recognition import request_dice
from bright2.adapters.posebridge.client import request_pose
from bright2.adapters.posebridge.settings import DEFAULT_PATH, DEFAULT_POSEBRIDGE, load_posebridge_settings
from bright2.agent.client import CONTAINER, LIMITS_CONTAINER, LIMITS_PATH
from bright2.contracts import CapabilityError, atomic_json, dumps, identifier, loads


@contextmanager
def terminal_signals():
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    old = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGHUP, signal.SIGTERM)}
    try:
        yield
    finally:
        for sig, handler in old.items():
            signal.signal(sig, handler)


def held_close_position(stages, record, arm):
    """Read completed feedback, including stage-1 records written before request_id was stored."""
    if record.get('arm') != arm:
        return None
    operation = identifier(record['operation_id'])
    key = identifier(record.get('request_id', operation+'-close'))
    path = stages/operation/'requests'/(key+'.json')
    if not path.is_file():
        return None
    reply = loads(path.read_bytes())
    data = reply.get('data', {})
    if (reply.get('request_id') != key or reply.get('capability') != 'gripper.command'
            or reply.get('executed') is not True or reply.get('error') is not None
            or reply.get('checks', {}).get('gripper_command') != 'completed'
            or data.get('arm') != arm or (reply.get('status'), data.get('gripper_status')) not in
               (('succeeded', 'closed_reached'), ('unknown', 'close_not_fully_reached'))):
        return None
    position = (data.get('feedback') or {}).get('position_rad')
    return position if type(position) in (float, int) and math.isfinite(position) else None


def cover_table_io(event, directory, hold):
    record = loads(hold.read_bytes()) if hold.is_file() else {}
    arm = event['arm']
    if record.get('arm') != arm:
        raise CapabilityError('LOAD_ARM_CHANGED', '持盅记录已变化')
    # The close request distinguishes multiple grasps even within one operation.
    op = record['operation_id']
    grasp = dict(arm=arm, operation_id=op, request_id=record.get('request_id', op+'-close'))
    kind = event['event']
    if kind == 'save_grasp_die':
        if op != directory.name or grasp['request_id'] != op+'-close':
            raise CapabilityError('GRASP_CHANGED', '阶段 1 的闭爪记录已变化')
        record['white_die'] = dict(event['white_die'], grasp=grasp)
        atomic_json(hold, record)
        return
    if kind == 'begin_cover':
        die = record.get('white_die')
        if not die or die.get('grasp') != grasp or die.get('frame') != arm+'_neutral':
            raise CapabilityError('DIE_OBSERVATION_MISSING', '当前持盅记录缺少同次阶段 1 的白骰位置，无法罩骰')
        identifier(die.get('observation_id'))
        if die.get('calibration_id') != event['calibration_id']:
            raise CapabilityError('CALIBRATION_MISMATCH', '阶段 1 的白骰位置与当前标定不匹配')
        if record.pop('cover_table', None) is not None:
            atomic_json(hold, record)
        return dict(grasp=grasp, white_die=die)
    if kind == 'save_cover_table':
        if event['grasp'] != grasp:
            raise CapabilityError('GRASP_CHANGED', '罩骰期间持盅记录已变化')
        record['cover_table'] = dict(event['table'], grasp=grasp, cover_operation=directory.name)
        atomic_json(hold, record)
        return
    table = record.get('cover_table')
    if (table and table['grasp'] == grasp and table['calibration_id'] == event['calibration_id']):
        return table
    return None


def host_io(event, directory, remote, settings):
    kind = event["event"]
    hold = directory.parent / "held-arm.json"
    if kind in ('save_grasp_die', 'begin_cover', 'save_cover_table', 'get_cover_table'):
        return cover_table_io(event, directory, hold)
    if kind == 'forget_cover_table':
        record = loads(hold.read_bytes()) if hold.is_file() else {}
        if record.get('arm') == event['arm'] and ('cover_table' in record or 'white_die' in record):
            record.pop('cover_table', None)
            record.pop('white_die', None)
            atomic_json(hold, record)
        return
    if kind == "held_arm":
        return loads(hold.read_bytes())["arm"] if hold.is_file() else None
    if kind in ("held_grasp_origin", "held_grasp_geometry"):
        record = loads(hold.read_bytes()) if hold.is_file() else {}
        if record.get("arm") != event["arm"]:
            raise CapabilityError("LOAD_ARM_CHANGED", "持盅记录已变化")
        if kind == "held_grasp_geometry":
            return {key: record.get(key) for key in ("grasp_origin_offset_m", "tcp_to_side_grasp")}
        return record.get("grasp_origin_offset_m")
    if kind == "held_close_position":
        return held_close_position(directory.parent, loads(hold.read_bytes()), event["arm"]) if hold.is_file() else None
    if kind == "hold":
        record = {"arm": event["arm"], "operation_id": directory.name}
        if event.get("grasp_origin_offset_m") is not None:
            record["grasp_origin_offset_m"] = event["grasp_origin_offset_m"]
        if event.get("tcp_to_side_grasp") is not None:
            record["tcp_to_side_grasp"] = event["tcp_to_side_grasp"]
        if "request_id" in event:
            record["request_id"] = event["request_id"]
        atomic_json(hold, record)
    elif kind == "release":
        hold.unlink(missing_ok=True)
    elif kind == "pose":
        evidence = directory / "perception" / identifier(event["request_id"])
        evidence.mkdir(parents=True)
        return request_pose(settings, evidence, obj=event["object"])
    elif kind == "dice":
        oid = identifier(event["observation_id"])
        image = run(["docker", "exec", CONTAINER, "cat", f"{remote}/run/observations/{oid}/head.jpg"]).stdout
        return request_dice(image, include_annotated=event["include_annotated"])
    else:
        raise ValueError(f"Unknown host I/O request: {kind}")


def record_progress(directory, progress, update):
    stamp = time.time()
    if update.get("phase") == "running":
        progress.update(details={}, error=None)
        if update["step"].startswith("motion.plan_"):
            progress.update(poses=[], geometry={})
    if "pose" in update:
        progress.setdefault("poses", []).append(update["pose"])
    if "observation" in update:
        obs = update["observation"]
        progress.setdefault("observations", {})[obs["object"]] = obs
    progress.update(update, updated=stamp)
    try:
        with (directory / "events.jsonl").open("a") as stream:
            stream.write(dumps(dict(update, time=stamp)) + "\n")
    except OSError:
        pass
    try:
        temp = directory / "activity.tmp"
        temp.write_text(dumps(progress))
        temp.replace(directory / "activity.json")
    except OSError:
        pass  # A display record cannot interrupt control.


def run_job(task, operation, arm, inputs, *, execute, debug_speed=False):
    directory = ROOT / ".build/stages" / identifier(operation)
    try:
        directory.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError:
        raise CapabilityError("OPERATION_EXISTS", f"操作 ID 已存在，记录在 {directory}") from None
    print(f"[{operation}] 准备前台 ROS 程序", file=sys.stderr, flush=True)
    needs_pose = task == "grasp_cup" or (task == "call" and inputs["capability"] == "perception.locate_object")
    settings = load_posebridge_settings(DEFAULT_PATH) if needs_pose and DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    remote = run(["docker", "exec", CONTAINER, "mktemp", "-d", "/tmp/harness-stage-XXXXXXXX"]).stdout.decode().strip()
    if not re.fullmatch(r"/tmp/harness-stage-[A-Za-z0-9]+", remote):
        raise RuntimeError("Unexpected container work directory")
    owner = Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19]
    atomic_json(directory / "run.json", {"operation_id": operation, "arm": arm, "remote": remote, "task": task,
               "debug_speed": debug_speed, "pid": os.getpid(), "process_start": owner, "started": time.time()})
    progress = {"observations": {}}
    spec = dict(task=task, operation=operation, arm=arm, inputs=inputs, execute=execute, settings=settings, debug_speed=debug_speed)
    # One bundle transfer, then one copy of the resulting artifacts at exit.
    with tempfile.TemporaryDirectory() as temp:
        bundle = Path(temp) / "package"
        bundle.mkdir(mode=0o755)
        files = bundle / "inputs"
        files.mkdir()
        atomic_json(bundle / "job.json", spec)
        for source in (PACKAGE_DIR, ROOT / "atomic"):
            shutil.copytree(source, bundle / source.name, ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copyfile(ROOT / "calibration/urdf-fixed.json", files / "solution.json")
        (files / "joint_limits.yaml").write_bytes(run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout)
        # The robot account has the same UID inside and outside the container.
        run(["docker", "cp", "-a", str(bundle), f"{CONTAINER}:{remote}/"])
    shell = ('source /opt/xr/setup.bash >&2 && cd "$1" && mkdir run && cp package/inputs/* run/ && cd package && export PYTHONPATH="$PWD:${PYTHONPATH:-}" '
             '&& exec python3 -u -m bright2.execution.foreground')
    command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "stage", remote]
    reply = None
    with terminal_signals():
        try:
            with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  start_new_session=True) as proc:
                try:
                    for line in proc.stdout:
                        event = loads(line)
                        if event["event"] == "progress":
                            record_progress(directory, progress, event["update"])
                            continue
                        if event["event"] == "result":
                            reply = event["reply"]
                            record_progress(directory, progress, dict(outcome=reply.get("status"), error=reply.get("error"),
                                        result={k: reply[k] for k in ("completion", "gripper_status", "grasp_check") if k in reply}))
                            continue
                        try:
                            response = {"data": host_io(event, directory, remote, settings)}
                        except CapabilityError as exc:
                            response = {"error": {"code": exc.code, "message": str(exc), "status": exc.status}}
                        except (OSError, ValueError, RuntimeError) as exc:
                            response = {"error": {"code": "HOST_IO_FAILED", "message": str(exc), "status": "failed"}}
                        proc.stdin.write(dumps(response) + "\n")
                        proc.stdin.flush()
                finally:
                    # EOF cancels at the next ROS spin, including during a trajectory.
                    try:
                        proc.stdin.close()
                    except BrokenPipeError:
                        pass
                    # Drain the final report while the ROS thread unwinds on EOF.
                    for _ in proc.stdout:
                        pass
                    proc.wait()
        finally:
            # The constructor and failed steps can produce evidence as well.
            run(["docker", "cp", f"{CONTAINER}:{remote}/run/.", str(directory)])
            run(["docker", "exec", CONTAINER, "rm", "-rf", "--", remote])
    if reply is None or proc.returncode:
        raise RuntimeError(f"前台 ROS 程序退出（{proc.returncode}），运行记录在 {directory}")
    return reply
