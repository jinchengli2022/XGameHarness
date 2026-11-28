"""Host-side packaging and RPC. Never edits the installed inference overlay."""
import fcntl
import hashlib
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import time
import uuid

from .contracts import CapabilityError, atomic_json, dumps, fingerprint, loads, result

ROOT = Path(__file__).resolve().parents[2]
CONTAINER = "ex001_client-robot_client-1"
LIMITS_CONTAINER = "ex001-moveit_servo-1"
LIMITS_PATH = "/opt/xr/bot/ex001_moveit_config/share/ex001_moveit_config/config/joint_limits.yaml"
SESSION_PATTERN = r"s-[a-f0-9]{24}"


def run(command, *, input=None, timeout=30, check=True):
    completed = subprocess.run(command, input=input, capture_output=True, timeout=timeout)
    if check and completed.returncode:
        raise CapabilityError("HOST_COMMAND_FAILED", "Host/container command failed; no raw stderr is forwarded",
                              data={"program": command[0], "exit_code": completed.returncode})
    return completed


def source_id(root=None):
    root = ROOT if root is None else Path(root)
    digest = hashlib.sha256()
    for path in sorted((root / "bright2").rglob("*.py")):
        digest.update(str(path.relative_to(root)).encode() + b"\0" + path.read_bytes())
    calibration = root / "calibration/head-camera-pairs-20261127.json" if root == ROOT else root / "solution.json"
    digest.update(calibration.read_bytes())
    return digest.hexdigest()


def session_path(session_id):
    if not isinstance(session_id, str) or not re.fullmatch(SESSION_PATTERN, session_id):
        raise CapabilityError("INVALID_SESSION", "Use the session_id returned by session start")
    return ROOT / ".build/agent/sessions" / session_id


def descriptor(session_id):
    path = session_path(session_id) / "session.json"
    if not path.is_file():
        raise CapabilityError("SESSION_NOT_FOUND", "No host session descriptor with this ID")
    data = loads(path.read_bytes())
    # Never execute arbitrary commands/paths supplied through a modified descriptor.
    if data.get("remote") != "/tmp/bright2-agent-" + session_id or data.get("container") != CONTAINER:
        raise CapabilityError("INVALID_SESSION", "Session descriptor has unexpected container/path")
    return data


def remote_json(meta, relative):
    path = PurePosixPath(relative)
    if path.is_absolute() or ".." in path.parts:
        raise ValueError("invalid relative artifact path")
    code = "import pathlib,sys; sys.stdout.buffer.write(pathlib.Path(sys.argv[1]).read_bytes())"
    raw = run(["docker", "exec", CONTAINER, "python3", "-c", code, meta["remote"] + "/" + str(path)]).stdout
    return loads(raw)


def start_session(*, allow_motion=False):
    session_id = "s-" + uuid.uuid4().hex[:24]
    local = session_path(session_id)
    local.mkdir(mode=0o700, parents=True)
    bundle = local / "bundle"
    bundle.mkdir()
    shutil.copytree(ROOT / "bright2", bundle / "bright2", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    shutil.copy2(ROOT / "calibration/head-camera-pairs-20261127.json", bundle / "solution.json")
    bundled_id = source_id(bundle)
    if bundled_id != source_id():
        raise CapabilityError("SOURCE_CHANGED", "Repo changed while packaging; no session started")
    limits = run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
    (bundle / "joint_limits.yaml").write_bytes(limits)
    meta = {"session_id": session_id, "container": CONTAINER, "remote": "/tmp/bright2-agent-" + session_id,
            "source_id": bundled_id, "allow_motion": allow_motion, "created_unix_s": time.time(),
            "joint_limits_id": hashlib.sha256(limits).hexdigest()}
    atomic_json(local / "session.json", meta)
    atomic_json(bundle / "session.json", meta)
    run(["docker", "exec", CONTAINER, "mkdir", "-m", "700", meta["remote"]])
    run(["docker", "cp", str(bundle) + "/.", CONTAINER + ":" + meta["remote"]])
    shell = ('source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; '
             'bright2_work=$1; shift; exec python3 -u -m bright2.agent.server --work "$bright2_work" "$@" '
             '>"$bright2_work/server.log" 2>&1')
    command = ["docker", "exec", "-d", CONTAINER, "bash", "-c", shell, "bright2-agent", meta["remote"]]
    if allow_motion:
        command.append("--allow-motion")
    run(command)
    deadline = time.monotonic() + 45
    last = None
    while time.monotonic() < deadline:
        try:
            last = remote_json(meta, "status.json")
            if last.get("state") == "ready":
                return dict(meta, state="ready", status=last, executed=False)
            if last.get("state") == "failed":
                raise CapabilityError("SESSION_START_FAILED", "Session initialization failed; no motion was requested",
                                      data={"session": meta, "status": last})
        except CapabilityError as exc:
            if exc.code != "HOST_COMMAND_FAILED":
                raise
        time.sleep(.2)
    raise CapabilityError("SESSION_START_UNKNOWN", "Initialization has not been confirmed; inspect this session, do not start another blindly",
                          status="unknown", data={"session": meta, "last_status": last})


def exchange(meta, request):
    shell = 'export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; exec python3 -m bright2.agent.transport "$1/control.sock"'
    completed = run(["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "bright2-rpc", meta["remote"]],
                    input=(dumps(request) + "\n").encode(), timeout=12, check=False)
    if completed.returncode:
        raise OSError("RPC unavailable")
    response = loads(completed.stdout)
    if not isinstance(response, dict) or "status" not in response:
        raise ValueError("invalid RPC response")
    return response


def query(meta, request_id):
    request = {"request_id": "query-" + uuid.uuid4().hex, "capability": "request.status",
               "input": {"request_id": request_id}, "execute": False}
    try:
        response = exchange(meta, request)
        if response["status"] != "succeeded":
            return response
        return response["data"]["request"]
    except (OSError, ValueError, subprocess.TimeoutExpired):
        record = remote_json(meta, "requests/" + request_id + ".json")["result"]
        if record["status"] == "running":
            return result(record, "unknown", executed=None,
                          error={"code": "SESSION_UNAVAILABLE", "message": "Last journal entry is running; execution/stop are unconfirmed"})
        return record


def collect_artifacts(meta, response):
    data = response.get("data", {})
    references = [data.get("artifact")]
    if data.get("observation_id"):
        references.append("observations/" + data["observation_id"])
    elif data.get("image_artifact"):
        references.append(data["image_artifact"])
    destination = session_path(meta["session_id"]) / "artifacts"
    exported = []
    for item in dict.fromkeys(x for x in references if x):
        path = PurePosixPath(item)
        if path.is_absolute() or ".." in path.parts or path.parts[0] not in ("plans", "executions", "observations"):
            raise CapabilityError("INVALID_ARTIFACT", "Session returned an unexpected artifact path")
        target = destination / str(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        origin = CONTAINER + ":" + meta["remote"] + "/" + str(path)
        if target.is_dir():
            origin += "/."
        copied = run(["docker", "cp", origin, str(target)], check=False)
        if copied.returncode == 0:
            exported.append(str(target))
        else:
            data["artifact_export_error"] = "Copy failed; source remains in container; do not repeat the motion"
    response["artifacts"] = exported
    response["session_id"] = meta["session_id"]
    return response


def call_session(session_id, request, *, wait_s=300):
    meta = descriptor(session_id)
    if request["execute"]:
        if source_id() != meta["source_id"]:
            raise CapabilityError("SOURCE_CHANGED", "Repo/calibration changed since session start; support load, close and start a new session")
        limits = run(["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH]).stdout
        if hashlib.sha256(limits).hexdigest() != meta["joint_limits_id"]:
            raise CapabilityError("LIMITS_CHANGED", "Active manufacturer limits changed; old plans cannot execute")
    try:
        response = exchange(meta, request)
        deadline = time.monotonic() + wait_s
        while response["status"] == "running" and time.monotonic() < deadline:
            time.sleep(.25)
            response = query(meta, request["request_id"])
        if response["status"] == "running":
            response = result(request, "unknown", executed=None,
                error={"code": "WAIT_TIMEOUT", "message": "Request may still be running; query the same request_id or request session.stop"})
    except (OSError, ValueError, subprocess.TimeoutExpired):
        response = result(request, "unknown", executed=None,
            error={"code": "TRANSPORT_UNKNOWN", "message": "Do not replay with a new ID; query this request_id and inspect session status"})
    return collect_artifacts(meta, response)


def locate_object(session_id, request):
    """Host journal also prevents re-running an interrupted external inference."""
    directory = session_path(session_id) / "perception" / request["request_id"]
    descriptor(session_id)
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (directory / "request.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise CapabilityError("BUSY", "This observation request is already running; do not duplicate it") from None
        journal = directory / "request.json"
        digest = fingerprint(request)
        if journal.exists():
            saved = loads(journal.read_bytes())
            if saved["fingerprint"] != digest:
                raise CapabilityError("REQUEST_ID_CONFLICT", "Same observation ID was used with different arguments")
            if saved.get("result") is not None:
                return dict(saved["result"], replayed_observation=True)
            answer = query(descriptor(session_id), request["request_id"])
            if answer.get("capability") != "_perception.finish":
                return result(request, "unknown", executed=False, error={"code": "OBSERVATION_INTERRUPTED",
                    "message": "Prior observation did not complete; inspect the session/lease, then request a fresh observation with a new ID"})
            answer["capability"] = request["capability"]
            return dict(collect_artifacts(descriptor(session_id), answer), replayed_observation=True)
        atomic_json(journal, {"fingerprint": digest, "result": None})
        answer = _locate_object(session_id, request, directory)
        atomic_json(journal, {"fingerprint": digest, "result": answer})
        return answer


def _locate_object(session_id, request, directory):
    from ..posebridge import request_pose
    from ..posebridge_settings import DEFAULT_POSEBRIDGE, load_posebridge_settings
    meta = descriptor(session_id)
    # Query the public request ID first. A completed read is immutable, not a new observation.
    try:
        prior = remote_json(meta, "requests/" + request["request_id"] + ".json")["result"]
    except CapabilityError:
        prior = None
    if prior is not None:
        raise CapabilityError("REQUEST_ID_CONFLICT", "Request ID already belongs to another accepted operation")
    config = ROOT / "config.local.json"
    settings = load_posebridge_settings(config) if config.is_file() else dict(DEFAULT_POSEBRIDGE)
    settings["target_offset_object_m"] = None
    suffix = hashlib.sha256(request["request_id"].encode()).hexdigest()[:32]
    begin = {"request_id": "observe-" + suffix, "capability": "_perception.begin", "execute": False,
             "input": {"object": request["input"]["object"], "require_depth": request["input"].get("require_depth", True), "settings": settings}}
    started = call_session(session_id, begin)
    if started["status"] != "observed":
        started.update(request_id=request["request_id"], capability=request["capability"])
        return started
    token = started["data"]["observation_token"]
    try:
        raw = request_pose(settings, directory, obj=request["input"]["object"])
        finish = {"request_id": request["request_id"], "capability": "_perception.finish", "execute": False,
                  "input": {"token": token, "response": raw}}
        response = call_session(session_id, finish)
        response["capability"] = request["capability"]
        response.setdefault("artifacts", []).append(str(directory))
        return response
    finally:
        # Best-effort read-only lease cleanup; never stop/release the held robot here.
        abort = {"request_id": "abort-" + suffix, "capability": "_perception.abort", "execute": False, "input": {"token": token}}
        try:
            call_session(session_id, abort, wait_s=5)
        except Exception:
            pass  # Do not replace a completed observation/result with a cleanup transport error.


def session_status(session_id):
    meta = descriptor(session_id)
    request = {"request_id": "status-" + uuid.uuid4().hex, "capability": "session.status", "input": {}, "execute": False}
    try:
        return exchange(meta, request)
    except (OSError, ValueError, subprocess.TimeoutExpired):
        cached = remote_json(meta, "status.json")
        return result(request, "succeeded" if cached.get("state") == "closed" else "unknown",
                      data={"last_persisted_status": cached, "live": False}, executed=None)


def doctor():
    data = {"repo": str(ROOT), "source_id": source_id(), "hardware_commands_sent": False}
    if shutil.which("docker") is None:
        return dict(data, container_available=False, note="Docker is absent; discovery and offline tests remain available")
    inspected = run(["docker", "inspect", CONTAINER, "--format", "{{.Config.Image}}"], check=False)
    if inspected.returncode:
        data.update(container_available=False, note="Run on xr with Docker access for ROS capabilities")
        return data
    data.update(container_available=True, image=inspected.stdout.decode().strip())
    # AST inspection does not import vendor code or create any ROS clients.
    code = '''import ast,json,pathlib
p=pathlib.Path('/tmp/bright2-manual/node.json')
if p.exists():
 d=json.loads(p.read_text()); root=pathlib.Path(d['overlay']); t=ast.parse((root/'bright2/session_settings.py').read_text())
 version=next(ast.literal_eval(n.value) for n in t.body if isinstance(n,ast.Assign) and any(isinstance(x,ast.Name) and x.id=='SETTINGS_VERSION' for x in n.targets))
 print(json.dumps({'overlay':str(root),'settings_version':version}))
else: print('{}')
'''
    probe = run(["docker", "exec", CONTAINER, "python3", "-c", code], check=False)
    if probe.returncode == 0:
        data["wallx_overlay"] = loads(probe.stdout)
    data["wallx_note"] = "Agent sessions use existing ROS kernels independently of the Wall-X overlay"
    return data
