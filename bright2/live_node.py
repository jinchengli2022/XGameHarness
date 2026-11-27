"""Entrypoint/probe for a versioned overlay in the existing inference container."""
import importlib
import json
import os
from pathlib import Path
import runpy
import stat

MARKER = Path("/tmp/bright2-manual/node.json")


def process_start(pid):
    return Path(f"/proc/{int(pid)}/stat").read_text().rsplit(")", 1)[1].split()[19]


def overlay_root():
    return Path(__file__).resolve().parents[1]


def probe_import():
    module = importlib.import_module("x2robot_infer.state_machine.infer_state_machine")
    expected = overlay_root() / "x2robot_infer/state_machine/infer_state_machine.py"
    if Path(module.__file__).resolve() != expected:
        raise RuntimeError("inference module did not load from the BRIGHT2 overlay")
    return expected


def verify_running():
    marker = json.loads(MARKER.read_text())
    if marker["overlay"] != str(overlay_root()):
        raise RuntimeError("running inference node is using another overlay")
    if marker["start"] != process_start(marker["pid"]):
        raise RuntimeError("stale BRIGHT2 inference node marker")
    return marker


def main(original_entrypoint):
    probe_import()  # Import definitions only; the vendor main owns ROS startup.
    MARKER.parent.mkdir(mode=0o700, exist_ok=True)
    info = MARKER.parent.stat()
    if info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) & 0o077:
        raise RuntimeError("manual socket directory must belong to node user with mode 0700")
    marker = {"pid": os.getpid(), "start": process_start(os.getpid()),
              "overlay": str(overlay_root())}
    temp = MARKER.with_suffix(f".{os.getpid()}.tmp")
    temp.write_text(json.dumps(marker))
    temp.chmod(0o600)
    temp.replace(MARKER)
    print(f"BRIGHT2 overlay loaded: {overlay_root()}", flush=True)
    try:
        runpy.run_path(original_entrypoint, run_name="__main__")
    finally:
        try:
            if json.loads(MARKER.read_text()).get("pid") == os.getpid():
                MARKER.unlink()
        except FileNotFoundError:
            pass
