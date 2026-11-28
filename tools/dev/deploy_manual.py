#!/usr/bin/env python3
"""Install/check/restore BRIGHT2's inference-node overlay in the existing container."""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from prepare_overlay import prepare
from prepare_overlay import ROOT

ENTRY = "/opt/xr/bot/x2robot_infer/lib/x2robot_infer/x2robot_infer_node"
BACKUP = ENTRY + ".bright2-original"
ENTRY_SHA = "d25a6d292e2d3802fefad56fadea4425768df757288bb2334d00a6182a687c56"


def run(command, **kwargs):
    return subprocess.run(command, check=True, **kwargs)


def container_python(container, args, *, overlay=None, capture=False):
    prefix = ["docker", "exec"]
    if overlay:
        prefix += ["-e", "BRIGHT2_PYTHON_OVERLAY=" + overlay]
    command = prefix + [container, "bash", "-c",
        'source /opt/xr/setup.bash; '
        'if [[ -n "${BRIGHT2_PYTHON_OVERLAY:-}" ]]; then '
        'export PYTHONPATH="$BRIGHT2_PYTHON_OVERLAY${PYTHONPATH:+:$PYTHONPATH}"; fi; '
        'exec python3 "$@"', "bright2", *args]
    return run(command, text=True, capture_output=capture)


def root_python(container, source, *args):
    return run(["docker", "exec", "-u", "0", container, "/usr/bin/python3", "-c", source, *args])


def wrapper_for(release):
    return ("#!/usr/bin/python3\n# BRIGHT2 managed entrypoint; original is .bright2-original\n"
            "import sys\n"
            f"sys.path.insert(0, {release!r})\n"
            "from bright2.adapters.wallx.live_node import main\n"
            f"main({BACKUP!r})\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="stage/import/dry-run only; no restart or hardware")
    mode.add_argument("--install", action="store_true", help="install overlay and RESTART inference container")
    mode.add_argument("--restore", action="store_true", help="restore original entrypoint and RESTART container")
    parser.add_argument("--container", default=os.environ.get("X2ROBOT_CLIENT_CONTAINER", "ex001_client-robot_client-1"))
    args = parser.parse_args(argv)
    container = args.container
    if args.restore:
        root_python(container, """
import hashlib, pathlib, shutil, sys
entry, backup = map(pathlib.Path, sys.argv[1:3])
assert hashlib.sha256(backup.read_bytes()).hexdigest() == sys.argv[3], 'unrecognized original backup'
assert '# BRIGHT2 managed entrypoint;' in entry.read_text(), 'entrypoint was changed by another owner'
shutil.copy2(backup, entry)
pathlib.Path('/opt/bright2/current').unlink(missing_ok=True)
""", ENTRY, BACKUP, ENTRY_SHA)
        run(["docker", "restart", "--time", "30", container])
        print("Original inference entrypoint restored; no motion session started.")
        return 0

    with tempfile.TemporaryDirectory(prefix="bright2-live-build-") as tmp:
        vendor = Path(tmp) / "vendor"
        env = dict(os.environ, X2ROBOT_CLIENT_CONTAINER=container)
        run(["bash", str(ROOT / "tools/dev/snapshot_vendor.sh"), str(vendor)], env=env)
        overlay = prepare(vendor, Path(tmp) / "python")
        digest = hashlib.sha256()
        for path in sorted(overlay.rglob("*")):
            if path.is_file():
                digest.update(str(path.relative_to(overlay)).encode() + b"\0" + path.read_bytes())
        release = "/opt/bright2/releases/" + digest.hexdigest()[:20] + "/python"
        root_python(container, "import pathlib, sys; pathlib.Path(sys.argv[1]).mkdir(parents=True, exist_ok=True)",
                    str(Path(release).parent))
        run(["docker", "cp", str(overlay), container + ":" + str(Path(release).parent)])
        container_python(container, ["-c", "from bright2.adapters.wallx.live_node import probe_import; print(probe_import())"],
                         overlay=release)
        container_python(container, ["-m", "bright2.adapters.wallx.robot_session", "--dry-run"], overlay=release)
        if args.check:
            print("CHECK PASSED: actual container imports + vendor dry-run; node not replaced/restarted, no API or robot startup.")
            return 0
        root_python(container, """
import hashlib, pathlib, shutil, sys
entry, backup = map(pathlib.Path, sys.argv[1:3])
expected, wrapper, release = sys.argv[3:]
current = entry.read_bytes()
if hashlib.sha256(current).hexdigest() == expected:
    if backup.exists():
        assert hashlib.sha256(backup.read_bytes()).hexdigest() == expected, 'backup mismatch'
    else:
        shutil.copy2(entry, backup)
else:
    assert b'# BRIGHT2 managed entrypoint;' in current, 'unrecognized entrypoint; refusing replacement'
    assert hashlib.sha256(backup.read_bytes()).hexdigest() == expected, 'backup mismatch'
temporary = entry.with_name(entry.name + '.bright2-new')
temporary.write_text(wrapper)
temporary.chmod(entry.stat().st_mode & 0o777)
temporary.replace(entry)
link = pathlib.Path('/opt/bright2/current')
pending = link.with_name('current-new')
pending.unlink(missing_ok=True)
pending.symlink_to(release)
pending.replace(link)
""", ENTRY, BACKUP, ENTRY_SHA, wrapper_for(release), release)
    print("Restarting inference service to load the overlay; this does not INIT/START a motion session.", flush=True)
    run(["docker", "restart", "--time", "30", container])
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        try:
            probe = container_python(container,
                ["-c", "from bright2.adapters.wallx.live_node import verify_running; print(verify_running())"],
                overlay="/opt/bright2/current", capture=True)
            print(probe.stdout.strip())
            print("Installed and running. Start a manual robot session: bash tools/dev/run_manual_robot.sh")
            return 0
        except subprocess.CalledProcessError:
            time.sleep(1)
    raise RuntimeError("node activation not confirmed; inspect docker logs or use --restore; do not start motion")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"BRIGHT2 deployment failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
