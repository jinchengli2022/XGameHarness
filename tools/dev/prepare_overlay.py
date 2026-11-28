#!/usr/bin/env python3
"""Build a version-checked, inert Python overlay. Never import/start ROS."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[2]
STATE_MACHINE = "x2robot_infer/state_machine/infer_state_machine.py"
PATCHES = (
    ("                    b7_sync_options = _b7_sync_request_options(eff_model_info)",
     "                    from bright2.adapters.wallx.config import validate_manual_profile\n"
     "                    bright2_options = validate_manual_profile(eff_model_info)\n"
     "                    b7_sync_options = _b7_sync_request_options(eff_model_info)"),
    ('                        self.robot_name, RobotClient = resolve_robot_client(\n'
     '                            effective_robot_type, "sync"\n'
     '                        )',
     '                        self.robot_name, RobotClient = resolve_robot_client(\n'
     '                            effective_robot_type, "sync"\n'
     '                        )\n'
     '                        if bright2_options is not None:\n'
     '                            from bright2.adapters.wallx.runtime import adapt_sync_client\n'
     '                            RobotClient = adapt_sync_client(RobotClient, bright2_options)'),
    ("        client.execute_model()",
     "        try:\n"
     "            client.execute_model()\n"
     "        finally:\n"
     "            if getattr(client, '_bright2_operator_closed', False):\n"
     "                with self._client_lock:\n"
     "                    if self.client is client:\n"
     "                        try:\n"
     "                            bright2_stopped = self.stop_infer()\n"
     "                        finally:\n"
     "                            bright2_closed = self.close_infer()\n"
     "                        if not bright2_stopped or not bright2_closed:\n"
     "                            raise RuntimeError('BRIGHT2 manual STOP/CLOSE failed')"),
)


def patched_state_machine(source):
    for old, new in PATCHES:
        if source.count(old) != 1:
            raise ValueError("vendor patch anchor changed; review this version before adapting")
        source = source.replace(old, new)
    compile(source, STATE_MACHINE, "exec")
    return source


def prepare(vendor_root, output):
    vendor_root, output = vendor_root.resolve(), output.resolve()
    manifest = json.loads((ROOT / "bright2/adapters/wallx/config/vendor-source-sha256.json").read_text())
    for relative, expected in manifest["files"].items():
        actual = hashlib.sha256((vendor_root / relative).read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f"vendor source changed: {relative}; refusing unreviewed overlay")
    if output.exists() or vendor_root == output or vendor_root in output.parents:
        raise ValueError("output must be a new directory outside the vendor snapshot")
    source = patched_state_machine((vendor_root / STATE_MACHINE).read_text())
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="bright2-build-", dir=output.parent) as tmp:
        staging = Path(tmp) / "python"
        staging.mkdir()
        shutil.copytree(vendor_root / "x2robot_infer", staging / "x2robot_infer",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        shutil.copytree(ROOT / "bright2", staging / "bright2",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        shutil.copytree(ROOT / "experiments", staging / "experiments",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        shutil.copyfile(ROOT / "bright2/adapters/wallx/config/manual-sync.example.json", staging / "manual-sync.example.json")
        (staging / STATE_MACHINE).write_text(source)
        (staging / "BRIGHT2_OVERLAY.json").write_text(json.dumps(manifest, indent=2) + "\n")
        for path in staging.rglob("*.py"):
            compile(path.read_bytes(), str(path), "exec")
        staging.rename(output)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vendor-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.vendor_root, args.output)
    print(f"Prepared inert overlay: {result}")
    print("No ROS imports/services, network API calls, deployment or robot startup performed.")


if __name__ == "__main__":
    main()
