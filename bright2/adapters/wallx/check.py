"""Offline config validation, with no vendor imports and no credential output."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

from bright2.adapters.wallx.config import validate_manual_profile


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, help="infer_params JSON file")
    parser.add_argument("--infer-type", default="sync")
    parser.add_argument("--robot-type", default="ex001")
    parser.add_argument("--robot-mode", default="end_pose")
    args = parser.parse_args(argv)
    try:
        params = json.loads(args.config.read_text())
        if not isinstance(params, dict) or not isinstance(params.get("async_params", {}), dict):
            raise ValueError("infer_params and async_params must be JSON objects")
        options = validate_manual_profile(SimpleNamespace(
            infer_params=params, infer_type=args.infer_type,
            robot_type=args.robot_type, robot_mode=args.robot_mode))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if options:
        print(f"Manual profile valid: predict={options.prediction_steps}, execute={options.execute_steps}, "
              f"socket={options.socket_path}")
    else:
        print("Manual mode disabled; vendor synchronous behavior unchanged.")
    print("OFFLINE: no API calls, ROS imports, hardware enable or motion.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
