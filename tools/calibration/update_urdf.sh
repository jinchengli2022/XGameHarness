#!/usr/bin/env bash
# Read-only snapshot; never enables or moves the robot.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export PYTHONSAFEPATH=1
export PYTHONPATH="$bright2_root/src:$bright2_root${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m tools.calibration.update_urdf "$@"
