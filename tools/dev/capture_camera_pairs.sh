#!/usr/bin/env bash
# Host keyboard UI. Uses the existing client container; no install or robot control.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export PYTHONPATH="$bright2_root${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m experiments.calibration.capture "$@"
