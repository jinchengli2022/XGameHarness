#!/usr/bin/env bash
# Discover/call capabilities. No motion unless an explicit motion request is sent.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export PYTHONSAFEPATH=1
export PYTHONPATH="$bright2_root/src:$bright2_root${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m bright2.agent "$@"
