#!/usr/bin/env bash
# One fresh cup pose and optional target planning. No motion option exists.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export PYTHONSAFEPATH=1
export PYTHONPATH="$bright2_root/src:$bright2_root${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m bright2.adapters.posebridge.client "$@"
