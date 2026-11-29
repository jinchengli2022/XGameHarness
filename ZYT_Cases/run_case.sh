#!/usr/bin/env bash
set -euo pipefail
case_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exec python3 "$case_root/run_case.py" "$@"
