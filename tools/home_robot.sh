#!/usr/bin/env bash
# Independent host entrypoint: no overlay install, API key or inference request.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
bright2_program=$(< "$bright2_root/bright2/home_robot.py")
bright2_tty=()
if [[ -t 0 && -t 1 ]]; then
    bright2_tty=(-it)
fi
exec docker exec "${bright2_tty[@]}" "$bright2_container" bash -c \
    'source /opt/xr/setup.bash; exec python3 -c "$@"' \
    bright2-home "$bright2_program" "$@"
