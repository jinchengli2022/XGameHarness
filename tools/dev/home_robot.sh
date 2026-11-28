#!/usr/bin/env bash
# Project home; executes by default. --preview is read-only, --dry-run is offline.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
bright2_solution="$bright2_root/calibration/head-camera-pairs-20261127.json"
[[ -f "$bright2_solution" ]] || { echo '缺少项目 TCP 参数文件' >&2; exit 2; }
mkdir -p "$bright2_root/.build/home-robot"
bright2_output=$(mktemp -d "$bright2_root/.build/home-robot/run-XXXXXX")
bright2_tmp=$(docker exec "$bright2_container" mktemp -d /tmp/bright2-home-XXXXXX)
trap 'docker cp "$bright2_container:$bright2_tmp/result/." "$bright2_output/" 2>/dev/null || true; docker exec "$bright2_container" rm -rf "$bright2_tmp" >/dev/null; echo "记录目录：$bright2_output"' EXIT
docker cp "$bright2_root/bright2" "$bright2_container:$bright2_tmp/bright2"
docker cp "$bright2_root/experiments" "$bright2_container:$bright2_tmp/experiments"
docker cp "$bright2_solution" "$bright2_container:$bright2_tmp/solution.json"
bright2_tty=()
if [[ -t 0 && -t 1 ]]; then
    bright2_tty=(-it)
fi
if docker exec "${bright2_tty[@]}" "$bright2_container" bash -c \
    'source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; bright2_tmp=$1; shift; exec flock -n -E 75 /tmp/bright2-aruco-reach.lock python3 -m bright2.adapters.wallx.home_entry --solution "$bright2_tmp/solution.json" --output "$bright2_tmp/result" "$@"' \
    bright2-home "$bright2_tmp" "$@"; then
    :
else
    bright2_status=$?
    if [[ "$bright2_status" == 75 ]]; then echo '另一个回零/ArUco 测试正在运行，请等待其退出。' >&2; fi
    exit "$bright2_status"
fi
