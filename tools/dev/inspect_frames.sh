#!/usr/bin/env bash
# Read-only snapshot and coordinate conversion. No installation or robot startup.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
if [[ -n "${BRIGHT2_FRAME_OUTPUT:-}" ]]; then
    bright2_result=$BRIGHT2_FRAME_OUTPUT
    mkdir -p "$(dirname "$bright2_result")"
    mkdir "$bright2_result"
else
    mkdir -p "$bright2_root/.build/frame-inspection"
    bright2_result=$(mktemp -d "$bright2_root/.build/frame-inspection/snapshot-XXXXXX")
fi
bright2_tmp=$(docker exec "$bright2_container" mktemp -d /tmp/bright2-frames-XXXXXX)
trap 'docker exec "$bright2_container" rm -rf "$bright2_tmp" >/dev/null' EXIT
docker cp "$bright2_root/bright2" "$bright2_container:$bright2_tmp/bright2"
docker cp "$bright2_root/experiments" "$bright2_container:$bright2_tmp/experiments"
docker exec "$bright2_container" bash -c \
    'source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; shift; exec python3 -m experiments.calibration.inspect "$@"' \
    bright2-frames "$bright2_tmp" --output "$bright2_tmp/result" "$@"
docker cp "$bright2_container:$bright2_tmp/result/." "$bright2_result/"
echo "只读坐标检查结果（未启用运动）：$bright2_result"
