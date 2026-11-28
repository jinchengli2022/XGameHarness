#!/usr/bin/env bash
# Offline fit using existing container dependencies. Never changes robot calibration.
set -euo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo '用法：bash tools/dev/solve_camera_pairs.sh SESSION_DIRECTORY [NEW_OUTPUT_DIRECTORY]' >&2
    exit 2
fi
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
bright2_session=$(realpath "$1")
bright2_output=${2:-"$bright2_root/.build/camera-pair-solutions/$(basename "$bright2_session")-$(date +%Y%m%d-%H%M%S)"}
bright2_output=$(realpath -m "$bright2_output")
[[ -f "$bright2_session/session.json" ]] || { echo '找不到 session.json' >&2; exit 2; }
[[ ! -e "$bright2_output" ]] || { echo '输出目录已存在，拒绝覆盖' >&2; exit 2; }
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
bright2_tmp=$(docker exec "$bright2_container" mktemp -d /tmp/bright2-solve-pairs-XXXXXX)
trap 'docker exec "$bright2_container" rm -rf "$bright2_tmp" >/dev/null' EXIT
docker cp "$bright2_root/bright2" "$bright2_container:$bright2_tmp/bright2"
docker cp "$bright2_root/experiments" "$bright2_container:$bright2_tmp/experiments"
docker cp "$bright2_session" "$bright2_container:$bright2_tmp/session"
docker exec "$bright2_container" bash -c \
  'source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; exec python3 -m experiments.calibration.solve fit --session "$1/session" --output "$1/result"' \
  solve-pairs "$bright2_tmp"
mkdir -p "$(dirname "$bright2_output")"
docker cp "$bright2_container:$bright2_tmp/result" "$bright2_output"
printf '%s\n' "$bright2_session" > "$bright2_output/source_session.txt"
echo "解算结果（未应用到机器人）：$bright2_output/solution.json"
