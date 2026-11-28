#!/usr/bin/env bash
# Capture/compute only. Does not install an overlay or contact motion services.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
bright2_program=$(< "$bright2_root/bright2/table_calibration.py")
bright2_settings=$(< "$bright2_root/config/table-marker.json")
bright2_tmp=$(docker exec "$bright2_container" mktemp -d /tmp/bright2-table-XXXXXX)
trap 'docker exec "$bright2_container" rm -rf "$bright2_tmp" >/dev/null' EXIT
docker exec "$bright2_container" bash -c \
    'source /opt/xr/setup.bash; exec python3 -c "$@"' \
    bright2-table "$bright2_program" --settings-json "$bright2_settings" --output "$bright2_tmp/result"
mkdir -p "$bright2_root/.build/table-calibration"
bright2_result=$(mktemp -d "$bright2_root/.build/table-calibration/survey-XXXXXX")
docker cp "$bright2_container:$bright2_tmp/result/." "$bright2_result/"
echo "只读标定结果（未启用运动）：$bright2_result"
