#!/usr/bin/env bash
# Explicit empty-hand joint 1 + joint 5 trial; preview unless --execute.
set -euo pipefail
bright2_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
mkdir -p "$bright2_root/.build/two-joint-shake"
bright2_output=$(mktemp -d "$bright2_root/.build/two-joint-shake/run-XXXXXX")
bright2_tmp=$(docker exec "$bright2_container" mktemp -d /tmp/bright2-two-joint-XXXXXX)
trap 'docker cp "$bright2_container:$bright2_tmp/result/." "$bright2_output/" 2>/dev/null || true; docker exec "$bright2_container" rm -rf "$bright2_tmp" >/dev/null; echo "记录目录：$bright2_output"' EXIT
docker cp "$bright2_root/bright2" "$bright2_container:$bright2_tmp/bright2"
docker cp "$bright2_root/experiments" "$bright2_container:$bright2_tmp/experiments"
docker exec ex001-moveit_servo-1 cat /opt/xr/bot/ex001_moveit_config/share/ex001_moveit_config/config/joint_limits.yaml > "$bright2_output/joint_limits.yaml"
docker cp "$bright2_output/joint_limits.yaml" "$bright2_container:$bright2_tmp/joint_limits.yaml"
docker cp "$bright2_root/calibration/head-camera-pairs-20261127.json" "$bright2_container:$bright2_tmp/solution.json"
bright2_tty=()
if [[ -t 0 && -t 1 ]]; then bright2_tty=(-it); fi
docker exec "${bright2_tty[@]}" "$bright2_container" bash -c \
  'source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; bright2_tmp=$1; shift; exec flock -n -E 75 /tmp/bright2-aruco-reach.lock python3 -m experiments.shake.two_joint_shake --solution "$bright2_tmp/solution.json" --joint-limits "$bright2_tmp/joint_limits.yaml" --output "$bright2_tmp/result" "$@"' \
  bright2-reach "$bright2_tmp" "$@" || {
    bright2_status=$?
    if [[ "$bright2_status" == 75 ]]; then
      echo '另一个 BRIGHT2 运动/规划程序持有互斥锁；本次未启动，待其结束后重试。' >&2
    fi
    exit "$bright2_status"
  }
