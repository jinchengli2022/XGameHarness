#!/usr/bin/env bash
# Read source files from an existing container; never start or restart it.
set -euo pipefail
bright2_container=${X2ROBOT_CLIENT_CONTAINER:-ex001_client-robot_client-1}
bright2_dest=${1:?Usage: bash tools/dev/snapshot_vendor.sh NEW_SNAPSHOT_DIRECTORY}
if [[ -e "$bright2_dest" ]]; then
    echo 'Snapshot destination already exists; refusing overwrite' >&2
    exit 1
fi
mkdir -p "$bright2_dest"
for bright2_package in x2robot_client x2robot_infer; do
    docker exec "$bright2_container" tar \
        --exclude=__pycache__ --exclude='*.pyc' \
        -C "/opt/xr/bot/$bright2_package/lib/python3.12/site-packages" \
        -cf - "$bright2_package" | tar -xf - -C "$bright2_dest"
done
mkdir -p "$bright2_dest/scripts"
docker exec "$bright2_container" cat \
    /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/infer_session.py \
    > "$bright2_dest/scripts/infer_session.py"
echo "Read-only source snapshot saved: $bright2_dest"
