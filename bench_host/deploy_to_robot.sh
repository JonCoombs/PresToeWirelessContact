#!/bin/bash
# Copy this directory to the robot computer.
#
# The bridge is self-contained: it needs this directory and a python3 that can
# import lcm. Nothing from DARoS-Core, and no build step.
#
#   ./deploy_to_robot.sh                      # to daros@172.16.0.1:~/wireless-bench
#   ROBOT=daros@10.0.0.5 ./deploy_to_robot.sh # somewhere else
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROBOT="${ROBOT:-daros@172.16.0.1}"
DEST="${DEST:-~/wireless-bench}"

echo "Copying $SCRIPT_DIR/ -> $ROBOT:$DEST/"
rsync -az --checksum \
    --exclude='__pycache__' --exclude='*.pyc' --exclude='*.bin' \
    "$SCRIPT_DIR/" "$ROBOT:$DEST/"

cat <<EOF

Done. On the robot:

    cd $DEST
    ./run_bridge.sh

Check it works before the controller is running:

    ./run_bridge.sh --source sim --duration 5
EOF
