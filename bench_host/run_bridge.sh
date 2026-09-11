#!/bin/bash
# Start the wireless-contact LCM bridge on the robot computer.
#
# Run this in its own terminal, before or after the controller; the two do not
# depend on each other. Every argument is passed through to prx_lcm_bridge.py.
#
#   ./run_bridge.sh                       # normal run against the PRX board
#   ./run_bridge.sh --source sim          # dry run, no hardware needed
#   ./run_bridge.sh --raw-capture run.bin # keep a local copy of the records
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if ! python3 -c "import lcm" 2>/dev/null; then
    echo "ERROR: the lcm Python module is not importable." >&2
    echo "       LCM is already a DARoS-Core dependency, so check that you are" >&2
    echo "       using the same python3 the controller tooling uses." >&2
    exit 1
fi

# A missing J-Link only matters for the default RTT source.
if [[ " $* " != *" --source "* ]] && ! command -v JLinkExe >/dev/null 2>&1 \
        && ! python3 -c "import pylink" 2>/dev/null; then
    echo "WARNING: no J-Link tooling found (JLinkExe or pylink-square)." >&2
    echo "         Install the SEGGER J-Link package, or pass --source sim to" >&2
    echo "         exercise the pipeline without hardware." >&2
fi

exec python3 "$SCRIPT_DIR/prx_lcm_bridge.py" "$@"
