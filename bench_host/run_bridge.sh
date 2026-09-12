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

# The robot's LCM Python bindings were installed under an older interpreter and
# left behind by a python upgrade: on daros-UPX-MTL01 they sit in
# /usr/local/lib/python3.10/dist-packages while python3 is 3.12. The extension
# module there is not ABI-tagged, so it imports fine once the path is on
# PYTHONPATH. Find it rather than making the operator remember.
if ! python3 -c "import lcm" 2>/dev/null; then
    for candidate in /usr/local/lib/python3.*/dist-packages                      /usr/lib/python3/dist-packages; do
        [ -d "$candidate/lcm" ] || continue
        if PYTHONPATH="$candidate${PYTHONPATH:+:$PYTHONPATH}"                 python3 -c "import lcm" 2>/dev/null; then
            export PYTHONPATH="$candidate${PYTHONPATH:+:$PYTHONPATH}"
            echo "[run_bridge] using the lcm bindings in $candidate"
            break
        fi
    done
fi

if ! python3 -c "import lcm" 2>/dev/null; then
    echo "ERROR: the lcm Python module is not importable, and no copy was found" >&2
    echo "       under /usr/local/lib/python3.*/dist-packages." >&2
    echo "       LCM itself is a DARoS-Core dependency, so the C++ side is" >&2
    echo "       present; it is the Python bindings that are missing here." >&2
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
