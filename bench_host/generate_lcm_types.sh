#!/bin/bash
# Regenerate the Python bindings for the wireless-contact LCM types.
# The generated package is committed, so this only needs rerunning after a
# change to lcm_types/*.lcm.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="$SCRIPT_DIR/lcm_py"

if ! command -v lcm-gen >/dev/null 2>&1; then
    echo "ERROR: lcm-gen not found. Install LCM before regenerating." >&2
    exit 1
fi

rm -rf "$OUT_DIR"
mkdir -p "$OUT_DIR"
lcm-gen -p --ppath "$OUT_DIR" "$SCRIPT_DIR"/lcm_types/*.lcm
echo "Generated Python bindings in $OUT_DIR"
