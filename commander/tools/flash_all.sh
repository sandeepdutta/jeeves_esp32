#!/usr/bin/env bash
# Build and flash the Jeeves Commander apps into their slots.
#
#   tools/flash_all.sh [all|robot|bringup] [port]     (default: all /dev/ttyUSB0)
#
#   robot    -> ota_0, plus bootloader, partition table and otadata. Writing
#               otadata resets the boot choice, so the robot app boots next.
#   bringup  -> ota_1 only (the robot app and boot choice are untouched).
#
# Don't run "idf.py flash" in apps/bringup: idf.py always writes the first
# app slot, so it would overwrite the robot app.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WHAT="${1:-all}"
PORT="${2:-/dev/ttyUSB0}"
BAUD=921600

if ! command -v idf.py >/dev/null; then
    # shellcheck disable=SC1091
    . "$IDF_PATH/export.sh" >/dev/null
fi

flash_robot() {
    idf.py -C "$ROOT/apps/robot" build
    idf.py -C "$ROOT/apps/robot" -p "$PORT" -b "$BAUD" flash
}

flash_bringup() {
    idf.py -C "$ROOT/apps/bringup" build
    python "$IDF_PATH/components/partition_table/parttool.py" --port "$PORT" --baud "$BAUD" \
        write_partition --partition-name ota_1 \
        --input "$ROOT/apps/bringup/build/jeeves_bringup.bin"
}

case "$WHAT" in
    all)     flash_robot; flash_bringup ;;
    robot)   flash_robot ;;
    bringup) flash_bringup ;;
    *)       echo "usage: $0 [all|robot|bringup] [port]" >&2; exit 2 ;;
esac
echo "done: $WHAT"
