#!/bin/bash
#
# Read identification data and memory from the STM32WL (RadioHAT WioE5
# card) through the rpi-stlink emulator.
#
# Prerequisites:
#   * openocd in PATH (with st-link TCP backend support)
#   * the rpi-stlink emulator running:  ./build/rpi-stlink
#   * the WioE5 card powered and wired (SWDIO=24, SWCLK=25, nRST=18)
#
# Usage:
#   ./example/read-stm32wl.sh [extra openocd args...]
#
# Extra args are passed through to openocd, e.g.:
#   ./example/read-stm32wl.sh -d2        (debug logging)
#
# Note: `init` halts the core; the target is left halted when the script
# finishes. Reset or power-cycle the card to run its firmware again.

set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
CFG="$HERE/openocd.cfg"
HOST=127.0.0.1
PORT=7184

command -v openocd >/dev/null 2>&1 || {
	echo "error: openocd not found in PATH" >&2
	exit 1
}

# Fail early with a helpful message if the emulator is not listening.
if ! (exec 3<>"/dev/tcp/$HOST/$PORT") 2>/dev/null; then
	cat >&2 <<EOF
error: cannot connect to the rpi-stlink emulator at $HOST:$PORT.

Start it first (from the rpi-stlink repository root):

    ./scripts/build.sh
    ./build/rpi-stlink

then re-run this script.
EOF
	exit 1
fi

echo "== Reading from the STM32WL via rpi-stlink =="

exec openocd \
	-f "$CFG" \
	"$@" \
	-c "init" \
	-c 'echo "--- CPUID (0xE000ED00) ---"' \
	-c "mdw 0xE000ED00 1" \
	-c 'echo "--- DBGMCU_IDCODE (0xE0042000): device ID / revision ---"' \
	-c "mdw 0xE0042000 1" \
	-c 'echo "--- Flash vector table (0x08000000): initial SP, reset vector ---"' \
	-c "mdw 0x08000000 4" \
	-c 'echo "--- SRAM (0x20000000) ---"' \
	-c "mdw 0x20000000 4" \
	-c "shutdown"