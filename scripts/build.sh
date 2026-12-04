#!/bin/sh
# Build rpi-stlink into ./build
set -e

cd "$(dirname "$0")/.."

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"

# Compile the DWC2 peripheral-mode device-tree overlay used by the USB
# gadget front end (applied at runtime via configfs; /boot is untouched).
# Best effort: without dtc the USB front end simply won't enumerate — the
# TCP front end is unaffected.
if command -v dtc >/dev/null 2>&1; then
	dtc -@ -O dtb -Wno-avoid_unnecessary_addr_size \
		-o build/dwc2-periph.dtbo scripts/dwc2-periph.dts || \
		echo "warning: dtc failed; build/dwc2-periph.dtbo not produced"
fi

echo "Built: build/rpi-stlink"
