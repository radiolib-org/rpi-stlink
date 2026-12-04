#!/bin/sh
# Build rpi-stlink into ./build
set -e

cd "$(dirname "$0")/.."

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"

echo "Built: build/rpi-stlink"
