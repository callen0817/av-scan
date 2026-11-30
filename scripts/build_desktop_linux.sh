#!/usr/bin/env bash
# Builds the native Linux / NVIDIA Jetson AV Scan Desktop application (AVScan)
# Prerequisites (Ubuntu / JetPack):
#   sudo apt-get update && sudo apt-get install -y build-essential cmake ninja-build git libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libudev-dev
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${REPO_ROOT}/build/linux_release"

cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DAVSCAN_BUILD_DESKTOP_APP=ON \
    -DAVSCAN_BUILD_IOS_APP=OFF

cmake --build "${BUILD_DIR}" --target AVScan -j"$(nproc)"
echo "Built Linux/Jetson AV Scan Desktop: ${BUILD_DIR}/AVScan"
