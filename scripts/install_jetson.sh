#!/usr/bin/env bash
# ==============================================================================
# AV Scan — Turnkey Linux / NVIDIA Jetson Installer
# Installs system dependencies, builds AV Scan (powered by AV SLAM), installs
# /usr/local/bin/av-scan, registers the AV Scan desktop launcher with the
# official AV logo, and configures USB/serial sensor permissions.
# ==============================================================================
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${REPO_ROOT}/build/linux_release"

echo "=== [1/5] Installing Ubuntu / Jetson build & graphics dependencies ==="
sudo apt-get update
sudo apt-get install -y \
    build-essential cmake ninja-build git pkg-config \
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev \
    libxcursor-dev libxi-dev libudev-dev

echo "=== [2/5] Ensuring AV SLAM core engine submodule is initialized ==="
cd "${REPO_ROOT}"
if [ -f ".gitmodules" ]; then
    git submodule update --init --recursive
fi

echo "=== [3/5] Building AV Scan (Release) ==="
cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DAVSCAN_BUILD_DESKTOP_APP=ON \
    -DAVSCAN_BUILD_IOS_APP=OFF
cmake --build "${BUILD_DIR}" --target AVScan -j"$(nproc)"

echo "=== [4/5] Running AV Scan smoke test ==="
"${BUILD_DIR}/AVScan" --smoke-test

echo "=== [5/5] Installing /usr/local/bin/av-scan + Desktop Launcher + Sensor Permissions ==="
sudo install -Dm755 "${BUILD_DIR}/AVScan" /usr/local/bin/av-scan
if [ -f "${REPO_ROOT}/desktop/assets/av_logo_256.png" ]; then
    sudo install -Dm644 "${REPO_ROOT}/desktop/assets/av_logo_256.png" /usr/share/icons/hicolor/256x256/apps/av-scan.png
fi

sudo tee /usr/share/applications/av-scan.desktop >/dev/null <<'EOF'
[Desktop Entry]
Name=AV Scan
Comment=Unified Spatial Capture powered by AV SLAM
Exec=/usr/local/bin/av-scan
Icon=av-scan
Terminal=false
Type=Application
Categories=Graphics;Science;Engineering;
StartupWMClass=AVScan
EOF

# Grant serial (Inertial Sense RTK) and video/USB (Orbbec 336L, OV Fisheye) permissions
sudo usermod -aG dialout,video "${USER}" || true

echo ""
echo "=============================================================================="
echo "  AV Scan installed successfully!"
echo "  - Binary:   /usr/local/bin/av-scan"
echo "  - Launcher: Applications -> AV Scan (with official AV logo)"
echo "  - Note:     Log out and back in once if serial/USB permissions were newly added."
echo "=============================================================================="
