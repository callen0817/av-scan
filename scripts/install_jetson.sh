#!/usr/bin/env bash
# ==============================================================================
# AV Scan — Turnkey Linux / NVIDIA Jetson Installer
# Installs system dependencies (when missing), builds AV Scan (powered by
# AV SLAM), runs --smoke-test, installs av-scan + desktop launcher with the
# official AV logo, and configures USB/serial sensor permissions.
#
# Usage:
#   ./scripts/install_jetson.sh           # System install (/usr/local/bin) if sudo available, else user-local (~/.local/bin)
#   ./scripts/install_jetson.sh --user    # Force user-local install (~/.local/bin, no sudo required)
# ==============================================================================
set -euo pipefail

USER_LOCAL_ONLY=0
for arg in "$@"; do
    case "${arg}" in
        --user) USER_LOCAL_ONLY=1 ;;
    esac
done

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${REPO_ROOT}/build/linux_release"

REQUIRED_PKGS=(
    build-essential cmake ninja-build git pkg-config
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev
    libxcursor-dev libxi-dev libudev-dev
)

MISSING_PKGS=()
for pkg in "${REQUIRED_PKGS[@]}"; do
    if ! dpkg -s "${pkg}" >/dev/null 2>&1; then
        MISSING_PKGS+=("${pkg}")
    fi
done

echo "=== [1/5] Checking Ubuntu / Jetson build & graphics dependencies ==="
if [ "${#MISSING_PKGS[@]}" -eq 0 ]; then
    echo "  All required build & OpenGL dependencies are already installed."
else
    echo "  Installing missing packages: ${MISSING_PKGS[*]}"
    sudo apt-get update
    sudo apt-get install -y "${MISSING_PKGS[@]}"
fi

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

echo "=== [5/5] Installing av-scan + Desktop Launcher + Sensor Permissions ==="
USE_SUDO=0
if [ "${USER_LOCAL_ONLY}" -eq 0 ]; then
    if [ "${EUID}" -eq 0 ] || sudo -n true >/dev/null 2>&1 || [ -t 0 ]; then
        USE_SUDO=1
    fi
fi

if [ "${USE_SUDO}" -eq 1 ]; then
    BIN_PATH="/usr/local/bin/av-scan"
    ICON_PATH="/usr/share/icons/hicolor/256x256/apps/av-scan.png"
    APP_DESKTOP="/usr/share/applications/av-scan.desktop"
    sudo install -Dm755 "${BUILD_DIR}/AVScan" "${BIN_PATH}"
    if [ -f "${REPO_ROOT}/desktop/assets/av_logo_256.png" ]; then
        sudo install -Dm644 "${REPO_ROOT}/desktop/assets/av_logo_256.png" "${ICON_PATH}"
    fi
    sudo tee "${APP_DESKTOP}" >/dev/null <<EOF
[Desktop Entry]
Name=AV Scan
Comment=Unified Spatial Capture powered by AV SLAM
Exec=${BIN_PATH}
Icon=av-scan
Terminal=false
Type=Application
Categories=Graphics;Science;Engineering;
StartupWMClass=AVScan
EOF
    # Grant serial (Inertial Sense RTK) and video/USB (Orbbec 336L, OV Fisheye, VITURE XR) permissions
    sudo usermod -aG dialout,video "${USER}" || true
    if [ -f "${REPO_ROOT}/third_party/viture/xr_driver/udev/70-viture-xr.rules" ]; then
        sudo install -Dm644 "${REPO_ROOT}/third_party/viture/xr_driver/udev/70-viture-xr.rules" /etc/udev/rules.d/70-viture-xr.rules
        sudo udevadm control --reload-rules 2>/dev/null || true
    fi
else
    BIN_PATH="${HOME}/.local/bin/av-scan"
    ICON_PATH="${HOME}/.local/share/icons/hicolor/256x256/apps/av-scan.png"
    APP_DESKTOP="${HOME}/.local/share/applications/av-scan.desktop"
    install -Dm755 "${BUILD_DIR}/AVScan" "${BIN_PATH}"
    if [ -f "${REPO_ROOT}/desktop/assets/av_logo_256.png" ]; then
        install -Dm644 "${REPO_ROOT}/desktop/assets/av_logo_256.png" "${ICON_PATH}"
    fi
    mkdir -p "$(dirname "${APP_DESKTOP}")"
    cat > "${APP_DESKTOP}" <<EOF
[Desktop Entry]
Name=AV Scan
Comment=Unified Spatial Capture powered by AV SLAM
Exec=${BIN_PATH}
Icon=${ICON_PATH}
Terminal=false
Type=Application
Categories=Graphics;Science;Engineering;
StartupWMClass=AVScan
EOF
    chmod +x "${APP_DESKTOP}"
fi

# Stage VITURE Carina XR SDK runtime (libglasses.so + libcarina_vio.so) into plugins dir when available locally
VITURE_LIB_DIR="${REPO_ROOT}/third_party/viture/xr_driver_lib"
if [ -f "${VITURE_LIB_DIR}/libglasses.so" ]; then
    USER_PLUGINS_DIR="${XDG_DATA_HOME:-${HOME}/.local/share}/av-scan/plugins"
    mkdir -p "${USER_PLUGINS_DIR}" "${BUILD_DIR}/plugins"
    install -Dm755 "${VITURE_LIB_DIR}/libglasses.so" "${USER_PLUGINS_DIR}/libglasses.so"
    install -Dm755 "${VITURE_LIB_DIR}/libglasses.so" "${BUILD_DIR}/plugins/libglasses.so"
    if [ -f "${VITURE_LIB_DIR}/libcarina_vio.so" ]; then
        install -Dm755 "${VITURE_LIB_DIR}/libcarina_vio.so" "${USER_PLUGINS_DIR}/libcarina_vio.so"
        install -Dm755 "${VITURE_LIB_DIR}/libcarina_vio.so" "${BUILD_DIR}/plugins/libcarina_vio.so"
    fi
    if [ "${USE_SUDO}" -eq 1 ]; then
        sudo install -Dm755 "${VITURE_LIB_DIR}/libglasses.so" /usr/local/lib/libglasses.so
        [ -f "${VITURE_LIB_DIR}/libcarina_vio.so" ] && sudo install -Dm755 "${VITURE_LIB_DIR}/libcarina_vio.so" /usr/local/lib/libcarina_vio.so
        sudo ldconfig 2>/dev/null || true
    fi
    echo "  Staged VITURE Carina XR SDK runtime (libglasses.so + libcarina_vio.so) -> ${USER_PLUGINS_DIR}"
fi

# Also create Desktop shortcut on Ubuntu / Jetson desktop if ~/Desktop exists
if [ -d "${HOME}/Desktop" ]; then
    DESK_FILE="${HOME}/Desktop/AV Scan.desktop"
    cp "${APP_DESKTOP}" "${DESK_FILE}"
    chmod +x "${DESK_FILE}"
    if command -v gio >/dev/null 2>&1; then
        gio set "${DESK_FILE}" metadata::trusted true 2>/dev/null || true
    fi
fi

if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "${HOME}/.local/share/applications" 2>/dev/null || true
fi

echo ""
echo "=============================================================================="
echo "  AV Scan installed successfully!"
echo "  - Binary:   ${BIN_PATH}"
echo "  - Launcher: Applications -> AV Scan & ~/Desktop/AV Scan.desktop"
echo "  - Note:     Log out and back in once if serial/USB permissions were newly added."
echo "=============================================================================="
