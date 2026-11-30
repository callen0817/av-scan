# AV Scan — Unified Cross-Platform Spatial Capture Application

**AV Scan** is the unified multi-platform spatial capture application for **Artificial Vision**, powered by the proprietary clean-room C++17 **`AV SLAM`** engine ([`callen0817/av-slam`](https://github.com/callen0817/av-slam)).

> **Repository Architecture:**
> - **`callen0817/av-slam`** — Core C++17 SLAM engine (`avslam_core`), sensor drivers, multi-LiDAR GICP auto-calibration, control points, AV Splat 3DGS exporter, virtual scan station & 360° pano renderer.
> - **`callen0817/av-scan`** (this repo) — Unified cross-platform **AV Scan** application shells for **Windows**, **Linux / Jetson**, **iOS / iPadOS**, **Android / Android XR**, and **Apple Vision Pro**.
> - *Legacy Qt5 / PCL Jetson codebase is preserved on branch [`legacy-qt5-jetson`](../../tree/legacy-qt5-jetson).*

## Supported Hardware Profiles
- **AV ScanAR M** — Universal USB-C mobile mount (iPhone / iPad / Android + RoboSense Airy, Dual Front + Rear cameras)
- **AV ScanAR** — Hardhat / backpack / drone rig (RoboSense Airy + OV 5MP Global Shutter 180° Fisheye)
- **AV ScanAR Stereo** — Hardhat / backpack / drone rig (RoboSense Airy + Orbbec Gemini 336L Stereo RGB-D)
- **AV ScanAR Dual RTK / Stereo Dual RTK** — Inertial Sense uINS-3 / IMX-5 / IMX-6 Dual-Antenna RTK-GNSS
- **Sensor-Agnostic N-Sensor Fusion** — Multi-LiDAR real-time GICP auto-calibration, Multi-RGB, Multi-Depth, VITURE Luma Ultra XR, and third-party USB/Ethernet sensors

## Key Capabilities
- Real-time LiDAR-Inertial, RGB-D, and Monocular VIO SLAM (`AV SLAM`)
- Multi-device **Collaborative SLAM (C-SLAM)** over Wi-Fi LAN (Windows ↔ iPad/iPhone ↔ Linux/Jetson ↔ Android)
- **Survey Control Points (GCPs)** & **Multi-Scan Tie Points** with 6-DOF Horn/Umeyama civil coordinate alignment
- **Automatic Virtual Scan Stations** (every 3.0 m) + **360° × 180° ASTM E2807 Equirectangular Pano Rendering** (no 360° camera required)
- **Native 3D Gaussian Splatting (`AV Splat`)** export (`_gsplat.ply`, `.av.json`, `transforms.json`) + **One-Click `Export All`** (PLY, PCD, E57, AV Splat, AV Spatial Bundle v1.1, Virtual 360° Panos, `control_points.csv`)

## Quick Build & Install

### NVIDIA Jetson / Ubuntu Linux (One-Command Installer)
```bash
git clone --recursive https://github.com/callen0817/av-scan.git
cd av-scan
chmod +x scripts/install_jetson.sh
./scripts/install_jetson.sh
```
This installs dependencies, builds `AVScan` (powered by `AV SLAM`), installs `/usr/local/bin/av-scan`, creates the **AV Scan** desktop icon with the official AV logo, and configures USB/serial permissions.

### Windows / Manual CMake Build
```bash
git clone --recursive https://github.com/callen0817/av-scan.git
cd av-scan
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --target AVScan
```

To build against a local `av-slam` checkout:
```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DAV_SLAM_LOCAL_DIR=/path/to/av_slam
cmake --build build --target AVScan
```
