# AV Scan for Apple Vision Pro (`visionOS`)

Shares 100% of the C++17 `avslam_core` (**AV SLAM**) engine (`SensorAgnosticSlamEngine`, `CollaborativeSlamEngine` AVCS v1, `ControlPointManager`, `HardwareRegistry`) with iOS, Android, Windows, and Linux.

## Build Requirements
1. **macOS + Xcode 16+ with the `visionOS` SDK (`XROS.sdk`)** (or cross-compile with `XROS.sdk` sysroot just like `iPhoneOS.sdk`).
2. Add `AVScanVisionApp.swift`, `AVScanVision.entitlements`, and link `libavslam_core.a` (built for `arm64-apple-xros`).
3. **Optional Enterprise Main-Camera RGB:** Standard visionOS apps receive 6-DOF World Tracking + LiDAR Scene Reconstruction out of the box. For raw main stereo camera RGB colorization, request Apple's `com.apple.developer.arkit.main-camera-access.allow` Enterprise entitlement.
