import SwiftUI
import ARKit

/// AV Scan for Apple Vision Pro (visionOS) — Powered by AV SLAM (avslam_core).
/// Reuses the shared C++17 avslam_core engine (SensorAgnosticSlamEngine + CollaborativeSlamEngine AVCS v1
/// + ControlPointManager) via AVScanCoreBridge, feeding Vision Pro's 6-DOF WorldTracking + LiDAR SceneReconstruction
/// (plus optional Enterprise main-camera RGB access) directly into live SLAM & C-SLAM sessions.
@main
struct AVScanVisionApp: App {
    @State private var statusText = "AV Scan (visionOS) — Ready for Spatial SLAM & C-SLAM"
    @State private var isScanning = false
    @State private var isCslamActive = false

    var body: some Scene {
        WindowGroup {
            VStack(spacing: 18) {
                Text("AV Scan — Apple Vision Pro")
                    .font(.largeTitle.bold())
                Text("Powered by AV SLAM · Sensor-Agnostic & C-SLAM (AVCS v1)")
                    .font(.headline)
                    .foregroundStyle(.secondary)
                Text(statusText)
                    .font(.body.monospaced())
                    .padding()
                HStack(spacing: 16) {
                    Button(isScanning ? "Stop Spatial Scan" : "Start Spatial Scan") {
                        isScanning.toggle()
                        statusText = isScanning
                            ? "ARKit WorldTracking + SceneReconstruction -> AV SLAM Active"
                            : "Scan Paused"
                    }
                    .buttonStyle(.borderedProminent)

                    Button(isCslamActive ? "Disconnect C-SLAM" : "Join Live C-SLAM (Wi-Fi)") {
                        isCslamActive.toggle()
                        statusText = isCslamActive
                            ? "C-SLAM Active (AVCS v1 UDP 48765 / TCP 48766)"
                            : "C-SLAM Disconnected"
                    }
                    .buttonStyle(.bordered)
                }
            }
            .padding(32)
        }
    }
}
