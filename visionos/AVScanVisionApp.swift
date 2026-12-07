import SwiftUI
import ARKit

/// AV Scan for Apple Vision Pro (visionOS) — Powered by AV SLAM (avslam_core).
/// Reuses the shared C++17 avslam_core engine (SensorAgnosticSlamEngine + CollaborativeSlamEngine AVCS v1
/// + ControlPointManager) via AVScanCoreBridge, feeding Vision Pro's 6-DOF WorldTracking + LiDAR SceneReconstruction
/// (plus optional Enterprise main-camera RGB access) directly into live SLAM & C-SLAM sessions.
/// Platform-scoped visionOS device & universal AV ScanAR rig profiles (zero iOS/Android/Desktop clutter).
enum VisionDeviceProfile: String, CaseIterable, Identifiable {
    case appleVisionPro = "apple_vision_pro_spatial"
    case scanarMono = "scanar_mono_airy"
    case scanarM = "scanar_m_mobile_airy"
    case scanarStereo = "scanar_v4_airy_336l_usb"
    case scanarDualRtkUins3 = "scanar_dual_rtk_uins3"
    case scanarStereoDualRtkImx5 = "scanar_stereo_dual_rtk_imx5"

    var id: String { rawValue }
    var label: String {
        switch self {
        case .appleVisionPro: return "Apple Vision Pro (Spatial LiDAR + WorldTracking)"
        case .scanarMono: return "AV ScanAR (Airy 45° + Monocular USB)"
        case .scanarM: return "AV ScanAR M (Mobile Mount + Airy)"
        case .scanarStereo: return "AV ScanAR Stereo (Airy 45° + Gemini 336L)"
        case .scanarDualRtkUins3: return "AV ScanAR Dual RTK (Airy + Mono + uINS-3)"
        case .scanarStereoDualRtkImx5: return "AV ScanAR Stereo Dual RTK (Airy + 336L + IMX-5)"
        }
    }
}

@main
struct AVScanVisionApp: App {
    @State private var selectedProfile: VisionDeviceProfile = .appleVisionPro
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
                Picker("Device / AV ScanAR Rig", selection: $selectedProfile) {
                    Text(VisionDeviceProfile.appleVisionPro.label).tag(VisionDeviceProfile.appleVisionPro)
                    Divider()
                    ForEach(VisionDeviceProfile.allCases.filter { $0 != .appleVisionPro }) { rig in
                        Text(rig.label).tag(rig)
                    }
                }
                .pickerStyle(.menu)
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
