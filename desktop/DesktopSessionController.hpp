#pragma once

#include "DesktopCameraCapture.hpp"
#include "DesktopDepthCapture.hpp"
#include "DesktopHardwareManager.hpp"
#include "DesktopImuCapture.hpp"
#include "DesktopInertialSenseCapture.hpp"
#include "avscan/backend/ControlPointManager.hpp"
#include "avscan/backend/GicpVerifier.hpp"
#include "avscan/backend/GlobalScanRefiner.hpp"
#include "avscan/backend/PoseGraphOptimizer.hpp"
#include "avscan/backend/ScanContext.hpp"
#include "avscan/backend/VisualPlaceRecognizer.hpp"
#include "avscan/calibration/CameraLensCalibrator.hpp"
#include "avscan/calibration/OnlineAutoCalibrator.hpp"
#include "avscan/core/DeviceMountProfile.hpp"
#include "avscan/cslam/CollaborativeSlamEngine.hpp"
#include "avscan/cslam/CollaborativeTransport.hpp"
#include "avscan/export/AvSpatialBundleExporter.hpp"
#include "avscan/export/PointCloudExporter.hpp"
#include "avscan/licensing/LicenseManager.hpp"
#include "avscan/processing/PointCloudCleanup.hpp"
#include "avscan/quality/QualityMonitor.hpp"
#include "avscan/sensors/AiryDiscovery.hpp"
#include "avscan/sensors/AiryUdpReceiver.hpp"
#include "avscan/sensors/GnssRtkReceiver.hpp"
#include "avscan/sensors/IDepthProvider.hpp"
#include "avscan/sensors/UniversalRigPresets.hpp"
#include "avscan/slam/AvSlamEngine.hpp"
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include "avscan/storage/ProjectStore.hpp"
#include "avscan/sync/TimeSynchronizer.hpp"
#include "avscan/terrestrial/TerrestrialStationManager.hpp"
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace avscan {
namespace desktop {

enum class DesktopAcquisitionMode {
    MOBILE_SLAM = 0,
    TERRESTRIAL_STATION = 1,
    HYBRID_FLASH_STATION = 2
};

enum class SensorSelectionMode {
    AUTO = 0,
    ENABLED_SPECIFIC = 1,
    DISABLED_NONE = 2
};

enum class PrimaryGeometrySensorMode {
    AUTO_BEST = 0,        // Automatic priority: LiDAR > Depth Camera > Monocular RGB
    FORCE_LIDAR = 1,      // Force LiDAR as primary pose estimator
    FORCE_DEPTH = 2,      // Force Depth Camera (e.g. 336L) as primary pose estimator
    FORCE_MONOCULAR = 3   // Force Monocular RGB Camera as primary pose estimator
};

struct DetectedDepthInfo {
    std::string id;              // e.g. "orbbec_336l_depth", "viture_carina_stereo_depth"
    std::string display_name;
    int priority{0};             // higher = preferred when auto-selecting
    bool stereo_monochrome{false};
};

struct DesktopSensorToggles {
    PrimaryGeometrySensorMode primary_geometry{PrimaryGeometrySensorMode::AUTO_BEST};
    SensorSelectionMode lidar_mode{SensorSelectionMode::AUTO};
    SensorSelectionMode rgb_mode{SensorSelectionMode::AUTO};
    std::string rgb_device_name;
    SensorSelectionMode depth_mode{SensorSelectionMode::AUTO};
    std::string depth_source_id;
    std::vector<std::string> enabled_depth_ids;
    SensorSelectionMode imu_mode{SensorSelectionMode::AUTO};
    std::string imu_source_id;
    std::vector<std::string> enabled_imu_ids;
    SensorSelectionMode gnss_mode{SensorSelectionMode::AUTO};
};

struct ExtraLidarSourceConfig {
    std::string id{"lidar_2"};
    bool enabled{true};
    bool auto_calibrate_extrinsic{true};
    std::string sensor_ip{"192.168.1.201"};
    uint16_t msop_port{6700};
    uint16_t difop_port{7789};
    uint16_t imu_port{6689};
    std::string transport{"Ethernet"};    // "Ethernet" or "USB"
    std::string model{"Auto"};            // "Auto", "RoboSense Airy", "Livox Mid-360", "Ouster OS0/OS1", "Hesai XT/JT", "Generic LiDAR"
    double tx{0.0}, ty{0.0}, tz{0.0};
    double roll_deg{0.0}, pitch_deg{0.0}, yaw_deg{0.0};
};

struct ExtraCameraSourceConfig {
    std::string id{"cam_2"};
    bool enabled{true};
    std::string camera_name;
    double tx{0.0}, ty{0.0}, tz{0.0};
    double roll_deg{0.0}, pitch_deg{0.0}, yaw_deg{180.0};
};

struct ExtraGnssRtkConfig {
    std::string id{"rtk_2"};
    bool enabled{true};
    std::string serial_port;          // e.g. "COM6" or "/dev/ttyACM1" (leave empty if using Ethernet UDP/TCP)
    std::string tcp_host;             // optional TCP bridge IP (leave empty for UDP broadcast/unicast listener)
    uint16_t udp_port{0};             // e.g. 7790 (uINS-3) or 7791 (IMX-5) over Ethernet/Wi-Fi
    std::string parent_rig_id{"primary"}; // "primary", "lidar_1", or "lidar_2"
    bool use_for_imu{false};
    bool use_for_rtk{true};
};

struct SmartOptimizeRecommendation {
    bool online_enhanced{false};
    std::string recommended_primary;
    std::string recommended_imu;
    std::string recommended_rtk;
    std::string summary;
};

struct DesktopProjectSummary {
    std::string id;
    std::string name;
    std::string site;
    std::string path;
    size_t scan_count{0};
};

struct DesktopScanSummary {
    std::string id;
    std::string name;
    std::string floor_level;
    std::string mode;
    std::string path;
};

// Cross-platform Desktop Session Controller (Windows & Linux/Jetson) wrapping avslam_core.
// Provides 100% feature parity with iOS AVScanCoreBridge + ScanAR (Airy + Orbbec 336L) support.
class DesktopSessionController {
public:
    DesktopSessionController();
    ~DesktopSessionController();

    // Project & Scan Hierarchy
    std::string projectsRootDir() const;
    std::vector<DesktopProjectSummary> listProjects() const;
    bool createProject(const std::string& name, const std::string& site, const std::string& notes);
    bool openProject(const std::string& project_id);
    std::vector<DesktopScanSummary> listScansInActiveProject() const;
    bool createAndSelectScan(const std::string& scan_name, const std::string& floor_level);
    bool selectScan(const std::string& scan_id);

    std::string activeProjectId() const { return active_project_id_; }
    std::string activeProjectName() const { return active_project_name_; }
    std::string activeScanId() const { return active_scan_id_; }
    std::string activeScanName() const { return active_scan_name_; }
    std::string activeScanFloorLevel() const { return active_scan_floor_level_; }
    std::string activeScanDir() const { return active_scan_dir_; }

    // Host Device Running SLAM (Auto-populates default internal sensors) & Universal Rig Catalog
    void setHostPlatform(const std::string& host_id);
    std::string activeHostPlatformId() const { return active_host_platform_id_; }
    std::string activeHostPlatformName() const { return active_host_platform_name_; }
    std::string lidar1Transport() const { return lidar1_transport_; }
    void setLidar1Transport(const std::string& t) { lidar1_transport_ = t; }
    std::string lidar1Model() const { return lidar1_model_; }
    void setLidar1Model(const std::string& m);
    std::string autoDetectLidarSlot(const std::string& lidar_id, const std::string& transport);

    bool setActiveDeviceProfile(const std::string& profile_id);
    std::string activeDeviceProfileDisplayName() const;
    std::string activeDeviceProfileId() const;
    void setUniversalSensorProfile(const std::string& universal_profile_id);
    std::string activeUniversalProfileId() const { return active_universal_profile_id_; }
    std::string activeUniversalProfileName() const { return active_universal_profile_name_; }
    slam::AgnosticSlamStatus currentAgnosticStatus() const;
    bool injectNmeaGnssSentence(const std::string& nmea_gga);
    bool injectNmeaGnssSentenceForSource(const std::string& source_id,
                                         const std::string& parent_rig_id,
                                         const std::string& sentence);

    // Airy Ethernet Diagnostics & Live Hardware Environment Mode (UCWP 10Hz/20Hz & Single/Dual Return)
    sensors::AiryNetworkConfig currentNetworkConfig() const;
    void updateNetworkConfig(const sensors::AiryNetworkConfig& cfg);
    sensors::AiryDiscoveryReport runAiryDiagnostics();
    sensors::AiryPacketStats currentPacketStats() const;
    sync::SyncDiagnostics currentSyncDiagnostics() const;
    std::string setAiryEnvironmentMode(sensors::AiryEnvironmentMode mode);
    sensors::AiryEnvironmentMode airyEnvironmentMode() const;
    std::string liveAiryModeSummary() const;

    // Mobile SLAM Lifecycle
    bool startScanning();
    void stopScanning();
    bool saveAndRefineSession();
    int exportVoxelSizeMm() const { return export_voxel_size_mm_; }
    void setExportVoxelSizeMm(int mm) { export_voxel_size_mm_ = (mm <= 6) ? 5 : ((mm <= 10) ? 8 : 15); }
    processing::CleanupStats lastCleanupStats() const { return last_cleanup_stats_; }
    backend::GlobalRefinementReport lastGlobalRefinementReport() const { return last_global_refinement_report_; }
    bool isScanning() const { return is_scanning_.load(); }
    void setAcquisitionMode(DesktopAcquisitionMode m) { acquisition_mode_ = m; }
    DesktopAcquisitionMode acquisitionMode() const { return acquisition_mode_; }

    // Terrestrial & Hybrid Flash Station Mode
    bool startTerrestrialStation(double step_deg, bool is_flash_during_slam);
    bool advanceToNextTerrestrialStop();
    bool repeatCurrentTerrestrialStop();
    bool finalizeAndSaveTerrestrialStation();
    bool isTerrestrialActive() const { return is_terrestrial_active_.load(); }
    bool isSlamPausedForStation() const { return is_slam_paused_for_station_.load(); }
    uint32_t currentTerrestrialStopIndex() const;
    double terrestrialAccumulationProgress() const;
    terrestrial::TerrestrialCaptureState currentTerrestrialCaptureState() const;

    // Exports (Point Cloud, ASTM E57, AV Spatial Bundle & Native 3DGS / AV Splat)
    bool exportPly(const std::string& path);
    bool exportPcd(const std::string& path);
    bool exportE57(const std::string& path);
    bool exportGaussianSplatPly(const std::string& path);
    bool exportAvSplatPackage(const std::string& output_dir);
    bool exportSpatialBundle(const std::string& output_dir);
    bool exportAll(const std::string& output_dir);
    // Stitch a live 360° equirectangular photo panorama from all currently active cameras (1..N)
    bool captureMultiCameraPanoNow(const std::string& out_png_path, double* out_coverage = nullptr);

    // Collaborative SLAM (C-SLAM) — Interoperates with iOS AV SLAM, AV Scan iOS, Jetson & Windows
    bool setCollaborativeSlamEnabled(bool enabled);
    bool isCslamEnabled() const { return is_cslam_enabled_.load(); }
    void connectCollaborativePeerByIp(const std::string& ip);
    void syncSharedOriginWithPeers();
    std::vector<cslam::PeerInfo> connectedPeers() const;
    cslam::CslamStats cslamStats() const;

    // Live UI Telemetry & Render Data
    std::vector<core::LidarPointXYZIRT> latestGlobalPointCloud() const;
    std::vector<core::SlamState> currentTrajectory() const;
    quality::ScanQualityReport latestQualityReport() const;
    quality::FloorPlanGrid2D latestFloorPlan() const;
    slam::AvSlamRuntimeStats currentAvSlamStats() const;
    core::ExtrinsicCalibrationProfile currentCalibrationProfile() const;
    size_t loopClosureCount() const { return pose_graph_.numLoopClosures(); }
    std::string cameraStatusSummary() const { return camera_.statusSummary(); }
    double cameraMeasuredFps() const { return camera_.measuredFps(); }
    std::string depthStatusSummary() const;
    std::string imuStatusSummary() const;
    // Cached device lists (NEVER re-enumerate COM/MF/OrbbecSDK at 60 FPS inside ImGui!)
    std::vector<std::string> availableCameraNames() const;
    std::vector<DetectedDepthInfo> availableDepthSources() const;
    std::vector<DetectedImuInfo> availableImuSources() const;
    void refreshCachedSensorLists();
    void selectCameraOverride(const std::string& exact_name);
    std::string selectedCameraOverride() const { return camera_.exactCameraNameOverride(); }

    // Per-Sensor Toggles (Auto / 0, 1, or N Specific Devices / None-Off) & Primary Sensor Arbitration
    DesktopSensorToggles sensorToggles() const { return sensor_toggles_; }
    void setPrimaryGeometryMode(PrimaryGeometrySensorMode m) { sensor_toggles_.primary_geometry = m; }
    std::string primaryGeometryStatusSummary() const;
    void setLidarSelection(SensorSelectionMode mode) { sensor_toggles_.lidar_mode = mode; }
    void setRgbSelection(SensorSelectionMode mode, const std::string& exact_name = "");
    void setDepthSelection(SensorSelectionMode mode, const std::string& depth_id = "");
    void setImuSelection(SensorSelectionMode mode, const std::string& imu_id = "");
    void setGnssSelection(SensorSelectionMode mode) { sensor_toggles_.gnss_mode = mode; }

    // Universal 0 / 1 / N Multi-Select Helpers (Camera, Depth, IMU)
    bool isCameraSelected(const std::string& cam_name) const;
    void setCameraSelected(const std::string& cam_name, bool enabled);
    bool isDepthSourceSelected(const std::string& depth_id) const;
    void setDepthSourceSelected(const std::string& depth_id, bool enabled);
    bool isImuSourceSelected(const std::string& imu_id) const;
    void setImuSourceSelected(const std::string& imu_id, bool enabled);
    uint64_t extraLidarFrameCount(const std::string& lidar_id) const;
    std::string activePrimaryLidarLabel() const;

    // Multi-LiDAR & Multi-Camera Array Configuration
    std::vector<ExtraLidarSourceConfig> extraLidarConfigs() const;
    void addExtraLidarConfig();
    void updateExtraLidarConfig(size_t index, const ExtraLidarSourceConfig& cfg);
    void removeExtraLidarConfig(size_t index);
    std::unordered_map<std::string, slam::LidarExtrinsicCalibStatus> lidarExtrinsicStatuses() const;
    void resetLidarAutoCalibration(const std::string& sensor_id = "");

    std::vector<ExtraCameraSourceConfig> extraCameraConfigs() const;
    void addExtraCameraConfig(const std::string& camera_name);
    void updateExtraCameraConfig(size_t index, const ExtraCameraSourceConfig& cfg);
    void removeExtraCameraConfig(size_t index);
    ExtraCameraSourceConfig primaryCameraExtrinsicConfig() const;
    void setPrimaryCameraExtrinsicConfig(const ExtraCameraSourceConfig& cfg);
    std::string autoDetectMultiCameraExtrinsics();

    std::vector<ExtraGnssRtkConfig> extraGnssConfigs() const;
    void addExtraGnssConfig(const std::string& serial_port = "");
    void updateExtraGnssConfig(size_t index, const ExtraGnssRtkConfig& cfg);
    void removeExtraGnssConfig(size_t index);

    // Smart Auto-Optimize: ranks connected LiDARs, Depths, Cameras, IMUs & RTK-GPS.
    // preserve_manual_disables=false resets ALL sensors to optimal; true respects manually disabled sensors.
    SmartOptimizeRecommendation computeOptimalSensorRecommendation(bool respect_manual_disables) const;
    SmartOptimizeRecommendation applySmartSensorOptimization(bool preserve_manual_disables);

    // Hardware Auto-Detector, Online Capability Lookup & SDK Provisioner
    void refreshDetectedHardware();
    std::vector<sensors::DetectedHardwareDevice> detectedHardwareDevices() const { return hw_manager_.detectedDevices(); }
    bool isHardwareManagerOnline() const { return hw_manager_.isOnline(); }
    bool hasPendingHardwareOptimization() const { return hw_manager_.hasPendingOptimizationPrompt(); }
    bool isHardwareProvisioningBusy() const { return hw_manager_.isProvisioningBusy(); }
    std::string hardwareProvisioningStatus() const { return hw_manager_.provisioningStatus(); }
    void lookupUnknownHardwareOnline(const std::string& vid_pid, const std::string& name) {
        hw_manager_.lookupUnknownDeviceOnlineAsync(vid_pid, name);
    }
    void installHardwareSdk(const std::string& device_id) {
        hw_manager_.installSdkForDeviceAsync(device_id);
    }

    // Survey Control Points (GCPs for Civil Coordinates) & Multi-Scan Tie Points
    std::vector<backend::SurveyControlPoint> controlPoints() const;
    size_t autoDetectControlPoints();
    bool pickControlPointFromRay(const math::Vec3d& ray_origin, const math::Vec3d& ray_dir_unit,
                                 const std::string& suggested_id = "");
    void updateControlPoint(size_t index, const backend::SurveyControlPoint& updated);
    void removeControlPoint(size_t index);
    bool saveControlPoints();
    size_t importCivilControlCsv(const std::string& csv_path);
    backend::ControlPointAlignmentResult alignActiveScanToCivilCoordinates();
    backend::ControlPointAlignmentResult alignOtherScanByTiePoints(const std::string& other_scan_dir);

    // Commercial Licensing, Account Auth & Sensor Entitlement Guard
    static licensing::SensorOrigin classifyCameraOrigin(const std::string& cam_name);
    std::string licenseBadgeLabel() const { return licensing::LicenseManager::instance().shortBadgeLabel(); }
    std::string licenseStatusSummary() const { return licensing::LicenseManager::instance().statusSummary(); }
    std::string lastLicenseNotice() const;
    bool activateLicenseKey(const std::string& key, const std::string& email, const std::string& provider, std::string& out_msg);
    void signOutLicense();
    std::string exportDiagnosticReport() const;
    bool mergeOverlappingScansInDirectory(const std::string& scans_parent_dir,
                                          const std::string& out_merged_ply,
                                          std::string& out_summary);

private:
    static double steadyNowSec();
    static std::string sanitizeId(const std::string& raw, const std::string& fallback);
    static bool scanDirHasExistingData(const std::string& dir);
    std::string autoScanLabelForActiveProfile() const;
    void setupCallbacks();
    void slamWorkerLoop();
    void cslamBeaconLoop();

    sensors::AiryNetworkConfig net_config_{};
    std::unique_ptr<sensors::AiryDiscovery> discovery_;
    std::unique_ptr<sensors::AiryUdpReceiver> udp_receiver_;
    DesktopCameraCapture camera_;
    DesktopDepthCapture depth_capture_;
    DesktopImuCapture host_imu_;
    DesktopInertialSenseCapture inertial_sense_;
    DesktopHardwareManager hw_manager_;
    DesktopSensorToggles sensor_toggles_{};
    mutable std::mutex device_cache_mutex_;
    std::vector<std::string> cached_camera_names_;
    std::vector<DetectedDepthInfo> cached_depth_sources_;
    std::vector<DetectedImuInfo> cached_imu_sources_;

    sync::TimeSynchronizer synchronizer_;
    slam::SensorAgnosticSlamEngine agnostic_engine_;
    sensors::GnssRtkProcessor gnss_processor_;
    backend::ScanContextDatabase sc_db_;
    backend::GicpVerifier gicp_verifier_;
    backend::PoseGraphOptimizer pose_graph_;
    quality::QualityMonitor quality_monitor_;
    storage::ProjectStore project_store_;
    calibration::OnlineAutoCalibrator auto_calibrator_;

    std::unique_ptr<terrestrial::TerrestrialStationManager> station_manager_;
    std::unique_ptr<cslam::CollaborativeSlamEngine> cslam_engine_;
    std::unique_ptr<cslam::CollaborativeLanTransport> cslam_transport_;

    mutable std::mutex state_mutex_;
    core::AiryFactoryCalibration factory_calib_{};
    core::ExtrinsicCalibrationProfile calib_profile_{};
    quality::ScanQualityReport latest_quality_{};
    quality::FloorPlanGrid2D latest_floor_plan_{};
    processing::CleanupStats last_cleanup_stats_{};
    std::vector<core::LidarPointXYZIRT> cached_global_cloud_;
    std::vector<core::LidarPointXYZIRT> live_preview_cloud_;
    std::unordered_map<slam::VoxelKey, size_t, slam::VoxelKeyHash> live_voxel_index_;
    std::vector<uint16_t> live_voxel_hits_;
    std::vector<backend::SurveyControlPoint> control_points_;

    std::string active_project_id_;
    std::string active_project_name_;
    std::string active_scan_id_;
    std::string active_scan_name_;
    std::string active_scan_floor_level_{"Level 01"};
    std::string active_scan_dir_;
    std::string active_universal_profile_id_{"scanar_v4_airy_336l"};
    std::string active_universal_profile_name_{"ScanAR V4 (RoboSense Airy + Orbbec Gemini 336L)"};
#if defined(_WIN32)
    std::string active_host_platform_id_{"windows_host"};
    std::string active_host_platform_name_{"Windows PC"};
#else
    std::string active_host_platform_id_{"linux_host"};
    std::string active_host_platform_name_{"Linux / Jetson"};
#endif
    std::string lidar1_transport_{"Ethernet"};
    std::string lidar1_model_{"Auto"};
    bool current_scan_used_{false};

    struct StampedVioDepth {
        sensors::DepthFrame depth;
        CarinaVioPose vio_pose;
    };

    std::mutex mono_rgb_mutex_;
    std::deque<core::RgbFrame> standalone_rgb_queue_;
    std::deque<core::RgbFrame> standalone_rgb_history_;
    std::optional<core::RgbFrame> latest_standalone_rgb_;
    std::deque<sensors::DepthFrame> standalone_depth_queue_;
    std::deque<StampedVioDepth> vio_depth_queue_;
    std::deque<core::ImuMeasurement> standalone_imu_queue_;
    std::optional<sensors::GnssRtkMeasurement> pending_gnss_fix_;
    std::unordered_map<std::string, sensors::GnssRtkMeasurement> pending_gnss_by_source_;
    std::unordered_map<std::string, double> latest_hdt_heading_by_source_;
    std::unordered_map<std::string, std::pair<std::string, std::vector<core::ImuMeasurement>>> extra_imu_buffers_;

    std::vector<core::SlamState> vio_trajectory_;
    std::vector<backend::SavedMonoKeyframeRef> saved_mono_keyframes_;
    bool saved_mono_scan_was_camera_only_{true};
    mutable std::mutex engine_mutex_;
    slam::AgnosticSlamStatus cached_agnostic_status_{};
    std::vector<core::SlamState> cached_trajectory_;
    slam::AvSlamRuntimeStats cached_avslam_stats_{};
    std::unordered_map<std::string, slam::LidarExtrinsicCalibStatus> cached_lidar_ext_statuses_;
    bool using_carina_vio_{false};
    uint64_t vio_frames_fused_{0};
    math::SE3d last_vio_kf_pose_{math::SE3d::Identity()};
    bool has_vio_kf_{false};
    double scan_start_sec_{0.0};

    // Multi-LiDAR & Multi-Camera runtime slots
    struct ExtraLidarRuntime {
        core::LidarFrame latest_frame;
        double latest_host_time_sec{0.0};
        uint64_t frame_count{0};
        core::AiryFactoryCalibration factory_calib{};
        bool has_factory_calib{false};
        math::Vec3d gravity_ema{0.0, 0.0, 0.0};
        bool has_gravity{false};
    };

    bool isImuIdAllowed(const std::string& imu_id) const;
    bool isDepthIdAllowed(const std::string& depth_id) const;
    void handleExtraLidarFrame(const std::string& lid_id, const core::LidarFrame& frame);
    void handleExtraLidarImu(const std::string& lid_id, const core::ImuMeasurement& imu);
    void handleExtraLidarDifop(const std::string& lid_id, const core::AiryFactoryCalibration& calib);

    mutable std::mutex multi_sensor_mutex_;
    std::vector<ExtraLidarSourceConfig> extra_lidar_configs_;
    std::vector<std::unique_ptr<sensors::AiryUdpReceiver>> extra_lidar_receivers_;
    std::unordered_map<std::string, core::LidarFrame> extra_lidar_latest_;
    std::unordered_map<std::string, ExtraLidarRuntime> extra_lidar_runtime_;
    std::string promoted_primary_lidar_id_;
    bool primary_lidar_enabled_run_{true};
    double last_primary_lidar_arrival_sec_{0.0};

    std::vector<ExtraCameraSourceConfig> extra_camera_configs_;
    double primary_cam_roll_deg_{0.0};
    double primary_cam_pitch_deg_{0.0};
    double primary_cam_yaw_deg_{0.0};
    double primary_cam_tx_{0.0};
    double primary_cam_ty_{0.0};
    double primary_cam_tz_{0.0};
    bool has_calibrated_primary_cam_pose_{false};
    std::vector<std::unique_ptr<DesktopCameraCapture>> extra_camera_captures_;
    std::vector<std::unique_ptr<DesktopCameraCapture>> retired_wedged_cameras_;
    std::unordered_map<std::string, core::RgbFrame> extra_camera_latest_;

    std::vector<ExtraGnssRtkConfig> extra_gnss_configs_;
    std::vector<std::unique_ptr<DesktopInertialSenseCapture>> extra_gnss_captures_;
    std::vector<std::unique_ptr<sensors::NetworkInertialSenseReceiver>> extra_net_gnss_receivers_;
    double last_lidar_arrival_sec_{0.0};
    double last_depth_arrival_sec_{0.0};
    bool applied_depth_rig_fallback_{false};
    uint64_t universal_seq_id_{0};

    DesktopAcquisitionMode acquisition_mode_{DesktopAcquisitionMode::MOBILE_SLAM};
    std::atomic<bool> is_scanning_{false};
    std::atomic<bool> worker_running_{false};
    std::atomic<bool> is_terrestrial_active_{false};
    std::atomic<bool> is_slam_paused_for_station_{false};
    std::atomic<bool> is_cslam_enabled_{false};
    std::atomic<bool> cslam_beacon_running_{false};
    math::SE3d flash_station_anchor_pose_{math::SE3d::Identity()};

    std::thread slam_thread_;
    std::thread cslam_beacon_thread_;
    uint64_t next_keyframe_id_{1};
    double unclosed_dist_m_{0.0};
    double total_traveled_dist_m_{0.0};
    std::unordered_map<uint64_t, double> keyframe_traveled_dist_;
    uint64_t last_loop_kf_id_{0};
    math::Vec3d prev_odom_pos_{0.0, 0.0, 0.0};
    bool has_prev_odom_pos_{false};
    int export_voxel_size_mm_{5};  // Desktop default: 5 mm Revit High Density (5, 8, or 15 mm)
    processing::ContinuousSubmapAccumulator sweep_accumulator_{0.005, 350000};
    backend::GlobalRefinementReport last_global_refinement_report_{};
    std::string last_license_notice_;
};

}  // namespace desktop
}  // namespace avscan
