#include "DesktopSessionController.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace avscan {
namespace desktop {

namespace {

constexpr double kDesktopLiveVoxelM = 0.03;

inline slam::VoxelKey desktopVoxelKey(double x, double y, double z) {
    return {
        static_cast<int64_t>(std::floor(x / kDesktopLiveVoxelM)),
        static_cast<int64_t>(std::floor(y / kDesktopLiveVoxelM)),
        static_cast<int64_t>(std::floor(z / kDesktopLiveVoxelM))
    };
}

void mergeIntoLiveCloud(
    const std::vector<core::LidarPointXYZIRT>& pts,
    size_t stride,
    std::vector<core::LidarPointXYZIRT>& cloud,
    std::unordered_map<slam::VoxelKey, size_t, slam::VoxelKeyHash>& vidx,
    std::vector<uint16_t>* voxel_hits = nullptr) {
    static constexpr int64_t kAdj6[6][3] = {
        {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
    };
    const size_t step = std::max<size_t>(1, stride);
    for (size_t i = 0; i < pts.size(); i += step) {
        const auto& p = pts[i];
        auto key = desktopVoxelKey(p.x, p.y, p.z);
        auto it = vidx.find(key);
        if (it == vidx.end()) {
            // Color-Priority Filter: when lingering in an area for higher density, NEVER let uncolorized
            // grayscale LiDAR noise create speckles immediately in front of / adjacent to already-colorized surfaces!
            if (!p.colorized) {
                bool near_colorized = false;
                for (int n = 0; n < 6; ++n) {
                    slam::VoxelKey nk{key.x + kAdj6[n][0], key.y + kAdj6[n][1], key.z + kAdj6[n][2]};
                    auto nit = vidx.find(nk);
                    if (nit != vidx.end() && cloud[nit->second].colorized) {
                        near_colorized = true;
                        break;
                    }
                }
                if (near_colorized) continue;
            }
            vidx.emplace(key, cloud.size());
            cloud.push_back(p);
            if (voxel_hits) voxel_hits->push_back(1);
        } else {
            const size_t idx = it->second;
            if (voxel_hits && idx < voxel_hits->size()) {
                // Multi-observation running centroid + RGB average smooths stereo jitter in real time
                uint16_t& hits = (*voxel_hits)[idx];
                if (hits < 12) {
                    auto& dst = cloud[idx];
                    // Never degrade a colorized voxel with uncolorized geometry jitter
                    if (dst.colorized && !p.colorized) continue;
                    const double w_old = static_cast<double>(hits);
                    const double inv_n = 1.0 / (w_old + 1.0);
                    dst.x = (dst.x * w_old + p.x) * inv_n;
                    dst.y = (dst.y * w_old + p.y) * inv_n;
                    dst.z = (dst.z * w_old + p.z) * inv_n;
                    if (p.colorized) {
                        if (!dst.colorized) {
                            dst.r = p.r; dst.g = p.g; dst.b = p.b;
                            dst.colorized = true;
                        } else {
                            dst.r = static_cast<uint8_t>((dst.r * w_old + p.r) * inv_n + 0.5);
                            dst.g = static_cast<uint8_t>((dst.g * w_old + p.g) * inv_n + 0.5);
                            dst.b = static_cast<uint8_t>((dst.b * w_old + p.b) * inv_n + 0.5);
                        }
                    }
                    if (p.range_m < dst.range_m) dst.range_m = p.range_m;
                    hits++;
                }
            } else if (p.colorized && (!cloud[idx].colorized || p.range_m + 0.15f < cloud[idx].range_m)) {
                cloud[idx].r = p.r;
                cloud[idx].g = p.g;
                cloud[idx].b = p.b;
                cloud[idx].range_m = p.range_m;
                cloud[idx].colorized = true;
            }
        }
    }
}

cslam::PeerPlatform detectDesktopPlatform() {
#ifdef _WIN32
    return cslam::PeerPlatform::WINDOWS;
#elif defined(__APPLE__)
    return cslam::PeerPlatform::MACOS;
#else
    std::ifstream f("/proc/device-tree/model");
    std::string model;
    if (std::getline(f, model)) {
        if (model.find("Jetson") != std::string::npos || model.find("Orin") != std::string::npos) {
            return cslam::PeerPlatform::JETSON;
        }
    }
    return cslam::PeerPlatform::LINUX;
#endif
}

std::string timestampStamp() {
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_val{};
#ifdef _WIN32
    localtime_s(&tm_val, &tt);
#else
    localtime_r(&tt, &tm_val);
#endif
    char buf[32]{};
    std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
                  tm_val.tm_year + 1900, tm_val.tm_mon + 1, tm_val.tm_mday,
                  tm_val.tm_hour, tm_val.tm_min, tm_val.tm_sec);
    return buf;
}

}  // namespace

double DesktopSessionController::steadyNowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string DesktopSessionController::sanitizeId(const std::string& raw, const std::string& fallback) {
    std::string out;
    for (char c : raw) {
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
            out.push_back(c);
        } else if (c == ' ' || c == '.') {
            out.push_back('_');
        }
    }
    return out.empty() ? fallback : out;
}

bool DesktopSessionController::scanDirHasExistingData(const std::string& dir) {
    if (dir.empty()) return false;
    std::error_code ec;
    fs::path p(dir);
    if (!fs::exists(p, ec)) return false;
    if (fs::exists(p / "session.wal", ec) && fs::file_size(p / "session.wal", ec) > 8) return true;
    if (fs::exists(p / "pose_graph.factors", ec)) return true;
    if (fs::exists(p / "raw_capture.avraw", ec) && fs::file_size(p / "raw_capture.avraw", ec) > 0) return true;
    if (fs::exists(p / "chunks", ec)) {
        for (const auto& entry : fs::directory_iterator(p / "chunks", ec)) {
            if (entry.is_regular_file()) return true;
        }
    }
    for (const auto& entry : fs::directory_iterator(p, ec)) {
        if (!entry.is_regular_file()) continue;
        auto ext = entry.path().extension().string();
        if (ext == ".ply" || ext == ".pcd" || ext == ".e57") return true;
    }
    return false;
}

std::string DesktopSessionController::autoScanLabelForActiveProfile() const {
    bool airy_detected = (sensor_toggles_.primary_geometry == PrimaryGeometrySensorMode::FORCE_LIDAR);
    if (!airy_detected && udp_receiver_) {
        const auto ps = udp_receiver_->getPacketStats();
        if (ps.msop_packets_valid > 0 || ps.difop_packets_valid > 0 || ps.imu_packets_valid > 0) {
            airy_detected = true;
        }
    }
    if (!airy_detected) {
        for (const auto& d : hw_manager_.detectedDevices()) {
            if (d.matched_registry && (d.registry_entry.capabilities & slam::SENSOR_LIDAR)) {
                airy_detected = true;
                break;
            }
        }
    }
    const bool en_lidar = (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE) &&
                          (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_DEPTH) &&
                          (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_MONOCULAR) &&
                          airy_detected;
    const bool en_rgb   = (sensor_toggles_.rgb_mode != SensorSelectionMode::DISABLED_NONE);
    const bool en_depth = (sensor_toggles_.depth_mode != SensorSelectionMode::DISABLED_NONE);

    bool has_viture = (active_universal_profile_id_ == "viture_luma_ultra_xr") || host_imu_.hasVitureStereoDepth();
    bool has_orbbec = false;
    {
        std::lock_guard<std::mutex> lk(device_cache_mutex_);
        for (const auto& imu : cached_imu_sources_) {
            if (imu.id == "orbbec_336l_imu") has_orbbec = true;
            if (imu.id == "viture_xr_imu") has_viture = true;
        }
        for (const auto& dep : cached_depth_sources_) {
            if (dep.id == "orbbec_336l_depth") has_orbbec = true;
            if (dep.id == "viture_carina_stereo_depth") has_viture = true;
        }
    }
    const bool use_viture_tag = has_viture &&
        (active_universal_profile_id_ == "viture_luma_ultra_xr" ||
         sensor_toggles_.depth_source_id == "viture_carina_stereo_depth" ||
         !has_orbbec);

    std::string cam_tag = "Cam";
    if (sensor_toggles_.rgb_mode == SensorSelectionMode::ENABLED_SPECIFIC) {
        const auto& n = sensor_toggles_.rgb_device_name;
        if (n.find("VITURE") != std::string::npos || n.find("Luma") != std::string::npos) {
            cam_tag = "Viture";
        } else if (n.find("Gemini") != std::string::npos || n.find("Orbbec") != std::string::npos) {
            cam_tag = "336L";
        } else {
            cam_tag = "Webcam";
        }
    } else if (use_viture_tag) {
        cam_tag = "Viture";
    } else if (en_depth) {
        cam_tag = "336L";
    } else {
        cam_tag = "Webcam";
    }

    if (en_lidar && en_depth) return use_viture_tag ? "Scan_Airy_Viture" : "Scan_Airy_336L";
    if (en_lidar && en_rgb)   return "Scan_Airy_" + cam_tag;
    if (en_lidar)             return "Scan_Airy_Only";
    if (en_depth)             return use_viture_tag ? "Scan_Viture_Only" : "Scan_336L_Only";
    if (en_rgb)               return "Scan_" + cam_tag + "_Only";
    return "Scan_Agnostic";
}

DesktopSessionController::DesktopSessionController() {
    backend::GicpVerificationConfig gicpCfg;
    gicpCfg.voxel_resolution_m = 0.40;
    gicpCfg.max_correspondence_dist_m = 0.30;
    gicpCfg.max_iterations = 20;
    gicpCfg.min_inlier_overlap_ratio = 0.50;
    gicpCfg.max_fitness_rmse_m = 0.07;
    gicpCfg.max_source_points = 4000;
    gicpCfg.allow_centroid_fallback = false;
    gicp_verifier_ = backend::GicpVerifier(gicpCfg);

    discovery_ = std::make_unique<sensors::AiryDiscovery>(net_config_);
    udp_receiver_ = std::make_unique<sensors::AiryUdpReceiver>(net_config_);

    const auto plat = detectDesktopPlatform();
    const std::string plat_name = cslam::CollaborativeSlamEngine::platformToString(plat);
    cslam_engine_ = std::make_unique<cslam::CollaborativeSlamEngine>(
        "desktop_" + timestampStamp(),
        "AV-SLAM " + plat_name,
        plat,
        cslam::PeerApp::AV_SLAM);
    cslam_transport_ = std::make_unique<cslam::CollaborativeLanTransport>();

    setupCallbacks();
    licensing::LicenseManager::instance().initialize(projectsRootDir());

    // Pre-register LiDAR #2 slot (disabled by default) for instant 1-click Dual-LiDAR or LiDAR-2-alone parity with iOS!
    {
        ExtraLidarSourceConfig lid2;
        lid2.id = "lidar_2";
        lid2.enabled = false;
        lid2.sensor_ip = "192.168.1.201";
        lid2.msop_port = 6700;
        lid2.difop_port = 7789;
        lid2.imu_port = 6689;
        lid2.auto_calibrate_extrinsic = true;
        extra_lidar_configs_.push_back(lid2);
    }

    // Default to AV ScanAR Stereo (Airy 45° + Orbbec Gemini 336L) on Desktop if available, else generic host
    if (!setActiveDeviceProfile("scanar_v4_airy_336l_usb")) {
        if (!setActiveDeviceProfile("desktop_generic_host")) {
            const auto& profiles = core::DeviceProfileRegistry::instance().allProfiles();
            if (!profiles.empty()) {
                setActiveDeviceProfile(profiles.front().profile_id);
            }
        }
    }

    auto existing = listProjects();
    if (!existing.empty()) {
        openProject(existing.front().id);
    } else {
        createProject("ScanAR_Project_01", "Default Site", "");
    }
    refreshDetectedHardware();
}

void DesktopSessionController::refreshDetectedHardware() {
    bool airy_ok = false;
    if (discovery_) {
        auto diag = discovery_->runDiagnostics(120, 120);
        // Require actual Airy DIFOP or HTTP response — don't falsely count an unplugged onboard Ethernet NIC!
        airy_ok = diag.difop_received || diag.http_reachable;
    }
    hw_manager_.refreshConnectedHardware(airy_ok, net_config_.sensor_ip);
    refreshCachedSensorLists();
}

void DesktopSessionController::refreshCachedSensorLists() {
    auto cams = camera_.enumerateCameraNames();
    std::vector<DetectedImuInfo> imus;
    auto is_ports = inertial_sense_.enumerateCandidatePorts();
    if (!is_ports.empty()) {
        imus.push_back({"inertial_sense_imu",
                        "Inertial Sense uINS-3 / IMX-5 Dual RTK IMU (" + is_ports.front().port_name + ")",
                        120, true});
    } else {
        imus.push_back({"inertial_sense_imu",
                        "Inertial Sense uINS-3 / IMX-5 Dual RTK IMU (Auto Serial)",
                        120, true});
    }
    imus.push_back({"airy_imu", "RoboSense Airy #1 (Primary) 200Hz IMU (Ethernet)", 100, true});
    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        for (const auto& el : extra_lidar_configs_) {
            imus.push_back({el.id + "_imu",
                            "RoboSense Airy (" + el.id + " @ " + el.sensor_ip + ") 200Hz IMU",
                            98, true});
        }
    }
    auto host_imus = host_imu_.enumerateAvailableImus();
    imus.insert(imus.end(), host_imus.begin(), host_imus.end());
    std::sort(imus.begin(), imus.end(), [](const DetectedImuInfo& a, const DetectedImuInfo& b) {
        return a.priority > b.priority;
    });

    // Enumerate available Depth sensors (Orbbec Gemini 336L hardware depth + VITURE Carina monochrome stereo pair)
    std::vector<DetectedDepthInfo> depths;
    bool has_orbbec = false;
    bool has_viture_stereo = host_imu_.hasVitureStereoDepth();
    for (const auto& imu : host_imus) {
        if (imu.id == "orbbec_336l_imu") has_orbbec = true;
        if (imu.id == "viture_xr_imu") has_viture_stereo = true;
    }
    for (const auto& d : hw_manager_.detectedDevices()) {
        if (!d.matched_registry) continue;
        if (d.registry_entry.device_id.find("orbbec") != std::string::npos ||
            d.fingerprint.vid_pid.rfind("2BC5:", 0) == 0) {
            has_orbbec = true;
        }
        if (d.registry_entry.device_id.find("viture") != std::string::npos ||
            d.fingerprint.vid_pid.rfind("35CA:", 0) == 0) {
            has_viture_stereo = true;
        }
    }
    if (has_orbbec) {
        depths.push_back({"orbbec_336l_depth", "Orbbec Gemini 336L Stereo Depth (USB)", 95, false});
    }
    if (has_viture_stereo) {
        depths.push_back({"viture_carina_stereo_depth",
                          "VITURE Luma Ultra Stereo Depth (136mm Monochrome Pair -> Central RGB)",
                          90, true});
    }
    std::sort(depths.begin(), depths.end(), [](const DetectedDepthInfo& a, const DetectedDepthInfo& b) {
        return a.priority > b.priority;
    });

    std::lock_guard<std::mutex> lk(device_cache_mutex_);
    cached_camera_names_ = std::move(cams);
    cached_depth_sources_ = std::move(depths);
    cached_imu_sources_ = std::move(imus);
}

DesktopSessionController::~DesktopSessionController() {
    setCollaborativeSlamEnabled(false);
    stopScanning();
}

bool DesktopSessionController::isImuIdAllowed(const std::string& imu_id) const {
    if (sensor_toggles_.imu_mode == SensorSelectionMode::DISABLED_NONE) return false;
    if (sensor_toggles_.imu_mode == SensorSelectionMode::AUTO) return true;
    if (!sensor_toggles_.enabled_imu_ids.empty()) {
        return std::find(sensor_toggles_.enabled_imu_ids.begin(),
                         sensor_toggles_.enabled_imu_ids.end(),
                         imu_id) != sensor_toggles_.enabled_imu_ids.end();
    }
    return sensor_toggles_.imu_source_id == imu_id;
}

bool DesktopSessionController::isDepthIdAllowed(const std::string& depth_id) const {
    if (sensor_toggles_.depth_mode == SensorSelectionMode::DISABLED_NONE) return false;
    if (sensor_toggles_.depth_mode == SensorSelectionMode::AUTO) return true;
    if (!sensor_toggles_.enabled_depth_ids.empty()) {
        return std::find(sensor_toggles_.enabled_depth_ids.begin(),
                         sensor_toggles_.enabled_depth_ids.end(),
                         depth_id) != sensor_toggles_.enabled_depth_ids.end();
    }
    return sensor_toggles_.depth_source_id == depth_id;
}

void DesktopSessionController::handleExtraLidarFrame(const std::string& lid_id, const core::LidarFrame& frame) {
    const double now = steadyNowSec();
    bool promote_now = false;
    core::AiryFactoryCalibration promoted_cal{};
    bool apply_promoted_cal = false;

    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        auto& rt = extra_lidar_runtime_[lid_id];
        rt.latest_frame = frame;
        rt.latest_host_time_sec = now;
        rt.frame_count++;
        extra_lidar_latest_[lid_id] = frame;

        const bool primary_absent =
            (!primary_lidar_enabled_run_) ||
            (last_primary_lidar_arrival_sec_ <= 0.0 && (now - scan_start_sec_) > 1.2);
        if (primary_absent && promoted_primary_lidar_id_.empty()) {
            promoted_primary_lidar_id_ = lid_id;
            if (rt.has_factory_calib) {
                promoted_cal = rt.factory_calib;
                apply_promoted_cal = true;
            }
        }
        promote_now = (promoted_primary_lidar_id_ == lid_id);
    }

    if (apply_promoted_cal) {
        std::lock_guard<std::mutex> slk(state_mutex_);
        factory_calib_ = promoted_cal;
        agnostic_engine_.coreEngine().setFactoryCalibration(promoted_cal);
    }

    if (promote_now) {
        last_lidar_arrival_sec_ = now;
        if (!is_terrestrial_active_.load()) {
            synchronizer_.pushLidarFrame(frame, now);
        } else if (station_manager_) {
            station_manager_->pushLidarFrame(frame);
        }
        std::lock_guard<std::mutex> slk(state_mutex_);
        if (!is_scanning_.load() && !is_terrestrial_active_.load()) {
            live_preview_cloud_ = frame.points;
        }
    }
}

void DesktopSessionController::handleExtraLidarImu(const std::string& lid_id, const core::ImuMeasurement& imu) {
    bool is_promoted = false;
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        auto& rt = extra_lidar_runtime_[lid_id];
        const double an = imu.accel_mps2.norm();
        if (an > 5.0 && an < 16.0) {
            if (!rt.has_gravity) {
                rt.gravity_ema = imu.accel_mps2;
                rt.has_gravity = true;
            } else {
                rt.gravity_ema = rt.gravity_ema * 0.92 + imu.accel_mps2 * 0.08;
            }
        }
        is_promoted = (promoted_primary_lidar_id_ == lid_id);
    }

    if (sensor_toggles_.imu_mode == SensorSelectionMode::DISABLED_NONE) return;
    const std::string imu_id = lid_id + "_imu";
    const bool explicitly_selected =
        (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC && isImuIdAllowed(imu_id));
    const bool auto_promoted_ok =
        (sensor_toggles_.imu_mode == SensorSelectionMode::AUTO && is_promoted && !inertial_sense_.isStreamingLive());
    if (!explicitly_selected && !auto_promoted_ok) return;

    const double now = steadyNowSec();
    if (!is_terrestrial_active_.load()) {
        synchronizer_.pushImu(imu, now);
    } else if (station_manager_) {
        station_manager_->pushImuMeasurement(imu);
    }
}

void DesktopSessionController::handleExtraLidarDifop(const std::string& lid_id, const core::AiryFactoryCalibration& calib) {
    bool is_promoted = false;
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        auto& rt = extra_lidar_runtime_[lid_id];
        rt.factory_calib = calib;
        rt.has_factory_calib = calib.valid;
        is_promoted = (promoted_primary_lidar_id_ == lid_id);
    }
    if (is_promoted) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const double dRotDeg =
            (factory_calib_.T_imu_lidar.so3.inverse() * calib.T_imu_lidar.so3).log().norm() * math::kRadToDeg;
        factory_calib_ = calib;
        agnostic_engine_.coreEngine().setFactoryCalibration(calib);
        if (dRotDeg > 5.0 && is_scanning_.load() && pose_graph_.getSubmaps().size() <= 5) {
            pose_graph_.clear();
            saved_mono_keyframes_.clear();
        saved_mono_scan_was_camera_only_ = true;
            sc_db_.clear();
            cached_global_cloud_.clear();
            live_voxel_index_.clear();
            live_voxel_hits_.clear();
            keyframe_traveled_dist_.clear();
            next_keyframe_id_ = 1;
            total_traveled_dist_m_ = 0.0;
            unclosed_dist_m_ = 0.0;
            has_prev_odom_pos_ = false;
        }
    }
}

void DesktopSessionController::setupCallbacks() {
    udp_receiver_->setCallbacks(
        [this](const core::LidarFrame& frame) {
            if (!primary_lidar_enabled_run_ && is_scanning_.load()) return;
            double now = steadyNowSec();
            last_lidar_arrival_sec_ = now;
            last_primary_lidar_arrival_sec_ = now;
            if (!is_terrestrial_active_.load()) {
                synchronizer_.pushLidarFrame(frame, now);
            } else if (station_manager_) {
                station_manager_->pushLidarFrame(frame);
            }
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!is_scanning_.load() && !is_terrestrial_active_.load()) {
                live_preview_cloud_ = frame.points;
            }
        },
        [this](const core::ImuMeasurement& imu) {
            if (!primary_lidar_enabled_run_ && is_scanning_.load()) return;
            if (!isImuIdAllowed("airy_imu")) return;
            // In AUTO mode, yield to higher-priority Inertial Sense uINS-3/IMX-5 (Prio 120) if live!
            if (sensor_toggles_.imu_mode == SensorSelectionMode::AUTO &&
                inertial_sense_.isStreamingLive()) {
                return;
            }
            double now = steadyNowSec();
            if (!is_terrestrial_active_.load()) {
                synchronizer_.pushImu(imu, now);
            } else if (station_manager_) {
                station_manager_->pushImuMeasurement(imu);
            }
        },
        [this](const core::AiryFactoryCalibration& calib) {
            if (!primary_lidar_enabled_run_ && is_scanning_.load()) return;
            std::lock_guard<std::mutex> lock(state_mutex_);
            const double dRotDeg =
                (factory_calib_.T_imu_lidar.so3.inverse() * calib.T_imu_lidar.so3).log().norm() * math::kRadToDeg;
            factory_calib_ = calib;
            agnostic_engine_.coreEngine().setFactoryCalibration(calib);
            if (dRotDeg > 5.0 && is_scanning_.load() && pose_graph_.getSubmaps().size() <= 5) {
                pose_graph_.clear();
            saved_mono_keyframes_.clear();
        saved_mono_scan_was_camera_only_ = true;
                sc_db_.clear();
                cached_global_cloud_.clear();
                live_voxel_index_.clear();
                live_voxel_hits_.clear();
                keyframe_traveled_dist_.clear();
                next_keyframe_id_ = 1;
                total_traveled_dist_m_ = 0.0;
                unclosed_dist_m_ = 0.0;
                has_prev_odom_pos_ = false;
            }
        });

    camera_.setFrameCallback([this](const core::RgbFrame& rgb) {
        if (!is_terrestrial_active_.load()) {
            synchronizer_.pushRgbFrame(rgb);
            std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
            latest_standalone_rgb_ = rgb;
            standalone_rgb_history_.push_back(rgb);
            while (standalone_rgb_history_.size() > 10) standalone_rgb_history_.pop_front();
            standalone_rgb_queue_.push_back(rgb);
            while (standalone_rgb_queue_.size() > 4) standalone_rgb_queue_.pop_front();
        }
    });

    depth_capture_.setDepthCallback([this](const sensors::DepthFrame& df) {
        if (!isDepthIdAllowed("orbbec_336l_depth")) return;
        if (!is_terrestrial_active_.load()) {
            std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
            last_depth_arrival_sec_ = steadyNowSec();
            standalone_depth_queue_.push_back(df);
            while (standalone_depth_queue_.size() > 4) standalone_depth_queue_.pop_front();
        }
    });

    host_imu_.setVioDepthCallback([this](const sensors::DepthFrame& df, const CarinaVioPose& vp) {
        if (!isDepthIdAllowed("viture_carina_stereo_depth")) return;
        if (sensor_toggles_.primary_geometry == PrimaryGeometrySensorMode::FORCE_MONOCULAR) return;
        // In AUTO mode, yield to dedicated Orbbec 336L hardware depth if streaming live
        if (sensor_toggles_.depth_mode == SensorSelectionMode::AUTO &&
            depth_capture_.framesDelivered() > 0) {
            return;
        }
        if (!is_terrestrial_active_.load()) {
            const double now_s = steadyNowSec();
            std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
            last_depth_arrival_sec_ = now_s;
            // Respect IMU=OFF: only use Carina IMU-driven 6-DoF VIO when IMU is NOT disabled!
            const bool allow_carina_vio = (sensor_toggles_.imu_mode != SensorSelectionMode::DISABLED_NONE);
            if (allow_carina_vio && vp.valid) {
                vio_depth_queue_.push_back({df, vp});
                while (vio_depth_queue_.size() > 4) vio_depth_queue_.pop_front();
            } else if (!allow_carina_vio || (now_s - scan_start_sec_) > 3.0) {
                standalone_depth_queue_.push_back(df);
                while (standalone_depth_queue_.size() > 4) standalone_depth_queue_.pop_front();
            }
        }
    });

    host_imu_.setImuCallback([this](const core::ImuMeasurement& imu) {
        if (sensor_toggles_.imu_mode == SensorSelectionMode::DISABLED_NONE) return;
        // Built-in IMU Coupling Policy:
        // When ANY Airy LiDAR with built-in 200Hz IMU is active, 336L/Host IMU is disabled for LiDAR LIO
        // so an uncalibrated secondary IMU NEVER conflicts with Airy's rigidly fixed factory IMU!
        const bool any_airy_active = (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE);
        if (any_airy_active && (last_lidar_arrival_sec_ > 0.0 && (steadyNowSec() - last_lidar_arrival_sec_) < 2.0)) {
            return;
        }
        if (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
            !isImuIdAllowed("viture_xr_imu") && !isImuIdAllowed("orbbec_336l_imu") &&
            !isImuIdAllowed("host_sensor_imu") && !isImuIdAllowed("linux_iio_imu")) {
            return;
        }
        if (!is_terrestrial_active_.load()) {
            std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
            standalone_imu_queue_.push_back(imu);
            while (standalone_imu_queue_.size() > 120) standalone_imu_queue_.pop_front();
        }
    });

    // Standalone External IMU / Dual-RTK (Inertial Sense uINS-3 / IMX-5):
    // When Airy LiDAR or Orbbec 336L is active, keep their rigidly fixed built-in IMU as Primary LIO
    // and route Inertial Sense into extra_imu_buffers_ (online gyro-matched fine-tuning) + multi-RTK fusion!
    inertial_sense_.setCallbacks(
        [this](const core::ImuMeasurement& imu) {
            if (!isImuIdAllowed("inertial_sense_imu")) return;
            const double now = steadyNowSec();
            const bool rigid_lidar_or_336l_active =
                (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE &&
                 last_lidar_arrival_sec_ > 0.0 && (now - last_lidar_arrival_sec_) < 2.0) ||
                (depth_capture_.isRunning() && depth_capture_.framesDelivered() > 0);
            if (!is_terrestrial_active_.load()) {
                if (!rigid_lidar_or_336l_active) {
                    synchronizer_.pushImu(imu, now);
                    std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
                    standalone_imu_queue_.push_back(imu);
                    while (standalone_imu_queue_.size() > 160) standalone_imu_queue_.pop_front();
                } else {
                    std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
                    auto& slot = extra_imu_buffers_["inertial_sense_1"];
                    slot.first = "primary";
                    if (slot.second.size() > 120) slot.second.erase(slot.second.begin(), slot.second.begin() + 60);
                    slot.second.push_back(imu);
                }
            } else if (station_manager_) {
                station_manager_->pushImuMeasurement(imu);
            }
        },
        [this](const std::string& nmea_line) {
            if (sensor_toggles_.gnss_mode != SensorSelectionMode::DISABLED_NONE) {
                injectNmeaGnssSentenceForSource("inertial_sense_1", "primary", nmea_line);
            }
        });
}

std::string DesktopSessionController::projectsRootDir() const {
    fs::path root;
#ifndef _WIN32
    if (const char* home = std::getenv("HOME"); home && *home) {
        root = fs::path(home) / "AV_SLAM_Projects";
    } else {
        root = fs::current_path() / "AV_SLAM_Projects";
    }
#else
    root = fs::current_path() / "AV_SLAM_Projects";
#endif
    std::error_code ec;
    fs::create_directories(root, ec);
    return root.string();
}

std::vector<DesktopProjectSummary> DesktopSessionController::listProjects() const {
    std::vector<DesktopProjectSummary> out;
    fs::path root(projectsRootDir());
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(root, ec)) {
        if (!entry.is_directory()) continue;
        DesktopProjectSummary s;
        s.id = entry.path().filename().string();
        s.name = s.id;
        s.path = entry.path().string();
        fs::path scans_dir = entry.path() / "scans";
        if (fs::exists(scans_dir, ec)) {
            for (const auto& se : fs::directory_iterator(scans_dir, ec)) {
                if (se.is_directory()) s.scan_count++;
            }
        }
        out.push_back(s);
    }
    return out;
}

bool DesktopSessionController::createProject(const std::string& name, const std::string& site, const std::string& notes) {
    std::string display = name.empty() ? "Untitled_Project" : name;
    std::string pid = sanitizeId(display, "PROJECT") + "_" + timestampStamp();
    fs::path pdir = fs::path(projectsRootDir()) / pid;
    std::error_code ec;
    fs::create_directories(pdir / "scans", ec);
    std::ofstream mf((pdir / "project_manifest.json").string());
    mf << "{\n  \"id\": \"" << pid << "\",\n  \"name\": \"" << display
       << "\",\n  \"site\": \"" << site << "\",\n  \"notes\": \"" << notes << "\"\n}\n";
    active_project_name_ = display;
    return openProject(pid);
}

bool DesktopSessionController::openProject(const std::string& project_id) {
    fs::path pdir = fs::path(projectsRootDir()) / project_id;
    if (!fs::exists(pdir)) return false;
    active_project_id_ = project_id;
    if (active_project_name_.empty()) active_project_name_ = project_id;
    auto scans = listScansInActiveProject();
    if (!scans.empty()) {
        return selectScan(scans.front().id);
    }
    return createAndSelectScan("Scan 01", "Level 01");
}

std::vector<DesktopScanSummary> DesktopSessionController::listScansInActiveProject() const {
    std::vector<DesktopScanSummary> out;
    if (active_project_id_.empty()) return out;
    fs::path sdir = fs::path(projectsRootDir()) / active_project_id_ / "scans";
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(sdir, ec)) {
        if (!entry.is_directory()) continue;
        DesktopScanSummary s;
        s.id = entry.path().filename().string();
        s.name = s.id;
        s.floor_level = "Level 01";
        s.mode = "Mobile SLAM";
        s.path = entry.path().string();
        out.push_back(s);
    }
    return out;
}

bool DesktopSessionController::createAndSelectScan(const std::string& scan_name, const std::string& floor_level) {
    if (active_project_id_.empty()) createProject("ScanAR_Project", "", "");
    std::string disp = scan_name.empty() ? "Scan" : scan_name;
    std::string base_sid = sanitizeId(disp, "SCAN") + "_" + timestampStamp();
    std::string sid = base_sid;
    fs::path scans_root = fs::path(projectsRootDir()) / active_project_id_ / "scans";
    fs::path sdir = scans_root / sid;
    std::error_code ec;
    int suffix = 2;
    while (fs::exists(sdir, ec)) {
        sid = base_sid + "_" + std::to_string(suffix++);
        sdir = scans_root / sid;
    }
    fs::create_directories(sdir, ec);
    std::ofstream mf((sdir / "scan_manifest.json").string());
    mf << "{\n  \"id\": \"" << sid << "\",\n  \"name\": \"" << disp
       << "\",\n  \"profile\": \"" << active_universal_profile_id_
       << "\",\n  \"floorLevel\": \"" << (floor_level.empty() ? "Level 01" : floor_level) << "\"\n}\n";
    active_scan_name_ = disp;
    active_scan_floor_level_ = floor_level.empty() ? "Level 01" : floor_level;
    return selectScan(sid);
}

bool DesktopSessionController::selectScan(const std::string& scan_id) {
    if (is_scanning_.load()) stopScanning();
    fs::path sdir = fs::path(projectsRootDir()) / active_project_id_ / "scans" / scan_id;
    if (!fs::exists(sdir)) return false;
    active_scan_id_ = scan_id;
    active_scan_name_ = scan_id;
    active_scan_dir_ = sdir.string();
    current_scan_used_ = scanDirHasExistingData(active_scan_dir_);

    std::lock_guard<std::mutex> lock(state_mutex_);
    agnostic_engine_.reset();
    gnss_processor_.reset();
    synchronizer_.reset();
    pose_graph_.clear();
    sc_db_.clear();
    cached_global_cloud_.clear();
    live_voxel_index_.clear();
    live_voxel_hits_.clear();
    vio_trajectory_.clear();
    using_carina_vio_ = false;
    vio_frames_fused_ = 0;
    has_vio_kf_ = false;
    next_keyframe_id_ = 1;
    total_traveled_dist_m_ = 0.0;
    unclosed_dist_m_ = 0.0;
    has_prev_odom_pos_ = false;
    return true;
}

bool DesktopSessionController::setActiveDeviceProfile(const std::string& profile_id) {
    if (!core::DeviceProfileRegistry::instance().setActiveProfile(profile_id)) return false;
    const auto active = core::DeviceProfileRegistry::instance().activeProfile();
    camera_.setPreferredCameraHint(active.preferred_usb_camera_name.empty() ? "Gemini" : active.preferred_usb_camera_name,
                                   active.default_intrinsics);
    auto ext = core::DeviceProfileRegistry::instance().activeExtrinsics();
    std::lock_guard<std::mutex> lock(state_mutex_);
    calib_profile_ = ext;
    agnostic_engine_.setExtrinsicCalibration(ext);
    synchronizer_.setCalibratedCameraTimeOffset(ext.camera_time_offset_sec);
    return true;
}

void DesktopSessionController::setUniversalSensorProfile(const std::string& universal_profile_id) {
    for (const auto& up : sensors::UniversalRigCatalog::allProfiles()) {
        if (up.profile_id == universal_profile_id) {
            active_universal_profile_id_ = up.profile_id;
            active_universal_profile_name_ = up.display_name;
            // Sync per-sensor toggles to the chosen profile (user can still override any sensor individually!)
            sensor_toggles_.lidar_mode = (up.expected_channels & slam::SENSOR_LIDAR)
                ? SensorSelectionMode::AUTO : SensorSelectionMode::DISABLED_NONE;
            sensor_toggles_.depth_mode = (up.expected_channels & slam::SENSOR_DEPTH_CAMERA)
                ? SensorSelectionMode::AUTO : SensorSelectionMode::DISABLED_NONE;
            if (up.expected_channels & slam::SENSOR_RGB_CAMERA) {
                if (sensor_toggles_.rgb_mode == SensorSelectionMode::DISABLED_NONE) {
                    sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
                }
            } else {
                sensor_toggles_.rgb_mode = SensorSelectionMode::DISABLED_NONE;
            }
            sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
            sensor_toggles_.gnss_mode = up.supports_rtk_gps
                ? SensorSelectionMode::AUTO : SensorSelectionMode::DISABLED_NONE;
            std::lock_guard<std::mutex> lock(state_mutex_);
            agnostic_engine_.setSensorRigConfig(up.rig_config);
            return;
        }
    }
}

void DesktopSessionController::selectCameraOverride(const std::string& exact_name) {
    if (exact_name.empty()) {
        setRgbSelection(SensorSelectionMode::AUTO, "");
    } else {
        setRgbSelection(SensorSelectionMode::ENABLED_SPECIFIC, exact_name);
    }
}

void DesktopSessionController::setRgbSelection(SensorSelectionMode mode, const std::string& exact_name) {
    sensor_toggles_.rgb_mode = mode;
    sensor_toggles_.rgb_device_name = (mode == SensorSelectionMode::ENABLED_SPECIFIC) ? exact_name : "";
    camera_.setExactCameraNameOverride(sensor_toggles_.rgb_device_name);
}

void DesktopSessionController::setDepthSelection(SensorSelectionMode mode, const std::string& depth_id) {
    sensor_toggles_.depth_mode = mode;
    sensor_toggles_.depth_source_id = (mode == SensorSelectionMode::ENABLED_SPECIFIC) ? depth_id : "";
    sensor_toggles_.enabled_depth_ids.clear();
    if (mode == SensorSelectionMode::ENABLED_SPECIFIC && !depth_id.empty()) {
        sensor_toggles_.enabled_depth_ids.push_back(depth_id);
    }
}

void DesktopSessionController::setImuSelection(SensorSelectionMode mode, const std::string& imu_id) {
    sensor_toggles_.imu_mode = mode;
    sensor_toggles_.imu_source_id = (mode == SensorSelectionMode::ENABLED_SPECIFIC) ? imu_id : "";
    sensor_toggles_.enabled_imu_ids.clear();
    if (mode == SensorSelectionMode::ENABLED_SPECIFIC && !imu_id.empty()) {
        sensor_toggles_.enabled_imu_ids.push_back(imu_id);
    }
}

bool DesktopSessionController::isCameraSelected(const std::string& cam_name) const {
    if (sensor_toggles_.rgb_mode == SensorSelectionMode::DISABLED_NONE) return false;
    if (sensor_toggles_.rgb_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
        sensor_toggles_.rgb_device_name == cam_name) {
        return true;
    }
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    for (const auto& c : extra_camera_configs_) {
        if (c.enabled && c.camera_name == cam_name) return true;
    }
    return false;
}

void DesktopSessionController::setCameraSelected(const std::string& cam_name, bool enabled) {
    if (cam_name.empty()) return;
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (enabled) {
        if (sensor_toggles_.rgb_mode != SensorSelectionMode::ENABLED_SPECIFIC ||
            sensor_toggles_.rgb_device_name.empty()) {
            sensor_toggles_.rgb_mode = SensorSelectionMode::ENABLED_SPECIFIC;
            sensor_toggles_.rgb_device_name = cam_name;
            camera_.setExactCameraNameOverride(cam_name);
        } else if (sensor_toggles_.rgb_device_name != cam_name) {
            bool found = false;
            for (auto& c : extra_camera_configs_) {
                if (c.camera_name == cam_name) { c.enabled = true; found = true; break; }
            }
            if (!found) {
                ExtraCameraSourceConfig cfg;
                cfg.id = "cam_" + std::to_string(extra_camera_configs_.size() + 2);
                cfg.enabled = true;
                cfg.camera_name = cam_name;
                extra_camera_configs_.push_back(cfg);
            }
        }
    } else {
        // Remove from extras if present
        extra_camera_configs_.erase(
            std::remove_if(extra_camera_configs_.begin(), extra_camera_configs_.end(),
                           [&](const ExtraCameraSourceConfig& c) { return c.camera_name == cam_name; }),
            extra_camera_configs_.end());
        if (sensor_toggles_.rgb_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
            sensor_toggles_.rgb_device_name == cam_name) {
            if (!extra_camera_configs_.empty()) {
                sensor_toggles_.rgb_device_name = extra_camera_configs_.front().camera_name;
                camera_.setExactCameraNameOverride(sensor_toggles_.rgb_device_name);
                extra_camera_configs_.erase(extra_camera_configs_.begin());
            } else {
                sensor_toggles_.rgb_mode = SensorSelectionMode::DISABLED_NONE;
                sensor_toggles_.rgb_device_name.clear();
                camera_.setExactCameraNameOverride("");
            }
        }
    }
}

bool DesktopSessionController::isDepthSourceSelected(const std::string& depth_id) const {
    if (sensor_toggles_.depth_mode != SensorSelectionMode::ENABLED_SPECIFIC) return false;
    return isDepthIdAllowed(depth_id);
}

void DesktopSessionController::setDepthSourceSelected(const std::string& depth_id, bool enabled) {
    auto& ids = sensor_toggles_.enabled_depth_ids;
    if (sensor_toggles_.depth_mode != SensorSelectionMode::ENABLED_SPECIFIC) {
        ids.clear();
    }
    auto it = std::find(ids.begin(), ids.end(), depth_id);
    if (enabled) {
        if (it == ids.end()) ids.push_back(depth_id);
        sensor_toggles_.depth_mode = SensorSelectionMode::ENABLED_SPECIFIC;
        sensor_toggles_.depth_source_id = ids.front();
    } else {
        if (it != ids.end()) ids.erase(it);
        if (ids.empty()) {
            sensor_toggles_.depth_mode = SensorSelectionMode::DISABLED_NONE;
            sensor_toggles_.depth_source_id.clear();
        } else {
            sensor_toggles_.depth_mode = SensorSelectionMode::ENABLED_SPECIFIC;
            sensor_toggles_.depth_source_id = ids.front();
        }
    }
}

bool DesktopSessionController::isImuSourceSelected(const std::string& imu_id) const {
    if (sensor_toggles_.imu_mode != SensorSelectionMode::ENABLED_SPECIFIC) return false;
    return isImuIdAllowed(imu_id);
}

void DesktopSessionController::setImuSourceSelected(const std::string& imu_id, bool enabled) {
    auto& ids = sensor_toggles_.enabled_imu_ids;
    if (sensor_toggles_.imu_mode != SensorSelectionMode::ENABLED_SPECIFIC) {
        ids.clear();
    }
    auto it = std::find(ids.begin(), ids.end(), imu_id);
    if (enabled) {
        if (it == ids.end()) ids.push_back(imu_id);
        sensor_toggles_.imu_mode = SensorSelectionMode::ENABLED_SPECIFIC;
        sensor_toggles_.imu_source_id = ids.front();
    } else {
        if (it != ids.end()) ids.erase(it);
        if (ids.empty()) {
            sensor_toggles_.imu_mode = SensorSelectionMode::DISABLED_NONE;
            sensor_toggles_.imu_source_id.clear();
        } else {
            sensor_toggles_.imu_mode = SensorSelectionMode::ENABLED_SPECIFIC;
            sensor_toggles_.imu_source_id = ids.front();
        }
    }
}

uint64_t DesktopSessionController::extraLidarFrameCount(const std::string& lidar_id) const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    auto it = extra_lidar_runtime_.find(lidar_id);
    return (it != extra_lidar_runtime_.end()) ? it->second.frame_count : 0;
}

std::string DesktopSessionController::activePrimaryLidarLabel() const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (!promoted_primary_lidar_id_.empty()) {
        return promoted_primary_lidar_id_ + " (Promoted Primary)";
    }
    return "lidar_1 (Primary " + net_config_.sensor_ip + ")";
}

std::vector<std::string> DesktopSessionController::availableCameraNames() const {
    std::lock_guard<std::mutex> lk(device_cache_mutex_);
    return cached_camera_names_;
}

std::vector<DetectedDepthInfo> DesktopSessionController::availableDepthSources() const {
    std::lock_guard<std::mutex> lk(device_cache_mutex_);
    return cached_depth_sources_;
}

std::vector<DetectedImuInfo> DesktopSessionController::availableImuSources() const {
    std::lock_guard<std::mutex> lk(device_cache_mutex_);
    return cached_imu_sources_;
}

std::string DesktopSessionController::depthStatusSummary() const {
    if (sensor_toggles_.depth_mode == SensorSelectionMode::DISABLED_NONE) return "OFF (None)";
    if (sensor_toggles_.depth_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
        sensor_toggles_.depth_source_id == "viture_carina_stereo_depth") {
        if (host_imu_.isStereoDepthActive() || host_imu_.depthFramesDelivered() > 0) {
            return "MANUAL -> " + host_imu_.depthStatusSummary();
        }
        return "MANUAL -> VITURE Stereo 136mm (Monochrome Pair -> Central RGB)";
    }
    if (depth_capture_.framesDelivered() > 0 || depth_capture_.isRunning()) {
        return depth_capture_.statusSummary();
    }
    if (host_imu_.isStereoDepthActive() || host_imu_.depthFramesDelivered() > 0) {
        return host_imu_.depthStatusSummary();
    }
    if (host_imu_.hasVitureStereoDepth()) {
        return "READY: VITURE Stereo 136mm (Monochrome Pair -> Central RGB)";
    }
    return depth_capture_.statusSummary();
}

std::string DesktopSessionController::primaryGeometryStatusSummary() const {
    switch (sensor_toggles_.primary_geometry) {
        case PrimaryGeometrySensorMode::FORCE_LIDAR:     return "MANUAL -> LiDAR";
        case PrimaryGeometrySensorMode::FORCE_DEPTH:     return "MANUAL -> Depth Camera";
        case PrimaryGeometrySensorMode::FORCE_MONOCULAR: return "MANUAL -> Monocular RGB";
        case PrimaryGeometrySensorMode::AUTO_BEST:
        default: {
            if (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE &&
                (steadyNowSec() - last_lidar_arrival_sec_) <= 0.5) {
                return "AUTO -> LiDAR (LiDAR > Depth > Mono)";
            }
            if (sensor_toggles_.depth_mode != SensorSelectionMode::DISABLED_NONE &&
                (depth_capture_.isRunning() || host_imu_.isStereoDepthActive() || host_imu_.depthFramesDelivered() > 0)) {
                return "AUTO -> Depth (LiDAR > Depth > Mono)";
            }
            if (sensor_toggles_.rgb_mode != SensorSelectionMode::DISABLED_NONE && camera_.isRunning()) {
                return "AUTO -> Monocular (LiDAR > Depth > Mono)";
            }
            return "AUTO (LiDAR > Depth > Mono)";
        }
    }
}

std::string DesktopSessionController::imuStatusSummary() const {
    if (sensor_toggles_.imu_mode == SensorSelectionMode::DISABLED_NONE) return "OFF (None)";
    if (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC) {
        if (sensor_toggles_.imu_source_id == "inertial_sense_imu") {
            return inertial_sense_.isStreamingLive()
                ? ("MANUAL -> " + inertial_sense_.statusSummary())
                : "MANUAL -> Waiting for uINS-3 / IMX-5 Serial";
        }
        if (sensor_toggles_.imu_source_id == "airy_imu") {
            return (udp_receiver_ && udp_receiver_->getPacketStats().imu_packets_valid > 0)
                ? "MANUAL -> Airy 200Hz IMU" : "MANUAL -> Waiting for Airy IMU";
        }
        return host_imu_.isRunning() ? ("MANUAL -> " + host_imu_.statusSummary()) : ("MANUAL -> " + sensor_toggles_.imu_source_id);
    }
    // AUTO (Best) priority readout: Inertial Sense (120) > Airy (100) > VITURE (90) > Orbbec 336L (85) > Host (65)
    if (inertial_sense_.isStreamingLive()) {
        return "AUTO -> Inertial Sense uINS-3/IMX-5 (Prio 120)";
    }
    if (udp_receiver_ && udp_receiver_->getPacketStats().imu_packets_valid > 0 &&
        sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE) {
        return "AUTO -> Airy 200Hz IMU (Prio 100)";
    }
    if (host_imu_.isRunning() && host_imu_.samplesDelivered() > 0) {
        const std::string hs = host_imu_.statusSummary();
        const int prio = (hs.find("VITURE") != std::string::npos) ? 90 : 85;
        return "AUTO -> " + hs + " (Prio " + std::to_string(prio) + ")";
    }
    return "AUTO (uINS-3/IMX-5 > Airy > VITURE > 336L > Host)";
}

slam::AgnosticSlamStatus DesktopSessionController::currentAgnosticStatus() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (using_carina_vio_) {
        slam::AgnosticSlamStatus st;
        st.active_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
        st.mode_summary = "Carina 6-DoF VIO + Stereo Depth + Central RGB";
        st.frames_processed = vio_frames_fused_;
        st.depth_frames_fused = vio_frames_fused_;
        st.active_depth_count = 1;
        st.active_camera_count = 1;
        return st;
    }
    return cached_agnostic_status_;
}

bool DesktopSessionController::injectNmeaGnssSentence(const std::string& nmea_gga) {
    return injectNmeaGnssSentenceForSource("primary_gnss", "primary", nmea_gga);
}

bool DesktopSessionController::injectNmeaGnssSentenceForSource(const std::string& source_id,
                                                               const std::string& parent_rig_id,
                                                               const std::string& sentence) {
    if (sensor_toggles_.gnss_mode == SensorSelectionMode::DISABLED_NONE) return false;
    const std::string src = source_id.empty() ? std::string("primary_gnss") : source_id;
    double hdg_deg = 0.0;
    if (sensors::GnssRtkProcessor::parseNmeaHdt(sentence, hdg_deg)) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_hdt_heading_by_source_[src] = hdg_deg;
        auto it = pending_gnss_by_source_.find(src);
        if (it != pending_gnss_by_source_.end()) {
            it->second.heading_deg = hdg_deg;
            it->second.has_dual_antenna_heading = true;
        }
        return true;
    }
    sensors::GnssRtkMeasurement fix;
    if (!gnss_processor_.parseNmeaGga(sentence, steadyNowSec(), fix)) return false;
    fix.source_id = src;
    fix.parent_rig_id = parent_rig_id.empty() ? std::string("primary") : parent_rig_id;
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto hit = latest_hdt_heading_by_source_.find(src);
    if (hit != latest_hdt_heading_by_source_.end()) {
        fix.heading_deg = hit->second;
        fix.has_dual_antenna_heading = true;
    }
    pending_gnss_fix_ = fix;
    pending_gnss_by_source_[src] = fix;
    return true;
}

std::string DesktopSessionController::activeDeviceProfileDisplayName() const {
    return core::DeviceProfileRegistry::instance().activeProfile().display_name;
}

std::string DesktopSessionController::activeDeviceProfileId() const {
    return core::DeviceProfileRegistry::instance().activeProfile().profile_id;
}

sensors::AiryNetworkConfig DesktopSessionController::currentNetworkConfig() const { return net_config_; }
void DesktopSessionController::updateNetworkConfig(const sensors::AiryNetworkConfig& cfg) {
    net_config_ = cfg;
    if (discovery_) discovery_->setConfig(cfg);
    if (udp_receiver_) udp_receiver_->updateConfig(cfg);
}
sensors::AiryDiscoveryReport DesktopSessionController::runAiryDiagnostics() { return discovery_->runDiagnostics(200, 200); }
sensors::AiryPacketStats DesktopSessionController::currentPacketStats() const { return udp_receiver_->getPacketStats(); }
sync::SyncDiagnostics DesktopSessionController::currentSyncDiagnostics() const { return synchronizer_.getDiagnostics(); }

std::string DesktopSessionController::setAiryEnvironmentMode(sensors::AiryEnvironmentMode mode) {
    std::string status = "Airy receiver unavailable";
    if (udp_receiver_) {
        udp_receiver_->applyEnvironmentMode(mode, status);
    }
    return status;
}

sensors::AiryEnvironmentMode DesktopSessionController::airyEnvironmentMode() const {
    return udp_receiver_ ? udp_receiver_->environmentMode() : sensors::AiryEnvironmentMode::INDOOR_SURVEY;
}

std::string DesktopSessionController::liveAiryModeSummary() const {
    return udp_receiver_ ? udp_receiver_->liveAiryModeSummary() : "Indoor/Survey";
}

licensing::SensorOrigin DesktopSessionController::classifyCameraOrigin(const std::string& cam_name) {
    std::string lo = cam_name;
    std::transform(lo.begin(), lo.end(), lo.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lo.find("surface camera") != std::string::npos ||
        lo.find("integrated") != std::string::npos ||
        lo.find("built-in") != std::string::npos ||
        lo.find("facetime") != std::string::npos ||
        lo.find("truevision") != std::string::npos ||
        lo.find("easycamera") != std::string::npos ||
        lo.find("user facing") != std::string::npos ||
        lo.find("internal") != std::string::npos) {
        return licensing::SensorOrigin::NATIVE;
    }
    if (lo.find("orbbec") != std::string::npos ||
        lo.find("gemini") != std::string::npos ||
        lo.find("336") != std::string::npos ||
        lo.find("scanar") != std::string::npos ||
        lo.find("shutter") != std::string::npos ||
        lo.find("fisheye") != std::string::npos) {
        return licensing::SensorOrigin::EXTERNAL_AV;
    }
    return licensing::SensorOrigin::EXTERNAL_THIRD_PARTY;
}

std::string DesktopSessionController::lastLicenseNotice() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return last_license_notice_;
}

bool DesktopSessionController::activateLicenseKey(const std::string& key,
                                                  const std::string& email,
                                                  const std::string& provider,
                                                  std::string& out_msg) {
    bool ok = licensing::LicenseManager::instance().activateProductKey(key, email, provider, out_msg);
    if (ok) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_license_notice_.clear();
    }
    return ok;
}

void DesktopSessionController::signOutLicense() {
    licensing::LicenseManager::instance().signOutToFree();
}

std::string DesktopSessionController::exportDiagnosticReport() const {
    fs::path out_path = fs::path(projectsRootDir()) / "av_scan_diagnostics.txt";
    std::ofstream out(out_path.string(), std::ios::trunc);
    if (!out.is_open()) return "";
    auto pkt = currentPacketStats();
    out << "AV Scan Diagnostic Report (User-Consented)\n"
        << "App Version: 1.0.0 (Desktop)\n"
        << "Host Device ID: " << licensing::LicenseManager::instance().hostDeviceId() << "\n"
        << "License: " << licenseStatusSummary() << "\n"
        << "Active Rig: " << activeDeviceProfileDisplayName() << "\n"
        << "Airy Mode: " << liveAiryModeSummary() << "\n"
        << "Airy Packets: MSOP=" << pkt.msop_packets_valid
        << " DIFOP=" << pkt.difop_packets_valid
        << " IMU=" << pkt.imu_packets_valid << "\n"
        << "Camera: " << cameraStatusSummary() << " (" << cameraMeasuredFps() << " FPS)\n"
        << "Depth: " << depthStatusSummary() << "\n"
        << "IMU: " << imuStatusSummary() << "\n";
    for (const auto& d : detectedHardwareDevices()) {
        out << "  HW: [" << sensors::HardwareRegistry::busToString(d.fingerprint.bus) << "] "
            << d.fingerprint.friendly_name << " (" << d.fingerprint.vid_pid << ") -> "
            << d.status_message << "\n";
    }
    return out_path.string();
}

bool DesktopSessionController::mergeOverlappingScansInDirectory(const std::string& scans_parent_dir,
                                                                const std::string& out_merged_ply,
                                                                std::string& out_summary) {
    if (scans_parent_dir.empty() || !fs::exists(scans_parent_dir)) {
        out_summary = "Scans directory not found: " + scans_parent_dir;
        return false;
    }

    // Collect scan clouds (cache/lod0.bin or lod0.bin) sorted by directory name
    std::vector<std::pair<std::string, std::vector<core::LidarPointXYZIRT>>> clouds;
    std::error_code ec;
    std::vector<fs::path> subdirs;
    for (const auto& entry : fs::directory_iterator(scans_parent_dir, ec)) {
        if (entry.is_directory()) subdirs.push_back(entry.path());
    }
    std::sort(subdirs.begin(), subdirs.end());

    for (const auto& sd : subdirs) {
        fs::path lod = sd / "cache" / "lod0.bin";
        if (!fs::exists(lod)) lod = sd / "lod0.bin";
        if (!fs::exists(lod)) continue;
        std::vector<core::LidarPointXYZIRT> pts;
        if (export_bundle::AvSpatialBundleExporter::readLod0Bin(lod.string(), pts) && pts.size() >= 500) {
            clouds.emplace_back(sd.filename().string(), std::move(pts));
        }
    }

    if (clouds.size() < 2) {
        out_summary = "Need at least 2 scans with lod0.bin in " + scans_parent_dir +
                      " (found " + std::to_string(clouds.size()) + ").";
        return false;
    }

    std::vector<core::LidarPointXYZIRT> merged = clouds[0].second;
    size_t aligned_count = 1;
    double rmse_sum = 0.0;

    for (size_t i = 1; i < clouds.size(); ++i) {
        // 12-yaw 360-deg coarse-to-fine GICP alignment against accumulated merged cloud
        backend::GicpVerificationResult best{};
        best.fitness_rmse_m = 1e9;
        for (int yaw_idx = 0; yaw_idx < 12; ++yaw_idx) {
            double yaw = static_cast<double>(yaw_idx) * (30.0 * math::kDegToRad);
            math::SE3d guess(math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw)), math::Vec3d(0.0, 0.0, 0.0));
            auto ver = gicp_verifier_.verifyLoopConstraint(clouds[i].second, merged, guess);
            if (ver.verified && ver.fitness_rmse_m < best.fitness_rmse_m) {
                best = ver;
            }
        }
        math::SE3d T = best.verified ? best.T_target_source : math::SE3d::Identity();
        if (best.verified) {
            ++aligned_count;
            rmse_sum += best.fitness_rmse_m;
        }
        merged.reserve(merged.size() + clouds[i].second.size());
        for (auto p : clouds[i].second) {
            math::Vec3d pw = T * math::Vec3d(p.x, p.y, p.z);
            p.x = pw.x; p.y = pw.y; p.z = pw.z;
            merged.push_back(p);
        }
    }

    bool ok = exporters::PointCloudExporter::exportToPly(out_merged_ply, merged, true);
    double mean_rmse_mm = (aligned_count > 1) ? (rmse_sum / static_cast<double>(aligned_count - 1) * 1000.0) : 0.0;
    char buf[256]{};
    std::snprintf(buf, sizeof(buf), "Merged %zu/%zu scans (%zu pts, avg GICP RMSE %.1f mm) -> %s",
                  aligned_count, clouds.size(), merged.size(), mean_rmse_mm, out_merged_ply.c_str());
    out_summary = buf;
    return ok;
}

bool DesktopSessionController::startScanning() {
    if (is_scanning_.load()) return true;

    // Always allocate a fresh unique scan folder if the current folder already has data
    // so consecutive scans (Airy, 336L, Webcam, Airy+Webcam, Airy+336L) never overwrite each other.
    if (active_scan_dir_.empty() || current_scan_used_ || scanDirHasExistingData(active_scan_dir_)) {
        createAndSelectScan(autoScanLabelForActiveProfile(), active_scan_floor_level_);
    }
    project_store_.initializeProject(active_scan_dir_, active_project_id_, active_scan_name_);
    current_scan_used_ = true;

    const auto ent = licensing::LicenseManager::instance().currentEntitlements();
    const bool allow_ext = ent.external_sensors;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_license_notice_.clear();
    }

    bool primary_lidar_on = (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE) &&
                            (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_DEPTH) &&
                            (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_MONOCULAR);
    bool any_extra_lidar_on = false;
    bool any_extra_sharing_primary_port = false;
    std::vector<std::string> reserved_sec_ips;
    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        for (const auto& cfg : extra_lidar_configs_) {
            if (!cfg.enabled) continue;
            if (sensor_toggles_.primary_geometry == PrimaryGeometrySensorMode::FORCE_DEPTH ||
                sensor_toggles_.primary_geometry == PrimaryGeometrySensorMode::FORCE_MONOCULAR) {
                continue;
            }
            any_extra_lidar_on = true;
            if (!cfg.sensor_ip.empty()) reserved_sec_ips.push_back(cfg.sensor_ip);
            if (cfg.msop_port == net_config_.msop_port ||
                cfg.difop_port == net_config_.difop_port ||
                cfg.imu_port == net_config_.imu_port) {
                any_extra_sharing_primary_port = true;
            }
        }
    }
    bool use_lidar = primary_lidar_on || any_extra_lidar_on;
    bool use_rgb   = (sensor_toggles_.rgb_mode != SensorSelectionMode::DISABLED_NONE);
    bool use_depth = (sensor_toggles_.depth_mode != SensorSelectionMode::DISABLED_NONE) &&
                     (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_MONOCULAR);

    // Enforce commercial entitlement boundary: Free tier allows ALL native/built-in sensors,
    // while external sensors (Airy, 336L, VITURE, external USB webcams, RTK) require a paid or comp license.
    if (!allow_ext) {
        if (use_lidar) {
            auto chk = licensing::LicenseManager::instance().checkSensorEntitlement(
                licensing::SensorOrigin::EXTERNAL_AV, "RoboSense Airy LiDAR");
            use_lidar = false;
            primary_lidar_on = false;
            any_extra_lidar_on = false;
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_license_notice_ = chk.upgrade_prompt;
        }
        if (use_depth) {
            auto chk = licensing::LicenseManager::instance().checkSensorEntitlement(
                licensing::SensorOrigin::EXTERNAL_AV, "External Depth / Stereo Sensor");
            use_depth = false;
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (last_license_notice_.empty()) last_license_notice_ = chk.upgrade_prompt;
        }
        if (use_rgb) {
            std::string cur_cam = camera_.exactCameraNameOverride();
            auto cams = availableCameraNames();
            if (cur_cam.empty() && !cams.empty()) cur_cam = cams.front();
            if (!cur_cam.empty() && classifyCameraOrigin(cur_cam) != licensing::SensorOrigin::NATIVE) {
                // Fall back to any native built-in webcam if present; otherwise block external USB camera
                std::string native_cam;
                for (const auto& c : cams) {
                    if (classifyCameraOrigin(c) == licensing::SensorOrigin::NATIVE) {
                        native_cam = c;
                        break;
                    }
                }
                if (!native_cam.empty()) {
                    camera_.setExactCameraNameOverride(native_cam);
                } else {
                    auto chk = licensing::LicenseManager::instance().checkSensorEntitlement(
                        classifyCameraOrigin(cur_cam), cur_cam);
                    use_rgb = false;
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (last_license_notice_.empty()) last_license_notice_ = chk.upgrade_prompt;
                }
            }
        }
    }

    const bool want_orbbec_depth =
        allow_ext && use_depth && isDepthIdAllowed("orbbec_336l_depth");
    const bool force_viture_depth =
        allow_ext && use_depth && (sensor_toggles_.depth_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
                      isDepthIdAllowed("viture_carina_stereo_depth") && !want_orbbec_depth);
    const bool use_viture_stereo =
        allow_ext && use_depth && (isDepthIdAllowed("viture_carina_stereo_depth") &&
                      (sensor_toggles_.depth_mode == SensorSelectionMode::ENABLED_SPECIFIC ||
                       host_imu_.hasVitureStereoDepth()));
    const bool use_inertial_sense = allow_ext && ((sensor_toggles_.imu_mode == SensorSelectionMode::AUTO) ||
                                    (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
                                     isImuIdAllowed("inertial_sense_imu")) ||
                                    (sensor_toggles_.gnss_mode != SensorSelectionMode::DISABLED_NONE));
    const bool use_host_imu = (sensor_toggles_.imu_mode == SensorSelectionMode::AUTO) ||
                              (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC &&
                               (isImuIdAllowed("viture_xr_imu") || isImuIdAllowed("orbbec_336l_imu") ||
                                isImuIdAllowed("host_sensor_imu") || isImuIdAllowed("linux_iio_imu"))) ||
                              use_viture_stereo;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        agnostic_engine_.reset();
        cached_agnostic_status_ = slam::AgnosticSlamStatus{};
        cached_trajectory_.clear();
        cached_avslam_stats_ = slam::AvSlamRuntimeStats{};
        cached_lidar_ext_statuses_.clear();
        saved_mono_keyframes_.clear();
        saved_mono_scan_was_camera_only_ = true;
        gnss_processor_.reset();
        pending_gnss_fix_.reset();
        pending_gnss_by_source_.clear();
        latest_hdt_heading_by_source_.clear();
        synchronizer_.reset();
        pose_graph_.clear();
        sc_db_.clear();
        sweep_accumulator_.reset(0.005, 350000);
        last_global_refinement_report_ = backend::GlobalRefinementReport{};
        cached_global_cloud_.clear();
        live_preview_cloud_.clear();
        live_voxel_index_.clear();
        live_voxel_hits_.clear();
        keyframe_traveled_dist_.clear();
        next_keyframe_id_ = 1;
        total_traveled_dist_m_ = 0.0;
        unclosed_dist_m_ = 0.0;
        last_loop_kf_id_ = 0;
        has_prev_odom_pos_ = false;
        universal_seq_id_ = 0;
        applied_depth_rig_fallback_ = false;
        last_depth_arrival_sec_ = 0.0;
        vio_trajectory_.clear();
        using_carina_vio_ = false;
        vio_frames_fused_ = 0;
        last_vio_kf_pose_ = math::SE3d::Identity();
        has_vio_kf_ = false;
        scan_start_sec_ = steadyNowSec();
        // Give LiDAR a 2.5s startup window so Depth/Mono fallback never fires before first UDP sweep!
        last_lidar_arrival_sec_ = use_lidar ? steadyNowSec() : 0.0;
        if (use_lidar) {
            if (factory_calib_.valid) {
                agnostic_engine_.coreEngine().setFactoryCalibration(factory_calib_);
            }
            agnostic_engine_.setExtrinsicCalibration(calib_profile_);
        } else {
            // CRITICAL: Never apply Airy's 90-deg T_imu_lidar tilt to 336L / VITURE Depth or Webcam!
            // When using VITURE RGB-aligned stereo depth, apply the measured -14.93 deg pitch between
            // the Central RGB optical axis and the Carina IMU brow bar so gravity aligns horizontally.
            auto rgbd_rig = sensors::GenericSensorRigConfig::presetAppleArkitDepth();
            if (use_viture_stereo &&
                (active_universal_profile_id_ == "viture_luma_ultra_xr" || force_viture_depth ||
                 sensor_toggles_.depth_source_id != "orbbec_336l_depth")) {
                rgbd_rig.T_imu_lidar = math::SE3d(
                    math::SO3d::exp(math::Vec3d(0.0, -14.93 * math::kDegToRad, 0.0)),
                    math::Vec3d(0.0, 0.0, 0.0));
            } else {
                rgbd_rig.T_imu_lidar = math::SE3d::Identity();
            }
            agnostic_engine_.setSensorRigConfig(rgbd_rig);
            // Depth frames are ALREADY colorized 1:1 with RGB inside LidarAnchoredDepthAligner::backProjectToPointCloud!
            // Disable Airy-LiDAR re-projection colorization so ScanAR V4's 45-deg Airy T_cam_lidar NEVER overwrites RGB-D colors!
            auto depth_ext = calib_profile_;
            depth_ext.verified = false;
            agnostic_engine_.setExtrinsicCalibration(depth_ext);
            applied_depth_rig_fallback_ = true;
        }
        agnostic_engine_.coreEngine().setVisualFusionEnabled(false);
        synchronizer_.setCalibratedCameraTimeOffset(calib_profile_.camera_time_offset_sec);
    }
    {
        std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
        standalone_rgb_queue_.clear();
        standalone_rgb_history_.clear();
        latest_standalone_rgb_.reset();
        standalone_depth_queue_.clear();
        vio_depth_queue_.clear();
        standalone_imu_queue_.clear();
    }

    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        primary_lidar_enabled_run_ = primary_lidar_on;
        last_primary_lidar_arrival_sec_ = 0.0;
        promoted_primary_lidar_id_.clear();
        extra_lidar_runtime_.clear();
        extra_lidar_latest_.clear();
    }

    if (primary_lidar_on || (allow_ext && (any_extra_sharing_primary_port || any_extra_lidar_on))) {
        // Keep primary UDP receiver active when any LiDAR is on so even an extra Airy whose MSOP/DIFOP
        // moved to 6700/7789 but whose IMU stayed on default port 6688 is automatically demuxed by IP!
        udp_receiver_->setExpectedPrimaryIp(
            primary_lidar_on ? net_config_.sensor_ip : std::string("__PRIMARY_DISABLED__"),
            !primary_lidar_on);
        udp_receiver_->setSecondaryReservedIps(reserved_sec_ips);
        if (primary_lidar_on) {
            fs::path raw_path = fs::path(active_scan_dir_) / (active_scan_id_ + "_raw.avraw");
            udp_receiver_->startRawRecording(raw_path.string());
        }
        udp_receiver_->start();
    }
    bool has_extra_cams_enabled = false;
    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        for (const auto& c : extra_camera_configs_) {
            if (c.enabled && !c.camera_name.empty()) { has_extra_cams_enabled = true; break; }
        }
    }
    if (use_rgb) {
        camera_.start(has_extra_cams_enabled ? 15 : 30);
    }
    if (want_orbbec_depth) {
        depth_capture_.start();
    }
    if (use_inertial_sense) {
        inertial_sense_.start();
    }
    // Built-in IMU Coupling Policy: when Airy LiDAR (with built-in 200Hz IMU) is active, disable 336L IMU!
    if (use_host_imu && (!(primary_lidar_on || any_extra_lidar_on) || use_viture_stereo)) {
        std::string imu_pref;
        if (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC) {
            if (isImuIdAllowed("viture_xr_imu")) imu_pref = "viture_xr_imu";
            else if (isImuIdAllowed("orbbec_336l_imu")) imu_pref = "orbbec_336l_imu";
            else if (isImuIdAllowed("host_sensor_imu")) imu_pref = "host_sensor_imu";
            else if (isImuIdAllowed("linux_iio_imu")) imu_pref = "linux_iio_imu";
            else if (use_viture_stereo) imu_pref = "viture_xr_imu";
        } else if (use_viture_stereo) {
            imu_pref = "viture_xr_imu";
        }
        host_imu_.start(imu_pref);
    }

    // Start ALL enabled auxiliary LiDARs (works EVEN WHEN Primary LiDAR is OFF -> LiDAR #2 standalone!)
    // and auxiliary RGB cameras (Multi-Camera 360 colorization).
    // CRITICAL: NEVER hold multi_sensor_mutex_ while starting/stopping/destroying cameras or receivers,
    // because their callbacks lock multi_sensor_mutex_ (holding it during stop/join causes an AB-BA GUI deadlock!).
    {
        std::vector<std::unique_ptr<sensors::AiryUdpReceiver>> old_lidars;
        std::vector<std::unique_ptr<DesktopCameraCapture>> old_cams;
        std::vector<std::unique_ptr<DesktopInertialSenseCapture>> old_gnss;
        std::vector<std::unique_ptr<sensors::NetworkInertialSenseReceiver>> old_net_gnss;
        decltype(extra_lidar_configs_) lidar_cfgs_copy;
        decltype(extra_camera_configs_) cam_cfgs_copy;
        decltype(extra_gnss_configs_) gnss_cfgs_copy;
        {
            std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
            old_lidars.swap(extra_lidar_receivers_);
            old_cams.swap(extra_camera_captures_);
            old_gnss.swap(extra_gnss_captures_);
            old_net_gnss.swap(extra_net_gnss_receivers_);
            extra_camera_latest_.clear();
            extra_imu_buffers_.clear();
            lidar_cfgs_copy = extra_lidar_configs_;
            cam_cfgs_copy = extra_camera_configs_;
            gnss_cfgs_copy = extra_gnss_configs_;
        }
        for (auto& rx : old_lidars) { if (rx) rx->stop(); }
        old_lidars.clear();
        for (auto& cam : old_cams) {
            if (!cam) continue;
            cam->setFrameCallback(nullptr);
            cam->stop();
            if (!cam->hasWorkerExited()) {
                std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
                retired_wedged_cameras_.push_back(std::move(cam));
            }
        }
        old_cams.clear();
        {
            std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
            retired_wedged_cameras_.erase(
                std::remove_if(retired_wedged_cameras_.begin(), retired_wedged_cameras_.end(),
                               [](const std::unique_ptr<DesktopCameraCapture>& c) { return !c || c->hasWorkerExited(); }),
                retired_wedged_cameras_.end());
        }
        for (auto& grx : old_gnss) { if (grx) grx->stop(); }
        old_gnss.clear();
        for (auto& nrx : old_net_gnss) { if (nrx) nrx->stop(); }
        old_net_gnss.clear();

        auto resolveExtraIdForIp = [this](const std::string& src_ip) -> std::string {
            for (const auto& cfg : extra_lidar_configs_) {
                if (cfg.enabled && !cfg.sensor_ip.empty() && cfg.sensor_ip == src_ip) {
                    return cfg.id;
                }
            }
            for (const auto& cfg : extra_lidar_configs_) {
                if (cfg.enabled && cfg.sensor_ip.empty() && cfg.msop_port == net_config_.msop_port) {
                    return cfg.id;
                }
            }
            if (!primary_lidar_enabled_run_) {
                for (const auto& cfg : extra_lidar_configs_) {
                    if (cfg.enabled) return cfg.id;
                }
            }
            return std::string("auto_") + src_ip;
        };

        // Demux any additional Airy sensors sending on the primary UDP port (e.g. 6699) from distinct IPs
        udp_receiver_->setSecondaryFrameCallback([this, resolveExtraIdForIp](const std::string& src_ip, const core::LidarFrame& f) {
            std::string lid_id;
            {
                std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
                lid_id = resolveExtraIdForIp(src_ip);
            }
            handleExtraLidarFrame(lid_id, f);
        });
        udp_receiver_->setSecondaryImuCallback([this, resolveExtraIdForIp](const std::string& src_ip, const core::ImuMeasurement& imu) {
            std::string lid_id;
            {
                std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
                lid_id = resolveExtraIdForIp(src_ip);
            }
            handleExtraLidarImu(lid_id, imu);
        });
        udp_receiver_->setSecondaryDifopCallback([this, resolveExtraIdForIp](const std::string& src_ip, const core::AiryFactoryCalibration& cal) {
            std::string lid_id;
            {
                std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
                lid_id = resolveExtraIdForIp(src_ip);
            }
            handleExtraLidarDifop(lid_id, cal);
        });

        std::vector<std::unique_ptr<sensors::AiryUdpReceiver>> new_lidars;
        if (allow_ext &&
            sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_DEPTH &&
            sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_MONOCULAR) {
            for (const auto& cfg : lidar_cfgs_copy) {
                if (!cfg.enabled) continue;
                if (cfg.msop_port == net_config_.msop_port) continue;
                sensors::AiryNetworkConfig nc = net_config_;
                nc.sensor_ip = cfg.sensor_ip;
                nc.msop_port = cfg.msop_port;
                nc.difop_port = (cfg.difop_port == net_config_.difop_port) ? 0 : cfg.difop_port;
                nc.imu_port = (cfg.imu_port == net_config_.imu_port) ? 0 : cfg.imu_port;
                auto rx = std::make_unique<sensors::AiryUdpReceiver>(nc);
                rx->setMultiSourceDemuxEnabled(false);
                std::string lid_id = cfg.id;
                rx->setCallbacks(
                    [this, lid_id](const core::LidarFrame& f) { handleExtraLidarFrame(lid_id, f); },
                    [this, lid_id](const core::ImuMeasurement& imu) { handleExtraLidarImu(lid_id, imu); },
                    [this, lid_id](const core::AiryFactoryCalibration& cal) { handleExtraLidarDifop(lid_id, cal); });
                if (!primary_lidar_on && new_lidars.empty()) {
                    fs::path raw_path = fs::path(active_scan_dir_) / (active_scan_id_ + "_" + lid_id + "_raw.avraw");
                    rx->startRawRecording(raw_path.string());
                }
                rx->start();
                new_lidars.push_back(std::move(rx));
            }
        }

        std::vector<std::unique_ptr<DesktopCameraCapture>> new_cams;
        for (const auto& cfg : cam_cfgs_copy) {
            if (!cfg.enabled || cfg.camera_name.empty()) continue;
            // Stagger multi-cam USB opens by 120 ms + cap at 15 FPS MJPG so USB 2.0 hub bandwidth never starves Cam 1!
            std::this_thread::sleep_for(std::chrono::milliseconds(120));
            auto cam = std::make_unique<DesktopCameraCapture>();
            cam->setExactCameraNameOverride(cfg.camera_name);
            std::string cam_id = cfg.id;
            cam->setFrameCallback([this, cam_id](const core::RgbFrame& rgb) {
                std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
                extra_camera_latest_[cam_id] = rgb;
            });
            cam->start(15);
            new_cams.push_back(std::move(cam));
        }

        std::vector<std::unique_ptr<DesktopInertialSenseCapture>> new_gnss;
        std::vector<std::unique_ptr<sensors::NetworkInertialSenseReceiver>> new_net_gnss;
        for (const auto& cfg : gnss_cfgs_copy) {
            if (!cfg.enabled) continue;
            const std::string src_id = cfg.id.empty() ? std::string("rtk_extra") : cfg.id;
            const std::string parent_rig = cfg.parent_rig_id.empty() ? std::string("primary") : cfg.parent_rig_id;
            const bool use_i = cfg.use_for_imu;
            const bool use_r = cfg.use_for_rtk;
            auto onImu = [this, src_id, parent_rig, use_i](const core::ImuMeasurement& imu) {
                if (!use_i || sensor_toggles_.imu_mode == SensorSelectionMode::DISABLED_NONE) return;
                const double now = steadyNowSec();
                const bool rigid_active =
                    (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE &&
                     last_lidar_arrival_sec_ > 0.0 && (now - last_lidar_arrival_sec_) < 2.0) ||
                    (depth_capture_.isRunning() && depth_capture_.framesDelivered() > 0);
                if (!is_terrestrial_active_.load()) {
                    if (!rigid_active) {
                        synchronizer_.pushImu(imu, now);
                        std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
                        standalone_imu_queue_.push_back(imu);
                        while (standalone_imu_queue_.size() > 160) standalone_imu_queue_.pop_front();
                    } else {
                        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
                        auto& slot = extra_imu_buffers_[src_id];
                        slot.first = parent_rig;
                        if (slot.second.size() > 120) slot.second.erase(slot.second.begin(), slot.second.begin() + 60);
                        slot.second.push_back(imu);
                    }
                }
            };
            auto onNmea = [this, src_id, parent_rig, use_r](const std::string& sentence) {
                if (use_r && sensor_toggles_.gnss_mode != SensorSelectionMode::DISABLED_NONE) {
                    injectNmeaGnssSentenceForSource(src_id, parent_rig, sentence);
                }
            };
            if (cfg.udp_port > 0) {
                auto net_rx = std::make_unique<sensors::NetworkInertialSenseReceiver>();
                net_rx->setCallbacks(
                    onImu,
                    onNmea,
                    [this, src_id, parent_rig, use_r](double hdg_deg) {
                        if (!use_r || sensor_toggles_.gnss_mode == SensorSelectionMode::DISABLED_NONE) return;
                        std::lock_guard<std::mutex> lk(state_mutex_);
                        latest_hdt_heading_by_source_[src_id] = hdg_deg;
                        auto it = pending_gnss_by_source_.find(src_id);
                        if (it != pending_gnss_by_source_.end()) {
                            it->second.heading_deg = hdg_deg;
                            it->second.has_dual_antenna_heading = true;
                        }
                    });
                net_rx->start(cfg.udp_port, cfg.tcp_host);
                new_net_gnss.push_back(std::move(net_rx));
            } else if (!cfg.serial_port.empty()) {
                auto rx = std::make_unique<DesktopInertialSenseCapture>();
                rx->setCallbacks(onImu, onNmea);
                rx->start(cfg.serial_port);
                new_gnss.push_back(std::move(rx));
            }
        }
        {
            std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
            extra_lidar_receivers_ = std::move(new_lidars);
            extra_camera_captures_ = std::move(new_cams);
            extra_gnss_captures_ = std::move(new_gnss);
            extra_net_gnss_receivers_ = std::move(new_net_gnss);
        }
    }

    is_scanning_.store(true);
    worker_running_.store(true);
    slam_thread_ = std::thread(&DesktopSessionController::slamWorkerLoop, this);
    return true;
}

void DesktopSessionController::stopScanning() {
    is_scanning_.store(false);
    if (worker_running_.exchange(false)) {
        if (slam_thread_.joinable()) slam_thread_.join();
    }
    camera_.stop();
    depth_capture_.stop();
    inertial_sense_.stop();
    host_imu_.stop();
    udp_receiver_->stopRawRecording();
    udp_receiver_->stop();
    std::vector<std::unique_ptr<sensors::AiryUdpReceiver>> stop_lidars;
    std::vector<std::unique_ptr<DesktopCameraCapture>> stop_cams;
    std::vector<std::unique_ptr<DesktopInertialSenseCapture>> stop_gnss;
    std::vector<std::unique_ptr<sensors::NetworkInertialSenseReceiver>> stop_net_gnss;
    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        stop_lidars.swap(extra_lidar_receivers_);
        stop_cams.swap(extra_camera_captures_);
        stop_gnss.swap(extra_gnss_captures_);
        stop_net_gnss.swap(extra_net_gnss_receivers_);
        extra_imu_buffers_.clear();
    }
    // Stop and destroy outside multi_sensor_mutex_ so worker callbacks NEVER deadlock on join()!
    for (auto& rx : stop_lidars) { if (rx) rx->stop(); }
    stop_lidars.clear();
    for (auto& cam : stop_cams) {
        if (!cam) continue;
        cam->setFrameCallback(nullptr);
        cam->stop();
        if (!cam->hasWorkerExited()) {
            std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
            retired_wedged_cameras_.push_back(std::move(cam));
        }
    }
    stop_cams.clear();
    {
        std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
        retired_wedged_cameras_.erase(
            std::remove_if(retired_wedged_cameras_.begin(), retired_wedged_cameras_.end(),
                           [](const std::unique_ptr<DesktopCameraCapture>& c) { return !c || c->hasWorkerExited(); }),
            retired_wedged_cameras_.end());
    }
    for (auto& grx : stop_gnss) { if (grx) grx->stop(); }
    stop_gnss.clear();
    for (auto& nrx : stop_net_gnss) { if (nrx) nrx->stop(); }
    stop_net_gnss.clear();
}

void DesktopSessionController::slamWorkerLoop() {
    while (worker_running_.load()) {
        if (is_slam_paused_for_station_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        sync::SyncBundle bundle;
        slam::UniversalSensorBundle u_bundle;
        bool have_bundle = false;

        if (synchronizer_.popSyncBundle(bundle)) {
            u_bundle.sequence_id = ++universal_seq_id_;
            u_bundle.timestamp_sec = bundle.lidar_frame.timestamp_end_sec;
            u_bundle.host_receive_time_sec = steadyNowSec();
            u_bundle.lidar_frame = bundle.lidar_frame;
            u_bundle.imu_measurements = bundle.imu_measurements;
            u_bundle.rgb_frame = bundle.rgb_frame;
            {
                std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
                if (!standalone_depth_queue_.empty()) {
                    u_bundle.depth_frame = standalone_depth_queue_.back();
                    standalone_depth_queue_.clear();
                }
            }
            have_bundle = true;
        } else if ((steadyNowSec() - last_lidar_arrival_sec_) > 1.0 &&
                   (!udp_receiver_ || udp_receiver_->getPacketStats().msop_packets_valid == 0 ||
                    (steadyNowSec() - last_lidar_arrival_sec_) > 2.5)) {
            // Priority A (VITURE Luma Ultra XR): Direct Hardware 6-DoF Carina VIO + 4-Path SGM Stereo Depth + Central RGB!
            std::optional<StampedVioDepth> vio_item;
            std::optional<core::RgbFrame> vio_rgb;
            {
                std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
                if (!vio_depth_queue_.empty()) {
                    vio_item = std::move(vio_depth_queue_.front());
                    vio_depth_queue_.pop_front();
                    // Pick the Central RGB frame closest in timestamp to the stereo depth capture (prevents turn smear!)
                    double best_dt = 0.25;
                    for (const auto& rf : standalone_rgb_history_) {
                        const double dt = std::abs(vio_item->depth.timestamp_sec - rf.timestamp_sec);
                        if (dt < best_dt) {
                            best_dt = dt;
                            vio_rgb = rf;
                        }
                    }
                    if (!vio_rgb.has_value() && latest_standalone_rgb_.has_value() &&
                        std::abs(vio_item->depth.timestamp_sec - latest_standalone_rgb_->timestamp_sec) < 0.50) {
                        vio_rgb = latest_standalone_rgb_;
                    }
                    standalone_rgb_queue_.clear();
                    standalone_imu_queue_.clear();
                }
            }
            if (vio_item.has_value() && vio_item->vio_pose.valid) {
                const auto& df = vio_item->depth;
                const auto& vp = vio_item->vio_pose;
                // Back-project clean SGM stereo depth [0.45..3.60 m] at pixel_stride=2
                auto cam_pts = sensors::LidarAnchoredDepthAligner::backProjectToPointCloud(
                    df, vio_rgb, 2, 0.45f, 3.60f, 0.45f);
                if (!cam_pts.empty()) {
                    // Convert Central RGB optical (+X right, +Y down, +Z fwd) -> FLU -> Carina VIO body frame
                    // (accounting for measured +14.93 deg upward pitch of Central RGB vs Carina stereo/IMU brow bar)
                    static const math::SE3d kTBodyFromRgbFlu(
                        math::SO3d::exp(math::Vec3d(0.0, -14.93 * math::kDegToRad, 0.0)),
                        math::Vec3d(0.0, 0.0, 0.0));
                    std::vector<core::LidarPointXYZIRT> body_pts;
                    std::vector<core::LidarPointXYZIRT> world_pts;
                    body_pts.reserve(cam_pts.size());
                    world_pts.reserve(cam_pts.size());
                    for (const auto& cp : cam_pts) {
                        const math::Vec3d p_rgb_flu(cp.z, -cp.x, -cp.y);
                        const math::Vec3d p_body = kTBodyFromRgbFlu.transform(p_rgb_flu);
                        const math::Vec3d p_world = vp.T_world_body.transform(p_body);
                        core::LidarPointXYZIRT pb = cp;
                        pb.x = p_body.x; pb.y = p_body.y; pb.z = p_body.z;
                        body_pts.push_back(pb);
                        core::LidarPointXYZIRT pw = cp;
                        pw.x = p_world.x; pw.y = p_world.y; pw.z = p_world.z;
                        world_pts.push_back(pw);
                    }

                    std::lock_guard<std::mutex> lock(state_mutex_);
                    using_carina_vio_ = true;
                    vio_frames_fused_++;
                    // Multi-observation centroid + RGB averaging inside 3cm voxels smooths walls live!
                    mergeIntoLiveCloud(world_pts, 1, cached_global_cloud_, live_voxel_index_, &live_voxel_hits_);

                    core::SlamState st;
                    st.timestamp_sec = df.timestamp_sec;
                    st.T_world_body = vp.T_world_body;
                    st.status = core::TrackingStatus::TRACKING_LIVO;
                    st.position_uncertainty_m = vp.stable ? 0.025 : 0.06;
                    vio_trajectory_.push_back(st);

                    if (has_prev_odom_pos_) {
                        double step_m = (st.T_world_body.t - prev_odom_pos_).norm();
                        if (step_m < 2.0) {
                            total_traveled_dist_m_ += step_m;
                            unclosed_dist_m_ += step_m;
                        }
                    }
                    prev_odom_pos_ = st.T_world_body.t;
                    has_prev_odom_pos_ = true;

                    latest_quality_.overall_quality_score = vp.stable ? 0.92 : 0.80;
                    latest_quality_.registration_rmse_m = 0.025;
                    latest_quality_.estimated_drift_risk_m = std::min(0.25, total_traveled_dist_m_ * 0.01);

                    const double kf_trans = (st.T_world_body.t - last_vio_kf_pose_.t).norm();
                    const double kf_rot_deg =
                        (last_vio_kf_pose_.so3.inverse() * st.T_world_body.so3).log().norm() * math::kRadToDeg;
                    if (!has_vio_kf_ || kf_trans >= 0.20 || kf_rot_deg >= 10.0) {
                        core::KeyframeSubmap submap;
                        submap.keyframe_id = next_keyframe_id_++;
                        submap.timestamp_sec = df.timestamp_sec;
                        submap.T_world_keyframe = st.T_world_body;
                        submap.local_points = std::move(body_pts);
                        project_store_.appendKeyframeToWal(submap);
                        pose_graph_.addKeyframeSubmap(submap);
                        keyframe_traveled_dist_[submap.keyframe_id] = total_traveled_dist_m_;
                        last_vio_kf_pose_ = st.T_world_body;
                        has_vio_kf_ = true;
                        latest_floor_plan_ = quality::QualityMonitor::generateLiveFloorPlan(
                            cached_global_cloud_, pose_graph_.getSubmaps(), pose_graph_.getFactors(), 0.10);
                    }
                }
                continue;
            }

            // Priority B: Sensor-agnostic fallback (Orbbec 336L Depth or Monocular RGB)
            const double now_s = steadyNowSec();
            const bool depth_sensor_active =
                (sensor_toggles_.depth_mode != SensorSelectionMode::DISABLED_NONE) &&
                (sensor_toggles_.primary_geometry != PrimaryGeometrySensorMode::FORCE_MONOCULAR) &&
                (depth_capture_.isRunning() || host_imu_.isStereoDepthActive() ||
                 (last_depth_arrival_sec_ > 0.0 && (now_s - last_depth_arrival_sec_) < 1.5));

            bool entered_depth_fallback = false;
            {
                std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
                if (!standalone_depth_queue_.empty()) {
                    u_bundle.sequence_id = ++universal_seq_id_;
                    u_bundle.depth_frame = standalone_depth_queue_.front();
                    u_bundle.timestamp_sec = u_bundle.depth_frame->timestamp_sec;
                    standalone_depth_queue_.pop_front();
                    // Always pair with the freshest Central RGB frame (within 0.5 s) for 100% colorization
                    if (latest_standalone_rgb_.has_value() &&
                        std::abs(u_bundle.timestamp_sec - latest_standalone_rgb_->timestamp_sec) < 0.50) {
                        u_bundle.rgb_frame = latest_standalone_rgb_;
                    }
                    standalone_rgb_queue_.clear();
                    if (sensor_toggles_.imu_mode != SensorSelectionMode::DISABLED_NONE && !standalone_imu_queue_.empty()) {
                        u_bundle.imu_measurements.assign(standalone_imu_queue_.begin(), standalone_imu_queue_.end());
                        standalone_imu_queue_.clear();
                    }
                    have_bundle = true;
                    entered_depth_fallback = true;
                } else if (!depth_sensor_active && !standalone_rgb_queue_.empty()) {
                    // Only enter Monocular LK fallback when NO depth sensor is streaming (never between 10Hz depth frames!)
                    u_bundle.sequence_id = ++universal_seq_id_;
                    u_bundle.rgb_frame = standalone_rgb_queue_.front();
                    u_bundle.timestamp_sec = u_bundle.rgb_frame->timestamp_sec;
                    standalone_rgb_queue_.pop_front();
                    if (sensor_toggles_.imu_mode != SensorSelectionMode::DISABLED_NONE && !standalone_imu_queue_.empty()) {
                        u_bundle.imu_measurements.assign(standalone_imu_queue_.begin(), standalone_imu_queue_.end());
                        standalone_imu_queue_.clear();
                    }
                    have_bundle = true;
                }
            }
            if (entered_depth_fallback && !applied_depth_rig_fallback_) {
                core::ExtrinsicCalibrationProfile depth_ext;
                {
                    std::lock_guard<std::mutex> slk(state_mutex_);
                    depth_ext = calib_profile_;
                }
                std::lock_guard<std::mutex> elock(engine_mutex_);
                if (agnostic_engine_.getAgnosticStatus().frames_processed == 0) {
                    auto rgbd_rig = sensors::GenericSensorRigConfig::presetAppleArkitDepth();
                    if (host_imu_.depthFramesDelivered() > 0 && depth_capture_.framesDelivered() == 0) {
                        rgbd_rig.T_imu_lidar = math::SE3d(
                            math::SO3d::exp(math::Vec3d(0.0, -14.93 * math::kDegToRad, 0.0)),
                            math::Vec3d(0.0, 0.0, 0.0));
                    } else {
                        rgbd_rig.T_imu_lidar = math::SE3d::Identity();
                    }
                    agnostic_engine_.setSensorRigConfig(rgbd_rig);
                    depth_ext.verified = false;
                    agnostic_engine_.setExtrinsicCalibration(depth_ext);
                }
                applied_depth_rig_fallback_ = true;
            }
        }

        if (!have_bundle) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        // Attach latest frames from any enabled non-promoted auxiliary LiDARs & auxiliary RGB cameras
        {
            std::lock_guard<std::mutex> mlk(multi_sensor_mutex_);
            for (const auto& cfg : extra_lidar_configs_) {
                if (!cfg.enabled) continue;
                if (cfg.id == promoted_primary_lidar_id_) continue;  // Already driving Primary LIO!
                auto rt_it = extra_lidar_runtime_.find(cfg.id);
                if (rt_it != extra_lidar_runtime_.end() && !rt_it->second.latest_frame.points.empty()) {
                    auto& rt = rt_it->second;
                    slam::ExtrinsicLidarInput inp;
                    inp.sensor_id = cfg.id;
                    inp.frame = std::move(rt.latest_frame);
                    rt.latest_frame.points.clear();
                    inp.host_receive_time_sec = rt.latest_host_time_sec;
                    inp.has_sec_factory_calib = rt.has_factory_calib;
                    if (rt.has_factory_calib) inp.T_sec_imu_lidar = rt.factory_calib.T_imu_lidar;
                    inp.has_sec_gravity = rt.has_gravity;
                    if (rt.has_gravity) inp.sec_gravity_body = rt.gravity_ema;
                    math::SO3d rot = math::SO3d::exp(math::Vec3d(
                        cfg.roll_deg * math::kDegToRad,
                        cfg.pitch_deg * math::kDegToRad,
                        cfg.yaw_deg * math::kDegToRad));
                    inp.T_primary_sensor = math::SE3d(rot, math::Vec3d(cfg.tx, cfg.ty, cfg.tz));
                    inp.auto_calibrate_extrinsic = cfg.auto_calibrate_extrinsic;
                    u_bundle.extra_lidar_frames.push_back(std::move(inp));
                }
            }
            // Also attach any auto-discovered secondary Airy IP sharing port 6699 (if not promoted)
            for (auto& kv : extra_lidar_runtime_) {
                if (kv.first.rfind("auto_", 0) != 0 || kv.first == promoted_primary_lidar_id_) continue;
                auto& rt = kv.second;
                if (rt.latest_frame.points.empty()) continue;
                slam::ExtrinsicLidarInput inp;
                inp.sensor_id = kv.first;
                inp.frame = std::move(rt.latest_frame);
                rt.latest_frame.points.clear();
                inp.host_receive_time_sec = rt.latest_host_time_sec;
                inp.has_sec_factory_calib = rt.has_factory_calib;
                if (rt.has_factory_calib) inp.T_sec_imu_lidar = rt.factory_calib.T_imu_lidar;
                inp.has_sec_gravity = rt.has_gravity;
                if (rt.has_gravity) inp.sec_gravity_body = rt.gravity_ema;
                inp.auto_calibrate_extrinsic = true;
                u_bundle.extra_lidar_frames.push_back(std::move(inp));
            }
            for (const auto& cfg : extra_camera_configs_) {
                if (!cfg.enabled) continue;
                auto it = extra_camera_latest_.find(cfg.id);
                if (it != extra_camera_latest_.end() && !it->second.rgb_bytes.empty()) {
                    slam::ExtrinsicRgbInput inp;
                    inp.sensor_id = cfg.id;
                    inp.frame = it->second;
                    // Exact ZYX Euler R_lidar_camflu = Rz(yaw) * Ry(pitch) * Rx(roll), then invert to T_camopt_lidar!
                    const math::SO3d R_rig_cam =
                        math::SO3d::exp(math::Vec3d(0.0, 0.0, cfg.yaw_deg * math::kDegToRad)) *
                        math::SO3d::exp(math::Vec3d(0.0, cfg.pitch_deg * math::kDegToRad, 0.0)) *
                        math::SO3d::exp(math::Vec3d(cfg.roll_deg * math::kDegToRad, 0.0, 0.0));
                    const math::SE3d T_rig_cam(R_rig_cam, math::Vec3d(cfg.tx, cfg.ty, cfg.tz));
                    math::Mat3d R_opt_flu = math::Mat3d::Zero();
                    R_opt_flu(0, 1) = -1.0; R_opt_flu(1, 2) = -1.0; R_opt_flu(2, 0) = 1.0;
                    const math::SE3d T_opt_flu(math::SO3d(R_opt_flu), math::Vec3d(0.0, 0.0, 0.0));
                    inp.T_cam_lidar = T_opt_flu * T_rig_cam.inverse();
                    u_bundle.extra_rgb_frames.push_back(std::move(inp));
                }
            }
            for (auto& kv : extra_imu_buffers_) {
                if (kv.second.second.empty()) continue;
                slam::ExtrinsicImuInput ex_imu;
                ex_imu.sensor_id = kv.first;
                ex_imu.parent_rig_id = kv.second.first;
                ex_imu.samples = std::move(kv.second.second);
                kv.second.second.clear();
                u_bundle.extra_imu_frames.push_back(std::move(ex_imu));
            }
        }

        core::LidarFrame deskewed_body;
        core::LidarFrame world_frame;
        slam::EstimatorMetrics metrics;

        // 1) Briefly pull pending GNSS under state_mutex_ (never hold state_mutex_ during heavy SLAM!)
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!pending_gnss_by_source_.empty()) {
                bool first = true;
                for (const auto& kv : pending_gnss_by_source_) {
                    if (!kv.second.valid) continue;
                    if (first) {
                        u_bundle.gnss_fix = kv.second;
                        first = false;
                    } else {
                        u_bundle.extra_gnss_fixes.push_back(kv.second);
                    }
                }
                pending_gnss_by_source_.clear();
                pending_gnss_fix_.reset();
            } else if (pending_gnss_fix_.has_value()) {
                u_bundle.gnss_fix = pending_gnss_fix_;
                pending_gnss_fix_.reset();
            }
        }

        // 2) Run heavy SLAM/MVS/ICP under engine_mutex_ (GUI thread NEVER blocks on engine_mutex_!)
        core::SlamState state;
        slam::AgnosticSlamStatus ag_status;
        slam::AvSlamRuntimeStats rt_stats;
        std::vector<core::SlamState> traj_snap;
        std::unordered_map<std::string, slam::LidarExtrinsicCalibStatus> ext_statuses;
        {
            std::lock_guard<std::mutex> elock(engine_mutex_);
            if (!agnostic_engine_.processUniversalBundle(u_bundle, deskewed_body, world_frame, metrics)) continue;
            state = agnostic_engine_.getCurrentState();
            ag_status = agnostic_engine_.getAgnosticStatus();
            rt_stats = agnostic_engine_.coreEngine().getRuntimeStats();
            traj_snap = agnostic_engine_.getTrajectory();
            ext_statuses = agnostic_engine_.getLidarExtrinsicStatuses();
        }

        // 3) Briefly publish results + UI snapshots under state_mutex_ (< 1 ms -> silky 60 FPS GUI!)
        std::lock_guard<std::mutex> lock(state_mutex_);
        cached_agnostic_status_ = std::move(ag_status);
        cached_avslam_stats_ = rt_stats;
        cached_trajectory_ = std::move(traj_snap);
        cached_lidar_ext_statuses_ = std::move(ext_statuses);
        if (has_prev_odom_pos_) {
            double step_m = (state.T_world_body.t - prev_odom_pos_).norm();
            if (step_m < 2.0) {
                total_traveled_dist_m_ += step_m;
                unclosed_dist_m_ += step_m;
            }
        }
        prev_odom_pos_ = state.T_world_body.t;
        has_prev_odom_pos_ = true;

        latest_quality_ = quality_monitor_.evaluateFrameQuality(state, metrics, unclosed_dist_m_);
        mergeIntoLiveCloud(world_frame.points, 2, cached_global_cloud_, live_voxel_index_);
        if (!deskewed_body.points.empty()) {
            sweep_accumulator_.addSweep(state.T_world_body, u_bundle.timestamp_sec, deskewed_body.points);
        }

        const bool dwell_flush_ready = (sweep_accumulator_.sweepCount() >= 15 && sweep_accumulator_.voxelCount() >= 200000);
        if ((metrics.keyframe_emitted || dwell_flush_ready) && sweep_accumulator_.hasAnchor()) {
            core::KeyframeSubmap submap;
            submap.keyframe_id = next_keyframe_id_++;
            submap.timestamp_sec = sweep_accumulator_.anchorTimestamp();
            submap.T_world_keyframe = sweep_accumulator_.anchorPose();
            submap.local_points = sweep_accumulator_.flushLocalPoints();  // Full multi-sweep 5 mm submap!

            project_store_.appendKeyframeToWal(submap);
            pose_graph_.addKeyframeSubmap(submap);
            keyframe_traveled_dist_[submap.keyframe_id] = total_traveled_dist_m_;

            // Capture compact <=320px RGB keyframe for Unified Visual Loop Closure across ALL camera modes
            // (336L RGB-D, Airy+RGB, Stereo, and Monocular) + High-Res Dense MVS rebuild (camera-only)!
            if (u_bundle.rgb_frame.has_value()) {
                if (u_bundle.lidar_frame.has_value() || u_bundle.depth_frame.has_value()) {
                    saved_mono_scan_was_camera_only_ = false;
                }
                backend::SavedMonoKeyframeRef mkf;
                mkf.keyframe_id = submap.keyframe_id;
                mkf.timestamp_sec = submap.timestamp_sec;
                mkf.T_world_kf = submap.T_world_keyframe;
                mkf.rgb = backend::VisualPlaceRecognizer::downsampleRgbKeyframe(*u_bundle.rgb_frame, 320);
                if (mkf.rgb.intrinsics.width >= 64) {
                    if (saved_mono_keyframes_.size() >= 80) {
                        std::vector<backend::SavedMonoKeyframeRef> decimated;
                        decimated.reserve(41);
                        for (size_t di = 0; di < saved_mono_keyframes_.size(); di += 2) {
                            decimated.push_back(std::move(saved_mono_keyframes_[di]));
                        }
                        saved_mono_keyframes_.swap(decimated);
                    }
                    saved_mono_keyframes_.push_back(std::move(mkf));
                }
            }

            auto sc_desc = backend::ScanContextDatabase::computeDescriptor(
                submap.keyframe_id, submap.timestamp_sec, submap.local_points,
                u_bundle.rgb_frame, submap.T_world_keyframe.so3);
            auto loop_cand = sc_db_.detectLoopClosure(sc_desc);
            sc_db_.addKeyframeDescriptor(sc_desc);

            if (loop_cand.valid && (submap.keyframe_id >= last_loop_kf_id_ + 15)) {
                for (auto& target_sm : pose_graph_.getMutableSubmaps()) {
                    if (target_sm.keyframe_id == loop_cand.match_keyframe_id) {
                        uint64_t kf_gap = (submap.keyframe_id > target_sm.keyframe_id) ? (submap.keyframe_id - target_sm.keyframe_id) : 0;
                        double dist_gap = total_traveled_dist_m_ - keyframe_traveled_dist_[target_sm.keyframe_id];
                        double sp_dist = (submap.T_world_keyframe.t - target_sm.T_world_keyframe.t).norm();
                        if (kf_gap >= 20 && dist_gap >= 6.0 && sp_dist < 8.0) {
                            if (target_sm.local_points.empty()) project_store_.loadSubmapFromDisk(target_sm);
                            math::SE3d init_guess = target_sm.T_world_keyframe.inverse() * submap.T_world_keyframe;
                            auto ver = gicp_verifier_.verifyLoopConstraint(submap.local_points, target_sm.local_points, init_guess);
                            if (!ver.verified || ver.inlier_overlap_ratio < 0.55) {
                                const math::SO3d R_yaw = math::SO3d::exp(math::Vec3d(0.0, 0.0, loop_cand.initial_yaw_shift_rad));
                                const math::SO3d R_j_i = target_sm.T_world_keyframe.so3.inverse() * R_yaw * submap.T_world_keyframe.so3;
                                auto sc_ver = gicp_verifier_.verifyLoopConstraint(
                                    submap.local_points, target_sm.local_points, math::SE3d(R_j_i, math::Vec3d(0.0, 0.0, 0.0)));
                                if (sc_ver.verified && sc_ver.inlier_overlap_ratio > ver.inlier_overlap_ratio) {
                                    ver = sc_ver;
                                }
                            }
                            if (ver.verified) {
                                const math::SE3d delta = init_guess.inverse() * ver.T_target_source;
                                const double delta_rot_deg = delta.so3.log().norm() * math::kRadToDeg;
                                const double delta_trans_m = delta.t.norm();
                                const bool large_rescue = (delta_rot_deg >= 15.0 || delta_trans_m >= 1.5);
                                const bool pass_gate = large_rescue
                                    ? (ver.fitness_rmse_m <= 0.045 && ver.inlier_overlap_ratio >= 0.62)
                                    : (ver.fitness_rmse_m <= 0.060 && ver.inlier_overlap_ratio >= 0.54);
                                if (pass_gate) {
                                    pose_graph_.addVerifiedLoopFactor(target_sm.keyframe_id, submap.keyframe_id,
                                                                      ver.T_target_source, ver.information_diagonal, true);
                                    pose_graph_.optimizeGlobalPoseGraph(8);
                                    last_loop_kf_id_ = submap.keyframe_id;
                                    unclosed_dist_m_ = 0.0;
                                    cached_global_cloud_ = pose_graph_.buildGloballyConsistentPointCloud(2, kDesktopLiveVoxelM);
                                    live_voxel_index_.clear();
                                    live_voxel_hits_.clear();
                                    for (size_t i = 0; i < cached_global_cloud_.size(); ++i) {
                                        const auto& p = cached_global_cloud_[i];
                                        live_voxel_index_[desktopVoxelKey(p.x, p.y, p.z)] = i;
                                    }
                                }
                            }
                        }
                        break;
                    }
                }
            }

            latest_floor_plan_ = quality::QualityMonitor::generateLiveFloorPlan(
                cached_global_cloud_, pose_graph_.getSubmaps(), pose_graph_.getFactors(), 0.10);

            if (is_cslam_enabled_.load() && cslam_engine_) {
                cslam_engine_->addLocalKeyframe(submap, sc_desc);
                auto pkt = cslam_engine_->serializeKeyframeSync(submap, sc_desc, 1200);
                if (cslam_transport_ && cslam_transport_->isRunning()) {
                    cslam_transport_->broadcastTcpPacket(pkt);
                }
            }
        }
    }
}

bool DesktopSessionController::saveAndRefineSession() {
    stopScanning();
    bool ok = false;
    bool has_cloud_to_export = false;
    std::string export_dir;
    std::string export_base;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // Flush any final sweeps still in sweep_accumulator_ so the end of the scan is never clipped!
        if (sweep_accumulator_.hasAnchor() && sweep_accumulator_.voxelCount() > 0) {
            core::KeyframeSubmap tail_sm;
            tail_sm.keyframe_id = next_keyframe_id_++;
            tail_sm.timestamp_sec = sweep_accumulator_.anchorTimestamp();
            tail_sm.T_world_keyframe = sweep_accumulator_.anchorPose();
            tail_sm.local_points = sweep_accumulator_.flushLocalPoints();
            project_store_.appendKeyframeToWal(tail_sm);
            pose_graph_.addKeyframeSubmap(tail_sm);
        }
        last_global_refinement_report_ = backend::GlobalRefinementReport{};

        if (!pose_graph_.getSubmaps().empty()) {
            // Ensure any in-RAM submaps are archived to disk chunks before out-of-core refinement
            for (auto& sm : pose_graph_.getMutableSubmaps()) {
                if (!sm.local_points.empty()) {
                    project_store_.archiveSubmapToDisk(sm);
                }
            }
            auto load_submap = [&](size_t idx, core::KeyframeSubmap& out_sm) -> bool {
                const auto& sms = pose_graph_.getSubmaps();
                if (idx >= sms.size()) return false;
                out_sm = sms[idx];
                if (out_sm.local_points.empty()) {
                    if (!project_store_.loadSubmapFromDisk(out_sm)) return false;
                }
                return !out_sm.local_points.empty();
            };

            if (!using_carina_vio_) {
                backend::GlobalRefinementConfig ref_cfg;
                ref_cfg.pgo_iterations = 40;
                last_global_refinement_report_ = backend::GlobalScanRefiner::refinePoseGraph(
                    pose_graph_, load_submap, ref_cfg);
            } else {
                pose_graph_.optimizeGlobalPoseGraph(40);
            }

            // On-device Monocular Visual Loop Closure + High-Res Dense Multi-View Stereo Rebuild
            if (saved_mono_keyframes_.size() >= 2) {
                auto load_local_by_id = [&](uint64_t kf_id, std::vector<core::LidarPointXYZIRT>& out_pts) -> bool {
                    const auto& sms = pose_graph_.getSubmaps();
                    for (size_t i = 0; i < sms.size(); ++i) {
                        if (sms[i].keyframe_id == kf_id) {
                            core::KeyframeSubmap tmp;
                            if (load_submap(i, tmp)) {
                                out_pts = std::move(tmp.local_points);
                                return !out_pts.empty();
                            }
                            return false;
                        }
                    }
                    return false;
                };
                auto update_submap_by_id = [&](uint64_t kf_id,
                                               const math::SE3d& refined_pose,
                                               const std::vector<core::LidarPointXYZIRT>& new_local_pts) {
                    for (auto& sm : pose_graph_.getMutableSubmaps()) {
                        if (sm.keyframe_id == kf_id) {
                            sm.T_world_keyframe = refined_pose;
                            sm.local_points = new_local_pts;
                            project_store_.archiveSubmapToDisk(sm);
                            break;
                        }
                    }
                };
                backend::MonoPostScanRefineConfig mono_cfg;
                mono_cfg.enable_visual_loop_closure = true;
                mono_cfg.enable_dense_mvs_rebuild = saved_mono_scan_was_camera_only_;
                mono_cfg.mvs_target_width = 240;
                mono_cfg.mvs_max_output_points_per_kf = 18000;
                auto mono_rep = backend::VisualPlaceRecognizer::refineMonocularSession(
                    pose_graph_, saved_mono_keyframes_, load_local_by_id, update_submap_by_id, mono_cfg);
                last_global_refinement_report_.new_loops_added += mono_rep.visual_loops_verified;
                last_global_refinement_report_.total_active_loops = pose_graph_.numLoopClosures();
                if (mono_rep.max_pose_correction_m > last_global_refinement_report_.max_pose_correction_m) {
                    last_global_refinement_report_.max_pose_correction_m = mono_rep.max_pose_correction_m;
                }
                std::vector<backend::SavedMonoKeyframeRef>().swap(saved_mono_keyframes_);
            }

            // Desktop: unlimited point budget at user-selected Revit density (5 mm High, 8 mm Balanced, 15 mm Fast)!
            processing::CleanupConfig cfg =
                processing::CleanupConfig::fromExportDensityMm(export_voxel_size_mm_, 0);
            std::vector<core::LidarPointXYZIRT> cleaned;
            if (using_carina_vio_ && !cached_global_cloud_.empty()) {
                // Multi-frame stereo VIO refinement: keep voxels confirmed by >= 2 frames (kills 1-frame ghosts),
                // then run 2cm centroid fusion + ROR/SOR outlier removal + edge-preserving planar denoising!
                std::vector<core::LidarPointXYZIRT> confirmed;
                if (vio_frames_fused_ >= 4 && live_voxel_hits_.size() == cached_global_cloud_.size()) {
                    confirmed.reserve(cached_global_cloud_.size());
                    for (size_t i = 0; i < cached_global_cloud_.size(); ++i) {
                        if (live_voxel_hits_[i] >= 2) confirmed.push_back(cached_global_cloud_[i]);
                    }
                }
                const auto& src_cloud = (confirmed.size() >= 400) ? confirmed : cached_global_cloud_;
                cfg.enable_dynamic_filter = false;
                cfg.enable_voxel_centroid_fusion = true;
                cfg.voxel_size_m = 0.025;
                cfg.enable_ror = true;
                cfg.ror_radius_m = 0.09;
                cfg.ror_min_neighbors = 4;
                cfg.enable_sor = true;
                cfg.sor_k = 12;
                cfg.sor_std_mul = 1.8;
                cfg.enable_planar_denoise = true;
                cfg.planar_cell_m = 0.14;
                cfg.planar_blend = 0.70;
                cfg.planar_max_shift_m = 0.035;
                cfg.enable_floor_leveling = false;
                last_cleanup_stats_ = processing::PointCloudCleanup::runCloudCleanupPipeline(
                    src_cloud, cleaned, cfg);
            } else {
                last_cleanup_stats_ = processing::PointCloudCleanup::runStreamingPostScanPipeline(
                    pose_graph_.getSubmaps().size(),
                    load_submap,
                    cleaned,
                    cfg);
            }
            if (last_cleanup_stats_.floor_leveled) {
                const math::SE3d& T_lvl = last_cleanup_stats_.T_level_world;
                for (auto& sm : pose_graph_.getMutableSubmaps()) {
                    sm.T_world_keyframe = T_lvl * sm.T_world_keyframe;
                }
                for (auto& st : vio_trajectory_) {
                    st.T_world_body = T_lvl * st.T_world_body;
                }
            }
            if (!cleaned.empty()) {
                if (using_carina_vio_) {
                    if (cleaned.size() >= 200) {
                        cached_global_cloud_ = std::move(cleaned);
                    }
                } else if (cached_global_cloud_.size() >= 25000 || cleaned.size() >= cached_global_cloud_.size() / 2) {
                    cached_global_cloud_ = std::move(cleaned);
                }
            }
            latest_floor_plan_ = quality::QualityMonitor::generateLiveFloorPlan(
                cached_global_cloud_, pose_graph_.getSubmaps(), pose_graph_.getFactors(), 0.08);
        }
        std::vector<storage::PoiPhotoRecord> empty_pois;
        ok = project_store_.saveProjectSession(calib_profile_, pose_graph_.getSubmaps(), pose_graph_.getFactors(), empty_pois);
        if (!cached_global_cloud_.empty() && !active_scan_dir_.empty()) {
            export_dir = active_scan_dir_;
            export_base = active_scan_id_.empty() ? ("scan_" + timestampStamp()) : active_scan_id_;
            has_cloud_to_export = true;
            exporters::PointCloudExporter::exportToPly(
                (fs::path(export_dir) / (export_base + ".ply")).string(), cached_global_cloud_, true);
            // Default native 3D Gaussian Splatting (AV Splat) export alongside every saved scan!
            fs::path splat_dir = fs::path(export_dir) / "av_splat";
            std::error_code ec;
            fs::create_directories(splat_dir, ec);
            exporters::PointCloudExporter::exportAvSplatPackage(
                splat_dir.string(), export_base, cached_global_cloud_, pose_graph_.getSubmaps(),
                core::DeviceProfileRegistry::instance().activeProfile().default_intrinsics);
        }
        current_scan_used_ = true;
    }

    // Complete AV ScanAR / AV Showcase / AV Structure ecosystem deliverable set on every save:
    // .pcd, .e57, av_walkthrough_bundle.json, cache/lod0.bin, floors/*_keyplan.png, panos/st_*.png
    if (has_cloud_to_export) {
        exportPcd((fs::path(export_dir) / (export_base + ".pcd")).string());
        exportE57((fs::path(export_dir) / (export_base + ".e57")).string());
        exportSpatialBundle(export_dir);
    }
    return ok;
}

bool DesktopSessionController::startTerrestrialStation(double step_deg, bool is_flash_during_slam) {
    if (is_flash_during_slam && is_scanning_.load()) {
        is_slam_paused_for_station_.store(true);
        std::lock_guard<std::mutex> lock(state_mutex_);
        flash_station_anchor_pose_ = agnostic_engine_.getCurrentState().T_world_body;
        acquisition_mode_ = DesktopAcquisitionMode::HYBRID_FLASH_STATION;
    } else {
        if (is_scanning_.load()) stopScanning();
        is_slam_paused_for_station_.store(false);
        acquisition_mode_ = DesktopAcquisitionMode::TERRESTRIAL_STATION;
    }

    terrestrial::TerrestrialStationConfig cfg;
    cfg.project_id = active_project_id_;
    cfg.station_id = (is_flash_during_slam ? "flash_st_" : "st_") + timestampStamp();
    cfg.station_name = cfg.station_id;
    cfg.nominal_step_deg = (step_deg > 5.0) ? step_deg : 60.0;
    cfg.total_expected_stops = static_cast<size_t>(std::round(360.0 / cfg.nominal_step_deg));
    cfg.accumulation_sec_per_stop = 5.0;

    auto mount_profile = core::DeviceProfileRegistry::instance().activeProfile();
    station_manager_ = std::make_unique<terrestrial::TerrestrialStationManager>(cfg);
    station_manager_->startNewStation(active_scan_dir_, cfg, mount_profile);
    udp_receiver_->start();
    is_terrestrial_active_.store(true);
    return true;
}

bool DesktopSessionController::advanceToNextTerrestrialStop() {
    return station_manager_ ? station_manager_->advanceToNextStop() : false;
}

bool DesktopSessionController::repeatCurrentTerrestrialStop() {
    return station_manager_ ? station_manager_->repeatCurrentStop() : false;
}

bool DesktopSessionController::finalizeAndSaveTerrestrialStation() {
    if (!station_manager_) return false;
    std::string err;
    bool ok = station_manager_->finalizeAndSaveStation(err);
    if (ok) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        auto stat_cloud = station_manager_->buildStationPointCloud();
        if (is_slam_paused_for_station_.load()) {
            core::KeyframeSubmap anchor;
            anchor.keyframe_id = next_keyframe_id_++;
            anchor.timestamp_sec = steadyNowSec();
            anchor.T_world_keyframe = flash_station_anchor_pose_;
            anchor.local_points = stat_cloud;
            pose_graph_.addKeyframeSubmap(anchor);
            cached_global_cloud_ = pose_graph_.buildGloballyConsistentPointCloud(2, kDesktopLiveVoxelM);
            is_slam_paused_for_station_.store(false);
            acquisition_mode_ = DesktopAcquisitionMode::MOBILE_SLAM;
        } else {
            cached_global_cloud_ = stat_cloud;
        }
        is_terrestrial_active_.store(false);
        // Stitch true multi-camera 360° photo pano from all connected cameras at this Flash Scan station
        if (!active_scan_dir_.empty()) {
            std::error_code ec;
            fs::path pdir = fs::path(active_scan_dir_) / "panos";
            fs::create_directories(pdir, ec);
            std::string pano_path = (pdir / ("flash_" + timestampStamp() + ".png")).string();
            captureMultiCameraPanoNow(pano_path);
        }
    }
    return ok;
}

uint32_t DesktopSessionController::currentTerrestrialStopIndex() const {
    return station_manager_ ? station_manager_->getCurrentStopIndex() : 0;
}

double DesktopSessionController::terrestrialAccumulationProgress() const {
    return station_manager_ ? station_manager_->getCurrentAccumulationProgress() : 0.0;
}

terrestrial::TerrestrialCaptureState DesktopSessionController::currentTerrestrialCaptureState() const {
    return station_manager_ ? station_manager_->getCaptureState() : terrestrial::TerrestrialCaptureState::IDLE;
}

bool DesktopSessionController::exportPly(const std::string& path) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return exporters::PointCloudExporter::exportToPly(path, cached_global_cloud_, true);
}

bool DesktopSessionController::exportPcd(const std::string& path) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return exporters::PointCloudExporter::exportToPcd(path, cached_global_cloud_, true);
}

bool DesktopSessionController::exportE57(const std::string& path) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return exporters::PointCloudExporter::exportToE57(path, cached_global_cloud_);
}

bool DesktopSessionController::exportGaussianSplatPly(const std::string& path) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return exporters::PointCloudExporter::exportToGaussianSplatPly(path, cached_global_cloud_, 0.018f);
}

bool DesktopSessionController::exportAvSplatPackage(const std::string& output_dir) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::error_code ec;
    fs::create_directories(output_dir, ec);
    std::string base = active_scan_id_.empty() ? "av_scan" : active_scan_id_;
    return exporters::PointCloudExporter::exportAvSplatPackage(
        output_dir, base, cached_global_cloud_, pose_graph_.getSubmaps(),
        core::DeviceProfileRegistry::instance().activeProfile().default_intrinsics);
}

bool DesktopSessionController::exportSpatialBundle(const std::string& output_dir) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    export_bundle::AvShowcaseProjectConfig cfg;
    cfg.project_id = active_project_id_;
    cfg.project_name = active_project_name_;
    cfg.scan_id = active_scan_id_.empty() ? "SCAN_001" : active_scan_id_;
    cfg.device_profile_id = activeDeviceProfileId();

    auto traj = (using_carina_vio_ && !vio_trajectory_.empty()) ? vio_trajectory_ : agnostic_engine_.getTrajectory();
    std::vector<export_bundle::PanoStationRecord> stations =
        export_bundle::AvSpatialBundleExporter::generateVirtualStationsFromTrajectory(traj, 3.0, 24);
    if (stations.empty()) {
        const auto& submaps = pose_graph_.getSubmaps();
        for (size_t i = 0; i < submaps.size() && stations.size() < 24; ++i) {
            export_bundle::PanoStationRecord st;
            st.station_id = "st_" + std::to_string(i);
            st.station_index = i;
            st.keyframe_id = submaps[i].keyframe_id;
            st.timestamp_sec = submaps[i].timestamp_sec;
            st.T_world_station = submaps[i].T_world_keyframe;
            st.pano_image_relpath = "panos/" + st.station_id + ".png";
            st.point_count = submaps[i].local_points.size();
            stations.push_back(st);
        }
    }
    bool ok = export_bundle::AvSpatialBundleExporter::exportWalkthroughBundle(
        output_dir, cfg, cached_global_cloud_, traj, latest_floor_plan_, stations);
    // If live multi-camera frames are available, also stitch a photo-grade 360° pano directly from all active cameras
    if (ok && !stations.empty()) {
        std::error_code ec;
        fs::create_directories(fs::path(output_dir) / "panos", ec);
        std::string live_pano = (fs::path(output_dir) / "panos" / "multicam_360_live.png").string();
        captureMultiCameraPanoNow(live_pano);
    }
    return ok;
}

bool DesktopSessionController::captureMultiCameraPanoNow(const std::string& out_png_path, double* out_coverage) {
    if (out_png_path.empty()) return false;
    std::vector<core::RgbFrame> owned_frames;
    std::vector<math::SO3d> rots;
    std::vector<math::Vec3d> offsets;

    auto makeRigFromCam = [](double r_deg, double p_deg, double y_deg) -> math::SO3d {
        return math::SO3d::exp(math::Vec3d(0.0, 0.0, y_deg * math::kDegToRad)) *
               math::SO3d::exp(math::Vec3d(0.0, p_deg * math::kDegToRad, 0.0)) *
               math::SO3d::exp(math::Vec3d(r_deg * math::kDegToRad, 0.0, 0.0));
    };

    double p_roll = 0.0, p_pitch = 0.0, p_yaw = 0.0;
    double p_tx = 0.0, p_ty = 0.0, p_tz = 0.0;
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        if (has_calibrated_primary_cam_pose_) {
            p_roll = primary_cam_roll_deg_;
            p_pitch = primary_cam_pitch_deg_;
            p_yaw = primary_cam_yaw_deg_;
            p_tx = primary_cam_tx_;
            p_ty = primary_cam_ty_;
            p_tz = primary_cam_tz_;
        } else if (!extra_camera_configs_.empty()) {
            // Infer primary pitch from calibrated extra cameras if user hasn't explicitly set primary pitch
            p_pitch = extra_camera_configs_.front().pitch_deg;
        }
    }

    {
        std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
        if (latest_standalone_rgb_.has_value() && !latest_standalone_rgb_->rgb_bytes.empty()) {
            owned_frames.push_back(latest_standalone_rgb_.value());
            rots.push_back(makeRigFromCam(p_roll, p_pitch, p_yaw).inverse());
            offsets.emplace_back(p_tx, p_ty, p_tz);
        }
    }
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        for (const auto& cfg : extra_camera_configs_) {
            if (!cfg.enabled) continue;
            auto it = extra_camera_latest_.find(cfg.id);
            if (it == extra_camera_latest_.end() || it->second.rgb_bytes.empty()) continue;
            owned_frames.push_back(it->second);
            rots.push_back(makeRigFromCam(cfg.roll_deg, cfg.pitch_deg, cfg.yaw_deg).inverse());
            offsets.emplace_back(cfg.tx, cfg.ty, cfg.tz);
        }
    }
    if (owned_frames.empty()) return false;

    // Ensure every camera frame (including Primary ELP!) has circular fisheye intrinsics detected before stitching
    for (auto& f : owned_frames) {
        if (f.intrinsics.lens_model == core::LensModel::PINHOLE_RADTAN &&
            f.intrinsics.width >= 64 && f.intrinsics.height >= 48) {
            if (f.gray_bytes.size() < static_cast<size_t>(f.intrinsics.width * f.intrinsics.height)) {
                f.gray_bytes.resize(static_cast<size_t>(f.intrinsics.width * f.intrinsics.height));
                for (size_t pi = 0; pi < f.gray_bytes.size(); ++pi) {
                    f.gray_bytes[pi] = static_cast<uint8_t>(
                        (77u * f.rgb_bytes[pi * 3 + 0] +
                         150u * f.rgb_bytes[pi * 3 + 1] +
                         29u * f.rgb_bytes[pi * 3 + 2]) >> 8);
                }
            }
            calibration::CameraLensCalibrator::detectCircularMaskAndLens(
                f.gray_bytes, f.intrinsics.width, f.intrinsics.height, f.intrinsics);
        }
    }

    std::vector<export_bundle::AvSpatialBundleExporter::PanoCameraView> views;
    views.reserve(owned_frames.size());
    for (size_t i = 0; i < owned_frames.size(); ++i) {
        views.push_back({&owned_frames[i], rots[i], offsets[i]});
    }
    return export_bundle::AvSpatialBundleExporter::stitchEquirectangularPanoFromCameras(
        out_png_path, views, 2048, 1024, out_coverage, 3.0);
}

bool DesktopSessionController::exportAll(const std::string& output_dir) {
    if (output_dir.empty()) return false;
    std::error_code ec;
    fs::create_directories(output_dir, ec);
    const std::string base = active_scan_id_.empty() ? "avscan_map" : active_scan_id_;

    bool ok_ply = exportPly((fs::path(output_dir) / (base + ".ply")).string());
    bool ok_pcd = exportPcd((fs::path(output_dir) / (base + ".pcd")).string());
    bool ok_e57 = exportE57((fs::path(output_dir) / (base + ".e57")).string());
    bool ok_splat = exportAvSplatPackage((fs::path(output_dir) / "av_splat").string());
    bool ok_bundle = exportSpatialBundle(output_dir);

    // Save survey control points CSV alongside exports if any exist
    if (!controlPoints().empty()) {
        saveControlPoints();
    }
    return ok_ply && ok_pcd && ok_e57 && ok_splat && ok_bundle;
}

bool DesktopSessionController::setCollaborativeSlamEnabled(bool enabled) {
    if (enabled == is_cslam_enabled_.load()) return true;
    if (enabled) {
        cslam_transport_->setPacketCallback([this](const uint8_t* data, size_t len, const std::string& ip) {
            if (cslam_engine_) cslam_engine_->ingestRemotePacket(data, len, ip, steadyNowSec());
        });
        cslam_transport_->start();
        is_cslam_enabled_.store(true);
        cslam_beacon_running_.store(true);
        cslam_beacon_thread_ = std::thread(&DesktopSessionController::cslamBeaconLoop, this);
    } else {
        is_cslam_enabled_.store(false);
        if (cslam_beacon_running_.exchange(false)) {
            if (cslam_beacon_thread_.joinable()) cslam_beacon_thread_.join();
        }
        cslam_transport_->stop();
    }
    return true;
}

void DesktopSessionController::cslamBeaconLoop() {
    const std::string plat_name = cslam::CollaborativeSlamEngine::platformToString(detectDesktopPlatform());
    while (cslam_beacon_running_.load()) {
        math::SE3d pose;
        uint32_t kfs = 0;
        std::string label;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            pose = agnostic_engine_.getCurrentState().T_world_body;
            kfs = static_cast<uint32_t>(pose_graph_.getSubmaps().size());
            label = "AV-SLAM " + plat_name + " | " + active_project_name_ + " / " + active_scan_name_;
        }
        cslam_engine_->setLocalIdentity("", label);
        auto beacon = cslam_engine_->serializeBeacon(pose, kfs);
        if (cslam_transport_ && cslam_transport_->isRunning()) {
            cslam_transport_->broadcastUdpPacket(beacon);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
}

void DesktopSessionController::connectCollaborativePeerByIp(const std::string& ip) {
    if (ip.empty()) return;
    if (!is_cslam_enabled_.load()) setCollaborativeSlamEnabled(true);
    cslam_transport_->addDirectPeerIp(ip);
}

void DesktopSessionController::syncSharedOriginWithPeers() {
    if (!cslam_engine_) return;
    // Run GICP snap & TCP broadcast asynchronously so clicking Sync NEVER freezes the UI!
    std::thread([this]() {
        if (!cslam_engine_) return;
        cslam_engine_->syncSharedOriginWithAllPeers();
        auto pkt = cslam_engine_->serializeSharedOriginSync();
        if (cslam_transport_ && cslam_transport_->isRunning()) {
            cslam_transport_->broadcastUdpPacket(pkt);
            cslam_transport_->broadcastTcpPacket(pkt);
        }
    }).detach();
}

std::vector<cslam::PeerInfo> DesktopSessionController::connectedPeers() const {
    return cslam_engine_ ? cslam_engine_->getPeers(steadyNowSec(), 20.0) : std::vector<cslam::PeerInfo>{};
}

cslam::CslamStats DesktopSessionController::cslamStats() const {
    return cslam_engine_ ? cslam_engine_->getStats() : cslam::CslamStats{};
}

std::vector<core::LidarPointXYZIRT> DesktopSessionController::latestGlobalPointCloud() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (is_terrestrial_active_.load() && station_manager_) {
        return station_manager_->buildStationPointCloud();
    }
    std::vector<core::LidarPointXYZIRT> cloud;
    if (is_scanning_.load() && using_carina_vio_ && vio_frames_fused_ >= 6 &&
        live_voxel_hits_.size() == cached_global_cloud_.size()) {
        cloud.reserve(cached_global_cloud_.size());
        for (size_t i = 0; i < cached_global_cloud_.size(); ++i) {
            if (live_voxel_hits_[i] >= 2) cloud.push_back(cached_global_cloud_[i]);
        }
        if (cloud.size() < 200) cloud = cached_global_cloud_;
    } else {
        cloud = !cached_global_cloud_.empty() ? cached_global_cloud_ : live_preview_cloud_;
    }
    if (is_cslam_enabled_.load() && cslam_engine_) {
        auto peer_pts = cslam_engine_->buildAlignedPeerPointCloud(100000);
        cloud.insert(cloud.end(), peer_pts.begin(), peer_pts.end());
    }
    return cloud;
}

std::vector<core::SlamState> DesktopSessionController::currentTrajectory() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto traj = (using_carina_vio_ && !vio_trajectory_.empty()) ? vio_trajectory_ : cached_trajectory_;
    if (is_cslam_enabled_.load() && cslam_engine_) {
        auto pt = cslam_engine_->getAlignedPeerTrajectories();
        traj.insert(traj.end(), pt.begin(), pt.end());
    }
    return traj;
}

quality::ScanQualityReport DesktopSessionController::latestQualityReport() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latest_quality_;
}

quality::FloorPlanGrid2D DesktopSessionController::latestFloorPlan() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latest_floor_plan_;
}

slam::AvSlamRuntimeStats DesktopSessionController::currentAvSlamStats() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return cached_avslam_stats_;
}

core::ExtrinsicCalibrationProfile DesktopSessionController::currentCalibrationProfile() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return calib_profile_;
}

std::vector<backend::SurveyControlPoint> DesktopSessionController::controlPoints() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return control_points_;
}

size_t DesktopSessionController::autoDetectControlPoints() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto detected = backend::ControlPointManager::autoDetectSurveyTargets(cached_global_cloud_, 12);
    size_t added = 0;
    for (auto& cp : detected) {
        bool dup = false;
        for (const auto& ex : control_points_) {
            if ((ex.measured_scan_pos_m - cp.measured_scan_pos_m).norm() < 0.30) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            char buf[32]{};
            std::snprintf(buf, sizeof(buf), "CP-%02zu", control_points_.size() + 1);
            cp.unique_id = buf;
            control_points_.push_back(cp);
            added++;
        }
    }
    return added;
}

bool DesktopSessionController::pickControlPointFromRay(const math::Vec3d& ray_origin,
                                                       const math::Vec3d& ray_dir_unit,
                                                       const std::string& suggested_id) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    math::Vec3d center;
    if (!backend::ControlPointManager::pickAndRefineTargetCenter(
            cached_global_cloud_, ray_origin, ray_dir_unit, center, 0.30)) {
        return false;
    }
    backend::SurveyControlPoint cp;
    if (!suggested_id.empty()) {
        cp.unique_id = suggested_id;
    } else {
        char buf[32]{};
        std::snprintf(buf, sizeof(buf), "CP-%02zu", control_points_.size() + 1);
        cp.unique_id = buf;
    }
    cp.measured_scan_pos_m = center;
    cp.verified_by_user = true;
    cp.detection_confidence = 1.0;
    cp.source = "POST_STAKE";
    control_points_.push_back(cp);
    return true;
}

void DesktopSessionController::updateControlPoint(size_t index, const backend::SurveyControlPoint& updated) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (index < control_points_.size()) {
        control_points_[index] = updated;
    }
}

void DesktopSessionController::removeControlPoint(size_t index) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (index < control_points_.size()) {
        control_points_.erase(control_points_.begin() + static_cast<ptrdiff_t>(index));
    }
}

bool DesktopSessionController::saveControlPoints() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (active_scan_dir_.empty()) return false;
    return backend::ControlPointManager::saveControlPointsCsv(
        (fs::path(active_scan_dir_) / "control_points.csv").string(), control_points_);
}

size_t DesktopSessionController::importCivilControlCsv(const std::string& csv_path) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return backend::ControlPointManager::importCivilCoordinatesCsv(csv_path, control_points_);
}

backend::ControlPointAlignmentResult DesktopSessionController::alignActiveScanToCivilCoordinates() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto res = backend::ControlPointManager::solveCivilAlignment(control_points_);
    if (!res.success) return res;

    // Transform entire point cloud, submap keyframes, and control points into Civil Coordinates!
    for (auto& pt : cached_global_cloud_) {
        math::Vec3d pw = res.T_target_source.transform(math::Vec3d(pt.x, pt.y, pt.z));
        pt.x = pw.x; pt.y = pw.y; pt.z = pw.z;
    }
    for (auto& sm : pose_graph_.getMutableSubmaps()) {
        sm.T_world_keyframe = res.T_target_source * sm.T_world_keyframe;
    }
    for (auto& cp : control_points_) {
        cp.measured_scan_pos_m = res.T_target_source.transform(cp.measured_scan_pos_m);
    }
    if (!active_scan_dir_.empty()) {
        backend::ControlPointManager::saveControlPointsCsv(
            (fs::path(active_scan_dir_) / "control_points.csv").string(), control_points_);
    }
    return res;
}

backend::ControlPointAlignmentResult DesktopSessionController::alignOtherScanByTiePoints(
    const std::string& other_scan_dir) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::vector<backend::SurveyControlPoint> other_cps;
    fs::path cp_file = fs::path(other_scan_dir) / "control_points.csv";
    if (!backend::ControlPointManager::loadControlPointsCsv(cp_file.string(), other_cps)) {
        backend::ControlPointAlignmentResult err;
        err.message = "No control_points.csv found in " + other_scan_dir;
        return err;
    }
    return backend::ControlPointManager::solveMultiScanTiePointAlignment(control_points_, other_cps);
}

std::vector<ExtraLidarSourceConfig> DesktopSessionController::extraLidarConfigs() const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    return extra_lidar_configs_;
}

void DesktopSessionController::addExtraLidarConfig() {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    size_t idx = extra_lidar_configs_.size() + 2;
    ExtraLidarSourceConfig cfg;
    cfg.id = "lidar_" + std::to_string(idx);
    cfg.sensor_ip = "192.168.1." + std::to_string(199 + idx);
    cfg.msop_port = static_cast<uint16_t>(6699 + (idx - 1));
    cfg.difop_port = static_cast<uint16_t>(7788 + (idx - 1));
    cfg.imu_port = static_cast<uint16_t>(6688 + (idx - 1));
    extra_lidar_configs_.push_back(cfg);
}

void DesktopSessionController::updateExtraLidarConfig(size_t index, const ExtraLidarSourceConfig& cfg) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_lidar_configs_.size()) extra_lidar_configs_[index] = cfg;
}

void DesktopSessionController::removeExtraLidarConfig(size_t index) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_lidar_configs_.size()) {
        extra_lidar_configs_.erase(extra_lidar_configs_.begin() + static_cast<ptrdiff_t>(index));
    }
}

std::unordered_map<std::string, slam::LidarExtrinsicCalibStatus> DesktopSessionController::lidarExtrinsicStatuses() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return cached_lidar_ext_statuses_;
}

void DesktopSessionController::resetLidarAutoCalibration(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    agnostic_engine_.resetLidarExtrinsicCalibration(sensor_id);
}

std::vector<ExtraCameraSourceConfig> DesktopSessionController::extraCameraConfigs() const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    return extra_camera_configs_;
}

void DesktopSessionController::addExtraCameraConfig(const std::string& camera_name) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    size_t idx = extra_camera_configs_.size() + 2;
    ExtraCameraSourceConfig cfg;
    cfg.id = "cam_" + std::to_string(idx);
    cfg.camera_name = camera_name;
    extra_camera_configs_.push_back(cfg);
}

void DesktopSessionController::updateExtraCameraConfig(size_t index, const ExtraCameraSourceConfig& cfg) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_camera_configs_.size()) extra_camera_configs_[index] = cfg;
}

void DesktopSessionController::removeExtraCameraConfig(size_t index) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_camera_configs_.size()) {
        extra_camera_configs_.erase(extra_camera_configs_.begin() + static_cast<ptrdiff_t>(index));
    }
}

ExtraCameraSourceConfig DesktopSessionController::primaryCameraExtrinsicConfig() const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    ExtraCameraSourceConfig cfg;
    cfg.id = "cam_1 (Primary)";
    cfg.camera_name = camera_.exactCameraNameOverride().empty()
        ? camera_.activeCameraName()
        : camera_.exactCameraNameOverride();
    cfg.enabled = (sensor_toggles_.rgb_mode != SensorSelectionMode::DISABLED_NONE);
    cfg.roll_deg = primary_cam_roll_deg_;
    cfg.pitch_deg = primary_cam_pitch_deg_;
    cfg.yaw_deg = primary_cam_yaw_deg_;
    cfg.tx = primary_cam_tx_;
    cfg.ty = primary_cam_ty_;
    cfg.tz = primary_cam_tz_;
    return cfg;
}

void DesktopSessionController::setPrimaryCameraExtrinsicConfig(const ExtraCameraSourceConfig& cfg) {
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        primary_cam_roll_deg_ = cfg.roll_deg;
        primary_cam_pitch_deg_ = cfg.pitch_deg;
        primary_cam_yaw_deg_ = cfg.yaw_deg;
        primary_cam_tx_ = cfg.tx;
        primary_cam_ty_ = cfg.ty;
        primary_cam_tz_ = cfg.tz;
        has_calibrated_primary_cam_pose_ = true;
    }
    const math::SO3d R_rig_cam0 =
        math::SO3d::exp(math::Vec3d(0.0, 0.0, cfg.yaw_deg * math::kDegToRad)) *
        math::SO3d::exp(math::Vec3d(0.0, cfg.pitch_deg * math::kDegToRad, 0.0)) *
        math::SO3d::exp(math::Vec3d(cfg.roll_deg * math::kDegToRad, 0.0, 0.0));
    const math::SE3d T_rig_cam0(R_rig_cam0, math::Vec3d(cfg.tx, cfg.ty, cfg.tz));
    math::Mat3d R_opt_flu = math::Mat3d::Zero();
    R_opt_flu(0, 1) = -1.0; R_opt_flu(1, 2) = -1.0; R_opt_flu(2, 0) = 1.0;
    const math::SE3d T_opt_flu(math::SO3d(R_opt_flu), math::Vec3d(0.0, 0.0, 0.0));
    std::lock_guard<std::mutex> lock(state_mutex_);
    calib_profile_.T_cam_lidar = T_opt_flu * T_rig_cam0.inverse();
    calib_profile_.verified = true;
    calib_profile_.confidence_score = 0.90;
    std::lock_guard<std::mutex> elock(engine_mutex_);
    agnostic_engine_.setExtrinsicCalibration(calib_profile_);
}

std::string DesktopSessionController::autoDetectMultiCameraExtrinsics() {
    std::vector<ExtraCameraSourceConfig> cfgs;
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        cfgs = extra_camera_configs_;
    }
    if (cfgs.empty()) {
        return "Add at least 1 extra camera first.";
    }

    // Gather live frames: Primary camera (Cam 0) + all enabled extra cameras (Cam 1..N)
    std::vector<core::RgbFrame> frames;
    std::vector<size_t> extra_idx_map;
    {
        std::lock_guard<std::mutex> lk(mono_rgb_mutex_);
        if (latest_standalone_rgb_.has_value() && !latest_standalone_rgb_->gray_bytes.empty()) {
            frames.push_back(*latest_standalone_rgb_);
        }
    }
    if (frames.empty()) {
        // Not currently scanning: briefly open primary camera to grab 1 frame
        std::mutex gm;
        core::RgbFrame grabbed;
        bool got = false;
        DesktopCameraCapture tmp_cam;
        const std::string primary_override = camera_.exactCameraNameOverride();
        if (!primary_override.empty()) {
            tmp_cam.setExactCameraNameOverride(primary_override);
        }
        tmp_cam.setFrameCallback([&](const core::RgbFrame& f) {
            std::lock_guard<std::mutex> lk(gm);
            if (!got && !f.gray_bytes.empty()) { grabbed = f; got = true; }
        });
        tmp_cam.start(15);
        for (int w = 0; w < 40 && !got; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        tmp_cam.stop();
        if (got) frames.push_back(std::move(grabbed));
    }
    if (frames.empty()) {
        return "Could not capture a frame from Primary camera.";
    }

    for (size_t i = 0; i < cfgs.size(); ++i) {
        if (!cfgs[i].enabled || cfgs[i].camera_name.empty()) continue;
        core::RgbFrame ex_frame;
        bool got = false;
        {
            std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
            auto it = extra_camera_latest_.find(cfgs[i].id);
            if (it != extra_camera_latest_.end() && !it->second.gray_bytes.empty()) {
                ex_frame = it->second;
                got = true;
            }
        }
        if (!got) {
            std::mutex gm;
            DesktopCameraCapture tmp_ex;
            tmp_ex.setExactCameraNameOverride(cfgs[i].camera_name);
            tmp_ex.setFrameCallback([&](const core::RgbFrame& f) {
                std::lock_guard<std::mutex> lk(gm);
                if (!got && !f.gray_bytes.empty()) { ex_frame = f; got = true; }
            });
            tmp_ex.start(15);
            for (int w = 0; w < 40 && !got; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(50));
            tmp_ex.stop();
        }
        if (got) {
            frames.push_back(std::move(ex_frame));
            extra_idx_map.push_back(i);
        }
    }

    if (frames.size() < 2) {
        return "Need >= 2 live camera streams to auto-detect angles.";
    }

    std::vector<calibration::MultiCamExtrinsicEstimate> ests;
    if (!calibration::CameraLensCalibrator::autoCalibrateMultiCamAngles(frames, ests, true) ||
        ests.size() != frames.size()) {
        return "Overlap calibration failed (check lens visibility).";
    }

    std::ostringstream oss;
    oss << "Auto-Calibrated (" << frames.size() << " cams, Pitch=" << static_cast<int>(std::round(-ests[0].pitch_deg)) << " deg up): ";
    {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        primary_cam_roll_deg_ = ests[0].roll_deg;
        primary_cam_pitch_deg_ = ests[0].pitch_deg;
        primary_cam_yaw_deg_ = ests[0].yaw_deg;
        primary_cam_tx_ = ests[0].tx_m;
        primary_cam_ty_ = ests[0].ty_m;
        primary_cam_tz_ = ests[0].tz_m;
        has_calibrated_primary_cam_pose_ = true;

        for (size_t k = 0; k < extra_idx_map.size(); ++k) {
            const size_t ci = extra_idx_map[k];
            const auto& e = ests[k + 1];
            if (ci < extra_camera_configs_.size()) {
                extra_camera_configs_[ci].roll_deg = e.roll_deg;
                extra_camera_configs_[ci].pitch_deg = e.pitch_deg;
                extra_camera_configs_[ci].yaw_deg = e.yaw_deg;
                extra_camera_configs_[ci].tx = e.tx_m;
                extra_camera_configs_[ci].ty = e.ty_m;
                extra_camera_configs_[ci].tz = e.tz_m;
                oss << extra_camera_configs_[ci].id << "=Yaw" << static_cast<int>(std::round(e.yaw_deg))
                    << "deg(ZNCC=" << static_cast<int>(std::round(e.overlap_zncc * 100.0)) << "%) ";
            }
        }
    }
    // Also update Primary Camera's LiDAR colorization extrinsic T_cam_lidar (Optical RDF from LiDAR FLU)!
    {
        const math::SO3d R_rig_cam0 =
            math::SO3d::exp(math::Vec3d(0.0, 0.0, ests[0].yaw_deg * math::kDegToRad)) *
            math::SO3d::exp(math::Vec3d(0.0, ests[0].pitch_deg * math::kDegToRad, 0.0)) *
            math::SO3d::exp(math::Vec3d(ests[0].roll_deg * math::kDegToRad, 0.0, 0.0));
        const math::SE3d T_rig_cam0(R_rig_cam0, math::Vec3d(ests[0].tx_m, ests[0].ty_m, ests[0].tz_m));
        math::Mat3d R_opt_flu = math::Mat3d::Zero();
        R_opt_flu(0, 1) = -1.0; R_opt_flu(1, 2) = -1.0; R_opt_flu(2, 0) = 1.0;
        const math::SE3d T_opt_flu(math::SO3d(R_opt_flu), math::Vec3d(0.0, 0.0, 0.0));
        std::lock_guard<std::mutex> lock(state_mutex_);
        calib_profile_.T_cam_lidar = T_opt_flu * T_rig_cam0.inverse();
        calib_profile_.verified = true;
        calib_profile_.confidence_score = 0.90;
        std::lock_guard<std::mutex> elock(engine_mutex_);
        agnostic_engine_.setExtrinsicCalibration(calib_profile_);
    }
    return oss.str();
}

std::vector<ExtraGnssRtkConfig> DesktopSessionController::extraGnssConfigs() const {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    return extra_gnss_configs_;
}

void DesktopSessionController::addExtraGnssConfig(const std::string& serial_port) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    ExtraGnssRtkConfig cfg;
    cfg.id = "rtk_" + std::to_string(extra_gnss_configs_.size() + 2);
    cfg.serial_port = serial_port.empty() ? "COM6" : serial_port;
    cfg.use_for_imu = false;
    cfg.use_for_rtk = true;
    extra_gnss_configs_.push_back(cfg);
}

void DesktopSessionController::updateExtraGnssConfig(size_t index, const ExtraGnssRtkConfig& cfg) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_gnss_configs_.size()) extra_gnss_configs_[index] = cfg;
}

void DesktopSessionController::removeExtraGnssConfig(size_t index) {
    std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
    if (index < extra_gnss_configs_.size()) {
        extra_gnss_configs_.erase(extra_gnss_configs_.begin() + static_cast<ptrdiff_t>(index));
    }
}

SmartOptimizeRecommendation DesktopSessionController::computeOptimalSensorRecommendation(
    bool respect_manual_disables) const {
    SmartOptimizeRecommendation rec;
    rec.online_enhanced = hw_manager_.isOnline();

    const bool lidar_allowed = !respect_manual_disables || (sensor_toggles_.lidar_mode != SensorSelectionMode::DISABLED_NONE);
    const bool depth_allowed = !respect_manual_disables || (sensor_toggles_.depth_mode != SensorSelectionMode::DISABLED_NONE);
    const bool rgb_allowed   = !respect_manual_disables || (sensor_toggles_.rgb_mode != SensorSelectionMode::DISABLED_NONE);
    const bool imu_allowed   = !respect_manual_disables || (sensor_toggles_.imu_mode != SensorSelectionMode::DISABLED_NONE);
    const bool gnss_allowed  = !respect_manual_disables || (sensor_toggles_.gnss_mode != SensorSelectionMode::DISABLED_NONE);

    auto hw = hw_manager_.detectedDevices();
    bool has_lidar = false, has_depth = false, has_rgb = false;
    std::string depth_label = "Depth Camera (Orbbec Gemini 336L)";
    for (const auto& d : hw) {
        if (d.matched_registry) {
            if (d.registry_entry.capabilities & slam::SENSOR_LIDAR) has_lidar = true;
            if (d.registry_entry.capabilities & slam::SENSOR_DEPTH_CAMERA) {
                has_depth = true;
                if (d.registry_entry.device_id.find("viture") != std::string::npos) {
                    depth_label = "Stereo Depth (VITURE Luma Ultra XR 136mm)";
                } else {
                    depth_label = "Depth Camera (" + d.registry_entry.display_name + ")";
                }
            }
            if (d.registry_entry.capabilities & slam::SENSOR_RGB_CAMERA) has_rgb = true;
        }
    }
    if (!has_depth && host_imu_.hasVitureStereoDepth()) {
        has_depth = true;
        depth_label = "Stereo Depth (VITURE Luma Ultra XR 136mm)";
    }

    if (lidar_allowed && has_lidar)      rec.recommended_primary = "LiDAR (RoboSense Airy)";
    else if (depth_allowed && has_depth) rec.recommended_primary = depth_label;
    else if (rgb_allowed && has_rgb)     rec.recommended_primary = "Monocular RGB Camera";
    else                                 rec.recommended_primary = "None Enabled";

    if (!imu_allowed) {
        rec.recommended_imu = "Disabled by User (None)";
    } else {
        auto imus = availableImuSources();
        rec.recommended_imu = "Optical-Flow Gyro Fallback";
        for (const auto& imu : imus) {
            if (imu.id == "airy_imu" && (!lidar_allowed || !has_lidar)) continue;
            if (imu.id == "inertial_sense_imu" && inertial_sense_.enumerateCandidatePorts().empty()) continue;
            rec.recommended_imu = imu.display_name + " (Prio " + std::to_string(imu.priority) + ")";
            break;
        }
    }

    if (!gnss_allowed) {
        rec.recommended_rtk = "Disabled by User (None)";
    } else {
        auto ports = inertial_sense_.enumerateCandidatePorts();
        rec.recommended_rtk = ports.empty() ? "Auto Standby (Dual-RTK ready on USB Serial)"
                                            : ("Inertial Sense Dual RTK (" + ports.front().port_name + ")");
    }

    rec.summary = std::string(rec.online_enhanced ? "[ONLINE SMART] " : "[OFFLINE SMART] ") +
                  "Primary: " + rec.recommended_primary +
                  " | IMU: " + rec.recommended_imu +
                  " | RTK: " + rec.recommended_rtk;
    return rec;
}

SmartOptimizeRecommendation DesktopSessionController::applySmartSensorOptimization(bool preserve_manual_disables) {
    refreshDetectedHardware();
    if (!preserve_manual_disables) {
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_device_name.clear();
        camera_.setExactCameraNameOverride("");
        sensor_toggles_.depth_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.depth_source_id.clear();
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.imu_source_id.clear();
        sensor_toggles_.gnss_mode = SensorSelectionMode::AUTO;
    } else {
        // Keep manually disabled sensors OFF, reset remaining enabled sensors to AUTO optimal ranking
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
        if (sensor_toggles_.rgb_mode == SensorSelectionMode::ENABLED_SPECIFIC) {
            sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
            sensor_toggles_.rgb_device_name.clear();
            camera_.setExactCameraNameOverride("");
        }
        if (sensor_toggles_.imu_mode == SensorSelectionMode::ENABLED_SPECIFIC) {
            sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
            sensor_toggles_.imu_source_id.clear();
        }
    }
    return computeOptimalSensorRecommendation(preserve_manual_disables);
}

void DesktopSessionController::setHostPlatform(const std::string& host_id) {
    active_host_platform_id_ = host_id;
    refreshCachedSensorLists();
    auto cams = availableCameraNames();

    auto ensureRtkReceiver = [&](const std::string& rtk_id, uint16_t udp_port, bool enable_it) {
        std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
        for (auto& g : extra_gnss_configs_) {
            if (g.id == rtk_id) {
                g.enabled = enable_it;
                g.udp_port = udp_port;
                g.use_for_imu = enable_it;
                g.use_for_rtk = enable_it;
                return;
            }
        }
        if (enable_it) {
            ExtraGnssRtkConfig cfg;
            cfg.id = rtk_id;
            cfg.enabled = true;
            cfg.udp_port = udp_port;
            cfg.parent_rig_id = "lidar_1";
            cfg.use_for_imu = true;
            cfg.use_for_rtk = true;
            extra_gnss_configs_.push_back(cfg);
        }
    };

    if (host_id == "windows_host" || host_id == "linux_host" || host_id == "desktop_generic_host") {
#if defined(_WIN32)
        active_host_platform_id_ = "windows_host";
        active_host_platform_name_ = "This Windows PC";
#else
        active_host_platform_id_ = "linux_host";
        active_host_platform_name_ = "This Linux / Jetson Host";
#endif
        setActiveDeviceProfile("desktop_generic_host");
        // Default: enable Internal Camera 1 (external LiDAR/Depth/IMU/RTK remain freely toggleable in Sensors)
        sensor_toggles_.lidar_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.depth_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.imu_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.gnss_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
        if (!cams.empty()) {
            setRgbSelection(SensorSelectionMode::ENABLED_SPECIFIC, cams.front());
        } else {
            setRgbSelection(SensorSelectionMode::AUTO);
        }
    } else if (host_id == "scanar_mono_airy") {
        active_host_platform_name_ = "AV ScanAR";
        setActiveDeviceProfile("scanar_mono_airy");
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.depth_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.gnss_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
    } else if (host_id == "scanar_m_mobile_airy" || host_id == "scanar_m") {
        active_host_platform_id_ = "scanar_m_mobile_airy";
        active_host_platform_name_ = "AV ScanAR M";
        setActiveDeviceProfile("scanar_m_mobile_airy");
        setUniversalSensorProfile("ios_mounted_airy");
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.gnss_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
    } else if (host_id == "scanar_v4_airy_336l_usb" || host_id == "scanar_v4") {
        active_host_platform_id_ = "scanar_v4_airy_336l_usb";
        active_host_platform_name_ = "AV ScanAR Stereo";
        setActiveDeviceProfile("scanar_v4_airy_336l_usb");
        setUniversalSensorProfile("scanar_v4_airy_336l");
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.depth_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.gnss_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
    } else if (host_id == "scanar_dual_rtk_uins3") {
        active_host_platform_name_ = "AV ScanAR Dual RTK (uINS-3)";
        setActiveDeviceProfile("scanar_dual_rtk_uins3");
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.depth_mode = SensorSelectionMode::DISABLED_NONE;
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.gnss_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
        ensureRtkReceiver("uins3_rtk", 7790, true);
        ensureRtkReceiver("imx5_rtk", 7791, false);
    } else if (host_id == "scanar_stereo_dual_rtk_imx5") {
        active_host_platform_name_ = "AV ScanAR Stereo Dual RTK (IMX-5)";
        setActiveDeviceProfile("scanar_stereo_dual_rtk_imx5");
        setUniversalSensorProfile("scanar_v4_airy_336l");
        sensor_toggles_.lidar_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.rgb_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.depth_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.imu_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.gnss_mode = SensorSelectionMode::AUTO;
        sensor_toggles_.primary_geometry = PrimaryGeometrySensorMode::AUTO_BEST;
        ensureRtkReceiver("imx5_rtk", 7791, true);
        ensureRtkReceiver("uins3_rtk", 7790, false);
    }
}

void DesktopSessionController::setLidar1Model(const std::string& m) {
    lidar1_model_ = m;
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (m == "Livox Mid-360") {
        agnostic_engine_.setSensorRigConfig(sensors::GenericSensorRigConfig::presetLivoxMid360());
    } else if (m == "Ouster OS0/OS1") {
        agnostic_engine_.setSensorRigConfig(sensors::GenericSensorRigConfig::presetOusterOs0());
    } else if (m == "RoboSense Airy" || m == "Auto") {
        agnostic_engine_.setSensorRigConfig(sensors::GenericSensorRigConfig::fromAiryFactoryCalibration(factory_calib_));
    }
}

std::string DesktopSessionController::autoDetectLidarSlot(const std::string& lidar_id, const std::string& transport) {
    refreshDetectedHardware();
    if (transport == "USB") {
        auto hw = detectedHardwareDevices();
        for (const auto& d : hw) {
            if (d.matched_registry && (d.registry_entry.capabilities & slam::SENSOR_LIDAR)) {
                return "Detected USB LiDAR: " + d.registry_entry.display_name;
            }
        }
        return "No USB LiDAR detected. Switch transport to Ethernet or enter manual ports.";
    }
    auto disc_ips = udp_receiver_ ? udp_receiver_->discoveredSourceIps() : std::vector<std::string>{};
    auto diag = runAiryDiagnostics();
    if (!disc_ips.empty()) {
        std::string picked = (lidar_id == "lidar_1" || disc_ips.size() == 1) ? disc_ips.front() : disc_ips[1];
        if (lidar_id == "lidar_1") {
            auto ncfg = currentNetworkConfig();
            ncfg.sensor_ip = picked;
            updateNetworkConfig(ncfg);
            setLidar1Model("RoboSense Airy");
        } else {
            std::lock_guard<std::mutex> lk(multi_sensor_mutex_);
            for (auto& c : extra_lidar_configs_) {
                if (c.id == lidar_id) {
                    c.sensor_ip = picked;
                    c.transport = "Ethernet";
                    c.model = "RoboSense Airy";
                    break;
                }
            }
        }
        return "Auto-detected Ethernet LiDAR at " + picked + " (RoboSense Airy)";
    }
    if (diag.http_reachable || diag.difop_received) {
        return "Detected Ethernet LiDAR at " + net_config_.sensor_ip + " (DIFOP " +
               std::string(diag.difop_received ? "ACTIVE" : "WAITING") + ")";
    }
    return "No Ethernet LiDAR detected automatically. Verify cable/subnet or enter IP & MSOP/DIFOP/IMU ports manually.";
}

}  // namespace desktop
}  // namespace avscan
