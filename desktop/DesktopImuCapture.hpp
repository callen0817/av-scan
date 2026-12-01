#pragma once

#include "avscan/core/Types.hpp"
#include "avscan/sensors/IDepthProvider.hpp"
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace avscan {
namespace desktop {

struct DetectedImuInfo {
    std::string id;          // e.g. "host_sensor_imu", "orbbec_336l_imu", "viture_xr_imu"
    std::string display_name;
    int priority{0};         // higher = preferred when auto-selecting
    bool streaming_supported{true};
};

// Hardware-calibrated 6-DoF VIO pose from VITURE Carina SDK (libcarina_vio.so),
// already converted from OpenGL (+X right, +Y up, +Z back) to AV-SLAM FLU (+X fwd, +Y left, +Z up).
struct CarinaVioPose {
    double timestamp_sec{0.0};
    math::SE3d T_world_body{math::SE3d::Identity()};
    bool stable{false};
    bool valid{false};
};

// Zero-SDK cross-platform Desktop IMU Capture (plus VITURE Carina 6-DoF VIO & Monochrome Stereo Depth):
// - VITURE Luma Ultra XR: 775 Hz Carina IMU + hardware 6-DoF VIO + 135.8 mm monochrome stereo pair -> metric DepthFrame
// - Orbbec Gemini 336L: 200 Hz hardware IMU (via OrbbecSDK when compiled in)
// - Windows: native Windows Sensor API (ISensorManager: Accelerometer3D + Gyrometer3D)
// - Linux/Jetson: native /sys/bus/iio/devices accelerometer + gyroscope polling.
class DesktopImuCapture {
public:
    using ImuCallback = std::function<void(const core::ImuMeasurement&)>;
    using DepthCallback = std::function<void(const sensors::DepthFrame&)>;
    using VioDepthCallback = std::function<void(const sensors::DepthFrame&, const CarinaVioPose&)>;

    DesktopImuCapture() = default;
    ~DesktopImuCapture();

    void setImuCallback(ImuCallback cb);
    void setDepthCallback(DepthCallback cb);
    void setVioDepthCallback(VioDepthCallback cb);
    std::vector<DetectedImuInfo> enumerateAvailableImus() const;
    bool hasVitureStereoDepth() const;
    bool start(const std::string& preferred_imu_id = "");
    void stop();
    bool isRunning() const { return running_.load(); }
    bool isStereoDepthActive() const { return stereo_depth_active_.load(); }
    bool isCarinaVioActive() const { return carina_vio_active_.load(); }
    CarinaVioPose latestVioPose() const;
    std::string statusSummary() const;
    std::string depthStatusSummary() const;
    uint64_t samplesDelivered() const { return samples_delivered_.load(); }
    uint64_t depthFramesDelivered() const { return depth_frames_delivered_.load(); }

private:
    void captureLoop(std::string preferred_imu_id);

    mutable std::mutex mutex_;
    ImuCallback on_imu_;
    DepthCallback on_depth_;
    VioDepthCallback on_vio_depth_;
    CarinaVioPose latest_vio_pose_{};
    std::string status_summary_{"IDLE"};
    std::string depth_status_summary_{"IDLE"};
    std::atomic<bool> running_{false};
    std::atomic<bool> stereo_depth_active_{false};
    std::atomic<bool> carina_vio_active_{false};
    std::atomic<uint64_t> samples_delivered_{0};
    std::atomic<uint64_t> depth_frames_delivered_{0};
    std::thread worker_;
};

}  // namespace desktop
}  // namespace avscan
