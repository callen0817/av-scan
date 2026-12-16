#pragma once

#include "avscan/core/Types.hpp"
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace avscan {
namespace desktop {

// Zero-external-SDK cross-platform UVC RGB camera capture (Windows Media Foundation / Linux V4L2).
// Automatically prefers Orbbec Gemini 336L / ScanAR USB-C cameras when connected.
class DesktopCameraCapture {
public:
    using FrameCallback = std::function<void(const core::RgbFrame&)>;

    DesktopCameraCapture() = default;
    ~DesktopCameraCapture();

    void setPreferredCameraHint(const std::string& name_hint,
                                const core::CameraIntrinsics& fallback_intrinsics);
    void setExactCameraNameOverride(const std::string& exact_name); // Empty = auto-score
    std::string exactCameraNameOverride() const;
    void setFrameCallback(FrameCallback cb);

    std::vector<std::string> enumerateCameraNames() const;
    static std::string resolveSymbolicLinkForLabel(const std::string& display_label);

    bool start(int target_fps = 30);
    void stop();

    bool isRunning() const { return running_.load(); }
    bool hasWorkerExited() const { return !worker_exited_ || worker_exited_->load(); }
    uint64_t framesDelivered() const { return frames_delivered_.load(); }
    double measuredFps() const { return measured_fps_.load(); }
    std::string activeCameraName() const;
    std::string statusSummary() const;

private:
    void captureLoop(std::shared_ptr<std::atomic<bool>> run_flag,
                     std::shared_ptr<std::atomic<bool>> exited_flag);

    std::atomic<bool> running_{false};
    std::shared_ptr<std::atomic<bool>> run_flag_;
    std::shared_ptr<std::atomic<bool>> worker_exited_;
    std::atomic<uint64_t> frames_delivered_{0};
    std::atomic<double> measured_fps_{0.0};
    std::thread worker_;

    mutable std::mutex mutex_;
    std::string preferred_hint_{"Gemini"};
    std::string exact_camera_override_;
    core::CameraIntrinsics fallback_intrinsics_{};
    std::string active_camera_name_{"None"};
    std::string status_summary_{"IDLE"};
    FrameCallback on_frame_;
    int target_fps_{30};
    void* active_mf_source_{nullptr};
};

}  // namespace desktop
}  // namespace avscan
