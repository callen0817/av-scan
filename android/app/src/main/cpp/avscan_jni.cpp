#include <jni.h>
#include <android/log.h>
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include "avscan/core/DeviceMountProfile.hpp"
#include "avscan/cslam/CollaborativeSlamEngine.hpp"
#include "avscan/cslam/CollaborativeTransport.hpp"
#include "avscan/sensors/AiryUdpReceiver.hpp"
#include "avscan/sensors/GnssRtkReceiver.hpp"
#include "avscan/backend/ControlPointManager.hpp"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {

using namespace avscan;

struct AndroidAvScanContext {
    std::mutex mutex;
    slam::SensorAgnosticSlamEngine engine;
    sensors::AiryUdpReceiver airy_rx;
    sensors::GnssRtkProcessor gnss;
    std::unique_ptr<cslam::CollaborativeSlamEngine> cslam;
    std::unique_ptr<cslam::CollaborativeLanTransport> cslam_lan;

    core::RgbFrame latest_rear_rgb;
    core::RgbFrame latest_front_rgb;
    std::vector<core::ImuMeasurement> imu_buf;
    std::vector<core::LidarPointXYZIRT> cloud_preview;
    std::atomic<bool> scanning{false};
    bool dual_front_rear_enabled{true};
    uint64_t seq{0};

    AndroidAvScanContext() {
        cslam = std::make_unique<cslam::CollaborativeSlamEngine>(
            "android_avscan", "AV Scan Android",
            cslam::PeerPlatform::LINUX, cslam::PeerApp::AV_SLAM);
        cslam_lan = std::make_unique<cslam::CollaborativeLanTransport>();
        core::DeviceProfileRegistry::instance().setActiveProfile("android_generic_airy_handheld");
        engine.setExtrinsicCalibration(core::DeviceProfileRegistry::instance().activeExtrinsics());
    }
};

std::unique_ptr<AndroidAvScanContext> g_ctx;

double nowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeInit(JNIEnv*, jobject) {
    if (!g_ctx) g_ctx = std::make_unique<AndroidAvScanContext>();
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeSetDualFrontRear(JNIEnv*, jobject, jboolean enabled) {
    if (!g_ctx) return;
    std::lock_guard<std::mutex> lk(g_ctx->mutex);
    g_ctx->dual_front_rear_enabled = (enabled == JNI_TRUE);
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeStartScan(JNIEnv*, jobject, jboolean enableAiryUdp) {
    if (!g_ctx) return;
    std::lock_guard<std::mutex> lk(g_ctx->mutex);
    g_ctx->engine.reset();
    g_ctx->cloud_preview.clear();
    g_ctx->imu_buf.clear();
    g_ctx->scanning.store(true);
    if (enableAiryUdp == JNI_TRUE) {
        g_ctx->airy_rx.start();
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeStopScan(JNIEnv*, jobject) {
    if (!g_ctx) return;
    g_ctx->scanning.store(false);
    g_ctx->airy_rx.stop();
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativePushImu(
    JNIEnv*, jobject, jdouble tsSec, jdouble ax, jdouble ay, jdouble az, jdouble gx, jdouble gy, jdouble gz) {
    if (!g_ctx || !g_ctx->scanning.load()) return;
    std::lock_guard<std::mutex> lk(g_ctx->mutex);
    core::ImuMeasurement m;
    m.timestamp_sec = tsSec;
    m.accel_mps2 = {ax, ay, az};
    m.gyro_rads  = {gx, gy, gz};
    g_ctx->imu_buf.push_back(m);
    if (g_ctx->imu_buf.size() > 160) g_ctx->imu_buf.erase(g_ctx->imu_buf.begin());
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativePushRgbFrame(
    JNIEnv* env, jobject, jint camIndex, jint width, jint height, jdouble tsSec, jbyteArray rgbBytes) {
    if (!g_ctx || !g_ctx->scanning.load() || !rgbBytes) return;
    jsize len = env->GetArrayLength(rgbBytes);
    if (len < width * height * 3) return;

    core::RgbFrame f;
    f.timestamp_sec = tsSec;
    f.intrinsics.width = width;
    f.intrinsics.height = height;
    f.intrinsics.fx = width * 0.78;
    f.intrinsics.fy = f.intrinsics.fx;
    f.intrinsics.cx = width * 0.5;
    f.intrinsics.cy = height * 0.5;
    f.rgb_bytes.resize(static_cast<size_t>(width * height * 3));
    env->GetByteArrayRegion(rgbBytes, 0, width * height * 3, reinterpret_cast<jbyte*>(f.rgb_bytes.data()));
    f.gray_bytes.resize(static_cast<size_t>(width * height));
    for (int i = 0; i < width * height; ++i) {
        f.gray_bytes[i] = static_cast<uint8_t>((77 * f.rgb_bytes[i * 3] + 150 * f.rgb_bytes[i * 3 + 1] + 29 * f.rgb_bytes[i * 3 + 2]) >> 8);
    }

    std::lock_guard<std::mutex> lk(g_ctx->mutex);
    if (camIndex == 1) {
        g_ctx->latest_front_rgb = std::move(f);
        return;
    }

    // Rear camera (camIndex == 0) drives sensor-agnostic bundle + attaches Front camera as extra_rgb_frames[0]!
    slam::UniversalSensorBundle ub;
    ub.sequence_id = ++g_ctx->seq;
    ub.timestamp_sec = tsSec;
    ub.rgb_frame = f;
    ub.imu_measurements = g_ctx->imu_buf;
    g_ctx->imu_buf.clear();

    if (g_ctx->dual_front_rear_enabled && !g_ctx->latest_front_rgb.rgb_bytes.empty()) {
        slam::ExtrinsicRgbInput front_in;
        front_in.sensor_id = "front_cam";
        front_in.frame = g_ctx->latest_front_rgb;
        // Front camera faces opposite rear camera (180-deg yaw around Z)
        front_in.T_cam_lidar = math::SE3d(math::SO3d::exp(math::Vec3d(0.0, 0.0, 3.14159265358979323846)), math::Vec3d(0, 0, 0));
        ub.extra_rgb_frames.push_back(std::move(front_in));
    }

    core::LidarFrame body_f, world_f;
    slam::EstimatorMetrics metrics;
    if (g_ctx->engine.processUniversalBundle(ub, body_f, world_f, metrics)) {
        for (size_t i = 0; i < world_f.points.size(); i += 2) {
            g_ctx->cloud_preview.push_back(world_f.points[i]);
        }
        if (g_ctx->cloud_preview.size() > 250000) {
            g_ctx->cloud_preview.erase(g_ctx->cloud_preview.begin(), g_ctx->cloud_preview.begin() + 50000);
        }
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeSetCslamEnabled(JNIEnv*, jobject, jboolean enabled) {
    if (!g_ctx) return;
    if (enabled == JNI_TRUE) {
        g_ctx->cslam_lan->setPacketCallback([](const uint8_t* d, size_t n, const std::string& ip) {
            if (g_ctx && g_ctx->cslam) g_ctx->cslam->ingestRemotePacket(d, n, ip, nowSec());
        });
        g_ctx->cslam_lan->start();
    } else {
        g_ctx->cslam_lan->stop();
    }
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeGetStatusSummary(JNIEnv* env, jobject) {
    if (!g_ctx) return env->NewStringUTF("UNINITIALIZED");
    std::lock_guard<std::mutex> lk(g_ctx->mutex);
    auto st = g_ctx->engine.getAgnosticStatus();
    std::string active_lbl = core::DeviceProfileRegistry::instance().activeProfile().short_label;
    if (active_lbl.empty()) active_lbl = core::DeviceProfileRegistry::instance().activeProfile().display_name;
    std::string msg = "AV Scan (AV SLAM) | Device: " + active_lbl +
                      " | Mode: " + st.mode_summary +
                      " | Pts: " + std::to_string(g_ctx->cloud_preview.size()) +
                      " | DualCam: " + (g_ctx->dual_front_rear_enabled ? "ON" : "OFF");
    return env->NewStringUTF(msg.c_str());
}

namespace {

jobjectArray toJStringArray(JNIEnv* env, const std::vector<std::string>& items) {
    jclass strCls = env->FindClass("java/lang/String");
    jobjectArray arr = env->NewObjectArray(static_cast<jsize>(items.size()), strCls, nullptr);
    for (size_t i = 0; i < items.size(); ++i) {
        jstring js = env->NewStringUTF(items[i].c_str());
        env->SetObjectArrayElement(arr, static_cast<jsize>(i), js);
        env->DeleteLocalRef(js);
    }
    return arr;
}

std::string fromJString(JNIEnv* env, jstring js) {
    if (!js) return "";
    const char* raw = env->GetStringUTFChars(js, nullptr);
    std::string out = raw ? raw : "";
    if (raw) env->ReleaseStringUTFChars(js, raw);
    return out;
}

}  // namespace

// Strictly Android-scoped + Universal AV ScanAR Rigs hierarchical catalog (zero iOS/visionOS/Desktop profiles!)
extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeGetAndroidFamilies(JNIEnv* env, jobject) {
    auto fams = core::DeviceProfileRegistry::instance().familiesForPlatform(
        core::DeviceTargetPlatform::ANDROID, true);
    return toJStringArray(env, fams);
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeGetAndroidSeries(JNIEnv* env, jobject, jstring jFamily) {
    auto sers = core::DeviceProfileRegistry::instance().seriesForFamily(
        core::DeviceTargetPlatform::ANDROID, fromJString(env, jFamily));
    return toJStringArray(env, sers);
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeGetAndroidProfiles(
    JNIEnv* env, jobject, jstring jFamily, jstring jSeries) {
    auto profs = core::DeviceProfileRegistry::instance().profilesForSeries(
        core::DeviceTargetPlatform::ANDROID, fromJString(env, jFamily), fromJString(env, jSeries));
    std::vector<std::string> encoded;
    encoded.reserve(profs.size());
    for (const auto& p : profs) {
        const std::string lbl = p.short_label.empty() ? p.display_name : p.short_label;
        encoded.push_back(p.profile_id + "|" + lbl + "|" + p.display_name);
    }
    return toJStringArray(env, encoded);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeSetActiveDeviceProfile(JNIEnv* env, jobject, jstring jProfileId) {
    const std::string pid = fromJString(env, jProfileId);
    const auto p = core::DeviceProfileRegistry::instance().getProfile(pid);
    if (!p.has_value()) return JNI_FALSE;
    if (p->target_platform != core::DeviceTargetPlatform::ANDROID &&
        p->target_platform != core::DeviceTargetPlatform::UNIVERSAL_SCANAR_RIG) {
        return JNI_FALSE;
    }
    if (!core::DeviceProfileRegistry::instance().setActiveProfile(pid)) return JNI_FALSE;
    if (g_ctx) {
        std::lock_guard<std::mutex> lk(g_ctx->mutex);
        g_ctx->engine.setExtrinsicCalibration(core::DeviceProfileRegistry::instance().activeExtrinsics());
    }
    return JNI_TRUE;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeAutoDetectAndroidModel(JNIEnv* env, jobject, jstring jModel) {
    const std::string model = fromJString(env, jModel);
    auto matched = core::DeviceProfileRegistry::instance().getProfileForModel(model);
    if (matched.has_value() && matched->target_platform == core::DeviceTargetPlatform::ANDROID) {
        core::DeviceProfileRegistry::instance().setActiveProfile(matched->profile_id);
    } else {
        core::DeviceProfileRegistry::instance().setActiveProfile("android_generic_airy_handheld");
    }
    if (g_ctx) {
        std::lock_guard<std::mutex> lk(g_ctx->mutex);
        g_ctx->engine.setExtrinsicCalibration(core::DeviceProfileRegistry::instance().activeExtrinsics());
    }
    const auto active = core::DeviceProfileRegistry::instance().activeProfile();
    const std::string lbl = active.short_label.empty() ? active.display_name : active.short_label;
    return env->NewStringUTF(lbl.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_artificialvision_avscan_AvScanNativeBridge_nativeGetActiveProfileLabel(JNIEnv* env, jobject) {
    const auto active = core::DeviceProfileRegistry::instance().activeProfile();
    const std::string lbl = active.short_label.empty() ? active.display_name : active.short_label;
    return env->NewStringUTF(lbl.c_str());
}
