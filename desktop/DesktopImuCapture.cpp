#include "DesktopImuCapture.hpp"
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

#ifdef AVSLAM_HAS_ORBBEC_SDK
#include <libobsensor/ObSensor.hpp>
#endif

#ifdef _WIN32
#include <windows.h>
#include <sensorsapi.h>
#include <sensors.h>
#include <propvarutil.h>
#include <setupapi.h>
#include <hidsdi.h>
#elif defined(__linux__)
#include <dlfcn.h>
#include <fcntl.h>
#include <filesystem>
#include <unistd.h>
#endif

namespace avscan {
namespace desktop {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kGravityMps2 = 9.80665;

double nowSteadySec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

#ifdef _WIN32
bool readSensorFloat(ISensorDataReport* report, REFPROPERTYKEY key, double& out_val) {
    PROPVARIANT pv;
    PropVariantInit(&pv);
    HRESULT hr = report->GetSensorValue(key, &pv);
    if (FAILED(hr)) {
        PropVariantClear(&pv);
        return false;
    }
    bool ok = false;
    if (pv.vt == VT_R4) {
        out_val = static_cast<double>(pv.fltVal);
        ok = true;
    } else if (pv.vt == VT_R8) {
        out_val = pv.dblVal;
        ok = true;
    }
    PropVariantClear(&pv);
    return ok;
}

std::wstring findVitureHidDevicePath() {
    GUID hidGuid{};
    HidD_GetHidGuid(&hidGuid);
    HDEVINFO devInfo = SetupDiGetClassDevsW(&hidGuid, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (devInfo == INVALID_HANDLE_VALUE) return L"";
    SP_DEVICE_INTERFACE_DATA ifData{};
    ifData.cbSize = sizeof(ifData);
    std::wstring found;
    for (DWORD i = 0; SetupDiEnumDeviceInterfaces(devInfo, nullptr, &hidGuid, i, &ifData); ++i) {
        DWORD reqSize = 0;
        SetupDiGetDeviceInterfaceDetailW(devInfo, &ifData, nullptr, 0, &reqSize, nullptr);
        if (reqSize == 0) continue;
        std::vector<uint8_t> buf(reqSize);
        auto* detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA_W*>(buf.data());
        detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (SetupDiGetDeviceInterfaceDetailW(devInfo, &ifData, detail, reqSize, nullptr, nullptr)) {
            std::wstring path(detail->DevicePath);
            std::wstring up = path;
            for (auto& ch : up) ch = static_cast<wchar_t>(towupper(ch));
            if (up.find(L"VID_35CA") != std::wstring::npos) {
                found = path;
                break;
            }
        }
    }
    SetupDiDestroyDeviceInfoList(devInfo);
    return found;
}
#elif defined(__linux__)
std::string findVitureHidrawPath() {
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/sys/class/hidraw", ec)) {
        std::ifstream uev(entry.path() / "device" / "uevent");
        std::string line;
        while (std::getline(uev, line)) {
            if (line.find("35CA") != std::string::npos || line.find("35ca") != std::string::npos) {
                return "/dev/" + entry.path().filename().string();
            }
        }
    }
    return "";
}
#endif

}  // namespace

DesktopImuCapture::~DesktopImuCapture() {
    stop();
}

void DesktopImuCapture::setImuCallback(ImuCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_imu_ = std::move(cb);
}

std::string DesktopImuCapture::statusSummary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_summary_;
}

std::vector<DetectedImuInfo> DesktopImuCapture::enumerateAvailableImus() const {
    std::vector<DetectedImuInfo> list;

    // VITURE Luma Ultra / Pro XR Glasses 775Hz USB-C HID IMU (VID 35CA)
#ifdef _WIN32
    if (!findVitureHidDevicePath().empty()) {
        DetectedImuInfo info;
        info.id = "viture_xr_imu";
        info.display_name = "VITURE Luma Ultra XR 775Hz IMU (USB-C HID)";
        info.priority = 90;
        info.streaming_supported = true;
        list.push_back(info);
    }
#elif defined(__linux__)
    if (!findVitureHidrawPath().empty()) {
        DetectedImuInfo info;
        info.id = "viture_xr_imu";
        info.display_name = "VITURE Luma Ultra XR 775Hz IMU (USB-C HID)";
        info.priority = 90;
        info.streaming_supported = true;
        list.push_back(info);
    }
#endif

#ifdef AVSLAM_HAS_ORBBEC_SDK
    try {
        ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_OFF);
        ob::Context ctx;
        auto devList = ctx.queryDeviceList();
        if (devList && devList->getCount() > 0) {
            for (uint32_t i = 0; i < devList->getCount(); ++i) {
                std::string name = devList->getName(i) ? devList->getName(i) : "Orbbec Camera";
                DetectedImuInfo info;
                info.id = "orbbec_336l_imu";
                info.display_name = name + " 200Hz IMU (USB)";
                info.priority = 85;
                info.streaming_supported = true;
                list.push_back(info);
                break;
            }
        }
    } catch (...) {
        // Orbbec device not connected or busy
    }
#endif

#ifdef _WIN32
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    ISensorManager* mgr = nullptr;
    if (SUCCEEDED(CoCreateInstance(CLSID_SensorManager, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&mgr))) && mgr) {
        ISensorCollection* accels = nullptr;
        ISensorCollection* gyros = nullptr;
        ULONG n_acc = 0, n_gyr = 0;
        if (SUCCEEDED(mgr->GetSensorsByType(SENSOR_TYPE_ACCELEROMETER_3D, &accels)) && accels) {
            accels->GetCount(&n_acc);
            accels->Release();
        }
        if (SUCCEEDED(mgr->GetSensorsByType(SENSOR_TYPE_GYROMETER_3D, &gyros)) && gyros) {
            gyros->GetCount(&n_gyr);
            gyros->Release();
        }
        if (n_acc > 0 || n_gyr > 0) {
            DetectedImuInfo info;
            info.id = "host_sensor_imu";
            info.display_name = "Host / PC Built-in IMU (Accel+Gyro)";
            info.priority = 65;
            info.streaming_supported = true;
            list.push_back(info);
        }
        mgr->Release();
    }
    if (SUCCEEDED(hrCom)) CoUninitialize();
#elif defined(__linux__)
    namespace fs = std::filesystem;
    std::error_code ec;
    if (fs::exists("/sys/bus/iio/devices", ec)) {
        for (const auto& entry : fs::directory_iterator("/sys/bus/iio/devices", ec)) {
            if (fs::exists(entry.path() / "in_accel_x_raw", ec) ||
                fs::exists(entry.path() / "in_anglvel_x_raw", ec)) {
                DetectedImuInfo info;
                info.id = "linux_iio_imu";
                info.display_name = "Linux IIO IMU (" + entry.path().filename().string() + ")";
                info.priority = 65;
                info.streaming_supported = true;
                list.push_back(info);
                break;
            }
        }
    }
#endif
    return list;
}

bool DesktopImuCapture::start(const std::string& preferred_imu_id) {
    if (running_.load()) return true;
    samples_delivered_.store(0);
    running_.store(true);
    worker_ = std::thread(&DesktopImuCapture::captureLoop, this, preferred_imu_id);
    return true;
}

void DesktopImuCapture::stop() {
    if (!running_.exchange(false)) return;
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    status_summary_ = "IDLE";
}

void DesktopImuCapture::captureLoop(std::string preferred_imu_id) {
#ifdef AVSLAM_HAS_ORBBEC_SDK
    // Priority 0 (non-Airy): VITURE Luma Ultra / Pro XR 775Hz IMU (Carina SDK libglasses.so / glasses.dll OR USB-C HID)
    const bool try_viture = preferred_imu_id.empty() || (preferred_imu_id == "viture_xr_imu");
    if (try_viture) {
        // 0a. Try dynamic Carina XR Driver SDK (libglasses.so on Jetson/Linux, glasses.dll on Windows)
        using FnCreate = void* (*)(uint16_t);
        using FnInit = int (*)(void*, const char*, const char*);
        using FnStart = int (*)(void*);
        using FnStop = int (*)(void*);
        using FnShutdown = int (*)(void*);
        using FnDestroy = void (*)(void*);
        using CbPose = void (*)(const float*, double);
        using CbVsync = void (*)(double);
        using CbImu = void (*)(const float*, double);
        using CbCam = void (*)(void*, void*, void*, void*, double, int, int);
        using FnRegCb = int (*)(void*, CbPose, CbVsync, CbImu, CbCam);

        void* sdk_handle = nullptr;
        auto loadSym = [&](const char* name) -> void* {
#ifdef _WIN32
            return sdk_handle ? reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(sdk_handle), name)) : nullptr;
#elif defined(__linux__)
            return sdk_handle ? dlsym(sdk_handle, name) : nullptr;
#else
            (void)name; return nullptr;
#endif
        };
#ifdef _WIN32
        const wchar_t* winPaths[] = {L"glasses.dll", L"plugins\\glasses.dll", L"third_party\\viture\\glasses.dll"};
        for (const auto* p : winPaths) {
            if (HMODULE m = LoadLibraryW(p)) { sdk_handle = m; break; }
        }
#elif defined(__linux__)
        const char* linPaths[] = {
            "/home/scanar/av_scan/third_party/viture/xr_driver_lib/libglasses.so",
            "/usr/local/lib/libglasses.so",
            "/usr/lib/libglasses.so",
            "plugins/libglasses.so"
        };
        for (const auto* p : linPaths) {
            if (void* m = dlopen(p, RTLD_NOW)) { sdk_handle = m; break; }
        }
#endif
        if (sdk_handle) {
            auto fnCreate = reinterpret_cast<FnCreate>(loadSym("xr_device_provider_create"));
            auto fnInit = reinterpret_cast<FnInit>(loadSym("xr_device_provider_initialize"));
            auto fnStart = reinterpret_cast<FnStart>(loadSym("xr_device_provider_start"));
            auto fnStop = reinterpret_cast<FnStop>(loadSym("xr_device_provider_stop"));
            auto fnShutdown = reinterpret_cast<FnShutdown>(loadSym("xr_device_provider_shutdown"));
            auto fnDestroy = reinterpret_cast<FnDestroy>(loadSym("xr_device_provider_destroy"));
            auto fnReg = reinterpret_cast<FnRegCb>(loadSym("xr_device_provider_register_callbacks_carina"));
            if (fnCreate && fnInit && fnStart && fnReg) {
                if (void* prov = fnCreate(0x1104)) {
                    static DesktopImuCapture* s_viture_self = nullptr;
                    s_viture_self = this;
                    CbImu imuCb = [](const float* imu, double ts) {
                        if (!imu || !s_viture_self || !s_viture_self->running_.load()) return;
                        core::ImuMeasurement meas;
                        meas.timestamp_sec = (ts > 1e6) ? (ts * 1e-9) : nowSteadySec();
                        // Carina IMU callback: [ax, ay, az, gx, gy, gz] -> FLU
                        meas.accel_mps2 = math::Vec3d(imu[2], -imu[0], imu[1]);
                        meas.gyro_rads  = math::Vec3d(imu[5], -imu[3], imu[4]);
                        s_viture_self->samples_delivered_.fetch_add(1);
                        ImuCallback cb;
                        { std::lock_guard<std::mutex> lock(s_viture_self->mutex_); cb = s_viture_self->on_imu_; }
                        if (cb) cb(meas);
                    };
                    if (fnInit(prov, nullptr, nullptr) == 0 &&
                        fnReg(prov, nullptr, nullptr, imuCb, nullptr) == 0 &&
                        fnStart(prov) == 0) {
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            status_summary_ = "ACTIVE: VITURE Luma Ultra XR 775Hz IMU (Carina SDK)";
                        }
                        while (running_.load()) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(10));
                        }
                        if (fnStop) fnStop(prov);
                        if (fnShutdown) fnShutdown(prov);
                        if (fnDestroy) fnDestroy(prov);
                        s_viture_self = nullptr;
                        return;
                    }
                    if (fnDestroy) fnDestroy(prov);
                }
            }
        }

        // 0b. Direct USB-C HID fallback (no vendor SDK required)
#ifdef _WIN32
        std::wstring hidPath = findVitureHidDevicePath();
        if (!hidPath.empty()) {
            HANDLE hHid = CreateFileW(hidPath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                      FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
            if (hHid != INVALID_HANDLE_VALUE) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    status_summary_ = "ACTIVE: VITURE XR 775Hz IMU (USB-C HID)";
                }
                uint8_t enableCmd[65]{};
                enableCmd[0] = 0x00;
                enableCmd[1] = 0xFF; enableCmd[2] = 0xFC;
                enableCmd[3] = 0x00; enableCmd[4] = 0x15;
                enableCmd[5] = 0x01;
                DWORD written = 0;
                WriteFile(hHid, enableCmd, sizeof(enableCmd), &written, nullptr);

                uint8_t report[65]{};
                while (running_.load()) {
                    DWORD bytesRead = 0;
                    if (ReadFile(hHid, report, sizeof(report), &bytesRead, nullptr) && bytesRead >= 20) {
                        float f0 = 0.0f, f1 = 0.0f, f2 = 0.0f;
                        std::memcpy(&f0, report + 6, sizeof(float));
                        std::memcpy(&f1, report + 10, sizeof(float));
                        std::memcpy(&f2, report + 14, sizeof(float));
                        if (std::isfinite(f0) && std::isfinite(f1) && std::isfinite(f2) &&
                            std::abs(f0) < 360.0f && std::abs(f1) < 360.0f && std::abs(f2) < 360.0f) {
                            core::ImuMeasurement meas;
                            meas.timestamp_sec = nowSteadySec();
                            meas.gyro_rads = math::Vec3d(f0 * kDegToRad, f1 * kDegToRad, f2 * kDegToRad);
                            meas.accel_mps2 = math::Vec3d(0.0, 0.0, kGravityMps2);
                            samples_delivered_.fetch_add(1);
                            ImuCallback cb;
                            { std::lock_guard<std::mutex> lock(mutex_); cb = on_imu_; }
                            if (cb) cb(meas);
                        }
                    } else {
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    }
                }
                CloseHandle(hHid);
                return;
            }
        }
#endif
    }

    // Priority 1 (non-Airy): Orbbec Gemini 336L / Orbbec USB 200Hz hardware IMU
    const bool try_orbbec = preferred_imu_id.empty() || (preferred_imu_id == "orbbec_336l_imu");
    if (try_orbbec) {
        try {
            ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_OFF);
            ob::Context ctx;
            auto devList = ctx.queryDeviceList();
            if (devList && devList->getCount() > 0) {
                auto device = devList->getDevice(0);
                std::string dev_name = device->getDeviceInfo()->getName();
                auto accelSensor = device->getSensor(OB_SENSOR_ACCEL);
                auto gyroSensor = device->getSensor(OB_SENSOR_GYRO);
                if (accelSensor && gyroSensor) {
                    ob::Pipeline pipe(device);
                    auto config = std::make_shared<ob::Config>();
                    config->enableAccelStream();
                    config->enableGyroStream();
                    config->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ALL_TYPE_FRAME_REQUIRE);
                    pipe.start(config);

                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        status_summary_ = "ACTIVE: " + dev_name + " 200Hz IMU";
                    }

                    bool gravity_sign_checked = false;
                    double z_sign = 1.0;

                    while (running_.load()) {
                        auto frameSet = pipe.waitForFrameset(100);
                        if (!frameSet) continue;
                        auto accelRaw = frameSet->getFrame(OB_FRAME_ACCEL);
                        auto gyroRaw = frameSet->getFrame(OB_FRAME_GYRO);
                        if (!accelRaw || !gyroRaw) continue;

                        auto accelFrame = accelRaw->as<ob::AccelFrame>();
                        auto gyroFrame = gyroRaw->as<ob::GyroFrame>();
                        if (!accelFrame || !gyroFrame) continue;

                        auto av = accelFrame->getValue();
                        auto gv = gyroFrame->getValue();

                        // Convert Orbbec optical IMU frame (+X right, +Y down, +Z fwd)
                        // -> AV-SLAM FLU body frame (+X fwd, +Y left, +Z up).
                        // Auto-verify gravity Z sign on first valid stationary sample so
                        // upright gravity ALWAYS points +Z (+9.81 m/s^2) and never causes 2g free-fall!
                        double ax = av.z;
                        double ay = -av.x;
                        double az = -av.y;
                        if (!gravity_sign_checked && std::abs(az) > 4.0) {
                            z_sign = (az < 0.0) ? -1.0 : 1.0;
                            gravity_sign_checked = true;
                        }
                        core::ImuMeasurement meas;
                        meas.timestamp_sec = nowSteadySec();
                        meas.accel_mps2 = math::Vec3d(ax, ay * z_sign, az * z_sign);
                        meas.gyro_rads  = math::Vec3d(gv.z, -gv.x * z_sign, -gv.y * z_sign);
                        samples_delivered_.fetch_add(1);

                        ImuCallback cb;
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            cb = on_imu_;
                        }
                        if (cb) cb(meas);
                    }

                    pipe.stop();
                    return;
                }
            }
        } catch (...) {
            // Fall through to Host PC IMU if Orbbec device is absent or unavailable
        }
    }
#endif

#ifdef _WIN32
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    ISensorManager* mgr = nullptr;
    ISensor* accel_sensor = nullptr;
    ISensor* gyro_sensor = nullptr;

    if (SUCCEEDED(CoCreateInstance(CLSID_SensorManager, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&mgr))) && mgr) {
        ISensorCollection* col = nullptr;
        ULONG count = 0;
        if (SUCCEEDED(mgr->GetSensorsByType(SENSOR_TYPE_ACCELEROMETER_3D, &col)) && col) {
            if (SUCCEEDED(col->GetCount(&count)) && count > 0) {
                col->GetAt(0, &accel_sensor);
            }
            col->Release();
        }
        col = nullptr;
        count = 0;
        if (SUCCEEDED(mgr->GetSensorsByType(SENSOR_TYPE_GYROMETER_3D, &col)) && col) {
            if (SUCCEEDED(col->GetCount(&count)) && count > 0) {
                col->GetAt(0, &gyro_sensor);
            }
            col->Release();
        }
    }

    if (!accel_sensor && !gyro_sensor) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            status_summary_ = "NO_USB_OR_HOST_IMU";
        }
        if (mgr) mgr->Release();
        if (SUCCEEDED(hrCom)) CoUninitialize();
        running_.store(false);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (accel_sensor && gyro_sensor) {
            status_summary_ = "ACTIVE: Host 6-DOF IMU (WinSensor)";
        } else if (gyro_sensor) {
            status_summary_ = "ACTIVE: Host Gyro IMU (WinSensor)";
        } else {
            status_summary_ = "ACTIVE: Host Accel IMU (WinSensor)";
        }
    }

    while (running_.load()) {
        core::ImuMeasurement meas;
        meas.timestamp_sec = nowSteadySec();
        bool got_any = false;

        if (accel_sensor) {
            ISensorDataReport* rep = nullptr;
            if (SUCCEEDED(accel_sensor->GetData(&rep)) && rep) {
                double ax = 0.0, ay = 0.0, az = 1.0;
                if (readSensorFloat(rep, SENSOR_DATA_TYPE_ACCELERATION_X_G, ax) &&
                    readSensorFloat(rep, SENSOR_DATA_TYPE_ACCELERATION_Y_G, ay) &&
                    readSensorFloat(rep, SENSOR_DATA_TYPE_ACCELERATION_Z_G, az)) {
                    meas.accel_mps2 = math::Vec3d(ax * kGravityMps2, ay * kGravityMps2, az * kGravityMps2);
                    got_any = true;
                }
                rep->Release();
            }
        }
        if (gyro_sensor) {
            ISensorDataReport* rep = nullptr;
            if (SUCCEEDED(gyro_sensor->GetData(&rep)) && rep) {
                double gx = 0.0, gy = 0.0, gz = 0.0;
                if (readSensorFloat(rep, SENSOR_DATA_TYPE_ANGULAR_VELOCITY_X_DEGREES_PER_SECOND, gx) &&
                    readSensorFloat(rep, SENSOR_DATA_TYPE_ANGULAR_VELOCITY_Y_DEGREES_PER_SECOND, gy) &&
                    readSensorFloat(rep, SENSOR_DATA_TYPE_ANGULAR_VELOCITY_Z_DEGREES_PER_SECOND, gz)) {
                    meas.gyro_rads = math::Vec3d(gx * kDegToRad, gy * kDegToRad, gz * kDegToRad);
                    got_any = true;
                }
                rep->Release();
            }
        }

        if (got_any) {
            samples_delivered_.fetch_add(1);
            ImuCallback cb;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                cb = on_imu_;
            }
            if (cb) cb(meas);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (accel_sensor) accel_sensor->Release();
    if (gyro_sensor) gyro_sensor->Release();
    if (mgr) mgr->Release();
    if (SUCCEEDED(hrCom)) CoUninitialize();
#else
    {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "NO_USB_OR_HOST_IMU";
    }
    running_.store(false);
#endif
}

}  // namespace desktop
}  // namespace avscan
