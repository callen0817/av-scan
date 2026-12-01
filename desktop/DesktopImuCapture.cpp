#include "DesktopImuCapture.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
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
#include <sys/select.h>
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

int parseViturePidFromWinPath(const std::wstring& path) {
    std::wstring up = path;
    for (auto& ch : up) ch = static_cast<wchar_t>(towupper(ch));
    auto ppos = up.find(L"PID_");
    if (ppos != std::wstring::npos && ppos + 8 <= up.size()) {
        std::wstring hex = up.substr(ppos + 4, 4);
        try {
            return std::stoi(hex, nullptr, 16);
        } catch (...) {}
    }
    return 0x1104;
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

int findVitureLinuxUsbPid() {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists("/sys/bus/usb/devices", ec)) return 0;
    int best_pid = 0;
    for (const auto& entry : fs::directory_iterator("/sys/bus/usb/devices", ec)) {
        if (!entry.is_directory()) continue;
        std::string name = entry.path().filename().string();
        if (name.find(':') != std::string::npos) continue;
        std::ifstream fv(entry.path() / "idVendor");
        std::string vid;
        if (!std::getline(fv, vid)) continue;
        while (!vid.empty() && (vid.back() == '\r' || vid.back() == '\n' || vid.back() == ' ')) vid.pop_back();
        if (vid != "35ca" && vid != "35CA") continue;

        std::string prod;
        if (std::ifstream fprod(entry.path() / "product"); std::getline(fprod, prod)) {
            if (prod.find("Microphone") != std::string::npos || prod.find("Audio") != std::string::npos) {
                continue;
            }
        }
        std::ifstream fp(entry.path() / "idProduct");
        std::string pid_str;
        int pid = 0x1104;
        if (std::getline(fp, pid_str)) {
            while (!pid_str.empty() && (pid_str.back() == '\r' || pid_str.back() == '\n' || pid_str.back() == ' ')) pid_str.pop_back();
            try {
                pid = std::stoi(pid_str, nullptr, 16);
            } catch (...) {}
        }
        // Skip VITURE USB Microphone companion PID (0x1102)
        if (pid == 0x1102) continue;
        // Prefer Carina Luma Ultra (0x1104 / 0x1101) over other VITURE PIDs
        if (pid == 0x1104 || pid == 0x1101) return pid;
        if (best_pid == 0) best_pid = pid;
    }
    return best_pid;
}

std::string getLinuxExeDir() {
    namespace fs = std::filesystem;
    char exePath[1024]{};
    ssize_t len = ::readlink("/proc/self/exe", exePath, sizeof(exePath) - 1);
    if (len > 0) {
        return fs::path(std::string(exePath, static_cast<size_t>(len))).parent_path().string();
    }
    return fs::current_path().string();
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
    if (findVitureLinuxUsbPid() != 0 || !findVitureHidrawPath().empty()) {
        DetectedImuInfo info;
        info.id = "viture_xr_imu";
        info.display_name = "VITURE Luma Ultra XR 775Hz IMU (Carina SDK / USB-C)";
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
    if (worker_.joinable()) worker_.join();
    samples_delivered_.store(0);
    running_.store(true);
    worker_ = std::thread(&DesktopImuCapture::captureLoop, this, preferred_imu_id);
    return true;
}

void DesktopImuCapture::stop() {
    running_.store(false);
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    status_summary_ = "IDLE";
}

void DesktopImuCapture::captureLoop(std::string preferred_imu_id) {
    // Priority 0 (non-Airy): VITURE Luma Ultra / Pro / One XR 775Hz IMU
    // (Carina SDK libglasses.so / glasses.dll OR USB-C HID fallback)
    const bool try_viture = preferred_imu_id.empty() || (preferred_imu_id == "viture_xr_imu");
    if (try_viture) {
        int viture_pid = 0;
#ifdef _WIN32
        std::wstring win_hid_path = findVitureHidDevicePath();
        if (!win_hid_path.empty()) {
            viture_pid = parseViturePidFromWinPath(win_hid_path);
        }
#elif defined(__linux__)
        viture_pid = findVitureLinuxUsbPid();
        std::string lin_hidraw_path = findVitureHidrawPath();
        if (viture_pid == 0 && !lin_hidraw_path.empty()) {
            viture_pid = 0x1104;
        }
#endif
        // 0a. Dynamic VITURE XR Driver SDK (libglasses.so on Jetson/Linux, glasses.dll / viture_glasses.dll on Windows)
        if (viture_pid != 0) {
            using FnCreate = void* (*)(int);
            using FnInit = int (*)(void*, const char*, const char*);
            using FnStart = int (*)(void*);
            using FnStop = int (*)(void*);
            using FnShutdown = int (*)(void*);
            using FnDestroy = void (*)(void*);
            using FnGetDevType = int (*)(void*);
            using FnSetDofCarina = int (*)(void*, int);
            using CbPose = void (*)(float*, double);
            using CbVsync = void (*)(double);
            using CbImu = void (*)(float*, double);
            using CbCam = void (*)(char*, char*, char*, char*, double, int, int);
            using FnRegCarina = int (*)(void*, CbPose, CbVsync, CbImu, CbCam);
            using CbImuRaw = void (*)(float*, uint64_t, uint64_t);
            using FnRegImuRaw = int (*)(void*, CbImuRaw);
            using FnOpenImu = int (*)(void*, uint8_t, uint8_t);
            using FnCloseImu = int (*)(void*, uint8_t);

            void* sdk_handle = nullptr;
            auto loadSym = [&](const char* name) -> void* {
#ifdef _WIN32
                return sdk_handle ? reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(sdk_handle), name)) : nullptr;
#elif defined(__linux__)
                return sdk_handle ? dlsym(sdk_handle, name) : nullptr;
#else
                (void)name;
                return nullptr;
#endif
            };
            auto closeSdk = [&]() {
                if (!sdk_handle) return;
#ifdef _WIN32
                FreeLibrary(static_cast<HMODULE>(sdk_handle));
#elif defined(__linux__)
                dlclose(sdk_handle);
#endif
                sdk_handle = nullptr;
            };

#ifdef _WIN32
            const wchar_t* winPaths[] = {
                L"glasses.dll",
                L"viture_glasses.dll",
                L"plugins\\glasses.dll",
                L"plugins\\viture_glasses.dll",
                L"plugins\\viture_luma_ultra\\glasses.dll",
                L"plugins\\viture_luma_ultra\\viture_glasses.dll",
                L"third_party\\viture\\glasses.dll"
            };
            for (const auto* p : winPaths) {
                if (HMODULE m = LoadLibraryW(p)) { sdk_handle = m; break; }
            }
#elif defined(__linux__)
            namespace fs = std::filesystem;
            std::vector<std::string> linDirs;
            if (const char* xdg = std::getenv("XDG_DATA_HOME"); xdg && *xdg) {
                linDirs.push_back((fs::path(xdg) / "av-scan" / "plugins").string());
                linDirs.push_back((fs::path(xdg) / "av-scan" / "plugins" / "viture_luma_ultra").string());
            } else if (const char* home = std::getenv("HOME"); home && *home) {
                linDirs.push_back((fs::path(home) / ".local" / "share" / "av-scan" / "plugins").string());
                linDirs.push_back((fs::path(home) / ".local" / "share" / "av-scan" / "plugins" / "viture_luma_ultra").string());
            }
            const std::string exe_dir = getLinuxExeDir();
            linDirs.push_back((fs::path(exe_dir) / "plugins").string());
            linDirs.push_back(exe_dir);
            linDirs.push_back("/home/scanar/av_scan/third_party/viture/xr_driver_lib");
            linDirs.push_back("/usr/local/lib");
            linDirs.push_back("/usr/lib");

            std::error_code ec;
            for (const auto& dir : linDirs) {
                fs::path glasses_so = fs::path(dir) / "libglasses.so";
                if (!fs::exists(glasses_so, ec)) continue;
                // Pre-load sibling libcarina_vio.so globally so libglasses.so resolves Carina VIO symbols without LD_LIBRARY_PATH
                fs::path vio_so = fs::path(dir) / "libcarina_vio.so";
                if (fs::exists(vio_so, ec)) {
                    (void)dlopen(vio_so.string().c_str(), RTLD_NOW | RTLD_GLOBAL);
                }
                if (void* m = dlopen(glasses_so.string().c_str(), RTLD_NOW)) {
                    sdk_handle = m;
                    break;
                }
            }
            if (!sdk_handle) {
                if (void* m = dlopen("libglasses.so", RTLD_NOW)) sdk_handle = m;
            }
#endif
            if (sdk_handle) {
                auto fnCreate = reinterpret_cast<FnCreate>(loadSym("xr_device_provider_create"));
                auto fnInit = reinterpret_cast<FnInit>(loadSym("xr_device_provider_initialize"));
                auto fnStart = reinterpret_cast<FnStart>(loadSym("xr_device_provider_start"));
                auto fnStop = reinterpret_cast<FnStop>(loadSym("xr_device_provider_stop"));
                auto fnShutdown = reinterpret_cast<FnShutdown>(loadSym("xr_device_provider_shutdown"));
                auto fnDestroy = reinterpret_cast<FnDestroy>(loadSym("xr_device_provider_destroy"));
                auto fnGetDevType = reinterpret_cast<FnGetDevType>(loadSym("xr_device_provider_get_device_type"));
                auto fnSetDof = reinterpret_cast<FnSetDofCarina>(loadSym("xr_device_provider_set_dof_type_carina"));
                auto fnRegCarina = reinterpret_cast<FnRegCarina>(loadSym("xr_device_provider_register_callbacks_carina"));
                auto fnRegRaw = reinterpret_cast<FnRegImuRaw>(loadSym("xr_device_provider_register_imu_raw_callback"));
                auto fnOpenImu = reinterpret_cast<FnOpenImu>(loadSym("xr_device_provider_open_imu"));
                auto fnCloseImu = reinterpret_cast<FnCloseImu>(loadSym("xr_device_provider_close_imu"));

                if (fnCreate && fnInit && fnStart) {
                    if (void* prov = fnCreate(viture_pid)) {
                        const int dev_type = fnGetDevType ? fnGetDevType(prov) : 2; // 2 = XR_DEVICE_TYPE_VITURE_CARINA
                        static std::atomic<DesktopImuCapture*> s_viture_self{nullptr};
                        static std::atomic<bool> s_gravity_checked{false};
                        static std::atomic<int> s_z_sign{1};
                        s_gravity_checked.store(false);
                        s_z_sign.store(1);
                        s_viture_self.store(this);

                        auto dispatchVitureImu = [](double ax, double ay, double az,
                                                    double gx, double gy, double gz,
                                                    double ts_sec) {
                            auto* self = s_viture_self.load();
                            if (!self || !self->running_.load()) return;
                            // Auto-scale g -> m/s^2 if firmware reports normalized g units
                            const double amag = std::sqrt(ax * ax + ay * ay + az * az);
                            if (amag > 0.45 && amag < 2.2) {
                                ax *= kGravityMps2;
                                ay *= kGravityMps2;
                                az *= kGravityMps2;
                            }
                            if (!s_gravity_checked.load() && std::abs(az) > 4.0) {
                                s_z_sign.store((az < 0.0) ? -1 : 1);
                                s_gravity_checked.store(true);
                            }
                            const double zs = static_cast<double>(s_z_sign.load());
                            core::ImuMeasurement meas;
                            meas.timestamp_sec = ts_sec;
                            meas.accel_mps2 = math::Vec3d(ax, ay * zs, az * zs);
                            meas.gyro_rads  = math::Vec3d(gx, gy * zs, gz * zs);
                            self->samples_delivered_.fetch_add(1);
                            ImuCallback cb;
                            {
                                std::lock_guard<std::mutex> lock(self->mutex_);
                                cb = self->on_imu_;
                            }
                            if (cb) cb(meas);
                        };

                        bool started_ok = false;
                        bool used_raw_imu = false;

                        if (dev_type == 2 && fnRegCarina) {
                            // Carina (VITURE Luma Ultra): set 6-DoF & register callbacks BEFORE initialize!
                            if (fnSetDof) fnSetDof(prov, 1);
                            CbPose poseStub = [](float*, double) {};
                            CbVsync vsyncStub = [](double) {};
                            CbCam camStub = [](char*, char*, char*, char*, double, int, int) {};
                            static auto* s_dispatch = &dispatchVitureImu;
                            CbImu imuCb = [](float* imu, double /*ts*/) {
                                if (!imu) return;
                                // Use host steady clock so Carina IMU timestamps align directly with V4L2/MF RGB frames.
                                // Verified on live VITURE Luma Ultra (0x1104): imu[0..2] is already Z-up gravity (+9.81 m/s^2 on imu[2])
                                // and imu[3..5] is gyro rad/s.
                                (*s_dispatch)(static_cast<double>(imu[0]),
                                              static_cast<double>(imu[1]),
                                              static_cast<double>(imu[2]),
                                              static_cast<double>(imu[3]),
                                              static_cast<double>(imu[4]),
                                              static_cast<double>(imu[5]),
                                              nowSteadySec());
                            };
                            if (fnRegCarina(prov, poseStub, vsyncStub, imuCb, camStub) == 0 &&
                                fnInit(prov, nullptr, nullptr) == 0 &&
                                fnStart(prov) == 0) {
                                started_ok = true;
                            }
                        } else if (fnRegRaw && fnOpenImu) {
                            // VITURE Gen1 / Gen2 (One / Pro / Luma / Luma Pro): [gx, gy, gz, ax, ay, az, ...]
                            static auto* s_dispatch = &dispatchVitureImu;
                            CbImuRaw rawCb = [](float* data, uint64_t ts, uint64_t) {
                                if (!data) return;
                                const double ts_sec = (ts > 1000000ULL) ? (static_cast<double>(ts) * 1e-9) : nowSteadySec();
                                (*s_dispatch)(static_cast<double>(data[5]),
                                              -static_cast<double>(data[3]),
                                              static_cast<double>(data[4]),
                                              static_cast<double>(data[2]),
                                              -static_cast<double>(data[0]),
                                              static_cast<double>(data[1]),
                                              ts_sec);
                            };
                            if (fnRegRaw(prov, rawCb) == 0 &&
                                fnInit(prov, nullptr, nullptr) == 0 &&
                                fnStart(prov) == 0) {
                                fnOpenImu(prov, 0 /* VITURE_IMU_MODE_RAW */, 2 /* HIGH */);
                                started_ok = true;
                                used_raw_imu = true;
                            }
                        }

                        if (started_ok) {
                            {
                                std::lock_guard<std::mutex> lock(mutex_);
                                status_summary_ = (dev_type == 2)
                                    ? "ACTIVE: VITURE Luma Ultra XR 775Hz IMU (Carina SDK)"
                                    : "ACTIVE: VITURE XR IMU (VITURE SDK)";
                            }
                            while (running_.load()) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                            }
                            if (used_raw_imu && fnCloseImu) fnCloseImu(prov, 0);
                            if (fnStop) fnStop(prov);
                            if (fnShutdown) fnShutdown(prov);
                            if (fnDestroy) fnDestroy(prov);
                            s_viture_self.store(nullptr);
                            closeSdk();
                            return;
                        }
                        if (fnDestroy) fnDestroy(prov);
                        s_viture_self.store(nullptr);
                    }
                }
                closeSdk();
            }
        }

        // 0b. Direct USB-C HID fallback (no vendor SDK required)
#ifdef _WIN32
        if (!win_hid_path.empty()) {
            HANDLE hHid = CreateFileW(win_hid_path.c_str(), GENERIC_READ | GENERIC_WRITE,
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
#elif defined(__linux__)
        if (!lin_hidraw_path.empty()) {
            int hfd = ::open(lin_hidraw_path.c_str(), O_RDWR | O_NONBLOCK);
            if (hfd >= 0) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    status_summary_ = "ACTIVE: VITURE XR 775Hz IMU (Linux hidraw)";
                }
                uint8_t enableCmd[64]{};
                enableCmd[0] = 0xFF; enableCmd[1] = 0xFC;
                enableCmd[2] = 0x00; enableCmd[3] = 0x15;
                enableCmd[4] = 0x01;
                ssize_t wr = ::write(hfd, enableCmd, sizeof(enableCmd));
                (void)wr;

                uint8_t report[65]{};
                while (running_.load()) {
                    fd_set rfds;
                    FD_ZERO(&rfds);
                    FD_SET(hfd, &rfds);
                    timeval tv{0, 20000};
                    if (::select(hfd + 1, &rfds, nullptr, nullptr, &tv) <= 0) continue;
                    ssize_t n = ::read(hfd, report, sizeof(report));
                    if (n >= 20) {
                        float f0 = 0.0f, f1 = 0.0f, f2 = 0.0f;
                        std::memcpy(&f0, report + 5, sizeof(float));
                        std::memcpy(&f1, report + 9, sizeof(float));
                        std::memcpy(&f2, report + 13, sizeof(float));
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
                    }
                }
                ::close(hfd);
                return;
            }
        }
#endif
    }

#ifdef AVSLAM_HAS_ORBBEC_SDK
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
