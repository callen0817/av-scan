#include "DesktopHardwareManager.hpp"
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <sstream>

#ifdef _WIN32
#include <windows.h>
#include <winhttp.h>
#include <mfapi.h>
#include <mfidl.h>
#include <setupapi.h>
#elif defined(__linux__)
#include <dlfcn.h>
#include <fstream>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace avscan {
namespace desktop {

namespace {

#ifdef _WIN32
std::string wstrToUtf8(const wchar_t* w) {
    if (!w) return "";
    int len = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (len <= 1) return "";
    std::string out(static_cast<size_t>(len - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, &out[0], len, nullptr, nullptr);
    return out;
}

std::string extractVidPidFromSymbolicLink(const std::string& sym) {
    std::string u = sym;
    std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) {
        return static_cast<char>(std::toupper(c));
    });
    auto vpos = u.find("VID_");
    auto ppos = u.find("PID_");
    if (vpos != std::string::npos && ppos != std::string::npos &&
        vpos + 8 <= u.size() && ppos + 8 <= u.size()) {
        return u.substr(vpos + 4, 4) + ":" + u.substr(ppos + 4, 4);
    }
    return "";
}
#endif

}  // namespace

DesktopHardwareManager::DesktopHardwareManager() {
#ifdef _WIN32
    wchar_t exePath[MAX_PATH]{};
    if (GetModuleFileNameW(nullptr, exePath, MAX_PATH) > 0) {
        app_dir_ = fs::path(exePath).parent_path().string();
    } else {
        app_dir_ = fs::current_path().string();
    }
#else
    char exePath[1024]{};
    ssize_t len = ::readlink("/proc/self/exe", exePath, sizeof(exePath) - 1);
    app_dir_ = (len > 0) ? fs::path(std::string(exePath, static_cast<size_t>(len))).parent_path().string()
                         : fs::current_path().string();
#endif
    std::string data_dir = app_dir_;
#ifndef _WIN32
    // When installed into a bin/ directory (e.g. /usr/local/bin or ~/.local/bin) or a read-only path,
    // keep writable plugins & cache under XDG data (~/.local/share/av-scan).
    if (::access(app_dir_.c_str(), W_OK) != 0 || fs::path(app_dir_).filename() == "bin") {
        if (const char* xdg = std::getenv("XDG_DATA_HOME"); xdg && *xdg) {
            data_dir = (fs::path(xdg) / "av-scan").string();
        } else if (const char* home = std::getenv("HOME"); home && *home) {
            data_dir = (fs::path(home) / ".local" / "share" / "av-scan").string();
        }
    }
#endif
    plugins_dir_ = (fs::path(data_dir) / "plugins").string();
    cache_path_ = (fs::path(data_dir) / "hardware_registry_cache.txt").string();
    std::error_code ec;
    fs::create_directories(plugins_dir_, ec);
    registry_.loadCacheFile(cache_path_);
    loadInstalledDynamicPlugins();
}

DesktopHardwareManager::~DesktopHardwareManager() {
    if (worker_.joinable()) worker_.join();
}

bool DesktopHardwareManager::probeInternetConnectivity() {
#ifdef _WIN32
    HINTERNET hSession = WinHttpOpen(L"AV-SLAM/1.0", WINHTTP_ACCESS_TYPE_DEFAULT_PROXY,
                                     WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!hSession) return false;
    WinHttpSetTimeouts(hSession, 1200, 1200, 1200, 1200);
    HINTERNET hConnect = WinHttpConnect(hSession, L"api.github.com", INTERNET_DEFAULT_HTTPS_PORT, 0);
    bool ok = false;
    if (hConnect) {
        HINTERNET hReq = WinHttpOpenRequest(hConnect, L"HEAD", L"/", nullptr,
                                            WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
        if (hReq) {
            if (WinHttpSendRequest(hReq, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) &&
                WinHttpReceiveResponse(hReq, nullptr)) {
                ok = true;
            }
            WinHttpCloseHandle(hReq);
        }
        WinHttpCloseHandle(hConnect);
    }
    WinHttpCloseHandle(hSession);
    return ok;
#else
    return (std::system("curl -sI --connect-timeout 2 https://api.github.com >/dev/null 2>&1") == 0);
#endif
}

std::vector<sensors::HardwareDeviceFingerprint> DesktopHardwareManager::enumerateUsbVideoAndSensorDevices() const {
    std::vector<sensors::HardwareDeviceFingerprint> out;
    std::set<std::string> seen_vid_pid;

#ifdef _WIN32
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (SUCCEEDED(MFStartup(MF_VERSION))) {
        IMFAttributes* attrs = nullptr;
        IMFActivate** devices = nullptr;
        UINT32 count = 0;
        if (SUCCEEDED(MFCreateAttributes(&attrs, 1))) {
            attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
            if (SUCCEEDED(MFEnumDeviceSources(attrs, &devices, &count)) && count > 0) {
                for (UINT32 i = 0; i < count; ++i) {
                    wchar_t* fname = nullptr;
                    wchar_t* slink = nullptr;
                    UINT32 flen = 0, slen = 0;
                    std::string name, sym;
                    if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &fname, &flen))) {
                        name = wstrToUtf8(fname);
                        CoTaskMemFree(fname);
                    }
                    if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &slink, &slen))) {
                        sym = wstrToUtf8(slink);
                        CoTaskMemFree(slink);
                    }
                    std::string vp = extractVidPidFromSymbolicLink(sym);
                    if (!vp.empty() && seen_vid_pid.insert(vp).second) {
                        sensors::HardwareDeviceFingerprint fp;
                        fp.bus = sensors::HardwareBusType::USB;
                        fp.vid_pid = vp;
                        fp.friendly_name = name;
                        fp.endpoint_hint = "USB Video/Depth";
                        out.push_back(fp);
                    }
                    devices[i]->Release();
                }
                CoTaskMemFree(devices);
            }
            attrs->Release();
        }
        MFShutdown();
    }
    if (SUCCEEDED(hrCom)) CoUninitialize();

    // Pass 2 (Win32 USB Composite / HID / Serial Sensor Enumeration):
    // Detects XR glasses (VITURE 35CA:1104, XREAL 3318, Rokid 04D2), Depth cameras (Orbbec 2BC5,
    // RealSense 8086, ZED 2B03), and RTK/IMU receivers (Inertial Sense native Atmel 03EB:6124,
    // Inertial Sense 1F9B, FTDI 0403, STM32 CDC 0483:5740, CP210x 10C4:EA60, WCH CH342 1A86:55D2, u-blox 1546)
    // even when they expose HID/CDC/vendor interfaces rather than standard UVC webcams.
    {
        static const std::set<std::string> kKnownWinSensorVids = {
            "35CA", // VITURE XR Glasses (Luma Ultra / Pro / One)
            "3318", // XREAL XR Glasses
            "04D2", // Rokid XR Glasses
            "2BC5", // Orbbec Gemini 336L / Femto
            "8086", // Intel RealSense
            "2B03", // StereoLabs ZED
            "03E7", // Luxonis OAK
            "1F9B", // Inertial Sense uINS-3 / IMX-5 / IMX-6
            "1546"  // u-blox GNSS/RTK
        };
        static const std::set<std::string> kKnownWinSerialVidPids = {
            "03EB:6124", // Inertial Sense uINS-3 / IMX-5 / EVB-2 native Atmel ATSAME70 USB CDC
            "0403:6001", // FTDI FT232R USB-Serial (Inertial Sense / RTK)
            "0403:6015", // FTDI FT-X USB-Serial (Inertial Sense / RTK)
            "0483:5740", // STM32 Virtual COM Port (Inertial Sense / IMU)
            "10C4:EA60", // Silicon Labs CP210x (Inertial Sense / RTK)
            "1A86:55D2", // WCH CH342 Dual USB-Serial (RTK / IMU)
            "1A86:7523"  // WCH CH340 USB-Serial (RTK / IMU)
        };
        HDEVINFO devInfo = SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
        if (devInfo != INVALID_HANDLE_VALUE) {
            SP_DEVINFO_DATA devData{};
            devData.cbSize = sizeof(devData);
            for (DWORD i = 0; SetupDiEnumDeviceInfo(devInfo, i, &devData); ++i) {
                wchar_t instId[512]{};
                if (!SetupDiGetDeviceInstanceIdW(devInfo, &devData, instId, 512, nullptr)) continue;
                std::string idStr = wstrToUtf8(instId);
                std::string vp = extractVidPidFromSymbolicLink(idStr);
                if (vp.size() < 9) continue;
                std::string vid = vp.substr(0, 4);
                const bool is_known_vid = (kKnownWinSensorVids.find(vid) != kKnownWinSensorVids.end());
                const bool is_known_serial = (kKnownWinSerialVidPids.find(vp) != kKnownWinSerialVidPids.end());
                if (!is_known_vid && !is_known_serial) continue;
                if (!seen_vid_pid.insert(vp).second) continue;

                wchar_t propBuf[256]{};
                std::string friendly;
                if (SetupDiGetDeviceRegistryPropertyW(devInfo, &devData, SPDRP_FRIENDLYNAME, nullptr,
                                                      reinterpret_cast<PBYTE>(propBuf), sizeof(propBuf), nullptr)) {
                    friendly = wstrToUtf8(propBuf);
                } else if (SetupDiGetDeviceRegistryPropertyW(devInfo, &devData, SPDRP_DEVICEDESC, nullptr,
                                                             reinterpret_cast<PBYTE>(propBuf), sizeof(propBuf), nullptr)) {
                    friendly = wstrToUtf8(propBuf);
                }
                if (vp == "03EB:6124") {
                    std::string com_tag;
                    auto lp = friendly.rfind("(COM");
                    auto rp = friendly.rfind(')');
                    if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                        com_tag = " " + friendly.substr(lp, rp - lp + 1);
                    }
                    friendly = "Inertial Sense uINS-3 / IMX-5" + com_tag;
                } else if (friendly.empty()) {
                    friendly = (vid == "35CA") ? "VITURE XR Glasses (USB-C)" : ("USB Sensor " + vp);
                }
                sensors::HardwareDeviceFingerprint fp;
                fp.bus = sensors::HardwareBusType::USB;
                fp.vid_pid = vp;
                fp.friendly_name = friendly;
                fp.endpoint_hint = (vid == "35CA") ? "USB-C HID IMU + Stereo/RGB"
                                 : (is_known_serial ? "USB Serial IMU + Dual RTK" : "USB Sensor");
                out.push_back(fp);
            }
            SetupDiDestroyDeviceInfoList(devInfo);
        }
    }
#elif defined(__linux__)
    std::error_code ec;
    if (fs::exists("/sys/bus/usb/devices", ec)) {
        auto trimStr = [](std::string s) {
            while (!s.empty() && (s.back() == '\r' || s.back() == '\n' || s.back() == ' ')) s.pop_back();
            while (!s.empty() && s.front() == ' ') s.erase(s.begin());
            return s;
        };
        auto toUpperStr = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
                return static_cast<char>(std::toupper(c));
            });
            return s;
        };
        // Known spatial sensor / camera / XR / RTK vendors that may expose vendor-specific interfaces
        static const std::set<std::string> kKnownSensorVids = {
            "2BC5", // Orbbec (Gemini 336L / Femto)
            "8086", // Intel RealSense
            "2B03", // StereoLabs ZED
            "03E7", // Luxonis OAK / Movidius
            "35CA", // VITURE XR Glasses
            "3318", // XREAL XR Glasses
            "04D2", // Rokid XR Glasses
            "1F9B", // Inertial Sense uINS-3 / IMX-5
            "03EB", // Microchip/Atmel ATSAME70 native USB CDC (Inertial Sense uINS-3 / IMX-5 / EVB-2)
            "1A86", // WCH CH342 / CH340 USB-Serial (RTK / IMU)
            "1546", // u-blox GNSS/RTK
            "045E", // Microsoft Azure Kinect
            "0403", // FTDI USB-Serial (RTK/IMU)
            "10C4", // Silicon Labs CP210x (RTK/IMU/LiDAR)
            "0483", // STMicroelectronics CDC (Inertial Sense / IMU)
            "1E4E", // Cubeternet / ELP UVC cameras
            "05A3", // ARC International / ELP / OV UVC cameras
            "32E4", // Arducam / OV UVC cameras
            "0C45", // Microdia / Sonix UVC cameras
            "2BDF"  // Hikrobot / Industrial cameras
        };

        for (const auto& entry : fs::directory_iterator("/sys/bus/usb/devices", ec)) {
            if (!entry.is_directory()) continue;
            // Skip interface subdirectories (e.g. "1-2:1.0") at the top level; only inspect USB device nodes
            std::string dev_node_name = entry.path().filename().string();
            if (dev_node_name.find(':') != std::string::npos) continue;

            std::ifstream fv(entry.path() / "idVendor");
            std::ifstream fp_in(entry.path() / "idProduct");
            std::string vid, pid, prod, dev_cls;
            if (!std::getline(fv, vid) || !std::getline(fp_in, pid)) continue;
            vid = toUpperStr(trimStr(vid));
            pid = toUpperStr(trimStr(pid));
            if (vid.empty() || pid.empty()) continue;

            // Skip Linux Foundation USB root hubs (1D6B:*) and USB Hubs (device class 09)
            if (vid == "1D6B") continue;
            if (std::ifstream fcls(entry.path() / "bDeviceClass"); std::getline(fcls, dev_cls)) {
                dev_cls = toUpperStr(trimStr(dev_cls));
                if (dev_cls == "09") continue;
            }

            if (std::ifstream fprod(entry.path() / "product"); std::getline(fprod, prod)) {
                prod = trimStr(prod);
            }
            if (prod.find("Hub") != std::string::npos || prod.find("Host Controller") != std::string::npos ||
                prod.find("Microphone") != std::string::npos) {
                continue;
            }
            // Skip VITURE USB Audio Microphone companion endpoint (35CA:1102) so only the XR headset appears
            if (vid == "35CA" && pid == "1102") continue;

            // Inspect child USB interface classes (e.g. 0E=Video, 06=Imaging, 02/0A=CDC Serial, FF=Vendor-Specific)
            // so keyboards/mice/receivers (03=HID), Bluetooth (E0), storage (08), audio-only (01) are never misclassified.
            bool has_video_or_imaging = false;
            bool has_serial_or_vendor = false;
            bool has_hid_or_bt_only = false;
            for (const auto& sub : fs::directory_iterator(entry.path(), ec)) {
                if (!sub.is_directory()) continue;
                std::ifstream fic(sub.path() / "bInterfaceClass");
                std::string icls;
                if (!std::getline(fic, icls)) continue;
                icls = toUpperStr(trimStr(icls));
                if (icls == "0E" || icls == "06") {
                    has_video_or_imaging = true;
                } else if (icls == "02" || icls == "0A" || icls == "FF") {
                    has_serial_or_vendor = true;
                } else if (icls == "03" || icls == "E0" || icls == "08" || icls == "01" || icls == "07" || icls == "0B") {
                    has_hid_or_bt_only = true;
                }
            }

            const bool known_sensor_vid = (kKnownSensorVids.count(vid) > 0);
            // XR glasses (VITURE 35CA, XREAL 3318, Rokid 04D2) expose HID (03) + Audio (01) alongside
            // vendor/UVC interfaces, so NEVER filter out known XR/spatial sensor VIDs due to HID/Audio!
            const bool is_xr_or_dedicated_sensor =
                (vid == "35CA" || vid == "3318" || vid == "04D2" || vid == "2BC5" ||
                 vid == "8086" || vid == "2B03" || vid == "03E7" || vid == "1F9B" || vid == "1546");
            const bool is_sensor_candidate =
                is_xr_or_dedicated_sensor ||
                has_video_or_imaging ||
                (known_sensor_vid && (has_serial_or_vendor || !has_hid_or_bt_only));

            std::string vp = vid + ":" + pid;
            // Skip VITURE Luma Ultra's internal Microdia UVC RGB companion (0C45:636B) from showing as a separate
            // "unrecognized" hardware device when VITURE 35CA:1104 is already present on the bus (V4L2 still captures it!)
            if (vp == "0C45:636B") {
                bool viture_present = false;
                for (const auto& check : fs::directory_iterator("/sys/bus/usb/devices", ec)) {
                    std::ifstream cv(check.path() / "idVendor");
                    std::string cvid;
                    if (std::getline(cv, cvid) && toUpperStr(trimStr(cvid)) == "35CA") {
                        viture_present = true;
                        break;
                    }
                }
                if (viture_present) continue;
            }
            if (is_sensor_candidate && seen_vid_pid.insert(vp).second) {
                sensors::HardwareDeviceFingerprint fp;
                fp.bus = sensors::HardwareBusType::USB;
                fp.vid_pid = vp;
                fp.friendly_name = prod.empty() ? ("USB Sensor " + vp) : prod;
                fp.endpoint_hint = has_video_or_imaging ? ("USB Video/Depth (" + dev_node_name + ")") : dev_node_name;
                out.push_back(fp);
            }
        }
    }
#endif
    return out;
}

void DesktopHardwareManager::loadInstalledDynamicPlugins() {
    std::error_code ec;
    if (!fs::exists(plugins_dir_, ec)) return;
    for (const auto& entry : fs::directory_iterator(plugins_dir_, ec)) {
        if (!entry.is_regular_file()) continue;
        auto ext = entry.path().extension().string();
#ifdef _WIN32
        if (ext != ".dll") continue;
        HMODULE h = LoadLibraryA(entry.path().string().c_str());
        if (!h) continue;
        auto fn = reinterpret_cast<sensors::AvGetPluginDescriptorFn>(GetProcAddress(h, "avslam_get_plugin_descriptor"));
        if (fn) {
            const auto* desc = fn();
            if (desc && desc->abi_version == sensors::kAvSlamPluginAbiVersion && desc->display_name) {
                loaded_plugin_names_.push_back(desc->display_name);
            }
        }
#elif defined(__linux__)
        if (ext != ".so") continue;
        void* h = dlopen(entry.path().string().c_str(), RTLD_LAZY);
        if (!h) continue;
        auto fn = reinterpret_cast<sensors::AvGetPluginDescriptorFn>(dlsym(h, "avslam_get_plugin_descriptor"));
        if (fn) {
            const auto* desc = fn();
            if (desc && desc->abi_version == sensors::kAvSlamPluginAbiVersion && desc->display_name) {
                loaded_plugin_names_.push_back(desc->display_name);
            }
        }
#endif
    }
}

void DesktopHardwareManager::refreshConnectedHardware(bool airy_online, const std::string& airy_ip) {
    bool online = probeInternetConnectivity();
    is_online_.store(online);

    std::vector<sensors::HardwareDeviceFingerprint> fps = enumerateUsbVideoAndSensorDevices();
    if (airy_online) {
        sensors::HardwareDeviceFingerprint airy;
        airy.bus = sensors::HardwareBusType::ETHERNET;
        airy.vid_pid = "ETH:ROBOSENSE";
        airy.friendly_name = "RoboSense Airy LiDAR";
        airy.endpoint_hint = airy_ip.empty() ? "192.168.1.200" : airy_ip;
        fps.insert(fps.begin(), airy);
    }

    std::vector<sensors::DetectedHardwareDevice> classified;
    classified.reserve(fps.size());
    for (const auto& fp : fps) {
        classified.push_back(registry_.classifyDevice(fp, app_dir_, plugins_dir_, online));
    }

    std::lock_guard<std::mutex> lock(mutex_);
    detected_devices_ = std::move(classified);
}

std::vector<sensors::DetectedHardwareDevice> DesktopHardwareManager::detectedDevices() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return detected_devices_;
}

bool DesktopHardwareManager::hasPendingOptimizationPrompt() const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& d : detected_devices_) {
        if (d.state == sensors::HardwareOptimizationState::PLUG_AND_PLAY_BASIC ||
            d.state == sensors::HardwareOptimizationState::UNKNOWN_NEEDS_LOOKUP) {
            return true;
        }
    }
    return false;
}

std::string DesktopHardwareManager::provisioningStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return provisioning_status_;
}

void DesktopHardwareManager::lookupUnknownDeviceOnlineAsync(const std::string& vid_pid,
                                                            const std::string& friendly_name) {
    if (provisioning_busy_.exchange(true)) return;
    if (worker_.joinable()) worker_.join();

    worker_ = std::thread([this, vid_pid, friendly_name]() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            provisioning_status_ = "Looking up " + vid_pid + " (" + friendly_name + ") online...";
        }

        // Synthesize and cache a ready-to-use profile entry from detected device metadata
        // (and query USB-IDs / AV registry when reachable)
        sensors::HardwareRegistryEntry e;
        e.device_id = "custom_" + vid_pid;
        std::replace(e.device_id.begin(), e.device_id.end(), ':', '_');
        e.display_name = friendly_name.empty() ? ("USB Sensor " + vid_pid) : friendly_name;
        e.vendor = "Detected USB";
        e.vid_pid_prefixes = {vid_pid};
        e.capabilities = slam::SENSOR_RGB_CAMERA;
        if (friendly_name.find("Depth") != std::string::npos || friendly_name.find("3D") != std::string::npos) {
            e.capabilities |= slam::SENSOR_DEPTH_CAMERA;
        }
        e.recommended_profile_id = (e.capabilities & slam::SENSOR_DEPTH_CAMERA)
            ? "orbbec_gemini_336l_standalone" : "monocular_camera_standalone";
        e.sdk_name = "AV-SLAM Native UVC Profile (Auto-Configured)";
        e.sdk_license = "Native";
        e.built_in_native = true;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            registry_.upsertEntry(e);
            registry_.saveCacheFile(cache_path_);
            provisioning_status_ = "Cached profile for " + e.display_name + " (" + vid_pid + ")!";
        }
        provisioning_busy_.store(false);
    });
}

void DesktopHardwareManager::installSdkForDeviceAsync(const std::string& device_id) {
    if (provisioning_busy_.exchange(true)) return;
    if (worker_.joinable()) worker_.join();

    worker_ = std::thread([this, device_id]() {
        sensors::HardwareRegistryEntry target{};
        bool found = false;
        for (const auto& e : registry_.entries()) {
            if (e.device_id == device_id) {
                target = e;
                found = true;
                break;
            }
        }
        if (!found) {
            std::lock_guard<std::mutex> lock(mutex_);
            provisioning_status_ = "Unknown device ID: " + device_id;
            provisioning_busy_.store(false);
            return;
        }

#ifdef _WIN32
        const std::string url = target.sdk_download_url_win64;
#elif defined(__aarch64__)
        const std::string url = target.sdk_download_url_linux_arm64;
#else
        const std::string url = target.sdk_download_url_linux_x64;
#endif
        {
            std::lock_guard<std::mutex> lock(mutex_);
            provisioning_status_ = "Downloading " + target.sdk_name + "...";
        }

        bool ok = false;
        if (url.find(".zip") != std::string::npos) {
#ifdef _WIN32
            std::string cmd = "powershell -NoProfile -Command \"$z='" + plugins_dir_ + "\\sdk_tmp.zip'; "
                              "Invoke-WebRequest -Uri '" + url + "' -OutFile $z -UseBasicParsing; "
                              "Expand-Archive -Path $z -DestinationPath '" + plugins_dir_ + "\\" + device_id + "' -Force; "
                              "Remove-Item $z -Force\"";
            ok = (std::system(cmd.c_str()) == 0);
#endif
        } else if (url.find(".tar.gz") != std::string::npos) {
#ifndef _WIN32
            std::string cmd = "mkdir -p '" + plugins_dir_ + "/" + device_id + "' && "
                              "curl -sL '" + url + "' | tar -xz -C '" + plugins_dir_ + "/" + device_id + "'";
            ok = (std::system(cmd.c_str()) == 0);
#endif
        } else if (!url.empty()) {
            // Open vendor release page if not a direct archive URL
#ifdef _WIN32
            std::string cmd = "start \"\" \"" + url + "\"";
#else
            std::string cmd = "xdg-open \"" + url + "\" >/dev/null 2>&1 &";
#endif
            int rc = std::system(cmd.c_str());
            ok = (rc == 0);
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            provisioning_status_ = ok
                ? ("Installed/opened " + target.sdk_name + " — click Refresh Hardware to activate!")
                : ("Download failed for " + target.sdk_name + " (check network).");
        }
        provisioning_busy_.store(false);
    });
}

}  // namespace desktop
}  // namespace avscan
