#include "DesktopCameraCapture.hpp"
#include "avscan/calibration/CameraLensCalibrator.hpp"
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstring>
#include <unordered_map>

#ifdef _WIN32
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <setupapi.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace avscan {
namespace desktop {

namespace {

std::mutex g_cam_path_map_mutex;
std::unordered_map<std::string, std::string> g_label_to_unique_path;

std::string toLowerCopy(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

double steadyNowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// Resolve true pinhole focal length for the opened RGB camera so Orbbec Gemini 336L's
// ultra-wide 0.476*W focal length is NEVER erroneously applied to VITURE Central RGB (0.820*W)
// or standard UVC cameras (0.80*W), preventing colorization compression/misalignment.
double resolveCameraFocalPx(const std::string& cam_name,
                            int frameW,
                            const core::CameraIntrinsics& fallback_intr) {
    const std::string nl = toLowerCopy(cam_name);
    const bool is_orbbec = (nl.find("orbbec") != std::string::npos ||
                            nl.find("gemini") != std::string::npos ||
                            nl.find("336") != std::string::npos);
    if (is_orbbec && fallback_intr.fx > 10.0 && fallback_intr.width > 0) {
        return fallback_intr.fx * (static_cast<double>(frameW) / static_cast<double>(fallback_intr.width));
    }
    if (nl.find("viture") != std::string::npos || nl.find("luma") != std::string::npos) {
        // Measured VITURE Luma Ultra Central RGB (0C45:636B): f = 525.0 px @ 640x480 (62.7 deg HFOV)
        return static_cast<double>(frameW) * 0.8203125;
    }
    return static_cast<double>(frameW) * 0.80;
}

// Gentle temporally-smoothed Gray-World Auto White Balance + low-light luminance lift.
// Eliminates the cold-blue dim-room cast on VITURE Central RGB (0C45:636B) and UVC webcams
// while leaving well-lit daylight frames virtually untouched (gains ~1.0).
void applyGentleWhiteBalanceAndExposure(core::RgbFrame& rf,
                                        double& ema_r, double& ema_g, double& ema_b,
                                        bool& ema_init) {
    const size_t n_pix = rf.rgb_bytes.size() / 3;
    if (n_pix < 64) return;
    double sr = 0.0, sg = 0.0, sb = 0.0;
    size_t cnt = 0;
    for (size_t i = 0; i < n_pix; i += 4) {
        sr += rf.rgb_bytes[i * 3 + 0];
        sg += rf.rgb_bytes[i * 3 + 1];
        sb += rf.rgb_bytes[i * 3 + 2];
        cnt++;
    }
    const double mr = std::max(4.0, sr / static_cast<double>(cnt));
    const double mg = std::max(4.0, sg / static_cast<double>(cnt));
    const double mb = std::max(4.0, sb / static_cast<double>(cnt));
    if (!ema_init) {
        ema_r = mr; ema_g = mg; ema_b = mb;
        ema_init = true;
    } else {
        constexpr double kAlpha = 0.18;
        ema_r = (1.0 - kAlpha) * ema_r + kAlpha * mr;
        ema_g = (1.0 - kAlpha) * ema_g + kAlpha * mg;
        ema_b = (1.0 - kAlpha) * ema_b + kAlpha * mb;
    }

    const double avg = (ema_r + ema_g + ema_b) / 3.0;
    const double lift = (avg < 72.0) ? std::clamp(82.0 / std::max(avg, 26.0), 1.0, 1.65) : 1.0;
    const double gr = std::clamp(avg / ema_r, 0.78, 1.48) * lift;
    const double gg = std::clamp(avg / ema_g, 0.78, 1.48) * lift;
    const double gb = std::clamp(avg / ema_b, 0.78, 1.48) * lift;

    // Fast 256-entry per-channel LUT (zero per-pixel float math)
    uint8_t lut_r[256], lut_g[256], lut_b[256];
    for (int i = 0; i < 256; ++i) {
        lut_r[i] = static_cast<uint8_t>(std::clamp(static_cast<int>(i * gr + 0.5), 0, 255));
        lut_g[i] = static_cast<uint8_t>(std::clamp(static_cast<int>(i * gg + 0.5), 0, 255));
        lut_b[i] = static_cast<uint8_t>(std::clamp(static_cast<int>(i * gb + 0.5), 0, 255));
    }
    uint8_t* rgb = rf.rgb_bytes.data();
    uint8_t* gray = rf.gray_bytes.data();
    const bool has_gray = (rf.gray_bytes.size() == n_pix);
    for (size_t i = 0; i < n_pix; ++i) {
        const uint8_t r = lut_r[rgb[i * 3 + 0]];
        const uint8_t g = lut_g[rgb[i * 3 + 1]];
        const uint8_t b = lut_b[rgb[i * 3 + 2]];
        rgb[i * 3 + 0] = r;
        rgb[i * 3 + 1] = g;
        rgb[i * 3 + 2] = b;
        if (has_gray) gray[i] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8);
    }
}

#ifdef __linux__
bool isLinuxVitureCentralRgbDevice(int video_idx) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path uev = fs::path("/sys/class/video4linux") / ("video" + std::to_string(video_idx)) / "device" / "uevent";
    std::ifstream fu(uev);
    std::string line;
    bool is_0c45_636b = false;
    while (std::getline(fu, line)) {
        if (line.find("c45/636b") != std::string::npos || line.find("0c45/636b") != std::string::npos ||
            line.find("C45/636B") != std::string::npos) {
            is_0c45_636b = true;
            break;
        }
    }
    if (!is_0c45_636b) return false;
    // Confirm VITURE XR headset (VID 35CA) is present on USB bus
    for (const auto& entry : fs::directory_iterator("/sys/bus/usb/devices", ec)) {
        if (!entry.is_directory()) continue;
        std::ifstream fv(entry.path() / "idVendor");
        std::string vid;
        if (std::getline(fv, vid) && (vid.find("35ca") != std::string::npos || vid.find("35CA") != std::string::npos)) {
            return true;
        }
    }
    return false;
}
#endif

#ifdef _WIN32
std::string wideToUtf8(const wchar_t* wstr) {
    if (!wstr) return "";
    int len = WideCharToMultiByte(CP_UTF8, 0, wstr, -1, nullptr, 0, nullptr, nullptr);
    if (len <= 1) return "";
    std::string out(static_cast<size_t>(len - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, wstr, -1, &out[0], len, nullptr, nullptr);
    return out;
}

bool isWindowsVitureHeadsetPresent() {
    HDEVINFO devInfo = SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
    if (devInfo == INVALID_HANDLE_VALUE) return false;
    SP_DEVINFO_DATA devData{};
    devData.cbSize = sizeof(devData);
    bool found = false;
    for (DWORD i = 0; SetupDiEnumDeviceInfo(devInfo, i, &devData); ++i) {
        wchar_t instId[512]{};
        if (!SetupDiGetDeviceInstanceIdW(devInfo, &devData, instId, 512, nullptr)) continue;
        std::wstring up(instId);
        for (auto& ch : up) ch = static_cast<wchar_t>(towupper(ch));
        if (up.find(L"VID_35CA") != std::wstring::npos) {
            found = true;
            break;
        }
    }
    SetupDiDestroyDeviceInfoList(devInfo);
    return found;
}

bool isWindowsVitureCentralRgbSymLink(const std::string& sym, bool viture_present) {
    if (!viture_present) return false;
    std::string lo = toLowerCopy(sym);
    return (lo.find("vid_0c45&pid_636b") != std::string::npos ||
            lo.find("vid_35ca") != std::string::npos);
}
#endif

}  // namespace

DesktopCameraCapture::~DesktopCameraCapture() {
    stop();
}

void DesktopCameraCapture::setPreferredCameraHint(const std::string& name_hint,
                                                  const core::CameraIntrinsics& fallback_intrinsics) {
    std::lock_guard<std::mutex> lock(mutex_);
    preferred_hint_ = name_hint;
    fallback_intrinsics_ = fallback_intrinsics;
}

void DesktopCameraCapture::setExactCameraNameOverride(const std::string& exact_name) {
    std::lock_guard<std::mutex> lock(mutex_);
    exact_camera_override_ = exact_name;
}

std::string DesktopCameraCapture::exactCameraNameOverride() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return exact_camera_override_;
}

void DesktopCameraCapture::setFrameCallback(FrameCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_frame_ = std::move(cb);
}

std::string DesktopCameraCapture::activeCameraName() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_camera_name_;
}

std::string DesktopCameraCapture::statusSummary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_summary_;
}

std::string DesktopCameraCapture::resolveSymbolicLinkForLabel(const std::string& display_label) {
    std::lock_guard<std::mutex> lk(g_cam_path_map_mutex);
    auto it = g_label_to_unique_path.find(display_label);
    return (it != g_label_to_unique_path.end()) ? it->second : "";
}

std::vector<std::string> DesktopCameraCapture::enumerateCameraNames() const {
    std::vector<std::string> names;
    std::unordered_map<std::string, int> seen_counts;
    std::unordered_map<std::string, std::string> new_map;
#ifdef _WIN32
    const bool viture_present = isWindowsVitureHeadsetPresent();
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    MFStartup(MF_VERSION);
    IMFAttributes* attrs = nullptr;
    if (SUCCEEDED(MFCreateAttributes(&attrs, 1))) {
        attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        IMFActivate** devices = nullptr;
        UINT32 count = 0;
        if (SUCCEEDED(MFEnumDeviceSources(attrs, &devices, &count))) {
            for (UINT32 i = 0; i < count; ++i) {
                wchar_t* fname = nullptr;
                wchar_t* slink = nullptr;
                UINT32 flen = 0, slen = 0;
                std::string friendly, sym;
                if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &fname, &flen))) {
                    friendly = wideToUtf8(fname);
                    CoTaskMemFree(fname);
                }
                if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &slink, &slen))) {
                    sym = wideToUtf8(slink);
                    CoTaskMemFree(slink);
                }
                if (isWindowsVitureCentralRgbSymLink(sym, viture_present)) {
                    friendly = "VITURE Luma Ultra Central RGB (Color)";
                }
                if (!friendly.empty()) {
                    // Exclude dedicated Depth / IR UVC endpoints (e.g. "Orbbec Gemini 336L Depth")
                    // from the RGB Camera list so they are exclusively owned by DesktopDepthCapture
                    // and never collide or show duplicate [USB #1] camera entries!
                    const std::string fl = toLowerCopy(friendly);
                    const bool is_depth_or_ir =
                        (fl.find("depth") != std::string::npos ||
                         fl.find("infrared") != std::string::npos ||
                         fl.find(" ir") != std::string::npos ||
                         fl.find("ir ") != std::string::npos);
                    if (!is_depth_or_ir) {
                        int port_idx = ++seen_counts[friendly];
                        std::string label = friendly + " [USB #" + std::to_string(port_idx) + "]";
                        names.push_back(label);
                        if (!sym.empty()) new_map[label] = sym;
                    }
                }
                devices[i]->Release();
            }
            CoTaskMemFree(devices);
        }
        attrs->Release();
    }
    MFShutdown();
    if (SUCCEEDED(hrCom)) CoUninitialize();
#elif defined(__linux__)
    for (int i = 0; i < 16; ++i) {
        std::string dev = "/dev/video" + std::to_string(i);
        int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) continue;
        v4l2_capability cap{};
        if (::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
            const uint32_t dev_caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
            if (dev_caps & V4L2_CAP_VIDEO_CAPTURE) {
                std::string card(reinterpret_cast<const char*>(cap.card));
                if (isLinuxVitureCentralRgbDevice(i)) {
                    card = "VITURE Luma Ultra Central RGB (Color)";
                }
                int port_idx = ++seen_counts[card];
                std::string label = card + " [USB #" + std::to_string(port_idx) + " · " + dev + "]";
                names.push_back(label);
                new_map[label] = dev;
            }
        }
        ::close(fd);
    }
#endif
    {
        std::lock_guard<std::mutex> lk(g_cam_path_map_mutex);
        g_label_to_unique_path = std::move(new_map);
    }
    return names;
}

bool DesktopCameraCapture::start(int target_fps) {
    if (running_.load()) return true;
    stop();
    target_fps_ = std::clamp(target_fps, 5, 60);
    frames_delivered_.store(0);
    measured_fps_.store(0.0);
    run_flag_ = std::make_shared<std::atomic<bool>>(true);
    worker_exited_ = std::make_shared<std::atomic<bool>>(false);
    running_.store(true);
    worker_ = std::thread(&DesktopCameraCapture::captureLoop, this, run_flag_, worker_exited_);
    return true;
}

void DesktopCameraCapture::stop() {
    running_.store(false);
    if (run_flag_) run_flag_->store(false);
#ifdef _WIN32
    IMFMediaSource* srcToShutdown = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        srcToShutdown = static_cast<IMFMediaSource*>(active_mf_source_);
        active_mf_source_ = nullptr;
    }
    if (srcToShutdown) {
        srcToShutdown->Shutdown();
        srcToShutdown->Release();
    }
#endif
    if (worker_.joinable()) {
        // Bounded 250 ms wait: if Windows MFReadWrite.dll stalls in a USB driver, detach cleanly
        // so the GUI thread NEVER freezes permanently!
        for (int i = 0; i < 50; ++i) {
            if (!worker_exited_ || worker_exited_->load()) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        if (!worker_exited_ || worker_exited_->load()) {
            worker_.join();
        } else {
            worker_.detach();
        }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    status_summary_ = "IDLE";
}

void DesktopCameraCapture::captureLoop(std::shared_ptr<std::atomic<bool>> run_flag,
                                       std::shared_ptr<std::atomic<bool>> exited_flag) {
    struct ExitGuard {
        std::shared_ptr<std::atomic<bool>> flag;
        ~ExitGuard() { if (flag) flag->store(true); }
    } exit_guard{std::move(exited_flag)};
#ifdef _WIN32
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (FAILED(MFStartup(MF_VERSION))) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "MF_INIT_FAILED";
        running_.store(false);
        if (SUCCEEDED(hrCom)) CoUninitialize();
        return;
    }

    IMFAttributes* attrs = nullptr;
    IMFActivate** devices = nullptr;
    UINT32 count = 0;
    IMFMediaSource* source = nullptr;
    IMFSourceReader* reader = nullptr;

    std::string hint;
    std::string exact_override;
    core::CameraIntrinsics fallback_intr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        hint = toLowerCopy(preferred_hint_);
        exact_override = exact_camera_override_;
        fallback_intr = fallback_intrinsics_;
    }

    if (SUCCEEDED(MFCreateAttributes(&attrs, 1))) {
        attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        if (SUCCEEDED(MFEnumDeviceSources(attrs, &devices, &count)) && count > 0) {
            const bool viture_present = isWindowsVitureHeadsetPresent();
            const std::string target_sym = resolveSymbolicLinkForLabel(exact_override);
            // Score every enumerated UVC camera so unique USB path matches 100% identically,
            // and auto-select prefers Orbbec Gemini 336L RGB / VITURE Central RGB over Depth/IR/Front
            auto scoreCameraName = [&](const std::string& rawName, const std::string& symLink) -> int {
                const bool is_viture_cam = isWindowsVitureCentralRgbSymLink(symLink, viture_present);
                const std::string effName = is_viture_cam ? std::string("VITURE Luma Ultra Central RGB (Color)") : rawName;
                if (!target_sym.empty() && symLink == target_sym) {
                    return 200000;
                }
                if (!exact_override.empty() &&
                    (effName == exact_override || exact_override.rfind(effName + " [USB #", 0) == 0 ||
                     rawName == exact_override || exact_override.rfind(rawName + " [USB #", 0) == 0)) {
                    return 100000;
                }
                std::string nl = toLowerCopy(effName);
                int score = 0;
                // Strictly penalize Depth / IR / Infrared endpoints (Orbbec exposes separate Depth/IR/RGB UVC devices)
                if (nl.find("depth") != std::string::npos ||
                    nl.find("infrared") != std::string::npos ||
                    nl.find(" ir") != std::string::npos ||
                    nl.find("ir ") != std::string::npos ||
                    nl.find("_ir") != std::string::npos) {
                    score -= 1000;
                }
                if (!hint.empty() && nl.find(hint) != std::string::npos) score += 100;
                if (nl.find("orbbec") != std::string::npos) score += 90;
                if (nl.find("gemini") != std::string::npos) score += 90;
                if (nl.find("336") != std::string::npos) score += 90;
                if (nl.find("viture") != std::string::npos || nl.find("luma") != std::string::npos || nl.find("carina") != std::string::npos) score += 85;
                if (nl.find("elp") != std::string::npos || nl.find("global shutter") != std::string::npos ||
                    nl.find("arducam") != std::string::npos || nl.find("hd usb") != std::string::npos ||
                    nl.find("usb camera") != std::string::npos || nl.find("5mp") != std::string::npos) score += 75;
                if (nl.find("rgb") != std::string::npos || nl.find("color") != std::string::npos) score += 60;
                if (nl.find("surface") != std::string::npos || nl.find("integrated") != std::string::npos) score -= 20;
                return score;
            };

            UINT32 chosen = 0;
            int best_score = -100000;
            std::string chosen_name;
            for (UINT32 i = 0; i < count; ++i) {
                wchar_t* fname = nullptr;
                wchar_t* slink = nullptr;
                UINT32 flen = 0, slen = 0;
                std::string n, sym;
                if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &fname, &flen))) {
                    n = wideToUtf8(fname);
                    CoTaskMemFree(fname);
                }
                if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &slink, &slen))) {
                    sym = wideToUtf8(slink);
                    CoTaskMemFree(slink);
                }
                int sc = scoreCameraName(n, sym);
                if (sc > best_score) {
                    best_score = sc;
                    chosen = i;
                    const std::string eff = isWindowsVitureCentralRgbSymLink(sym, viture_present)
                        ? std::string("VITURE Luma Ultra Central RGB (Color)") : n;
                    chosen_name = exact_override.empty() ? eff : exact_override;
                }
            }
            if (SUCCEEDED(devices[chosen]->ActivateObject(IID_PPV_ARGS(&source)))) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (active_mf_source_) {
                        static_cast<IMFMediaSource*>(active_mf_source_)->Release();
                    }
                    source->AddRef();
                    active_mf_source_ = source;
                }
                IMFAttributes* rAttrs = nullptr;
                MFCreateAttributes(&rAttrs, 2);
                if (rAttrs) {
                    rAttrs->SetUINT32(MF_SOURCE_READER_ENABLE_VIDEO_PROCESSING, TRUE);
                    rAttrs->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, TRUE);
                }
                if (SUCCEEDED(MFCreateSourceReaderFromMediaSource(source, rAttrs, &reader))) {
                    // Pick optimal native capture mode first: prefer 1280x720 @ >=25 FPS (MJPG/NV12/YUY2)
                    // so high-MP USB cameras (like 48MP ELP 32E4:4802) run at 30 FPS HD instead of 20 FPS VGA!
                    {
                        IMFMediaType* bestNative = nullptr;
                        int bestScore = -100000;
                        for (DWORD mi = 0; ; ++mi) {
                            IMFMediaType* nt = nullptr;
                            HRESULT hrN = reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, mi, &nt);
                            if (FAILED(hrN) || !nt) break;
                            UINT32 nw = 0, nh = 0, fpsNum = 0, fpsDen = 1;
                            GUID sub = GUID_NULL;
                            MFGetAttributeSize(nt, MF_MT_FRAME_SIZE, &nw, &nh);
                            MFGetAttributeRatio(nt, MF_MT_FRAME_RATE, &fpsNum, &fpsDen);
                            nt->GetGUID(MF_MT_SUBTYPE, &sub);
                            double fps = (fpsDen > 0) ? (static_cast<double>(fpsNum) / static_cast<double>(fpsDen)) : 0.0;
                            int sc = 0;
                            if (nw == 1280 && nh == 720) sc += 200;
                            else if (nw >= 960 && nw <= 1280 && nh >= 540 && nh <= 960) sc += 140;
                            else if (nw == 640 && nh == 480) sc += 90;
                            else if (nw > 1920) sc -= 200;
                            if (target_fps_ <= 20) {
                                // Multi-camera USB 2.0 mode: strongly prefer compressed MJPG + <=20 fps
                                // so 3+ ELP cameras share USB hub bandwidth cleanly without dropping Cam 1!
                                if (sub == MFVideoFormat_MJPG) sc += 260;
                                if (fps >= 12.0 && fps <= 22.0) sc += 120;
                                else if (fps > 22.0 && fps <= 31.0) sc += 70;
                                else if (fps < 10.0) sc -= 150;
                            } else {
                                if (fps >= 28.0) sc += 120;
                                else if (fps >= 20.0) sc += 60;
                                else if (fps < 12.0) sc -= 150;
                                if (sub == MFVideoFormat_MJPG) sc += 120;
                            }
                            if (sc > bestScore) {
                                bestScore = sc;
                                if (bestNative) bestNative->Release();
                                bestNative = nt;
                            } else {
                                nt->Release();
                            }
                        }
                        if (bestNative) {
                            reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, bestNative);
                            bestNative->Release();
                        }
                    }

                    // Request uncompressed RGB32 first (MF auto-decodes MJPG/YUY2/NV12 into RGB32);
                    // if rejected, fall back explicitly to RGB24, YUY2, UYVY, or NV12.
                    const GUID preferredSubtypes[5] = {
                        MFVideoFormat_RGB32, MFVideoFormat_RGB24, MFVideoFormat_YUY2,
                        MFVideoFormat_UYVY, MFVideoFormat_NV12
                    };
                    for (const GUID& sub : preferredSubtypes) {
                        IMFMediaType* outType = nullptr;
                        if (SUCCEEDED(MFCreateMediaType(&outType))) {
                            outType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
                            outType->SetGUID(MF_MT_SUBTYPE, sub);
                            HRESULT setHr = reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, outType);
                            outType->Release();
                            if (SUCCEEDED(setHr)) break;
                        }
                    }
                    std::lock_guard<std::mutex> lock(mutex_);
                    active_camera_name_ = chosen_name;
                    status_summary_ = "LIVE: " + chosen_name;
                }
                if (rAttrs) rAttrs->Release();
            }
            for (UINT32 i = 0; i < count; ++i) devices[i]->Release();
            CoTaskMemFree(devices);
        }
        attrs->Release();
    }

    if (!reader) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "NO_CAMERA (LiDAR-only mode active)";
        if (source) source->Release();
        MFShutdown();
        if (SUCCEEDED(hrCom)) CoUninitialize();
        running_.store(false);
        return;
    }

    UINT32 frameW = 640, frameH = 480;
    GUID actualSubtype = MFVideoFormat_RGB32;
    LONG defaultStride = 0;
    IMFMediaType* curType = nullptr;
    if (SUCCEEDED(reader->GetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, &curType))) {
        MFGetAttributeSize(curType, MF_MT_FRAME_SIZE, &frameW, &frameH);
        curType->GetGUID(MF_MT_SUBTYPE, &actualSubtype);
        UINT32 strideU32 = 0;
        if (SUCCEEDED(curType->GetUINT32(MF_MT_DEFAULT_STRIDE, &strideU32))) {
            defaultStride = static_cast<LONG>(strideU32);
        }
        curType->Release();
    }
    const bool isRgb32 = (actualSubtype == MFVideoFormat_RGB32 || actualSubtype == MFVideoFormat_ARGB32);
    const bool isRgb24 = (actualSubtype == MFVideoFormat_RGB24);
    const bool isYuy2  = (actualSubtype == MFVideoFormat_YUY2);
    const bool isUyvy  = (actualSubtype == MFVideoFormat_UYVY);
    const bool isNv12  = (actualSubtype == MFVideoFormat_NV12);
    const bool supportedFmt = (isRgb32 || isRgb24 || isYuy2 || isUyvy || isNv12);
    const bool flipVertical = (defaultStride < 0);
    const size_t expectedRowBytes = isRgb32 ? (static_cast<size_t>(frameW) * 4)
                                  : (isRgb24 ? (static_cast<size_t>(frameW) * 3)
                                  : ((isYuy2 || isUyvy) ? (static_cast<size_t>(frameW) * 2)
                                                        : static_cast<size_t>(frameW)));
    const size_t rowStride = (defaultStride != 0)
        ? std::max(expectedRowBytes, static_cast<size_t>(std::abs(defaultStride)))
        : expectedRowBytes;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const char* fmtTag = isRgb32 ? "RGB32" : (isRgb24 ? "RGB24" : (isYuy2 ? "YUY2" : (isUyvy ? "UYVY" : (isNv12 ? "NV12" : "UNSUPPORTED"))));
        status_summary_ = std::string("LIVE [") + fmtTag + " " + std::to_string(frameW) + "x" +
                          std::to_string(frameH) + "]: " + active_camera_name_;
    }

    double fps_window_start = steadyNowSec();
    uint64_t fps_window_frames = 0;
    uint64_t seq = 0;
    double wb_ema_r = 128.0, wb_ema_g = 128.0, wb_ema_b = 128.0;
    bool wb_ema_init = false;
    bool lens_auto_checked = false;
    core::CameraIntrinsics auto_lens_intr{};
    bool has_auto_lens_intr = false;

    while (run_flag && run_flag->load()) {
        DWORD streamIdx = 0, flags = 0;
        LONGLONG llTs = 0;
        IMFSample* sample = nullptr;
        HRESULT hr = reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &llTs, &sample);
        if (FAILED(hr) || !sample) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        if (!supportedFmt) {
            sample->Release();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        IMFMediaBuffer* buf = nullptr;
        if (SUCCEEDED(sample->ConvertToContiguousBuffer(&buf))) {
            BYTE* raw = nullptr;
            DWORD maxLen = 0, curLen = 0;
            const size_t minBytes = isNv12
                ? (rowStride * frameH + rowStride * (frameH / 2))
                : (rowStride * frameH);
            if (SUCCEEDED(buf->Lock(&raw, &maxLen, &curLen)) && raw && curLen >= minBytes) {
                int scale = (frameW >= 1920) ? 4 : ((frameW >= 1000) ? 2 : 1);
                int dstW = static_cast<int>(frameW) / scale;
                int dstH = static_cast<int>(frameH) / scale;

                core::RgbFrame rf;
                rf.frame_id = ++seq;
                rf.timestamp_sec = steadyNowSec();
                rf.intrinsics.width = dstW;
                rf.intrinsics.height = dstH;
                double fx_src = resolveCameraFocalPx(active_camera_name_, static_cast<int>(frameW), fallback_intr);
                rf.intrinsics.fx = fx_src / scale;
                rf.intrinsics.fy = rf.intrinsics.fx;
                rf.intrinsics.cx = dstW * 0.5;
                rf.intrinsics.cy = dstH * 0.5;
                if (has_auto_lens_intr) {
                    rf.intrinsics = auto_lens_intr;
                }
                rf.rgb_bytes.resize(static_cast<size_t>(dstW * dstH * 3));
                rf.gray_bytes.resize(static_cast<size_t>(dstW * dstH));

                if (isRgb32) {
                    for (int y = 0; y < dstH; ++y) {
                        const int srcY = flipVertical ? (static_cast<int>(frameH) - 1 - y * scale) : (y * scale);
                        const BYTE* row = raw + static_cast<size_t>(srcY) * rowStride;
                        for (int x = 0; x < dstW; ++x) {
                            const BYTE* px = row + static_cast<size_t>(x * scale) * 4;
                            uint8_t b = px[0], g = px[1], r = px[2];
                            size_t idx = static_cast<size_t>(y * dstW + x);
                            rf.rgb_bytes[idx * 3 + 0] = r;
                            rf.rgb_bytes[idx * 3 + 1] = g;
                            rf.rgb_bytes[idx * 3 + 2] = b;
                            rf.gray_bytes[idx] = static_cast<uint8_t>((77 * r + 150 * g + 29 * b) >> 8);
                        }
                    }
                } else if (isRgb24) {
                    for (int y = 0; y < dstH; ++y) {
                        const int srcY = flipVertical ? (static_cast<int>(frameH) - 1 - y * scale) : (y * scale);
                        const BYTE* row = raw + static_cast<size_t>(srcY) * rowStride;
                        for (int x = 0; x < dstW; ++x) {
                            const BYTE* px = row + static_cast<size_t>(x * scale) * 3;
                            uint8_t b = px[0], g = px[1], r = px[2];
                            size_t idx = static_cast<size_t>(y * dstW + x);
                            rf.rgb_bytes[idx * 3 + 0] = r;
                            rf.rgb_bytes[idx * 3 + 1] = g;
                            rf.rgb_bytes[idx * 3 + 2] = b;
                            rf.gray_bytes[idx] = static_cast<uint8_t>((77 * r + 150 * g + 29 * b) >> 8);
                        }
                    }
                } else if (isYuy2 || isUyvy) {
                    for (int y = 0; y < dstH; ++y) {
                        const BYTE* row = raw + static_cast<size_t>(y * scale) * rowStride;
                        for (int x = 0; x < dstW; ++x) {
                            int sx = (x * scale) & ~1;  // align to 4-byte macropixel
                            const BYTE* p = row + static_cast<size_t>(sx) * 2;
                            int y0 = isYuy2 ? p[0] : p[1];
                            int u  = (isYuy2 ? p[1] : p[0]) - 128;
                            int v  = (isYuy2 ? p[3] : p[2]) - 128;
                            int r = std::clamp(static_cast<int>(y0 + 1.402 * v), 0, 255);
                            int g = std::clamp(static_cast<int>(y0 - 0.344136 * u - 0.714136 * v), 0, 255);
                            int bl = std::clamp(static_cast<int>(y0 + 1.772 * u), 0, 255);
                            size_t idx = static_cast<size_t>(y * dstW + x);
                            rf.gray_bytes[idx] = static_cast<uint8_t>(y0);
                            rf.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(r);
                            rf.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(g);
                            rf.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(bl);
                        }
                    }
                } else if (isNv12) {
                    const BYTE* yPlane = raw;
                    const BYTE* uvPlane = raw + rowStride * frameH;
                    for (int y = 0; y < dstH; ++y) {
                        int sy = y * scale;
                        const BYTE* yRow = yPlane + static_cast<size_t>(sy) * rowStride;
                        const BYTE* uvRow = uvPlane + static_cast<size_t>(sy / 2) * rowStride;
                        for (int x = 0; x < dstW; ++x) {
                            int sx = x * scale;
                            int y0 = yRow[sx];
                            int u = uvRow[(sx & ~1) + 0] - 128;
                            int v = uvRow[(sx & ~1) + 1] - 128;
                            int r = std::clamp(static_cast<int>(y0 + 1.402 * v), 0, 255);
                            int g = std::clamp(static_cast<int>(y0 - 0.344136 * u - 0.714136 * v), 0, 255);
                            int bl = std::clamp(static_cast<int>(y0 + 1.772 * u), 0, 255);
                            size_t idx = static_cast<size_t>(y * dstW + x);
                            rf.gray_bytes[idx] = static_cast<uint8_t>(y0);
                            rf.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(r);
                            rf.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(g);
                            rf.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(bl);
                        }
                    }
                }
                buf->Unlock();
                if (!has_auto_lens_intr && seq >= 4 && (seq == 4 || (seq <= 180 && (seq % 12 == 0)))) {
                    lens_auto_checked = true;
                    auto det = calibration::CameraLensCalibrator::detectCircularMaskAndLens(
                        rf.gray_bytes, dstW, dstH, rf.intrinsics);
                    if (det.circular_lens_detected) {
                        auto_lens_intr = rf.intrinsics;
                        has_auto_lens_intr = true;
                        std::lock_guard<std::mutex> lock(mutex_);
                        status_summary_ += " [AUTO-FISHEYE R=" +
                                           std::to_string(static_cast<int>(det.circle_radius_px)) + "px]";
                    }
                }
                applyGentleWhiteBalanceAndExposure(rf, wb_ema_r, wb_ema_g, wb_ema_b, wb_ema_init);

                frames_delivered_.fetch_add(1);
                fps_window_frames++;
                double now = steadyNowSec();
                if (now - fps_window_start >= 1.0) {
                    measured_fps_.store(static_cast<double>(fps_window_frames) / (now - fps_window_start));
                    fps_window_start = now;
                    fps_window_frames = 0;
                }

                if (run_flag && run_flag->load()) {
                    FrameCallback cb;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        cb = on_frame_;
                    }
                    if (cb) cb(rf);
                }
            }
            buf->Release();
        }
        sample->Release();
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_mf_source_) {
            static_cast<IMFMediaSource*>(active_mf_source_)->Release();
            active_mf_source_ = nullptr;
        }
    }
    reader->Release();
    if (source) source->Release();
    MFShutdown();
    if (SUCCEEDED(hrCom)) CoUninitialize();

#elif defined(__linux__)
    // Native Linux / Jetson V4L2 capture (Orbbec Gemini 336L RGB endpoint or any UVC camera)
    std::string chosen_dev;
    std::string chosen_name;
    std::string hint;
    std::string exact_override;
    core::CameraIntrinsics fallback_intr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        hint = toLowerCopy(preferred_hint_);
        exact_override = exact_camera_override_;
        fallback_intr = fallback_intrinsics_;
    }

    const std::string target_dev = resolveSymbolicLinkForLabel(exact_override);
    int best_v4l2_score = -100000;
    for (int i = 0; i < 16; ++i) {
        std::string dev = "/dev/video" + std::to_string(i);
        int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) continue;
        v4l2_capability cap{};
        if (::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
            const uint32_t dev_caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
            if (dev_caps & V4L2_CAP_VIDEO_CAPTURE) {
                std::string card(reinterpret_cast<const char*>(cap.card));
                if (isLinuxVitureCentralRgbDevice(i)) {
                    card = "VITURE Luma Ultra Central RGB (Color)";
                }
                std::string cl = toLowerCopy(card);
                int sc = 0;
                if (!target_dev.empty() && dev == target_dev) {
                    sc = 200000;
                } else if (!exact_override.empty() &&
                           (card == exact_override || exact_override.rfind(card + " [USB #", 0) == 0 ||
                            exact_override.find(dev) != std::string::npos)) {
                    sc = 100000;
                } else {
                    if (cl.find("depth") != std::string::npos || cl.find("infrared") != std::string::npos ||
                        cl.find(" ir") != std::string::npos || cl.find("_ir") != std::string::npos) {
                        sc -= 1000;
                    }
                    if (!hint.empty() && cl.find(hint) != std::string::npos) sc += 100;
                    if (cl.find("orbbec") != std::string::npos || cl.find("gemini") != std::string::npos || cl.find("336") != std::string::npos) sc += 90;
                    if (cl.find("viture") != std::string::npos || cl.find("luma") != std::string::npos || cl.find("carina") != std::string::npos) sc += 85;
                    if (cl.find("rgb") != std::string::npos || cl.find("color") != std::string::npos) sc += 60;
                }
                if (sc > best_v4l2_score) {
                    best_v4l2_score = sc;
                    chosen_dev = dev;
                    chosen_name = exact_override.empty() ? card : exact_override;
                }
            }
        }
        ::close(fd);
    }

    if (chosen_dev.empty()) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "NO_CAMERA (LiDAR-only mode active)";
        running_.store(false);
        return;
    }

    int fd = ::open(chosen_dev.c_str(), O_RDWR);
    if (fd < 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "CAMERA_OPEN_FAILED";
        running_.store(false);
        return;
    }

    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = 640;
    fmt.fmt.pix.height = 480;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (::ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        ::ioctl(fd, VIDIOC_G_FMT, &fmt);
    }
    int frameW = static_cast<int>(fmt.fmt.pix.width);
    int frameH = static_cast<int>(fmt.fmt.pix.height);
    const uint32_t pixfmt = fmt.fmt.pix.pixelformat;
    if (frameW < 16 || frameH < 16) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "CAMERA_FMT_UNSUPPORTED";
        ::close(fd);
        running_.store(false);
        return;
    }

    v4l2_requestbuffers req{};
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0) {
        ::close(fd);
        running_.store(false);
        return;
    }

    struct MmapBuf { void* ptr{nullptr}; size_t len{0}; };
    std::vector<MmapBuf> bufs(req.count);
    for (unsigned i = 0; i < req.count; ++i) {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        if (::ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) continue;
        void* mapped = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (mapped == MAP_FAILED) continue;
        bufs[i].len = b.length;
        bufs[i].ptr = mapped;
        ::ioctl(fd, VIDIOC_QBUF, &b);
    }

    v4l2_buf_type btype = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd, VIDIOC_STREAMON, &btype) < 0) {
        for (auto& mb : bufs) if (mb.ptr) ::munmap(mb.ptr, mb.len);
        ::close(fd);
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "CAMERA_STREAMON_FAILED";
        running_.store(false);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        active_camera_name_ = chosen_name;
        status_summary_ = "LIVE (V4L2 " + std::to_string(frameW) + "x" + std::to_string(frameH) + "): " + chosen_name;
    }

    // Configure clean low-light V4L2 camera controls (auto WB + aperture-priority AE + backlight + adaptive gain)
    auto setV4l2Ctrl = [&](uint32_t id, int32_t val) {
        v4l2_control ctrl{};
        ctrl.id = id;
        ctrl.value = val;
        (void)::ioctl(fd, VIDIOC_S_CTRL, &ctrl);
    };
    setV4l2Ctrl(V4L2_CID_AUTO_WHITE_BALANCE, 1);
    setV4l2Ctrl(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_APERTURE_PRIORITY);
    setV4l2Ctrl(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 1);
    setV4l2Ctrl(V4L2_CID_BACKLIGHT_COMPENSATION, 1);
    setV4l2Ctrl(V4L2_CID_GAMMA, 135);

    bool has_gain_ctrl = false;
    int32_t gain_min = 0, gain_max = 60, cur_gain = 0;
    {
        v4l2_queryctrl qctrl{};
        qctrl.id = V4L2_CID_GAIN;
        if (::ioctl(fd, VIDIOC_QUERYCTRL, &qctrl) == 0 && !(qctrl.flags & V4L2_CTRL_FLAG_DISABLED)) {
            has_gain_ctrl = true;
            gain_min = qctrl.minimum;
            gain_max = std::min<int32_t>(qctrl.maximum, 60);
            v4l2_control gcur{};
            gcur.id = V4L2_CID_GAIN;
            if (::ioctl(fd, VIDIOC_G_CTRL, &gcur) == 0) cur_gain = gcur.value;
        }
    }

    double wb_ema_r = 128.0, wb_ema_g = 128.0, wb_ema_b = 128.0;
    bool wb_ema_init = false;
    uint64_t seq = 0;
    double fps_t0 = steadyNowSec();
    uint64_t fps_cnt = 0;
    while (run_flag && run_flag->load()) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd, &fds);
        timeval tv{0, 100000};
        if (::select(fd + 1, &fds, nullptr, nullptr, &tv) <= 0) continue;

        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd, VIDIOC_DQBUF, &b) < 0) continue;
        if (b.index >= bufs.size() || !bufs[b.index].ptr) {
            ::ioctl(fd, VIDIOC_QBUF, &b);
            continue;
        }

        const uint8_t* raw = static_cast<const uint8_t*>(bufs[b.index].ptr);
        const int scale = (frameW >= 1280) ? 4 : ((frameW >= 640) ? 2 : 1);
        int dstW = frameW / scale;
        int dstH = frameH / scale;
        core::RgbFrame rf;
        rf.frame_id = ++seq;
        rf.timestamp_sec = steadyNowSec();
        rf.intrinsics.width = dstW;
        rf.intrinsics.height = dstH;
        double fx_src = resolveCameraFocalPx(chosen_name, frameW, fallback_intr);
        rf.intrinsics.fx = fx_src / scale;
        rf.intrinsics.fy = rf.intrinsics.fx;
        rf.intrinsics.cx = dstW * 0.5;
        rf.intrinsics.cy = dstH * 0.5;
        rf.rgb_bytes.resize(static_cast<size_t>(dstW * dstH * 3));
        rf.gray_bytes.resize(static_cast<size_t>(dstW * dstH));

        if (pixfmt == V4L2_PIX_FMT_GREY && b.bytesused >= static_cast<uint32_t>(frameW * frameH)) {
            for (int y = 0; y < dstH; ++y) {
                const uint8_t* row = raw + static_cast<size_t>(y * scale) * static_cast<size_t>(frameW);
                for (int x = 0; x < dstW; ++x) {
                    uint8_t g = row[x * scale];
                    size_t idx = static_cast<size_t>(y * dstW + x);
                    rf.gray_bytes[idx] = g;
                    rf.rgb_bytes[idx * 3 + 0] = g;
                    rf.rgb_bytes[idx * 3 + 1] = g;
                    rf.rgb_bytes[idx * 3 + 2] = g;
                }
            }
        } else if (pixfmt == V4L2_PIX_FMT_UYVY && b.bytesused >= static_cast<uint32_t>(frameW * frameH * 2)) {
            for (int y = 0; y < dstH; ++y) {
                const uint8_t* row = raw + static_cast<size_t>(y * scale) * static_cast<size_t>(frameW * 2);
                for (int x = 0; x < dstW; ++x) {
                    int sx = (x * scale) & ~1;
                    const uint8_t* p = row + static_cast<size_t>(sx) * 2;
                    int u = p[0] - 128, y0 = p[1], v = p[2] - 128;
                    int r = std::clamp(static_cast<int>(y0 + 1.402 * v), 0, 255);
                    int g = std::clamp(static_cast<int>(y0 - 0.344136 * u - 0.714136 * v), 0, 255);
                    int bl = std::clamp(static_cast<int>(y0 + 1.772 * u), 0, 255);
                    size_t idx = static_cast<size_t>(y * dstW + x);
                    rf.gray_bytes[idx] = static_cast<uint8_t>(y0);
                    rf.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(r);
                    rf.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(g);
                    rf.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(bl);
                }
            }
        } else if (b.bytesused >= static_cast<uint32_t>(frameW * frameH * 2)) {
            // Default YUYV (Y0 U Y1 V)
            for (int y = 0; y < dstH; ++y) {
                const uint8_t* row = raw + static_cast<size_t>(y * scale) * static_cast<size_t>(frameW * 2);
                for (int x = 0; x < dstW; ++x) {
                    int sx = (x * scale) & ~1;
                    const uint8_t* p = row + static_cast<size_t>(sx) * 2;
                    int y0 = p[0], u = p[1] - 128, v = p[3] - 128;
                    int r = std::clamp(static_cast<int>(y0 + 1.402 * v), 0, 255);
                    int g = std::clamp(static_cast<int>(y0 - 0.344136 * u - 0.714136 * v), 0, 255);
                    int bl = std::clamp(static_cast<int>(y0 + 1.772 * u), 0, 255);
                    size_t idx = static_cast<size_t>(y * dstW + x);
                    rf.gray_bytes[idx] = static_cast<uint8_t>(y0);
                    rf.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(r);
                    rf.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(g);
                    rf.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(bl);
                }
            }
        }
        ::ioctl(fd, VIDIOC_QBUF, &b);

        // Adaptive V4L2 sensor gain so dim rooms brighten naturally at the CMOS sensor
        if (has_gain_ctrl && (seq % 8 == 1) && !rf.gray_bytes.empty()) {
            double luma_sum = 0.0;
            size_t luma_cnt = 0;
            for (size_t i = 0; i < rf.gray_bytes.size(); i += 8) {
                luma_sum += rf.gray_bytes[i];
                luma_cnt++;
            }
            const double mean_luma = (luma_cnt > 0) ? (luma_sum / static_cast<double>(luma_cnt)) : 100.0;
            int32_t next_gain = cur_gain;
            if (mean_luma < 68.0) {
                next_gain = std::min(gain_max, cur_gain + 10);
            } else if (mean_luma > 155.0) {
                next_gain = std::max(gain_min, cur_gain - 10);
            }
            if (next_gain != cur_gain) {
                cur_gain = next_gain;
                setV4l2Ctrl(V4L2_CID_GAIN, cur_gain);
            }
        }
        if (pixfmt != V4L2_PIX_FMT_GREY) {
            applyGentleWhiteBalanceAndExposure(rf, wb_ema_r, wb_ema_g, wb_ema_b, wb_ema_init);
        }

        frames_delivered_.fetch_add(1);
        fps_cnt++;
        double now = steadyNowSec();
        if (now - fps_t0 >= 1.0) {
            measured_fps_.store(static_cast<double>(fps_cnt) / (now - fps_t0));
            fps_t0 = now;
            fps_cnt = 0;
        }
        FrameCallback cb;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cb = on_frame_;
        }
        if (cb) cb(rf);
    }

    ::ioctl(fd, VIDIOC_STREAMOFF, &btype);
    for (auto& mb : bufs) {
        if (mb.ptr) ::munmap(mb.ptr, mb.len);
    }
    ::close(fd);
#endif
}

}  // namespace desktop
}  // namespace avscan
