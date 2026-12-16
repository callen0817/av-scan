#include "DesktopImuCapture.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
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

int findVitureWinUsbPid() {
    HDEVINFO devInfo = SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
    if (devInfo == INVALID_HANDLE_VALUE) return 0;
    SP_DEVINFO_DATA devData{};
    devData.cbSize = sizeof(devData);
    int best_pid = 0;
    for (DWORD i = 0; SetupDiEnumDeviceInfo(devInfo, i, &devData); ++i) {
        wchar_t instId[512]{};
        if (!SetupDiGetDeviceInstanceIdW(devInfo, &devData, instId, 512, nullptr)) continue;
        std::wstring up(instId);
        for (auto& ch : up) ch = static_cast<wchar_t>(towupper(ch));
        if (up.find(L"VID_35CA") == std::wstring::npos) continue;
        int pid = parseViturePidFromWinPath(up);
        if (pid == 0x1102) continue; // Skip USB microphone audio companion
        if (pid == 0x1104 || pid == 0x1101) {
            best_pid = pid;
            break;
        }
        if (best_pid == 0) best_pid = pid;
    }
    SetupDiDestroyDeviceInfoList(devInfo);
    return best_pid;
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

// Zero-dependency pure C++17 stereo depth engine for VITURE Luma Ultra XR (VID 35CA:1104).
// Pipeline:
//  1) Factory EEPROM FOV-distortion + level Bouguet rectification (B = 135.82 mm, f_rect = 200 px @ 320x240)
//  2) 3x3 Gaussian pre-denoise + 5x5 Census Transform (24-bit Hamming cost, illumination/vignetting invariant)
//  3) 3x3 box cost aggregation + 4-path edge-aware Semi-Global Matching (SGM: L->R, R->L, T->B, B->T)
//  4) Left-Right consistency (|dL-dR|<=1) + uniqueness margin + parabolic subpixel refinement
//  5) Connected-component speckle removal (< 55 px) + flying-pixel discontinuity filter
//  6) 3D metric reprojection [0.45..3.60 m] into the separated Central RGB camera (f_rgb = 262.5 @ 320x240)
class VitureCarinaStereoDepth {
public:
    static constexpr int kSrcW = 640;
    static constexpr int kSrcH = 480;
    static constexpr int kW = 320;
    static constexpr int kH = 240;
    static constexpr float kFRect = 200.0f;
    static constexpr float kCxRect = 160.0f;
    static constexpr float kCyRect = 120.0f;
    static constexpr float kBaselineM = 0.135822f;
    static constexpr float kFocalBaseline = kFRect * kBaselineM;  // 27.1644 m*px (+33% sharper than f=150)
    static constexpr int kMinDisp = 7;
    static constexpr int kMaxDisp = 62;
    static constexpr int kNumDisp = kMaxDisp - kMinDisp + 1;      // 56 disparities -> [0.44..3.88 m]

    // Measured Central RGB pinhole intrinsics at 320x240 (0.8203 * W, 62.7 deg HFOV)
    static constexpr float kFRgb = 262.5f;
    static constexpr float kCxRgb = 160.0f;
    static constexpr float kCyRgb = 120.0f;
    // Left temple (cam0) -> Central nose-bridge RGB: +67.91 mm right, +14.93 deg upward pitch
    static constexpr float kHalfBaselineM = 0.5f * kBaselineM;    // 0.067911 m
    static constexpr float kCosPitch = 0.966240f;                 // cos(-14.93 deg)
    static constexpr float kSinPitch = -0.257642f;                // sin(-14.93 deg)

    VitureCarinaStereoDepth() {
        buildRectifyLut(lut_l_,
                        217.1433095629145, 217.1619297695851,
                        328.3815573574569, 250.5849456785803,
                        0.9194334009082962,
                        {{ { 0.98050767,  0.00955716, -0.19624822 },
                           {-0.00794330,  0.99992787,  0.00900901 },
                           { 0.19632017, -0.00727455,  0.98051286 } }});
        buildRectifyLut(lut_r_,
                        216.5958226267567, 216.6021814373433,
                        310.4416526453775, 228.2460512266956,
                        0.9159155611487626,
                        {{ { 0.97930566, -0.02569548,  0.20074900 },
                           { 0.02807383,  0.99956525, -0.00900901 },
                           {-0.20043024,  0.01445837,  0.97960128 } }});

        const size_t n = static_cast<size_t>(kW * kH);
        rect_l_.resize(n);
        rect_r_.resize(n);
        blur_l_.resize(n);
        blur_r_.resize(n);
        census_l_.resize(n);
        census_r_.resize(n);
        raw_cost_.resize(n * static_cast<size_t>(kNumDisp));
        data_cost_.resize(n * static_cast<size_t>(kNumDisp));
        agg_cost_.resize(n * static_cast<size_t>(kNumDisp));
        best_r_cost_.resize(n);
        best_r_disp_.resize(n);
        disp_raw_.resize(n);
        conf_raw_.resize(n);
        disp_clean_.resize(n);
        speckle_vis_.resize(n);
        speckle_q_.reserve(n);
        speckle_comp_.reserve(4096);
    }

    size_t computeDepthFrame(const uint8_t* raw_l0, const uint8_t* raw_r0,
                             uint64_t frame_id, double timestamp_sec,
                             sensors::DepthFrame& out) {
        if (!raw_l0 || !raw_r0) return 0;
        const size_t n = static_cast<size_t>(kW * kH);

        // 1. Rectify monochrome fisheye l0 (Left) & r0 (Right) to 320x240 level epipolar images (f_rect = 200)
        remapBilinear(raw_l0, lut_l_, rect_l_);
        remapBilinear(raw_r0, lut_r_, rect_r_);

        // 2. Adaptive contrast stretch + 3x3 Gaussian denoise to suppress dim-room CMOS shot noise
        adaptiveContrastStretch(rect_l_);
        adaptiveContrastStretch(rect_r_);
        gaussianBlur3x3(rect_l_, blur_l_);
        gaussianBlur3x3(rect_r_, blur_r_);

        // 3. 5x5 Census Transform (24-bit descriptor, invariant to Left/Right vignetting & gain mismatch)
        computeCensus5x5(blur_l_, census_l_);
        computeCensus5x5(blur_r_, census_r_);

        // 4. Pixel-major [y][x][d] Census Hamming cost + 3x3 box aggregation -> data_cost_ [0..216]
        std::fill(raw_cost_.begin(), raw_cost_.end(), uint8_t{24});
        for (int y = 2; y < kH - 2; ++y) {
            const uint32_t* cl_row = census_l_.data() + y * kW;
            const uint32_t* cr_row = census_r_.data() + y * kW;
            for (int x = kMinDisp + 2; x < kW - 2; ++x) {
                uint8_t* dst = raw_cost_.data() + static_cast<size_t>(y * kW + x) * kNumDisp;
                const uint32_t cl = cl_row[x];
                const int max_di = std::min(kNumDisp - 1, x - 2 - kMinDisp);
                for (int di = 0; di <= max_di; ++di) {
                    const uint32_t xr = cl ^ cr_row[x - (kMinDisp + di)];
                    dst[di] = static_cast<uint8_t>(popcnt32(xr));
                }
            }
        }

        std::fill(data_cost_.begin(), data_cost_.end(), uint8_t{216});
        for (int y = 3; y < kH - 3; ++y) {
            for (int x = kMinDisp + 3; x < kW - 3; ++x) {
                uint8_t* dst = data_cost_.data() + static_cast<size_t>(y * kW + x) * kNumDisp;
                const uint8_t* r0 = raw_cost_.data() + static_cast<size_t>((y - 1) * kW + (x - 1)) * kNumDisp;
                const uint8_t* r1 = raw_cost_.data() + static_cast<size_t>((y    ) * kW + (x - 1)) * kNumDisp;
                const uint8_t* r2 = raw_cost_.data() + static_cast<size_t>((y + 1) * kW + (x - 1)) * kNumDisp;
                for (int di = 0; di < kNumDisp; ++di) {
                    const int s =
                        r0[di] + r0[di + kNumDisp] + r0[di + 2 * kNumDisp] +
                        r1[di] + r1[di + kNumDisp] + r1[di + 2 * kNumDisp] +
                        r2[di] + r2[di + kNumDisp] + r2[di + 2 * kNumDisp];
                    dst[di] = static_cast<uint8_t>(std::min(216, s));
                }
            }
        }

        // 5. 4-Path Edge-Aware Semi-Global Matching (L->R, R->L, T->B, B->T)
        //    Turns noisy passive stereo patches into smooth, flat architectural walls & furniture!
        std::fill(agg_cost_.begin(), agg_cost_.end(), uint16_t{0});
        constexpr int kP1 = 24;
        auto runSgmLine = [&](int x0, int y0, int dx, int dy, int len) {
            uint16_t prev[kNumDisp];
            uint16_t curr[kNumDisp];
            int prev_min = 0;
            uint8_t prev_img = blur_l_[static_cast<size_t>(y0 * kW + x0)];
            for (int step = 0; step < len; ++step) {
                const int x = x0 + step * dx;
                const int y = y0 + step * dy;
                const size_t pix = static_cast<size_t>(y * kW + x);
                const uint8_t* c_ptr = data_cost_.data() + pix * kNumDisp;
                uint16_t* a_ptr = agg_cost_.data() + pix * kNumDisp;
                const uint8_t cur_img = blur_l_[pix];
                if (step == 0) {
                    prev_min = 65535;
                    for (int di = 0; di < kNumDisp; ++di) {
                        prev[di] = c_ptr[di];
                        a_ptr[di] = static_cast<uint16_t>(a_ptr[di] + prev[di]);
                        if (prev[di] < prev_min) prev_min = prev[di];
                    }
                } else {
                    const int grad = std::abs(static_cast<int>(cur_img) - static_cast<int>(prev_img));
                    const int p2 = std::max(44, 128 - 2 * grad);
                    const int jump_cost = prev_min + p2;
                    int cur_min = 65535;
                    for (int di = 0; di < kNumDisp; ++di) {
                        int best = prev[di];
                        if (di > 0) {
                            int v = static_cast<int>(prev[di - 1]) + kP1;
                            if (v < best) best = v;
                        }
                        if (di + 1 < kNumDisp) {
                            int v = static_cast<int>(prev[di + 1]) + kP1;
                            if (v < best) best = v;
                        }
                        if (jump_cost < best) best = jump_cost;
                        const int val = static_cast<int>(c_ptr[di]) + best - prev_min;
                        curr[di] = static_cast<uint16_t>(val);
                        a_ptr[di] = static_cast<uint16_t>(a_ptr[di] + val);
                        if (val < cur_min) cur_min = val;
                    }
                    std::memcpy(prev, curr, sizeof(prev));
                    prev_min = cur_min;
                }
                prev_img = cur_img;
            }
        };

        for (int y = 3; y < kH - 3; ++y) {
            runSgmLine(3, y, +1, 0, kW - 6);
            runSgmLine(kW - 4, y, -1, 0, kW - 6);
        }
        for (int x = 3; x < kW - 3; ++x) {
            runSgmLine(x, 3, 0, +1, kH - 6);
            runSgmLine(x, kH - 4, 0, -1, kH - 6);
        }

        // 6. Right-view WTA on SGM aggregated cost volume for strict Left-Right consistency
        std::fill(best_r_cost_.begin(), best_r_cost_.end(), uint16_t{65535});
        std::fill(best_r_disp_.begin(), best_r_disp_.end(), uint8_t{0});
        for (int y = 4; y < kH - 4; ++y) {
            for (int x = kMinDisp + 4; x < kW - 4; ++x) {
                const size_t pix = static_cast<size_t>(y * kW + x);
                const uint16_t* a_ptr = agg_cost_.data() + pix * kNumDisp;
                const int max_di = std::min(kNumDisp - 1, x - 4 - kMinDisp);
                for (int di = 0; di <= max_di; ++di) {
                    const uint16_t c = a_ptr[di];
                    const int xr = x - (kMinDisp + di);
                    const size_t ridx = static_cast<size_t>(y * kW + xr);
                    if (c < best_r_cost_[ridx]) {
                        best_r_cost_[ridx] = c;
                        best_r_disp_[ridx] = static_cast<uint8_t>(kMinDisp + di);
                    }
                }
            }
        }

        // 7. Left WTA + Uniqueness + Left-Right Consistency (|dL - dR| <= 1) + Parabolic Subpixel
        std::fill(disp_raw_.begin(), disp_raw_.end(), 0.0f);
        std::fill(conf_raw_.begin(), conf_raw_.end(), 0.0f);
        for (int y = 4; y < kH - 4; ++y) {
            for (int x = kMinDisp + 4; x < kW - 4; ++x) {
                const size_t idx = static_cast<size_t>(y * kW + x);
                if (!lut_l_[idx].valid) continue;
                const int max_di = std::min(kNumDisp - 1, x - 4 - kMinDisp);
                if (max_di < 3) continue;

                const uint16_t* a_ptr = agg_cost_.data() + idx * kNumDisp;
                uint16_t best_c = 65535;
                int best_di = -1;
                for (int di = 0; di <= max_di; ++di) {
                    if (a_ptr[di] < best_c) {
                        best_c = a_ptr[di];
                        best_di = di;
                    }
                }
                if (best_di < 0 || best_c > 560) continue;

                // Uniqueness margin check for |d - best_d| >= 2
                uint16_t second_c = 65535;
                for (int di = 0; di <= max_di; ++di) {
                    if (std::abs(di - best_di) < 2) continue;
                    if (a_ptr[di] < second_c) second_c = a_ptr[di];
                }
                if (second_c < 65535 && static_cast<int>(best_c) * 100 > static_cast<int>(second_c) * 92) {
                    continue;
                }

                // Strict Left-Right consistency (|dL - dR| <= 1)
                const int best_d = kMinDisp + best_di;
                const size_t ridx = static_cast<size_t>(y * kW + (x - best_d));
                if (std::abs(static_cast<int>(best_r_disp_[ridx]) - best_d) > 1) continue;

                float d_sub = static_cast<float>(best_d);
                if (best_di > 0 && best_di < max_di) {
                    const float c_prev = static_cast<float>(a_ptr[best_di - 1]);
                    const float c_curr = static_cast<float>(best_c);
                    const float c_next = static_cast<float>(a_ptr[best_di + 1]);
                    const float denom = 2.0f * (c_prev - 2.0f * c_curr + c_next);
                    if (denom > 1.0f) {
                        d_sub += std::clamp((c_prev - c_next) / denom, -0.5f, 0.5f);
                    }
                }
                if (d_sub < 7.2f || d_sub > 60.5f) continue;
                disp_raw_[idx] = d_sub;
                const float margin = (second_c > best_c)
                    ? std::clamp(static_cast<float>(second_c - best_c) / static_cast<float>(std::max<uint16_t>(second_c, 1)), 0.0f, 1.0f)
                    : 0.25f;
                conf_raw_[idx] = std::clamp(0.50f + 1.1f * margin, 0.50f, 0.99f);
            }
        }

        // 8. Connected-Component Speckle Filter (deletes isolated stereo noise islands < 55 pixels!)
        std::fill(speckle_vis_.begin(), speckle_vis_.end(), uint8_t{0});
        constexpr int kMinSpecklePixels = 55;
        constexpr float kMaxSpeckleDiff = 1.5f;
        for (int y = 4; y < kH - 4; ++y) {
            for (int x = kMinDisp + 4; x < kW - 4; ++x) {
                const size_t seed = static_cast<size_t>(y * kW + x);
                if (speckle_vis_[seed] || disp_raw_[seed] <= 0.0f) continue;

                speckle_q_.clear();
                speckle_comp_.clear();
                speckle_vis_[seed] = 1;
                speckle_q_.push_back(static_cast<int32_t>(seed));
                size_t head = 0;
                while (head < speckle_q_.size()) {
                    const int32_t cur = speckle_q_[head++];
                    speckle_comp_.push_back(cur);
                    const float d_cur = disp_raw_[static_cast<size_t>(cur)];
                    const int cx = cur % kW;
                    const int cy = cur / kW;
                    const int32_t nbrs[4] = {cur - 1, cur + 1, cur - kW, cur + kW};
                    const bool ok[4] = {cx > 1, cx + 1 < kW, cy > 1, cy + 1 < kH};
                    for (int k = 0; k < 4; ++k) {
                        if (!ok[k]) continue;
                        const size_t ni = static_cast<size_t>(nbrs[k]);
                        if (speckle_vis_[ni]) continue;
                        const float dn = disp_raw_[ni];
                        if (dn > 0.0f && std::abs(dn - d_cur) <= kMaxSpeckleDiff) {
                            speckle_vis_[ni] = 1;
                            speckle_q_.push_back(nbrs[k]);
                        }
                    }
                }
                if (static_cast<int>(speckle_comp_.size()) < kMinSpecklePixels) {
                    for (int32_t p : speckle_comp_) {
                        disp_raw_[static_cast<size_t>(p)] = 0.0f;
                        conf_raw_[static_cast<size_t>(p)] = 0.0f;
                    }
                }
            }
        }

        // 9. Flying-Pixel Edge Filter + 3x3 Median Polish (kills stretched veil streaks at object boundaries)
        std::fill(disp_clean_.begin(), disp_clean_.end(), 0.0f);
        float neigh[9];
        for (int y = 5; y < kH - 5; ++y) {
            for (int x = kMinDisp + 5; x < kW - 5; ++x) {
                const size_t idx = static_cast<size_t>(y * kW + x);
                const float dc = disp_raw_[idx];
                if (dc <= 0.0f) continue;
                bool edge_jump = false;
                const float n4[4] = {
                    disp_raw_[idx - 1], disp_raw_[idx + 1],
                    disp_raw_[idx - kW], disp_raw_[idx + kW]
                };
                int valid4 = 0;
                for (float nv : n4) {
                    if (nv > 0.0f) {
                        valid4++;
                        if (std::abs(nv - dc) > 1.35f) edge_jump = true;
                    }
                }
                if (edge_jump || valid4 < 2) continue;

                int cnt = 0;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        float v = disp_raw_[static_cast<size_t>((y + dy) * kW + (x + dx))];
                        if (v > 0.0f && std::abs(v - dc) <= 1.5f) neigh[cnt++] = v;
                    }
                }
                if (cnt >= 4) {
                    std::nth_element(neigh, neigh + cnt / 2, neigh + cnt);
                    disp_clean_[idx] = neigh[cnt / 2];
                }
            }
        }

        // 10. 3D-warp clean metric depth [0.45..3.60 m] from monochrome Left temple frame (rectL)
        //     into the physically separated Central RGB camera frame (320x240, f_rgb=262.5)
        out = sensors::DepthFrame{};
        out.frame_id = frame_id;
        out.timestamp_sec = timestamp_sec;
        out.width = kW;
        out.height = kH;
        out.depth_data.assign(n, 0.0f);
        out.confidence_data.assign(n, 0.0f);
        out.intrinsics.width = kW;
        out.intrinsics.height = kH;
        out.intrinsics.fx = kFRgb;
        out.intrinsics.fy = kFRgb;
        out.intrinsics.cx = kCxRgb;
        out.intrinsics.cy = kCyRgb;
        out.provider_type = sensors::DepthProviderType::STEREO_CAMERA;
        out.measurement_class = sensors::DepthMeasurementClass::MEASURED;
        out.units = sensors::DepthUnits::METERS;
        out.metric_scale = 1.0;
        out.metric_shift = 0.0;
        out.is_metric_anchored = true;

        for (int y = 5; y < kH - 5; ++y) {
            for (int x = kMinDisp + 5; x < kW - 5; ++x) {
                const size_t idx = static_cast<size_t>(y * kW + x);
                const float d = disp_clean_[idx];
                if (d <= 0.0f) continue;

                const float z_l = kFocalBaseline / d;
                if (z_l < 0.45f || z_l > 3.60f) continue;
                const float x_l = (static_cast<float>(x) - kCxRect) * z_l / kFRect;
                const float y_l = (static_cast<float>(y) - kCyRect) * z_l / kFRect;

                // Shift from Left temple (cam0) to Center nose-bridge RGB (+67.91 mm right) and pitch +14.93 deg
                const float px = x_l - kHalfBaselineM;
                const float py = y_l;
                const float pz = z_l;
                const float x_rgb = px;
                const float y_rgb = kCosPitch * py - kSinPitch * pz;
                const float z_rgb = kSinPitch * py + kCosPitch * pz;
                if (z_rgb < 0.45f || z_rgb > 3.60f) continue;

                const int ur = static_cast<int>(std::floor(kFRgb * x_rgb / z_rgb + kCxRgb));
                const int vr = static_cast<int>(std::floor(kFRgb * y_rgb / z_rgb + kCyRgb));
                const float cf = conf_raw_[idx];

                // Splat 2x2 (covers 1.31x focal ratio f_rgb/f_rect) with nearest-Z occlusion buffer
                for (int dv = 0; dv <= 1; ++dv) {
                    const int vv = vr + dv;
                    if (vv < 0 || vv >= kH) continue;
                    for (int du = 0; du <= 1; ++du) {
                        const int uu = ur + du;
                        if (uu < 0 || uu >= kW) continue;
                        const size_t oidx = static_cast<size_t>(vv * kW + uu);
                        if (out.depth_data[oidx] <= 0.0f || z_rgb < out.depth_data[oidx]) {
                            out.depth_data[oidx] = z_rgb;
                            out.confidence_data[oidx] = cf;
                        }
                    }
                }
            }
        }

        // 11. Tight surface-preserving 3x3 gap fill (max Z spread < 0.12 m, never bridges edges)
        std::vector<float> fill_z = out.depth_data;
        std::vector<float> fill_c = out.confidence_data;
        for (int y = 1; y < kH - 1; ++y) {
            for (int x = 1; x < kW - 1; ++x) {
                const size_t idx = static_cast<size_t>(y * kW + x);
                if (out.depth_data[idx] > 0.0f) continue;
                float nz[8];
                float nc_sum = 0.0f;
                int cnt = 0;
                float zmin = 1e6f, zmax = -1e6f;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const size_t nidx = static_cast<size_t>((y + dy) * kW + (x + dx));
                        float zv = out.depth_data[nidx];
                        if (zv > 0.0f) {
                            nz[cnt++] = zv;
                            nc_sum += out.confidence_data[nidx];
                            if (zv < zmin) zmin = zv;
                            if (zv > zmax) zmax = zv;
                        }
                    }
                }
                if (cnt >= 5 && (zmax - zmin) < 0.12f) {
                    std::nth_element(nz, nz + cnt / 2, nz + cnt);
                    fill_z[idx] = nz[cnt / 2];
                    fill_c[idx] = (nc_sum / static_cast<float>(cnt)) * 0.92f;
                }
            }
        }
        out.depth_data.swap(fill_z);
        out.confidence_data.swap(fill_c);

        size_t valid_cnt = 0;
        double conf_sum = 0.0;
        for (size_t i = 0; i < n; ++i) {
            if (out.depth_data[i] > 0.0f) {
                valid_cnt++;
                conf_sum += out.confidence_data[i];
            }
        }
        out.mean_confidence = (valid_cnt > 0) ? static_cast<float>(conf_sum / static_cast<double>(valid_cnt)) : 0.0f;
        return valid_cnt;
    }

private:
    struct LutEntry {
        int16_t ix{0};
        int16_t iy{0};
        uint8_t wx{0};
        uint8_t wy{0};
        uint8_t valid{0};
    };

    static inline int popcnt32(uint32_t v) {
#if defined(_MSC_VER)
        v = v - ((v >> 1) & 0x55555555u);
        v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
        return static_cast<int>((((v + (v >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
#else
        return __builtin_popcount(v);
#endif
    }

    static void buildRectifyLut(std::vector<LutEntry>& lut,
                                double fx, double fy, double cx, double cy, double w_fov,
                                const std::array<std::array<double, 3>, 3>& R_rect) {
        lut.assign(static_cast<size_t>(kW * kH), LutEntry{});
        const double two_tan_half_w = 2.0 * std::tan(w_fov * 0.5);
        for (int v = 0; v < kH; ++v) {
            const double yn = (static_cast<double>(v) - kCyRect) / kFRect;
            for (int u = 0; u < kW; ++u) {
                const double xn = (static_cast<double>(u) - kCxRect) / kFRect;
                const double X = xn * R_rect[0][0] + yn * R_rect[1][0] + R_rect[2][0];
                const double Y = xn * R_rect[0][1] + yn * R_rect[1][1] + R_rect[2][1];
                const double Z = xn * R_rect[0][2] + yn * R_rect[1][2] + R_rect[2][2];
                if (Z <= 1e-4) continue;
                const double mx = X / Z;
                const double my = Y / Z;
                const double ru = std::sqrt(mx * mx + my * my);
                const double scale = (ru > 1e-6) ? (std::atan(ru * two_tan_half_w) / (w_fov * ru)) : 1.0;
                const double us = fx * mx * scale + cx;
                const double vs = fy * my * scale + cy;
                const int ix = static_cast<int>(std::floor(us));
                const int iy = static_cast<int>(std::floor(vs));
                if (ix < 0 || iy < 0 || ix >= kSrcW - 1 || iy >= kSrcH - 1) continue;
                LutEntry e;
                e.ix = static_cast<int16_t>(ix);
                e.iy = static_cast<int16_t>(iy);
                e.wx = static_cast<uint8_t>(std::clamp(static_cast<int>((us - ix) * 256.0 + 0.5), 0, 255));
                e.wy = static_cast<uint8_t>(std::clamp(static_cast<int>((vs - iy) * 256.0 + 0.5), 0, 255));
                e.valid = 1;
                lut[static_cast<size_t>(v * kW + u)] = e;
            }
        }
    }

    static void remapBilinear(const uint8_t* src, const std::vector<LutEntry>& lut, std::vector<uint8_t>& dst) {
        const size_t n = lut.size();
        for (size_t i = 0; i < n; ++i) {
            const auto& e = lut[i];
            if (!e.valid) {
                dst[i] = 0;
                continue;
            }
            const size_t sidx = static_cast<size_t>(e.iy) * kSrcW + static_cast<size_t>(e.ix);
            const uint32_t p00 = src[sidx];
            const uint32_t p10 = src[sidx + 1];
            const uint32_t p01 = src[sidx + kSrcW];
            const uint32_t p11 = src[sidx + kSrcW + 1];
            const uint32_t wx = e.wx;
            const uint32_t wy = e.wy;
            const uint32_t top = (p00 * (256u - wx) + p10 * wx) >> 8;
            const uint32_t bot = (p01 * (256u - wx) + p11 * wx) >> 8;
            dst[i] = static_cast<uint8_t>((top * (256u - wy) + bot * wy) >> 8);
        }
    }

    static void adaptiveContrastStretch(std::vector<uint8_t>& img) {
        uint32_t hist[256]{};
        for (uint8_t v : img) hist[v]++;
        const uint32_t total = static_cast<uint32_t>(img.size());
        const uint32_t lo_target = total / 50;
        const uint32_t hi_target = total - total / 50;
        uint32_t acc = 0;
        int p_lo = 0, p_hi = 255;
        for (int i = 0; i < 256; ++i) {
            acc += hist[i];
            if (acc >= lo_target) { p_lo = i; break; }
        }
        acc = 0;
        for (int i = 0; i < 256; ++i) {
            acc += hist[i];
            if (acc >= hi_target) { p_hi = i; break; }
        }
        const int span = std::max(24, p_hi - p_lo);
        uint8_t map_lut[256];
        for (int i = 0; i < 256; ++i) {
            int scaled = ((i - p_lo) * 255) / span;
            map_lut[i] = static_cast<uint8_t>(std::clamp(scaled, 0, 255));
        }
        for (uint8_t& v : img) v = map_lut[v];
    }

    static void gaussianBlur3x3(const std::vector<uint8_t>& src, std::vector<uint8_t>& dst) {
        dst = src;
        for (int y = 1; y < kH - 1; ++y) {
            const uint8_t* r0 = src.data() + (y - 1) * kW;
            const uint8_t* r1 = src.data() + y * kW;
            const uint8_t* r2 = src.data() + (y + 1) * kW;
            uint8_t* out_row = dst.data() + y * kW;
            for (int x = 1; x < kW - 1; ++x) {
                const uint32_t s =
                    r0[x - 1] + 2u * r0[x] + r0[x + 1] +
                    2u * r1[x - 1] + 4u * r1[x] + 2u * r1[x + 1] +
                    r2[x - 1] + 2u * r2[x] + r2[x + 1];
                out_row[x] = static_cast<uint8_t>((s + 8u) >> 4);
            }
        }
    }

    static void computeCensus5x5(const std::vector<uint8_t>& img, std::vector<uint32_t>& out) {
        std::fill(out.begin(), out.end(), 0u);
        for (int y = 2; y < kH - 2; ++y) {
            for (int x = 2; x < kW - 2; ++x) {
                const uint8_t c = img[static_cast<size_t>(y * kW + x)];
                uint32_t bits = 0u;
                for (int dy = -2; dy <= 2; ++dy) {
                    const uint8_t* row = img.data() + (y + dy) * kW;
                    for (int dx = -2; dx <= 2; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        bits = (bits << 1) | (row[x + dx] > c ? 1u : 0u);
                    }
                }
                out[static_cast<size_t>(y * kW + x)] = bits;
            }
        }
    }

    std::vector<LutEntry> lut_l_, lut_r_;
    std::vector<uint8_t> rect_l_, rect_r_, blur_l_, blur_r_, best_r_disp_, speckle_vis_;
    std::vector<uint32_t> census_l_, census_r_;
    std::vector<uint8_t> raw_cost_, data_cost_;
    std::vector<uint16_t> agg_cost_, best_r_cost_;
    std::vector<float> disp_raw_, conf_raw_, disp_clean_;
    std::vector<int32_t> speckle_q_, speckle_comp_;
};

struct VitureStereoAsyncWorker {
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<uint8_t> pending_l;
    std::vector<uint8_t> pending_r;
    double pending_ts{0.0};
    CarinaVioPose pending_pose{};
    double last_enqueue_sec{0.0};
    std::atomic<float> last_l0_mean{0.0f};
    bool has_pending{false};
    bool stop_req{false};
    std::thread thread;

    void enqueueNonBlocking(const char* l0, const char* r0, int w, int h, double ts_sec, const CarinaVioPose& vio_pose) {
        if (!l0 || !r0 || w != VitureCarinaStereoDepth::kSrcW || h != VitureCarinaStereoDepth::kSrcH) return;
        // Fast subsampled mean of raw l0 for adaptive hardware stereo exposure controller
        const auto* u8 = reinterpret_cast<const uint8_t*>(l0);
        uint32_t sum = 0;
        uint32_t cnt = 0;
        const size_t total = static_cast<size_t>(w * h);
        for (size_t i = 0; i < total; i += 64) {
            sum += u8[i];
            cnt++;
        }
        if (cnt > 0) last_l0_mean.store(static_cast<float>(sum) / static_cast<float>(cnt));

        std::unique_lock<std::mutex> lk(mtx, std::try_to_lock);
        if (!lk.owns_lock() || stop_req) return;
        if ((ts_sec - last_enqueue_sec) < 0.085) return;  // ~10-11 Hz stereo depth rate
        last_enqueue_sec = ts_sec;
        pending_l.resize(total);
        pending_r.resize(total);
        std::memcpy(pending_l.data(), l0, total);
        std::memcpy(pending_r.data(), r0, total);
        pending_ts = ts_sec;
        pending_pose = vio_pose;
        has_pending = true;
        lk.unlock();
        cv.notify_one();
    }

    void stopAndJoin() {
        {
            std::lock_guard<std::mutex> lk(mtx);
            stop_req = true;
        }
        cv.notify_all();
        if (thread.joinable()) thread.join();
    }
};

bool convertCarinaGlPoseToFlu(const float pose7[7], int pose_status,
                              double ts_sec,
                              bool& has_origin, math::Vec3d& origin_t_flu,
                              CarinaVioPose& out_pose) {
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(pose7[i])) return false;
    }
    const double px = pose7[0], py = pose7[1], pz = pose7[2];
    const double qw = pose7[3], qx = pose7[4], qy = pose7[5], qz = pose7[6];
    const double qnorm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qnorm < 0.85 || qnorm > 1.15) return false;
    // Ignore uninitialized identity pose during the first ~0.5 s VIO warmup
    const double pos_mag = std::abs(px) + std::abs(py) + std::abs(pz);
    const double rot_mag = std::abs(qx) + std::abs(qy) + std::abs(qz);
    if (pos_mag < 1e-4 && rot_mag < 1e-4) return false;

    // OpenGL (+X right, +Y up, +Z back) -> AV-SLAM FLU (+X fwd, +Y left, +Z up)
    // Note: math::Quatd constructor is (x, y, z, w)!
    math::Vec3d t_flu(-pz, -px, py);
    math::Quatd q_flu(-qz / qnorm, -qx / qnorm, qy / qnorm, qw / qnorm);
    q_flu.normalize();

    if (!has_origin) {
        origin_t_flu = t_flu;
        has_origin = true;
    }
    out_pose.timestamp_sec = ts_sec;
    out_pose.T_world_body = math::SE3d(math::SO3d(q_flu), t_flu - origin_t_flu);
    out_pose.stable = (pose_status == 0);
    out_pose.valid = true;
    return true;
}

}  // namespace

DesktopImuCapture::~DesktopImuCapture() {
    stop();
}

void DesktopImuCapture::setImuCallback(ImuCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_imu_ = std::move(cb);
}

void DesktopImuCapture::setDepthCallback(DepthCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_depth_ = std::move(cb);
}

void DesktopImuCapture::setVioDepthCallback(VioDepthCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_vio_depth_ = std::move(cb);
}

CarinaVioPose DesktopImuCapture::latestVioPose() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_vio_pose_;
}

std::string DesktopImuCapture::statusSummary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_summary_;
}

std::string DesktopImuCapture::depthStatusSummary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return depth_status_summary_;
}

bool DesktopImuCapture::hasVitureStereoDepth() const {
#ifdef _WIN32
    int pid = findVitureWinUsbPid();
    if (pid == 0) {
        auto path = findVitureHidDevicePath();
        if (!path.empty()) pid = parseViturePidFromWinPath(path);
    }
    return (pid == 0x1104 || pid == 0x1101 || pid == 0x1103 || pid == 0x1105 || pid == 0x1121);
#elif defined(__linux__)
    int pid = findVitureLinuxUsbPid();
    return (pid == 0x1104 || pid == 0x1101 || pid == 0x1103 || pid == 0x1105 || pid == 0x1121);
#else
    return false;
#endif
}

std::vector<DetectedImuInfo> DesktopImuCapture::enumerateAvailableImus() const {
    std::vector<DetectedImuInfo> list;

    // VITURE Luma Ultra / Pro XR Glasses 775Hz USB-C IMU (VID 35CA — HID or Carina WinUSB)
#ifdef _WIN32
    if (findVitureWinUsbPid() != 0 || !findVitureHidDevicePath().empty()) {
        DetectedImuInfo info;
        info.id = "viture_xr_imu";
        info.display_name = "VITURE Luma Ultra XR 775Hz IMU (Carina SDK / USB-C)";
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
    depth_frames_delivered_.store(0);
    stereo_depth_active_.store(false);
    carina_vio_active_.store(false);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_vio_pose_ = CarinaVioPose{};
    }
    running_.store(true);
    worker_ = std::thread(&DesktopImuCapture::captureLoop, this, preferred_imu_id);
    return true;
}

void DesktopImuCapture::stop() {
    running_.store(false);
    if (worker_.joinable()) worker_.join();
    stereo_depth_active_.store(false);
    carina_vio_active_.store(false);
    std::lock_guard<std::mutex> lock(mutex_);
    latest_vio_pose_ = CarinaVioPose{};
    status_summary_ = "IDLE";
    depth_status_summary_ = "IDLE";
}

void DesktopImuCapture::captureLoop(std::string preferred_imu_id) {
    // Priority 0 (non-Airy): VITURE Luma Ultra / Pro / One XR 775Hz IMU
    // (Carina SDK libglasses.so / glasses.dll OR USB-C HID fallback)
    const bool try_viture = preferred_imu_id.empty() || (preferred_imu_id == "viture_xr_imu");
    if (try_viture) {
        int viture_pid = 0;
#ifdef _WIN32
        std::wstring win_hid_path = findVitureHidDevicePath();
        viture_pid = findVitureWinUsbPid();
        if (viture_pid == 0 && !win_hid_path.empty()) {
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
            using FnGetGlPoseCarina = int (*)(void*, float*, double, int*);
            using FnSetAutoExpCarina = int (*)(void*);
            using FnSetManualExpCarina = int (*)(void*, float, int);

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
                auto fnGetGlPose = reinterpret_cast<FnGetGlPoseCarina>(loadSym("xr_device_provider_get_gl_pose_carina"));
                auto fnSetAutoExp = reinterpret_cast<FnSetAutoExpCarina>(loadSym("xr_device_provider_set_auto_exposure_carina"));
                auto fnSetManualExp = reinterpret_cast<FnSetManualExpCarina>(loadSym("xr_device_provider_set_manual_exposure_carina"));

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
                        static std::atomic<VitureStereoAsyncWorker*> s_stereo_worker{nullptr};
                        std::unique_ptr<VitureStereoAsyncWorker> stereo_worker;

                        if (dev_type == 2 && fnRegCarina) {
                            // Carina (VITURE Luma Ultra): set 6-DoF & register callbacks BEFORE initialize!
                            if (fnSetDof) fnSetDof(prov, 1);

                            // Launch asynchronous stereo depth worker for the 135.8mm monochrome temple pair (l0/r0)
                            stereo_worker = std::make_unique<VitureStereoAsyncWorker>();
                            VitureStereoAsyncWorker* sw_raw = stereo_worker.get();
                            s_stereo_worker.store(sw_raw);
                            sw_raw->thread = std::thread([this, sw_raw]() {
                                VitureCarinaStereoDepth engine;
                                std::vector<uint8_t> local_l, local_r;
                                uint64_t depth_seq = 0;
                                while (true) {
                                    double ts_sec = 0.0;
                                    CarinaVioPose frame_pose{};
                                    {
                                        std::unique_lock<std::mutex> lk(sw_raw->mtx);
                                        sw_raw->cv.wait(lk, [&]() { return sw_raw->stop_req || sw_raw->has_pending; });
                                        if (sw_raw->stop_req) break;
                                        local_l.swap(sw_raw->pending_l);
                                        local_r.swap(sw_raw->pending_r);
                                        ts_sec = sw_raw->pending_ts;
                                        frame_pose = sw_raw->pending_pose;
                                        sw_raw->has_pending = false;
                                    }
                                    if (!running_.load()) break;
                                    if (local_l.size() < static_cast<size_t>(VitureCarinaStereoDepth::kSrcW * VitureCarinaStereoDepth::kSrcH) ||
                                        local_r.size() < static_cast<size_t>(VitureCarinaStereoDepth::kSrcW * VitureCarinaStereoDepth::kSrcH)) {
                                        continue;
                                    }
                                    sensors::DepthFrame df;
                                    const size_t valid_px = engine.computeDepthFrame(
                                        local_l.data(), local_r.data(), ++depth_seq, ts_sec, df);
                                    if (valid_px >= 250) {
                                        depth_frames_delivered_.fetch_add(1);
                                        stereo_depth_active_.store(true);
                                        DepthCallback dcb;
                                        VioDepthCallback vdcb;
                                        {
                                            std::lock_guard<std::mutex> lock(mutex_);
                                            depth_status_summary_ = frame_pose.valid
                                                ? "DEPTH [320x240]: VITURE Stereo 136mm + 6DoF VIO"
                                                : "DEPTH [320x240]: VITURE Stereo 136mm -> Central RGB";
                                            dcb = on_depth_;
                                            vdcb = on_vio_depth_;
                                        }
                                        if (vdcb) vdcb(df, frame_pose);
                                        if (dcb) dcb(df);
                                    }
                                }
                            });

                            CbPose poseStub = [](float*, double) {};
                            CbVsync vsyncStub = [](double) {};
                            CbCam camCb = [](char* l0, char* r0, char* /*l1*/, char* /*r1*/,
                                             double /*ts*/, int w, int h) {
                                auto* sw = s_stereo_worker.load();
                                auto* self = s_viture_self.load();
                                if (sw && l0 && r0) {
                                    CarinaVioPose snap_pose{};
                                    if (self) snap_pose = self->latestVioPose();
                                    sw->enqueueNonBlocking(l0, r0, w, h, nowSteadySec(), snap_pose);
                                }
                            };
                            static auto* s_dispatch = &dispatchVitureImu;
                            CbImu imuCb = [](float* imu, double /*ts*/) {
                                if (!imu) return;
                                // Exact factory EEPROM Carina IMU -> AV-SLAM FLU body frame transform
                                // (verified against T_cam_imu in factory_calibration_raw.yaml & live gravity/roll):
                                // Carina raw: +X = LEFT, +Y = BACKWARD, +Z = UP
                                // AV-SLAM FLU: +X_fwd = -Y_carina, +Y_left = +X_carina, +Z_up = +Z_carina
                                (*s_dispatch)(-static_cast<double>(imu[1]),
                                              static_cast<double>(imu[0]),
                                              static_cast<double>(imu[2]),
                                              -static_cast<double>(imu[4]),
                                              static_cast<double>(imu[3]),
                                              static_cast<double>(imu[5]),
                                              nowSteadySec());
                            };
                            if (fnRegCarina(prov, poseStub, vsyncStub, imuCb, camCb) == 0 &&
                                fnInit(prov, nullptr, nullptr) == 0 &&
                                fnStart(prov) == 0) {
                                started_ok = true;
                                stereo_depth_active_.store(true);
                                std::lock_guard<std::mutex> lock(mutex_);
                                depth_status_summary_ = "DEPTH [320x240]: VITURE Stereo 136mm (Initializing...)";
                            } else {
                                s_stereo_worker.store(nullptr);
                                stereo_worker->stopAndJoin();
                                stereo_worker.reset();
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
                                    ? "ACTIVE: VITURE Luma Ultra XR 775Hz IMU + 6DoF VIO (Carina SDK)"
                                    : "ACTIVE: VITURE XR IMU (VITURE SDK)";
                            }
                            // Start Carina monochrome stereo cameras at balanced indoor exposure (6ms, gain 10)
                            // and adapt dynamically so dim rooms lift ~6x for both 6-DoF VIO and dense stereo depth!
                            float cur_exp_ms = 6.0f;
                            int cur_exp_gain = 10;
                            bool auto_exp_active = false;
                            double last_exp_adj_sec = nowSteadySec();
                            if (dev_type == 2 && fnSetManualExp) {
                                fnSetManualExp(prov, cur_exp_ms, cur_exp_gain);
                            }

                            bool has_vio_origin = false;
                            math::Vec3d vio_origin_t{0.0, 0.0, 0.0};

                            while (running_.load()) {
                                const double now_s = nowSteadySec();
                                // Poll hardware 6-DoF Carina VIO pose at ~100 Hz on owning Carina thread
                                if (dev_type == 2 && fnGetGlPose) {
                                    float pose7[7]{};
                                    int pose_status = 1;
                                    if (fnGetGlPose(prov, pose7, 0.0, &pose_status) == 0) {
                                        CarinaVioPose vp;
                                        if (convertCarinaGlPoseToFlu(pose7, pose_status, now_s,
                                                                     has_vio_origin, vio_origin_t, vp)) {
                                            carina_vio_active_.store(true);
                                            std::lock_guard<std::mutex> lock(mutex_);
                                            latest_vio_pose_ = vp;
                                        }
                                    }
                                }
                                // Adaptive hardware stereo exposure every 0.45 s based on raw l0 brightness
                                if (dev_type == 2 && stereo_worker && (now_s - last_exp_adj_sec) >= 0.45) {
                                    last_exp_adj_sec = now_s;
                                    const float l0_mean = stereo_worker->last_l0_mean.load();
                                    if (l0_mean > 0.5f) {
                                        if (l0_mean < 45.0f && fnSetManualExp) {
                                            float next_ms = std::min(8.0f, cur_exp_ms + 1.0f);
                                            int next_gain = std::min(15, cur_exp_gain + 3);
                                            if (auto_exp_active || next_ms != cur_exp_ms || next_gain != cur_exp_gain) {
                                                cur_exp_ms = next_ms;
                                                cur_exp_gain = next_gain;
                                                auto_exp_active = false;
                                                fnSetManualExp(prov, cur_exp_ms, cur_exp_gain);
                                            }
                                        } else if (l0_mean > 155.0f) {
                                            if (l0_mean > 185.0f && fnSetAutoExp && !auto_exp_active) {
                                                auto_exp_active = true;
                                                fnSetAutoExp(prov);
                                            } else if (fnSetManualExp && !auto_exp_active) {
                                                float next_ms = std::max(0.5f, cur_exp_ms * 0.65f);
                                                int next_gain = std::max(0, cur_exp_gain - 3);
                                                if (next_ms != cur_exp_ms || next_gain != cur_exp_gain) {
                                                    cur_exp_ms = next_ms;
                                                    cur_exp_gain = next_gain;
                                                    fnSetManualExp(prov, cur_exp_ms, cur_exp_gain);
                                                }
                                            }
                                        }
                                    }
                                }
                                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                            }
                            if (used_raw_imu && fnCloseImu) fnCloseImu(prov, 0);
                            if (fnStop) fnStop(prov);
                            if (fnShutdown) fnShutdown(prov);
                            if (fnDestroy) fnDestroy(prov);
                            s_stereo_worker.store(nullptr);
                            s_viture_self.store(nullptr);
                            if (stereo_worker) {
                                stereo_worker->stopAndJoin();
                                stereo_worker.reset();
                            }
                            stereo_depth_active_.store(false);
                            carina_vio_active_.store(false);
                            closeSdk();
                            return;
                        }
                        if (fnDestroy) fnDestroy(prov);
                        s_stereo_worker.store(nullptr);
                        s_viture_self.store(nullptr);
                        if (stereo_worker) {
                            stereo_worker->stopAndJoin();
                            stereo_worker.reset();
                        }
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
                        // CRITICAL: Gyro ALWAYS uses exact right-handed RDF->FLU rotation (gv.z, -gv.x, -gv.y)
                        // and MUST NEVER be sign-flipped by accel convention!
                        // OrbbecSDK v2 reports gravity as +9.81 along +Y (down), whereas AV-SLAM expects
                        // specific force (+9.81 along +Z up), so negate ALL 3 accel axes uniformly when av.y > 0.
                        const double ax = av.z;
                        const double ay = -av.x;
                        const double az = -av.y;
                        if (!gravity_sign_checked && std::abs(az) > 4.0) {
                            z_sign = (az < 0.0) ? -1.0 : 1.0;
                            gravity_sign_checked = true;
                        }
                        core::ImuMeasurement meas;
                        meas.timestamp_sec = nowSteadySec();
                        meas.accel_mps2 = math::Vec3d(ax * z_sign, ay * z_sign, az * z_sign);
                        meas.gyro_rads  = math::Vec3d(gv.z, -gv.x, -gv.y);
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
