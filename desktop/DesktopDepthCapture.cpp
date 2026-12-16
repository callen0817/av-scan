#include "DesktopDepthCapture.hpp"
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstring>

#ifdef _WIN32
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace avscan {
namespace desktop {

namespace {

std::string lowerStr(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

double nowSteadySec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

#ifdef _WIN32
std::string wstrToUtf8(const wchar_t* w) {
    if (!w) return "";
    int len = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (len <= 1) return "";
    std::string out(static_cast<size_t>(len - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, &out[0], len, nullptr, nullptr);
    return out;
}
#endif

}  // namespace

DesktopDepthCapture::~DesktopDepthCapture() {
    stop();
}

void DesktopDepthCapture::setDepthCallback(DepthCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_depth_ = std::move(cb);
}

std::string DesktopDepthCapture::statusSummary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_summary_;
}

bool DesktopDepthCapture::start() {
    if (running_.load()) return true;
    stop();
    frames_delivered_.store(0);
    run_flag_ = std::make_shared<std::atomic<bool>>(true);
    worker_exited_ = std::make_shared<std::atomic<bool>>(false);
    running_.store(true);
    worker_ = std::thread(&DesktopDepthCapture::captureLoop, this, run_flag_, worker_exited_);
    return true;
}

void DesktopDepthCapture::stop() {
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

void DesktopDepthCapture::captureLoop(std::shared_ptr<std::atomic<bool>> run_flag,
                                      std::shared_ptr<std::atomic<bool>> exited_flag) {
    struct ExitGuard {
        std::shared_ptr<std::atomic<bool>> flag;
        ~ExitGuard() { if (flag) flag->store(true); }
    } exit_guard{std::move(exited_flag)};
#ifdef _WIN32
    HRESULT hrCom = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (FAILED(MFStartup(MF_VERSION))) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "NO_DEPTH_DEVICE";
        running_.store(false);
        if (SUCCEEDED(hrCom)) CoUninitialize();
        return;
    }

    IMFAttributes* attrs = nullptr;
    IMFActivate** devices = nullptr;
    UINT32 count = 0;
    IMFMediaSource* source = nullptr;
    IMFSourceReader* reader = nullptr;
    std::string chosen_name;

    if (SUCCEEDED(MFCreateAttributes(&attrs, 1))) {
        attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        if (SUCCEEDED(MFEnumDeviceSources(attrs, &devices, &count)) && count > 0) {
            int chosen = -1;
            int best_score = 0;
            for (UINT32 i = 0; i < count; ++i) {
                wchar_t* fname = nullptr;
                UINT32 flen = 0;
                std::string n;
                if (SUCCEEDED(devices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &fname, &flen))) {
                    n = wstrToUtf8(fname);
                    CoTaskMemFree(fname);
                }
                std::string nl = lowerStr(n);
                int sc = 0;
                if (nl.find("depth") != std::string::npos) sc += 120;
                if (nl.find("orbbec") != std::string::npos || nl.find("gemini") != std::string::npos || nl.find("336") != std::string::npos) sc += 80;
                if (nl.find("rgb") != std::string::npos || nl.find("color") != std::string::npos || nl.find("surface") != std::string::npos) sc -= 200;
                if (sc > best_score) {
                    best_score = sc;
                    chosen = static_cast<int>(i);
                    chosen_name = n;
                }
            }
            if (chosen >= 0 && SUCCEEDED(devices[chosen]->ActivateObject(IID_PPV_ARGS(&source)))) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (active_mf_source_) {
                        static_cast<IMFMediaSource*>(active_mf_source_)->Release();
                    }
                    source->AddRef();
                    active_mf_source_ = source;
                }
                MFCreateSourceReaderFromMediaSource(source, nullptr, &reader);
            }
            for (UINT32 i = 0; i < count; ++i) devices[i]->Release();
            CoTaskMemFree(devices);
        }
        attrs->Release();
    }

    if (!reader) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_mf_source_) {
            static_cast<IMFMediaSource*>(active_mf_source_)->Release();
            active_mf_source_ = nullptr;
        }
        status_summary_ = "NO_DEPTH_CAM";
        if (source) source->Release();
        MFShutdown();
        if (SUCCEEDED(hrCom)) CoUninitialize();
        running_.store(false);
        return;
    }

    // Explicitly select a true 16-bit depth subtype (Y16 / Z16 / D16 / L16) so we NEVER decode MJPG/YUY2 as mm depth!
    auto makeFcc = [](char a, char b, char c, char d) -> DWORD {
        return static_cast<DWORD>(static_cast<uint8_t>(a)) |
               (static_cast<DWORD>(static_cast<uint8_t>(b)) << 8) |
               (static_cast<DWORD>(static_cast<uint8_t>(c)) << 16) |
               (static_cast<DWORD>(static_cast<uint8_t>(d)) << 24);
    };
    auto is16BitDepthSubtype = [&](const GUID& g) -> bool {
        const DWORD fcc = g.Data1;
        return (fcc == makeFcc('Y', '1', '6', ' ') ||
                fcc == makeFcc('Z', '1', '6', ' ') ||
                fcc == makeFcc('D', '1', '6', ' ') ||
                fcc == makeFcc('L', '1', '6', ' ') ||
                g == MFVideoFormat_L16);
    };
    {
        IMFMediaType* bestDepthType = nullptr;
        int bestDepthScore = -1;
        for (DWORD idx = 0; ; ++idx) {
            IMFMediaType* mt = nullptr;
            if (FAILED(reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, idx, &mt))) break;
            GUID sub{};
            UINT32 w = 0, h = 0;
            mt->GetGUID(MF_MT_SUBTYPE, &sub);
            MFGetAttributeSize(mt, MF_MT_FRAME_SIZE, &w, &h);
            if (is16BitDepthSubtype(sub) && w >= 320 && h >= 240) {
                int sc = (w == 640 && h == 480) ? 100 : ((w == 848 && h == 480) ? 95 : 50);
                if (sc > bestDepthScore) {
                    if (bestDepthType) bestDepthType->Release();
                    bestDepthType = mt;
                    bestDepthScore = sc;
                    continue;
                }
            }
            mt->Release();
        }
        if (bestDepthType) {
            reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, bestDepthType);
            bestDepthType->Release();
        }
    }

    UINT32 frameW = 640, frameH = 480;
    GUID depthSub{};
    size_t depthRowBytes = 0;
    IMFMediaType* curType = nullptr;
    if (SUCCEEDED(reader->GetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, &curType))) {
        MFGetAttributeSize(curType, MF_MT_FRAME_SIZE, &frameW, &frameH);
        curType->GetGUID(MF_MT_SUBTYPE, &depthSub);
        UINT32 strideU32 = 0;
        if (SUCCEEDED(curType->GetUINT32(MF_MT_DEFAULT_STRIDE, &strideU32)) && strideU32 > 0) {
            depthRowBytes = static_cast<size_t>(std::abs(static_cast<LONG>(strideU32)));
        }
        curType->Release();
    }
    if (depthRowBytes < static_cast<size_t>(frameW) * 2) {
        depthRowBytes = static_cast<size_t>(frameW) * 2;
    }
    const bool validDepthSubtype = is16BitDepthSubtype(depthSub);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = std::string(validDepthSubtype ? "DEPTH [" : "DEPTH_NON16 [") +
                          std::to_string(frameW) + "x" + std::to_string(frameH) + "]: " + chosen_name;
    }

    uint64_t seq = 0;
    while (run_flag && run_flag->load()) {
        DWORD streamIdx = 0, flags = 0;
        LONGLONG llTs = 0;
        IMFSample* sample = nullptr;
        if (FAILED(reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &llTs, &sample)) || !sample) {
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
            continue;
        }
        if (!validDepthSubtype) {
            sample->Release();
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            continue;
        }
        IMFMediaBuffer* buf = nullptr;
        if (SUCCEEDED(sample->ConvertToContiguousBuffer(&buf))) {
            BYTE* raw = nullptr;
            DWORD maxLen = 0, curLen = 0;
            if (SUCCEEDED(buf->Lock(&raw, &maxLen, &curLen)) && raw && curLen >= depthRowBytes * frameH) {
                int scale = (frameW >= 640) ? 2 : 1;
                int dstW = static_cast<int>(frameW) / scale;
                int dstH = static_cast<int>(frameH) / scale;

                sensors::DepthFrame df;
                df.frame_id = ++seq;
                df.timestamp_sec = nowSteadySec();
                df.width = dstW;
                df.height = dstH;
                df.provider_type = sensors::DepthProviderType::STEREO_CAMERA;
                df.measurement_class = sensors::DepthMeasurementClass::MEASURED;
                df.units = sensors::DepthUnits::METERS;
                df.is_metric_anchored = true;
                df.intrinsics.width = dstW;
                df.intrinsics.height = dstH;
                df.intrinsics.fx = dstW * 0.78;
                df.intrinsics.fy = df.intrinsics.fx;
                df.intrinsics.cx = dstW * 0.5;
                df.intrinsics.cy = dstH * 0.5;
                df.depth_data.resize(static_cast<size_t>(dstW * dstH), 0.0f);
                df.confidence_data.resize(static_cast<size_t>(dstW * dstH), 0.0f);

                for (int y = 0; y < dstH; ++y) {
                    const uint16_t* row = reinterpret_cast<const uint16_t*>(raw + static_cast<size_t>(y * scale) * depthRowBytes);
                    for (int x = 0; x < dstW; ++x) {
                        uint16_t mm = row[x * scale];
                        size_t idx = static_cast<size_t>(y * dstW + x);
                        if (mm >= 200 && mm <= 10000) {
                            df.depth_data[idx] = static_cast<float>(mm) * 0.001f;
                            df.confidence_data[idx] = 0.95f;
                        }
                    }
                }
                buf->Unlock();
                frames_delivered_.fetch_add(1);

                DepthCallback cb;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    cb = on_depth_;
                }
                if (cb) cb(df);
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
    std::string chosen_dev, chosen_name;
    for (int i = 0; i < 16; ++i) {
        std::string dev = "/dev/video" + std::to_string(i);
        int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) continue;
        v4l2_capability cap{};
        if (::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
            const uint32_t dev_caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
            if (dev_caps & V4L2_CAP_VIDEO_CAPTURE) {
                std::string card(reinterpret_cast<const char*>(cap.card));
                std::string cl = lowerStr(card);
                if (cl.find("depth") != std::string::npos ||
                    ((cl.find("orbbec") != std::string::npos || cl.find("gemini") != std::string::npos) &&
                     cl.find("rgb") == std::string::npos && cl.find("color") == std::string::npos)) {
                    chosen_dev = dev;
                    chosen_name = card;
                    ::close(fd);
                    break;
                }
            }
        }
        ::close(fd);
    }
    if (chosen_dev.empty()) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "NO_DEPTH_CAM";
        running_.store(false);
        return;
    }
    int fd = ::open(chosen_dev.c_str(), O_RDWR);
    if (fd < 0) { running_.store(false); return; }
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = 640;
    fmt.fmt.pix.height = 480;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_Y16;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (::ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        ::ioctl(fd, VIDIOC_G_FMT, &fmt);
    }
    int frameW = static_cast<int>(fmt.fmt.pix.width);
    int frameH = static_cast<int>(fmt.fmt.pix.height);
    if (frameW < 16 || frameH < 16) {
        ::close(fd);
        running_.store(false);
        return;
    }

    v4l2_requestbuffers req{};
    req.count = 4; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0) { ::close(fd); running_.store(false); return; }
    struct MmapBuf { void* ptr{nullptr}; size_t len{0}; };
    std::vector<MmapBuf> bufs(req.count);
    for (unsigned i = 0; i < req.count; ++i) {
        v4l2_buffer b{}; b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP; b.index = i;
        if (::ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) continue;
        void* mapped = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (mapped == MAP_FAILED) continue;
        bufs[i].len = b.length;
        bufs[i].ptr = mapped;
        ::ioctl(fd, VIDIOC_QBUF, &b);
    }
    v4l2_buf_type bt = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd, VIDIOC_STREAMON, &bt) < 0) {
        for (auto& mb : bufs) if (mb.ptr) ::munmap(mb.ptr, mb.len);
        ::close(fd);
        running_.store(false);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        status_summary_ = "DEPTH (V4L2): " + chosen_name;
    }
    uint64_t seq = 0;
    while (run_flag && run_flag->load()) {
        fd_set fds; FD_ZERO(&fds); FD_SET(fd, &fds); timeval tv{0, 100000};
        if (::select(fd + 1, &fds, nullptr, nullptr, &tv) <= 0) continue;
        v4l2_buffer b{}; b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd, VIDIOC_DQBUF, &b) < 0) continue;
        if (b.index >= bufs.size() || !bufs[b.index].ptr || b.bytesused < static_cast<uint32_t>(frameW * frameH * 2)) {
            ::ioctl(fd, VIDIOC_QBUF, &b);
            continue;
        }
        const uint16_t* d16 = static_cast<const uint16_t*>(bufs[b.index].ptr);
        int dstW = frameW / 2, dstH = frameH / 2;
        sensors::DepthFrame df;
        df.frame_id = ++seq; df.timestamp_sec = nowSteadySec();
        df.width = dstW; df.height = dstH;
        df.provider_type = sensors::DepthProviderType::STEREO_CAMERA;
        df.measurement_class = sensors::DepthMeasurementClass::MEASURED;
        df.units = sensors::DepthUnits::METERS;
        df.is_metric_anchored = true;
        df.intrinsics = {dstW, dstH, dstW * 0.78, dstW * 0.78, dstW * 0.5, dstH * 0.5, {0,0,0,0,0}};
        df.depth_data.resize(static_cast<size_t>(dstW * dstH), 0.0f);
        df.confidence_data.resize(static_cast<size_t>(dstW * dstH), 0.0f);
        for (int y = 0; y < dstH; ++y) {
            for (int x = 0; x < dstW; ++x) {
                uint16_t mm = d16[(y * 2) * frameW + (x * 2)];
                size_t idx = static_cast<size_t>(y * dstW + x);
                if (mm >= 200 && mm <= 10000) {
                    df.depth_data[idx] = static_cast<float>(mm) * 0.001f;
                    df.confidence_data[idx] = 0.95f;
                }
            }
        }
        ::ioctl(fd, VIDIOC_QBUF, &b);
        frames_delivered_.fetch_add(1);
        DepthCallback cb;
        { std::lock_guard<std::mutex> lock(mutex_); cb = on_depth_; }
        if (cb) cb(df);
    }
    ::ioctl(fd, VIDIOC_STREAMOFF, &bt);
    for (auto& mb : bufs) if (mb.ptr) ::munmap(mb.ptr, mb.len);
    ::close(fd);
#endif
}

}  // namespace desktop
}  // namespace avscan
