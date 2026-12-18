#import "CameraCaptureManager.h"
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <QuartzCore/QuartzCore.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <dlfcn.h>
#include <mutex>
#include <string>
#include <unordered_map>

namespace {

// Runtime-safe iOS 17+ External USB UVC device type lookup without requiring Apple compiler-rt __isPlatformVersionAtLeast
bool isIos17OrNewer() {
    NSOperatingSystemVersion v17 = {17, 0, 0};
    return [[NSProcessInfo processInfo] isOperatingSystemAtLeastVersion:v17] ? true : false;
}

AVCaptureDeviceType externalUsbCameraDeviceType() {
    if (!isIos17OrNewer()) {
        return nil;
    }
    void *sym = dlsym(RTLD_DEFAULT, "AVCaptureDeviceTypeExternal");
    if (sym) {
        AVCaptureDeviceType val = *reinterpret_cast<AVCaptureDeviceType __unsafe_unretained *>(sym);
        if (val) return val;
    }
    return @"AVCaptureDeviceTypeExternal";
}

}  // namespace

@implementation CameraCaptureManager {
    AVCaptureSession *_avSession;
    AVCaptureSession *_auxExternalSession;
    dispatch_source_t _timeShareTimer;
    NSArray<NSString *> *_timeShareBuiltInNames;
    NSString *_timeShareExtName;
    BOOL _timeShareShowingExt;
    NSArray<NSString *> *_lastRequestedCamNames;
    BOOL _lastRequestedEnableDepth;
    AVCaptureDeviceDiscoverySession *_externalVideoDiscovery;
    AVCaptureDevice *_videoDevice;
    AVCaptureVideoDataOutput *_secondaryOutput;
    BOOL _currentBufferIsSecondary;
    std::string _currentCameraName;
    std::unordered_map<const void *, std::string> _outputToCamName;
    std::unordered_map<std::string, double> _perCamLastTs;
    std::unordered_map<std::string, double> _perCamFpsWinStart;
    std::unordered_map<std::string, uint32_t> _perCamFpsFrames;
    std::unordered_map<std::string, double> _perCamMeasuredFps;
    std::unordered_map<std::string, double> _perCamLastHostTime;
    dispatch_queue_t _captureQueue;
    dispatch_queue_t _sessionQueue;
    ARSession *_arSession;

    std::mutex _cbMutex;
    std::function<void(const avscan::core::RgbFrame &)> _onFrame;
    std::function<void(const avscan::core::RgbFrame &)> _onSecondaryFrame;
    std::function<void(const std::string &, const avscan::core::RgbFrame &)> _onNamedFrame;
    std::function<void(const avscan::sensors::DepthFrame &)> _onDepth;
    std::function<void(double, const avscan::math::SE3d &)> _onDiagPose;
    std::function<void(double, const avscan::math::SE3d &, bool, const std::vector<avscan::core::LidarPointXYZIRT> &)> _onArkitVio;

    std::atomic<uint64_t> _frameCounter;
    std::atomic<uint64_t> _depthFrameCounter;
    std::atomic<uint64_t> _sessionGeneration;
    std::atomic<bool> _runningAtomic;
    std::atomic<bool> _authorizedAtomic;

    double _lastProcessedTimestamp;
    double _lastSecondaryProcessedTimestamp;
    double _lastFrameHostTime;
    double _lastArDiagHostTime;
    double _lastArHeavyHostTime;
    BOOL _arPlanesEnabled;
    double _fpsWindowStart;
    uint32_t _fpsWindowFrames;
    double _measuredFpsValue;
    NSString *_statusSummaryValue;
    NSString *_preferredExternalCamName;
    NSString *_connectedExternalCamNameValue;
    avscan::core::CameraIntrinsics _externalFallbackIntrinsics;
    BOOL _hasExternalFallbackIntrinsics;
    BOOL _waitingForExternalCamera;
    uint64_t _waitingGeneration;
    avscan::core::SlamState _latestArkitDiag;
}

- (instancetype)initWithMode:(AVCameraAcquisitionMode)mode {
    self = [super init];
    if (self) {
        _activeMode = mode;
        _targetFrameRate = 30;
        _frameCounter = 0;
        _depthFrameCounter = 0;
        _sessionGeneration = 0;
        _runningAtomic = false;
        _authorizedAtomic = ([AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo] == AVAuthorizationStatusAuthorized);
        _lastProcessedTimestamp = 0.0;
        _lastSecondaryProcessedTimestamp = 0.0;
        _lastFrameHostTime = 0.0;
        _lastArDiagHostTime = 0.0;
        _lastArHeavyHostTime = 0.0;
        _arPlanesEnabled = NO;
        _fpsWindowStart = 0.0;
        _fpsWindowFrames = 0;
        _measuredFpsValue = 0.0;
        _statusSummaryValue = @"IDLE";
        _preferredExternalCamName = @"";
        _connectedExternalCamNameValue = @"";
        _hasExternalFallbackIntrinsics = NO;
        _waitingForExternalCamera = NO;
        _waitingGeneration = 0;
        _captureQueue = dispatch_queue_create("com.artificialvision.avscan.camera", DISPATCH_QUEUE_SERIAL);
        _sessionQueue = dispatch_queue_create("com.artificialvision.avscan.camera.session", DISPATCH_QUEUE_SERIAL);
        AVCaptureDeviceType extType = externalUsbCameraDeviceType();
        if (extType) {
            _externalVideoDiscovery = [AVCaptureDeviceDiscoverySession
                discoverySessionWithDeviceTypes:@[extType]
                                      mediaType:AVMediaTypeVideo
                                       position:AVCaptureDevicePositionUnspecified];
        }

        [[NSNotificationCenter defaultCenter] addObserver:self
                                                 selector:@selector(onAvSessionRuntimeError:)
                                                     name:AVCaptureSessionRuntimeErrorNotification
                                                   object:nil];
        [[NSNotificationCenter defaultCenter] addObserver:self
                                                 selector:@selector(onAvSessionWasInterrupted:)
                                                     name:AVCaptureSessionWasInterruptedNotification
                                                   object:nil];
        [[NSNotificationCenter defaultCenter] addObserver:self
                                                 selector:@selector(onAvSessionInterruptionEnded:)
                                                     name:AVCaptureSessionInterruptionEndedNotification
                                                   object:nil];
        [[NSNotificationCenter defaultCenter] addObserver:self
                                                 selector:@selector(onCaptureDeviceConnected:)
                                                     name:AVCaptureDeviceWasConnectedNotification
                                                   object:nil];
        [[NSNotificationCenter defaultCenter] addObserver:self
                                                 selector:@selector(onCaptureDeviceDisconnected:)
                                                     name:AVCaptureDeviceWasDisconnectedNotification
                                                   object:nil];
    }
    return self;
}

- (void)dealloc {
    [[NSNotificationCenter defaultCenter] removeObserver:self];
    [self stopCapture];
}

- (BOOL)isRunning {
    return _runningAtomic.load() ? YES : NO;
}

- (BOOL)cameraAuthorized {
    return _authorizedAtomic.load() ? YES : NO;
}

- (uint64_t)framesDelivered {
    return _frameCounter.load();
}

- (uint64_t)depthFramesDelivered {
    return _depthFrameCounter.load();
}

- (NSArray<NSString *> *)availableBuiltInCameraNames {
    NSMutableArray<NSString *> *names = [NSMutableArray array];
    if ([AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                           mediaType:AVMediaTypeVideo
                                            position:AVCaptureDevicePositionBack]) {
        [names addObject:@"Built-in Rear"];
    }
    if ([AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                           mediaType:AVMediaTypeVideo
                                            position:AVCaptureDevicePositionFront]) {
        [names addObject:@"Built-in Front"];
    }
    if ([AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInUltraWideCamera
                                           mediaType:AVMediaTypeVideo
                                            position:AVCaptureDevicePositionBack]) {
        [names addObject:@"Built-in Ultra-Wide"];
    }
    return names;
}

- (double)measuredFps {
    std::lock_guard<std::mutex> lock(_cbMutex);
    if (!_runningAtomic.load()) return 0.0;
    double now = CACurrentMediaTime();
    if (_lastFrameHostTime > 0.0 && (now - _lastFrameHostTime) > 1.5) {
        return 0.0;
    }
    return _measuredFpsValue;
}

- (NSString *)statusSummary {
    std::lock_guard<std::mutex> lock(_cbMutex);
    return _statusSummaryValue ?: @"IDLE";
}

- (NSString *)connectedExternalCameraName {
    std::lock_guard<std::mutex> lock(_cbMutex);
    return _connectedExternalCamNameValue ?: @"";
}

- (void)setPreferredExternalCameraName:(NSString *)nameHint
                    fallbackIntrinsics:(const avscan::core::CameraIntrinsics &)intrinsics {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _preferredExternalCamName = nameHint ? [nameHint copy] : @"";
    _externalFallbackIntrinsics = intrinsics;
    _hasExternalFallbackIntrinsics = (intrinsics.width > 0 && intrinsics.height > 0 && intrinsics.fx > 10.0) ? YES : NO;
}

- (NSArray<AVCaptureDevice *> *)allExternalUsbDevices {
    NSMutableArray<AVCaptureDevice *> *found = [NSMutableArray array];
    NSMutableSet<NSString *> *seenIds = [NSMutableSet set];
    void (^addDev)(AVCaptureDevice *) = ^(AVCaptureDevice *dev) {
        if (!dev) return;
        NSString *uid = dev.uniqueID ?: (dev.localizedName ?: @"");
        if (uid.length > 0 && ![seenIds containsObject:uid]) {
            [seenIds addObject:uid];
            [found addObject:dev];
        }
    };

    // 1. Live persistent discovery session (tracks hot-plug USB-C UVC cameras on iPadOS 17+)
    if (_externalVideoDiscovery) {
        for (AVCaptureDevice *dev in _externalVideoDiscovery.devices) addDev(dev);
    }

    // 2. Fresh Video + Muxed discovery sessions for AVCaptureDeviceTypeExternal + ContinuityCamera
    AVCaptureDeviceType extType = externalUsbCameraDeviceType();
    if (extType) {
        NSMutableArray<AVCaptureDeviceType> *types = [NSMutableArray arrayWithObject:extType];
        void *contSym = dlsym(RTLD_DEFAULT, "AVCaptureDeviceTypeContinuityCamera");
        if (contSym) {
            AVCaptureDeviceType contType = *reinterpret_cast<AVCaptureDeviceType __unsafe_unretained *>(contSym);
            if (contType) [types addObject:contType];
        }
        for (AVMediaType mt in @[AVMediaTypeVideo, AVMediaTypeMuxed]) {
            AVCaptureDeviceDiscoverySession *disc = [AVCaptureDeviceDiscoverySession
                discoverySessionWithDeviceTypes:types
                                      mediaType:mt
                                       position:AVCaptureDevicePositionUnspecified];
            for (AVCaptureDevice *dev in disc.devices) addDev(dev);
        }
    }

    // 3. Broad fallback: catch any unspecified-position video device exposed by iPadOS outside extType
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    for (AVCaptureDevice *dev in [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo]) {
        if (dev.position == AVCaptureDevicePositionUnspecified) {
            addDev(dev);
        }
    }
#pragma clang diagnostic pop
    return found;
}

- (NSArray<NSString *> *)connectedExternalCameraNames {
    NSMutableArray<NSString *> *names = [NSMutableArray array];
    for (AVCaptureDevice *dev in [self allExternalUsbDevices]) {
        if (dev.localizedName.length > 0) {
            [names addObject:dev.localizedName];
        }
    }
    return names;
}

- (NSString *)externalUsbDiagnosticSummary {
    NSOperatingSystemVersion os = [[NSProcessInfo processInfo] operatingSystemVersion];
    AVCaptureDeviceType extType = externalUsbCameraDeviceType();
    NSArray<NSString *> *exts = [self connectedExternalCameraNames];
    if (exts.count > 0) {
        return [NSString stringWithFormat:@"iOS %ld.%ld · UVC=%@ · %lu USB Cam(s): %@",
                (long)os.majorVersion, (long)os.minorVersion,
                extType ? @"OK" : @"NO",
                (unsigned long)exts.count,
                [exts componentsJoinedByString:@", "]];
    }
    return [NSString stringWithFormat:@"iOS %ld.%ld · UVC=%@ · 0 USB Cams seen by OS (if 336L is on hub with 2 Airys, check hub PD power or plug direct)",
            (long)os.majorVersion, (long)os.minorVersion,
            extType ? @"OK" : @"NO"];
}

- (void)setStatusSummaryText:(NSString *)text {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _statusSummaryValue = [text copy];
}

- (void)requestCameraPermissionIfNeeded {
    AVAuthorizationStatus auth = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (auth == AVAuthorizationStatusAuthorized) {
        _authorizedAtomic.store(true);
        return;
    }
    if (auth == AVAuthorizationStatusNotDetermined) {
        CameraCaptureManager * __weak weakSelf = self;
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:^(BOOL granted) {
            CameraCaptureManager *strongSelf = weakSelf;
            if (!strongSelf) return;
            strongSelf->_authorizedAtomic.store(granted ? true : false);
            if (!granted) {
                [strongSelf setStatusSummaryText:@"CAM DENIED"];
            }
        }];
    } else {
        _authorizedAtomic.store(false);
        [self setStatusSummaryText:@"CAM DENIED"];
    }
}

- (void)setFrameCallback:(std::function<void(const avscan::core::RgbFrame &)>)frameCallback
   diagnosticPoseCallback:(std::function<void(double, const avscan::math::SE3d &)>)diagPoseCallback {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _onFrame = std::move(frameCallback);
    _onDiagPose = std::move(diagPoseCallback);
}

- (NSArray<NSDictionary<NSString *, id> *> *)discoverAllCameras {
    NSMutableArray<NSDictionary<NSString *, id> *> *result = [NSMutableArray array];
    AVCaptureDevice *rear = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                               mediaType:AVMediaTypeVideo
                                                                position:AVCaptureDevicePositionBack];
    if (rear) {
        [result addObject:@{@"name": @"Built-in Rear", @"isExternal": @(NO), @"uniqueID": rear.uniqueID ?: @"rear"}];
    }
    AVCaptureDevice *front = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                                mediaType:AVMediaTypeVideo
                                                                 position:AVCaptureDevicePositionFront];
    if (front) {
        [result addObject:@{@"name": @"Built-in Front", @"isExternal": @(NO), @"uniqueID": front.uniqueID ?: @"front"}];
    }
    AVCaptureDevice *uw = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInUltraWideCamera
                                                             mediaType:AVMediaTypeVideo
                                                              position:AVCaptureDevicePositionBack];
    if (uw) {
        [result addObject:@{@"name": @"Built-in Ultra-Wide", @"isExternal": @(NO), @"uniqueID": uw.uniqueID ?: @"ultrawide"}];
    }
    for (AVCaptureDevice *dev in [self allExternalUsbDevices]) {
        NSString *rawName = dev.localizedName.length > 0 ? dev.localizedName : @"USB-C Camera";
        NSString *lo = [rawName lowercaseString];
        NSString *nm = rawName;
        if (([lo containsString:@"usb2.0 pc camera"] || [lo containsString:@"sonix"]) &&
            ![lo containsString:@"viture"]) {
            nm = [NSString stringWithFormat:@"VITURE / %@", rawName];
        }
        [result addObject:@{@"name": nm, @"isExternal": @(YES), @"uniqueID": dev.uniqueID ?: nm}];
    }
    return result;
}

- (NSDictionary<NSString *, NSNumber *> *)perCameraMeasuredFps {
    std::lock_guard<std::mutex> lock(_cbMutex);
    NSMutableDictionary<NSString *, NSNumber *> *dict = [NSMutableDictionary dictionary];
    const double now = CACurrentMediaTime();
    for (const auto &kv : _perCamMeasuredFps) {
        auto htIt = _perCamLastHostTime.find(kv.first);
        double fps = (htIt != _perCamLastHostTime.end() && (now - htIt->second) <= 1.5) ? kv.second : 0.0;
        dict[[NSString stringWithUTF8String:kv.first.c_str()]] = @(fps);
    }
    return dict;
}

- (void)setNamedFrameCallback:(std::function<void(const std::string &, const avscan::core::RgbFrame &)>)namedCallback {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _onNamedFrame = std::move(namedCallback);
}

- (void)stopCaptureLockedOnSessionQueue {
    if (_timeShareTimer) {
        dispatch_source_cancel(_timeShareTimer);
        _timeShareTimer = nil;
    }
    _timeShareBuiltInNames = nil;
    _timeShareExtName = nil;
    _timeShareShowingExt = NO;
    if (_arSession) {
        _arSession.delegate = nil;
        [_arSession pause];
        _arSession = nil;
    }
    if (_auxExternalSession) {
        if (_auxExternalSession.isRunning) {
            [_auxExternalSession stopRunning];
        }
        _auxExternalSession = nil;
    }
    if (_avSession) {
        if (_avSession.isRunning) {
            [_avSession stopRunning];
        }
        _avSession = nil;
    }
    _videoDevice = nil;
    _secondaryOutput = nil;
    _waitingForExternalCamera = NO;
    _runningAtomic.store(false);
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        _outputToCamName.clear();
        _perCamLastTs.clear();
        _perCamFpsWinStart.clear();
        _perCamFpsFrames.clear();
        _perCamMeasuredFps.clear();
        _perCamLastHostTime.clear();
        _lastProcessedTimestamp = 0.0;
        _lastSecondaryProcessedTimestamp = 0.0;
        _lastFrameHostTime = 0.0;
        _lastArDiagHostTime = 0.0;
        _lastArHeavyHostTime = 0.0;
        _arPlanesEnabled = NO;
        _fpsWindowStart = 0.0;
        _fpsWindowFrames = 0;
        _measuredFpsValue = 0.0;
        _connectedExternalCamNameValue = @"";
        _statusSummaryValue = @"IDLE";
    }
}

- (AVCaptureDevice *)discoverBestExternalUsbCamera {
    NSArray<AVCaptureDevice *> *extDevs = [self allExternalUsbDevices];
    if (extDevs.count == 0) {
        return nil;
    }

    NSString *hintLower = nil;
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        hintLower = _preferredExternalCamName.length > 0 ? [_preferredExternalCamName lowercaseString] : nil;
    }

    AVCaptureDevice *bestDev = nil;
    int bestScore = -10000;
    for (AVCaptureDevice *dev in extDevs) {
        NSString *nameLower = [(dev.localizedName ?: @"") lowercaseString];
        int score = 0;
        if ([nameLower containsString:@"color"] || [nameLower containsString:@"rgb"]) score += 100;
        if (hintLower.length > 0 && [nameLower containsString:hintLower]) score += 60;
        if ([nameLower containsString:@"orbbec"] || [nameLower containsString:@"gemini"] || [nameLower containsString:@"336"]) score += 50;
        if ([nameLower containsString:@"depth"] || [nameLower containsString:@"infrared"] ||
            [nameLower containsString:@" ir"] || [nameLower containsString:@"ir "]) score -= 90;

        bool has1280x800 = false;
        bool hasColorFourCC = false;
        for (AVCaptureDeviceFormat *fmt in dev.formats) {
            CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
            FourCharCode fcc = CMFormatDescriptionGetMediaSubType(fmt.formatDescription);
            if (fcc == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
                fcc == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ||
                fcc == kCVPixelFormatType_422YpCbCr8 ||
                fcc == kCVPixelFormatType_422YpCbCr8_yuvs ||
                fcc == kCVPixelFormatType_32BGRA ||
                fcc == 'dmb1' || fcc == 'jpeg') {
                hasColorFourCC = true;
            }
            if (dims.width == 1280 && dims.height == 800) {
                for (AVFrameRateRange *r in fmt.videoSupportedFrameRateRanges) {
                    if (r.maxFrameRate >= 25.0) {
                        has1280x800 = true;
                        break;
                    }
                }
            }
        }
        if (has1280x800) score += 40;
        if (hasColorFourCC) score += 15;
        else score -= 40;

        if (!bestDev || score > bestScore) {
            bestDev = dev;
            bestScore = score;
        }
    }
    return bestDev;
}

- (BOOL)startExternalUsbLockedOnSessionQueue:(uint64_t)generation {
    if (_sessionGeneration.load() != generation) {
        return NO;
    }

    if (!isIos17OrNewer()) {
        [self setStatusSummaryText:@"NEEDS iPadOS 17+"];
        return NO;
    }

    AVCaptureDevice *device = [self discoverBestExternalUsbCamera];
    if (!device) {
        _waitingForExternalCamera = YES;
        _waitingGeneration = generation;
        _activeMode = AVCameraAcquisitionModeExternalUsbUvc;
        _runningAtomic.store(false);
        {
            std::lock_guard<std::mutex> lock(_cbMutex);
            _connectedExternalCamNameValue = @"";
            _statusSummaryValue = @"NO USB 336L CAM";
        }
        return NO;
    }

    _waitingForExternalCamera = NO;
    _videoDevice = device;
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        _connectedExternalCamNameValue = [device.localizedName copy] ?: @"USB Camera";
    }

    AVCaptureSession *session = [[AVCaptureSession alloc] init];
    [session beginConfiguration];

    NSError *err = nil;
    AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:device error:&err];
    if (!input || ![session canAddInput:input]) {
        [session commitConfiguration];
        [self setStatusSummaryText:@"USB CAM INPUT ERR"];
        return NO;
    }
    [session addInput:input];

    // Prefer Orbbec Gemini 336L production RGB stream: 1280x800 @ 30fps (config/camera_profiles/production.yaml),
    // otherwise pick the closest color UVC format <= 1920x1200 supporting >= 24fps.
    AVCaptureDeviceFormat *bestFmt = nil;
    int bestFmtScore = -10000;
    for (AVCaptureDeviceFormat *fmt in device.formats) {
        CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
        if (dims.width < 640 || dims.width > 1920 || dims.height < 360 || dims.height > 1200) continue;
        double maxFps = 0.0;
        for (AVFrameRateRange *r in fmt.videoSupportedFrameRateRanges) {
            if (r.maxFrameRate > maxFps) maxFps = r.maxFrameRate;
        }
        if (maxFps < 15.0) continue;

        int score = 0;
        if (dims.width == 1280 && dims.height == 800) score += 200;
        else if (dims.width == 1280 && dims.height == 720) score += 120;
        else if (dims.width == 1920 && dims.height == 1080) score += 90;
        else if (dims.width == 848 && dims.height == 480) score += 60;
        if (maxFps >= 29.0) score += 50;
        if (!bestFmt || score > bestFmtScore) {
            bestFmt = fmt;
            bestFmtScore = score;
        }
    }

    if (bestFmt && [session canSetSessionPreset:AVCaptureSessionPresetInputPriority]) {
        session.sessionPreset = AVCaptureSessionPresetInputPriority;
        NSError *lockErr = nil;
        if ([device lockForConfiguration:&lockErr]) {
            device.activeFormat = bestFmt;
            for (AVFrameRateRange *r in bestFmt.videoSupportedFrameRateRanges) {
                if (r.maxFrameRate >= 29.5 && r.minFrameRate <= 30.5) {
                    device.activeVideoMinFrameDuration = CMTimeMake(1, 30);
                    device.activeVideoMaxFrameDuration = CMTimeMake(1, 30);
                    break;
                }
            }
            if ([device isExposureModeSupported:AVCaptureExposureModeContinuousAutoExposure]) {
                device.exposureMode = AVCaptureExposureModeContinuousAutoExposure;
            }
            // VIO low-motion-blur shutter ceiling (<= 1/120s = 8.3ms, Luxonis/SpectacularAI best practice)
            if (@available(iOS 12.0, *)) {
                CMTime maxExp = CMTimeMake(1, 120);
                if (device.activeFormat &&
                    CMTIME_COMPARE_INLINE(maxExp, >=, device.activeFormat.minExposureDuration) &&
                    CMTIME_COMPARE_INLINE(maxExp, <=, device.activeFormat.maxExposureDuration)) {
                    device.activeMaxExposureDuration = maxExp;
                }
            }
            [device unlockForConfiguration];
        }
    } else if ([session canSetSessionPreset:AVCaptureSessionPreset1280x720]) {
        session.sessionPreset = AVCaptureSessionPreset1280x720;
    }

    AVCaptureVideoDataOutput *output = [[AVCaptureVideoDataOutput alloc] init];
    output.alwaysDiscardsLateVideoFrames = YES;
    output.videoSettings = @{
        (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA)
    };
    [output setSampleBufferDelegate:self queue:_captureQueue];

    if ([session canAddOutput:output]) {
        [session addOutput:output];
    } else {
        [session commitConfiguration];
        [self setStatusSummaryText:@"USB CAM OUT ERR"];
        return NO;
    }

    [session commitConfiguration];
    [session startRunning];

    _avSession = session;
    _activeMode = AVCameraAcquisitionModeExternalUsbUvc;
    _runningAtomic.store(session.isRunning ? true : false);
    [self setStatusSummaryText:(session.isRunning ? @"USB 336L LIVE" : @"USB CAM STARTING")];
    return session.isRunning ? YES : NO;
}

- (BOOL)startAvFoundationLockedOnSessionQueue:(uint64_t)generation {
    if (_sessionGeneration.load() != generation) {
        return NO;
    }

    AVCaptureDevice *device = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                                 mediaType:AVMediaTypeVideo
                                                                  position:AVCaptureDevicePositionBack];
    if (!device) {
        device = [AVCaptureDevice defaultDeviceWithMediaType:AVMediaTypeVideo];
    }
    if (!device) {
        [self setStatusSummaryText:@"NO CAMERA"];
        return NO;
    }
    _videoDevice = device;

    AVCaptureSession *session = [[AVCaptureSession alloc] init];
    [session beginConfiguration];

    NSError *err = nil;
    AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:device error:&err];
    if (!input || ![session canAddInput:input]) {
        [session commitConfiguration];
        [self setStatusSummaryText:@"CAM INPUT ERR"];
        return NO;
    }
    [session addInput:input];

    // Prefer crisp 4:3 wide-FOV 30fps format (1920x1440 or 1440x1080 -> 2x downsampled 960x720/720x540)
    // to maximize vertical RGB coverage on floors & ceilings; fall back cleanly to 1920x1080.
    AVCaptureDeviceFormat *best4x3Format = nil;
    for (AVCaptureDeviceFormat *fmt in device.formats) {
        CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
        const bool isTarget4x3 = ((dims.width == 1920 && dims.height == 1440) ||
                                  (dims.width == 1440 && dims.height == 1080));
        if (!isTarget4x3) continue;
        bool supports30 = false;
        for (AVFrameRateRange *r in fmt.videoSupportedFrameRateRanges) {
            if (r.maxFrameRate >= 29.5 && r.minFrameRate <= 30.5) {
                supports30 = true;
                break;
            }
        }
        if (!supports30) continue;
        if (!best4x3Format ||
            CMVideoFormatDescriptionGetDimensions(fmt.formatDescription).width >
            CMVideoFormatDescriptionGetDimensions(best4x3Format.formatDescription).width) {
            best4x3Format = fmt;
        }
    }

    BOOL applied4x3 = NO;
    if (best4x3Format && [session canSetSessionPreset:AVCaptureSessionPresetInputPriority]) {
        session.sessionPreset = AVCaptureSessionPresetInputPriority;
        NSError *lockErr = nil;
        if ([device lockForConfiguration:&lockErr]) {
            device.activeFormat = best4x3Format;
            device.activeVideoMinFrameDuration = CMTimeMake(1, 30);
            device.activeVideoMaxFrameDuration = CMTimeMake(1, 30);
            if ([device isFocusModeSupported:AVCaptureFocusModeContinuousAutoFocus]) {
                device.focusMode = AVCaptureFocusModeContinuousAutoFocus;
            }
            if ([device isExposureModeSupported:AVCaptureExposureModeContinuousAutoExposure]) {
                device.exposureMode = AVCaptureExposureModeContinuousAutoExposure;
            }
            // VIO low-motion-blur shutter ceiling (<= 1/120s = 8.3ms, Luxonis/SpectacularAI best practice)
            if (@available(iOS 12.0, *)) {
                CMTime maxExp = CMTimeMake(1, 120);
                if (device.activeFormat &&
                    CMTIME_COMPARE_INLINE(maxExp, >=, device.activeFormat.minExposureDuration) &&
                    CMTIME_COMPARE_INLINE(maxExp, <=, device.activeFormat.maxExposureDuration)) {
                    device.activeMaxExposureDuration = maxExp;
                }
            }
            [device unlockForConfiguration];
            applied4x3 = YES;
        }
    }
    if (!applied4x3) {
        if ([session canSetSessionPreset:AVCaptureSessionPreset1920x1080]) {
            session.sessionPreset = AVCaptureSessionPreset1920x1080;
        } else if ([session canSetSessionPreset:AVCaptureSessionPreset1280x720]) {
            session.sessionPreset = AVCaptureSessionPreset1280x720;
        }
        NSError *lockErr = nil;
        if ([device lockForConfiguration:&lockErr]) {
            if ([device isFocusModeSupported:AVCaptureFocusModeContinuousAutoFocus]) {
                device.focusMode = AVCaptureFocusModeContinuousAutoFocus;
            }
            if ([device isExposureModeSupported:AVCaptureExposureModeContinuousAutoExposure]) {
                device.exposureMode = AVCaptureExposureModeContinuousAutoExposure;
            }
            // VIO low-motion-blur shutter ceiling (<= 1/120s = 8.3ms, Luxonis/SpectacularAI best practice)
            if (@available(iOS 12.0, *)) {
                CMTime maxExp = CMTimeMake(1, 120);
                if (device.activeFormat &&
                    CMTIME_COMPARE_INLINE(maxExp, >=, device.activeFormat.minExposureDuration) &&
                    CMTIME_COMPARE_INLINE(maxExp, <=, device.activeFormat.maxExposureDuration)) {
                    device.activeMaxExposureDuration = maxExp;
                }
            }
            [device unlockForConfiguration];
        }
    }

    AVCaptureVideoDataOutput *output = [[AVCaptureVideoDataOutput alloc] init];
    output.alwaysDiscardsLateVideoFrames = YES;
    output.videoSettings = @{
        (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA)
    };
    [output setSampleBufferDelegate:self queue:_captureQueue];

    if ([session canAddOutput:output]) {
        [session addOutput:output];
    } else {
        [session commitConfiguration];
        [self setStatusSummaryText:@"CAM OUTPUT ERR"];
        return NO;
    }

    AVCaptureConnection *conn = [output connectionWithMediaType:AVMediaTypeVideo];
    if (conn && conn.isCameraIntrinsicMatrixDeliverySupported) {
        conn.cameraIntrinsicMatrixDeliveryEnabled = YES;
    }

    [session commitConfiguration];
    [session startRunning];

    _avSession = session;
    _activeMode = AVCameraAcquisitionModeAVFoundationPure;
    _runningAtomic.store(session.isRunning ? true : false);
    [self setStatusSummaryText:(session.isRunning ? @"AVFOUNDATION LIVE" : @"CAM STARTING")];
    return session.isRunning ? YES : NO;
}

+ (BOOL)isDualFrontRearSupported {
    return [AVCaptureMultiCamSession isMultiCamSupported];
}

+ (BOOL)isNativeLidarDepthSupported {
    if (![ARWorldTrackingConfiguration isSupported]) return NO;
    return ([ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSceneDepth] ||
            [ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSmoothedSceneDepth]) ? YES : NO;
}

- (void)setSecondaryFrameCallback:(std::function<void(const avscan::core::RgbFrame &)>)secondaryCallback {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _onSecondaryFrame = std::move(secondaryCallback);
}

- (void)setDepthCallback:(std::function<void(const avscan::sensors::DepthFrame &)>)depthCallback {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _onDepth = std::move(depthCallback);
}

- (void)setArkitVioCallback:(std::function<void(double, const avscan::math::SE3d &, bool, const std::vector<avscan::core::LidarPointXYZIRT> &)>)vioCallback {
    std::lock_guard<std::mutex> lock(_cbMutex);
    _onArkitVio = std::move(vioCallback);
}

- (AVCaptureDeviceFormat *)selectMultiCamFormatForDevice:(AVCaptureDevice *)dev maxWidth:(int)maxW {
    AVCaptureDeviceFormat *bestFmt = nil;
    int bestWidth = 0;
    for (AVCaptureDeviceFormat *fmt in dev.formats) {
        if (!fmt.isMultiCamSupported) continue;
        CMVideoDimensions d = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
        if (d.width <= 0 || d.height <= 0 || d.width > maxW) continue;
        BOOL has30 = NO;
        for (AVFrameRateRange *r in fmt.videoSupportedFrameRateRanges) {
            if (r.maxFrameRate >= 29.0) { has30 = YES; break; }
        }
        if (!has30) continue;
        if (!bestFmt || d.width > bestWidth) {
            bestFmt = fmt;
            bestWidth = d.width;
        }
    }
    return bestFmt;
}

- (BOOL)startBuiltInFrontLockedOnSessionQueue:(uint64_t)generation {
    if (_sessionGeneration.load() != generation) return NO;
    AVCaptureDevice *frontDev = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                                   mediaType:AVMediaTypeVideo
                                                                    position:AVCaptureDevicePositionFront];
    if (!frontDev) {
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    AVCaptureSession *session = [[AVCaptureSession alloc] init];
    [session beginConfiguration];
    if ([session canSetSessionPreset:AVCaptureSessionPreset1280x720]) {
        session.sessionPreset = AVCaptureSessionPreset1280x720;
    } else if ([session canSetSessionPreset:AVCaptureSessionPresetHigh]) {
        session.sessionPreset = AVCaptureSessionPresetHigh;
    }
    NSError *err = nil;
    AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:frontDev error:&err];
    if (!input || ![session canAddInput:input]) {
        [session commitConfiguration];
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    [session addInput:input];

    AVCaptureVideoDataOutput *output = [[AVCaptureVideoDataOutput alloc] init];
    output.alwaysDiscardsLateVideoFrames = YES;
    output.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
    [output setSampleBufferDelegate:self queue:_captureQueue];
    if (![session canAddOutput:output]) {
        [session commitConfiguration];
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    [session addOutput:output];
    AVCaptureConnection *conn = [output connectionWithMediaType:AVMediaTypeVideo];
    if (conn && conn.isCameraIntrinsicMatrixDeliverySupported) {
        conn.cameraIntrinsicMatrixDeliveryEnabled = YES;
    }
    [session commitConfiguration];
    [session startRunning];

    _avSession = session;
    _videoDevice = frontDev;
    _secondaryOutput = nil;
    _activeMode = AVCameraAcquisitionModeBuiltInFront;
    _runningAtomic.store(session.isRunning ? true : false);
    [self setStatusSummaryText:(session.isRunning ? @"FRONT CAM LIVE" : @"FRONT CAM STARTING")];
    return session.isRunning ? YES : NO;
}

- (BOOL)startDualFrontRearLockedOnSessionQueue:(uint64_t)generation {
    if (![AVCaptureMultiCamSession isMultiCamSupported]) {
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    AVCaptureDevice *backDev = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                                  mediaType:AVMediaTypeVideo
                                                                   position:AVCaptureDevicePositionBack];
    AVCaptureDevice *frontDev = [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                                   mediaType:AVMediaTypeVideo
                                                                    position:AVCaptureDevicePositionFront];
    if (!backDev || !frontDev) {
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }

    AVCaptureMultiCamSession *mcSession = [[AVCaptureMultiCamSession alloc] init];
    [mcSession beginConfiguration];

    NSError *err1 = nil, *err2 = nil;
    AVCaptureDeviceInput *backIn = [AVCaptureDeviceInput deviceInputWithDevice:backDev error:&err1];
    AVCaptureDeviceInput *frontIn = [AVCaptureDeviceInput deviceInputWithDevice:frontDev error:&err2];
    if (!backIn || !frontIn || ![mcSession canAddInput:backIn] || ![mcSession canAddInput:frontIn]) {
        [mcSession commitConfiguration];
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    [mcSession addInputWithNoConnections:backIn];
    [mcSession addInputWithNoConnections:frontIn];

    // Pick explicit MultiCam-supported formats (<=1280px wide, 30fps) so hardwareCost stays <= 1.0 on all iPads/iPhones
    AVCaptureDeviceFormat *backFmt = [self selectMultiCamFormatForDevice:backDev maxWidth:1280]
                                  ?: [self selectMultiCamFormatForDevice:backDev maxWidth:1920];
    AVCaptureDeviceFormat *frontFmt = [self selectMultiCamFormatForDevice:frontDev maxWidth:1280]
                                   ?: [self selectMultiCamFormatForDevice:frontDev maxWidth:1920];
    if (backFmt && [backDev lockForConfiguration:nil]) {
        backDev.activeFormat = backFmt;
        backDev.activeVideoMinFrameDuration = CMTimeMake(1, 30);
        [backDev unlockForConfiguration];
    }
    if (frontFmt && [frontDev lockForConfiguration:nil]) {
        frontDev.activeFormat = frontFmt;
        frontDev.activeVideoMinFrameDuration = CMTimeMake(1, 30);
        [frontDev unlockForConfiguration];
    }

    AVCaptureVideoDataOutput *backOut = [[AVCaptureVideoDataOutput alloc] init];
    backOut.alwaysDiscardsLateVideoFrames = YES;
    backOut.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
    [backOut setSampleBufferDelegate:self queue:_captureQueue];

    AVCaptureVideoDataOutput *frontOut = [[AVCaptureVideoDataOutput alloc] init];
    frontOut.alwaysDiscardsLateVideoFrames = YES;
    frontOut.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
    [frontOut setSampleBufferDelegate:self queue:_captureQueue];

    if (![mcSession canAddOutput:backOut] || ![mcSession canAddOutput:frontOut]) {
        [mcSession commitConfiguration];
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    [mcSession addOutputWithNoConnections:backOut];
    [mcSession addOutputWithNoConnections:frontOut];

    AVCaptureInputPort *backPort = [backIn portsWithMediaType:AVMediaTypeVideo sourceDeviceType:backDev.deviceType sourceDevicePosition:AVCaptureDevicePositionBack].firstObject;
    AVCaptureInputPort *frontPort = [frontIn portsWithMediaType:AVMediaTypeVideo sourceDeviceType:frontDev.deviceType sourceDevicePosition:AVCaptureDevicePositionFront].firstObject;
    if (backPort) {
        AVCaptureConnection *c1 = [AVCaptureConnection connectionWithInputPorts:@[backPort] output:backOut];
        if ([mcSession canAddConnection:c1]) {
            [mcSession addConnection:c1];
            if (c1.isCameraIntrinsicMatrixDeliverySupported) c1.cameraIntrinsicMatrixDeliveryEnabled = YES;
        }
    }
    if (frontPort) {
        AVCaptureConnection *c2 = [AVCaptureConnection connectionWithInputPorts:@[frontPort] output:frontOut];
        if ([mcSession canAddConnection:c2]) {
            [mcSession addConnection:c2];
            if (c2.isCameraIntrinsicMatrixDeliverySupported) c2.cameraIntrinsicMatrixDeliveryEnabled = YES;
        }
    }

    // If hardware cost still exceeds 1.0, step down to 640p MultiCam format so session never silently fails
    if (mcSession.hardwareCost > 1.0f || mcSession.systemPressureCost > 1.0f) {
        AVCaptureDeviceFormat *bLow = [self selectMultiCamFormatForDevice:backDev maxWidth:640];
        AVCaptureDeviceFormat *fLow = [self selectMultiCamFormatForDevice:frontDev maxWidth:640];
        if (bLow && [backDev lockForConfiguration:nil]) {
            backDev.activeFormat = bLow;
            backDev.activeVideoMinFrameDuration = CMTimeMake(1, 24);
            [backDev unlockForConfiguration];
        }
        if (fLow && [frontDev lockForConfiguration:nil]) {
            frontDev.activeFormat = fLow;
            frontDev.activeVideoMinFrameDuration = CMTimeMake(1, 24);
            [frontDev unlockForConfiguration];
        }
    }

    [mcSession commitConfiguration];
    [mcSession startRunning];

    if (!mcSession.isRunning) {
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }

    _avSession = mcSession;
    _videoDevice = backDev;
    _secondaryOutput = frontOut;
    _activeMode = AVCameraAcquisitionModeDualFrontRear;
    _runningAtomic.store(true);
    [self setStatusSummaryText:@"DUAL FRONT+REAR LIVE"];
    return YES;
}

- (void)startCaptureInternalMode:(AVCameraAcquisitionMode)mode generation:(uint64_t)generation {
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != generation) return;

        [strongSelf stopCaptureLockedOnSessionQueue];
        if (strongSelf->_sessionGeneration.load() != generation) return;

        if (mode == AVCameraAcquisitionModeExternalUsbUvc) {
            [strongSelf startExternalUsbLockedOnSessionQueue:generation];
            return;
        }

        if (mode == AVCameraAcquisitionModeDualFrontRear) {
            [strongSelf startDualFrontRearLockedOnSessionQueue:generation];
            return;
        }

        if (mode == AVCameraAcquisitionModeBuiltInFront) {
            [strongSelf startBuiltInFrontLockedOnSessionQueue:generation];
            return;
        }

        if (mode == AVCameraAcquisitionModeARKitSession) {
            if (![ARWorldTrackingConfiguration isSupported]) {
                [strongSelf startAvFoundationLockedOnSessionQueue:generation];
                return;
            }
            ARSession *ar = [[ARSession alloc] init];
            ar.delegate = strongSelf;
            ar.delegateQueue = strongSelf->_captureQueue;
            ARWorldTrackingConfiguration *config = [[ARWorldTrackingConfiguration alloc] init];
            config.worldAlignment = ARWorldAlignmentGravity;
            config.planeDetection = ARPlaneDetectionHorizontal | ARPlaneDetectionVertical;
            BOOL hasNativeDepth = NO;
            if ([ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSmoothedSceneDepth]) {
                config.frameSemantics = ARFrameSemanticSmoothedSceneDepth;
                hasNativeDepth = YES;
            } else if ([ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSceneDepth]) {
                config.frameSemantics = ARFrameSemanticSceneDepth;
                hasNativeDepth = YES;
            }
            [ar runWithConfiguration:config options:ARSessionRunOptionResetTracking];

            strongSelf->_arSession = ar;
            strongSelf->_activeMode = AVCameraAcquisitionModeARKitSession;
            strongSelf->_runningAtomic.store(true);
            [strongSelf setStatusSummaryText:(hasNativeDepth ? @"ARKIT + LIDAR DEPTH" : @"ARKIT VIO LIVE")];
            return;
        }

        [strongSelf startAvFoundationLockedOnSessionQueue:generation];
    });
}

- (AVCaptureDevice *)findCaptureDeviceForName:(NSString *)name {
    if ([name isEqualToString:@"Built-in Rear"]) {
        return [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                  mediaType:AVMediaTypeVideo
                                                   position:AVCaptureDevicePositionBack];
    }
    if ([name isEqualToString:@"Built-in Front"]) {
        return [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInWideAngleCamera
                                                  mediaType:AVMediaTypeVideo
                                                   position:AVCaptureDevicePositionFront];
    }
    if ([name isEqualToString:@"Built-in Ultra-Wide"]) {
        return [AVCaptureDevice defaultDeviceWithDeviceType:AVCaptureDeviceTypeBuiltInUltraWideCamera
                                                  mediaType:AVMediaTypeVideo
                                                   position:AVCaptureDevicePositionBack];
    }
    NSArray<AVCaptureDevice *> *extDevs = [self allExternalUsbDevices];
    for (AVCaptureDevice *dev in extDevs) {
        if ([dev.localizedName isEqualToString:name]) return dev;
    }
    NSString *lower = [name lowercaseString];
    for (AVCaptureDevice *dev in extDevs) {
        NSString *devLo = [(dev.localizedName ?: @"") lowercaseString];
        if ([devLo containsString:lower] || (devLo.length > 0 && [lower containsString:devLo])) return dev;
    }
    if (extDevs.count > 0) return [self discoverBestExternalUsbCamera];
    return nil;
}

- (AVCaptureSession *)buildSingleExternalSessionLockedForName:(NSString *)extName {
    AVCaptureDevice *extDev = [self findCaptureDeviceForName:extName];
    if (!extDev) return nil;
    AVCaptureSession *sess = [[AVCaptureSession alloc] init];
    [sess beginConfiguration];
    NSError *err = nil;
    AVCaptureDeviceInput *extIn = [AVCaptureDeviceInput deviceInputWithDevice:extDev error:&err];
    AVCaptureVideoDataOutput *extOut = [[AVCaptureVideoDataOutput alloc] init];
    extOut.alwaysDiscardsLateVideoFrames = YES;
    extOut.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
    [extOut setSampleBufferDelegate:self queue:_captureQueue];
    if (!extIn || ![sess canAddInput:extIn] || ![sess canAddOutput:extOut]) {
        [sess commitConfiguration];
        return nil;
    }
    [sess addInput:extIn];
    [sess addOutput:extOut];
    // Prefer crisp 1280x800 / 1280x720 / 640x480 color format
    AVCaptureDeviceFormat *bestUsb = nil;
    int bestScore = -1000;
    for (AVCaptureDeviceFormat *fmt in extDev.formats) {
        CMVideoDimensions d = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
        if (d.width <= 0 || d.height <= 0 || d.width > 1280) continue;
        int sc = (d.width == 1280 && d.height == 800) ? 100 : ((d.width == 1280) ? 80 : ((d.width == 640) ? 60 : 20));
        if (sc > bestScore) { bestScore = sc; bestUsb = fmt; }
    }
    if (bestUsb && [extDev lockForConfiguration:nil]) {
        extDev.activeFormat = bestUsb;
        [extDev unlockForConfiguration];
    }
    [sess commitConfiguration];
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        _outputToCamName[(__bridge const void *)extOut] = extName.UTF8String;
        _connectedExternalCamNameValue = [extName copy];
    }
    _videoDevice = extDev;
    return sess;
}

- (AVCaptureSession *)buildBuiltInGroupSessionLockedForNames:(NSArray<NSString *> *)builtInNames {
    if (builtInNames.count == 0) return nil;
    if (builtInNames.count == 1 || ![AVCaptureMultiCamSession isMultiCamSupported]) {
        NSString *nm = builtInNames.firstObject;
        AVCaptureDevice *dev = [self findCaptureDeviceForName:nm];
        if (!dev) return nil;
        AVCaptureSession *sess = [[AVCaptureSession alloc] init];
        [sess beginConfiguration];
        if ([sess canSetSessionPreset:AVCaptureSessionPreset1280x720]) sess.sessionPreset = AVCaptureSessionPreset1280x720;
        AVCaptureDeviceInput *inp = [AVCaptureDeviceInput deviceInputWithDevice:dev error:nil];
        AVCaptureVideoDataOutput *out = [[AVCaptureVideoDataOutput alloc] init];
        out.alwaysDiscardsLateVideoFrames = YES;
        out.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
        [out setSampleBufferDelegate:self queue:_captureQueue];
        if (!inp || ![sess canAddInput:inp] || ![sess canAddOutput:out]) {
            [sess commitConfiguration];
            return nil;
        }
        [sess addInput:inp];
        [sess addOutput:out];
        AVCaptureConnection *conn = [out connectionWithMediaType:AVMediaTypeVideo];
        if (conn && conn.isCameraIntrinsicMatrixDeliverySupported) conn.cameraIntrinsicMatrixDeliveryEnabled = YES;
        [sess commitConfiguration];
        {
            std::lock_guard<std::mutex> lock(_cbMutex);
            _outputToCamName[(__bridge const void *)out] = nm.UTF8String;
        }
        _videoDevice = dev;
        return sess;
    }

    AVCaptureMultiCamSession *mc = [[AVCaptureMultiCamSession alloc] init];
    [mc beginConfiguration];
    int added = 0;
    for (NSString *nm in builtInNames) {
        AVCaptureDevice *dev = [self findCaptureDeviceForName:nm];
        if (!dev) continue;
        AVCaptureDeviceInput *inp = [AVCaptureDeviceInput deviceInputWithDevice:dev error:nil];
        if (!inp || ![mc canAddInput:inp]) continue;
        [mc addInputWithNoConnections:inp];
        AVCaptureDeviceFormat *fmt = [self selectMultiCamFormatForDevice:dev maxWidth:1280]
                                  ?: [self selectMultiCamFormatForDevice:dev maxWidth:640];
        if (fmt && [dev lockForConfiguration:nil]) {
            dev.activeFormat = fmt;
            dev.activeVideoMinFrameDuration = CMTimeMake(1, 24);
            [dev unlockForConfiguration];
        }
        AVCaptureVideoDataOutput *out = [[AVCaptureVideoDataOutput alloc] init];
        out.alwaysDiscardsLateVideoFrames = YES;
        out.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
        [out setSampleBufferDelegate:self queue:_captureQueue];
        if (![mc canAddOutput:out]) continue;
        [mc addOutputWithNoConnections:out];
        AVCaptureInputPort *port = nil;
        for (AVCaptureInputPort *p in inp.ports) {
            if ([p.mediaType isEqualToString:AVMediaTypeVideo]) { port = p; break; }
        }
        if (port) {
            AVCaptureConnection *conn = [AVCaptureConnection connectionWithInputPorts:@[port] output:out];
            if ([mc canAddConnection:conn]) {
                [mc addConnection:conn];
                if (conn.isCameraIntrinsicMatrixDeliverySupported) conn.cameraIntrinsicMatrixDeliveryEnabled = YES;
                {
                    std::lock_guard<std::mutex> lock(_cbMutex);
                    _outputToCamName[(__bridge const void *)out] = nm.UTF8String;
                }
                if (added == 0) _videoDevice = dev;
                added++;
            }
        }
    }
    [mc commitConfiguration];
    return (added > 0) ? mc : nil;
}

- (void)startTimeSharedRelayLockedOnSessionQueue:(uint64_t)generation
                                    builtInNames:(NSArray<NSString *> *)builtInNames
                                         extName:(NSString *)extName {
    if (_sessionGeneration.load() != generation) return;
    _timeShareBuiltInNames = [builtInNames copy];
    _timeShareExtName = [extName copy];
    _timeShareShowingExt = NO; // Built-in is already running in _avSession

    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _sessionQueue);
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2.0 * NSEC_PER_SEC)),
                              (uint64_t)(2.0 * NSEC_PER_SEC),
                              (uint64_t)(0.1 * NSEC_PER_SEC));
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        CameraCaptureManager *s = weakSelf;
        if (!s || s->_sessionGeneration.load() != generation || !s->_runningAtomic.load()) return;
        // Stop current single session cleanly BEFORE starting the alternate session so iPadOS never kills either!
        if (s->_avSession) {
            if (s->_avSession.isRunning) [s->_avSession stopRunning];
            s->_avSession = nil;
        }
        {
            std::lock_guard<std::mutex> lock(s->_cbMutex);
            s->_outputToCamName.clear();
        }
        s->_timeShareShowingExt = !s->_timeShareShowingExt;
        AVCaptureSession *nextSess = s->_timeShareShowingExt
            ? [s buildSingleExternalSessionLockedForName:s->_timeShareExtName]
            : [s buildBuiltInGroupSessionLockedForNames:s->_timeShareBuiltInNames];
        if (nextSess) {
            [nextSess startRunning];
            if (nextSess.isRunning) {
                s->_avSession = nextSess;
                [s setStatusSummaryText:(s->_timeShareShowingExt
                    ? @"MULTI-CAM RELAY (USB-C + iOS)"
                    : @"MULTI-CAM RELAY (iOS + USB-C)")];
            }
        }
    });
    _timeShareTimer = timer;
    dispatch_resume(timer);
    [self setStatusSummaryText:@"MULTI-CAM RELAY (iOS + USB-C)"];
}

- (BOOL)startMultiAnyCamerasLockedOnSessionQueue:(NSArray<NSString *> *)cameraNames
                                enableArkitDepth:(BOOL)enableDepth
                               enableArkitPlanes:(BOOL)enablePlanes
                                      generation:(uint64_t)generation {
    if (_sessionGeneration.load() != generation) return NO;
    if (cameraNames.count == 0) {
        [self setStatusSummaryText:@"NO CAMERAS SELECTED"];
        return NO;
    }

    // Single camera fast paths
    if (cameraNames.count == 1) {
        NSString *only = cameraNames.firstObject;
        if ([only isEqualToString:@"Built-in Rear"]) {
            if (enableDepth && [ARWorldTrackingConfiguration isSupported]) {
                ARSession *ar = [[ARSession alloc] init];
                ar.delegate = self;
                ar.delegateQueue = _captureQueue;
                ARWorldTrackingConfiguration *config = [[ARWorldTrackingConfiguration alloc] init];
                config.worldAlignment = ARWorldAlignmentGravity;
                config.planeDetection = enablePlanes
                    ? (ARPlaneDetectionHorizontal | ARPlaneDetectionVertical)
                    : ARPlaneDetectionNone;
                BOOL hasNativeDepth = NO;
                if (enablePlanes) {
                    if ([ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSmoothedSceneDepth]) {
                        config.frameSemantics = ARFrameSemanticSmoothedSceneDepth;
                        hasNativeDepth = YES;
                    } else if ([ARWorldTrackingConfiguration supportsFrameSemantics:ARFrameSemanticSceneDepth]) {
                        config.frameSemantics = ARFrameSemanticSceneDepth;
                        hasNativeDepth = YES;
                    }
                }
                _arPlanesEnabled = enablePlanes;
                [ar runWithConfiguration:config options:ARSessionRunOptionResetTracking];
                _arSession = ar;
                _activeMode = AVCameraAcquisitionModeARKitSession;
                _runningAtomic.store(true);
                [self setStatusSummaryText:(hasNativeDepth
                                                ? @"ARKIT + LIDAR DEPTH"
                                                : (enablePlanes ? @"ARKIT VIO LIVE" : @"ARKIT RGB + POSE"))];
                return YES;
            }
            return [self startAvFoundationLockedOnSessionQueue:generation];
        }
        if ([only isEqualToString:@"Built-in Front"]) {
            return [self startBuiltInFrontLockedOnSessionQueue:generation];
        }
        // Single external USB-C camera (e.g. Orbbec Gemini 336L) or Ultra-Wide
        AVCaptureDevice *dev = [self findCaptureDeviceForName:only];
        if (!dev) {
            [self setStatusSummaryText:[NSString stringWithFormat:@"WAIT: %@", only]];
            return NO;
        }
        BOOL isExt = ![only hasPrefix:@"Built-in"];
        if (isExt) {
            {
                std::lock_guard<std::mutex> lock(_cbMutex);
                _preferredExternalCamName = [only copy];
            }
            return [self startExternalUsbLockedOnSessionQueue:generation];
        }
        AVCaptureSession *sess = [[AVCaptureSession alloc] init];
        [sess beginConfiguration];
        if ([sess canSetSessionPreset:AVCaptureSessionPreset1280x720]) sess.sessionPreset = AVCaptureSessionPreset1280x720;
        AVCaptureDeviceInput *inp = [AVCaptureDeviceInput deviceInputWithDevice:dev error:nil];
        AVCaptureVideoDataOutput *out = [[AVCaptureVideoDataOutput alloc] init];
        out.alwaysDiscardsLateVideoFrames = YES;
        out.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
        [out setSampleBufferDelegate:self queue:_captureQueue];
        if (!inp || ![sess canAddInput:inp] || ![sess canAddOutput:out]) {
            [sess commitConfiguration];
            return NO;
        }
        [sess addInput:inp];
        [sess addOutput:out];
        [sess commitConfiguration];
        {
            std::lock_guard<std::mutex> lock(_cbMutex);
            _outputToCamName[(__bridge const void *)out] = only.UTF8String;
        }
        [sess startRunning];
        _avSession = sess;
        _videoDevice = dev;
        _activeMode = AVCameraAcquisitionModeAVFoundationPure;
        _runningAtomic.store(sess.isRunning ? true : false);
        [self setStatusSummaryText:[NSString stringWithFormat:@"%@ LIVE", only]];
        return sess.isRunning ? YES : NO;
    }

    // Multi-camera simultaneous mode (2+ cameras: e.g. Built-in Rear + Orbbec 336L, or Front + Rear + 336L!)
    NSMutableArray<NSString *> *externalOverflow = [NSMutableArray array];
    NSMutableArray<NSString *> *builtInRequested = [NSMutableArray array];
    NSMutableArray<NSString *> *activeNames = [NSMutableArray array];
    for (NSString *cn in cameraNames) {
        if ([cn hasPrefix:@"Built-in"]) [builtInRequested addObject:cn];
    }

    if ([AVCaptureMultiCamSession isMultiCamSupported]) {
        AVCaptureMultiCamSession *mcSession = [[AVCaptureMultiCamSession alloc] init];
        [mcSession beginConfiguration];

        int addedCount = 0;
        for (NSString *camName in cameraNames) {
            AVCaptureDevice *dev = [self findCaptureDeviceForName:camName];
            if (!dev) continue;
            BOOL isExt = ![camName hasPrefix:@"Built-in"];

            NSError *err = nil;
            AVCaptureDeviceInput *inp = [AVCaptureDeviceInput deviceInputWithDevice:dev error:&err];
            if (!inp || ![mcSession canAddInput:inp]) {
                if (isExt) [externalOverflow addObject:camName];
                continue;
            }
            [mcSession addInputWithNoConnections:inp];

            if (!isExt) {
                AVCaptureDeviceFormat *fmt = [self selectMultiCamFormatForDevice:dev maxWidth:1280]
                                          ?: [self selectMultiCamFormatForDevice:dev maxWidth:1920];
                if (fmt && [dev lockForConfiguration:nil]) {
                    dev.activeFormat = fmt;
                    dev.activeVideoMinFrameDuration = CMTimeMake(1, 24);
                    [dev unlockForConfiguration];
                }
                if (@available(iOS 13.0, *)) {
                    inp.videoMinFrameDurationOverride = CMTimeMake(1, 24);
                }
            } else {
                // Prefer MultiCam-supported USB format first, then crisp 640x480 / 1280x720 / 1280x800 color format
                AVCaptureDeviceFormat *bestUsb = [self selectMultiCamFormatForDevice:dev maxWidth:1280];
                if (!bestUsb) {
                    int bestScore = -1000;
                    for (AVCaptureDeviceFormat *fmt in dev.formats) {
                        CMVideoDimensions d = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
                        if (d.width <= 0 || d.height <= 0 || d.width > 1280) continue;
                        int sc = (d.width == 640 && d.height == 480) ? 90 : ((d.width == 1280 && d.height == 720) ? 80 : ((d.width == 1280 && d.height == 800) ? 75 : 20));
                        if (sc > bestScore) { bestScore = sc; bestUsb = fmt; }
                    }
                }
                if (bestUsb && [dev lockForConfiguration:nil]) {
                    dev.activeFormat = bestUsb;
                    [dev unlockForConfiguration];
                }
                if (@available(iOS 13.0, *)) {
                    inp.videoMinFrameDurationOverride = CMTimeMake(1, 20);
                }
            }

            AVCaptureVideoDataOutput *out = [[AVCaptureVideoDataOutput alloc] init];
            out.alwaysDiscardsLateVideoFrames = YES;
            out.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA) };
            [out setSampleBufferDelegate:self queue:_captureQueue];
            if (![mcSession canAddOutput:out]) {
                if (isExt) [externalOverflow addObject:camName];
                continue;
            }
            [mcSession addOutputWithNoConnections:out];

            AVCaptureInputPort *port = nil;
            for (AVCaptureInputPort *p in inp.ports) {
                if ([p.mediaType isEqualToString:AVMediaTypeVideo]) { port = p; break; }
            }
            if (port) {
                AVCaptureConnection *conn = [AVCaptureConnection connectionWithInputPorts:@[port] output:out];
                if ([mcSession canAddConnection:conn]) {
                    [mcSession addConnection:conn];
                    if (conn.isCameraIntrinsicMatrixDeliverySupported) conn.cameraIntrinsicMatrixDeliveryEnabled = YES;
                    {
                        std::lock_guard<std::mutex> lock(_cbMutex);
                        _outputToCamName[(__bridge const void *)out] = camName.UTF8String;
                        if (isExt) _connectedExternalCamNameValue = [camName copy];
                    }
                    if (addedCount == 0) _videoDevice = dev;
                    if (addedCount == 1) _secondaryOutput = out;
                    addedCount++;
                    [activeNames addObject:camName];
                } else if (isExt) {
                    [externalOverflow addObject:camName];
                }
            }
        }

        // Step down ALL MultiCam inputs to 640p @ 15fps if hardwareCost > 1.0 so simultaneous streams stay live
        if (mcSession.hardwareCost > 1.0f || mcSession.systemPressureCost > 1.0f) {
            for (AVCaptureInput *ci in mcSession.inputs) {
                if ([ci isKindOfClass:[AVCaptureDeviceInput class]]) {
                    AVCaptureDeviceInput *di = (AVCaptureDeviceInput *)ci;
                    AVCaptureDevice *d = di.device;
                    AVCaptureDeviceFormat *low = [self selectMultiCamFormatForDevice:d maxWidth:640];
                    if (low && [d lockForConfiguration:nil]) {
                        d.activeFormat = low;
                        d.activeVideoMinFrameDuration = CMTimeMake(1, 15);
                        [d unlockForConfiguration];
                    }
                    if (@available(iOS 13.0, *)) {
                        di.videoMinFrameDurationOverride = CMTimeMake(1, 15);
                    }
                }
            }
        }

        [mcSession commitConfiguration];
        if (addedCount > 0) {
            [mcSession startRunning];
            if (mcSession.isRunning) {
                _avSession = mcSession;
            }
        }
    } else {
        // Non-MultiCam device: open built-in first, relay external cleanly
        for (NSString *cn in cameraNames) {
            if (![cn hasPrefix:@"Built-in"]) [externalOverflow addObject:cn];
        }
        AVCaptureSession *biSess = [self buildBuiltInGroupSessionLockedForNames:builtInRequested];
        if (biSess) {
            [biSess startRunning];
            if (biSess.isRunning) {
                _avSession = biSess;
                if (builtInRequested.count > 0) [activeNames addObject:builtInRequested.firstObject];
            }
        }
    }

    // CRITICAL IPADOS COEXISTENCE FIX:
    // On iOS/iPadOS, starting a second independent AVCaptureSession while _avSession is running
    // ALWAYS interrupts and kills the built-in camera (VideoDeviceInUseByAnotherClient)!
    // If Apple's ISP rejected mixing Built-in + External inside AVCaptureMultiCamSession,
    // use clean non-overlapping Time-Shared Relay when both are active (or pure external if built-in isn't running).
    BOOL usingTimeShareRelay = NO;
    if (externalOverflow.count > 0) {
        NSString *extName = externalOverflow.firstObject;
        if (_avSession && _avSession.isRunning && builtInRequested.count > 0) {
            usingTimeShareRelay = YES;
            [activeNames addObject:extName];
        } else {
            AVCaptureSession *extSess = [self buildSingleExternalSessionLockedForName:extName];
            if (extSess) {
                [extSess startRunning];
                if (extSess.isRunning) {
                    _avSession = extSess;
                    [activeNames addObject:extName];
                }
            }
        }
    }

    const bool anyRunning = (_avSession && _avSession.isRunning);
    _activeMode = AVCameraAcquisitionModeMultiAny;
    _runningAtomic.store(anyRunning);
    if (anyRunning) {
        if (usingTimeShareRelay) {
            [self startTimeSharedRelayLockedOnSessionQueue:generation
                                              builtInNames:builtInRequested
                                                   extName:externalOverflow.firstObject];
        } else {
            [self setStatusSummaryText:[NSString stringWithFormat:@"MULTI-CAM (%lu LIVE)", (unsigned long)activeNames.count]];
        }
    } else {
        // Fallback: if external USB camera was among requested, try it directly; else rear built-in
        for (NSString *cn in cameraNames) {
            if (![cn hasPrefix:@"Built-in"]) {
                { std::lock_guard<std::mutex> lock(_cbMutex); _preferredExternalCamName = [cn copy]; }
                return [self startExternalUsbLockedOnSessionQueue:generation];
            }
        }
        return [self startAvFoundationLockedOnSessionQueue:generation];
    }
    return YES;
}

- (BOOL)startCaptureWithCameraNames:(NSArray<NSString *> *)cameraNames enableArkitDepth:(BOOL)enableDepth {
    return [self startCaptureWithCameraNames:cameraNames enableArkitDepth:enableDepth enableArkitPlanes:enableDepth];
}

- (BOOL)startCaptureWithCameraNames:(NSArray<NSString *> *)cameraNames
                   enableArkitDepth:(BOOL)enableDepth
                  enableArkitPlanes:(BOOL)enablePlanes {
    const uint64_t gen = ++_sessionGeneration;
    NSArray<NSString *> *namesCopy = [cameraNames copy] ?: @[];
    _lastRequestedCamNames = namesCopy;
    _lastRequestedEnableDepth = enableDepth;
    AVAuthorizationStatus auth = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (auth == AVAuthorizationStatusDenied || auth == AVAuthorizationStatusRestricted) {
        _authorizedAtomic.store(false);
        [self setStatusSummaryText:@"CAM DENIED"];
        return NO;
    }
    if (auth == AVAuthorizationStatusNotDetermined) {
        [self setStatusSummaryText:@"AUTH REQUEST..."];
        CameraCaptureManager * __weak weakSelf = self;
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:^(BOOL granted) {
            CameraCaptureManager *strongSelf = weakSelf;
            if (!strongSelf) return;
            strongSelf->_authorizedAtomic.store(granted ? true : false);
            if (!granted) { [strongSelf setStatusSummaryText:@"CAM DENIED"]; return; }
            dispatch_async(strongSelf->_sessionQueue, ^{
                if (strongSelf->_sessionGeneration.load() != gen) return;
                [strongSelf stopCaptureLockedOnSessionQueue];
                [strongSelf startMultiAnyCamerasLockedOnSessionQueue:namesCopy
                                                    enableArkitDepth:enableDepth
                                                   enableArkitPlanes:enablePlanes
                                                          generation:gen];
            });
        }];
        return YES;
    }
    _authorizedAtomic.store(true);
    [self setStatusSummaryText:@"STARTING CAMS..."];
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        [strongSelf stopCaptureLockedOnSessionQueue];
        if (strongSelf->_sessionGeneration.load() != gen) return;
        [strongSelf startMultiAnyCamerasLockedOnSessionQueue:namesCopy
                                            enableArkitDepth:enableDepth
                                           enableArkitPlanes:enablePlanes
                                                  generation:gen];
    });
    return YES;
}

- (BOOL)startCaptureWithMode:(AVCameraAcquisitionMode)mode {
    const uint64_t gen = ++_sessionGeneration;
    _activeMode = mode;

    AVAuthorizationStatus auth = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (auth == AVAuthorizationStatusDenied || auth == AVAuthorizationStatusRestricted) {
        _authorizedAtomic.store(false);
        [self setStatusSummaryText:@"CAM DENIED"];
        return NO;
    }

    if (auth == AVAuthorizationStatusNotDetermined) {
        [self setStatusSummaryText:@"AUTH REQUEST..."];
        CameraCaptureManager * __weak weakSelf = self;
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:^(BOOL granted) {
            CameraCaptureManager *strongSelf = weakSelf;
            if (!strongSelf) return;
            strongSelf->_authorizedAtomic.store(granted ? true : false);
            if (!granted) {
                [strongSelf setStatusSummaryText:@"CAM DENIED"];
                return;
            }
            if (strongSelf->_sessionGeneration.load() == gen) {
                [strongSelf startCaptureInternalMode:mode generation:gen];
            }
        }];
        return YES;
    }

    _authorizedAtomic.store(true);
    [self setStatusSummaryText:@"STARTING CAM..."];
    [self startCaptureInternalMode:mode generation:gen];
    return YES;
}

- (void)stopCapture {
    ++_sessionGeneration;
    _runningAtomic.store(false);
    dispatch_sync(_sessionQueue, ^{
        [self stopCaptureLockedOnSessionQueue];
    });
}

- (void)onAvSessionRuntimeError:(NSNotification *)note {
    AVCaptureSession *failed = note.object;
    if (!failed || failed != _avSession) return;
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.25 * NSEC_PER_SEC)), _sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        if (strongSelf->_avSession && !strongSelf->_avSession.isRunning) {
            [strongSelf->_avSession startRunning];
            strongSelf->_runningAtomic.store(strongSelf->_avSession.isRunning ? true : false);
        }
    });
}

- (void)onAvSessionWasInterrupted:(NSNotification *)note {
    AVCaptureSession *sess = note.object;
    if (!sess || sess != _avSession) return;
    NSNumber *reasonNum = note.userInfo[AVCaptureSessionInterruptionReasonKey];
    NSInteger reason = reasonNum ? reasonNum.integerValue : -1;
    [self setStatusSummaryText:[NSString stringWithFormat:@"CAM INTERRUPTED (%ld)", (long)reason]];
}

- (void)onAvSessionInterruptionEnded:(NSNotification *)note {
    AVCaptureSession *sess = note.object;
    if (!sess || sess != _avSession) return;
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        if (strongSelf->_avSession && !strongSelf->_avSession.isRunning) {
            [strongSelf->_avSession startRunning];
            strongSelf->_runningAtomic.store(strongSelf->_avSession.isRunning ? true : false);
        }
    });
}

- (void)onCaptureDeviceConnected:(NSNotification *)note {
    (void)note;
    if (_activeMode != AVCameraAcquisitionModeExternalUsbUvc) return;
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        if (strongSelf->_waitingForExternalCamera || !strongSelf->_runningAtomic.load()) {
            [strongSelf startExternalUsbLockedOnSessionQueue:gen];
        }
    });
}

- (void)onCaptureDeviceDisconnected:(NSNotification *)note {
    AVCaptureDevice *disconnected = note.object;
    if (_activeMode != AVCameraAcquisitionModeExternalUsbUvc) return;
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        if (!disconnected || disconnected == strongSelf->_videoDevice) {
            [strongSelf stopCaptureLockedOnSessionQueue];
            strongSelf->_waitingForExternalCamera = YES;
            strongSelf->_waitingGeneration = gen;
            [strongSelf setStatusSummaryText:@"USB 336L UNPLUGGED"];
        }
    });
}

- (avscan::core::SlamState)latestArkitDiagnosticState {
    std::lock_guard<std::mutex> lock(_cbMutex);
    return _latestArkitDiag;
}

- (void)processPixelBuffer:(CVPixelBufferRef)pixelBuffer
              timestampSec:(double)timestampSec
                intrinsics:(const avscan::core::CameraIntrinsics &)intrinsics
          exposureDuration:(double)exposureSec
                       iso:(float)isoVal {
    if (!pixelBuffer || !_runningAtomic.load()) return;

    // Normalize timestamp into CACurrentMediaTime() monotonic host domain so TimeSynchronizer
    // always aligns RGB frames cleanly with Airy LiDAR/IMU host reception timestamps.
    const double nowHost = CACurrentMediaTime();
    if (!std::isfinite(timestampSec) || std::abs(timestampSec - nowHost) > 2.0) {
        timestampSec = nowHost;
    }

    double minInterval = (_targetFrameRate > 0) ? (1.0 / static_cast<double>(_targetFrameRate)) : 0.033;
    const std::string camKey = !_currentCameraName.empty()
        ? _currentCameraName
        : (_currentBufferIsSecondary ? std::string("Built-in Front") : std::string("Built-in Rear"));
    {
        double &lastTsRef = _perCamLastTs[camKey];
        if (lastTsRef > 0.0 && (timestampSec - lastTsRef) < minInterval * 0.85) {
            return;
        }
        lastTsRef = timestampSec;
    }

    CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
    size_t width = CVPixelBufferGetWidth(pixelBuffer);
    size_t height = CVPixelBufferGetHeight(pixelBuffer);

    // Downsample 2x into crisp working RGB/SLAM resolution (~960x720 or 960x540) for sharp colorization
    const int dsFactor = (width >= 1280) ? 2 : 1;
    const double invDs = 1.0 / static_cast<double>(dsFactor);
    int dstW = static_cast<int>(width / dsFactor);
    int dstH = static_cast<int>(height / dsFactor);
    if (dstW < 64 || dstH < 64) {
        CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
        return;
    }

    avscan::core::RgbFrame frame;
    frame.frame_id = ++_frameCounter;
    frame.timestamp_sec = timestampSec;
    frame.exposure_duration_sec = exposureSec;
    frame.iso = isoVal;
    frame.intrinsics = intrinsics;
    frame.intrinsics.width = dstW;
    frame.intrinsics.height = dstH;
    frame.intrinsics.fx = intrinsics.fx * invDs;
    frame.intrinsics.fy = intrinsics.fy * invDs;
    frame.intrinsics.cx = intrinsics.cx * invDs;
    frame.intrinsics.cy = intrinsics.cy * invDs;

    frame.rgb_bytes.resize(static_cast<size_t>(dstW * dstH * 3));
    frame.gray_bytes.resize(static_cast<size_t>(dstW * dstH));

    OSType pixFmt = CVPixelBufferGetPixelFormatType(pixelBuffer);
    if (pixFmt == kCVPixelFormatType_32BGRA) {
        const uint8_t *base = reinterpret_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(pixelBuffer));
        size_t bytesPerRow = CVPixelBufferGetBytesPerRow(pixelBuffer);
        for (int y = 0; y < dstH; ++y) {
            const uint8_t *row = base + static_cast<size_t>(y * dsFactor) * bytesPerRow;
            for (int x = 0; x < dstW; ++x) {
                const uint8_t *px = row + static_cast<size_t>(x * dsFactor) * 4;
                uint8_t b = px[0], g = px[1], r = px[2];
                size_t idx = static_cast<size_t>(y * dstW + x);
                frame.rgb_bytes[idx * 3 + 0] = r;
                frame.rgb_bytes[idx * 3 + 1] = g;
                frame.rgb_bytes[idx * 3 + 2] = b;
                frame.gray_bytes[idx] = static_cast<uint8_t>((77 * r + 150 * g + 29 * b) >> 8);
            }
        }
    } else if (CVPixelBufferGetPlaneCount(pixelBuffer) >= 2) {
        // YCbCr Bi-Planar 4:2:0 (ARKit capturedImage default) -> Full-color RGB24
        const uint8_t *yPlane = reinterpret_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0));
        size_t yStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0);
        const uint8_t *uvPlane = reinterpret_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 1));
        size_t uvStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 1);
        for (int y = 0; y < dstH; ++y) {
            const int srcY = y * dsFactor;
            const uint8_t *yRow = yPlane + static_cast<size_t>(srcY) * yStride;
            const uint8_t *uvRow = uvPlane + static_cast<size_t>(srcY / 2) * uvStride;
            for (int x = 0; x < dstW; ++x) {
                const int srcX = x * dsFactor;
                const int lum = static_cast<int>(yRow[srcX]);
                const int uvIdx = (srcX / 2) * 2;
                const int cb = static_cast<int>(uvRow[uvIdx + 0]) - 128;
                const int cr = static_cast<int>(uvRow[uvIdx + 1]) - 128;
                const int r = std::clamp(static_cast<int>(lum + 1.402 * cr), 0, 255);
                const int g = std::clamp(static_cast<int>(lum - 0.344136 * cb - 0.714136 * cr), 0, 255);
                const int b = std::clamp(static_cast<int>(lum + 1.772 * cb), 0, 255);
                size_t idx = static_cast<size_t>(y * dstW + x);
                frame.gray_bytes[idx] = static_cast<uint8_t>(lum);
                frame.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(r);
                frame.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(g);
                frame.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(b);
            }
        }
    }

    CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);

    std::function<void(const avscan::core::RgbFrame &)> cb;
    std::function<void(const std::string &, const avscan::core::RgbFrame &)> namedCb;
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        _lastFrameHostTime = nowHost;
        _perCamLastHostTime[camKey] = nowHost;
        double &camWinStart = _perCamFpsWinStart[camKey];
        uint32_t &camWinFrames = _perCamFpsFrames[camKey];
        if (camWinStart <= 0.0) {
            camWinStart = nowHost;
            camWinFrames = 1;
        } else {
            camWinFrames++;
            const double cSpan = nowHost - camWinStart;
            if (cSpan >= 0.5) {
                _perCamMeasuredFps[camKey] = static_cast<double>(camWinFrames) / cSpan;
                camWinStart = nowHost;
                camWinFrames = 0;
            }
        }
        if (_fpsWindowStart <= 0.0) {
            _fpsWindowStart = nowHost;
            _fpsWindowFrames = 1;
        } else {
            _fpsWindowFrames++;
            const double span = nowHost - _fpsWindowStart;
            if (span >= 0.5) {
                _measuredFpsValue = static_cast<double>(_fpsWindowFrames) / span;
                _fpsWindowStart = nowHost;
                _fpsWindowFrames = 0;
            }
        }
        if (_activeMode == AVCameraAcquisitionModeMultiAny) {
            if (_timeShareTimer != nil) {
                _statusSummaryValue = _timeShareShowingExt
                    ? @"MULTI-CAM RELAY (USB-C + iOS)"
                    : @"MULTI-CAM RELAY (iOS + USB-C)";
            } else {
                int liveCams = 0;
                for (const auto &ht : _perCamLastHostTime) {
                    if ((nowHost - ht.second) <= 2.0) liveCams++;
                }
                _statusSummaryValue = [NSString stringWithFormat:@"MULTI-CAM (%d LIVE)", std::max(1, liveCams)];
            }
        } else if (_activeMode == AVCameraAcquisitionModeExternalUsbUvc) {
            _statusSummaryValue = @"USB-C CAM LIVE";
        } else if (_activeMode == AVCameraAcquisitionModeDualFrontRear) {
            _statusSummaryValue = @"DUAL FRONT+REAR LIVE";
        } else if (_activeMode == AVCameraAcquisitionModeBuiltInFront) {
            _statusSummaryValue = @"FRONT CAM LIVE";
        } else if (_activeMode == AVCameraAcquisitionModeARKitSession) {
            _statusSummaryValue = (_depthFrameCounter.load() > 0) ? @"ARKIT + LIDAR DEPTH" : @"ARKIT VIO LIVE";
        } else {
            _statusSummaryValue = @"AVFOUNDATION LIVE";
        }
        cb = _currentBufferIsSecondary ? _onSecondaryFrame : _onFrame;
        namedCb = _onNamedFrame;
    }
    if (namedCb) {
        namedCb(camKey, frame);
    }
    // Avoid double-dispatching every MultiAny frame through both _onNamedFrame AND _onFrame!
    if (cb && !(_activeMode == AVCameraAcquisitionModeMultiAny && namedCb)) {
        cb(frame);
    }
}

#pragma mark - AVCaptureVideoDataOutputSampleBufferDelegate

- (void)captureOutput:(AVCaptureOutput *)output
didOutputSampleBuffer:(CMSampleBufferRef)sampleBuffer
       fromConnection:(AVCaptureConnection *)connection {
    const BOOL isSecondaryFront = (_secondaryOutput != nil && output == _secondaryOutput);
    (void)connection;

    CVPixelBufferRef pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer);
    if (!pixelBuffer) return;

    CMTime pts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer);
    double timestampSec = CMTimeGetSeconds(pts);

    size_t w = CVPixelBufferGetWidth(pixelBuffer);
    size_t h = CVPixelBufferGetHeight(pixelBuffer);
    avscan::core::CameraIntrinsics intr;
    intr.width = static_cast<int>(w);
    intr.height = static_cast<int>(h);

    std::string mappedCamName;
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        auto it = _outputToCamName.find((__bridge const void *)output);
        if (it != _outputToCamName.end()) {
            mappedCamName = it->second;
        }
    }
    const bool isExternalBuffer =
        (_activeMode == AVCameraAcquisitionModeExternalUsbUvc) ||
        (!mappedCamName.empty() && mappedCamName.rfind("Built-in", 0) != 0);

    bool usedCalibratedExternal = false;
    if (isExternalBuffer) {
        std::string lo = mappedCamName;
        std::transform(lo.begin(), lo.end(), lo.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lo.find("viture") != std::string::npos || lo.find("luma") != std::string::npos ||
            lo.find("usb2.0 pc camera") != std::string::npos) {
            // Measured VITURE Luma Ultra Central RGB focal ratio (62.7 deg HFOV)
            intr.fx = static_cast<double>(w) * 0.8203125;
            intr.fy = intr.fx;
            intr.cx = static_cast<double>(w) * 0.5;
            intr.cy = static_cast<double>(h) * 0.5;
            usedCalibratedExternal = true;
        } else {
            std::lock_guard<std::mutex> lock(_cbMutex);
            if (_hasExternalFallbackIntrinsics) {
                const double sx = static_cast<double>(w) / static_cast<double>(_externalFallbackIntrinsics.width);
                const double sy = static_cast<double>(h) / static_cast<double>(_externalFallbackIntrinsics.height);
                intr.fx = _externalFallbackIntrinsics.fx * sx;
                intr.fy = _externalFallbackIntrinsics.fy * sy;
                intr.cx = _externalFallbackIntrinsics.cx * sx;
                intr.cy = _externalFallbackIntrinsics.cy * sy;
                intr.dist_coeffs = _externalFallbackIntrinsics.dist_coeffs;
                usedCalibratedExternal = true;
            }
        }
    }
    if (!usedCalibratedExternal) {
        intr.fx = static_cast<double>(w) * 0.742;
        intr.fy = intr.fx;
        intr.cx = static_cast<double>(w) * 0.5;
        intr.cy = static_cast<double>(h) * 0.5;
    }

    CFTypeRef matrixAttachment = CMGetAttachment(sampleBuffer, kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix, NULL);
    if (!usedCalibratedExternal && matrixAttachment && CFGetTypeID(matrixAttachment) == CFDataGetTypeID()) {
        CFDataRef dataRef = (CFDataRef)matrixAttachment;
        if (CFDataGetLength(dataRef) == sizeof(matrix_float3x3)) {
            matrix_float3x3 K;
            CFDataGetBytes(dataRef, CFRangeMake(0, sizeof(K)), reinterpret_cast<UInt8 *>(&K));
            if (std::isfinite(K.columns[0].x) && K.columns[0].x > 100.0f) {
                intr.fx = K.columns[0].x;
                intr.fy = K.columns[1].y;
                intr.cx = K.columns[2].x;
                intr.cy = K.columns[2].y;
            }
        }
    }

    double expSec = 0.008;
    float isoVal = 100.0f;
    if (_videoDevice && !isExternalBuffer) {
        expSec = CMTimeGetSeconds(_videoDevice.exposureDuration);
        isoVal = _videoDevice.ISO;
    }

    _currentCameraName = mappedCamName;
    _currentBufferIsSecondary = isSecondaryFront;
    [self processPixelBuffer:pixelBuffer
                timestampSec:timestampSec
                  intrinsics:intr
            exposureDuration:expSec
                         iso:isoVal];
    _currentBufferIsSecondary = NO;
    _currentCameraName.clear();
}

#pragma mark - ARSessionDelegate

- (void)session:(ARSession *)session didUpdateFrame:(ARFrame *)frame {
    (void)session;
    if (!frame || !_runningAtomic.load()) return;

    // EARLY 60Hz THROTTLE BEFORE touching CVPixelBuffers or ARAnchors:
    // Keeps ARFrame pool drained instantaneously so ARSession NEVER stalls or freezes!
    const double nowHost = CACurrentMediaTime();
    const bool doDiag = (_lastArDiagHostTime <= 0.0) || ((nowHost - _lastArDiagHostTime) >= 0.045);   // <= 20 Hz
    const bool doHeavy = (_lastArHeavyHostTime <= 0.0) || ((nowHost - _lastArHeavyHostTime) >= 0.080); // <= 12.5 Hz
    if (!doDiag && !doHeavy) {
        return;
    }

    const double ts = (std::isfinite(frame.timestamp) && std::abs(frame.timestamp - nowHost) <= 2.0)
        ? frame.timestamp
        : nowHost;

    // Extract ARKit 6-DoF VIO pose:
    // 1) Raw OpenGL pose for diagnostic comparison / scratch Hand-Eye calibration
    // 2) Exact orthogonal basis-changed AV-SLAM FLU pose (X fwd = -Z_ar, Y left = -X_ar, Z up = +Y_ar)
    simd_float4x4 T_ar = frame.camera.transform;
    avscan::math::Mat3d R;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            R(r, c) = T_ar.columns[c][r];
    avscan::math::Vec3d t(T_ar.columns[3].x, T_ar.columns[3].y, T_ar.columns[3].z);
    avscan::math::SE3d pose(R, t);

    std::function<void(double, const avscan::math::SE3d &)> diagCb;
    std::function<void(double, const avscan::math::SE3d &, bool, const std::vector<avscan::core::LidarPointXYZIRT> &)> vioCb;
    {
        std::lock_guard<std::mutex> lock(_cbMutex);
        _latestArkitDiag.timestamp_sec = ts;
        _latestArkitDiag.T_world_body = pose;
        diagCb = _onDiagPose;
        vioCb = _onArkitVio;
    }
    if (doDiag) {
        _lastArDiagHostTime = nowHost;
        if (diagCb) {
            diagCb(ts, pose);
        }
    }
    if (!doHeavy) {
        return;
    }
    _lastArHeavyHostTime = nowHost;

    CVPixelBufferRef pix = frame.capturedImage;
    size_t w = CVPixelBufferGetWidth(pix);
    size_t h = CVPixelBufferGetHeight(pix);

    matrix_float3x3 K = frame.camera.intrinsics;
    avscan::core::CameraIntrinsics intr;
    intr.width = static_cast<int>(w);
    intr.height = static_cast<int>(h);
    intr.fx = K.columns[0].x;
    intr.fy = K.columns[1].y;
    intr.cx = K.columns[2].x;
    intr.cy = K.columns[2].y;

    // Exact orthogonal basis change from ARKit (+X right, +Y up, -Z forward) -> AV-SLAM FLU (+X fwd, +Y left, +Z up)
    // CRITICAL: Mat3d default-initializes to Identity, so MUST use Mat3d::Zero() before filling off-diagonal entries!
    avscan::math::Mat3d C = avscan::math::Mat3d::Zero();
    C(0, 2) = -1.0;
    C(1, 0) = -1.0;
    C(2, 1) =  1.0;
    avscan::math::Mat3d R_flu = C * R * C.transpose();
    avscan::math::Vec3d t_flu(-t.z, -t.x, t.y);
    avscan::math::SO3d so3Flu(R_flu);
    so3Flu.normalize();
    avscan::math::SE3d poseFlu(so3Flu, t_flu);
    const bool trackingNormal = (frame.camera.trackingState == ARTrackingStateNormal);

    // Extract native Apple LiDAR metric depth map (ARKit smoothedSceneDepth / sceneDepth) on supported iPad Pro / iPhone Pro
    ARDepthData *arDepth = _arPlanesEnabled ? (frame.smoothedSceneDepth ?: frame.sceneDepth) : nil;
    if (_arPlanesEnabled && vioCb && trackingNormal) {
        std::vector<avscan::core::LidarPointXYZIRT> sparseBodyPts;
        // On non-LiDAR devices (e.g. iPad Air 4), extract metric ARKit feature points & architectural planes
        // visible in the current camera frustum so AV-SLAM colors & fuses them into clean 3D surfaces!
        if (!arDepth) {
            const avscan::math::SE3d T_body_world = poseFlu.inverse();
            ARPointCloud *rawPc = frame.rawFeaturePoints;
            if (rawPc && rawPc.count > 0) {
                const NSUInteger nPts = std::min<NSUInteger>(rawPc.count, 400);
                sparseBodyPts.reserve(nPts + 900);
                for (NSUInteger i = 0; i < nPts; ++i) {
                    simd_float3 p = rawPc.points[i];
                    avscan::math::Vec3d pw(-p.z, -p.x, p.y);
                    avscan::math::Vec3d pb = T_body_world.transform(pw);
                    if (pb.x < 0.25 || pb.x > 8.0) continue;
                    avscan::core::LidarPointXYZIRT lp;
                    lp.x = pb.x; lp.y = pb.y; lp.z = pb.z;
                    lp.range_m = static_cast<float>(pb.norm());
                    lp.timestamp_sec = ts;
                    lp.intensity = 220.0f;
                    lp.colorized = false;
                    sparseBodyPts.push_back(lp);
                }
            }
            // Sample ALL detected horizontal/vertical architectural planes (floors, walls, ceilings, desks)
            // evenly with per-plane budgeting & sub-grid phase cycling so every visible surface fills in densely.
            NSMutableArray<ARPlaneAnchor *> *planeAnchors = [NSMutableArray array];
            for (ARAnchor *anc in frame.anchors) {
                if ([anc isKindOfClass:[ARPlaneAnchor class]]) {
                    [planeAnchors addObject:(ARPlaneAnchor *)anc];
                }
            }
            static std::atomic<uint32_t> sNonLidarPlanePhase{0};
            const uint32_t phase = sNonLidarPlanePhase.fetch_add(1, std::memory_order_relaxed) & 15u;
            const float jitterU = static_cast<float>(phase & 3u) * 0.25f;
            const float jitterV = static_cast<float>((phase >> 2) & 3u) * 0.25f;

            size_t planePtsAdded = 0;
            constexpr size_t kMaxPlanePtsPerFrame = 900;
            const size_t perPlaneCap = std::max<size_t>(
                120, kMaxPlanePtsPerFrame / std::max<size_t>(1, static_cast<size_t>(planeAnchors.count)));

            for (ARPlaneAnchor *pa in planeAnchors) {
                if (planePtsAdded >= kMaxPlanePtsPerFrame) break;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
                simd_float3 ext = pa.extent;
                simd_float3 ctr = pa.center;
#pragma clang diagnostic pop
                if (ext.x < 0.15f || ext.z < 0.15f) continue;
                const float hx = std::min(ext.x * 0.5f, 4.0f);
                const float hz = std::min(ext.z * 0.5f, 4.0f);
                const float area = 4.0f * hx * hz;
                const float stepM = std::clamp(
                    std::sqrt(area / static_cast<float>(perPlaneCap)), 0.045f, 0.14f);
                const simd_float4x4 Tp = pa.transform;
                size_t thisPlanePts = 0;
                for (float lx = -hx + jitterU * stepM;
                     lx <= hx && thisPlanePts < perPlaneCap && planePtsAdded < kMaxPlanePtsPerFrame;
                     lx += stepM) {
                    for (float lz = -hz + jitterV * stepM;
                         lz <= hz && thisPlanePts < perPlaneCap && planePtsAdded < kMaxPlanePtsPerFrame;
                         lz += stepM) {
                        simd_float4 pl = simd_make_float4(ctr.x + lx, ctr.y, ctr.z + lz, 1.0f);
                        simd_float4 pwAr = simd_mul(Tp, pl);
                        avscan::math::Vec3d pw(-pwAr.z, -pwAr.x, pwAr.y);
                        avscan::math::Vec3d pb = T_body_world.transform(pw);
                        if (pb.x < 0.30 || pb.x > 6.5) continue;
                        // Keep only plane points inside active camera frustum so they receive crisp live RGB color
                        const double pu = intr.cx - intr.fx * (pb.y / pb.x);
                        const double pv = intr.cy - intr.fy * (pb.z / pb.x);
                        if (pu < 8.0 || pv < 8.0 || pu > static_cast<double>(w) - 8.0 || pv > static_cast<double>(h) - 8.0) {
                            continue;
                        }
                        avscan::core::LidarPointXYZIRT lp;
                        lp.x = pb.x; lp.y = pb.y; lp.z = pb.z;
                        lp.range_m = static_cast<float>(pb.norm());
                        lp.timestamp_sec = ts;
                        lp.intensity = 185.0f;
                        lp.colorized = false;
                        sparseBodyPts.push_back(lp);
                        thisPlanePts++;
                        planePtsAdded++;
                    }
                }
            }
        }
        vioCb(ts, poseFlu, trackingNormal, sparseBodyPts);
    }
    if (arDepth && arDepth.depthMap) {
        CVPixelBufferRef depthBuf = arDepth.depthMap;
        CVPixelBufferLockBaseAddress(depthBuf, kCVPixelBufferLock_ReadOnly);
        size_t dw = CVPixelBufferGetWidth(depthBuf);
        size_t dh = CVPixelBufferGetHeight(depthBuf);
        OSType dFmt = CVPixelBufferGetPixelFormatType(depthBuf);
        if (dw > 0 && dh > 0 && dFmt == kCVPixelFormatType_DepthFloat32) {
            avscan::sensors::DepthFrame df;
            df.frame_id = ++_depthFrameCounter;
            df.timestamp_sec = ts;
            df.width = static_cast<int>(dw);
            df.height = static_cast<int>(dh);
            df.provider_type = avscan::sensors::DepthProviderType::APPLE_NATIVE_LIDAR;
            df.measurement_class = avscan::sensors::DepthMeasurementClass::MEASURED;
            df.units = avscan::sensors::DepthUnits::METERS;
            df.is_metric_anchored = true;
            df.metric_scale = 1.0;
            df.metric_shift = 0.0;
            // Scale RGB camera intrinsics to depth map resolution
            const double sx = static_cast<double>(dw) / static_cast<double>(std::max<size_t>(1, w));
            const double sy = static_cast<double>(dh) / static_cast<double>(std::max<size_t>(1, h));
            df.intrinsics.width = df.width;
            df.intrinsics.height = df.height;
            df.intrinsics.fx = intr.fx * sx;
            df.intrinsics.fy = intr.fy * sy;
            df.intrinsics.cx = intr.cx * sx;
            df.intrinsics.cy = intr.cy * sy;

            df.depth_data.resize(dw * dh, 0.0f);
            const uint8_t *base = reinterpret_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(depthBuf));
            size_t bpr = CVPixelBufferGetBytesPerRow(depthBuf);
            for (size_t y = 0; y < dh; ++y) {
                const float *row = reinterpret_cast<const float *>(base + y * bpr);
                std::copy(row, row + dw, df.depth_data.data() + y * dw);
            }

            if (arDepth.confidenceMap) {
                CVPixelBufferRef confBuf = arDepth.confidenceMap;
                CVPixelBufferLockBaseAddress(confBuf, kCVPixelBufferLock_ReadOnly);
                size_t cw = CVPixelBufferGetWidth(confBuf);
                size_t ch = CVPixelBufferGetHeight(confBuf);
                if (cw == dw && ch == dh) {
                    df.confidence_data.resize(dw * dh, 0.0f);
                    const uint8_t *cBase = reinterpret_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(confBuf));
                    size_t cBpr = CVPixelBufferGetBytesPerRow(confBuf);
                    double sumConf = 0.0;
                    for (size_t y = 0; y < dh; ++y) {
                        const uint8_t *cRow = cBase + y * cBpr;
                        for (size_t x = 0; x < dw; ++x) {
                            // ARConfidenceLevel: 0=low, 1=medium, 2=high
                            float cNorm = (cRow[x] >= 2) ? 1.0f : ((cRow[x] == 1) ? 0.6f : 0.2f);
                            df.confidence_data[y * dw + x] = cNorm;
                            sumConf += cNorm;
                        }
                    }
                    df.mean_confidence = static_cast<float>(sumConf / static_cast<double>(dw * dh));
                }
                CVPixelBufferUnlockBaseAddress(confBuf, kCVPixelBufferLock_ReadOnly);
            } else {
                df.mean_confidence = 0.9f;
            }

            std::function<void(const avscan::sensors::DepthFrame &)> depthCb;
            {
                std::lock_guard<std::mutex> lock(_cbMutex);
                depthCb = _onDepth;
            }
            if (depthCb) {
                depthCb(df);
            }
        }
        CVPixelBufferUnlockBaseAddress(depthBuf, kCVPixelBufferLock_ReadOnly);
    }

    [self processPixelBuffer:pix
                timestampSec:ts
                  intrinsics:intr
            exposureDuration:frame.camera.exposureDuration
                         iso:100.0f];
}

- (void)session:(ARSession *)session didFailWithError:(NSError *)error {
    (void)session;
    (void)error;
    // Never leave the camera dark if ARKit fails/contends: immediately fall back to pure AVFoundation
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        [strongSelf stopCaptureLockedOnSessionQueue];
        [strongSelf startAvFoundationLockedOnSessionQueue:gen];
    });
}

- (void)sessionWasInterrupted:(ARSession *)session {
    (void)session;
    [self setStatusSummaryText:@"CAM INTERRUPTED"];
}

- (void)sessionInterruptionEnded:(ARSession *)session {
    (void)session;
    const uint64_t gen = _sessionGeneration.load();
    CameraCaptureManager * __weak weakSelf = self;
    dispatch_async(_sessionQueue, ^{
        CameraCaptureManager *strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_sessionGeneration.load() != gen) return;
        if (strongSelf->_arSession) {
            ARWorldTrackingConfiguration *config = [[ARWorldTrackingConfiguration alloc] init];
            config.worldAlignment = ARWorldAlignmentGravity;
            [strongSelf->_arSession runWithConfiguration:config options:0];
        }
    });
}

@end
