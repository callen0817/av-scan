#import "AVScanCoreBridge.h"
#import <UIKit/UIKit.h>
#import <CoreMotion/CoreMotion.h>
#import <CoreLocation/CoreLocation.h>
#include "avscan/licensing/LicenseManager.hpp"
#include "avscan/sensors/GnssRtkReceiver.hpp"
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include <sys/utsname.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace {

constexpr double kLiveDisplayVoxelM = 0.03;
constexpr size_t kMaxLiveDisplayPoints = 350000; // Bound live iOS RAM; full density persists in disk submaps

inline avscan::slam::VoxelKey liveVoxelKey(double x, double y, double z) {
    return {
        static_cast<int64_t>(std::floor(x / kLiveDisplayVoxelM)),
        static_cast<int64_t>(std::floor(y / kLiveDisplayVoxelM)),
        static_cast<int64_t>(std::floor(z / kLiveDisplayVoxelM))
    };
}

void mergePointsIntoLiveCloud(
    const std::vector<avscan::core::LidarPointXYZIRT>& pts,
    size_t stride,
    std::vector<avscan::core::LidarPointXYZIRT>& cloud,
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>& voxelIndex) {
    const size_t step = std::max<size_t>(1, stride);
    for (size_t i = 0; i < pts.size(); i += step) {
        const auto& p = pts[i];
        const auto key = liveVoxelKey(p.x, p.y, p.z);
        auto it = voxelIndex.find(key);
        if (it == voxelIndex.end()) {
            if (cloud.size() < kMaxLiveDisplayPoints) {
                voxelIndex.emplace(key, cloud.size());
                cloud.push_back(p);
            }
        } else if (p.colorized) {
            auto& dst = cloud[it->second];
            const uint8_t newQ = static_cast<uint8_t>((p.status_flags >> 2) & 0x3Fu);
            const uint8_t oldQ = static_cast<uint8_t>((dst.status_flags >> 2) & 0x3Fu);
            if (!dst.colorized || newQ > static_cast<uint8_t>(oldQ + 8u)) {
                // Upgrade gray voxel OR replace distant/grazing color with a significantly sharper view
                dst.r = p.r;
                dst.g = p.g;
                dst.b = p.b;
                dst.colorized = true;
                dst.status_flags = p.status_flags;
            }
        }
    }
}

void rebuildLiveVoxelIndex(
    const std::vector<avscan::core::LidarPointXYZIRT>& cloud,
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>& voxelIndex) {
    voxelIndex.clear();
    voxelIndex.reserve(cloud.size());
    for (size_t i = 0; i < cloud.size(); ++i) {
        const auto& p = cloud[i];
        voxelIndex[liveVoxelKey(p.x, p.y, p.z)] = i;
    }
}

struct IosExtraLidarConfig {
    std::string id;
    bool enabled{false};
    std::string sensor_ip{"192.168.1.201"};
    uint16_t msop_port{6700};
    uint16_t difop_port{7789};
    uint16_t imu_port{6689};
    bool auto_calibrate_extrinsic{true};
};

}  // namespace

@interface AVScanCoreBridge () <CLLocationManagerDelegate>
@end

@implementation AVScanCoreBridge {
    avscan::sensors::AiryNetworkConfig _netConfig;
    std::unique_ptr<avscan::sensors::AiryDiscovery> _discovery;
    std::unique_ptr<avscan::sensors::AiryUdpReceiver> _udpReceiver;
    std::vector<IosExtraLidarConfig> _extraLidarConfigs;
    std::vector<std::unique_ptr<avscan::sensors::AiryUdpReceiver>> _extraLidarReceivers;
    std::mutex _secLidarMutex;
    std::unordered_map<std::string, avscan::core::LidarFrame> _extraLidarLatest;
    std::unordered_map<std::string, uint64_t> _extraLidarFrameCounts;
    std::atomic<uint64_t> _secLidarFrameCount;
    CameraCaptureManager *_cameraManager;
    NSMutableOrderedSet<NSString *> *_enabledCameraSet;
    std::unordered_map<std::string, avscan::core::RgbFrame> _extraCameraLatest;

    avscan::sync::TimeSynchronizer _synchronizer;
    avscan::slam::AvSlamEngine _slamEngine;
    avscan::slam::SensorAgnosticSlamEngine _agnosticEngine;
    CMMotionManager *_motionManager;
    NSOperationQueue *_imuQueue;
    CLLocationManager *_locationManager;
    avscan::sensors::GnssRtkProcessor _gnssProcessor;
    avscan::sensors::GnssRtkMeasurement _latestGnssFix;
    bool _hasNewGnssFix;
    std::atomic<uint64_t> _gpsFixCount;
    double _latestCompassHeadingDeg;
    std::atomic<uint64_t> _hostImuSampleCount;
    std::atomic<double> _lastAiryImuArrivalSec;
    std::mutex _visualQueueMutex;
    std::vector<avscan::core::ImuMeasurement> _hostImuBuffer;
    avscan::core::RgbFrame _latestVisualRgb;
    avscan::core::RgbFrame _latestSecondaryRgb;
    avscan::sensors::DepthFrame _latestIosDepthFrame;
    bool _hasNewVisualRgb;
    bool _hasNewSecondaryRgb;
    bool _hasNewIosDepth;
    std::atomic<double> _lastLidarArrivalSec;
    std::atomic<bool> _usingVisualOnlyMode;
    std::atomic<bool> _usingMultiLidarAgnostic;
    uint64_t _visualFrameCount;
    avscan::math::Vec3d _lastVisualKeyframePos;
    bool _hasVisualKeyframePos;
    NSString *_lastLicenseNotice;
    avscan::backend::ScanContextDatabase _scDatabase;
    avscan::backend::GicpVerifier _gicpVerifier;
    avscan::backend::PoseGraphOptimizer _poseGraph;
    avscan::quality::QualityMonitor _qualityMonitor;
    avscan::storage::ProjectStore _projectStore;
    avscan::system::ResourceController _resourceController;

    avscan::core::ExtrinsicCalibrationProfile _calibProfile;
    avscan::core::AiryFactoryCalibration _factoryCalib;
    avscan::calibration::OnlineAutoCalibrator _autoCalibrator;
    std::atomic<bool> _autoCalibActive;
    avscan::quality::ScanQualityReport _latestQuality;
    avscan::quality::FloorPlanGrid2D _latestFloorPlan;
    std::vector<avscan::core::LidarPointXYZIRT> _cachedGlobalCloud;
    std::vector<avscan::core::LidarPointXYZIRT> _livePreviewCloud;
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash> _liveDisplayVoxelIndex;
    std::vector<avscan::storage::PoiPhotoRecord> _poiPhotos;

    std::unique_ptr<avscan::terrestrial::TerrestrialStationManager> _stationManager;
    BOOL _isTerrestrialStationActive;
    BOOL _isSlamPausedForStation;
    avscan::math::SE3d _flashStationAnchorPose;
    AVMotorVerificationStatus _motorVerificationStatus;
    NSString *_activeTerrestrialStationId;
    int32_t _lastCapturedRgbStopIndex;

    std::atomic<bool> _workerRunning;
    std::thread _slamWorkerThread;
    std::mutex _stateMutex;
    uint64_t _nextKeyframeId;
    double _unclosedTrajectoryDistM;
    double _totalTraveledDistM;
    std::unordered_map<uint64_t, double> _keyframeTraveledDist;
    uint64_t _lastLoopKeyframeId;
    avscan::math::Vec3d _prevOdomPos;
    bool _hasPrevOdomPos;
    BOOL _forceScratchAutoCalib;
    double _scanStartHostTime;
    uint64_t _scanStartCamFrames;
    BOOL _cameraWatchdogKicked;
    avscan::processing::CleanupStats _lastCleanupStats;

    std::unique_ptr<avscan::cslam::CollaborativeSlamEngine> _cslamEngine;
    std::unique_ptr<avscan::cslam::CollaborativeLanTransport> _cslamLanTransport;
    MultipeerCollabTransport *_multipeerTransport;
    std::atomic<bool> _cslamBeaconRunning;
    std::thread _cslamBeaconThread;
}

- (instancetype)init {
    self = [super init];
    if (self) {
        _isScanning = NO;
        _workerRunning = false;
        _autoCalibActive = false;
        _nextKeyframeId = 1;
        _unclosedTrajectoryDistM = 0.0;
        _totalTraveledDistM = 0.0;
        _lastLoopKeyframeId = 0;
        _prevOdomPos = avscan::math::Vec3d(0.0, 0.0, 0.0);
        _hasPrevOdomPos = false;
        _forceScratchAutoCalib = NO;
        _scanStartHostTime = 0.0;
        _scanStartCamFrames = 0;
        _cameraWatchdogKicked = NO;
        _isCslamEnabled = NO;
        _cslamBeaconRunning = false;

        // Multi-sensor defaults (full N-sensor parity with Windows/Linux AV Scan)
        _lidarEnabled = YES;
        _secondaryLidarEnabled = NO;
        _secondaryLidarIp = @"192.168.1.201";
        _secondaryLidarMsopPort = 6700;
        {
            IosExtraLidarConfig def2;
            def2.id = "lidar_2";
            def2.enabled = false;
            def2.sensor_ip = "192.168.1.201";
            def2.msop_port = 6700;
            def2.difop_port = 7789;
            def2.imu_port = 6689;
            def2.auto_calibrate_extrinsic = true;
            _extraLidarConfigs.push_back(def2);
        }
        _enabledCameraSet = [NSMutableOrderedSet orderedSetWithObject:@"Built-in Rear"];
        _primaryCameraEnabled = YES;
        _dualFrontRearCameraEnabled = NO;
        _depthEnabled = YES;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        _selectedCameraSource = @"Auto";
        _primaryGeometryMode = 0; // Auto (LiDAR > Depth > Mono)
        _hasNewVisualRgb = false;
        _hasNewSecondaryRgb = false;
        _hasNewIosDepth = false;
        _hasNewGnssFix = false;
        _secLidarFrameCount.store(0);
        _gpsFixCount.store(0);
        _latestCompassHeadingDeg = -1.0;
        _hostImuSampleCount.store(0);
        _lastAiryImuArrivalSec.store(0.0);
        _lastLidarArrivalSec.store(0.0);
        _usingVisualOnlyMode.store(false);
        _usingMultiLidarAgnostic.store(false);
        _visualFrameCount = 0;
        _lastVisualKeyframePos = avscan::math::Vec3d(0.0, 0.0, 0.0);
        _hasVisualKeyframePos = false;
        _motionManager = [[CMMotionManager alloc] init];
        _imuQueue = [[NSOperationQueue alloc] init];
        _imuQueue.maxConcurrentOperationCount = 1;
        dispatch_async(dispatch_get_main_queue(), ^{
            self->_locationManager = [[CLLocationManager alloc] init];
            self->_locationManager.delegate = self;
            self->_locationManager.desiredAccuracy = kCLLocationAccuracyBestForNavigation;
            self->_locationManager.distanceFilter = kCLDistanceFilterNone;
            [self->_locationManager requestWhenInUseAuthorization];
        });

        NSString *devName = [[UIDevice currentDevice] name] ?: @"AV-SLAM-Node";
        NSString *agentId = [[[[UIDevice currentDevice] identifierForVendor] UUIDString] substringToIndex:8] ?: @"avslam_node";
        _cslamEngine = std::make_unique<avscan::cslam::CollaborativeSlamEngine>(
            std::string("avslam_") + agentId.UTF8String,
            devName.UTF8String,
            avscan::cslam::PeerPlatform::IOS,
            avscan::cslam::PeerApp::AV_SLAM);
        _cslamLanTransport = std::make_unique<avscan::cslam::CollaborativeLanTransport>();
        _multipeerTransport = [[MultipeerCollabTransport alloc] initWithDisplayName:devName];

        // Strict planar GICP gate for live SLAM loop verification (reject centroid-fallback false positives)
        avscan::backend::GicpVerificationConfig gicpCfg;
        gicpCfg.voxel_resolution_m = 0.40;
        gicpCfg.max_correspondence_dist_m = 0.30;
        gicpCfg.max_iterations = 20;
        gicpCfg.min_inlier_overlap_ratio = 0.50;
        gicpCfg.max_fitness_rmse_m = 0.07;
        gicpCfg.max_source_points = 4000;
        gicpCfg.allow_centroid_fallback = false;
        _gicpVerifier = avscan::backend::GicpVerifier(gicpCfg);

        _discovery = std::make_unique<avscan::sensors::AiryDiscovery>(_netConfig);
        _udpReceiver = std::make_unique<avscan::sensors::AiryUdpReceiver>(_netConfig);
        _cameraManager = [[CameraCaptureManager alloc] initWithMode:AVCameraAcquisitionModeAVFoundationPure];

        [self setupCallbacks];
        [self detectAndApplyHostDeviceProfile];
        [_cameraManager requestCameraPermissionIfNeeded];

        NSString *idfv = [[UIDevice currentDevice].identifierForVendor UUIDString] ?: @"IOS_HOST";
        avscan::licensing::LicenseManager::instance().initialize(
            [self projectsRootDirectory].UTF8String, idfv.UTF8String);
        // Start listening on primary Airy UDP immediately when licensed so connected Airys appear live before Start Scan
        if (avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors) {
            _udpReceiver->start();
        }
    }
    return self;
}

- (void)dealloc {
    [self stopScanningSession];
}

- (void)setupCallbacks {
    AVScanCoreBridge * __weak weakSelf = self;

    _udpReceiver->setCallbacks(
        [weakSelf](const avscan::core::LidarFrame &frame) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_lidarEnabled) return;
            double nowSec = CACurrentMediaTime();
            strongSelf->_lastLidarArrivalSec.store(nowSec);
            if (!strongSelf->_isTerrestrialStationActive) {
                strongSelf->_synchronizer.pushLidarFrame(frame, nowSec);
            } else if (strongSelf->_stationManager) {
                strongSelf->_stationManager->pushLidarFrame(frame);
            }
            std::lock_guard<std::mutex> lock(strongSelf->_stateMutex);
            if (!strongSelf->_isScanning && !strongSelf->_isTerrestrialStationActive) {
                // Keep idle live preview separate so UDP packets never overwrite a finished SLAM map before Export
                strongSelf->_livePreviewCloud = frame.points;
            }
        },
        [weakSelf](const avscan::core::ImuMeasurement &imu) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_imuEnabled) return;
            double nowSec = CACurrentMediaTime();
            strongSelf->_lastAiryImuArrivalSec.store(nowSec);
            if (!strongSelf->_isTerrestrialStationActive) {
                strongSelf->_synchronizer.pushImu(imu, nowSec);
            } else if (strongSelf->_stationManager) {
                strongSelf->_stationManager->pushImuMeasurement(imu);
            }
        },
        [weakSelf](const avscan::core::AiryFactoryCalibration &calib) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf) return;
            std::lock_guard<std::mutex> lock(strongSelf->_stateMutex);
            const double dRotDeg =
                (strongSelf->_factoryCalib.T_imu_lidar.so3.inverse() * calib.T_imu_lidar.so3).log().norm() *
                (180.0 / 3.14159265358979323846);
            strongSelf->_factoryCalib = calib;
            strongSelf->_slamEngine.setFactoryCalibration(calib);
            strongSelf->_agnosticEngine.coreEngine().setFactoryCalibration(calib);
            // If late DIFOP shifts T_imu_lidar > 5 deg during startup, flush any pre-DIFOP baked Keyframe 0
            if (dRotDeg > 5.0 && strongSelf->_isScanning && strongSelf->_poseGraph.getSubmaps().size() <= 5) {
                strongSelf->_poseGraph.clear();
                strongSelf->_scDatabase.clear();
                strongSelf->_cachedGlobalCloud.clear();
                strongSelf->_liveDisplayVoxelIndex.clear();
                strongSelf->_keyframeTraveledDist.clear();
                strongSelf->_nextKeyframeId = 1;
                strongSelf->_totalTraveledDistM = 0.0;
                strongSelf->_unclosedTrajectoryDistM = 0.0;
                strongSelf->_hasPrevOdomPos = false;
            }
        }
    );

    [_cameraManager setFrameCallback:[weakSelf](const avscan::core::RgbFrame &rgbFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_primaryCameraEnabled) return;
        {
            std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
            strongSelf->_latestVisualRgb = rgbFrame;
            strongSelf->_hasNewVisualRgb = true;
        }
        if (!strongSelf->_isTerrestrialStationActive) {
            if (strongSelf->_lidarEnabled && !strongSelf->_usingVisualOnlyMode.load()) {
                strongSelf->_synchronizer.pushRgbFrame(rgbFrame);
            }
            return;
        }
        // Per-stop RGB capture during stationary Terrestrial / Hybrid Flash accumulation
        if (strongSelf->_stationManager &&
            strongSelf->_stationManager->getCaptureState() == avscan::terrestrial::TerrestrialCaptureState::ACCUMULATING_STOP &&
            !rgbFrame.rgb_bytes.empty() && rgbFrame.intrinsics.width > 0 && rgbFrame.intrinsics.height > 0) {
            int32_t stopIdx = static_cast<int32_t>(strongSelf->_stationManager->getCurrentStopIndex());
            if (strongSelf->_lastCapturedRgbStopIndex != stopIdx) {
                strongSelf->_lastCapturedRgbStopIndex = stopIdx;
                NSString *stId = strongSelf->_activeTerrestrialStationId ?: @"st_001";
                NSString *relPath = [NSString stringWithFormat:@"raw/images/stop_%03d.jpg", stopIdx];
                NSString *absPath = [[strongSelf->_activeProjectDir
                    stringByAppendingPathComponent:[NSString stringWithFormat:@"stations/%@", stId]]
                    stringByAppendingPathComponent:relPath];

                // Convert RGB24 buffer to JPEG via CoreGraphics/UIKit
                size_t w = static_cast<size_t>(rgbFrame.intrinsics.width);
                size_t h = static_cast<size_t>(rgbFrame.intrinsics.height);
                std::vector<uint8_t> rgba(w * h * 4, 255);
                for (size_t i = 0; i < w * h; ++i) {
                    rgba[i * 4 + 0] = rgbFrame.rgb_bytes[i * 3 + 0];
                    rgba[i * 4 + 1] = rgbFrame.rgb_bytes[i * 3 + 1];
                    rgba[i * 4 + 2] = rgbFrame.rgb_bytes[i * 3 + 2];
                }
                CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
                CGContextRef ctx = CGBitmapContextCreate(
                    rgba.data(), w, h, 8, w * 4, cs,
                    kCGImageAlphaNoneSkipLast | kCGBitmapByteOrder32Big);
                if (ctx) {
                    CGImageRef cgImg = CGBitmapContextCreateImage(ctx);
                    if (cgImg) {
                        UIImage *uiImg = [UIImage imageWithCGImage:cgImg];
                        NSData *jpegData = UIImageJPEGRepresentation(uiImg, 0.90);
                        if (jpegData) {
                            [[NSFileManager defaultManager] createDirectoryAtPath:[absPath stringByDeletingLastPathComponent]
                                                      withIntermediateDirectories:YES attributes:nil error:nil];
                            if ([jpegData writeToFile:absPath atomically:YES]) {
                                strongSelf->_stationManager->pushCameraImage(relPath.UTF8String);
                            }
                        }
                        CGImageRelease(cgImg);
                    }
                    CGContextRelease(ctx);
                }
                CGColorSpaceRelease(cs);
            }
        }
    } diagnosticPoseCallback:[weakSelf](double timestampSec, const avscan::math::SE3d &pose) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_autoCalibActive.load()) return;
        strongSelf->_autoCalibrator.pushCameraPose(timestampSec, pose);
    }];

    // Secondary Front Camera callback (Dual Front + Rear MultiCam mode)
    [_cameraManager setSecondaryFrameCallback:[weakSelf](const avscan::core::RgbFrame &frontFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_primaryCameraEnabled || !strongSelf->_dualFrontRearCameraEnabled) return;
        std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
        strongSelf->_latestSecondaryRgb = frontFrame;
        strongSelf->_hasNewSecondaryRgb = true;
    }];

    // Zero-collision per-IP secondary Airy demux on primary port (6699):
    // If Airy #2 (e.g. 192.168.1.201) also sends to port 6699, route it directly without duplicate socket bind!
    _udpReceiver->setSecondaryFrameCallback([weakSelf](const std::string &srcIp, const avscan::core::LidarFrame &secFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        std::lock_guard<std::mutex> slk(strongSelf->_secLidarMutex);
        bool matched = false;
        for (const auto &cfg : strongSelf->_extraLidarConfigs) {
            if (cfg.msop_port == strongSelf->_netConfig.msop_port &&
                (cfg.sensor_ip.empty() || cfg.sensor_ip == srcIp)) {
                strongSelf->_extraLidarLatest[cfg.id] = secFrame;
                strongSelf->_extraLidarFrameCounts[cfg.id]++;
                strongSelf->_secLidarFrameCount.fetch_add(1);
                matched = true;
                break;
            }
        }
        if (!matched) {
            std::string autoId = "auto_" + srcIp;
            strongSelf->_extraLidarLatest[autoId] = secFrame;
            strongSelf->_extraLidarFrameCounts[autoId]++;
            strongSelf->_secLidarFrameCount.fetch_add(1);
        }
    });

    // N-Camera named callback (simultaneous Built-in Rear + Front + External USB-C 336L!)
    [_cameraManager setNamedFrameCallback:[weakSelf](const std::string &camName, const avscan::core::RgbFrame &rgbFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_primaryCameraEnabled) return;
        std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
        NSString *primaryName = strongSelf->_enabledCameraSet.firstObject ?: @"Built-in Rear";
        if (camName == primaryName.UTF8String) {
            strongSelf->_latestVisualRgb = rgbFrame;
            strongSelf->_hasNewVisualRgb = true;
            if (!strongSelf->_isTerrestrialStationActive &&
                strongSelf->_lidarEnabled && !strongSelf->_usingVisualOnlyMode.load()) {
                strongSelf->_synchronizer.pushRgbFrame(rgbFrame);
            }
        } else {
            strongSelf->_extraCameraLatest[camName] = rgbFrame;
            if (camName == "Built-in Front") {
                strongSelf->_latestSecondaryRgb = rgbFrame;
                strongSelf->_hasNewSecondaryRgb = true;
            }
        }
    }];

    // Native Apple LiDAR Depth callback (ARKit smoothedSceneDepth / sceneDepth on iPad Pro / iPhone Pro)
    [_cameraManager setDepthCallback:[weakSelf](const avscan::sensors::DepthFrame &depthFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_depthEnabled) return;
        std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
        strongSelf->_latestIosDepthFrame = depthFrame;
        strongSelf->_hasNewIosDepth = true;
    }];
}

#pragma mark - CLLocationManagerDelegate (Built-in iOS GPS + Compass Positioning)

- (void)locationManager:(CLLocationManager *)manager didUpdateLocations:(NSArray<CLLocation *> *)locations {
    (void)manager;
    if (!_gnssRtkEnabled || locations.count == 0) return;
    CLLocation *loc = locations.lastObject;
    if (!loc || loc.horizontalAccuracy < 0.0) return;

    avscan::sensors::GnssRtkMeasurement fix;
    fix.timestamp_sec = CACurrentMediaTime();
    fix.latitude_deg = loc.coordinate.latitude;
    fix.longitude_deg = loc.coordinate.longitude;
    fix.altitude_m = loc.altitude;
    fix.horizontal_sigma_m = std::max(1.0, loc.horizontalAccuracy);
    fix.vertical_sigma_m = (loc.verticalAccuracy > 0.0) ? std::max(2.0, loc.verticalAccuracy) : 10.0;
    fix.fix_quality = (loc.horizontalAccuracy <= 3.0)
        ? avscan::sensors::GnssFixQuality::DGPS
        : avscan::sensors::GnssFixQuality::GPS_SINGLE;
    fix.satellites_used = 8;
    fix.hdop = std::max(0.8, loc.horizontalAccuracy / 3.0);
    fix.valid = true;

    std::lock_guard<std::mutex> vlock(_visualQueueMutex);
    _gnssProcessor.projectToLocalEnu(fix);
    _latestGnssFix = fix;
    _hasNewGnssFix = true;
    _gpsFixCount.fetch_add(1);
}

- (void)locationManager:(CLLocationManager *)manager didUpdateHeading:(CLHeading *)newHeading {
    (void)manager;
    if (!newHeading || newHeading.headingAccuracy < 0.0) return;
    double deg = (newHeading.trueHeading >= 0.0) ? newHeading.trueHeading : newHeading.magneticHeading;
    std::lock_guard<std::mutex> vlock(_visualQueueMutex);
    _latestCompassHeadingDeg = deg;
}

- (NSString *)projectsRootDirectory {
    NSArray<NSString *> *paths = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES);
    NSString *docsDir = paths.firstObject ?: NSTemporaryDirectory();
    NSString *projectsRoot = [docsDir stringByAppendingPathComponent:@"Projects"];
    [[NSFileManager defaultManager] createDirectoryAtPath:projectsRoot withIntermediateDirectories:YES attributes:nil error:nil];
    return projectsRoot;
}

- (NSString *)sanitizeIdentifier:(NSString *)raw fallback:(NSString *)fallback {
    NSCharacterSet *allowed = [NSCharacterSet characterSetWithCharactersInString:@"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-"];
    NSMutableString *clean = [NSMutableString string];
    for (NSUInteger i = 0; i < raw.length; ++i) {
        unichar c = [raw characterAtIndex:i];
        if ([allowed characterIsMember:c]) {
            [clean appendFormat:@"%C", c];
        } else if (c == ' ' || c == '.') {
            [clean appendString:@"_"];
        }
    }
    return (clean.length > 0) ? clean : fallback;
}

- (NSArray<NSDictionary<NSString *, id> *> *)listProjects {
    NSString *root = [self projectsRootDirectory];
    NSFileManager *fm = [NSFileManager defaultManager];
    NSArray<NSString *> *entries = [fm contentsOfDirectoryAtPath:root error:nil] ?: @[];
    NSMutableArray<NSDictionary<NSString *, id> *> *result = [NSMutableArray array];

    for (NSString *entry in entries) {
        NSString *projDir = [root stringByAppendingPathComponent:entry];
        BOOL isDir = NO;
        if (![fm fileExistsAtPath:projDir isDirectory:&isDir] || !isDir) continue;

        NSString *metaPath = [projDir stringByAppendingPathComponent:@"project_manifest.json"];
        NSDictionary *meta = nil;
        NSData *data = [NSData dataWithContentsOfFile:metaPath];
        if (data) {
            meta = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
        }

        NSString *scansDir = [projDir stringByAppendingPathComponent:@"scans"];
        NSArray<NSString *> *scanEntries = [fm contentsOfDirectoryAtPath:scansDir error:nil] ?: @[];
        NSUInteger scanCount = 0;
        for (NSString *se in scanEntries) {
            BOOL sDir = NO;
            if ([fm fileExistsAtPath:[scansDir stringByAppendingPathComponent:se] isDirectory:&sDir] && sDir) {
                scanCount++;
            }
        }

        [result addObject:@{
            @"id": meta[@"id"] ?: entry,
            @"name": meta[@"name"] ?: entry,
            @"site": meta[@"site"] ?: @"",
            @"notes": meta[@"notes"] ?: @"",
            @"createdAt": meta[@"createdAt"] ?: @"",
            @"scanCount": @(scanCount),
            @"path": projDir
        }];
    }

    [result sortUsingComparator:^NSComparisonResult(NSDictionary *a, NSDictionary *b) {
        return [b[@"createdAt"] compare:a[@"createdAt"]];
    }];
    return result;
}

- (BOOL)createProjectWithName:(NSString *)name site:(NSString *)site notes:(NSString *)notes outProjectId:(NSString **)outId {
    NSString *displayName = (name.length > 0) ? name : @"Untitled Project";
    NSString *slug = [self sanitizeIdentifier:displayName fallback:@"PROJECT"];
    NSDateFormatter *df = [[NSDateFormatter alloc] init];
    df.dateFormat = @"yyyyMMdd_HHmmss";
    NSString *stamp = [df stringFromDate:[NSDate date]];
    NSString *projId = [NSString stringWithFormat:@"%@_%@", slug, stamp];

    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:projId];
    NSString *scansDir = [projDir stringByAppendingPathComponent:@"scans"];
    NSFileManager *fm = [NSFileManager defaultManager];
    if (![fm createDirectoryAtPath:scansDir withIntermediateDirectories:YES attributes:nil error:nil]) {
        return NO;
    }

    NSISO8601DateFormatter *iso = [[NSISO8601DateFormatter alloc] init];
    NSDictionary *manifest = @{
        @"id": projId,
        @"name": displayName,
        @"site": site ?: @"",
        @"notes": notes ?: @"",
        @"createdAt": [iso stringFromDate:[NSDate date]]
    };
    NSData *json = [NSJSONSerialization dataWithJSONObject:manifest options:NSJSONWritingPrettyPrinted error:nil];
    if (json) {
        [json writeToFile:[projDir stringByAppendingPathComponent:@"project_manifest.json"] atomically:YES];
    }

    if (outId) *outId = projId;
    return [self openProjectWithId:projId];
}

- (BOOL)openProjectWithId:(NSString *)projectId {
    if (projectId.length == 0) return NO;
    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:projectId];
    NSFileManager *fm = [NSFileManager defaultManager];
    BOOL isDir = NO;
    if (![fm fileExistsAtPath:projDir isDirectory:&isDir] || !isDir) {
        return NO;
    }

    NSString *metaPath = [projDir stringByAppendingPathComponent:@"project_manifest.json"];
    NSDictionary *meta = nil;
    NSData *data = [NSData dataWithContentsOfFile:metaPath];
    if (data) {
        meta = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
    }

    _activeProjectId = [projectId copy];
    _activeProjectName = [(meta[@"name"] ?: projectId) copy];

    NSArray<NSDictionary<NSString *, id> *> *scans = [self listScansInActiveProject];
    if (scans.count > 0) {
        return [self selectScanWithId:scans.firstObject[@"id"]];
    }

    // Create default initial scan for newly opened project
    return [self createAndSelectScanWithName:@"Scan 01" floorLevel:@"Level 01" mode:AVScanAcquisitionModeMobileSlam outScanId:nil];
}

- (NSArray<NSDictionary<NSString *, id> *> *)listScansInActiveProject {
    if (_activeProjectId.length == 0) return @[];
    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:_activeProjectId];
    NSString *scansDir = [projDir stringByAppendingPathComponent:@"scans"];
    NSFileManager *fm = [NSFileManager defaultManager];
    NSArray<NSString *> *entries = [fm contentsOfDirectoryAtPath:scansDir error:nil] ?: @[];
    NSMutableArray<NSDictionary<NSString *, id> *> *result = [NSMutableArray array];

    for (NSString *entry in entries) {
        NSString *scanDir = [scansDir stringByAppendingPathComponent:entry];
        BOOL isDir = NO;
        if (![fm fileExistsAtPath:scanDir isDirectory:&isDir] || !isDir) continue;

        NSString *metaPath = [scanDir stringByAppendingPathComponent:@"scan_manifest.json"];
        NSDictionary *meta = nil;
        NSData *data = [NSData dataWithContentsOfFile:metaPath];
        if (data) {
            meta = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
        }
        [result addObject:@{
            @"id": meta[@"id"] ?: entry,
            @"name": meta[@"name"] ?: entry,
            @"floorLevel": meta[@"floorLevel"] ?: @"Level 01",
            @"mode": meta[@"mode"] ?: @"Mobile SLAM",
            @"createdAt": meta[@"createdAt"] ?: @"",
            @"path": scanDir
        }];
    }

    [result sortUsingComparator:^NSComparisonResult(NSDictionary *a, NSDictionary *b) {
        return [b[@"createdAt"] compare:a[@"createdAt"]];
    }];
    return result;
}

- (BOOL)createAndSelectScanWithName:(NSString *)scanName floorLevel:(NSString *)floorLevel mode:(AVScanAcquisitionMode)mode outScanId:(NSString **)outScanId {
    if (_activeProjectId.length == 0) {
        [self createProjectWithName:@"Default Project" site:@"" notes:@"" outProjectId:nil];
    }
    NSString *displayName = (scanName.length > 0) ? scanName : @"Scan";
    NSString *level = (floorLevel.length > 0) ? floorLevel : @"Level 01";
    NSString *slug = [self sanitizeIdentifier:displayName fallback:@"SCAN"];
    NSDateFormatter *df = [[NSDateFormatter alloc] init];
    df.dateFormat = @"yyyyMMdd_HHmmss";
    NSString *scanId = [NSString stringWithFormat:@"%@_%@", slug, [df stringFromDate:[NSDate date]]];

    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:_activeProjectId];
    NSString *scanDir = [[projDir stringByAppendingPathComponent:@"scans"] stringByAppendingPathComponent:scanId];
    [[NSFileManager defaultManager] createDirectoryAtPath:scanDir withIntermediateDirectories:YES attributes:nil error:nil];

    NSString *modeStr = (mode == AVScanAcquisitionModeTerrestrial) ? @"Terrestrial" : @"Mobile SLAM";
    NSISO8601DateFormatter *iso = [[NSISO8601DateFormatter alloc] init];
    NSDictionary *manifest = @{
        @"id": scanId,
        @"name": displayName,
        @"floorLevel": level,
        @"mode": modeStr,
        @"createdAt": [iso stringFromDate:[NSDate date]]
    };
    NSData *json = [NSJSONSerialization dataWithJSONObject:manifest options:NSJSONWritingPrettyPrinted error:nil];
    if (json) {
        [json writeToFile:[scanDir stringByAppendingPathComponent:@"scan_manifest.json"] atomically:YES];
    }

    if (outScanId) *outScanId = scanId;
    return [self selectScanWithId:scanId];
}

- (BOOL)selectScanWithId:(NSString *)scanId {
    if (_activeProjectId.length == 0 || scanId.length == 0) return NO;
    if (_isScanning) {
        [self stopScanningSession];
    }
    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:_activeProjectId];
    NSString *scanDir = [[projDir stringByAppendingPathComponent:@"scans"] stringByAppendingPathComponent:scanId];
    BOOL isDir = NO;
    if (![[NSFileManager defaultManager] fileExistsAtPath:scanDir isDirectory:&isDir] || !isDir) {
        return NO;
    }

    NSString *metaPath = [scanDir stringByAppendingPathComponent:@"scan_manifest.json"];
    NSDictionary *meta = nil;
    NSData *data = [NSData dataWithContentsOfFile:metaPath];
    if (data) {
        meta = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
    }

    _activeScanId = [scanId copy];
    _activeScanName = [(meta[@"name"] ?: scanId) copy];
    _activeScanFloorLevel = [(meta[@"floorLevel"] ?: @"Level 01") copy];
    _activeProjectDir = [scanDir copy];

    std::lock_guard<std::mutex> lock(_stateMutex);
    _slamEngine.reset();
    _agnosticEngine.reset();
    _synchronizer.reset();
    _poseGraph.clear();
    _scDatabase.clear();
    _cachedGlobalCloud.clear();
    _liveDisplayVoxelIndex.clear();
    _keyframeTraveledDist.clear();
    _poiPhotos.clear();
    _nextKeyframeId = 1;
    _unclosedTrajectoryDistM = 0.0;
    _totalTraveledDistM = 0.0;
    _lastLoopKeyframeId = 0;
    _prevOdomPos = avscan::math::Vec3d(0.0, 0.0, 0.0);
    _hasPrevOdomPos = false;

    return _projectStore.initializeProject(
        scanDir.UTF8String,
        _activeProjectId.UTF8String,
        _activeScanName.UTF8String) ? YES : NO;
}

- (AVCameraAcquisitionMode)preferredCameraModeForActiveProfileUseArkit:(BOOL)useArkit {
    const auto active = avscan::core::DeviceProfileRegistry::instance().activeProfile();
    if ([_selectedCameraSource isEqualToString:@"Built-in Front"]) {
        return AVCameraAcquisitionModeBuiltInFront;
    }
    if (([_selectedCameraSource isEqualToString:@"Dual Front + Rear"] || _dualFrontRearCameraEnabled) &&
        [CameraCaptureManager isDualFrontRearSupported]) {
        return AVCameraAcquisitionModeDualFrontRear;
    }
    if (_selectedCameraSource.length > 0 &&
        ![_selectedCameraSource isEqualToString:@"Auto"] &&
        ![_selectedCameraSource isEqualToString:@"Built-in Rear"] &&
        ![_selectedCameraSource isEqualToString:@"Built-in Rear (ARKit + Depth)"]) {
        [_cameraManager setPreferredExternalCameraName:_selectedCameraSource fallbackIntrinsics:active.default_intrinsics];
        return AVCameraAcquisitionModeExternalUsbUvc;
    }
    if ([_selectedCameraSource isEqualToString:@"Built-in Rear (ARKit + Depth)"]) {
        return AVCameraAcquisitionModeARKitSession;
    }
    if ([_selectedCameraSource isEqualToString:@"Built-in Rear"]) {
        return (_depthEnabled || useArkit) ? AVCameraAcquisitionModeARKitSession : AVCameraAcquisitionModeAVFoundationPure;
    }
    if (active.uses_external_usb_camera) {
        NSString *hint = [NSString stringWithUTF8String:active.preferred_usb_camera_name.c_str()];
        [_cameraManager setPreferredExternalCameraName:hint fallbackIntrinsics:active.default_intrinsics];
        // ScanAR external rig: NEVER open the built-in iPad camera or ARKit
        return AVCameraAcquisitionModeExternalUsbUvc;
    }
    return (_depthEnabled || useArkit) ? AVCameraAcquisitionModeARKitSession : AVCameraAcquisitionModeAVFoundationPure;
}

- (BOOL)isDualFrontRearSupported {
    return [CameraCaptureManager isDualFrontRearSupported];
}

- (BOOL)isNativeLidarDepthSupported {
    return [CameraCaptureManager isNativeLidarDepthSupported];
}

- (NSArray<NSString *> *)availableBuiltInCameras {
    return _cameraManager ? [_cameraManager availableBuiltInCameraNames] : @[@"Built-in Rear"];
}

- (NSString *)gpsStatusSummary {
    if (!_gnssRtkEnabled) return @"OFF";
    uint64_t cnt = _gpsFixCount.load();
    std::lock_guard<std::mutex> vlock(_visualQueueMutex);
    if (cnt == 0 || !_latestGnssFix.valid) {
        return @"iOS CoreLocation GPS: Searching...";
    }
    NSString *hdg = (_latestCompassHeadingDeg >= 0.0)
        ? [NSString stringWithFormat:@" · Hdg %.0f°", _latestCompassHeadingDeg]
        : @"";
    return [NSString stringWithFormat:@"iOS GPS: %.5f, %.5f (±%.1fm%@)",
            _latestGnssFix.latitude_deg, _latestGnssFix.longitude_deg,
            _latestGnssFix.horizontal_sigma_m, hdg];
}

- (NSString *)imuStatusSummary {
    if (!_imuEnabled) return @"OFF";
    const uint64_t hostCnt = _hostImuSampleCount.load();
    const auto pkt = [self currentPacketStats];
    if (pkt.imu_packets_valid > 0 && hostCnt > 0) {
        return [NSString stringWithFormat:@"Airy 200Hz (%llu) + iOS 100Hz (%llu)",
                (unsigned long long)pkt.imu_packets_valid, (unsigned long long)hostCnt];
    }
    if (pkt.imu_packets_valid > 0) {
        return [NSString stringWithFormat:@"Airy 200Hz IMU (%llu pkts)", (unsigned long long)pkt.imu_packets_valid];
    }
    if (_motionManager.isDeviceMotionAvailable) {
        return [NSString stringWithFormat:@"iOS CoreMotion 100Hz IMU (%llu samples)", (unsigned long long)hostCnt];
    }
    return @"No IMU detected";
}

- (NSString *)depthStatusSummary {
    if (!_depthEnabled) return @"OFF";
    const uint64_t dCnt = _cameraManager ? _cameraManager.depthFramesDelivered : 0;
    if ([CameraCaptureManager isNativeLidarDepthSupported]) {
        return (dCnt > 0)
            ? [NSString stringWithFormat:@"Apple LiDAR Depth LIVE (%llu frames)", (unsigned long long)dCnt]
            : @"Apple LiDAR Depth READY (ARKit)";
    }
    return @"ARKit 6-DoF VIO Scale (No native LiDAR on this model)";
}

- (NSString *)multiLidarSyncStatusSummary {
    const auto discIps = _udpReceiver ? _udpReceiver->discoveredSourceIps() : std::vector<std::string>{};
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    size_t enabledExtra = 0;
    for (const auto &c : _extraLidarConfigs) if (c.enabled) enabledExtra++;
    if (enabledExtra == 0 && discIps.size() <= 1) return @"Single LiDAR";
    const uint64_t secCnt = _secLidarFrameCount.load();
    std::lock_guard<std::mutex> lock(_stateMutex);
    auto statuses = _agnosticEngine.getLidarExtrinsicStatuses();
    for (const auto &kv : statuses) {
        if (kv.second.locked) {
            return [NSString stringWithFormat:@"Multi-LiDAR SYNCED (RMSE %.1fmm · %llu frms)",
                    kv.second.rmse_m * 1000.0, (unsigned long long)secCnt];
        }
    }
    if (secCnt > 0) {
        return [NSString stringWithFormat:@"Multi-LiDAR ALIGNING (%llu frms)", (unsigned long long)secCnt];
    }
    return [NSString stringWithFormat:@"%zu Extra LiDAR(s) configured (waiting)", enabledExtra];
}

- (NSArray<NSDictionary<NSString *, id> *> *)allCameraDevicesWithState {
    NSArray<NSDictionary<NSString *, id> *> *all = [_cameraManager discoverAllCameras];
    NSDictionary<NSString *, NSNumber *> *fpsMap = [_cameraManager perCameraMeasuredFps];
    NSMutableArray<NSDictionary<NSString *, id> *> *out = [NSMutableArray arrayWithCapacity:all.count];
    for (NSDictionary *d in all) {
        NSString *nm = d[@"name"] ?: @"Camera";
        BOOL en = [_enabledCameraSet containsObject:nm];
        double fps = [fpsMap[nm] doubleValue];
        [out addObject:@{
            @"name": nm,
            @"isExternal": d[@"isExternal"] ?: @(NO),
            @"enabled": @(en),
            @"fps": @(fps)
        }];
    }
    return out;
}

- (void)setCameraNamed:(NSString *)name enabled:(BOOL)enabled {
    if (name.length == 0) return;
    if (enabled) {
        [_enabledCameraSet addObject:name];
        _primaryCameraEnabled = YES;
    } else {
        [_enabledCameraSet removeObject:name];
        if (_enabledCameraSet.count == 0) _primaryCameraEnabled = NO;
    }
    _dualFrontRearCameraEnabled = ([_enabledCameraSet containsObject:@"Built-in Rear"] &&
                                   [_enabledCameraSet containsObject:@"Built-in Front"]);
    if (_isScanning) {
        if (_enabledCameraSet.count == 0) {
            [_cameraManager stopCapture];
        } else {
            [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames] enableArkitDepth:_depthEnabled];
        }
    }
}

- (NSArray<NSString *> *)enabledCameraNames {
    return [_enabledCameraSet array] ?: @[];
}

- (NSArray<NSString *> *)discoveredLidarIps {
    if (!_udpReceiver) return @[];
    auto ips = _udpReceiver->discoveredSourceIps();
    NSMutableArray<NSString *> *arr = [NSMutableArray arrayWithCapacity:ips.size()];
    for (const auto &ip : ips) {
        [arr addObject:[NSString stringWithUTF8String:ip.c_str()]];
    }
    return arr;
}

- (NSArray<NSDictionary<NSString *, id> *> *)extraLidarConfigsWithStatus {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    std::lock_guard<std::mutex> lock(_stateMutex);
    auto statuses = _agnosticEngine.getLidarExtrinsicStatuses();
    NSMutableArray<NSDictionary<NSString *, id> *> *arr = [NSMutableArray arrayWithCapacity:_extraLidarConfigs.size()];
    for (const auto &c : _extraLidarConfigs) {
        auto fIt = _extraLidarFrameCounts.find(c.id);
        uint64_t frms = (fIt != _extraLidarFrameCounts.end()) ? fIt->second : 0;
        auto sIt = statuses.find(c.id);
        BOOL locked = (sIt != statuses.end() && sIt->second.locked) ? YES : NO;
        double rmseMm = (sIt != statuses.end()) ? (sIt->second.rmse_m * 1000.0) : 0.0;
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:c.id.c_str()],
            @"enabled": @(c.enabled),
            @"ip": [NSString stringWithUTF8String:c.sensor_ip.c_str()],
            @"msopPort": @(c.msop_port),
            @"difopPort": @(c.difop_port),
            @"autoCalib": @(c.auto_calibrate_extrinsic),
            @"frames": @(frms),
            @"locked": @(locked),
            @"rmseMm": @(rmseMm)
        }];
    }
    return arr;
}

- (void)addExtraLidarConfig {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    size_t idx = _extraLidarConfigs.size() + 2;
    IosExtraLidarConfig cfg;
    cfg.id = "lidar_" + std::to_string(idx);
    cfg.enabled = true;
    cfg.sensor_ip = "192.168.1." + std::to_string(199 + idx);
    cfg.msop_port = static_cast<uint16_t>(6698 + idx);  // 6700, 6701, ... (no collision with 6699!)
    cfg.difop_port = static_cast<uint16_t>(7787 + idx); // 7789, 7790, ...
    cfg.imu_port = static_cast<uint16_t>(6687 + idx);
    cfg.auto_calibrate_extrinsic = true;
    _extraLidarConfigs.push_back(cfg);
    _secondaryLidarEnabled = YES;
}

- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                      autoCalib:(BOOL)autoCalib {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    if (index >= _extraLidarConfigs.size()) return;
    auto &c = _extraLidarConfigs[index];
    c.enabled = enabled ? true : false;
    if (ip.length > 0) c.sensor_ip = ip.UTF8String;
    if (msopPort > 0) c.msop_port = msopPort;
    if (difopPort > 0) c.difop_port = difopPort;
    c.auto_calibrate_extrinsic = autoCalib ? true : false;
    bool anyEn = false;
    for (const auto &e : _extraLidarConfigs) if (e.enabled) anyEn = true;
    _secondaryLidarEnabled = anyEn ? YES : NO;
}

- (void)removeExtraLidarAtIndex:(NSUInteger)index {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    if (index >= _extraLidarConfigs.size()) return;
    _extraLidarConfigs.erase(_extraLidarConfigs.begin() + static_cast<ptrdiff_t>(index));
    bool anyEn = false;
    for (const auto &e : _extraLidarConfigs) if (e.enabled) anyEn = true;
    _secondaryLidarEnabled = anyEn ? YES : NO;
}

- (void)resetLidarAutoCalibrationForId:(NSString *)lidarId {
    std::lock_guard<std::mutex> lock(_stateMutex);
    _agnosticEngine.resetLidarExtrinsicCalibration(lidarId ? lidarId.UTF8String : "");
}

- (void)refreshDetectedHardware {
    if (avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors) {
        if (_udpReceiver && !_udpReceiver->isRunning()) {
            _udpReceiver->start();
        }
    }
}

- (NSString *)detectedSensorsInventorySummary {
    NSMutableArray<NSString *> *lines = [NSMutableArray array];
    NSArray<NSString *> *builtIn = [self availableBuiltInCameras];
    [lines addObject:[NSString stringWithFormat:@"• Built-in Cameras: %@", [builtIn componentsJoinedByString:@", "]]];
    [lines addObject:[NSString stringWithFormat:@"• Built-in IMU: %@",
                      _motionManager.isDeviceMotionAvailable ? @"iOS CoreMotion 100Hz (Available)" : @"Unavailable"]];
    [lines addObject:[NSString stringWithFormat:@"• Built-in Positioning: %@", [self gpsStatusSummary]]];
    [lines addObject:[NSString stringWithFormat:@"• Built-in Depth: %@", [self depthStatusSummary]]];
    NSString *usbDiag = _cameraManager ? [_cameraManager externalUsbDiagnosticSummary] : @"UVC unavailable";
    [lines addObject:[NSString stringWithFormat:@"• External USB-C Cameras: %@", usbDiag]];
    auto pkt = [self currentPacketStats];
    NSArray<NSString *> *discIps = [self discoveredLidarIps];
    NSString *ipList = (discIps.count > 0) ? [discIps componentsJoinedByString:@", "] : @"None yet";
    [lines addObject:[NSString stringWithFormat:@"• Primary LiDAR: %@ (IPs seen: %@)",
                      pkt.msop_packets_valid > 0
                          ? [NSString stringWithFormat:@"LIVE (%llu pkts)", (unsigned long long)pkt.msop_packets_valid]
                          : @"Waiting / Offline",
                      ipList]];
    [lines addObject:[NSString stringWithFormat:@"• Multi-LiDAR Sync: %@", [self multiLidarSyncStatusSummary]]];
    return [lines componentsJoinedByString:@"\n"];
}

- (NSInteger)airyEnvironmentMode {
    if (!_udpReceiver) return 0;
    return static_cast<NSInteger>(_udpReceiver->environmentMode());
}

- (NSString *)applyAiryEnvironmentMode:(NSInteger)mode {
    if (!_udpReceiver) return @"Airy offline";
    auto m = avscan::sensors::AiryEnvironmentMode::INDOOR_SURVEY;
    if (mode == 1) m = avscan::sensors::AiryEnvironmentMode::OUTDOOR_FOLIAGE;
    else if (mode == 2) m = avscan::sensors::AiryEnvironmentMode::DRONE_HIGH_SPEED;
    std::string status;
    _udpReceiver->applyEnvironmentMode(m, status);
    return [NSString stringWithUTF8String:status.c_str()];
}

- (NSString *)liveAiryModeSummary {
    if (!_udpReceiver) return @"Indoor/Survey";
    return [NSString stringWithUTF8String:_udpReceiver->liveAiryModeSummary().c_str()];
}

- (NSString *)licenseBadgeLabel {
    return [NSString stringWithUTF8String:avscan::licensing::LicenseManager::instance().shortBadgeLabel().c_str()];
}

- (NSString *)licenseStatusSummary {
    return [NSString stringWithUTF8String:avscan::licensing::LicenseManager::instance().statusSummary().c_str()];
}

- (NSString *)lastLicenseNotice {
    return _lastLicenseNotice ?: @"";
}

- (NSString *)hostDeviceId {
    return [NSString stringWithUTF8String:avscan::licensing::LicenseManager::instance().hostDeviceId().c_str()];
}

- (BOOL)activateLicenseKey:(NSString *)key email:(NSString *)email provider:(NSString *)provider outMessage:(NSString **)outMessage {
    std::string msg;
    bool ok = avscan::licensing::LicenseManager::instance().activateProductKey(
        key ? key.UTF8String : "",
        email ? email.UTF8String : "",
        provider ? provider.UTF8String : "product_key",
        msg);
    if (ok) {
        _lastLicenseNotice = @"";
        if (avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors &&
            _udpReceiver && !_udpReceiver->isRunning()) {
            _udpReceiver->start();
        }
    }
    if (outMessage) *outMessage = [NSString stringWithUTF8String:msg.c_str()];
    return ok ? YES : NO;
}

- (void)claimOnlineLicenseKey:(NSString *)key
                        email:(NSString *)email
                     provider:(NSString *)provider
                   completion:(void (^)(BOOL ok, NSString *message))completion {
    NSString *trimmed = [(key ?: @"") stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
    // Instant offline path for signed permanent Founder / Partner complimentary keys (AVCOMP-...)
    if ([[trimmed uppercaseString] hasPrefix:@"AVCOMP-"]) {
        NSString *msg = nil;
        BOOL ok = [self activateLicenseKey:trimmed email:email provider:(provider ?: @"comp_grant") outMessage:&msg];
        dispatch_async(dispatch_get_main_queue(), ^{
            if (completion) completion(ok, msg ?: @"");
        });
        return;
    }

    NSURL *url = [NSURL URLWithString:@"https://fqrwessipldqmijkkkrc.supabase.co/functions/v1/av-scan-license/claim"];
    NSMutableURLRequest *req = [NSMutableURLRequest requestWithURL:url];
    req.HTTPMethod = @"POST";
    req.timeoutInterval = 10.0;
    [req setValue:@"application/json" forHTTPHeaderField:@"Content-Type"];

    NSDictionary *payload = @{
        @"product_key": trimmed,
        @"host_device_id": [self hostDeviceId],
        @"platform": @"iOS",
        @"account_email": (email ?: @""),
        @"auth_provider": (provider ?: @"product_key")
    };
    req.HTTPBody = [NSJSONSerialization dataWithJSONObject:payload options:0 error:nil];

    AVScanCoreBridge * __weak weakSelf = self;
    NSURLSessionDataTask *task = [[NSURLSession sharedSession] dataTaskWithRequest:req completionHandler:^(NSData *data, NSURLResponse *resp, NSError *err) {
        (void)resp;
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        if (err || !data) {
            NSString *m = [NSString stringWithFormat:@"Could not reach AV Scan license server (%@). Check internet connection or enter an offline AVCOMP key.", err.localizedDescription ?: @"offline"];
            dispatch_async(dispatch_get_main_queue(), ^{ if (completion) completion(NO, m); });
            return;
        }
        NSDictionary *json = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
        if (![json isKindOfClass:[NSDictionary class]] || ![json[@"ok"] boolValue] || ![json[@"lease"] isKindOfClass:[NSDictionary class]]) {
            NSString *errMsg = ([json isKindOfClass:[NSDictionary class]] && json[@"error"]) ? [json[@"error"] description] : @"License claim rejected by server.";
            dispatch_async(dispatch_get_main_queue(), ^{ if (completion) completion(NO, errMsg); });
            return;
        }
        NSDictionary *l = json[@"lease"];
        avscan::licensing::LicenseLease lease{};
        lease.account_email = [(l[@"account_email"] ?: @"") UTF8String];
        lease.auth_provider = [(l[@"auth_provider"] ?: @"server_claim") UTF8String];
        lease.product_key = [(l[@"product_key"] ?: trimmed) UTF8String];
        NSString *planStr = l[@"plan_id"] ?: @"AV_SCAN_FREE";
        if ([planStr isEqualToString:@"AV_SCAN_HARDWARE"]) lease.plan_id = avscan::licensing::LicensePlanId::AV_SCAN_HARDWARE;
        else if ([planStr isEqualToString:@"AV_SCAN_UNIVERSAL"]) lease.plan_id = avscan::licensing::LicensePlanId::AV_SCAN_UNIVERSAL;
        else if ([planStr isEqualToString:@"AV_SLAM_OEM"]) lease.plan_id = avscan::licensing::LicensePlanId::AV_SLAM_OEM;
        else if ([planStr isEqualToString:@"AV_SCAN_HUB_BOUND"]) lease.plan_id = avscan::licensing::LicensePlanId::AV_SCAN_HUB_BOUND;
        else if ([planStr isEqualToString:@"AV_SCAN_COMP_UNLIMITED"]) lease.plan_id = avscan::licensing::LicensePlanId::AV_SCAN_COMP_UNLIMITED;
        else lease.plan_id = avscan::licensing::LicensePlanId::AV_SCAN_FREE;
        lease.is_founders_100 = [l[@"is_founders_100"] boolValue];
        lease.is_permanent_comp = [l[@"is_permanent_comp"] boolValue];
        lease.is_scanhub_exempt = [l[@"is_scanhub_exempt"] boolValue];
        lease.comp_grant_label = [(l[@"comp_grant_label"] ?: @"") UTF8String];
        lease.host_device_id = [(l[@"host_device_id"] ?: [strongSelf hostDeviceId]) UTF8String];
        lease.issued_utc_sec = [l[@"issued_utc_sec"] longLongValue];
        lease.lease_expires_utc_sec = [l[@"lease_expires_utc_sec"] longLongValue];
        lease.subscription_paid_through_utc_sec = [l[@"subscription_paid_through_utc_sec"] longLongValue];
        lease.registered_scanar_count = [l[@"registered_scanar_count"] unsignedIntValue];
        lease.monthly_devices_used = [l[@"monthly_devices_used"] unsignedIntValue];
        lease.monthly_devices_limit = [l[@"monthly_devices_limit"] unsignedIntValue];
        lease.signature_hex = [(l[@"signature_hex"] ?: @"") UTF8String];

        std::string outMsg;
        bool ok = avscan::licensing::LicenseManager::instance().applySignedServerLease(lease, outMsg);
        if (ok) strongSelf->_lastLicenseNotice = @"";
        NSString *nsMsg = [NSString stringWithUTF8String:outMsg.c_str()];
        dispatch_async(dispatch_get_main_queue(), ^{ if (completion) completion(ok ? YES : NO, nsMsg); });
    }];
    [task resume];
}

- (NSString *)exportDiagnosticReport {
    NSString *path = [[self projectsRootDirectory] stringByAppendingPathComponent:@"av_scan_diagnostics.txt"];
    auto pkt = [self currentPacketStats];
    NSString *report = [NSString stringWithFormat:
        @"AV Scan Diagnostic Report (User-Consented)\n"
        @"App Version: 1.0.0 (iOS/iPadOS)\n"
        @"Host ID: %@\n"
        @"License: %@\n"
        @"Active Rig: %@\n"
        @"Sensors: %@\n"
        @"Airy Mode: %@\n"
        @"Airy Packets: MSOP=%llu DIFOP=%llu IMU=%llu\n"
        @"Camera: %@ (%.1f FPS)\n",
        [self hostDeviceId],
        [self licenseStatusSummary],
        [self activeDeviceProfileDisplayName],
        [self sensorConfigSummary],
        [self liveAiryModeSummary],
        (unsigned long long)pkt.msop_packets_valid,
        (unsigned long long)pkt.difop_packets_valid,
        (unsigned long long)pkt.imu_packets_valid,
        [self cameraStatusSummary],
        [self cameraMeasuredFps]];
    [report writeToFile:path atomically:YES encoding:NSUTF8StringEncoding error:nil];
    return path;
}

- (void)signOutLicense {
    avscan::licensing::LicenseManager::instance().signOutToFree();
}

- (NSString *)optimizeSensorsPreserveDisabled:(BOOL)preserveDisabled {
    NSArray<NSDictionary<NSString *, id> *> *allCams = [_cameraManager discoverAllCameras];
    const bool allowExt = avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors;
    if (!preserveDisabled) {
        _lidarEnabled = YES;
        _primaryCameraEnabled = YES;
        _depthEnabled = YES;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        [_enabledCameraSet removeAllObjects];
        // Enable Built-in Rear + every connected external USB-C camera (if licensed), or Front+Rear
        for (NSDictionary *c in allCams) {
            NSString *nm = c[@"name"];
            BOOL isExt = [c[@"isExternal"] boolValue];
            if (isExt && allowExt) {
                [_enabledCameraSet addObject:nm];
            } else if ([nm isEqualToString:@"Built-in Rear"]) {
                [_enabledCameraSet addObject:nm];
            }
        }
        if (_enabledCameraSet.count == 1 && [CameraCaptureManager isDualFrontRearSupported]) {
            [_enabledCameraSet addObject:@"Built-in Front"];
        }
        if (_enabledCameraSet.count == 0) {
            [_enabledCameraSet addObject:@"Built-in Rear"];
        }
    }
    _dualFrontRearCameraEnabled = ([_enabledCameraSet containsObject:@"Built-in Rear"] &&
                                   [_enabledCameraSet containsObject:@"Built-in Front"]);
    _primaryGeometryMode = _lidarEnabled ? 0 : (_depthEnabled ? 2 : 3);
    if (_isScanning) {
        if (!_primaryCameraEnabled || _enabledCameraSet.count == 0) {
            [_cameraManager stopCapture];
        } else {
            [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames] enableArkitDepth:_depthEnabled];
        }
    }
    return [NSString stringWithFormat:@"Optimized: %@", [self sensorConfigSummary]];
}

- (NSString *)sensorConfigSummary {
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    if (_lidarEnabled) {
        size_t extraOn = 0;
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            for (const auto &c : _extraLidarConfigs) if (c.enabled) extraOn++;
        }
        if (extraOn > 0) {
            [parts addObject:[NSString stringWithFormat:@"%zu× LiDAR", extraOn + 1]];
        } else {
            [parts addObject:@"LiDAR"];
        }
    }
    if (_primaryCameraEnabled && _enabledCameraSet.count > 0) {
        [parts addObject:[NSString stringWithFormat:@"%lu Cam (%@)",
                          (unsigned long)_enabledCameraSet.count,
                          [[_enabledCameraSet array] componentsJoinedByString:@" + "]]];
    }
    if (_depthEnabled) [parts addObject:@"Depth"];
    if (_imuEnabled) [parts addObject:@"IMU"];
    if (_gnssRtkEnabled) [parts addObject:@"GPS/RTK"];
    if (parts.count == 0) return @"All Sensors OFF";
    return [parts componentsJoinedByString:@" · "];
}

- (void)resetAutoCalibration {
    const auto active = avscan::core::DeviceProfileRegistry::instance().activeProfile();
    if (active.uses_external_usb_camera) {
        // ScanAR external rig is physically decoupled from iPad's built-in camera/ARKit;
        // re-seed from empirically validated ScanAR V4 336L+Airy extrinsics for DirectVLCalib refinement.
        _forceScratchAutoCalib = NO;
        auto ext = avscan::core::DeviceProfileRegistry::instance().activeExtrinsics();
        [self applyCalibrationProfile:ext];
        _autoCalibrator.seedFromMountProfile(ext);
        return;
    }
    _forceScratchAutoCalib = YES;
    _autoCalibrator.reset();
    std::lock_guard<std::mutex> lock(_stateMutex);
    _calibProfile.verified = false;
    _calibProfile.confidence_score = 0.0;
    _slamEngine.setVisualFusionEnabled(false);
    _slamEngine.setExtrinsicCalibration(_calibProfile);
    _agnosticEngine.coreEngine().setVisualFusionEnabled(false);
    _agnosticEngine.setExtrinsicCalibration(_calibProfile);
}

- (BOOL)createOrOpenProjectWithId:(NSString *)projectId name:(NSString *)projectName {
    NSArray<NSDictionary<NSString *, id> *> *existing = [self listProjects];
    if (existing.count > 0) {
        return [self openProjectWithId:existing.firstObject[@"id"]];
    }
    return [self createProjectWithName:(projectName.length > 0 ? projectName : @"Project 001")
                                  site:@"Default Site"
                                 notes:@""
                          outProjectId:nil];
}

- (BOOL)startScanningSessionWithAutoCalib:(BOOL)autoCalib {
    if (_isScanning) return YES;

    const auto active = avscan::core::DeviceProfileRegistry::instance().activeProfile();
    // Only run blind from-scratch ARKit Hand-Eye discovery when explicitly requested via
    // "Reset & Re-Run Auto-Calib" on a built-in iPad/iPhone camera rig (never on ScanAR external USB rig).
    if (autoCalib && _forceScratchAutoCalib && !active.uses_external_usb_camera) {
        _autoCalibrator.reset();
        _autoCalibActive.store(true);
        {
            std::lock_guard<std::mutex> lock(_stateMutex);
            _calibProfile.verified = false;
            _calibProfile.confidence_score = 0.0;
        }
        return [self startScanningSessionWithVisualFusion:NO useArkitCamera:YES];
    }

    // Standard Profile-First Mode (iPad rigs & ScanAR V4 Airy + USB Gemini 336L):
    // Respect the active Device Mount Profile immediately from Frame 1 so RGB colorization engages
    // on 100% of scans, while bounded online DirectVLCalib trims any small offset.
    avscan::core::ExtrinsicCalibrationProfile activeSeed;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        if (!_calibProfile.verified) {
            _calibProfile = avscan::core::DeviceProfileRegistry::instance().activeExtrinsics();
        }
        _calibProfile.verified = true;
        activeSeed = _calibProfile;
    }
    _autoCalibrator.seedFromMountProfile(activeSeed);
    _autoCalibActive.store(true);

    // Pure LIO geometry + active rig camera (ARKit+Native Depth / AVFoundation built-in for iPad mounts, External USB UVC for ScanAR 336L)
    const BOOL wantArkit = (!active.uses_external_usb_camera && _depthEnabled && !_dualFrontRearCameraEnabled) ? YES : NO;
    return [self startScanningSessionWithVisualFusion:NO useArkitCamera:wantArkit];
}

- (BOOL)startScanningSessionWithVisualFusion:(BOOL)enableVisual useArkitCamera:(BOOL)useArkit {
    if (_isScanning) return YES;
    if (!_activeProjectDir) {
        [self createOrOpenProjectWithId:@"PROJECT_001" name:@"AV Scan Level 01"];
    }

    // Clear stale disk submap chunks from any prior run in this same scan slot so WAL/chunks stay consistent
    NSFileManager *fm = [NSFileManager defaultManager];
    NSString *chunksDir = [_activeProjectDir stringByAppendingPathComponent:@"chunks"];
    NSArray<NSString *> *oldChunks = [fm contentsOfDirectoryAtPath:chunksDir error:nil];
    for (NSString *entry in oldChunks) {
        if ([entry hasPrefix:@"submap_"] && [entry hasSuffix:@".bin"]) {
            [fm removeItemAtPath:[chunksDir stringByAppendingPathComponent:entry] error:nil];
        }
    }
    // Also clear stale synthesized virtual station panos so a new scan never shares old panos
    NSString *panosDir = [_activeProjectDir stringByAppendingPathComponent:@"panos"];
    NSArray<NSString *> *oldPanos = [fm contentsOfDirectoryAtPath:panosDir error:nil];
    for (NSString *entry in oldPanos) {
        if ([entry hasPrefix:@"st_"] && [entry hasSuffix:@".png"]) {
            [fm removeItemAtPath:[panosDir stringByAppendingPathComponent:entry] error:nil];
        }
    }

    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        // Clean session state so previous scan velocity, poses, and stale voxels never bleed into a new scan
        _slamEngine.reset();
        _agnosticEngine.reset();
        _synchronizer.reset();
        _poseGraph.clear();
        _scDatabase.clear();
        _cachedGlobalCloud.clear();
        _liveDisplayVoxelIndex.clear();
        _keyframeTraveledDist.clear();
        _nextKeyframeId = 1;
        _unclosedTrajectoryDistM = 0.0;
        _totalTraveledDistM = 0.0;
        _lastLoopKeyframeId = 0;
        _prevOdomPos = avscan::math::Vec3d(0.0, 0.0, 0.0);
        _hasPrevOdomPos = false;
        _visualFrameCount = 0;
        _hasVisualKeyframePos = false;
        _usingVisualOnlyMode.store(!_lidarEnabled);
        _usingMultiLidarAgnostic.store(false);
        _lastLidarArrivalSec.store(_lidarEnabled ? CACurrentMediaTime() : 0.0);
        _lastAiryImuArrivalSec.store(0.0);
        _secLidarFrameCount.store(0);
        _hostImuSampleCount.store(0);
        _gnssProcessor.reset();
        {
            std::lock_guard<std::mutex> vlock(_visualQueueMutex);
            _hostImuBuffer.clear();
            _extraCameraLatest.clear();
            _hasNewVisualRgb = false;
            _hasNewSecondaryRgb = false;
            _hasNewIosDepth = false;
            _hasNewGnssFix = false;
        }
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            _extraLidarLatest.clear();
            _extraLidarFrameCounts.clear();
        }

        _projectStore.initializeProject(
            _activeProjectDir.UTF8String,
            (_activeProjectId ?: @"PROJECT_001").UTF8String,
            (_activeScanName ?: @"Scan 01").UTF8String);

        _slamEngine.setFactoryCalibration(_factoryCalib);
        _slamEngine.setVisualFusionEnabled(enableVisual ? true : false);
        _slamEngine.setExtrinsicCalibration(_calibProfile);
        _agnosticEngine.coreEngine().setFactoryCalibration(_factoryCalib);
        _agnosticEngine.coreEngine().setVisualFusionEnabled(enableVisual ? true : false);
        _agnosticEngine.setExtrinsicCalibration(_calibProfile);
        _synchronizer.setCalibratedCameraTimeOffset(_calibProfile.camera_time_offset_sec);
    }
    _resourceController.setOperatingMode(avscan::core::OperatingMode::MAPPING_DENSE);

    const bool allowExt = avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors;
    _lastLicenseNotice = @"";
    if (!allowExt) {
        // Free tier: native iPad/iPhone Front+Rear cameras, iOS LiDAR/ARKit depth, and CoreMotion IMU are allowed.
        // External Ethernet Airy & external USB-C cameras require a paid or permanent comp license.
        if (_lidarEnabled) {
            auto chk = avscan::licensing::LicenseManager::instance().checkSensorEntitlement(
                avscan::licensing::SensorOrigin::EXTERNAL_AV, "RoboSense Airy LiDAR");
            _lastLicenseNotice = [NSString stringWithUTF8String:chk.upgrade_prompt.c_str()];
        }
        _usingVisualOnlyMode.store(true);
        _lastLidarArrivalSec.store(0.0);
    } else {
        NSString *rawPath = [_activeProjectDir stringByAppendingPathComponent:@"raw_capture.avraw"];
        _udpReceiver->startRawRecording(rawPath.UTF8String);
        if (!_udpReceiver->isRunning()) {
            _udpReceiver->start();
        }

        // Start dedicated UDP receivers ONLY for extra LiDARs on distinct non-colliding ports
        // (Any extra LiDAR sharing primary port 6699 is automatically demuxed by source IP inside _udpReceiver!)
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            for (auto &rx : _extraLidarReceivers) { if (rx) rx->stop(); }
            _extraLidarReceivers.clear();
            if (_lidarEnabled) {
                for (const auto &cfg : _extraLidarConfigs) {
                    if (!cfg.enabled) continue;
                    if (cfg.msop_port == _netConfig.msop_port) continue; // Handled zero-collision by primary demux!
                    avscan::sensors::AiryNetworkConfig secCfg = _netConfig;
                    secCfg.sensor_ip = cfg.sensor_ip;
                    secCfg.msop_port = cfg.msop_port;
                    secCfg.difop_port = cfg.difop_port;
                    secCfg.imu_port = cfg.imu_port;
                    auto rx = std::make_unique<avscan::sensors::AiryUdpReceiver>(secCfg);
                    std::string lidId = cfg.id;
                    AVScanCoreBridge * __weak weakSelf = self;
                    rx->setCallbacks(
                        [weakSelf, lidId](const avscan::core::LidarFrame &secFrame) {
                            AVScanCoreBridge *strongSelf = weakSelf;
                            if (!strongSelf) return;
                            std::lock_guard<std::mutex> lk(strongSelf->_secLidarMutex);
                            strongSelf->_extraLidarLatest[lidId] = secFrame;
                            strongSelf->_extraLidarFrameCounts[lidId]++;
                            strongSelf->_secLidarFrameCount.fetch_add(1);
                        },
                        [](const avscan::core::ImuMeasurement &) {},
                        [](const avscan::core::AiryFactoryCalibration &) {});
                    rx->start();
                    _extraLidarReceivers.push_back(std::move(rx));
                }
            }
        }
    }

    // Start built-in iOS CoreLocation GPS + Compass Positioning (Free Tier native sensor + external RTK fallback)
    if (_gnssRtkEnabled) {
        dispatch_async(dispatch_get_main_queue(), ^{
            if (self->_locationManager) {
                [self->_locationManager requestWhenInUseAuthorization];
                [self->_locationManager startUpdatingLocation];
                if ([CLLocationManager headingAvailable]) {
                    [self->_locationManager startUpdatingHeading];
                }
            }
        });
    }

    _scanStartHostTime = CACurrentMediaTime();
    _scanStartCamFrames = _cameraManager.framesDelivered;
    _cameraWatchdogKicked = NO;

    if (_primaryCameraEnabled && _enabledCameraSet.count > 0) {
        NSMutableArray<NSString *> *allowedCams = [NSMutableArray array];
        for (NSString *cn in _enabledCameraSet) {
            BOOL isExt = ![cn hasPrefix:@"Built-in"];
            if (isExt && !allowExt) {
                auto chk = avscan::licensing::LicenseManager::instance().checkSensorEntitlement(
                    avscan::licensing::SensorOrigin::EXTERNAL_AV, cn.UTF8String);
                if (_lastLicenseNotice.length == 0) {
                    _lastLicenseNotice = [NSString stringWithUTF8String:chk.upgrade_prompt.c_str()];
                }
                continue;
            }
            [allowedCams addObject:cn];
        }
        if (allowedCams.count == 0) [allowedCams addObject:@"Built-in Rear"];
        [_cameraManager startCaptureWithCameraNames:allowedCams enableArkitDepth:_depthEnabled];
    }

    // Start 100Hz iPad/iPhone built-in CoreMotion IMU so camera-only (LiDAR-less) VIO works standalone!
    if (_imuEnabled && _motionManager.isDeviceMotionAvailable) {
        _motionManager.deviceMotionUpdateInterval = 0.01; // 100 Hz
        AVScanCoreBridge * __weak weakSelf = self;
        [_motionManager startDeviceMotionUpdatesToQueue:_imuQueue withHandler:^(CMDeviceMotion *motion, NSError *error) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !motion || error || !strongSelf->_imuEnabled) return;
            avscan::core::ImuMeasurement imu;
            const double nowSec = CACurrentMediaTime();
            imu.timestamp_sec = nowSec;
            imu.gyro_rads = avscan::math::Vec3d(
                motion.rotationRate.x, motion.rotationRate.y, motion.rotationRate.z);
            imu.accel_mps2 = avscan::math::Vec3d(
                (motion.gravity.x + motion.userAcceleration.x) * 9.80665,
                (motion.gravity.y + motion.userAcceleration.y) * 9.80665,
                (motion.gravity.z + motion.userAcceleration.z) * 9.80665);
            strongSelf->_hostImuSampleCount.fetch_add(1);
            // If primary LiDAR is active without its own IMU stream (>0.5s gap), feed iOS 100Hz IMU to synchronizer
            if (strongSelf->_lidarEnabled && (nowSec - strongSelf->_lastAiryImuArrivalSec.load()) > 0.5 &&
                !strongSelf->_isTerrestrialStationActive) {
                strongSelf->_synchronizer.pushImu(imu, nowSec);
            }
            std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
            if (strongSelf->_hostImuBuffer.size() > 400) {
                strongSelf->_hostImuBuffer.erase(strongSelf->_hostImuBuffer.begin(),
                                                 strongSelf->_hostImuBuffer.begin() + 200);
            }
            strongSelf->_hostImuBuffer.push_back(imu);
        }];
    }

    _isScanning = YES;
    _workerRunning.store(true);
    _slamWorkerThread = std::thread([self]() {
        [self slamProcessingLoop];
    });
    return YES;
}

- (void)stopScanningSession {
    _isScanning = NO;
    _autoCalibActive.store(false);
    if (_workerRunning.exchange(false)) {
        if (_slamWorkerThread.joinable()) {
            _slamWorkerThread.join();
        }
    }
    if (_motionManager.isDeviceMotionActive) {
        [_motionManager stopDeviceMotionUpdates];
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        if (self->_locationManager) {
            [self->_locationManager stopUpdatingLocation];
            [self->_locationManager stopUpdatingHeading];
        }
    });
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        for (auto &rx : _extraLidarReceivers) { if (rx) rx->stop(); }
        _extraLidarReceivers.clear();
    }
    [_cameraManager stopCapture];
    _udpReceiver->stopRawRecording();
}

- (void)slamProcessingLoop {
    while (_workerRunning.load()) {
        if (_isSlamPausedForStation) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        // Camera engagement watchdog: if 2.5 s have elapsed since Start Scan with zero RGB frames delivered,
        // automatically re-engage the operator's selected cameras (without ARKit contention).
        if (!_cameraWatchdogKicked && _scanStartHostTime > 0.0 &&
            (CACurrentMediaTime() - _scanStartHostTime) > 2.5) {
            if (_cameraManager.framesDelivered == _scanStartCamFrames && _cameraManager.cameraAuthorized &&
                _primaryCameraEnabled && _enabledCameraSet.count > 0) {
                _cameraWatchdogKicked = YES;
                [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames] enableArkitDepth:NO];
            } else if (_cameraManager.framesDelivered > _scanStartCamFrames) {
                _cameraWatchdogKicked = YES;
            }
        }

        avscan::sync::SyncBundle bundle;
        bool hasLidarBundle = _lidarEnabled && _synchronizer.popSyncBundle(bundle);
        if (!hasLidarBundle) {
            // Standalone iOS Visual-Inertial / Native Apple LiDAR Depth / Dual-Cam / GPS SLAM when external LiDAR is OFF or absent > 1.5 s
            const double nowSec = CACurrentMediaTime();
            const bool lidarAbsent = (!_lidarEnabled) || ((nowSec - _lastLidarArrivalSec.load()) > 1.5);
            if (lidarAbsent && (_primaryCameraEnabled || _depthEnabled)) {
                avscan::slam::UniversalSensorBundle agBundle;
                bool gotInput = false;
                auto ensureGray = [](avscan::core::RgbFrame &f) {
                    if (f.gray_bytes.empty() && f.rgb_bytes.size() >= 3) {
                        const size_t nPx = f.rgb_bytes.size() / 3;
                        f.gray_bytes.resize(nPx);
                        for (size_t i = 0; i < nPx; ++i) {
                            f.gray_bytes[i] = static_cast<uint8_t>(
                                (77u * f.rgb_bytes[i * 3 + 0] +
                                 150u * f.rgb_bytes[i * 3 + 1] +
                                 29u * f.rgb_bytes[i * 3 + 2]) >> 8);
                        }
                    }
                };
                {
                    std::lock_guard<std::mutex> vlock(_visualQueueMutex);
                    const bool hasPrimary = _hasNewVisualRgb && (!_latestVisualRgb.rgb_bytes.empty() || !_latestVisualRgb.gray_bytes.empty());
                    const bool hasSecondary = _dualFrontRearCameraEnabled && _hasNewSecondaryRgb &&
                                              (!_latestSecondaryRgb.rgb_bytes.empty() || !_latestSecondaryRgb.gray_bytes.empty());
                    const bool hasAnyExtraCam = !_extraCameraLatest.empty();
                    const bool hasDepth = _depthEnabled && _hasNewIosDepth && _latestIosDepthFrame.valid();

                    if (hasPrimary || hasSecondary || hasAnyExtraCam || hasDepth) {
                        if (hasPrimary) {
                            avscan::core::RgbFrame rgbCopy = _latestVisualRgb;
                            ensureGray(rgbCopy);
                            agBundle.timestamp_sec = rgbCopy.timestamp_sec;
                            agBundle.rgb_frame = std::move(rgbCopy);
                            _hasNewVisualRgb = false;
                        } else if (hasSecondary) {
                            avscan::core::RgbFrame frontCopy = _latestSecondaryRgb;
                            ensureGray(frontCopy);
                            agBundle.timestamp_sec = frontCopy.timestamp_sec;
                            agBundle.rgb_frame = std::move(frontCopy);
                            _hasNewSecondaryRgb = false;
                        } else if (hasAnyExtraCam) {
                            auto it = _extraCameraLatest.begin();
                            avscan::core::RgbFrame extCopy = std::move(it->second);
                            _extraCameraLatest.erase(it);
                            ensureGray(extCopy);
                            agBundle.timestamp_sec = extCopy.timestamp_sec;
                            agBundle.rgb_frame = std::move(extCopy);
                        }
                        // Attach ALL additional live cameras (e.g. Front + External USB-C 336L alongside Rear!)
                        for (auto &kv : _extraCameraLatest) {
                            if (kv.second.rgb_bytes.empty() && kv.second.gray_bytes.empty()) continue;
                            avscan::slam::ExtrinsicRgbInput extraCam;
                            extraCam.sensor_id = kv.first;
                            extraCam.frame = std::move(kv.second);
                            ensureGray(extraCam.frame);
                            extraCam.T_cam_lidar = (kv.first == "Built-in Front")
                                ? avscan::math::SE3d(avscan::math::SO3d::exp(avscan::math::Vec3d(0.0, 0.0, 3.14159265358979323846)),
                                                     avscan::math::Vec3d(0.0, 0.0, 0.0))
                                : _calibProfile.T_cam_lidar;
                            agBundle.extra_rgb_frames.push_back(std::move(extraCam));
                        }
                        _extraCameraLatest.clear();
                        if (hasDepth) {
                            if (agBundle.timestamp_sec <= 0.0) {
                                agBundle.timestamp_sec = _latestIosDepthFrame.timestamp_sec;
                            }
                            agBundle.depth_frame = _latestIosDepthFrame;
                            _hasNewIosDepth = false;
                        }
                        if (_imuEnabled && !_hostImuBuffer.empty()) {
                            agBundle.imu_measurements = std::move(_hostImuBuffer);
                            _hostImuBuffer.clear();
                        }
                        if (_gnssRtkEnabled && _hasNewGnssFix && _latestGnssFix.valid) {
                            agBundle.gnss_fix = _latestGnssFix;
                            _hasNewGnssFix = false;
                        }
                        gotInput = true;
                    }
                }
                if (gotInput) {
                    _usingVisualOnlyMode.store(true);
                    avscan::core::LidarFrame deskewedBody;
                    avscan::core::LidarFrame worldFrame;
                    avscan::slam::EstimatorMetrics metrics;
                    std::lock_guard<std::mutex> lock(_stateMutex);
                    if (_agnosticEngine.processUniversalBundle(agBundle, deskewedBody, worldFrame, metrics)) {
                        auto state = _agnosticEngine.getCurrentState();
                        if (_hasPrevOdomPos) {
                            const double stepDist = (state.T_world_body.t - _prevOdomPos).norm();
                            if (stepDist < 1.5) {
                                _totalTraveledDistM += stepDist;
                                _unclosedTrajectoryDistM += stepDist;
                            }
                        }
                        _prevOdomPos = state.T_world_body.t;
                        _hasPrevOdomPos = true;
                        _latestQuality = _qualityMonitor.evaluateFrameQuality(state, metrics, _unclosedTrajectoryDistM);
                        mergePointsIntoLiveCloud(worldFrame.points, 1, _cachedGlobalCloud, _liveDisplayVoxelIndex);

                        ++_visualFrameCount;
                        const double kfDist = _hasVisualKeyframePos ? (state.T_world_body.t - _lastVisualKeyframePos).norm() : 10.0;
                        if (kfDist >= 0.35 || (_visualFrameCount % 15 == 0)) {
                            avscan::core::KeyframeSubmap submap;
                            submap.keyframe_id = _nextKeyframeId++;
                            submap.timestamp_sec = agBundle.timestamp_sec;
                            submap.T_world_keyframe = state.T_world_body;
                            submap.local_points = deskewedBody.points;
                            _projectStore.appendKeyframeToWal(submap);
                            _poseGraph.addKeyframeSubmap(submap);
                            // Evict older submap point vectors from RAM (disk WAL retains full density for Save & Refine)
                            auto &vsms = _poseGraph.getMutableSubmaps();
                            if (vsms.size() > 8) {
                                for (size_t ei = 0; ei + 8 < vsms.size(); ++ei) {
                                    if (!vsms[ei].local_points.empty()) {
                                        std::vector<avscan::core::LidarPointXYZIRT>().swap(vsms[ei].local_points);
                                    }
                                }
                            }
                            _lastVisualKeyframePos = state.T_world_body.t;
                            _hasVisualKeyframePos = true;
                            _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
                                _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.10);
                        }
                    }
                    continue;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
            continue;
        }
        _usingVisualOnlyMode.store(false);

        avscan::core::LidarFrame deskewedBody;
        avscan::core::LidarFrame worldFrame;
        avscan::slam::EstimatorMetrics metrics;

        // Collect ALL live secondary/extra LiDAR frames (configured extra ports + auto-demuxed distinct IPs on 6699!)
        std::vector<avscan::slam::ExtrinsicLidarInput> extraLidarsNow;
        bool hasAnyExtraLidarEnabled = false;
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            for (const auto &cfg : _extraLidarConfigs) {
                if (!cfg.enabled) continue;
                hasAnyExtraLidarEnabled = true;
                auto it = _extraLidarLatest.find(cfg.id);
                if (it != _extraLidarLatest.end() && !it->second.points.empty()) {
                    avscan::slam::ExtrinsicLidarInput inp;
                    inp.sensor_id = cfg.id;
                    inp.frame = std::move(it->second);
                    it->second.points.clear();
                    inp.T_primary_sensor = avscan::math::SE3d::Identity();
                    inp.auto_calibrate_extrinsic = cfg.auto_calibrate_extrinsic;
                    extraLidarsNow.push_back(std::move(inp));
                }
            }
            // Also fuse any auto-discovered secondary Airy IP streaming on primary port 6699 when multi-LiDAR is enabled
            for (auto &kv : _extraLidarLatest) {
                if (kv.first.rfind("auto_", 0) == 0 && !kv.second.points.empty()) {
                    avscan::slam::ExtrinsicLidarInput inp;
                    inp.sensor_id = kv.first;
                    inp.frame = std::move(kv.second);
                    kv.second.points.clear();
                    inp.T_primary_sensor = avscan::math::SE3d::Identity();
                    inp.auto_calibrate_extrinsic = true;
                    extraLidarsNow.push_back(std::move(inp));
                }
            }
        }
        // Collect ALL additional live RGB cameras (e.g. Orbbec 336L + Built-in Rear/Front simultaneously!)
        std::vector<avscan::slam::ExtrinsicRgbInput> extraCamsNow;
        avscan::sensors::GnssRtkMeasurement gnssCopy;
        bool hasGnss = false;
        {
            std::lock_guard<std::mutex> vlock(_visualQueueMutex);
            for (auto &kv : _extraCameraLatest) {
                if (kv.second.rgb_bytes.empty()) continue;
                avscan::slam::ExtrinsicRgbInput ec;
                ec.sensor_id = kv.first;
                ec.frame = std::move(kv.second);
                ec.T_cam_lidar = _calibProfile.T_cam_lidar;
                extraCamsNow.push_back(std::move(ec));
            }
            _extraCameraLatest.clear();
            if (_gnssRtkEnabled && _hasNewGnssFix && _latestGnssFix.valid) {
                gnssCopy = _latestGnssFix;
                _hasNewGnssFix = false;
                hasGnss = true;
            }
        }

        std::lock_guard<std::mutex> lock(_stateMutex);
        // UNIFIED ENGINE (Identical to Windows & Linux DesktopSessionController):
        // Always route Single-LiDAR, Dual-LiDAR, Multi-Camera & GPS through _agnosticEngine
        // with _factoryCalib applied so there is NEVER a split engine or missing T_imu_lidar!
        _usingMultiLidarAgnostic.store(true);
        avscan::slam::UniversalSensorBundle uBundle;
        uBundle.timestamp_sec = bundle.lidar_frame.timestamp_end_sec;
        uBundle.lidar_frame = bundle.lidar_frame;
        uBundle.imu_measurements = bundle.imu_measurements;
        if (bundle.rgb_frame.has_value()) uBundle.rgb_frame = bundle.rgb_frame;
        if (hasGnss) uBundle.gnss_fix = gnssCopy;
        uBundle.extra_lidar_frames = std::move(extraLidarsNow);
        uBundle.extra_rgb_frames = std::move(extraCamsNow);
        bool ok = _agnosticEngine.processUniversalBundle(uBundle, deskewedBody, worldFrame, metrics);
        if (!ok) continue;
        avscan::core::SlamState state = _agnosticEngine.getCurrentState();
        if (_hasPrevOdomPos) {
            const double stepDist = (state.T_world_body.t - _prevOdomPos).norm();
            if (stepDist < 2.0) {
                _totalTraveledDistM += stepDist;
                _unclosedTrajectoryDistM += stepDist;
            }
        }
        _prevOdomPos = state.T_world_body.t;
        _hasPrevOdomPos = true;

        _latestQuality = _qualityMonitor.evaluateFrameQuality(state, metrics, _unclosedTrajectoryDistM);

        // Incrementally accumulate a single unified 3 cm voxel cloud on every 10 Hz sweep
        // (upgrading previously gray voxels in place once verified RGB observes them)
        mergePointsIntoLiveCloud(worldFrame.points, 3, _cachedGlobalCloud, _liveDisplayVoxelIndex);

        if (_autoCalibActive.load()) {
            const avscan::math::SE3d T_world_lidar = state.T_world_body * _factoryCalib.T_imu_lidar;
            const avscan::math::SE3d T_lidar_body = _factoryCalib.T_imu_lidar.inverse();

            // Convert motion-compensated body-frame points back to LiDAR frame for DirectVLCalib
            avscan::sync::SyncBundle calibBundle;
            calibBundle.lidar_frame.frame_id = deskewedBody.frame_id;
            calibBundle.lidar_frame.timestamp_start_sec = deskewedBody.timestamp_start_sec;
            calibBundle.lidar_frame.timestamp_end_sec = deskewedBody.timestamp_end_sec;
            calibBundle.imu_measurements = bundle.imu_measurements;
            calibBundle.rgb_frame = bundle.rgb_frame;
            calibBundle.estimated_cam_to_lidar_offset_sec = bundle.estimated_cam_to_lidar_offset_sec;
            calibBundle.lidar_frame.points.reserve(deskewedBody.points.size() / 4 + 1);
            for (size_t i = 0; i < deskewedBody.points.size(); i += 4) {
                auto pt = deskewedBody.points[i];
                const avscan::math::Vec3d p_l = T_lidar_body * avscan::math::Vec3d(pt.x, pt.y, pt.z);
                pt.x = p_l.x;
                pt.y = p_l.y;
                pt.z = p_l.z;
                calibBundle.lidar_frame.points.push_back(pt);
            }

            if (_autoCalibrator.pushLidarBundleAndPose(calibBundle, T_world_lidar)) {
                if (!_autoCalibrator.isLocked()) {
                    std::vector<avscan::calibration::HandEyeMotionPair> motions;
                    std::vector<avscan::calibration::DirectVLCalibPair> vlPairs;
                    std::vector<std::pair<double, double>> imuNorms;
                    std::vector<std::pair<double, double>> camNorms;
                    if (_autoCalibrator.beginSolve(motions, vlPairs, imuNorms, camNorms)) {
                        AVScanCoreBridge * __weak weakSelf = self;
                        dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
                            AVScanCoreBridge *strongSelf = weakSelf;
                            if (!strongSelf) return;

                            struct utsname sysInfo {};
                            uname(&sysInfo);
                            std::string deviceModel = sysInfo.machine[0] ? sysInfo.machine : "iOS_Device";

                            avscan::core::ExtrinsicCalibrationProfile solvedProfile;
                            bool solved = strongSelf->_autoCalibrator.completeSolve(
                                motions, vlPairs, imuNorms, camNorms,
                                deviceModel, "universal_clamp_auto", solvedProfile);
                            if (solved && solvedProfile.verified) {
                                std::lock_guard<std::mutex> lock(strongSelf->_stateMutex);
                                if (strongSelf->_isScanning) {
                                    // Enable accurate SLERP RGB colorization while keeping geometry pure LIO
                                    strongSelf->_forceScratchAutoCalib = NO;
                                    strongSelf->_calibProfile = solvedProfile;
                                    strongSelf->_slamEngine.setExtrinsicCalibration(solvedProfile);
                                    strongSelf->_agnosticEngine.setExtrinsicCalibration(solvedProfile);
                                    strongSelf->_synchronizer.setCalibratedCameraTimeOffset(solvedProfile.camera_time_offset_sec);
                                }
                            }
                        });
                    }
                } else {
                    std::vector<avscan::calibration::DirectVLCalibPair> vlPairs;
                    avscan::core::ExtrinsicCalibrationProfile initProfile;
                    if (_autoCalibrator.beginContinuousRefine(vlPairs, initProfile)) {
                        AVScanCoreBridge * __weak weakSelf = self;
                        dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
                            AVScanCoreBridge *strongSelf = weakSelf;
                            if (!strongSelf) return;

                            avscan::core::ExtrinsicCalibrationProfile profileToApply;
                            strongSelf->_autoCalibrator.completeContinuousRefine(vlPairs, profileToApply);
                            if (profileToApply.verified) {
                                std::lock_guard<std::mutex> lock(strongSelf->_stateMutex);
                                if (strongSelf->_isScanning) {
                                    strongSelf->_calibProfile = profileToApply;
                                    strongSelf->_slamEngine.setExtrinsicCalibration(profileToApply);
                                    strongSelf->_agnosticEngine.setExtrinsicCalibration(profileToApply);
                                }
                            }
                        });
                    }
                }
            }
        }

        if (_latestQuality.tracking_lost) {
            avscan::math::SE3d recoveredPose;
            uint64_t matchedKf = 0;
            double rmse = 0.0;
            if (_qualityMonitor.attemptRelocalization(
                    deskewedBody, _scDatabase, _poseGraph.getSubmaps(), _gicpVerifier,
                    recoveredPose, matchedKf, rmse)) {
                _agnosticEngine.coreEngine().resetPose(recoveredPose);
                state = _agnosticEngine.getCurrentState();
            }
        }

        if (metrics.keyframe_emitted) {
            avscan::core::KeyframeSubmap submap;
            submap.keyframe_id = _nextKeyframeId++;
            submap.timestamp_sec = bundle.lidar_frame.timestamp_end_sec;
            submap.T_world_keyframe = state.T_world_body;
            submap.local_points = deskewedBody.points;  // Consistent sweep-end IMU body frame

            _projectStore.appendKeyframeToWal(submap);
            _poseGraph.addKeyframeSubmap(submap);
            _keyframeTraveledDist[submap.keyframe_id] = _totalTraveledDistM;
            // Evict older submap point clouds from RAM to prevent iPadOS Jetsam OOM on long scans
            // (Loop closure & Save & Refine reload any needed submap from disk on demand)
            {
                auto &lsms = _poseGraph.getMutableSubmaps();
                if (lsms.size() > 8) {
                    for (size_t ei = 0; ei + 8 < lsms.size(); ++ei) {
                        if (!lsms[ei].local_points.empty()) {
                            std::vector<avscan::core::LidarPointXYZIRT>().swap(lsms[ei].local_points);
                        }
                    }
                }
            }

            // Gravity-leveled ScanContext descriptor so tilted Airy scans remain invariant
            auto scDesc = avscan::backend::ScanContextDatabase::computeDescriptor(
                submap.keyframe_id, submap.timestamp_sec, submap.local_points,
                bundle.rgb_frame, state.T_world_body.so3);
            auto loopCand = _scDatabase.detectLoopClosure(scDesc);
            _scDatabase.addKeyframeDescriptor(scDesc);

            const bool cooldownOk = (_lastLoopKeyframeId == 0) ||
                                    ((submap.keyframe_id > _lastLoopKeyframeId) &&
                                     ((submap.keyframe_id - _lastLoopKeyframeId) >= 10));

            if (loopCand.valid && cooldownOk) {
                for (auto &targetSm : _poseGraph.getMutableSubmaps()) {
                    if (targetSm.keyframe_id == loopCand.match_keyframe_id) {
                        const uint64_t kfGap = (submap.keyframe_id > targetSm.keyframe_id)
                                                   ? (submap.keyframe_id - targetSm.keyframe_id)
                                                   : 0;
                        auto distIt = _keyframeTraveledDist.find(targetSm.keyframe_id);
                        const double traveledGapM = (distIt != _keyframeTraveledDist.end())
                                                        ? (_totalTraveledDistM - distIt->second)
                                                        : 0.0;
                        const double spatialDistM = (submap.T_world_keyframe.t - targetSm.T_world_keyframe.t).norm();

                        // Strict temporal, traveled-distance, and spatial gating before GICP
                        if (kfGap >= 30 && traveledGapM >= 8.0 && spatialDistM < 4.5) {
                            if (targetSm.local_points.empty()) {
                                _projectStore.loadSubmapFromDisk(targetSm);
                            }
                            const avscan::math::SE3d initGuess =
                                targetSm.T_world_keyframe.inverse() * submap.T_world_keyframe;
                            auto ver = _gicpVerifier.verifyLoopConstraint(
                                submap.local_points, targetSm.local_points, initGuess);
                            if (ver.verified) {
                                const avscan::math::SE3d delta = initGuess.inverse() * ver.T_target_source;
                                const double deltaRotDeg = delta.so3.log().norm() * (180.0 / 3.14159265358979323846);
                                const double deltaTransM = delta.t.norm();
                                const double deltaZM = std::abs(ver.T_target_source.t.z - initGuess.t.z);
                                if (deltaRotDeg < 15.0 && deltaTransM < 1.5 && deltaZM < 0.60 &&
                                    ver.fitness_rmse_m <= 0.06 && ver.inlier_overlap_ratio >= 0.55) {
                                    _poseGraph.addVerifiedLoopFactor(
                                        targetSm.keyframe_id,
                                        submap.keyframe_id,
                                        ver.T_target_source,
                                        ver.information_diagonal,
                                        true);
                                    _poseGraph.optimizeGlobalPoseGraph(8);
                                    _lastLoopKeyframeId = submap.keyframe_id;
                                    _unclosedTrajectoryDistM = 0.0;
                                    // Decouple frontend LIO from backend PGO (never teleport frontend away from local_map_)
                                    // Rebuild the unified live display cloud on the optimized pose graph
                                    _cachedGlobalCloud = _poseGraph.buildGloballyConsistentPointCloud(2, kLiveDisplayVoxelM);
                                    rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
                                }
                            }
                        }
                        break;
                    }
                }
            }

            _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
                _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.10);

            // Collaborative SLAM: register local keyframe and broadcast to connected iOS / Jetson / Windows peers
            if (_isCslamEnabled && _cslamEngine) {
                _cslamEngine->addLocalKeyframe(submap, scDesc);
                auto kfPkt = _cslamEngine->serializeKeyframeSync(submap, scDesc, 1200);
                if (_cslamLanTransport && _cslamLanTransport->isRunning()) {
                    _cslamLanTransport->broadcastTcpPacket(kfPkt);
                }
                if (_multipeerTransport && _multipeerTransport.isRunning) {
                    [_multipeerTransport broadcastData:kfPkt reliable:YES];
                }
            }
        }
    }
}

- (BOOL)saveAndRefineSession {
    [self stopScanningSession];
    std::lock_guard<std::mutex> lock(_stateMutex);
    _resourceController.setOperatingMode(avscan::core::OperatingMode::FINAL_REFINEMENT);

    for (auto &sm : _poseGraph.getMutableSubmaps()) {
        if (sm.local_points.empty()) {
            _projectStore.loadSubmapFromDisk(sm);
        }
    }
    if (!_poseGraph.getSubmaps().empty()) {
        _poseGraph.optimizeGlobalPoseGraph(40);
        // Full Tier-2 Architectural Cleanup Pipeline:
        // 1. Dynamic transient ray-carving -> 2. 1.5 cm voxel centroid + weighted RGB fusion ->
        // 3. O(N) spatial-hash ROR + SOR -> 4. Edge-preserving planar denoising -> 5. Guarded floor tilt leveling
        avscan::processing::CleanupConfig cleanupCfg;
        std::vector<avscan::core::LidarPointXYZIRT> cleaned;
        _lastCleanupStats = avscan::processing::PointCloudCleanup::runPostScanPipeline(
            _poseGraph.getSubmaps(), cleaned, cleanupCfg);
        if (_lastCleanupStats.floor_leveled) {
            // Keep keyframe poses & POI photos locked in the exact same leveled datum as the exported cloud
            const avscan::math::SE3d& T_lvl = _lastCleanupStats.T_level_world;
            for (auto &sm : _poseGraph.getMutableSubmaps()) {
                sm.T_world_keyframe = T_lvl * sm.T_world_keyframe;
            }
            for (auto &poi : _poiPhotos) {
                poi.T_world_camera = T_lvl * poi.T_world_camera;
            }
        }
        if (!cleaned.empty()) {
            // Preserve sparse camera-only VIO clouds if LiDAR-tuned SOR over-pruned them
            if (_cachedGlobalCloud.size() >= 25000 || cleaned.size() >= _cachedGlobalCloud.size() / 2) {
                _cachedGlobalCloud = std::move(cleaned);
                rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
            }
        }
    } else if (!_cachedGlobalCloud.empty()) {
        avscan::processing::CleanupConfig cleanupCfg;
        cleanupCfg.enable_dynamic_filter = false;
        std::vector<avscan::core::LidarPointXYZIRT> cleaned;
        _lastCleanupStats = avscan::processing::PointCloudCleanup::runCloudCleanupPipeline(
            _cachedGlobalCloud, cleaned, cleanupCfg);
        if (!cleaned.empty()) {
            // Preserve sparse camera-only VIO clouds if LiDAR-tuned SOR over-pruned them
            if (_cachedGlobalCloud.size() >= 25000 || cleaned.size() >= _cachedGlobalCloud.size() / 2) {
                _cachedGlobalCloud = std::move(cleaned);
                rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
            }
        }
    }
    _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
        _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.08);

    return _projectStore.saveProjectSession(
        _calibProfile, _poseGraph.getSubmaps(), _poseGraph.getFactors(), _poiPhotos) ? YES : NO;
}

- (BOOL)capturePointOfInterestPhotoWithNote:(NSString *)note {
    std::lock_guard<std::mutex> lock(_stateMutex);
    avscan::storage::PoiPhotoRecord rec;
    rec.photo_id = _poiPhotos.size() + 1;
    rec.timestamp_sec = CACurrentMediaTime();
    rec.T_world_camera = _agnosticEngine.getCurrentState().T_world_body *
                         _factoryCalib.T_imu_lidar *
                         _calibProfile.T_cam_lidar.inverse();
    rec.image_file_path = [[_activeProjectDir stringByAppendingPathComponent:
        [NSString stringWithFormat:@"photos/poi_%llu.jpg", rec.photo_id]] UTF8String];
    rec.note = note ? note.UTF8String : "";
    _poiPhotos.push_back(rec);
    return YES;
}

- (BOOL)exportCurrentMapToPly:(NSString *)filePath {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return avscan::exporters::PointCloudExporter::exportToPly(filePath.UTF8String, _cachedGlobalCloud, true) ? YES : NO;
}

- (BOOL)exportCurrentMapToPcd:(NSString *)filePath {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return avscan::exporters::PointCloudExporter::exportToPcd(filePath.UTF8String, _cachedGlobalCloud, true) ? YES : NO;
}

- (BOOL)exportCurrentMapToE57:(NSString *)filePath {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return avscan::exporters::PointCloudExporter::exportToE57(filePath.UTF8String, _cachedGlobalCloud) ? YES : NO;
}

- (BOOL)exportCurrentMapToAvSplatPackage:(NSString *)outputDir {
    std::lock_guard<std::mutex> lock(_stateMutex);
    std::string base = _activeProjectId ? _activeProjectId.UTF8String : "avscan_map";
    return avscan::exporters::PointCloudExporter::exportAvSplatPackage(
        outputDir.UTF8String, base, _cachedGlobalCloud, _poseGraph.getSubmaps(),
        avscan::core::DeviceProfileRegistry::instance().activeProfile().default_intrinsics) ? YES : NO;
}

- (BOOL)exportCurrentMapToSpatialBundle:(NSString *)outputDir error:(NSError **)error {
    std::lock_guard<std::mutex> lock(_stateMutex);

    avscan::export_bundle::AvShowcaseProjectConfig config;
    config.project_id = _activeProjectId ? _activeProjectId.UTF8String : "PROJ_001";
    config.project_name = "AV Scan Spatial Session";
    config.device_profile_id = avscan::core::DeviceProfileRegistry::instance().activeProfile().profile_id;
    config.target_av_showcase_dir = "";

    // Trajectory frames -> evenly spaced virtual scan stations every 3.0 m (auto-renders 360° panos)
    auto states = _agnosticEngine.getTrajectory();
    std::vector<avscan::export_bundle::PanoStationRecord> stations =
        avscan::export_bundle::AvSpatialBundleExporter::generateVirtualStationsFromTrajectory(states, 3.0, 24);
    if (stations.empty()) {
        const auto &submaps = _poseGraph.getSubmaps();
        for (size_t i = 0; i < submaps.size() && stations.size() < 24; ++i) {
            avscan::export_bundle::PanoStationRecord st;
            st.station_id = "st_" + std::to_string(i);
            st.station_index = i;
            st.keyframe_id = submaps[i].keyframe_id;
            st.timestamp_sec = submaps[i].timestamp_sec;
            st.T_world_station = submaps[i].T_world_keyframe;
            st.point_count = submaps[i].local_points.size();
            st.pano_image_relpath = "panos/" + st.station_id + ".png";
            stations.push_back(st);
        }
    }

    bool ok = avscan::export_bundle::AvSpatialBundleExporter::exportWalkthroughBundle(
        outputDir.UTF8String, config, _cachedGlobalCloud, states, _latestFloorPlan, stations);

    if (!ok && error) {
        *error = [NSError errorWithDomain:@"com.artificialvision.avscan.export"
                                     code:-1
                                 userInfo:@{NSLocalizedDescriptionKey: @"Failed to export AV Spatial Walkthrough Bundle"}];
    }
    return ok ? YES : NO;
}

- (BOOL)exportCurrentMapToAvShowcaseProject:(NSString *)showcaseRootDir error:(NSError **)error {
    std::lock_guard<std::mutex> lock(_stateMutex);

    avscan::export_bundle::AvShowcaseProjectConfig config;
    config.project_id = _activeProjectId ? _activeProjectId.UTF8String : "PROJ_001";
    config.project_name = "AV Scan Spatial Session";
    config.device_profile_id = avscan::core::DeviceProfileRegistry::instance().activeProfile().profile_id;
    config.target_av_showcase_dir = showcaseRootDir.UTF8String;

    std::vector<avscan::export_bundle::PanoStationRecord> stations;
    const auto &submaps = _poseGraph.getSubmaps();
    for (size_t i = 0; i < submaps.size(); ++i) {
        avscan::export_bundle::PanoStationRecord st;
        st.station_id = "st_" + std::to_string(i);
        st.station_index = i;
        st.keyframe_id = submaps[i].keyframe_id;
        st.timestamp_sec = submaps[i].timestamp_sec;
        st.T_world_station = submaps[i].T_world_keyframe;
        st.point_count = submaps[i].local_points.size();
        stations.push_back(st);
    }

    auto states = _agnosticEngine.getTrajectory();

    bool ok = avscan::export_bundle::AvSpatialBundleExporter::exportWalkthroughBundle(
        showcaseRootDir.UTF8String, config, _cachedGlobalCloud, states, _latestFloorPlan, stations);

    if (!ok && error) {
        *error = [NSError errorWithDomain:@"com.artificialvision.avscan.export"
                                     code:-2
                                 userInfo:@{NSLocalizedDescriptionKey: @"Failed to export AV Showcase Project"}];
    }
    return ok ? YES : NO;
}

- (NSArray<NSDictionary<NSString *, id> *> *)availableDeviceProfiles {
    const auto &all = avscan::core::DeviceProfileRegistry::instance().allProfiles();
    NSMutableArray *arr = [NSMutableArray arrayWithCapacity:all.size()];
    for (const auto &p : all) {
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:p.profile_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"model": [NSString stringWithUTF8String:p.device_model.c_str()],
            @"screen": @(p.screen_diagonal_inches),
            @"isPhone": @(p.is_phone),
            @"hasNativeLidar": @(p.has_native_lidar),
            @"cameraOffset": [NSString stringWithFormat:@"%.1f, %.1f, %.1f mm",
                p.camera_offset_from_usbc_m.x * 1000.0,
                p.camera_offset_from_usbc_m.y * 1000.0,
                p.camera_offset_from_usbc_m.z * 1000.0]
        }];
    }
    return arr;
}

- (NSString *)activeDeviceProfileId {
    return [NSString stringWithUTF8String:avscan::core::DeviceProfileRegistry::instance().activeProfile().profile_id.c_str()];
}

- (NSString *)activeDeviceProfileDisplayName {
    return [NSString stringWithUTF8String:avscan::core::DeviceProfileRegistry::instance().activeProfile().display_name.c_str()];
}

- (BOOL)setActiveDeviceProfileWithId:(NSString *)profileId {
    if (!profileId) return NO;
    bool ok = avscan::core::DeviceProfileRegistry::instance().setActiveProfile(profileId.UTF8String);
    if (ok) {
        [[NSUserDefaults standardUserDefaults] setObject:profileId forKey:@"AVScanSelectedDeviceProfileId"];
        [[NSUserDefaults standardUserDefaults] synchronize];
        _forceScratchAutoCalib = NO;
        const auto active = avscan::core::DeviceProfileRegistry::instance().activeProfile();
        if (active.uses_external_usb_camera) {
            NSString *hint = [NSString stringWithUTF8String:active.preferred_usb_camera_name.c_str()];
            [_cameraManager setPreferredExternalCameraName:hint fallbackIntrinsics:active.default_intrinsics];
            // Auto-add any connected external USB-C camera (e.g. Orbbec Gemini 336L) when ScanAR profile is selected
            if (avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors) {
                NSArray<NSString *> *exts = [self connectedExternalUsbCameras];
                if (exts.count > 0) {
                    [_enabledCameraSet addObject:exts.firstObject];
                }
            }
        }
        auto ext = avscan::core::DeviceProfileRegistry::instance().activeExtrinsics();
        [self applyCalibrationProfile:ext];
        if (_autoCalibActive.load()) {
            _autoCalibrator.seedFromMountProfile(ext);
        }
        if (_isScanning) {
            AVCameraAcquisitionMode targetMode = [self preferredCameraModeForActiveProfileUseArkit:NO];
            if (_cameraManager.activeMode != targetMode) {
                [_cameraManager startCaptureWithMode:targetMode];
            }
        }
        return YES;
    }
    return NO;
}

- (void)detectAndApplyHostDeviceProfile {
    // 1. Respect operator's persisted Device Mount Profile choice across app launches
    NSString *savedId = [[NSUserDefaults standardUserDefaults] stringForKey:@"AVScanSelectedDeviceProfileId"];
    if (savedId.length > 0 && [self setActiveDeviceProfileWithId:savedId]) {
        return;
    }

    // 2. Otherwise exact-match host hardware model (iPad13,16/17 -> Air 5, iPad13,18/19 -> iPad 10, etc.)
    struct utsname sysInfo;
    if (uname(&sysInfo) == 0) {
        NSString *machine = [NSString stringWithCString:sysInfo.machine encoding:NSUTF8StringEncoding];
        if (machine.length > 0) {
            auto match = avscan::core::DeviceProfileRegistry::instance().getProfileForModel(machine.UTF8String);
            if (match.has_value()) {
                [self setActiveDeviceProfileWithId:[NSString stringWithUTF8String:match->profile_id.c_str()]];
                return;
            }
        }
    }
    // Default testing hardware profile: iPad 10th Gen (A2696)
    [self setActiveDeviceProfileWithId:@"ipad_10th_gen_airy_rigid"];
}

- (avscan::sensors::AiryDiscoveryReport)runAiryDiagnostics {
    return _discovery->runDiagnostics(200, 200);
}

- (void)updateNetworkConfig:(const avscan::sensors::AiryNetworkConfig &)config {
    _netConfig = config;
    _discovery->setConfig(config);
}

- (avscan::sensors::AiryNetworkConfig)currentNetworkConfig {
    return _netConfig;
}

- (avscan::sensors::AiryPacketStats)currentPacketStats {
    return _udpReceiver->getPacketStats();
}

- (avscan::sync::SyncDiagnostics)currentSyncDiagnostics {
    return _synchronizer.getDiagnostics();
}

- (avscan::core::SlamState)currentSlamState {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _agnosticEngine.getCurrentState();
}

- (avscan::slam::AvSlamRuntimeStats)currentAvSlamStats {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _agnosticEngine.coreEngine().getRuntimeStats();
}

- (NSString *)slamEngineIdentifier {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return [NSString stringWithUTF8String:_agnosticEngine.coreEngine().getLicenseIdentifier().c_str()];
}

- (void)configureSensorRig:(const avscan::sensors::GenericSensorRigConfig &)rigConfig {
    std::lock_guard<std::mutex> lock(_stateMutex);
    _slamEngine.setSensorRigConfig(rigConfig);
    _agnosticEngine.setSensorRigConfig(rigConfig);
}

- (avscan::quality::ScanQualityReport)latestQualityReport {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _latestQuality;
}

- (avscan::quality::FloorPlanGrid2D)latestFloorPlan {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _latestFloorPlan;
}

- (std::vector<avscan::core::LidarPointXYZIRT>)latestGlobalPointCloud {
    std::lock_guard<std::mutex> lock(_stateMutex);
    if (_isTerrestrialStationActive && _stationManager) {
        auto statPts = _stationManager->buildStationPointCloud();
        if (_isSlamPausedForStation) {
            std::vector<avscan::core::LidarPointXYZIRT> combined = _cachedGlobalCloud;
            for (const auto &p : statPts) {
                avscan::math::Vec3d v(p.x, p.y, p.z);
                avscan::math::Vec3d vw = _flashStationAnchorPose * v;
                avscan::core::LidarPointXYZIRT pw = p;
                pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                combined.push_back(pw);
            }
            return combined;
        }
        return statPts;
    }
    std::vector<avscan::core::LidarPointXYZIRT> baseCloud = !_cachedGlobalCloud.empty() ? _cachedGlobalCloud : _livePreviewCloud;
    if (_isCslamEnabled && _cslamEngine) {
        auto peerPts = _cslamEngine->buildAlignedPeerPointCloud(100000);
        if (!peerPts.empty()) {
            baseCloud.insert(baseCloud.end(), peerPts.begin(), peerPts.end());
        }
    }
    return baseCloud;
}

- (std::vector<avscan::core::SlamState>)currentTrajectory {
    std::lock_guard<std::mutex> lock(_stateMutex);
    auto traj = _agnosticEngine.getTrajectory();
    if (_isCslamEnabled && _cslamEngine) {
        auto peerTraj = _cslamEngine->getAlignedPeerTrajectories();
        if (!peerTraj.empty()) {
            traj.insert(traj.end(), peerTraj.begin(), peerTraj.end());
        }
    }
    return traj;
}

#pragma mark - Collaborative SLAM (C-SLAM) & Depth Compute Tier

- (BOOL)setCollaborativeSlamEnabled:(BOOL)enabled {
    if (enabled == _isCslamEnabled) return YES;
    if (enabled) {
        AVScanCoreBridge * __weak weakSelf = self;
        _cslamLanTransport->setPacketCallback([weakSelf](const uint8_t *data, size_t len, const std::string &senderIp) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_cslamEngine) return;
            strongSelf->_cslamEngine->ingestRemotePacket(data, len, senderIp, CACurrentMediaTime());
        });
        [_multipeerTransport setPacketCallback:[weakSelf](const uint8_t *data, size_t len, const std::string &senderLabel) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_cslamEngine) return;
            strongSelf->_cslamEngine->ingestRemotePacket(data, len, senderLabel, CACurrentMediaTime());
        } peerCallback:[weakSelf](const std::string &agentId, const std::string &displayName) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_cslamEngine) return;
            strongSelf->_cslamEngine->registerExternalPeer(
                agentId, displayName, avscan::cslam::PeerPlatform::IOS, avscan::cslam::PeerApp::AV_IOS, "Bluetooth/P2P Wi-Fi", CACurrentMediaTime());
        }];

        _cslamLanTransport->start();
        [_multipeerTransport start];
        _isCslamEnabled = YES;

        _cslamBeaconRunning.store(true);
        _cslamBeaconThread = std::thread([weakSelf]() {
            while (true) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (!strongSelf || !strongSelf->_cslamBeaconRunning.load()) break;

                avscan::math::SE3d pose;
                uint32_t kfCount = 0;
                {
                    std::lock_guard<std::mutex> lock(strongSelf->_stateMutex);
                    pose = strongSelf->_agnosticEngine.getCurrentState().T_world_body;
                    kfCount = static_cast<uint32_t>(strongSelf->_poseGraph.getSubmaps().size());
                }
                NSString *devName = [[UIDevice currentDevice] name] ?: @"iPad";
                NSString *pName = strongSelf->_activeProjectName ?: @"Project";
                NSString *sName = strongSelf->_activeScanName ?: @"Scan";
                NSString *fullLabel = [NSString stringWithFormat:@"%@ | %@ / %@", devName, pName, sName];
                strongSelf->_cslamEngine->setLocalIdentity("", fullLabel.UTF8String);
                auto beacon = strongSelf->_cslamEngine->serializeBeacon(pose, kfCount);
                if (strongSelf->_cslamLanTransport && strongSelf->_cslamLanTransport->isRunning()) {
                    strongSelf->_cslamLanTransport->broadcastUdpPacket(beacon);
                }
                if (strongSelf->_multipeerTransport && strongSelf->_multipeerTransport.isRunning) {
                    [strongSelf->_multipeerTransport broadcastData:beacon reliable:NO];
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
        });
    } else {
        _isCslamEnabled = NO;
        if (_cslamBeaconRunning.exchange(false)) {
            if (_cslamBeaconThread.joinable()) _cslamBeaconThread.join();
        }
        if (_cslamLanTransport) _cslamLanTransport->stop();
        [_multipeerTransport stop];
    }
    return YES;
}

- (void)connectCollaborativePeerByIp:(NSString *)ipAddress {
    if (ipAddress.length == 0) return;
    if (!_isCslamEnabled) {
        [self setCollaborativeSlamEnabled:YES];
    }
    if (_cslamLanTransport) {
        _cslamLanTransport->addDirectPeerIp(ipAddress.UTF8String);
        avscan::math::SE3d pose;
        uint32_t kfCount = 0;
        {
            std::lock_guard<std::mutex> lock(_stateMutex);
            pose = _agnosticEngine.getCurrentState().T_world_body;
            kfCount = static_cast<uint32_t>(_poseGraph.getSubmaps().size());
        }
        auto beacon = _cslamEngine->serializeBeacon(pose, kfCount);
        _cslamLanTransport->broadcastUdpPacket(beacon);
    }
}

- (void)syncSharedOriginWithPeers {
    if (!_cslamEngine) return;
    // Run GICP cloud snapping & TCP broadcast off the main UI thread so iOS NEVER freezes!
    AVScanCoreBridge * __weak weakSelf = self;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_cslamEngine) return;
        strongSelf->_cslamEngine->syncSharedOriginWithAllPeers();
        auto pkt = strongSelf->_cslamEngine->serializeSharedOriginSync();
        if (strongSelf->_cslamLanTransport && strongSelf->_cslamLanTransport->isRunning()) {
            strongSelf->_cslamLanTransport->broadcastUdpPacket(pkt);
            strongSelf->_cslamLanTransport->broadcastTcpPacket(pkt);
        }
        if (strongSelf->_multipeerTransport && strongSelf->_multipeerTransport.isRunning) {
            [strongSelf->_multipeerTransport broadcastData:pkt reliable:YES];
        }
    });
}

- (NSArray<NSDictionary<NSString *, id> *> *)connectedCollaborativePeers {
    if (!_cslamEngine) return @[];
    auto peers = _cslamEngine->getPeers(CACurrentMediaTime(), 20.0);
    NSMutableArray *arr = [NSMutableArray arrayWithCapacity:peers.size()];
    for (const auto &p : peers) {
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:p.agent_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"ip": [NSString stringWithUTF8String:p.ip_address.c_str()],
            @"platform": [NSString stringWithUTF8String:avscan::cslam::CollaborativeSlamEngine::platformToString(p.platform).c_str()],
            @"app": [NSString stringWithUTF8String:avscan::cslam::CollaborativeSlamEngine::appToString(p.app).c_str()],
            @"connected": @(p.connected),
            @"aligned": @(p.aligned),
            @"keyframes": @(p.keyframe_count)
        }];
    }
    return arr;
}

- (avscan::cslam::CslamStats)collaborativeSlamStats {
    return _cslamEngine ? _cslamEngine->getStats() : avscan::cslam::CslamStats{};
}

- (avscan::sensors::DepthComputeTier)recommendedDepthComputeTier {
    struct utsname sysInfo {};
    std::string machine = "Generic";
    if (uname(&sysInfo) == 0 && sysInfo.machine[0]) {
        machine = sysInfo.machine;
    }
    return avscan::sensors::LidarAnchoredDepthAligner::computeTierForHardware(machine);
}

- (size_t)loopClosureCount {
    return _poseGraph.numLoopClosures();
}

- (avscan::core::ExtrinsicCalibrationProfile)currentCalibrationProfile {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _calibProfile;
}

- (avscan::calibration::AutoCalibStatus)currentAutoCalibStatus {
    return _autoCalibrator.getStatus();
}

- (void)applyCalibrationProfile:(const avscan::core::ExtrinsicCalibrationProfile &)profile {
    std::lock_guard<std::mutex> lock(_stateMutex);
    _calibProfile = profile;
    _slamEngine.setExtrinsicCalibration(profile);
    _agnosticEngine.setExtrinsicCalibration(profile);
    _synchronizer.setCalibratedCameraTimeOffset(profile.camera_time_offset_sec);
}

- (double)cameraMeasuredFps {
    return _cameraManager ? _cameraManager.measuredFps : 0.0;
}

- (uint64_t)cameraFramesDelivered {
    return _cameraManager ? _cameraManager.framesDelivered : 0;
}

- (NSString *)cameraStatusSummary {
    return _cameraManager ? _cameraManager.statusSummary : @"IDLE";
}

- (BOOL)isRgbColorizationActive {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return (_calibProfile.verified && _cameraManager && _cameraManager.measuredFps >= 1.0) ? YES : NO;
}

- (BOOL)activeProfileUsesExternalUsbCamera {
    return avscan::core::DeviceProfileRegistry::instance().activeProfile().uses_external_usb_camera ? YES : NO;
}

- (NSArray<NSString *> *)connectedExternalUsbCameras {
    return _cameraManager ? [_cameraManager connectedExternalCameraNames] : @[];
}

- (avscan::processing::CleanupStats)lastCleanupStats {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _lastCleanupStats;
}

#pragma mark - Terrestrial Mode Implementation (Mode B) & Hybrid Flash Station

- (NSString *)nextAvailableStationIdWithPrefix:(NSString *)prefix {
    NSString *pfx = (prefix.length > 0) ? prefix : @"st";
    if (!_activeProjectDir) {
        [self createOrOpenProjectWithId:@"PROJECT_001" name:@"AV Terrestrial Session"];
    }
    NSString *stationsRoot = [_activeProjectDir stringByAppendingPathComponent:@"stations"];
    NSFileManager *fm = [NSFileManager defaultManager];
    for (int idx = 1; idx <= 999; ++idx) {
        NSString *candidate = [NSString stringWithFormat:@"%@_%03d", pfx, idx];
        NSString *path = [stationsRoot stringByAppendingPathComponent:candidate];
        if (![fm fileExistsAtPath:path]) {
            return candidate;
        }
    }
    return [NSString stringWithFormat:@"%@_%llu", pfx, (unsigned long long)time(NULL)];
}

- (BOOL)confirmMotorAttachedWithAutomatic:(BOOL)isAuto model:(NSString *)motorModel {
    _motorVerificationStatus = isAuto ? AVMotorVerificationStatusAutomaticConnected
                                      : AVMotorVerificationStatusManualConfirmed;
    return YES;
}

- (BOOL)startTerrestrialStationWithId:(NSString *)stationId name:(NSString *)stationName stepDeg:(double)stepDeg isFlashDuringSlam:(BOOL)isFlash {
    if (isFlash && _isScanning) {
        // Hybrid Flash Station during active SLAM: pause SLAM trajectory, anchor pose
        _isSlamPausedForStation = YES;
        std::lock_guard<std::mutex> lock(_stateMutex);
        _flashStationAnchorPose = _agnosticEngine.getCurrentState().T_world_body;
        _acquisitionMode = AVScanAcquisitionModeHybridFlashStation;
    } else {
        if (_isScanning) {
            [self stopScanningSession];
        }
        _isSlamPausedForStation = NO;
        _acquisitionMode = AVScanAcquisitionModeTerrestrial;
    }

    if (!_activeProjectDir) {
        [self createOrOpenProjectWithId:@"PROJECT_001" name:@"AV Terrestrial Session"];
    }

    NSString *resolvedId = (stationId.length > 0) ? stationId : [self nextAvailableStationIdWithPrefix:(isFlash ? @"flash_st" : @"st")];
    _activeTerrestrialStationId = [resolvedId copy];
    _lastCapturedRgbStopIndex = -1;

    avscan::terrestrial::TerrestrialStationConfig config;
    config.project_id = _activeProjectId ? _activeProjectId.UTF8String : "PROJ_001";
    config.station_id = resolvedId.UTF8String;
    config.station_name = stationName ? stationName.UTF8String : resolvedId.UTF8String;
    if (isFlash) {
        // Single-shot stationary Flash Scan during Mobile SLAM:
        // Zero motor/turntable required, 1 stationary pose in exact IMU body frame, auto-completes after 5 s
        config.is_single_shot_flash = true;
        config.nominal_step_deg = 360.0;
        config.total_expected_stops = 1;
        config.accumulation_sec_per_stop = 5.0;
        config.settling_delay_sec = 0.6;
        config.enable_overlap_refinement = false;
        std::lock_guard<std::mutex> lock(_stateMutex);
        config.T_imu_lidar = _factoryCalib.T_imu_lidar;
    } else {
        // Dedicated Mode B Terrestrial Station: multi-stop 360-degree tripod capture (manual detent or motorized head)
        config.is_single_shot_flash = false;
        config.nominal_step_deg = (stepDeg > 5.0) ? stepDeg : 60.0;
        config.total_expected_stops = static_cast<size_t>(std::round(360.0 / config.nominal_step_deg));
        config.accumulation_sec_per_stop = 5.0;
    }

    // Respect live/calibrated extrinsics for variable detachable mounts rather than overwriting with static defaults
    auto mountProfile = avscan::core::DeviceProfileRegistry::instance().activeProfile();
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        if (_calibProfile.verified || _calibProfile.confidence_score > 0.0) {
            mountProfile.T_cam_lidar = _calibProfile.T_cam_lidar;
            mountProfile.camera_time_offset_sec = _calibProfile.camera_time_offset_sec;
        }
    }

    _stationManager = std::make_unique<avscan::terrestrial::TerrestrialStationManager>(config);
    _stationManager->startNewStation(_activeProjectDir.UTF8String, config, mountProfile);

    _udpReceiver->start();
    if (!_isSlamPausedForStation) {
        // Start active rig camera for per-stop RGB frames (External USB 336L for ScanAR, built-in for iPad mounts)
        AVCameraAcquisitionMode stationCamMode = [self preferredCameraModeForActiveProfileUseArkit:NO];
        [_cameraManager startCaptureWithMode:stationCamMode];
    }
    _isTerrestrialStationActive = YES;
    return YES;
}

- (BOOL)beginTerrestrialStop {
    if (!_stationManager) return NO;
    _lastCapturedRgbStopIndex = -1;
    return _stationManager->beginCurrentStopAccumulation() ? YES : NO;
}

- (BOOL)finishTerrestrialStop {
    if (!_stationManager) return NO;
    BOOL ok = _stationManager->finishCurrentStop() ? YES : NO;
    if (ok) {
        std::lock_guard<std::mutex> lock(_stateMutex);
        if (_isSlamPausedForStation) {
            // Transform station points by anchor pose into global map
            auto statPoints = _stationManager->buildStationPointCloud();
            for (const auto &p : statPoints) {
                avscan::math::Vec3d v(p.x, p.y, p.z);
                avscan::math::Vec3d vw = _flashStationAnchorPose * v;
                avscan::core::LidarPointXYZIRT pw = p;
                pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                _cachedGlobalCloud.push_back(pw);
            }
        } else {
            _cachedGlobalCloud = _stationManager->buildStationPointCloud();
        }
    }
    return ok;
}

- (BOOL)advanceToNextTerrestrialStop {
    if (!_stationManager) return NO;
    return _stationManager->advanceToNextStop() ? YES : NO;
}

- (BOOL)repeatCurrentTerrestrialStop {
    if (!_stationManager) return NO;
    _lastCapturedRgbStopIndex = -1;
    return _stationManager->repeatCurrentStop() ? YES : NO;
}

- (BOOL)finalizeAndSaveTerrestrialStation {
    if (!_stationManager) return NO;
    std::string err;
    BOOL ok = _stationManager->finalizeAndSaveStation(err) ? YES : NO;
    if (ok) {
        std::lock_guard<std::mutex> lock(_stateMutex);
        auto statCloud = _stationManager->buildStationPointCloud();
        if (_isSlamPausedForStation) {
            // Create high-weight anchor keyframe in SLAM pose graph
            avscan::core::KeyframeSubmap anchorSubmap;
            anchorSubmap.keyframe_id = _nextKeyframeId++;
            anchorSubmap.timestamp_sec = CACurrentMediaTime();
            anchorSubmap.T_world_keyframe = _flashStationAnchorPose;
            anchorSubmap.local_points = statCloud;

            _projectStore.appendKeyframeToWal(anchorSubmap);
            _poseGraph.addKeyframeSubmap(anchorSubmap);
            _poseGraph.addControlPointPoseFactor(
                anchorSubmap.keyframe_id,
                _flashStationAnchorPose,
                {1500.0, 1500.0, 1500.0, 3000.0, 3000.0, 3000.0},
                avscan::backend::FactorType::FLASH_ANCHOR);
            // Lock stationary flash-scan surfels as zero-drift anchors in AV-SLAM
            _agnosticEngine.coreEngine().injectTerrestrialAnchor(_flashStationAnchorPose, statCloud);

            _cachedGlobalCloud = _poseGraph.buildGloballyConsistentPointCloud(2, kLiveDisplayVoxelM);
            rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
            _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
                _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.08);

            [self resumeSlamAfterFlashStation];
        } else {
            avscan::processing::CleanupConfig stCfg;
            stCfg.enable_dynamic_filter = false;
            stCfg.voxel_size_m = 0.010;  // 1 cm ultra-dense fusion for stationary terrestrial scans
            std::vector<avscan::core::LidarPointXYZIRT> cleanedStation;
            _lastCleanupStats = avscan::processing::PointCloudCleanup::runCloudCleanupPipeline(
                statCloud, cleanedStation, stCfg);
            _cachedGlobalCloud = cleanedStation.empty() ? statCloud : std::move(cleanedStation);
            std::vector<avscan::core::KeyframeSubmap> stSubmaps;
            avscan::core::KeyframeSubmap sm;
            sm.keyframe_id = 1;
            sm.T_world_keyframe = avscan::math::SE3d::Identity();
            sm.local_points = statCloud;
            stSubmaps.push_back(sm);
            std::vector<avscan::backend::PoseGraphFactor> emptyFactors;
            _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
                _cachedGlobalCloud, stSubmaps, emptyFactors, 0.08);
            _isTerrestrialStationActive = NO;
            [_cameraManager stopCapture];
        }
    }
    return ok;
}

- (BOOL)resumeSlamAfterFlashStation {
    _isSlamPausedForStation = NO;
    _isTerrestrialStationActive = NO;
    _acquisitionMode = AVScanAcquisitionModeMobileSlam;
    _agnosticEngine.coreEngine().resetPose(_flashStationAnchorPose);
    return YES;
}

- (uint32_t)currentTerrestrialStopIndex {
    return _stationManager ? _stationManager->getCurrentStopIndex() : 0;
}

- (size_t)completedTerrestrialStopCount {
    return _stationManager ? _stationManager->getCompletedStops().size() : 0;
}

- (double)terrestrialAccumulationProgress {
    return _stationManager ? _stationManager->getCurrentAccumulationProgress() : 0.0;
}

- (BOOL)isTerrestrialStationary {
    return _stationManager ? (_stationManager->isStationary() ? YES : NO) : NO;
}

- (avscan::terrestrial::TerrestrialCaptureState)currentTerrestrialCaptureState {
    return _stationManager ? _stationManager->getCaptureState() : avscan::terrestrial::TerrestrialCaptureState::IDLE;
}

- (avscan::terrestrial::TerrestrialStationMetadata)currentTerrestrialStationMetadata {
    return _stationManager ? _stationManager->getStationMetadata() : avscan::terrestrial::TerrestrialStationMetadata{};
}

@end
