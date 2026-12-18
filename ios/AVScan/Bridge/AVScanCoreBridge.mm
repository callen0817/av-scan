#import "AVScanCoreBridge.h"
#import <UIKit/UIKit.h>
#import <CoreMotion/CoreMotion.h>
#import <CoreLocation/CoreLocation.h>
#include "avscan/backend/VisualPlaceRecognizer.hpp"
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
constexpr size_t kMaxLiveDisplayPoints = 350000; // Bound live iOS RAM; auto-coarsens voxel size so new data NEVER stops!

inline avscan::slam::VoxelKey liveVoxelKey(double x, double y, double z, double voxelM = kLiveDisplayVoxelM) {
    const double invV = 1.0 / std::max(0.01, voxelM);
    return {
        static_cast<int64_t>(std::floor(x * invV)),
        static_cast<int64_t>(std::floor(y * invV)),
        static_cast<int64_t>(std::floor(z * invV))
    };
}

void rebuildLiveVoxelIndex(
    const std::vector<avscan::core::LidarPointXYZIRT>& cloud,
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>& voxelIndex,
    double voxelM = kLiveDisplayVoxelM) {
    voxelIndex.clear();
    voxelIndex.reserve(cloud.size());
    for (size_t i = 0; i < cloud.size(); ++i) {
        const auto& p = cloud[i];
        voxelIndex[liveVoxelKey(p.x, p.y, p.z, voxelM)] = i;
    }
}

void coarsenLiveCloudInPlace(
    std::vector<avscan::core::LidarPointXYZIRT>& cloud,
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>& voxelIndex,
    double& ioVoxelM) {
    ioVoxelM = std::min(0.25, ioVoxelM * 1.55);
    std::vector<avscan::core::LidarPointXYZIRT> nextCloud;
    nextCloud.reserve(cloud.size() / 2 + 1024);
    voxelIndex.clear();
    voxelIndex.reserve(cloud.size() / 2 + 1024);
    for (const auto& p : cloud) {
        const auto key = liveVoxelKey(p.x, p.y, p.z, ioVoxelM);
        auto it = voxelIndex.find(key);
        if (it == voxelIndex.end()) {
            voxelIndex.emplace(key, nextCloud.size());
            nextCloud.push_back(p);
        } else if (p.colorized && !nextCloud[it->second].colorized) {
            nextCloud[it->second] = p;
        }
    }
    cloud.swap(nextCloud);
}

void mergePointsIntoLiveCloud(
    const std::vector<avscan::core::LidarPointXYZIRT>& pts,
    size_t stride,
    std::vector<avscan::core::LidarPointXYZIRT>& cloud,
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>& voxelIndex,
    double& ioVoxelM) {
    static constexpr int64_t kAdj6[6][3] = {
        {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
    };
    const size_t step = std::max<size_t>(1, stride);
    for (size_t i = 0; i < pts.size(); i += step) {
        const auto& p = pts[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        // If live display cloud nears RAM cap, smoothly coarsen display voxel grid so NEW LiDAR data
        // NEVER stops rendering on screen (full-density submaps stay untouched on disk for Export!)
        if (cloud.size() >= kMaxLiveDisplayPoints - 10000) {
            coarsenLiveCloudInPlace(cloud, voxelIndex, ioVoxelM);
        }
        const auto key = liveVoxelKey(p.x, p.y, p.z, ioVoxelM);
        auto it = voxelIndex.find(key);
        if (it == voxelIndex.end()) {
            // Color-Priority Filter: when lingering in an area for higher density, NEVER let uncolorized
            // grayscale LiDAR noise create speckles immediately in front of / adjacent to already-colorized surfaces!
            if (!p.colorized) {
                bool nearColorized = false;
                for (int n = 0; n < 6; ++n) {
                    avscan::slam::VoxelKey nk{key.x + kAdj6[n][0], key.y + kAdj6[n][1], key.z + kAdj6[n][2]};
                    auto nit = voxelIndex.find(nk);
                    if (nit != voxelIndex.end() && cloud[nit->second].colorized) {
                        nearColorized = true;
                        break;
                    }
                }
                if (nearColorized) continue;
            }
            voxelIndex.emplace(key, cloud.size());
            cloud.push_back(p);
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

struct IosExtraLidarConfig {
    std::string id;
    bool enabled{false};
    std::string sensor_ip{"192.168.1.201"};
    uint16_t msop_port{6700};
    uint16_t difop_port{7789};
    uint16_t imu_port{6689};
    std::string transport{"Ethernet"};     // "Ethernet" or "USB"
    std::string model{"Auto"};             // "Auto", "RoboSense Airy", "Livox Mid-360", "Ouster OS0/OS1", "Hesai XT/JT", "Generic LiDAR"
    bool auto_calibrate_extrinsic{true};
};

struct IosExtraLidarRuntime {
    avscan::core::LidarFrame latest_frame;
    double latest_host_time_sec{0.0};
    uint64_t frame_count{0};
    avscan::core::AiryFactoryCalibration factory_calib;
    bool has_factory_calib{false};
    avscan::math::Vec3d gravity_ema{0.0, 0.0, 0.0};
    bool has_gravity{false};
    uint64_t imu_count{0};
};

struct IosGnssRtkSourceConfig {
    std::string id;
    std::string display_name;
    bool enabled{false};
    bool is_built_in{false};
    std::string tcp_host;                 // Blank = UDP listener on udp_port; non-blank = TCP client
    uint16_t udp_port{7790};
    std::string parent_rig_id{"primary"}; // "primary", "lidar_1", "lidar_2"
    bool use_for_imu{false};
    bool use_for_rtk{true};
};

inline const char* gnssFixQualityLabel(avscan::sensors::GnssFixQuality q) {
    switch (q) {
        case avscan::sensors::GnssFixQuality::RTK_FIXED: return "RTK FIXED";
        case avscan::sensors::GnssFixQuality::RTK_FLOAT: return "RTK FLOAT";
        case avscan::sensors::GnssFixQuality::DGPS: return "DGPS";
        case avscan::sensors::GnssFixQuality::GPS_SINGLE: return "GPS";
        default: return "NO FIX";
    }
}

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
    std::unordered_map<std::string, IosExtraLidarRuntime> _extraLidarRuntime;
    std::unordered_map<std::string, avscan::core::LidarFrame> _extraLidarLatest;
    std::unordered_map<std::string, uint64_t> _extraLidarFrameCounts;
    std::string _promotedPrimaryLidarId;
    std::atomic<double> _lastPrimaryLidarArrivalSec;
    std::atomic<uint64_t> _secLidarFrameCount;
    CameraCaptureManager *_cameraManager;
    NSMutableOrderedSet<NSString *> *_enabledCameraSet;
    NSMutableSet<NSString *> *_enabledImuIds;
    NSString *_activeUniversalProfileId;
    NSString *_activeUniversalProfileName;
    NSString *_activeHostPlatformId;
    NSString *_activeHostPlatformName;
    NSString *_lidar1Transport;
    NSString *_lidar1Model;
    std::vector<avscan::backend::SurveyControlPoint> _controlPoints;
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
    std::mutex _gnssConfigMutex;
    std::vector<IosGnssRtkSourceConfig> _gnssSourceConfigs;
    std::vector<std::unique_ptr<avscan::sensors::NetworkInertialSenseReceiver>> _netGnssReceivers;
    std::unordered_map<std::string, avscan::sensors::GnssRtkMeasurement> _pendingGnssBySource;
    std::unordered_map<std::string, avscan::sensors::GnssRtkMeasurement> _lastKnownGnssBySource;
    std::unordered_map<std::string, std::pair<double, double>> _latestHdtBySource;
    std::unordered_map<std::string, uint64_t> _gnssFixCountBySource;
    std::unordered_map<std::string, uint64_t> _extImuCountBySource;
    std::unordered_map<std::string, std::vector<avscan::core::ImuMeasurement>> _extraImuBuffers;
    std::unordered_map<std::string, std::string> _extImuParentRig;
    std::atomic<uint64_t> _hostImuSampleCount;
    std::atomic<double> _lastAiryImuArrivalSec;
    std::mutex _visualQueueMutex;
    std::vector<avscan::core::ImuMeasurement> _hostImuBuffer;
    avscan::core::RgbFrame _latestVisualRgb;
    avscan::core::RgbFrame _latestSecondaryRgb;
    avscan::sensors::DepthFrame _latestIosDepthFrame;
    avscan::slam::ExternalPosePrior _latestArkitVioPrior;
    std::vector<avscan::core::LidarPointXYZIRT> _latestArkitSparseBodyPts;
    bool _hasNewVisualRgb;
    bool _hasNewSecondaryRgb;
    bool _hasNewIosDepth;
    bool _appliedIosDepthRigFallback;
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
    avscan::processing::ContinuousSubmapAccumulator _sweepAccumulator;
    avscan::backend::GlobalRefinementReport _lastGlobalRefinementReport;
    std::vector<avscan::backend::SavedMonoKeyframeRef> _savedMonoKeyframes;
    bool _savedMonoScanWasCameraOnly;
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
    std::vector<avscan::core::SlamState> _savedTrajectorySnapshot;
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
    double _liveDisplayVoxelM;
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
        _liveDisplayVoxelM = kLiveDisplayVoxelM;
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
            def2.transport = "Ethernet";
            def2.model = "Auto";
            def2.auto_calibrate_extrinsic = true;
            _extraLidarConfigs.push_back(def2);
        }
        _lidar1Transport = @"Ethernet";
        _lidar1Model = @"Auto";
        _activeHostPlatformId = @"ios_host";
        _activeHostPlatformName = @"iOS / iPadOS (This Device)";
        _enabledCameraSet = [NSMutableOrderedSet orderedSetWithObject:@"Built-in Rear"];
        _enabledImuIds = [NSMutableSet setWithObjects:@"airy_1_imu", @"lidar_2_imu", @"ios_coremotion_imu", nil];
        {
            IosGnssRtkSourceConfig iosGps;
            iosGps.id = "ios_gps";
            iosGps.display_name = "Internal GPS / Compass";
            iosGps.enabled = true;
            iosGps.is_built_in = true;
            iosGps.udp_port = 0;
            iosGps.parent_rig_id = "primary";
            iosGps.use_for_imu = false;
            iosGps.use_for_rtk = true;
            _gnssSourceConfigs.push_back(iosGps);

            IosGnssRtkSourceConfig uins3;
            uins3.id = "uins3_rtk";
            uins3.display_name = "Inertial Sense uINS-3 Dual RTK";
            uins3.enabled = false;
            uins3.is_built_in = false;
            uins3.udp_port = 7790;
            uins3.parent_rig_id = "primary";
            uins3.use_for_imu = true;
            uins3.use_for_rtk = true;
            _gnssSourceConfigs.push_back(uins3);

            IosGnssRtkSourceConfig imx5;
            imx5.id = "imx5_rtk";
            imx5.display_name = "Inertial Sense IMX-5 Dual RTK";
            imx5.enabled = false;
            imx5.is_built_in = false;
            imx5.udp_port = 7791;
            imx5.parent_rig_id = "lidar_2";
            imx5.use_for_imu = true;
            imx5.use_for_rtk = true;
            _gnssSourceConfigs.push_back(imx5);
        }
        _activeUniversalProfileId = @"ios_mounted_airy";
        _activeUniversalProfileName = @"AV ScanAR M (iOS / Android Mobile USB-C Mount + Airy)";
        _primaryCameraEnabled = YES;
        _dualFrontRearCameraEnabled = NO;
        _depthEnabled = YES;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        _selectedCameraSource = @"Auto";
        _primaryGeometryMode = 0; // Auto (LiDAR > Depth > Mono)
        NSInteger savedDensityMm = [[NSUserDefaults standardUserDefaults] integerForKey:@"avscan.exportVoxelSizeMm"];
        _exportVoxelSizeMm = (savedDensityMm == 5 || savedDensityMm == 8 || savedDensityMm == 15) ? savedDensityMm : 8;
        _sweepAccumulator.reset(0.005, 220000);
        _lastGlobalRefinementReport = avscan::backend::GlobalRefinementReport{};
        _hasNewVisualRgb = false;
        _hasNewSecondaryRgb = false;
        _hasNewIosDepth = false;
        _hasNewGnssFix = false;
        _lastPrimaryLidarArrivalSec.store(0.0);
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
            [self syncExtraLidarReceiversForScanning:NO];
        }
    }
    return self;
}

- (void)dealloc {
    [self stopScanningSession];
    std::vector<std::unique_ptr<avscan::sensors::NetworkInertialSenseReceiver>> oldRx;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        oldRx.swap(_netGnssReceivers);
    }
    for (auto &rx : oldRx) {
        if (rx) rx->stop();
    }
}

- (BOOL)isBuiltInIosGpsEnabled {
    std::lock_guard<std::mutex> glk(_gnssConfigMutex);
    for (const auto &c : _gnssSourceConfigs) {
        if (c.is_built_in) {
            return (c.enabled && c.use_for_rtk) ? YES : NO;
        }
    }
    return YES;
}

- (void)syncNetworkGnssReceivers {
    std::vector<std::unique_ptr<avscan::sensors::NetworkInertialSenseReceiver>> oldRx;
    std::vector<IosGnssRtkSourceConfig> snapshot;
    const bool allowExt = avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        oldRx.swap(_netGnssReceivers);
        snapshot = _gnssSourceConfigs;
    }
    for (auto &rx : oldRx) {
        if (rx) rx->stop();
    }
    oldRx.clear();

    if (!_gnssRtkEnabled || !allowExt) {
        return;
    }

    std::vector<std::unique_ptr<avscan::sensors::NetworkInertialSenseReceiver>> newRx;
    AVScanCoreBridge * __weak weakSelf = self;
    for (const auto &cfg : snapshot) {
        if (cfg.is_built_in || !cfg.enabled) continue;
        if (!cfg.use_for_rtk && !cfg.use_for_imu) continue;
        if (cfg.udp_port == 0) continue;

        const std::string srcId = cfg.id;
        const std::string rigId = cfg.parent_rig_id;
        const bool useImu = cfg.use_for_imu;
        const bool useRtk = cfg.use_for_rtk;

        auto rx = std::make_unique<avscan::sensors::NetworkInertialSenseReceiver>();
        rx->setCallbacks(
            [weakSelf, srcId, rigId, useImu](const avscan::core::ImuMeasurement &sample) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (!strongSelf || !useImu) return;
                avscan::core::ImuMeasurement stamped = sample;
                stamped.timestamp_sec = CACurrentMediaTime();
                std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
                auto &buf = strongSelf->_extraImuBuffers[srcId];
                if (buf.size() > 400) {
                    buf.erase(buf.begin(), buf.begin() + 200);
                }
                buf.push_back(stamped);
                strongSelf->_extImuParentRig[srcId] = rigId;
                strongSelf->_extImuCountBySource[srcId] += 1;
            },
            [weakSelf, srcId, rigId, useRtk](const std::string &nmea) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (!strongSelf || !useRtk) return;
                const double nowSec = CACurrentMediaTime();
                avscan::sensors::GnssRtkMeasurement fix;
                std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
                if (!strongSelf->_gnssProcessor.parseNmeaGga(nmea, nowSec, fix)) return;
                fix.source_id = srcId;
                fix.parent_rig_id = rigId;
                auto hIt = strongSelf->_latestHdtBySource.find(srcId);
                if (hIt != strongSelf->_latestHdtBySource.end() && (nowSec - hIt->second.second) <= 2.0) {
                    fix.heading_deg = hIt->second.first;
                    fix.heading_sigma_deg = (fix.fix_quality == avscan::sensors::GnssFixQuality::RTK_FIXED) ? 0.5 : 2.0;
                    fix.has_dual_antenna_heading = true;
                }
                strongSelf->_pendingGnssBySource[srcId] = fix;
                strongSelf->_lastKnownGnssBySource[srcId] = fix;
                strongSelf->_gnssFixCountBySource[srcId] += 1;
                if (!strongSelf->_latestGnssFix.valid ||
                    fix.horizontal_sigma_m <= strongSelf->_latestGnssFix.horizontal_sigma_m + 0.05 ||
                    (nowSec - strongSelf->_latestGnssFix.timestamp_sec) > 2.5) {
                    strongSelf->_latestGnssFix = fix;
                }
                strongSelf->_hasNewGnssFix = true;
                strongSelf->_gpsFixCount.fetch_add(1);
            },
            [weakSelf, srcId, useRtk](double hdtDeg) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (!strongSelf || !useRtk) return;
                const double nowSec = CACurrentMediaTime();
                std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
                strongSelf->_latestHdtBySource[srcId] = {hdtDeg, nowSec};
            });
        if (rx->start(cfg.udp_port, cfg.tcp_host)) {
            newRx.push_back(std::move(rx));
        }
    }
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        _netGnssReceivers = std::move(newRx);
    }
}

- (BOOL)isImuIdAllowed:(NSString *)imuId {
    if (!imuId || imuId.length == 0) return _imuEnabled;
    // Built-in IMU Coupling Policy:
    // - Airy #1 built-in 200Hz IMU is ALWAYS coupled ON whenever Airy #1 is enabled.
    // - Airy #2+ built-in 200Hz IMU is ALWAYS coupled ON whenever that LiDAR is enabled.
    // - iOS CoreMotion IMU is enabled ONLY when using iOS onboard sensors (no external Airy LiDAR)
    //   so iPad screen-frame gravity NEVER corrupts Airy's 45-deg LiDAR LIO!
    if ([imuId isEqualToString:@"airy_1_imu"]) {
        return _lidarEnabled;
    }
    if ([imuId isEqualToString:@"ios_coremotion_imu"]) {
        const bool anyLid = _lidarEnabled || [self hasAnyEnabledExtraLidar];
        return (!anyLid) && _imuEnabled;
    }
    std::lock_guard<std::mutex> lk(_secLidarMutex);
    for (const auto &c : _extraLidarConfigs) {
        NSString *expected = [NSString stringWithUTF8String:(c.id + "_imu").c_str()];
        if ([imuId isEqualToString:expected]) {
            return c.enabled ? YES : NO;
        }
    }
    return _imuEnabled && [_enabledImuIds containsObject:imuId];
}

- (BOOL)hasAnyEnabledExtraLidar {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    for (const auto &c : _extraLidarConfigs) {
        if (c.enabled) return YES;
    }
    return NO;
}

- (std::string)resolveExtraLidarIdForIp:(const std::string &)srcIp {
    // Caller holds _secLidarMutex
    for (const auto &cfg : _extraLidarConfigs) {
        if (cfg.enabled && !cfg.sensor_ip.empty() && cfg.sensor_ip == srcIp) {
            return cfg.id;
        }
    }
    for (const auto &cfg : _extraLidarConfigs) {
        if (cfg.enabled && cfg.sensor_ip.empty() && cfg.msop_port == _netConfig.msop_port) {
            return cfg.id;
        }
    }
    if (!_lidarEnabled) {
        for (const auto &cfg : _extraLidarConfigs) {
            if (cfg.enabled) return cfg.id;
        }
    }
    return std::string("auto_") + srcIp;
}

- (avscan::math::SE3d)extrinsicForCameraName:(const std::string &)camName {
    if (camName == "Built-in Front") {
        return avscan::math::SE3d(
            avscan::math::SO3d::exp(avscan::math::Vec3d(0.0, 0.0, 3.14159265358979323846)),
            avscan::math::Vec3d(0.0, 0.0, 0.0));
    }
    const auto active = avscan::core::DeviceProfileRegistry::instance().activeProfile();
    const bool camIsBuiltIn = (camName.rfind("Built-in", 0) == 0);
    if (camIsBuiltIn && active.uses_external_usb_camera) {
        // Built-in rear camera running alongside external USB-C 336L: use host iPad mount extrinsics if available
        struct utsname sysInfo {};
        if (uname(&sysInfo) == 0 && sysInfo.machine[0]) {
            auto hostProf = avscan::core::DeviceProfileRegistry::instance().getProfileForModel(sysInfo.machine);
            if (hostProf.has_value()) {
                return hostProf->T_cam_lidar;
            }
        }
    }
    return _calibProfile.T_cam_lidar;
}

- (void)handleExtraLidarFrame:(const avscan::core::LidarFrame &)frame lidarId:(const std::string &)lidId {
    const double nowSec = CACurrentMediaTime();
    bool drivePrimary = false;
    avscan::core::AiryFactoryCalibration promotedCalib{};
    bool applyPromotedCalib = false;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        auto &rt = _extraLidarRuntime[lidId];
        rt.latest_frame = frame;
        rt.latest_host_time_sec = nowSec;
        rt.frame_count++;
        _extraLidarLatest[lidId] = frame;
        _extraLidarFrameCounts[lidId]++;
        _secLidarFrameCount.fetch_add(1);

        const double lastPrim = _lastPrimaryLidarArrivalSec.load();
        const bool primaryAbsent =
            (!_lidarEnabled) ||
            (lastPrim <= 0.0 && (!_isScanning || (_scanStartHostTime > 0.0 && (nowSec - _scanStartHostTime) > 0.35))) ||
            (lastPrim > 0.0 && (nowSec - lastPrim) > 1.5);

        bool slotEnabled = (lidId.rfind("auto_", 0) == 0);
        for (auto &c : _extraLidarConfigs) {
            if (c.id == lidId) {
                // Zero-config plug-and-play: if a connected Airy is actively streaming MSOP on this configured
                // port (e.g. 6700/7889) while Primary 6699 has zero frames, auto-enable it immediately!
                if (!c.enabled && primaryAbsent) {
                    c.enabled = true;
                    _secondaryLidarEnabled = YES;
                }
                slotEnabled = c.enabled;
                break;
            }
        }
        if (slotEnabled && primaryAbsent && _promotedPrimaryLidarId.empty()) {
            _promotedPrimaryLidarId = lidId;
            if (rt.has_factory_calib) {
                promotedCalib = rt.factory_calib;
                applyPromotedCalib = true;
            }
        }
        drivePrimary = (!_promotedPrimaryLidarId.empty() && _promotedPrimaryLidarId == lidId);
    }

    if (applyPromotedCalib) {
        std::lock_guard<std::mutex> lock(_stateMutex);
        _factoryCalib = promotedCalib;
        _slamEngine.setFactoryCalibration(promotedCalib);
        _agnosticEngine.coreEngine().setFactoryCalibration(promotedCalib);
    }

    if (drivePrimary) {
        _lastLidarArrivalSec.store(nowSec);
        if (!_isTerrestrialStationActive) {
            _synchronizer.pushLidarFrame(frame, nowSec);
        } else if (_stationManager) {
            _stationManager->pushLidarFrame(frame);
        }
        std::lock_guard<std::mutex> lock(_stateMutex);
        if (!_isScanning && !_isTerrestrialStationActive) {
            _livePreviewCloud = frame.points;
        }
    }
}

- (void)handleExtraLidarImu:(const avscan::core::ImuMeasurement &)imu lidarId:(const std::string &)lidId {
    const double nowSec = CACurrentMediaTime();
    bool drivePrimary = false;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        auto &rt = _extraLidarRuntime[lidId];
        rt.imu_count++;
        const double aNorm = imu.accel_mps2.norm();
        if (aNorm >= 7.5 && aNorm <= 12.0) {
            if (!rt.has_gravity) {
                rt.gravity_ema = imu.accel_mps2;
                rt.has_gravity = true;
            } else {
                rt.gravity_ema = rt.gravity_ema * 0.92 + imu.accel_mps2 * 0.08;
            }
        }
        drivePrimary = (!_promotedPrimaryLidarId.empty() && _promotedPrimaryLidarId == lidId);
    }

    if (!drivePrimary) return;
    NSString *imuKey = [NSString stringWithUTF8String:(lidId + "_imu").c_str()];
    const bool isAuto = (lidId.rfind("auto_", 0) == 0);
    if (isAuto ? !_imuEnabled : ![self isImuIdAllowed:imuKey]) return;

    _lastAiryImuArrivalSec.store(nowSec);
    if (!_isTerrestrialStationActive) {
        _synchronizer.pushImu(imu, nowSec);
    } else if (_stationManager) {
        _stationManager->pushImuMeasurement(imu);
    }
}

- (void)handleExtraLidarDifop:(const avscan::core::AiryFactoryCalibration &)calib lidarId:(const std::string &)lidId {
    bool drivePrimary = false;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        auto &rt = _extraLidarRuntime[lidId];
        rt.factory_calib = calib;
        rt.has_factory_calib = true;
        drivePrimary = (!_lidarEnabled) || (!_promotedPrimaryLidarId.empty() && _promotedPrimaryLidarId == lidId);
    }
    if (!drivePrimary) return;
    std::lock_guard<std::mutex> lock(_stateMutex);
    const double dRotDeg =
        (_factoryCalib.T_imu_lidar.so3.inverse() * calib.T_imu_lidar.so3).log().norm() *
        (180.0 / 3.14159265358979323846);
    _factoryCalib = calib;
    _slamEngine.setFactoryCalibration(calib);
    _agnosticEngine.coreEngine().setFactoryCalibration(calib);
    if (dRotDeg > 5.0 && _isScanning && _poseGraph.getSubmaps().size() <= 5) {
        _poseGraph.clear();
    _savedMonoKeyframes.clear();
    _savedMonoScanWasCameraOnly = true;
        _scDatabase.clear();
        _sweepAccumulator.reset(0.005, 220000);
        _lastGlobalRefinementReport = avscan::backend::GlobalRefinementReport{};
        _cachedGlobalCloud.clear();
        _liveDisplayVoxelIndex.clear();
        _savedTrajectorySnapshot.clear();
        _keyframeTraveledDist.clear();
        _nextKeyframeId = 1;
        _totalTraveledDistM = 0.0;
        _unclosedTrajectoryDistM = 0.0;
        _hasPrevOdomPos = false;
    }
}

- (void)syncExtraLidarReceiversForScanning:(BOOL)forScanning {
    const bool allowExt = avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors;
    if (!allowExt) return;

    // CRITICAL: NEVER hold _secLidarMutex while calling stop()/start() on AiryUdpReceiver!
    // Receiver worker threads lock _secLidarMutex inside their packet callbacks (AB-BA UI deadlock!).
    std::vector<std::unique_ptr<avscan::sensors::AiryUdpReceiver>> oldReceivers;
    std::vector<IosExtraLidarConfig> cfgsCopy;
    std::vector<std::string> reservedIps;
    bool anyExtraEnabled = false;
    const bool lidarOn = _lidarEnabled ? true : false;
    const std::string activeDir = (_activeProjectDir.length > 0) ? std::string(_activeProjectDir.UTF8String) : std::string();
    const avscan::sensors::AiryNetworkConfig netCfgCopy = _netConfig;

    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        oldReceivers.swap(_extraLidarReceivers);
        cfgsCopy = _extraLidarConfigs;
        for (const auto &cfg : cfgsCopy) {
            if (!cfg.enabled) continue;
            anyExtraEnabled = true;
            if (!cfg.sensor_ip.empty()) reservedIps.push_back(cfg.sensor_ip);
        }
    }

    // Stop old extra receivers completely outside _secLidarMutex
    for (auto &rx : oldReceivers) { if (rx) rx->stop(); }
    oldReceivers.clear();

    // Keep primary UDP receiver configured for IP-based demux whenever ANY LiDAR is enabled
    // (catches Airy #2 on shared 6699 OR Airy #2 whose MSOP/DIFOP moved to 6700/7889 but IMU stayed on 6688!)
    if (_udpReceiver) {
        // When starting a new scan on iOS, cleanly cycle the UDP receiver sockets (outside any mutex!)
        // so a stale or iOS-suspended BSD socket from the prior scan/export NEVER forces a LiDAR power cycle!
        if (forScanning && _udpReceiver->isRunning()) {
            _udpReceiver->stop();
        }
        _udpReceiver->setExpectedPrimaryIp(
            lidarOn ? netCfgCopy.sensor_ip : std::string("__PRIMARY_DISABLED__"),
            !lidarOn);
        _udpReceiver->setSecondaryReservedIps(reservedIps);
        if (lidarOn || anyExtraEnabled) {
            if (forScanning && lidarOn && !activeDir.empty()) {
                std::string rawPath = activeDir + "/raw_capture.avraw";
                _udpReceiver->startRawRecording(rawPath);
            }
            if (!_udpReceiver->isRunning()) {
                _udpReceiver->start();
            }
        }
    }

    // Bind UDP receivers for configured extra Airy ports (e.g. 6700/7889/6689) outside _secLidarMutex
    std::vector<std::unique_ptr<avscan::sensors::AiryUdpReceiver>> newReceivers;
    for (const auto &cfg : cfgsCopy) {
        if (cfg.msop_port == netCfgCopy.msop_port) continue; // Zero-collision IP demux via _udpReceiver
        avscan::sensors::AiryNetworkConfig secCfg = netCfgCopy;
        secCfg.sensor_ip = cfg.sensor_ip;
        secCfg.msop_port = cfg.msop_port;
        secCfg.difop_port = (cfg.difop_port == netCfgCopy.difop_port) ? 0 : cfg.difop_port;
        secCfg.imu_port = (cfg.imu_port == netCfgCopy.imu_port) ? 0 : cfg.imu_port;
        auto rx = std::make_unique<avscan::sensors::AiryUdpReceiver>(secCfg);
        rx->setMultiSourceDemuxEnabled(false);
        std::string lidId = cfg.id;
        AVScanCoreBridge * __weak weakSelf = self;
        rx->setCallbacks(
            [weakSelf, lidId](const avscan::core::LidarFrame &secFrame) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (strongSelf) [strongSelf handleExtraLidarFrame:secFrame lidarId:lidId];
            },
            [weakSelf, lidId](const avscan::core::ImuMeasurement &secImu) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (strongSelf) [strongSelf handleExtraLidarImu:secImu lidarId:lidId];
            },
            [weakSelf, lidId](const avscan::core::AiryFactoryCalibration &secCal) {
                AVScanCoreBridge *strongSelf = weakSelf;
                if (strongSelf) [strongSelf handleExtraLidarDifop:secCal lidarId:lidId];
            });
        if (forScanning && cfg.enabled && !lidarOn && newReceivers.empty() && !activeDir.empty()) {
            std::string rawPath = activeDir + "/raw_" + lidId + ".avraw";
            rx->startRawRecording(rawPath);
        }
        rx->start();
        newReceivers.push_back(std::move(rx));
    }

    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        _extraLidarReceivers.swap(newReceivers);
    }
    for (auto &rx : newReceivers) { if (rx) rx->stop(); }
}

- (void)setupCallbacks {
    AVScanCoreBridge * __weak weakSelf = self;

    _udpReceiver->setCallbacks(
        [weakSelf](const avscan::core::LidarFrame &frame) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_lidarEnabled) return;
            double nowSec = CACurrentMediaTime();
            strongSelf->_lastPrimaryLidarArrivalSec.store(nowSec);
            strongSelf->_lastLidarArrivalSec.store(nowSec);
            if (!strongSelf->_isScanning) {
                std::lock_guard<std::mutex> slk(strongSelf->_secLidarMutex);
                strongSelf->_promotedPrimaryLidarId.clear();
            }
            if (!strongSelf->_isTerrestrialStationActive) {
                if (strongSelf->_isScanning) {
                    strongSelf->_synchronizer.pushLidarFrame(frame, nowSec);
                }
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
            if (!strongSelf) return;
            // Allow port-6688 Airy IMU whenever Primary Airy is enabled OR a port-6700 Airy whose IMU stayed on
            // default port 6688 is active/promoted — NEVER drop the connected Airy's built-in 200Hz IMU!
            const bool allowAiryImu = strongSelf->_lidarEnabled || [strongSelf hasAnyEnabledExtraLidar];
            if (!allowAiryImu) return;
            double nowSec = CACurrentMediaTime();
            strongSelf->_lastAiryImuArrivalSec.store(nowSec);
            if (!strongSelf->_isTerrestrialStationActive) {
                if (strongSelf->_isScanning) {
                    strongSelf->_synchronizer.pushImu(imu, nowSec);
                }
            } else if (strongSelf->_stationManager) {
                strongSelf->_stationManager->pushImuMeasurement(imu);
            }
        },
        [weakSelf](const avscan::core::AiryFactoryCalibration &calib) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !strongSelf->_lidarEnabled) return;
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
        // _onNamedFrame is the single authoritative RGB delivery path for _latestVisualRgb and _synchronizer
        // (avoids double-copying 2.8 MB frames and double-pushing into TimeSynchronizer in ARKit/AVFoundation modes!).
        if (!strongSelf->_isTerrestrialStationActive) {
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

    // Zero-collision per-IP secondary Airy demux on primary ports (6699/7788/6688):
    // Routes secondary Airys sharing port 6699 OR whose IMU stayed on default port 6688!
    _udpReceiver->setSecondaryFrameCallback([weakSelf](const std::string &srcIp, const avscan::core::LidarFrame &secFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        std::string lidId;
        {
            std::lock_guard<std::mutex> slk(strongSelf->_secLidarMutex);
            lidId = [strongSelf resolveExtraLidarIdForIp:srcIp];
        }
        [strongSelf handleExtraLidarFrame:secFrame lidarId:lidId];
    });
    _udpReceiver->setSecondaryImuCallback([weakSelf](const std::string &srcIp, const avscan::core::ImuMeasurement &secImu) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        std::string lidId;
        {
            std::lock_guard<std::mutex> slk(strongSelf->_secLidarMutex);
            lidId = [strongSelf resolveExtraLidarIdForIp:srcIp];
        }
        [strongSelf handleExtraLidarImu:secImu lidarId:lidId];
    });
    _udpReceiver->setSecondaryDifopCallback([weakSelf](const std::string &srcIp, const avscan::core::AiryFactoryCalibration &secCal) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        std::string lidId;
        {
            std::lock_guard<std::mutex> slk(strongSelf->_secLidarMutex);
            lidId = [strongSelf resolveExtraLidarIdForIp:srcIp];
        }
        [strongSelf handleExtraLidarDifop:secCal lidarId:lidId];
    });

    // N-Camera named callback (simultaneous Built-in Rear + Front + External USB-C 336L / VITURE!)
    [_cameraManager setNamedFrameCallback:[weakSelf](const std::string &camName, const avscan::core::RgbFrame &rgbFrame) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf || !strongSelf->_primaryCameraEnabled) return;
        const bool anyLid = strongSelf->_lidarEnabled || [strongSelf hasAnyEnabledExtraLidar];
        std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
        NSString *primaryName = strongSelf->_enabledCameraSet.firstObject ?: @"Built-in Rear";
        if (camName == primaryName.UTF8String) {
            strongSelf->_latestVisualRgb = rgbFrame;
            strongSelf->_hasNewVisualRgb = true;
            if (!strongSelf->_isTerrestrialStationActive &&
                anyLid && !strongSelf->_usingVisualOnlyMode.load()) {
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

    // Native Apple ARKit 6-DoF VIO Sensor Hub callback (FLU pose prior + non-LiDAR sparse features & planes)
    // Strictly a hardware sensor feed into our proprietary avslam_core estimator!
    [_cameraManager setArkitVioCallback:[weakSelf](double timestampSec,
                                                   const avscan::math::SE3d &T_world_body_flu,
                                                   bool highConfidence,
                                                   const std::vector<avscan::core::LidarPointXYZIRT> &sparseBodyPts) {
        AVScanCoreBridge *strongSelf = weakSelf;
        if (!strongSelf) return;
        std::lock_guard<std::mutex> vlock(strongSelf->_visualQueueMutex);
        strongSelf->_latestArkitVioPrior.timestamp_sec = timestampSec;
        strongSelf->_latestArkitVioPrior.T_world_body = T_world_body_flu;
        strongSelf->_latestArkitVioPrior.valid = true;
        strongSelf->_latestArkitVioPrior.high_confidence = highConfidence;
        if (!sparseBodyPts.empty()) {
            strongSelf->_latestArkitSparseBodyPts = sparseBodyPts;
        }
    }];
}

#pragma mark - CLLocationManagerDelegate (Built-in iOS GPS + Compass Positioning)

- (void)locationManager:(CLLocationManager *)manager didUpdateLocations:(NSArray<CLLocation *> *)locations {
    (void)manager;
    if (!_gnssRtkEnabled || ![self isBuiltInIosGpsEnabled] || locations.count == 0) return;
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
    fix.source_id = "ios_gps";
    fix.parent_rig_id = "primary";
    fix.valid = true;

    std::lock_guard<std::mutex> vlock(_visualQueueMutex);
    _gnssProcessor.projectToLocalEnu(fix);
    _pendingGnssBySource["ios_gps"] = fix;
    _lastKnownGnssBySource["ios_gps"] = fix;
    _gnssFixCountBySource["ios_gps"] += 1;
    if (!_latestGnssFix.valid ||
        fix.horizontal_sigma_m <= _latestGnssFix.horizontal_sigma_m + 0.05 ||
        (fix.timestamp_sec - _latestGnssFix.timestamp_sec) > 2.5) {
        _latestGnssFix = fix;
    }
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
    _savedMonoKeyframes.clear();
    _savedMonoScanWasCameraOnly = true;
    _scDatabase.clear();
    _cachedGlobalCloud.clear();
    _liveDisplayVoxelIndex.clear();
    _keyframeTraveledDist.clear();
    _poiPhotos.clear();
    _controlPoints.clear();
    NSString *cpCsv = [scanDir stringByAppendingPathComponent:@"control_points.csv"];
    if ([[NSFileManager defaultManager] fileExistsAtPath:cpCsv]) {
        avscan::backend::ControlPointManager::loadControlPointsCsv(cpCsv.UTF8String, _controlPoints);
    }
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
    std::vector<IosGnssRtkSourceConfig> cfgs;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        cfgs = _gnssSourceConfigs;
    }
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    {
        std::lock_guard<std::mutex> vlock(_visualQueueMutex);
        for (const auto &c : cfgs) {
            if (!c.enabled) continue;
            auto it = _lastKnownGnssBySource.find(c.id);
            if (it != _lastKnownGnssBySource.end() && it->second.valid) {
                const auto &f = it->second;
                NSString *hdt = f.has_dual_antenna_heading
                    ? [NSString stringWithFormat:@" · HDT %.0f°", f.heading_deg]
                    : ((c.is_built_in && _latestCompassHeadingDeg >= 0.0)
                        ? [NSString stringWithFormat:@" · Hdg %.0f°", _latestCompassHeadingDeg]
                        : @"");
                [parts addObject:[NSString stringWithFormat:@"%s: %s ±%.2fm%@",
                                  c.id.c_str(), gnssFixQualityLabel(f.fix_quality),
                                  f.horizontal_sigma_m, hdt]];
            } else if (c.is_built_in) {
                [parts addObject:@"iOS GPS: Searching..."];
            } else {
                const uint64_t imuCnt = _extImuCountBySource.count(c.id) ? _extImuCountBySource[c.id] : 0;
                if (imuCnt > 0) {
                    [parts addObject:[NSString stringWithFormat:@"%s: IMU LIVE (%llu) / Waiting RTK",
                                      c.id.c_str(), (unsigned long long)imuCnt]];
                } else {
                    [parts addObject:[NSString stringWithFormat:@"%s: Listening %s:%u",
                                      c.id.c_str(),
                                      c.tcp_host.empty() ? "UDP" : c.tcp_host.c_str(),
                                      c.udp_port]];
                }
            }
        }
    }
    if (parts.count == 0) return @"GNSS/RTK ON (Select a receiver below)";
    return [parts componentsJoinedByString:@" + "];
}

- (void)setLidarEnabled:(BOOL)lidarEnabled {
    _lidarEnabled = lidarEnabled;
    if (lidarEnabled) {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        _promotedPrimaryLidarId.clear();
    } else if (![self hasAnyEnabledExtraLidar] && _primaryGeometryMode == 1) {
        // Switching to iOS-only (no LiDAR enabled): never stay stuck in LiDAR-Only geometry mode
        _primaryGeometryMode = 0;
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
}

- (void)setGnssRtkEnabled:(BOOL)gnssRtkEnabled {
    _gnssRtkEnabled = gnssRtkEnabled;
    if (!gnssRtkEnabled) {
        {
            std::lock_guard<std::mutex> vlock(_visualQueueMutex);
            _hasNewGnssFix = false;
            _pendingGnssBySource.clear();
        }
        dispatch_async(dispatch_get_main_queue(), ^{
            if (self->_locationManager) {
                [self->_locationManager stopUpdatingLocation];
                [self->_locationManager stopUpdatingHeading];
            }
        });
    } else if (_isScanning && [self isBuiltInIosGpsEnabled]) {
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
    [self syncNetworkGnssReceivers];
}

- (NSString *)imuStatusSummary {
    if (!_imuEnabled) return @"OFF";
    const uint64_t hostCnt = _hostImuSampleCount.load();
    const auto pkt = [self currentPacketStats];
    uint64_t secImuCnt = 0;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        for (const auto &kv : _extraLidarRuntime) secImuCnt += kv.second.imu_count;
    }
    decltype(_agnosticEngine.getExternalImuStatuses()) extImuAlign;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        extImuAlign = _agnosticEngine.getExternalImuStatuses();
    }
    std::unordered_map<std::string, uint64_t> extCounts;
    {
        std::lock_guard<std::mutex> vlock(_visualQueueMutex);
        extCounts = _extImuCountBySource;
    }
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    if ([self isImuIdAllowed:@"airy_1_imu"] && pkt.imu_packets_valid > 0) {
        [parts addObject:[NSString stringWithFormat:@"Airy #1 200Hz (%llu)", (unsigned long long)pkt.imu_packets_valid]];
    }
    if (secImuCnt > 0) {
        [parts addObject:[NSString stringWithFormat:@"Airy #2+ 200Hz (%llu)", (unsigned long long)secImuCnt]];
    }
    for (const auto &kv : extCounts) {
        if (kv.second == 0) continue;
        const std::string alignKey = kv.first + "_imu";
        auto aIt = extImuAlign.find(alignKey);
        if (aIt != extImuAlign.end() && aIt->second.locked) {
            [parts addObject:[NSString stringWithFormat:@"%s Gyro-Synced %.1f° (%llu)",
                              kv.first.c_str(), aIt->second.residual_deg, (unsigned long long)kv.second]];
        } else {
            [parts addObject:[NSString stringWithFormat:@"%s IMU (%llu)",
                              kv.first.c_str(), (unsigned long long)kv.second]];
        }
    }
    if ([self isImuIdAllowed:@"ios_coremotion_imu"] && _motionManager.isDeviceMotionAvailable) {
        [parts addObject:[NSString stringWithFormat:@"iOS 100Hz (%llu)", (unsigned long long)hostCnt]];
    }
    if (parts.count > 0) return [parts componentsJoinedByString:@" + "];
    return @"IMU enabled (waiting)";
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

- (NSString *)activePrimaryLidarLabel {
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    if (!_promotedPrimaryLidarId.empty()) {
        for (const auto &c : _extraLidarConfigs) {
            if (c.id == _promotedPrimaryLidarId) {
                return [NSString stringWithFormat:@"%s (%s:%u — PROMOTED PRIMARY)",
                        c.id.c_str(), c.sensor_ip.c_str(), c.msop_port];
            }
        }
        return [NSString stringWithFormat:@"%s (PROMOTED PRIMARY)", _promotedPrimaryLidarId.c_str()];
    }
    if (_lidarEnabled) {
        return [NSString stringWithFormat:@"LiDAR 1 (%s:%u)", _netConfig.sensor_ip.c_str(), _netConfig.msop_port];
    }
    for (const auto &c : _extraLidarConfigs) {
        if (c.enabled) {
            return [NSString stringWithFormat:@"%s (%s:%u — Standby Standalone)",
                    c.id.c_str(), c.sensor_ip.c_str(), c.msop_port];
        }
    }
    return @"LiDAR OFF (Depth / Mono Mode)";
}

- (NSString *)agnosticModeSummary {
    std::lock_guard<std::mutex> lock(_stateMutex);
    auto st = _agnosticEngine.getAgnosticStatus();
    if (!st.mode_summary.empty()) {
        return [NSString stringWithUTF8String:st.mode_summary.c_str()];
    }
    return [NSString stringWithUTF8String:avscan::slam::SensorAgnosticSlamEngine::describeChannelMask(st.active_channels).c_str()];
}

- (NSString *)multiLidarSyncStatusSummary {
    const auto discIps = _udpReceiver ? _udpReceiver->discoveredSourceIps() : std::vector<std::string>{};
    decltype(_agnosticEngine.getLidarExtrinsicStatuses()) statuses;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        statuses = _agnosticEngine.getLidarExtrinsicStatuses();
    }
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    size_t enabledExtra = 0;
    for (const auto &c : _extraLidarConfigs) if (c.enabled) enabledExtra++;
    if (!_promotedPrimaryLidarId.empty() && (!_lidarEnabled || enabledExtra <= 1)) {
        auto fIt = _extraLidarFrameCounts.find(_promotedPrimaryLidarId);
        uint64_t frms = (fIt != _extraLidarFrameCounts.end()) ? fIt->second : 0;
        return [NSString stringWithFormat:@"Standalone %s LIVE (%llu frms)",
                _promotedPrimaryLidarId.c_str(), (unsigned long long)frms];
    }
    if (enabledExtra == 0 && discIps.size() <= 1) return _lidarEnabled ? @"Single LiDAR" : @"LiDAR OFF";
    const uint64_t secCnt = _secLidarFrameCount.load();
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

- (NSArray<NSDictionary<NSString *, id> *> *)allImuSourcesWithState {
    NSMutableArray<NSDictionary<NSString *, id> *> *arr = [NSMutableArray array];
    const auto pkt = [self currentPacketStats];
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        BOOL iosEn = _imuEnabled && [_enabledImuIds containsObject:@"ios_coremotion_imu"];
        const uint64_t hostCnt = _hostImuSampleCount.load();
        [arr addObject:@{
            @"id": @"ios_coremotion_imu",
            @"name": @"Internal IMU (100Hz)",
            @"subtitle": _motionManager.isDeviceMotionAvailable
                ? [NSString stringWithFormat:@"Internal Device IMU (%llu samples)", (unsigned long long)hostCnt]
                : @"Unavailable on device",
            @"enabled": @(iosEn),
            @"editablePort": @(NO),
            @"imuPort": @(0)
        }];
        BOOL lid1En = _imuEnabled && [_enabledImuIds containsObject:@"airy_1_imu"];
        [arr addObject:@{
            @"id": @"airy_1_imu",
            @"name": @"LiDAR 1 IMU (200Hz)",
            @"subtitle": (pkt.imu_packets_valid > 0)
                ? [NSString stringWithFormat:@"LIVE (%llu pkts · UDP :%u) · Tap to edit port", (unsigned long long)pkt.imu_packets_valid, _netConfig.imu_port]
                : [NSString stringWithFormat:@"Ethernet LiDAR 1 (UDP :%u) · Tap to edit port", _netConfig.imu_port],
            @"enabled": @(lid1En),
            @"editablePort": @(YES),
            @"imuPort": @(_netConfig.imu_port)
        }];
        for (size_t i = 0; i < _extraLidarConfigs.size(); ++i) {
            const auto &c = _extraLidarConfigs[i];
            NSString *imuKey = [NSString stringWithUTF8String:(c.id + "_imu").c_str()];
            BOOL en = _imuEnabled && [_enabledImuIds containsObject:imuKey];
            auto rtIt = _extraLidarRuntime.find(c.id);
            uint64_t cnt = (rtIt != _extraLidarRuntime.end()) ? rtIt->second.imu_count : 0;
            NSString *dispNum = [NSString stringWithFormat:@"LiDAR %zu IMU (200Hz)", i + 2];
            [arr addObject:@{
                @"id": imuKey,
                @"name": dispNum,
                @"subtitle": (cnt > 0)
                    ? [NSString stringWithFormat:@"LIVE (%llu pkts · UDP :%u / :%u) · Tap to edit port", (unsigned long long)cnt, c.imu_port, _netConfig.imu_port]
                    : [NSString stringWithFormat:@"%s (%s · UDP :%u / :%u) · Tap to edit port", c.transport.c_str(), c.sensor_ip.c_str(), c.imu_port, _netConfig.imu_port],
                @"enabled": @(en),
                @"editablePort": @(YES),
                @"imuPort": @(c.imu_port)
            }];
        }
    }
    // Also surface standalone Ethernet Inertial Sense IMUs (uINS-3 / IMX-5) with online gyro-alignment lock status
    decltype(_agnosticEngine.getExternalImuStatuses()) extAlign;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        extAlign = _agnosticEngine.getExternalImuStatuses();
    }
    std::vector<IosGnssRtkSourceConfig> gnssCfgs;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        gnssCfgs = _gnssSourceConfigs;
    }
    std::unordered_map<std::string, uint64_t> extImuCounts;
    {
        std::lock_guard<std::mutex> vlock(_visualQueueMutex);
        extImuCounts = _extImuCountBySource;
    }
    for (const auto &c : gnssCfgs) {
        if (c.is_built_in) continue;
        const std::string imuKey = c.id + "_imu";
        const uint64_t cnt = extImuCounts.count(c.id) ? extImuCounts[c.id] : 0;
        auto aIt = extAlign.find(imuKey);
        NSString *sub = nil;
        if (aIt != extAlign.end() && aIt->second.locked) {
            sub = [NSString stringWithFormat:@"GYRO-SYNCED (%.1f° err · rig=%s · %llu samples)",
                   aIt->second.residual_deg, c.parent_rig_id.c_str(), (unsigned long long)cnt];
        } else if (cnt > 0) {
            sub = [NSString stringWithFormat:@"ALIGNING Gyro (%llu samples · rig=%s)",
                   (unsigned long long)cnt, c.parent_rig_id.c_str()];
        } else {
            sub = [NSString stringWithFormat:@"Standalone Ethernet IMU (%s:%u · rig=%s)",
                   c.tcp_host.empty() ? "UDP" : c.tcp_host.c_str(), c.udp_port, c.parent_rig_id.c_str()];
        }
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:imuKey.c_str()],
            @"name": [NSString stringWithFormat:@"%s IMU (Fine-Tune)", c.display_name.c_str()],
            @"subtitle": sub,
            @"enabled": @((c.enabled && c.use_for_imu) ? YES : NO),
            @"editablePort": @(YES),
            @"imuPort": @(c.udp_port)
        }];
    }
    return arr;
}

- (void)updateImuPortForId:(NSString *)imuId port:(uint16_t)port {
    if (imuId.length == 0 || port == 0) return;
    if ([imuId isEqualToString:@"airy_1_imu"] || [imuId isEqualToString:@"lidar_1_imu"]) {
        avscan::sensors::AiryNetworkConfig cfg = _netConfig;
        cfg.imu_port = port;
        [self updateNetworkConfig:cfg];
        return;
    }
    bool updatedExtra = false;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        for (auto &c : _extraLidarConfigs) {
            NSString *expected = [NSString stringWithUTF8String:(c.id + "_imu").c_str()];
            if ([imuId isEqualToString:expected]) {
                c.imu_port = port;
                updatedExtra = true;
                break;
            }
        }
    }
    if (updatedExtra) {
        [self syncExtraLidarReceiversForScanning:_isScanning];
        return;
    }
    bool updatedExt = false;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        for (auto &c : _gnssSourceConfigs) {
            if (c.is_built_in) continue;
            NSString *k = [NSString stringWithUTF8String:(c.id + "_imu").c_str()];
            if ([imuId isEqualToString:k]) {
                c.udp_port = port;
                updatedExt = true;
                break;
            }
        }
    }
    if (updatedExt) {
        [self syncNetworkGnssReceivers];
    }
}

- (void)addStandaloneImuSource {
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        size_t n = _gnssSourceConfigs.size() + 1;
        IosGnssRtkSourceConfig cfg;
        cfg.id = "ext_imu_" + std::to_string(n);
        cfg.display_name = "External IMU #" + std::to_string(n);
        cfg.enabled = true;
        cfg.is_built_in = false;
        cfg.udp_port = static_cast<uint16_t>(7789 + n);
        cfg.parent_rig_id = "primary";
        cfg.use_for_imu = true;
        cfg.use_for_rtk = false;
        _gnssSourceConfigs.push_back(std::move(cfg));
    }
    _imuEnabled = YES;
    _gnssRtkEnabled = YES;
    [self syncNetworkGnssReceivers];
}

- (void)setImuSourceId:(NSString *)imuId enabled:(BOOL)enabled {
    if (imuId.length == 0) return;
    // Check if this is a standalone Ethernet Inertial Sense IMU toggle
    bool matchedExt = false;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        for (auto &c : _gnssSourceConfigs) {
            if (c.is_built_in) continue;
            NSString *k = [NSString stringWithUTF8String:(c.id + "_imu").c_str()];
            if ([imuId isEqualToString:k]) {
                c.use_for_imu = enabled ? true : false;
                if (enabled) c.enabled = true;
                matchedExt = true;
                break;
            }
        }
    }
    if (matchedExt) {
        if (enabled) _gnssRtkEnabled = YES;
        [self syncNetworkGnssReceivers];
        return;
    }
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    if (enabled) {
        [_enabledImuIds addObject:imuId];
        _imuEnabled = YES;
    } else {
        [_enabledImuIds removeObject:imuId];
        if (_enabledImuIds.count == 0) _imuEnabled = NO;
    }
}

- (NSArray<NSDictionary<NSString *, id> *> *)allGnssRtkSourcesWithState {
    std::vector<IosGnssRtkSourceConfig> cfgs;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        cfgs = _gnssSourceConfigs;
    }
    decltype(_agnosticEngine.getExternalImuStatuses()) extAlign;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        extAlign = _agnosticEngine.getExternalImuStatuses();
    }
    std::unordered_map<std::string, avscan::sensors::GnssRtkMeasurement> knownFixes;
    std::unordered_map<std::string, uint64_t> fixCounts;
    std::unordered_map<std::string, uint64_t> imuCounts;
    double compassHdg = -1.0;
    {
        std::lock_guard<std::mutex> vlock(_visualQueueMutex);
        knownFixes = _lastKnownGnssBySource;
        fixCounts = _gnssFixCountBySource;
        imuCounts = _extImuCountBySource;
        compassHdg = _latestCompassHeadingDeg;
    }

    NSMutableArray<NSDictionary<NSString *, id> *> *out = [NSMutableArray arrayWithCapacity:cfgs.size()];
    for (const auto &c : cfgs) {
        NSString *sub = nil;
        auto fIt = knownFixes.find(c.id);
        const uint64_t fCnt = fixCounts.count(c.id) ? fixCounts[c.id] : 0;
        const uint64_t iCnt = imuCounts.count(c.id) ? imuCounts[c.id] : 0;
        if (c.is_built_in) {
            if (fIt != knownFixes.end() && fIt->second.valid) {
                NSString *hdg = (compassHdg >= 0.0) ? [NSString stringWithFormat:@" · Hdg %.0f°", compassHdg] : @"";
                sub = [NSString stringWithFormat:@"LIVE %s (±%.1fm%@ · %llu fixes)",
                       gnssFixQualityLabel(fIt->second.fix_quality),
                       fIt->second.horizontal_sigma_m, hdg, (unsigned long long)fCnt];
            } else {
                sub = c.enabled ? @"CoreLocation GPS + Compass (Fuses or Fallback)" : @"OFF (Use external RTK only)";
            }
        } else {
            NSString *endpoint = c.tcp_host.empty()
                ? [NSString stringWithFormat:@"UDP :%u", c.udp_port]
                : [NSString stringWithFormat:@"TCP %s:%u", c.tcp_host.c_str(), c.udp_port];
            NSString *roles = [NSString stringWithFormat:@"Rig:%s%@%@",
                               c.parent_rig_id.c_str(),
                               c.use_for_rtk ? @" · RTK" : @"",
                               c.use_for_imu ? @" · IMU" : @""];
            if (fIt != knownFixes.end() && fIt->second.valid) {
                NSString *hdt = fIt->second.has_dual_antenna_heading
                    ? [NSString stringWithFormat:@" · HDT %.0f°", fIt->second.heading_deg]
                    : @"";
                sub = [NSString stringWithFormat:@"LIVE %s ±%.2fm%@ · %@ (%@)",
                       gnssFixQualityLabel(fIt->second.fix_quality),
                       fIt->second.horizontal_sigma_m, hdt, endpoint, roles];
            } else if (iCnt > 0) {
                auto aIt = extAlign.find(c.id + "_imu");
                NSString *syncStr = (aIt != extAlign.end() && aIt->second.locked) ? @"Gyro LOCKED" : @"Gyro Aligning";
                sub = [NSString stringWithFormat:@"IMU LIVE (%llu · %@) · Waiting NMEA · %@",
                       (unsigned long long)iCnt, syncStr, endpoint];
            } else {
                sub = [NSString stringWithFormat:@"%@ · %@ · Tap to edit IP/Port/Rig", endpoint, roles];
            }
        }
        [out addObject:@{
            @"id": [NSString stringWithUTF8String:c.id.c_str()],
            @"name": [NSString stringWithUTF8String:c.display_name.c_str()],
            @"subtitle": sub ?: @"",
            @"enabled": @((_gnssRtkEnabled && c.enabled) ? YES : NO),
            @"isBuiltIn": @(c.is_built_in ? YES : NO),
            @"tcpHost": [NSString stringWithUTF8String:c.tcp_host.c_str()],
            @"udpPort": @(c.udp_port),
            @"parentRig": [NSString stringWithUTF8String:c.parent_rig_id.c_str()],
            @"useForImu": @(c.use_for_imu ? YES : NO),
            @"useForRtk": @(c.use_for_rtk ? YES : NO)
        }];
    }
    return out;
}

- (void)setGnssRtkSourceId:(NSString *)sourceId enabled:(BOOL)enabled {
    if (sourceId.length == 0) return;
    bool isBuiltIn = false;
    bool anyEnabled = false;
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        for (auto &c : _gnssSourceConfigs) {
            if (c.id == sourceId.UTF8String) {
                c.enabled = enabled ? true : false;
                isBuiltIn = c.is_built_in;
            }
            if (c.enabled) anyEnabled = true;
        }
    }
    if (enabled) {
        _gnssRtkEnabled = YES;
    } else if (!anyEnabled) {
        _gnssRtkEnabled = NO;
    }
    if (isBuiltIn) {
        const BOOL runLoc = (_gnssRtkEnabled && enabled && _isScanning);
        dispatch_async(dispatch_get_main_queue(), ^{
            if (!self->_locationManager) return;
            if (runLoc) {
                [self->_locationManager requestWhenInUseAuthorization];
                [self->_locationManager startUpdatingLocation];
                if ([CLLocationManager headingAvailable]) {
                    [self->_locationManager startUpdatingHeading];
                }
            } else {
                [self->_locationManager stopUpdatingLocation];
                [self->_locationManager stopUpdatingHeading];
            }
        });
    }
    [self syncNetworkGnssReceivers];
}

- (void)updateGnssRtkSourceAtIndex:(NSUInteger)index
                           enabled:(BOOL)enabled
                           tcpHost:(NSString *)tcpHost
                           udpPort:(uint16_t)udpPort
                         parentRig:(NSString *)parentRig
                         useForImu:(BOOL)useForImu
                         useForRtk:(BOOL)useForRtk {
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        if (index >= _gnssSourceConfigs.size()) return;
        auto &c = _gnssSourceConfigs[index];
        c.enabled = enabled ? true : false;
        if (!c.is_built_in) {
            c.tcp_host = tcpHost ? tcpHost.UTF8String : "";
            if (udpPort > 0) c.udp_port = udpPort;
            c.parent_rig_id = (parentRig.length > 0) ? parentRig.UTF8String : "primary";
            c.use_for_imu = useForImu ? true : false;
            c.use_for_rtk = useForRtk ? true : false;
        }
    }
    if (enabled) _gnssRtkEnabled = YES;
    [self syncNetworkGnssReceivers];
}

- (void)addExtraGnssRtkSource {
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        size_t n = _gnssSourceConfigs.size() + 1;
        IosGnssRtkSourceConfig cfg;
        cfg.id = "rtk_" + std::to_string(n);
        cfg.display_name = "Ethernet Inertial Sense RTK #" + std::to_string(n);
        cfg.enabled = true;
        cfg.is_built_in = false;
        cfg.udp_port = static_cast<uint16_t>(7789 + n);
        cfg.parent_rig_id = "primary";
        cfg.use_for_imu = true;
        cfg.use_for_rtk = true;
        _gnssSourceConfigs.push_back(std::move(cfg));
    }
    _gnssRtkEnabled = YES;
    [self syncNetworkGnssReceivers];
}

- (void)removeGnssRtkSourceAtIndex:(NSUInteger)index {
    {
        std::lock_guard<std::mutex> glk(_gnssConfigMutex);
        if (index >= _gnssSourceConfigs.size()) return;
        if (_gnssSourceConfigs[index].is_built_in) return;
        _gnssSourceConfigs.erase(_gnssSourceConfigs.begin() + static_cast<ptrdiff_t>(index));
    }
    [self syncNetworkGnssReceivers];
}

- (void)updatePrimaryLidarIp:(NSString *)ip
                    msopPort:(uint16_t)msopPort
                   difopPort:(uint16_t)difopPort
                     imuPort:(uint16_t)imuPort {
    [self updatePrimaryLidarIp:ip msopPort:msopPort difopPort:difopPort imuPort:imuPort transport:nil model:nil];
}

- (void)updatePrimaryLidarIp:(NSString *)ip
                    msopPort:(uint16_t)msopPort
                   difopPort:(uint16_t)difopPort
                     imuPort:(uint16_t)imuPort
                   transport:(NSString *)transport
                       model:(NSString *)model {
    avscan::sensors::AiryNetworkConfig cfg = _netConfig;
    if (ip.length > 0) cfg.sensor_ip = ip.UTF8String;
    if (msopPort > 0) cfg.msop_port = msopPort;
    if (difopPort > 0) cfg.difop_port = difopPort;
    if (imuPort > 0) cfg.imu_port = imuPort;
    if (transport.length > 0) _lidar1Transport = [transport copy];
    if (model.length > 0) {
        _lidar1Model = [model copy];
        if ([model isEqualToString:@"Livox Mid-360"]) {
            [self configureSensorRig:avscan::sensors::GenericSensorRigConfig::presetLivoxMid360()];
        } else if ([model isEqualToString:@"Ouster OS0/OS1"]) {
            [self configureSensorRig:avscan::sensors::GenericSensorRigConfig::presetOusterOs0()];
        } else if ([model isEqualToString:@"RoboSense Airy"] || [model isEqualToString:@"Auto"]) {
            [self configureSensorRig:avscan::sensors::GenericSensorRigConfig::fromAiryFactoryCalibration(_factoryCalib)];
        }
    }
    [self updateNetworkConfig:cfg];
}

- (NSDictionary<NSString *, id> *)lidar1ConfigWithStatus {
    const auto pkt = _udpReceiver ? _udpReceiver->getPacketStats() : avscan::sensors::AiryPacketStats{};
    const BOOL hasLive = (pkt.msop_packets_valid > 0 || pkt.difop_packets_valid > 0);
    NSString *detectedModel = _lidar1Model ?: @"Auto";
    if ([detectedModel isEqualToString:@"Auto"] && hasLive) {
        detectedModel = @"RoboSense Airy (Auto-Detected)";
    }
    return @{
        @"id": @"lidar_1",
        @"displayName": @"LiDAR 1",
        @"enabled": @(_lidarEnabled),
        @"ip": [NSString stringWithUTF8String:_netConfig.sensor_ip.c_str()],
        @"msopPort": @(_netConfig.msop_port),
        @"difopPort": @(_netConfig.difop_port),
        @"imuPort": @(_netConfig.imu_port),
        @"transport": _lidar1Transport ?: @"Ethernet",
        @"model": _lidar1Model ?: @"Auto",
        @"detectedModel": detectedModel,
        @"packets": @(pkt.msop_packets_valid),
        @"difopPackets": @(pkt.difop_packets_valid),
        @"imuPackets": @(pkt.imu_packets_valid)
    };
}

- (NSString *)autoDetectLidarSlot:(NSString *)lidarId transport:(NSString *)transport {
    const BOOL isUsb = (transport && [transport caseInsensitiveCompare:@"USB"] == NSOrderedSame);
    if (isUsb) {
        NSArray<NSString *> *usbCams = [self connectedExternalUsbCameras];
        if (usbCams.count > 0) {
            return [NSString stringWithFormat:@"USB devices detected: %@. (Note: Ethernet LiDARs require Transport=Ethernet; USB cameras/depth sensors appear under Cameras.)",
                    [usbCams componentsJoinedByString:@", "]];
        }
        return @"No USB LiDAR detected on iOS/iPadOS. Connect via USB-C Ethernet adapter (192.168.1.x) or enter manual IP/Ports below.";
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
    NSArray<NSString *> *discIps = [self discoveredLidarIps];
    const auto rep = [self runAiryDiagnostics];
    if (discIps.count > 0) {
        NSString *pickedIp = discIps.firstObject;
        if ([lidarId isEqualToString:@"lidar_1"]) {
            [self updatePrimaryLidarIp:pickedIp msopPort:_netConfig.msop_port difopPort:_netConfig.difop_port imuPort:_netConfig.imu_port transport:@"Ethernet" model:@"RoboSense Airy"];
        } else {
            NSString *altIp = (discIps.count > 1) ? discIps[1] : pickedIp;
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            for (auto &c : _extraLidarConfigs) {
                if (c.id == lidarId.UTF8String) {
                    c.sensor_ip = altIp.UTF8String;
                    c.transport = "Ethernet";
                    c.model = "RoboSense Airy";
                    break;
                }
            }
        }
        return [NSString stringWithFormat:@"Auto-detected Ethernet LiDAR at %@ (Model: RoboSense Airy · Adapter %@).",
                [discIps componentsJoinedByString:@", "], rep.adapter_detected ? @"ONLINE" : @"OK"];
    }
    if (rep.http_reachable || rep.difop_received) {
        return [NSString stringWithFormat:@"Detected RoboSense Airy at %s (HTTP %.1f ms, DIFOP %@).",
                _netConfig.sensor_ip.c_str(), rep.probe_latency_ms, rep.difop_received ? @"ACTIVE" : @"WAITING"];
    }
    return @"No Ethernet LiDAR detected automatically on 192.168.1.x. Verify cable/subnet or enter IP & MSOP/DIFOP/IMU ports manually.";
}

- (NSArray<NSDictionary<NSString *, id> *> *)allCameraDevicesWithState {
    NSArray<NSDictionary<NSString *, id> *> *all = [_cameraManager discoverAllCameras];
    NSDictionary<NSString *, NSNumber *> *fpsMap = [_cameraManager perCameraMeasuredFps];
    NSMutableArray<NSDictionary<NSString *, id> *> *out = [NSMutableArray arrayWithCapacity:all.count];
    NSUInteger internalIdx = 0;
    for (NSDictionary *d in all) {
        NSString *nm = d[@"name"] ?: @"Camera";
        BOOL isExt = [d[@"isExternal"] boolValue];
        BOOL en = [_enabledCameraSet containsObject:nm];
        double fps = [fpsMap[nm] doubleValue];
        NSString *disp = nm;
        if (!isExt) {
            internalIdx++;
            if ([nm localizedCaseInsensitiveContainsString:@"Rear"]) {
                disp = @"Internal Camera (Rear)";
            } else if ([nm localizedCaseInsensitiveContainsString:@"Front"]) {
                disp = @"Internal Camera (Front)";
            } else {
                disp = [NSString stringWithFormat:@"Internal Camera %lu", (unsigned long)internalIdx];
            }
        }
        [out addObject:@{
            @"name": nm,
            @"displayName": disp,
            @"isExternal": @(isExt),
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
            const BOOL anyLid = (_lidarEnabled || [self hasAnyEnabledExtraLidar]) ? YES : NO;
            const BOOL useArkit = anyLid ? (_autoCalibActive.load() ? YES : NO) : (_depthEnabled || _imuEnabled);
            [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames]
                                       enableArkitDepth:useArkit
                                      enableArkitPlanes:(!anyLid && useArkit)];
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
    // Snapshot engine statuses under _stateMutex FIRST, then lock _secLidarMutex separately
    // so we NEVER hold both mutexes simultaneously (eliminates ABBA lock-order inversion!).
    decltype(_agnosticEngine.getLidarExtrinsicStatuses()) statuses;
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        statuses = _agnosticEngine.getLidarExtrinsicStatuses();
    }
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    NSMutableArray<NSDictionary<NSString *, id> *> *arr = [NSMutableArray arrayWithCapacity:_extraLidarConfigs.size()];
    for (const auto &c : _extraLidarConfigs) {
        auto fIt = _extraLidarFrameCounts.find(c.id);
        uint64_t frms = (fIt != _extraLidarFrameCounts.end()) ? fIt->second : 0;
        auto sIt = statuses.find(c.id);
        BOOL locked = (sIt != statuses.end() && sIt->second.locked) ? YES : NO;
        double rmseMm = (sIt != statuses.end()) ? (sIt->second.rmse_m * 1000.0) : 0.0;
        BOOL promoted = (!_promotedPrimaryLidarId.empty() && _promotedPrimaryLidarId == c.id) ? YES : NO;
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:c.id.c_str()],
            @"displayName": [NSString stringWithFormat:@"LiDAR %zu", (&c - _extraLidarConfigs.data()) + 2],
            @"enabled": @(c.enabled),
            @"ip": [NSString stringWithUTF8String:c.sensor_ip.c_str()],
            @"msopPort": @(c.msop_port),
            @"difopPort": @(c.difop_port),
            @"imuPort": @(c.imu_port),
            @"transport": [NSString stringWithUTF8String:c.transport.c_str()],
            @"model": [NSString stringWithUTF8String:c.model.c_str()],
            @"autoCalib": @(c.auto_calibrate_extrinsic),
            @"frames": @(frms),
            @"locked": @(locked),
            @"promoted": @(promoted),
            @"rmseMm": @(rmseMm)
        }];
    }
    return arr;
}

- (void)addExtraLidarConfig {
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        size_t idx = _extraLidarConfigs.size() + 2;
        IosExtraLidarConfig cfg;
        cfg.id = "lidar_" + std::to_string(idx);
        cfg.enabled = true;
        cfg.sensor_ip = "192.168.1." + std::to_string(199 + idx);
        cfg.msop_port = static_cast<uint16_t>(6698 + idx);  // 6700, 6701, ...
        cfg.difop_port = static_cast<uint16_t>(7787 + idx); // 7789, 7790, ... (matches +1 from 7788!)
        cfg.imu_port = static_cast<uint16_t>(6687 + idx);   // 6689, 6690, ...
        cfg.transport = "Ethernet";
        cfg.model = "Auto";
        cfg.auto_calibrate_extrinsic = true;
        _extraLidarConfigs.push_back(cfg);
        if (_imuEnabled) {
            [_enabledImuIds addObject:[NSString stringWithUTF8String:(cfg.id + "_imu").c_str()]];
        }
        _secondaryLidarEnabled = YES;
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
}

- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                      autoCalib:(BOOL)autoCalib {
    [self updateExtraLidarAtIndex:index enabled:enabled ip:ip msopPort:msopPort difopPort:difopPort imuPort:0 transport:nil model:nil autoCalib:autoCalib];
}

- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                        imuPort:(uint16_t)imuPort
                      autoCalib:(BOOL)autoCalib {
    [self updateExtraLidarAtIndex:index enabled:enabled ip:ip msopPort:msopPort difopPort:difopPort imuPort:imuPort transport:nil model:nil autoCalib:autoCalib];
}

- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                        imuPort:(uint16_t)imuPort
                      transport:(NSString *)transport
                          model:(NSString *)model
                      autoCalib:(BOOL)autoCalib {
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        if (index >= _extraLidarConfigs.size()) return;
        auto &c = _extraLidarConfigs[index];
        c.enabled = enabled ? true : false;
        if (ip.length > 0) c.sensor_ip = ip.UTF8String;
        if (msopPort > 0) c.msop_port = msopPort;
        if (difopPort > 0) c.difop_port = difopPort;
        if (imuPort > 0) c.imu_port = imuPort;
        if (transport.length > 0) c.transport = transport.UTF8String;
        if (model.length > 0) c.model = model.UTF8String;
        c.auto_calibrate_extrinsic = autoCalib ? true : false;
        if (!c.enabled && _promotedPrimaryLidarId == c.id) {
            _promotedPrimaryLidarId.clear();
        }
        bool anyEn = false;
        for (const auto &e : _extraLidarConfigs) if (e.enabled) anyEn = true;
        _secondaryLidarEnabled = anyEn ? YES : NO;
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
}

- (void)removeExtraLidarAtIndex:(NSUInteger)index {
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        if (index >= _extraLidarConfigs.size()) return;
        const std::string remId = _extraLidarConfigs[index].id;
        if (_promotedPrimaryLidarId == remId) _promotedPrimaryLidarId.clear();
        [_enabledImuIds removeObject:[NSString stringWithUTF8String:(remId + "_imu").c_str()]];
        _extraLidarConfigs.erase(_extraLidarConfigs.begin() + static_cast<ptrdiff_t>(index));
        bool anyEn = false;
        for (const auto &e : _extraLidarConfigs) if (e.enabled) anyEn = true;
        _secondaryLidarEnabled = anyEn ? YES : NO;
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
}

- (void)resetLidarAutoCalibrationForId:(NSString *)lidarId {
    std::lock_guard<std::mutex> lock(_stateMutex);
    _agnosticEngine.resetLidarExtrinsicCalibration(lidarId ? lidarId.UTF8String : "");
}

- (void)refreshDetectedHardware {
    [self syncExtraLidarReceiversForScanning:_isScanning];
    [self syncNetworkGnssReceivers];
}

- (NSString *)multiSensorDiagnosticsReport {
    auto rep = [self runAiryDiagnostics];
    auto pkt = [self currentPacketStats];
    auto sync = [self currentSyncDiagnostics];
    NSMutableString *log = [NSMutableString string];
    [log appendString:@"=== [AV SCAN — MULTI-SENSOR NETWORK & BUS DIAGNOSTICS] ===\n"];
    [log appendFormat:@"Host Device:      %@\n", [self activeHostPlatformName]];
    [log appendFormat:@"Ethernet Adapter: %@  (Host %s)\n",
        rep.adapter_detected ? @"ONLINE" : @"OFFLINE / NOT DETECTED",
        _netConfig.host_expected_ip.c_str()];
    NSArray<NSString *> *ips = [self discoveredLidarIps];
    [log appendFormat:@"Discovered IPs:   %@\n\n", ips.count > 0 ? [ips componentsJoinedByString:@", "] : @"None yet"];

    [log appendFormat:@"[LiDAR 1] %@ | %@ (%@) | %s · MSOP %u / DIFOP %u / IMU %u\n",
        _lidarEnabled ? @"ON" : @"OFF", _lidar1Transport ?: @"Ethernet", _lidar1Model ?: @"Auto",
        _netConfig.sensor_ip.c_str(), _netConfig.msop_port, _netConfig.difop_port, _netConfig.imu_port];
    [log appendFormat:@"  MSOP=%llu  DIFOP=%llu  IMU=%llu  SeqGaps=%llu\n",
        (unsigned long long)pkt.msop_packets_valid, (unsigned long long)pkt.difop_packets_valid,
        (unsigned long long)pkt.imu_packets_valid, (unsigned long long)pkt.msop_sequence_gaps];

    for (NSDictionary *ex in [self extraLidarConfigsWithStatus]) {
        [log appendFormat:@"[%@] %@ | %@ (%@) | %@ · MSOP %u / DIFOP %u / IMU %u | Frames=%llu%@\n",
            ex[@"displayName"], [ex[@"enabled"] boolValue] ? @"ON" : @"OFF",
            ex[@"transport"], ex[@"model"], ex[@"ip"],
            [ex[@"msopPort"] unsignedShortValue], [ex[@"difopPort"] unsignedShortValue], [ex[@"imuPort"] unsignedShortValue],
            [ex[@"frames"] unsignedLongLongValue],
            [ex[@"promoted"] boolValue] ? @" (ACTIVE PRIMARY)" : ([ex[@"locked"] boolValue] ? @" (SYNCED)" : @"")];
    }
    [log appendFormat:@"\nCameras:    %@\n", [self cameraStatusSummary]];
    [log appendFormat:@"IMUs:       %@\n", [self imuStatusSummary]];
    [log appendFormat:@"GPS / RTK:  %@\n", [self gpsStatusSummary]];
    [log appendFormat:@"Depth:      %@\n", [self depthStatusSummary]];
    [log appendFormat:@"Sync:       LiDAR=%llu  IMU=%llu  Cam Offset: %.2f ms\n",
        (unsigned long long)sync.lidar_frames_received,
        (unsigned long long)sync.imu_samples_received,
        sync.calibrated_cam_offset_sec * 1000.0];
    return log;
}

#pragma mark - Host Device Running SLAM (Auto-Populates Default Internal Sensors)

- (NSArray<NSDictionary<NSString *, id> *> *)availableHostPlatforms {
    // Platform-scoped for iOS/iPadOS: show ONLY iOS/iPadOS host + the 5 universal AV ScanAR hardware rigs!
    return @[
        @{@"id": @"ios_host",                    @"name": @"iOS / iPadOS (This Device)",                  @"subtitle": @"Internal Rear Camera, IMU, Depth & GPS"},
        @{@"id": @"scanar_mono_airy",            @"name": @"AV ScanAR (Airy 45° + Monocular USB)",        @"subtitle": @"Airy 45° + Global Shutter Mono USB + Airy IMU"},
        @{@"id": @"scanar_m_mobile_airy",        @"name": @"AV ScanAR M (Mobile Mount + Airy)",           @"subtitle": @"iPhone / iPad Mount + Airy LiDAR + Rear Camera"},
        @{@"id": @"scanar_v4_airy_336l_usb",     @"name": @"AV ScanAR Stereo (Airy 45° + Gemini 336L)",   @"subtitle": @"Audited scanarV4_45deg: Airy + 336L Stereo RGB-D"},
        @{@"id": @"scanar_dual_rtk_uins3",       @"name": @"AV ScanAR Dual RTK (uINS-3)",                 @"subtitle": @"Airy 45° + Mono USB + Inertial Sense uINS-3 Dual RTK (:7790)"},
        @{@"id": @"scanar_stereo_dual_rtk_imx5", @"name": @"AV ScanAR Stereo Dual RTK (IMX-5)",           @"subtitle": @"Audited IG-2/IMX-5 Dual RTK (:7791) + Airy 45° + Gemini 336L"}
    ];
}

- (NSArray<NSDictionary<NSString *, id> *> *)availableScanarRigProfiles {
    auto rigs = avscan::core::DeviceProfileRegistry::instance().scanarRigProfiles();
    NSMutableArray *arr = [NSMutableArray arrayWithCapacity:rigs.size()];
    for (const auto &p : rigs) {
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:p.profile_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"shortLabel": [NSString stringWithUTF8String:p.short_label.c_str()],
            @"hasStereo": @(p.has_stereo_depth),
            @"hasDualRtk": @(p.has_dual_rtk),
            @"rtkModel": [NSString stringWithUTF8String:p.rtk_imu_model.c_str()]
        }];
    }
    return arr;
}

- (NSArray<NSString *> *)iosDeviceFamilies {
    auto fams = avscan::core::DeviceProfileRegistry::instance().familiesForPlatform(
        avscan::core::DeviceTargetPlatform::IOS, false);
    NSMutableArray<NSString *> *out = [NSMutableArray arrayWithCapacity:fams.size()];
    for (const auto &f : fams) {
        [out addObject:[NSString stringWithUTF8String:f.c_str()]];
    }
    return out;
}

- (NSArray<NSString *> *)iosSeriesForFamily:(NSString *)family {
    if (family.length == 0) return @[];
    auto sers = avscan::core::DeviceProfileRegistry::instance().seriesForFamily(
        avscan::core::DeviceTargetPlatform::IOS, family.UTF8String);
    NSMutableArray<NSString *> *out = [NSMutableArray arrayWithCapacity:sers.size()];
    for (const auto &s : sers) {
        [out addObject:[NSString stringWithUTF8String:s.c_str()]];
    }
    return out;
}

- (NSArray<NSDictionary<NSString *, id> *> *)iosProfilesForFamily:(NSString *)family series:(NSString *)series {
    if (family.length == 0 || series.length == 0) return @[];
    auto list = avscan::core::DeviceProfileRegistry::instance().profilesForSeries(
        avscan::core::DeviceTargetPlatform::IOS, family.UTF8String, series.UTF8String);
    NSMutableArray *arr = [NSMutableArray arrayWithCapacity:list.size()];
    for (const auto &p : list) {
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:p.profile_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"shortLabel": [NSString stringWithUTF8String:p.short_label.c_str()],
            @"model": [NSString stringWithUTF8String:p.device_model.c_str()],
            @"hasNativeLidar": @(p.has_native_lidar)
        }];
    }
    return arr;
}

- (NSString *)activeHostPlatformId {
    return _activeHostPlatformId ?: @"ios_host";
}

- (NSString *)activeHostPlatformName {
    return _activeHostPlatformName ?: @"iOS / iPadOS (This Device)";
}

- (void)setHostPlatformWithId:(NSString *)platformId {
    if (platformId.length == 0) return;
    // Normalize legacy aliases cleanly
    if ([platformId isEqualToString:@"scanar_m"]) platformId = @"scanar_m_mobile_airy";
    else if ([platformId isEqualToString:@"scanar_v4"]) platformId = @"scanar_v4_airy_336l_usb";

    _activeHostPlatformId = [platformId copy];
    for (NSDictionary *p in [self availableHostPlatforms]) {
        if ([p[@"id"] isEqualToString:platformId]) {
            _activeHostPlatformName = p[@"name"];
            break;
        }
    }

    [_enabledCameraSet removeAllObjects];
    NSArray<NSDictionary<NSString *, id> *> *allCams = [_cameraManager discoverAllCameras];
    const auto profOpt = avscan::core::DeviceProfileRegistry::instance().getProfile(platformId.UTF8String);

    if ([platformId isEqualToString:@"ios_host"]) {
        _lidarEnabled = NO;
        _depthEnabled = YES;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        _primaryGeometryMode = 0; // Auto (Internal Depth > VIO > Mono)
        [_enabledImuIds addObject:@"ios_coremotion_imu"];
        for (NSDictionary *c in allCams) {
            if (![c[@"isExternal"] boolValue] && [c[@"name"] isEqualToString:@"Built-in Rear"]) {
                [_enabledCameraSet addObject:c[@"name"]];
                break;
            }
        }
        if (_enabledCameraSet.count == 0 && allCams.count > 0) {
            [_enabledCameraSet addObject:allCams.firstObject[@"name"]];
        }
        _primaryCameraEnabled = (_enabledCameraSet.count > 0);
        [self setGnssRtkSourceId:@"ios_gps" enabled:YES];
    } else if ([platformId isEqualToString:@"scanar_m_mobile_airy"]) {
        // AV ScanAR M: Mounted Airy + this iPad/iPhone's rear camera & mount extrinsics
        _lidarEnabled = YES;
        _depthEnabled = NO;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        _primaryGeometryMode = 0;
        [_enabledImuIds removeObject:@"ios_coremotion_imu"];
        [_enabledImuIds addObject:@"airy_1_imu"];
        [_enabledCameraSet addObject:@"Built-in Rear"];
        _primaryCameraEnabled = YES;
        // Preserve active iPad/iPhone mount profile if already on an iOS device; otherwise auto-detect this iOS hardware!
        if (avscan::core::DeviceProfileRegistry::instance().activeProfile().target_platform != avscan::core::DeviceTargetPlatform::IOS) {
            [self detectAndApplyHostDeviceProfile];
        }
    } else if (profOpt.has_value() && profOpt->is_scanar_rig) {
        // External AV ScanAR / ScanAR Stereo / ScanAR Dual RTK (uINS-3) / ScanAR Stereo Dual RTK (IMX-5)
        _lidarEnabled = YES;
        _depthEnabled = NO;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        _primaryGeometryMode = 0;
        [_enabledImuIds removeObject:@"ios_coremotion_imu"];
        [_enabledImuIds addObject:@"airy_1_imu"];
        [self setActiveDeviceProfileWithId:platformId];

        for (NSDictionary *c in allCams) {
            if ([c[@"isExternal"] boolValue]) {
                [_enabledCameraSet addObject:c[@"name"]];
            }
        }
        if (_enabledCameraSet.count == 0) [_enabledCameraSet addObject:@"Built-in Rear"];
        _primaryCameraEnabled = YES;

        // Auto-enable the matching Dual-RTK receiver (uINS-3 :7790 or IMX-5 :7791) when a Dual RTK rig is selected!
        if (profOpt->has_dual_rtk) {
            if (profOpt->rtk_imu_model == "uINS-3") {
                [self setGnssRtkSourceId:@"uins3_rtk" enabled:YES];
                [_enabledImuIds addObject:@"uins3_rtk_imu"];
            } else if (profOpt->rtk_imu_model == "IMX-5") {
                [self setGnssRtkSourceId:@"imx5_rtk" enabled:YES];
                [_enabledImuIds addObject:@"imx5_rtk_imu"];
            }
        }
    }
    _dualFrontRearCameraEnabled = ([_enabledCameraSet containsObject:@"Built-in Rear"] &&
                                   [_enabledCameraSet containsObject:@"Built-in Front"]);
    [self syncExtraLidarReceiversForScanning:_isScanning];
    [self syncNetworkGnssReceivers];
}

#pragma mark - Universal Sensor Profiles & Control Points / Auto-Merge (Windows/Linux Parity)

- (NSArray<NSDictionary<NSString *, id> *> *)availableUniversalProfiles {
    auto all = avscan::sensors::UniversalRigCatalog::allProfiles();
    NSMutableArray<NSDictionary<NSString *, id> *> *out = [NSMutableArray arrayWithCapacity:all.size()];
    for (const auto &p : all) {
        [out addObject:@{
            @"id": [NSString stringWithUTF8String:p.profile_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"description": [NSString stringWithUTF8String:p.description.c_str()]
        }];
    }
    return out;
}

- (NSString *)activeUniversalProfileId {
    return _activeUniversalProfileId ?: @"ios_mounted_airy";
}

- (NSString *)activeUniversalProfileName {
    return _activeUniversalProfileName ?: @"AV ScanAR M";
}

- (void)setUniversalSensorProfileWithId:(NSString *)profileId {
    if (profileId.length == 0) return;
    const std::string target = profileId.UTF8String;
    for (const auto &p : avscan::sensors::UniversalRigCatalog::allProfiles()) {
        if (p.profile_id == target) {
            _activeUniversalProfileId = [NSString stringWithUTF8String:p.profile_id.c_str()];
            _activeUniversalProfileName = [NSString stringWithUTF8String:p.display_name.c_str()];
            [self configureSensorRig:p.rig_config];

            const uint32_t ch = p.expected_channels;
            _lidarEnabled = ((ch & avscan::slam::SENSOR_LIDAR) != 0) ? YES : NO;
            _depthEnabled = ((ch & avscan::slam::SENSOR_DEPTH_CAMERA) != 0) ? YES : NO;
            _imuEnabled = ((ch & avscan::slam::SENSOR_IMU) != 0) ? YES : NO;
            _gnssRtkEnabled = ((ch & avscan::slam::SENSOR_GNSS_RTK) != 0) ? YES : NO;
            _primaryCameraEnabled = ((ch & avscan::slam::SENSOR_RGB_CAMERA) != 0) ? YES : NO;
            if (!_lidarEnabled && _depthEnabled) _primaryGeometryMode = 2;
            else if (!_lidarEnabled && !_depthEnabled) _primaryGeometryMode = 3;
            else _primaryGeometryMode = 0;

            if (p.profile_id == "scanar_v4_airy_336l" || p.profile_id == "scanar_stereo_dual_rtk" ||
                p.profile_id == "orbbec_gemini_336l_standalone") {
                [self setActiveDeviceProfileWithId:@"scanar_v4_airy_336l"];
            }
            if (p.profile_id == "viture_luma_ultra_xr") {
                // Auto-select any plugged-in VITURE camera if present
                for (NSString *ext in [self connectedExternalUsbCameras]) {
                    if ([ext localizedCaseInsensitiveContainsString:@"VITURE"] ||
                        [ext localizedCaseInsensitiveContainsString:@"Luma"] ||
                        [ext localizedCaseInsensitiveContainsString:@"USB2.0"]) {
                        [_enabledCameraSet removeAllObjects];
                        [_enabledCameraSet addObject:ext];
                        _primaryCameraEnabled = YES;
                        break;
                    }
                }
            }
            [self syncExtraLidarReceiversForScanning:_isScanning];
            return;
        }
    }
}

- (NSArray<NSDictionary<NSString *, id> *> *)controlPoints {
    std::lock_guard<std::mutex> lock(_stateMutex);
    NSMutableArray<NSDictionary<NSString *, id> *> *out = [NSMutableArray arrayWithCapacity:_controlPoints.size()];
    for (const auto &cp : _controlPoints) {
        [out addObject:@{
            @"id": [NSString stringWithUTF8String:cp.unique_id.c_str()],
            @"x": @(cp.measured_scan_pos_m.x),
            @"y": @(cp.measured_scan_pos_m.y),
            @"z": @(cp.measured_scan_pos_m.z),
            @"hasCivil": @(cp.has_civil_coords),
            @"east": @(cp.civil_target_pos_m.x),
            @"north": @(cp.civil_target_pos_m.y),
            @"elev": @(cp.civil_target_pos_m.z),
            @"verified": @(cp.verified_by_user),
            @"residualMm": @(cp.residual_error_m * 1000.0),
            @"source": [NSString stringWithUTF8String:cp.source.c_str()]
        }];
    }
    return out;
}

- (NSUInteger)autoDetectControlPoints {
    std::lock_guard<std::mutex> lock(_stateMutex);
    const auto &cloud = !_cachedGlobalCloud.empty() ? _cachedGlobalCloud : _livePreviewCloud;
    auto detected = avscan::backend::ControlPointManager::autoDetectSurveyTargets(cloud, 12);
    size_t added = 0;
    for (auto &cp : detected) {
        bool dup = false;
        for (const auto &ex : _controlPoints) {
            if ((ex.measured_scan_pos_m - cp.measured_scan_pos_m).norm() < 0.25) { dup = true; break; }
        }
        if (!dup) {
            cp.unique_id = "CP-" + std::to_string(_controlPoints.size() + 1);
            _controlPoints.push_back(cp);
            added++;
        }
    }
    return added;
}

- (void)addManualControlPointWithId:(NSString *)uid
                                  x:(double)x y:(double)y z:(double)z
                           hasCivil:(BOOL)hasCivil
                               east:(double)e north:(double)n elev:(double)el {
    std::lock_guard<std::mutex> lock(_stateMutex);
    avscan::backend::SurveyControlPoint cp;
    cp.unique_id = (uid.length > 0) ? uid.UTF8String : ("CP-" + std::to_string(_controlPoints.size() + 1));
    cp.measured_scan_pos_m = avscan::math::Vec3d(x, y, z);
    cp.has_civil_coords = hasCivil ? true : false;
    cp.civil_target_pos_m = avscan::math::Vec3d(e, n, el);
    cp.verified_by_user = true;
    cp.source = "MANUAL_PICK";
    _controlPoints.push_back(cp);
}

- (void)updateControlPointAtIndex:(NSUInteger)index
                         uniqueId:(NSString *)uid
                         verified:(BOOL)verified
                         hasCivil:(BOOL)hasCivil
                             east:(double)e north:(double)n elev:(double)el {
    std::lock_guard<std::mutex> lock(_stateMutex);
    if (index >= _controlPoints.size()) return;
    auto &cp = _controlPoints[index];
    if (uid.length > 0) cp.unique_id = uid.UTF8String;
    cp.verified_by_user = verified ? true : false;
    cp.has_civil_coords = hasCivil ? true : false;
    cp.civil_target_pos_m = avscan::math::Vec3d(e, n, el);
}

- (void)removeControlPointAtIndex:(NSUInteger)index {
    std::lock_guard<std::mutex> lock(_stateMutex);
    if (index >= _controlPoints.size()) return;
    _controlPoints.erase(_controlPoints.begin() + static_cast<ptrdiff_t>(index));
}

- (BOOL)saveControlPoints {
    if (_activeProjectDir.length == 0) return NO;
    std::lock_guard<std::mutex> lock(_stateMutex);
    NSString *csvPath = [_activeProjectDir stringByAppendingPathComponent:@"control_points.csv"];
    return avscan::backend::ControlPointManager::saveControlPointsCsv(csvPath.UTF8String, _controlPoints) ? YES : NO;
}

- (NSString *)alignActiveScanToCivilCoordinates {
    std::lock_guard<std::mutex> lock(_stateMutex);
    auto res = avscan::backend::ControlPointManager::solveCivilAlignment(_controlPoints);
    if (!res.success) {
        return [NSString stringWithUTF8String:res.message.c_str()];
    }
    const avscan::math::SE3d T = res.T_target_source;
    for (auto &p : _cachedGlobalCloud) {
        avscan::math::Vec3d pw = T * avscan::math::Vec3d(p.x, p.y, p.z);
        p.x = pw.x; p.y = pw.y; p.z = pw.z;
    }
    rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
    for (auto &sm : _poseGraph.getMutableSubmaps()) {
        sm.T_world_keyframe = T * sm.T_world_keyframe;
    }
    for (auto &cp : _controlPoints) {
        cp.measured_scan_pos_m = T * cp.measured_scan_pos_m;
    }
    if (_activeProjectDir.length > 0) {
        NSString *csvPath = [_activeProjectDir stringByAppendingPathComponent:@"control_points.csv"];
        avscan::backend::ControlPointManager::saveControlPointsCsv(csvPath.UTF8String, _controlPoints);
    }
    return [NSString stringWithFormat:@"Aligned %zu GCPs (RMSE %.1f mm, Max %.1f mm)",
            res.matched_points, res.rmse_3d_m * 1000.0, res.max_error_m * 1000.0];
}

- (NSString *)mergeOverlappingScansInActiveProject {
    if (_activeProjectId.length == 0) return @"No active project selected.";
    NSString *projDir = [[self projectsRootDirectory] stringByAppendingPathComponent:_activeProjectId];
    NSString *scansDir = [projDir stringByAppendingPathComponent:@"scans"];
    NSFileManager *fm = [NSFileManager defaultManager];
    NSArray<NSString *> *entries = [fm contentsOfDirectoryAtPath:scansDir error:nil] ?: @[];

    std::vector<std::pair<std::string, std::vector<avscan::core::LidarPointXYZIRT>>> clouds;
    for (NSString *entry in entries) {
        NSString *lodPath = [[scansDir stringByAppendingPathComponent:entry] stringByAppendingPathComponent:@"cache/lod0.bin"];
        if (![fm fileExistsAtPath:lodPath]) continue;
        std::vector<avscan::core::LidarPointXYZIRT> pts;
        if (avscan::export_bundle::AvSpatialBundleExporter::readLod0Bin(lodPath.UTF8String, pts) && pts.size() >= 500) {
            clouds.emplace_back(entry.UTF8String, std::move(pts));
        }
    }
    if (clouds.size() < 2) {
        return [NSString stringWithFormat:@"Need at least 2 exported scans with cache/lod0.bin in this project (found %zu). Run Export Bundle on each scan first.", clouds.size()];
    }

    std::vector<avscan::core::LidarPointXYZIRT> merged = clouds[0].second;
    size_t alignedCount = 1;
    double rmseSum = 0.0;
    for (size_t i = 1; i < clouds.size(); ++i) {
        avscan::backend::GicpVerificationResult best{};
        best.fitness_rmse_m = 1e9;
        for (int yawIdx = 0; yawIdx < 12; ++yawIdx) {
            double yaw = static_cast<double>(yawIdx) * (30.0 * 3.14159265358979323846 / 180.0);
            avscan::math::SE3d guess(avscan::math::SO3d::exp(avscan::math::Vec3d(0.0, 0.0, yaw)), avscan::math::Vec3d(0.0, 0.0, 0.0));
            auto ver = _gicpVerifier.verifyLoopConstraint(clouds[i].second, merged, guess);
            if (ver.verified && ver.fitness_rmse_m < best.fitness_rmse_m) {
                best = ver;
            }
        }
        avscan::math::SE3d T = best.verified ? best.T_target_source : avscan::math::SE3d::Identity();
        if (best.verified) {
            alignedCount++;
            rmseSum += best.fitness_rmse_m;
        }
        merged.reserve(merged.size() + clouds[i].second.size());
        for (auto p : clouds[i].second) {
            avscan::math::Vec3d pw = T * avscan::math::Vec3d(p.x, p.y, p.z);
            p.x = pw.x; p.y = pw.y; p.z = pw.z;
            merged.push_back(p);
        }
    }

    NSString *outPly = [projDir stringByAppendingPathComponent:@"merged_project_map.ply"];
    avscan::exporters::PointCloudExporter::exportToPly(outPly.UTF8String, merged, true);
    {
        std::lock_guard<std::mutex> lock(_stateMutex);
        _cachedGlobalCloud = std::move(merged);
        rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex);
        _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
            _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.08);
    }
    double meanRmseMm = (alignedCount > 1) ? (rmseSum / static_cast<double>(alignedCount - 1) * 1000.0) : 0.0;
    return [NSString stringWithFormat:@"Merged %zu/%zu scans (%zu pts, avg GICP RMSE %.1f mm) -> merged_project_map.ply",
            alignedCount, clouds.size(), _cachedGlobalCloud.size(), meanRmseMm];
}

- (NSString *)detectedSensorsInventorySummary {
    NSMutableArray<NSString *> *lines = [NSMutableArray array];
    NSArray<NSString *> *builtIn = [self availableBuiltInCameras];
    [lines addObject:[NSString stringWithFormat:@"• Active Driver: %@", [self activePrimaryLidarLabel]]];
    [lines addObject:[NSString stringWithFormat:@"• Built-in Cameras: %@", [builtIn componentsJoinedByString:@", "]]];
    [lines addObject:[NSString stringWithFormat:@"• IMU: %@", [self imuStatusSummary]]];
    [lines addObject:[NSString stringWithFormat:@"• Positioning: %@", [self gpsStatusSummary]]];
    [lines addObject:[NSString stringWithFormat:@"• Depth: %@", [self depthStatusSummary]]];
    NSString *usbDiag = _cameraManager ? [_cameraManager externalUsbDiagnosticSummary] : @"UVC unavailable";
    [lines addObject:[NSString stringWithFormat:@"• External USB-C Cameras: %@", usbDiag]];
    auto pkt = [self currentPacketStats];
    NSArray<NSString *> *discIps = [self discoveredLidarIps];
    NSString *ipList = (discIps.count > 0) ? [discIps componentsJoinedByString:@", "] : @"None yet";
    [lines addObject:[NSString stringWithFormat:@"• Primary LiDAR: %@ (IPs seen: %@)",
                      pkt.msop_packets_valid > 0
                          ? [NSString stringWithFormat:@"LIVE (%llu pkts)", (unsigned long long)pkt.msop_packets_valid]
                          : (_lidarEnabled ? @"Waiting / Offline" : @"OFF"),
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
        const auto primPkt = _udpReceiver ? _udpReceiver->getPacketStats() : avscan::sensors::AiryPacketStats{};
        const auto allPkt = [self currentPacketStats];
        const bool primLive = allowExt && (primPkt.msop_packets_valid > 0 || primPkt.difop_packets_valid > 0);
        const bool imuOrIpSeen = allowExt && (allPkt.imu_packets_valid > 0 ||
                                              (_udpReceiver && !_udpReceiver->discoveredSourceIps().empty()));
        bool extraLive = false;
        if (allowExt) {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            for (auto &c : _extraLidarConfigs) {
                auto fIt = _extraLidarFrameCounts.find(c.id);
                const bool hasFrames = (fIt != _extraLidarFrameCounts.end() && fIt->second > 0);
                if (hasFrames) {
                    c.enabled = true;
                    extraLive = true;
                }
            }
            if (!primLive && !extraLive && imuOrIpSeen && !_extraLidarConfigs.empty()) {
                // Airy IMU/IP is live on Ethernet while MSOP hasn't appeared on 6699: enable 6700 slot too!
                _extraLidarConfigs[0].enabled = true;
                extraLive = true;
            }
            _secondaryLidarEnabled = extraLive ? YES : NO;
        }
        // Always prioritize Airy LiDAR whenever ANY Airy signal (MSOP, DIFOP, IMU, or Extra LiDAR) is present!
        _lidarEnabled = (primLive || (!extraLive && imuOrIpSeen)) ? YES : NO;
        _primaryCameraEnabled = YES;
        _depthEnabled = YES;
        _imuEnabled = YES;
        _gnssRtkEnabled = YES;
        [_enabledCameraSet removeAllObjects];
        // Enable connected external USB-C rig camera (e.g. ScanAR 336L / VITURE) OR Built-in Rear.
        // Front camera stays OFF during Optimize (user can still add Built-in Front manually anytime!).
        bool hasExternalCam = false;
        for (NSDictionary *c in allCams) {
            NSString *nm = c[@"name"];
            BOOL isExt = [c[@"isExternal"] boolValue];
            if (isExt && allowExt) {
                [_enabledCameraSet addObject:nm];
                hasExternalCam = true;
            }
        }
        // Only add Built-in Rear when no standalone external rig camera (ScanAR/VITURE) is active
        if (!hasExternalCam) {
            for (NSDictionary *c in allCams) {
                NSString *nm = c[@"name"];
                if ([nm isEqualToString:@"Built-in Rear"]) {
                    [_enabledCameraSet addObject:nm];
                    break;
                }
            }
        }
        if (_enabledCameraSet.count == 0) {
            [_enabledCameraSet addObject:@"Built-in Rear"];
        }
    }
    _dualFrontRearCameraEnabled = ([_enabledCameraSet containsObject:@"Built-in Rear"] &&
                                   [_enabledCameraSet containsObject:@"Built-in Front"]);
    // CRITICAL: Check BOTH Primary LiDAR #1 AND Extra LiDAR #2+ so Optimize NEVER defaults to Depth when LiDAR is connected!
    const BOOL anyLidNow = (_lidarEnabled || [self hasAnyEnabledExtraLidar]) ? YES : NO;
    _primaryGeometryMode = anyLidNow ? 0 : (_depthEnabled ? 2 : 3);
    [self syncExtraLidarReceiversForScanning:_isScanning];
    if (_isScanning) {
        if (!_primaryCameraEnabled || _enabledCameraSet.count == 0) {
            [_cameraManager stopCapture];
        } else {
            const BOOL useArkit = anyLidNow ? (_autoCalibActive.load() ? YES : NO) : (_depthEnabled || _imuEnabled);
            [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames]
                                       enableArkitDepth:useArkit
                                      enableArkitPlanes:(!anyLidNow && useArkit)];
        }
    }
    return [NSString stringWithFormat:@"Optimized: %@", [self sensorConfigSummary]];
}

- (NSString *)sensorConfigSummary {
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    size_t extraOn = 0;
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        for (const auto &c : _extraLidarConfigs) if (c.enabled) extraOn++;
    }
    if (_lidarEnabled && extraOn > 0) {
        [parts addObject:[NSString stringWithFormat:@"%zu× LiDAR", extraOn + 1]];
    } else if (_lidarEnabled) {
        [parts addObject:@"LiDAR #1"];
    } else if (extraOn > 0) {
        [parts addObject:[NSString stringWithFormat:@"LiDAR #2+ (%zu Standalone)", extraOn]];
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
    _savedMonoKeyframes.clear();
    _savedMonoScanWasCameraOnly = true;
        _scDatabase.clear();
        _sweepAccumulator.reset(0.005, 220000);
        _lastGlobalRefinementReport = avscan::backend::GlobalRefinementReport{};
        _cachedGlobalCloud.clear();
        _liveDisplayVoxelIndex.clear();
        _savedTrajectorySnapshot.clear();
        _keyframeTraveledDist.clear();
        _nextKeyframeId = 1;
        _liveDisplayVoxelM = kLiveDisplayVoxelM;
        _unclosedTrajectoryDistM = 0.0;
        _totalTraveledDistM = 0.0;
        _lastLoopKeyframeId = 0;
        _prevOdomPos = avscan::math::Vec3d(0.0, 0.0, 0.0);
        _hasPrevOdomPos = false;
        const bool wantLidarGeom = (_primaryGeometryMode != 2 && _primaryGeometryMode != 3);
        const bool anyLidarOn = wantLidarGeom && (_lidarEnabled || [self hasAnyEnabledExtraLidar]);
        _visualFrameCount = 0;
        _hasVisualKeyframePos = false;
        _usingVisualOnlyMode.store(!anyLidarOn);
        _usingMultiLidarAgnostic.store(false);
        _lastPrimaryLidarArrivalSec.store(0.0);
        _lastLidarArrivalSec.store(anyLidarOn ? CACurrentMediaTime() : 0.0);
        _lastAiryImuArrivalSec.store(0.0);
        _secLidarFrameCount.store(0);
        _hostImuSampleCount.store(0);
        _gnssProcessor.reset();
        {
            std::lock_guard<std::mutex> vlock(_visualQueueMutex);
            _hostImuBuffer.clear();
            _extraCameraLatest.clear();
            _pendingGnssBySource.clear();
            _latestHdtBySource.clear();
            _extraImuBuffers.clear();
            _latestArkitVioPrior = avscan::slam::ExternalPosePrior{};
            _latestArkitSparseBodyPts.clear();
            _hasNewVisualRgb = false;
            _hasNewSecondaryRgb = false;
            _hasNewIosDepth = false;
            _hasNewGnssFix = false;
        }
        _appliedIosDepthRigFallback = false;
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            _promotedPrimaryLidarId.clear();
            // Preserve cached DIFOP factory_calib across scan starts so Sweep 0 NEVER lacks Airy T_imu_lidar!
            for (auto &kv : _extraLidarRuntime) {
                kv.second.latest_frame.points.clear();
                kv.second.latest_host_time_sec = 0.0;
                kv.second.frame_count = 0;
                kv.second.imu_count = 0;
                kv.second.has_gravity = false;
            }
            _extraLidarLatest.clear();
            _extraLidarFrameCounts.clear();
        }

        _projectStore.initializeProject(
            _activeProjectDir.UTF8String,
            (_activeProjectId ?: @"PROJECT_001").UTF8String,
            (_activeScanName ?: @"Scan 01").UTF8String);

        if (anyLidarOn) {
            _slamEngine.setFactoryCalibration(_factoryCalib);
            _slamEngine.setVisualFusionEnabled(enableVisual ? true : false);
            _slamEngine.setExtrinsicCalibration(_calibProfile);
            _agnosticEngine.coreEngine().setFactoryCalibration(_factoryCalib);
            _agnosticEngine.coreEngine().setVisualFusionEnabled(enableVisual ? true : false);
            _agnosticEngine.setExtrinsicCalibration(_calibProfile);
        } else {
            // Native iOS Apple LiDAR / ARKit VIO / Monocular mode:
            // NEVER apply Airy's 45°/90° T_imu_lidar or ScanAR camera extrinsics to native iOS depth/RGB!
            auto rgbdRig = avscan::sensors::GenericSensorRigConfig::presetAppleArkitDepth();
            rgbdRig.T_imu_lidar = avscan::math::SE3d::Identity();
            _agnosticEngine.setSensorRigConfig(rgbdRig);
            auto depthExt = _calibProfile;
            depthExt.verified = false;
            _agnosticEngine.setExtrinsicCalibration(depthExt);
            _agnosticEngine.coreEngine().setVisualFusionEnabled(false);
            _appliedIosDepthRigFallback = true;
        }
        _synchronizer.setCalibratedCameraTimeOffset(_calibProfile.camera_time_offset_sec);
    }
    _resourceController.setOperatingMode(avscan::core::OperatingMode::MAPPING_DENSE);

    const bool allowExt = avscan::licensing::LicenseManager::instance().currentEntitlements().external_sensors;
    const bool anyLidarRequested = (_primaryGeometryMode != 2 && _primaryGeometryMode != 3) &&
                                   (_lidarEnabled || [self hasAnyEnabledExtraLidar]);
    _lastLicenseNotice = @"";
    if (!allowExt) {
        // Free tier: native iPad/iPhone Front+Rear cameras, iOS LiDAR/ARKit depth, and CoreMotion IMU are allowed.
        // External Ethernet Airy & external USB-C cameras require a paid or permanent comp license.
        if (anyLidarRequested) {
            auto chk = avscan::licensing::LicenseManager::instance().checkSensorEntitlement(
                avscan::licensing::SensorOrigin::EXTERNAL_AV, "RoboSense Airy LiDAR");
            _lastLicenseNotice = [NSString stringWithUTF8String:chk.upgrade_prompt.c_str()];
        }
        _usingVisualOnlyMode.store(true);
        _lastLidarArrivalSec.store(0.0);
    } else if (anyLidarRequested) {
        // Starts primary UDP receiver (with IP demux) AND ALL enabled extra LiDAR receivers — works for
        // Primary alone, Dual/Multi-LiDAR, AND LiDAR #2 standalone when Primary is OFF!
        [self syncExtraLidarReceiversForScanning:YES];
    }

    // Start built-in iOS CoreLocation GPS (if selected) AND all enabled Ethernet Inertial Sense RTK/IMU receivers!
    if (_gnssRtkEnabled && [self isBuiltInIosGpsEnabled]) {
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
    [self syncNetworkGnssReceivers];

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
        if (allowedCams.count > 0) {
            // When external Airy LiDAR is active, NEVER run heavy ARKit plane detection / sceneDepth:
            // use lightweight ARKit pose-only if auto-calib is active, or pure AVFoundation otherwise.
            // When running iOS-only (no external LiDAR), enable full ARKit VIO + Apple Native LiDAR Depth + planes!
            const BOOL useArkit = anyLidarRequested
                ? (_autoCalibActive.load() ? YES : NO)
                : (_depthEnabled || _imuEnabled);
            const BOOL useArkitPlanes = (!anyLidarRequested) && useArkit;
            [_cameraManager startCaptureWithCameraNames:allowedCams
                                       enableArkitDepth:useArkit
                                      enableArkitPlanes:useArkitPlanes];
        }
    }

    // Start 100Hz iPad/iPhone built-in CoreMotion IMU ONLY when using iOS onboard sensors (NO external Airy LiDAR!).
    // NEVER mix iOS screen-frame CoreMotion IMU into Airy's 45-deg LiDAR LIO — that caused 45-deg Z ramps & elevation jumps!
    if (!anyLidarRequested && [self isImuIdAllowed:@"ios_coremotion_imu"] && _motionManager.isDeviceMotionAvailable) {
        _motionManager.deviceMotionUpdateInterval = 0.01; // 100 Hz
        AVScanCoreBridge * __weak weakSelf = self;
        [_motionManager startDeviceMotionUpdatesToQueue:_imuQueue withHandler:^(CMDeviceMotion *motion, NSError *error) {
            AVScanCoreBridge *strongSelf = weakSelf;
            if (!strongSelf || !motion || error || ![strongSelf isImuIdAllowed:@"ios_coremotion_imu"]) return;
            avscan::core::ImuMeasurement imu;
            const double nowSec = CACurrentMediaTime();
            imu.timestamp_sec = nowSec;
            // Convert Apple CoreMotion portrait device frame (+X right, +Y up, +Z out of screen)
            // to AV-SLAM rear-camera native landscape-right FLU body frame:
            //   +X_flu (forward out rear lens) = -Z_cm
            //   +Y_flu (left in native image)  = +Y_cm
            //   +Z_flu (up in native image)    = +X_cm
            // Right-handed check: (-Z_cm) x (+Y_cm) = +X_cm = +Z_flu (det = +1).
            // CoreMotion reports gravity = -g_specific_force, so negate (gravity + userAcceleration)
            // so stationary specific force points +9.80665 m/s^2 along +Z_flu.
            imu.gyro_rads = avscan::math::Vec3d(
                -motion.rotationRate.z,
                 motion.rotationRate.y,
                 motion.rotationRate.x);
            imu.accel_mps2 = avscan::math::Vec3d(
                 (motion.gravity.z + motion.userAcceleration.z) * 9.80665,
                -(motion.gravity.y + motion.userAcceleration.y) * 9.80665,
                -(motion.gravity.x + motion.userAcceleration.x) * 9.80665);
            strongSelf->_hostImuSampleCount.fetch_add(1);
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
    [_cameraManager stopCapture];
    _udpReceiver->stopRawRecording();
    {
        std::lock_guard<std::mutex> slk(_secLidarMutex);
        for (auto &rx : _extraLidarReceivers) { if (rx) rx->stopRawRecording(); }
    }
}

- (void)slamProcessingLoop {
    while (_workerRunning.load()) {
        if (_isSlamPausedForStation) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        // Camera engagement watchdog: if 5.0 s have elapsed since Start Scan with zero RGB frames delivered,
        // automatically re-engage the operator's selected cameras (without ARKit contention).
        if (!_cameraWatchdogKicked && _scanStartHostTime > 0.0 &&
            (CACurrentMediaTime() - _scanStartHostTime) > 5.0) {
            if (_cameraManager.framesDelivered == _scanStartCamFrames && _cameraManager.cameraAuthorized &&
                _primaryCameraEnabled && _enabledCameraSet.count > 0) {
                _cameraWatchdogKicked = YES;
                [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames]
                                           enableArkitDepth:NO
                                          enableArkitPlanes:NO];
            } else if (_cameraManager.framesDelivered > _scanStartCamFrames) {
                _cameraWatchdogKicked = YES;
            }
        }

        const bool wantLidarGeom = (_primaryGeometryMode != 2 && _primaryGeometryMode != 3);
        const bool anyLidarEnabled = wantLidarGeom && (_lidarEnabled || [self hasAnyEnabledExtraLidar]);
        avscan::sync::SyncBundle bundle;
        bool hasLidarBundle = anyLidarEnabled && _synchronizer.popSyncBundle(bundle);
        if (!hasLidarBundle) {
            // Standalone iOS Visual-Inertial / Native Apple LiDAR Depth / Dual-Cam / GPS SLAM when LiDAR is OFF
            // or completely silent (> 4.0 s with zero LiDAR frames AND zero Airy IMU packets).
            // NEVER enter visual fallback while Airy LiDAR/IMU is warming up or promoting!
            const double nowSec = CACurrentMediaTime();
            const bool airyImuLive = ((nowSec - _lastAiryImuArrivalSec.load()) < 4.0);
            const bool lidarAbsent = (!anyLidarEnabled) ||
                                     (!airyImuLive && ((nowSec - _lastLidarArrivalSec.load()) > 4.0));
            const bool allowVisualFallback = (!anyLidarEnabled) || (_primaryGeometryMode != 1);
            if (lidarAbsent && allowVisualFallback && (_primaryCameraEnabled || _depthEnabled)) {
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
                    const bool hasDepth = (_primaryGeometryMode != 3) && _depthEnabled && _hasNewIosDepth && _latestIosDepthFrame.valid();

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
                            extraCam.T_cam_lidar = [self extrinsicForCameraName:kv.first];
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
                        // Attach ARKit 6-DoF VIO sensor prior + non-LiDAR sparse features/planes when not forced pure-Mono
                        // and at least Depth or IMU is enabled (so disabling both lets you test pure RGB PnP SLAM too!)
                        if (_primaryGeometryMode != 3 && (_depthEnabled || _imuEnabled) && _latestArkitVioPrior.valid) {
                            agBundle.external_vio_pose = _latestArkitVioPrior;
                            if (!hasDepth && !_latestArkitSparseBodyPts.empty()) {
                                agBundle.auxiliary_sparse_points_body = std::move(_latestArkitSparseBodyPts);
                                _latestArkitSparseBodyPts.clear();
                            }
                        }
                        if (_imuEnabled && !_hostImuBuffer.empty()) {
                            agBundle.imu_measurements = std::move(_hostImuBuffer);
                            _hostImuBuffer.clear();
                        }
                        for (auto &kv : _extraImuBuffers) {
                            if (kv.second.empty()) continue;
                            avscan::slam::ExtrinsicImuInput extImu;
                            extImu.sensor_id = kv.first + "_imu";
                            extImu.parent_rig_id = _extImuParentRig.count(kv.first) ? _extImuParentRig[kv.first] : "primary";
                            extImu.samples = std::move(kv.second);
                            kv.second.clear();
                            agBundle.extra_imu_frames.push_back(std::move(extImu));
                        }
                        if (_gnssRtkEnabled && !_pendingGnssBySource.empty()) {
                            bool firstGnss = true;
                            for (const auto &kv : _pendingGnssBySource) {
                                if (!kv.second.valid) continue;
                                if (firstGnss) {
                                    agBundle.gnss_fix = kv.second;
                                    firstGnss = false;
                                } else {
                                    agBundle.extra_gnss_fixes.push_back(kv.second);
                                }
                            }
                            _pendingGnssBySource.clear();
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
                    avscan::core::KeyframeSubmap walSubmapToWrite;
                    bool writeWalSubmap = false;
                    {
                    std::lock_guard<std::mutex> lock(_stateMutex);
                    if (!_appliedIosDepthRigFallback) {
                        auto rgbdRig = avscan::sensors::GenericSensorRigConfig::presetAppleArkitDepth();
                        rgbdRig.T_imu_lidar = avscan::math::SE3d::Identity();
                        _agnosticEngine.setSensorRigConfig(rgbdRig);
                        auto depthExt = _calibProfile;
                        depthExt.verified = false;
                        _agnosticEngine.setExtrinsicCalibration(depthExt);
                        _appliedIosDepthRigFallback = true;
                    }
                    agBundle.sequence_id = ++_visualFrameCount;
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
                        mergePointsIntoLiveCloud(worldFrame.points, 1, _cachedGlobalCloud, _liveDisplayVoxelIndex, _liveDisplayVoxelM);
                        if (!deskewedBody.points.empty()) {
                            _sweepAccumulator.addSweep(state.T_world_body, agBundle.timestamp_sec, deskewedBody.points);
                        }

                        const double kfDist = _hasVisualKeyframePos ? (state.T_world_body.t - _lastVisualKeyframePos).norm() : 10.0;
                        if (_sweepAccumulator.hasAnchor() &&
                            (kfDist >= 0.22 || metrics.keyframe_emitted || _sweepAccumulator.sweepCount() >= 8)) {
                            avscan::core::KeyframeSubmap submap;
                            submap.keyframe_id = _nextKeyframeId++;
                            submap.timestamp_sec = _sweepAccumulator.anchorTimestamp();
                            submap.T_world_keyframe = _sweepAccumulator.anchorPose();
                            submap.local_points = _sweepAccumulator.flushLocalPoints();
                            walSubmapToWrite = submap;
                            writeWalSubmap = true;
                            _poseGraph.addKeyframeSubmap(submap);
                            _keyframeTraveledDist[submap.keyframe_id] = _totalTraveledDistM;
                            // Capture compact <=320px RGB keyframe for Unified Visual Loop Closure (ALL camera modes:
                            // Apple LiDAR, Airy+RGB, Stereo, and Monocular) + High-Res Post-Scan MVS (camera-only)!
                            if (agBundle.rgb_frame.has_value()) {
                                if (agBundle.depth_frame.has_value() || agBundle.lidar_frame.has_value()) {
                                    _savedMonoScanWasCameraOnly = false;
                                }
                                avscan::backend::SavedMonoKeyframeRef mkf;
                                mkf.keyframe_id = submap.keyframe_id;
                                mkf.timestamp_sec = submap.timestamp_sec;
                                mkf.T_world_kf = submap.T_world_keyframe;
                                mkf.rgb = avscan::backend::VisualPlaceRecognizer::downsampleRgbKeyframe(*agBundle.rgb_frame, 320);
                                if (mkf.rgb.intrinsics.width >= 64) {
                                    if (_savedMonoKeyframes.size() >= 60) {
                                        std::vector<avscan::backend::SavedMonoKeyframeRef> decimated;
                                        decimated.reserve(31);
                                        for (size_t di = 0; di < _savedMonoKeyframes.size(); di += 2) {
                                            decimated.push_back(std::move(_savedMonoKeyframes[di]));
                                        }
                                        _savedMonoKeyframes.swap(decimated);
                                    }
                                    _savedMonoKeyframes.push_back(std::move(mkf));
                                }
                            }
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

                            // Proprietary ScanContext + Planar GICP Loop Closure + 6-DOF Pose Graph Optimization
                            // on Apple LiDAR / iOS standalone keyframes (closes multi-room drift that raw ARKit / Polycam cannot!)
                            if (submap.local_points.size() >= 300) {
                                auto scDesc = avscan::backend::ScanContextDatabase::computeDescriptor(
                                    submap.keyframe_id, submap.timestamp_sec, submap.local_points,
                                    agBundle.rgb_frame, state.T_world_body.so3);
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
                                            if (kfGap >= 20 && traveledGapM >= 5.0 && spatialDistM < 4.0) {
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
                                                    if (deltaRotDeg < 15.0 && deltaTransM < 1.2 &&
                                                        ver.fitness_rmse_m <= 0.06 && ver.inlier_overlap_ratio >= 0.50) {
                                                        _poseGraph.addVerifiedLoopFactor(
                                                            targetSm.keyframe_id,
                                                            submap.keyframe_id,
                                                            ver.T_target_source,
                                                            ver.information_diagonal,
                                                            true);
                                                        _poseGraph.optimizeGlobalPoseGraph(8);
                                                        _lastLoopKeyframeId = submap.keyframe_id;
                                                        _unclosedTrajectoryDistM = 0.0;
                                                        _cachedGlobalCloud = _poseGraph.buildGloballyConsistentPointCloud(2, _liveDisplayVoxelM);
                                                        rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex, _liveDisplayVoxelM);
                                                    }
                                                }
                                            }
                                            break;
                                        }
                                    }
                                }

                                // Collaborative SLAM (C-SLAM) broadcasting for iPhone/iPad native scans too!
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

                            _latestFloorPlan = avscan::quality::QualityMonitor::generateLiveFloorPlan(
                                _cachedGlobalCloud, _poseGraph.getSubmaps(), _poseGraph.getFactors(), 0.10);
                        }
                    }
                    } // release _stateMutex BEFORE disk WAL write so Main UI thread NEVER stalls!
                    if (writeWalSubmap) {
                        _projectStore.appendKeyframeToWal(walSubmapToWrite);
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

        // Collect ALL live secondary/extra LiDAR frames (skipping whichever LiDAR is currently promoted as Primary!)
        const double bundleHostNow = CACurrentMediaTime();
        std::vector<avscan::slam::ExtrinsicLidarInput> extraLidarsNow;
        {
            std::lock_guard<std::mutex> slk(_secLidarMutex);
            auto populateExtraMeta = [&](const std::string &sid, avscan::slam::ExtrinsicLidarInput &inp) {
                auto rtIt = _extraLidarRuntime.find(sid);
                if (rtIt != _extraLidarRuntime.end()) {
                    inp.host_receive_time_sec = rtIt->second.latest_host_time_sec;
                    if (rtIt->second.has_factory_calib) {
                        inp.T_sec_imu_lidar = rtIt->second.factory_calib.T_imu_lidar;
                        inp.has_sec_factory_calib = true;
                    }
                    if (rtIt->second.has_gravity) {
                        inp.sec_gravity_body = rtIt->second.gravity_ema;
                        inp.has_sec_gravity = true;
                    }
                }
            };
            for (const auto &cfg : _extraLidarConfigs) {
                if (!cfg.enabled) continue;
                if (!_promotedPrimaryLidarId.empty() && cfg.id == _promotedPrimaryLidarId) continue;
                auto it = _extraLidarLatest.find(cfg.id);
                if (it != _extraLidarLatest.end() && !it->second.points.empty()) {
                    avscan::slam::ExtrinsicLidarInput inp;
                    inp.sensor_id = cfg.id;
                    inp.frame = std::move(it->second);
                    it->second.points.clear();
                    inp.T_primary_sensor = avscan::math::SE3d::Identity();
                    inp.auto_calibrate_extrinsic = cfg.auto_calibrate_extrinsic;
                    populateExtraMeta(cfg.id, inp);
                    extraLidarsNow.push_back(std::move(inp));
                }
            }
            // Also fuse any auto-discovered secondary Airy IP streaming on primary port 6699 when Primary is active
            for (auto &kv : _extraLidarLatest) {
                if (kv.first.rfind("auto_", 0) == 0 && !kv.second.points.empty()) {
                    if (!_promotedPrimaryLidarId.empty() && kv.first == _promotedPrimaryLidarId) continue;
                    avscan::slam::ExtrinsicLidarInput inp;
                    inp.sensor_id = kv.first;
                    inp.frame = std::move(kv.second);
                    kv.second.points.clear();
                    inp.T_primary_sensor = avscan::math::SE3d::Identity();
                    inp.auto_calibrate_extrinsic = true;
                    populateExtraMeta(kv.first, inp);
                    extraLidarsNow.push_back(std::move(inp));
                }
            }
        }
        // Collect ALL additional live RGB cameras, Multi-RTK receivers & standalone Ethernet Inertial Sense IMUs!
        std::vector<avscan::slam::ExtrinsicRgbInput> extraCamsNow;
        std::vector<avscan::slam::ExtrinsicImuInput> extraImusNow;
        std::vector<avscan::sensors::GnssRtkMeasurement> allGnssFixesNow;
        {
            std::lock_guard<std::mutex> vlock(_visualQueueMutex);
            for (auto &kv : _extraCameraLatest) {
                if (kv.second.rgb_bytes.empty()) continue;
                avscan::slam::ExtrinsicRgbInput ec;
                ec.sensor_id = kv.first;
                ec.frame = std::move(kv.second);
                ec.T_cam_lidar = [self extrinsicForCameraName:kv.first];
                extraCamsNow.push_back(std::move(ec));
            }
            _extraCameraLatest.clear();
            for (auto &kv : _extraImuBuffers) {
                if (kv.second.empty()) continue;
                avscan::slam::ExtrinsicImuInput extImu;
                extImu.sensor_id = kv.first + "_imu";
                extImu.parent_rig_id = _extImuParentRig.count(kv.first) ? _extImuParentRig[kv.first] : "primary";
                extImu.samples = std::move(kv.second);
                kv.second.clear();
                extraImusNow.push_back(std::move(extImu));
            }
            if (_gnssRtkEnabled && !_pendingGnssBySource.empty()) {
                for (const auto &kv : _pendingGnssBySource) {
                    if (kv.second.valid) allGnssFixesNow.push_back(kv.second);
                }
                _pendingGnssBySource.clear();
                _hasNewGnssFix = false;
            }
        }

        avscan::core::KeyframeSubmap lidarWalSubmap;
        bool writeLidarWal = false;
        {
        std::lock_guard<std::mutex> lock(_stateMutex);
        // If visual-only fallback ever applied presetAppleArkitDepth(), immediately restore Airy's factory
        // calibration & full-range LiDAR rig config before processing the Airy sweep!
        if (_appliedIosDepthRigFallback) {
            _agnosticEngine.coreEngine().setFactoryCalibration(_factoryCalib);
            _agnosticEngine.setExtrinsicCalibration(_calibProfile);
            _appliedIosDepthRigFallback = false;
        }
        // UNIFIED ENGINE (Identical to Windows & Linux DesktopSessionController):
        // Always route Single-LiDAR, Standalone LiDAR #2, Dual-LiDAR, Multi-Camera, Multi-RTK & Ext IMUs through _agnosticEngine
        // with _factoryCalib applied so there is NEVER a split engine or missing T_imu_lidar!
        _usingMultiLidarAgnostic.store(true);
        avscan::slam::UniversalSensorBundle uBundle;
        uBundle.timestamp_sec = bundle.lidar_frame.timestamp_end_sec;
        uBundle.host_receive_time_sec = bundleHostNow;
        uBundle.lidar_frame = bundle.lidar_frame;
        uBundle.imu_measurements = bundle.imu_measurements;
        if (bundle.rgb_frame.has_value()) uBundle.rgb_frame = bundle.rgb_frame;
        if (!allGnssFixesNow.empty()) {
            uBundle.gnss_fix = allGnssFixesNow[0];
            for (size_t gi = 1; gi < allGnssFixesNow.size(); ++gi) {
                uBundle.extra_gnss_fixes.push_back(allGnssFixesNow[gi]);
            }
        }
        uBundle.extra_lidar_frames = std::move(extraLidarsNow);
        uBundle.extra_rgb_frames = std::move(extraCamsNow);
        uBundle.extra_imu_frames = std::move(extraImusNow);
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
        mergePointsIntoLiveCloud(worldFrame.points, 3, _cachedGlobalCloud, _liveDisplayVoxelIndex, _liveDisplayVoxelM);
        // Accumulate 100% of all continuous 10 Hz sweeps into the active 5 mm local submap grid
        // (recovers the 80-90% of laser sweeps previously discarded between keyframes!)
        if (!deskewedBody.points.empty()) {
            _sweepAccumulator.addSweep(state.T_world_body, bundle.lidar_frame.timestamp_end_sec, deskewedBody.points);
        }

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

        // Rate-limited relocalization (max once every 3.0s) and NEVER snap pose back indoors
        // during sparse outdoor open-sky transitions when 200Hz IMU is healthy!
        static double lastRelocAttemptSec = 0.0;
        const bool imuHealthy = !bundle.imu_measurements.empty();
        if (_latestQuality.tracking_lost && !imuHealthy &&
            deskewedBody.points.size() >= 400 &&
            (bundleHostNow - lastRelocAttemptSec) >= 3.0) {
            lastRelocAttemptSec = bundleHostNow;
            avscan::math::SE3d recoveredPose;
            uint64_t matchedKf = 0;
            double rmse = 0.0;
            if (_qualityMonitor.attemptRelocalization(
                    deskewedBody, _scDatabase, _poseGraph.getSubmaps(), _gicpVerifier,
                    recoveredPose, matchedKf, rmse) &&
                rmse < 0.06) {
                _agnosticEngine.coreEngine().resetPose(recoveredPose);
                state = _agnosticEngine.getCurrentState();
            }
        }

        const bool dwellFlushReady = (_sweepAccumulator.sweepCount() >= 15 && _sweepAccumulator.voxelCount() >= 140000);
        if ((metrics.keyframe_emitted || dwellFlushReady) && _sweepAccumulator.hasAnchor()) {
            avscan::core::KeyframeSubmap submap;
            submap.keyframe_id = _nextKeyframeId++;
            submap.timestamp_sec = _sweepAccumulator.anchorTimestamp();
            submap.T_world_keyframe = _sweepAccumulator.anchorPose();
            submap.local_points = _sweepAccumulator.flushLocalPoints();  // Full multi-sweep 5 mm local submap!

            lidarWalSubmap = submap;
            writeLidarWal = true;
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
                bundle.rgb_frame, submap.T_world_keyframe.so3);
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

                        // Widen spatial gate to 8.0 m and test both odometry guess & ScanContext multi-yaw guess
                        if (kfGap >= 20 && traveledGapM >= 6.0 && spatialDistM < 8.0) {
                            if (targetSm.local_points.empty()) {
                                _projectStore.loadSubmapFromDisk(targetSm);
                            }
                            const avscan::math::SE3d initGuess =
                                targetSm.T_world_keyframe.inverse() * submap.T_world_keyframe;
                            auto ver = _gicpVerifier.verifyLoopConstraint(
                                submap.local_points, targetSm.local_points, initGuess);
                            if (!ver.verified || ver.inlier_overlap_ratio < 0.55) {
                                // Retry with ScanContext gravity-leveled yaw shift (handles large live yaw drift!)
                                const avscan::math::SO3d R_yaw = avscan::math::SO3d::exp(
                                    avscan::math::Vec3d(0.0, 0.0, loopCand.initial_yaw_shift_rad));
                                const avscan::math::SO3d R_j_i =
                                    targetSm.T_world_keyframe.so3.inverse() * R_yaw * submap.T_world_keyframe.so3;
                                const avscan::math::SE3d scGuess(R_j_i, avscan::math::Vec3d(0.0, 0.0, 0.0));
                                auto scVer = _gicpVerifier.verifyLoopConstraint(
                                    submap.local_points, targetSm.local_points, scGuess);
                                if (scVer.verified && scVer.inlier_overlap_ratio > ver.inlier_overlap_ratio) {
                                    ver = scVer;
                                }
                            }
                            if (ver.verified) {
                                const avscan::math::SE3d delta = initGuess.inverse() * ver.T_target_source;
                                const double deltaRotDeg = delta.so3.log().norm() * (180.0 / 3.14159265358979323846);
                                const double deltaTransM = delta.t.norm();
                                const bool largeRescue = (deltaRotDeg >= 15.0 || deltaTransM >= 1.5);
                                const bool passGate = largeRescue
                                    ? (ver.fitness_rmse_m <= 0.045 && ver.inlier_overlap_ratio >= 0.62)
                                    : (ver.fitness_rmse_m <= 0.060 && ver.inlier_overlap_ratio >= 0.54);
                                if (passGate) {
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
                                    _cachedGlobalCloud = _poseGraph.buildGloballyConsistentPointCloud(2, _liveDisplayVoxelM);
                                    rebuildLiveVoxelIndex(_cachedGlobalCloud, _liveDisplayVoxelIndex, _liveDisplayVoxelM);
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
        } // release _stateMutex BEFORE disk WAL write so Main UI thread NEVER stalls!
        if (writeLidarWal) {
            _projectStore.appendKeyframeToWal(lidarWalSubmap);
        }
    }
}

- (BOOL)saveAndRefineSession {
    [self stopScanningSession];
    std::lock_guard<std::mutex> lock(_stateMutex);
    _resourceController.setOperatingMode(avscan::core::OperatingMode::FINAL_REFINEMENT);

    // 0. Flush any tail sweeps sitting in _sweepAccumulator so the final steps of the scan are never clipped!
    if (_sweepAccumulator.hasAnchor() && _sweepAccumulator.voxelCount() > 0) {
        avscan::core::KeyframeSubmap tailSm;
        tailSm.keyframe_id = _nextKeyframeId++;
        tailSm.timestamp_sec = _sweepAccumulator.anchorTimestamp();
        tailSm.T_world_keyframe = _sweepAccumulator.anchorPose();
        tailSm.local_points = _sweepAccumulator.flushLocalPoints();
        _projectStore.appendKeyframeToWal(tailSm);
        _poseGraph.addKeyframeSubmap(tailSm);
    }

    // 1. Snapshot trajectory poses (< 1 MB) and immediately release live surfel map + display hash (~250-450 MB!)
    //    so Save & Refine has maximum iOS Jetsam RAM headroom even after 5-30+ minute scans!
    _savedTrajectorySnapshot = _agnosticEngine.getTrajectory();
    const bool keepSparseFallback = (_cachedGlobalCloud.size() > 0 && _cachedGlobalCloud.size() < 25000);
    std::vector<avscan::core::LidarPointXYZIRT> sparseFallback;
    if (keepSparseFallback) {
        sparseFallback = _cachedGlobalCloud;
    }
    std::unordered_map<avscan::slam::VoxelKey, size_t, avscan::slam::VoxelKeyHash>().swap(_liveDisplayVoxelIndex);
    _agnosticEngine.reset();
    _slamEngine.reset();
    _lastGlobalRefinementReport = avscan::backend::GlobalRefinementReport{};

    const uint64_t physBytes = [NSProcessInfo processInfo].physicalMemory;
    // Stay strictly under iPadOS Jetsam (~2.0 GB cap without increased-memory-limit entitlement):
    // 8 GB+ iPads (iPad Air 5 / iPad Pro): 3.2M points; 4-6 GB devices: 1.8M points.
    const size_t iosPointBudget = (physBytes >= 7ULL * 1024ULL * 1024ULL * 1024ULL) ? 3200000 : 1800000;
    const int densityMm = static_cast<int>(_exportVoxelSizeMm > 0 ? _exportVoxelSizeMm : 8);

    if (!_poseGraph.getSubmaps().empty()) {
        // Ensure the last few in-RAM submaps are flushed to disk chunks and evicted BEFORE Save begins
        for (auto &sm : _poseGraph.getMutableSubmaps()) {
            if (!sm.local_points.empty()) {
                _projectStore.archiveSubmapToDisk(sm);
            }
        }
        std::vector<avscan::core::LidarPointXYZIRT>().swap(_cachedGlobalCloud);

        auto loadSubmapFromWal = [&](size_t idx, avscan::core::KeyframeSubmap &outSm) -> bool {
            const auto &sms = _poseGraph.getSubmaps();
            if (idx >= sms.size()) return false;
            outSm = sms[idx];
            if (outSm.local_points.empty()) {
                if (!_projectStore.loadSubmapFromDisk(outSm)) return false;
            }
            return !outSm.local_points.empty();
        };

        // 2. Proprietary Out-of-Core GlobalScanRefiner (< 6 MB LRU RAM!):
        //    Stage A: Sequential GICP IMU-glitch audit & repair
        //    Stage B: Global all-pairs ScanContext + multi-yaw coarse-to-fine loop closure (no 4.5 m / 15° cap!)
        //    Stage C: 2-pass robust IRLS 6-DOF Pose Graph Optimization + outlier loop pruning
        avscan::backend::GlobalRefinementConfig refCfg;
        refCfg.pgo_iterations = 40;
        _lastGlobalRefinementReport = avscan::backend::GlobalScanRefiner::refinePoseGraph(
            _poseGraph, loadSubmapFromWal, refCfg);

        // 2b. On-Device Monocular Visual Loop Closure + High-Res Dense Multi-View Stereo Rebuild
        //     (Runs ONLY on camera-only / monocular scans where LiDAR ScanContext has narrow FOV!)
        if (_savedMonoKeyframes.size() >= 2) {
            auto loadLocalById = [&](uint64_t kfId, std::vector<avscan::core::LidarPointXYZIRT> &outPts) -> bool {
                const auto &sms = _poseGraph.getSubmaps();
                for (size_t i = 0; i < sms.size(); ++i) {
                    if (sms[i].keyframe_id == kfId) {
                        avscan::core::KeyframeSubmap tmp;
                        if (loadSubmapFromWal(i, tmp)) {
                            outPts = std::move(tmp.local_points);
                            return !outPts.empty();
                        }
                        return false;
                    }
                }
                return false;
            };
            auto updateSubmapById = [&](uint64_t kfId,
                                        const avscan::math::SE3d &refinedPose,
                                        const std::vector<avscan::core::LidarPointXYZIRT> &newLocalPts) {
                for (auto &sm : _poseGraph.getMutableSubmaps()) {
                    if (sm.keyframe_id == kfId) {
                        sm.T_world_keyframe = refinedPose;
                        sm.local_points = newLocalPts;
                        _projectStore.archiveSubmapToDisk(sm);
                        break;
                    }
                }
            };
            avscan::backend::MonoPostScanRefineConfig monoCfg;
            monoCfg.enable_visual_loop_closure = true;
            monoCfg.enable_dense_mvs_rebuild = _savedMonoScanWasCameraOnly;
            monoCfg.mvs_target_width = (physBytes >= 7ULL * 1024ULL * 1024ULL * 1024ULL) ? 240 : 192;
            monoCfg.mvs_max_output_points_per_kf = (physBytes >= 7ULL * 1024ULL * 1024ULL * 1024ULL) ? 16000 : 10000;
            auto monoRep = avscan::backend::VisualPlaceRecognizer::refineMonocularSession(
                _poseGraph, _savedMonoKeyframes, loadLocalById, updateSubmapById, monoCfg);
            _lastGlobalRefinementReport.new_loops_added += monoRep.visual_loops_verified;
            _lastGlobalRefinementReport.total_active_loops = _poseGraph.numLoopClosures();
            if (monoRep.max_pose_correction_m > _lastGlobalRefinementReport.max_pose_correction_m) {
                _lastGlobalRefinementReport.max_pose_correction_m = monoRep.max_pose_correction_m;
            }
            std::vector<avscan::backend::SavedMonoKeyframeRef>().swap(_savedMonoKeyframes);
        }

        // 3. Out-of-Core Streaming Tier-2 Architectural Cleanup Pipeline (5 mm / 8 mm / 15 mm Revit Density!)
        avscan::processing::CleanupConfig cleanupCfg =
            avscan::processing::CleanupConfig::fromExportDensityMm(densityMm, iosPointBudget);

        std::vector<avscan::core::LidarPointXYZIRT> cleaned;
        _lastCleanupStats = avscan::processing::PointCloudCleanup::runStreamingPostScanPipeline(
            _poseGraph.getSubmaps().size(),
            loadSubmapFromWal,
            cleaned,
            cleanupCfg);

        if (_lastCleanupStats.floor_leveled) {
            // Keep keyframe poses, trajectory snapshot & POI photos locked in the exact same leveled datum
            const avscan::math::SE3d& T_lvl = _lastCleanupStats.T_level_world;
            for (auto &sm : _poseGraph.getMutableSubmaps()) {
                sm.T_world_keyframe = T_lvl * sm.T_world_keyframe;
            }
            for (auto &st : _savedTrajectorySnapshot) {
                st.T_world_body = T_lvl * st.T_world_body;
            }
            for (auto &poi : _poiPhotos) {
                poi.T_world_camera = T_lvl * poi.T_world_camera;
            }
        }
        if (!cleaned.empty()) {
            if (!keepSparseFallback || cleaned.size() >= sparseFallback.size() / 2) {
                _cachedGlobalCloud = std::move(cleaned);
            } else {
                _cachedGlobalCloud = std::move(sparseFallback);
            }
        } else if (keepSparseFallback) {
            _cachedGlobalCloud = std::move(sparseFallback);
        }
    } else if (!_cachedGlobalCloud.empty()) {
        avscan::processing::CleanupConfig cleanupCfg =
            avscan::processing::CleanupConfig::fromExportDensityMm(densityMm, iosPointBudget);
        cleanupCfg.enable_dynamic_filter = false;
        std::vector<avscan::core::LidarPointXYZIRT> cleaned;
        _lastCleanupStats = avscan::processing::PointCloudCleanup::runCloudCleanupPipeline(
            _cachedGlobalCloud, cleaned, cleanupCfg);
        if (!cleaned.empty()) {
            if (!keepSparseFallback || cleaned.size() >= sparseFallback.size() / 2) {
                _cachedGlobalCloud = std::move(cleaned);
            } else {
                _cachedGlobalCloud = std::move(sparseFallback);
            }
        }
    }
    // Note: Do NOT rebuild _liveDisplayVoxelIndex after Save — scanning is stopped, and skipping it saves 350-650 MB!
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
    if (states.empty()) states = _savedTrajectorySnapshot;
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
    if (states.empty()) states = _savedTrajectorySnapshot;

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
    // Strictly iOS/iPadOS + the 5 Universal AV ScanAR Rigs (excludes Android, visionOS, Windows, Linux!)
    const auto all = avscan::core::DeviceProfileRegistry::instance().profilesForPlatform(
        avscan::core::DeviceTargetPlatform::IOS);
    NSMutableArray *arr = [NSMutableArray arrayWithCapacity:all.size()];
    for (const auto &p : all) {
        [arr addObject:@{
            @"id": [NSString stringWithUTF8String:p.profile_id.c_str()],
            @"name": [NSString stringWithUTF8String:p.display_name.c_str()],
            @"shortLabel": [NSString stringWithUTF8String:p.short_label.c_str()],
            @"family": [NSString stringWithUTF8String:p.family_group.c_str()],
            @"series": [NSString stringWithUTF8String:p.series_group.c_str()],
            @"model": [NSString stringWithUTF8String:p.device_model.c_str()],
            @"screen": @(p.screen_diagonal_inches),
            @"isPhone": @(p.is_phone),
            @"isScanarRig": @(p.is_scanar_rig),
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
            if (_primaryCameraEnabled && _enabledCameraSet.count > 0) {
                // Preserve user's multi-camera selection (e.g. 336L + Built-in Rear) instead of forcing single-cam!
                const BOOL anyLid = (_lidarEnabled || [self hasAnyEnabledExtraLidar]) ? YES : NO;
                const BOOL useArkit = anyLid ? (_autoCalibActive.load() ? YES : NO) : (_depthEnabled || _imuEnabled);
                [_cameraManager startCaptureWithCameraNames:[self enabledCameraNames]
                                           enableArkitDepth:useArkit
                                          enableArkitPlanes:(!anyLid && useArkit)];
            } else {
                [_cameraManager stopCapture];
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
    if (_udpReceiver) {
        _udpReceiver->updateConfig(config);
    }
    [self syncExtraLidarReceiversForScanning:_isScanning];
}

- (avscan::sensors::AiryNetworkConfig)currentNetworkConfig {
    return _netConfig;
}

- (avscan::sensors::AiryPacketStats)currentPacketStats {
    avscan::sensors::AiryPacketStats total = _udpReceiver ? _udpReceiver->getPacketStats() : avscan::sensors::AiryPacketStats{};
    std::lock_guard<std::mutex> slk(_secLidarMutex);
    for (const auto &rx : _extraLidarReceivers) {
        if (!rx) continue;
        const auto s = rx->getPacketStats();
        total.msop_packets_valid += s.msop_packets_valid;
        total.msop_packets_malformed += s.msop_packets_malformed;
        total.msop_sequence_gaps += s.msop_sequence_gaps;
        total.difop_packets_valid += s.difop_packets_valid;
        total.imu_packets_valid += s.imu_packets_valid;
        total.total_bytes_received += s.total_bytes_received;
        total.has_first_msop = total.has_first_msop || s.has_first_msop;
        total.has_first_imu = total.has_first_imu || s.has_first_imu;
    }
    return total;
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
    if (traj.empty()) traj = _savedTrajectorySnapshot;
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

- (avscan::backend::GlobalRefinementReport)lastGlobalRefinementReport {
    std::lock_guard<std::mutex> lock(_stateMutex);
    return _lastGlobalRefinementReport;
}

- (void)setExportVoxelSizeMm:(NSInteger)mm {
    NSInteger clamped = (mm <= 6) ? 5 : ((mm <= 10) ? 8 : 15);
    _exportVoxelSizeMm = clamped;
    [[NSUserDefaults standardUserDefaults] setInteger:clamped forKey:@"avscan.exportVoxelSizeMm"];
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
