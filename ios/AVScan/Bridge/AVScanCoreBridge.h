#pragma once

#import <Foundation/Foundation.h>
#import "../Sensors/CameraCaptureManager.h"
#import "../Sensors/MultipeerCollabTransport.h"
#include "avscan/backend/ControlPointManager.hpp"
#include "avscan/backend/GicpVerifier.hpp"
#include "avscan/backend/GlobalScanRefiner.hpp"
#include "avscan/backend/PoseGraphOptimizer.hpp"
#include "avscan/backend/ScanContext.hpp"
#include "avscan/calibration/OnlineAutoCalibrator.hpp"
#include "avscan/calibration/TargetlessCalibrator.hpp"
#include "avscan/core/DeviceMountProfile.hpp"
#include "avscan/core/Types.hpp"
#include "avscan/cslam/CollaborativeSlamEngine.hpp"
#include "avscan/cslam/CollaborativeTransport.hpp"
#include "avscan/export/AvSpatialBundleExporter.hpp"
#include "avscan/export/PointCloudExporter.hpp"
#include "avscan/filters/PointCloudFilters.hpp"
#include "avscan/processing/PointCloudCleanup.hpp"
#include "avscan/quality/QualityMonitor.hpp"
#include "avscan/sensors/AiryDiscovery.hpp"
#include "avscan/sensors/AiryUdpReceiver.hpp"
#include "avscan/sensors/IDepthProvider.hpp"
#include "avscan/sensors/SensorRigProfile.hpp"
#include "avscan/sensors/UniversalRigPresets.hpp"
#include "avscan/slam/AvSlamEngine.hpp"
#include "avscan/storage/ProjectStore.hpp"
#include "avscan/sync/TimeSynchronizer.hpp"
#include "avscan/system/ResourceController.hpp"
#include "avscan/terrestrial/TerrestrialStationManager.hpp"

typedef NS_ENUM(NSInteger, AVScanAcquisitionMode) {
    AVScanAcquisitionModeMobileSlam = 0,
    AVScanAcquisitionModeTerrestrial = 1,
    AVScanAcquisitionModeHybridFlashStation = 2
};

typedef NS_ENUM(NSInteger, AVMotorVerificationStatus) {
    AVMotorVerificationStatusUnverified = 0,
    AVMotorVerificationStatusManualConfirmed = 1,
    AVMotorVerificationStatusAutomaticConnected = 2
};

@interface AVScanCoreBridge : NSObject

@property (nonatomic, assign) AVScanAcquisitionMode acquisitionMode;
@property (nonatomic, assign) AVMotorVerificationStatus motorVerificationStatus;
@property (nonatomic, assign, readonly) BOOL isScanning;
@property (nonatomic, assign, readonly) BOOL isTerrestrialStationActive;
@property (nonatomic, assign, readonly) BOOL isSlamPausedForStation;
@property (nonatomic, assign, readonly) BOOL isCslamEnabled;
@property (nonatomic, copy, readonly) NSString *activeProjectId;
@property (nonatomic, copy, readonly) NSString *activeProjectName;
@property (nonatomic, copy, readonly) NSString *activeProjectDir;
@property (nonatomic, copy, readonly) NSString *activeScanId;
@property (nonatomic, copy, readonly) NSString *activeScanName;
@property (nonatomic, copy, readonly) NSString *activeScanFloorLevel;

- (instancetype)init;

// Project & Scan Creation Hierarchy (AV Scan / AV Scanar Structure)
- (NSArray<NSDictionary<NSString *, id> *> *)listProjects;
- (BOOL)createProjectWithName:(NSString *)name site:(NSString *)site notes:(NSString *)notes outProjectId:(NSString **)outId;
- (BOOL)openProjectWithId:(NSString *)projectId;
- (NSArray<NSDictionary<NSString *, id> *> *)listScansInActiveProject;
- (BOOL)createAndSelectScanWithName:(NSString *)scanName floorLevel:(NSString *)floorLevel mode:(AVScanAcquisitionMode)mode outScanId:(NSString **)outScanId;
- (BOOL)selectScanWithId:(NSString *)scanId;
- (void)resetAutoCalibration;

// Project & Session Lifecycle
- (BOOL)createOrOpenProjectWithId:(NSString *)projectId name:(NSString *)projectName;
- (BOOL)startScanningSessionWithVisualFusion:(BOOL)enableVisual useArkitCamera:(BOOL)useArkit;
- (BOOL)startScanningSessionWithAutoCalib:(BOOL)autoCalib;
- (void)stopScanningSession;
- (BOOL)saveAndRefineSession;
- (BOOL)capturePointOfInterestPhotoWithNote:(NSString *)note;

// Exports
- (BOOL)exportCurrentMapToPly:(NSString *)filePath;
- (BOOL)exportCurrentMapToPcd:(NSString *)filePath;
- (BOOL)exportCurrentMapToE57:(NSString *)filePath;
- (BOOL)exportCurrentMapToAvSplatPackage:(NSString *)outputDir;
- (BOOL)exportCurrentMapToSpatialBundle:(NSString *)outputDir error:(NSError **)error;
- (BOOL)exportCurrentMapToAvShowcaseProject:(NSString *)showcaseRootDir error:(NSError **)error;

// Host Device Running SLAM & Hierarchical iOS / AV ScanAR Rig Catalog
- (NSArray<NSDictionary<NSString *, id> *> *)availableHostPlatforms;
- (NSString *)activeHostPlatformId;
- (NSString *)activeHostPlatformName;
- (void)setHostPlatformWithId:(NSString *)platformId;
- (NSArray<NSDictionary<NSString *, id> *> *)availableScanarRigProfiles;
- (NSArray<NSString *> *)iosDeviceFamilies;
- (NSArray<NSString *> *)iosSeriesForFamily:(NSString *)family;
- (NSArray<NSDictionary<NSString *, id> *> *)iosProfilesForFamily:(NSString *)family series:(NSString *)series;
- (NSArray<NSDictionary<NSString *, id> *> *)availableDeviceProfiles;
- (NSString *)activeDeviceProfileId;
- (NSString *)activeDeviceProfileDisplayName;
- (BOOL)setActiveDeviceProfileWithId:(NSString *)profileId;
- (void)detectAndApplyHostDeviceProfile;

// Terrestrial Station Mode (Mode B) & Hybrid Flash Station during SLAM
- (NSString *)nextAvailableStationIdWithPrefix:(NSString *)prefix;
- (BOOL)confirmMotorAttachedWithAutomatic:(BOOL)isAuto model:(NSString *)motorModel;
- (BOOL)startTerrestrialStationWithId:(NSString *)stationId name:(NSString *)stationName stepDeg:(double)stepDeg isFlashDuringSlam:(BOOL)isFlash;
- (BOOL)beginTerrestrialStop;
- (BOOL)finishTerrestrialStop;
- (BOOL)advanceToNextTerrestrialStop;
- (BOOL)repeatCurrentTerrestrialStop;
- (BOOL)finalizeAndSaveTerrestrialStation;
- (BOOL)resumeSlamAfterFlashStation;
- (uint32_t)currentTerrestrialStopIndex;
- (size_t)completedTerrestrialStopCount;
- (double)terrestrialAccumulationProgress;
- (BOOL)isTerrestrialStationary;
- (avscan::terrestrial::TerrestrialCaptureState)currentTerrestrialCaptureState;
- (avscan::terrestrial::TerrestrialStationMetadata)currentTerrestrialStationMetadata;

// Collaborative SLAM (C-SLAM) Multi-Device Peer Networking (iOS / Jetson / Windows)
- (BOOL)setCollaborativeSlamEnabled:(BOOL)enabled;
- (void)connectCollaborativePeerByIp:(NSString *)ipAddress;
- (void)syncSharedOriginWithPeers;
- (NSArray<NSDictionary<NSString *, id> *> *)connectedCollaborativePeers;
- (avscan::cslam::CslamStats)collaborativeSlamStats;
- (avscan::sensors::DepthComputeTier)recommendedDepthComputeTier;

// Diagnostics & State Access
- (avscan::sensors::AiryDiscoveryReport)runAiryDiagnostics;
- (void)updateNetworkConfig:(const avscan::sensors::AiryNetworkConfig &)config;
- (avscan::sensors::AiryNetworkConfig)currentNetworkConfig;
- (avscan::sensors::AiryPacketStats)currentPacketStats;
- (avscan::sync::SyncDiagnostics)currentSyncDiagnostics;
- (avscan::core::SlamState)currentSlamState;
- (avscan::slam::AvSlamRuntimeStats)currentAvSlamStats;
- (NSString *)slamEngineIdentifier;
- (void)configureSensorRig:(const avscan::sensors::GenericSensorRigConfig &)rigConfig;
- (avscan::quality::ScanQualityReport)latestQualityReport;
- (avscan::quality::FloorPlanGrid2D)latestFloorPlan;
- (std::vector<avscan::core::LidarPointXYZIRT>)latestGlobalPointCloud;
- (std::vector<avscan::core::SlamState>)currentTrajectory;
- (size_t)loopClosureCount;
- (avscan::core::ExtrinsicCalibrationProfile)currentCalibrationProfile;
- (avscan::calibration::AutoCalibStatus)currentAutoCalibStatus;
- (void)applyCalibrationProfile:(const avscan::core::ExtrinsicCalibrationProfile &)profile;
- (double)cameraMeasuredFps;
- (uint64_t)cameraFramesDelivered;
- (NSString *)cameraStatusSummary;
- (BOOL)isRgbColorizationActive;
- (BOOL)activeProfileUsesExternalUsbCamera;
- (NSArray<NSString *> *)connectedExternalUsbCameras;
- (avscan::processing::CleanupStats)lastCleanupStats;
- (avscan::backend::GlobalRefinementReport)lastGlobalRefinementReport;
@property (nonatomic, assign) NSInteger exportVoxelSizeMm; // 5=Revit High, 8=Balanced (default), 15=Fast

// Multi-Sensor Selection, Per-Sensor On/Off Toggles & Smart Optimize (Full N-Sensor Parity with Windows & Linux AV Scan)
@property (nonatomic, assign) BOOL lidarEnabled;
@property (nonatomic, assign) BOOL secondaryLidarEnabled;
@property (nonatomic, copy) NSString *secondaryLidarIp;
@property (nonatomic, assign) uint16_t secondaryLidarMsopPort;
@property (nonatomic, assign) BOOL primaryCameraEnabled;
@property (nonatomic, assign) BOOL dualFrontRearCameraEnabled;
@property (nonatomic, assign) BOOL depthEnabled;
@property (nonatomic, assign) BOOL imuEnabled;
@property (nonatomic, assign) BOOL gnssRtkEnabled;
@property (nonatomic, copy) NSString *selectedCameraSource;
@property (nonatomic, assign) NSInteger primaryGeometryMode; // 0=Auto, 1=LiDAR, 2=Depth, 3=Mono

- (NSString *)optimizeSensorsPreserveDisabled:(BOOL)preserveDisabled;
- (NSString *)sensorConfigSummary;
- (BOOL)isDualFrontRearSupported;
- (BOOL)isNativeLidarDepthSupported;
- (NSArray<NSString *> *)availableBuiltInCameras;
- (NSString *)detectedSensorsInventorySummary;
- (NSString *)gpsStatusSummary;
- (NSString *)imuStatusSummary;
- (NSString *)depthStatusSummary;
- (NSString *)multiLidarSyncStatusSummary;
- (NSString *)activePrimaryLidarLabel;
- (NSString *)agnosticModeSummary;

// Arbitrary N-Camera, N-LiDAR & N-IMU Array Controls (Windows/Linux Parity: select 0, 1, or ANY number simultaneously!)
- (NSArray<NSDictionary<NSString *, id> *> *)allCameraDevicesWithState;
- (void)setCameraNamed:(NSString *)name enabled:(BOOL)enabled;
- (NSArray<NSString *> *)enabledCameraNames;
- (NSArray<NSDictionary<NSString *, id> *> *)allImuSourcesWithState;
- (void)setImuSourceId:(NSString *)imuId enabled:(BOOL)enabled;
- (void)updateImuPortForId:(NSString *)imuId port:(uint16_t)port;
- (void)addStandaloneImuSource;
- (NSArray<NSDictionary<NSString *, id> *> *)allGnssRtkSourcesWithState;
- (void)setGnssRtkSourceId:(NSString *)sourceId enabled:(BOOL)enabled;
- (void)updateGnssRtkSourceAtIndex:(NSUInteger)index
                           enabled:(BOOL)enabled
                           tcpHost:(NSString *)tcpHost
                           udpPort:(uint16_t)udpPort
                         parentRig:(NSString *)parentRig
                         useForImu:(BOOL)useForImu
                         useForRtk:(BOOL)useForRtk;
- (void)addExtraGnssRtkSource;
- (void)removeGnssRtkSourceAtIndex:(NSUInteger)index;
- (NSArray<NSString *> *)discoveredLidarIps;
- (NSDictionary<NSString *, id> *)lidar1ConfigWithStatus;
- (void)updatePrimaryLidarIp:(NSString *)ip
                    msopPort:(uint16_t)msopPort
                   difopPort:(uint16_t)difopPort
                     imuPort:(uint16_t)imuPort;
- (void)updatePrimaryLidarIp:(NSString *)ip
                    msopPort:(uint16_t)msopPort
                   difopPort:(uint16_t)difopPort
                     imuPort:(uint16_t)imuPort
                   transport:(NSString *)transport
                       model:(NSString *)model;
- (NSString *)autoDetectLidarSlot:(NSString *)lidarId transport:(NSString *)transport;
- (NSArray<NSDictionary<NSString *, id> *> *)extraLidarConfigsWithStatus;
- (void)addExtraLidarConfig;
- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                      autoCalib:(BOOL)autoCalib;
- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                        imuPort:(uint16_t)imuPort
                      autoCalib:(BOOL)autoCalib;
- (void)updateExtraLidarAtIndex:(NSUInteger)index
                        enabled:(BOOL)enabled
                             ip:(NSString *)ip
                       msopPort:(uint16_t)msopPort
                      difopPort:(uint16_t)difopPort
                        imuPort:(uint16_t)imuPort
                      transport:(NSString *)transport
                          model:(NSString *)model
                      autoCalib:(BOOL)autoCalib;
- (void)removeExtraLidarAtIndex:(NSUInteger)index;
- (void)resetLidarAutoCalibrationForId:(NSString *)lidarId;
- (void)refreshDetectedHardware;
- (NSString *)multiSensorDiagnosticsReport;

// Universal Sensor Profiles (1:1 Parity with Windows & Linux AV Scan)
- (NSArray<NSDictionary<NSString *, id> *> *)availableUniversalProfiles;
- (NSString *)activeUniversalProfileId;
- (NSString *)activeUniversalProfileName;
- (void)setUniversalSensorProfileWithId:(NSString *)profileId;

// Survey Control Points (GCPs) & Multi-Scan Auto-Merge (1:1 Parity with Windows & Linux AV Scan)
- (NSArray<NSDictionary<NSString *, id> *> *)controlPoints;
- (NSUInteger)autoDetectControlPoints;
- (void)addManualControlPointWithId:(NSString *)uid
                                  x:(double)x y:(double)y z:(double)z
                           hasCivil:(BOOL)hasCivil
                               east:(double)e north:(double)n elev:(double)el;
- (void)updateControlPointAtIndex:(NSUInteger)index
                         uniqueId:(NSString *)uid
                         verified:(BOOL)verified
                         hasCivil:(BOOL)hasCivil
                             east:(double)e north:(double)n elev:(double)el;
- (void)removeControlPointAtIndex:(NSUInteger)index;
- (BOOL)saveControlPoints;
- (NSString *)alignActiveScanToCivilCoordinates;
- (NSString *)mergeOverlappingScansInActiveProject;

// Airy Live Environment Mode (0=Indoor 10Hz Strongest, 1=Outdoor 10Hz Dual Return, 2=Drone 20Hz Strongest)
- (NSInteger)airyEnvironmentMode;
- (NSString *)applyAiryEnvironmentMode:(NSInteger)mode;
- (NSString *)liveAiryModeSummary;

// Commercial Licensing, Account Auth & Sensor Entitlement Guard
- (NSString *)licenseBadgeLabel;
- (NSString *)licenseStatusSummary;
- (NSString *)lastLicenseNotice;
- (NSString *)hostDeviceId;
- (BOOL)activateLicenseKey:(NSString *)key email:(NSString *)email provider:(NSString *)provider outMessage:(NSString **)outMessage;
- (void)claimOnlineLicenseKey:(NSString *)key
                        email:(NSString *)email
                     provider:(NSString *)provider
                   completion:(void (^)(BOOL ok, NSString *message))completion;
- (NSString *)exportDiagnosticReport;
- (void)signOutLicense;

@end
