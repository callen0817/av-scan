#pragma once

#import <Foundation/Foundation.h>
#import <AVFoundation/AVFoundation.h>
#import <ARKit/ARKit.h>
#include "avscan/core/Types.hpp"
#include "avscan/sensors/IDepthProvider.hpp"
#include <functional>

typedef NS_ENUM(NSInteger, AVCameraAcquisitionMode) {
    AVCameraAcquisitionModeAVFoundationPure = 0, // Pure AVFoundation 30fps built-in Rear RGB capture
    AVCameraAcquisitionModeARKitSession = 1,     // ARSession Rear RGB + Native Apple LiDAR Depth (sceneDepth) + 6-DoF VIO
    AVCameraAcquisitionModeExternalUsbUvc = 2,   // External USB-C UVC camera only (e.g. AV ScanAR Stereo Orbbec 336L)
    AVCameraAcquisitionModeDualFrontRear = 3,    // Simultaneous Front + Rear AVCaptureMultiCamSession (360-deg fast colorization)
    AVCameraAcquisitionModeBuiltInFront = 4,     // Built-in Front RGB camera standalone
    AVCameraAcquisitionModeMultiAny = 5          // Arbitrary N-camera simultaneous capture (e.g. Rear + Front + External 336L)
};

@interface CameraCaptureManager : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate, ARSessionDelegate>

@property (nonatomic, assign, readonly) AVCameraAcquisitionMode activeMode;
@property (nonatomic, assign, readonly) BOOL isRunning;
@property (nonatomic, assign, readonly) BOOL cameraAuthorized;
@property (nonatomic, assign, readonly) uint64_t framesDelivered;
@property (nonatomic, assign, readonly) uint64_t depthFramesDelivered;
@property (nonatomic, assign, readonly) double measuredFps;
@property (nonatomic, copy, readonly) NSString *statusSummary;
@property (nonatomic, copy, readonly) NSString *connectedExternalCameraName;
@property (nonatomic, assign) int targetFrameRate;

- (instancetype)initWithMode:(AVCameraAcquisitionMode)mode;
- (void)requestCameraPermissionIfNeeded;
- (void)setPreferredExternalCameraName:(NSString *)nameHint
                    fallbackIntrinsics:(const avscan::core::CameraIntrinsics &)intrinsics;
- (NSArray<NSString *> *)connectedExternalCameraNames;
- (NSArray<NSString *> *)availableBuiltInCameraNames;
- (NSArray<NSDictionary<NSString *, id> *> *)discoverAllCameras;
- (NSDictionary<NSString *, NSNumber *> *)perCameraMeasuredFps;
- (NSString *)externalUsbDiagnosticSummary;
- (void)setFrameCallback:(std::function<void(const avscan::core::RgbFrame &)>)frameCallback
   diagnosticPoseCallback:(std::function<void(double, const avscan::math::SE3d &)>)diagPoseCallback;
- (void)setSecondaryFrameCallback:(std::function<void(const avscan::core::RgbFrame &)>)secondaryCallback;
- (void)setNamedFrameCallback:(std::function<void(const std::string &cameraName, const avscan::core::RgbFrame &)>)namedCallback;
- (void)setDepthCallback:(std::function<void(const avscan::sensors::DepthFrame &)>)depthCallback;
- (void)setArkitVioCallback:(std::function<void(double timestampSec,
                                                const avscan::math::SE3d &T_world_body_flu,
                                                bool highConfidence,
                                                const std::vector<avscan::core::LidarPointXYZIRT> &sparseBodyPts)>)vioCallback;
+ (BOOL)isDualFrontRearSupported;
+ (BOOL)isNativeLidarDepthSupported;

- (BOOL)startCaptureWithMode:(AVCameraAcquisitionMode)mode;
- (BOOL)startCaptureWithCameraNames:(NSArray<NSString *> *)cameraNames enableArkitDepth:(BOOL)enableDepth;
- (BOOL)startCaptureWithCameraNames:(NSArray<NSString *> *)cameraNames
                   enableArkitDepth:(BOOL)enableDepth
                  enableArkitPlanes:(BOOL)enablePlanes;
- (void)stopCapture;
- (avscan::core::SlamState)latestArkitDiagnosticState;

@end
