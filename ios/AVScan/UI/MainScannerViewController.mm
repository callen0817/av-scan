#import "MainScannerViewController.h"
#import "DiagnosticsViewController.h"
#import "CalibrationViewController.h"
#import <AuthenticationServices/AuthenticationServices.h>

// Native iPad/iOS Multi-Sensor & Smart Optimize Control Sheet (Full N-Sensor Parity with Windows & Linux AV Scan)
@interface AVSensorControlSheetViewController : UIViewController
- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge;
@end

@implementation AVSensorControlSheetViewController {
    AVScanCoreBridge *_bridge;
    UILabel *_summaryLabel;
    UILabel *_inventoryLabel;
    UIButton *_universalProfileBtn;
    UILabel *_airyModeLabel;
    UISegmentedControl *_envModeSeg;
    UISegmentedControl *_primaryGeomSeg;
    UIButton *_primaryLidarEditBtn;
    UISwitch *_lidarSwitch;
    UIStackView *_extraLidarsStack;
    UIStackView *_camerasStack;
    NSMutableArray<NSString *> *_cameraRowNames;
    UIStackView *_imusStack;
    NSMutableArray<NSString *> *_imuRowIds;
    UIStackView *_gnssStack;
    NSMutableArray<NSString *> *_gnssRowIds;
    UISwitch *_depthSwitch;
    UISwitch *_imuSwitch;
    UISwitch *_rtkSwitch;
    NSTimer *_refreshTimer;
    NSUInteger _lastCameraCount;
    NSUInteger _lastExtraLidarCount;
    NSUInteger _lastImuCount;
    NSUInteger _lastGnssCount;
}

- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge {
    self = [super init];
    if (self) {
        _bridge = bridge;
        _cameraRowNames = [NSMutableArray array];
        _imuRowIds = [NSMutableArray array];
        _gnssRowIds = [NSMutableArray array];
    }
    return self;
}

- (UIView *)buildSwitchCardWithTitle:(NSString *)title
                            subtitle:(NSString *)sub
                             initial:(BOOL)initial
                              action:(SEL)action
                                 tag:(NSInteger)tag
                           outSwitch:(UISwitch **)outSw {
    UIView *row = [[UIView alloc] init];
    row.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
    row.layer.cornerRadius = 10.0;

    UILabel *tLbl = [[UILabel alloc] init];
    tLbl.text = title;
    tLbl.textColor = [UIColor whiteColor];
    tLbl.font = [UIFont systemFontOfSize:14.5 weight:UIFontWeightSemibold];
    tLbl.translatesAutoresizingMaskIntoConstraints = NO;

    UILabel *sLbl = [[UILabel alloc] init];
    sLbl.text = sub;
    sLbl.textColor = [UIColor colorWithWhite:0.72 alpha:1.0];
    sLbl.font = [UIFont systemFontOfSize:11.5 weight:UIFontWeightRegular];
    sLbl.translatesAutoresizingMaskIntoConstraints = NO;
    sLbl.tag = 9001;

    UISwitch *sw = [[UISwitch alloc] init];
    sw.on = initial;
    sw.tag = tag;
    sw.onTintColor = [AppleGlassTheme goldPrimary];
    sw.translatesAutoresizingMaskIntoConstraints = NO;
    [sw addTarget:self action:action forControlEvents:UIControlEventValueChanged];

    [row addSubview:tLbl];
    [row addSubview:sLbl];
    [row addSubview:sw];
    [NSLayoutConstraint activateConstraints:@[
        [row.heightAnchor constraintEqualToConstant:56.0],
        [tLbl.leadingAnchor constraintEqualToAnchor:row.leadingAnchor constant:14.0],
        [tLbl.topAnchor constraintEqualToAnchor:row.topAnchor constant:9.0],
        [tLbl.trailingAnchor constraintLessThanOrEqualToAnchor:sw.leadingAnchor constant:-10.0],
        [sLbl.leadingAnchor constraintEqualToAnchor:tLbl.leadingAnchor],
        [sLbl.topAnchor constraintEqualToAnchor:tLbl.bottomAnchor constant:2.0],
        [sLbl.trailingAnchor constraintLessThanOrEqualToAnchor:sw.leadingAnchor constant:-10.0],
        [sw.trailingAnchor constraintEqualToAnchor:row.trailingAnchor constant:-14.0],
        [sw.centerYAnchor constraintEqualToAnchor:row.centerYAnchor]
    ]];
    if (outSw) *outSw = sw;
    return row;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.title = @"Sensors & Multi-Rig Array";
    self.view.backgroundColor = [UIColor colorWithRed:14.0/255.0 green:16.0/255.0 blue:22.0/255.0 alpha:1.0];
    self.navigationItem.rightBarButtonItem =
        [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemDone
                                                      target:self
                                                      action:@selector(onDoneTapped)];

    UIScrollView *scroll = [[UIScrollView alloc] initWithFrame:self.view.bounds];
    scroll.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [self.view addSubview:scroll];

    UIStackView *stack = [[UIStackView alloc] init];
    stack.axis = UILayoutConstraintAxisVertical;
    stack.spacing = 12.0;
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    [scroll addSubview:stack];

    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.topAnchor constant:16.0],
        [stack.leadingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.leadingAnchor constant:18.0],
        [stack.trailingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.trailingAnchor constant:-18.0],
        [stack.bottomAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.bottomAnchor constant:-24.0]
    ]];

    _summaryLabel = [[UILabel alloc] init];
    _summaryLabel.textColor = [AppleGlassTheme goldBright];
    _summaryLabel.font = [UIFont monospacedSystemFontOfSize:12.5 weight:UIFontWeightSemibold];
    _summaryLabel.numberOfLines = 3;
    [stack addArrangedSubview:_summaryLabel];

    // Live Detected Hardware Inventory Card
    UIView *invCard = [[UIView alloc] init];
    invCard.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
    invCard.layer.cornerRadius = 10.0;
    invCard.layer.borderWidth = 0.8;
    invCard.layer.borderColor = [[AppleGlassTheme goldPrimary] colorWithAlphaComponent:0.4].CGColor;
    _inventoryLabel = [[UILabel alloc] init];
    _inventoryLabel.textColor = [UIColor colorWithWhite:0.88 alpha:1.0];
    _inventoryLabel.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightRegular];
    _inventoryLabel.numberOfLines = 0;
    _inventoryLabel.translatesAutoresizingMaskIntoConstraints = NO;
    [invCard addSubview:_inventoryLabel];
    [NSLayoutConstraint activateConstraints:@[
        [_inventoryLabel.topAnchor constraintEqualToAnchor:invCard.topAnchor constant:10.0],
        [_inventoryLabel.leadingAnchor constraintEqualToAnchor:invCard.leadingAnchor constant:12.0],
        [_inventoryLabel.trailingAnchor constraintEqualToAnchor:invCard.trailingAnchor constant:-12.0],
        [_inventoryLabel.bottomAnchor constraintEqualToAnchor:invCard.bottomAnchor constant:-10.0]
    ]];
    [stack addArrangedSubview:invCard];

    // Smart Optimize & Refresh Row
    UIStackView *optRow = [[UIStackView alloc] init];
    optRow.axis = UILayoutConstraintAxisHorizontal;
    optRow.distribution = UIStackViewDistributionFillEqually;
    optRow.spacing = 8.0;
    UIButton *optAll = [AppleGlassTheme createGlassButtonWithTitle:@"Optimize All"
                                                         baseColor:[AppleGlassTheme statusOk]
                                                      cornerRadius:10.0];
    [optAll addTarget:self action:@selector(onOptimizeAll) forControlEvents:UIControlEventTouchUpInside];
    [optAll.heightAnchor constraintEqualToConstant:40.0].active = YES;

    UIButton *optRem = [AppleGlassTheme createGlassButtonWithTitle:@"Keep Disabled"
                                                         baseColor:[AppleGlassTheme goldPrimary]
                                                      cornerRadius:10.0];
    [optRem addTarget:self action:@selector(onOptimizeRemaining) forControlEvents:UIControlEventTouchUpInside];
    [optRem.heightAnchor constraintEqualToConstant:40.0].active = YES;

    UIButton *refBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Refresh HW"
                                                         baseColor:[UIColor colorWithWhite:0.25 alpha:1.0]
                                                      cornerRadius:10.0];
    [refBtn addTarget:self action:@selector(onRefreshHardware) forControlEvents:UIControlEventTouchUpInside];
    [refBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;

    [optRow addArrangedSubview:optAll];
    [optRow addArrangedSubview:optRem];
    [optRow addArrangedSubview:refBtn];
    [stack addArrangedSubview:optRow];

    // Host Device Running SLAM (Auto-populates default internal sensors below!)
    UILabel *profLbl = [[UILabel alloc] init];
    profLbl.text = @"HOST DEVICE RUNNING SLAM (AUTO-SETS INTERNAL SENSORS)";
    profLbl.textColor = [AppleGlassTheme goldPrimary];
    profLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:profLbl];

    _universalProfileBtn = [AppleGlassTheme createGlassButtonWithTitle:[NSString stringWithFormat:@"Host: %@ ▾", [_bridge activeHostPlatformName]]
                                                             baseColor:[UIColor colorWithRed:0.16 green:0.20 blue:0.30 alpha:1.0]
                                                          cornerRadius:10.0];
    _universalProfileBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightSemibold];
    [_universalProfileBtn addTarget:self action:@selector(onPickUniversalProfile) forControlEvents:UIControlEventTouchUpInside];
    [_universalProfileBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;
    [stack addArrangedSubview:_universalProfileBtn];

    // Hardware-agnostic LiDAR Scan Mode
    UILabel *envLbl = [[UILabel alloc] init];
    envLbl.text = @"LIDAR SCAN MODE (MULTI-RETURN / SCAN RATE)";
    envLbl.textColor = [AppleGlassTheme goldPrimary];
    envLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:envLbl];

    _envModeSeg = [[UISegmentedControl alloc] initWithItems:@[@"Indoor 10Hz", @"Outdoor Dual", @"Drone 20Hz"]];
    _envModeSeg.selectedSegmentIndex = [_bridge airyEnvironmentMode];
    [_envModeSeg addTarget:self action:@selector(onEnvModeChanged) forControlEvents:UIControlEventValueChanged];
    [stack addArrangedSubview:_envModeSeg];

    _airyModeLabel = [[UILabel alloc] init];
    _airyModeLabel.textColor = [UIColor colorWithWhite:0.75 alpha:1.0];
    _airyModeLabel.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightRegular];
    _airyModeLabel.numberOfLines = 2;
    [stack addArrangedSubview:_airyModeLabel];

    // Primary Geometry Mode
    UILabel *primLbl = [[UILabel alloc] init];
    primLbl.text = @"PRIMARY GEOMETRY ENGINE";
    primLbl.textColor = [AppleGlassTheme goldPrimary];
    primLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:primLbl];

    _primaryGeomSeg = [[UISegmentedControl alloc] initWithItems:@[@"Auto", @"LiDAR", @"Depth", @"Mono"]];
    _primaryGeomSeg.selectedSegmentIndex = _bridge.primaryGeometryMode;
    [_primaryGeomSeg addTarget:self action:@selector(onPrimaryGeomChanged) forControlEvents:UIControlEventValueChanged];
    [stack addArrangedSubview:_primaryGeomSeg];

    // === LIDAR ARRAY SECTION (Select 0, 1, or Multiple — LiDAR #2 Works Standalone!) ===
    UILabel *lidSecLbl = [[UILabel alloc] init];
    lidSecLbl.text = @"LIDAR SENSORS (SELECT 0, 1, OR MULTIPLE — TAP TO EDIT IP/PORTS)";
    lidSecLbl.textColor = [AppleGlassTheme goldPrimary];
    lidSecLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:lidSecLbl];

    {
        UIView *pCard = [[UIView alloc] init];
        pCard.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
        pCard.layer.cornerRadius = 10.0;

        _primaryLidarEditBtn = [UIButton buttonWithType:UIButtonTypeSystem];
        _primaryLidarEditBtn.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
        _primaryLidarEditBtn.titleLabel.numberOfLines = 2;
        _primaryLidarEditBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightMedium];
        [_primaryLidarEditBtn setTitleColor:[UIColor whiteColor] forState:UIControlStateNormal];
        _primaryLidarEditBtn.translatesAutoresizingMaskIntoConstraints = NO;
        [_primaryLidarEditBtn addTarget:self action:@selector(onEditPrimaryLidar) forControlEvents:UIControlEventTouchUpInside];

        _lidarSwitch = [[UISwitch alloc] init];
        _lidarSwitch.on = _bridge.lidarEnabled;
        _lidarSwitch.onTintColor = [AppleGlassTheme goldPrimary];
        _lidarSwitch.translatesAutoresizingMaskIntoConstraints = NO;
        [_lidarSwitch addTarget:self action:@selector(onToggleChanged) forControlEvents:UIControlEventValueChanged];

        [pCard addSubview:_primaryLidarEditBtn];
        [pCard addSubview:_lidarSwitch];
        [NSLayoutConstraint activateConstraints:@[
            [pCard.heightAnchor constraintEqualToConstant:58.0],
            [_primaryLidarEditBtn.leadingAnchor constraintEqualToAnchor:pCard.leadingAnchor constant:14.0],
            [_primaryLidarEditBtn.centerYAnchor constraintEqualToAnchor:pCard.centerYAnchor],
            [_primaryLidarEditBtn.trailingAnchor constraintLessThanOrEqualToAnchor:_lidarSwitch.leadingAnchor constant:-10.0],
            [_lidarSwitch.trailingAnchor constraintEqualToAnchor:pCard.trailingAnchor constant:-14.0],
            [_lidarSwitch.centerYAnchor constraintEqualToAnchor:pCard.centerYAnchor]
        ]];
        [stack addArrangedSubview:pCard];
    }

    _extraLidarsStack = [[UIStackView alloc] init];
    _extraLidarsStack.axis = UILayoutConstraintAxisVertical;
    _extraLidarsStack.spacing = 8.0;
    [stack addArrangedSubview:_extraLidarsStack];

    UIButton *addLidBtn = [AppleGlassTheme createGlassButtonWithTitle:@"+ Add LiDAR (LiDAR 2, 3, ...)"
                                                            baseColor:[UIColor colorWithRed:0.18 green:0.32 blue:0.48 alpha:1.0]
                                                         cornerRadius:10.0];
    [addLidBtn addTarget:self action:@selector(onAddExtraLidar) forControlEvents:UIControlEventTouchUpInside];
    [addLidBtn.heightAnchor constraintEqualToConstant:38.0].active = YES;
    [stack addArrangedSubview:addLidBtn];

    // === CAMERAS SECTION (Internal Rear/Front/1..N + Connected USB/Network Cameras!) ===
    UILabel *camSecLbl = [[UILabel alloc] init];
    camSecLbl.text = @"CAMERAS (INTERNAL + USB / EXTERNAL — SELECT 0, 1, OR MANY)";
    camSecLbl.textColor = [AppleGlassTheme goldPrimary];
    camSecLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:camSecLbl];

    _camerasStack = [[UIStackView alloc] init];
    _camerasStack.axis = UILayoutConstraintAxisVertical;
    _camerasStack.spacing = 8.0;
    [stack addArrangedSubview:_camerasStack];

    UIButton *addCamBtn = [AppleGlassTheme createGlassButtonWithTitle:@"+ Detect / Refresh External USB Camera"
                                                            baseColor:[UIColor colorWithRed:0.20 green:0.30 blue:0.42 alpha:1.0]
                                                         cornerRadius:10.0];
    addCamBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightSemibold];
    [addCamBtn addTarget:self action:@selector(onRefreshHardware) forControlEvents:UIControlEventTouchUpInside];
    [addCamBtn.heightAnchor constraintEqualToConstant:36.0].active = YES;
    [stack addArrangedSubview:addCamBtn];

    // === DEPTH, IMU (0/1/N) & POSITIONING (GPS / RTK ON/OFF) SECTION ===
    UILabel *auxSecLbl = [[UILabel alloc] init];
    auxSecLbl.text = @"DEPTH, INERTIAL (0/1/N IMUs) & POSITIONING (GPS / RTK)";
    auxSecLbl.textColor = [AppleGlassTheme goldPrimary];
    auxSecLbl.font = [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:auxSecLbl];

    NSString *depthSub = [_bridge isNativeLidarDepthSupported]
        ? @"Internal Apple LiDAR Depth (ARKit sceneDepth)"
        : @"Internal ARKit 6-DoF VIO Metric Scale";
    UISwitch *dsw = nil, *isw = nil, *gsw = nil;
    [stack addArrangedSubview:[self buildSwitchCardWithTitle:@"Internal Depth"
                                                    subtitle:depthSub
                                                     initial:_bridge.depthEnabled
                                                      action:@selector(onToggleChanged)
                                                         tag:0
                                                   outSwitch:&dsw]];
    _depthSwitch = dsw;

    [stack addArrangedSubview:[self buildSwitchCardWithTitle:@"Master IMU Fusion (ON / OFF)"
                                                    subtitle:@"Tap any LiDAR / External IMU below to edit UDP port"
                                                     initial:_bridge.imuEnabled
                                                      action:@selector(onToggleChanged)
                                                         tag:0
                                                   outSwitch:&isw]];
    _imuSwitch = isw;

    _imusStack = [[UIStackView alloc] init];
    _imusStack.axis = UILayoutConstraintAxisVertical;
    _imusStack.spacing = 6.0;
    [stack addArrangedSubview:_imusStack];

    UIButton *addImuBtn = [AppleGlassTheme createGlassButtonWithTitle:@"+ Add External IMU (Ethernet / UDP)"
                                                            baseColor:[UIColor colorWithRed:0.24 green:0.32 blue:0.46 alpha:1.0]
                                                         cornerRadius:10.0];
    addImuBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightSemibold];
    [addImuBtn addTarget:self action:@selector(onAddStandaloneImu) forControlEvents:UIControlEventTouchUpInside];
    [addImuBtn.heightAnchor constraintEqualToConstant:36.0].active = YES;
    [stack addArrangedSubview:addImuBtn];

    [stack addArrangedSubview:[self buildSwitchCardWithTitle:@"GPS & Multi-RTK Master"
                                                    subtitle:@"Select Internal GPS, uINS-3, IMX-5, or Fuse All Simultaneously"
                                                     initial:_bridge.gnssRtkEnabled
                                                      action:@selector(onToggleChanged)
                                                         tag:0
                                                   outSwitch:&gsw]];
    _rtkSwitch = gsw;

    _gnssStack = [[UIStackView alloc] init];
    _gnssStack.axis = UILayoutConstraintAxisVertical;
    _gnssStack.spacing = 6.0;
    [stack addArrangedSubview:_gnssStack];

    UIButton *addGnssBtn = [AppleGlassTheme createGlassButtonWithTitle:@"+ Add GPS / RTK Receiver (Ethernet UDP/TCP)"
                                                             baseColor:[UIColor colorWithRed:0.18 green:0.46 blue:0.78 alpha:0.90]
                                                          cornerRadius:10.0];
    addGnssBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightSemibold];
    [addGnssBtn addTarget:self action:@selector(onAddExtraGnss) forControlEvents:UIControlEventTouchUpInside];
    [addGnssBtn.heightAnchor constraintEqualToConstant:38.0].active = YES;
    [stack addArrangedSubview:addGnssBtn];

    [self rebuildDynamicSensorRows];
    [self refreshUi];
    _refreshTimer = [NSTimer scheduledTimerWithTimeInterval:1.0
                                                     target:self
                                                   selector:@selector(refreshUi)
                                                   userInfo:nil
                                                    repeats:YES];
}

- (void)viewWillDisappear:(BOOL)animated {
    [super viewWillDisappear:animated];
    [_refreshTimer invalidate];
    _refreshTimer = nil;
}

- (void)rebuildDynamicSensorRows {
    // 1. Rebuild Extra LiDAR rows
    for (UIView *v in [_extraLidarsStack.arrangedSubviews copy]) {
        [_extraLidarsStack removeArrangedSubview:v];
        [v removeFromSuperview];
    }
    NSArray<NSDictionary<NSString *, id> *> *extraLids = [_bridge extraLidarConfigsWithStatus];
    _lastExtraLidarCount = extraLids.count;
    for (NSUInteger i = 0; i < extraLids.count; ++i) {
        NSDictionary *cfg = extraLids[i];
        BOOL en = [cfg[@"enabled"] boolValue];
        NSString *dispName = cfg[@"displayName"] ?: (cfg[@"id"] ?: @"LiDAR");
        NSString *ip = cfg[@"ip"] ?: @"192.168.1.201";
        uint16_t mp = [cfg[@"msopPort"] unsignedShortValue];
        uint16_t dp = [cfg[@"difopPort"] unsignedShortValue];
        NSString *tr = cfg[@"transport"] ?: @"Ethernet";
        NSString *mdl = cfg[@"model"] ?: @"Auto";
        BOOL locked = [cfg[@"locked"] boolValue];
        BOOL promoted = [cfg[@"promoted"] boolValue];
        double rmseMm = [cfg[@"rmseMm"] doubleValue];
        uint64_t frms = [cfg[@"frames"] unsignedLongLongValue];
        NSString *syncTxt = promoted
            ? [NSString stringWithFormat:@"ACTIVE PRIMARY (%@ · %llu frms)", mdl, (unsigned long long)frms]
            : (locked
                ? [NSString stringWithFormat:@"SYNCED (RMSE %.1fmm · %llu frms)", rmseMm, (unsigned long long)frms]
                : (frms > 0
                    ? [NSString stringWithFormat:@"ALIGNING (%llu frms)", (unsigned long long)frms]
                    : [NSString stringWithFormat:@"%@ (%@) · Tap to Auto-Detect or Edit", tr, mdl]));

        UIView *card = [[UIView alloc] init];
        card.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
        card.layer.cornerRadius = 10.0;

        UIButton *editBtn = [UIButton buttonWithType:UIButtonTypeSystem];
        editBtn.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
        editBtn.titleLabel.numberOfLines = 2;
        editBtn.titleLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightMedium];
        [editBtn setTitleColor:((promoted || locked) ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
        [editBtn setTitle:[NSString stringWithFormat:@"%@ · %@:%u/%u\n%@", dispName, ip, mp, dp, syncTxt]
                 forState:UIControlStateNormal];
        editBtn.tag = static_cast<NSInteger>(i);
        editBtn.translatesAutoresizingMaskIntoConstraints = NO;
        [editBtn addTarget:self action:@selector(onEditExtraLidar:) forControlEvents:UIControlEventTouchUpInside];

        UISwitch *sw = [[UISwitch alloc] init];
        sw.on = en;
        sw.onTintColor = [AppleGlassTheme goldPrimary];
        sw.tag = static_cast<NSInteger>(i);
        sw.translatesAutoresizingMaskIntoConstraints = NO;
        [sw addTarget:self action:@selector(onExtraLidarToggle:) forControlEvents:UIControlEventValueChanged];

        [card addSubview:editBtn];
        [card addSubview:sw];
        [NSLayoutConstraint activateConstraints:@[
            [card.heightAnchor constraintEqualToConstant:58.0],
            [editBtn.leadingAnchor constraintEqualToAnchor:card.leadingAnchor constant:14.0],
            [editBtn.centerYAnchor constraintEqualToAnchor:card.centerYAnchor],
            [editBtn.trailingAnchor constraintLessThanOrEqualToAnchor:sw.leadingAnchor constant:-10.0],
            [sw.trailingAnchor constraintEqualToAnchor:card.trailingAnchor constant:-14.0],
            [sw.centerYAnchor constraintEqualToAnchor:card.centerYAnchor]
        ]];
        [_extraLidarsStack addArrangedSubview:card];
    }

    // 2. Rebuild Camera rows (ALL Built-in + Connected External USB-C Cameras: 336L, VITURE, UVC!)
    for (UIView *v in [_camerasStack.arrangedSubviews copy]) {
        [_camerasStack removeArrangedSubview:v];
        [v removeFromSuperview];
    }
    [_cameraRowNames removeAllObjects];
    NSArray<NSDictionary<NSString *, id> *> *cams = [_bridge allCameraDevicesWithState];
    _lastCameraCount = cams.count;
    for (NSUInteger i = 0; i < cams.count; ++i) {
        NSDictionary *c = cams[i];
        NSString *nm = c[@"name"] ?: @"Camera";
        NSString *disp = c[@"displayName"] ?: nm;
        BOOL isExt = [c[@"isExternal"] boolValue];
        BOOL en = [c[@"enabled"] boolValue];
        double fps = [c[@"fps"] doubleValue];
        [_cameraRowNames addObject:nm];
        NSString *sub = isExt
            ? (fps >= 0.5 ? [NSString stringWithFormat:@"External USB · %.1f FPS LIVE", fps] : @"External USB Camera (Toggle ON)")
            : (fps >= 0.5 ? [NSString stringWithFormat:@"Internal Camera · %.1f FPS LIVE", fps] : @"Internal Device Camera");
        UIView *row = [self buildSwitchCardWithTitle:disp
                                            subtitle:sub
                                             initial:en
                                              action:@selector(onCameraSwitchChanged:)
                                                 tag:static_cast<NSInteger>(i)
                                           outSwitch:nil];
        [_camerasStack addArrangedSubview:row];
    }

    // 3. Rebuild Individual IMU rows (0, 1, or Multiple IMUs — LiDAR/External IMUs tappable to edit UDP port!)
    for (UIView *v in [_imusStack.arrangedSubviews copy]) {
        [_imusStack removeArrangedSubview:v];
        [v removeFromSuperview];
    }
    [_imuRowIds removeAllObjects];
    NSArray<NSDictionary<NSString *, id> *> *imus = [_bridge allImuSourcesWithState];
    _lastImuCount = imus.count;
    for (NSUInteger i = 0; i < imus.count; ++i) {
        NSDictionary *im = imus[i];
        NSString *imuId = im[@"id"] ?: @"imu";
        NSString *nm = im[@"name"] ?: imuId;
        NSString *sub = im[@"subtitle"] ?: @"";
        BOOL en = [im[@"enabled"] boolValue];
        BOOL editablePort = [im[@"editablePort"] boolValue];
        [_imuRowIds addObject:imuId];
        if (!editablePort) {
            UIView *row = [self buildSwitchCardWithTitle:nm
                                                subtitle:sub
                                                 initial:en
                                                  action:@selector(onImuSourceSwitchChanged:)
                                                     tag:static_cast<NSInteger>(i)
                                               outSwitch:nil];
            [_imusStack addArrangedSubview:row];
        } else {
            UIView *card = [[UIView alloc] init];
            card.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
            card.layer.cornerRadius = 10.0;

            UIButton *editBtn = [UIButton buttonWithType:UIButtonTypeSystem];
            editBtn.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
            editBtn.titleLabel.numberOfLines = 2;
            editBtn.titleLabel.font = [UIFont systemFontOfSize:12.5 weight:UIFontWeightMedium];
            BOOL isLive = [sub hasPrefix:@"LIVE"] || [sub hasPrefix:@"GYRO-SYNCED"];
            [editBtn setTitleColor:(isLive ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
            [editBtn setTitle:[NSString stringWithFormat:@"%@\n%@", nm, sub] forState:UIControlStateNormal];
            editBtn.tag = static_cast<NSInteger>(i);
            editBtn.translatesAutoresizingMaskIntoConstraints = NO;
            [editBtn addTarget:self action:@selector(onEditImuPort:) forControlEvents:UIControlEventTouchUpInside];

            UISwitch *sw = [[UISwitch alloc] init];
            sw.on = en;
            sw.onTintColor = [AppleGlassTheme goldPrimary];
            sw.tag = static_cast<NSInteger>(i);
            sw.translatesAutoresizingMaskIntoConstraints = NO;
            [sw addTarget:self action:@selector(onImuSourceSwitchChanged:) forControlEvents:UIControlEventValueChanged];

            [card addSubview:editBtn];
            [card addSubview:sw];
            [NSLayoutConstraint activateConstraints:@[
                [card.heightAnchor constraintEqualToConstant:58.0],
                [editBtn.leadingAnchor constraintEqualToAnchor:card.leadingAnchor constant:14.0],
                [editBtn.centerYAnchor constraintEqualToAnchor:card.centerYAnchor],
                [editBtn.trailingAnchor constraintLessThanOrEqualToAnchor:sw.leadingAnchor constant:-10.0],
                [sw.trailingAnchor constraintEqualToAnchor:card.trailingAnchor constant:-14.0],
                [sw.centerYAnchor constraintEqualToAnchor:card.centerYAnchor]
            ]];
            [_imusStack addArrangedSubview:card];
        }
    }

    // 4. Rebuild Multi-RTK / GPS Source rows (Built-in iOS GPS + uINS-3 + IMX-5 + Custom Ethernet UDP/TCP!)
    for (UIView *v in [_gnssStack.arrangedSubviews copy]) {
        [_gnssStack removeArrangedSubview:v];
        [v removeFromSuperview];
    }
    [_gnssRowIds removeAllObjects];
    NSArray<NSDictionary<NSString *, id> *> *gnssList = [_bridge allGnssRtkSourcesWithState];
    _lastGnssCount = gnssList.count;
    for (NSUInteger i = 0; i < gnssList.count; ++i) {
        NSDictionary *g = gnssList[i];
        NSString *gid = g[@"id"] ?: @"rtk";
        NSString *nm = g[@"name"] ?: gid;
        NSString *sub = g[@"subtitle"] ?: @"";
        BOOL en = [g[@"enabled"] boolValue];
        BOOL isBuiltIn = [g[@"isBuiltIn"] boolValue];
        [_gnssRowIds addObject:gid];

        if (isBuiltIn) {
            UIView *row = [self buildSwitchCardWithTitle:nm
                                                subtitle:sub
                                                 initial:en
                                                  action:@selector(onGnssSourceSwitchChanged:)
                                                     tag:static_cast<NSInteger>(i)
                                               outSwitch:nil];
            [_gnssStack addArrangedSubview:row];
        } else {
            UIView *card = [[UIView alloc] init];
            card.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.06];
            card.layer.cornerRadius = 10.0;

            UIButton *editBtn = [UIButton buttonWithType:UIButtonTypeSystem];
            editBtn.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
            editBtn.titleLabel.numberOfLines = 2;
            editBtn.titleLabel.font = [UIFont systemFontOfSize:12.5 weight:UIFontWeightMedium];
            BOOL isLive = [sub hasPrefix:@"LIVE"] || [sub hasPrefix:@"IMU LIVE"];
            [editBtn setTitleColor:(isLive ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
            [editBtn setTitle:[NSString stringWithFormat:@"%@\n%@", nm, sub] forState:UIControlStateNormal];
            editBtn.tag = static_cast<NSInteger>(i);
            editBtn.translatesAutoresizingMaskIntoConstraints = NO;
            [editBtn addTarget:self action:@selector(onEditGnssSource:) forControlEvents:UIControlEventTouchUpInside];

            UISwitch *sw = [[UISwitch alloc] init];
            sw.on = en;
            sw.onTintColor = [AppleGlassTheme goldPrimary];
            sw.tag = static_cast<NSInteger>(i);
            sw.translatesAutoresizingMaskIntoConstraints = NO;
            [sw addTarget:self action:@selector(onGnssSourceSwitchChanged:) forControlEvents:UIControlEventValueChanged];

            [card addSubview:editBtn];
            [card addSubview:sw];
            [NSLayoutConstraint activateConstraints:@[
                [card.heightAnchor constraintEqualToConstant:58.0],
                [editBtn.leadingAnchor constraintEqualToAnchor:card.leadingAnchor constant:14.0],
                [editBtn.centerYAnchor constraintEqualToAnchor:card.centerYAnchor],
                [editBtn.trailingAnchor constraintLessThanOrEqualToAnchor:sw.leadingAnchor constant:-10.0],
                [sw.trailingAnchor constraintEqualToAnchor:card.trailingAnchor constant:-14.0],
                [sw.centerYAnchor constraintEqualToAnchor:card.centerYAnchor]
            ]];
            [_gnssStack addArrangedSubview:card];
        }
    }
}

- (void)refreshUi {
    _lidarSwitch.on = _bridge.lidarEnabled;
    _depthSwitch.on = _bridge.depthEnabled;
    _imuSwitch.on = _bridge.imuEnabled;
    _rtkSwitch.on = _bridge.gnssRtkEnabled;
    _primaryGeomSeg.selectedSegmentIndex = _bridge.primaryGeometryMode;
    _envModeSeg.selectedSegmentIndex = [_bridge airyEnvironmentMode];
    _airyModeLabel.text = [_bridge liveAiryModeSummary];
    [_universalProfileBtn setTitle:[NSString stringWithFormat:@"Host: %@ ▾", [_bridge activeHostPlatformName]]
                          forState:UIControlStateNormal];

    NSDictionary *l1 = [_bridge lidar1ConfigWithStatus];
    uint64_t l1Pkts = [l1[@"packets"] unsignedLongLongValue];
    NSString *l1Sub = _bridge.lidarEnabled
        ? (l1Pkts > 0
            ? [NSString stringWithFormat:@"LIVE (%llu pkts · %@) · Tap to detect/edit", (unsigned long long)l1Pkts, l1[@"detectedModel"]]
            : [NSString stringWithFormat:@"%@ (%@) · Waiting — Tap to Auto-Detect or Edit", l1[@"transport"], l1[@"model"]])
        : [NSString stringWithFormat:@"OFF (%@ · %@) · Tap to Auto-Detect or Edit", l1[@"transport"], l1[@"model"]];
    [_primaryLidarEditBtn setTitleColor:(l1Pkts > 0 ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
    [_primaryLidarEditBtn setTitle:[NSString stringWithFormat:@"LiDAR 1 · %@:%u/%u\n%@",
                                    l1[@"ip"], [l1[@"msopPort"] unsignedShortValue], [l1[@"difopPort"] unsignedShortValue], l1Sub]
                          forState:UIControlStateNormal];

    _summaryLabel.text = [NSString stringWithFormat:@"Active: %@\nSLAM Driver: %@",
                          [_bridge sensorConfigSummary], [_bridge activePrimaryLidarLabel]];
    _inventoryLabel.text = [_bridge detectedSensorsInventorySummary];

    NSArray *cams = [_bridge allCameraDevicesWithState];
    NSArray *lids = [_bridge extraLidarConfigsWithStatus];
    NSArray *imus = [_bridge allImuSourcesWithState];
    NSArray *gnssList = [_bridge allGnssRtkSourcesWithState];
    if (cams.count != _lastCameraCount || lids.count != _lastExtraLidarCount ||
        imus.count != _lastImuCount || gnssList.count != _lastGnssCount) {
        [self rebuildDynamicSensorRows];
    } else {
        // Update live FPS / Sync / IMU labels in place without disturbing active switches
        for (NSUInteger i = 0; i < lids.count && i < _extraLidarsStack.arrangedSubviews.count; ++i) {
            NSDictionary *cfg = lids[i];
            NSString *dispName = cfg[@"displayName"] ?: (cfg[@"id"] ?: @"LiDAR");
            NSString *ip = cfg[@"ip"] ?: @"192.168.1.201";
            uint16_t mp = [cfg[@"msopPort"] unsignedShortValue];
            uint16_t dp = [cfg[@"difopPort"] unsignedShortValue];
            NSString *tr = cfg[@"transport"] ?: @"Ethernet";
            NSString *mdl = cfg[@"model"] ?: @"Auto";
            BOOL locked = [cfg[@"locked"] boolValue];
            BOOL promoted = [cfg[@"promoted"] boolValue];
            double rmseMm = [cfg[@"rmseMm"] doubleValue];
            uint64_t frms = [cfg[@"frames"] unsignedLongLongValue];
            NSString *syncTxt = promoted
                ? [NSString stringWithFormat:@"ACTIVE PRIMARY (%@ · %llu frms)", mdl, (unsigned long long)frms]
                : (locked
                    ? [NSString stringWithFormat:@"SYNCED (RMSE %.1fmm · %llu frms)", rmseMm, (unsigned long long)frms]
                    : (frms > 0
                        ? [NSString stringWithFormat:@"ALIGNING (%llu frms)", (unsigned long long)frms]
                        : [NSString stringWithFormat:@"%@ (%@) · Tap to Auto-Detect or Edit", tr, mdl]));
            for (UIView *sub in _extraLidarsStack.arrangedSubviews[i].subviews) {
                if ([sub isKindOfClass:[UIButton class]]) {
                    UIButton *b = (UIButton *)sub;
                    [b setTitleColor:((promoted || locked) ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
                    [b setTitle:[NSString stringWithFormat:@"%@ · %@:%u/%u\n%@", dispName, ip, mp, dp, syncTxt]
                       forState:UIControlStateNormal];
                    break;
                }
            }
        }
        for (NSUInteger i = 0; i < cams.count && i < _camerasStack.arrangedSubviews.count; ++i) {
            NSDictionary *c = cams[i];
            BOOL isExt = [c[@"isExternal"] boolValue];
            double fps = [c[@"fps"] doubleValue];
            UILabel *subLbl = (UILabel *)[_camerasStack.arrangedSubviews[i] viewWithTag:9001];
            if (subLbl) {
                subLbl.text = isExt
                    ? (fps >= 0.5 ? [NSString stringWithFormat:@"External USB · %.1f FPS LIVE", fps] : @"External USB Camera (Toggle ON)")
                    : (fps >= 0.5 ? [NSString stringWithFormat:@"Internal Camera · %.1f FPS LIVE", fps] : @"Internal Device Camera");
            }
        }
        for (NSUInteger i = 0; i < imus.count && i < _imusStack.arrangedSubviews.count; ++i) {
            NSDictionary *im = imus[i];
            NSString *nm = im[@"name"] ?: @"IMU";
            NSString *sub = im[@"subtitle"] ?: @"";
            BOOL editablePort = [im[@"editablePort"] boolValue];
            UIView *card = _imusStack.arrangedSubviews[i];
            if (!editablePort) {
                UILabel *subLbl = (UILabel *)[card viewWithTag:9001];
                if (subLbl) subLbl.text = sub;
            } else {
                for (UIView *sv in card.subviews) {
                    if ([sv isKindOfClass:[UIButton class]]) {
                        UIButton *b = (UIButton *)sv;
                        BOOL isLive = [sub hasPrefix:@"LIVE"] || [sub hasPrefix:@"GYRO-SYNCED"];
                        [b setTitleColor:(isLive ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
                        [b setTitle:[NSString stringWithFormat:@"%@\n%@", nm, sub] forState:UIControlStateNormal];
                        break;
                    }
                }
            }
        }
        for (NSUInteger i = 0; i < gnssList.count && i < _gnssStack.arrangedSubviews.count; ++i) {
            NSDictionary *g = gnssList[i];
            NSString *nm = g[@"name"] ?: @"RTK";
            NSString *sub = g[@"subtitle"] ?: @"";
            BOOL isBuiltIn = [g[@"isBuiltIn"] boolValue];
            UIView *card = _gnssStack.arrangedSubviews[i];
            if (isBuiltIn) {
                UILabel *subLbl = (UILabel *)[card viewWithTag:9001];
                if (subLbl) subLbl.text = sub;
            } else {
                for (UIView *subView in card.subviews) {
                    if ([subView isKindOfClass:[UIButton class]]) {
                        UIButton *b = (UIButton *)subView;
                        BOOL isLive = [sub hasPrefix:@"LIVE"] || [sub hasPrefix:@"IMU LIVE"];
                        [b setTitleColor:(isLive ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
                        [b setTitle:[NSString stringWithFormat:@"%@\n%@", nm, sub] forState:UIControlStateNormal];
                        break;
                    }
                }
            }
        }
    }
}

- (void)onPickUniversalProfile {
    NSArray<NSDictionary<NSString *, id> *> *hosts = [_bridge availableHostPlatforms];
    NSString *curId = [_bridge activeHostPlatformId];
    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Host Device Running SLAM"
                                                                   message:@"Select the host platform running AV Scan. Its default internal sensors will auto-enable below:"
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.sourceView = _universalProfileBtn;
    __weak AVSensorControlSheetViewController *weakSelf = self;
    for (NSDictionary *h in hosts) {
        NSString *hid = h[@"id"];
        NSString *name = h[@"name"];
        BOOL isCur = [hid isEqualToString:curId];
        [sheet addAction:[UIAlertAction actionWithTitle:(isCur ? [NSString stringWithFormat:@"✓ %@", name] : name)
                                                  style:UIAlertActionStyleDefault
                                                handler:^(UIAlertAction *a) {
            (void)a;
            AVSensorControlSheetViewController *s = weakSelf;
            if (!s) return;
            [s->_bridge setHostPlatformWithId:hid];
            [s rebuildDynamicSensorRows];
            [s refreshUi];
        }]];
    }
    [sheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)onEditPrimaryLidar {
    NSDictionary *l1 = [_bridge lidar1ConfigWithStatus];
    NSString *curTransport = l1[@"transport"] ?: @"Ethernet";
    NSString *curModel = l1[@"model"] ?: @"Auto";
    NSString *nextTransport = [curTransport isEqualToString:@"Ethernet"] ? @"USB" : @"Ethernet";
    NSArray<NSString *> *models = @[@"Auto", @"RoboSense Airy", @"Livox Mid-360", @"Ouster OS0/OS1", @"Hesai XT/JT", @"Generic LiDAR"];
    NSUInteger mIdx = [models indexOfObject:curModel];
    NSString *nextModel = models[(mIdx == NSNotFound) ? 0 : ((mIdx + 1) % models.count)];

    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Configure LiDAR 1"
                                                                   message:[NSString stringWithFormat:@"Transport: %@ · Model: %@\nTap Auto-Detect to probe connected hardware, or enter manual IP & ports (default 6699 / 7788 / 6688).", curTransport, curModel]
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Sensor IP (e.g. 192.168.1.200)";
        tf.text = l1[@"ip"];
        tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Data / MSOP Port (6699)";
        tf.text = [NSString stringWithFormat:@"%u", [l1[@"msopPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Info / DIFOP Port (7788)";
        tf.text = [NSString stringWithFormat:@"%u", [l1[@"difopPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"IMU Port (6688)";
        tf.text = [NSString stringWithFormat:@"%u", [l1[@"imuPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    __weak AVSensorControlSheetViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Auto-Detect Connected LiDAR" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        NSString *res = [s->_bridge autoDetectLidarSlot:@"lidar_1" transport:curTransport];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
        s->_summaryLabel.text = res;
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Save Network & Ports" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        NSString *ip = [alert.textFields[0].text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
        uint16_t mp = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[1].text integerValue], 1024, 65535));
        uint16_t dp = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[2].text integerValue], 1024, 65535));
        uint16_t ipPort = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[3].text integerValue], 1024, 65535));
        [s->_bridge updatePrimaryLidarIp:ip msopPort:mp difopPort:dp imuPort:ipPort transport:curTransport model:curModel];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Switch Transport → %@", nextTransport] style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updatePrimaryLidarIp:l1[@"ip"] msopPort:[l1[@"msopPort"] unsignedShortValue] difopPort:[l1[@"difopPort"] unsignedShortValue] imuPort:[l1[@"imuPort"] unsignedShortValue] transport:nextTransport model:curModel];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Model: %@ → %@", curModel, nextModel] style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updatePrimaryLidarIp:l1[@"ip"] msopPort:[l1[@"msopPort"] unsignedShortValue] difopPort:[l1[@"difopPort"] unsignedShortValue] imuPort:[l1[@"imuPort"] unsignedShortValue] transport:curTransport model:nextModel];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onEditImuPort:(UIButton *)btn {
    NSUInteger idx = static_cast<NSUInteger>(btn.tag);
    NSArray *imus = [_bridge allImuSourcesWithState];
    if (idx >= imus.count) return;
    NSDictionary *im = imus[idx];
    NSString *imuId = im[@"id"] ?: @"";
    NSString *nm = im[@"name"] ?: @"IMU";
    uint16_t curPort = [im[@"imuPort"] unsignedShortValue];

    UIAlertController *alert = [UIAlertController alertControllerWithTitle:[NSString stringWithFormat:@"Configure %@", nm]
                                                                   message:@"Set UDP port for this IMU (e.g. 6688 for LiDAR 1, 6689 or 6688 for LiDAR 2, 7790/7791 for Inertial Sense):"
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"UDP IMU Port (e.g. 6688 or 6689)";
        tf.text = [NSString stringWithFormat:@"%u", curPort];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    __weak AVSensorControlSheetViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Save IMU Port" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        uint16_t p = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[0].text integerValue], 1024, 65535));
        [s->_bridge updateImuPortForId:imuId port:p];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onAddStandaloneImu {
    [_bridge addStandaloneImuSource];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
}

- (void)onImuSourceSwitchChanged:(UISwitch *)sw {
    NSUInteger idx = static_cast<NSUInteger>(sw.tag);
    if (idx < _imuRowIds.count) {
        [_bridge setImuSourceId:_imuRowIds[idx] enabled:sw.on];
        [self refreshUi];
    }
}

- (void)onGnssSourceSwitchChanged:(UISwitch *)sw {
    NSUInteger idx = static_cast<NSUInteger>(sw.tag);
    if (idx < _gnssRowIds.count) {
        [_bridge setGnssRtkSourceId:_gnssRowIds[idx] enabled:sw.on];
        [self refreshUi];
    }
}

- (void)onAddExtraGnss {
    [_bridge addExtraGnssRtkSource];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
}

- (void)onEditGnssSource:(UIButton *)btn {
    NSUInteger idx = static_cast<NSUInteger>(btn.tag);
    NSArray *list = [_bridge allGnssRtkSourcesWithState];
    if (idx >= list.count) return;
    NSDictionary *cfg = list[idx];
    NSString *nm = cfg[@"name"] ?: @"Ethernet RTK";
    BOOL curEn = [cfg[@"enabled"] boolValue];
    BOOL curImu = [cfg[@"useForImu"] boolValue];
    BOOL curRtk = [cfg[@"useForRtk"] boolValue];

    UIAlertController *alert = [UIAlertController alertControllerWithTitle:[NSString stringWithFormat:@"Configure %@", nm]
                                                                   message:@"iPadOS blocks raw USB-Serial; stream Inertial Sense $PIMU + $GNGGA + $GPHDT over Ethernet UDP (leave IP blank) or TCP on your 192.168.1.x switch."
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"TCP Host IP (leave blank for UDP listener)";
        tf.text = cfg[@"tcpHost"] ?: @"";
        tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"UDP / TCP Port (7790 uINS-3, 7791 IMX-5)";
        tf.text = [NSString stringWithFormat:@"%u", [cfg[@"udpPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Parent Rig (primary, lidar_1, lidar_2)";
        tf.text = cfg[@"parentRig"] ?: @"primary";
    }];

    __weak AVSensorControlSheetViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Save Network & Rig" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        NSString *host = [alert.textFields[0].text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
        uint16_t port = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[1].text integerValue], 1024, 65535));
        NSString *rig = [alert.textFields[2].text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
        if (rig.length == 0) rig = @"primary";
        [s->_bridge updateGnssRtkSourceAtIndex:idx enabled:curEn tcpHost:host udpPort:port parentRig:rig useForImu:curImu useForRtk:curRtk];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:(curImu ? @"Disable IMU Fine-Tune" : @"Enable IMU Fine-Tune")
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updateGnssRtkSourceAtIndex:idx enabled:curEn tcpHost:cfg[@"tcpHost"] udpPort:[cfg[@"udpPort"] unsignedShortValue] parentRig:cfg[@"parentRig"] useForImu:!curImu useForRtk:curRtk];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:(curRtk ? @"Disable RTK Positioning" : @"Enable RTK Positioning")
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updateGnssRtkSourceAtIndex:idx enabled:curEn tcpHost:cfg[@"tcpHost"] udpPort:[cfg[@"udpPort"] unsignedShortValue] parentRig:cfg[@"parentRig"] useForImu:curImu useForRtk:!curRtk];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    if (idx >= 3) {
        [alert addAction:[UIAlertAction actionWithTitle:@"Remove Receiver" style:UIAlertActionStyleDestructive handler:^(UIAlertAction *a) {
            (void)a;
            AVSensorControlSheetViewController *s = weakSelf;
            if (!s) return;
            [s->_bridge removeGnssRtkSourceAtIndex:idx];
            [s rebuildDynamicSensorRows];
            [s refreshUi];
        }]];
    }
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onRefreshHardware {
    [_bridge refreshDetectedHardware];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
}

- (void)onAddExtraLidar {
    [_bridge addExtraLidarConfig];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
}

- (void)onExtraLidarToggle:(UISwitch *)sw {
    NSUInteger idx = static_cast<NSUInteger>(sw.tag);
    NSArray *lids = [_bridge extraLidarConfigsWithStatus];
    if (idx >= lids.count) return;
    NSDictionary *cfg = lids[idx];
    [_bridge updateExtraLidarAtIndex:idx
                             enabled:sw.on
                                  ip:cfg[@"ip"]
                            msopPort:[cfg[@"msopPort"] unsignedShortValue]
                           difopPort:[cfg[@"difopPort"] unsignedShortValue]
                           autoCalib:[cfg[@"autoCalib"] boolValue]];
    [self refreshUi];
}

- (void)onEditExtraLidar:(UIButton *)btn {
    NSUInteger idx = static_cast<NSUInteger>(btn.tag);
    NSArray *lids = [_bridge extraLidarConfigsWithStatus];
    if (idx >= lids.count) return;
    NSDictionary *cfg = lids[idx];
    NSString *lidId = cfg[@"id"] ?: @"lidar";
    NSString *dispName = cfg[@"displayName"] ?: lidId;
    NSString *curTransport = cfg[@"transport"] ?: @"Ethernet";
    NSString *curModel = cfg[@"model"] ?: @"Auto";
    NSString *nextTransport = [curTransport isEqualToString:@"Ethernet"] ? @"USB" : @"Ethernet";
    NSArray<NSString *> *models = @[@"Auto", @"RoboSense Airy", @"Livox Mid-360", @"Ouster OS0/OS1", @"Hesai XT/JT", @"Generic LiDAR"];
    NSUInteger mIdx = [models indexOfObject:curModel];
    NSString *nextModel = models[(mIdx == NSNotFound) ? 0 : ((mIdx + 1) % models.count)];

    UIAlertController *alert = [UIAlertController alertControllerWithTitle:[NSString stringWithFormat:@"Configure %@", dispName]
                                                                   message:[NSString stringWithFormat:@"Transport: %@ · Model: %@\nDefaults for LiDAR 2: IP 192.168.1.201 · MSOP 6700 · DIFOP 7789 · IMU 6689 (or 6688).", curTransport, curModel]
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Sensor IP (e.g. 192.168.1.201)";
        tf.text = cfg[@"ip"];
        tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Data / MSOP Port (6700)";
        tf.text = [NSString stringWithFormat:@"%u", [cfg[@"msopPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Info / DIFOP Port (7789)";
        tf.text = [NSString stringWithFormat:@"%u", [cfg[@"difopPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"IMU Port (6689 or 6688)";
        tf.text = [NSString stringWithFormat:@"%u", [cfg[@"imuPort"] unsignedShortValue]];
        tf.keyboardType = UIKeyboardTypeNumberPad;
    }];
    __weak AVSensorControlSheetViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Auto-Detect Connected LiDAR" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        NSString *res = [s->_bridge autoDetectLidarSlot:lidId transport:curTransport];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
        s->_summaryLabel.text = res;
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Save Network & Ports" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        NSString *ip = [alert.textFields[0].text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
        uint16_t mp = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[1].text integerValue], 1024, 65535));
        uint16_t dp = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[2].text integerValue], 1024, 65535));
        uint16_t imup = static_cast<uint16_t>(std::clamp<NSInteger>([alert.textFields[3].text integerValue], 1024, 65535));
        [s->_bridge updateExtraLidarAtIndex:idx enabled:[cfg[@"enabled"] boolValue] ip:ip msopPort:mp difopPort:dp imuPort:imup transport:curTransport model:curModel autoCalib:YES];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Switch Transport → %@", nextTransport] style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updateExtraLidarAtIndex:idx enabled:[cfg[@"enabled"] boolValue] ip:cfg[@"ip"] msopPort:[cfg[@"msopPort"] unsignedShortValue] difopPort:[cfg[@"difopPort"] unsignedShortValue] imuPort:[cfg[@"imuPort"] unsignedShortValue] transport:nextTransport model:curModel autoCalib:YES];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Model: %@ → %@", curModel, nextModel] style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updateExtraLidarAtIndex:idx enabled:[cfg[@"enabled"] boolValue] ip:cfg[@"ip"] msopPort:[cfg[@"msopPort"] unsignedShortValue] difopPort:[cfg[@"difopPort"] unsignedShortValue] imuPort:[cfg[@"imuPort"] unsignedShortValue] transport:curTransport model:nextModel autoCalib:YES];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Re-Run GICP Auto-Align" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge resetLidarAutoCalibrationForId:lidId];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Remove LiDAR" style:UIAlertActionStyleDestructive handler:^(UIAlertAction *a) {
        (void)a;
        AVSensorControlSheetViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge removeExtraLidarAtIndex:idx];
        [s rebuildDynamicSensorRows];
        [s refreshUi];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onCameraSwitchChanged:(UISwitch *)sw {
    NSUInteger idx = static_cast<NSUInteger>(sw.tag);
    if (idx < _cameraRowNames.count) {
        [_bridge setCameraNamed:_cameraRowNames[idx] enabled:sw.on];
        [self refreshUi];
    }
}

- (void)onEnvModeChanged {
    NSString *status = [_bridge applyAiryEnvironmentMode:_envModeSeg.selectedSegmentIndex];
    _airyModeLabel.text = status;
}

- (void)onPrimaryGeomChanged {
    _bridge.primaryGeometryMode = _primaryGeomSeg.selectedSegmentIndex;
    [self refreshUi];
}

- (void)onToggleChanged {
    _bridge.lidarEnabled = _lidarSwitch.on;
    _bridge.depthEnabled = _depthSwitch.on;
    _bridge.imuEnabled = _imuSwitch.on;
    _bridge.gnssRtkEnabled = _rtkSwitch.on;
    [self refreshUi];
}

- (void)onOptimizeAll {
    NSString *msg = [_bridge optimizeSensorsPreserveDisabled:NO];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
    _summaryLabel.text = msg;
}

- (void)onOptimizeRemaining {
    NSString *msg = [_bridge optimizeSensorsPreserveDisabled:YES];
    [self rebuildDynamicSensorRows];
    [self refreshUi];
    _summaryLabel.text = msg;
}

- (void)onDoneTapped {
    [self dismissViewControllerAnimated:YES completion:nil];
}
@end

// Native iPad/iOS Survey Control Points (GCPs) Sheet (Full Windows/Linux Parity)
@interface AVControlPointsViewController : UIViewController
- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge;
@end

@implementation AVControlPointsViewController {
    AVScanCoreBridge *_bridge;
    UILabel *_statusLabel;
    UIStackView *_listStack;
}

- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge {
    self = [super init];
    if (self) _bridge = bridge;
    return self;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.title = @"Survey Control Points (GCPs)";
    self.view.backgroundColor = [UIColor colorWithRed:14.0/255.0 green:16.0/255.0 blue:22.0/255.0 alpha:1.0];
    self.navigationItem.rightBarButtonItem =
        [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemDone target:self action:@selector(onDone)];

    UIScrollView *scroll = [[UIScrollView alloc] initWithFrame:self.view.bounds];
    scroll.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [self.view addSubview:scroll];

    UIStackView *stack = [[UIStackView alloc] init];
    stack.axis = UILayoutConstraintAxisVertical;
    stack.spacing = 12.0;
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    [scroll addSubview:stack];
    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.topAnchor constant:16.0],
        [stack.leadingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.leadingAnchor constant:18.0],
        [stack.trailingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.trailingAnchor constant:-18.0],
        [stack.bottomAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.bottomAnchor constant:-24.0]
    ]];

    _statusLabel = [[UILabel alloc] init];
    _statusLabel.textColor = [AppleGlassTheme goldBright];
    _statusLabel.font = [UIFont monospacedSystemFontOfSize:12.0 weight:UIFontWeightMedium];
    _statusLabel.numberOfLines = 3;
    _statusLabel.text = @"Auto-detect retro-reflective / checkerboard targets or add manual GCPs for 6-DOF Civil alignment.";
    [stack addArrangedSubview:_statusLabel];

    UIStackView *btnRow = [[UIStackView alloc] init];
    btnRow.axis = UILayoutConstraintAxisHorizontal;
    btnRow.distribution = UIStackViewDistributionFillEqually;
    btnRow.spacing = 8.0;

    UIButton *detBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Auto-Detect" baseColor:[AppleGlassTheme statusOk] cornerRadius:10.0];
    [detBtn addTarget:self action:@selector(onAutoDetect) forControlEvents:UIControlEventTouchUpInside];
    [detBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;

    UIButton *addBtn = [AppleGlassTheme createGlassButtonWithTitle:@"+ Add GCP" baseColor:[AppleGlassTheme goldPrimary] cornerRadius:10.0];
    [addBtn addTarget:self action:@selector(onAddManual) forControlEvents:UIControlEventTouchUpInside];
    [addBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;

    [btnRow addArrangedSubview:detBtn];
    [btnRow addArrangedSubview:addBtn];
    [stack addArrangedSubview:btnRow];

    UIStackView *btnRow2 = [[UIStackView alloc] init];
    btnRow2.axis = UILayoutConstraintAxisHorizontal;
    btnRow2.distribution = UIStackViewDistributionFillEqually;
    btnRow2.spacing = 8.0;

    UIButton *alignBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Align Civil (6-DOF)" baseColor:[UIColor colorWithRed:0.18 green:0.36 blue:0.68 alpha:1.0] cornerRadius:10.0];
    [alignBtn addTarget:self action:@selector(onAlignCivil) forControlEvents:UIControlEventTouchUpInside];
    [alignBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;

    UIButton *saveBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Save CSV" baseColor:[UIColor colorWithWhite:0.25 alpha:1.0] cornerRadius:10.0];
    [saveBtn addTarget:self action:@selector(onSaveCsv) forControlEvents:UIControlEventTouchUpInside];
    [saveBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;

    [btnRow2 addArrangedSubview:alignBtn];
    [btnRow2 addArrangedSubview:saveBtn];
    [stack addArrangedSubview:btnRow2];

    _listStack = [[UIStackView alloc] init];
    _listStack.axis = UILayoutConstraintAxisVertical;
    _listStack.spacing = 8.0;
    [stack addArrangedSubview:_listStack];

    [self reloadList];
}

- (void)reloadList {
    for (UIView *v in [_listStack.arrangedSubviews copy]) {
        [_listStack removeArrangedSubview:v];
        [v removeFromSuperview];
    }
    NSArray<NSDictionary<NSString *, id> *> *cps = [_bridge controlPoints];
    if (cps.count == 0) {
        UILabel *empty = [[UILabel alloc] init];
        empty.text = @"No control points yet. Tap Auto-Detect after scanning or + Add GCP.";
        empty.textColor = [UIColor colorWithWhite:0.65 alpha:1.0];
        empty.font = [UIFont systemFontOfSize:13.0];
        empty.numberOfLines = 2;
        [_listStack addArrangedSubview:empty];
        return;
    }
    for (NSUInteger i = 0; i < cps.count; ++i) {
        NSDictionary *cp = cps[i];
        BOOL hasCiv = [cp[@"hasCivil"] boolValue];
        BOOL ver = [cp[@"verified"] boolValue];
        NSString *civTxt = hasCiv
            ? [NSString stringWithFormat:@"Civil (%.3f, %.3f, %.3f)",
               [cp[@"east"] doubleValue], [cp[@"north"] doubleValue], [cp[@"elev"] doubleValue]]
            : @"No Civil Coords (Tie-Point Only)";
        UIButton *card = [UIButton buttonWithType:UIButtonTypeSystem];
        card.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.07];
        card.layer.cornerRadius = 10.0;
        card.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
        card.contentEdgeInsets = UIEdgeInsetsMake(10, 12, 10, 12);
        card.titleLabel.numberOfLines = 3;
        card.titleLabel.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightMedium];
        [card setTitleColor:(ver ? [AppleGlassTheme statusOk] : [UIColor whiteColor]) forState:UIControlStateNormal];
        [card setTitle:[NSString stringWithFormat:@"%@ %@ [%@]\nScan: (%.3f, %.3f, %.3f) · Err: %.1fmm\n%@",
                        ver ? @"✓" : @"○", cp[@"id"], cp[@"source"],
                        [cp[@"x"] doubleValue], [cp[@"y"] doubleValue], [cp[@"z"] doubleValue],
                        [cp[@"residualMm"] doubleValue], civTxt]
              forState:UIControlStateNormal];
        card.tag = static_cast<NSInteger>(i);
        [card addTarget:self action:@selector(onEditCp:) forControlEvents:UIControlEventTouchUpInside];
        [_listStack addArrangedSubview:card];
    }
}

- (void)onAutoDetect {
    NSUInteger n = [_bridge autoDetectControlPoints];
    _statusLabel.text = [NSString stringWithFormat:@"Auto-detected %lu new survey target(s).", (unsigned long)n];
    [self reloadList];
}

- (void)onAddManual {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Add Control Point"
                                                                   message:@"Enter ID and Civil coordinates (East, North, Elev):"
                                                            preferredStyle:UIAlertControllerStyleAlert];
    auto st = [_bridge currentSlamState];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"Unique ID (e.g. CP-01)"; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"East / X (m)"; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"North / Y (m)"; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"Elevation / Z (m)"; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    __weak AVControlPointsViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Add" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVControlPointsViewController *s = weakSelf;
        if (!s) return;
        NSString *uid = alert.textFields[0].text;
        BOOL hasCiv = (alert.textFields[1].text.length > 0 && alert.textFields[2].text.length > 0);
        [s->_bridge addManualControlPointWithId:uid
                                              x:st.T_world_body.t.x y:st.T_world_body.t.y z:st.T_world_body.t.z
                                       hasCivil:hasCiv
                                           east:[alert.textFields[1].text doubleValue]
                                          north:[alert.textFields[2].text doubleValue]
                                           elev:[alert.textFields[3].text doubleValue]];
        [s reloadList];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onEditCp:(UIButton *)btn {
    NSUInteger idx = static_cast<NSUInteger>(btn.tag);
    NSArray *cps = [_bridge controlPoints];
    if (idx >= cps.count) return;
    NSDictionary *cp = cps[idx];
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:[NSString stringWithFormat:@"Edit %@", cp[@"id"]]
                                                                   message:@"Update Unique ID & Civil Coordinates (E, N, Z):"
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.text = cp[@"id"]; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"East (m)"; tf.text = [NSString stringWithFormat:@"%.4f", [cp[@"east"] doubleValue]]; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"North (m)"; tf.text = [NSString stringWithFormat:@"%.4f", [cp[@"north"] doubleValue]]; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) { tf.placeholder = @"Elev (m)"; tf.text = [NSString stringWithFormat:@"%.4f", [cp[@"elev"] doubleValue]]; tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation; }];
    __weak AVControlPointsViewController *weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Save & Verify" style:UIAlertActionStyleDefault handler:^(UIAlertAction *a) {
        (void)a;
        AVControlPointsViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge updateControlPointAtIndex:idx
                                     uniqueId:alert.textFields[0].text
                                     verified:YES
                                     hasCivil:(alert.textFields[1].text.length > 0)
                                         east:[alert.textFields[1].text doubleValue]
                                        north:[alert.textFields[2].text doubleValue]
                                         elev:[alert.textFields[3].text doubleValue]];
        [s reloadList];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Delete" style:UIAlertActionStyleDestructive handler:^(UIAlertAction *a) {
        (void)a;
        AVControlPointsViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge removeControlPointAtIndex:idx];
        [s reloadList];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onAlignCivil {
    _statusLabel.text = [_bridge alignActiveScanToCivilCoordinates];
    [self reloadList];
}

- (void)onSaveCsv {
    BOOL ok = [_bridge saveControlPoints];
    _statusLabel.text = ok ? @"Saved control_points.csv in active scan folder." : @"Failed to save control_points.csv.";
}

- (void)onDone {
    [self dismissViewControllerAnimated:YES completion:nil];
}
@end

// Native iOS/iPadOS Account, Sign-In (Native Sign in with Apple / Google / Email), Product Key & App Review Compliance Sheet
@interface AVAccountLicenseViewController : UIViewController <ASAuthorizationControllerDelegate, ASAuthorizationControllerPresentationContextProviding>
- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge onUpdated:(void (^)(void))onUpdated;
@end

@implementation AVAccountLicenseViewController {
    AVScanCoreBridge *_bridge;
    void (^_onUpdated)(void);
    UILabel *_planLabel;
    UILabel *_statusLabel;
    UILabel *_msgLabel;
    UITextField *_emailField;
    UITextField *_keyField;
}

- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge onUpdated:(void (^)(void))onUpdated {
    self = [super init];
    if (self) {
        _bridge = bridge;
        _onUpdated = [onUpdated copy];
    }
    return self;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.title = @"AV Scan Account & License";
    self.view.backgroundColor = [UIColor colorWithRed:14.0/255.0 green:16.0/255.0 blue:22.0/255.0 alpha:1.0];
    self.navigationItem.rightBarButtonItem =
        [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemDone
                                                      target:self
                                                      action:@selector(onDone)];

    UIScrollView *scroll = [[UIScrollView alloc] initWithFrame:self.view.bounds];
    scroll.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [self.view addSubview:scroll];

    UIStackView *stack = [[UIStackView alloc] init];
    stack.axis = UILayoutConstraintAxisVertical;
    stack.spacing = 12.0;
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    [scroll addSubview:stack];
    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.topAnchor constant:20.0],
        [stack.leadingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.leadingAnchor constant:20.0],
        [stack.trailingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.trailingAnchor constant:-20.0],
        [stack.bottomAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.bottomAnchor constant:-24.0]
    ]];

    _planLabel = [[UILabel alloc] init];
    _planLabel.textColor = [AppleGlassTheme goldBright];
    _planLabel.font = [UIFont systemFontOfSize:20.0 weight:UIFontWeightBold];
    [stack addArrangedSubview:_planLabel];

    _statusLabel = [[UILabel alloc] init];
    _statusLabel.textColor = [UIColor colorWithWhite:0.82 alpha:1.0];
    _statusLabel.font = [UIFont monospacedSystemFontOfSize:12.0 weight:UIFontWeightRegular];
    _statusLabel.numberOfLines = 4;
    [stack addArrangedSubview:_statusLabel];

    UIStackView *oauthRow = [[UIStackView alloc] init];
    oauthRow.axis = UILayoutConstraintAxisHorizontal;
    oauthRow.distribution = UIStackViewDistributionFillEqually;
    oauthRow.spacing = 10.0;

    UIButton *appleBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Sign in with Apple"
                                                           baseColor:[UIColor colorWithWhite:0.20 alpha:1.0]
                                                        cornerRadius:10.0];
    [appleBtn addTarget:self action:@selector(onSignInApple) forControlEvents:UIControlEventTouchUpInside];
    [appleBtn.heightAnchor constraintEqualToConstant:44.0].active = YES;

    UIButton *googleBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Sign in with Google"
                                                            baseColor:[UIColor colorWithRed:0.18 green:0.36 blue:0.68 alpha:1.0]
                                                         cornerRadius:10.0];
    [googleBtn addTarget:self action:@selector(onSignInGoogle) forControlEvents:UIControlEventTouchUpInside];
    [googleBtn.heightAnchor constraintEqualToConstant:44.0].active = YES;

    [oauthRow addArrangedSubview:appleBtn];
    [oauthRow addArrangedSubview:googleBtn];
    [stack addArrangedSubview:oauthRow];

    _emailField = [[UITextField alloc] init];
    _emailField.placeholder = @"Email (optional for comp key)";
    _emailField.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.08];
    _emailField.textColor = [UIColor whiteColor];
    _emailField.layer.cornerRadius = 8.0;
    _emailField.autocapitalizationType = UITextAutocapitalizationTypeNone;
    _emailField.keyboardType = UIKeyboardTypeEmailAddress;
    _emailField.leftView = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 10, 10)];
    _emailField.leftViewMode = UITextFieldViewModeAlways;
    [_emailField.heightAnchor constraintEqualToConstant:42.0].active = YES;
    [stack addArrangedSubview:_emailField];

    _keyField = [[UITextField alloc] init];
    _keyField.placeholder = @"Product Key (AVSC-...) or Partner Comp (AVCOMP-...)";
    _keyField.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.08];
    _keyField.textColor = [UIColor whiteColor];
    _keyField.layer.cornerRadius = 8.0;
    _keyField.autocapitalizationType = UITextAutocapitalizationTypeAllCharacters;
    _keyField.leftView = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 10, 10)];
    _keyField.leftViewMode = UITextFieldViewModeAlways;
    [_keyField.heightAnchor constraintEqualToConstant:42.0].active = YES;
    [stack addArrangedSubview:_keyField];

    UIButton *actBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Activate Product Key / Comp Grant"
                                                         baseColor:[AppleGlassTheme statusOk]
                                                      cornerRadius:10.0];
    [actBtn addTarget:self action:@selector(onActivateKey) forControlEvents:UIControlEventTouchUpInside];
    [actBtn.heightAnchor constraintEqualToConstant:46.0].active = YES;
    [stack addArrangedSubview:actBtn];

    UIButton *signOutBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Sign Out (Revert to Free)"
                                                             baseColor:[UIColor colorWithWhite:0.24 alpha:1.0]
                                                          cornerRadius:10.0];
    [signOutBtn addTarget:self action:@selector(onSignOut) forControlEvents:UIControlEventTouchUpInside];
    [signOutBtn.heightAnchor constraintEqualToConstant:40.0].active = YES;
    [stack addArrangedSubview:signOutBtn];

    _msgLabel = [[UILabel alloc] init];
    _msgLabel.textColor = [AppleGlassTheme statusOk];
    _msgLabel.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightMedium];
    _msgLabel.numberOfLines = 4;
    [stack addArrangedSubview:_msgLabel];

    UILabel *policyLbl = [[UILabel alloc] init];
    policyLbl.text = @"Free ($0): All built-in iPad/iPhone sensors · Paid: External Airy / 336L / RTK\n1 active host at a time · 24h offline lease · 3 devices/mo (+1 per extra scanAR; scanHUB exempt)";
    policyLbl.textColor = [UIColor colorWithWhite:0.60 alpha:1.0];
    policyLbl.font = [UIFont systemFontOfSize:11.5 weight:UIFontWeightRegular];
    policyLbl.numberOfLines = 3;
    [stack addArrangedSubview:policyLbl];

    // App Store Review Compliance Row: Privacy Policy, Support, Diagnostics & Account Deletion
    UIStackView *legalRow = [[UIStackView alloc] init];
    legalRow.axis = UILayoutConstraintAxisHorizontal;
    legalRow.distribution = UIStackViewDistributionFillEqually;
    legalRow.spacing = 8.0;

    UIButton *privBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Privacy Policy"
                                                          baseColor:[UIColor colorWithWhite:0.18 alpha:1.0]
                                                       cornerRadius:8.0];
    [privBtn addTarget:self action:@selector(onOpenPrivacy) forControlEvents:UIControlEventTouchUpInside];
    [privBtn.heightAnchor constraintEqualToConstant:36.0].active = YES;

    UIButton *suppBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Support & Diag"
                                                          baseColor:[UIColor colorWithWhite:0.18 alpha:1.0]
                                                       cornerRadius:8.0];
    [suppBtn addTarget:self action:@selector(onExportDiagnostics) forControlEvents:UIControlEventTouchUpInside];
    [suppBtn.heightAnchor constraintEqualToConstant:36.0].active = YES;

    UIButton *delBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Delete Account"
                                                         baseColor:[UIColor colorWithRed:0.55 green:0.16 blue:0.16 alpha:1.0]
                                                      cornerRadius:8.0];
    [delBtn addTarget:self action:@selector(onDeleteAccount) forControlEvents:UIControlEventTouchUpInside];
    [delBtn.heightAnchor constraintEqualToConstant:36.0].active = YES;

    [legalRow addArrangedSubview:privBtn];
    [legalRow addArrangedSubview:suppBtn];
    [legalRow addArrangedSubview:delBtn];
    [stack addArrangedSubview:legalRow];

    [[NSNotificationCenter defaultCenter] addObserver:self
                                             selector:@selector(onAuthCallbackNotification:)
                                                 name:@"AVScanAuthCallbackNotification"
                                               object:nil];

    [self refreshStatus];
}

- (void)dealloc {
    [[NSNotificationCenter defaultCenter] removeObserver:self];
}

- (void)onAuthCallbackNotification:(NSNotification *)note {
    NSDictionary *params = note.userInfo;
    NSString *key = params[@"key"] ?: @"";
    NSString *email = params[@"email"] ?: _emailField.text;
    NSString *provider = params[@"provider"] ?: @"google";
    NSString *token = params[@"access_token"] ?: @"";
    if (token.length > 0 && email.length == 0) {
        // Decode JWT payload (2nd segment) to display signed-in user email
        NSArray<NSString *> *parts = [token componentsSeparatedByString:@"."];
        if (parts.count >= 2) {
            NSString *b64 = [[parts[1] stringByReplacingOccurrencesOfString:@"-" withString:@"+"]
                             stringByReplacingOccurrencesOfString:@"_" withString:@"/"];
            while (b64.length % 4 != 0) b64 = [b64 stringByAppendingString:@"="];
            NSData *decoded = [[NSData alloc] initWithBase64EncodedString:b64 options:0];
            if (decoded) {
                NSDictionary *jwt = [NSJSONSerialization JSONObjectWithData:decoded options:0 error:nil];
                if ([jwt isKindOfClass:[NSDictionary class]] && [jwt[@"email"] isKindOfClass:[NSString class]]) {
                    email = jwt[@"email"];
                }
            }
        }
    }
    if (email.length > 0) _emailField.text = email;
    if (key.length > 0) {
        _keyField.text = key;
        [self claimKeyWithProvider:provider];
    } else if (token.length > 0) {
        _msgLabel.textColor = [AppleGlassTheme statusOk];
        _msgLabel.text = [NSString stringWithFormat:@"Signed in via %@ (%@). Enter Product Key or Comp Key to unlock external sensors.",
                          provider, email.length > 0 ? email : @"verified"];
        [self refreshStatus];
    }
}

- (void)refreshStatus {
    _planLabel.text = [NSString stringWithFormat:@"Plan: %@", [_bridge licenseBadgeLabel]];
    NSString *notice = [_bridge lastLicenseNotice];
    _statusLabel.text = [NSString stringWithFormat:@"%@\nHost ID: %@%@",
                         [_bridge licenseStatusSummary],
                         [_bridge hostDeviceId],
                         notice.length > 0 ? [NSString stringWithFormat:@"\n%@", notice] : @""];
}

- (void)openPortalWithProvider:(NSString *)provider {
    NSString *urlStr = [NSString stringWithFormat:@"https://fqrwessipldqmijkkkrc.supabase.co/auth/v1/authorize?provider=%@&redirect_to=avscan%%3A%%2F%%2Fauth",
                        provider];
    NSURL *url = [NSURL URLWithString:urlStr];
    if (url) {
        [[UIApplication sharedApplication] openURL:url options:@{} completionHandler:nil];
    }
    _msgLabel.text = [NSString stringWithFormat:@"Opened %@ sign-in — you will return automatically to AV Scan.", provider];
}

- (void)onSignInApple {
    if (@available(iOS 13.0, *)) {
        ASAuthorizationAppleIDProvider *provider = [[ASAuthorizationAppleIDProvider alloc] init];
        ASAuthorizationAppleIDRequest *req = [provider createRequest];
        req.requestedScopes = @[ASAuthorizationScopeFullName, ASAuthorizationScopeEmail];
        ASAuthorizationController *ctrl = [[ASAuthorizationController alloc] initWithAuthorizationRequests:@[req]];
        ctrl.delegate = self;
        ctrl.presentationContextProvider = self;
        [ctrl performRequests];
    } else {
        [self openPortalWithProvider:@"apple"];
    }
}

- (ASPresentationAnchor)presentationAnchorForAuthorizationController:(ASAuthorizationController *)controller {
    (void)controller;
    return self.view.window;
}

- (void)authorizationController:(ASAuthorizationController *)controller
   didCompleteWithAuthorization:(ASAuthorization *)authorization {
    (void)controller;
    if ([authorization.credential isKindOfClass:[ASAuthorizationAppleIDCredential class]]) {
        ASAuthorizationAppleIDCredential *cred = (ASAuthorizationAppleIDCredential *)authorization.credential;
        if (cred.email.length > 0) _emailField.text = cred.email;
        _msgLabel.textColor = [AppleGlassTheme statusOk];
        _msgLabel.text = [NSString stringWithFormat:@"Signed in with Apple (%@). Enter a Product Key or Partner Comp Code if you have one.",
                          cred.email.length > 0 ? cred.email : cred.user];
        if (_keyField.text.length > 0) {
            [self claimKeyWithProvider:@"apple"];
        }
    }
}

- (void)authorizationController:(ASAuthorizationController *)controller didCompleteWithError:(NSError *)error {
    (void)controller;
    _msgLabel.textColor = [AppleGlassTheme goldBright];
    _msgLabel.text = [NSString stringWithFormat:@"Sign in with Apple requires App Store provisioning capability (%@). Use Email + Product Key or AVCOMP Comp Key below.", error.localizedDescription];
}

- (void)onSignInGoogle { [self openPortalWithProvider:@"google"]; }

- (void)claimKeyWithProvider:(NSString *)provider {
    _msgLabel.textColor = [AppleGlassTheme goldBright];
    _msgLabel.text = @"Verifying license...";
    AVAccountLicenseViewController * __weak weakSelf = self;
    [_bridge claimOnlineLicenseKey:_keyField.text email:_emailField.text provider:provider completion:^(BOOL ok, NSString *msg) {
        AVAccountLicenseViewController *s = weakSelf;
        if (!s) return;
        s->_msgLabel.textColor = ok ? [AppleGlassTheme statusOk] : [AppleGlassTheme goldBright];
        s->_msgLabel.text = msg ?: @"";
        [s refreshStatus];
        if (s->_onUpdated) s->_onUpdated();
    }];
}

- (void)onActivateKey {
    [self claimKeyWithProvider:@"product_key"];
}

- (void)onOpenPrivacy {
    NSURL *url = [NSURL URLWithString:@"https://artificialviz.com/privacy"];
    if (url) [[UIApplication sharedApplication] openURL:url options:@{} completionHandler:nil];
}

- (void)onExportDiagnostics {
    NSString *diagPath = [_bridge exportDiagnosticReport];
    if (diagPath && [[NSFileManager defaultManager] fileExistsAtPath:diagPath]) {
        UIActivityViewController *shareVC = [[UIActivityViewController alloc] initWithActivityItems:@[[NSURL fileURLWithPath:diagPath]] applicationActivities:nil];
        shareVC.popoverPresentationController.sourceView = self.view;
        [self presentViewController:shareVC animated:YES completion:nil];
    }
}

- (void)onDeleteAccount {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Delete Account & Sign Out?"
                                                                   message:@"This signs out this device, reverts to AV Scan Free (your local scans are never deleted), and opens the Artificial Vision account deletion page."
                                                            preferredStyle:UIAlertControllerStyleAlert];
    AVAccountLicenseViewController * __weak weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Continue" style:UIAlertActionStyleDestructive handler:^(UIAlertAction *a) {
        (void)a;
        AVAccountLicenseViewController *s = weakSelf;
        if (!s) return;
        [s->_bridge signOutLicense];
        [s refreshStatus];
        if (s->_onUpdated) s->_onUpdated();
        NSURL *url = [NSURL URLWithString:@"https://artificialviz.com"];
        if (url) [[UIApplication sharedApplication] openURL:url options:@{} completionHandler:nil];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onSignOut {
    [_bridge signOutLicense];
    _msgLabel.textColor = [AppleGlassTheme goldBright];
    _msgLabel.text = @"Signed out — reverted to AV Scan Free (built-in sensors).";
    [self refreshStatus];
    if (_onUpdated) _onUpdated();
}

- (void)onDone {
    [self dismissViewControllerAnimated:YES completion:nil];
}
@end

@implementation MainScannerViewController {
    AVScanCoreBridge *_bridge;
    MTKView *_mtkView;
    MetalPointCloudRenderer *_renderer;
    FloorPlanView *_floorPlanView;

    UIVisualEffectView *_hudStatusGlassCard;
    UIVisualEffectView *_hudMetricsGlassCard;
    UIVisualEffectView *_calibPopupCard;
    UILabel *_hudStatusBanner;
    UILabel *_hudMetricsLabel;
    UILabel *_calibPopupLabel;

    UIButton *_startStopBtn;
    UIButton *_saveBtn;
    UIButton *_exportBtn;
    UIButton *_poiPhotoBtn;
    UISegmentedControl *_modeSegmentControl; // [SLAM Mobile | Terrestrial]
    UISegmentedControl *_colorModeControl;
    UIBarButtonItem *_glassOpacityItem;
    UIBarButtonItem *_deviceProfileItem;
    UIBarButtonItem *_sensorsItem;
    UIBarButtonItem *_accountItem;
    UIBarButtonItem *_projectPickerItem;
    UIBarButtonItem *_cslamConnectItem;

    NSTimer *_uiTimer;
    CGPoint _lastPanPt;
    NSInteger _glassOpacityPct; // 0, 12, 25, 50, 80
}

- (BOOL)prefersStatusBarHidden {
    return YES;
}

- (BOOL)prefersHomeIndicatorAutoHidden {
    return YES;
}

- (void)viewDidLayoutSubviews {
    [super viewDidLayoutSubviews];
    _mtkView.frame = self.view.bounds;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.title = @"AV Scan";
    self.edgesForExtendedLayout = UIRectEdgeAll;
    self.extendedLayoutIncludesOpaqueBars = YES;
    self.view.backgroundColor = [UIColor blackColor];
    _glassOpacityPct = 12; // Default 12% matching scanarMini / AppWindow.qml

    [self setupNavigationBarAppearance];

    _bridge = [[AVScanCoreBridge alloc] init];
    [_bridge createOrOpenProjectWithId:@"PROJECT_001" name:@"LEVEL_01"];

    _mtkView = [[MTKView alloc] initWithFrame:self.view.bounds];
    _mtkView.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [self.view addSubview:_mtkView];

    _renderer = [[MetalPointCloudRenderer alloc] initWithMetalKitView:_mtkView];
    _mtkView.delegate = _renderer;

    [self setupGestures];
    [self setupHudAndControls];

    _uiTimer = [NSTimer scheduledTimerWithTimeInterval:0.20
                                                target:self
                                              selector:@selector(onUiRefreshTick)
                                              userInfo:nil
                                               repeats:YES];

    // Show Apple Glass Splash Screen on startup
    dispatch_async(dispatch_get_main_queue(), ^{
        [self showSplashScreen];
    });
}

- (void)setupNavigationBarAppearance {
    if (@available(iOS 13.0, *)) {
        UINavigationBarAppearance *appearance = [[UINavigationBarAppearance alloc] init];
        [appearance configureWithDefaultBackground];
        appearance.backgroundEffect = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemUltraThinMaterialDark];
        appearance.backgroundColor = [UIColor colorWithRed:18.0/255.0 green:18.0/255.0 blue:24.0/255.0 alpha:0.75];
        appearance.titleTextAttributes = @{
            NSForegroundColorAttributeName: [AppleGlassTheme whiteWarm],
            NSFontAttributeName: [UIFont systemFontOfSize:17.0 weight:UIFontWeightSemibold]
        };
        self.navigationController.navigationBar.standardAppearance = appearance;
        self.navigationController.navigationBar.scrollEdgeAppearance = appearance;
        self.navigationController.navigationBar.compactAppearance = appearance;
    }
    self.navigationController.navigationBar.tintColor = [AppleGlassTheme goldBright];
}

- (void)viewDidAppear:(BOOL)animated {
    [super viewDidAppear:animated];
    static BOOL didShowInitialLobby = NO;
    if (!didShowInitialLobby) {
        didShowInitialLobby = YES;
        // Enable passive C-SLAM discovery on launch so live nearby scans appear immediately in the Project Lobby
        [_bridge setCollaborativeSlamEnabled:YES];
        [self updateCslamButtonTitle];
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.9 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
            [self openProjectScanMenu];
        });
    }
}

- (void)setupGestures {
    UIPanGestureRecognizer *orbitGesture = [[UIPanGestureRecognizer alloc] initWithTarget:self action:@selector(handlePanGesture:)];
    orbitGesture.maximumNumberOfTouches = 2;
    [_mtkView addGestureRecognizer:orbitGesture];

    UIPinchGestureRecognizer *pinchGesture = [[UIPinchGestureRecognizer alloc] initWithTarget:self action:@selector(handlePinchGesture:)];
    [_mtkView addGestureRecognizer:pinchGesture];
}

- (void)handlePanGesture:(UIPanGestureRecognizer *)recognizer {
    CGPoint pt = [recognizer translationInView:_mtkView];
    if (recognizer.state == UIGestureRecognizerStateBegan) {
        _lastPanPt = pt;
    } else if (recognizer.state == UIGestureRecognizerStateChanged) {
        float dx = static_cast<float>(pt.x - _lastPanPt.x);
        float dy = static_cast<float>(pt.y - _lastPanPt.y);
        _lastPanPt = pt;
        if (recognizer.numberOfTouches >= 2) {
            [_renderer panByDeltaX:dx deltaY:dy];
        } else {
            [_renderer orbitByDeltaYaw:-dx * 0.008f deltaPitch:dy * 0.008f];
        }
    }
}

- (void)handlePinchGesture:(UIPinchGestureRecognizer *)recognizer {
    if (recognizer.state == UIGestureRecognizerStateChanged) {
        [_renderer zoomByScale:static_cast<float>(recognizer.scale)];
        recognizer.scale = 1.0;
    }
}

- (void)setupHudAndControls {
    // 1. Left Bar Button: 36x36 Circular Artificial Vision Emblem Badge
    UIButton *badgeBtn = [UIButton buttonWithType:UIButtonTypeCustom];
    badgeBtn.frame = CGRectMake(0, 0, 36, 36);
    badgeBtn.layer.cornerRadius = 18.0;
    badgeBtn.layer.borderWidth = 1.5;
    badgeBtn.layer.borderColor = [AppleGlassTheme goldPrimary].CGColor;
    badgeBtn.clipsToBounds = YES;
    badgeBtn.backgroundColor = [UIColor colorWithRed:18.0/255.0 green:18.0/255.0 blue:24.0/255.0 alpha:0.85];

    UIImage *logoImg = [AppleGlassTheme loadBrandLogo];
    if (logoImg) {
        [badgeBtn setImage:logoImg forState:UIControlStateNormal];
        badgeBtn.imageView.contentMode = UIViewContentModeScaleAspectFit;
        badgeBtn.imageEdgeInsets = UIEdgeInsetsMake(4, 4, 4, 4);
    }
    [badgeBtn addTarget:self action:@selector(showSplashScreen) forControlEvents:UIControlEventTouchUpInside];
    UIBarButtonItem *badgeItem = [[UIBarButtonItem alloc] initWithCustomView:badgeBtn];
    _projectPickerItem = [[UIBarButtonItem alloc] initWithTitle:@"Projects ▾"
                                                          style:UIBarButtonItemStylePlain
                                                         target:self
                                                         action:@selector(openProjectScanMenu)];
    _cslamConnectItem = [[UIBarButtonItem alloc] initWithTitle:@"Connect"
                                                         style:UIBarButtonItemStylePlain
                                                        target:self
                                                        action:@selector(openCslamConnectMenu)];
    self.navigationItem.leftBarButtonItems = @[badgeItem, _projectPickerItem, _cslamConnectItem];
    [self updateProjectButtonTitle];

    // 2. Right Bar Buttons: Glass Opacity Pill + Device Profile + Airy Diagnostics + Calibration
    _glassOpacityItem = [[UIBarButtonItem alloc] initWithTitle:[NSString stringWithFormat:@"Glass %ld%%", (long)_glassOpacityPct]
                                                         style:UIBarButtonItemStylePlain
                                                        target:self
                                                        action:@selector(onCycleGlassOpacity)];

    _deviceProfileItem = [[UIBarButtonItem alloc] initWithTitle:@"iPad 10 ▾"
                                                          style:UIBarButtonItemStylePlain
                                                         target:self
                                                         action:@selector(openDeviceProfilePicker)];
    [self updateDeviceProfileButtonTitle];

    UIBarButtonItem *diagItem = [[UIBarButtonItem alloc] initWithTitle:@"Diagnostics"
                                                                 style:UIBarButtonItemStylePlain
                                                                target:self
                                                                action:@selector(openDiagnostics)];
    UIBarButtonItem *calibItem = [[UIBarButtonItem alloc] initWithTitle:@"Calibrate"
                                                                  style:UIBarButtonItemStylePlain
                                                                 target:self
                                                                action:@selector(openCalibration)];
    _sensorsItem = [[UIBarButtonItem alloc] initWithTitle:@"Sensors ▾"
                                                    style:UIBarButtonItemStylePlain
                                                   target:self
                                                   action:@selector(openSensorsControlSheet)];
    _accountItem = [[UIBarButtonItem alloc] initWithTitle:[NSString stringWithFormat:@"%@", [_bridge licenseBadgeLabel]]
                                                    style:UIBarButtonItemStylePlain
                                                   target:self
                                                   action:@selector(openAccountLicenseSheet)];
    self.navigationItem.rightBarButtonItems = @[_accountItem, calibItem, diagItem, _sensorsItem, _deviceProfileItem, _glassOpacityItem];

    // 3. Apple Glass Status HUD Card (Frosted Glass Card)
    CGFloat topOffset = 96.0;
    _hudStatusGlassCard = [AppleGlassTheme createGlassCardWithCornerRadius:12.0];
    _hudStatusGlassCard.frame = CGRectMake(16, topOffset, 380, 68);
    [self.view addSubview:_hudStatusGlassCard];

    _hudStatusBanner = [[UILabel alloc] initWithFrame:CGRectInset(_hudStatusGlassCard.contentView.bounds, 10, 6)];
    _hudStatusBanner.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    _hudStatusBanner.backgroundColor = [UIColor clearColor];
    _hudStatusBanner.textColor = [AppleGlassTheme whiteWarm];
    _hudStatusBanner.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightMedium];
    _hudStatusBanner.numberOfLines = 3;
    [_hudStatusGlassCard.contentView addSubview:_hudStatusBanner];

    // 4. Apple Glass Real-Time Metrics HUD Card
    _hudMetricsGlassCard = [AppleGlassTheme createGlassCardWithCornerRadius:10.0];
    _hudMetricsGlassCard.frame = CGRectMake(16, topOffset + 76, 380, 48);
    [self.view addSubview:_hudMetricsGlassCard];

    _hudMetricsLabel = [[UILabel alloc] initWithFrame:CGRectInset(_hudMetricsGlassCard.contentView.bounds, 10, 4)];
    _hudMetricsLabel.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    _hudMetricsLabel.backgroundColor = [UIColor clearColor];
    _hudMetricsLabel.textColor = [AppleGlassTheme goldBright];
    _hudMetricsLabel.font = [UIFont monospacedSystemFontOfSize:11.0 weight:UIFontWeightRegular];
    _hudMetricsLabel.numberOfLines = 2;
    [_hudMetricsGlassCard.contentView addSubview:_hudMetricsLabel];

    // 4b. Calibration Lock Status Popup Banner (White / Red / Yellow / Green)
    _calibPopupCard = [AppleGlassTheme createGlassCardWithCornerRadius:10.0];
    _calibPopupCard.frame = CGRectMake(16, topOffset + 132, 380, 52);
    _calibPopupCard.hidden = YES;
    [self.view addSubview:_calibPopupCard];

    _calibPopupLabel = [[UILabel alloc] initWithFrame:CGRectInset(_calibPopupCard.contentView.bounds, 10, 4)];
    _calibPopupLabel.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    _calibPopupLabel.backgroundColor = [UIColor clearColor];
    _calibPopupLabel.textColor = [UIColor whiteColor];
    _calibPopupLabel.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightBold];
    _calibPopupLabel.numberOfLines = 2;
    [_calibPopupCard.contentView addSubview:_calibPopupLabel];

    // 5. 2D Floor Plan Widget (Floating Apple Glass Radar Card)
    CGFloat radarSize = 220.0;
    _floorPlanView = [[FloorPlanView alloc] initWithFrame:CGRectMake(self.view.bounds.size.width - radarSize - 16,
                                                                     topOffset,
                                                                     radarSize,
                                                                     radarSize)];
    _floorPlanView.autoresizingMask = UIViewAutoresizingFlexibleLeftMargin;
    [self.view addSubview:_floorPlanView];

    // 6. Mode & Point Cloud Shading Segmented Controls
    _modeSegmentControl = [[UISegmentedControl alloc] initWithItems:@[@"Mobile SLAM", @"Terrestrial Station"]];
    _modeSegmentControl.selectedSegmentIndex = 0;
    _modeSegmentControl.frame = CGRectMake(16, self.view.bounds.size.height - 180, 280, 32);
    _modeSegmentControl.autoresizingMask = UIViewAutoresizingFlexibleTopMargin;
    if (@available(iOS 13.0, *)) {
        _modeSegmentControl.selectedSegmentTintColor = [AppleGlassTheme goldPrimary];
        [_modeSegmentControl setTitleTextAttributes:@{NSForegroundColorAttributeName: [AppleGlassTheme whiteWarm]} forState:UIControlStateNormal];
        [_modeSegmentControl setTitleTextAttributes:@{NSForegroundColorAttributeName: [UIColor blackColor], NSFontAttributeName: [UIFont systemFontOfSize:11.5 weight:UIFontWeightBold]} forState:UIControlStateSelected];
    }
    [_modeSegmentControl addTarget:self action:@selector(onAcquisitionModeChanged:) forControlEvents:UIControlEventValueChanged];
    [self.view addSubview:_modeSegmentControl];

    _colorModeControl = [[UISegmentedControl alloc] initWithItems:@[@"RGB Sensor", @"Reflectivity", @"Elevation Z"]];
    _colorModeControl.selectedSegmentIndex = 0;
    _colorModeControl.frame = CGRectMake(16, self.view.bounds.size.height - 138, 300, 36);
    _colorModeControl.autoresizingMask = UIViewAutoresizingFlexibleTopMargin;
    if (@available(iOS 13.0, *)) {
        _colorModeControl.selectedSegmentTintColor = [AppleGlassTheme goldPrimary];
        [_colorModeControl setTitleTextAttributes:@{NSForegroundColorAttributeName: [AppleGlassTheme whiteWarm]} forState:UIControlStateNormal];
        [_colorModeControl setTitleTextAttributes:@{NSForegroundColorAttributeName: [UIColor blackColor], NSFontAttributeName: [UIFont systemFontOfSize:12.0 weight:UIFontWeightBold]} forState:UIControlStateSelected];
    }
    [_colorModeControl addTarget:self action:@selector(onColorModeChanged:) forControlEvents:UIControlEventValueChanged];
    [self.view addSubview:_colorModeControl];

    // 7. Frosted Apple Glass Action Buttons Bar
    UIStackView *bottomBar = [[UIStackView alloc] initWithFrame:CGRectMake(16, self.view.bounds.size.height - 84, self.view.bounds.size.width - 32, 52)];
    bottomBar.axis = UILayoutConstraintAxisHorizontal;
    bottomBar.distribution = UIStackViewDistributionFillEqually;
    bottomBar.spacing = 10.0;
    bottomBar.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleTopMargin;
    [self.view addSubview:bottomBar];

    _startStopBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Start Scan"
                                                      baseColor:[AppleGlassTheme statusOk]
                                                   cornerRadius:12.0];
    [_startStopBtn addTarget:self action:@selector(onStartStopTapped) forControlEvents:UIControlEventTouchUpInside];

    _poiPhotoBtn = [AppleGlassTheme createGlassButtonWithTitle:@"POI Photo"
                                                     baseColor:[AppleGlassTheme statusCyan]
                                                  cornerRadius:12.0];
    [_poiPhotoBtn addTarget:self action:@selector(onPoiPhotoTapped) forControlEvents:UIControlEventTouchUpInside];

    _saveBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Save & Refine"
                                                 baseColor:[AppleGlassTheme goldPrimary]
                                              cornerRadius:12.0];
    [_saveBtn addTarget:self action:@selector(onSaveTapped) forControlEvents:UIControlEventTouchUpInside];

    _exportBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Export All"
                                                   baseColor:[UIColor colorWithRed:139.0/255.0 green:92.0/255.0 blue:246.0/255.0 alpha:1.0]
                                                cornerRadius:12.0];
    [_exportBtn addTarget:self action:@selector(onExportTapped) forControlEvents:UIControlEventTouchUpInside];

    [bottomBar addArrangedSubview:_startStopBtn];
    [bottomBar addArrangedSubview:_poiPhotoBtn];
    [bottomBar addArrangedSubview:_saveBtn];
    [bottomBar addArrangedSubview:_exportBtn];

    [self applyGlassOpacityToCards];
}

- (void)applyGlassOpacityToCards {
    UIBlurEffect *blur = nil;
    UIColor *tint = [UIColor clearColor];
    CGFloat borderAlpha = 0.25;
    UIColor *radarBg = [UIColor colorWithRed:14.0/255.0 green:14.0/255.0 blue:18.0/255.0 alpha:0.12];

    if (_glassOpacityPct == 0) {
        blur = nil;
        tint = [UIColor clearColor];
        borderAlpha = 0.28;
        radarBg = [UIColor colorWithRed:14.0/255.0 green:14.0/255.0 blue:18.0/255.0 alpha:0.10];
    } else if (_glassOpacityPct <= 12) {
        if (@available(iOS 13.0, *)) blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemUltraThinMaterialDark];
        tint = [AppleGlassTheme glassDarkWithOpacity:12.0];
        borderAlpha = 0.45;
        radarBg = [AppleGlassTheme glassDarkWithOpacity:12.0];
    } else if (_glassOpacityPct <= 25) {
        if (@available(iOS 13.0, *)) blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemThinMaterialDark];
        tint = [AppleGlassTheme glassDarkWithOpacity:25.0];
        borderAlpha = 0.60;
        radarBg = [AppleGlassTheme glassDarkWithOpacity:25.0];
    } else if (_glassOpacityPct <= 50) {
        if (@available(iOS 13.0, *)) blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemMaterialDark];
        tint = [AppleGlassTheme glassDarkWithOpacity:50.0];
        borderAlpha = 0.78;
        radarBg = [AppleGlassTheme glassDarkWithOpacity:50.0];
    } else {
        if (@available(iOS 13.0, *)) blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemThickMaterialDark];
        tint = [AppleGlassTheme glassDarkWithOpacity:80.0];
        borderAlpha = 0.95;
        radarBg = [AppleGlassTheme glassDarkWithOpacity:80.0];
    }

    NSArray<UIVisualEffectView *> *cards = @[_hudStatusGlassCard, _hudMetricsGlassCard, _calibPopupCard];
    UIColor *goldBorder = [[AppleGlassTheme goldPrimary] colorWithAlphaComponent:borderAlpha];
    for (UIVisualEffectView *card in cards) {
        if (!card) continue;
        card.alpha = 1.0; // Never lower alpha on UIVisualEffectView; adjust blur + tint instead
        card.effect = blur;
        card.contentView.backgroundColor = tint;
        if (card != _calibPopupCard) {
            card.layer.borderColor = goldBorder.CGColor;
        }
    }

    if (_floorPlanView) {
        _floorPlanView.alpha = 1.0;
        _floorPlanView.backgroundColor = radarBg;
        _floorPlanView.layer.borderColor = goldBorder.CGColor;
        [_floorPlanView setNeedsDisplay];
    }
}

- (void)onCycleGlassOpacity {
    if (_glassOpacityPct == 0) _glassOpacityPct = 12;
    else if (_glassOpacityPct == 12) _glassOpacityPct = 25;
    else if (_glassOpacityPct == 25) _glassOpacityPct = 50;
    else if (_glassOpacityPct == 50) _glassOpacityPct = 80;
    else _glassOpacityPct = 0;

    _glassOpacityItem.title = [NSString stringWithFormat:@"Glass %ld%%", (long)_glassOpacityPct];
    [self applyGlassOpacityToCards];
}

#pragma mark - Project & Scan Creation Structure (AV Scan / AV Scanar GUI)

- (void)updateProjectButtonTitle {
    NSString *proj = _bridge.activeProjectName.length > 0 ? _bridge.activeProjectName : @"Project";
    if (proj.length > 14) {
        proj = [[proj substringToIndex:13] stringByAppendingString:@"…"];
    }
    _projectPickerItem.title = [NSString stringWithFormat:@"%@ ▾", proj];
}

- (void)openProjectScanMenu {
    NSString *projName = _bridge.activeProjectName ?: @"Default Project";
    NSString *scanName = _bridge.activeScanName ?: @"Scan 01";
    NSString *floorLvl = _bridge.activeScanFloorLevel ?: @"Level 01";
    NSArray *projects = [_bridge listProjects];
    NSArray *scans = [_bridge listScansInActiveProject];

    NSString *msg = [NSString stringWithFormat:@"Project: %@\nActive Scan: %@ (%@)", projName, scanName, floorLvl];
    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Project & Scan Manager"
                                                                   message:msg
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.barButtonItem = _projectPickerItem;

    MainScannerViewController * __weak weakSelf = self;

    [sheet addAction:[UIAlertAction actionWithTitle:@"+ New Project..."
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf promptCreateNewProject];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:@"+ New Scan in Current Project..."
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf promptCreateNewScan];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Switch Scan (%lu in project)...", (unsigned long)scans.count]
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf openScanSwitcher];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Switch Project (%lu total)...", (unsigned long)projects.count]
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf openProjectSwitcher];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:@"Survey Control Points (GCPs / Civil Align)..."
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf openControlPointsSheet];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:@"Auto-Merge Overlapping Scans (12-Yaw GICP)..."
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf runAutoMergeScansInProject];
    }]];

    auto cslamStats = [_bridge collaborativeSlamStats];
    NSString *joinTitle = (cslamStats.discovered_peers > 0)
        ? [NSString stringWithFormat:@"● Join Live C-SLAM Scan (%zu active)...", cslamStats.discovered_peers]
        : @"Join Live C-SLAM Scan (Guest / Slave)...";
    [sheet addAction:[UIAlertAction actionWithTitle:joinTitle
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        if (!strongSelf->_bridge.isCslamEnabled) {
            [strongSelf->_bridge setCollaborativeSlamEnabled:YES];
            [strongSelf updateCslamButtonTitle];
        }
        [strongSelf openCslamConnectMenu];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)promptCreateNewProject {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Create New Project"
                                                                   message:@"Enter project details (AV Scan / AV Scanar hierarchy):"
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Project Name (e.g. Warehouse_North)";
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Site / Client / Building (optional)";
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Notes (optional)";
    }];

    MainScannerViewController * __weak weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Create Project"
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        NSString *name = alert.textFields[0].text;
        NSString *site = alert.textFields[1].text;
        NSString *notes = alert.textFields[2].text;
        [strongSelf->_bridge createProjectWithName:name site:site notes:notes outProjectId:nil];
        [strongSelf updateProjectButtonTitle];
        [strongSelf promptCreateNewScan];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)promptCreateNewScan {
    NSUInteger nextNum = [_bridge listScansInActiveProject].count + 1;
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Create New Scan"
                                                                   message:[NSString stringWithFormat:@"Project: %@", _bridge.activeProjectName ?: @"Project"]
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Scan Name";
        tf.text = [NSString stringWithFormat:@"Scan %02lu", (unsigned long)nextNum];
    }];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"Floor / Level (e.g. Level 01)";
        tf.text = self->_bridge.activeScanFloorLevel ?: @"Level 01";
    }];

    MainScannerViewController * __weak weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Create & Open Scan"
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        NSString *scanName = alert.textFields[0].text;
        NSString *floorLvl = alert.textFields[1].text;
        [strongSelf->_bridge createAndSelectScanWithName:scanName
                                              floorLevel:floorLvl
                                                    mode:strongSelf->_bridge.acquisitionMode
                                               outScanId:nil];
        [strongSelf updateProjectButtonTitle];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)openScanSwitcher {
    NSArray<NSDictionary<NSString *, id> *> *scans = [_bridge listScansInActiveProject];
    NSString *currentId = _bridge.activeScanId;
    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Select Scan"
                                                                   message:_bridge.activeProjectName
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.barButtonItem = _projectPickerItem;

    MainScannerViewController * __weak weakSelf = self;
    for (NSDictionary *s in scans) {
        NSString *sId = s[@"id"];
        BOOL isCur = [sId isEqualToString:currentId];
        NSString *title = [NSString stringWithFormat:@"%@%@ (%@ · %@)",
                           isCur ? @"✓ " : @"",
                           s[@"name"],
                           s[@"floorLevel"],
                           s[@"mode"]];
        [sheet addAction:[UIAlertAction actionWithTitle:title
                                                  style:UIAlertActionStyleDefault
                                                handler:^(UIAlertAction *action) {
            MainScannerViewController *strongSelf = weakSelf;
            if (!strongSelf) return;
            [strongSelf->_bridge selectScanWithId:sId];
            [strongSelf updateProjectButtonTitle];
        }]];
    }
    [sheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)openProjectSwitcher {
    NSArray<NSDictionary<NSString *, id> *> *projects = [_bridge listProjects];
    NSString *currentId = _bridge.activeProjectId;
    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Select Project"
                                                                   message:@"Choose an existing scan project:"
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.barButtonItem = _projectPickerItem;

    MainScannerViewController * __weak weakSelf = self;
    for (NSDictionary *p in projects) {
        NSString *pId = p[@"id"];
        BOOL isCur = [pId isEqualToString:currentId];
        NSString *site = [p[@"site"] length] > 0 ? [NSString stringWithFormat:@" · %@", p[@"site"]] : @"";
        NSString *title = [NSString stringWithFormat:@"%@%@%@ (%@ scans)",
                           isCur ? @"✓ " : @"",
                           p[@"name"],
                           site,
                           p[@"scanCount"]];
        [sheet addAction:[UIAlertAction actionWithTitle:title
                                                  style:UIAlertActionStyleDefault
                                                handler:^(UIAlertAction *action) {
            MainScannerViewController *strongSelf = weakSelf;
            if (!strongSelf) return;
            [strongSelf->_bridge openProjectWithId:pId];
            [strongSelf updateProjectButtonTitle];
        }]];
    }
    [sheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)showSplashScreen {
    // Avoid double presentation
    for (UIView *sub in self.view.subviews) {
        if ([sub isKindOfClass:[AppleGlassSplashScreenView class]]) {
            return;
        }
    }

    AppleGlassSplashScreenView *splash = [[AppleGlassSplashScreenView alloc] initWithFrame:self.view.bounds];
    [self.view addSubview:splash];
}

- (void)onColorModeChanged:(UISegmentedControl *)seg {
    _renderer.colorMode = static_cast<int>(seg.selectedSegmentIndex);
}

- (void)onAcquisitionModeChanged:(UISegmentedControl *)seg {
    if (seg.selectedSegmentIndex == 0) {
        // Mobile SLAM
        _bridge.acquisitionMode = AVScanAcquisitionModeMobileSlam;
        [_startStopBtn setTitle:@"Start Scan" forState:UIControlStateNormal];
        [_poiPhotoBtn setTitle:@"POI Photo" forState:UIControlStateNormal];
        [_saveBtn setTitle:@"Save & Refine" forState:UIControlStateNormal];
    } else {
        // Terrestrial Station Mode - Check Motor Connection Confirmation
        [self promptMotorConnectionVerificationWithCompletion:^(BOOL confirmed) {
            if (confirmed) {
                self->_bridge.acquisitionMode = AVScanAcquisitionModeTerrestrial;
                [self->_startStopBtn setTitle:@"New Station" forState:UIControlStateNormal];
                [self->_poiPhotoBtn setTitle:@"Station 60°" forState:UIControlStateNormal];
                [self->_saveBtn setTitle:@"Finish Station" forState:UIControlStateNormal];
            } else {
                seg.selectedSegmentIndex = 0;
            }
        }];
    }
}

- (void)promptMotorConnectionVerificationWithCompletion:(void(^)(BOOL confirmed))completion {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Motorized Head Confirmation"
                                                                   message:@"Confirm turntable / motorized tripod head attachment:\n\nAuto-verification is optional and does not block manual indexing on Jetson or iPad."
                                                            preferredStyle:UIAlertControllerStyleAlert];

    [alert addAction:[UIAlertAction actionWithTitle:@"Confirm Manual / Detent Head Attached"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [self->_bridge confirmMotorAttachedWithAutomatic:NO model:@"Manual Detent Turntable"];
        if (completion) completion(YES);
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Connect Auto Bluetooth / Serial Motor"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [self->_bridge confirmMotorAttachedWithAutomatic:YES model:@"Syrp / ZEAPON Motor"];
        if (completion) completion(YES);
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel"
                                             style:UIAlertActionStyleCancel
                                           handler:^(UIAlertAction *action) {
        if (completion) completion(NO);
    }]];

    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onStartStopTapped {
    if (_bridge.acquisitionMode == AVScanAcquisitionModeTerrestrial) {
        if (!_bridge.isTerrestrialStationActive) {
            NSString *stId = [_bridge nextAvailableStationIdWithPrefix:@"st"];
            NSString *stName = [NSString stringWithFormat:@"Station %@", [stId stringByReplacingOccurrencesOfString:@"st_" withString:@""]];
            [_bridge startTerrestrialStationWithId:stId name:stName stepDeg:60.0 isFlashDuringSlam:NO];
            [_startStopBtn setTitle:@"Next Stop 60°" forState:UIControlStateNormal];
            _startStopBtn.backgroundColor = [[AppleGlassTheme statusCyan] colorWithAlphaComponent:0.40];
            _startStopBtn.layer.borderColor = [AppleGlassTheme statusCyan].CGColor;
        } else {
            [_bridge advanceToNextTerrestrialStop];
            uint32_t stopIdx = [_bridge currentTerrestrialStopIndex];
            [_startStopBtn setTitle:[NSString stringWithFormat:@"Stop %u (60°)", stopIdx + 1] forState:UIControlStateNormal];
        }
        return;
    }

    // Default Mobile SLAM Mode (Mode A - Preserved)
    if (_bridge.isScanning) {
        [_bridge stopScanningSession];
        [_startStopBtn setTitle:@"Start Scan" forState:UIControlStateNormal];
        [_poiPhotoBtn setTitle:@"POI Photo" forState:UIControlStateNormal];
        _startStopBtn.backgroundColor = [[AppleGlassTheme statusOk] colorWithAlphaComponent:0.35];
        _startStopBtn.layer.borderColor = [AppleGlassTheme statusOk].CGColor;
    } else {
        [_bridge startScanningSessionWithAutoCalib:YES];
        [_startStopBtn setTitle:@"Stop Scan" forState:UIControlStateNormal];
        [_poiPhotoBtn setTitle:@"Flash Scan" forState:UIControlStateNormal]; // Single-shot stationary Flash Scan (no motor required)
        _startStopBtn.backgroundColor = [[AppleGlassTheme statusErr] colorWithAlphaComponent:0.40];
        _startStopBtn.layer.borderColor = [AppleGlassTheme statusErr].CGColor;
    }
}

- (void)onPoiPhotoTapped {
    if (_bridge.isScanning && !_bridge.isTerrestrialStationActive) {
        // Single-shot stationary Flash Scan during Mobile SLAM — ZERO motorized head or turntable required!
        NSString *stId = [_bridge nextAvailableStationIdWithPrefix:@"flash_st"];
        [_bridge startTerrestrialStationWithId:stId name:@"Flash Scan Anchor" stepDeg:360.0 isFlashDuringSlam:YES];
        [_poiPhotoBtn setTitle:@"Commit Flash" forState:UIControlStateNormal];
        return;
    } else if (_bridge.isTerrestrialStationActive && _bridge.isSlamPausedForStation) {
        // Operator can tap early to commit the Flash Scan immediately, or let 5 s auto-complete finalize it
        [_bridge finalizeAndSaveTerrestrialStation];
        [_poiPhotoBtn setTitle:@"Flash Scan" forState:UIControlStateNormal];
        return;
    } else if (_bridge.isTerrestrialStationActive && !_bridge.isSlamPausedForStation) {
        // Repeat current terrestrial stop if tapped during standalone Terrestrial Mode
        [_bridge repeatCurrentTerrestrialStop];
        return;
    }

    [_bridge capturePointOfInterestPhotoWithNote:@"Operator POI inspection snapshot"];
}

- (void)onSaveTapped {
    if (_bridge.acquisitionMode == AVScanAcquisitionModeTerrestrial) {
        [_bridge finalizeAndSaveTerrestrialStation];
        [_startStopBtn setTitle:@"New Station" forState:UIControlStateNormal];
        _startStopBtn.backgroundColor = [[AppleGlassTheme statusOk] colorWithAlphaComponent:0.35];
        _startStopBtn.layer.borderColor = [AppleGlassTheme statusOk].CGColor;
        return;
    }

    const NSInteger curMm = _bridge.exportVoxelSizeMm > 0 ? _bridge.exportVoxelSizeMm : 8;
    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Save & Global Refine"
                                                                   message:@"Select final voxel fusion density. Global Refine audits IMU edges, closes global loops, and streams cleanup safely within device RAM:"
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.sourceView = _saveBtn;
    MainScannerViewController * __weak weakSelf = self;

    void (^runWithDensity)(NSInteger) = ^(NSInteger mm) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        strongSelf->_bridge.exportVoxelSizeMm = mm;
        UIAlertController *prog = [UIAlertController alertControllerWithTitle:@"Refining & Saving Scan..."
                                                                      message:[NSString stringWithFormat:@"Auditing IMU edges, closing global loops, and fusing %ld mm point cloud...", (long)mm]
                                                               preferredStyle:UIAlertControllerStyleAlert];
        [strongSelf presentViewController:prog animated:YES completion:^{
            dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
                BOOL ok = [strongSelf->_bridge saveAndRefineSession];
                auto cs = [strongSelf->_bridge lastCleanupStats];
                auto gr = [strongSelf->_bridge lastGlobalRefinementReport];
                dispatch_async(dispatch_get_main_queue(), ^{
                    [strongSelf->_startStopBtn setTitle:@"Start Scan" forState:UIControlStateNormal];
                    strongSelf->_startStopBtn.backgroundColor = [[AppleGlassTheme statusOk] colorWithAlphaComponent:0.35];
                    strongSelf->_startStopBtn.layer.borderColor = [AppleGlassTheme statusOk].CGColor;
                    [prog dismissViewControllerAnimated:YES completion:^{
                        NSString *msg = [NSString stringWithFormat:
                            @"Output: %.2fM pts @ %.0f mm voxel pitch\n"
                            @"Global Loops: %zu total (+%zu new, %zu pruned)\n"
                            @"IMU Edges Repaired: %zu  |  Max Drift Fix: %.2f m\n"
                            @"Floor Leveled: %@ (%.2f°)",
                            static_cast<double>(cs.final_output_points) / 1e6,
                            cs.final_voxel_size_m * 1000.0,
                            gr.total_active_loops, gr.new_loops_added, gr.outlier_loops_pruned,
                            gr.odometry_edges_repaired, gr.max_pose_correction_m,
                            cs.floor_leveled ? @"Yes" : @"No", cs.floor_tilt_corrected_deg];
                        UIAlertController *done = [UIAlertController alertControllerWithTitle:(ok ? @"Scan Refined & Saved" : @"Save Completed with Warnings")
                                                                                      message:msg
                                                                               preferredStyle:UIAlertControllerStyleAlert];
                        [done addAction:[UIAlertAction actionWithTitle:@"OK" style:UIAlertActionStyleDefault handler:nil]];
                        [strongSelf presentViewController:done animated:YES completion:nil];
                    }];
                });
            });
        }];
    };

    [sheet addAction:[UIAlertAction actionWithTitle:(curMm == 8 ? @"✓ 8 mm — Balanced Revit (Recommended)" : @"8 mm — Balanced Revit (Recommended)")
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) { (void)a; runWithDensity(8); }]];
    [sheet addAction:[UIAlertAction actionWithTitle:(curMm == 5 ? @"✓ 5 mm — Revit High Density (9× Denser)" : @"5 mm — Revit High Density (9× Denser)")
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) { (void)a; runWithDensity(5); }]];
    [sheet addAction:[UIAlertAction actionWithTitle:(curMm == 15 ? @"✓ 15 mm — Fast / Large Multi-Floor" : @"15 mm — Fast / Large Multi-Floor")
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) { (void)a; runWithDensity(15); }]];
    [sheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)updateDeviceProfileButtonTitle {
    NSString *hid = [_bridge activeHostPlatformId];
    if ([hid isEqualToString:@"scanar_mono_airy"]) {
        _deviceProfileItem.title = @"ScanAR ▾";
    } else if ([hid isEqualToString:@"scanar_m_mobile_airy"] || [hid isEqualToString:@"scanar_m"]) {
        _deviceProfileItem.title = @"ScanAR M ▾";
    } else if ([hid isEqualToString:@"scanar_v4_airy_336l_usb"] || [hid isEqualToString:@"scanar_v4"]) {
        _deviceProfileItem.title = @"ScanAR Stereo ▾";
    } else if ([hid isEqualToString:@"scanar_dual_rtk_uins3"]) {
        _deviceProfileItem.title = @"ScanAR RTK ▾";
    } else if ([hid isEqualToString:@"scanar_stereo_dual_rtk_imx5"]) {
        _deviceProfileItem.title = @"Stereo RTK ▾";
    } else {
        NSString *curId = [_bridge activeDeviceProfileId];
        auto profOpt = avscan::core::DeviceProfileRegistry::instance().getProfile(curId ? curId.UTF8String : "");
        if (profOpt.has_value() && !profOpt->short_label.empty()) {
            _deviceProfileItem.title = [NSString stringWithFormat:@"%s ▾", profOpt->short_label.c_str()];
        } else {
            _deviceProfileItem.title = @"iOS Device ▾";
        }
    }
}

- (void)openDeviceProfilePicker {
    // Hierarchical, platform-scoped iOS Device & AV ScanAR Rig selector:
    //   Level 1: AV ScanAR Rigs (5) | iPhone ▸ | iPad ▸ | Auto-Detect This Device
    //   Level 2 (iPhone): Regular / Plus ▸ | Pro ▸ | Pro Max ▸ | Air / Mini / SE ▸
    //   Level 2 (iPad):   iPad (Regular) ▸ | iPad Air ▸ | iPad Pro ▸ | iPad mini ▸
    //   Level 3: Short, focused submodel list!
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Select Device or AV ScanAR Rig"
                                                                   message:@"Choose an AV ScanAR hardware rig or your iPhone / iPad model (sensors remain freely customizable in Sensors):"
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    alert.popoverPresentationController.barButtonItem = _deviceProfileItem;

    MainScannerViewController * __weak weakSelf = self;
    NSString *curHostId = [_bridge activeHostPlatformId];
    NSString *curProfileId = [_bridge activeDeviceProfileId];

    // 1. Universal AV ScanAR Hardware Rigs (always available on every platform!)
    [alert addAction:[UIAlertAction actionWithTitle:@"AV ScanAR Rigs (5) ▸"
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) {
        (void)a;
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        UIAlertController *rigSheet = [UIAlertController alertControllerWithTitle:@"AV ScanAR Hardware Rigs"
                                                                        message:@"Pre-loads audited factory/CAD extrinsics & sensor defaults:"
                                                                 preferredStyle:UIAlertControllerStyleActionSheet];
        rigSheet.popoverPresentationController.barButtonItem = strongSelf->_deviceProfileItem;
        for (NSDictionary *rig in [strongSelf->_bridge availableScanarRigProfiles]) {
            NSString *rid = rig[@"id"];
            NSString *rname = rig[@"name"];
            BOOL isSel = [curHostId isEqualToString:rid] || [curProfileId isEqualToString:rid];
            [rigSheet addAction:[UIAlertAction actionWithTitle:(isSel ? [NSString stringWithFormat:@"✓ %@", rname] : rname)
                                                         style:UIAlertActionStyleDefault
                                                       handler:^(UIAlertAction *a2) {
                (void)a2;
                [strongSelf->_bridge setHostPlatformWithId:rid];
                [strongSelf updateDeviceProfileButtonTitle];
            }]];
        }
        [rigSheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
        [strongSelf presentViewController:rigSheet animated:YES completion:nil];
    }]];

    // 2. Hierarchical iOS Device Families (ONLY iPhone & iPad — zero Android/Windows/Linux clutter!)
    for (NSString *family in [_bridge iosDeviceFamilies]) {
        [alert addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"%@ ▸", family]
                                                  style:UIAlertActionStyleDefault
                                                handler:^(UIAlertAction *a) {
            (void)a;
            MainScannerViewController *strongSelf = weakSelf;
            if (!strongSelf) return;
            UIAlertController *seriesSheet = [UIAlertController alertControllerWithTitle:[NSString stringWithFormat:@"%@ Series", family]
                                                                                 message:@"Choose your device series:"
                                                                          preferredStyle:UIAlertControllerStyleActionSheet];
            seriesSheet.popoverPresentationController.barButtonItem = strongSelf->_deviceProfileItem;
            for (NSString *series in [strongSelf->_bridge iosSeriesForFamily:family]) {
                [seriesSheet addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"%@ ▸", series]
                                                                style:UIAlertActionStyleDefault
                                                              handler:^(UIAlertAction *a2) {
                    (void)a2;
                    UIAlertController *modelSheet = [UIAlertController alertControllerWithTitle:series
                                                                                        message:@"Choose your model (auto-configures iOS sensors & mount extrinsics):"
                                                                                 preferredStyle:UIAlertControllerStyleActionSheet];
                    modelSheet.popoverPresentationController.barButtonItem = strongSelf->_deviceProfileItem;
                    for (NSDictionary *m in [strongSelf->_bridge iosProfilesForFamily:family series:series]) {
                        NSString *pid = m[@"id"];
                        NSString *lbl = m[@"shortLabel"] ?: m[@"name"];
                        BOOL hasLidar = [m[@"hasNativeLidar"] boolValue];
                        NSString *title = hasLidar ? [NSString stringWithFormat:@"%@ (LiDAR)", lbl] : lbl;
                        BOOL isSel = [curProfileId isEqualToString:pid] && [curHostId isEqualToString:@"ios_host"];
                        [modelSheet addAction:[UIAlertAction actionWithTitle:(isSel ? [NSString stringWithFormat:@"✓ %@", title] : title)
                                                                       style:UIAlertActionStyleDefault
                                                                     handler:^(UIAlertAction *a3) {
                            (void)a3;
                            [strongSelf->_bridge setActiveDeviceProfileWithId:pid];
                            [strongSelf->_bridge setHostPlatformWithId:@"ios_host"];
                            [strongSelf updateDeviceProfileButtonTitle];
                        }]];
                    }
                    [modelSheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
                    [strongSelf presentViewController:modelSheet animated:YES completion:nil];
                }]];
            }
            [seriesSheet addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
            [strongSelf presentViewController:seriesSheet animated:YES completion:nil];
        }]];
    }

    // 3. One-tap Auto-Detect this iPhone/iPad
    [alert addAction:[UIAlertAction actionWithTitle:@"Auto-Detect This iPhone / iPad"
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *a) {
        (void)a;
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf->_bridge detectAndApplyHostDeviceProfile];
        [strongSelf->_bridge setHostPlatformWithId:@"ios_host"];
        [strongSelf updateDeviceProfileButtonTitle];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onExportTapped {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Export AV Ecosystem Package"
                                                                   message:@"Choose output format compatible with AV Showcase, AV Structure, and Cloud Ingestion:"
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    alert.popoverPresentationController.sourceView = _exportBtn;

    MainScannerViewController * __weak weakSelf = self;

    [alert addAction:[UIAlertAction actionWithTitle:@"Export All (PLY + E57 + AV Splat + Bundle + 360° Panos)"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [weakSelf performExportAllEcosystemFormats];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"AV Splat (Native 3DGS .PLY + .av.json + transforms.json)"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [weakSelf performExportAvSplatOnly];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"AV Spatial Bundle + Virtual 360° Panos (v1.1)"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [weakSelf performExportBundleOnly];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Universal Point Cloud (.PLY)"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [weakSelf performExportSingleFormat:@"ply"];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Structured Point Cloud (.E57)"
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction *action) {
        [weakSelf performExportSingleFormat:@"e57"];
    }]];

    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)performExportBundleOnly {
    NSString *projDir = _bridge.activeProjectDir;
    if (!projDir) return;

    NSError *err = nil;
    BOOL ok = [_bridge exportCurrentMapToSpatialBundle:projDir error:&err];
    if (ok) {
        NSString *bundlePath = [projDir stringByAppendingPathComponent:@"av_walkthrough_bundle.json"];
        NSString *lod0Path = [projDir stringByAppendingPathComponent:@"cache/lod0.bin"];
        NSString *keyplanPath = [projDir stringByAppendingPathComponent:@"floors/floor_0_keyplan.png"];

        NSMutableArray<NSURL *> *items = [NSMutableArray array];
        if ([[NSFileManager defaultManager] fileExistsAtPath:bundlePath]) {
            [items addObject:[NSURL fileURLWithPath:bundlePath]];
        }
        if ([[NSFileManager defaultManager] fileExistsAtPath:lod0Path]) {
            [items addObject:[NSURL fileURLWithPath:lod0Path]];
        }
        if ([[NSFileManager defaultManager] fileExistsAtPath:keyplanPath]) {
            [items addObject:[NSURL fileURLWithPath:keyplanPath]];
        }

        UIActivityViewController *shareVC = [[UIActivityViewController alloc] initWithActivityItems:items applicationActivities:nil];
        shareVC.popoverPresentationController.sourceView = _exportBtn;
        [self presentViewController:shareVC animated:YES completion:nil];
    }
}

- (void)performExportAvSplatOnly {
    NSString *projDir = _bridge.activeProjectDir;
    if (!projDir) return;
    NSString *splatDir = [projDir stringByAppendingPathComponent:@"av_splat"];
    [[NSFileManager defaultManager] createDirectoryAtPath:splatDir withIntermediateDirectories:YES attributes:nil error:nil];
    BOOL ok = [_bridge exportCurrentMapToAvSplatPackage:splatDir];
    if (ok) {
        NSMutableArray<NSURL *> *items = [NSMutableArray array];
        NSArray<NSString *> *files = [[NSFileManager defaultManager] contentsOfDirectoryAtPath:splatDir error:nil];
        for (NSString *f in files) {
            [items addObject:[NSURL fileURLWithPath:[splatDir stringByAppendingPathComponent:f]]];
        }
        if (items.count > 0) {
            UIActivityViewController *shareVC = [[UIActivityViewController alloc] initWithActivityItems:items applicationActivities:nil];
            shareVC.popoverPresentationController.sourceView = _exportBtn;
            [self presentViewController:shareVC animated:YES completion:nil];
        }
    }
}

- (void)performExportAllEcosystemFormats {
    NSString *projDir = _bridge.activeProjectDir;
    if (!projDir) return;

    // 1. Export Bundle, LOD0 & Virtual 360° Equirectangular Panos
    NSError *err = nil;
    [_bridge exportCurrentMapToSpatialBundle:projDir error:&err];

    // 2. Export AV Splat (Native 3DGS .PLY + .av.json + transforms.json)
    NSString *splatDir = [projDir stringByAppendingPathComponent:@"av_splat"];
    [[NSFileManager defaultManager] createDirectoryAtPath:splatDir withIntermediateDirectories:YES attributes:nil error:nil];
    [_bridge exportCurrentMapToAvSplatPackage:splatDir];

    // 3. Export standard point clouds
    NSString *plyPath = [projDir stringByAppendingPathComponent:@"avscan_map.ply"];
    NSString *pcdPath = [projDir stringByAppendingPathComponent:@"avscan_map.pcd"];
    NSString *e57Path = [projDir stringByAppendingPathComponent:@"avscan_map.e57"];
    NSString *bundlePath = [projDir stringByAppendingPathComponent:@"av_walkthrough_bundle.json"];
    NSString *lod0Path = [projDir stringByAppendingPathComponent:@"cache/lod0.bin"];
    NSString *keyplanPath = [projDir stringByAppendingPathComponent:@"floors/floor_0_keyplan.png"];

    [_bridge exportCurrentMapToPly:plyPath];
    [_bridge exportCurrentMapToPcd:pcdPath];
    [_bridge exportCurrentMapToE57:e57Path];

    NSMutableArray<NSURL *> *items = [NSMutableArray array];
    NSArray<NSString *> *allPaths = @[bundlePath, lod0Path, keyplanPath, plyPath, e57Path, pcdPath];
    for (NSString *p in allPaths) {
        if ([[NSFileManager defaultManager] fileExistsAtPath:p]) {
            [items addObject:[NSURL fileURLWithPath:p]];
        }
    }
    NSArray<NSString *> *splatFiles = [[NSFileManager defaultManager] contentsOfDirectoryAtPath:splatDir error:nil];
    for (NSString *f in splatFiles) {
        [items addObject:[NSURL fileURLWithPath:[splatDir stringByAppendingPathComponent:f]]];
    }
    NSString *panosDir = [projDir stringByAppendingPathComponent:@"panos"];
    NSArray<NSString *> *panoFiles = [[NSFileManager defaultManager] contentsOfDirectoryAtPath:panosDir error:nil];
    for (NSString *f in panoFiles) {
        if ([f hasSuffix:@".png"] || [f hasSuffix:@".jpg"]) {
            [items addObject:[NSURL fileURLWithPath:[panosDir stringByAppendingPathComponent:f]]];
        }
    }

    if (items.count > 0) {
        UIActivityViewController *shareVC = [[UIActivityViewController alloc] initWithActivityItems:items applicationActivities:nil];
        shareVC.popoverPresentationController.sourceView = _exportBtn;
        [self presentViewController:shareVC animated:YES completion:nil];
    }
}

- (void)performExportSingleFormat:(NSString *)ext {
    NSString *projDir = _bridge.activeProjectDir;
    if (!projDir) return;

    NSString *filePath = [projDir stringByAppendingPathComponent:[NSString stringWithFormat:@"avscan_map.%@", ext]];
    BOOL ok = NO;
    if ([ext isEqualToString:@"ply"]) ok = [_bridge exportCurrentMapToPly:filePath];
    else if ([ext isEqualToString:@"pcd"]) ok = [_bridge exportCurrentMapToPcd:filePath];
    else if ([ext isEqualToString:@"e57"]) ok = [_bridge exportCurrentMapToE57:filePath];

    if (ok && [[NSFileManager defaultManager] fileExistsAtPath:filePath]) {
        UIActivityViewController *shareVC = [[UIActivityViewController alloc] initWithActivityItems:@[[NSURL fileURLWithPath:filePath]] applicationActivities:nil];
        shareVC.popoverPresentationController.sourceView = _exportBtn;
        [self presentViewController:shareVC animated:YES completion:nil];
    }
}

- (void)openAccountLicenseSheet {
    MainScannerViewController * __weak weakSelf = self;
    AVAccountLicenseViewController *vc = [[AVAccountLicenseViewController alloc] initWithBridge:_bridge onUpdated:^{
        MainScannerViewController *s = weakSelf;
        if (s) s->_accountItem.title = [s->_bridge licenseBadgeLabel];
    }];
    UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:vc];
    nav.modalPresentationStyle = UIModalPresentationFormSheet;
    nav.navigationBar.barStyle = UIBarStyleBlack;
    nav.navigationBar.tintColor = [AppleGlassTheme goldBright];
    [self presentViewController:nav animated:YES completion:nil];
}

- (void)openSensorsControlSheet {
    AVSensorControlSheetViewController *vc = [[AVSensorControlSheetViewController alloc] initWithBridge:_bridge];
    UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:vc];
    nav.modalPresentationStyle = UIModalPresentationFormSheet;
    nav.navigationBar.barStyle = UIBarStyleBlack;
    nav.navigationBar.tintColor = [AppleGlassTheme goldBright];
    [self presentViewController:nav animated:YES completion:nil];
}

- (void)openControlPointsSheet {
    AVControlPointsViewController *vc = [[AVControlPointsViewController alloc] initWithBridge:_bridge];
    UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:vc];
    nav.modalPresentationStyle = UIModalPresentationFormSheet;
    nav.navigationBar.barStyle = UIBarStyleBlack;
    nav.navigationBar.tintColor = [AppleGlassTheme goldBright];
    [self presentViewController:nav animated:YES completion:nil];
}

- (void)runAutoMergeScansInProject {
    MainScannerViewController * __weak weakSelf = self;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        MainScannerViewController *s = weakSelf;
        if (!s) return;
        NSString *summary = [s->_bridge mergeOverlappingScansInActiveProject];
        dispatch_async(dispatch_get_main_queue(), ^{
            MainScannerViewController *ms = weakSelf;
            if (!ms) return;
            UIAlertController *done = [UIAlertController alertControllerWithTitle:@"Multi-Scan Auto-Merge"
                                                                          message:summary
                                                                   preferredStyle:UIAlertControllerStyleAlert];
            [done addAction:[UIAlertAction actionWithTitle:@"OK" style:UIAlertActionStyleDefault handler:nil]];
            [ms presentViewController:done animated:YES completion:nil];
        });
    });
}

- (void)openDiagnostics {
    DiagnosticsViewController *vc = [[DiagnosticsViewController alloc] initWithBridge:_bridge];
    [self.navigationController pushViewController:vc animated:YES];
}

- (void)openCalibration {
    CalibrationViewController *vc = [[CalibrationViewController alloc] initWithBridge:_bridge];
    [self.navigationController pushViewController:vc animated:YES];
}

#pragma mark - Collaborative SLAM (C-SLAM) Device Connection UI

- (void)updateCslamButtonTitle {
    if (!_bridge.isCslamEnabled) {
        _cslamConnectItem.title = @"Connect";
        return;
    }
    auto stats = [_bridge collaborativeSlamStats];
    _cslamConnectItem.title = [NSString stringWithFormat:@"C-SLAM (%zu)", stats.discovered_peers];
}

- (void)openCslamConnectMenu {
    NSArray<NSDictionary<NSString *, id> *> *peers = [_bridge connectedCollaborativePeers];
    NSMutableString *msg = [NSMutableString string];
    if (_bridge.isCslamEnabled) {
        [msg appendFormat:@"C-SLAM ACTIVE (Bluetooth + Wi-Fi Ports 48765/48766)\nCompatible: AV Scan iOS · AV SLAM · AV Scanar · AV Scan\n"];
    } else {
        [msg appendString:@"C-SLAM OFF — Enable to discover nearby iPads/iPhones (Bluetooth + P2P Wi-Fi) and Jetson/Windows devices (LAN Wi-Fi).\n"];
    }
    if (peers.count > 0) {
        [msg appendString:@"\nDiscovered Devices:\n"];
        for (NSDictionary *p in peers) {
            BOOL aligned = [p[@"aligned"] boolValue];
            [msg appendFormat:@"• %@ [%@ · %@] — %@ (%@ KFs)\n",
                p[@"name"], p[@"platform"], p[@"app"],
                aligned ? @"ALIGNED" : @"SYNCING", p[@"keyframes"]];
        }
    } else if (_bridge.isCslamEnabled) {
        [msg appendString:@"\nSearching for peers over Bluetooth & Wi-Fi..."];
    }

    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:@"Collaborative SLAM (C-SLAM)"
                                                                   message:msg
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    sheet.popoverPresentationController.barButtonItem = _cslamConnectItem;

    MainScannerViewController * __weak weakSelf = self;
    NSString *toggleTitle = _bridge.isCslamEnabled ? @"Disconnect C-SLAM" : @"Enable C-SLAM (Bluetooth + Wi-Fi)";
    [sheet addAction:[UIAlertAction actionWithTitle:toggleTitle
                                              style:(_bridge.isCslamEnabled ? UIAlertActionStyleDestructive : UIAlertActionStyleDefault)
                                            handler:^(UIAlertAction *action) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf->_bridge setCollaborativeSlamEnabled:!strongSelf->_bridge.isCslamEnabled];
        [strongSelf updateCslamButtonTitle];
    }]];

    [sheet addAction:[UIAlertAction actionWithTitle:@"Connect Device by IP (Jetson / Windows / iOS)..."
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        [weakSelf promptConnectPeerByIp];
    }]];

    if (_bridge.isCslamEnabled) {
        [sheet addAction:[UIAlertAction actionWithTitle:@"Sync Shared Origin with Connected Peers"
                                                  style:UIAlertActionStyleDefault
                                                handler:^(UIAlertAction *action) {
            MainScannerViewController *strongSelf = weakSelf;
            if (strongSelf) [strongSelf->_bridge syncSharedOriginWithPeers];
        }]];
    }

    [sheet addAction:[UIAlertAction actionWithTitle:@"Close" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)promptConnectPeerByIp {
    UIAlertController *alert = [UIAlertController alertControllerWithTitle:@"Connect C-SLAM Device by IP"
                                                                   message:@"Enter the Wi-Fi IP of an iPad/iPhone, Jetson (AV SLAM / AV Scanar), or Windows PC (AV Scan):"
                                                            preferredStyle:UIAlertControllerStyleAlert];
    [alert addTextFieldWithConfigurationHandler:^(UITextField *tf) {
        tf.placeholder = @"e.g. 192.168.1.50 or 172.20.10.2";
        tf.keyboardType = UIKeyboardTypeNumbersAndPunctuation;
    }];

    MainScannerViewController * __weak weakSelf = self;
    [alert addAction:[UIAlertAction actionWithTitle:@"Connect"
                                              style:UIAlertActionStyleDefault
                                            handler:^(UIAlertAction *action) {
        MainScannerViewController *strongSelf = weakSelf;
        if (!strongSelf) return;
        NSString *ip = [alert.textFields.firstObject.text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
        if (ip.length > 0) {
            [strongSelf->_bridge connectCollaborativePeerByIp:ip];
            [strongSelf updateCslamButtonTitle];
        }
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)onUiRefreshTick {
    [self updateCslamButtonTitle];
    auto cloud = [_bridge latestGlobalPointCloud];
    auto traj = [_bridge currentTrajectory];
    [_renderer updatePointCloud:cloud trajectory:traj];

    auto plan = [_bridge latestFloorPlan];
    [_floorPlanView updateWithFloorPlan:plan];

    auto pkt = [_bridge currentPacketStats];
    auto qual = [_bridge latestQualityReport];
    auto autoCalib = [_bridge currentAutoCalibStatus];
    size_t loops = [_bridge loopClosureCount];

    if (_bridge.isTerrestrialStationActive) {
        double prog = [_bridge terrestrialAccumulationProgress] * 100.0;
        BOOL isStill = [_bridge isTerrestrialStationary];
        auto tState = [_bridge currentTerrestrialCaptureState];

        if (_bridge.isSlamPausedForStation) {
            // Single-shot stationary Flash Scan during Mobile SLAM (no turntable/motor needed)
            if (tState == avscan::terrestrial::TerrestrialCaptureState::STATION_COMPLETED) {
                [_bridge finalizeAndSaveTerrestrialStation];
                [_poiPhotoBtn setTitle:@"Flash Scan" forState:UIControlStateNormal];
                return;
            }
            NSString *flashState = (tState == avscan::terrestrial::TerrestrialCaptureState::ACCUMULATING_STOP)
                ? [NSString stringWithFormat:@"CAPTURING DENSE FLASH ANCHOR (%.0f%%) — HOLD STILL", prog]
                : @"HOLD SCANNER STEADY (NO MOTOR REQUIRED)";
            _hudStatusBanner.text = [NSString stringWithFormat:
                @"RIG: %@  ·  FLASH SCAN (SINGLE-SHOT)\nPTS: %zu  ·  STILL: %@\n%@",
                [_bridge activeDeviceProfileDisplayName],
                cloud.size(),
                isStill ? @"YES" : @"SETTLING",
                flashState];
            _hudMetricsLabel.text = [NSString stringWithFormat:
                @"FLASH PROGRESS: %.0f%%  ·  AUTO-RESUMES SLAM ON COMPLETE\nTAP 'COMMIT FLASH' TO FINISH EARLY",
                prog];
            return;
        }

        uint32_t stopIdx = [_bridge currentTerrestrialStopIndex];
        NSString *stateStr = @"WAITING FOR STILLNESS (HOLD STEADY)";
        if (tState == avscan::terrestrial::TerrestrialCaptureState::ACCUMULATING_STOP) {
            stateStr = [NSString stringWithFormat:@"ACCUMULATING STOP %u/6 (%.0f%%)", stopIdx + 1, prog];
        } else if (tState == avscan::terrestrial::TerrestrialCaptureState::STOP_COMPLETED) {
            stateStr = [NSString stringWithFormat:@"STOP %u/6 COMPLETE — ROTATE +60° & TAP NEXT", stopIdx + 1];
        } else if (tState == avscan::terrestrial::TerrestrialCaptureState::STATION_COMPLETED) {
            stateStr = @"ALL 6 STOPS COMPLETE — TAP FINISH STATION";
        }

        _hudStatusBanner.text = [NSString stringWithFormat:
            @"RIG: %@  ·  TERRESTRIAL STATION\nSTOP: %u/6 (%u°)  ·  PTS: %zu  ·  STILL: %@\n%@",
            [_bridge activeDeviceProfileDisplayName],
            stopIdx + 1,
            stopIdx * 60,
            cloud.size(),
            isStill ? @"YES" : @"SETTLING",
            stateStr];

        auto meta = [_bridge currentTerrestrialStationMetadata];
        _hudMetricsLabel.text = [NSString stringWithFormat:
            @"PROGRESS: %.0f%%  ·  STOPS DONE: %zu/6\nAZ COV: %.0f%%  ·  EL COV: %.0f%%",
            prog,
            meta.total_stops,
            meta.azimuth_coverage_ratio * 100.0,
            meta.elevation_coverage_ratio * 100.0];
        return;
    }

    _hudStatusBanner.text = [NSString stringWithFormat:
        @"%@ · %@ (%@)  ·  %@\nLOOPS: %zu  ·  PTS: %zu  ·  RTK: %@  ·  LOSS: %.2f%%\n%s",
        _bridge.activeProjectName ?: @"Project",
        _bridge.activeScanName ?: @"Scan 01",
        _bridge.activeScanFloorLevel ?: @"Level 01",
        [_bridge agnosticModeSummary],
        loops,
        cloud.size(),
        _bridge.gnssRtkEnabled ? @"ON" : @"OFF",
        pkt.msopPacketLossRatio() * 100.0,
        qual.operator_guidance_message.c_str()];

    if (_bridge.isScanning && autoCalib.popup_color != avscan::calibration::AutoCalibPopupColor::NONE) {
        _calibPopupCard.hidden = NO;
        UIColor *popupColor = [UIColor whiteColor];
        switch (autoCalib.popup_color) {
            case avscan::calibration::AutoCalibPopupColor::RED:
                popupColor = [AppleGlassTheme statusErr];
                break;
            case avscan::calibration::AutoCalibPopupColor::YELLOW:
                popupColor = [AppleGlassTheme statusWarn];
                break;
            case avscan::calibration::AutoCalibPopupColor::GREEN:
                popupColor = [AppleGlassTheme statusOk];
                break;
            case avscan::calibration::AutoCalibPopupColor::WHITE:
            default:
                popupColor = [UIColor whiteColor];
                break;
        }
        _calibPopupLabel.textColor = popupColor;
        _calibPopupCard.layer.borderColor = [popupColor colorWithAlphaComponent:0.75].CGColor;
        _calibPopupCard.layer.borderWidth = 1.25;
        _calibPopupLabel.text = [NSString stringWithFormat:
            @"%s\n%s",
            autoCalib.popup_title.c_str(),
            autoCalib.status_message.c_str()];
    } else {
        _calibPopupCard.hidden = YES;
    }

    double camFps = [_bridge cameraMeasuredFps];
    BOOL rgbOn = [_bridge isRgbColorizationActive];
    NSString *camSum = [_bridge cameraStatusSummary];
    NSString *camTag = _bridge.isScanning
        ? ((camFps >= 0.5)
            ? [NSString stringWithFormat:@"%@ (%.0ffps) · %@ · %@", camSum, camFps, rgbOn ? @"RGB ON" : @"RGB WAIT", [_bridge multiLidarSyncStatusSummary]]
            : [NSString stringWithFormat:@"CAM: %@ · %@", camSum, [_bridge multiLidarSyncStatusSummary]])
        : [NSString stringWithFormat:@"DRIVER: %@ · USB Cams: %lu",
           [_bridge activePrimaryLidarLabel], (unsigned long)[_bridge connectedExternalUsbCameras].count];

    _hudMetricsLabel.text = [NSString stringWithFormat:
        @"QUALITY: %.0f%% · RMSE: %.3f m · OVERLAP: %.0f%%\n%@",
        qual.overall_quality_score * 100.0,
        qual.registration_rmse_m,
        qual.scan_overlap_ratio * 100.0,
        camTag];
}

@end
