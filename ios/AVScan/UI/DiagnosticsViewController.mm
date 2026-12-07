#import "DiagnosticsViewController.h"
#import "AppleGlassTheme.h"

@implementation DiagnosticsViewController {
    AVScanCoreBridge *_bridge;
    UITextField *_sensorIpField;
    UITextField *_hostIpField;
    UITextField *_msopPortField;
    UITextField *_difopPortField;
    UITextField *_imuPortField;
    UITextView *_diagnosticLogView;
    NSTimer *_refreshTimer;
}

- (instancetype)initWithBridge:(AVScanCoreBridge *)bridge {
    self = [super init];
    if (self) {
        _bridge = bridge;
        self.title = @"Sensor Network & Diagnostics";
    }
    return self;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.view.backgroundColor = [UIColor colorWithRed:12.0/255.0 green:12.0/255.0 blue:16.0/255.0 alpha:1.0];

    auto cfg = [_bridge currentNetworkConfig];

    UIStackView *stack = [[UIStackView alloc] init];
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    stack.axis = UILayoutConstraintAxisVertical;
    stack.spacing = 10.0;
    stack.alignment = UIStackViewAlignmentFill;
    stack.distribution = UIStackViewDistributionFill;
    [self.view addSubview:stack];

    UILayoutGuide *safe = self.view.safeAreaLayoutGuide;
    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:safe.topAnchor constant:16.0],
        [stack.leadingAnchor constraintEqualToAnchor:safe.leadingAnchor constant:20.0],
        [stack.trailingAnchor constraintEqualToAnchor:safe.trailingAnchor constant:-20.0],
        [stack.bottomAnchor constraintEqualToAnchor:safe.bottomAnchor constant:-16.0]
    ]];

    _sensorIpField = [self makeFieldWithPlaceholder:@"LiDAR 1 IP (e.g. 192.168.1.200)" text:[NSString stringWithUTF8String:cfg.sensor_ip.c_str()]];
    _hostIpField = [self makeFieldWithPlaceholder:@"Host Ethernet IP (e.g. 192.168.1.102)" text:[NSString stringWithUTF8String:cfg.host_expected_ip.c_str()]];
    _msopPortField = [self makeFieldWithPlaceholder:@"LiDAR 1 Data / MSOP UDP Port (6699)" text:[NSString stringWithFormat:@"%u", cfg.msop_port]];
    _difopPortField = [self makeFieldWithPlaceholder:@"LiDAR 1 Info / DIFOP UDP Port (7788)" text:[NSString stringWithFormat:@"%u", cfg.difop_port]];
    _imuPortField = [self makeFieldWithPlaceholder:@"LiDAR 1 IMU UDP Port (6688)" text:[NSString stringWithFormat:@"%u", cfg.imu_port]];

    for (UITextField *tf in @[_sensorIpField, _hostIpField, _msopPortField, _difopPortField, _imuPortField]) {
        [tf.heightAnchor constraintEqualToConstant:36.0].active = YES;
        [stack addArrangedSubview:tf];
    }

    UIButton *probeBtn = [AppleGlassTheme createGlassButtonWithTitle:@"Save LiDAR 1 Ports & Run Multi-Sensor Probe"
                                                           baseColor:[AppleGlassTheme goldPrimary]
                                                        cornerRadius:10.0];
    [probeBtn.heightAnchor constraintEqualToConstant:46.0].active = YES;
    [probeBtn addTarget:self action:@selector(onRunProbeTapped) forControlEvents:UIControlEventTouchUpInside];
    [stack addArrangedSubview:probeBtn];

    _diagnosticLogView = [[UITextView alloc] init];
    _diagnosticLogView.editable = NO;
    _diagnosticLogView.backgroundColor = [UIColor colorWithRed:16.0/255.0 green:16.0/255.0 blue:22.0/255.0 alpha:0.88];
    _diagnosticLogView.textColor = [AppleGlassTheme statusOk];
    _diagnosticLogView.font = [UIFont monospacedSystemFontOfSize:11.5 weight:UIFontWeightRegular];
    _diagnosticLogView.layer.cornerRadius = 10.0;
    _diagnosticLogView.clipsToBounds = YES;
    [AppleGlassTheme applyGlassDoubleRimToView:_diagnosticLogView cornerRadius:10.0];
    [stack addArrangedSubview:_diagnosticLogView];

    [self onRunProbeTapped];
    _refreshTimer = [NSTimer scheduledTimerWithTimeInterval:1.0
                                                     target:self
                                                   selector:@selector(refreshLivePacketStats)
                                                   userInfo:nil
                                                    repeats:YES];
}

- (void)viewWillDisappear:(BOOL)animated {
    [super viewWillDisappear:animated];
    [_refreshTimer invalidate];
    _refreshTimer = nil;
}

- (UITextField *)makeFieldWithPlaceholder:(NSString *)placeholder text:(NSString *)text {
    UITextField *tf = [[UITextField alloc] init];
    tf.placeholder = placeholder;
    tf.text = text;
    tf.borderStyle = UITextBorderStyleRoundedRect;
    tf.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.08];
    tf.textColor = [AppleGlassTheme whiteWarm];
    tf.layer.cornerRadius = 8.0;
    tf.layer.borderWidth = 1.0;
    tf.layer.borderColor = [AppleGlassTheme glassBorderGold].CGColor;
    return tf;
}

- (void)onRunProbeTapped {
    avscan::sensors::AiryNetworkConfig cfg;
    cfg.sensor_ip = _sensorIpField.text.UTF8String;
    cfg.host_expected_ip = _hostIpField.text.UTF8String;
    cfg.msop_port = static_cast<uint16_t>([_msopPortField.text intValue]);
    cfg.difop_port = static_cast<uint16_t>([_difopPortField.text intValue]);
    cfg.imu_port = static_cast<uint16_t>([_imuPortField.text intValue]);
    [_bridge updateNetworkConfig:cfg];

    _diagnosticLogView.text = [_bridge multiSensorDiagnosticsReport];
}

- (void)refreshLivePacketStats {
    _diagnosticLogView.text = [_bridge multiSensorDiagnosticsReport];
}

@end
