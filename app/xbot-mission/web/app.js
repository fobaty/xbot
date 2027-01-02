"use strict";

// The page is a deadman, not an authority. It requests mission arming and
// sends control ticks while visible; a missing tick enters mission-side
// degraded mode instead of disarming, and releasing every input writes zero.
// The firmware still owns the arm gate and the command timeout.

const TICK_MS = 50;
const POLL_MS = 250;
const RPI_POLL_MS = 2000;
// The bench motor demand is a deadman: the page refreshes it at 10 Hz while the
// hold control is down and releases it on every loss of pointer, focus or view.
const BENCH_REFRESH_MS = 100;
// Keyboard keys ramp like the desktop console; steering stops short of full
// stick so a held turn stays controllable.
const KEYBOARD_THROTTLE_RAMP_PER_S = 1.5;
const KEYBOARD_STEER_RAMP_PER_S = 0.8;
const KEYBOARD_STEER_LIMIT = 0.6;
// The XR1 emits link statistics at about 1 Hz; three seconds of silence means
// the radio link, not just one frame, is gone.
const RADIO_STALE_MS = 3000;
const CLIENT_LINK_POLL_MS = 5000;
const WIFI_DIAG_POLL_MS = 5000;
const COLLAPSED_CARDS_KEY = "xbot.mission.collapsedCards";
const CAMERA_AUTO_ACTIVATE_KEY = "xbot.mission.cameraAutoActivate";
// Legacy browser-local keys; migrated to the mission computer once and removed.
const LEGACY_TOF_OVERLAY_KEY = "xbot.mission.tofOverlay";
const LEGACY_TOF_FILTER_KEY = "xbot.mission.tofFilter";
const LEGACY_TOF_FLIP_KEY = "xbot.mission.tofFlip";
const LEGACY_TOF_ALIGNMENT_KEY = "xbot.mission.tofAlignment";
const DEFAULT_TOF_ALIGNMENT = Object.freeze({ x: 0, y: 0, scaleX: 100, scaleY: 100 });
const DISMISSED_ALERT_KEY = "xbot.mission.dismissedAlert";
// Falls back to the desktop console's value until the first snapshot arrives.
const DEFAULT_DEADBAND = 0.06;
// The Pico faults outside the configured tilt limit (about 12 degrees), so a
// 30-degree pitch window keeps the horizon motion readable without clipping
// the ladder against the bank scale on a phone-width canvas.
const HORIZON_RANGE_DEG = 30;

const el = (id) => document.getElementById(id);
const ui = {
  login: el("login"),
  loginForm: el("login-form"),
  loginError: el("login-error"),
  password: el("password"),
  app: el("app"),
  driveView: el("drive-view"),
  settingsView: el("settings-view"),
  robotName: el("robot-name"),
  version: el("version"),
  statusChip: el("status-chip"),
  hudArm: el("hud-arm"),
  hudHome: el("hud-home"),
  hudMap: el("hud-map"),
  hudNav: el("hud-nav"),
  linkChip: el("link-chip"),
  mbChip: el("mb-chip"),
  radioChip: el("radio-chip"),
  routerChip: el("router-chip"),
  apChip: el("ap-chip"),
  webChip: el("web-chip"),
  sleep: el("sleep"),
  recChip: el("rec-chip"),
  packVoltage: el("pack-voltage"),
  packCurrent: el("pack-current"),
  packCurrentUnit: el("pack-current-unit"),
  stop: el("stop"),
  logout: el("logout"),
  arm: el("arm"),
  disarm: el("disarm"),
  rejection: el("rejection"),
  linkWarning: el("link-warning"),
  tuningState: el("tuning-state"),
  tuningHeadSummary: el("tuning-head-summary"),
  tuningSummary: el("tuning-summary"),
  tuningTiltGains: el("tuning-tilt-gains"),
  tuningSpeedGains: el("tuning-speed-gains"),
  tuningTuneActive: el("tuning-tune-active"),
  tuningDriveSpeed: el("tuning-drive-speed"),
  tuningDriveTilt: el("tuning-drive-tilt"),
  tuningSpeedLimit: el("tuning-speed-limit"),
  tuningIntegralLimit: el("tuning-integral-limit"),
  tuningSteeringGain: el("tuning-steering-gain"),
  tuningMainboardScale: el("tuning-mainboard-scale"),
  tuningWheelTiltLimits: el("tuning-wheel-tilt-limits"),
  tuningDeadband: el("tuning-deadband"),
  tuningArmGate: el("tuning-arm-gate"),
  tuningArmSettle: el("tuning-arm-settle"),
  tuningTofGate: el("tuning-tof-gate"),
  tuningHomeTrim: el("tuning-home-trim"),
  tuningHomeBaseline: el("tuning-home-baseline"),
  tuningHomeState: el("tuning-home-state"),
  tuningImuProfile: el("tuning-imu-profile"),
  tuningImuLevels: el("tuning-imu-levels"),
  homeCalibrate: el("home-calibrate"),
  homeRestore: el("home-restore"),
  homeStatus: el("home-status"),
  homeSummary: el("home-summary"),
  homePhase: el("home-phase"),
  imuState: el("imu-state"),
  imuSummary: el("imu-summary"),
  imuGyro: el("imu-gyro"),
  imuGyroReadout: el("imu-gyro-readout"),
  imuLevelGyro: el("imu-level-gyro"),
  imuLevelAccel: el("imu-level-accel"),
  imuLevelSys: el("imu-level-sys"),
  imuLevelMag: el("imu-level-mag"),
  imuPipsGyro: el("imu-pips-gyro"),
  imuPipsAccel: el("imu-pips-accel"),
  imuPipsSys: el("imu-pips-sys"),
  imuPipsMag: el("imu-pips-mag"),
  imuGyroValue: el("imu-gyro-value"),
  imuAccelValue: el("imu-accel-value"),
  imuSysValue: el("imu-sys-value"),
  imuMagValue: el("imu-mag-value"),
  imuProgressBar: el("imu-progress-bar"),
  imuProgress: el("imu-progress"),
  imuGuide: el("imu-guide"),
  imuSteps: el("imu-steps"),
  imuStepGyro: el("imu-step-gyro"),
  imuStepAccel: el("imu-step-accel"),
  imuStepVerify: el("imu-step-verify"),
  imuHint: el("imu-hint"),
  imuStart: el("imu-start"),
  lease: el("lease"),
  webRtt: el("web-rtt"),
  tickGap: el("tick-gap"),
  leaseMs: el("lease-ms"),
  throttle: el("throttle"),
  steer: el("steer"),
  forward: el("forward"),
  wheelLGauge: el("wheel-l-gauge"),
  wheelL: el("wheel-l"),
  wheelLMark: el("wheel-l-mark"),
  wheelRGauge: el("wheel-r-gauge"),
  wheelR: el("wheel-r"),
  wheelRMark: el("wheel-r-mark"),
  tofState: el("tof-state"),
  tofGrid: el("tof-grid"),
  tofNearest: el("tof-nearest"),
  tofValid: el("tof-valid"),
  tofAge: el("tof-age"),
  tofGate: el("tof-gate"),
  tofOverlayToggle: el("camera-tof-overlay"),
  tofFlipToggle: el("camera-tof-flip"),
  tofFilterToggle: el("camera-tof-filter"),
  tofCalSummary: el("tof-cal-summary"),
  tofCalX: el("tof-cal-x"),
  tofCalY: el("tof-cal-y"),
  tofCalScaleX: el("tof-cal-scale-x"),
  tofCalScaleY: el("tof-cal-scale-y"),
  tofCalXValue: el("tof-cal-x-value"),
  tofCalYValue: el("tof-cal-y-value"),
  tofCalScaleXValue: el("tof-cal-scale-x-value"),
  tofCalScaleYValue: el("tof-cal-scale-y-value"),
  tofCalReset: el("tof-cal-reset"),
  tofOverlayStatus: el("tof-overlay-status"),
  lidarState: el("lidar-state"),
  lidarAge: el("lidar-age"),
  lidarCoverage: el("lidar-coverage"),
  lidarFps: el("lidar-fps"),
  lidarRevolutions: el("lidar-revolutions"),
  lidarCrc: el("lidar-crc"),
  lidarSkipped: el("lidar-skipped"),
  lidarImplausible: el("lidar-implausible"),
  lidarReconnects: el("lidar-reconnects"),
  lidarNote: el("lidar-note"),
  navState: el("nav-state"),
  navPose: el("nav-pose"),
  navGoal: el("nav-goal"),
  navPath: el("nav-path"),
  navWheels: el("nav-wheels"),
  navSteps: el("nav-steps"),
  navHolds: el("nav-holds"),
  navScan: el("nav-scan"),
  navMap: el("nav-map"),
  navX: el("nav-x"),
  navY: el("nav-y"),
  navAdd: el("nav-add"),
  navClear: el("nav-clear"),
  navRoute: el("nav-route"),
  navPoseX: el("nav-pose-x"),
  navPoseY: el("nav-pose-y"),
  navPoseYaw: el("nav-pose-yaw"),
  navPoseSet: el("nav-pose-set"),
  navPoseNote: el("nav-pose-note"),
  navGo: el("nav-go"),
  navArm: el("nav-arm"),
  navDisarm: el("nav-disarm"),
  navStopAll: el("nav-stop-all"),
  navNote: el("nav-note"),
  navCanvas: el("nav-canvas"),
  navMapNote: el("nav-map-note"),
  navMapSelect: el("nav-map-select"),
  navMapRefresh: el("nav-map-refresh"),
  navMapLoad: el("nav-map-load"),
  navMapDelete: el("nav-map-delete"),
  navMapSelectStatus: el("nav-map-select-status"),
  navMatch: el("nav-match"),
  navPrior: el("nav-prior"),
  navAnchor: el("nav-anchor"),
  navReloc: el("nav-reloc"),
  nav3dToggle: el("nav-3d-toggle"),
  navFit: el("nav-fit"),
  navZoomOut: el("nav-zoom-out"),
  navZoomIn: el("nav-zoom-in"),
  mappingState: el("mapping-state"),
  mappingTracking: el("mapping-tracking"),
  mappingMode: el("mapping-mode"),
  mappingModeSelect: el("mapping-mode-select"),
  mappingGridSelect: el("mapping-grid-select"),
  mappingConfigApply: el("mapping-config-apply"),
  mappingConfigStatus: el("mapping-config-status"),
  mappingPose: el("mapping-pose"),
  mappingScans: el("mapping-scans"),
  mappingSkipped: el("mapping-skipped"),
  mappingOccupied: el("mapping-occupied"),
  mappingFree: el("mapping-free"),
  mappingOutside: el("mapping-outside"),
  mappingRays: el("mapping-rays"),
  mappingTrackMatched: el("mapping-track-matched"),
  mappingTrackRejected: el("mapping-track-rejected"),
  mappingTrackRms: el("mapping-track-rms"),
  mappingTrackInliers: el("mapping-track-inliers"),
  mappingTrackCorrection: el("mapping-track-correction"),
  mappingTrackOffset: el("mapping-track-offset"),
  mappingTrackStatus: el("mapping-track-status"),
  mappingCanvas: el("mapping-canvas"),
  mappingNote: el("mapping-note"),
  mappingToggle: el("mapping-toggle"),
  mapping3dToggle: el("mapping-3d-toggle"),
  mappingHeightCells: el("mapping-height-cells"),
  mappingHeightLayers: el("mapping-height-layers"),
  mappingHeightRange: el("mapping-height-range"),
  mappingFit: el("mapping-fit"),
  mappingZoomOut: el("mapping-zoom-out"),
  mappingZoomIn: el("mapping-zoom-in"),
  mappingControlStatus: el("mapping-control-status"),
  mappingSaveStatus: el("mapping-save-status"),
  authConsole: el("auth-console"),
  authRadio: el("auth-radio"),
  authMission: el("auth-mission"),
  stick: el("stick"),
  horizon: el("horizon"),
  compass: el("compass"),
  heading: el("heading"),
  attitude: el("attitude"),
  detailLine: el("detail-line"),
  alertBanner: el("alert-banner"),
  alertText: el("alert-text"),
  alertDismiss: el("alert-dismiss"),
  logList: el("log-list"),
  logStatus: el("log-status"),
  logLive: el("log-live"),
  logTelemetry: el("log-telemetry"),
  logClear: el("log-clear"),
  logHistoryStatus: el("log-history-status"),
  logRange: el("log-range"),
  logRangeCustom: el("log-range-custom"),
  logRangeFrom: el("log-range-from"),
  logRangeTo: el("log-range-to"),
  logRangeApply: el("log-range-apply"),
  logSummary: el("log-summary"),
  logChart: el("log-chart"),
  logChartScroll: el("log-chart-scroll"),
  logHistoryNote: el("log-history-note"),
  logModes: el("log-modes"),
  logEvents: el("log-events"),
  logEventsStatus: el("log-events-status"),
  interfaces: el("interfaces"),
  netSummary: el("net-summary"),
  netHeadSummary: el("net-head-summary"),
  netList: el("net-list"),
  netScan: el("net-scan"),
  netSsid: el("net-ssid"),
  netPassword: el("net-password"),
  netConnect: el("net-connect"),
  netStatus: el("net-status"),
  apClients: el("ap-clients"),
  apClientsCount: el("ap-clients-count"),
  profiles: el("profiles"),
  profilesStatus: el("profiles-status"),
  wifiDiagBadge: el("wifi-diag-badge"),
  wifiDiagRescan: el("wifi-diag-rescan"),
  wifiDiagRefresh: el("wifi-diag-refresh"),
  wifiDiagSummary: el("wifi-diag-summary"),
  wifiDiagError: el("wifi-diag-error"),
  wifiDiagLinkStatus: el("wifi-diag-link-status"),
  wifiDiagLink: el("wifi-diag-link"),
  wifiDiagInterference: el("wifi-diag-interference"),
  wifiDiagTrafficStatus: el("wifi-diag-traffic-status"),
  wifiDiagTraffic: el("wifi-diag-traffic"),
  wifiDiagRadios: el("wifi-diag-radios"),
  wifiDiagApsCount: el("wifi-diag-aps-count"),
  wifiDiagMonitorStatus: el("wifi-diag-monitor-status"),
  wifiDiagMonitor: el("wifi-diag-monitor"),
  wifiDiagMonitorHint: el("wifi-diag-monitor-hint"),
  wifiDiagAps: el("wifi-diag-aps"),
  wifiDiagIssues: el("wifi-diag-issues"),
  benchState: el("bench-state"),
  benchSummary: el("bench-summary"),
  benchMotorStatus: el("bench-motor-status"),
  benchSpeedLimit: el("bench-speed-limit"),
  benchHoldSettle: el("bench-hold-settle"),
  benchTuneActive: el("bench-tune-active"),
  benchThrottle: el("bench-throttle"),
  benchSteer: el("bench-steer"),
  benchMotorHold: el("bench-motor-hold"),
  benchMotorOff: el("bench-motor-off"),
  benchMotorMessage: el("bench-motor-message"),
  benchTiltKp: el("bench-tilt-kp"),
  benchTiltKi: el("bench-tilt-ki"),
  benchTiltKd: el("bench-tilt-kd"),
  benchSpeedKp: el("bench-speed-kp"),
  benchSpeedKi: el("bench-speed-ki"),
  benchSpeedKd: el("bench-speed-kd"),
  benchTuneApply: el("bench-tune-apply"),
  benchTuneRestore: el("bench-tune-restore"),
  benchTuneMessage: el("bench-tune-message"),
  benchError: el("bench-error"),
  swdState: el("swd-state"),
  swdSummary: el("swd-summary"),
  swdTargets: el("swd-targets"),
  swdCore: el("swd-core"),
  swdFlash: el("swd-flash"),
  mbState: el("mb-state"),
  mbStatus: el("mb-status"),
  mbFeedback: el("mb-feedback"),
  mbBoard: el("mb-board"),
  mbBattery: el("mb-battery"),
  mbPosition: el("mb-position"),
  mbPose: el("mb-pose"),
  radioState: el("radio-state"),
  radioSummary: el("radio-summary"),
  radioLink: el("radio-link"),
  radioMap: el("radio-map"),
  radioAxes: el("radio-axes"),
  radioRange: el("radio-range"),
  radioArm: el("radio-arm"),
  radioReceiver: el("radio-receiver"),
  radioFailsafe: el("radio-failsafe"),
  radioChannels: el("radio-channels"),
  swdStatus: el("swd-status"),
  swdRefresh: el("swd-refresh"),
  rpiState: el("rpi-state"),
  rpiSummary: el("rpi-summary"),
  rpiHostname: el("rpi-hostname"),
  rpiModel: el("rpi-model"),
  rpiOs: el("rpi-os"),
  rpiKernel: el("rpi-kernel"),
  rpiUptime: el("rpi-uptime"),
  rpiLoad: el("rpi-load"),
  rpiCpu: el("rpi-cpu"),
  rpiTemperature: el("rpi-temperature"),
  rpiMemory: el("rpi-memory"),
  rpiSwap: el("rpi-swap"),
  rpiDisk: el("rpi-disk"),
  rpiShutdown: el("rpi-shutdown"),
  rpiStatus: el("rpi-status"),
  rpiError: el("rpi-error"),
  devicesState: el("devices-state"),
  devicesSummary: el("devices-summary"),
  devicesScan: el("devices-scan"),
  devicesGaugeTest: el("devices-gauge-test"),
  devicesStatus: el("devices-status"),
  devicesGaugeBadge: el("devices-gauge-badge"),
  devicesGaugeSummary: el("devices-gauge-summary"),
  devicesGaugeReads: el("devices-gauge-reads"),
  devicesGaugeLatency: el("devices-gauge-latency"),
  devicesGaugeVoltage: el("devices-gauge-voltage"),
  devicesGaugeErrors: el("devices-gauge-errors"),
  devicesBuses: el("devices-buses"),
  devicesError: el("devices-error"),
  gaugeState: el("gauge-state"),
  gaugeSummary: el("gauge-summary"),
  gaugePolling: el("gauge-polling"),
  gaugeVoltage: el("gauge-voltage"),
  gaugeCurrent: el("gauge-current"),
  gaugeAverageCurrent: el("gauge-average-current"),
  gaugePower: el("gauge-power"),
  gaugeSoc: el("gauge-soc"),
  gaugeRemaining: el("gauge-remaining"),
  gaugeFullCapacity: el("gauge-full-capacity"),
  gaugeTemperature: el("gauge-temperature"),
  gaugeFlags: el("gauge-flags"),
  gaugeError: el("gauge-error"),
  gaugeVoltageChart: el("gauge-voltage-chart"),
  gaugeCurrentChart: el("gauge-current-chart"),
  gaugeVoltageYAxis: el("gauge-voltage-yaxis"),
  gaugeCurrentYAxis: el("gauge-current-yaxis"),
  gaugeChartScroll: el("gauge-chart-scroll"),
  gaugeRange: el("gauge-range"),
  gaugeRangeCustom: el("gauge-range-custom"),
  gaugeRangeFrom: el("gauge-range-from"),
  gaugeRangeTo: el("gauge-range-to"),
  gaugeRangeApply: el("gauge-range-apply"),
  gaugeHistoryStatus: el("gauge-history-status"),
  gaugeHistoryNote: el("gauge-history-note"),
  gaugeCharged: el("gauge-charged"),
  gaugeDischarged: el("gauge-discharged"),
  audioState: el("audio-state"),
  audioSummary: el("audio-summary"),
  audioDevice: el("audio-device"),
  audioLevelText: el("audio-level-text"),
  audioSpeech: el("audio-speech"),
  audioFrames: el("audio-frames"),
  audioRestarts: el("audio-restarts"),
  audioLevel: el("audio-level"),
  audioGain: el("audio-gain"),
  audioGainValue: el("audio-gain-value"),
  audioVad: el("audio-vad"),
  audioVadValue: el("audio-vad-value"),
  audioTuningSave: el("audio-tuning-save"),
  audioTuningReset: el("audio-tuning-reset"),
  audioTuningStatus: el("audio-tuning-status"),
  audioSeconds: el("audio-seconds"),
  audioRecord: el("audio-record"),
  audioStatus: el("audio-status"),
  audioPlaybackStatus: el("audio-playback-status"),
  audioVolume: el("audio-volume"),
  audioVolumeValue: el("audio-volume-value"),
  audioVolumeStatus: el("audio-volume-status"),
  audioSpeechVolume: el("audio-speech-volume"),
  audioSpeechVolumeValue: el("audio-speech-volume-value"),
  audioSpeechVolumeStatus: el("audio-speech-volume-status"),
  audioRadioUrl: el("audio-radio-url"),
  audioRadioPlay: el("audio-radio-play"),
  audioRadioStop: el("audio-radio-stop"),
  audioPhraseInput: el("audio-phrase-input"),
  audioPhraseAdd: el("audio-phrase-add"),
  audioPhrasesStatus: el("audio-phrases-status"),
  audioPhraseList: el("audio-phrase-list"),
  audioPlaybackError: el("audio-playback-error"),
  audioClip: el("audio-clip"),
  clipsStatus: el("clips-status"),
  clipList: el("clip-list"),
  audioError: el("audio-error"),
  cameraState: el("camera-state"),
  cameraSummary: el("camera-summary"),
  cameraStream: el("camera-stream"),
  cameraPlaceholder: el("camera-placeholder"),
  cameraToggle: el("camera-toggle"),
  cameraAutoActivate: el("camera-auto-activate"),
  cameraSnapshot: el("camera-snapshot"),
  cameraRotation: el("camera-rotation"),
  cameraLastSnapshot: el("camera-last-snapshot"),
  cameraActionStatus: el("camera-action-status"),
  cameraAdvisory: el("camera-advisory"),
  cameraDetail: el("camera-detail"),
  cameraEventCount: el("camera-event-count"),
  cameraError: el("camera-error"),
  cameraSettingsState: el("camera-settings-state"),
  cameraSettingsSummary: el("camera-settings-summary"),
  cameraSettingsDevice: el("camera-settings-device"),
  cameraSettingsFormat: el("camera-settings-format"),
  cameraSettingsStream: el("camera-settings-stream"),
  cameraSettingsRotation: el("camera-settings-rotation"),
  cameraSettingsEvents: el("camera-settings-events"),
  cameraSettingsTofFlip: el("camera-settings-tof-flip"),
  cameraSettingsAdvisory: el("camera-settings-advisory"),
  cameraSettingsStorage: el("camera-settings-storage"),
  cameraSettingsSnapshot: el("camera-settings-snapshot"),
  cameraSettingsRotate: el("camera-settings-rotate"),
  cameraSettingsRefresh: el("camera-settings-refresh"),
  cameraSettingsStatus: el("camera-settings-status"),
  cameraSnapshotsStatus: el("camera-snapshots-status"),
  cameraSnapshotList: el("camera-snapshot-list"),
  cameraSettingsError: el("camera-settings-error"),
  motionRecState: el("motion-rec-state"),
  motionRecSummary: el("motion-rec-summary"),
  motionRecPath: el("motion-rec-path"),
  motionRecWritten: el("motion-rec-written"),
  motionRecSize: el("motion-rec-size"),
  motionRecDropped: el("motion-rec-dropped"),
  motionRecDuration: el("motion-rec-duration"),
  motionRecFrame: el("motion-rec-frame"),
  motionRecHold: el("motion-rec-hold"),
  motionRecHash: el("motion-rec-hash"),
  motionRecMount: el("motion-rec-mount"),
  motionRecToggle: el("motion-rec-toggle"),
  motionRecAutoActivate: el("motion-rec-auto-activate"),
  motionRecStatus: el("motion-rec-status"),
  motionRecError: el("motion-rec-error"),
  motionAnalysisState: el("motion-analysis-state"),
  motionAnalysisSummary: el("motion-analysis-summary"),
  motionAnalysisRun: el("motion-analysis-run"),
  motionAnalysisPrevious: el("motion-analysis-previous"),
  motionAnalysisDuration: el("motion-analysis-duration"),
  motionAnalysisPitch: el("motion-analysis-pitch"),
  motionAnalysisTracking: el("motion-analysis-tracking"),
  motionAnalysisBattery: el("motion-analysis-battery"),
  motionAnalysisFindingsCount: el("motion-analysis-findings-count"),
  motionAnalysisRules: el("motion-analysis-rules"),
  motionAnalysisDiff: el("motion-analysis-diff"),
  motionAnalysisError: el("motion-analysis-error"),
  motionAnalysisFindings: el("motion-analysis-findings"),
  diagState: el("diag-state"),
  diagRate: el("diag-rate"),
  diagSummary: el("diag-summary"),
  diagRefusalAge: el("diag-refusal-age"),
  diagRefusal: el("diag-refusal"),
  diagReleaseAge: el("diag-release-age"),
  diagRelease: el("diag-release"),
  diagRuntime: el("diag-runtime"),
  diagActiveStatus: el("diag-active-status"),
  diagActive: el("diag-active"),
  diagRecentStatus: el("diag-recent-status"),
  diagRecent: el("diag-recent"),
  diagEventsStatus: el("diag-events-status"),
  diagEvents: el("diag-events"),
  diagLog: el("diag-log"),
  noiseState: el("noise-state"),
  noiseSummary: el("noise-summary"),
  noiseElapsed: el("noise-elapsed"),
  noiseRows: el("noise-rows"),
  noiseRange: el("noise-range"),
  noiseSpeech: el("noise-speech"),
  noiseEvents: el("noise-events"),
  noiseHours: el("noise-hours"),
  noiseToggle: el("noise-toggle"),
  noiseDownload: el("noise-download"),
  noiseEventLink: el("noise-event-link"),
  noiseChart: el("noise-chart"),
  noiseChartScroll: el("noise-chart-scroll"),
  noiseChartNote: el("noise-chart-note"),
  noiseStatus: el("noise-status"),
  noiseError: el("noise-error"),
  noiseList: el("noise-list"),
  noiseListStatus: el("noise-list-status"),
  noiseLive: el("noise-live"),
  settings: el("settings"),
  clock: el("clock"),
};

let snapshot = null;
// Per-channel extremes since the page loaded, sampled from the 5 Hz monitor.
// This is the calibration aid for `[radio]` endpoints; it never feeds control.
let radioChannelRange = null;
let loggedIn = false;
let controlActive = false;
let navEngaged = false;
// Waypoints clicked or typed locally and not yet sent with Go.
let navPendingRoute = [];
let navMap = null;
let navBitmap = null;
let navMapKey = "";
let navMapLoading = false;
let navMapRetryAt = 0;
let navMapFiles = [];
let navMapFilesDirectory = "";
let navMapFilesLoaded = false;
let navMapFilesLoading = false;
let navMapFilesRetryAt = 0;
let navMapSelection = "";
let navMapSwitchBusy = false;
let navMapDeleteBusy = false;
let navMapSwitchError = "";
let navViewport = null;
let navDrag = null;
let navBounds = null;
let navSuppressClickAt = 0;
let nav3dEnabled = false;
let nav3dCamera = null;
let nav3dData = null;
let mappingConfigBusy = false;
let mappingConfigError = "";
let mappingConfigDirty = false;
let mappingMap = null;
let mappingBitmap = null;
let mappingMotionBitmap = null;
let mapping3dEnabled = false;
let mapping3dCamera = null;
let mapping3dData = null;
let mappingMapRevision = -1;
let mappingMapLoading = false;
let mappingMapRetryAt = 0;
let mappingMapFetchedAt = 0;
let mappingMapError = "";
let mappingViewport = null;
let mappingDrag = null;
let mappingAction = "";
let mappingActionError = "";
let tickInFlight = false;
let pollTimer = null;
let tickTimer = null;
let clockTimer = null;
let networkTimer = null;
let wifiDiagTimer = null;
let wifiDiagInFlight = false;
let wifiDiagRescanning = false;
let wifiDiagMonitorScanning = false;
let rpiTimer = null;
let rpiInFlight = false;
let rpiShutdownBusy = false;
let rpiShutdownRequested = false;
let rpiShutdownRefused = false;
let devicesScanInFlight = false;
let devicesGaugeInFlight = false;
let gaugeTimer = null;
let gaugePollingBusy = false;
let gaugePollingConfigured = true;
let audioTimer = null;
let cameraTimer = null;
let logTimer = null;
let snapshotAt = 0;
let serverLost = false;
let clientRttMs = null;
let clientSignal = null;
let clientLinkTimer = null;
// Accepted-tick aborts and the round-trip samples, both for the control-link
// diagnostics. A failed poll already marks the page stale; the counters show
// the browser-to-Pi path stalling before degraded mode even starts.
let tickAborts = 0;
let lastAbortAt = null;
// Consecutive aborted ticks drive the live link warning; the cumulative counter
// stays with the diagnostics row.
let tickAbortStreak = 0;
let linkDegradedWasActive = false;
let linkRestoredNoticeUntil = 0;
// One debug-port attach at a time; the endpoint itself is slow.
let swdInFlight = false;
// The gauge snapshot feeds the header readout on every view and the Settings
// page; a slow I2C read must not stack requests. The history chart is fetched
// less often than the live registers because the background sampler only adds
// a point every few seconds.
let gaugeInFlight = false;
// TEMP(stm32-pack-header): BQ34Z100-G1 is absent, so the header falls back to
// the STM32 reading forwarded by the Pico. A working gauge always wins; remove
// this flag with renderStm32PackReadout and its calls when the gauge is back.
let stm32PackFallback = false;
let gaugeHistoryInFlight = false;
let gaugeHistoryPending = false;
let gaugeHistoryAt = 0;
let gaugeHistoryData = null;
let gaugeHistoryFromMs = null;
let gaugeHistoryToMs = null;
let gaugeChartFollow = true;
// The capture status is polled while Settings is open; a record request holds
// this flag so a second click cannot race the one-clip-at-a-time backend.
let audioInFlight = false;
let audioRecording = false;
let cameraPollInFlight = false;
let cameraBusy = false;
let cameraRotationBusy = false;
let cameraSnapshotBusy = false;
let cameraEventsBusy = false;
let cameraPreviewActive = false;
let cameraAutoActivate = loadCameraAutoActivate();
// One automatic activation per open-card session; manual stop or error stays put
// until the card or checkbox is toggled again.
let cameraAutoArmed = true;
let cameraStopPending = false;
let cameraSnapshotsInFlight = null;
let cameraSnapshotsAgain = false;
let cameraSnapshotsAt = 0;
let cameraSnapshotsSignature = "";
let cameraLastSnapshot = null;
let cameraData = null;
let noiseBusy = false;
let motionRecordingBusy = false;
let motionAutoActivateBusy = false;
// The saved-clip library is fetched on demand and after mutations; a fetch
// already in flight queues one more pass so a rename never shows stale rows.
let clipsRefreshInFlight = null;
let clipsRefreshAgain = false;
let activeClipName = null;
let lastClipSeen = null;
// Runtime audio tuning is edited with sliders; the poll must not overwrite a
// value the operator has moved but not applied yet.
let audioTuningDirty = false;
let audioTuningBusy = false;
let audioDeviceEnabled = false;
let audioOutputEnabled = false;
const audioVolumeControls = [];
let audioPlaybackBusy = false;
let audioRadioUrlDirty = false;
let audioPhraseSignature = "";
const audioDefaults = { gainDb: 0, vadDbfs: -45 };
// Bench motor requests are serialized so a motion refresh already in flight
// always completes before the release OFF request reaches the service.
let benchMotorHeld = false;
let benchMotorTimer = null;
let benchMotorInFlight = false;
let benchMotorChain = Promise.resolve();
let benchTuneDirty = false;
let benchTuneBusy = false;
let benchTuneKey = "";
// The noise chart redraws from a downsampled timeline. Fetch it only when the
// row count moves, and keep the view pinned to the newest row unless the
// operator scrolled back into the session.
let noiseChartName = null;
let noiseChartRows = -1;
let noiseChartAt = 0;
let noiseChartData = null;
let noiseChartEvents = [];
let noiseChartFollow = true;
// A saved noise log chosen with View is pinned; null follows the current or
// last live session, so a new recording starts charting itself.
let noisePinnedName = null;
let latestNoise = null;
let lastNoiseSessionKey = null;
let noiseListRefreshInFlight = null;
let noiseListRefreshAgain = false;
// Cap the duration select was last trimmed to, so the poll does not rewrite
// the option list every 500 ms.
let audioCapApplied = null;
const rttHistory = [];
let logCursor = 0;
let logLive = true;
let logIncludeTelemetry = false;
// The durable mission log history is fetched on demand and while live is on;
// one in-flight request queues a refresh so a quick period change shows the
// periods the operator asked for, newest last.
let logHistoryInFlight = false;
let logHistoryPending = false;
let logHistoryAt = 0;
let logHistoryData = null;
let logHistoryFromMs = null;
let logHistoryToMs = null;
let logChartFollow = true;
// The most recent warning or error event, kept so the banner can explain why
// control stopped without the operator digging through the live log.
let lastStop = null;
// The ToF overlay is drawn over the live camera image. Its switches and
// calibration are stored on the mission computer so every browser sees the
// same overlay; the gate itself runs on the Pico regardless of what is drawn.
let tofOverlayEnabled = true;
let tofFloorFilter = true;
let tofFlipped = false;
let tofAlignment = { ...DEFAULT_TOF_ALIGNMENT };
let tofSettingsLoaded = false;
let tofSettingsInFlight = false;
let tofSettingsAt = 0;
let tofSettingsDirty = false;
let tofSettingsRevision = 0;
let tofSaveTimer = null;
let tofSaveInFlight = false;
let tofSaveQueued = false;
let lastTofFrame = { tof: null, fresh: false };
// Dismissal is tied to the exact stop reason, not to the banner. The live log
// replays its tail after a reload, so a dismissed control warning would otherwise
// come back as if it had just happened.
let alertDismissedKey = loadDismissedAlertKey();
// Text the mission link asked for, so a recovered link can take it back without
// wiping an unrelated refusal line.
let linkRejection = "";
const stick = { x: 0, y: 0, pointer: null };
const keys = new Set();
let keyboardAt = 0;
// The BNO055 calibration guide is browser state: the Pico owns CALIB_STAT and
// the flash profile, while the page only walks the operator through the two
// required levels. The mini gyro integrates the 10 Hz DETAIL rates for display
// and never feeds the arm gate or a setpoint.
let imuGuideStarted = false;
const imuGyroAngle = { pitch: 0, roll: 0, yaw: 0 };
const imuGyroRates = { x: 0, y: 0, z: 0 };
let imuGyroFresh = false;
let imuGyroRaf = 0;
let imuGyroLastPaint = 0;
const IMU_MOVING_RATE_DEG_S = 8;

const LOG_POLL_MS = 500;
const LOG_DOM_LIMIT = 400;
// The archive scan is heavy on the Pi Zero. Relative periods refresh on a
// slow cadence; "all" and custom periods only refresh when the operator asks
// for them, because they read every rotated file.
const LOG_HISTORY_POLL_MS = 30000;
// The history query already caps returned events; keep the DOM bounded if a
// period still contains many warnings and state changes.
const LOG_EVENTS_DOM_LIMIT = 400;
// A stuck request must not hold the single in-flight slot forever: without
// this timeout one Wi-Fi stall would stop ticks until reload, so the service
// would not see recovery until the stalled request fails. Staying below the
// 600 ms mission authority window in robot.toml lets the 50 ms cadence retry
// promptly; after the first tick the service already holds degraded authority
// and keeps the arm heartbeat alive until ticks resume.
const TICK_TIMEOUT_MS = 250;

// ---------------------------------------------------------------- transport

async function api(path, options = {}) {
  const response = await fetch(path, {
    credentials: "same-origin",
    cache: "no-store",
    headers: options.body ? { "Content-Type": "application/json" } : undefined,
    ...options,
  });
  if (response.status === 401) {
    // A rejected login is not an expired session: resetting the form there
    // would clear the field while the operator is still typing.
    if (path !== "/api/login") showLogin("Session expired; sign in again.");
    throw new Error("unauthorized");
  }
  if (response.status === 204) return null;
  const text = await response.text();
  const body = text ? JSON.parse(text) : null;
  if (!response.ok) {
    const error = new Error(body && body.error ? body.error : `request failed (${response.status})`);
    error.status = response.status;
    throw error;
  }
  return body;
}

async function boot() {
  setupCollapsibleCards();
  setupSettingsLayout();
  setupDriveLayout();
  bindEvents();
  updateClock();
  clearInterval(clockTimer);
  clockTimer = setInterval(updateClock, 1000);
  try {
    setSnapshot(await api("/api/state"));
    enterApp();
  } catch (error) {
    if (error.message !== "unauthorized") showLogin("");
  }
}

function updateClock() {
  const now = new Date();
  const pad = (value) => String(value).padStart(2, "0");
  ui.clock.textContent = `${pad(now.getHours())}:${pad(now.getMinutes())}:${pad(now.getSeconds())}`;
  ui.clock.dateTime = now.toISOString();
  ui.clock.title = "Local system time: " + now.toLocaleString();
}

function enterApp() {
  loggedIn = true;
  ui.login.classList.add("hidden");
  ui.app.classList.remove("hidden");
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  pollTimer = setInterval(poll, POLL_MS);
  tickTimer = setInterval(sendTick, TICK_MS);
  startLog();
  clearInterval(networkTimer);
  networkTimer = setInterval(() => {
    if (document.visibilityState === "visible" && settingsVisible()) refreshInterfaces();
  }, 20000);
  clearInterval(wifiDiagTimer);
  wifiDiagTimer = setInterval(() => {
    if (document.visibilityState === "visible" && settingsVisible()) refreshWifiDiagnostics();
  }, WIFI_DIAG_POLL_MS);
  clearInterval(rpiTimer);
  rpiTimer = setInterval(() => {
    if (document.visibilityState === "visible" && settingsVisible()) refreshRpi();
  }, RPI_POLL_MS);
  clearInterval(gaugeTimer);
  gaugeTimer = setInterval(() => {
    if (document.visibilityState === "visible") refreshGauge();
  }, 2000);
  clearInterval(audioTimer);
  audioTimer = setInterval(() => {
    if (document.visibilityState === "visible" && settingsVisible()) refreshAudio();
  }, 500);
  clearInterval(cameraTimer);
  cameraTimer = setInterval(() => {
    if (document.visibilityState === "visible") {
      refreshCamera();
      refreshTofOverlaySettings();
    }
  }, 1000);
  route();
  clearInterval(clientLinkTimer);
  clientLinkTimer = setInterval(refreshClientLink, CLIENT_LINK_POLL_MS);
  refreshClientLink();
  refreshGauge();
  refreshCamera();
  refreshTofOverlaySettings(true);
  poll();
}

// The settings view is a separate page in the same document: the URL keeps the
// choice, and leaving the drive view releases the virtual stick so a background
// tab cannot keep commanding through a hidden control.
function settingsVisible() {
  return !ui.settingsView.classList.contains("hidden");
}

function route() {
  if (!loggedIn) return;
  showView(location.hash === "#settings" ? "settings" : "drive");
}

function showView(view) {
  const settings = view === "settings";
  ui.driveView.classList.toggle("hidden", settings);
  ui.settingsView.classList.toggle("hidden", !settings);
  ui.settings.textContent = settings ? "Drive" : "Settings";
  ui.settings.classList.toggle("to-drive", settings);
  if (settings) {
    stopCameraPreview(false);
    maybeAutoActivateCamera();
    cameraSnapshotsAt = 0;
    controlActive = false;
    resetStick();
    layoutSettingsCards();
    refreshInterfaces();
    refreshWifiDiagnostics();
    refreshSwd();
    rpiShutdownRequested = false;
    rpiShutdownRefused = false;
    refreshRpi();
    scanDevices();
    refreshGauge();
    refreshAudio();
    refreshClips();
    refreshNoiseList();
    startImuGyroLoop();
    refreshCamera();
    refreshCameraSnapshots();
  } else {
    releaseBenchMotor({ forceOff: true });
    stopImuGyroLoop();
    layoutDriveCards();
    redrawCanvases();
    if (logLive) refreshLogHistory();
    refreshCamera();
  }
}

function showLogin(message) {
  loggedIn = false;
  cancelBenchMotorLocal();
  controlActive = false;
  resetStick();
  stopImuGyroLoop();
  stopCameraPreview(true);
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  clearInterval(networkTimer);
  clearInterval(wifiDiagTimer);
  wifiDiagTimer = null;
  clearInterval(rpiTimer);
  rpiTimer = null;
  clearInterval(gaugeTimer);
  clearInterval(cameraTimer);
  cameraTimer = null;
  window.clearTimeout(tofSaveTimer);
  tofSaveTimer = null;
  cameraAutoArmed = true;
  cameraStopPending = false;
  clearInterval(clientLinkTimer);
  clientLinkTimer = null;
  clientSignal = null;
  clientRttMs = null;
  rttHistory.length = 0;
  tickAborts = 0;
  lastAbortAt = null;
  clearInterval(logTimer);
  logTimer = null;
  ui.app.classList.add("hidden");
  ui.login.classList.remove("hidden");
  ui.loginError.textContent = message || "";
  ui.password.value = "";
}

function setSnapshot(next) {
  snapshot = next;
  snapshotAt = Date.now();
  serverLost = false;
}

async function poll() {
  if (!loggedIn) return;
  try {
    const started = performance.now();
    setSnapshot(await api("/api/state"));
    clientRttMs = performance.now() - started;
    const at = Date.now();
    rttHistory.push({ at, ms: clientRttMs });
    while (rttHistory.length && at - rttHistory[0].at > 60_000) rttHistory.shift();
    render();
  } catch (error) {
    if (error.message !== "unauthorized") {
      // Keep the last snapshot but let the page mark every field stale: the
      // server-calculated telemetry age stops updating when polls fail.
      serverLost = true;
      render();
    }
  }
}

async function sendTick() {
  if (!loggedIn || !controlActive || document.visibilityState !== "visible") return;
  stepKeyboard(performance.now());
  // A slow request must not stack ticks: each one refreshes the lease and
  // carries the current stick, so a backlog would replay stale input after
  // the operator already stopped.
  if (tickInFlight) return;
  tickInFlight = true;
  const controller = new AbortController();
  const cutoff = setTimeout(() => controller.abort(), TICK_TIMEOUT_MS);
  try {
    await api("/api/tick", {
      method: "POST",
      body: JSON.stringify(
        navEngaged
          ? { throttle: 0, steer: 0, nav: true }
          : { throttle: stick.y, steer: stick.x },
      ),
      signal: controller.signal,
    });
    if (tickAbortStreak > 0) {
      tickAbortStreak = 0;
      linkRestoredNoticeUntil = Date.now() + 2500;
      updateLinkWarning();
    }
  } catch (error) {
    if (error.message === "unauthorized") return;
    if (
      error.status === 409 &&
      error.message === "navigation owns the wheels; press NAV STOP first"
    ) {
      // The server grants route ownership before its goal response updates
      // navEngaged here, so a tick already in flight can still carry the
      // manual payload. Keep the heartbeat alive and switch the next tick to
      // the navigation payload instead of dropping control.
      navEngaged = true;
      return;
    }
    if (!isTransportError(error)) {
      controlActive = false;
      setRejection(error.message);
      return;
    }
    // A lost request is not an operator decision: keep the heartbeat loop
    // alive so the next tick can restore control when Wi-Fi returns. The
    // mission service keeps arm authority and enters degraded mode after the
    // command timeout; a survivable stall never becomes a stop banner by itself.
    tickAborts += 1;
    tickAbortStreak += 1;
    lastAbortAt = Date.now();
    updateLinkWarning();
  } finally {
    clearTimeout(cutoff);
    tickInFlight = false;
  }
}

function isTransportError(error) {
  return error instanceof TypeError || error.name === "AbortError";
}

// ------------------------------------------------------------------ actions

async function arm() {
  releaseBenchMotor({ forceOff: true });
  // A held stick must not become a live command the instant authority lands.
  resetStick();
  try {
    setSnapshot(await api("/api/arm", { method: "POST" }));
    controlActive = true;
    navEngaged = !!(snapshot && snapshot.navigation && snapshot.navigation.engaged);
    // Do not wait up to a full tick period for the first heartbeat: the server
    // gives startup only the arm-ack window, and the page may already have
    // spent part of it waiting for the `/api/arm` response.
    sendTick();
    setRejection("");
    // A successful arm means this session resumed; drop the previous stop
    // reason so the banner describes the current attempt, not history. Keep
    // it dismissed across a reload too, since the log tail is replayed.
    if (lastStop) {
      alertDismissedKey = stopReasonKey(lastStop);
      storeDismissedAlertKey(alertDismissedKey);
    }
    lastStop = null;
    render();
  } catch (error) {
    if (error.message === "unauthorized") return;
    controlActive = false;
    setRejection(error.message);
    await poll();
  }
}

async function disarm() {
  releaseBenchMotor({ forceOff: true });
  controlActive = false;
  resetStick();
  try {
    setSnapshot(await api("/api/disarm", { method: "POST" }));
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

async function stop() {
  releaseBenchMotor({ forceOff: true });
  controlActive = false;
  resetStick();
  try {
    setSnapshot(await api("/api/stop", { method: "POST" }));
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

// Sleep is a Pico-side mode, not a browser preference: the request is sent and
// the chip only turns solid once a SLEEP frame confirms it.
async function toggleSleep() {
  releaseBenchMotor({ forceOff: true });
  const sleep = (snapshot && snapshot.sleep) || { active: false, requested: false };
  const engaged = sleep.active || sleep.requested;
  controlActive = false;
  resetStick();
  try {
    setSnapshot(
      await api("/api/sleep", {
        method: "POST",
        body: JSON.stringify({ sleeping: !engaged }),
      }),
    );
    setRejection("");
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
    await poll();
  }
}

function readNavGoalInput() {
  const x = Number(ui.navX.value);
  const y = Number(ui.navY.value);
  if (ui.navX.value.trim() === "" || ui.navY.value.trim() === "" || !Number.isFinite(x) || !Number.isFinite(y)) {
    ui.navNote.textContent = "goal must be two finite numbers in map metres";
    ui.navNote.style.color = "var(--bad)";
    return null;
  }
  ui.navNote.style.color = "";
  return [x, y];
}

function updatePendingRouteText() {
  if (!ui.navRoute) return;
  if (!navPendingRoute.length) {
    ui.navRoute.textContent = "Pending route: none";
    return;
  }
  const points = navPendingRoute
    .map(([x, y], index) => `${index + 1}: ${x.toFixed(2)}, ${y.toFixed(2)}`)
    .join(" · ");
  ui.navRoute.textContent = `Pending route (${navPendingRoute.length}): ${points}`;
}

function addPendingWaypoint(point) {
  if (!point) return false;
  if (navPendingRoute.length >= 256) {
    ui.navNote.textContent = "route is limited to 256 waypoints";
    return false;
  }
  navPendingRoute.push(point);
  updatePendingRouteText();
  redrawNavMap();
  return true;
}

function addTypedWaypoint() {
  const point = readNavGoalInput();
  if (point) addPendingWaypoint(point);
}

function clearPendingRoute() {
  navPendingRoute = [];
  updatePendingRouteText();
  redrawNavMap();
}

async function sendGoal() {
  let route = navPendingRoute.slice();
  if (!route.length) {
    const point = readNavGoalInput();
    if (!point) return;
    route = [point];
  }
  try {
    setSnapshot(
      await api("/api/nav/goal", {
        method: "POST",
        body: JSON.stringify({ waypoints: route }),
      }),
    );
    navPendingRoute = [];
    updatePendingRouteText();
    render();
  } catch (error) {
    if (error.message === "unauthorized") return;
    ui.navNote.textContent = error.message;
  }
}

function readNavPoseInput() {
  const x = Number(ui.navPoseX.value);
  const y = Number(ui.navPoseY.value);
  const yawDeg = Number(ui.navPoseYaw.value);
  const blank =
    ui.navPoseX.value.trim() === "" ||
    ui.navPoseY.value.trim() === "" ||
    ui.navPoseYaw.value.trim() === "";
  if (blank || !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yawDeg)) {
    ui.navPoseNote.textContent = "initial pose must be finite map metres and heading in degrees";
    ui.navPoseNote.style.color = "var(--bad)";
    return null;
  }
  ui.navPoseNote.style.color = "";
  return { x, y, yawDeg };
}

async function sendNavPose() {
  if (!loggedIn) return;
  const pose = readNavPoseInput();
  if (!pose) return;
  try {
    setSnapshot(
      await api("/api/nav/pose", {
        method: "POST",
        body: JSON.stringify(pose),
      }),
    );
    ui.navPoseNote.style.color = "";
    ui.navPoseNote.textContent =
      `Initial pose bound: ${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} @ ${pose.yawDeg.toFixed(0)}°; ` +
      "the next scan is matched from this pose.";
    render();
  } catch (error) {
    if (error.message === "unauthorized") return;
    ui.navPoseNote.textContent = `set pose: ${error.message}`;
    ui.navPoseNote.style.color = "var(--bad)";
  }
}

async function calibrateHome() {
  try {
    setSnapshot(
      await api("/api/home/calibrate", {
        method: "POST",
        body: JSON.stringify({ mode: "manual" }),
      }),
    );
    setRejection("");
    render();
  } catch (error) {
    if (error.message !== "unauthorized") ui.homeStatus.textContent = error.message;
  }
}

async function restoreHome() {
  try {
    setSnapshot(await api("/api/home/restore", { method: "POST" }));
    setRejection("");
    render();
  } catch (error) {
    if (error.message !== "unauthorized") ui.homeStatus.textContent = error.message;
  }
}

// --------------------------------------------------------------------- bench

function benchTuneFields() {
  return [
    ["tiltKp", ui.benchTiltKp, "Tilt Kp"],
    ["tiltKi", ui.benchTiltKi, "Tilt Ki"],
    ["tiltKd", ui.benchTiltKd, "Tilt Kd"],
    ["speedKp", ui.benchSpeedKp, "Speed Kp"],
    ["speedKi", ui.benchSpeedKi, "Speed Ki"],
    ["speedKd", ui.benchSpeedKd, "Speed Kd"],
  ];
}

function setBenchError(message) {
  ui.benchError.textContent = message || "";
}

function fillBenchTune(gains) {
  if (!gains) return;
  for (const [key, input] of benchTuneFields()) {
    const value = Number(gains[key]);
    if (Number.isFinite(value)) input.value = String(value);
  }
  benchTuneKey = JSON.stringify(gains);
}

function formatBenchGains(gains) {
  return [
    gains.tiltKp,
    gains.tiltKi,
    gains.tiltKd,
    " / ",
    gains.speedKp,
    gains.speedKi,
    gains.speedKd,
  ]
    .map((value) => (typeof value === "number" ? String(Number(value.toFixed(6))) : value))
    .join(" ");
}

function benchMotorAllowed() {
  if (!snapshot || serverLost || !loggedIn) return false;
  if (!snapshot.link || !snapshot.link.open) return false;
  const telemetry = snapshot.telemetry;
  if (!telemetry || telemetryAge(telemetry) > snapshot.limits.telemetryTimeoutMs) return false;
  if (telemetry.state !== 2) return false;
  const authority = telemetry.authority || {};
  if (authority.console || authority.radio || authority.mission) return false;
  const control = snapshot.control || {};
  if (control.armed || control.armRequested) return false;
  const sleep = snapshot.sleep || {};
  if (sleep.active || sleep.requested) return false;
  return true;
}

function readBenchNumber(input, min, max, label) {
  const raw = input.value.trim();
  const value = Number(raw);
  if (raw === "" || !Number.isFinite(value) || value < min || value > max) {
    setBenchError(`${label} must be a finite number in ${min}..${max}`);
    input.focus();
    return null;
  }
  return value;
}

function benchAxes() {
  const throttle = readBenchNumber(ui.benchThrottle, -1, 1, "Throttle");
  if (throttle === null) return null;
  const steer = readBenchNumber(ui.benchSteer, -1, 1, "Steer");
  if (steer === null) return null;
  return { throttle, steer };
}

function benchTuneValues() {
  const gains = {};
  for (const [key, input, label] of benchTuneFields()) {
    const value = readBenchNumber(input, 0, 1, label);
    if (value === null) return null;
    gains[key] = value;
  }
  return gains;
}

function stopBenchMotorTimer() {
  if (benchMotorTimer) {
    clearInterval(benchMotorTimer);
    benchMotorTimer = null;
  }
}

function setBenchHoldingUi(held) {
  ui.benchMotorHold.classList.toggle("holding", held);
  ui.benchMotorHold.setAttribute("aria-pressed", String(held));
}

function benchMotorEnqueue(action) {
  const next = benchMotorChain.then(action, action);
  benchMotorChain = next.then(
    () => undefined,
    () => undefined,
  );
  return next;
}

function queueBenchMotorOff() {
  if (!loggedIn) return Promise.resolve(null);
  return benchMotorEnqueue(() =>
    api("/api/bench/motor/off", { method: "POST" }),
  )
    .then((next) => {
      if (next) {
        setSnapshot(next);
        if (!benchMotorHeld) render();
      }
      return next;
    })
    .catch((error) => {
      if (error.message !== "unauthorized") setBenchError(error.message);
      return null;
    });
}

function cancelBenchMotorLocal() {
  benchMotorHeld = false;
  stopBenchMotorTimer();
  setBenchHoldingUi(false);
}

function releaseBenchMotor(options = {}) {
  const { forceOff = false } = options;
  const wasHeld = benchMotorHeld;
  cancelBenchMotorLocal();
  if (!loggedIn) return;
  if (!wasHeld) {
    if (forceOff) queueBenchMotorOff();
    return;
  }
  ui.benchMotorMessage.textContent = "released";
  ui.benchMotorMessage.className = "muted small";
  queueBenchMotorOff();
}

async function benchMotorTick() {
  if (!benchMotorHeld || !loggedIn) return;
  const axes = benchAxes();
  if (!axes) {
    releaseBenchMotor({ forceOff: true });
    return;
  }
  if (benchMotorInFlight) return;
  benchMotorInFlight = true;
  try {
    await benchMotorEnqueue(() =>
      api("/api/bench/motor", {
        method: "POST",
        body: JSON.stringify(axes),
      }),
    );
    if (benchMotorHeld) {
      ui.benchMotorMessage.textContent = `holding ${signed(axes.throttle, 2)} / ${signed(axes.steer, 2)}`;
      ui.benchMotorMessage.className = "muted small warn-text";
    }
  } catch (error) {
    cancelBenchMotorLocal();
    if (error.message !== "unauthorized") setBenchError(error.message);
    queueBenchMotorOff();
  } finally {
    benchMotorInFlight = false;
  }
}

function startBenchMotorHold(event) {
  if (event) {
    if (event.type === "pointerdown") {
      if (event.pointerType === "mouse" && event.button !== 0) return;
      event.preventDefault();
      try {
        ui.benchMotorHold.setPointerCapture(event.pointerId);
      } catch (_) {
        // Pointer capture is a best-effort guarantee; global release handlers
        // still clear the demand if the pointer leaves the page.
      }
    } else if (event.type === "keydown") {
      if (event.repeat) return;
      if (event.key !== " " && event.key !== "Enter") return;
      event.preventDefault();
    }
  }
  if (benchMotorHeld) return;
  if (!benchMotorAllowed()) {
    setBenchError("bench motor requires fresh IDLE telemetry, disarmed and awake");
    return;
  }
  const axes = benchAxes();
  if (!axes) return;
  setBenchError("");
  benchMotorHeld = true;
  setBenchHoldingUi(true);
  ui.benchMotorMessage.textContent = "holding…";
  ui.benchMotorMessage.className = "muted small warn-text";
  benchMotorTick();
  benchMotorTimer = setInterval(benchMotorTick, BENCH_REFRESH_MS);
}

async function applyBenchTune() {
  if (!loggedIn || benchTuneBusy) return;
  if (!benchMotorAllowed()) {
    setBenchError("bench tune requires fresh IDLE telemetry, disarmed and awake");
    return;
  }
  const gains = benchTuneValues();
  if (!gains) return;
  setBenchError("");
  benchTuneBusy = true;
  renderBench();
  ui.benchTuneMessage.textContent = "applying…";
  ui.benchTuneMessage.className = "muted small warn-text";
  try {
    const next = await api("/api/bench/tune", {
      method: "POST",
      body: JSON.stringify(gains),
    });
    setSnapshot(next);
    benchTuneDirty = false;
    benchTuneKey = "";
    ui.benchTuneMessage.textContent = "sent; takes effect at next ARM";
    ui.benchTuneMessage.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.benchTuneMessage.textContent = "rejected";
      ui.benchTuneMessage.className = "muted small bad-text";
      setBenchError(error.message);
    }
  } finally {
    benchTuneBusy = false;
    render();
  }
}

async function restoreBenchTune() {
  if (!loggedIn || benchTuneBusy) return;
  setBenchError("");
  benchTuneBusy = true;
  renderBench();
  ui.benchTuneMessage.textContent = "restoring…";
  ui.benchTuneMessage.className = "muted small warn-text";
  try {
    const next = await api("/api/bench/tune/off", { method: "POST" });
    setSnapshot(next);
    benchTuneDirty = false;
    const defaults = next.bench && next.bench.defaults;
    if (defaults) fillBenchTune(defaults);
    benchTuneKey = "";
    ui.benchTuneMessage.textContent = "compiled gains restored for next ARM";
    ui.benchTuneMessage.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.benchTuneMessage.textContent = "rejected";
      ui.benchTuneMessage.className = "muted small bad-text";
      setBenchError(error.message);
    }
  } finally {
    benchTuneBusy = false;
    render();
  }
}

function renderBench() {
  if (!snapshot) return;
  const bench = snapshot.bench;
  const allowed = benchMotorAllowed();
  if (!bench) {
    ui.benchState.textContent = "--";
    ui.benchState.className = "badge";
    ui.benchSummary.textContent = "Bench control is unavailable on this service build.";
    ui.benchMotorHold.disabled = true;
    ui.benchTuneApply.disabled = true;
    ui.benchTuneRestore.disabled = true;
    return;
  }
  if (benchMotorHeld && !allowed) releaseBenchMotor({ forceOff: true });
  if (!benchTuneDirty && !benchTuneBusy) {
    const source = bench.tune || bench.defaults;
    if (source) {
      const key = JSON.stringify(source);
      if (key !== benchTuneKey) fillBenchTune(source);
    }
  }
  const active = benchMotorHeld || bench.motorActive;
  const tune = bench.tune;
  ui.benchState.textContent = active
    ? "MOTOR"
    : tune
      ? "TUNE"
      : allowed
        ? "READY"
        : "LOCKED";
  ui.benchState.className =
    "badge" + (active || tune ? " warn" : allowed ? " on" : "");
  const throttle = Number(bench.motorActive ? bench.motorThrottle : ui.benchThrottle.value) || 0;
  const steer = Number(bench.motorActive ? bench.motorSteer : ui.benchSteer.value) || 0;
  if (active) {
    const age =
      bench.motorActive && bench.motorAgeMs != null
        ? `service ${bench.motorAgeMs} ms`
        : "holding";
    ui.benchSummary.textContent = `Open-loop demand throttle ${signed(throttle, 2)} steer ${signed(steer, 2)}.`;
    ui.benchMotorStatus.textContent = `${signed(throttle, 2)} / ${signed(steer, 2)} · ${age}`;
  } else if (tune) {
    ui.benchSummary.textContent = "TUNE override installed; it applies at the next ARM.";
    ui.benchMotorStatus.textContent = "idle";
  } else {
    ui.benchSummary.textContent = allowed
      ? "Motor idle; compiled gains."
      : "Motor and TUNE need fresh IDLE telemetry, disarmed and awake.";
    ui.benchMotorStatus.textContent = "idle";
  }
  const limit = Number(bench.speedLimit) || 0;
  ui.benchSpeedLimit.textContent = `±${limit.toFixed(2)} (${(limit * 100).toFixed(0)}%)`;
  ui.benchHoldSettle.textContent = `${bench.holdMs} / ${bench.settleMs} ms`;
  ui.benchTuneActive.textContent = tune ? formatBenchGains(tune) : "compiled";
  ui.benchMotorHold.disabled = !allowed && !benchMotorHeld;
  ui.benchTuneApply.disabled = !allowed || benchTuneBusy;
  ui.benchTuneRestore.disabled = benchTuneBusy;
}

// ---------------------------------------------------------------- rendering

function tuningNumber(value, digits = 6) {
  if (typeof value !== "number" || !Number.isFinite(value)) return "--";
  return String(Number(value.toFixed(digits)));
}

function tuningTriplet(gains, keys) {
  if (!gains) return "--";
  return keys.map((key) => tuningNumber(gains[key])).join(" / ");
}

function renderTuning() {
  if (!snapshot) return;
  const tuning = snapshot.tuning;
  const limits = snapshot.limits;
  const drift = snapshotDrift();
  const fields = [
    ui.tuningTiltGains,
    ui.tuningSpeedGains,
    ui.tuningTuneActive,
    ui.tuningDriveSpeed,
    ui.tuningDriveTilt,
    ui.tuningSpeedLimit,
    ui.tuningIntegralLimit,
    ui.tuningSteeringGain,
    ui.tuningMainboardScale,
    ui.tuningWheelTiltLimits,
    ui.tuningDeadband,
    ui.tuningArmGate,
    ui.tuningArmSettle,
    ui.tuningTofGate,
    ui.tuningHomeTrim,
    ui.tuningHomeBaseline,
    ui.tuningHomeState,
    ui.tuningImuProfile,
    ui.tuningImuLevels,
  ];
  if (!tuning) {
    ui.tuningState.textContent = "--";
    ui.tuningState.className = "badge";
    ui.tuningHeadSummary.textContent = "--";
    ui.tuningSummary.textContent =
      "Tuned parameters are unavailable on this service build; redeploy xbot-mission.";
    for (const field of fields) field.textContent = "--";
    return;
  }
  const tune = snapshot.bench ? snapshot.bench.tune : null;
  let badge = "COMPILED";
  let badgeClass = "badge on";
  if (serverLost) {
    badge = "STALE";
    badgeClass = "badge bad";
  } else if (tune) {
    badge = "TUNE";
    badgeClass = "badge warn";
  }
  const tilt = tuningTriplet(tuning.gains, ["tiltKp", "tiltKi", "tiltKd"]);
  const speed = tuningTriplet(tuning.gains, ["speedKp", "speedKi", "speedKd"]);
  ui.tuningState.textContent = badge;
  ui.tuningState.className = badgeClass;
  ui.tuningHeadSummary.textContent = `tilt ${tilt}`;
  ui.tuningSummary.textContent =
    `Compiled from robot.toml · ${tune ? "runtime TUNE active for the next ARM" : "no runtime TUNE override"}.`;

  ui.tuningTiltGains.textContent = tilt;
  ui.tuningSpeedGains.textContent = speed;
  ui.tuningTuneActive.textContent = tune ? formatBenchGains(tune) : "compiled (no override)";
  ui.tuningDriveSpeed.textContent = `${tuningNumber(tuning.driveSpeedLimitRpm, 1)} rpm`;
  ui.tuningDriveTilt.textContent = `${tuningNumber(tuning.driveTiltLimitDeg, 1)}°`;
  const speedLimit = Number(tuning.speedLimit);
  ui.tuningSpeedLimit.textContent = Number.isFinite(speedLimit)
    ? `${tuningNumber(speedLimit, 3)} (${Math.round(speedLimit * 100)}%)`
    : "--";
  ui.tuningIntegralLimit.textContent = tuningNumber(tuning.integralLimit, 3);
  ui.tuningSteeringGain.textContent = tuningNumber(tuning.steeringGain, 3);
  ui.tuningMainboardScale.textContent =
    `${tuningNumber(tuning.mainboardRpmPerCommand, 0)} rpm/unit`;
  ui.tuningWheelTiltLimits.textContent =
    `${tuningNumber(tuning.wheelSpeedLimitRpm, 0)} rpm / ` +
    `${tuningNumber(tuning.tiltLimitDeg, 1)}°`;
  ui.tuningDeadband.textContent = tuningNumber(tuning.deadbandFraction, 3);
  ui.tuningArmGate.textContent =
    `${tuningNumber(tuning.armTiltLimitDeg, 1)}° / ${tuningNumber(tuning.armStillRateDegS, 1)}°/s`;
  ui.tuningArmSettle.textContent = `${tuning.armSettleMs} ms`;
  ui.tuningTofGate.textContent =
    `${tuning.tofGateEnabled ? "enabled" : "disabled"} · ` +
    `stop ${tuning.tofStopMm} / clear ${tuning.tofClearMm} mm`;

  const home = snapshot.home;
  const angle = (value) =>
    value == null ? "--" : `${signed(value, 2)}°`;
  ui.tuningHomeTrim.textContent = home ? angle(home.trimDeg) : "--";
  const baseline =
    home && home.baselineKnown ? home.baselineTrimDeg : tuning.pitchTrimDeg;
  ui.tuningHomeBaseline.textContent =
    home && home.baselineKnown && home.baselineTrimDeg == null
      ? "none"
      : angle(baseline);
  let homeState = "--";
  if (home) {
    const capturing =
      home.phase === 1 &&
      home.ageMs + drift <= limits.telemetryTimeoutMs * 2;
    if (home.phase === 3) {
      homeState = `${home.modeLabel} rejected: ${home.rejectLabel}`;
    } else if (capturing) {
      homeState = `${home.modeLabel} ${home.progress}%`;
    } else {
      homeState = `${home.phaseLabel} · ${home.modeLabel}`;
    }
  }
  ui.tuningHomeState.textContent = homeState;

  const frameAge =
    snapshot.imuCalibrationFrameAgeMs == null
      ? null
      : snapshot.imuCalibrationFrameAgeMs + drift;
  const imuFresh =
    frameAge != null && frameAge <= limits.telemetryTimeoutMs * 2;
  const calibration = imuFresh ? snapshot.imuCalibration : null;
  if (frameAge == null) {
    ui.tuningImuProfile.textContent = "--";
    ui.tuningImuLevels.textContent = "--";
  } else if (!imuFresh) {
    ui.tuningImuProfile.textContent = "stale";
    ui.tuningImuLevels.textContent = "--";
  } else if (!calibration) {
    ui.tuningImuProfile.textContent = "no read";
    ui.tuningImuLevels.textContent = "--";
  } else {
    ui.tuningImuProfile.textContent = calibration.profileSaved
      ? `saved${calibration.profileRestored ? " · restored" : ""}`
      : "not saved";
    ui.tuningImuLevels.textContent =
      `gyro ${calibration.gyro}/3 · accel ${calibration.accel}/3 · ` +
      `sys ${calibration.sys}/3 · mag ${calibration.mag}/3`;
  }
}

function render() {
  if (!snapshot) return;
  const { server, link, telemetry, detail, control, limits } = snapshot;
  ui.robotName.textContent = server.name;
  ui.version.textContent = "v" + server.version;

  const ageMs = telemetryAge(telemetry);
  const stale = !telemetry || ageMs > limits.telemetryTimeoutMs;
  // The wheel dials scale against the same compiled limit the Pico enforces, so
  // the tooltip carries it instead of a second copy of the threshold.
  const wheelScale = `full scale ±${limits.wheelSpeedLimitRpm.toFixed(0)} rpm`;
  ui.wheelLGauge.title = `Left wheel speed; ${wheelScale}`;
  ui.wheelRGauge.title = `Right wheel speed; ${wheelScale}`;

  // HUB carries both the Pico mission link and the TELEMETRY age: the age only
  // exists when a frame arrived, so one chip avoids a second green light for
  // the same UART.
  if (serverLost) {
    ui.linkChip.textContent = "SERVER LOST";
    ui.linkChip.className = "chip bad";
    ui.linkChip.title = "The Raspberry Pi no longer answers this browser";
  } else if (!link.open) {
    ui.linkChip.textContent = "HUB DOWN";
    ui.linkChip.className = "chip bad";
    ui.linkChip.title = "Raspberry Pi ↔ Pico mission UART is closed";
  } else if (!telemetry) {
    ui.linkChip.textContent = "HUB NO TELEM";
    ui.linkChip.className = "chip warn";
    ui.linkChip.title = "The UART is open but no TELEMETRY frame has arrived yet";
  } else {
    ui.linkChip.textContent = `HUB ${ageMs} ms`;
    ui.linkChip.className = "chip " + (stale ? "warn" : "ok");
    ui.linkChip.title =
      `Last TELEMETRY frame from the Pico ${ageMs} ms ago; ` +
      `stale after ${limits.telemetryTimeoutMs} ms`;
  }

  const detailAge = detail ? snapshot.detailAgeMs + snapshotDrift() : 0;
  // DETAIL is produced at 10 Hz; two telemetry windows without one means the
  // values must not look live.
  const detailFresh =
    !!detail && !stale && detailAge <= limits.telemetryTimeoutMs * 2;
  renderLinkChips(detail, detailFresh, limits);
  ui.attitude.textContent =
    telemetry && !stale
      ? `P ${signed(telemetry.pitchDeg, 1)}° · R ${signed(telemetry.rollDeg, 1)}°`
      : "--";

  const sleep = snapshot.sleep || { requested: false, active: false, confirmedAgeMs: null };
  const sleepAge =
    sleep.confirmedAgeMs == null ? null : sleep.confirmedAgeMs + snapshotDrift();
  ui.sleep.textContent = sleep.active ? "Wake" : "Sleep";

  // One status chip carries the firmware state, arm authority and sleep mode.
  // IDLE already means disarmed, so only armed and sleep need a label of their
  // own instead of a second chip repeating the same condition.
  const armed = control.armed || (telemetry && telemetry.authority.mission);
  const otherAuthority = telemetry
    ? [telemetry.authority.console ? "CONSOLE" : "", telemetry.authority.radio ? "RADIO" : ""]
        .filter(Boolean)
        .join("+")
    : "";
  const stateLabel = telemetry
    ? `Firmware state ${telemetry.stateName}${stale ? " (stale)" : ""}`
    : "No telemetry";
  if (sleep.active || sleep.requested) {
    ui.statusChip.textContent = sleep.active ? "SLEEP" : "SLEEP…";
    ui.statusChip.className = "chip warn";
    ui.statusChip.title = sleep.active
      ? `Pico confirmed sleep ${sleepAge == null ? "?" : sleepAge} ms ago: LED dark, arm authority released`
      : "Waiting for the Pico to confirm sleep";
  } else if (armed) {
    ui.statusChip.textContent = "MISSION ARMED";
    ui.statusChip.className = "chip warn";
    ui.statusChip.title = `${stateLabel}; armed by mission authority`;
  } else if (otherAuthority) {
    ui.statusChip.textContent = `ARMED: ${otherAuthority}`;
    ui.statusChip.className = "chip warn";
    ui.statusChip.title = `${stateLabel}; armed by ${otherAuthority}`;
  } else if (control.armRequested) {
    ui.statusChip.textContent = "ARMING…";
    ui.statusChip.className = "chip warn";
    ui.statusChip.title = `${stateLabel}; mission arm requested`;
  } else {
    ui.statusChip.textContent = telemetry ? telemetry.stateName : "NO TELEM";
    ui.statusChip.className = "chip " + stateClass(telemetry, stale);
    ui.statusChip.title = `${stateLabel}; disarmed`;
  }

  if (telemetry) {
    ui.forward.textContent = telemetry.forwardSpeedMps.toFixed(2) + " m/s";
    ui.wheelR.textContent = String(telemetry.speedRRpm);
    ui.wheelL.textContent = String(telemetry.speedLRpm);
    setWheelMark(ui.wheelRMark, telemetry.speedRRpm, limits.wheelSpeedLimitRpm);
    setWheelMark(ui.wheelLMark, telemetry.speedLRpm, limits.wheelSpeedLimitRpm);
    ui.authConsole.className = "badge" + (telemetry.authority.console ? " on" : "");
    ui.authRadio.className = "badge" + (telemetry.authority.radio ? " on" : "");
    ui.authMission.className = "badge" + (telemetry.authority.mission ? " on" : "");
    if (telemetry.rejectionLabel && telemetry.rejection !== 0) {
      setRejection("ARM refused: " + telemetry.rejectionLabel);
    }
  } else {
    ui.forward.textContent = "--";
    ui.wheelR.textContent = "--";
    ui.wheelL.textContent = "--";
    setWheelMark(ui.wheelRMark, 0, 1);
    setWheelMark(ui.wheelLMark, 0, 1);
    ui.authConsole.className = "badge";
    ui.authRadio.className = "badge";
    ui.authMission.className = "badge";
  }

  const wasActive = controlActive;
  if (!control.armRequested && !armed) controlActive = false;
  if (wasActive && !controlActive) resetStick();
  ui.lease.textContent = control.linkDegraded
    ? "degraded · arm held"
    : control.armRequested
      ? `lease ${Math.max(0, Math.round(control.leaseMs))} ms`
      : "no link";
  ui.lease.classList.toggle("muted", !control.armRequested && !control.linkDegraded);
  renderControlLink(control);
  updateLinkWarning(control);

  renderDetail(detail, stale);
  renderMainboard(detail, telemetry, limits, detailFresh, snapshot.odometry);
  renderRadio(snapshot.radio, snapshot.radioChannels, detail, limits, stale);
  renderTof(snapshot.tof);
  renderLidar(snapshot.lidar);
  renderNavigation(snapshot.navigation);
  renderMapping(snapshot.mapping);
  renderRecording(snapshot.recording);
  renderMotionRecording(snapshot.motionRecording, snapshot.motion, snapshot.holdStatus);
  renderMotionAutoActivate(snapshot.motionAutoActivate);
  renderDiagnostics(snapshot.diagnostics);
  renderAlert();
  renderHome(snapshot.home, limits);
  renderImuCalibration();
  renderBench();
  renderTuning();
  renderHud();

  // The mission stops reporting a layout mismatch once a frame decodes again,
  // so the line must disappear then; otherwise it outlives the condition it
  // describes. An unrelated refusal line is left alone.
  if (link.lastError) {
    linkRejection = link.lastError;
    setRejection(linkRejection);
  } else if (linkRejection) {
    if (ui.rejection.textContent === linkRejection) setRejection("");
    linkRejection = "";
  } else if (!control.armRequested && !telemetry) {
    setRejection("");
  }

  drawHorizon(telemetry, stale);
  drawCompass(detail, stale);
  drawStick();
  if (stm32PackFallback) renderStm32PackReadout();
}

// Display-only monitor: the receiver's raw channels and the map the Pico
// compiled. Nothing here can arm or move the robot.
function renderRadio(link, channels, detail, limits, telemetryStale) {
  ui.radioFailsafe.textContent = detail
    ? `${detail.radioFailsafeCount} failsafe · ${detail.crcFailureCount} CRC`
    : "--";

  if (!channels) {
    // Against an older Pico build there is no channel frame at all; the link
    // statistics row can still be useful, so keep it readable.
    ui.radioState.textContent = "--";
    ui.radioState.className = "badge";
    ui.radioSummary.textContent = "Waiting for a RADIO_CHANNELS frame.";
    ui.radioSummary.className = "muted small";
    ui.radioLink.textContent = link
      ? `${link.lq}% · ${link.rssiDbm} dBm · SNR ${link.snrDb} dB · ${Math.round(link.ageMs)} ms`
      : "no link statistics";
    ui.radioMap.textContent = "--";
    ui.radioAxes.textContent = "--";
    ui.radioArm.textContent = "--";
    ui.radioRange.textContent = "--";
    ui.radioReceiver.textContent = "--";
    renderRadioChannelPlaceholders();
    return;
  }

  ui.radioMap.textContent =
    `steer CH${channels.steerChannel + 1} · throttle CH${channels.throttleChannel + 1} · ` +
    `arm CH${channels.armChannel + 1} · centre ${channels.center} · ` +
    `span ${channels.halfSpan} · gate ${channels.armThreshold}`;
  ui.radioLink.textContent = link
    ? `${link.lq}% · ${link.rssiDbm} dBm · SNR ${link.snrDb} dB · ` +
      `ANT ${link.activeAntenna + 1} · ${Math.round(link.ageMs)} ms`
    : "no link statistics";
  ui.radioReceiver.textContent =
    `${channels.lastRxAgeMs == null ? "no UART bytes" : `UART ${channels.lastRxAgeMs} ms ago`} · ` +
    `CRC ${channels.crcErrors} · err ${channels.uartErrors}`;
  ui.radioReceiver.className =
    channels.crcErrors > 0 || channels.uartErrors > 0 ? "bad-text" : "";

  if (!channels.present) {
    // The UART diagnostics separate three states the badge must not conflate:
    // a receiver that was never wired, one that dropped off the link, and a
    // wired one whose bytes never decode. Only the last two are faults.
    const never = channels.lastRxAgeMs == null;
    const lost = !never && channels.lastRxAgeMs > RADIO_STALE_MS;
    if (never) {
      ui.radioState.textContent = "NOT CONNECTED";
      ui.radioState.className = "badge";
      ui.radioSummary.textContent =
        "No CRSF bytes since boot: the XR1 is not connected, so RC control is " +
        "inactive. Console and mission arming are unaffected.";
      ui.radioSummary.className = "muted small";
    } else if (lost) {
      ui.radioState.textContent = "RECEIVER LOST";
      ui.radioState.className = "badge warn";
      ui.radioSummary.textContent =
        `No CRSF bytes for ${channels.lastRxAgeMs} ms: the receiver lost power ` +
        `or was unplugged (CRC ${channels.crcErrors}, UART errors ${channels.uartErrors}).`;
      ui.radioSummary.className = "muted small warn-text";
    } else {
      ui.radioState.textContent = "UART, NO FRAME";
      ui.radioState.className = "badge bad";
      ui.radioSummary.textContent =
        `XR1 bytes arrived ${channels.lastRxAgeMs} ms ago, but no CRSF frame ` +
        `decoded (CRC ${channels.crcErrors}, UART errors ${channels.uartErrors}). ` +
        "Check the 420000 baud rate and the RX/TX pins; binding is still required.";
      ui.radioSummary.className = "muted small bad-text";
    }
    ui.radioAxes.textContent = "--";
    ui.radioArm.textContent = "--";
    drawRadioChannels(channels, false);
    return;
  }

  const fresh = !telemetryStale && channels.ageMs <= RADIO_STALE_MS;
  ui.radioState.textContent = fresh ? "LIVE" : "STALE";
  ui.radioState.className = "badge" + (fresh ? " on" : " bad");
  // The arm gate is the switch plus the launch interlock: the right stick must
  // be centred on both axes, or a raised switch is refused until it is lowered
  // and raised again.
  const stickIssues = [];
  if (!channels.throttleNeutral) stickIssues.push("throttle off-centre");
  if (!channels.steerCentered) stickIssues.push("steer off-centre");
  ui.radioSummary.textContent =
    `RC frame ${channels.ageMs} ms old · ` +
    (channels.armHigh
      ? stickIssues.length
        ? `arm refused: ${stickIssues.join(", ")}`
        : "arm switch high (requests arm)"
      : "arm switch low") +
    ` · data timeout ${limits.commandTimeoutMs} ms`;
  ui.radioSummary.className = fresh ? "muted small" : "muted small bad-text";
  ui.radioAxes.textContent =
    `steer ${channels.steer.toFixed(2)} · throttle ${channels.throttle.toFixed(2)}`;
  ui.radioArm.textContent = channels.armHigh
    ? stickIssues.length
      ? `HIGH · refused (${stickIssues.join(", ")})`
      : "HIGH · sticks ready"
    : stickIssues.length
      ? `low · ${stickIssues.join(", ")}`
      : "low · sticks ready";
  ui.radioArm.className =
    channels.armHigh && stickIssues.length ? "bad-text" : channels.armHigh ? "warn-text" : "";
  drawRadioChannels(channels, fresh);
}

function renderRadioChannelPlaceholders() {
  let cells = [...ui.radioChannels.children];
  if (cells.length !== 16) {
    ui.radioChannels.replaceChildren();
    for (let index = 0; index < 16; index += 1) {
      const cell = document.createElement("div");
      cell.className = "radio-channel";
      const label = document.createElement("span");
      label.textContent = `CH${index + 1}`;
      const value = document.createElement("b");
      const bar = document.createElement("i");
      cell.append(label, value, bar);
      ui.radioChannels.append(cell);
    }
    cells = [...ui.radioChannels.children];
  }
  cells.forEach((cell, index) => {
    cell.className = "radio-channel";
    cell.children[1].textContent = "--";
    cell.children[2].style.setProperty("--level", "0%");
    cell.title = `raw channel ${index + 1}`;
  });
}

function drawRadioChannels(channels, fresh) {
  if (channels.present) {
    if (!radioChannelRange || radioChannelRange.length !== channels.channels.length) {
      radioChannelRange = channels.channels.map((value) => ({ min: value, max: value }));
    } else {
      channels.channels.forEach((value, index) => {
        const range = radioChannelRange[index];
        range.min = Math.min(range.min, value);
        range.max = Math.max(range.max, value);
      });
    }
  }
  const span = (index) =>
    radioChannelRange ? `${radioChannelRange[index].min}–${radioChannelRange[index].max}` : "--";
  ui.radioRange.textContent = channels.present
    ? `steer ${span(channels.steerChannel)} · ` +
      `throttle ${span(channels.throttleChannel)} · arm ${span(channels.armChannel)}`
    : "--";
  let cells = [...ui.radioChannels.children];
  if (cells.length !== channels.channels.length) {
    ui.radioChannels.replaceChildren();
    for (let index = 0; index < channels.channels.length; index += 1) {
      const cell = document.createElement("div");
      cell.className = "radio-channel";
      const label = document.createElement("span");
      label.textContent = `CH${index + 1}`;
      const value = document.createElement("b");
      const bar = document.createElement("i");
      cell.append(label, value, bar);
      ui.radioChannels.append(cell);
    }
    cells = [...ui.radioChannels.children];
  }
  const roles = new Map([
    [channels.steerChannel, "steer"],
    [channels.throttleChannel, "throttle"],
    [channels.armChannel, "arm"],
  ]);
  cells.forEach((cell, index) => {
    const raw = channels.channels[index];
    const role = roles.get(index);
    cell.className = "radio-channel" + (role ? ` ${role}` : "");
    cell.children[1].textContent = channels.present ? String(raw) : "--";
    // CRSF channels are 11-bit; the bar is the fraction of full scale so a
    // stick at either end is visible without guessing the endpoint.
    const level = channels.present ? Math.min(100, (raw / 2047) * 100) : 0;
    cell.children[2].style.setProperty("--level", `${level.toFixed(1)}%`);
    cell.className += fresh ? "" : " stale";
    cell.title = role
      ? `${role} input · raw ${raw} · fully left/down is 0 and fully right/up is 2047` +
        (radioChannelRange ? ` · seen ${span(index)}` : "")
      : `raw channel ${index + 1}` + (radioChannelRange ? ` · seen ${span(index)}` : "");
  });
}

function renderTof(tof) {
  if (!tof || !tof.present) {
    lastTofFrame = { tof: null, fresh: false };
    ui.tofState.textContent = "NO SENSOR";
    ui.tofState.className = "badge";
    ui.tofNearest.textContent = "--";
    ui.tofValid.textContent = "--";
    ui.tofAge.textContent = "--";
    ui.tofGate.textContent = "open";
    ui.tofGate.className = "";
    drawTofGrid(null, false);
    return;
  }
  const fresh = Boolean(tof.fresh && tof.ageMs < 60000);
  lastTofFrame = { tof, fresh };
  ui.tofState.textContent = fresh ? "RANGING" : "STALE";
  ui.tofState.className = "badge" + (fresh ? " on" : " bad-text");
  ui.tofNearest.textContent =
    tof.nearestMm == null ? "clear" : `${Math.round(tof.nearestMm)} mm`;
  const zones = Array.isArray(tof.zones) ? tof.zones : [];
  const valid = zones.filter((zone) => zone && tofValidStatus(zone.status)).length;
  ui.tofValid.textContent = `${valid} / ${zones.length || 64}`;
  ui.tofAge.textContent = `${tof.ageMs} ms`;
  ui.tofGate.textContent = tof.blocked ? "FORWARD BLOCKED" : "open";
  ui.tofGate.className = tof.blocked ? "bad-text" : "";
  drawTofGrid(tof, fresh);
}

function renderLidar(lidar) {
  if (!lidar) return;
  ui.lidarCrc.textContent = lidar.crcErrors;
  ui.lidarSkipped.textContent = lidar.skipped;
  ui.lidarImplausible.textContent = lidar.implausible;
  ui.lidarReconnects.textContent = lidar.reconnects;
  ui.lidarFps.textContent = lidar.framesPerSecond;
  ui.lidarRevolutions.textContent = lidar.revolutions;

  if (!lidar.enabled) {
    ui.lidarState.textContent = "OFF";
    ui.lidarState.className = "badge";
    ui.lidarAge.textContent = "--";
    ui.lidarCoverage.textContent = "--";
    ui.lidarNote.textContent =
      "Disabled in [lidar]; the robot runs without perception.";
    return;
  }
  if (!lidar.open) {
    // The failure policy calls this NO DEVICE: the service stays up and the
    // port is retried, but nothing may use the last scan.
    ui.lidarState.textContent = "NO DEVICE";
    ui.lidarState.className = "badge bad-text";
    ui.lidarAge.textContent = "--";
    ui.lidarCoverage.textContent = "--";
    ui.lidarNote.textContent =
      lidar.lastError || `${lidar.device} is not open; retrying.`;
    return;
  }
  const fresh = !lidar.stale;
  ui.lidarState.textContent = fresh ? "SCANNING" : "STALE";
  ui.lidarState.className = "badge" + (fresh ? " on" : " bad-text");
  ui.lidarAge.textContent =
    lidar.scanAgeMs == null ? "no scan" : `${lidar.scanAgeMs} ms`;
  ui.lidarCoverage.textContent = lidar.bins
    ? `${Math.round(lidar.coverage * 100)} %`
    : "--";
  ui.lidarNote.textContent =
    lidar.lastError ||
    `${lidar.bins} bins, ${lidar.points} points, stale after ${lidar.staleMs} ms.`;
}

function navPoseText(x, y, yaw) {
  if (x == null || y == null) return "--";
  return yaw == null
    ? `${x.toFixed(2)}, ${y.toFixed(2)}`
    : `${x.toFixed(2)}, ${y.toFixed(2)} @ ${yaw.toFixed(0)}°`;
}

function updateNavDiagnostics(nav) {
  let matchText = "--";
  if (nav.matchRmsM != null && Number.isFinite(nav.matchRmsM)) {
    const inliers =
      nav.matchInliers != null ? `${nav.matchInliers}/${nav.matchUsed ?? "?"}` : "";
    matchText = `${nav.matchRmsM.toFixed(3)} m${inliers ? ` · ${inliers}` : ""}`;
    if (nav.matchConverged === false) matchText = `not converged · ${matchText}`;
  } else if (nav.matchError) {
    matchText = nav.matchError;
  }
  ui.navMatch.textContent = matchText;
  ui.navMatch.title = [
    nav.matchError,
    nav.matchConverged === true ? "converged" : null,
  ]
    .filter(Boolean)
    .join(" · ");
  ui.navPrior.textContent = navPoseText(nav.priorXM, nav.priorYM, nav.priorYawDeg);
  ui.navPrior.title = "Odometry prior in the map frame after applying the anchor";
  ui.navAnchor.textContent =
    nav.anchorXM == null
      ? `none (${nav.anchorSource || "none"})`
      : `${navPoseText(nav.anchorXM, nav.anchorYM, nav.anchorYawDeg)} · ${nav.anchorSource || "unknown"}`;
  ui.navAnchor.title = `Odometry pose at the map origin; source: ${nav.anchorSource || "none"}`;
  const relocTiming =
    nav.relocalizeLastMs != null
      ? ` · last ${Math.round(nav.relocalizeLastMs)} ms (max ${Math.round(nav.relocalizeMaxMs ?? 0)} ms)`
      : "";
  ui.navReloc.textContent =
    `${nav.relocalized ? "used" : "no"} · ${nav.relocalizeAttempts ?? 0}${relocTiming}`;
  ui.navReloc.title =
    "Global relocalization result, attempt count and off-thread sweep duration";
}

function setNav3dTools(enabled) {
  ui.nav3dToggle.disabled = !enabled;
  ui.nav3dToggle.classList.toggle("primary", nav3dEnabled);
  ui.nav3dToggle.title = nav3dEnabled
    ? "Back to the 2D map"
    : "Interactive 3D view with height-coloured voxels";
  ui.navCanvas.classList.toggle("mode-3d", enabled && nav3dEnabled);
}

function renderNavigation(nav) {
  navEngaged = !!(nav && nav.engaged);
  if (!nav) {
    ui.navState.textContent = "--";
    ui.navState.className = "badge";
    ui.navNote.textContent = "No navigation block in this snapshot.";
    for (const field of [ui.navMatch, ui.navPrior, ui.navAnchor, ui.navReloc]) {
      field.textContent = "--";
      field.title = "";
    }
    setNav3dTools(false);
    updateNavMapPicker(null);
    return;
  }

  ui.navMap.textContent = nav.map ? nav.map.split("/").pop() : "--";
  ui.navMap.title = nav.map || "";
  ui.navSteps.textContent = String(nav.steps);
  ui.navHolds.textContent = String(nav.holds);
  ui.navPose.textContent = navPoseText(nav.xM, nav.yM, nav.yawDeg);
  const activeRoute = Array.isArray(nav.routePoints) ? nav.routePoints : [];
  const routeIndex = Number.isFinite(nav.waypointIndex) ? nav.waypointIndex : 0;
  ui.navGoal.textContent =
    nav.goalXM == null
      ? "--"
      : activeRoute.length > 1
        ? `${nav.goalXM.toFixed(2)}, ${nav.goalYM.toFixed(2)} (${Math.min(routeIndex + 1, activeRoute.length)}/${activeRoute.length})`
        : `${nav.goalXM.toFixed(2)}, ${nav.goalYM.toFixed(2)}`;
  ui.navPath.textContent = nav.pathM == null ? "--" : `${nav.pathM.toFixed(2)} m`;
  ui.navWheels.textContent =
    nav.state === "driving"
      ? `${signed(nav.leftMps, 2)} / ${signed(nav.rightMps, 2)}`
      : "--";
  ui.navScan.textContent =
    nav.scanStampMs == null
      ? "none"
      : `${Math.max(0, snapshot.nowMs - nav.scanStampMs)} ms`;
  updateNavDiagnostics(nav);
  const poseBlockedReason = !nav.enabled
    ? "navigation is disabled in [navigation]"
    : nav.engaged
      ? "stop navigation before setting the initial pose"
      : !nav.map
        ? "no navigation map loaded"
        : "";
  ui.navPoseSet.disabled = Boolean(poseBlockedReason);
  ui.navPoseSet.title = poseBlockedReason || "Bind the saved map to this pose using the current odometry";

  if (!nav.enabled) {
    ui.navState.textContent = "OFF";
    ui.navState.className = "badge";
    ui.navNote.textContent =
      "Disabled in [navigation]; the manual path is unaffected.";
    ui.navMapNote.textContent = "Enable [navigation] in mission.toml to see the map.";
    setNav3dTools(false);
    updateNavMapPicker(nav);
    return;
  }

  const state = nav.state || "waiting";
  const driving = state === "driving";
  const arrived = state === "arrived";
  const holding = state.startsWith("hold:");
  let badge = state.toUpperCase();
  if (!nav.engaged) badge = "READY";
  else if (driving) badge = "DRIVING";
  else if (arrived) badge = "ARRIVED";
  else if (holding) badge = "HOLD";
  else if (state.startsWith("map error")) badge = "MAP ERROR";
  else if (state.startsWith("odometry uncalibrated")) badge = "NO ODOM";
  ui.navState.textContent = badge;
  // The badge is one line; the full reason stays in the tooltip and the note.
  ui.navState.title = state;
  ui.navState.className =
    "badge" + (driving ? " on" : nav.engaged ? " warn-text" : "");

  const notes = [];
  if (nav.planError) notes.push(`plan refused: ${nav.planError}`);
  if (!nav.engaged) {
    if (
      state.startsWith("map error") ||
      state.startsWith("no navigation map") ||
      state.includes("uncalibrated")
    ) {
      notes.push(state);
    } else {
      notes.push(
        "Click the map to add waypoints or type map metres and Add, press Go to send the route, then press ARM; keep this tab visible so ticks keep flowing (a stalled tick holds the goal at reduced speed).",
      );
    }
  } else if (driving) {
    notes.push(
      "driving: engaged goal, ARM authority and heartbeat are active; a stalled tick slows the goal instead of disarming; STOP always wins",
    );
  } else if (arrived) {
    notes.push("arrived inside the arrival radius; wheels held at zero");
  } else if (holding) {
    notes.push(state);
    notes.push(
      "check ARM and STOP released; scan or path holds write zero wheels, a stalled tab tick slows the goal until ticks resume",
    );
  } else if (state === "no pose" || state === "weak pose") {
    if (nav.matchError) {
      notes.push(`localisation failed (${state}): ${nav.matchError}`);
    } else if (nav.priorXM == null) {
      notes.push("no pose yet: waiting for odometry calibration and a scan");
    } else {
      notes.push(
        `${state} against the saved map; global relocalization runs while odometry drifts`,
      );
    }
    notes.push("needs ARM; a stalled tab tick keeps ARM authority at reduced speed until ticks resume");
  } else if (state === "no scan" || state === "stale scan") {
    notes.push(`hold: ${state}; check the LiDAR card`);
    notes.push("needs ARM; a stalled tab tick keeps ARM authority at reduced speed until ticks resume");
  } else if (state === "no path") {
    if (!nav.planError) notes.push("hold: no path yet");
    notes.push("needs ARM; a stalled tab tick keeps ARM authority at reduced speed until ticks resume");
  } else if (state.startsWith("map error") || state.startsWith("no navigation map")) {
    notes.push(state);
  } else {
    notes.push(state);
    notes.push(
      "needs engaged goal and ARM pressed; scan or path holds write zero wheels, a stalled tab tick slows the goal until ticks resume",
    );
  }
  ui.navNote.textContent = notes.join(" · ");
  updateNavMapPicker(nav);
  ensureNavMap(nav);
  setNav3dTools(Boolean(navMap));
  drawNavMap(nav);
  updateNavMapNote(nav);
}

function updateNavMapPicker(nav) {
  const current = nav && nav.enabled ? nav.map || "" : "";
  const currentName = current ? current.split("/").pop() : "";
  const selectedName = ui.navMapSelect.value;
  const selectedIsActive = Boolean(selectedName) && selectedName === currentName;
  const busy = navMapSwitchBusy || navMapDeleteBusy;
  ui.navMapSelect.disabled =
    !nav || !nav.enabled || Boolean(nav.engaged) || busy || navMapFilesLoading;
  ui.navMapRefresh.disabled = !nav || !nav.enabled || navMapFilesLoading || navMapDeleteBusy;
  ui.navMapLoad.disabled =
    !nav ||
    !nav.enabled ||
    Boolean(nav.engaged) ||
    busy ||
    !selectedName;
  ui.navMapDelete.disabled =
    !nav ||
    !nav.enabled ||
    Boolean(nav.engaged) ||
    busy ||
    navMapFilesLoading ||
    !selectedName ||
    selectedIsActive;
  ui.navMapDelete.title = selectedIsActive
    ? "Cannot delete the active navigation map"
    : "Delete the selected saved map";
  if (!nav || !nav.enabled) {
    ui.navMapSelectStatus.textContent = "disabled in mission.toml";
    return;
  }
  if (nav.engaged) {
    ui.navMapSelectStatus.textContent = "stop navigation before switching or deleting maps";
    return;
  }
  if (navMapSwitchError) {
    ui.navMapSelectStatus.textContent = navMapSwitchError;
    ui.navMapSelectStatus.className = "muted small bad-text";
    return;
  }
  if (navMapFilesLoading) {
    ui.navMapSelectStatus.textContent = "loading saved maps…";
    ui.navMapSelectStatus.className = "muted small";
    return;
  }
  if (navMapDeleteBusy) {
    ui.navMapSelectStatus.textContent = "deleting map…";
    ui.navMapSelectStatus.className = "muted small";
    return;
  }
  if (navMapSwitchBusy) {
    ui.navMapSelectStatus.textContent = "loading map…";
    ui.navMapSelectStatus.className = "muted small";
    return;
  }
  if (navMapFilesLoaded) {
    const count = navMapFiles.length;
    ui.navMapSelectStatus.textContent =
      `${count} saved map${count === 1 ? "" : "s"}` +
      (currentName ? ` · active ${currentName}` : " · no map loaded");
    ui.navMapSelectStatus.className = "muted small";
  } else if (!navMapFilesLoading && !navMapFilesRetryAt) {
    ui.navMapSelectStatus.textContent = "--";
  }
  if (!navMapFilesLoaded) refreshNavMapFiles();
}

async function refreshNavMapFiles(force = false) {
  if (!loggedIn || navMapFilesLoading) return;
  if (!force && navMapFilesLoaded) return;
  if (!force && Date.now() < navMapFilesRetryAt) return;
  const nav = snapshot && snapshot.navigation;
  if (!nav || !nav.enabled) return;
  navMapFilesLoading = true;
  navMapSwitchError = "";
  updateNavMapPicker(nav);
  try {
    const data = await api("/api/nav/maps");
    navMapFiles = Array.isArray(data.maps) ? data.maps : [];
    navMapFilesDirectory = data.directory || "";
    navMapFilesLoaded = true;
    const activeName = nav.map ? nav.map.split("/").pop() : "";
    const names = navMapFiles.map((map) => map.name);
    ui.navMapSelect.replaceChildren();
    if (!names.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "No saved maps";
      ui.navMapSelect.append(option);
      ui.navMapSelect.value = "";
    } else {
      for (const map of navMapFiles) {
        const option = document.createElement("option");
        option.value = map.name;
        const sizeKb = Math.max(1, Math.round((map.sizeBytes || 0) / 1024));
        const when = map.modifiedMs
          ? new Date(map.modifiedMs).toLocaleString()
          : "";
        option.textContent = `${map.name} · ${sizeKb} KB${when ? ` · ${when}` : ""}`;
        ui.navMapSelect.append(option);
      }
      const preferred = [navMapSelection, activeName].find(
        (name) => name && names.includes(name),
      );
      ui.navMapSelect.value = preferred || names[0];
      navMapSelection = ui.navMapSelect.value;
    }
    ui.navMapSelect.title = navMapFilesDirectory;
  } catch (error) {
    if (error.message === "unauthorized") return;
    navMapFilesLoaded = false;
    navMapFilesRetryAt = Date.now() + 5000;
    navMapSwitchError = `map list: ${error.message}`;
  } finally {
    navMapFilesLoading = false;
    if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
  }
}

async function switchNavMap() {
  if (!loggedIn || navMapSwitchBusy || navMapDeleteBusy) return;
  const name = ui.navMapSelect.value;
  if (!name) return;
  navMapSwitchBusy = true;
  navMapSwitchError = "";
  if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
  try {
    const data = await api("/api/nav/map", {
      method: "POST",
      body: JSON.stringify({ name }),
    });
    navMapSelection = name;
    navMapKey = "";
    navMap = null;
    navBitmap = null;
    navMapRetryAt = 0;
    resetNavViewport();
    if (snapshot) snapshot.navigation = data;
    if (snapshot) {
      renderNavigation(data);
    }
  } catch (error) {
    if (error.message === "unauthorized") return;
    navMapSwitchError = error.message;
  } finally {
    navMapSwitchBusy = false;
    if (snapshot && snapshot.navigation) renderNavigation(snapshot.navigation);
  }
}

async function deleteNavMap() {
  if (!loggedIn || navMapSwitchBusy || navMapDeleteBusy) return;
  const name = ui.navMapSelect.value;
  if (!name) return;
  const nav = snapshot && snapshot.navigation;
  const activeName = nav && nav.map ? nav.map.split("/").pop() : "";
  if (name === activeName) {
    navMapSwitchError = "cannot delete the active navigation map";
    if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
    return;
  }
  if (!window.confirm(`Delete saved map ${name}?`)) return;
  navMapDeleteBusy = true;
  navMapSwitchError = "";
  if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
  let deleted = false;
  try {
    await api("/api/nav/map", {
      method: "DELETE",
      body: JSON.stringify({ name }),
    });
    deleted = true;
  } catch (error) {
    if (error.message === "unauthorized") return;
    navMapSwitchError = `delete map: ${error.message}`;
  } finally {
    navMapDeleteBusy = false;
    if (deleted) {
      navMapSelection = "";
      navMapFilesLoaded = false;
    }
    if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
  }
}

// ------------------------------------------------------------- map preview

// The bitmap is fetched once per loaded map, not per poll: the snapshot is
// already 10 Hz and a room map is tens of kilobytes. The pose and the goal are
// read from that same snapshot, so the canvas and the numbers cannot disagree.
async function ensureNavMap(nav) {
  if (!nav || !nav.enabled || !nav.map) return;
  if (navMapKey === nav.map) return;
  if (navMapLoading || Date.now() < navMapRetryAt) return;
  navMapLoading = true;
  try {
    const view = await api("/api/nav/map");
    navMap = view;
    navBitmap = drawMapBitmap(view);
    navMapKey = nav.map;
    resetNavViewport();
    navBounds = navKnownBounds(view);
    setNav3dTools(true);
    if (snapshot && snapshot.navigation) {
      updateNavMapNote(snapshot.navigation);
      drawNavMap(snapshot.navigation);
    }
  } catch (error) {
    if (error.message === "unauthorized") return;
    navMap = null;
    navBitmap = null;
    navMapKey = "";
    // A map that is missing or still being written is worth retrying, but not
    // ten times a second.
    navMapRetryAt = Date.now() + 5000;
    ui.navMapNote.textContent = `map view: ${error.message}`;
  } finally {
    navMapLoading = false;
  }
}

function heightBandColor(band) {
  const stops = [
    [0, [50, 110, 255]],
    [4, [40, 210, 200]],
    [8, [80, 220, 90]],
    [12, [245, 210, 45]],
    [15, [245, 70, 50]],
  ];
  const clamped = clamp(band, 0, 15);
  for (let i = 1; i < stops.length; i += 1) {
    const [end, endColor] = stops[i];
    if (clamped > end) continue;
    const [start, startColor] = stops[i - 1];
    const t = (clamped - start) / (end - start);
    return startColor.map((value, channel) =>
      Math.round(value + (endColor[channel] - value) * t),
    );
  }
  return stops[stops.length - 1][1];
}

function drawMapBitmap(view) {
  const canvas = document.createElement("canvas");
  canvas.width = view.width;
  canvas.height = view.height;
  const ctx = canvas.getContext("2d");
  const image = ctx.createImageData(view.width, view.height);
  // Unknown stays dark, free is a dim floor, occupied is bright enough to read
  // at a glance. Rows are flipped here so the first map row (lowest y) is drawn
  // at the bottom of the canvas.
  const colors = [
    [18, 26, 34, 255],
    [38, 62, 82, 255],
    [232, 240, 248, 255],
  ];
  for (let row = 0; row < view.height; row += 1) {
    for (let column = 0; column < view.width; column += 1) {
      const code = view.pixels.charCodeAt(row * view.width + column) - 48;
      const color = colors[code] || colors[0];
      const offset = ((view.height - 1 - row) * view.width + column) * 4;
      image.data[offset] = color[0];
      image.data[offset + 1] = color[1];
      image.data[offset + 2] = color[2];
      image.data[offset + 3] = color[3];
    }
  }
  ctx.putImageData(image, 0, 0);
  return canvas;
}

function mapPixelMetres(view) {
  return view.resolutionM * view.scale;
}

// Extent of known cells (free or occupied), or the whole grid when nothing is
// mapped yet. Unknown grid padding should not shrink a real room to a speck.
function mapKnownBounds(view) {
  const pm = mapPixelMetres(view);
  let minColumn = view.width;
  let maxColumn = -1;
  let minRow = view.height;
  let maxRow = -1;
  for (let row = 0; row < view.height; row += 1) {
    const base = row * view.width;
    for (let column = 0; column < view.width; column += 1) {
      if (view.pixels.charCodeAt(base + column) === 48) continue;
      if (column < minColumn) minColumn = column;
      if (column > maxColumn) maxColumn = column;
      if (row < minRow) minRow = row;
      if (row > maxRow) maxRow = row;
    }
  }
  if (maxColumn < minColumn || maxRow < minRow) {
    return {
      minX: view.originXM,
      maxX: view.originXM + view.width * pm,
      minY: view.originYM,
      maxY: view.originYM + view.height * pm,
    };
  }
  return {
    minX: view.originXM + minColumn * pm,
    maxX: view.originXM + (maxColumn + 1) * pm,
    minY: view.originYM + minRow * pm,
    maxY: view.originYM + (maxRow + 1) * pm,
  };
}

function navPixelMetres(view = navMap) {
  return mapPixelMetres(view);
}

function navKnownBounds(view = navMap) {
  return mapKnownBounds(view);
}

const NAV_MIN_SPAN_M = 0.4;
const NAV_FIT_PADDING = 1.15;

function navMaxSpan(view = navMap) {
  const pm = navPixelMetres(view);
  return Math.max(view.width * pm, view.height * pm) * 1.5;
}

function navCanvasAspect(view = navMap) {
  const rect = ui.navCanvas.getBoundingClientRect();
  if (rect.width > 0 && rect.height > 0) return rect.width / rect.height;
  return view.width / view.height;
}

function fitNavView() {
  if (!navMap) return;
  if (!navBounds) navBounds = navKnownBounds();
  const bounds = navBounds;
  const aspect = navCanvasAspect();
  const widthM = bounds.maxX - bounds.minX;
  const heightM = bounds.maxY - bounds.minY;
  let spanY = Math.max(heightM, widthM / aspect) * NAV_FIT_PADDING;
  spanY = clamp(spanY, NAV_MIN_SPAN_M, navMaxSpan());
  // The viewport stores one span so the map stays square at any canvas aspect.
  navViewport = {
    centerX: (bounds.minX + bounds.maxX) / 2,
    centerY: (bounds.minY + bounds.maxY) / 2,
    spanY,
    manual: false,
  };
}

function resetNavViewport() {
  navViewport = null;
  navDrag = null;
  navBounds = null;
  navSuppressClickAt = 0;
  nav3dCamera = null;
  nav3dData = null;
  ui.navCanvas.classList.remove("dragging");
}

function navScreenToWorld(clientX, clientY) {
  const rect = ui.navCanvas.getBoundingClientRect();
  if (!(rect.width > 0) || !(rect.height > 0) || !navViewport) return null;
  const aspect = rect.width / rect.height;
  const fx = clamp((clientX - rect.left) / rect.width, 0, 1);
  const fy = clamp((clientY - rect.top) / rect.height, 0, 1);
  const spanX = navViewport.spanY * aspect;
  return {
    x: navViewport.centerX + (fx - 0.5) * spanX,
    y: navViewport.centerY + (0.5 - fy) * navViewport.spanY,
    fx,
    fy,
  };
}

function redrawNavMap() {
  if (snapshot && snapshot.navigation) {
    drawNavMap(snapshot.navigation);
    updateNavMapNote(snapshot.navigation);
  }
}

function zoomNavAt(factor, clientX, clientY) {
  if (!navMap) return;
  if (!navViewport) fitNavView();
  if (!navViewport) return;
  const rect = ui.navCanvas.getBoundingClientRect();
  if (!(rect.width > 0) || !(rect.height > 0)) return;
  const aspect = rect.width / rect.height;
  const spanY = clamp(navViewport.spanY * factor, NAV_MIN_SPAN_M, navMaxSpan());
  const spanX = spanY * aspect;
  let centerX = navViewport.centerX;
  let centerY = navViewport.centerY;
  if (Number.isFinite(clientX) && Number.isFinite(clientY)) {
    const world = navScreenToWorld(clientX, clientY);
    if (world) {
      centerX = world.x - (world.fx - 0.5) * spanX;
      centerY = world.y - (0.5 - world.fy) * spanY;
    }
  }
  navViewport = { centerX, centerY, spanY, manual: true };
  redrawNavMap();
}

function zoomNavCenter(factor) {
  if (!navMap) return;
  if (nav3dEnabled) {
    zoomNav3d(factor);
    return;
  }
  if (!navViewport) return;
  const rect = ui.navCanvas.getBoundingClientRect();
  zoomNavAt(factor, rect.left + rect.width / 2, rect.top + rect.height / 2);
}

function updateNavMapNote(nav) {
  if (!navMap) return;
  const cellCm = Math.round(navPixelMetres() * 100);
  const name = nav && nav.map ? nav.map.split("/").pop() : "map";
  if (nav3dEnabled) {
    const voxelTotal = Number.isFinite(navMap.voxelTotal) ? navMap.voxelTotal : 0;
    const voxelShown = Array.isArray(navMap.voxels) ? navMap.voxels.length : 0;
    const voxelResCm = Number.isFinite(navMap.voxelResolutionM)
      ? Math.round(navMap.voxelResolutionM * 100)
      : 2;
    const cap =
      voxelShown < voxelTotal ? ` (showing the ${voxelShown} strongest)` : "";
    const evidence =
      voxelTotal > 0
        ? `${voxelTotal} repeated voxels at ${voxelResCm} cm${cap} coloured blue (low) to red (high)`
        : "no repeated 3D voxels stored in this map; the floor map and route are shown";
    ui.navMapNote.textContent =
      `${name}: ${navMap.width}×${navMap.height} at ${cellCm} cm/cell · 3D: ${evidence} · ` +
      "green path, orange waypoint/prior, blue robot · drag orbit, Shift-drag pan, wheel zoom, Fit or double-click resets";
    return;
  }
  const span = navViewport ? ` · view ${navViewport.spanY.toFixed(1)} m tall` : "";
  ui.navMapNote.textContent =
    `${name}: ${navMap.width}×${navMap.height} at ${cellCm} cm/cell${span} · ` +
    "green path, orange waypoint/prior, blue robot · drag pan, wheel zoom, click waypoint, Shift-click initial pose";
}

function drawNavMap(nav) {
  const frame = canvasFrame(ui.navCanvas);
  if (!frame) return;
  const { ctx, width, height } = frame;
  ctx.clearRect(0, 0, width, height);
  if (!navMap || !navBitmap) return;
  if (nav3dEnabled) {
    drawNav3d(frame, nav);
    return;
  }
  if (!navViewport || !navViewport.manual) fitNavView();
  if (!navViewport) return;

  const spanY = navViewport.spanY;
  const spanX = spanY * (width / height);
  const minX = navViewport.centerX - spanX / 2;
  const minY = navViewport.centerY - spanY / 2;
  const toX = (x) => ((x - minX) / spanX) * width;
  const toY = (y) => height - ((y - minY) / spanY) * height;

  const pixelMetres = navPixelMetres();
  const left = toX(navMap.originXM);
  const right = toX(navMap.originXM + navMap.width * pixelMetres);
  const top = toY(navMap.originYM + navMap.height * pixelMetres);
  const bottom = toY(navMap.originYM);
  ctx.imageSmoothingEnabled = false;
  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, width, height);
  ctx.clip();
  ctx.drawImage(
    navBitmap,
    0,
    0,
    navMap.width,
    navMap.height,
    left,
    top,
    right - left,
    bottom - top,
  );

  const path = nav && Array.isArray(nav.pathPoints) ? nav.pathPoints : [];
  if (path.length >= 2) {
    ctx.strokeStyle = "#34d399";
    ctx.lineWidth = 2;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    path.forEach((point, index) => {
      const px = toX(point[0]);
      const py = toY(point[1]);
      if (index === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  if (nav && nav.priorXM != null && nav.priorYM != null) {
    const qx = toX(nav.priorXM);
    const qy = toY(nav.priorYM);
    ctx.strokeStyle = "rgba(255, 176, 32, 0.65)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(qx, qy, 5, 0, Math.PI * 2);
    ctx.stroke();
  }

  const activeRoute = nav && Array.isArray(nav.routePoints) ? nav.routePoints : [];
  const activeIndex = nav && Number.isFinite(nav.waypointIndex) ? nav.waypointIndex : 0;
  if (activeRoute.length > 1) {
    activeRoute.forEach((point, index) => {
      const px = toX(point[0]);
      const py = toY(point[1]);
      const active = index === activeIndex;
      const done = index < activeIndex;
      ctx.strokeStyle = active ? "#ffb020" : done ? "rgba(52, 211, 153, 0.55)" : "rgba(255, 176, 32, 0.65)";
      ctx.fillStyle = active ? "rgba(255, 176, 32, 0.25)" : "rgba(13, 20, 28, 0.65)";
      ctx.lineWidth = active ? 2 : 1.25;
      ctx.beginPath();
      ctx.arc(px, py, active ? 7 : 5, 0, Math.PI * 2);
      if (active || !done) ctx.fill();
      ctx.stroke();
      ctx.fillStyle = active ? "#ffb020" : done ? "rgba(52, 211, 153, 0.8)" : "#c7d2de";
      ctx.font = "10px ui-monospace, SFMono-Regular, Menlo, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(index + 1), px, py + 0.5);
    });
  }

  if (nav && nav.goalXM != null) {
    const gx = toX(nav.goalXM);
    const gy = toY(nav.goalYM);
    ctx.strokeStyle = "#ffb020";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(gx - 7, gy);
    ctx.lineTo(gx + 7, gy);
    ctx.moveTo(gx, gy - 7);
    ctx.lineTo(gx, gy + 7);
    ctx.stroke();
  }

  if (navPendingRoute.length) {
    ctx.save();
    ctx.strokeStyle = "#6ee7f9";
    ctx.fillStyle = "rgba(110, 231, 249, 0.18)";
    ctx.lineWidth = 1.5;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    navPendingRoute.forEach((point, index) => {
      const px = toX(point[0]);
      const py = toY(point[1]);
      if (index === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = "10px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    navPendingRoute.forEach((point, index) => {
      const px = toX(point[0]);
      const py = toY(point[1]);
      ctx.beginPath();
      ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#6ee7f9";
      ctx.fillText(String(index + 1), px, py + 0.5);
      ctx.fillStyle = "rgba(110, 231, 249, 0.18)";
    });
    ctx.restore();
  }

  if (nav && nav.xM != null) {
    const px = toX(nav.xM);
    const py = toY(nav.yM);
    // Map yaw is counter-clockwise from +x; canvas y grows downward.
    const heading = -((nav.yawDeg || 0) * Math.PI) / 180;
    ctx.fillStyle = "#3fb6ff";
    ctx.beginPath();
    ctx.arc(px, py, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#3fb6ff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(px, py);
    ctx.lineTo(px + Math.cos(heading) * 13, py + Math.sin(heading) * 13);
    ctx.stroke();
  }
  ctx.restore();
}

function navCanvasGoal(event) {
  if (nav3dEnabled) return;
  if (performance.now() - navSuppressClickAt < 400) {
    navSuppressClickAt = 0;
    return;
  }
  if (!navMap || !navViewport) return;
  const world = navScreenToWorld(event.clientX, event.clientY);
  if (!world) return;
  // The click lands on the nearest cell centre, so the posted goal is inside
  // the cell the operator pointed at rather than on a pixel boundary.
  const pixelMetres = navPixelMetres();
  const column = Math.floor((world.x - navMap.originXM) / pixelMetres);
  const row = Math.floor((world.y - navMap.originYM) / pixelMetres);
  if (column < 0 || column >= navMap.width || row < 0 || row >= navMap.height) return;
  if (event.shiftKey) {
    ui.navPoseX.value = world.x.toFixed(2);
    ui.navPoseY.value = world.y.toFixed(2);
    ui.navPoseNote.style.color = "";
    ui.navPoseNote.textContent =
      `Picked ${world.x.toFixed(2)}, ${world.y.toFixed(2)}; type the robot heading in degrees, then press Set pose.`;
    return;
  }
  const x = navMap.originXM + (column + 0.5) * pixelMetres;
  const y = navMap.originYM + (row + 0.5) * pixelMetres;
  ui.navX.value = x.toFixed(2);
  ui.navY.value = y.toFixed(2);
  addPendingWaypoint([x, y]);
}

// ------------------------------------------------------- live bench map

function renderMapping(mapping) {
  if (!mapping) {
    ui.mappingState.textContent = "--";
    ui.mappingState.className = "badge";
    resetMappingTracking(null);
    ui.mappingNote.textContent = "No mapping block in this snapshot.";
    ui.mappingToggle.hidden = true;
    setMappingTools(false);
    setMappingConfigControls(null);
    ui.mappingControlStatus.textContent = "--";
    ui.mappingSaveStatus.textContent = "";
    return;
  }
  if (!mapping.enabled) {
    ui.mappingState.textContent = "OFF";
    ui.mappingState.className = "badge";
    resetMappingTracking(null);
    ui.mappingToggle.hidden = true;
    setMappingTools(false);
    setMappingConfigControls(mapping);
    ui.mappingControlStatus.textContent = "disabled";
    ui.mappingSaveStatus.textContent = "";
    ui.mappingMode.textContent = "--";
    ui.mappingPose.textContent = "--";
    ui.mappingScans.textContent = "0";
    ui.mappingSkipped.textContent = "0";
    ui.mappingOccupied.textContent = "0";
    ui.mappingFree.textContent = "0";
    ui.mappingOutside.textContent = "0";
    ui.mappingRays.textContent = "0";
    ui.mappingHeightCells.textContent = "0";
    ui.mappingHeightLayers.textContent = "0";
    ui.mappingHeightRange.textContent = "--";
    ui.mappingNote.textContent =
      "Enable [mapping] in mission.toml to build and save maps from this card.";
    return;
  }

  const state = mapping.state || "idle";
  const active = Boolean(mapping.active);
  const busy = Boolean(mapping.busy);
  const failed = state.startsWith("map error") || Boolean(mapping.error);
  let badge = "IDLE";
  if (failed) badge = "ERROR";
  else if (busy) badge = "SAVING";
  else if (active) badge = state === "waiting for scan" ? "ARMED" : "MAPPING";
  else if (state === "saved map") badge = "SAVED";
  else if (state === "live preview") badge = "LIVE";
  ui.mappingState.textContent = badge;
  ui.mappingState.title = failed && mapping.error ? `${state}: ${mapping.error}` : state;
  ui.mappingState.className =
    "badge" +
    (failed
      ? " bad"
      : busy
        ? " warn"
        : (active && state === "mapping") ||
            state === "saved map" ||
            state === "live preview"
          ? " on"
          : "");
  ui.mappingMode.textContent = mapping.mode || "--";
  setMappingConfigControls(mapping);
  ui.mappingPose.textContent =
    mapping.xM == null
      ? "--"
      : `${mapping.xM.toFixed(2)}, ${mapping.yM.toFixed(2)} @ ${(mapping.yawDeg || 0).toFixed(0)}°`;
  ui.mappingScans.textContent = String(mapping.scans);
  ui.mappingSkipped.textContent = String(mapping.skippedScans);
  ui.mappingOccupied.textContent = String(mapping.occupiedCells);
  ui.mappingFree.textContent = String(mapping.freeCells);
  ui.mappingOutside.textContent = String(mapping.outside);
  ui.mappingRays.textContent = String(mapping.rays);
  ui.mappingHeightCells.textContent = String(mapping.heightCells || 0);
  ui.mappingHeightLayers.textContent = String(mapping.heightLayers || 0);
  ui.mappingHeightRange.textContent =
    mapping.heightMinM == null || mapping.heightMaxM == null
      ? "--"
      : `${mapping.heightMinM.toFixed(2)}..${mapping.heightMaxM.toFixed(2)} m`;
  resetMappingTracking(mapping);

  ui.mappingToggle.hidden = false;
  setMappingTools(Boolean(mappingMap && mappingBitmap));
  ui.mappingToggle.disabled = Boolean(mappingAction) || busy;
  ui.mappingToggle.textContent =
    mappingAction === "start"
      ? "Starting…"
      : mappingAction === "stop"
        ? "Saving map…"
        : busy
          ? "Saving map…"
          : active
            ? "Stop & save map"
            : "Start building map";
  ui.mappingControlStatus.textContent = mappingAction
    ? mappingAction === "start"
      ? "opening session…"
      : "stopping and saving…"
    : busy
      ? "replaying and saving…"
      : active
        ? "recording scans and odometry"
        : mapping.savedPath
          ? "map saved · live preview"
          : state === "live preview"
            ? "live preview"
            : "idle";

  const problem = mappingActionError || mapping.error || "";
  let saveText = problem ? `Mapping error: ${problem}` : "";
  if (!problem && mapping.savedPath) {
    const trackingText =
      mapping.mode === "wheel"
        ? `, scan matching ${mapping.savedMatchedScans ?? 0} matched / ` +
          `${mapping.savedRejectedMatches ?? 0} rejected` +
          `, ${mapping.savedKeyframes ?? 0} keyframes / ` +
          `${mapping.savedLoopClosures ?? 0} loop closures`
        : "";
    const savedRange =
      mapping.savedHeightMinM == null || mapping.savedHeightMaxM == null
        ? ""
        : `, range ${mapping.savedHeightMinM.toFixed(2)}..${mapping.savedHeightMaxM.toFixed(2)} m`;
    const heightText =
      (mapping.savedHeightCells || 0) > 0
        ? `, ${mapping.savedHeightCells} height cells / ${mapping.savedHeightLayers} layers${savedRange}`
        : ", no height evidence";
    saveText =
      `Saved ${mapping.savedPath}: ${mapping.savedScans} scans ` +
      `(${mapping.savedSkippedScans} skipped), ${mapping.savedOccupiedCells} occupied / ` +
      `${mapping.savedFreeCells} free cells, ${mapping.savedOutside} outside` +
      `${trackingText}${heightText}.`;
  }
  if (mapping.sessionPath) {
    saveText += `${saveText ? " " : ""}Session file ${mapping.sessionPath}.`;
  }
  ui.mappingSaveStatus.textContent = saveText || "No mapping session yet.";
  ui.mappingSaveStatus.className =
    "muted small" + (problem ? " bad-text" : "");

  const origin =
    mapping.mode === "wheel"
      ? "Wheel + gyro odometry corrected by scan matching, with per-scan yaw deskew and wall protection."
      : mapping.mode === "handheld"
        ? "Pose follows scan matching between revolutions; drift is unbounded and this is a bench aid, not wheel odometry."
        : "Every revolution is integrated at the start pose; move the sensor only after switching mode.";
  const moving = mapping.movingTracks || 0;
  const motionNote =
    moving > 0
      ? `${moving} moving target${moving === 1 ? "" : "s"} (${mapping.movingCells} cells): orange with direction arrow.`
      : "Orange cells and arrows mark returns detected as moving.";
  const heightRange =
    mapping.heightMinM == null || mapping.heightMaxM == null
      ? ""
      : `, ${mapping.heightMinM.toFixed(2)}..${mapping.heightMaxM.toFixed(2)} m`;
  const voxelTotal =
    mappingMap && Number.isFinite(mappingMap.voxelTotal) ? mappingMap.voxelTotal : 0;
  const voxelShown =
    mappingMap && Array.isArray(mappingMap.voxels) ? mappingMap.voxels.length : 0;
  const voxelResCm =
    mappingMap && Number.isFinite(mappingMap.voxelResolutionM)
      ? Math.round(mappingMap.voxelResolutionM * 100)
      : 2;
  const voxelCapNote =
    voxelShown < voxelTotal
      ? ` (showing the ${voxelShown} strongest in the live preview)`
      : "";
  const heightNote = mapping3dEnabled
    ? voxelTotal > 0
      ? `3D: ${voxelTotal} repeated voxels at ${voxelResCm} cm${voxelCapNote} coloured blue (low) to red (high)${heightRange}; drag to orbit, shift-drag to pan, wheel to zoom, Fit or double-click resets.`
      : "3D: no repeated voxels yet; the floor map and pose are shown until returns repeat at the same 3D cell."
    : (mapping.heightCells || 0) > 0
      ? `Height: ${mapping.heightCells} cells across ${mapping.heightLayers} of 16 bands${heightRange}; press 3D to inspect the voxels.`
      : "Height: no tilt-derived observations yet (needs attitude and LiDAR mount height).";
  ui.mappingNote.textContent = mappingMapError
    ? `live map: ${mappingMapError}`
    : `${origin} ${motionNote} ${heightNote}`;
  ensureMappingMap(mapping);
  drawMappingMap(mapping);
}

function resetMappingTracking(mapping) {
  const tracking = mapping && mapping.mode === "wheel" ? mapping.tracking : null;
  const badge = ui.mappingTracking;
  if (!tracking) {
    badge.textContent = "--";
    badge.className = "badge";
    badge.title =
      mapping && mapping.enabled && mapping.mode === "wheel"
        ? "Waiting for the first wheel mapping scan."
        : "Wheel scan-matching tracking is not active in this mode.";
    ui.mappingTrackMatched.textContent = "0";
    ui.mappingTrackRejected.textContent = "0";
    ui.mappingTrackRms.textContent = "--";
    ui.mappingTrackInliers.textContent = "--";
    ui.mappingTrackCorrection.textContent = "--";
    ui.mappingTrackOffset.textContent = "--";
    ui.mappingTrackStatus.textContent =
      mapping && mapping.mode === "wheel"
        ? "Wheel scan matching: waiting for scans."
        : "Wheel scan matching applies only in wheel mode.";
    return;
  }

  const matched = Number(tracking.matched) || 0;
  const rejected = Number(tracking.rejected) || 0;
  const attempts = matched + rejected;
  const consecutive = Number(tracking.consecutiveRejected) || 0;
  const reason = tracking.lastReason || "";
  let label = "TRACK --";
  let cls = "badge";
  if (tracking.degraded) {
    label = "TRACK WARN";
    cls = "badge warn";
  } else if (attempts === 0) {
    label = "TRACK WARMUP";
  } else if (tracking.lastAccepted) {
    label = "TRACK OK";
    cls = "badge on";
  } else if (tracking.lastAttempted) {
    label = "TRACK RETRY";
    cls = "badge warn";
  } else {
    label = "TRACK WAIT";
  }
  badge.textContent = label;
  badge.className = cls;
  badge.title =
    `${matched} matched, ${rejected} rejected` +
    (reason ? `; last: ${reason}` : "");

  ui.mappingTrackMatched.textContent = String(matched);
  ui.mappingTrackRejected.textContent = String(rejected);
  ui.mappingTrackRms.textContent =
    tracking.lastRmsM == null ? "--" : `${tracking.lastRmsM.toFixed(3)} m`;
  ui.mappingTrackInliers.textContent =
    tracking.lastInliers == null
      ? "--"
      : `${tracking.lastInliers}/${tracking.lastUsed ?? "?"}`;
  ui.mappingTrackCorrection.textContent =
    tracking.lastCorrectionM == null
      ? "--"
      : `${(tracking.lastCorrectionM ?? 0).toFixed(2)} m @ ` +
        `${(tracking.lastCorrectionDeg || 0).toFixed(1)}°`;
  ui.mappingTrackOffset.textContent =
    `${(tracking.odomOffsetM || 0).toFixed(2)} m @ ` +
    `${(tracking.odomOffsetDeg || 0).toFixed(1)}°`;

  let status = "";
  if (attempts > 0) {
    const percent = Math.round((matched / attempts) * 100);
    status +=
      `Wheel scan matching: ${matched} matched, ${rejected} rejected ` +
      `(${percent}% accepted)`;
  } else {
    status += "Wheel scan matching: warming up on the first mapped walls";
  }
  if (tracking.lastAttempted && !tracking.lastAccepted && reason) {
    status += `; last match rejected: ${reason}`;
  } else if (reason) {
    status += `; ${reason}`;
  }
  if (tracking.degraded) {
    status +=
      `; WARNING: ${consecutive} consecutive matches rejected, ` +
      "pose is following wheel odometry";
  }
  if (tracking.lastRmsM != null) {
    status += `; last RMS ${tracking.lastRmsM.toFixed(3)} m`;
  }
  if (tracking.lastAttempted) {
    const correction = tracking.lastAccepted
      ? `; corrected ${(tracking.lastCorrectionM ?? 0).toFixed(2)} m @ ` +
        `${(tracking.lastCorrectionDeg || 0).toFixed(1)}°`
      : "";
    status +=
      `; odometry offset ${(tracking.odomOffsetM || 0).toFixed(2)} m @ ` +
      `${(tracking.odomOffsetDeg || 0).toFixed(1)}°${correction}`;
  }
  ui.mappingTrackStatus.textContent = status + ".";
}

function setMappingTools(visible) {
  for (const button of [
    ui.mapping3dToggle,
    ui.mappingFit,
    ui.mappingZoomOut,
    ui.mappingZoomIn,
  ]) {
    button.hidden = !visible;
    button.disabled = !visible;
  }
  ui.mapping3dToggle.classList.toggle("primary", mapping3dEnabled);
  ui.mapping3dToggle.title = mapping3dEnabled
    ? "Back to the 2D map"
    : "Interactive 3D view with height-coloured voxels";
  ui.mappingCanvas.classList.toggle("mode-3d", mapping3dEnabled);
}

function mappingGridMetres(mapping) {
  if (!mapping || !Array.isArray(mapping.cells) || !mapping.resolutionM) return null;
  return Math.round(mapping.cells[0] * mapping.resolutionM * 10) / 10;
}

function setMappingConfigControls(mapping) {
  const enabled = Boolean(mapping && mapping.enabled);
  const locked = !enabled || Boolean(mapping.active) || Boolean(mapping.busy) || mappingConfigBusy;
  ui.mappingModeSelect.disabled = locked;
  ui.mappingGridSelect.disabled = locked;
  ui.mappingConfigApply.disabled = locked;
  if (!enabled) {
    ui.mappingConfigStatus.textContent = mapping ? "disabled in mission.toml" : "--";
    ui.mappingConfigStatus.className = "muted small";
    return;
  }
  if (mappingConfigError) {
    ui.mappingConfigStatus.textContent = mappingConfigError;
    ui.mappingConfigStatus.className = "muted small bad-text";
    return;
  }
  if (mappingConfigBusy) {
    ui.mappingConfigStatus.textContent = "applying…";
    ui.mappingConfigStatus.className = "muted small";
    return;
  }
  const gridM = mappingGridMetres(mapping);
  if (!mappingConfigDirty) {
    if (
      mapping.mode &&
      [...ui.mappingModeSelect.options].some((option) => option.value === mapping.mode)
    ) {
      ui.mappingModeSelect.value = mapping.mode;
    }
    if (gridM != null) {
      const known = [...ui.mappingGridSelect.options].some(
        (option) => Number(option.value) === gridM,
      );
      if (!known) {
        const option = document.createElement("option");
        option.value = String(gridM);
        option.textContent = `${gridM} × ${gridM} m`;
        ui.mappingGridSelect.append(option);
      }
      ui.mappingGridSelect.value = String(gridM);
    }
  }
  const lockedReason = mapping.active
    ? "stop the mapping session to change"
    : mapping.busy
      ? "saving…"
      : mappingConfigDirty
        ? `apply to switch from ${mapping.mode || "--"} · ${gridM ?? "--"} m`
        : `current ${mapping.mode || "--"} · ${gridM ?? "--"} m`;
  ui.mappingConfigStatus.textContent = lockedReason;
  ui.mappingConfigStatus.className = "muted small";
}

async function applyMappingConfig() {
  if (!loggedIn || mappingConfigBusy) return;
  const mode = ui.mappingModeSelect.value;
  const gridM = Number(ui.mappingGridSelect.value);
  if (!mode || !Number.isFinite(gridM)) return;
  mappingConfigBusy = true;
  mappingConfigError = "";
  if (snapshot && snapshot.mapping) setMappingConfigControls(snapshot.mapping);
  try {
    const data = await api("/api/mapping/config", {
      method: "POST",
      body: JSON.stringify({ mode, gridM }),
    });
    mappingConfigDirty = false;
    if (snapshot) snapshot.mapping = data;
    resetMappingPreview();
  } catch (error) {
    if (error.message === "unauthorized") return;
    mappingConfigError = error.message;
  } finally {
    mappingConfigBusy = false;
    if (snapshot && snapshot.mapping) renderMapping(snapshot.mapping);
  }
}

// World metres covered by one preview pixel.
function mappingPixelMetres(view = mappingMap) {
  return mapPixelMetres(view);
}

function mappingKnownBounds(view = mappingMap) {
  return mapKnownBounds(view);
}

const MAPPING_MIN_SPAN_M = 0.4;
const MAPPING_FIT_PADDING = 1.15;

function mappingCanvasAspect(view = mappingMap) {
  const rect = ui.mappingCanvas.getBoundingClientRect();
  if (rect.width > 0 && rect.height > 0) return rect.width / rect.height;
  return view.width / view.height;
}

function mappingMaxSpan(view = mappingMap) {
  const pm = mappingPixelMetres(view);
  const aspect = mappingCanvasAspect(view);
  // Cover both grid dimensions at any canvas aspect so zooming out does not
  // clip the map in a wide viewport; only a little margin beyond is useful.
  return Math.max(view.height * pm, (view.width * pm) / aspect) * 1.25;
}

function fitMappingView() {
  if (!mappingMap) return;
  const bounds = mappingKnownBounds();
  const view = mappingMap;
  const aspect = mappingCanvasAspect(view);
  const widthM = bounds.maxX - bounds.minX;
  const heightM = bounds.maxY - bounds.minY;
  let spanY = Math.max(heightM, widthM / aspect) * MAPPING_FIT_PADDING;
  spanY = clamp(spanY, MAPPING_MIN_SPAN_M, mappingMaxSpan(view));
  const spanX = spanY * aspect;
  mappingViewport = {
    centerX: (bounds.minX + bounds.maxX) / 2,
    centerY: (bounds.minY + bounds.maxY) / 2,
    spanX,
    spanY,
    manual: false,
  };
}

function resetMappingViewport() {
  mappingViewport = null;
  mappingDrag = null;
  ui.mappingCanvas.classList.remove("dragging");
}

function mappingScreenToWorld(clientX, clientY) {
  const rect = ui.mappingCanvas.getBoundingClientRect();
  const fx = clamp((clientX - rect.left) / rect.width, 0, 1);
  const fy = clamp((clientY - rect.top) / rect.height, 0, 1);
  const { centerX, centerY, spanX, spanY } = mappingViewport;
  return {
    x: centerX + (fx - 0.5) * spanX,
    y: centerY + (0.5 - fy) * spanY,
    fx,
    fy,
  };
}

function zoomMappingAt(factor, clientX, clientY) {
  if (!mappingMap || !mappingViewport) return;
  const aspect = mappingCanvasAspect();
  const maxSpanY = mappingMaxSpan();
  let spanY = clamp(mappingViewport.spanY * factor, MAPPING_MIN_SPAN_M, maxSpanY);
  const spanX = spanY * aspect;
  let centerX = mappingViewport.centerX;
  let centerY = mappingViewport.centerY;
  if (Number.isFinite(clientX) && Number.isFinite(clientY)) {
    const world = mappingScreenToWorld(clientX, clientY);
    centerX = world.x - (world.fx - 0.5) * spanX;
    centerY = world.y - (0.5 - world.fy) * spanY;
  }
  mappingViewport = {
    centerX,
    centerY,
    spanX,
    spanY,
    manual: true,
  };
  if (snapshot && snapshot.mapping) drawMappingMap(snapshot.mapping);
}

const MAP_3D_FOV_DEG = 45;
const MAP_3D_MIN_DISTANCE = 0.5;
const MAP_3D_MAX_DISTANCE = 300;
const MAP_3D_TILE_CAP = 30000;

function buildMap3dData(view) {
  const pixelMetres = mapPixelMetres(view);
  const bounds = mapKnownBounds(view);
  const tiles = [];
  if (
    typeof view.pixels === "string" &&
    view.pixels.length === view.width * view.height
  ) {
    for (let row = 0; row < view.height; row += 1) {
      const base = row * view.width;
      for (let column = 0; column < view.width; column += 1) {
        if (view.pixels.charCodeAt(base + column) !== 50) continue;
        tiles.push([
          view.originXM + (column + 0.5) * pixelMetres,
          view.originYM + (row + 0.5) * pixelMetres,
        ]);
      }
    }
  }
  let drawnTiles = tiles;
  if (tiles.length > MAP_3D_TILE_CAP) {
    const stride = Math.ceil(tiles.length / MAP_3D_TILE_CAP);
    drawnTiles = tiles.filter((_, index) => index % stride === 0);
  }
  const motionTiles = [];
  if (
    typeof view.motion === "string" &&
    view.motion.length === view.width * view.height
  ) {
    for (let row = 0; row < view.height; row += 1) {
      const base = row * view.width;
      for (let column = 0; column < view.width; column += 1) {
        if (view.motion[base + column] !== "1") continue;
        motionTiles.push([
          view.originXM + (column + 0.5) * pixelMetres,
          view.originYM + (row + 0.5) * pixelMetres,
        ]);
      }
    }
  }
  const voxels = [];
  let voxelMaxZ = 0;
  const voxelList = Array.isArray(view.voxels) ? view.voxels : [];
  const voxelResolutionM = Number.isFinite(view.voxelResolutionM)
    ? view.voxelResolutionM
    : 0.02;
  for (const voxel of voxelList) {
    const x = Number(voxel.xMm) / 1000;
    const y = Number(voxel.yMm) / 1000;
    const z = Number(voxel.zMm) / 1000;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    const band = clamp(z / 0.25, 0, 15);
    const color = heightBandColor(band);
    voxels.push({
      x,
      y,
      z,
      color: `rgb(${color[0]}, ${color[1]}, ${color[2]})`,
    });
    if (z > voxelMaxZ) voxelMaxZ = z;
  }
  return {
    view,
    bounds,
    pixelMetres,
    tiles: drawnTiles,
    tileTotal: tiles.length,
    motionTiles,
    voxels,
    voxelMaxZ,
    voxelResolutionM,
  };
}

function mapping3dDataFor(view) {
  if (mapping3dData && mapping3dData.view === view) return mapping3dData;
  mapping3dData = buildMap3dData(view);
  return mapping3dData;
}

function nav3dDataFor(view) {
  if (nav3dData && nav3dData.view === view) return nav3dData;
  nav3dData = buildMap3dData(view);
  return nav3dData;
}

function fitMap3d(aspect, data, prior, keepAngles = false) {
  const bounds = data.bounds;
  const widthM = Math.max(0.5, bounds.maxX - bounds.minX);
  const heightM = Math.max(0.5, bounds.maxY - bounds.minY);
  const maxZ = Math.max(0.5, data.voxelMaxZ);
  const radius = 0.5 * Math.hypot(widthM, heightM, maxZ) * 1.08;
  const vfov = (MAP_3D_FOV_DEG * Math.PI) / 180;
  const hfov = 2 * Math.atan(Math.tan(vfov / 2) * Math.max(0.25, aspect || 1));
  const halfFov = Math.min(vfov, hfov) / 2;
  const distance = clamp(
    radius / Math.max(0.1, Math.sin(halfFov)),
    MAP_3D_MIN_DISTANCE,
    MAP_3D_MAX_DISTANCE,
  );
  return {
    targetX: (bounds.minX + bounds.maxX) / 2,
    targetY: (bounds.minY + bounds.maxY) / 2,
    targetZ: clamp(maxZ * 0.35, 0.15, 1.5),
    yaw: keepAngles && prior ? prior.yaw : -Math.PI / 2 + 0.45,
    pitch: keepAngles && prior ? prior.pitch : 0.72,
    distance,
    manual: false,
  };
}

function fitMapping3d(aspect, keepAngles = false) {
  if (!mappingMap) return;
  mapping3dCamera = fitMap3d(
    aspect,
    mapping3dDataFor(mappingMap),
    mapping3dCamera,
    keepAngles,
  );
}

function fitNav3d(aspect, keepAngles = false) {
  if (!navMap) return;
  nav3dCamera = fitMap3d(aspect, nav3dDataFor(navMap), nav3dCamera, keepAngles);
}

function map3dProjector(camera, width, height) {
  const focal = height / 2 / Math.tan((MAP_3D_FOV_DEG * Math.PI) / 360);
  const cp = Math.cos(camera.pitch);
  const sp = Math.sin(camera.pitch);
  const cy = Math.cos(camera.yaw);
  const sy = Math.sin(camera.yaw);
  // Unit forward vector from the orbiting camera toward its target.
  const fx = -cp * cy;
  const fy = -cp * sy;
  const fz = -sp;
  let rx = fy;
  let ry = -fx;
  const rlen = Math.hypot(rx, ry);
  if (rlen > 1e-9) {
    rx /= rlen;
    ry /= rlen;
  }
  const ux = ry * fz;
  const uy = -rx * fz;
  const uz = rx * fy - ry * fx;
  const camX = camera.targetX + camera.distance * cp * cy;
  const camY = camera.targetY + camera.distance * cp * sy;
  const camZ = camera.targetZ + camera.distance * sp;
  const project = (x, y, z) => {
    const dx = x - camX;
    const dy = y - camY;
    const dz = z - camZ;
    const depth = dx * fx + dy * fy + dz * fz;
    if (depth <= 0.05) return null;
    return {
      x: width / 2 + ((dx * rx + dy * ry) * focal) / depth,
      y: height / 2 - ((dx * ux + dy * uy + dz * uz) * focal) / depth,
      depth,
    };
  };
  return { project, focal };
}

function zoomMapping3d(factor) {
  if (!mappingMap) return;
  if (!mapping3dCamera) fitMapping3d(mappingCanvasAspect());
  if (!mapping3dCamera) return;
  mapping3dCamera = {
    ...mapping3dCamera,
    distance: clamp(
      mapping3dCamera.distance * factor,
      MAP_3D_MIN_DISTANCE,
      MAP_3D_MAX_DISTANCE,
    ),
    manual: true,
  };
  if (snapshot && snapshot.mapping) drawMappingMap(snapshot.mapping);
}

function zoomNav3d(factor) {
  if (!navMap) return;
  if (!nav3dCamera) fitNav3d(navCanvasAspect());
  if (!nav3dCamera) return;
  nav3dCamera = {
    ...nav3dCamera,
    distance: clamp(
      nav3dCamera.distance * factor,
      MAP_3D_MIN_DISTANCE,
      MAP_3D_MAX_DISTANCE,
    ),
    manual: true,
  };
  redrawNavMap();
}

function zoomMappingCenter(factor) {
  if (!mappingMap) return;
  if (mapping3dEnabled) {
    zoomMapping3d(factor);
    return;
  }
  if (!mappingViewport) return;
  const rect = ui.mappingCanvas.getBoundingClientRect();
  zoomMappingAt(factor, rect.left + rect.width / 2, rect.top + rect.height / 2);
}

function resetMappingPreview() {
  mappingMap = null;
  mappingBitmap = null;
  mappingMotionBitmap = null;
  mapping3dCamera = null;
  mapping3dData = null;
  mappingMapRevision = -1;
  mappingMapLoading = false;
  mappingMapRetryAt = 0;
  mappingMapFetchedAt = 0;
  mappingMapError = "";
  resetMappingViewport();
}

async function toggleMapping() {
  if (!loggedIn || mappingAction) return;
  const active = Boolean(snapshot && snapshot.mapping && snapshot.mapping.active);
  mappingAction = active ? "stop" : "start";
  mappingActionError = "";
  if (snapshot && snapshot.mapping) renderMapping(snapshot.mapping);
  try {
    const data = await api(
      active ? "/api/mapping/stop" : "/api/mapping/start",
      { method: "POST" },
    );
    if (!active) resetMappingPreview();
    if (snapshot) {
      snapshot.mapping = data;
      renderMapping(data);
    }
  } catch (error) {
    if (error.message === "unauthorized") return;
    mappingActionError = error.message;
    if (snapshot && snapshot.mapping) renderMapping(snapshot.mapping);
  } finally {
    mappingAction = "";
    if (snapshot && snapshot.mapping) renderMapping(snapshot.mapping);
  }
}

// The live preview changes as scans arrive; two fetches per second keep a
// moving return visible on the canvas while staying cheap for the uplink.
const MAPPING_MAP_REFRESH_MS = 500;

async function ensureMappingMap(mapping) {
  if (!mapping || !mapping.enabled) return;
  if (mapping.viewRevision < 1) {
    if (mappingMapRevision !== -1) resetMappingPreview();
    return;
  }
  if (mappingMapRevision === mapping.viewRevision) return;
  if (mappingMapLoading || Date.now() < mappingMapRetryAt) return;
  if (Date.now() - mappingMapFetchedAt < MAPPING_MAP_REFRESH_MS) return;
  mappingMapLoading = true;
  mappingMapFetchedAt = Date.now();
  try {
    const view = await api("/api/mapping/map");
    mappingMap = view;
    mappingBitmap = drawMapBitmap(view);
    mappingMotionBitmap = drawMotionBitmap(view);
    mapping3dData = null;
    mappingMapRevision = mapping.viewRevision;
    mappingMapError = "";
    if (!mappingViewport || !mappingViewport.manual) fitMappingView();
    if (mapping.enabled) setMappingTools(true);
  } catch (error) {
    if (error.message === "unauthorized") return;
    mappingMapError = error.message;
    mappingMapRetryAt = Date.now() + 2000;
  } finally {
    mappingMapLoading = false;
  }
}

function drawMotionBitmap(view) {
  const canvas = document.createElement("canvas");
  canvas.width = view.width;
  canvas.height = view.height;
  const ctx = canvas.getContext("2d");
  const image = ctx.createImageData(view.width, view.height);
  if (typeof view.motion !== "string") return canvas;
  for (let row = 0; row < view.height; row += 1) {
    for (let column = 0; column < view.width; column += 1) {
      if (view.motion[row * view.width + column] !== "1") continue;
      const offset = ((view.height - 1 - row) * view.width + column) * 4;
      image.data[offset] = 255;
      image.data[offset + 1] = 159;
      image.data[offset + 2] = 28;
      image.data[offset + 3] = 235;
    }
  }
  ctx.putImageData(image, 0, 0);
  return canvas;
}

function drawMap3dScene(frame, view, data, camera, overlay) {
  const { ctx, width, height } = frame;
  const { project, focal } = map3dProjector(camera, width, height);
  const { minX, maxX, minY, maxY } = data.bounds;

  const floor = [
    project(minX, minY, 0),
    project(maxX, minY, 0),
    project(maxX, maxY, 0),
    project(minX, maxY, 0),
  ];
  if (floor.every(Boolean)) {
    ctx.beginPath();
    ctx.moveTo(floor[0].x, floor[0].y);
    for (let i = 1; i < floor.length; i += 1) ctx.lineTo(floor[i].x, floor[i].y);
    ctx.closePath();
    ctx.fillStyle = "rgba(18, 28, 38, 0.88)";
    ctx.fill();
    ctx.strokeStyle = "rgba(86, 116, 145, 0.58)";
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  const span = Math.max(maxX - minX, maxY - minY);
  const step = span > 60 ? 10 : span > 25 ? 5 : span > 10 ? 2 : 1;
  ctx.strokeStyle = "rgba(88, 116, 143, 0.24)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  const firstX = Math.ceil(minX / step) * step;
  const firstY = Math.ceil(minY / step) * step;
  const countX = Math.floor((maxX - firstX) / step) + 1;
  const countY = Math.floor((maxY - firstY) / step) + 1;
  if (countX > 0 && countX < 1000) {
    for (let i = 0; i < countX; i += 1) {
      const x = firstX + i * step;
      const a = project(x, minY, 0);
      const b = project(x, maxY, 0);
      if (!a || !b) continue;
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    }
  }
  if (countY > 0 && countY < 1000) {
    for (let i = 0; i < countY; i += 1) {
      const y = firstY + i * step;
      const a = project(minX, y, 0);
      const b = project(maxX, y, 0);
      if (!a || !b) continue;
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    }
  }
  ctx.stroke();

  if (data.tiles.length > 0) {
    const half = data.pixelMetres * 0.52;
    const z = 0.004;
    ctx.beginPath();
    for (const tile of data.tiles) {
      const a = project(tile[0] - half, tile[1] - half, z);
      const b = project(tile[0] + half, tile[1] - half, z);
      const c = project(tile[0] + half, tile[1] + half, z);
      const d = project(tile[0] - half, tile[1] + half, z);
      if (!a || !b || !c || !d) continue;
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.lineTo(c.x, c.y);
      ctx.lineTo(d.x, d.y);
      ctx.closePath();
    }
    ctx.fillStyle = "rgba(198, 216, 234, 0.82)";
    ctx.fill();
  }

  if (data.motionTiles.length > 0) {
    const half = data.pixelMetres * 0.55;
    const z = 0.012;
    ctx.beginPath();
    for (const tile of data.motionTiles) {
      const a = project(tile[0] - half, tile[1] - half, z);
      const b = project(tile[0] + half, tile[1] - half, z);
      const c = project(tile[0] + half, tile[1] + half, z);
      const d = project(tile[0] - half, tile[1] + half, z);
      if (!a || !b || !c || !d) continue;
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.lineTo(c.x, c.y);
      ctx.lineTo(d.x, d.y);
      ctx.closePath();
    }
    ctx.fillStyle = "rgba(255, 159, 28, 0.9)";
    ctx.fill();
  }

  if (data.voxels.length > 0) {
    const items = [];
    for (const voxel of data.voxels) {
      const p = project(voxel.x, voxel.y, voxel.z);
      if (!p) continue;
      if (p.x < -20 || p.y < -20 || p.x > width + 20 || p.y > height + 20) continue;
      const size = clamp(
        (data.voxelResolutionM * 1.35 * focal) / p.depth,
        1.4,
        14,
      );
      items.push({ x: p.x, y: p.y, depth: p.depth, size, color: voxel.color });
    }
    items.sort((a, b) => b.depth - a.depth);
    for (const item of items) {
      ctx.fillStyle = item.color;
      ctx.fillRect(
        item.x - item.size / 2,
        item.y - item.size / 2,
        item.size,
        item.size,
      );
    }
  }

  for (const arrow of (view && view.arrows) || []) {
    const speed = Math.hypot(arrow.vxMps || 0, arrow.vyMps || 0);
    if (!(speed > 1e-3)) continue;
    const length = Math.min(1.5, 0.3 + speed * 0.35);
    const base = project(arrow.xM, arrow.yM, 0.04);
    const tip = project(
      arrow.xM + (arrow.vxMps / speed) * length,
      arrow.yM + (arrow.vyMps / speed) * length,
      0.04,
    );
    if (!base || !tip) continue;
    const angle = Math.atan2(tip.y - base.y, tip.x - base.x);
    ctx.strokeStyle = "#ff9f1c";
    ctx.fillStyle = "#ff9f1c";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(base.x, base.y);
    ctx.lineTo(tip.x, tip.y);
    ctx.stroke();
    const head = Math.min(10, Math.hypot(tip.x - base.x, tip.y - base.y) * 0.45);
    for (const offset of [-0.45, 0.45]) {
      ctx.beginPath();
      ctx.moveTo(tip.x, tip.y);
      ctx.lineTo(
        tip.x - Math.cos(angle + offset) * head,
        tip.y - Math.sin(angle + offset) * head,
      );
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.arc(base.x, base.y, 3, 0, Math.PI * 2);
    ctx.fill();
  }

  if (overlay) overlay({ ctx, project, focal, width, height });
}

function drawMapping3d(frame, mapping) {
  const data = mapping3dDataFor(mappingMap);
  if (!mapping3dCamera || !mapping3dCamera.manual) {
    fitMapping3d(frame.width / frame.height);
  }
  if (!mapping3dCamera) return;
  drawMap3dScene(frame, mappingMap, data, mapping3dCamera, ({ ctx, project }) => {
    if (mapping.xM == null) return;
    const base = project(mapping.xM, mapping.yM, 0.05);
    if (!base) return;
    const yaw = ((mapping.yawDeg || 0) * Math.PI) / 180;
    const tip = project(
      mapping.xM + Math.cos(yaw) * 0.22,
      mapping.yM + Math.sin(yaw) * 0.22,
      0.05,
    );
    ctx.fillStyle = "#3fb6ff";
    ctx.beginPath();
    ctx.arc(base.x, base.y, 4.5, 0, Math.PI * 2);
    ctx.fill();
    if (tip) {
      ctx.strokeStyle = "#3fb6ff";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(base.x, base.y);
      ctx.lineTo(tip.x, tip.y);
      ctx.stroke();
    }
  });
}

function drawNav3d(frame, nav) {
  const data = nav3dDataFor(navMap);
  if (!nav3dCamera || !nav3dCamera.manual) {
    fitNav3d(frame.width / frame.height);
  }
  if (!nav3dCamera) return;
  drawMap3dScene(frame, navMap, data, nav3dCamera, ({ ctx, project }) => {
    const path = nav && Array.isArray(nav.pathPoints) ? nav.pathPoints : [];
    if (path.length >= 2) {
      ctx.strokeStyle = "#34d399";
      ctx.lineWidth = 2;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      let started = false;
      for (const point of path) {
        const screen = project(point[0], point[1], 0.03);
        if (!screen) {
          started = false;
          continue;
        }
        if (started) ctx.lineTo(screen.x, screen.y);
        else ctx.moveTo(screen.x, screen.y);
        started = true;
      }
      ctx.stroke();
    }

    if (nav && nav.priorXM != null && nav.priorYM != null) {
      const screen = project(nav.priorXM, nav.priorYM, 0.04);
      if (screen) {
        ctx.strokeStyle = "rgba(255, 176, 32, 0.65)";
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(screen.x, screen.y, 5, 0, Math.PI * 2);
        ctx.stroke();
      }
    }

    const activeRoute = nav && Array.isArray(nav.routePoints) ? nav.routePoints : [];
    const activeIndex = nav && Number.isFinite(nav.waypointIndex) ? nav.waypointIndex : 0;
    if (activeRoute.length > 1) {
      activeRoute.forEach((point, index) => {
        const screen = project(point[0], point[1], 0.05);
        if (!screen) return;
        const active = index === activeIndex;
        const done = index < activeIndex;
        ctx.strokeStyle = active ? "#ffb020" : done ? "rgba(52, 211, 153, 0.55)" : "rgba(255, 176, 32, 0.65)";
        ctx.fillStyle = active ? "rgba(255, 176, 32, 0.25)" : "rgba(13, 20, 28, 0.65)";
        ctx.lineWidth = active ? 2 : 1.25;
        ctx.beginPath();
        ctx.arc(screen.x, screen.y, active ? 7 : 5, 0, Math.PI * 2);
        if (active || !done) ctx.fill();
        ctx.stroke();
        ctx.fillStyle = active ? "#ffb020" : done ? "rgba(52, 211, 153, 0.8)" : "#c7d2de";
        ctx.font = "10px ui-monospace, SFMono-Regular, Menlo, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(index + 1), screen.x, screen.y + 0.5);
      });
    }

    if (nav && nav.goalXM != null) {
      const screen = project(nav.goalXM, nav.goalYM, 0.04);
      if (screen) {
        ctx.strokeStyle = "#ffb020";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(screen.x - 7, screen.y);
        ctx.lineTo(screen.x + 7, screen.y);
        ctx.moveTo(screen.x, screen.y - 7);
        ctx.lineTo(screen.x, screen.y + 7);
        ctx.stroke();
      }
    }

    if (navPendingRoute.length) {
      ctx.save();
      ctx.strokeStyle = "#6ee7f9";
      ctx.fillStyle = "rgba(110, 231, 249, 0.18)";
      ctx.lineWidth = 1.5;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      let started = false;
      for (const point of navPendingRoute) {
        const screen = project(point[0], point[1], 0.05);
        if (!screen) {
          started = false;
          continue;
        }
        if (started) ctx.lineTo(screen.x, screen.y);
        else ctx.moveTo(screen.x, screen.y);
        started = true;
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.font = "10px ui-monospace, SFMono-Regular, Menlo, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      navPendingRoute.forEach((point, index) => {
        const screen = project(point[0], point[1], 0.05);
        if (!screen) return;
        ctx.beginPath();
        ctx.arc(screen.x, screen.y, 5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = "#6ee7f9";
        ctx.fillText(String(index + 1), screen.x, screen.y + 0.5);
        ctx.fillStyle = "rgba(110, 231, 249, 0.18)";
      });
      ctx.restore();
    }

    if (nav && nav.xM != null) {
      const base = project(nav.xM, nav.yM, 0.05);
      if (base) {
        const yaw = ((nav.yawDeg || 0) * Math.PI) / 180;
        const tip = project(
          nav.xM + Math.cos(yaw) * 0.22,
          nav.yM + Math.sin(yaw) * 0.22,
          0.05,
        );
        ctx.fillStyle = "#3fb6ff";
        ctx.beginPath();
        ctx.arc(base.x, base.y, 4.5, 0, Math.PI * 2);
        ctx.fill();
        if (tip) {
          ctx.strokeStyle = "#3fb6ff";
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(base.x, base.y);
          ctx.lineTo(tip.x, tip.y);
          ctx.stroke();
        }
      }
    }
  });
}

function drawMappingMap(mapping) {
  const frame = canvasFrame(ui.mappingCanvas);
  if (!frame) return;
  const { ctx, width, height } = frame;
  ctx.clearRect(0, 0, width, height);
  if (!mappingMap || !mapping || !mapping.enabled) return;
  if (mapping3dEnabled) {
    drawMapping3d(frame, mapping);
    return;
  }
  if (!mappingBitmap) return;
  const aspect = width / height;
  if (
    mappingViewport &&
    Math.abs(mappingViewport.spanX / mappingViewport.spanY - aspect) > 1e-3
  ) {
    if (!mappingViewport.manual) {
      fitMappingView();
    } else {
      mappingViewport = {
        ...mappingViewport,
        spanX: mappingViewport.spanY * aspect,
      };
    }
  }
  if (!mappingViewport) fitMappingView();
  const { centerX, centerY, spanX, spanY } = mappingViewport;

  const toCanvas = (xM, yM) => ({
    x: (xM - (centerX - spanX / 2)) / spanX * width,
    y: height - (yM - (centerY - spanY / 2)) / spanY * height,
  });

  // The bitmap is the whole fixed grid; the viewport crops it to the known
  // room and applies zoom/pan without changing the map data or cell scale.
  const pixelMetres = mappingPixelMetres();
  const topLeft = toCanvas(
    mappingMap.originXM,
    mappingMap.originYM + mappingMap.height * pixelMetres,
  );
  const bottomRight = toCanvas(
    mappingMap.originXM + mappingMap.width * pixelMetres,
    mappingMap.originYM,
  );
  ctx.imageSmoothingEnabled = false;
  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, width, height);
  ctx.clip();
  ctx.drawImage(
    mappingBitmap,
    0,
    0,
    mappingMap.width,
    mappingMap.height,
    topLeft.x,
    topLeft.y,
    bottomRight.x - topLeft.x,
    bottomRight.y - topLeft.y,
  );
  if (mappingMotionBitmap) {
    ctx.drawImage(
      mappingMotionBitmap,
      0,
      0,
      mappingMap.width,
      mappingMap.height,
      topLeft.x,
      topLeft.y,
      bottomRight.x - topLeft.x,
      bottomRight.y - topLeft.y,
    );
  }

  // Arrows show the track's recent velocity; world y is up, canvas y down.
  for (const arrow of mappingMap.arrows || []) {
    const speed = Math.hypot(arrow.vxMps || 0, arrow.vyMps || 0);
    if (!(speed > 1e-3)) continue;
    const base = toCanvas(arrow.xM, arrow.yM);
    const angle = Math.atan2(-arrow.vyMps, arrow.vxMps);
    const length = Math.min(64, 16 + speed * 24);
    const tipX = base.x + Math.cos(angle) * length;
    const tipY = base.y + Math.sin(angle) * length;
    ctx.strokeStyle = "#ff9f1c";
    ctx.fillStyle = "#ff9f1c";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(base.x, base.y);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();
    const head = Math.min(10, length * 0.45);
    for (const offset of [-0.45, 0.45]) {
      ctx.beginPath();
      ctx.moveTo(tipX, tipY);
      ctx.lineTo(
        tipX - Math.cos(angle + offset) * head,
        tipY - Math.sin(angle + offset) * head,
      );
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.arc(base.x, base.y, 3, 0, Math.PI * 2);
    ctx.fill();
  }

  if (mapping.xM == null) {
    ctx.restore();
    return;
  }
  const px = toCanvas(mapping.xM, mapping.yM);
  const heading = -((mapping.yawDeg || 0) * Math.PI) / 180;
  ctx.fillStyle = "#3fb6ff";
  ctx.beginPath();
  ctx.arc(px.x, px.y, 4, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = "#3fb6ff";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(px.x, px.y);
  ctx.lineTo(px.x + Math.cos(heading) * 12, px.y + Math.sin(heading) * 12);
  ctx.stroke();
  ctx.restore();
}

const TOF_GRID_SIZE = 8;
const TOF_DEFAULT_ZONE_MASK = 281474976710655; // top six rows of an 8x8 grid

function tofValidStatus(status) {
  return status === 5 || status === 6 || status === 9;
}

// A set bit is a zone counted by the forward gate; the cleared floor rows are
// still reported by the sensor but are filtered out of the gate decision.
function tofZoneActive(mask, index) {
  const value = Number.isSafeInteger(Number(mask))
    ? BigInt(Number(mask))
    : BigInt(TOF_DEFAULT_ZONE_MASK);
  return (value & (1n << BigInt(index))) !== 0n;
}

function tofDistanceColor(distanceMm, maxMm) {
  const fraction = clamp(distanceMm / Math.max(1, maxMm), 0, 1);
  // Red near, amber through the hysteresis band, green when clear.
  const hue = fraction * 140;
  return `hsl(${hue.toFixed(0)} 65% 55%)`;
}

function cameraImageRect(width, height) {
  const img = ui.cameraStream;
  if (
    img.classList.contains("hidden") ||
    !img.naturalWidth ||
    !img.naturalHeight
  ) {
    return { x: 0, y: 0, width, height };
  }
  const imageAspect = img.naturalWidth / img.naturalHeight;
  const stageAspect = width / height;
  if (imageAspect > stageAspect) {
    const drawHeight = width / imageAspect;
    return { x: 0, y: (height - drawHeight) / 2, width, height: drawHeight };
  }
  const drawWidth = height * imageAspect;
  return { x: (width - drawWidth) / 2, y: 0, width: drawWidth, height };
}

// Draws distance as proximity-coloured points over the camera image instead
// of a separate numeric table: a point cloud reads as an obstacle silhouette
// while driving, and only the nearest or stopping zone carries a distance label.
function drawTofGrid(tof, fresh) {
  const frame = canvasFrame(ui.tofGrid);
  if (!frame) return;
  const { ctx, width, height } = frame;
  ctx.clearRect(0, 0, width, height);
  if (!tofOverlayEnabled) return;
  if (!tof || !tof.present) return;
  const rect = cameraImageRect(width, height);
  // Calibration is expressed in fractions of the fitted camera image: the
  // scale is anchored at the image centre, then the offset moves the grid.
  const gridWidth = rect.width * (tofAlignment.scaleX / 100);
  const gridHeight = rect.height * (tofAlignment.scaleY / 100);
  const gridX =
    rect.x + (rect.width - gridWidth) / 2 + rect.width * (tofAlignment.x / 100);
  const gridY =
    rect.y + (rect.height - gridHeight) / 2 + rect.height * (tofAlignment.y / 100);
  const cellWidth = gridWidth / TOF_GRID_SIZE;
  const cellHeight = gridHeight / TOF_GRID_SIZE;
  const maxMm = Number(tof.maxMm) || 4000;
  const stopMm = Number(tof.stopMm) || 400;
  const zoneMask =
    tof.zoneMask != null ? tof.zoneMask : TOF_DEFAULT_ZONE_MASK;
  const nearestMm = tof.nearestMm;
  const zones = Array.isArray(tof.zones) ? tof.zones : [];
  const font = Math.max(8, Math.min(12, Math.round(cellHeight * 0.23)));
  const baseAlpha = fresh ? 1 : 0.35;

  ctx.save();
  ctx.globalAlpha = baseAlpha;
  ctx.lineJoin = "round";
  const totalZones = TOF_GRID_SIZE * TOF_GRID_SIZE;
  for (let index = 0; index < totalZones; index += 1) {
    const sourceIndex = tofFlipped ? totalZones - 1 - index : index;
    const active = tofZoneActive(zoneMask, sourceIndex);
    if (!active && tofFloorFilter) continue;
    const row = Math.floor(index / TOF_GRID_SIZE);
    const column = index % TOF_GRID_SIZE;
    const cx = gridX + (column + 0.5) * cellWidth;
    const cy = gridY + (row + 0.5) * cellHeight;
    const zone = zones[sourceIndex];
    const valid = zone && tofValidStatus(zone.status);
    if (!valid) {
      // An inactive floor zone without a return is only worth a faint tick
      // when the floor filter is off, so empty cells do not clutter the image.
      if (!active && !tofFloorFilter) {
        ctx.strokeStyle = "rgba(139,155,171,0.28)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(cx - 2, cy);
        ctx.lineTo(cx + 2, cy);
        ctx.stroke();
      }
      continue;
    }
    const masked = !active;
    const proximity = clamp(1 - zone.distanceMm / Math.max(1, maxMm), 0, 1);
    const color = tofDistanceColor(zone.distanceMm, maxMm);
    const nearest =
      active &&
      nearestMm != null &&
      Math.round(zone.distanceMm) === Math.round(nearestMm);
    const stopping = active && zone.distanceMm <= stopMm;
    const pad = Math.min(cellWidth, cellHeight) * 0.16;
    const cellX = cx - cellWidth / 2 + pad;
    const cellY = cy - cellHeight / 2 + pad;
    const cellW = cellWidth - pad * 2;
    const cellH = cellHeight - pad * 2;
    // Masked floor zones still carry real returns: with the floor filter off
    // keep them in the distance palette and mark them with a dashed outline so
    // they stay readable without looking like gate-counted zones.
    ctx.globalAlpha =
      baseAlpha * (masked ? 0.08 + 0.2 * proximity : 0.12 + 0.28 * proximity);
    ctx.fillStyle = color;
    ctx.fillRect(cellX, cellY, cellW, cellH);
    if (masked) {
      ctx.globalAlpha = baseAlpha * 0.7;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1;
      ctx.setLineDash([Math.max(2, cellWidth * 0.09), Math.max(2, cellWidth * 0.07)]);
      ctx.strokeRect(cellX, cellY, cellW, cellH);
      ctx.setLineDash([]);
    }
    ctx.globalAlpha =
      baseAlpha * (masked ? 0.45 + 0.35 * proximity : 0.55 + 0.4 * proximity);
    ctx.beginPath();
    ctx.arc(cx, cy, Math.max(2.5, Math.min(cellWidth, cellHeight) * (0.12 + 0.16 * proximity)), 0, Math.PI * 2);
    ctx.fill();
    if (nearest || stopping || masked) {
      ctx.globalAlpha = baseAlpha;
      if (nearest || stopping) {
        ctx.strokeStyle = stopping ? "#ff4d4d" : "#3fb6ff";
        ctx.lineWidth = Math.max(1.5, Math.min(cellWidth, cellHeight) * 0.05);
        ctx.beginPath();
        ctx.arc(cx, cy, Math.min(cellWidth, cellHeight) * 0.28, 0, Math.PI * 2);
        ctx.stroke();
      }
      const label = `${Math.round(zone.distanceMm)} mm`;
      ctx.font = `${font}px ui-monospace, monospace`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      const labelWidth = ctx.measureText(label).width + 6;
      const labelY = clamp(cy + cellHeight * 0.42, font, height - font);
      ctx.fillStyle = "rgba(5, 8, 12, 0.72)";
      ctx.fillRect(cx - labelWidth / 2, labelY - font * 0.6, labelWidth, font * 1.25);
      ctx.fillStyle = "#f5f7fa";
      ctx.fillText(label, cx, labelY);
    }
  }
  ctx.restore();
}

function renderHome(home, limits) {
  if (!home) {
    ui.homeSummary.textContent = "Waiting for the Pico home status";
    ui.homePhase.textContent = "--";
    ui.homePhase.className = "badge";
    ui.homeStatus.textContent = "trim --";
    ui.homeStatus.className = "muted small";
    // A Pico image without the HOME frame would accept the request and drop
    // it, so do not offer an action that cannot report back.
    ui.homeCalibrate.disabled = true;
    ui.homeCalibrate.title = "Waiting for the Pico home status; reflash if it never arrives";
    ui.homeRestore.disabled = true;
    ui.homeRestore.title = "Waiting for the Pico home baseline";
    return;
  }
  // A capture that stopped being reported must not leave the button disabled
  // forever: the status is only live while HOME frames keep arriving.
  const capturing =
    home.phase === 1 &&
    home.ageMs + snapshotDrift() <= limits.telemetryTimeoutMs * 2;
  const text = (value) => (value == null ? "--" : `${signed(value, 2)}°`);
  const trim = text(home.trimDeg);
  const baseline = !home.baselineKnown
    ? "--"
    : home.baselineTrimDeg == null
      ? "none"
      : text(home.baselineTrimDeg);
  const deviation =
    home.trimDeg != null && home.baselineTrimDeg != null
      ? `Δ ${signed(home.trimDeg - home.baselineTrimDeg, 2)}°`
      : "Δ --";
  ui.homeSummary.textContent = `current ${trim} · robot.toml ${baseline} · ${deviation}`;
  ui.homePhase.textContent = capturing
    ? `${home.modeLabel} ${home.progress}%`
    : home.phaseLabel;
  ui.homePhase.className =
    "badge" + (home.phase === 2 ? " on" : home.phase === 3 ? " bad-text" : "");

  let status;
  switch (home.phase) {
    case 1:
      status = capturing
        ? `${home.modeLabel} ${home.progress}%`
        : `${home.modeLabel} · status stale`;
      break;
    case 2:
      status = `applied · trim ${trim}`;
      break;
    case 3:
      status = home.rejectLabel;
      break;
    default:
      status = "idle";
  }
  ui.homeStatus.textContent = status;
  ui.homeStatus.className =
    "muted small" + (home.phase === 3 ? " bad-text" : home.phase === 2 ? " ok-text" : "");
  ui.homeCalibrate.disabled = capturing;
  ui.homeCalibrate.title = capturing
    ? "A home capture is already running"
    : "Hold the robot at its balance stance with the wheels lifted and the motors off in IDLE";
  ui.homeRestore.disabled = capturing || home.baselineTrimDeg == null;
  ui.homeRestore.title = !home.baselineKnown
    ? "The Pico has not reported the compiled robot.toml baseline"
    : home.baselineTrimDeg == null
      ? "robot.toml does not compile a [control] pitch_trim_deg"
      : "Only in IDLE with the motors off";
}

function hudHome(home, limits) {
  if (!home) return { text: "HOME --", cls: "" };
  const age = (home.ageMs ?? 0) + snapshotDrift();
  if (age > limits.telemetryTimeoutMs * 2) return { text: "HOME stale", cls: "warn" };
  const mode = home.modeLabel || "home";
  if (home.phase === 1) {
    return { text: `HOME ${mode} calib ${home.progress}%`, cls: "warn" };
  }
  if (home.phase === 2) return { text: `HOME ${mode} calib done`, cls: "on" };
  if (home.phase === 3) {
    return {
      text: `HOME ${mode} calib failed: ${home.rejectLabel || "rejected"}`,
      cls: "bad",
    };
  }
  return { text: `HOME ${mode} idle`, cls: "" };
}

function hudMapping(mapping) {
  if (!mapping) return { text: "MAP --", cls: "" };
  if (!mapping.enabled) return { text: "MAP off", cls: "" };
  const mode = mapping.mode || "wheel";
  const state = mapping.state || "idle";
  if (state.startsWith("map error") || mapping.error) {
    return {
      text: `MAP error${mapping.error ? `: ${mapping.error}` : ""}`,
      cls: "bad",
    };
  }
  if (mapping.busy || state === "saving map" || state === "saving") {
    return { text: `MAP saving ${mode}`, cls: "warn" };
  }
  if (mapping.active) {
    const scans = Number.isFinite(mapping.scans) ? ` · ${mapping.scans} scans` : "";
    if (state === "waiting for scan") {
      return { text: `MAP armed ${mode}${scans}`, cls: "warn" };
    }
    return { text: `MAP mapping ${mode}${scans}`, cls: "on" };
  }
  if (state === "saved map") return { text: `MAP saved ${mode}`, cls: "on" };
  if (state === "live preview") return { text: `MAP live ${mode}`, cls: "" };
  return { text: `MAP idle ${mode}`, cls: "" };
}

function hudNavigation(nav) {
  if (!nav) return { text: "NAV --", cls: "" };
  if (!nav.enabled) return { text: "NAV off", cls: "" };
  const state = nav.state || "waiting";
  let cls = "";
  if (state === "driving" || state === "arrived") cls = "on";
  else if (
    state.startsWith("hold") ||
    state === "weak pose" ||
    state === "no pose" ||
    state === "no path" ||
    state === "no scan" ||
    state === "stale scan"
  ) {
    cls = "warn";
  }
  if (state.startsWith("map error") || state.startsWith("odometry uncalibrated")) {
    cls = "bad";
  }
  return { text: `NAV ${state}`, cls };
}

function renderHud() {
  if (!snapshot) return;
  const telemetry = snapshot.telemetry;
  const control = snapshot.control || {};
  const limits = snapshot.limits || {};
  const authority = (telemetry && telemetry.authority) || {};
  const stale = !telemetry || telemetryAge(telemetry) > limits.telemetryTimeoutMs;
  const sleep = snapshot.sleep || {};

  let arm = { text: "ARM disarmed", cls: "" };
  if (serverLost) {
    arm = { text: "ARM no server", cls: "bad" };
  } else if (sleep.active || sleep.requested) {
    arm = { text: sleep.active ? "ARM sleep" : "ARM sleep…", cls: "warn" };
  } else if (control.stopLatched) {
    arm = { text: "ARM stop latched", cls: "bad" };
  } else {
    const sources = [
      authority.mission ? "mission" : "",
      authority.console ? "console" : "",
      authority.radio ? "radio" : "",
    ].filter(Boolean);
    if (sources.length > 0) {
      arm = { text: `ARM ${sources.join("+")}`, cls: "on" };
    } else if (control.armRequested) {
      arm = { text: "ARM arming…", cls: "warn" };
    } else if (stale) {
      arm = { text: "ARM unknown", cls: "warn" };
    }
  }

  for (const [node, item] of [
    [ui.hudArm, arm],
    [ui.hudHome, hudHome(snapshot.home, limits)],
    [ui.hudMap, hudMapping(snapshot.mapping)],
    [ui.hudNav, hudNavigation(snapshot.navigation)],
  ]) {
    node.textContent = item.text;
    node.className = "hud-item" + (item.cls ? ` ${item.cls}` : "");
  }
}

// The BNO055 guide mirrors the firmware gate: gyro and accelerometer at level
// 3 are required, system and magnetometer are informational. The page picks
// the active step from the live levels and keeps the instructions on screen
// while the operator moves the chassis; it sends no calibration command.
function updateImuLevel(row, pips, valueNode, level, restored = false) {
  const known = Number.isFinite(level);
  const bounded = known ? Math.max(0, Math.min(3, Math.round(level))) : 0;
  const shown = restored ? 3 : bounded;
  for (let index = 0; index < pips.children.length; index += 1) {
    pips.children[index].classList.toggle("on", index < shown);
  }
  valueNode.textContent = known ? (restored ? "saved" : `${bounded}/3`) : "--";
  row.classList.toggle("done", known && (bounded === 3 || restored));
}

function setImuStep(node, state) {
  node.classList.toggle("active", state === "active");
  node.classList.toggle("done", state === "done");
}

function renderImuCalibration() {
  if (!snapshot) return;
  const limits = snapshot.limits;
  const drift = snapshotDrift();
  const frameAge =
    snapshot.imuCalibrationFrameAgeMs == null
      ? null
      : snapshot.imuCalibrationFrameAgeMs + drift;
  const hasFrame = frameAge != null;
  // The frame arrives at 10 Hz beside DETAIL; two telemetry windows without
  // one means the Pico image is old or the link stalled.
  const fresh = hasFrame && frameAge <= limits.telemetryTimeoutMs * 2;
  const calibration = fresh ? snapshot.imuCalibration : null;

  const detail = snapshot.detail;
  const detailAge = detail ? snapshot.detailAgeMs + drift : null;
  const gyroFresh = !!detail && detailAge <= limits.telemetryTimeoutMs * 2;
  imuGyroFresh = gyroFresh;
  if (gyroFresh) {
    imuGyroRates.x = detail.gyroXDegS;
    imuGyroRates.y = detail.gyroYDegS;
    imuGyroRates.z = detail.gyroZDegS;
  } else {
    imuGyroRates.x = 0;
    imuGyroRates.y = 0;
    imuGyroRates.z = 0;
  }
  const gyroRate = gyroFresh
    ? Math.hypot(imuGyroRates.x, imuGyroRates.y, imuGyroRates.z)
    : null;

  const telemetry = snapshot.telemetry;
  const telemetryAge = telemetry ? telemetry.ageMs + drift : null;
  const telemetryFresh = !!telemetry && telemetryAge <= limits.telemetryTimeoutMs;
  const started = imuGuideStarted;
  const liveReady =
    !!calibration && calibration.gyro === 3 && calibration.accel === 3;

  let badge = "--";
  let badgeClass = "badge";
  if (!hasFrame) {
    badge = "--";
  } else if (!fresh) {
    badge = "stale";
    badgeClass = "badge bad";
  } else if (!calibration) {
    badge = "no read";
  } else if (calibration.ready && (!started || liveReady)) {
    badge = calibration.profileSaved ? "calibrated" : "saving";
    badgeClass = calibration.profileSaved ? "badge on" : "badge warn";
  } else {
    badge = started ? "calibrating" : "not calibrated";
    badgeClass = started ? "badge warn" : "badge";
  }
  ui.imuState.textContent = badge;
  ui.imuState.className = badgeClass;

  if (!hasFrame) {
    ui.imuSummary.textContent = "Waiting for the Pico IMU_CALIBRATION frame.";
  } else if (!fresh) {
    ui.imuSummary.textContent =
      `Calibration frame stale: last seen ${Math.round(frameAge)} ms ago.`;
  } else if (!calibration) {
    ui.imuSummary.textContent = "The Pico has not read BNO055 CALIB_STAT yet.";
  } else {
    const accelSummary = calibration.profileRestored
      ? `accel ${calibration.accel}/3 live (restored profile)`
      : `accel ${calibration.accel}/3`;
    ui.imuSummary.textContent =
      `gyro ${calibration.gyro}/3 · ${accelSummary} · ` +
      `sys ${calibration.sys}/3 · mag ${calibration.mag}/3 · ` +
      (calibration.profileSaved ? "profile saved" : "profile not saved");
  }

  updateImuLevel(ui.imuLevelGyro, ui.imuPipsGyro, ui.imuGyroValue, calibration?.gyro);
  updateImuLevel(
    ui.imuLevelAccel,
    ui.imuPipsAccel,
    ui.imuAccelValue,
    calibration?.accel,
    !!calibration?.profileRestored && !started,
  );
  updateImuLevel(ui.imuLevelSys, ui.imuPipsSys, ui.imuSysValue, calibration?.sys);
  updateImuLevel(ui.imuLevelMag, ui.imuPipsMag, ui.imuMagValue, calibration?.mag);

  let progress = 0;
  let progressText = "waiting for levels";
  if (!hasFrame) {
    progressText = "waiting for frame";
  } else if (!fresh) {
    progressText = "stale";
  } else if (!calibration) {
    progressText = "no calibration read";
  } else {
    const gyro = Math.min(calibration.gyro, 3);
    const accel = Math.min(calibration.accel, 3);
    const restored = !!calibration.profileRestored && !started;
    const ready = started ? liveReady : calibration.ready;
    progress = ready
      ? 100
      : Math.round(((gyro + (restored ? 3 : accel)) / 6) * 100);
    progressText = restored
      ? `${progress}% · gyro ${gyro}/3 · accel saved`
      : `${progress}% · gyro ${gyro}/3 · accel ${accel}/3`;
    if (ready) {
      progressText += calibration.profileSaved ? " · saved" : " · saving profile";
    }
  }
  ui.imuProgressBar.value = progress;
  ui.imuProgress.textContent = progressText;

  ui.imuGyroReadout.textContent = gyroFresh
    ? `x ${signed(imuGyroRates.x, 0)} · y ${signed(imuGyroRates.y, 0)} · z ${signed(imuGyroRates.z, 0)} °/s`
    : "gyro --";

  ui.imuGuide.classList.toggle("hidden", !started);
  ui.imuStart.textContent = started ? "Restart guide" : "Start calibration";
  ui.imuStart.disabled = !hasFrame;
  ui.imuStart.title = !hasFrame
    ? "Waiting for the Pico IMU_CALIBRATION frame; reflash if it never arrives"
    : "Walks through the BNO055 calibration steps; it never arms or moves the robot";

  let hint = "";
  let hintClass = "imu-hint muted small";
  if (!hasFrame) {
    hint = "Waiting for the Pico IMU_CALIBRATION frame. Reflash the Pico with this build if it never arrives.";
  } else if (!fresh) {
    hint = "The calibration frame is stale; check the Pico mission link before trusting these levels.";
    hintClass = "imu-hint small warn-text";
  } else if (!started) {
    if (!calibration) {
      hint = "The Pico has not read BNO055 CALIB_STAT yet.";
    } else if (calibration.ready && calibration.profileSaved) {
      if (calibration.profileRestored) {
        hint =
          `Saved profile restored from Pico flash. BNO055 reports live accel ${calibration.accel}/3 because the live calibration routine does not reflect restored offsets; ARM uses the restored calibration. Press Start calibration to replace it after a mechanical change.`;
      } else {
        hint = "Calibrated and saved in Pico flash. Start the guide again after a mechanical change.";
      }
      hintClass = "imu-hint small ok-text";
    } else if (calibration.ready) {
      hint = "Required levels are ready; the Pico is saving the profile to flash.";
    } else {
      hint =
        "Press Start calibration for the BNO055 guide. It only reads live levels; it never arms or moves the robot.";
    }
    setImuStep(ui.imuStepGyro, "pending");
    setImuStep(ui.imuStepAccel, "pending");
    setImuStep(ui.imuStepVerify, "pending");
  } else {
    const gyroDone = !!calibration && calibration.gyro === 3;
    const accelDone = !!calibration && calibration.accel === 3;
    const calibrated = gyroDone && accelDone;
    setImuStep(ui.imuStepGyro, gyroDone ? "done" : "active");
    setImuStep(
      ui.imuStepAccel,
      !gyroDone ? "pending" : accelDone ? "done" : "active",
    );
    setImuStep(
      ui.imuStepVerify,
      !calibrated ? "pending" : calibration.profileSaved ? "done" : "active",
    );

    if (telemetryFresh && telemetry.state !== 2) {
      hint =
        `Chassis is ${telemetry.stateName}; calibrate only in IDLE with the wheels lifted.`;
      hintClass = "imu-hint small warn-text";
    } else if (!fresh) {
      hint = "The calibration frame is stale; check the Pico mission link before trusting these levels.";
      hintClass = "imu-hint small warn-text";
    } else if (!calibration) {
      hint = "The Pico has not read BNO055 CALIB_STAT yet; wait for the first calibration read.";
    } else if (calibration.gyro < 3) {
      if (!gyroFresh) {
        hint = "Waiting for live DETAIL gyro data; keep the chassis still on the bench.";
      } else if (gyroRate > IMU_MOVING_RATE_DEG_S) {
        hint =
          `Movement ${gyroRate.toFixed(0)} °/s: set the chassis down and hold it still until the gyro reaches 3/3.`;
        hintClass = "imu-hint small warn-text";
      } else {
        hint =
          `Chassis steady (${gyroRate.toFixed(0)} °/s). Keep holding; the gyro offset reaches 3/3 after a few seconds.`;
      }
    } else if (!accelDone) {
      hint =
        `Accelerometer ${calibration.accel}/3: turn through all six faces and hold each still for about two seconds.`;
      if (gyroFresh && gyroRate > IMU_MOVING_RATE_DEG_S * 2) {
        hint += " Move slowly between faces and let it settle on each one.";
      }
    } else if (!calibration.profileSaved) {
      hint = "Gyro and accelerometer are at 3/3. Waiting for the Pico to write the profile to flash.";
    } else {
      hint =
        "Calibration saved to flash. ARM will accept the IMU; capture manual home below with the motors off in IDLE before powered balancing.";
      hintClass = "imu-hint small ok-text";
    }
  }
  ui.imuHint.textContent = hint;
  ui.imuHint.className = hintClass;
}

// The mini gyro integrates the latest DETAIL rates into a small 3D cube. It is
// display-only and resets when the guide starts, so it never represents absolute
// orientation or feeds any safety decision.
const IMU_CUBE_FACES = [
  { points: [[-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], color: "#2b536b" },
  { points: [[-1, 1, -1], [1, 1, -1], [1, -1, -1], [-1, -1, -1]], color: "#101b25" },
  { points: [[-1, 1, 1], [1, 1, 1], [1, 1, -1], [-1, 1, -1]], color: "#204459" },
  { points: [[-1, -1, -1], [1, -1, -1], [1, -1, 1], [-1, -1, 1]], color: "#172c3c" },
  { points: [[1, -1, 1], [1, 1, 1], [1, 1, -1], [1, -1, -1]], color: "#1d3d52" },
  { points: [[-1, -1, -1], [-1, 1, -1], [-1, 1, 1], [-1, -1, 1]], color: "#142535" },
];

function wrapDegrees(value) {
  return ((((value + 180) % 360) + 360) % 360) - 180;
}

function rotateImuPoint(point, pitch, roll, yaw) {
  const [x, y, z] = point;
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const y1 = y * cp - z * sp;
  const z1 = y * sp + z * cp;
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const x2 = x * cr + z1 * sr;
  const z2 = -x * sr + z1 * cr;
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);
  return [x2 * cy - y1 * sy, x2 * sy + y1 * cy, z2];
}

function drawImuGyro(frame = canvasFrame(ui.imuGyro)) {
  if (!frame) return;
  const { ctx, width, height } = frame;
  const cx = width / 2;
  const cy = height / 2;
  const radius = Math.min(width, height) / 2 - 3;
  if (radius < 12) return;
  const live = imuGyroFresh;
  ctx.clearRect(0, 0, width, height);

  ctx.fillStyle = "#0f151c";
  ctx.beginPath();
  ctx.arc(cx, cy, radius + 2, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = live ? "#233040" : "#1a2431";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  ctx.strokeStyle = live ? "rgba(139,155,171,0.35)" : "rgba(58,71,86,0.45)";
  ctx.lineWidth = 1;
  for (let deg = 0; deg < 360; deg += 30) {
    const angle = (deg * Math.PI) / 180;
    const inner = radius - (deg % 90 === 0 ? 7 : 4);
    ctx.beginPath();
    ctx.moveTo(cx + Math.sin(angle) * (radius - 2), cy - Math.cos(angle) * (radius - 2));
    ctx.lineTo(cx + Math.sin(angle) * inner, cy - Math.cos(angle) * inner);
    ctx.stroke();
  }

  const pitch = (imuGyroAngle.pitch * Math.PI) / 180;
  const roll = (imuGyroAngle.roll * Math.PI) / 180;
  const yaw = (imuGyroAngle.yaw * Math.PI) / 180;
  const tilt = 0.55;
  const sinTilt = Math.sin(tilt);
  const cosTilt = Math.cos(tilt);
  const scale = radius * 0.42;
  const faces = IMU_CUBE_FACES.map((face) => {
    const points = face.points.map((point) => {
      const rotated = rotateImuPoint(point, pitch, roll, yaw);
      return {
        x: cx + rotated[0] * scale,
        y: cy + (rotated[1] * sinTilt - rotated[2] * cosTilt) * scale,
        depth: rotated[1] * cosTilt + rotated[2] * sinTilt,
      };
    });
    const depth = points.reduce((sum, point) => sum + point.depth, 0) / points.length;
    return { points, depth, color: face.color };
  });
  faces.sort((left, right) => left.depth - right.depth);
  ctx.lineJoin = "round";
  ctx.lineWidth = 1;
  ctx.strokeStyle = live ? "rgba(63,182,255,0.55)" : "rgba(58,71,86,0.6)";
  for (const face of faces) {
    ctx.beginPath();
    ctx.moveTo(face.points[0].x, face.points[0].y);
    for (const point of face.points.slice(1)) ctx.lineTo(point.x, point.y);
    ctx.closePath();
    ctx.fillStyle = live ? face.color : "#17212b";
    ctx.fill();
    ctx.stroke();
  }

  ctx.fillStyle = live ? "#3fb6ff" : "#3a4756";
  ctx.beginPath();
  ctx.arc(cx, cy, 2, 0, Math.PI * 2);
  ctx.fill();
}

function startImuGyroLoop() {
  if (imuGyroRaf || !loggedIn || !settingsVisible()) return;
  imuGyroLastPaint = performance.now();
  const step = (now) => {
    imuGyroRaf = 0;
    if (!loggedIn || !settingsVisible()) return;
    const frame = canvasFrame(ui.imuGyro);
    if (!frame) return;
    const dt = Math.min(0.1, Math.max(0, (now - imuGyroLastPaint) / 1000));
    imuGyroLastPaint = now;
    if (imuGyroFresh) {
      imuGyroAngle.pitch = wrapDegrees(imuGyroAngle.pitch + imuGyroRates.x * dt);
      imuGyroAngle.roll = wrapDegrees(imuGyroAngle.roll + imuGyroRates.y * dt);
      imuGyroAngle.yaw = wrapDegrees(imuGyroAngle.yaw + imuGyroRates.z * dt);
    }
    drawImuGyro(frame);
    imuGyroRaf = requestAnimationFrame(step);
  };
  imuGyroRaf = requestAnimationFrame(step);
}

function stopImuGyroLoop() {
  if (imuGyroRaf) cancelAnimationFrame(imuGyroRaf);
  imuGyroRaf = 0;
}

function startImuGuide() {
  imuGuideStarted = true;
  imuGyroAngle.pitch = 0;
  imuGyroAngle.roll = 0;
  imuGyroAngle.yaw = 0;
  imuGyroLastPaint = performance.now();
  renderImuCalibration();
  startImuGyroLoop();
}

// The diagnostics answer "why did control stop or feel laggy" without reading
// the log: browser→Pi latency and aborts, the lease margin the server enforces,
// the widest gap it accepted. The Pico frame age is not repeated here: the HUB
// chip already carries it.
function renderControlLink(control) {
  const drift = snapshotDrift();
  const rttMax = rttHistory.reduce((max, sample) => Math.max(max, sample.ms), 0);
  if (clientRttMs == null) {
    ui.webRtt.textContent = "--";
    ui.webRtt.className = "";
  } else {
    ui.webRtt.textContent = `${Math.round(clientRttMs)} / ${Math.round(rttMax)} ms`;
    ui.webRtt.className = rttMax > 400 ? "bad-text" : rttMax > 150 ? "warn-text" : "ok-text";
  }
  const aborts = tickAborts
    ? `${tickAborts} aborted tick${tickAborts === 1 ? "" : "s"}`
    : "no aborted ticks";
  ui.webRtt.title =
    `Round trip to the Raspberry Pi: now / worst in the last 60 s; ${aborts}` +
    (lastAbortAt ? `, last ${formatClock(lastAbortAt)}` : "");

  const percent = Math.round((Number(control.degradedSpeedFraction) || 0.25) * 100);
  if (control.linkDegraded) {
    ui.leaseMs.textContent = "held (degraded)";
    ui.leaseMs.className = "warn-text";
  } else if (control.armRequested) {
    const window = control.leaseWindowMs || 600;
    const left = Math.max(0, Math.round(control.leaseMs - drift));
    // The startup lease can exceed one normal window while waiting for the
    // first tick after `/api/arm`; show that grace instead of "2400 / 600".
    const span = Math.max(window, left);
    ui.leaseMs.textContent = `${left} / ${span} ms`;
    ui.leaseMs.className = left < span * 0.25 ? "bad-text" : left < span * 0.5 ? "warn-text" : "ok-text";
  } else {
    ui.leaseMs.textContent = "--";
    ui.leaseMs.className = "";
  }
  ui.leaseMs.title = control.linkDegraded
    ? `Browser tick stalled; mission arm authority is held at ${percent}% speed until ticks resume`
    : control.armRequested
      ? "Window remaining since the last browser tick; after the first tick a gap enters degraded mode and keeps arm authority"
      : "No arm session: press ARM to start one";

  if (control.ticks > 0) {
    const timeout = snapshot?.limits?.commandTimeoutMs || 250;
    ui.tickGap.textContent = `${control.tickGapMaxMs} ms`;
    ui.tickGap.className =
      control.tickGapMaxMs > timeout ? "bad-text" : control.tickGapMaxMs > timeout * 0.75 ? "warn-text" : "ok-text";
    ui.tickGap.title =
      `Widest gap between the ${control.ticks} ticks accepted since the last ARM; ` +
      `a gap over ${timeout} ms enters degraded mode at ${percent}% speed and keeps arm authority alive` +
      (control.tickAgeMs == null ? "" : `; last tick ${control.tickAgeMs} ms ago`);
  } else {
    ui.tickGap.textContent = "--";
    ui.tickGap.className = "";
    ui.tickGap.title = "No accepted ticks yet in this arm session";
  }
}

// Summarises the Pico forward obstacle gate for the live link warning. The
// gate is an assist: stale or missing frames open it and balancing continues.
function tofGateStatus() {
  const tuning = snapshot?.tuning;
  if (!tuning?.tofGateEnabled) return "ToF gate disabled";
  const tof = snapshot?.tof;
  if (!tof || !tof.present) return "ToF gate open (no sensor frame)";
  if (!tof.fresh) return "ToF gate open (stale frame)";
  if (tof.blocked) {
    const nearest = tof.nearestMm == null ? "" : `, nearest ${Math.round(tof.nearestMm)} mm`;
    return `ToF gate blocking forward${nearest}`;
  }
  const stop = tuning.tofStopMm == null ? "" : `, stop ${tuning.tofStopMm} mm`;
  return `ToF gate open${stop}`;
}

// Channel-quality notice independent of the stop banner: a stalled tick channel
// is temporary, so it disappears once ticks resume and the speed ramps back up.
function updateLinkWarning(control = snapshot?.control || {}) {
  if (!ui.linkWarning) return;
  const degraded = Boolean(control.linkDegraded);
  const now = Date.now();
  if (linkDegradedWasActive && !degraded) {
    linkRestoredNoticeUntil = now + 2500;
  }
  linkDegradedWasActive = degraded;
  let text = "";
  let tone = "warn";
  if (degraded) {
    const cause = control.linkDegradedCause || "browser-to-Pi tick stalled";
    const percent = Math.round((Number(control.degradedSpeedFraction) || 0.25) * 100);
    const gap = Math.max(0, Math.round((Number(control.tickAgeMs) || 0) + snapshotDrift()));
    text =
      `Channel degraded (${cause}): no browser tick for ${gap} ms; ` +
      `holding last command at ${percent}% speed, arm authority kept, waiting for reconnect; ` +
      `${tofGateStatus()}.`;
  } else if (now < linkRestoredNoticeUntil) {
    text = "Link restored: control is active again and speed is ramping back to full.";
    tone = "ok";
  } else if (tickAbortStreak > 0 && lastAbortAt && now - lastAbortAt < 2500) {
    text = `Channel busy: ${tickAbortStreak} tick${tickAbortStreak === 1 ? "" : "s"} timed out; retrying.`;
  }
  if (!text) {
    if (!ui.linkWarning.classList.contains("hidden")) {
      ui.linkWarning.classList.add("hidden");
      ui.linkWarning.textContent = "";
    }
    return;
  }
  if (ui.linkWarning.textContent !== text) ui.linkWarning.textContent = text;
  ui.linkWarning.className = `rejection ${tone}`;
}

function mainboardFeedbackFresh(detail, limits) {
  return (
    Boolean(detail) &&
    detail.mainboardAgeMs != null &&
    detail.mainboardAgeMs <= limits.commandTimeoutMs
  );
}

function renderLinkChips(detail, detailFresh, limits) {
  // Pico ↔ mainboard. The Pico refuses an arm when feedback is older than the
  // command timeout, so the chip uses the same threshold instead of guessing.
  if (!detail) {
    ui.mbChip.textContent = "MOTOR --";
    ui.mbChip.className = "chip";
    ui.mbChip.title = "Pico ↔ motor mainboard: no detail frame yet";
  } else if (!detailFresh) {
    ui.mbChip.textContent = "MOTOR ?";
    ui.mbChip.className = "chip warn";
    ui.mbChip.title = "Pico ↔ motor mainboard: detail frame is stale";
  } else if (detail.mainboardAgeMs == null) {
    ui.mbChip.textContent = "MOTOR --";
    ui.mbChip.className = "chip bad";
    ui.mbChip.title = "Pico ↔ motor mainboard: no feedback frame";
  } else if (mainboardFeedbackFresh(detail, limits)) {
    if (detail.statusCode !== 0) {
      ui.mbChip.textContent = "MOTOR FAULT";
      ui.mbChip.className = "chip bad";
      ui.mbChip.title =
        `motor board reports ${detail.mainboardStatus || `code ${detail.statusCode}`}`;
    } else {
      // Same shape as the HUB chip: a healthy link shows its feedback age
      // instead of a bare OK, so a slowing mainboard is visible before it trips.
      ui.mbChip.textContent = `MOTOR ${detail.mainboardAgeMs} ms`;
      ui.mbChip.className = "chip ok";
      ui.mbChip.title = `motor feedback ${detail.mainboardAgeMs} ms old; limit ${limits.commandTimeoutMs} ms`;
    }
  } else {
    ui.mbChip.textContent = "MOTOR LATE";
    ui.mbChip.className = "chip warn";
    ui.mbChip.title = `motor feedback ${detail.mainboardAgeMs} ms old; limit ${limits.commandTimeoutMs} ms`;
  }

  const radio = snapshot.radio;
  const channels = snapshot.radioChannels;
  // No bytes since boot means the receiver is not wired, not that the radio
  // link is failing: hide the chip when the module is absent instead of
  // leaving a neutral RADIO OFF badge in the header. Without a channel frame
  // the Pico link itself is down, so there is no radio information to show.
  const radioAbsent =
    channels == null || (!channels.present && channels.lastRxAgeMs == null);
  ui.radioChip.hidden = radioAbsent;
  if (radioAbsent) {
    ui.radioChip.textContent = "RADIO";
    ui.radioChip.className = "chip";
    ui.radioChip.title = "XR1 not connected: no CRSF bytes since boot";
  } else if (!radio) {
    ui.radioChip.textContent = "RADIO --";
    ui.radioChip.className = "chip";
    ui.radioChip.title = "Radio transmitter ↔ XR1: no link statistics yet";
  } else if (radio.ageMs > RADIO_STALE_MS) {
    ui.radioChip.textContent = "RADIO LOST";
    ui.radioChip.className = "chip bad";
    ui.radioChip.title = `Last radio sample ${Math.round(radio.ageMs)} ms ago`;
  } else {
    ui.radioChip.textContent = `RADIO ${radio.lq}%`;
    ui.radioChip.className = "chip " + linkQualityClass(radio.lq);
    ui.radioChip.title =
      `${radio.rssiDbm} dBm · SNR ${radio.snrDb} dB · ` +
      `antenna ${radio.activeAntenna + 1} · RF mode ${radio.rfMode} · ` +
      `sample ${radio.ageMs} ms old`;
  }

  // The router uplink and the access-point client link are separate paths: the
  // router chip shows the Pi's station link, the AP chip shows this browser's
  // association with the Pi access point when control travels over it.
  const uplink = clientSignal && clientSignal.uplink ? clientSignal.uplink : null;
  ui.routerChip.hidden = !uplink;
  if (uplink) {
    ui.routerChip.textContent = `ROUTER ${uplink.signalPercent}%`;
    ui.routerChip.className = "chip " + linkQualityClass(uplink.signalPercent);
    ui.routerChip.title = `Raspberry Pi ↔ router Wi-Fi uplink: ${uplink.rssiDbm} dBm`;
  } else {
    ui.routerChip.textContent = "ROUTER";
    ui.routerChip.className = "chip";
  }

  const apClient = clientSignal && clientSignal.scope === "client" ? clientSignal : null;
  ui.apChip.hidden = !apClient;
  if (apClient) {
    ui.apChip.textContent = `AP ${apClient.signalPercent}%`;
    ui.apChip.className = "chip " + linkQualityClass(apClient.signalPercent);
    ui.apChip.title = `Access point ↔ this browser: ${apClient.rssiDbm} dBm`;
  } else {
    ui.apChip.textContent = "AP";
    ui.apChip.className = "chip";
  }

  // WEB is the measured browser↔Pi round trip, independent of the Wi-Fi
  // signal chips above.
  if (serverLost) {
    ui.webChip.textContent = "WEB LOST";
    ui.webChip.className = "chip bad";
    ui.webChip.title = "The Raspberry Pi no longer answers this browser";
  } else if (clientRttMs != null) {
    ui.webChip.textContent = `WEB ${Math.round(clientRttMs)} ms`;
    ui.webChip.className = "chip " + latencyClass(clientRttMs);
    ui.webChip.title = "Round-trip time between the Raspberry Pi and this browser";
  } else {
    ui.webChip.textContent = "WEB --";
    ui.webChip.className = "chip";
  }
}

function linkQualityClass(percent) {
  if (percent >= 80) return "ok";
  return percent >= 50 ? "warn" : "bad";
}

function latencyClass(millis) {
  if (millis <= 150) return "ok";
  return millis <= 400 ? "warn" : "bad";
}

async function refreshClientLink() {
  if (!loggedIn || document.visibilityState !== "visible") return;
  try {
    clientSignal = await api("/api/client-link");
  } catch (error) {
    // A missing signal endpoint or an unsupported driver is not a control
    // fault; the signal chips hide and WEB keeps the measured round-trip time.
    if (error.message !== "unauthorized") clientSignal = null;
  }
}

function renderDetail(detail, telemetryStale) {
  const drift = snapshotDrift();
  const ageMs = detail ? snapshot.detailAgeMs + drift : 0;
  // DETAIL is produced at 10 Hz; two telemetry windows without one means the
  // firmware is old or the frame is lost, so the values must not look live.
  const fresh = detail && !telemetryStale && ageMs <= snapshot.limits.telemetryTimeoutMs * 2;
  if (!fresh) {
    ui.heading.textContent = "--";
    ui.detailLine.textContent = "Pico detail: --";
    return;
  }
  const age = (value) => (value === null || value === undefined ? "absent" : `${value} ms`);
  ui.heading.textContent = `${Math.round(detail.headingDeg)}° ${detail.compassPoint}`;
  const gyro = [detail.gyroXDegS, detail.gyroYDegS, detail.gyroZDegS]
    .map((value) => value.toFixed(0))
    .join("/");
  const current = [detail.currentRA, detail.currentLA].map((value) => value.toFixed(1)).join("/");
  ui.detailLine.textContent =
    `gyro ${gyro} °/s · cur ${current} A · board ` +
    `${detail.boardTempC.toFixed(1)} °C${detail.charging ? " CHG" : ""} · ` +
    `imu ${age(detail.imuAgeMs)} · mb ${age(detail.mainboardAgeMs)}`;
}

function snapshotDrift() {
  return snapshotAt ? Math.max(0, Date.now() - snapshotAt) : 0;
}

// Only non-zero totals are worth showing; an all-zero row means none of the
// counter-only guards has fired since boot.
// The mainboard status byte is the only place its own guards surface: battery,
// temperature, rotor feedback inputs and an inactivity watchdog. The Pico forwards the
// raw code and the decoded label; the raw code keeps an unknown value visible
// instead of letting it read as healthy.
const MAINBOARD_HINTS = {
  "battery low": "pack below the mainboard's low-battery level",
  "over temperature": "mainboard above its temperature limit",
  "hall L": "left wheel feedback missing",
  "hall R": "right wheel feedback missing",
  inactivity: "mainboard stopped receiving commands",
};

function renderMainboard(detail, telemetry, limits, fresh, odometry) {
  if (!detail) {
    ui.mbState.textContent = "--";
    ui.mbState.className = "badge";
    ui.mbStatus.textContent = "Waiting for a Pico detail frame.";
    ui.mbStatus.className = "muted small";
    for (const element of [ui.mbFeedback, ui.mbBoard, ui.mbBattery, ui.mbPosition, ui.mbPose]) {
      element.textContent = "--";
      element.className = "";
      element.title = "";
    }
    return;
  }

  const label = detail.mainboardStatus;
  const age = detail.mainboardAgeMs;
  const linked = mainboardFeedbackFresh(detail, limits);
  const sentence =
    detail.statusCode === 0
      ? "No fault reported by the mainboard."
      : `Mainboard reports ${label || `code ${detail.statusCode}`}: ` +
        `${label ? MAINBOARD_HINTS[label] : "unrecognised status code"}.`;
  if (!fresh) {
    ui.mbState.textContent = "STALE";
    ui.mbState.className = "badge";
    ui.mbStatus.textContent = "No fresh DETAIL frame; showing the last one received.";
    ui.mbStatus.className = "small warn-text";
  } else if (age == null) {
    // A Pico detail frame with the age sentinel means the Pico has never seen
    // STM32 feedback since boot. Status code zero in that frame is not a
    // healthy motor board; it is a disconnected one.
    ui.mbState.textContent = "NO LINK";
    ui.mbState.className = "badge bad";
    ui.mbStatus.textContent =
      "No mainboard feedback frame: the STM32 is not connected or not responding.";
    ui.mbStatus.className = "small bad-text";
  } else if (!linked) {
    ui.mbState.textContent = "LATE";
    ui.mbState.className = "badge bad";
    ui.mbStatus.textContent =
      `Last mainboard feedback is ${age} ms old; limit ${limits.commandTimeoutMs} ms.`;
    ui.mbStatus.className = "small bad-text";
  } else if (detail.statusCode !== 0) {
    ui.mbState.textContent = label ? label.toUpperCase() : `CODE ${detail.statusCode}`;
    ui.mbState.className = "badge bad";
    ui.mbStatus.textContent = sentence;
    ui.mbStatus.className = "small bad-text";
  } else {
    ui.mbState.textContent = "OK";
    ui.mbState.className = "badge on";
    ui.mbStatus.textContent = sentence;
    ui.mbStatus.className = "small muted";
  }

  const lost = detail.mainboardLinkLostCount;
  ui.mbFeedback.textContent =
    `${age == null ? "no frame" : `${age} ms`} · limit ${limits.commandTimeoutMs} ms · ${lost} lost`;
  ui.mbFeedback.className =
    age == null ? "bad-text" : age > limits.commandTimeoutMs ? "warn-text" : "";
  ui.mbFeedback.title =
    "Age of the newest STM32 feedback frame as the Pico sees it, and the " +
    "cumulative mainboard-link-lost counter since the Pico booted";

  ui.mbBoard.textContent =
    `board ${detail.boardTempC.toFixed(1)} °C · ` +
    `current R ${detail.currentRA.toFixed(1)} / L ${detail.currentLA.toFixed(1)} A`;
  ui.mbBoard.className = "";
  ui.mbBoard.title = "Mainboard temperature and per-wheel phase current";

  if (telemetry) {
    ui.mbBattery.textContent =
      `${telemetry.batteryV.toFixed(2)} V · ${detail.charging ? "charging" : "not charging"}`;
    ui.mbBattery.className = batteryClass(telemetry.batteryV, limits);
  } else {
    ui.mbBattery.textContent = "--";
    ui.mbBattery.className = "";
  }
  ui.mbBattery.title =
    `Measured by the mainboard and forwarded by the Pico; ` +
    `warn ${limits.voltageWarnV} V · derate ${limits.voltageDerateV} V · ` +
    `stop ${limits.voltageStopV} V`;

  ui.mbPosition.textContent = `R ${detail.posR} · L ${detail.posL}`;
  ui.mbPosition.className = "";
  ui.mbPosition.title = "Accumulated wheel position count per wheel, as the mainboard integrates it";

  if (odometry && odometry.calibrated) {
    ui.mbPose.textContent =
      `x ${odometry.xM.toFixed(2)} · y ${odometry.yM.toFixed(2)} · ` +
      `yaw ${odometry.yawDeg.toFixed(0)}° · ${odometry.pathM.toFixed(1)} m`;
    ui.mbPose.className = "";
    ui.mbPose.title =
      `Wheel odometry from DETAIL: ${odometry.steps} steps integrated, ` +
      `${odometry.rejected} samples rejected`;
  } else {
    ui.mbPose.textContent = "uncalibrated";
    ui.mbPose.className = "warn-text";
    ui.mbPose.title =
      "Measure [geometry] ticks_per_rev and wheelbase_m and rebuild; " +
      "the procedure is in docs/navigation.md";
  }
}

// The run file is written on the robot; the page only shows that it grows and
// whether the writer had to drop records.
function renderRecording(recording) {
  if (!recording || !recording.enabled) {
    ui.recChip.hidden = true;
    return;
  }
  ui.recChip.hidden = false;
  const megabytes = recording.bytes / (1024 * 1024);
  ui.recChip.textContent =
    recording.dropped > 0 ? `REC ${recording.dropped} DROP` : `REC ${megabytes.toFixed(1)} MB`;
  ui.recChip.className =
    "chip" + (recording.lastError ? " bad" : recording.dropped > 0 ? " warn" : "");
  ui.recChip.title =
    `${recording.path || "no file"} · ${recording.written} records` +
    (recording.lastError ? ` · ${recording.lastError}` : "");
}

function renderMotionRecording(recording, motion, hold) {
  renderMotionAnalysis(recording && recording.analysis);
  if (!recording) {
    ui.motionRecState.textContent = "--";
    ui.motionRecState.className = "badge";
    ui.motionRecSummary.textContent =
      "Motion recording status is unavailable on this service build; redeploy xbot-mission.";
    for (const field of [
      ui.motionRecPath,
      ui.motionRecSize,
      ui.motionRecDuration,
      ui.motionRecFrame,
      ui.motionRecHold,
      ui.motionRecHash,
      ui.motionRecMount,
    ]) {
      field.textContent = "--";
    }
    ui.motionRecWritten.textContent = "0";
    ui.motionRecDropped.textContent = "0";
    ui.motionRecToggle.disabled = true;
    return;
  }
  const active = Boolean(recording.active);
  const problem = recording.lastError || "";
  ui.motionRecState.textContent = active ? "RECORDING" : problem ? "ERROR" : "IDLE";
  ui.motionRecState.className =
    "badge" + (problem ? " bad" : active ? " warn" : "");
  ui.motionRecToggle.textContent = active
    ? "Stop motion recording"
    : "Start motion recording";
  ui.motionRecToggle.disabled = motionRecordingBusy;
  if (active) {
    ui.motionRecSummary.textContent =
      `Recording to ${recording.path || "new file"} · ${recording.written} records`;
  } else if (recording.path) {
    const reason = recording.stopReason ? ` · ${recording.stopReason}` : "";
    ui.motionRecSummary.textContent =
      `Last run ${formatBytes(recording.bytes || 0)} · ${recording.written} records${reason}`;
  } else {
    ui.motionRecSummary.textContent =
      "Idle; start a bounded 50 Hz run when the chassis is ready to move.";
  }
  ui.motionRecPath.textContent = recording.path || "none";
  ui.motionRecPath.title = recording.path || "";
  ui.motionRecWritten.textContent = String(recording.written || 0);
  ui.motionRecSize.textContent =
    `${formatBytes(recording.bytes || 0)} / ${formatBytes(recording.maxFileBytes || 0)}`;
  ui.motionRecDropped.textContent = String(recording.dropped || 0);
  ui.motionRecDropped.className = recording.dropped > 0 ? "warn-text" : "";
  ui.motionRecDuration.textContent = formatDuration(
    Math.round((recording.maxDurationMs || 0) / 1000),
  );
  if (motion) {
    const age = Math.round((motion.ageMs || 0) + snapshotDrift());
    ui.motionRecFrame.textContent =
      `${motion.stateName} · ${motion.profileName} · ` +
      `${motion.holdActive ? "hold" : "free"} · ${age} ms` +
      `${motion.stale ? " stale" : ""}`;
    ui.motionRecFrame.className = motion.stale ? "warn-text" : "";
    ui.motionRecFrame.title =
      `IMU ${motion.imuFresh ? "fresh" : "stale"} · ` +
      `mainboard ${motion.feedbackFresh ? "fresh" : "stale"} · ` +
      `ToF ${motion.tofFresh ? (motion.tofBlocked ? "blocked" : "clear") : "stale"} · ` +
      `profile ${motion.profile}`;
  } else {
    ui.motionRecFrame.textContent = "--";
    ui.motionRecFrame.className = "";
    ui.motionRecFrame.title = "";
  }
  if (hold) {
    const age = Math.round((hold.ageMs || 0) + snapshotDrift());
    const flags = [
      hold.active ? "active" : "inactive",
      hold.frozen ? "frozen" : "adaptive",
      hold.atBound ? "at bound" : null,
    ].filter(Boolean).join(" · ");
    ui.motionRecHold.textContent =
      `${hold.stateName} · ${flags} · ` +
      `${Number(hold.offsetDeg || 0).toFixed(2)} / ${Number(hold.limitDeg || 0).toFixed(2)}° · ` +
      `rollbacks ${hold.rollbackCount || 0} · ${age} ms${hold.stale ? " stale" : ""}`;
    ui.motionRecHold.className = hold.atBound || hold.stale ? "warn-text" : "";
    ui.motionRecHold.title =
      `P7 HOLD_STATUS frame age ${age} ms; compensation is ephemeral and never folds into the home trim.`;
  } else {
    ui.motionRecHold.textContent = "--";
    ui.motionRecHold.className = "";
    ui.motionRecHold.title = "";
  }
  ui.motionRecHash.textContent = recording.robotTomlHash || "--";
  ui.motionRecHash.title = recording.robotTomlHash || "";
  ui.motionRecMount.textContent = recording.imuMount || "--";
  ui.motionRecError.textContent = problem;
  ui.motionRecError.className = "muted small" + (problem ? " bad-text" : "");
  ui.motionRecStatus.textContent = active
    ? "writing"
    : recording.stopReason
      ? recording.stopReason
      : problem
        ? "error"
        : "idle";
}

function renderMotionAutoActivate(enabled) {
  if (motionAutoActivateBusy) return;
  const available = typeof enabled === "boolean";
  ui.motionRecAutoActivate.checked = available && enabled;
  ui.motionRecAutoActivate.disabled = !loggedIn || !available;
  ui.motionRecAutoActivate.title = available
    ? "Start a new 50 Hz motion recording when mission ARM is confirmed and stop it when arm authority is released."
    : "Motion recording Auto-activate is unavailable on this service build; redeploy xbot-mission.";
}

async function toggleMotionAutoActivate() {
  if (!loggedIn || motionAutoActivateBusy) return;
  const enabled = ui.motionRecAutoActivate.checked;
  motionAutoActivateBusy = true;
  ui.motionRecAutoActivate.disabled = true;
  try {
    const data = await api("/api/ui/motion-auto-activate", {
      method: "POST",
      body: JSON.stringify({ enabled }),
    });
    if (snapshot) {
      snapshot.motionAutoActivate = Boolean(data.enabled);
    }
    ui.motionRecAutoActivate.checked = Boolean(data.enabled);
  } catch (error) {
    if (error.message === "unauthorized") return;
    if (snapshot) {
      ui.motionRecAutoActivate.checked = Boolean(snapshot.motionAutoActivate);
    } else {
      ui.motionRecAutoActivate.checked = !enabled;
    }
    ui.motionRecError.textContent = error.message;
    ui.motionRecError.className = "muted small bad-text";
  } finally {
    motionAutoActivateBusy = false;
    ui.motionRecAutoActivate.disabled = !loggedIn || !snapshot ||
      typeof snapshot.motionAutoActivate !== "boolean";
  }
}

function renderMotionAnalysis(analysis) {
  const idle = !analysis || analysis.status === "idle";
  if (idle) {
    ui.motionAnalysisState.textContent = "IDLE";
    ui.motionAnalysisState.className = "badge";
    ui.motionAnalysisSummary.textContent = "No completed run analyzed yet.";
    for (const field of [
      ui.motionAnalysisRun,
      ui.motionAnalysisPrevious,
      ui.motionAnalysisDuration,
      ui.motionAnalysisPitch,
      ui.motionAnalysisTracking,
      ui.motionAnalysisBattery,
      ui.motionAnalysisRules,
      ui.motionAnalysisDiff,
    ]) {
      field.textContent = "--";
      field.title = "";
    }
    ui.motionAnalysisFindingsCount.textContent = "0";
    ui.motionAnalysisError.textContent = "";
    ui.motionAnalysisError.className = "muted small bad-text";
    ui.motionAnalysisFindings.replaceChildren();
    return;
  }

  const status = analysis.status || "idle";
  ui.motionAnalysisState.textContent =
    status === "complete" ? "COMPLETE" : status === "running" ? "ANALYZING" : status === "error" ? "ERROR" : "IDLE";
  ui.motionAnalysisState.className =
    "badge" + (status === "complete" ? " on" : status === "running" ? " warn" : status === "error" ? " bad" : "");
  const runLabel = (analysis.runFile || "").split("/").pop() || analysis.runFile || "none";
  const previousLabel = (analysis.previousFile || "").split("/").pop() || analysis.previousFile || "none";
  ui.motionAnalysisRun.textContent = runLabel;
  ui.motionAnalysisRun.title = analysis.runFile || "";
  ui.motionAnalysisPrevious.textContent = previousLabel;
  ui.motionAnalysisPrevious.title = analysis.previousFile || "";

  const summary = analysis.summary || null;
  const run = summary && Array.isArray(summary.runs) ? summary.runs[0] : null;
  if (run) {
    ui.motionAnalysisDuration.textContent =
      `${run.samples || 0} samples · ${formatDuration(Math.round((run.durationMs || 0) / 1000))}`;
    ui.motionAnalysisPitch.textContent =
      (run.pitchRmsDeg == null ? "--" : `${Number(run.pitchRmsDeg).toFixed(2)}°`) +
      " / " +
      (run.pitchRateRmsMradS == null ? "--" : `${Number(run.pitchRateRmsMradS).toFixed(1)} mrad/s`);
    ui.motionAnalysisTracking.textContent =
      run.speedTrackingErrorRmsRpm == null
        ? "--"
        : `${Number(run.speedTrackingErrorRmsRpm).toFixed(1)} rpm`;
    ui.motionAnalysisBattery.textContent =
      run.batteryMinV == null ? "--" : `${Number(run.batteryMinV).toFixed(2)} V`;
  } else {
    for (const field of [
      ui.motionAnalysisDuration,
      ui.motionAnalysisPitch,
      ui.motionAnalysisTracking,
      ui.motionAnalysisBattery,
    ]) {
      field.textContent = "--";
    }
  }
  const ruleCounts = summary && summary.ruleCounts ? summary.ruleCounts : {};
  const rules = Object.entries(ruleCounts)
    .map(([rule, count]) => `${rule.replace(/^monitor\./, "")} ×${count}`)
    .join(" · ");
  ui.motionAnalysisRules.textContent = rules || "none";
  ui.motionAnalysisRules.title = rules || "No findings in this run.";
  const total = analysis.findingsTotal || 0;
  ui.motionAnalysisFindingsCount.textContent = String(total);
  const severity = summary && summary.severityCounts ? summary.severityCounts : {};
  ui.motionAnalysisSummary.textContent =
    status === "running"
      ? `Analyzing ${runLabel}…`
      : `${total} finding${total === 1 ? "" : "s"}` +
        ` (${severity.warn || 0} warn, ${severity.critical || 0} critical, ${severity.info || 0} info)` +
        ` · ${analysis.findings && analysis.findings.length < total
          ? `showing ${analysis.findings.length} of ${total}`
          : "observe-only"}`;

  const diff = analysis.diff || null;
  if (diff) {
    const severityDeltas = Array.isArray(diff.severities)
      ? diff.severities
          .filter((entry) => entry.delta !== 0)
          .map((entry) => `${entry.severity} ${entry.delta > 0 ? "+" : ""}${entry.delta}`)
      : [];
    const ruleDeltas = Array.isArray(diff.rules)
      ? diff.rules
          .filter((entry) => entry.delta !== 0)
          .map((entry) => `${entry.rule.replace(/^monitor\./, "")} ${entry.base}→${entry.candidate} (${entry.delta > 0 ? "+" : ""}${entry.delta})`)
      : [];
    const parts = [`findings ${diff.baseFindings || 0}→${diff.candidateFindings || 0}`];
    if (severityDeltas.length) parts.push(severityDeltas.join(", "));
    if (ruleDeltas.length) parts.push(ruleDeltas.join(", "));
    if (Array.isArray(diff.resolvedRules) && diff.resolvedRules.length) {
      parts.push(`resolved: ${diff.resolvedRules.map((rule) => rule.replace(/^monitor\./, "")).join(", ")}`);
    }
    if (Array.isArray(diff.newRules) && diff.newRules.length) {
      parts.push(`new: ${diff.newRules.map((rule) => rule.replace(/^monitor\./, "")).join(", ")}`);
    }
    ui.motionAnalysisDiff.textContent = parts.join(" · ");
    ui.motionAnalysisDiff.title = `Compared with ${previousLabel}`;
  } else if (status === "complete") {
    ui.motionAnalysisDiff.textContent = "no previous run";
    ui.motionAnalysisDiff.title = "";
  } else {
    ui.motionAnalysisDiff.textContent = "--";
    ui.motionAnalysisDiff.title = "";
  }

  const errors = [];
  if (analysis.error) errors.push(analysis.error);
  if (summary && Array.isArray(summary.failures)) {
    for (const failure of summary.failures) {
      if (failure && failure.error && failure.error !== analysis.error) {
        errors.push(failure.error);
      }
    }
  }
  ui.motionAnalysisError.textContent = errors.join(" · ");
  ui.motionAnalysisError.className = "muted small" + (errors.length ? " bad-text" : "");
  renderDiagnosticFindingList(ui.motionAnalysisFindings, analysis.findings || []);
}

async function toggleMotionRecording() {
  if (!loggedIn || motionRecordingBusy) return;
  const active = Boolean(snapshot && snapshot.motionRecording && snapshot.motionRecording.active);
  motionRecordingBusy = true;
  ui.motionRecToggle.disabled = true;
  ui.motionRecStatus.textContent = active ? "stopping…" : "starting…";
  try {
    const data = await api(
      active ? "/api/motion-recording/stop" : "/api/motion-recording/start",
      { method: "POST" },
    );
    if (snapshot) {
      snapshot.motionRecording = data;
      renderMotionRecording(data, snapshot.motion, snapshot.holdStatus);
    }
  } catch (error) {
    if (error.message === "unauthorized") return;
    ui.motionRecError.textContent = error.message;
    ui.motionRecError.className = "muted small bad-text";
    ui.motionRecStatus.textContent = "error";
  } finally {
    motionRecordingBusy = false;
    if (snapshot) {
      renderMotionRecording(snapshot.motionRecording, snapshot.motion, snapshot.holdStatus);
    }
  }
}

function diagnosticsStatus(diag) {
  if (!diag) return { status: "off", ageMs: null, rateHz: 0 };
  if (diag.sampleAgeMs == null) return { status: "off", ageMs: null, rateHz: 0 };
  const ageMs = Math.max(0, diag.sampleAgeMs + snapshotDrift());
  const staleAfter = diag.staleAfterMs ?? 500;
  const status = ageMs <= staleAfter ? "live" : "stale";
  return {
    status,
    ageMs,
    rateHz: status === "live" ? diag.sampleRateHz || 0 : 0,
  };
}

function formatUptimeMs(ms) {
  return `${(Number(ms || 0) / 1000).toFixed(2)} s`;
}

function formatEvidence(evidence) {
  if (!evidence || typeof evidence !== "object") return "";
  const parts = [];
  for (const [key, value] of Object.entries(evidence)) {
    if (key === "kind" || value == null) continue;
    const shown =
      typeof value === "number" && Number.isFinite(value)
        ? String(Number(value.toFixed(3)))
        : Array.isArray(value)
          ? value.join(", ")
          : String(value);
    parts.push(`${key}=${shown}`);
  }
  return parts.join(" · ");
}

function diagnosticFindingItem(finding) {
  const item = document.createElement("li");
  item.className = "diag-finding " + (finding.severity || "info");
  const head = document.createElement("div");
  head.className = "diag-finding-head";
  const severity = document.createElement("span");
  severity.className =
    "badge " + (finding.severity === "warn" ? "warn" : finding.severity === "critical" ? "bad" : "");
  severity.textContent = finding.severity || "info";
  const rule = document.createElement("b");
  rule.textContent = finding.rule || "?";
  const window = document.createElement("span");
  window.className = "muted small";
  const durationMs = Math.max(0, (finding.endMs || 0) - (finding.startMs || 0));
  window.textContent =
    `${formatUptimeMs(finding.startMs)}–${formatUptimeMs(finding.endMs)} ` +
    `(${(durationMs / 1000).toFixed(1)} s, ${finding.samples || 0} samples)`;
  head.append(severity, rule, window);
  const summary = document.createElement("p");
  summary.className = "diag-finding-summary";
  summary.textContent = finding.summary || "";
  item.append(head, summary);
  const evidence = formatEvidence(finding.evidence);
  if (evidence) {
    const line = document.createElement("p");
    line.className = "muted small diag-finding-evidence";
    line.textContent = "evidence: " + evidence;
    item.append(line);
  }
  const related = Array.isArray(finding.related) ? finding.related.filter(Boolean) : [];
  if (related.length) {
    const line = document.createElement("p");
    line.className = "muted small diag-finding-related";
    line.textContent = "related: " + related.join(", ");
    item.append(line);
  }
  return item;
}

function renderDiagnosticFindingList(list, findings) {
  const fragment = document.createDocumentFragment();
  for (const finding of findings || []) {
    fragment.append(diagnosticFindingItem(finding));
  }
  list.replaceChildren(fragment);
}

function diagnosticEventItem(event) {
  const item = document.createElement("li");
  item.className = "log diag-event " + (event.severity || "info");
  const at = document.createElement("span");
  at.className = "at";
  at.textContent = formatUptimeMs(event.atMs);
  at.title = `uptime ${event.atMs || 0} ms · seq ${event.seq ?? "?"}`;
  const text = document.createElement("span");
  text.className = "text";
  const severity = event.severity ? event.severity.toUpperCase() : "INFO";
  text.textContent =
    `${(event.event || "event").toUpperCase()} ${severity} ${event.rule || "?"}` +
    ` #${event.findingId ?? "?"} · ${event.summary || ""}`;
  item.append(at, text);
  return item;
}

function renderDiagnostics(diag) {
  if (!diag) {
    ui.diagState.textContent = "--";
    ui.diagState.className = "badge";
    ui.diagRate.textContent = "--";
    ui.diagSummary.textContent =
      "Live diagnostics are unavailable on this service build; redeploy xbot-mission.";
    ui.diagRefusalAge.textContent = "--";
    ui.diagRefusal.textContent = "No diagnostic snapshot.";
    ui.diagReleaseAge.textContent = "--";
    ui.diagRelease.textContent = "No diagnostic snapshot.";
    ui.diagRuntime.textContent = "Runtime gaps and relocalize: --";
    ui.diagActiveStatus.textContent = "--";
    ui.diagRecentStatus.textContent = "--";
    ui.diagEventsStatus.textContent = "--";
    ui.diagLog.textContent = "--";
    ui.diagActive.replaceChildren();
    ui.diagRecent.replaceChildren();
    ui.diagEvents.replaceChildren();
    return;
  }

  const { status, ageMs, rateHz } = diagnosticsStatus(diag);
  const counters = diag.counters || {};
  const active = Array.isArray(diag.active) ? diag.active : [];
  const recent = Array.isArray(diag.recent) ? diag.recent : [];
  const events = Array.isArray(diag.events) ? diag.events : [];

  ui.diagState.textContent = status === "live" ? "DIAG LIVE" : status === "stale" ? "DIAG STALE" : "DIAG OFF";
  ui.diagState.className =
    "badge" + (status === "live" ? " on" : status === "stale" ? " warn" : "");
  ui.diagRate.textContent = ageMs == null
    ? "no motion samples"
    : `${rateHz.toFixed(1)} Hz · ${Math.round(ageMs)} ms old`;

  const byRule = counters.byRule || {};
  const ruleSummary = Object.entries(byRule)
    .map(([rule, count]) => `${rule.replace(/^monitor\./, "")} ${count}`)
    .join(" · ");
  const severity = counters.bySeverity || {};
  ui.diagSummary.textContent =
    `${counters.samples || 0} samples · ${counters.findingsTotal || 0} findings ` +
    `(${severity.warn || 0} warn, ${severity.info || 0} info)` +
    (ruleSummary ? ` · ${ruleSummary}` : "") +
    " · observe-only";

  const refusal = diag.armRefusal;
  if (refusal) {
    const refusalAge = Math.max(0, (refusal.ageMs || 0) + snapshotDrift());
    ui.diagRefusalAge.textContent = `${Math.round(refusalAge / 1000)} s ago`;
    ui.diagRefusal.textContent =
      `${refusal.reason || "unknown reason"}` +
      `${refusal.catalogId ? ` (${refusal.catalogId})` : ""}` +
      ` · at ${formatUptimeMs(refusal.atMs)}`;
    ui.diagRefusal.className = "small warn-text";
  } else {
    ui.diagRefusalAge.textContent = "--";
    ui.diagRefusal.textContent = "No ARM refusal observed.";
    ui.diagRefusal.className = "muted small";
  }

  const release = diag.armRelease;
  if (release) {
    const releaseAge = Math.max(0, (release.ageMs || 0) + snapshotDrift());
    ui.diagReleaseAge.textContent = `${Math.round(releaseAge / 1000)} s ago`;
    ui.diagRelease.textContent =
      `${release.reason || "unknown reason"} · cause ${release.cause || "unknown"}` +
      ` · telemetry gap ${release.telemetryGapMs ?? 0} ms` +
      ` · tick gap ${release.controlTickGapMs ?? 0} ms` +
      ` · at ${formatUptimeMs(release.atMs)}`;
    ui.diagRelease.className = "small warn-text";
  } else {
    ui.diagReleaseAge.textContent = "--";
    ui.diagRelease.textContent = "No ARM release observed.";
    ui.diagRelease.className = "muted small";
  }

  const runtime = diag.runtime || {};
  ui.diagRuntime.textContent =
    `Host gaps: telemetry max ${runtime.telemetryGapMaxMs ?? 0} ms ` +
    `(last ${runtime.telemetryGapLastMs ?? 0} ms), control tick max ` +
    `${runtime.controlTickGapMaxMs ?? 0} ms (last ${runtime.controlTickGapLastMs ?? 0} ms), ` +
    `stalls ${runtime.hostStalls ?? 0} (last ${runtime.lastHostStallMs ?? 0} ms) · ` +
    `relocalize ${runtime.relocalizeAttempts ?? 0} attempts, last ` +
    `${runtime.relocalizeLastMs == null ? "--" : Math.round(runtime.relocalizeLastMs)} ms, max ` +
    `${runtime.relocalizeMaxMs ?? 0} ms`;

  renderDiagnosticFindingList(ui.diagActive, active);
  ui.diagActiveStatus.textContent = active.length
    ? `${active.length} active`
    : "none";
  renderDiagnosticFindingList(ui.diagRecent, recent);
  ui.diagRecentStatus.textContent = recent.length
    ? `${recent.length} newest of ${counters.findingsTotal || recent.length}`
    : "none";

  const eventFragment = document.createDocumentFragment();
  for (const event of events.slice(0, 50)) {
    eventFragment.append(diagnosticEventItem(event));
  }
  ui.diagEvents.replaceChildren(eventFragment);
  ui.diagEventsStatus.textContent = events.length
    ? `${Math.min(events.length, 50)} newest of ${events.length}`
    : "none";

  const log = diag.log || {};
  if (log.enabled) {
    ui.diagLog.textContent =
      `JSONL journal ${log.path || "diagnostics.jsonl"} · ${log.written || 0} written · ` +
      `${formatBytes(log.bytes || 0)} · ${log.dropped || 0} dropped` +
      `${log.lastError ? ` · ${log.lastError}` : ""}`;
    ui.diagLog.className = "muted small" + (log.lastError ? " bad-text" : log.dropped > 0 ? " warn-text" : "");
  } else {
    ui.diagLog.textContent = "Diagnostic JSONL journal is off in this build.";
    ui.diagLog.className = "muted small";
  }
}

// Human-readable meanings for the Pico fault labels in docs/protocol.md. The
// operator sees why the robot stopped, not a bare enum name.
const FAULT_HINTS = {
  imu_timeout: "IMU sample timeout",
  mainboard_link_lost: "mainboard link lost",
  tilt_cutoff: "tilt limit exceeded",
  watchdog_bite: "watchdog bite: balance loop stalled",
  battery_critical: "battery critically low",
  radio_failsafe: "radio failsafe",
  crc_failure: "frame CRC failure",
};

function humanFault(text) {
  return String(text).replace(
    /\b(imu_timeout|mainboard_link_lost|tilt_cutoff|watchdog_bite|battery_critical|radio_failsafe|crc_failure)\b/g,
    (label) => `${label} (${FAULT_HINTS[label]})`,
  );
}

// Operator intent ("ARM requested", "DISARM by web operator") is a warning but
// not a stop reason; only automatic releases, faults and refused arms belong in
// the banner so it stays about why control ended, not what the operator did.
const STOP_HINTS = [
  "fault",
  "refused",
  "expired",
  "stale",
  "released",
  "link lost",
  "link:",
  "stopped",
  "rejected",
  "critical",
  "failsafe",
  "cutoff",
  "interlock",
];

function isStopReason(level, text) {
  if (level === "error") return true;
  if (level !== "warn") return false;
  const lower = String(text).toLowerCase();
  // The batched counter summary names no cause and is not a stop; keep it out
  // of the banner so a real release reason stays visible.
  if (lower.startsWith("pico fault counters")) return false;
  return STOP_HINTS.some((hint) => lower.includes(hint));
}

function alertReason() {
  const detail = snapshot.detail;
  // A live mainboard fault outranks the previous stop reason: it is the
  // hardware saying it will not drive, not history.
  const fresh =
    detail &&
    snapshot.detailAgeMs + snapshotDrift() <= snapshot.limits.telemetryTimeoutMs * 2;
  if (
    fresh &&
    mainboardFeedbackFresh(detail, snapshot.limits) &&
    detail.statusCode !== 0
  ) {
    const label = detail.mainboardStatus || `code ${detail.statusCode}`;
    return { level: "error", text: `Mainboard: ${label}`, at: null };
  }
  if (lastStop) return lastStop;
  if (detail && detail.lastFault) {
    return { level: "error", text: `Pico fault: ${detail.lastFault}`, at: null };
  }
  return null;
}

function stopReasonKey(reason) {
  if (!reason) return "";
  return `${reason.level}|${reason.at ?? ""}|${reason.text}`;
}

function loadDismissedAlertKey() {
  try {
    return localStorage.getItem(DISMISSED_ALERT_KEY) || "";
  } catch (_) {
    return "";
  }
}

function storeDismissedAlertKey(key) {
  try {
    if (key) localStorage.setItem(DISMISSED_ALERT_KEY, key);
    else localStorage.removeItem(DISMISSED_ALERT_KEY);
  } catch (_) {
    // Storage can be unavailable in private mode; the banner still dismisses
    // for this page session.
  }
}

// The banner answers one question: why did control stop. It prefers the most
// recent warning or error event because that is where the mission writes the
// release reason, and falls back to the live fault label.
function renderAlert() {
  if (!snapshot) {
    ui.alertBanner.classList.add("hidden");
    return;
  }
  const reason = alertReason();
  if (!reason || stopReasonKey(reason) === alertDismissedKey) {
    ui.alertBanner.classList.add("hidden");
    return;
  }
  const when = reason.at ? ` · ${formatClock(reason.at)}` : "";
  const tag = reason.level === "error" ? "STOP" : "WARNING";
  ui.alertText.textContent = `${tag}: ${humanFault(reason.text)}${when}`;
  ui.alertBanner.classList.remove("hidden");
}

function telemetryAge(telemetry) {
  if (!telemetry) return 0;
  // The server computes `ageMs` once per snapshot; a failed poll must not make
  // old data look fresh.
  return telemetry.ageMs + snapshotDrift();
}

function redrawCanvases() {
  if (!snapshot) return;
  const telemetry = snapshot.telemetry;
  const stale = !telemetry || telemetryAge(telemetry) > snapshot.limits.telemetryTimeoutMs;
  drawHorizon(telemetry, stale);
  drawCompass(snapshot.detail, stale);
  drawStick();
  if (snapshot.mapping) drawMappingMap(snapshot.mapping);
}

function stateClass(telemetry, stale) {
  if (!telemetry || stale) return "bad";
  switch (telemetry.state) {
    case 2:
      return "";
    case 3:
      return "ok";
    case 4:
      return "warn";
    case 5:
    case 7:
      return "bad";
    default:
      return "";
  }
}

function batteryClass(volts, limits) {
  if (volts <= limits.voltageStopV) return "bad-text";
  if (volts <= limits.voltageWarnV) return "warn-text";
  return "";
}

// The accent tread lug slides against the compiled limit: centred is stopped
// and the end it moves toward is the direction of travel, forward at the top.
function setWheelMark(mark, value, limit) {
  const ratio = Number.isFinite(value) && limit > 0 ? clamp(value / limit, -1, 1) : 0;
  mark.setAttribute("transform", `translate(0 ${(-ratio * 7).toFixed(2)})`);
}

function setRejection(message) {
  if (!message) {
    ui.rejection.classList.add("hidden");
    ui.rejection.textContent = "";
    return;
  }
  ui.rejection.textContent = message;
  ui.rejection.classList.remove("hidden");
}

// ------------------------------------------------------------------- live log

function startLog() {
  logCursor = 0;
  logIncludeTelemetry = ui.logTelemetry.checked;
  ui.logList.replaceChildren();
  ui.logStatus.textContent = "";
  clearInterval(logTimer);
  logTimer = setInterval(refreshLogs, LOG_POLL_MS);
  refreshLogs();
  refreshLogHistory();
}

async function refreshLogs() {
  if (!loggedIn || !logLive || document.visibilityState !== "visible") return;
  try {
    const page = await api(
      `/api/log?after=${logCursor}&limit=200&telemetry=${logIncludeTelemetry ? 1 : 0}`,
    );
    if (page.lines.length) appendLogLines(page.lines);
    logCursor = page.last;
    // Keep a small hint that the stream is alive even when no event is due:
    // a quiet robot otherwise looks like a broken log.
    ui.logStatus.textContent = page.lines.length ? `${page.lines.length} new` : "live";
  } catch (error) {
    if (error.message !== "unauthorized") ui.logStatus.textContent = "stream lost";
  }
  const range = ui.logRange.value;
  if (
    range !== "all" &&
    range !== "custom" &&
    Date.now() - logHistoryAt >= LOG_HISTORY_POLL_MS
  ) {
    refreshLogHistory();
  }
}

function appendLogLines(lines) {
  const atBottom =
    ui.logList.scrollTop + ui.logList.clientHeight >= ui.logList.scrollHeight - 24;
  const fragment = document.createDocumentFragment();
  for (const line of lines) {
    const item = document.createElement("li");
    item.className = "log";
    if (line.kind === "event") {
      item.classList.add(line.record.level || "info");
    } else {
      item.classList.add("telemetry");
    }
    const at = document.createElement("span");
    at.className = "at";
    const sameDay =
      new Date(line.record.t).toDateString() === new Date().toDateString();
    at.textContent = formatClock(line.record.t, !sameDay);
    at.title = new Date(line.record.t).toLocaleString();
    const text = document.createElement("span");
    text.className = "text";
    text.textContent = describeRecord(line.record);
    item.append(at, text);
    fragment.append(item);
    if (line.kind === "event" && isStopReason(line.record.level, line.record.text)) {
      lastStop = { level: line.record.level, text: line.record.text, at: line.record.t };
    }
  }
  ui.logList.append(fragment);
  while (ui.logList.childElementCount > LOG_DOM_LIMIT) {
    ui.logList.firstElementChild.remove();
  }
  if (atBottom) ui.logList.scrollTop = ui.logList.scrollHeight;
  renderAlert();
}

function describeRecord(record) {
  if (record.kind === "telemetry") {
    const pitch = Number(record.pitch_deg ?? 0).toFixed(1);
    const roll = Number(record.roll_deg ?? 0).toFixed(1);
    const battery = Number(record.battery_v ?? 0).toFixed(1);
    const armed = record.armed ? "ARM" : "dis";
    return `TELEM ${record.state} p=${pitch}° r=${roll}° v=${battery} f=${record.faults} ${armed} rej=${record.rejection}`;
  }
  if (record.kind === "detail") {
    const heading = Number(record.heading_deg ?? 0).toFixed(1);
    const gyro = [record.gyro_x_deg_s, record.gyro_y_deg_s, record.gyro_z_deg_s]
      .map((value) => Number(value ?? 0).toFixed(0))
      .join("/");
    const current = [record.current_r_a, record.current_l_a]
      .map((value) => Number(value ?? 0).toFixed(1))
      .join("/");
    const imu = record.imu_age_ms === null ? "absent" : `${record.imu_age_ms} ms`;
    const mainboard =
      record.mainboard_age_ms === null ? "absent" : `${record.mainboard_age_ms} ms`;
    return (
      `DETAIL hdg=${heading}° ${record.compass} gyro=${gyro}°/s ` +
      `cur=${current}A board=${Number(record.board_temp_c ?? 0).toFixed(1)}°C ` +
      `imu=${imu} mb=${mainboard}` +
      (record.last_fault ? ` fault=${record.last_fault}` : "")
    );
  }
  return `${(record.level || "info").toUpperCase()} ${record.text}`;
}

function formatClock(ms, includeDate = false) {
  const date = new Date(ms);
  const pad = (value) => String(value).padStart(2, "0");
  const time = `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
  // The live tail usually stays on today; archived history adds the date so
  // multi-day rows cannot be mistaken for the current day.
  if (!includeDate) return time;
  return `${pad(date.getMonth() + 1)}-${pad(date.getDate())} ${time}`;
}

// ------------------------------------------------------------ mission history

const MODE_COLORS = {
  balance: "#35d07f",
  navigation: "#3fb6ff",
  idle: "#8b9bab",
  damping: "#ffb020",
  fault: "#ff5c5c",
  "e-stop": "#ff5c5c",
  shutdown: "#a78bfa",
  sleep: "#6c8cff",
  boot: "#64748b",
  "self-test": "#2dd4bf",
  offline: "#475569",
  unknown: "#475569",
};

const MISSION_CHART = {
  left: 48,
  right: 12,
  pxPerHour: 120,
  maxWidth: 4800,
  emptyHeight: 140,
};

function modeColor(mode) {
  const key = String(mode || "unknown");
  if (MODE_COLORS[key]) return MODE_COLORS[key];
  let hash = 0;
  for (let index = 0; index < key.length; index += 1) {
    hash = (hash * 31 + key.charCodeAt(index)) >>> 0;
  }
  return `hsl(${hash % 360} 62% 64%)`;
}

function formatWh(value) {
  const number = Number(value) || 0;
  if (number !== 0 && Math.abs(number) < 0.001) {
    return `${(number * 1_000_000).toFixed(0)} µWh`;
  }
  if (Math.abs(number) < 1) return `${(number * 1000).toFixed(1)} mWh`;
  return `${number.toFixed(number < 100 ? 2 : 1)} Wh`;
}

function formatMah(value) {
  const number = Number(value) || 0;
  if (number !== 0 && Math.abs(number) < 1) {
    return `${(number * 1000).toFixed(0)} µAh`;
  }
  return `${number.toFixed(number < 100 ? 2 : 1)} mAh`;
}

function formatPower(value) {
  if (value == null || !Number.isFinite(Number(value))) return "--";
  const number = Number(value);
  return `${number.toFixed(Math.abs(number) < 1 ? 2 : 1)} W`;
}

function formatSpan(seconds) {
  const total = Math.max(0, Math.round(Number(seconds) || 0));
  if (total < 60) return `${total} s`;
  const minutes = Math.floor(total / 60);
  if (minutes < 60) {
    return total % 60 === 0 ? `${minutes} m` : `${minutes} m ${total % 60} s`;
  }
  const hours = Math.floor(minutes / 60);
  if (hours < 48) {
    return minutes % 60 === 0 ? `${hours} h` : `${hours} h ${minutes % 60} m`;
  }
  return hours % 24 === 0
    ? `${Math.floor(hours / 24)} d`
    : `${Math.floor(hours / 24)} d ${hours % 24} h`;
}

function logHistoryQuery() {
  const mode = ui.logRange.value;
  if (mode === "custom") {
    if (logHistoryFromMs == null || logHistoryToMs == null) return null;
    return `?from=${logHistoryFromMs}&to=${logHistoryToMs}`;
  }
  if (mode === "all") return "";
  const minutes = Number(mode);
  if (!Number.isFinite(minutes) || minutes <= 0) return "";
  return `?from=${Date.now() - Math.round(minutes * 60_000)}`;
}

function openLogCustomRange() {
  const data = logHistoryData;
  const endMs = data && data.endMs != null ? data.endMs : Date.now();
  const startMs =
    data && data.startMs != null ? data.startMs : endMs - 3_600_000;
  ui.logRangeFrom.value = localDateTimeValue(startMs);
  ui.logRangeTo.value = localDateTimeValue(endMs);
  ui.logRangeCustom.classList.remove("hidden");
}

async function refreshLogHistory() {
  if (!loggedIn) return;
  const query = logHistoryQuery();
  if (query == null) return;
  if (logHistoryInFlight) {
    logHistoryPending = true;
    return;
  }
  logHistoryInFlight = true;
  logHistoryPending = false;
  logHistoryAt = Date.now();
  try {
    const data = await api(`/api/log/history${query}`);
    logHistoryData = data;
    renderLogHistory(data);
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.logHistoryStatus.textContent = "error";
      ui.logHistoryStatus.className = "muted small bad-text";
      ui.logHistoryNote.textContent = error.message;
      ui.logHistoryNote.className = "muted small bad-text";
    }
  } finally {
    logHistoryInFlight = false;
    if (logHistoryPending) {
      logHistoryPending = false;
      refreshLogHistory();
    }
  }
}

function logModeRow(mode) {
  const row = document.createElement("div");
  row.className = "log-mode" + (mode ? "" : " head");
  const dot = document.createElement("span");
  dot.className = "mode-dot" + (mode ? "" : " empty");
  if (mode) dot.style.background = modeColor(mode.mode);
  const cells = mode
    ? [
        mode.mode,
        formatSpan(mode.seconds),
        formatWh(mode.energyWh),
        formatMah(mode.chargeMah),
        mode.gaugeSeconds > 0 ? formatPower(mode.averagePowerW) : "--",
      ]
    : ["mode", "time", "energy", "charge", "avg"];
  row.append(dot);
  for (const value of cells) {
    const cell = document.createElement("span");
    cell.textContent = value;
    if (!mode) cell.className = "muted";
    row.append(cell);
  }
  return row;
}

function renderLogHistory(data) {
  const archive = Boolean(data.archive);
  const samples = Number(data.samples) || 0;
  const eventsTotal = Number(data.eventsTotal) || 0;
  const events = Array.isArray(data.events) ? data.events : [];
  const coveredSeconds = Number(data.coveredSeconds) || 0;
  const gaugeSeconds = Number(data.gaugeSeconds) || 0;
  const totalEnergyWh = Number(data.totalEnergyWh) || 0;
  const totalChargeMah = Number(data.totalChargeMah) || 0;
  const averagePower =
    gaugeSeconds > 0 ? (totalEnergyWh / gaugeSeconds) * 3600 : null;

  ui.logHistoryStatus.className = "muted small";
  ui.logHistoryNote.className = "muted small";
  ui.logSummary.title = "";
  if (!archive) {
    ui.logHistoryStatus.textContent = "archive off";
    ui.logSummary.textContent =
      "Logging is disabled in [logging]; the durable mission log is not written to disk.";
    ui.logHistoryNote.textContent =
      "The live tail below still shows in-memory events.";
  } else if (!samples) {
    ui.logHistoryStatus.textContent = "0 samples";
    ui.logSummary.textContent = "No samples in this period.";
    ui.logHistoryNote.textContent = "";
  } else {
    ui.logHistoryStatus.textContent = `${samples} sample${samples === 1 ? "" : "s"}`;
    const summary = [
      `Covered ${formatSpan(coveredSeconds)}`,
      `energy ${formatWh(totalEnergyWh)}`,
      `charge ${formatMah(totalChargeMah)}`,
      averagePower == null ? "no gauge energy" : `avg ${formatPower(averagePower)}`,
      `${samples} sample${samples === 1 ? "" : "s"}`,
    ];
    if (eventsTotal) {
      summary.push(`${eventsTotal} event${eventsTotal === 1 ? "" : "s"}`);
    }
    ui.logSummary.textContent = summary.join(" · ");
    if (data.startMs != null && data.endMs != null) {
      ui.logSummary.title = `${new Date(data.startMs).toLocaleString()} – ${new Date(data.endMs).toLocaleString()}`;
    }
    ui.logHistoryNote.textContent =
      gaugeSeconds <= 0
        ? "No fresh BQ34Z100-G1 readings in this period; energy totals stay at zero."
        : "";
  }

  const modeFragment = document.createDocumentFragment();
  const modes = Array.isArray(data.modes) ? data.modes : [];
  if (samples > 0 && modes.length) {
    modeFragment.append(logModeRow(null));
    for (const mode of modes) modeFragment.append(logModeRow(mode));
  }
  ui.logModes.replaceChildren(modeFragment);

  const shownEvents = events.slice(-LOG_EVENTS_DOM_LIMIT);
  const eventFragment = document.createDocumentFragment();
  const eventSpanMs =
    data.startMs != null && data.endMs != null
      ? Number(data.endMs) - Number(data.startMs)
      : 0;
  const eventsIncludeDate =
    eventSpanMs > 12 * 3_600_000 ||
    (data.startMs != null &&
      data.endMs != null &&
      new Date(Number(data.startMs)).toDateString() !==
        new Date(Number(data.endMs)).toDateString());
  for (const event of shownEvents) {
    const item = document.createElement("li");
    item.className = "log event-row";
    if (event.level) item.classList.add(event.level);
    const at = document.createElement("span");
    at.className = "at";
    at.textContent = formatClock(event.t, eventsIncludeDate);
    at.title = new Date(event.t).toLocaleString();
    const mode = document.createElement("span");
    mode.className = "mode-tag";
    mode.textContent = event.mode || "unknown";
    mode.title = `mode: ${event.mode || "unknown"}`;
    mode.style.borderColor = modeColor(event.mode);
    const text = document.createElement("span");
    text.className = "text";
    text.textContent = `${(event.level || "info").toUpperCase()} ${event.text}`;
    item.append(at, mode, text);
    eventFragment.append(item);
  }
  ui.logEvents.replaceChildren(eventFragment);
  if (ui.logEvents.childElementCount) {
    ui.logEvents.scrollTop = ui.logEvents.scrollHeight;
  }
  if (!archive) {
    ui.logEventsStatus.textContent = "archive off";
  } else if (!eventsTotal) {
    ui.logEventsStatus.textContent = "0 events";
  } else if (shownEvents.length < eventsTotal) {
    ui.logEventsStatus.textContent = `${shownEvents.length} newest of ${eventsTotal}`;
  } else {
    ui.logEventsStatus.textContent = `${eventsTotal} event${eventsTotal === 1 ? "" : "s"}`;
  }

  drawMissionChart(data);
}

function missionNumber(point, key) {
  const value = point[key];
  if (value == null || !Number.isFinite(Number(value))) return null;
  return Number(value);
}

function missionSeries(points, pick) {
  return points.map((point, index) => {
    const value = pick(point, index);
    return value == null || !Number.isFinite(value) ? null : value;
  });
}

function missionRange(series, minPad, fallback) {
  const values = series.filter((value) => value != null);
  if (!values.length) return { lo: fallback[0], hi: fallback[1], empty: true };
  const min = Math.min(...values);
  const max = Math.max(...values);
  const pad = Math.max(minPad, (max - min) * 0.1);
  return { lo: min - pad, hi: max + pad, empty: false };
}

function missionCanvasSize(canvas, width, height) {
  const dpr = window.devicePixelRatio || 1;
  canvas.style.width = `${Math.ceil(width)}px`;
  canvas.style.height = `${height}px`;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.font = "10px ui-monospace, monospace";
  return ctx;
}

function missionClock(ms, span) {
  const date = new Date(ms);
  const pad = (value) => String(value).padStart(2, "0");
  const hm = `${pad(date.getHours())}:${pad(date.getMinutes())}`;
  if (span <= 12 * 3_600_000) return hm;
  return `${pad(date.getMonth() + 1)}-${pad(date.getDate())} ${hm}`;
}

function drawMissionSeries(ctx, points, values, x, y, color, dashed = false) {
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.6;
  ctx.setLineDash(dashed ? [4, 3] : []);
  ctx.beginPath();
  let penDown = false;
  let single = null;
  for (let index = 0; index < values.length; index += 1) {
    const value = values[index];
    if (value == null) {
      penDown = false;
      continue;
    }
    const px = x(points[index].ms);
    const py = y(value);
    if (!penDown) {
      ctx.moveTo(px, py);
      penDown = true;
    } else {
      ctx.lineTo(px, py);
    }
    single = [px, py];
  }
  ctx.stroke();
  ctx.setLineDash([]);
  const present = values.filter((value) => value != null).length;
  if (present === 1 && single) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(single[0], single[1], 2.5, 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

function drawMissionChart(data) {
  const scroll = ui.logChartScroll;
  const canvas = ui.logChart;
  const points = (data && data.points) || [];
  const { left, right } = MISSION_CHART;
  const container = Math.max(scroll.clientWidth || 0, 240);
  if (!points.length) {
    const ctx = missionCanvasSize(canvas, container, MISSION_CHART.emptyHeight);
    ctx.strokeStyle = "rgba(35,48,64,0.55)";
    ctx.lineWidth = 1;
    const py = Math.round(MISSION_CHART.emptyHeight / 2) + 0.5;
    ctx.beginPath();
    ctx.moveTo(left, py);
    ctx.lineTo(container - right, py);
    ctx.stroke();
    ctx.fillStyle = "#8b9bab";
    ctx.textBaseline = "middle";
    ctx.fillText("mission history", left, 12);
    const note = data && data.archive === false
      ? "Archive disabled."
      : "No samples in this period.";
    ctx.fillText(note, left + 6, MISSION_CHART.emptyHeight / 2);
    return;
  }

  let span = Math.max(points[points.length - 1].ms - points[0].ms, 60_000);
  const width = Math.min(
    MISSION_CHART.maxWidth,
    Math.max(
      container,
      (span / 3_600_000) * MISSION_CHART.pxPerHour + left + right,
    ),
  );
  const plotWidth = Math.max(width - left - right, 1);
  const start = points[0].ms;
  const end = points[points.length - 1].ms;
  const x = (ms) => left + ((ms - start) / span) * plotWidth;

  const panels = [
    {
      title: "power W",
      height: 92,
      top: 18,
      plot: 62,
      color: "#ffb020",
      series: [missionSeries(points, (point) => missionNumber(point, "powerW"))],
      colors: ["#ffb020"],
      range: missionRange(
        missionSeries(points, (point) => missionNumber(point, "powerW")),
        1,
        [0, 1],
      ),
      format: (value) => `${value.toFixed(value >= 10 || value <= -10 ? 0 : 1)}W`,
    },
    {
      title: "forward m/s",
      height: 84,
      top: 16,
      plot: 56,
      color: "#3fb6ff",
      series: [
        missionSeries(points, (point) => missionNumber(point, "forwardMps")),
      ],
      colors: ["#3fb6ff"],
      range: missionRange(
        missionSeries(points, (point) => missionNumber(point, "forwardMps")),
        0.05,
        [-0.5, 0.5],
      ),
      format: (value) => value.toFixed(1),
    },
    {
      title: "pitch / roll °",
      height: 88,
      top: 16,
      plot: 58,
      color: "#8b9bab",
      series: [
        missionSeries(points, (point) => missionNumber(point, "pitchDeg")),
        missionSeries(points, (point) => missionNumber(point, "rollDeg")),
      ],
      colors: ["#3fb6ff", "#ff6b8a"],
      range: missionRange(
        [
          ...missionSeries(points, (point) => missionNumber(point, "pitchDeg")),
          ...missionSeries(points, (point) => missionNumber(point, "rollDeg")),
        ],
        2,
        [-10, 10],
      ),
      format: (value) => `${value.toFixed(0)}°`,
    },
    {
      title: "battery V",
      height: 96,
      top: 16,
      plot: 60,
      color: "#35d07f",
      series: [
        missionSeries(points, (point) => {
          const voltage = missionNumber(point, "voltageMv");
          if (voltage != null) return voltage / 1000;
          return missionNumber(point, "batteryV");
        }),
      ],
      colors: ["#35d07f"],
      range: missionRange(
        missionSeries(points, (point) => {
          const voltage = missionNumber(point, "voltageMv");
          if (voltage != null) return voltage / 1000;
          return missionNumber(point, "batteryV");
        }),
        0.2,
        [0, 1],
      ),
      format: (value) => `${value.toFixed(1)}V`,
    },
  ];

  const totalHeight = panels.reduce((sum, panel) => sum + panel.height, 0);
  const ctx = missionCanvasSize(canvas, width, totalHeight);
  ctx.textBaseline = "middle";

  // Mode bands run behind every panel so the same instant lines up across
  // power, motion, attitude and battery.
  const segments = (data && data.segments) || [];
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, 0, plotWidth, totalHeight);
  ctx.clip();
  for (const segment of segments) {
    const from = Math.max(start, Number(segment.startMs) || start);
    const to = Math.min(end, Number(segment.endMs) || from);
    const x1 = x(from);
    const x2 = Math.max(x(to), x1 + 2);
    ctx.globalAlpha = 0.11;
    ctx.fillStyle = modeColor(segment.mode);
    ctx.fillRect(x1, 0, x2 - x1, totalHeight);
    ctx.globalAlpha = 0.8;
    ctx.fillRect(x1, 0, x2 - x1, 3);
  }
  ctx.restore();

  const steps = [
    15_000,
    30_000,
    60_000,
    2 * 60_000,
    5 * 60_000,
    10 * 60_000,
    15 * 60_000,
    30 * 60_000,
    3_600_000,
    2 * 3_600_000,
    6 * 3_600_000,
    12 * 3_600_000,
    24 * 3_600_000,
    48 * 3_600_000,
    7 * 24 * 3_600_000,
  ];
  const pxPerMs = plotWidth / span;
  const step = steps.find((candidate) => candidate * pxPerMs >= 70) || steps[steps.length - 1];

  let offset = 0;
  for (let panelIndex = 0; panelIndex < panels.length; panelIndex += 1) {
    const panel = panels[panelIndex];
    const plotTop = offset + panel.top;
    const plotBottom = plotTop + panel.plot;
    const y = (value) =>
      plotTop + panel.plot * (1 - (value - panel.range.lo) / (panel.range.hi - panel.range.lo));

    ctx.textAlign = "left";
    ctx.fillStyle = panel.color;
    ctx.fillText(panel.title, left, offset + 9);
    if (panel.series.length === 2) {
      ctx.fillStyle = panel.colors[0];
      ctx.fillText("pitch", left + 86, offset + 9);
      ctx.fillStyle = panel.colors[1];
      ctx.fillText("roll", left + 126, offset + 9);
    }
    ctx.textAlign = "right";
    for (const fraction of [0, 0.5, 1]) {
      const py = Math.round(plotTop + panel.plot * fraction) + 0.5;
      ctx.strokeStyle = "rgba(35,48,64,0.65)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(left, py);
      ctx.lineTo(width - right, py);
      ctx.stroke();
      const value = panel.range.hi - (panel.range.hi - panel.range.lo) * fraction;
      ctx.fillStyle = "#8b9bab";
      ctx.fillText(panel.format(value), left - 5, py);
    }
    ctx.textAlign = "left";

    let lastLabel = "";
    for (let ms = Math.ceil(start / step) * step; ms <= end; ms += step) {
      const tx = Math.round(x(ms)) + 0.5;
      ctx.strokeStyle = "rgba(35,48,64,0.4)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(tx, plotTop);
      ctx.lineTo(tx, plotBottom);
      ctx.stroke();
      if (panelIndex !== panels.length - 1) continue;
      const label = missionClock(ms, span);
      if (label === lastLabel) continue;
      lastLabel = label;
      const labelWidth = ctx.measureText(label).width;
      const lx = tx + 3 + labelWidth > width - 3 ? tx - labelWidth - 3 : tx + 3;
      ctx.fillStyle = "#8b9bab";
      ctx.fillText(label, lx, plotBottom + 14);
    }

    if (!panel.range.empty) {
      for (let index = 0; index < panel.series.length; index += 1) {
        drawMissionSeries(
          ctx,
          points,
          panel.series[index],
          x,
          y,
          panel.colors[index],
          panel.series.length === 2 && index === 1,
        );
      }
    }
    offset += panel.height;
  }

  if (logChartFollow) scroll.scrollLeft = scroll.scrollWidth;
}

function drawCompass(detail, stale) {
  const frame = canvasFrame(ui.compass);
  if (!frame) return;
  const { ctx, width, height } = frame;
  const cx = width / 2;
  const cy = height / 2;
  const radius = Math.min(width, height) / 2 - 3;
  ctx.clearRect(0, 0, width, height);

  const fresh = detail && !stale;
  const heading = fresh ? detail.headingDeg : 0;

  ctx.fillStyle = "#0f151c";
  ctx.beginPath();
  ctx.arc(cx, cy, radius + 2, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = fresh ? "#233040" : "#1a2431";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  ctx.save();
  ctx.translate(cx, cy);
  // Turn the rose opposite to the robot so the N mark keeps pointing north.
  ctx.rotate((-heading * Math.PI) / 180);
  for (let deg = 0; deg < 360; deg += 15) {
    const major = deg % 90 === 0;
    const mid = deg % 45 === 0;
    const inner = radius - (major ? 6 : mid ? 4 : 2.5);
    const angle = (deg * Math.PI) / 180;
    ctx.strokeStyle = fresh
      ? major
        ? "rgba(230, 237, 243, 0.7)"
        : "rgba(139, 155, 171, 0.4)"
      : "rgba(58, 71, 86, 0.7)";
    ctx.lineWidth = major ? 1.6 : 1;
    ctx.beginPath();
    ctx.moveTo(Math.sin(angle) * radius, -Math.cos(angle) * radius);
    ctx.lineTo(Math.sin(angle) * inner, -Math.cos(angle) * inner);
    ctx.stroke();
  }
  ctx.font = "bold 9px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (const [label, deg, color] of [
    ["N", 0, "#ff4d5e"],
    ["E", 90, "#8b9bab"],
    ["S", 180, "#8b9bab"],
    ["W", 270, "#8b9bab"],
  ]) {
    const angle = (deg * Math.PI) / 180;
    const at = radius - 12;
    ctx.fillStyle = fresh ? color : "#3a4756";
    ctx.fillText(label, Math.sin(angle) * at, -Math.cos(angle) * at);
  }
  ctx.fillStyle = fresh ? "#ff4d5e" : "#3a4756";
  ctx.beginPath();
  ctx.moveTo(0, -radius * 0.52);
  ctx.lineTo(3.5, 4);
  ctx.lineTo(-3.5, 4);
  ctx.closePath();
  ctx.fill();
  ctx.fillStyle = fresh ? "#8b9bab" : "#3a4756";
  ctx.beginPath();
  ctx.moveTo(0, radius * 0.52);
  ctx.lineTo(3.5, -4);
  ctx.lineTo(-3.5, -4);
  ctx.closePath();
  ctx.fill();
  ctx.restore();

  // Fixed lubber mark: the direction the robot is actually facing.
  ctx.strokeStyle = fresh ? "#ffb020" : "#3a4756";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy - radius + 3);
  ctx.stroke();
}

// ------------------------------------------------------------------ horizon

function drawHorizon(telemetry, stale) {
  const frame = canvasFrame(ui.horizon);
  if (!frame) return;
  const { ctx, width, height } = frame;
  const cx = width / 2;
  const cy = height / 2;
  const radius = Math.min(width, height) / 2 - 3;
  ctx.clearRect(0, 0, width, height);
  if (radius < 10) return;

  const fresh = !!telemetry && !stale;

  // Bezel matches the compass so the two gauges read as one instrument pair.
  ctx.fillStyle = "#0f151c";
  ctx.beginPath();
  ctx.arc(cx, cy, radius + 2, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = fresh ? "#233040" : "#1a2431";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  // The attitude face is clipped to the ring so the rotating sky and ladder
  // never paint over the bezel.
  ctx.save();
  ctx.beginPath();
  ctx.arc(cx, cy, radius - 1, 0, Math.PI * 2);
  ctx.clip();

  if (!fresh) {
    ctx.fillStyle = "#0a1016";
    ctx.fillRect(0, 0, width, height);
    centreLabel(ctx, telemetry ? "STALE" : "NO TELEM", cx, cy, "#8b9bab");
  } else {
    const pitch = clamp(telemetry.pitchDeg, -90, 90);
    const roll = telemetry.rollDeg;
    const limit = snapshot?.limits?.tiltLimitDeg ?? 12;
    const ppd = (radius * 0.9) / HORIZON_RANGE_DEG;
    const big = radius * 3;
    const half = radius * 0.42;
    const gap = radius * 0.1;

    ctx.save();
    ctx.translate(cx, cy);
    // The robot leans forward for positive pitch, so the horizon rises there.
    // Roll is positive leaning left, which turns the world clockwise on screen.
    ctx.rotate((roll * Math.PI) / 180);
    const horizonY = -pitch * ppd;

    ctx.fillStyle = "#173a56";
    ctx.fillRect(-big, -big, big * 2, big + horizonY);
    ctx.fillStyle = "#3b2a18";
    ctx.fillRect(-big, horizonY, big * 2, big);

    ctx.font = "9px ui-monospace, monospace";
    ctx.textBaseline = "middle";
    for (let mark = -60; mark <= 60; mark += 10) {
      if (mark === 0) continue;
      const y = horizonY - mark * ppd;
      if (Math.abs(y) > radius) continue;
      const major = mark % 20 === 0;
      ctx.strokeStyle = "rgba(230, 237, 243, 0.72)";
      ctx.lineWidth = major ? 1.5 : 1;
      ctx.beginPath();
      ctx.moveTo(-half, y);
      ctx.lineTo(-gap, y);
      ctx.moveTo(gap, y);
      ctx.lineTo(half, y);
      ctx.stroke();
      if (major) {
        ctx.fillStyle = "rgba(230, 237, 243, 0.86)";
        ctx.textAlign = "right";
        ctx.fillText(String(mark), -half - 4, y);
        ctx.textAlign = "left";
        ctx.fillText(String(mark), half + 4, y);
      }
    }

    // The firmware refuses to balance outside this tilt, so mark it on the ladder.
    ctx.strokeStyle = "rgba(255, 77, 94, 0.9)";
    ctx.lineWidth = 1.5;
    const cap = Math.max(8, radius * 0.09);
    for (const mark of [-limit, limit]) {
      const y = horizonY - mark * ppd;
      if (Math.abs(y) > radius) continue;
      ctx.beginPath();
      ctx.moveTo(-half - cap, y);
      ctx.lineTo(-half, y);
      ctx.moveTo(half, y);
      ctx.lineTo(half + cap, y);
      ctx.stroke();
    }

    ctx.strokeStyle = "rgba(230, 237, 243, 0.9)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-radius * 0.92, horizonY);
    ctx.lineTo(radius * 0.92, horizonY);
    ctx.stroke();
    ctx.restore();
  }
  ctx.restore();

  drawBankScale(ctx, cx, cy, radius, fresh ? telemetry.rollDeg : 0, fresh);
  drawAircraft(ctx, cx, cy, width, height, fresh ? "#ffb020" : "#3a4756");
}

function drawBankScale(ctx, cx, cy, radius, roll, fresh) {
  const base = radius - 3;
  for (let deg = -60; deg <= 60; deg += 10) {
    const angle = (deg * Math.PI) / 180;
    const length = deg === 0 ? 2 : deg % 30 === 0 ? 9 : deg % 15 === 0 ? 7 : 4;
    const sin = Math.sin(angle);
    const cos = Math.cos(angle);
    ctx.strokeStyle = !fresh
      ? "rgba(58, 71, 86, 0.7)"
      : deg === 0
        ? "rgba(230, 237, 243, 0.9)"
        : "rgba(139, 155, 171, 0.55)";
    ctx.lineWidth = deg % 30 === 0 ? 1.6 : 1;
    ctx.beginPath();
    ctx.moveTo(cx + sin * base, cy - cos * base);
    ctx.lineTo(cx + sin * (base - length), cy - cos * (base - length));
    ctx.stroke();
  }

  // Moving pointer: the current bank against the fixed scale.
  const pointer = (-roll * Math.PI) / 180;
  const tip = base - 2;
  const shoulder = base - 11;
  const spread = 0.07;
  const points = [
    [pointer, tip],
    [pointer - spread, shoulder],
    [pointer + spread, shoulder],
  ];
  ctx.fillStyle = fresh ? "#ffb020" : "#3a4756";
  ctx.beginPath();
  points.forEach(([angle, distance], index) => {
    const x = cx + Math.sin(angle) * distance;
    const y = cy - Math.cos(angle) * distance;
    if (index === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.closePath();
  ctx.fill();
}

function drawAircraft(ctx, cx, cy, width, height, color) {
  const wing = Math.min(width, height) * 0.13;
  ctx.strokeStyle = color;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(cx - wing, cy);
  ctx.lineTo(cx - wing * 0.28, cy);
  ctx.moveTo(cx + wing * 0.28, cy);
  ctx.lineTo(cx + wing, cy);
  ctx.stroke();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(cx, cy, 3, 0, Math.PI * 2);
  ctx.fill();
}

function centreLabel(ctx, text, x, y, color) {
  ctx.fillStyle = color;
  ctx.font = "600 13px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, x, y);
}

// Sizes the bitmap in device pixels from the element's real CSS box and
// leaves the context scaled to CSS pixels. Painting and pointer mapping then
// share one coordinate system on every display scale.
function canvasFrame(canvas) {
  const rect = canvas.getBoundingClientRect();
  if (!(rect.width > 0) || !(rect.height > 0)) return null;
  const dpr = window.devicePixelRatio || 1;
  const bitmapWidth = Math.max(1, Math.round(rect.width * dpr));
  const bitmapHeight = Math.max(1, Math.round(rect.height * dpr));
  if (canvas.width !== bitmapWidth || canvas.height !== bitmapHeight) {
    canvas.width = bitmapWidth;
    canvas.height = bitmapHeight;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width: rect.width, height: rect.height };
}

// ------------------------------------------------------------------- stick

function drawStick() {
  const frame = canvasFrame(ui.stick);
  if (!frame) return;
  const { ctx, width, height } = frame;
  const radius = Math.min(width, height) * 0.40;
  const cx = width / 2;
  const cy = height / 2;
  const deadband = snapshot?.limits?.deadbandFraction ?? DEFAULT_DEADBAND;
  const magnitude = Math.hypot(stick.x, stick.y);
  const held = stick.pointer !== null && controlActive && !navEngaged;
  const active = controlActive && !navEngaged && magnitude > deadband;
  ctx.clearRect(0, 0, width, height);

  ctx.strokeStyle = held ? "#3fb6ff" : "#233040";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  ctx.strokeStyle = "#1c2836";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(cx, cy, Math.max(3, radius * deadband), 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(cx - radius, cy);
  ctx.lineTo(cx + radius, cy);
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy + radius);
  ctx.stroke();

  ctx.fillStyle = "#8b9bab";
  ctx.font = "10px ui-monospace, monospace";
  ctx.textBaseline = "middle";
  ctx.textAlign = "center";
  ctx.fillText("FWD", cx, cy - radius - 14);
  ctx.fillText("REV", cx, cy + radius + 14);
  ctx.textAlign = "left";
  ctx.fillText("L", cx - radius - 14, cy);
  ctx.textAlign = "right";
  ctx.fillText("R", cx + radius + 14, cy);

  const knobX = cx + stick.x * radius;
  const knobY = cy - stick.y * radius;
  ctx.strokeStyle = active ? "#3fb6ff" : "#2a3a4c";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(knobX, knobY);
  ctx.stroke();

  const knobRadius = Math.max(9, Math.min(width, height) * 0.045);
  ctx.fillStyle = !controlActive || navEngaged ? "#1e2a36" : magnitude >= 0.85 ? "#ffb020" : active ? "#3fb6ff" : "#2a3a4c";
  ctx.beginPath();
  ctx.arc(knobX, knobY, knobRadius, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = "#0b0f14";
  ctx.lineWidth = 3;
  ctx.stroke();

  if (!controlActive || navEngaged) {
    ctx.fillStyle = "#8b9bab";
    ctx.font = "10px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText(navEngaged ? "NAVIGATING" : "ARM TO DRIVE", cx, cy + radius * 0.62);
  }

  ui.throttle.textContent = signed(stick.y, 2);
  ui.steer.textContent = signed(stick.x, 2);
  ui.throttle.className = magnitude >= 0.85 ? "warn-text" : "";
  ui.steer.className = magnitude >= 0.85 ? "warn-text" : "";
}

function pointToStick(event) {
  if (!controlActive || navEngaged) return;
  const rect = ui.stick.getBoundingClientRect();
  const radius = Math.min(rect.width, rect.height) * 0.40;
  if (!(radius > 0)) return;
  const dx = event.clientX - rect.left - rect.width / 2;
  const dy = event.clientY - rect.top - rect.height / 2;
  let x = dx / radius;
  let y = -dy / radius;
  const length = Math.hypot(x, y);
  // Snap to centre inside the configured deadband, like the desktop console.
  // The service applies the same deadband before sending, so this only keeps
  // the knob from jumping on a near-centre press.
  const deadband = snapshot?.limits?.deadbandFraction ?? DEFAULT_DEADBAND;
  if (!Number.isFinite(length) || length <= deadband) {
    x = 0;
    y = 0;
  } else if (length > 1) {
    x /= length;
    y /= length;
  }
  stick.x = roundAxis(x);
  stick.y = roundAxis(y);
}

function roundAxis(value) {
  return Math.round(value * 100) / 100;
}

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function signed(value, digits = 1) {
  return (value >= 0 ? "+" : "") + value.toFixed(digits);
}

// Layout-independent drive key: letter keys are matched by physical code so
// WASD works on a non-Latin layout, while arrows already use layout-free names.
function driveKey(event) {
  switch (event.code) {
    case "KeyW": return "w";
    case "KeyA": return "a";
    case "KeyS": return "s";
    case "KeyD": return "d";
    case "ArrowUp": return "arrowup";
    case "ArrowDown": return "arrowdown";
    case "ArrowLeft": return "arrowleft";
    case "ArrowRight": return "arrowright";
    default: return null;
  }
}

function resetStick() {
  stick.x = 0;
  stick.y = 0;
  stick.pointer = null;
  keys.clear();
  keyboardAt = 0;
  drawStick();
}

function keyboardTarget() {
  let x = 0;
  let y = 0;
  if (keys.has("a") || keys.has("arrowleft")) x -= 1;
  if (keys.has("d") || keys.has("arrowright")) x += 1;
  if (keys.has("w") || keys.has("arrowup")) y += 1;
  if (keys.has("s") || keys.has("arrowdown")) y -= 1;
  const length = Math.hypot(x, y);
  if (length > 1) {
    x /= length;
    y /= length;
  }
  return { x: x * KEYBOARD_STEER_LIMIT, y };
}

function rampAxis(current, target, maxStep) {
  if (!Number.isFinite(current) || !Number.isFinite(target) || !Number.isFinite(maxStep)) {
    return current;
  }
  return current + clamp(target - current, -Math.max(0, maxStep), Math.max(0, maxStep));
}

function stepKeyboard(now = performance.now()) {
  if (stick.pointer !== null) return;
  if (!controlActive || navEngaged) {
    keys.clear();
    keyboardAt = 0;
    if (stick.x !== 0 || stick.y !== 0) {
      stick.x = 0;
      stick.y = 0;
      drawStick();
    }
    return;
  }
  const elapsed = keyboardAt > 0 ? (now - keyboardAt) / 1000 : 0;
  keyboardAt = now;
  const dt = clamp(elapsed, 0, 0.1);
  const target = keyboardTarget();
  const nextX = roundAxis(rampAxis(stick.x, target.x, KEYBOARD_STEER_RAMP_PER_S * dt));
  const nextY = roundAxis(rampAxis(stick.y, target.y, KEYBOARD_THROTTLE_RAMP_PER_S * dt));
  if (nextX !== stick.x || nextY !== stick.y) {
    stick.x = nextX;
    stick.y = nextY;
    drawStick();
  }
}

// ------------------------------------------------------------- collapsible cards

function normalizeTofAlignment(raw) {
  const number = (value, fallback, min, max) => {
    const parsed = Number(value);
    return Number.isFinite(parsed) ? clamp(parsed, min, max) : fallback;
  };
  return {
    x: number(raw?.x, DEFAULT_TOF_ALIGNMENT.x, -100, 100),
    y: number(raw?.y, DEFAULT_TOF_ALIGNMENT.y, -100, 100),
    scaleX: number(raw?.scaleX, DEFAULT_TOF_ALIGNMENT.scaleX, 25, 250),
    scaleY: number(raw?.scaleY, DEFAULT_TOF_ALIGNMENT.scaleY, 25, 250),
  };
}

function normalizeTofOverlaySettings(raw) {
  return {
    enabled: raw?.enabled == null ? true : Boolean(raw.enabled),
    floorFilter: raw?.floorFilter == null ? true : Boolean(raw.floorFilter),
    flip180: Boolean(raw?.flip180),
    ...normalizeTofAlignment(raw),
  };
}

function currentTofOverlaySettings() {
  return {
    enabled: tofOverlayEnabled,
    floorFilter: tofFloorFilter,
    flip180: tofFlipped,
    x: tofAlignment.x,
    y: tofAlignment.y,
    scaleX: tofAlignment.scaleX,
    scaleY: tofAlignment.scaleY,
  };
}

function applyTofOverlaySettings(raw) {
  const settings = normalizeTofOverlaySettings(raw);
  tofOverlayEnabled = settings.enabled;
  tofFloorFilter = settings.floorFilter;
  tofFlipped = settings.flip180;
  tofAlignment = {
    x: settings.x,
    y: settings.y,
    scaleX: settings.scaleX,
    scaleY: settings.scaleY,
  };
  syncTofControls();
  drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
}

function syncTofControls() {
  ui.tofOverlayToggle.checked = tofOverlayEnabled;
  ui.tofFilterToggle.checked = tofFloorFilter;
  ui.tofFlipToggle.checked = tofFlipped;
  ui.cameraSettingsTofFlip.checked = tofFlipped;
  syncTofAlignmentControls();
}

function setTofOverlayStatus(text, tone = "") {
  if (!ui.tofOverlayStatus) return;
  ui.tofOverlayStatus.textContent = text;
  ui.tofOverlayStatus.className = "muted small" + (tone ? ` ${tone}` : "");
}

// Older dashboards kept these preferences in localStorage. Move them to the
// mission computer once, then delete the browser copies so another browser
// cannot resurrect stale values.
function takeLegacyTofOverlaySettings() {
  try {
    const overlay = localStorage.getItem(LEGACY_TOF_OVERLAY_KEY);
    const filter = localStorage.getItem(LEGACY_TOF_FILTER_KEY);
    const flip = localStorage.getItem(LEGACY_TOF_FLIP_KEY);
    const alignment = localStorage.getItem(LEGACY_TOF_ALIGNMENT_KEY);
    if (overlay == null && filter == null && flip == null && alignment == null) {
      return null;
    }
    let parsedAlignment = null;
    try {
      parsedAlignment = alignment ? JSON.parse(alignment) : null;
    } catch (_) {
      parsedAlignment = null;
    }
    return normalizeTofOverlaySettings({
      enabled: overlay == null ? true : overlay === "1",
      floorFilter: filter == null ? true : filter === "1",
      flip180: flip === "1",
      ...normalizeTofAlignment(parsedAlignment),
    });
  } catch (_) {
    return null;
  }
}

function clearLegacyTofOverlaySettings() {
  try {
    localStorage.removeItem(LEGACY_TOF_OVERLAY_KEY);
    localStorage.removeItem(LEGACY_TOF_FILTER_KEY);
    localStorage.removeItem(LEGACY_TOF_FLIP_KEY);
    localStorage.removeItem(LEGACY_TOF_ALIGNMENT_KEY);
  } catch (_) {
    // Storage may be unavailable in private mode; nothing to migrate then.
  }
}

function queueTofOverlaySave(delay = 250) {
  tofSettingsDirty = true;
  tofSettingsRevision += 1;
  window.clearTimeout(tofSaveTimer);
  tofSaveTimer = window.setTimeout(saveTofOverlaySettings, delay);
}

async function saveTofOverlaySettings() {
  if (!loggedIn) return;
  if (tofSaveInFlight) {
    tofSaveQueued = true;
    return;
  }
  tofSaveInFlight = true;
  tofSaveQueued = false;
  const revision = tofSettingsRevision;
  const payload = currentTofOverlaySettings();
  setTofOverlayStatus("saving…", "warn-text");
  try {
    const data = await api("/api/ui/tof-overlay", {
      method: "POST",
      body: JSON.stringify(payload),
    });
    if (revision === tofSettingsRevision) {
      tofSettingsDirty = false;
      applyTofOverlaySettings(data);
      setTofOverlayStatus("saved on the mission computer", "good-text");
    }
  } catch (error) {
    if (error.message !== "unauthorized") {
      setTofOverlayStatus(`save failed: ${error.message}`, "bad-text");
    }
  } finally {
    tofSaveInFlight = false;
    if (tofSaveQueued) {
      tofSaveQueued = false;
      saveTofOverlaySettings();
    }
  }
}

async function refreshTofOverlaySettings(force = false) {
  if (!loggedIn || tofSettingsInFlight) return;
  if (
    !force &&
    (tofSettingsDirty || tofSaveInFlight || Date.now() - tofSettingsAt < 5000)
  ) {
    return;
  }
  tofSettingsInFlight = true;
  try {
    const data = await api("/api/ui/tof-overlay");
    tofSettingsAt = Date.now();
    if (tofSettingsDirty || tofSaveInFlight) return;
    const legacy = takeLegacyTofOverlaySettings();
    if (!data.persisted && legacy && !tofSettingsLoaded) {
      tofSettingsLoaded = true;
      applyTofOverlaySettings(legacy);
      queueTofOverlaySave(0);
      return;
    }
    if (data.persisted) clearLegacyTofOverlaySettings();
    tofSettingsLoaded = true;
    applyTofOverlaySettings(data);
    setTofOverlayStatus("saved on the mission computer");
  } catch (error) {
    if (error.message !== "unauthorized") {
      setTofOverlayStatus(`load failed: ${error.message}`, "bad-text");
    }
  } finally {
    tofSettingsInFlight = false;
  }
}

function formatTofPercent(value) {
  return `${Math.round(Number(value) * 10) / 10} %`;
}

function syncTofAlignmentControls() {
  ui.tofCalX.value = String(tofAlignment.x);
  ui.tofCalY.value = String(tofAlignment.y);
  ui.tofCalScaleX.value = String(tofAlignment.scaleX);
  ui.tofCalScaleY.value = String(tofAlignment.scaleY);
  ui.tofCalXValue.textContent = formatTofPercent(tofAlignment.x);
  ui.tofCalYValue.textContent = formatTofPercent(tofAlignment.y);
  ui.tofCalScaleXValue.textContent = formatTofPercent(tofAlignment.scaleX);
  ui.tofCalScaleYValue.textContent = formatTofPercent(tofAlignment.scaleY);
  ui.tofCalSummary.textContent =
    `ToF alignment · X ${formatTofPercent(tofAlignment.x)} · ` +
    `Y ${formatTofPercent(tofAlignment.y)} · ` +
    `${formatTofPercent(tofAlignment.scaleX)} × ${formatTofPercent(tofAlignment.scaleY)}`;
}

function loadCollapsedCards() {
  try {
    const stored = JSON.parse(localStorage.getItem(COLLAPSED_CARDS_KEY) || "[]");
    return new Set(
      Array.isArray(stored)
        ? stored.filter((key) => typeof key === "string")
        : [],
    );
  } catch (_) {
    return new Set();
  }
}

function loadCameraAutoActivate() {
  try {
    return localStorage.getItem(CAMERA_AUTO_ACTIVATE_KEY) === "1";
  } catch (_) {
    return false;
  }
}

function storeCameraAutoActivate(enabled) {
  try {
    if (enabled) localStorage.setItem(CAMERA_AUTO_ACTIVATE_KEY, "1");
    else localStorage.removeItem(CAMERA_AUTO_ACTIVATE_KEY);
  } catch (_) {
    // Storage can be unavailable in private mode; the checkbox still works
    // for this page session.
  }
}

function storeCollapsedCards(collapsed) {
  try {
    localStorage.setItem(COLLAPSED_CARDS_KEY, JSON.stringify([...collapsed]));
  } catch (_) {
    // Storage can be unavailable in private mode; the toggles keep working
    // for this page session.
  }
}

// A collapsed card hides its canvases, so expanded canvases are redrawn from
// cached data to pick up their real size.
function redrawExpandedCard() {
  if (!snapshot) return;
  redrawCanvases();
  renderTof(snapshot.tof);
  renderNavigation(snapshot.navigation);
  renderMapping(snapshot.mapping);
  if (gaugeHistoryData) drawGaugeChart(gaugeHistoryData);
  if (noiseChartData) drawNoiseChart(noiseChartData);
  if (logHistoryData) drawMissionChart(logHistoryData);
  startImuGyroLoop();
}

function setupCollapsibleCards() {
  const collapsed = loadCollapsedCards();
  for (const card of document.querySelectorAll(".card[data-collapse]")) {
    const key = card.dataset.collapse;
    const head = card.querySelector(":scope > .card-head");
    if (!key || !head) continue;
    const title = head.querySelector("h2");
    const name = title ? title.textContent.trim() : key;

    const button = document.createElement("button");
    button.type = "button";
    button.className = "card-toggle";
    head.prepend(button);

    const renderState = (next) => {
      card.classList.toggle("collapsed", next);
      button.setAttribute("aria-expanded", String(!next));
      const label = `${next ? "Expand" : "Collapse"} ${name}`;
      button.setAttribute("aria-label", label);
      button.title = label;
    };
    const setCollapsed = (next) => {
      renderState(next);
      if (next) collapsed.add(key);
      else collapsed.delete(key);
      storeCollapsedCards(collapsed);
      if (!next) redrawExpandedCard();
      if (key === "camera") {
        if (next) stopCameraOnCollapse();
        else cameraStopPending = false;
      }
      maybeAutoActivateCamera();
    };
    button.addEventListener("click", () => {
      setCollapsed(!card.classList.contains("collapsed"));
    });
    // Headers carry live badges and controls; clicks on the title or badge
    // fold the card, while embedded controls keep their own behavior.
    head.addEventListener("click", (event) => {
      if (
        event.target.closest(
          "button, input, select, label, a, .arm-row, .log-tools",
        )
      ) {
        return;
      }
      setCollapsed(!card.classList.contains("collapsed"));
    });
    renderState(collapsed.has(key));
  }
}

// ------------------------------------------------------ card column layout

const CARD_GAP_PX = 10;
const CARD_MAX_COLUMNS = 3;
const SETTINGS_MIN_CARD_WIDTH = 340;
const DRIVE_MIN_CARD_WIDTH = 400;

function cardColumnCount(width, minCardWidth, maxColumns) {
  const fit = Math.floor((width + CARD_GAP_PX) / (minCardWidth + CARD_GAP_PX));
  return Math.max(1, Math.min(maxColumns, fit));
}

// Exhaustive search is cheap for the handful of cards and avoids the
// bottom-of-column holes a row-sized grid leaves when cards have different
// heights. The first card stays in the first column so the primary card leads.
function packCards(cards, heights, columnTotal) {
  if (columnTotal <= 1) return [cards.slice()];
  const columns = Array.from({ length: columnTotal }, () => []);
  const totals = new Array(columnTotal).fill(0);
  let best = null;
  let bestMax = Infinity;
  let bestSpread = Infinity;
  const search = (index) => {
    if (index === cards.length) {
      if (columns.some((column) => column.length === 0)) return;
      const max = Math.max(...totals);
      const min = Math.min(...totals);
      const spread = max - min;
      if (
        max < bestMax - 0.5 ||
        (Math.abs(max - bestMax) <= 0.5 && spread < bestSpread - 0.5)
      ) {
        bestMax = max;
        bestSpread = spread;
        best = columns.map((column) => column.slice());
      }
      return;
    }
    const end = index === 0 ? 1 : columnTotal;
    for (let column = 0; column < end; column += 1) {
      columns[column].push(cards[index]);
      totals[column] += heights[index];
      search(index + 1);
      totals[column] -= heights[index];
      columns[column].pop();
    }
  };
  search(0);
  return best || columns;
}

function sameColumns(current, packed) {
  return current.every(
    (cards, index) =>
      cards.length === packed[index].length &&
      cards.every((card, offset) => card === packed[index][offset]),
  );
}

function createCardLayout({ view, columnClass, minCardWidth, maxColumns }) {
  let cards = null;
  let wideCards = [];
  let cols = [];
  let columnTotal = 0;
  let frame = 0;

  const layout = () => {
    if (!cards) {
      const all = [...view.querySelectorAll(":scope > .card")];
      cards = all.filter((card) => !card.classList.contains("card-wide"));
      wideCards = all.filter((card) => card.classList.contains("card-wide"));
      if (cards.length === 0) return;
    }
    const width = view.clientWidth;
    if (width <= 0) return;
    const total = cardColumnCount(width, minCardWidth, maxColumns);
    // Repack only when the column count changes (initial layout or
    // breakpoint), never when a card expands or collapses: moving a card
    // between columns would shift the page under the operator while they are
    // reading it.
    if (total === columnTotal && cols.length === total) return;
    view.style.setProperty("--card-columns", String(total));
    const columns = Array.from({ length: total }, () => {
      const column = document.createElement("div");
      column.className = columnClass;
      return column;
    });
    // Place the cards in the new tracks first so their heights are measured at
    // the width they will actually get, not at the previous breakpoint's width.
    cards.forEach((card, index) => {
      columns[index % total].append(card);
    });
    view.replaceChildren(...columns, ...wideCards);
    cols = columns;
    columnTotal = total;

    const heights = cards.map(
      (card) => card.getBoundingClientRect().height + CARD_GAP_PX,
    );
    const packed = packCards(cards, heights, total);
    const current = cols.map((column) => [...column.children]);
    if (!sameColumns(current, packed)) {
      packed.forEach((column, index) => {
        for (const card of column) cols[index].append(card);
      });
    }
    if (snapshot) redrawExpandedCard();
  };

  const schedule = () => {
    if (frame) return;
    frame = requestAnimationFrame(() => {
      frame = 0;
      if (!view.classList.contains("hidden")) layout();
    });
  };

  const setup = () => {
    layout();
    if (typeof ResizeObserver === "function") {
      const observer = new ResizeObserver(schedule);
      observer.observe(view);
    }
    window.addEventListener("resize", schedule);
  };

  return { layout, schedule, setup };
}

const settingsLayout = createCardLayout({
  view: ui.settingsView,
  columnClass: "settings-col",
  minCardWidth: SETTINGS_MIN_CARD_WIDTH,
  maxColumns: CARD_MAX_COLUMNS,
});
const driveLayout = createCardLayout({
  view: ui.driveView,
  columnClass: "drive-col",
  minCardWidth: DRIVE_MIN_CARD_WIDTH,
  maxColumns: 2,
});

function layoutSettingsCards() { settingsLayout.layout(); }
function scheduleSettingsLayout() { settingsLayout.schedule(); }
function setupSettingsLayout() { settingsLayout.setup(); }
function layoutDriveCards() { driveLayout.layout(); }
function setupDriveLayout() { driveLayout.setup(); }

// ------------------------------------------------------------------ events

function bindEvents() {
  ui.loginForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    ui.loginError.textContent = "";
    try {
      await api("/api/login", {
        method: "POST",
        body: JSON.stringify({ password: ui.password.value }),
      });
      ui.password.value = "";
      setSnapshot(await api("/api/state"));
      enterApp();
    } catch (error) {
      ui.loginError.textContent =
        error.message === "unauthorized" ? "Invalid password" : error.message;
    }
  });

  ui.logout.addEventListener("click", async () => {
    stopCameraPreview(true);
    releaseBenchMotor({ forceOff: true });
    await benchMotorChain;
    try {
      await api("/api/logout", { method: "POST" });
    } catch (_) {
      // A lost session is already logged out.
    }
    showLogin("");
  });

  ui.arm.addEventListener("click", arm);
  ui.disarm.addEventListener("click", disarm);
  ui.sleep.addEventListener("click", toggleSleep);
  ui.stop.addEventListener("click", stop);
  ui.navGo.addEventListener("click", sendGoal);
  ui.navAdd.addEventListener("click", addTypedWaypoint);
  ui.navClear.addEventListener("click", clearPendingRoute);
  ui.navPoseSet.addEventListener("click", sendNavPose);
  ui.navArm.addEventListener("click", arm);
  ui.navDisarm.addEventListener("click", disarm);
  ui.navStopAll.addEventListener("click", stop);
  ui.navCanvas.addEventListener("click", navCanvasGoal);
  ui.navMapSelect.addEventListener("change", () => {
    navMapSelection = ui.navMapSelect.value;
    navMapSwitchError = "";
    if (snapshot && snapshot.navigation) updateNavMapPicker(snapshot.navigation);
  });
  ui.navMapRefresh.addEventListener("click", () => refreshNavMapFiles(true));
  ui.navMapLoad.addEventListener("click", switchNavMap);
  ui.navMapDelete.addEventListener("click", deleteNavMap);
  ui.nav3dToggle.addEventListener("click", () => {
    if (!navMap) return;
    nav3dEnabled = !nav3dEnabled;
    navDrag = null;
    ui.navCanvas.classList.remove("dragging");
    setNav3dTools(true);
    redrawNavMap();
  });
  ui.navFit.addEventListener("click", () => {
    if (!navMap) return;
    if (nav3dEnabled) {
      nav3dCamera = null;
      redrawNavMap();
      return;
    }
    navViewport = null;
    fitNavView();
    redrawNavMap();
  });
  ui.navZoomIn.addEventListener("click", () => zoomNavCenter(0.8));
  ui.navZoomOut.addEventListener("click", () => zoomNavCenter(1.25));
  const navCanvas = ui.navCanvas;
  navCanvas.addEventListener("contextmenu", (event) => event.preventDefault());
  navCanvas.addEventListener("pointerdown", (event) => {
    if (!navMap) return;
    if (event.pointerType === "mouse" && ![0, 1, 2].includes(event.button)) return;
    if (nav3dEnabled) {
      if (!nav3dCamera || !nav3dCamera.manual) fitNav3d(navCanvasAspect());
      if (!nav3dCamera) return;
      event.preventDefault();
      navCanvas.setPointerCapture(event.pointerId);
      const pan = event.shiftKey || event.button === 1 || event.button === 2;
      navDrag = {
        pointer: event.pointerId,
        mode: pan ? "pan" : "orbit",
        x: event.clientX,
        y: event.clientY,
        camera: { ...nav3dCamera },
        moved: false,
      };
      navCanvas.classList.add("dragging");
      return;
    }
    if (event.pointerType === "mouse" && event.button !== 0) return;
    if (!navViewport) fitNavView();
    if (!navViewport) return;
    navCanvas.setPointerCapture(event.pointerId);
    navDrag = {
      pointer: event.pointerId,
      mode: "pan2d",
      x: event.clientX,
      y: event.clientY,
      centerX: navViewport.centerX,
      centerY: navViewport.centerY,
      moved: false,
    };
  });
  navCanvas.addEventListener("pointermove", (event) => {
    if (!navDrag || navDrag.pointer !== event.pointerId) return;
    const rect = navCanvas.getBoundingClientRect();
    if (!(rect.width > 0) || !(rect.height > 0)) return;
    const dx = event.clientX - navDrag.x;
    const dy = event.clientY - navDrag.y;
    if (navDrag.mode === "orbit") {
      event.preventDefault();
      const cam = navDrag.camera;
      nav3dCamera = {
        ...nav3dCamera,
        yaw: cam.yaw - dx * 0.008,
        pitch: clamp(cam.pitch + dy * 0.006, 0.12, 1.5),
        manual: true,
      };
      redrawNavMap();
      return;
    }
    if (navDrag.mode === "pan") {
      if (!nav3dCamera) return;
      event.preventDefault();
      const cam = navDrag.camera;
      const focal =
        rect.height / 2 / Math.tan((MAP_3D_FOV_DEG * Math.PI) / 360);
      const worldPerPixel = nav3dCamera.distance / focal;
      const rightX = -Math.sin(cam.yaw);
      const rightY = Math.cos(cam.yaw);
      const groundX = -Math.cos(cam.yaw);
      const groundY = -Math.sin(cam.yaw);
      nav3dCamera = {
        ...nav3dCamera,
        targetX:
          cam.targetX -
          rightX * dx * worldPerPixel +
          groundX * dy * worldPerPixel,
        targetY:
          cam.targetY -
          rightY * dx * worldPerPixel +
          groundY * dy * worldPerPixel,
        manual: true,
      };
      redrawNavMap();
      return;
    }
    if (!navDrag.moved && Math.hypot(dx, dy) < 4) return;
    if (!navDrag.moved) {
      navDrag.moved = true;
      navCanvas.classList.add("dragging");
    }
    event.preventDefault();
    navViewport = {
      ...navViewport,
      centerX: navDrag.centerX - (dx / rect.height) * navViewport.spanY,
      centerY: navDrag.centerY + (dy / rect.height) * navViewport.spanY,
      manual: true,
    };
    redrawNavMap();
  });
  const releaseNavDrag = (event, suppressClick) => {
    if (!navDrag || navDrag.pointer !== event.pointerId) return;
    const moved = navDrag.moved;
    navDrag = null;
    navCanvas.classList.remove("dragging");
    if (moved && suppressClick) navSuppressClickAt = performance.now();
  };
  navCanvas.addEventListener("pointerup", (event) => releaseNavDrag(event, true));
  navCanvas.addEventListener("pointercancel", (event) => releaseNavDrag(event, false));
  navCanvas.addEventListener("lostpointercapture", () => {
    navDrag = null;
    navCanvas.classList.remove("dragging");
  });
  navCanvas.addEventListener("dblclick", () => {
    if (!navMap || !nav3dEnabled) return;
    nav3dCamera = null;
    redrawNavMap();
  });
  navCanvas.addEventListener(
    "wheel",
    (event) => {
      if (!navMap) return;
      if (nav3dEnabled) {
        event.preventDefault();
        zoomNav3d(Math.exp(event.deltaY * 0.0015));
        return;
      }
      if (!navViewport) return;
      event.preventDefault();
      const factor = Math.exp(event.deltaY * 0.0015);
      zoomNavAt(factor, event.clientX, event.clientY);
    },
    { passive: false },
  );
  ui.mappingConfigApply.addEventListener("click", applyMappingConfig);
  ui.mappingModeSelect.addEventListener("change", () => {
    mappingConfigError = "";
    mappingConfigDirty = true;
    if (snapshot && snapshot.mapping) setMappingConfigControls(snapshot.mapping);
  });
  ui.mappingGridSelect.addEventListener("change", () => {
    mappingConfigError = "";
    mappingConfigDirty = true;
    if (snapshot && snapshot.mapping) setMappingConfigControls(snapshot.mapping);
  });
  ui.mapping3dToggle.addEventListener("click", () => {
    mapping3dEnabled = !mapping3dEnabled;
    mappingDrag = null;
    ui.mappingCanvas.classList.remove("dragging");
    setMappingTools(Boolean(mappingMap));
    if (snapshot && snapshot.mapping) renderMapping(snapshot.mapping);
  });
  ui.mappingFit.addEventListener("click", () => {
    mappingViewport = null;
    mapping3dCamera = null;
    if (snapshot && snapshot.mapping) drawMappingMap(snapshot.mapping);
  });
  ui.mappingZoomIn.addEventListener("click", () => zoomMappingCenter(0.8));
  ui.mappingZoomOut.addEventListener("click", () => zoomMappingCenter(1.25));
  const mappingCanvas = ui.mappingCanvas;
  mappingCanvas.addEventListener("contextmenu", (event) => event.preventDefault());
  mappingCanvas.addEventListener("pointerdown", (event) => {
    if (!mappingMap) return;
    if (event.pointerType === "mouse" && ![0, 1, 2].includes(event.button)) return;
    if (mapping3dEnabled) {
      if (!mapping3dCamera) fitMapping3d(mappingCanvasAspect());
      if (!mapping3dCamera) return;
      event.preventDefault();
      mappingCanvas.setPointerCapture(event.pointerId);
      const pan = event.shiftKey || event.button === 1 || event.button === 2;
      mappingDrag = {
        pointer: event.pointerId,
        mode: pan ? "pan" : "orbit",
        x: event.clientX,
        y: event.clientY,
        camera: { ...mapping3dCamera },
      };
      mappingCanvas.classList.add("dragging");
      return;
    }
    if (!mappingViewport) fitMappingView();
    if (!mappingViewport) return;
    event.preventDefault();
    mappingCanvas.setPointerCapture(event.pointerId);
    mappingDrag = {
      pointer: event.pointerId,
      mode: "pan2d",
      x: event.clientX,
      y: event.clientY,
      centerX: mappingViewport.centerX,
      centerY: mappingViewport.centerY,
    };
    mappingCanvas.classList.add("dragging");
  });
  mappingCanvas.addEventListener("pointermove", (event) => {
    if (!mappingDrag || mappingDrag.pointer !== event.pointerId) return;
    event.preventDefault();
    const rect = mappingCanvas.getBoundingClientRect();
    if (!(rect.width > 0) || !(rect.height > 0)) return;
    const dx = event.clientX - mappingDrag.x;
    const dy = event.clientY - mappingDrag.y;
    if (mappingDrag.mode === "orbit") {
      const cam = mappingDrag.camera;
      mapping3dCamera = {
        ...mapping3dCamera,
        yaw: cam.yaw - dx * 0.008,
        pitch: clamp(cam.pitch + dy * 0.006, 0.12, 1.5),
        manual: true,
      };
    } else if (mappingDrag.mode === "pan") {
      if (!mapping3dCamera) return;
      const cam = mappingDrag.camera;
      const focal =
        rect.height / 2 / Math.tan((MAP_3D_FOV_DEG * Math.PI) / 360);
      const worldPerPixel = mapping3dCamera.distance / focal;
      const rightX = -Math.sin(cam.yaw);
      const rightY = Math.cos(cam.yaw);
      const groundX = -Math.cos(cam.yaw);
      const groundY = -Math.sin(cam.yaw);
      mapping3dCamera = {
        ...mapping3dCamera,
        targetX:
          cam.targetX -
          rightX * dx * worldPerPixel +
          groundX * dy * worldPerPixel,
        targetY:
          cam.targetY -
          rightY * dx * worldPerPixel +
          groundY * dy * worldPerPixel,
        manual: true,
      };
    } else {
      if (!mappingViewport) return;
      mappingViewport = {
        ...mappingViewport,
        centerX: mappingDrag.centerX - (dx / rect.width) * mappingViewport.spanX,
        centerY: mappingDrag.centerY + (dy / rect.height) * mappingViewport.spanY,
        manual: true,
      };
    }
    if (snapshot && snapshot.mapping) drawMappingMap(snapshot.mapping);
  });
  const releaseMappingDrag = (event) => {
    if (!mappingDrag || mappingDrag.pointer !== event.pointerId) return;
    mappingDrag = null;
    mappingCanvas.classList.remove("dragging");
  };
  mappingCanvas.addEventListener("pointerup", releaseMappingDrag);
  mappingCanvas.addEventListener("pointercancel", releaseMappingDrag);
  mappingCanvas.addEventListener("lostpointercapture", () => {
    mappingDrag = null;
    mappingCanvas.classList.remove("dragging");
  });
  mappingCanvas.addEventListener("dblclick", () => {
    if (!mappingMap || !mapping3dEnabled) return;
    mapping3dCamera = null;
    if (snapshot && snapshot.mapping) drawMappingMap(snapshot.mapping);
  });
  mappingCanvas.addEventListener(
    "wheel",
    (event) => {
      if (!mappingMap) return;
      if (mapping3dEnabled) {
        event.preventDefault();
        const factor = Math.exp(event.deltaY * 0.0015);
        zoomMapping3d(factor);
        return;
      }
      if (!mappingViewport) return;
      event.preventDefault();
      const factor = Math.exp(event.deltaY * 0.0015);
      zoomMappingAt(factor, event.clientX, event.clientY);
    },
    { passive: false },
  );
  ui.homeCalibrate.addEventListener("click", calibrateHome);
  ui.homeRestore.addEventListener("click", restoreHome);
  ui.imuStart.addEventListener("click", startImuGuide);
  ui.alertDismiss.addEventListener("click", () => {
    alertDismissedKey = stopReasonKey(alertReason());
    storeDismissedAlertKey(alertDismissedKey);
    renderAlert();
  });

  ui.logLive.addEventListener("change", () => {
    logLive = ui.logLive.checked;
    if (logLive) {
      refreshLogs();
      refreshLogHistory();
    }
  });
  ui.logTelemetry.addEventListener("change", () => {
    // Switching the 10 Hz rows changes the cursor space as well, so reload the
    // newest page instead of waiting for the next event.
    startLog();
  });
  ui.logClear.addEventListener("click", () => {
    ui.logList.replaceChildren();
  });

  const canvas = ui.stick;
  canvas.addEventListener("contextmenu", (event) => event.preventDefault());
  canvas.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" && event.button !== 0) return;
    event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    stick.pointer = event.pointerId;
    keys.clear();
    keyboardAt = 0;
    pointToStick(event);
    drawStick();
  });
  canvas.addEventListener("pointermove", (event) => {
    if (stick.pointer !== event.pointerId) return;
    event.preventDefault();
    pointToStick(event);
    drawStick();
  });
  const release = (event) => {
    if (stick.pointer !== event.pointerId) return;
    stick.pointer = null;
    stick.x = 0;
    stick.y = 0;
    drawStick();
  };
  canvas.addEventListener("pointerup", release);
  canvas.addEventListener("pointercancel", release);
  canvas.addEventListener("lostpointercapture", () => {
    stick.pointer = null;
    stick.x = 0;
    stick.y = 0;
    drawStick();
  });

  window.addEventListener("keydown", (event) => {
    if (event.target instanceof HTMLInputElement || event.target instanceof HTMLSelectElement) return;
    if (event.key === "Escape") {
      stop();
      return;
    }
    const key = driveKey(event);
    if (key !== null) {
      event.preventDefault();
      if (event.repeat) return;
      if (!controlActive || navEngaged || stick.pointer !== null) return;
      if (keys.size === 0) keyboardAt = performance.now() - TICK_MS;
      keys.add(key);
      stepKeyboard(performance.now());
    }
  });
  window.addEventListener("keyup", (event) => {
    const key = driveKey(event);
    if (key === null || !keys.delete(key)) return;
    if (keys.size === 0) {
      keyboardAt = 0;
      if (stick.pointer === null && (stick.x !== 0 || stick.y !== 0)) {
        stick.x = 0;
        stick.y = 0;
        drawStick();
      }
    } else {
      stepKeyboard(performance.now());
    }
  });
  window.addEventListener("blur", () => {
    releaseBenchMotor({ forceOff: true });
    resetStick();
  });
  window.addEventListener("resize", redrawCanvases);
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState !== "visible") {
      releaseBenchMotor({ forceOff: true });
      resetStick();
      stopCameraPreview(false);
      maybeAutoActivateCamera();
    } else {
      redrawCanvases();
      refreshCamera();
      refreshTofOverlaySettings(true);
    }
  });

  window.addEventListener("pagehide", () => {
    if (!benchMotorHeld) return;
    benchMotorHeld = false;
    stopBenchMotorTimer();
    setBenchHoldingUi(false);
    fetch("/api/bench/motor/off", {
      method: "POST",
      credentials: "same-origin",
      keepalive: true,
    }).catch(() => {});
  });
  ui.netScan.addEventListener("click", scanNetworks);
  ui.netConnect.addEventListener("click", connectNetwork);
  ui.wifiDiagRefresh.addEventListener("click", refreshWifiDiagnostics);
  ui.wifiDiagRescan.addEventListener("click", rescanWifiDiagnostics);
  ui.wifiDiagMonitor.addEventListener("click", monitorScanWifiDiagnostics);
  ui.swdRefresh.addEventListener("click", refreshSwd);
  ui.rpiShutdown.addEventListener("click", shutdownRpi);
  ui.devicesScan.addEventListener("click", scanDevices);
  ui.devicesGaugeTest.addEventListener("click", testGaugeStability);
  ui.benchMotorHold.addEventListener("pointerdown", startBenchMotorHold);
  ui.benchMotorHold.addEventListener("pointerup", () => releaseBenchMotor());
  ui.benchMotorHold.addEventListener("pointercancel", () => releaseBenchMotor());
  ui.benchMotorHold.addEventListener("lostpointercapture", () => releaseBenchMotor());
  ui.benchMotorHold.addEventListener("keydown", startBenchMotorHold);
  ui.benchMotorHold.addEventListener("keyup", (event) => {
    if (event.key === " " || event.key === "Enter") releaseBenchMotor();
  });
  ui.benchMotorHold.addEventListener("blur", () => releaseBenchMotor());
  ui.benchMotorHold.addEventListener("contextmenu", (event) => event.preventDefault());
  ui.benchMotorOff.addEventListener("click", () => releaseBenchMotor({ forceOff: true }));
  ui.benchTuneApply.addEventListener("click", applyBenchTune);
  ui.benchTuneRestore.addEventListener("click", restoreBenchTune);
  for (const [, input] of benchTuneFields()) {
    input.addEventListener("input", () => {
      benchTuneDirty = true;
    });
  }
  ui.audioRecord.addEventListener("click", recordClip);
  ui.cameraToggle.addEventListener("click", toggleCamera);
  ui.cameraAutoActivate.checked = cameraAutoActivate;
  ui.cameraAutoActivate.addEventListener("change", () => {
    cameraAutoActivate = ui.cameraAutoActivate.checked;
    storeCameraAutoActivate(cameraAutoActivate);
    cameraAutoArmed = true;
    maybeAutoActivateCamera();
  });
  ui.cameraSnapshot.addEventListener("click", takeCameraSnapshot);
  ui.cameraSettingsSnapshot.addEventListener("click", takeCameraSnapshot);
  ui.cameraSettingsRotate.addEventListener("click", flipCameraRotation);
  ui.cameraSettingsEvents.addEventListener("change", toggleCameraEvents);
  ui.cameraSettingsRefresh.addEventListener("click", refreshCameraSnapshots);
  ui.cameraSnapshotList.addEventListener("click", handleCameraSnapshotAction);
  ui.cameraStream.addEventListener("load", () => {
    if (cameraPreviewActive) ui.cameraPlaceholder.classList.add("hidden");
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
  });
  ui.cameraStream.addEventListener("error", () => {
    if (!cameraPreviewActive) return;
    cameraPreviewActive = false;
    ui.cameraStream.removeAttribute("src");
    ui.cameraStream.classList.add("hidden");
    ui.cameraPlaceholder.classList.remove("hidden");
    ui.cameraActionStatus.textContent = "stream disconnected";
    ui.cameraActionStatus.className = "muted small bad-text";
    refreshCamera();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
  });
  syncTofControls();
  setTofOverlayStatus("loading…");
  ui.tofOverlayToggle.addEventListener("change", () => {
    tofOverlayEnabled = ui.tofOverlayToggle.checked;
    syncTofControls();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
    queueTofOverlaySave(0);
  });
  ui.tofFilterToggle.addEventListener("change", () => {
    tofFloorFilter = ui.tofFilterToggle.checked;
    syncTofControls();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
    queueTofOverlaySave(0);
  });
  const setTofFlipped = (value) => {
    tofFlipped = Boolean(value);
    syncTofControls();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
    queueTofOverlaySave(0);
  };
  ui.tofFlipToggle.addEventListener("change", () => {
    setTofFlipped(ui.tofFlipToggle.checked);
  });
  ui.cameraSettingsTofFlip.addEventListener("change", () => {
    setTofFlipped(ui.cameraSettingsTofFlip.checked);
  });
  const updateTofAlignment = () => {
    tofAlignment = normalizeTofAlignment({
      x: ui.tofCalX.value,
      y: ui.tofCalY.value,
      scaleX: ui.tofCalScaleX.value,
      scaleY: ui.tofCalScaleY.value,
    });
    syncTofAlignmentControls();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
    queueTofOverlaySave(300);
  };
  for (const input of [
    ui.tofCalX,
    ui.tofCalY,
    ui.tofCalScaleX,
    ui.tofCalScaleY,
  ]) {
    input.addEventListener("input", updateTofAlignment);
  }
  ui.tofCalReset.addEventListener("click", () => {
    tofAlignment = { ...DEFAULT_TOF_ALIGNMENT };
    syncTofControls();
    drawTofGrid(lastTofFrame.tof, lastTofFrame.fresh);
    queueTofOverlaySave(0);
  });
  ui.audioGain.addEventListener("input", () => {
    audioTuningDirty = true;
    updateAudioTuningOutputs();
  });
  ui.audioVad.addEventListener("input", () => {
    audioTuningDirty = true;
    updateAudioTuningOutputs();
  });
  ui.audioTuningSave.addEventListener("click", () => saveAudioTuning(false));
  ui.audioTuningReset.addEventListener("click", () => saveAudioTuning(true));
  registerAudioVolume(
    ui.audioVolume,
    ui.audioVolumeValue,
    ui.audioVolumeStatus,
    "volume",
    "/api/audio/volume",
  );
  registerAudioVolume(
    ui.audioSpeechVolume,
    ui.audioSpeechVolumeValue,
    ui.audioSpeechVolumeStatus,
    "speechVolume",
    "/api/audio/speech-volume",
  );
  ui.audioRadioUrl.addEventListener("input", () => {
    audioRadioUrlDirty = true;
  });
  ui.audioRadioPlay.addEventListener("click", () => playRadio());
  ui.audioRadioStop.addEventListener("click", stopPlayback);
  ui.audioPhraseAdd.addEventListener("click", addSpeechPhrase);
  ui.audioPhraseInput.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      addSpeechPhrase();
    }
  });
  ui.audioPhraseList.addEventListener("click", handlePhraseAction);
  ui.clipList.addEventListener("click", handleClipAction);
  ui.clipList.addEventListener("keydown", (event) => {
    if (event.key !== "Enter" || !event.target.matches("input.clip-name")) return;
    event.preventDefault();
    const row = event.target.closest(".clip-row");
    const button = row && row.querySelector('button[data-action="rename"]');
    if (row && button) renameClip(row, button, row.dataset.name);
  });
  ui.mappingToggle.addEventListener("click", toggleMapping);
  ui.motionRecToggle.addEventListener("click", toggleMotionRecording);
  ui.motionRecAutoActivate.addEventListener("change", toggleMotionAutoActivate);
  ui.gaugePolling.addEventListener("change", toggleGaugePolling);
  ui.noiseToggle.addEventListener("click", toggleNoise);
  ui.noiseLive.addEventListener("click", unpinNoiseLog);
  ui.noiseList.addEventListener("click", handleNoiseLogAction);
  ui.noiseList.addEventListener("keydown", (event) => {
    if (event.key !== "Enter" || !event.target.matches("input.clip-name")) return;
    event.preventDefault();
    const row = event.target.closest(".clip-row");
    const button = row && row.querySelector('button[data-action="rename"]');
    if (row && button) renameNoiseLog(row, button, row.dataset.name);
  });
  ui.noiseChartScroll.addEventListener("scroll", () => {
    const scroll = ui.noiseChartScroll;
    noiseChartFollow =
      scroll.scrollLeft + scroll.clientWidth >= scroll.scrollWidth - 8;
  });
  ui.noiseChart.addEventListener("click", (event) => {
    const hit = noiseChartEvents.find(
      (entry) => Math.abs(entry.x - event.offsetX) <= 6,
    );
    if (hit) {
      window.open(
        `/api/audio/noise/${encodeURIComponent(hit.name)}`,
        "_blank",
        "noopener",
      );
    }
  });
  ui.gaugeChartScroll.addEventListener("scroll", () => {
    const scroll = ui.gaugeChartScroll;
    gaugeChartFollow =
      scroll.scrollLeft + scroll.clientWidth >= scroll.scrollWidth - 8;
  });
  ui.gaugeRange.addEventListener("change", () => {
    if (ui.gaugeRange.value === "custom") {
      openGaugeCustomRange();
      return;
    }
    ui.gaugeRangeCustom.classList.add("hidden");
    gaugeHistoryFromMs = null;
    gaugeHistoryToMs = null;
    gaugeChartFollow = true;
    refreshGaugeHistory();
  });
  ui.gaugeRangeApply.addEventListener("click", () => {
    const from = new Date(ui.gaugeRangeFrom.value).getTime();
    const to = new Date(ui.gaugeRangeTo.value).getTime();
    if (!Number.isFinite(from) || !Number.isFinite(to)) {
      ui.gaugeHistoryNote.textContent = "Choose both a start and an end time.";
      ui.gaugeHistoryNote.className = "muted small bad-text";
      return;
    }
    if (from >= to) {
      ui.gaugeHistoryNote.textContent = "Start must be before end.";
      ui.gaugeHistoryNote.className = "muted small bad-text";
      return;
    }
    gaugeHistoryFromMs = from;
    gaugeHistoryToMs = to;
    gaugeChartFollow = true;
    refreshGaugeHistory();
  });
  ui.logChartScroll.addEventListener("scroll", () => {
    const scroll = ui.logChartScroll;
    logChartFollow =
      scroll.scrollLeft + scroll.clientWidth >= scroll.scrollWidth - 8;
  });
  ui.logRange.addEventListener("change", () => {
    if (ui.logRange.value === "custom") {
      openLogCustomRange();
      return;
    }
    ui.logRangeCustom.classList.add("hidden");
    logHistoryFromMs = null;
    logHistoryToMs = null;
    logChartFollow = true;
    refreshLogHistory();
  });
  ui.logRangeApply.addEventListener("click", () => {
    const from = new Date(ui.logRangeFrom.value).getTime();
    const to = new Date(ui.logRangeTo.value).getTime();
    if (!Number.isFinite(from) || !Number.isFinite(to)) {
      ui.logHistoryNote.textContent = "Choose both a start and an end time.";
      ui.logHistoryNote.className = "muted small bad-text";
      return;
    }
    if (from >= to) {
      ui.logHistoryNote.textContent = "Start must be before end.";
      ui.logHistoryNote.className = "muted small bad-text";
      return;
    }
    logHistoryFromMs = from;
    logHistoryToMs = to;
    logChartFollow = true;
    refreshLogHistory();
  });
  window.addEventListener("resize", () => {
    if (noiseChartData) drawNoiseChart(noiseChartData);
    if (gaugeHistoryData) drawGaugeChart(gaugeHistoryData);
    if (logHistoryData) drawMissionChart(logHistoryData);
  });
  ui.profiles.addEventListener("click", handleProfileAction);
  ui.settings.addEventListener("click", () => {
    location.hash = settingsVisible() ? "" : "#settings";
  });
  window.addEventListener("hashchange", route);
  ui.netList.addEventListener("change", () => {
    if (ui.netList.value) ui.netSsid.value = ui.netList.value;
  });
}

// ----------------------------------------------------------------- debug link

async function refreshSwd() {
  if (!loggedIn || swdInFlight) return;
  swdInFlight = true;
  ui.swdRefresh.disabled = true;
  ui.swdStatus.textContent = "checking…";
  ui.swdStatus.className = "muted small";
  try {
    renderSwd(await api("/api/swd"));
  } catch (error) {
    if (error.message !== "unauthorized") {
      setSwdBadge("error");
      ui.swdSummary.textContent = "debug link unavailable";
      ui.swdTargets.replaceChildren();
      ui.swdCore.textContent = "";
      ui.swdStatus.textContent = error.message;
      ui.swdStatus.className = "muted small bad-text";
    }
  } finally {
    swdInFlight = false;
    ui.swdRefresh.disabled = false;
  }
}

function renderSwd(data) {
  const link = [data.device, data.clockKhz != null ? `${data.clockKhz} kHz` : ""]
    .filter(Boolean)
    .join(" · ");
  if (!data.available) {
    setSwdBadge("error");
    ui.swdSummary.textContent = link;
    ui.swdTargets.replaceChildren();
    ui.swdCore.textContent = "";
    ui.swdCore.className = "muted small";
    ui.swdFlash.textContent = "";
    ui.swdFlash.className = "muted small";
    ui.swdStatus.textContent = data.error || "no SWD response";
    ui.swdStatus.className = "muted small bad-text";
    return;
  }

  setSwdBadge("ok");
  const identity = [data.dpVersion, data.dpidr ? `DPIDR ${data.dpidr}` : ""]
    .filter(Boolean)
    .join(" · ");
  ui.swdSummary.textContent = [link, identity].filter(Boolean).join(" · ");

  const fragment = document.createDocumentFragment();
  for (const target of data.targets || []) {
    const row = document.createElement("div");
    row.className = "swd-target";
    const name = document.createElement("b");
    name.textContent = target.name;
    const limits = [];
    if (target.breakpoints != null) limits.push(`${target.breakpoints} bp`);
    if (target.watchpoints != null) limits.push(`${target.watchpoints} wp`);
    const detail = document.createElement("span");
    detail.className = "swd-detail";
    detail.textContent = [`${target.processor} ${target.revision}`, limits.join(" / ")]
      .filter(Boolean)
      .join(" · ");
    row.append(name, detail);
    fragment.append(row);
  }
  ui.swdTargets.replaceChildren(fragment);

  const core = [
    data.haltReason
      ? `core ${data.coreState || "unknown"} (${data.haltReason})`
      : `core ${data.coreState || "unknown"}`,
  ];
  if (data.uptimeMs != null) core.push(`up ${formatUptime(data.uptimeMs)}`);
  if (data.resetCause) core.push(`last reset ${data.resetCause}`);
  ui.swdCore.textContent = core.join(" · ");
  ui.swdCore.className =
    "muted small" + (data.resetCause && data.resetCause !== "power-on" ? " warn-text" : "");

  if (data.imageValid != null) {
    const flash = [data.imageValid ? "flash image valid" : "flash image not bootable"];
    if (data.stackPointer) flash.push(`SP ${data.stackPointer}`);
    if (data.resetVector) flash.push(`reset ${data.resetVector}`);
    ui.swdFlash.textContent = flash.join(" · ");
    ui.swdFlash.className =
      "muted small" + (data.imageValid === false ? " bad-text" : "");
  } else {
    ui.swdFlash.textContent = "";
    ui.swdFlash.className = "muted small";
  }
  ui.swdStatus.textContent = `checked ${new Date().toLocaleTimeString()}`;
}

function formatUptime(ms) {
  const seconds = Math.floor(ms / 1000);
  if (seconds < 60) return `${seconds} s`;
  const minutes = Math.floor(seconds / 60);
  if (minutes < 60) return `${minutes} m`;
  const hours = Math.floor(minutes / 60);
  if (hours < 48) return `${hours} h ${minutes % 60} m`;
  return `${Math.floor(hours / 24)} d ${hours % 24} h`;
}

function setSwdBadge(state) {
  ui.swdState.textContent = state === "ok" ? "ok" : state === "error" ? "error" : "--";
  ui.swdState.className =
    "badge" + (state === "ok" ? " on" : state === "error" ? " bad" : "");
}

// ------------------------------------------------------------------ gauge

async function refreshGauge() {
  if (!loggedIn || gaugeInFlight) return;
  gaugeInFlight = true;
  try {
    renderGauge(await api("/api/gauge"));
  } catch (error) {
    if (error.message !== "unauthorized") {
      setGaugeBadge("error");
      ui.gaugeSummary.textContent = "battery gauge unavailable";
      clearGaugeReadings();
      stm32PackFallback = true;
      renderStm32PackReadout();
      ui.gaugeError.textContent = error.message;
      ui.gaugeError.className = "muted small bad-text";
    }
  } finally {
    gaugeInFlight = false;
  }
  if (loggedIn && settingsVisible() && Date.now() - gaugeHistoryAt >= 5000) {
    refreshGaugeHistory();
  }
}

// The header readout mirrors the gauge snapshot on every view; the Settings
// controls keep their own formatting and the chart is still fetched only there.
const HIGH_CURRENT_MA = 10000;

function formatPackCurrent(ma) {
  if (Math.abs(ma) >= HIGH_CURRENT_MA) {
    const amps = ma / 1000;
    return [`${amps > 0 ? "+" : ""}${amps.toFixed(1)}`, "A"];
  }
  const milliamps = Math.round(ma);
  return [`${milliamps > 0 ? "+" : ""}${milliamps}`, "mA"];
}

function renderPackReadout(readings) {
  const voltage = readings.voltageMv / 1000;
  const [currentText, currentUnit] = formatPackCurrent(readings.currentMa);
  ui.packVoltage.textContent = voltage.toFixed(2);
  ui.packVoltage.className = snapshot ? batteryClass(voltage, snapshot.limits) : "";
  ui.packVoltage.title = "Pack voltage";
  ui.packCurrent.textContent = currentText;
  ui.packCurrentUnit.textContent = currentUnit;
  ui.packCurrent.title = "Pack current; positive is charging";
  setPackReadoutTitle("Pack voltage and current from the BQ34Z100-G1 gauge; the voltage warn and stop limits come from robot.toml");
}

function clearPackReadout() {
  ui.packVoltage.textContent = "--";
  ui.packVoltage.className = "";
  ui.packVoltage.title = "Pack voltage";
  ui.packCurrent.textContent = "--";
  ui.packCurrentUnit.textContent = "mA";
  ui.packCurrent.title = "Pack current; positive is charging";
  setPackReadoutTitle("Pack voltage and current from the BQ34Z100-G1 gauge; the voltage warn and stop limits come from robot.toml");
}

// TEMP(stm32-pack-header): header-only fallback while the BQ34Z100-G1 is not
// fitted. Voltage comes from the STM32 mainboard feedback in TELEMETRY; current
// stays unavailable. Remove this function with the call sites and the flag.
function setPackReadoutTitle(text) {
  const pack = ui.packVoltage.closest(".pack");
  if (pack) pack.title = text;
}

function renderStm32PackReadout() {
  if (!snapshot) {
    clearPackReadout();
    return;
  }
  const telemetry = snapshot.telemetry;
  if (
    !telemetry ||
    telemetryAge(telemetry) > snapshot.limits.telemetryTimeoutMs ||
    telemetry.batteryV <= 0
  ) {
    clearPackReadout();
    return;
  }
  const voltage = telemetry.batteryV;
  ui.packVoltage.textContent = voltage.toFixed(2);
  ui.packVoltage.className = batteryClass(voltage, snapshot.limits);
  ui.packVoltage.title = "Pack voltage from the STM32 mainboard feedback (BQ34Z100-G1 unavailable)";
  ui.packCurrent.textContent = "--";
  ui.packCurrentUnit.textContent = "mA";
  ui.packCurrent.title = "Pack current needs the BQ34Z100-G1 gauge";
  setPackReadoutTitle("Pack voltage from the STM32 mainboard feedback (BQ34Z100-G1 unavailable)");
}

function renderGaugePolling(data) {
  if (gaugePollingBusy) return;
  if (typeof data.configured === "boolean") {
    gaugePollingConfigured = data.configured;
  }
  if (typeof data.polling === "boolean") {
    ui.gaugePolling.checked = data.polling;
  }
  ui.gaugePolling.disabled = !loggedIn || !gaugePollingConfigured;
  ui.gaugePolling.title = gaugePollingConfigured
    ? "Poll the BQ34Z100-G1 over I2C from the background sampler and this page. Uncheck to stop I2C traffic while keeping stored history; the header falls back to the STM32 pack voltage."
    : "Battery gauge is disabled in mission.toml [gauge].";
}

async function toggleGaugePolling() {
  if (!loggedIn || gaugePollingBusy) return;
  const enabled = ui.gaugePolling.checked;
  gaugePollingBusy = true;
  ui.gaugePolling.disabled = true;
  try {
    const data = await api("/api/ui/gauge-polling", {
      method: "POST",
      body: JSON.stringify({ enabled }),
    });
    ui.gaugePolling.checked = Boolean(data.enabled);
    gaugePollingConfigured = data.configured !== false;
  } catch (error) {
    if (error.message === "unauthorized") return;
    ui.gaugePolling.checked = !enabled;
    ui.gaugeError.textContent = error.message;
    ui.gaugeError.className = "muted small bad-text";
  } finally {
    gaugePollingBusy = false;
    ui.gaugePolling.disabled = !loggedIn || !gaugePollingConfigured;
    if (loggedIn) refreshGauge();
  }
}

function renderGauge(data) {
  const address = `0x${Number(data.address).toString(16).padStart(2, "0")}`;
  renderGaugePolling(data);
  ui.gaugeSummary.textContent = [data.device, address].filter(Boolean).join(" · ");
  if (data.polling === false) {
    setGaugeBadge("off");
    clearGaugeReadings();
    stm32PackFallback = true;
    renderStm32PackReadout();
    ui.gaugeError.textContent = data.error || "gauge polling disabled";
    ui.gaugeError.className = "muted small";
    return;
  }
  if (!data.available || !data.readings) {
    setGaugeBadge("error");
    clearGaugeReadings();
    stm32PackFallback = true;
    renderStm32PackReadout();
    ui.gaugeError.textContent = data.error || "no gauge response";
    ui.gaugeError.className = "muted small bad-text";
    return;
  }

  const readings = data.readings;
  stm32PackFallback = false;
  setGaugeBadge("ok", `${readings.stateOfChargePercent} %`);
  renderPackReadout(readings);
  const signed = (value) => `${value > 0 ? "+" : ""}${value} mA`;
  ui.gaugeVoltage.textContent = `${(readings.voltageMv / 1000).toFixed(2)} V (${readings.voltageMv} mV)`;
  ui.gaugeCurrent.textContent = signed(readings.currentMa);
  ui.gaugeAverageCurrent.textContent = signed(readings.averageCurrentMa);
  const powerW = (readings.voltageMv / 1000) * (readings.currentMa / 1000);
  const flow =
    readings.currentMa > 0 ? "charging" : readings.currentMa < 0 ? "discharging" : "idle";
  ui.gaugePower.textContent =
    flow === "idle" ? "idle" : `${flow} · ${formatPower(Math.abs(powerW))}`;
  ui.gaugeSoc.textContent = `${readings.stateOfChargePercent} %`;
  ui.gaugeRemaining.textContent = `${readings.remainingCapacityMah} mAh`;
  ui.gaugeFullCapacity.textContent = `${readings.fullChargeCapacityMah} mAh`;
  ui.gaugeTemperature.textContent = `${Number(readings.temperatureC).toFixed(1)} °C`;
  const flags = `0x${Number(readings.flags).toString(16).padStart(4, "0")}`;
  ui.gaugeFlags.textContent = readings.flagsSet && readings.flagsSet.length
    ? `${flags} · ${readings.flagsSet.join(", ")}`
    : flags;
  ui.gaugeError.textContent = "";
  ui.gaugeError.className = "muted small";
}

function clearGaugeReadings() {
  for (const element of [
    ui.gaugeVoltage,
    ui.gaugeCurrent,
    ui.gaugeAverageCurrent,
    ui.gaugePower,
    ui.gaugeSoc,
    ui.gaugeRemaining,
    ui.gaugeFullCapacity,
    ui.gaugeTemperature,
    ui.gaugeFlags,
  ]) {
    element.textContent = "--";
  }
}

function setGaugeBadge(state, label) {
  ui.gaugeState.textContent =
    label || (state === "ok" ? "ok" : state === "error" ? "error" : "--");
  ui.gaugeState.className =
    "badge" + (state === "ok" ? " on" : state === "error" ? " bad" : "");
}

function localDateTimeValue(ms) {
  const date = new Date(ms);
  const pad = (value) => String(value).padStart(2, "0");
  return `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())}T${pad(date.getHours())}:${pad(date.getMinutes())}`;
}

function gaugeHistoryQuery() {
  const mode = ui.gaugeRange.value;
  if (mode === "custom") {
    if (gaugeHistoryFromMs == null || gaugeHistoryToMs == null) return null;
    return `?from=${gaugeHistoryFromMs}&to=${gaugeHistoryToMs}`;
  }
  if (mode === "all") return "";
  const minutes = Number(mode);
  if (!Number.isFinite(minutes) || minutes <= 0) return "";
  return `?from=${Date.now() - Math.round(minutes * 60_000)}`;
}

function openGaugeCustomRange() {
  const points = (gaugeHistoryData && gaugeHistoryData.points) || [];
  const endMs = points.length ? points[points.length - 1].ms : Date.now();
  const startMs = points.length ? points[0].ms : endMs - 3_600_000;
  ui.gaugeRangeFrom.value = localDateTimeValue(startMs);
  ui.gaugeRangeTo.value = localDateTimeValue(endMs);
  ui.gaugeRangeCustom.classList.remove("hidden");
}

async function refreshGaugeHistory() {
  if (!loggedIn) return;
  const query = gaugeHistoryQuery();
  if (query == null) return;
  if (gaugeHistoryInFlight) {
    gaugeHistoryPending = true;
    return;
  }
  gaugeHistoryInFlight = true;
  gaugeHistoryPending = false;
  gaugeHistoryAt = Date.now();
  try {
    const data = await api(`/api/gauge/history${query}`);
    gaugeHistoryData = data;
    drawGaugeChart(data);
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.gaugeHistoryStatus.textContent = "error";
      ui.gaugeHistoryStatus.className = "muted small bad-text";
      ui.gaugeHistoryNote.textContent = error.message;
      ui.gaugeHistoryNote.className = "muted small bad-text";
    }
  } finally {
    gaugeHistoryInFlight = false;
    if (gaugeHistoryPending) {
      gaugeHistoryPending = false;
      refreshGaugeHistory();
    }
  }
}

// Voltage and current keep separate scales and separate panels: one shared
// plot made a 12 V line and a near-zero amp line overlap. Both panels live in
// the same horizontal scroller so their time axes stay aligned, using the
// same fixed scale and follow-latest behavior as the noise log chart.
const GAUGE_CHART = {
  left: 10,
  right: 12,
  pxPerHour: 240,
  maxWidth: 4800,
  voltage: { height: 100, top: 20, plot: 70 },
  current: { height: 122, top: 20, plot: 74 },
};

function gaugePanelCanvas(canvas, width, height) {
  const dpr = window.devicePixelRatio || 1;
  canvas.style.width = `${Math.ceil(width)}px`;
  canvas.style.height = `${height}px`;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.font = "10px ui-monospace, monospace";
  return ctx;
}

function gaugeSeriesRange(values, minimumPad) {
  const min = Math.min(...values);
  const max = Math.max(...values);
  const pad = Math.max(minimumPad, (max - min) * 0.1);
  return { lo: min - pad, hi: max + pad };
}

function renderGaugeAxis(panel, layout, range, format) {
  if (!panel) return;
  panel.style.height = `${layout.height}px`;
  if (!range) {
    panel.replaceChildren();
    return;
  }
  panel.replaceChildren(
    ...[0, 0.5, 1].map((fraction) => {
      const label = document.createElement("span");
      label.textContent = format(range.hi - (range.hi - range.lo) * fraction);
      label.style.top = `${layout.top + layout.plot * fraction}px`;
      return label;
    }),
  );
}

function drawGaugePanel(canvas, points, values, range, layout, options) {
  const { left, right } = GAUGE_CHART;
  const { width, span, start, end, plotWidth } = options;
  const { height, top, plot } = layout;
  const ctx = gaugePanelCanvas(canvas, width, height);
  const x = (ms) => left + ((ms - start) / span) * plotWidth;
  const y = (value) =>
    top + plot * (1 - (value - range.lo) / (range.hi - range.lo));

  ctx.textBaseline = "middle";
  ctx.textAlign = "left";
  ctx.fillStyle = options.color;
  ctx.fillText(options.title, left, 9);

  ctx.strokeStyle = "rgba(35,48,64,0.65)";
  ctx.lineWidth = 1;
  for (const fraction of [0, 0.5, 1]) {
    const py = Math.round(top + plot * fraction) + 0.5;
    ctx.beginPath();
    ctx.moveTo(left, py);
    ctx.lineTo(width - right, py);
    ctx.stroke();
  }

  const steps = [
    15_000,
    30_000,
    60_000,
    2 * 60_000,
    5 * 60_000,
    10 * 60_000,
    15 * 60_000,
    30 * 60_000,
    3_600_000,
    2 * 3_600_000,
    6 * 3_600_000,
    12 * 3_600_000,
    24 * 3_600_000,
    48 * 3_600_000,
    7 * 24 * 3_600_000,
  ];
  const pxPerMs = plotWidth / span;
  const step =
    steps.find((candidate) => candidate * pxPerMs >= 64) || steps[steps.length - 1];
  ctx.strokeStyle = "rgba(35,48,64,0.45)";
  let lastLabel = "";
  for (let ms = Math.ceil(start / step) * step; ms <= end; ms += step) {
    const tx = Math.round(x(ms)) + 0.5;
    ctx.beginPath();
    ctx.moveTo(tx, top);
    ctx.lineTo(tx, top + plot);
    ctx.stroke();
    if (!options.showTime) continue;
    const label = options.clock(ms);
    // A sub-minute step repeats the same HH:MM text; one label per minute
    // stays readable while the grid keeps its finer spacing.
    if (label === lastLabel) continue;
    lastLabel = label;
    const labelWidth = ctx.measureText(label).width;
    const lx = tx + 3 + labelWidth > width - 3 ? tx - labelWidth - 3 : tx + 3;
    ctx.fillStyle = "#8b9bab";
    ctx.fillText(label, lx, top + plot + 14);
  }

  ctx.beginPath();
  values.forEach((value, index) => {
    const px = x(points[index].ms);
    const py = y(value);
    if (index === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  });
  ctx.strokeStyle = options.color;
  ctx.lineWidth = 1.8;
  ctx.stroke();
  if (values.length === 1) {
    ctx.fillStyle = options.color;
    ctx.beginPath();
    ctx.arc(x(points[0].ms), y(values[0]), 2.5, 0, Math.PI * 2);
    ctx.fill();
  }
}

function drawGaugeChart(data) {
  const scroll = ui.gaugeChartScroll;
  const points = (data && data.points) || [];
  const { left, right } = GAUGE_CHART;
  const container = Math.max(scroll.clientWidth || 0, 240);
  let width = container;
  let span = 60_000;
  if (points.length > 1) {
    span = Math.max(points[points.length - 1].ms - points[0].ms, 60_000);
    width = Math.min(
      GAUGE_CHART.maxWidth,
      Math.max(
        container,
        (span / 3_600_000) * GAUGE_CHART.pxPerHour + left + right,
      ),
    );
  }
  const plotWidth = Math.max(width - left - right, 1);
  const start = points.length ? points[0].ms : 0;
  const end = points.length ? points[points.length - 1].ms : start;
  const clock = (ms) => missionClock(ms, span);

  if (!points.length) {
    ui.gaugeCharged.textContent = "--";
    ui.gaugeDischarged.textContent = "--";
    const emptyNote =
      ui.gaugeRange.value === "all"
        ? "No history yet."
        : "No samples in this period.";
    const panels = [
      [ui.gaugeVoltageChart, ui.gaugeVoltageYAxis, GAUGE_CHART.voltage, "voltage", true],
      [ui.gaugeCurrentChart, ui.gaugeCurrentYAxis, GAUGE_CHART.current, "current", false],
    ];
    for (const [canvas, axis, layout, title, emptyText] of panels) {
      renderGaugeAxis(axis, layout, null, null);
      const ctx = gaugePanelCanvas(canvas, width, layout.height);
      ctx.strokeStyle = "rgba(35,48,64,0.55)";
      ctx.lineWidth = 1;
      for (const fraction of [0, 0.5, 1]) {
        const py = Math.round(layout.top + layout.plot * fraction) + 0.5;
        ctx.beginPath();
        ctx.moveTo(left, py);
        ctx.lineTo(width - right, py);
        ctx.stroke();
      }
      ctx.fillStyle = "#8b9bab";
      ctx.textBaseline = "middle";
      ctx.fillText(title, left, 9);
      if (emptyText) {
        ctx.fillText(emptyNote, left + 6, layout.top + layout.plot / 2);
      }
    }
    ui.gaugeHistoryStatus.textContent = "0 samples";
    ui.gaugeHistoryStatus.className = "muted small";
    ui.gaugeHistoryNote.textContent = emptyNote;
    ui.gaugeHistoryNote.className = "muted small";
    scroll.scrollLeft = 0;
    return;
  }

  const voltages = points.map((point) => Number(point.voltageMv) || 0);
  const currents = points.map((point) => Number(point.currentMa) || 0);
  const voltageRange = gaugeSeriesRange(voltages, 200);
  const currentRange = gaugeSeriesRange(currents, 100);
  const voltageFormat = (mv) => `${(mv / 1000).toFixed(2)}V`;
  const currentFormat = (ma) => `${ma >= 0 ? "+" : ""}${Math.round(ma)} mA`;
  const shared = { width, span, start, end, plotWidth, clock };

  renderGaugeAxis(ui.gaugeVoltageYAxis, GAUGE_CHART.voltage, voltageRange, voltageFormat);
  renderGaugeAxis(ui.gaugeCurrentYAxis, GAUGE_CHART.current, currentRange, currentFormat);

  drawGaugePanel(
    ui.gaugeVoltageChart,
    points,
    voltages,
    voltageRange,
    GAUGE_CHART.voltage,
    {
      ...shared,
      title: "voltage",
      color: "#35d07f",
    },
  );
  drawGaugePanel(
    ui.gaugeCurrentChart,
    points,
    currents,
    currentRange,
    GAUGE_CHART.current,
    {
      ...shared,
      title: "current (mA)",
      color: "#ffb020",
      showTime: true,
    },
  );

  if (gaugeChartFollow) scroll.scrollLeft = scroll.scrollWidth;
  const bucket = Math.max(1, Math.round(Number(data.bucketSeconds) || 0));
  const samples = Number(data.samples) || points.length;
  ui.gaugeCharged.textContent = `${formatMah(data.chargedMah)} · ${formatWh(data.chargedWh)}`;
  ui.gaugeDischarged.textContent =
    `${formatMah(data.dischargedMah)} · ${formatWh(data.dischargedWh)}`;
  ui.gaugeHistoryStatus.textContent = `${samples} sample${samples === 1 ? "" : "s"}`;
  ui.gaugeHistoryStatus.className = "muted small";
  const gapCount = Number(data.gapCount) || 0;
  const reconciledGaps = Number(data.reconciledGaps) || 0;
  let gapNote = "";
  if (gapCount > 0) {
    const skipped = Math.max(0, gapCount - reconciledGaps);
    const parts = [];
    if (reconciledGaps > 0) parts.push(`${reconciledGaps} reconciled from remaining capacity`);
    if (skipped > 0) parts.push(`${skipped} skipped`);
    gapNote = ` · ${gapCount} gap${gapCount === 1 ? "" : "s"} (${parts.join(", ")})`;
  }
  ui.gaugeHistoryNote.textContent =
    `${points.length} point${points.length === 1 ? "" : "s"} · ${formatDuration(bucket)} each · ` +
    `${clock(start)}–${clock(end)} · separate voltage and current panels${gapNote}`;
  ui.gaugeHistoryNote.className = "muted small";
}

// ----------------------------------------------------------------- camera

function updateCameraSnapshotLink() {
  if (!cameraLastSnapshot) {
    ui.cameraLastSnapshot.classList.add("hidden");
    return;
  }
  ui.cameraLastSnapshot.href = `/api/camera/snapshots/${encodeURIComponent(cameraLastSnapshot)}`;
  ui.cameraLastSnapshot.textContent = `Last snapshot ${cameraLastSnapshot}`;
  ui.cameraLastSnapshot.classList.remove("hidden");
}

function formatAdvisory(advisory) {
  if (!advisory) return "idle";
  const state = String(advisory.state || "idle").replace(/_/g, " ");
  const parts = [state];
  if (advisory.brightness != null) {
    parts.push(`luma ${Number(advisory.brightness).toFixed(0)}`);
  }
  if (advisory.motion != null) {
    parts.push(`delta ${Number(advisory.motion).toFixed(1)}`);
  }
  if (advisory.advisoryOnly) parts.push("advisory only");
  return parts.join(" · ");
}

function startCameraPreview() {
  cameraPreviewActive = true;
  ui.cameraStream.src = `/api/camera/stream.mjpg?t=${Date.now()}`;
  ui.cameraStream.classList.remove("hidden");
  ui.cameraPlaceholder.classList.add("hidden");
}

function stopCameraPreview(deactivate) {
  const wasActive = cameraPreviewActive;
  cameraPreviewActive = false;
  ui.cameraStream.removeAttribute("src");
  ui.cameraStream.classList.add("hidden");
  ui.cameraPlaceholder.classList.remove("hidden");
  const backendActive = Boolean(cameraData && cameraData.activated);
  if (deactivate && (wasActive || backendActive)) {
    if (cameraData) cameraData.activated = false;
    fetch("/api/camera/stop", {
      method: "POST",
      credentials: "same-origin",
      keepalive: true,
    }).catch(() => {});
  }
}

async function refreshCamera() {
  if (!loggedIn || cameraPollInFlight) return;
  cameraPollInFlight = true;
  try {
    renderCamera(await api("/api/camera"));
  } catch (error) {
    if (error.message !== "unauthorized") {
      stopCameraPreview(false);
      ui.cameraState.textContent = "error";
      ui.cameraState.className = "badge bad";
      ui.cameraSettingsState.textContent = "error";
      ui.cameraSettingsState.className = "badge bad";
      ui.cameraError.textContent = error.message;
      ui.cameraError.className = "muted small bad-text";
      ui.cameraSettingsError.textContent = error.message;
      ui.cameraSettingsError.className = "muted small bad-text";
    }
  } finally {
    cameraPollInFlight = false;
  }
}

function renderCamera(data) {
  cameraData = data;
  const enabled = Boolean(data.enabled);
  const state = data.state || "disabled";
  const label = state === "streaming" ? "streaming" : state;
  const badgeClass =
    "badge" +
    (state === "streaming" ? " on" : state === "error" || state === "disabled" ? " bad" : "");
  ui.cameraState.textContent = label;
  ui.cameraState.className = badgeClass;
  ui.cameraSettingsState.textContent = label;
  ui.cameraSettingsState.className = badgeClass;

  if (!enabled) {
    ui.cameraSummary.textContent = "disabled in mission.toml [camera]";
    ui.cameraPlaceholder.textContent = "Camera is disabled in mission.toml [camera].";
    ui.cameraSettingsSummary.textContent = "disabled in mission.toml [camera]";
  } else if (state === "streaming") {
    ui.cameraSummary.textContent =
      `device ${data.device} · ${data.width}×${data.height} @ ${data.fps} fps · ` +
      `${data.viewers} viewer${data.viewers === 1 ? "" : "s"} · ${data.frames} frames`;
    ui.cameraPlaceholder.textContent = "Waiting for the first frame…";
    ui.cameraSettingsSummary.textContent =
      `device ${data.device} · ${data.width}×${data.height} @ ${data.fps} fps · ` +
      `${data.viewers} viewer${data.viewers === 1 ? "" : "s"} · ${data.frames} frames`;
  } else if (state === "error") {
    ui.cameraSummary.textContent = "capture process stopped with an error";
    ui.cameraPlaceholder.textContent = "Camera error. Check the message below or reactivate.";
    ui.cameraSettingsSummary.textContent = "capture process stopped with an error";
  } else {
    ui.cameraSummary.textContent =
      `device ${data.device} · ${data.width}×${data.height} @ ${data.fps} fps · idle, nothing running`;
    ui.cameraPlaceholder.textContent = cameraPreviewActive
      ? "Waiting for the stream…"
      : "Camera inactive. Activate it to start the live stream.";
    ui.cameraSettingsSummary.textContent =
      `device ${data.device} · ${data.width}×${data.height} @ ${data.fps} fps · idle, nothing running`;
  }

  // A reload or brief tab switch detaches the old viewer without posting stop;
  // reattach as soon as the still-active backend reports a live stream.
  if (
    !cameraPreviewActive &&
    !settingsVisible() &&
    document.visibilityState === "visible" &&
    enabled &&
    data.activated &&
    state === "streaming"
  ) {
    startCameraPreview();
  }
  if (cameraPreviewActive && (!enabled || state === "idle" || state === "error")) {
    stopCameraPreview(false);
  }
  if (cameraPreviewActive && state === "streaming") {
    ui.cameraPlaceholder.classList.add("hidden");
  }

  const rotation = Number(data.rotation) === 180 ? 180 : 0;
  ui.cameraRotation.textContent = enabled ? `${rotation}°` : "--";
  ui.cameraSettingsRotation.textContent = enabled ? `${rotation}°` : "--";
  ui.cameraToggle.disabled = !enabled || cameraBusy;
  ui.cameraToggle.textContent = cameraPreviewActive ? "Stop camera" : "Activate camera";
  ui.cameraSnapshot.disabled = !enabled || cameraSnapshotBusy;
  ui.cameraSettingsSnapshot.disabled = !enabled || cameraSnapshotBusy;
  ui.cameraSettingsRotate.disabled = !enabled || cameraRotationBusy;
  ui.cameraSettingsEvents.disabled = !enabled || cameraEventsBusy;
  ui.cameraSettingsEvents.checked = Boolean(data.eventSnapshots);
  ui.cameraSettingsRefresh.disabled = !enabled || Boolean(cameraSnapshotsInFlight);
  ui.cameraAdvisory.textContent = formatAdvisory(data.advisory);
  ui.cameraAdvisory.title = "Advisory only: never feeds control or safety";
  ui.cameraSettingsAdvisory.textContent = formatAdvisory(data.advisory);
  const live = [];
  if (data.frames) live.push(`${data.frames} frames`);
  if (data.lastFrameAgeMs != null) live.push(`last ${formatUptime(data.lastFrameAgeMs)} ago`);
  if (data.viewers) live.push(`${data.viewers} viewer${data.viewers === 1 ? "" : "s"}`);
  ui.cameraDetail.textContent = live.length ? live.join(" · ") : "no frames";
  ui.cameraSettingsDevice.textContent = enabled ? data.device || "--" : "disabled";
  ui.cameraSettingsFormat.textContent =
    `${data.width}×${data.height} @ ${data.fps} fps · JPEG q${data.quality}`;
  ui.cameraSettingsStream.textContent =
    `${state}${data.viewers ? ` · ${data.viewers} viewer${data.viewers === 1 ? "" : "s"}` : ""}`;
  ui.cameraSettingsStorage.textContent = data.directory || "--";
  const problems = [];
  if (data.storageError) problems.push(`storage: ${data.storageError}`);
  if (data.lastError) problems.push(data.lastError);
  ui.cameraError.textContent = problems.join(" · ");
  ui.cameraError.className = "muted small" + (problems.length ? " bad-text" : "");
  ui.cameraSettingsError.textContent = problems.join(" · ");
  ui.cameraSettingsError.className = "muted small" + (problems.length ? " bad-text" : "");
  updateCameraSnapshotLink();

  if (!enabled && cameraSnapshotsSignature !== "__disabled__") {
    cameraSnapshotsSignature = "__disabled__";
    ui.cameraSnapshotsStatus.textContent = "camera disabled";
    ui.cameraSnapshotsStatus.className = "muted small";
    ui.cameraSnapshotList.replaceChildren();
    ui.cameraEventCount.textContent = "0";
  } else if (
    enabled &&
    Date.now() - cameraSnapshotsAt >= 3000 &&
    !cameraSnapshotsInFlight
  ) {
    refreshCameraSnapshots();
  }
  maybeAutoActivateCamera();
}

function cameraAutoConditionOpen() {
  if (!loggedIn || !cameraAutoActivate) return false;
  if (settingsVisible()) return false;
  if (document.visibilityState !== "visible") return false;
  const card = ui.cameraToggle.closest(".card");
  return Boolean(card) && !card.classList.contains("collapsed");
}

function stopCameraOnCollapse() {
  if (!loggedIn) return;
  if (cameraBusy) {
    cameraStopPending = true;
    return;
  }
  if (!cameraPreviewActive && !(cameraData && cameraData.activated)) return;
  stopCamera();
}

function maybeAutoActivateCamera() {
  if (!cameraAutoConditionOpen()) {
    cameraAutoArmed = true;
    return;
  }
  if (!cameraAutoArmed || !cameraData || cameraBusy) return;
  if (!cameraData.enabled) return;
  cameraAutoArmed = false;
  if (!cameraData.activated && cameraData.state === "idle") {
    startCamera(true);
  }
}

async function startCamera(auto = false) {
  if (!loggedIn || cameraBusy) return;
  cameraBusy = true;
  if (cameraData) renderCamera(cameraData);
  ui.cameraActionStatus.textContent = "starting…";
  ui.cameraActionStatus.className = "muted small warn-text";
  try {
    const data = await api("/api/camera/start", { method: "POST" });
    cameraData = data;
    startCameraPreview();
    renderCamera(data);
    ui.cameraActionStatus.textContent = auto ? "camera auto-activated" : "camera activated";
    ui.cameraActionStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.cameraActionStatus.textContent = error.message;
      ui.cameraActionStatus.className = "muted small bad-text";
    }
  } finally {
    cameraBusy = false;
    if (cameraData) renderCamera(cameraData);
    if (cameraStopPending) {
      cameraStopPending = false;
      stopCameraOnCollapse();
    }
  }
}

async function stopCamera() {
  if (!loggedIn || cameraBusy) return;
  cameraBusy = true;
  if (cameraData) renderCamera(cameraData);
  ui.cameraActionStatus.textContent = "stopping…";
  ui.cameraActionStatus.className = "muted small warn-text";
  try {
    const data = await api("/api/camera/stop", { method: "POST" });
    stopCameraPreview(false);
    cameraData = data;
    renderCamera(data);
    ui.cameraActionStatus.textContent = "camera stopped";
    ui.cameraActionStatus.className = "muted small";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.cameraActionStatus.textContent = error.message;
      ui.cameraActionStatus.className = "muted small bad-text";
    }
  } finally {
    cameraBusy = false;
    if (cameraData) renderCamera(cameraData);
    if (cameraStopPending) {
      cameraStopPending = false;
      stopCameraOnCollapse();
    }
  }
}

async function toggleCamera() {
  if (!loggedIn || cameraBusy) return;
  if (!cameraPreviewActive) {
    await startCamera(false);
    return;
  }
  await stopCamera();
}

async function flipCameraRotation() {
  if (!loggedIn || cameraRotationBusy || !cameraData) return;
  const current = Number(cameraData.rotation) === 180 ? 180 : 0;
  const next = current === 180 ? 0 : 180;
  const primary = settingsVisible() ? ui.cameraSettingsStatus : ui.cameraActionStatus;
  const secondary = settingsVisible() ? ui.cameraActionStatus : ui.cameraSettingsStatus;
  const preview = cameraPreviewActive;
  cameraRotationBusy = true;
  renderCamera(cameraData);
  const pending = `rotating to ${next}°…`;
  primary.textContent = pending;
  primary.className = "muted small warn-text";
  secondary.textContent = pending;
  secondary.className = "muted small warn-text";
  try {
    if (preview) stopCameraPreview(false);
    const data = await api("/api/camera/rotation", {
      method: "POST",
      body: JSON.stringify({ rotation: next }),
    });
    cameraData = data;
    if (preview && data.activated && data.state === "streaming") {
      startCameraPreview();
    }
    renderCamera(data);
    const message = `orientation ${Number(data.rotation) === 180 ? 180 : 0}°`;
    primary.textContent = message;
    primary.className = "muted small good-text";
    secondary.textContent = message;
    secondary.className = "muted small good-text";
  } catch (error) {
    if (preview && cameraData && cameraData.activated) startCameraPreview();
    if (error.message !== "unauthorized") {
      primary.textContent = error.message;
      primary.className = "muted small bad-text";
      secondary.textContent = error.message;
      secondary.className = "muted small bad-text";
    }
  } finally {
    cameraRotationBusy = false;
    if (cameraData) renderCamera(cameraData);
  }
}

async function toggleCameraEvents() {
  if (!loggedIn || cameraEventsBusy || !cameraData) return;
  const enabled = ui.cameraSettingsEvents.checked;
  cameraEventsBusy = true;
  renderCamera(cameraData);
  ui.cameraSettingsStatus.textContent = enabled
    ? "enabling event snapshots…"
    : "disabling event snapshots…";
  ui.cameraSettingsStatus.className = "muted small warn-text";
  try {
    const data = await api("/api/camera/events", {
      method: "POST",
      body: JSON.stringify({ enabled }),
    });
    cameraData = data;
    renderCamera(data);
    const message = `event snapshots ${data.eventSnapshots ? "enabled" : "disabled"}`;
    ui.cameraSettingsStatus.textContent = message;
    ui.cameraSettingsStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.cameraSettingsStatus.textContent = error.message;
      ui.cameraSettingsStatus.className = "muted small bad-text";
    }
  } finally {
    cameraEventsBusy = false;
    if (cameraData) renderCamera(cameraData);
  }
}

async function takeCameraSnapshot() {
  if (!loggedIn || cameraSnapshotBusy) return;
  cameraSnapshotBusy = true;
  if (cameraData) renderCamera(cameraData);
  const primary = settingsVisible() ? ui.cameraSettingsStatus : ui.cameraActionStatus;
  const secondary = settingsVisible() ? ui.cameraActionStatus : ui.cameraSettingsStatus;
  primary.textContent = "capturing…";
  primary.className = "muted small warn-text";
  secondary.textContent = "capturing…";
  secondary.className = "muted small warn-text";
  try {
    const info = await api("/api/camera/snapshot", { method: "POST" });
    cameraLastSnapshot = info.name;
    updateCameraSnapshotLink();
    const message = `saved ${info.kind} ${info.name} · ${formatBytes(Number(info.bytes) || 0)}`;
    primary.textContent = message;
    primary.className = "muted small good-text";
    secondary.textContent = message;
    secondary.className = "muted small good-text";
    cameraSnapshotsAt = 0;
    cameraSnapshotsSignature = "";
    await refreshCameraSnapshots();
  } catch (error) {
    if (error.message !== "unauthorized") {
      primary.textContent = error.message;
      primary.className = "muted small bad-text";
      secondary.textContent = error.message;
      secondary.className = "muted small bad-text";
    }
  } finally {
    cameraSnapshotBusy = false;
    if (cameraData) renderCamera(cameraData);
  }
}

async function refreshCameraSnapshots() {
  if (!loggedIn) return;
  if (cameraSnapshotsInFlight) {
    cameraSnapshotsAgain = true;
    return cameraSnapshotsInFlight;
  }
  cameraSnapshotsInFlight = (async () => {
    try {
      do {
        cameraSnapshotsAgain = false;
        renderCameraSnapshots(await api("/api/camera/snapshots"));
        cameraSnapshotsAt = Date.now();
      } while (cameraSnapshotsAgain);
    } catch (error) {
      cameraSnapshotsAt = Date.now();
      if (error.message !== "unauthorized") {
        ui.cameraSnapshotsStatus.textContent = error.message;
        ui.cameraSnapshotsStatus.className = "muted small bad-text";
      }
    } finally {
      cameraSnapshotsInFlight = null;
      ui.cameraSettingsRefresh.disabled = !(cameraData && cameraData.enabled);
    }
  })();
  return cameraSnapshotsInFlight;
}

function renderCameraSnapshots(list) {
  const items = Array.isArray(list) ? list : [];
  ui.cameraEventCount.textContent = String(items.length);
  ui.cameraSnapshotsStatus.textContent = items.length
    ? `${items.length} saved`
    : "none saved";
  ui.cameraSnapshotsStatus.className = "muted small";
  const signature = items
    .map((item) => `${item.name}:${item.event || ""}`)
    .join("|");
  if (signature === cameraSnapshotsSignature) return;
  cameraSnapshotsSignature = signature;
  const fragment = document.createDocumentFragment();
  if (!items.length) {
    const empty = document.createElement("p");
    empty.className = "muted small";
    empty.textContent = "No saved snapshots yet.";
    fragment.append(empty);
    ui.cameraSnapshotList.replaceChildren(fragment);
    return;
  }
  for (const item of items) {
    const row = document.createElement("div");
    row.className = "clip-row camera-row";
    row.dataset.name = item.name;

    const main = document.createElement("div");
    main.className = "camera-row-main";
    const thumb = document.createElement("img");
    thumb.className = "camera-thumb";
    thumb.loading = "lazy";
    thumb.alt = item.kind === "event" ? "Event snapshot" : "Snapshot";
    thumb.src = `/api/camera/snapshots/${encodeURIComponent(item.name)}`;
    const text = document.createElement("div");
    text.className = "camera-row-text";
    const title = document.createElement("b");
    title.className = "clip-title";
    const time = formatClipTime(item.createdMs);
    title.textContent =
      (item.kind === "event" ? "Event" : "Snapshot") + (time ? ` · ${time}` : "");
    const meta = document.createElement("span");
    meta.className = "muted small clip-meta";
    meta.textContent = [
      item.event || "",
      formatBytes(Number(item.bytes) || 0),
      item.name,
    ]
      .filter(Boolean)
      .join(" · ");
    text.append(title, meta);
    main.append(thumb, text);

    const actions = document.createElement("div");
    actions.className = "clip-actions";
    const view = document.createElement("a");
    view.href = `/api/camera/snapshots/${encodeURIComponent(item.name)}`;
    view.target = "_blank";
    view.rel = "noopener";
    view.textContent = "View";
    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "ghost small";
    remove.dataset.action = "delete";
    remove.textContent = "Delete";
    actions.append(view, remove);
    row.append(main, actions);
    fragment.append(row);
  }
  ui.cameraSnapshotList.replaceChildren(fragment);
}

async function handleCameraSnapshotAction(event) {
  const button = event.target.closest('button[data-action="delete"]');
  if (!button || button.disabled) return;
  const row = button.closest(".camera-row");
  if (!row) return;
  const name = row.dataset.name;
  button.disabled = true;
  try {
    await api(`/api/camera/snapshots/${encodeURIComponent(name)}/delete`, {
      method: "POST",
    });
    if (cameraLastSnapshot === name) {
      cameraLastSnapshot = null;
      updateCameraSnapshotLink();
    }
    cameraSnapshotsAt = 0;
    cameraSnapshotsSignature = "";
    await refreshCameraSnapshots();
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.cameraSettingsStatus.textContent = error.message;
      ui.cameraSettingsStatus.className = "muted small bad-text";
      button.disabled = false;
    }
  }
}

// ------------------------------------------------------------------ audio

async function refreshAudio() {
  if (!loggedIn || audioInFlight || audioRecording) return;
  audioInFlight = true;
  try {
    const data = await api("/api/audio");
    renderAudio(data);
    const sessionKey = `${data.noise && data.noise.name ? data.noise.name : ""}:${
      data.noise && data.noise.active ? "1" : "0"
    }`;
    if (sessionKey !== lastNoiseSessionKey) {
      lastNoiseSessionKey = sessionKey;
      refreshNoiseList();
    }
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.audioState.textContent = "error";
      ui.audioState.className = "badge bad";
      ui.audioSummary.textContent = "audio status unavailable";
      ui.audioError.textContent = error.message;
      ui.audioError.className = "muted small bad-text";
    }
  } finally {
    audioInFlight = false;
  }
}

function renderAudio(data) {
  const state = data.state || "unknown";
  const stateLabel = state === "no_signal" ? "no mic" : state;
  ui.audioState.textContent = stateLabel;
  ui.audioState.className =
    "badge" +
    (state === "listening"
      ? " on"
      : state === "error" || state === "disabled" || state === "no_signal"
        ? " bad"
        : "");
  audioDeviceEnabled = Boolean(data.enabled) && state !== "no_signal";
  const gainDb = Number(data.gainDb) || 0;
  const vadDbfs = Number(data.vadDbfs) || 0;
  ui.audioSummary.textContent = data.enabled
    ? `${data.device} · ${data.sampleRateHz} Hz · VAD ${vadDbfs.toFixed(0)} dBFS · gain ${
        gainDb >= 0 ? "+" : ""
      }${gainDb.toFixed(0)} dB`
    : "disabled in mission.toml [audio]";
  ui.audioDevice.textContent = data.device || "--";
  if (Number.isFinite(Number(data.defaultGainDb))) {
    audioDefaults.gainDb = Number(data.defaultGainDb);
  }
  if (Number.isFinite(Number(data.defaultVadDbfs))) {
    audioDefaults.vadDbfs = Number(data.defaultVadDbfs);
  }
  if (!audioTuningDirty && !audioTuningBusy) {
    ui.audioGain.value = String(gainDb);
    ui.audioVad.value = String(vadDbfs);
    updateAudioTuningOutputs();
  }
  setAudioTuningDisabled(!audioDeviceEnabled || audioTuningBusy);
  ui.audioRecord.disabled = !audioDeviceEnabled;
  renderPlayback(data);

  // The clip cap is compiled from robot.toml, so drop any option the service
  // would silently clamp and fall back to a length it accepts. Only touched
  // when the cap changes: this runs at the poll rate.
  const cap = Number(data.maxClipSeconds) || 10;
  if (cap !== audioCapApplied) {
    audioCapApplied = cap;
    for (const option of [...ui.audioSeconds.options]) {
      if (Number(option.value) > cap) option.remove();
    }
    if (!ui.audioSeconds.options.length) {
      ui.audioSeconds.add(new Option(`${cap} s`, String(cap)));
    }
    const selected = Number(ui.audioSeconds.value);
    if (!(selected > 0 && selected <= cap)) {
      ui.audioSeconds.value = ui.audioSeconds.options[ui.audioSeconds.options.length - 1].value;
    }
  }

  const level = data.levelDbfs;
  const percent =
    level == null ? 0 : Math.max(0, Math.min(100, ((level + 60) / 60) * 100));
  ui.audioLevel.style.width = `${percent.toFixed(0)}%`;
  ui.audioLevelText.textContent =
    level == null ? "--" : `${Number(level).toFixed(1)} dBFS`;
  ui.audioSpeech.textContent = data.speech ? "speech" : "quiet";
  ui.audioSpeech.className = data.speech ? "good-text" : "";
  ui.audioFrames.textContent = String(data.frames || 0);
  ui.audioRestarts.textContent = String(data.restarts || 0);

  const problems = [];
  if (data.storageError) problems.push(`storage: ${data.storageError}`);
  if (data.lastError) problems.push(data.lastError);
  ui.audioError.textContent = problems.join(" · ");
  ui.audioError.className = "muted small" + (problems.length ? " bad-text" : "");

  if (data.lastClip && !audioRecording) {
    ui.audioStatus.textContent = `last ${data.lastClip.name} · ${Number(
      data.lastClip.seconds,
    ).toFixed(1)} s · ${formatUptime(data.lastClip.ageMs)} ago`;
    ui.audioStatus.className = "muted small";
  }
  if (data.lastClip && data.lastClip.name !== lastClipSeen) {
    lastClipSeen = data.lastClip.name;
    refreshClips();
  }

  renderNoise(data.noise, data.enabled && state !== "no_signal");
}

function setPlaybackDisabled(disabled) {
  for (const control of audioVolumeControls) {
    control.input.disabled = disabled;
  }
  ui.audioRadioUrl.disabled = disabled;
  ui.audioRadioPlay.disabled = disabled;
  ui.audioRadioStop.disabled = disabled;
  ui.audioPhraseInput.disabled = disabled;
  ui.audioPhraseAdd.disabled = disabled;
}

function renderPlayback(data) {
  const playback = data.playback || {};
  const enabled = Boolean(data.enabled);
  audioOutputEnabled = enabled;
  const busy = audioPlaybackBusy;
  setPlaybackDisabled(!enabled || busy);
  for (const button of ui.audioPhraseList.querySelectorAll("button")) {
    button.disabled = !enabled || busy;
  }

  for (const control of audioVolumeControls) {
    const value = Number(playback[control.field]);
    if (!control.dirty && !control.inFlight && !busy && Number.isFinite(value)) {
      control.input.value = String(value);
      control.output.textContent = `${value}%`;
      control.status.textContent = `${value}% applied`;
      control.status.className = "muted small";
    }
  }

  if (!audioRadioUrlDirty && typeof playback.radioUrl === "string") {
    ui.audioRadioUrl.value = playback.radioUrl;
  }

  const active = playback.active || "idle";
  let label = "idle";
  if (active === "radio") label = "radio playing";
  else if (active === "speech") {
    label = playback.activeSpeech ? `speaking: ${playback.activeSpeech}` : "speaking";
  } else if (!enabled) label = "disabled";
  ui.audioPlaybackStatus.textContent = label;
  ui.audioPlaybackStatus.className =
    "badge" + (!enabled ? " bad" : active === "idle" ? "" : " on");

  const phrases = Array.isArray(playback.phrases) ? playback.phrases : [];
  const activeSpeech =
    active === "speech" && typeof playback.activeSpeech === "string"
      ? playback.activeSpeech
      : null;
  const signature = `${activeSpeech || ""}\u0002${phrases
    .map((phrase) => `${phrase.id}\u0000${phrase.text}`)
    .join("\u0001")}`;
  if (signature !== audioPhraseSignature) {
    audioPhraseSignature = signature;
    ui.audioPhraseList.replaceChildren();
    if (!phrases.length) {
      const empty = document.createElement("p");
      empty.className = "muted small";
      empty.textContent = "No speech phrases yet.";
      ui.audioPhraseList.append(empty);
    }
    for (const phrase of phrases) {
      const row = document.createElement("div");
      row.className = "phrase-row" + (phrase.text === activeSpeech ? " active" : "");
      row.dataset.id = phrase.id;
      const text = document.createElement("span");
      text.className = "phrase-text";
      text.textContent = phrase.text;
      const speak = document.createElement("button");
      speak.type = "button";
      speak.className = "ghost small";
      speak.dataset.action = "speak";
      speak.textContent = "Speak";
      speak.disabled = !enabled || busy;
      const remove = document.createElement("button");
      remove.type = "button";
      remove.className = "ghost small";
      remove.dataset.action = "delete";
      remove.textContent = "Delete";
      remove.disabled = !enabled || busy;
      row.append(text, speak, remove);
      ui.audioPhraseList.append(row);
    }
  }
  if (!busy) {
    ui.audioPhrasesStatus.textContent = `${phrases.length} saved`;
  }
  ui.audioPlaybackError.textContent = playback.lastError || "";
  ui.audioPlaybackError.className =
    "muted small" + (playback.lastError ? " bad-text" : "");
}

async function applyPlaybackRequest(path, body, busyText) {
  if (!loggedIn || audioPlaybackBusy) return;
  audioPlaybackBusy = true;
  ui.audioPlaybackStatus.textContent = busyText;
  ui.audioPlaybackError.textContent = "";
  ui.audioPlaybackError.className = "muted small";
  if (audioOutputEnabled) setPlaybackDisabled(true);
  try {
    const data = await api(path, {
      method: "POST",
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    renderAudio(data);
    renderPlayback(data);
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.audioPlaybackError.textContent = error.message;
      ui.audioPlaybackError.className = "muted small bad-text";
    }
  } finally {
    audioPlaybackBusy = false;
    if (audioOutputEnabled) setPlaybackDisabled(false);
    if (audioOutputEnabled) {
      const rows = ui.audioPhraseList.querySelectorAll("button");
      for (const button of rows) button.disabled = false;
    }
  }
}

function registerAudioVolume(input, output, status, field, endpoint) {
  const control = {
    input,
    output,
    status,
    field,
    endpoint,
    dirty: false,
    timer: null,
    inFlight: false,
    pending: null,
  };
  audioVolumeControls.push(control);
  input.addEventListener("input", () => {
    control.dirty = true;
    output.textContent = `${input.value}%`;
    status.textContent = "applying…";
    status.className = "muted small warn-text";
    scheduleAudioVolumeSave(control);
  });
  input.addEventListener("change", () => {
    control.dirty = true;
    flushAudioVolume(control);
  });
}

function scheduleAudioVolumeSave(control) {
  if (control.timer !== null) clearTimeout(control.timer);
  control.timer = window.setTimeout(() => {
    control.timer = null;
    flushAudioVolume(control);
  }, 120);
}

async function flushAudioVolume(control) {
  if (control.timer !== null) {
    clearTimeout(control.timer);
    control.timer = null;
  }
  const volume = Number(control.input.value);
  if (!loggedIn || !Number.isInteger(volume) || volume < 0 || volume > 100) return;
  if (control.inFlight) {
    control.pending = volume;
    return;
  }
  control.inFlight = true;
  control.pending = null;
  try {
    const data = await api(control.endpoint, {
      method: "POST",
      body: JSON.stringify({ volume }),
    });
    if (Number(control.input.value) === volume) {
      control.dirty = false;
      if (control.timer !== null) {
        clearTimeout(control.timer);
        control.timer = null;
      }
      control.pending = null;
    }
    renderAudio(data);
    if (!control.dirty) {
      control.status.textContent = `${volume}% applied`;
      control.status.className = "muted small";
    }
  } catch (error) {
    control.dirty = false;
    if (error.message !== "unauthorized") {
      control.status.textContent = error.message;
      control.status.className = "muted small bad-text";
    }
  } finally {
    control.inFlight = false;
    const pending = control.pending;
    control.pending = null;
    if (
      (pending !== null && pending !== volume) ||
      (control.dirty && Number(control.input.value) !== volume)
    ) {
      flushAudioVolume(control);
    }
  }
}

async function playRadio() {
  const url = ui.audioRadioUrl.value.trim();
  audioRadioUrlDirty = false;
  await applyPlaybackRequest("/api/audio/radio/play", { url }, "starting radio…");
}

async function stopPlayback() {
  audioRadioUrlDirty = false;
  await applyPlaybackRequest("/api/audio/radio/stop", undefined, "stopping…");
}

async function addSpeechPhrase() {
  const text = ui.audioPhraseInput.value.trim();
  if (!text) return;
  audioPhraseSignature = "";
  await applyPlaybackRequest("/api/audio/phrases", { text }, "adding phrase…");
  if (!ui.audioPlaybackError.textContent) {
    ui.audioPhraseInput.value = "";
    audioPhraseSignature = "";
  }
}

async function handlePhraseAction(event) {
  const button = event.target.closest("button[data-action]");
  if (!button) return;
  const row = button.closest(".phrase-row");
  if (!row) return;
  const id = row.dataset.id;
  const path = `/api/audio/phrases/${encodeURIComponent(id)}/${
    button.dataset.action === "delete" ? "delete" : "speak"
  }`;
  if (button.dataset.action === "delete") audioPhraseSignature = "";
  await applyPlaybackRequest(
    path,
    undefined,
    button.dataset.action === "delete" ? "deleting…" : "speaking…",
  );
}

function updateAudioTuningOutputs() {
  const gain = Number(ui.audioGain.value);
  const vad = Number(ui.audioVad.value);
  ui.audioGainValue.textContent = `${gain >= 0 ? "+" : ""}${gain.toFixed(0)} dB`;
  ui.audioVadValue.textContent = `${vad.toFixed(0)} dBFS`;
}

function setAudioTuningDisabled(disabled) {
  ui.audioGain.disabled = disabled;
  ui.audioVad.disabled = disabled;
  ui.audioTuningSave.disabled = disabled;
  ui.audioTuningReset.disabled = disabled;
}

async function saveAudioTuning(reset) {
  if (!loggedIn || audioTuningBusy) return;
  const gainDb = reset ? audioDefaults.gainDb : Number(ui.audioGain.value);
  const vadDbfs = reset ? audioDefaults.vadDbfs : Number(ui.audioVad.value);
  if (!Number.isFinite(gainDb) || !Number.isFinite(vadDbfs)) return;
  if (reset) {
    ui.audioGain.value = String(gainDb);
    ui.audioVad.value = String(vadDbfs);
    updateAudioTuningOutputs();
  }
  audioTuningDirty = true;
  audioTuningBusy = true;
  setAudioTuningDisabled(true);
  ui.audioTuningStatus.textContent = reset ? "resetting…" : "applying…";
  ui.audioTuningStatus.className = "muted small warn-text";
  try {
    const data = await api("/api/audio/tuning", {
      method: "POST",
      body: JSON.stringify({ gainDb, vadDbfs }),
    });
    audioTuningDirty = false;
    renderAudio(data);
    ui.audioTuningStatus.textContent = reset
      ? "defaults restored"
      : `applied gain ${gainDb >= 0 ? "+" : ""}${gainDb.toFixed(0)} dB · VAD ${vadDbfs.toFixed(0)} dBFS`;
    ui.audioTuningStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.audioTuningStatus.textContent = error.message;
      ui.audioTuningStatus.className = "muted small bad-text";
    }
  } finally {
    audioTuningBusy = false;
    setAudioTuningDisabled(!audioDeviceEnabled);
  }
}

async function recordClip() {
  if (!loggedIn || audioRecording) return;
  const seconds = Number(ui.audioSeconds.value) || 3;
  audioRecording = true;
  ui.audioRecord.disabled = true;
  ui.audioStatus.textContent = `recording ${seconds} s…`;
  ui.audioStatus.className = "muted small warn-text";
  // The request waits for the clip to reach the disk. A dropped Wi-Fi link must
  // not leave the button disabled for the rest of the session.
  const controller = new AbortController();
  const cutoff = setTimeout(() => controller.abort(), seconds * 1000 + 8000);
  try {
    const clip = await api("/api/audio/record", {
      method: "POST",
      body: JSON.stringify({ seconds }),
      signal: controller.signal,
    });
    ui.audioStatus.textContent = `saved ${clip.name} · ${Number(
      clip.seconds,
    ).toFixed(1)} s · peak ${Number(clip.peakDbfs).toFixed(0)} dBFS`;
    ui.audioStatus.className = "muted small good-text";
    activeClipName = clip.name;
    ui.audioClip.src = `/api/audio/clips/${encodeURIComponent(clip.name)}`;
    ui.audioClip.classList.remove("hidden");
    ui.audioClip.load();
    refreshClips();
  } catch (error) {
    if (error.message !== "unauthorized") {
      const message =
        error.name === "AbortError" ? "no answer from the service" : error.message;
      ui.audioStatus.textContent = message;
      ui.audioStatus.className = "muted small bad-text";
    }
  } finally {
    clearTimeout(cutoff);
    audioRecording = false;
    ui.audioRecord.disabled = false;
  }
}

async function refreshClips() {
  if (!loggedIn) return;
  if (clipsRefreshInFlight) {
    clipsRefreshAgain = true;
    return clipsRefreshInFlight;
  }
  clipsRefreshInFlight = (async () => {
    try {
      do {
        clipsRefreshAgain = false;
        renderClips(await api("/api/audio/clips"));
      } while (clipsRefreshAgain);
    } catch (error) {
      if (error.message !== "unauthorized") {
        ui.clipsStatus.textContent = error.message;
        ui.clipsStatus.className = "muted small bad-text";
      }
    } finally {
      clipsRefreshInFlight = null;
    }
  })();
  return clipsRefreshInFlight;
}

function formatBytes(bytes) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${Math.round(bytes / 1024)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
}

function formatClipTime(ms) {
  if (!ms) return "";
  return new Date(ms).toLocaleString([], {
    month: "short",
    day: "2-digit",
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
  });
}

function renderClips(clips) {
  ui.clipsStatus.textContent = clips.length ? `${clips.length} saved` : "none saved";
  ui.clipsStatus.className = "muted small";
  const fragment = document.createDocumentFragment();
  if (!clips.length) {
    const empty = document.createElement("p");
    empty.className = "muted small";
    empty.textContent = "No saved clips yet.";
    fragment.append(empty);
    ui.clipList.replaceChildren(fragment);
    return;
  }
  for (const clip of clips) {
    const row = document.createElement("div");
    row.className = "clip-row" + (clip.name === activeClipName ? " active" : "");
    row.dataset.name = clip.name;

    const info = document.createElement("div");
    info.className = "clip-info";
    const time = formatClipTime(clip.createdMs);
    const title = document.createElement("b");
    title.className = "clip-title";
    title.textContent = clip.label || (time ? `Clip ${time}` : clip.name);
    const meta = document.createElement("span");
    meta.className = "muted small clip-meta";
    meta.textContent = [
      `${Number(clip.seconds).toFixed(1)} s`,
      formatBytes(Number(clip.bytes) || 0),
      time && clip.label ? time : "",
      clip.name,
    ]
      .filter(Boolean)
      .join(" · ");
    info.append(title, meta);

    const actions = document.createElement("div");
    actions.className = "clip-actions";
    const play = document.createElement("button");
    play.type = "button";
    play.className = "ghost small";
    play.textContent = "Play";
    play.dataset.action = "play";
    const download = document.createElement("a");
    download.href = `/api/audio/clips/${encodeURIComponent(clip.name)}`;
    download.download = clip.label ? `${clip.label}.wav` : clip.name;
    download.textContent = "Download";
    const input = document.createElement("input");
    input.type = "text";
    input.className = "clip-name";
    input.maxLength = 80;
    input.placeholder = "clip name";
    input.value = clip.label || "";
    input.setAttribute("aria-label", `Name for ${clip.name}`);
    const rename = document.createElement("button");
    rename.type = "button";
    rename.className = "ghost small";
    rename.textContent = "Save name";
    rename.dataset.action = "rename";
    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "ghost small danger-text";
    remove.textContent = "Delete";
    remove.dataset.action = "delete";
    actions.append(play, download, input, rename, remove);
    row.append(info, actions);
    fragment.append(row);
  }
  ui.clipList.replaceChildren(fragment);
}

function clearClipPlayer() {
  ui.audioClip.pause();
  ui.audioClip.removeAttribute("src");
  ui.audioClip.load();
  ui.audioClip.classList.add("hidden");
  activeClipName = null;
}

function playClip(name) {
  activeClipName = name;
  ui.audioClip.src = `/api/audio/clips/${encodeURIComponent(name)}`;
  ui.audioClip.classList.remove("hidden");
  ui.audioClip.load();
  ui.audioClip.play().catch(() => {});
  for (const row of ui.clipList.querySelectorAll(".clip-row")) {
    row.classList.toggle("active", row.dataset.name === name);
  }
}

async function handleClipAction(event) {
  const button = event.target.closest("button[data-action]");
  if (!button || button.disabled) return;
  const row = button.closest(".clip-row");
  if (!row) return;
  const { name } = row.dataset;
  if (button.dataset.action === "play") {
    playClip(name);
  } else if (button.dataset.action === "rename") {
    await renameClip(row, button, name);
  } else if (button.dataset.action === "delete") {
    await deleteClip(row, button, name);
  }
}

async function renameClip(row, button, name) {
  const input = row.querySelector("input.clip-name");
  const label = input ? input.value.trim() : "";
  button.disabled = true;
  ui.clipsStatus.textContent = label ? "saving name…" : "clearing name…";
  ui.clipsStatus.className = "muted small warn-text";
  try {
    await api(`/api/audio/clips/${encodeURIComponent(name)}/rename`, {
      method: "POST",
      body: JSON.stringify({ label }),
    });
    await refreshClips();
    ui.clipsStatus.textContent = label ? `named ${label}` : "name cleared";
    ui.clipsStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.clipsStatus.textContent = error.message;
      ui.clipsStatus.className = "muted small bad-text";
    }
    button.disabled = false;
  }
}

async function deleteClip(row, button, name) {
  const title = row.querySelector(".clip-title");
  if (!window.confirm(`Delete ${title ? title.textContent : name}?`)) return;
  button.disabled = true;
  ui.clipsStatus.textContent = "deleting…";
  ui.clipsStatus.className = "muted small warn-text";
  try {
    await api(`/api/audio/clips/${encodeURIComponent(name)}/delete`, {
      method: "POST",
    });
    if (activeClipName === name) clearClipPlayer();
    await refreshClips();
    ui.clipsStatus.textContent = "deleted";
    ui.clipsStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.clipsStatus.textContent = error.message;
      ui.clipsStatus.className = "muted small bad-text";
    }
    button.disabled = false;
  }
}

async function refreshNoiseList() {
  if (!loggedIn) return;
  if (noiseListRefreshInFlight) {
    noiseListRefreshAgain = true;
    return noiseListRefreshInFlight;
  }
  noiseListRefreshInFlight = (async () => {
    try {
      do {
        noiseListRefreshAgain = false;
        renderNoiseList(await api("/api/audio/noise/list"));
      } while (noiseListRefreshAgain);
    } catch (error) {
      if (error.message !== "unauthorized") {
        ui.noiseListStatus.textContent = error.message;
        ui.noiseListStatus.className = "muted small bad-text";
      }
    } finally {
      noiseListRefreshInFlight = null;
    }
  })();
  return noiseListRefreshInFlight;
}

function renderNoiseList(logs) {
  ui.noiseListStatus.textContent = logs.length
    ? `${logs.length} saved`
    : "none saved";
  ui.noiseListStatus.className = "muted small";
  const fragment = document.createDocumentFragment();
  if (!logs.length) {
    const empty = document.createElement("p");
    empty.className = "muted small";
    empty.textContent = "No saved noise logs yet.";
    fragment.append(empty);
    ui.noiseList.replaceChildren(fragment);
    return;
  }
  for (const log of logs) {
    const row = document.createElement("div");
    row.className =
      "clip-row" +
      (log.name === noisePinnedName || log.active ? " active" : "");
    row.dataset.name = log.name;

    const info = document.createElement("div");
    info.className = "clip-info";
    const time = formatClipTime(log.createdMs);
    const title = document.createElement("b");
    title.className = "clip-title";
    title.textContent = log.label || (time ? `Noise ${time}` : log.name);
    const meta = document.createElement("span");
    meta.className = "muted small clip-meta";
    meta.textContent = [
      log.active ? "recording" : "",
      formatBytes(Number(log.bytes) || 0),
      time && log.label ? time : "",
      log.name,
    ]
      .filter(Boolean)
      .join(" · ");
    info.append(title, meta);

    const actions = document.createElement("div");
    actions.className = "clip-actions";
    const view = document.createElement("button");
    view.type = "button";
    view.className = "ghost small";
    view.textContent = "View";
    view.dataset.action = "view";
    const download = document.createElement("a");
    download.href = `/api/audio/noise/${encodeURIComponent(log.name)}`;
    download.download = log.label ? `${log.label}.csv` : log.name;
    download.textContent = "Download";
    const input = document.createElement("input");
    input.type = "text";
    input.className = "clip-name";
    input.maxLength = 80;
    input.placeholder = "log name";
    input.value = log.label || "";
    input.setAttribute("aria-label", `Name for ${log.name}`);
    const rename = document.createElement("button");
    rename.type = "button";
    rename.className = "ghost small";
    rename.textContent = "Save name";
    rename.dataset.action = "rename";
    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "ghost small danger-text";
    remove.textContent = "Delete";
    remove.dataset.action = "delete";
    remove.disabled = Boolean(log.active);
    if (log.active) remove.title = "Stop the noise log before deleting it";
    actions.append(view, download, input, rename, remove);
    row.append(info, actions);
    fragment.append(row);
  }
  ui.noiseList.replaceChildren(fragment);
}

async function handleNoiseLogAction(event) {
  const button = event.target.closest("button[data-action]");
  if (!button || button.disabled) return;
  const row = button.closest(".clip-row");
  if (!row) return;
  const { name } = row.dataset;
  if (button.dataset.action === "view") {
    viewNoiseLog(name);
  } else if (button.dataset.action === "rename") {
    await renameNoiseLog(row, button, name);
  } else if (button.dataset.action === "delete") {
    await deleteNoiseLog(row, button, name);
  }
}

function viewNoiseLog(name) {
  noisePinnedName = name;
  noiseChartName = null;
  noiseChartRows = -1;
  noiseChartAt = Date.now();
  noiseChartData = null;
  noiseChartFollow = true;
  ui.noiseLive.classList.remove("hidden");
  loadNoisePoints(name);
  for (const row of ui.noiseList.querySelectorAll(".clip-row")) {
    row.classList.toggle("active", row.dataset.name === name);
  }
}

function unpinNoiseLog() {
  noisePinnedName = null;
  noiseChartName = null;
  noiseChartRows = -1;
  noiseChartAt = 0;
  noiseChartData = null;
  noiseChartFollow = true;
  ui.noiseLive.classList.add("hidden");
  if (latestNoise) syncNoiseChart(latestNoise);
  refreshNoiseList();
}

function loadNoisePoints(name) {
  api(`/api/audio/noise/${encodeURIComponent(name)}/points`)
    .then((data) => {
      if ((noisePinnedName || noiseChartName) !== name) return;
      drawNoiseChart(data);
    })
    .catch((error) => {
      if (error.message !== "unauthorized") {
        ui.noiseChartNote.textContent = error.message;
      }
    });
}

async function renameNoiseLog(row, button, name) {
  const input = row.querySelector("input.clip-name");
  const label = input ? input.value.trim() : "";
  button.disabled = true;
  ui.noiseListStatus.textContent = label ? "saving name…" : "clearing name…";
  ui.noiseListStatus.className = "muted small warn-text";
  try {
    await api(`/api/audio/noise/${encodeURIComponent(name)}/rename`, {
      method: "POST",
      body: JSON.stringify({ label }),
    });
    await refreshNoiseList();
    ui.noiseListStatus.textContent = label ? `named ${label}` : "name cleared";
    ui.noiseListStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.noiseListStatus.textContent = error.message;
      ui.noiseListStatus.className = "muted small bad-text";
    }
    button.disabled = false;
  }
}

async function deleteNoiseLog(row, button, name) {
  const title = row.querySelector(".clip-title");
  if (!window.confirm(`Delete ${title ? title.textContent : name}?`)) return;
  button.disabled = true;
  ui.noiseListStatus.textContent = "deleting…";
  ui.noiseListStatus.className = "muted small warn-text";
  try {
    await api(`/api/audio/noise/${encodeURIComponent(name)}/delete`, {
      method: "POST",
    });
    if (noisePinnedName === name) {
      noisePinnedName = null;
      ui.noiseLive.classList.add("hidden");
      noiseChartName = null;
      noiseChartRows = -1;
      noiseChartAt = 0;
      noiseChartData = null;
      if (latestNoise) syncNoiseChart(latestNoise);
    }
    await refreshNoiseList();
    ui.noiseListStatus.textContent = "deleted";
    ui.noiseListStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.noiseListStatus.textContent = error.message;
      ui.noiseListStatus.className = "muted small bad-text";
    }
    button.disabled = false;
  }
}

// A noise log stores levels only. The page shows the same summary the CSV
// carries, so a long session can be checked without downloading anything.
function renderNoise(noise, available = true) {
  latestNoise = noise || null;
  syncNoiseChart(noise);
  if (!noise) {
    ui.noiseSummary.textContent = available
      ? "No noise log session yet."
      : "Microphone is disabled in mission.toml [audio].";
    ui.noiseElapsed.textContent = "--";
    ui.noiseRows.textContent = "0";
    ui.noiseRange.textContent = "--";
    ui.noiseSpeech.textContent = "0 s";
    ui.noiseEvents.textContent = "0";
    ui.noiseToggle.textContent = "Start noise log";
    ui.noiseToggle.dataset.active = "0";
    ui.noiseToggle.disabled = !loggedIn || noiseBusy || !available;
    ui.noiseHours.disabled = !available;
    ui.noiseDownload.classList.add("hidden");
    ui.noiseEventLink.classList.add("hidden");
    ui.noiseStatus.textContent = "--";
    ui.noiseStatus.className = "muted small";
    ui.noiseState.textContent = "--";
    ui.noiseState.className = "badge";
    ui.noiseError.textContent = "";
    ui.noiseError.className = "muted small";
    return;
  }
  const active = Boolean(noise.active);
  const since = noise.startedUnixMs
    ? new Date(noise.startedUnixMs).toLocaleTimeString([], {
        hour: "2-digit",
        minute: "2-digit",
      })
    : "--";
  ui.noiseToggle.dataset.active = active ? "1" : "0";
  ui.noiseToggle.textContent = active ? "Stop noise log" : "Start noise log";
  ui.noiseToggle.disabled = !loggedIn || noiseBusy || (!available && !active);
  ui.noiseHours.disabled = active || noiseBusy || !available;
  // The select shows what the running session asked for, not the 8 h default,
  // so the card never claims a shorter session than the one being written.
  const targetHours = Math.round((Number(noise.targetSeconds) || 0) / 3600);
  if (targetHours > 0 && String(targetHours) !== ui.noiseHours.value) {
    ui.noiseHours.value = String(targetHours);
  }
  ui.noiseSummary.textContent = noise.name
    ? `${noise.name} · ${active ? "recording" : "stopped"} since ${since} · target ${formatDuration(
        Math.round(Number(noise.targetSeconds) || 0),
      )}`
    : available
      ? "No noise log session yet."
      : "Microphone is disabled in mission.toml [audio].";
  ui.noiseElapsed.textContent = noise.name
    ? formatDuration(Math.round(Number(noise.elapsedSeconds) || 0))
    : "--";
  ui.noiseRows.textContent = String(noise.rows || 0);
  const min = noise.minDbfs;
  const avg = noise.avgDbfs;
  const max = noise.maxDbfs;
  ui.noiseRange.textContent =
    min == null || avg == null || max == null
      ? "--"
      : `${Number(min).toFixed(0)} / ${Number(avg).toFixed(0)} / ${Number(max).toFixed(0)} dBFS`;
  ui.noiseSpeech.textContent = `${noise.speechSeconds || 0} s`;
  ui.noiseEvents.textContent = String(noise.events || 0);
  ui.noiseStatus.textContent = noise.lastError
    ? "error"
    : active
      ? "running"
      : noise.rows
        ? "stopped"
        : "--";
  ui.noiseStatus.className =
    "muted small" +
    (noise.lastError ? " bad-text" : active ? " good-text" : "");
  ui.noiseState.textContent = noise.lastError
    ? "error"
    : active
      ? "running"
      : noise.rows
        ? "stopped"
        : "--";
  ui.noiseState.className =
    "badge" + (noise.lastError ? " bad" : active ? " on" : "");
  ui.noiseError.textContent = noise.lastError || "";
  ui.noiseError.className = "muted small" + (noise.lastError ? " bad-text" : "");
  if (noise.name) {
    ui.noiseDownload.href = `/api/audio/noise/${encodeURIComponent(noise.name)}`;
    ui.noiseDownload.classList.remove("hidden");
  } else {
    ui.noiseDownload.classList.add("hidden");
  }
  if (noise.lastEvent) {
    ui.noiseEventLink.href = `/api/audio/noise/${encodeURIComponent(noise.lastEvent)}`;
    ui.noiseEventLink.textContent = `Last clip (${noise.lastEvent})`;
    ui.noiseEventLink.classList.remove("hidden");
  } else {
    ui.noiseEventLink.classList.add("hidden");
  }
}

async function toggleNoise() {
  if (!loggedIn || noiseBusy) return;
  const active = ui.noiseToggle.dataset.active === "1";
  const hours = Number(ui.noiseHours.value) || 8;
  noiseBusy = true;
  ui.noiseToggle.disabled = true;
  ui.noiseStatus.textContent = active ? "stopping…" : "starting…";
  ui.noiseStatus.className = "muted small warn-text";
  ui.noiseState.textContent = active ? "stopping" : "starting";
  ui.noiseState.className = "badge warn";
  try {
    const data = await api(
      active ? "/api/audio/noise/stop" : "/api/audio/noise/start",
      active
        ? { method: "POST" }
        : { method: "POST", body: JSON.stringify({ hours }) },
    );
    renderNoise(data);
    ui.noiseStatus.textContent = active
      ? "stopped"
      : `started for ${formatDuration(Math.round(Number(data.targetSeconds) || 0))}`;
    ui.noiseStatus.className = "muted small good-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.noiseError.textContent = error.message;
      ui.noiseError.className = "muted small bad-text";
      ui.noiseStatus.textContent = "error";
      ui.noiseStatus.className = "muted small bad-text";
      ui.noiseState.textContent = "error";
      ui.noiseState.className = "badge bad";
    }
  } finally {
    noiseBusy = false;
    ui.noiseToggle.disabled = !loggedIn;
  }
}

// ------------------------------------------------------------ noise chart

const NOISE_CHART = { plot: 118, height: 150, pad: 10, pxPerHour: 240, floor: -90 };

function syncNoiseChart(noise) {
  if (noisePinnedName) {
    if (noiseChartName !== noisePinnedName || !noiseChartData) {
      noiseChartName = noisePinnedName;
      noiseChartRows = -1;
      noiseChartAt = Date.now();
      loadNoisePoints(noisePinnedName);
    }
    return;
  }
  const now = Date.now();
  if (!noise || !noise.name) {
    if (noiseChartName !== null) {
      noiseChartName = null;
      noiseChartRows = -1;
      noiseChartAt = 0;
      noiseChartFollow = true;
      drawNoiseChart(null);
    }
    return;
  }
  const switched = noiseChartName !== noise.name;
  if (switched) {
    noiseChartName = noise.name;
    noiseChartRows = -1;
    noiseChartAt = 0;
    noiseChartFollow = true;
  }
  const rows = Number(noise.rows) || 0;
  // Parsing the whole noise CSV costs the Pi a blocking read, so the chart
  // asks at most every fifteen seconds, not once per polled row.
  if (!switched && now - noiseChartAt < 15000) return;
  if (!switched && noiseChartData && rows === noiseChartRows) return;
  noiseChartAt = now;
  noiseChartRows = rows;
  loadNoisePoints(noise.name);
}

function drawNoiseChart(data) {
  noiseChartData = data;
  const canvas = ui.noiseChart;
  const scroll = ui.noiseChartScroll;
  const points = (data && data.points) || [];
  const plot = NOISE_CHART.plot;
  const pad = NOISE_CHART.pad;
  const container = Math.max(scroll.clientWidth || 0, 240);
  let width = container;
  let span = 60_000;
  if (points.length > 1) {
    span = Math.max(points[points.length - 1].ms - points[0].ms, 60_000);
    width = Math.max(container, (span / 3_600_000) * NOISE_CHART.pxPerHour);
  }
  const dpr = window.devicePixelRatio || 1;
  canvas.style.width = `${Math.ceil(width)}px`;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(NOISE_CHART.height * dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, NOISE_CHART.height);
  noiseChartEvents = [];
  ctx.font = "10px ui-sans-serif, system-ui, sans-serif";

  const levelY = (db) => {
    const clamped = Math.min(0, Math.max(NOISE_CHART.floor, db));
    return plot * (1 - (clamped - NOISE_CHART.floor) / -NOISE_CHART.floor);
  };
  ctx.strokeStyle = "rgba(35,48,64,0.85)";
  ctx.lineWidth = 1;
  for (const db of [-30, -60, -80]) {
    const y = Math.round(levelY(db)) + 0.5;
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(width, y);
    ctx.stroke();
  }

  if (!points.length) {
    ctx.fillStyle = "#8b9bab";
    ctx.fillText("No rows yet.", pad, plot / 2);
    ui.noiseChartNote.textContent = "No rows yet.";
    return;
  }

  const start = points[0].ms;
  const end = points[points.length - 1].ms;
  const plotWidth = Math.max(width - pad * 2, 1);
  const x = (ms) => pad + ((ms - start) / span) * plotWidth;

  const pxPerMs = plotWidth / span;
  const steps = [
    15_000,
    30_000,
    60_000,
    2 * 60_000,
    5 * 60_000,
    10 * 60_000,
    15 * 60_000,
    30 * 60_000,
    3_600_000,
    2 * 3_600_000,
    3 * 3_600_000,
    6 * 3_600_000,
  ];
  const step = steps.find((candidate) => candidate * pxPerMs >= 64) || 12 * 3_600_000;
  ctx.strokeStyle = "rgba(35,48,64,0.55)";
  ctx.fillStyle = "#8b9bab";
  for (let ms = Math.ceil(start / step) * step; ms <= end; ms += step) {
    const tx = Math.round(x(ms)) + 0.5;
    ctx.beginPath();
    ctx.moveTo(tx, 0);
    ctx.lineTo(tx, plot);
    ctx.stroke();
    const label = new Date(ms).toLocaleTimeString([], {
      hour: "2-digit",
      minute: "2-digit",
    });
    const labelWidth = ctx.measureText(label).width;
    // The last label would run past the canvas edge, so it moves inside.
    const lx = tx + 3 + labelWidth > width - 3 ? tx - labelWidth - 3 : tx + 3;
    ctx.fillText(label, lx, plot + 14);
  }

  // The band runs from the mean to the crest of each bucket, so a snore inside
  // a quiet hour still shows even when twelve hours are squeezed into a screen.
  ctx.beginPath();
  points.forEach((point, index) => {
    const px = x(point.ms);
    const py = levelY(point.peak);
    if (index === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  });
  for (let index = points.length - 1; index >= 0; index -= 1) {
    ctx.lineTo(x(points[index].ms), levelY(points[index].level));
  }
  ctx.closePath();
  ctx.fillStyle = "rgba(63,182,255,0.16)";
  ctx.fill();

  ctx.beginPath();
  points.forEach((point, index) => {
    const px = x(point.ms);
    const py = levelY(point.level);
    if (index === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  });
  ctx.strokeStyle = "#3fb6ff";
  ctx.lineWidth = 1.4;
  ctx.stroke();

  for (const point of points) {
    if (!point.event) continue;
    const px = x(point.ms);
    noiseChartEvents.push({ x: px, name: point.event });
    ctx.fillStyle = "#ff4d5e";
    ctx.fillRect(px - 1.5, plot - 9, 3, 9);
  }

  if (noiseChartFollow) scroll.scrollLeft = scroll.scrollWidth;
  const bucket = Math.round(Number(data.bucketSeconds) || 0);
  const clock = (ms) =>
    new Date(ms).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit" });
  ui.noiseChartNote.textContent = `${points.length} points · ${formatDuration(
    Math.max(bucket, 1),
  )} each · ${clock(start)}–${clock(end)}`;
}

// -------------------------------------------------------------------- rpi

async function refreshRpi() {
  if (!loggedIn || rpiInFlight || rpiShutdownRequested) return;
  rpiInFlight = true;
  try {
    renderRpi(await api("/api/rpi"));
  } catch (error) {
    if (error.message !== "unauthorized") {
      setRpiBadge("error");
      ui.rpiSummary.textContent = "Raspberry Pi telemetry unavailable";
      clearRpiReadings();
      ui.rpiStatus.textContent = "--";
      ui.rpiStatus.className = "muted small";
      ui.rpiError.textContent = error.message;
      ui.rpiError.className = "muted small bad-text";
    }
  } finally {
    rpiInFlight = false;
  }
}

function renderRpi(data) {
  if (!data.available) {
    setRpiBadge("error");
    ui.rpiSummary.textContent = "Raspberry Pi telemetry unavailable";
    clearRpiReadings();
    ui.rpiError.textContent = data.error || "telemetry unavailable";
    ui.rpiError.className = "muted small bad-text";
    return;
  }

  setRpiBadge("ok");
  ui.rpiSummary.textContent =
    [data.hostname, data.model].filter(Boolean).join(" · ") || "Raspberry Pi";
  ui.rpiHostname.textContent = data.hostname || "--";
  ui.rpiModel.textContent = data.model || "--";
  ui.rpiOs.textContent = data.os || "--";
  ui.rpiKernel.textContent = data.kernel || "--";
  ui.rpiUptime.textContent =
    data.uptimeS != null ? formatUptime(data.uptimeS * 1000) : "--";

  const load = data.loadAverage;
  ui.rpiLoad.textContent =
    Array.isArray(load) && load.length === 3
      ? load.map((value) => Number(value).toFixed(2)).join(" / ")
      : "--";

  const cpu = [];
  if (data.cores != null) cpu.push(`${data.cores} cores`);
  cpu.push(
    data.cpuUsagePercent != null
      ? `${Number(data.cpuUsagePercent).toFixed(0)} %`
      : "usage --",
  );
  ui.rpiCpu.textContent = cpu.join(" · ");

  if (data.temperatureC != null) {
    const temperature = Number(data.temperatureC);
    ui.rpiTemperature.textContent = `${temperature.toFixed(1)} °C`;
    ui.rpiTemperature.className =
      temperature >= 80 ? "bad-text" : temperature >= 70 ? "warn-text" : "";
  } else {
    ui.rpiTemperature.textContent = "--";
    ui.rpiTemperature.className = "";
  }

  ui.rpiMemory.textContent = rpiUsage(
    rpiKbToBytes(data.memoryUsedKb),
    rpiKbToBytes(data.memoryTotalKb),
    rpiKbToBytes(data.memoryAvailableKb),
  );
  ui.rpiSwap.textContent =
    data.swapTotalKb === 0
      ? "none"
      : rpiUsage(
          rpiKbToBytes(data.swapUsedKb),
          rpiKbToBytes(data.swapTotalKb),
        );
  ui.rpiDisk.textContent = rpiUsage(
    data.diskUsedBytes,
    data.diskTotalBytes,
    data.diskAvailableBytes,
  );
  if (!rpiShutdownRefused) {
    ui.rpiError.textContent = "";
    ui.rpiError.className = "muted small";
  }
}

function rpiKbToBytes(kb) {
  return kb == null ? null : Number(kb) * 1024;
}

function formatRpiBytes(bytes) {
  if (bytes == null) return "--";
  if (bytes < 1024 * 1024) return formatBytes(bytes);
  if (bytes < 1024 ** 3) return `${(bytes / 1024 ** 2).toFixed(1)} MB`;
  return `${(bytes / 1024 ** 3).toFixed(1)} GB`;
}

function rpiUsage(used, total, available) {
  if (used == null || total == null) return "--";
  const percent = total > 0 ? ` · ${Math.round((used / total) * 100)}%` : "";
  const free =
    available != null ? ` · ${formatRpiBytes(available)} free` : "";
  return `${formatRpiBytes(used)} / ${formatRpiBytes(total)}${percent}${free}`;
}

function clearRpiReadings() {
  for (const element of [
    ui.rpiHostname,
    ui.rpiModel,
    ui.rpiOs,
    ui.rpiKernel,
    ui.rpiUptime,
    ui.rpiLoad,
    ui.rpiCpu,
    ui.rpiTemperature,
    ui.rpiMemory,
    ui.rpiSwap,
    ui.rpiDisk,
  ]) {
    element.textContent = "--";
    element.className = "";
  }
}

function setRpiBadge(state) {
  ui.rpiState.textContent = state === "ok" ? "ok" : state === "error" ? "error" : "--";
  ui.rpiState.className =
    "badge" + (state === "ok" ? " on" : state === "error" ? " bad" : "");
}

async function shutdownRpi() {
  if (rpiShutdownBusy) return;
  if (
    !window.confirm(
      "Power off the Raspberry Pi?\n\nThe mission service and web UI will stop until the Pi is powered back on.",
    )
  ) {
    return;
  }
  rpiShutdownBusy = true;
  rpiShutdownRefused = false;
  ui.rpiShutdown.disabled = true;
  ui.rpiStatus.textContent = "shutting down…";
  ui.rpiStatus.className = "muted small";
  ui.rpiError.textContent = "";
  ui.rpiError.className = "muted small";
  try {
    await api("/api/rpi/shutdown", { method: "POST" });
    rpiShutdownRequested = true;
    ui.rpiStatus.textContent = "shutdown requested; the Pi is going down";
    ui.rpiStatus.className = "muted small warn-text";
  } catch (error) {
    if (error.message !== "unauthorized") {
      rpiShutdownRefused = true;
      ui.rpiStatus.textContent = "shutdown refused";
      ui.rpiStatus.className = "muted small bad-text";
      ui.rpiError.textContent = error.message;
      ui.rpiError.className = "muted small bad-text";
    }
  } finally {
    rpiShutdownBusy = false;
    ui.rpiShutdown.disabled = false;
  }
}

// ----------------------------------------------------------------- devices

function updateDevicesButtons() {
  const busy = devicesScanInFlight || devicesGaugeInFlight;
  ui.devicesScan.disabled = busy;
  ui.devicesGaugeTest.disabled = busy;
}

async function scanDevices() {
  if (!loggedIn || devicesScanInFlight || devicesGaugeInFlight) return;
  devicesScanInFlight = true;
  updateDevicesButtons();
  ui.devicesStatus.textContent = "scanning buses…";
  ui.devicesStatus.className = "muted small";
  ui.devicesError.textContent = "";
  ui.devicesError.className = "muted small bad-text";
  try {
    renderDevices(await api("/api/devices/scan", { method: "POST" }));
  } catch (error) {
    if (error.message !== "unauthorized") {
      setDevicesBadge("error");
      ui.devicesSummary.textContent = "bus scan failed";
      ui.devicesBuses.replaceChildren();
      ui.devicesStatus.textContent = "failed";
      ui.devicesStatus.className = "muted small bad-text";
      ui.devicesError.textContent = error.message;
      ui.devicesError.className = "muted small bad-text";
    }
  } finally {
    devicesScanInFlight = false;
    updateDevicesButtons();
  }
}

function devicesItem(labelText, detailText, statusText, statusClass) {
  const row = document.createElement("div");
  row.className = "devices-item";
  const main = document.createElement("div");
  main.className = "devices-item-main";
  const label = document.createElement("span");
  label.className = "devices-item-label";
  label.textContent = labelText;
  main.append(label);
  if (detailText) {
    const detail = document.createElement("span");
    detail.className = "devices-item-detail";
    detail.textContent = detailText;
    main.append(detail);
  }
  row.append(main);
  if (statusText) {
    const status = document.createElement("b");
    status.className = "devices-item-status " + (statusClass || "");
    status.textContent = statusText;
    row.append(status);
  }
  return row;
}

function devicesExpectedList(expected) {
  const list = document.createElement("div");
  list.className = "devices-items";
  for (const item of expected || []) {
    const configured = item.configured !== false;
    const present = item.present === true;
    const state = !configured
      ? ["disabled", "muted"]
      : present
        ? ["present", "good-text"]
        : ["missing", "bad-text"];
    list.append(
      devicesItem(
        `${item.name} · ${item.target}`,
        item.detail || "",
        state[0],
        state[1],
      ),
    );
  }
  return list;
}

function devicesNote(text, cls) {
  const note = document.createElement("p");
  note.className = "devices-note " + (cls || "muted");
  note.textContent = text;
  return note;
}

function devicesBus(title, report, body) {
  const section = document.createElement("div");
  section.className = "devices-bus";
  const head = document.createElement("div");
  head.className = "devices-bus-head";
  const name = document.createElement("b");
  name.textContent = title;
  const state = document.createElement("span");
  state.className =
    "devices-bus-state " + (report.available ? "good-text" : "bad-text");
  state.textContent = report.available ? "available" : "unavailable";
  head.append(name, state);
  section.append(head);
  if (report.expected && report.expected.length) {
    section.append(devicesExpectedList(report.expected));
  }
  if (report.error) {
    section.append(devicesNote(report.error, "bad-text"));
  }
  if (body) section.append(body);
  return section;
}

function renderDevices(data) {
  const buses = [data.i2c || {}, data.oneWire || {}, data.usb || {}, data.uart || {}];
  const expected = buses.flatMap((bus) => bus.expected || []);
  const configured = expected.filter((item) => item.configured !== false);
  const missing = configured.filter((item) => item.present !== true);
  const available = buses.filter((bus) => bus.available === true).length;
  setDevicesBadge(missing.length ? "warn" : "ok");
  const presentCount = configured.length - missing.length;
  const parts = [
    `${presentCount}/${configured.length} expected present`,
    `${available}/4 buses available`,
    `${data.durationMs ?? 0} ms`,
  ];
  if (missing.length) {
    parts.push("missing: " + missing.map((item) => item.name).join(", "));
  }
  ui.devicesSummary.textContent = parts.join(" · ");
  ui.devicesStatus.textContent =
    data.scannedAtMs != null
      ? `scanned ${new Date(data.scannedAtMs).toLocaleTimeString()}`
      : "scanned";
  ui.devicesStatus.className = "muted small";
  ui.devicesError.textContent = "";
  ui.devicesError.className = "muted small bad-text";

  const fragment = document.createDocumentFragment();

  const i2c = data.i2c || {};
  const i2cBody = document.createDocumentFragment();
  for (const bus of i2c.buses || []) {
    const addresses = bus.addresses || [];
    i2cBody.append(
      devicesItem(
        bus.name ? `${bus.device} · ${bus.name}` : bus.device,
        bus.error || "",
        `${addresses.length} address${addresses.length === 1 ? "" : "es"}`,
        bus.error ? "bad-text" : "muted",
      ),
    );
    for (const address of addresses) {
      const hex = `0x${Number(address.address).toString(16).padStart(2, "0")}`;
      i2cBody.append(
        devicesItem(
          address.name ? `${hex} · ${address.name}` : hex,
          "",
          "",
          "",
        ),
      );
    }
  }
  fragment.append(devicesBus("I2C", i2c, i2cBody));

  const oneWire = data.oneWire || {};
  const oneWireBody = document.createDocumentFragment();
  for (const master of oneWire.masters || []) {
    oneWireBody.append(devicesItem(master, "bus master", "", ""));
  }
  for (const device of oneWire.devices || []) {
    oneWireBody.append(
      devicesItem(device.id, `family ${device.family}`, "", ""),
    );
  }
  if (
    oneWire.available &&
    !(oneWire.devices || []).length &&
    !(oneWire.masters || []).length
  ) {
    oneWireBody.append(devicesNote("no 1-Wire devices found", "muted"));
  } else if (oneWire.available && !(oneWire.devices || []).length) {
    oneWireBody.append(devicesNote("no 1-Wire slaves on the bus", "muted"));
  }
  fragment.append(devicesBus("1-Wire", oneWire, oneWireBody));

  const usb = data.usb || {};
  const usbBody = document.createDocumentFragment();
  for (const device of usb.devices || []) {
    const detail = [
      `bus ${device.bus}`,
      device.manufacturer,
      device.serial ? `serial ${device.serial}` : "",
      device.speedMbps != null ? `${Number(device.speedMbps).toFixed(0)} Mbps` : "",
    ]
      .filter(Boolean)
      .join(" · ");
    usbBody.append(
      devicesItem(
        `${device.vendorId}:${device.productId} · ${device.name}`,
        detail,
        "",
        "",
      ),
    );
  }
  if (usb.available && !(usb.devices || []).length) {
    usbBody.append(devicesNote("no USB devices found", "muted"));
  }
  fragment.append(devicesBus("USB", usb, usbBody));

  const uart = data.uart || {};
  const uartBody = document.createDocumentFragment();
  for (const port of uart.ports || []) {
    uartBody.append(
      devicesItem(
        port.device,
        port.driver ? `driver ${port.driver}` : "",
        "",
        "",
      ),
    );
  }
  if (uart.available && !(uart.ports || []).length) {
    uartBody.append(devicesNote("no serial ports found", "muted"));
  }
  fragment.append(devicesBus("UART", uart, uartBody));

  ui.devicesBuses.replaceChildren(fragment);
}

function setDevicesBadge(state) {
  ui.devicesState.textContent =
    state === "ok"
      ? "ok"
      : state === "warn"
        ? "missing"
        : state === "error"
          ? "error"
          : "--";
  ui.devicesState.className =
    "badge" +
    (state === "ok"
      ? " on"
      : state === "warn"
        ? " warn"
        : state === "error"
          ? " bad"
          : "");
}

async function testGaugeStability() {
  if (!loggedIn || devicesScanInFlight || devicesGaugeInFlight) return;
  devicesGaugeInFlight = true;
  updateDevicesButtons();
  ui.devicesGaugeBadge.textContent = "testing";
  ui.devicesGaugeBadge.className = "badge";
  ui.devicesGaugeSummary.textContent = "Testing BQ34Z100-G1 I2C reads…";
  ui.devicesGaugeSummary.className = "muted small";
  try {
    renderGaugeStability(await api("/api/devices/gauge-stability", { method: "POST" }));
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.devicesGaugeBadge.textContent = "error";
      ui.devicesGaugeBadge.className = "badge bad";
      ui.devicesGaugeSummary.textContent = error.message;
      ui.devicesGaugeSummary.className = "muted small bad-text";
      clearGaugeStabilityReadings();
    }
  } finally {
    devicesGaugeInFlight = false;
    updateDevicesButtons();
  }
}

function clearGaugeStabilityReadings() {
  for (const element of [
    ui.devicesGaugeReads,
    ui.devicesGaugeLatency,
    ui.devicesGaugeVoltage,
    ui.devicesGaugeErrors,
  ]) {
    element.textContent = "--";
    element.className = "";
  }
}

function renderGaugeStability(data) {
  const verdict = data.verdict || "no-link";
  const labels = {
    stable: "stable",
    unstable: "unstable",
    "no-link": "no link",
    disabled: "disabled",
  };
  const badgeClass =
    verdict === "stable"
      ? " on"
      : verdict === "unstable"
        ? " warn"
        : verdict === "no-link"
          ? " bad"
          : "";
  ui.devicesGaugeBadge.textContent = labels[verdict] || verdict;
  ui.devicesGaugeBadge.className = "badge" + badgeClass;
  const address = `0x${Number(data.address || 0).toString(16).padStart(2, "0")}`;
  ui.devicesGaugeSummary.textContent = [
    data.device || "--",
    address,
    data.summary,
  ]
    .filter(Boolean)
    .join(" · ");
  ui.devicesGaugeSummary.className =
    "muted small" +
    (verdict === "stable"
      ? ""
      : verdict === "unstable"
        ? " warn-text"
        : verdict === "disabled"
          ? ""
          : " bad-text");

  if (data.attempts > 0) {
    ui.devicesGaugeReads.textContent = `${data.successes}/${data.attempts} OK (${Number(
      data.successPercent || 0,
    ).toFixed(1)}%)`;
  } else {
    ui.devicesGaugeReads.textContent = data.enabled ? "0 attempts" : "disabled";
  }
  if (data.minMs != null && data.avgMs != null && data.maxMs != null) {
    ui.devicesGaugeLatency.textContent = `${Number(data.minMs).toFixed(2)} / ${Number(
      data.avgMs,
    ).toFixed(2)} / ${Number(data.maxMs).toFixed(2)} ms`;
  } else {
    ui.devicesGaugeLatency.textContent = "--";
  }
  ui.devicesGaugeVoltage.textContent =
    data.lastVoltageMv != null
      ? `${(Number(data.lastVoltageMv) / 1000).toFixed(2)} V`
      : "--";
  const errors = data.errors || [];
  ui.devicesGaugeErrors.textContent = errors.length
    ? errors.map((entry) => `${entry.count}× ${entry.message}`).join("; ")
    : data.enabled
      ? "none"
      : "--";
  ui.devicesGaugeErrors.className = errors.length ? "bad-text" : "";
}

// ----------------------------------------------------------------- network

async function refreshInterfaces() {
  if (!loggedIn) return;
  try {
    const data = await api("/api/network");
    const interfaces = data.interfaces || [];
    const wifiLabel = wifiSummary(data.wifi);
    const apIface = interfaces.find((iface) => iface.name === data.apInterface);
    const apLabel = apIface
      ? `AP ${data.apSsid || apIface.name}${apIface.channel != null ? ` · ch ${apIface.channel}` : ""}`
      : "";
    const ethernet = interfaces.find((iface) => iface.name.startsWith("eth") && iface.ipv4);
    const summary = [
      wifiLabel,
      apLabel,
      ethernet ? `Ethernet ${ethernet.ipv4}` : "",
    ].filter(Boolean);
    ui.netSummary.textContent = summary.length ? summary.join(" · ") : "no active network";
    ui.netSummary.className =
      "net-summary small " +
      (data.wifi && data.wifi.signal != null ? signalClass(data.wifi.signal) : "");
    renderNetworkHeadSummary(networkHeadParts(data, interfaces));

    const fragment = document.createDocumentFragment();
    for (const iface of interfaces) {
      const row = document.createElement("div");
      row.className = "iface";
      const name = document.createElement("b");
      name.textContent = iface.name;
      const address = document.createElement("span");
      address.className = "addr";
      const wifi = iface.name === "wlan0" ? wifiDetail(data.wifi) : "";
      const channel = iface.channel != null ? `ch ${iface.channel}` : "";
      const signal = iface.signal != null ? `${iface.signal}%` : "";
      address.textContent = [iface.state, iface.ipv4, wifi || iface.connection, channel, signal]
        .filter(Boolean)
        .join(" · ");
      const mac = document.createElement("span");
      mac.className = "addr";
      mac.textContent = iface.mac;
      if (iface.signal != null) mac.className += " " + signalClass(iface.signal);
      row.append(name, address, mac);
      fragment.append(row);
    }
    if (!fragment.childNodes.length) {
      const empty = document.createElement("p");
      empty.className = "muted small";
      empty.textContent = data.error || "no NetworkManager interfaces";
      fragment.append(empty);
    }
    ui.interfaces.replaceChildren(fragment);
    renderClients(data);
    renderProfiles(data.profiles || []);
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.netStatus.textContent = error.message;
      ui.netHeadSummary.textContent = "error";
    }
  }
}

function networkHeadParts(data, interfaces) {
  const wifi = data.wifi;
  const apIface = interfaces.find((iface) => iface.name === data.apInterface);
  const primary = (data.clients || [])[0];
  const channel =
    apIface && apIface.channel != null
      ? apIface.channel
      : wifi && wifi.channel != null
        ? wifi.channel
        : null;
  const signalPart = (signal) => ({
    text: `${signal}% signal`,
    className: signalClass(signal) || "good-text",
  });
  if (primary) {
    const parts = [];
    if (channel != null) parts.push({ text: `ch ${channel}` });
    if (wifi && wifi.mode === "station") {
      parts.push({
        text: `uplink ${wifi.ssid || "Wi-Fi"}`,
        className: "accent-text",
      });
      if (wifi.signal != null) parts.push(signalPart(wifi.signal));
    }
    if (parts.length) return parts;
  }
  if (wifi) {
    const label = wifi.ssid || (wifi.mode === "station" ? "Wi-Fi" : "access point");
    const parts = [
      {
        text: wifi.mode === "station" ? `uplink ${label}` : label,
        className: "accent-text",
      },
    ];
    if (wifi.channel != null) parts.push({ text: `ch ${wifi.channel}` });
    if (wifi.signal != null) parts.push(signalPart(wifi.signal));
    return parts;
  }
  const ethernet = interfaces.find(
    (iface) => iface.name.startsWith("eth") && iface.ipv4,
  );
  if (ethernet) return [{ text: `Ethernet ${ethernet.ipv4}` }];
  return [{ text: data.error || "no active network" }];
}

function renderNetworkHeadSummary(parts) {
  const fragment = document.createDocumentFragment();
  parts.forEach((part, index) => {
    if (index) {
      const separator = document.createElement("span");
      separator.textContent = " · ";
      fragment.append(separator);
    }
    const value = document.createElement("span");
    value.textContent = part.text;
    if (part.className) value.className = part.className;
    fragment.append(value);
  });
  ui.netHeadSummary.replaceChildren(fragment);
}

function wifiSummary(wifi) {
  if (!wifi) return "";
  const role = wifi.mode === "access-point" ? "access point" : "station";
  const parts = [`Wi-Fi ${role}`];
  if (wifi.ssid) parts.push(wifi.ssid);
  if (wifi.channel != null) parts.push(`ch ${wifi.channel}`);
  if (wifi.signal != null) parts.push(`${wifi.signal}% signal`);
  if (wifi.rssiDbm != null) parts.push(`${wifi.rssiDbm} dBm`);
  return parts.join(" · ");
}

function wifiDetail(wifi) {
  if (!wifi) return "";
  const parts = [wifi.mode === "access-point" ? "AP" : "station"];
  if (wifi.ssid) parts.push(wifi.ssid);
  return parts.join(" ");
}

function renderClients(data) {
  const clients = data.clients || [];
  ui.apClientsCount.textContent = data.apInterface
    ? `${clients.length} on ${data.apInterface}`
    : "no access point";
  const fragment = document.createDocumentFragment();
  if (!clients.length) {
    const empty = document.createElement("p");
    empty.className = "muted small";
    empty.textContent = data.apInterface
      ? "no clients associated"
      : "the access point is not running";
    fragment.append(empty);
  }
  for (const client of clients) {
    const row = document.createElement("div");
    row.className = "client";
    const address = document.createElement("b");
    const clientName = client.hostname || client.ip;
    address.textContent = clientName || "no lease";
    address.className = clientName ? "" : "muted";
    const mac = document.createElement("span");
    mac.className = "addr";
    mac.textContent =
      client.hostname && client.ip ? `${client.ip} · ${client.mac}` : client.mac;
    const signal = document.createElement("span");
    signal.className = "addr " + signalClass(client.signalPercent);
    const rate = client.rxBitrateMbps != null ? ` · ${client.rxBitrateMbps} Mb/s` : "";
    signal.textContent = `${client.signalPercent}% · ${client.rssiDbm} dBm${rate}`;
    const connected = document.createElement("span");
    connected.className = "addr";
    connected.textContent =
      client.connectedSeconds != null ? formatDuration(client.connectedSeconds) : "";
    row.append(address, mac, signal, connected);
    fragment.append(row);
  }
  ui.apClients.replaceChildren(fragment);
}

function renderProfiles(profiles) {
  ui.profiles.replaceChildren();
  ui.profilesStatus.textContent = profiles.length ? `${profiles.length} saved` : "none saved";
  if (!profiles.length) {
    const empty = document.createElement("p");
    empty.className = "muted small";
    empty.textContent = "No saved station profiles. Connect to a network to add one.";
    ui.profiles.append(empty);
    return;
  }
  const fragment = document.createDocumentFragment();
  for (const profile of profiles) {
    const row = document.createElement("div");
    row.className = "profile";
    const info = document.createElement("div");
    info.className = "profile-info";
    const ssid = document.createElement("b");
    ssid.textContent = profile.ssid;
    info.append(ssid);
    if (profile.active) {
      const badge = document.createElement("span");
      badge.className = "badge on";
      badge.textContent = "active";
      info.append(badge);
    }
    const meta = document.createElement("span");
    meta.className = "muted small";
    const used =
      profile.lastUsed != null
        ? "last used " + new Date(profile.lastUsed * 1000).toLocaleString()
        : "never used";
    meta.textContent = [profile.name, used, profile.autoconnect ? "autoconnect" : ""]
      .filter(Boolean)
      .join(" · ");
    info.append(meta);

    const actions = document.createElement("div");
    actions.className = "profile-actions";
    const switchButton = document.createElement("button");
    switchButton.type = "button";
    switchButton.className = "ghost small";
    switchButton.textContent = profile.active ? "Connected" : "Switch";
    switchButton.disabled = profile.active;
    switchButton.dataset.action = "activate";
    switchButton.dataset.uuid = profile.uuid;
    switchButton.dataset.ssid = profile.ssid;
    const deleteButton = document.createElement("button");
    deleteButton.type = "button";
    deleteButton.className = "ghost small danger-text";
    deleteButton.textContent = "Delete";
    deleteButton.disabled = profile.active;
    deleteButton.title = profile.active ? "Switch to another network first" : "";
    deleteButton.dataset.action = "delete";
    deleteButton.dataset.uuid = profile.uuid;
    deleteButton.dataset.ssid = profile.ssid;
    actions.append(switchButton, deleteButton);
    row.append(info, actions);
    fragment.append(row);
  }
  ui.profiles.append(fragment);
}

function formatDuration(seconds) {
  if (seconds < 60) return `${seconds}s`;
  if (seconds < 3600) return `${Math.floor(seconds / 60)}m`;
  return `${Math.floor(seconds / 3600)}h ${Math.floor((seconds % 3600) / 60)}m`;
}

function signalClass(signal) {
  if (signal >= 60) return "";
  return signal >= 35 ? "warn-text" : "bad-text";
}

function renderNetworkOptions(networks) {
  ui.netList.replaceChildren();
  const placeholder = document.createElement("option");
  placeholder.value = "";
  placeholder.textContent = networks.length ? "Select a network" : "No networks found";
  ui.netList.append(placeholder);
  for (const network of networks) {
    const option = document.createElement("option");
    option.value = network.ssid;
    const channel = network.channel != null ? ` · ch ${network.channel}` : "";
    option.textContent =
      `${network.ssid} · ${network.signal}% · ${network.security || "open"}${channel}`;
    ui.netList.append(option);
  }
}

async function scanNetworks() {
  ui.netScan.disabled = true;
  ui.netStatus.textContent = "scanning…";
  try {
    const networks = await api("/api/network/scan", { method: "POST" });
    renderNetworkOptions(networks);
    ui.netStatus.textContent = `${networks.length} network(s)`;
  } catch (error) {
    if (error.message !== "unauthorized") ui.netStatus.textContent = error.message;
  } finally {
    ui.netScan.disabled = false;
  }
}

// --------------------------------------------------- Wi-Fi channel diagnostics

function diagValue(value, unit = "", digits = 0) {
  if (value == null || !Number.isFinite(Number(value))) return "—";
  return `${Number(value).toFixed(digits)}${unit}`;
}

function diagBytes(bytes) {
  if (bytes == null || !Number.isFinite(Number(bytes))) return "—";
  const units = ["B", "KiB", "MiB", "GiB", "TiB"];
  let value = Number(bytes);
  let unit = 0;
  while (value >= 1024 && unit < units.length - 1) {
    value /= 1024;
    unit += 1;
  }
  return `${unit === 0 || value >= 100 ? value.toFixed(0) : value.toFixed(1)} ${units[unit]}`;
}

function diagRate(bytesPerSecond) {
  if (bytesPerSecond == null || !Number.isFinite(Number(bytesPerSecond))) return "—";
  return `${diagBytes(Number(bytesPerSecond))}/s`;
}

function diagPps(packetsPerSecond) {
  if (packetsPerSecond == null || !Number.isFinite(Number(packetsPerSecond))) return "—";
  const value = Number(packetsPerSecond);
  return `${value >= 100 ? value.toFixed(0) : value.toFixed(1)} pps`;
}

function diagMbps(value) {
  return diagValue(value, " Mb/s", 1);
}

function diagDbm(value) {
  return value == null ? "—" : `${value} dBm`;
}

function diagPercent(value) {
  return value == null ? "—" : `${Math.round(Number(value))}%`;
}

function diagMhz(value) {
  return value == null ? "—" : `${value} MHz`;
}

function diagChannel(channel, band, width) {
  if (channel == null) return "—";
  const parts = [`ch ${channel}`];
  if (band) parts.push(band);
  if (width != null) parts.push(`${width} MHz`);
  return parts.join(" · ");
}

function diagLastSeen(ms) {
  if (ms == null || !Number.isFinite(Number(ms))) return "";
  const value = Math.max(0, Number(ms));
  if (value < 1000) return `${Math.round(value)} ms ago`;
  if (value < 60000) return `${(value / 1000).toFixed(1)} s ago`;
  if (value < 3600000) return `${Math.floor(value / 60000)} min ago`;
  return `${Math.floor(value / 3600000)} h ago`;
}

function diagRow(container, label, value, className) {
  const row = document.createElement("div");
  row.className = "mb-row";
  const key = document.createElement("span");
  key.textContent = label;
  const val = document.createElement("b");
  val.textContent = value == null || value === "" ? "—" : String(value);
  if (className) val.className = className;
  row.append(key, val);
  container.append(row);
}

function diagEmpty(container, text) {
  const empty = document.createElement("p");
  empty.className = "muted small";
  empty.textContent = text;
  container.append(empty);
}

function diagQualityClass(quality) {
  if (quality === "good") return "good-text";
  if (quality === "fair") return "warn-text";
  if (quality === "poor") return "bad-text";
  return "muted";
}

function diagBadgeClass(quality) {
  if (quality === "good") return "badge on";
  if (quality === "fair") return "badge warn";
  if (quality === "poor") return "badge bad";
  return "badge";
}

async function refreshWifiDiagnostics() {
  if (!loggedIn || wifiDiagInFlight) return;
  wifiDiagInFlight = true;
  try {
    const data = await api("/api/network/diagnostics");
    renderWifiDiagnostics(data);
    ui.wifiDiagError.textContent = data.error || "";
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.wifiDiagBadge.textContent = "error";
      ui.wifiDiagBadge.className = "badge bad";
      ui.wifiDiagError.textContent = error.message;
    }
  } finally {
    wifiDiagInFlight = false;
  }
}

async function rescanWifiDiagnostics() {
  if (wifiDiagRescanning) return;
  wifiDiagRescanning = true;
  ui.wifiDiagRescan.disabled = true;
  ui.wifiDiagSummary.textContent = "active scan running…";
  try {
    const networks = await api("/api/network/scan", { method: "POST" });
    renderNetworkOptions(networks);
    ui.netStatus.textContent = `${networks.length} network(s)`;
    await refreshInterfaces();
    await refreshWifiDiagnostics();
  } catch (error) {
    if (error.message !== "unauthorized") ui.wifiDiagError.textContent = error.message;
  } finally {
    wifiDiagRescanning = false;
    ui.wifiDiagRescan.disabled = false;
  }
}

async function monitorScanWifiDiagnostics() {
  if (wifiDiagMonitorScanning) return;
  wifiDiagMonitorScanning = true;
  ui.wifiDiagMonitor.disabled = true;
  ui.wifiDiagMonitorStatus.textContent = "monitor scan running…";
  try {
    const data = await api("/api/network/diagnostics/monitor-scan", { method: "POST" });
    renderWifiDiagnostics(data);
    ui.wifiDiagError.textContent = data.error || "";
  } catch (error) {
    if (error.message !== "unauthorized") ui.wifiDiagError.textContent = error.message;
    await refreshWifiDiagnostics();
  } finally {
    wifiDiagMonitorScanning = false;
    ui.wifiDiagMonitor.disabled = false;
  }
}

function renderWifiMonitorStatus(monitor) {
  const supported =
    Boolean(monitor?.available) || Boolean(monitor?.scanning) || wifiDiagMonitorScanning;
  ui.wifiDiagMonitor.hidden = !supported;
  ui.wifiDiagMonitorStatus.hidden = !supported;
  ui.wifiDiagMonitorHint.hidden = !supported;
  if (!supported) {
    ui.wifiDiagMonitorStatus.textContent = "";
    ui.wifiDiagMonitorStatus.title = monitor?.error || "";
    return;
  }
  const scan = monitor?.scan || null;
  if (monitor?.scanning || wifiDiagMonitorScanning) {
    ui.wifiDiagMonitorStatus.textContent = `capturing on ${monitor?.interface || "monitor"}…`;
    ui.wifiDiagMonitorStatus.className = "muted small";
    return;
  }
  const parts = [`monitor ${monitor?.interface}`];
  if (monitor?.sharedRadio) parts.push("current channel only");
  if (scan) {
    const clients = (scan.clients || []).length;
    const channels = (scan.channels || []).join(",") || "—";
    parts.push(
      `${clients} client(s)`,
      `${scan.frames} frame(s)`,
      `ch ${channels}`,
      `${diagLastSeen(scan.ageMs)}`,
    );
  } else {
    parts.push("no scan yet");
  }
  if (monitor?.lastScanError) parts.push("last scan failed");
  ui.wifiDiagMonitorStatus.textContent = parts.join(" · ");
  ui.wifiDiagMonitorStatus.className = monitor?.lastScanError ? "small warn-text" : "muted small";
  ui.wifiDiagMonitorStatus.title = monitor?.lastScanError || monitor?.error || "";
}

function renderWifiDiagnostics(data) {
  const summary = data.interference || null;
  const link = data.uplink || null;
  const radios = data.radios || [];
  const stations = data.stations || [];
  const nearby = data.nearby || [];
  const traffic = data.traffic || [];
  const issues = data.issues || [];
  const quality = summary ? summary.quality : data.available ? "unknown" : "offline";
  const qualityLabel =
    quality === "unknown" ? "no link" : quality === "offline" ? "offline" : quality;
  ui.wifiDiagBadge.textContent = qualityLabel;
  ui.wifiDiagBadge.className = diagBadgeClass(quality);

  const summaryParts = [];
  if (summary) {
    summaryParts.push(
      `channel ${summary.channel} · ${summary.band} · ${summary.widthMhz} MHz`,
    );
    summaryParts.push(`quality ${summary.quality}`);
    if (summary.busyPercent != null) summaryParts.push(`busy ${diagPercent(summary.busyPercent)}`);
    if (summary.overlappingCount) {
      summaryParts.push(`${summary.overlappingCount} overlapping AP(s)`);
    }
    if (summary.recommendedChannel != null) {
      summaryParts.push(`quietest estimate ch ${summary.recommendedChannel}`);
    }
  } else if (data.available) {
    summaryParts.push("no active Wi-Fi channel reported");
  } else {
    summaryParts.push(data.error || "no Wi-Fi diagnostics available");
  }
  ui.wifiDiagSummary.textContent = summaryParts.join(" · ");

  renderWifiLink(data, link, radios);
  renderWifiInterference(summary, radios, data.survey || []);
  renderWifiTraffic(traffic);
  renderWifiRadios(radios, data.bluetooth || null);
  renderWifiMonitorStatus(data.monitor || null);
  if (ui.wifiDiagMonitor.hidden) ui.wifiDiagMonitor.disabled = false;
  else ui.wifiDiagMonitor.disabled = wifiDiagMonitorScanning || Boolean(data.monitor?.scanning);
  renderWifiAccessPoints(nearby, stations, radios, link, data.monitor || null);
  renderWifiIssues(issues);
}

function renderWifiLink(data, link, radios) {
  ui.wifiDiagLink.replaceChildren();
  const activeRadio =
    radios.find((radio) => radio.mode === "access-point") || radios[0] || null;
  if (link) {
    ui.wifiDiagLinkStatus.textContent = "uplink";
    diagRow(ui.wifiDiagLink, "role", `station uplink${link.interface ? ` (${link.interface})` : ""}`);
    diagRow(ui.wifiDiagLink, "ssid", link.ssid || "(hidden)");
    diagRow(ui.wifiDiagLink, "bssid", link.bssid || "—");
    diagRow(
      ui.wifiDiagLink,
      "channel",
      diagChannel(link.channel, link.band, link.widthMhz),
    );
    diagRow(
      ui.wifiDiagLink,
      "frequency",
      link.centerFrequencyMhz != null && link.widthMhz > 20
        ? `${diagMhz(link.frequencyMhz)} (center ${diagMhz(link.centerFrequencyMhz)})`
        : diagMhz(link.frequencyMhz),
    );
    const signalText =
      link.rssiDbm != null
        ? `${link.rssiDbm} dBm${link.signalPercent != null ? ` (${link.signalPercent}%)` : ""}`
        : "—";
    diagRow(ui.wifiDiagLink, "signal", signalText, diagQualityClass(data.interference?.quality));
    diagRow(
      ui.wifiDiagLink,
      "noise / SNR",
      link.noiseDbm != null
        ? `${link.noiseDbm} dBm${link.rssiDbm != null ? ` / ${link.rssiDbm - link.noiseDbm} dB` : ""}`
        : "—",
    );
    const rxDetail = link.rxBitrateDetail ? ` · ${link.rxBitrateDetail}` : "";
    const txDetail = link.txBitrateDetail ? ` · ${link.txBitrateDetail}` : "";
    diagRow(ui.wifiDiagLink, "rx rate", `${diagMbps(link.rxBitrateMbps)}${rxDetail}`);
    diagRow(ui.wifiDiagLink, "tx rate", `${diagMbps(link.txBitrateMbps)}${txDetail}`);
    diagRow(ui.wifiDiagLink, "expected throughput", diagMbps(link.expectedThroughputMbps));
    diagRow(
      ui.wifiDiagLink,
      "connected",
      link.connectedSeconds != null ? formatDuration(link.connectedSeconds) : "—",
    );
    diagRow(
      ui.wifiDiagLink,
      "inactive",
      link.inactiveMs != null ? `${diagValue(link.inactiveMs / 1000, " s", 1)}` : "—",
    );
    const retryText =
      link.txRetries != null
        ? `${link.txRetries}${link.txPackets ? ` (${diagValue((link.txRetries / link.txPackets) * 100, "%", 1)})` : ""}`
        : "—";
    diagRow(ui.wifiDiagLink, "tx retries", retryText);
    const failedText =
      link.txFailed != null
        ? `${link.txFailed}${link.txPackets ? ` (${diagValue((link.txFailed / link.txPackets) * 100, "%", 2)})` : ""}`
        : "—";
    diagRow(ui.wifiDiagLink, "tx failed", failedText);
    diagRow(
      ui.wifiDiagLink,
      "link traffic",
      `RX ${diagBytes(link.rxBytes)} · TX ${diagBytes(link.txBytes)}`,
    );
    diagRow(
      ui.wifiDiagLink,
      "link packets",
      `RX ${diagValue(link.rxPackets)} · TX ${diagValue(link.txPackets)}`,
    );
  } else if (activeRadio) {
    ui.wifiDiagLinkStatus.textContent =
      activeRadio.mode === "access-point" ? "access point" : activeRadio.mode || "radio";
    diagRow(
      ui.wifiDiagLink,
      "role",
      `${activeRadio.mode === "access-point" ? "access point" : activeRadio.mode} (${activeRadio.interface})`,
    );
    diagRow(ui.wifiDiagLink, "ssid", activeRadio.ssid || "(hidden)");
    diagRow(ui.wifiDiagLink, "bssid", activeRadio.mac || "—");
    diagRow(
      ui.wifiDiagLink,
      "channel",
      diagChannel(activeRadio.channel, activeRadio.band, activeRadio.widthMhz),
    );
    diagRow(
      ui.wifiDiagLink,
      "frequency",
      activeRadio.centerFrequencyMhz != null && activeRadio.widthMhz > 20
        ? `${diagMhz(activeRadio.frequencyMhz)} (center ${diagMhz(activeRadio.centerFrequencyMhz)})`
        : diagMhz(activeRadio.frequencyMhz),
    );
    diagRow(ui.wifiDiagLink, "tx power", diagDbm(activeRadio.txPowerDbm));
    diagRow(
      ui.wifiDiagLink,
      "power save",
      activeRadio.powerSave == null ? "—" : activeRadio.powerSave ? "on" : "off",
    );
    diagRow(ui.wifiDiagLink, "clients", diagValue(data.stations?.filter((s) => s.role === "client").length));
  } else {
    ui.wifiDiagLinkStatus.textContent = "no link";
    diagEmpty(ui.wifiDiagLink, "no station uplink or access point radio reported");
  }
}

function renderWifiInterference(summary, radios, survey) {
  ui.wifiDiagInterference.replaceChildren();
  if (!summary) {
    diagEmpty(
      ui.wifiDiagInterference,
      survey.length
        ? "channel survey available, but no active channel to score"
        : "no active channel or channel survey available",
    );
    return;
  }
  diagRow(ui.wifiDiagInterference, "channel", diagChannel(summary.channel, summary.band, summary.widthMhz));
  diagRow(
    ui.wifiDiagInterference,
    "quality",
    summary.quality,
    diagQualityClass(summary.quality),
  );
  diagRow(
    ui.wifiDiagInterference,
    "overlapping APs",
    `${summary.overlappingCount} (${summary.sameChannelCount} same ch, ${summary.adjacentChannelCount} adjacent)`,
  );
  diagRow(ui.wifiDiagInterference, "strongest interferer", diagDbm(summary.strongestInterfererDbm));
  diagRow(ui.wifiDiagInterference, "noise floor", diagDbm(summary.noiseDbm));
  diagRow(ui.wifiDiagInterference, "interference estimate", diagPercent(summary.interferencePercent));
  diagRow(
    ui.wifiDiagInterference,
    "channel busy",
    summary.busyPercent == null
      ? survey.length
        ? "not reported by driver"
        : "no survey data"
      : `${diagPercent(summary.busyPercent)}${summary.rxPercent != null || summary.txPercent != null ? ` (rx ${diagPercent(summary.rxPercent)}, tx ${diagPercent(summary.txPercent)})` : ""}`,
  );
  diagRow(
    ui.wifiDiagInterference,
    "quietest estimate",
    summary.recommendedChannel == null
      ? summary.scanAvailable
        ? "—"
        : "scan needed"
      : `ch ${summary.recommendedChannel}${summary.recommendedChannel === summary.channel ? " (current)" : ""}`,
  );
  diagRow(
    ui.wifiDiagInterference,
    "scan cache",
    summary.scanAvailable ? "available" : "empty",
    summary.scanAvailable ? "" : "warn-text",
  );
  const powerSave = radios.filter((radio) => radio.powerSave === true).map((radio) => radio.interface);
  if (powerSave.length) {
    diagRow(ui.wifiDiagInterference, "power save on", powerSave.join(", "), "warn-text");
  }
}

function renderWifiTraffic(traffic) {
  ui.wifiDiagTraffic.replaceChildren();
  if (!traffic.length) {
    ui.wifiDiagTrafficStatus.textContent = "no counters";
    diagEmpty(ui.wifiDiagTraffic, "no Linux interface counters reported");
    return;
  }
  ui.wifiDiagTrafficStatus.textContent = traffic.some((entry) => entry.rxBytesPerSec != null)
    ? "delta since previous poll"
    : "collecting rate sample…";
  const fragment = document.createDocumentFragment();
  for (const entry of traffic) {
    const row = document.createElement("div");
    row.className = "wifi-row";
    const name = document.createElement("b");
    name.textContent = entry.interface;
    const now = document.createElement("span");
    now.className = "meta";
    now.textContent =
      `↓ ${diagRate(entry.rxBytesPerSec)} (${diagPps(entry.rxPacketsPerSec)}) · ` +
      `↑ ${diagRate(entry.txBytesPerSec)} (${diagPps(entry.txPacketsPerSec)})`;
    const totals = document.createElement("span");
    totals.className = "meta";
    totals.textContent =
      `total RX ${diagBytes(entry.rxBytes)} / TX ${diagBytes(entry.txBytes)} · ` +
      `pkts RX ${diagValue(entry.rxPackets)} / TX ${diagValue(entry.txPackets)}`;
    const errors = document.createElement("span");
    errors.className = "meta";
    errors.textContent =
      `errors RX ${diagValue(entry.rxErrors)} / TX ${diagValue(entry.txErrors)} · ` +
      `dropped RX ${diagValue(entry.rxDropped)} / TX ${diagValue(entry.txDropped)}`;
    if ((entry.rxErrors || 0) + (entry.txErrors || 0) > 0) errors.classList.add("bad-text");
    row.append(name, now, totals, errors);
    fragment.append(row);
  }
  ui.wifiDiagTraffic.append(fragment);
}

function renderWifiRadios(radios, bluetooth) {
  ui.wifiDiagRadios.replaceChildren();
  if (!radios.length && !bluetooth) {
    diagEmpty(ui.wifiDiagRadios, "no Wi-Fi radios reported by iw");
    return;
  }
  const fragment = document.createDocumentFragment();
  for (const radio of radios) {
    const row = document.createElement("div");
    row.className = "wifi-row";
    const name = document.createElement("b");
    name.textContent = `${radio.interface} · ${radio.mode}`;
    const meta = document.createElement("span");
    meta.className = "meta";
    meta.textContent = [
      radio.ssid ? `ssid ${radio.ssid}` : "",
      radio.mac || "",
      diagChannel(radio.channel, radio.band, radio.widthMhz),
      radio.centerFrequencyMhz != null && radio.widthMhz > 20
        ? `center ${diagMhz(radio.centerFrequencyMhz)}`
        : "",
      radio.txPowerDbm != null ? `tx ${diagDbm(radio.txPowerDbm)}` : "",
      radio.powerSave == null ? "" : `power save ${radio.powerSave ? "on" : "off"}`,
    ]
      .filter(Boolean)
      .join(" · ");
    row.append(name, meta);
    fragment.append(row);
  }
  if (bluetooth) {
    const row = document.createElement("div");
    row.className = "wifi-row";
    if (!bluetooth.available) row.classList.add("adjacent");
    const name = document.createElement("b");
    name.textContent = "Bluetooth";
    const meta = document.createElement("span");
    meta.className = "meta" + (bluetooth.available ? "" : " warn-text");
    meta.textContent = bluetooth.available
      ? "HCI adapter present · not scanned by this Wi-Fi view"
      : bluetooth.detail || "radio unavailable · Bluetooth devices cannot be listed";
    row.append(name, meta);
    fragment.append(row);
  }
  ui.wifiDiagRadios.append(fragment);
}

function renderWifiClient(station, uplink, radioMac) {
  const row = document.createElement("div");
  row.className = "wifi-client";
  const name = document.createElement("b");
  if (uplink) {
    name.textContent = `this robot (uplink${station.interface ? ` · ${station.interface}` : ""})`;
  } else {
    name.textContent =
      `${station.mac} · client` +
      (station.locallyAdministered ? " · local/random MAC" : "");
  }
  row.append(name);
  if (uplink) {
    if (radioMac) {
      const mac = document.createElement("span");
      mac.className = "meta";
      mac.textContent = radioMac;
      row.append(mac);
    }
  } else if (station.hostname || station.ip) {
    const identity = document.createElement("span");
    identity.className = "meta";
    identity.textContent = [station.hostname, station.ip].filter(Boolean).join(" · ");
    row.append(identity);
  }
  const signal = document.createElement("span");
  signal.className =
    "meta " +
    (station.signalDbm == null
      ? ""
      : station.signalDbm <= -80
        ? "bad-text"
        : station.signalDbm <= -70
          ? "warn-text"
          : "good-text");
  signal.textContent =
    station.signalDbm == null
      ? "signal —"
      : `signal ${station.signalDbm} dBm (${station.signalPercent ?? "—"}%)` +
        (station.signalAvgDbm != null ? ` · avg ${station.signalAvgDbm} dBm` : "");
  const rates = document.createElement("span");
  rates.className = "meta";
  rates.textContent =
    `rx ${diagMbps(station.rxBitrateMbps)} · tx ${diagMbps(station.txBitrateMbps)}` +
    (station.expectedThroughputMbps != null
      ? ` · est ${diagMbps(station.expectedThroughputMbps)}`
      : "");
  const live = document.createElement("span");
  live.className = "meta";
  live.textContent =
    `now ↓ ${diagRate(station.rxBytesPerSec)} (${diagPps(station.rxPacketsPerSec)}) · ` +
    `↑ ${diagRate(station.txBytesPerSec)} (${diagPps(station.txPacketsPerSec)})` +
    (station.sampleSeconds != null
      ? ` over ${diagValue(station.sampleSeconds, " s", 1)}`
      : "");
  const counters = document.createElement("span");
  counters.className = "meta";
  counters.textContent =
    `RX ${diagBytes(station.rxBytes)} / TX ${diagBytes(station.txBytes)} · ` +
    `retries ${diagValue(station.txRetries)} · failed ${diagValue(station.txFailed)}` +
    ` · inactive ${station.inactiveMs != null ? `${diagValue(station.inactiveMs / 1000, " s", 1)}` : "—"}` +
    (station.connectedSeconds != null
      ? ` · connected ${formatDuration(station.connectedSeconds)}`
      : "");
  row.append(signal, rates, live, counters);
  return row;
}

function wifiClientNote(container, text) {
  const note = document.createElement("p");
  note.className = "muted small wifi-client-note";
  note.textContent = text;
  container.append(note);
}

function renderMonitorClient(client) {
  const row = document.createElement("div");
  row.className = "wifi-client";
  const name = document.createElement("b");
  name.textContent =
    `${client.mac} · monitor client` +
    (client.locallyAdministered ? " · local/random MAC" : "");
  const total =
    (client.dataFrames || 0) + (client.assocRequests || 0) + (client.authFrames || 0);
  const frames = document.createElement("span");
  frames.className = "meta";
  frames.textContent =
    `frames ${total} (data ${client.dataFrames ?? 0} · assoc ${client.assocRequests ?? 0} · auth ${client.authFrames ?? 0})`;
  const seen = document.createElement("span");
  seen.className = "meta";
  seen.textContent = `ch ${client.channel ?? "—"} · last seen ${diagLastSeen(client.lastSeenMs) || "—"} before scan end`;
  row.append(name, frames, seen);
  return row;
}

function renderWifiAccessPoints(nearby, stations, radios, uplink, monitor) {
  ui.wifiDiagAps.replaceChildren();
  const ownRadios = radios.filter((radio) => radio.mode === "access-point");
  const uplinkBssid = uplink?.bssid ? uplink.bssid.toLowerCase() : "";
  const aps = nearby.map((network) => {
    const bssid = (network.bssid || "").toLowerCase();
    const radio = ownRadios.find(
      (candidate) => (candidate.mac || "").toLowerCase() === bssid,
    );
    return {
      ...network,
      bssid,
      interface: radio ? radio.interface : null,
      ownAccessPoint: Boolean(radio),
      uplinkAccessPoint: Boolean(uplinkBssid && bssid === uplinkBssid),
      clients: [],
    };
  });
  for (const radio of ownRadios) {
    const mac = (radio.mac || "").toLowerCase();
    let ap = mac ? aps.find((entry) => entry.bssid === mac) : null;
    if (!ap) {
      ap = {
        bssid: mac,
        ssid: radio.ssid || "",
        rssiDbm: null,
        signalPercent: null,
        channel: radio.channel,
        frequencyMhz: radio.frequencyMhz,
        band: radio.band,
        widthMhz: radio.widthMhz,
        centerFrequencyMhz: radio.centerFrequencyMhz,
        security: "",
        standard: null,
        lastSeenMs: null,
        locallyAdministered: false,
        associated: true,
        sameChannel: false,
        adjacentChannel: false,
        overlapPercent: null,
        interface: radio.interface,
        ownAccessPoint: true,
        uplinkAccessPoint: false,
        clients: [],
      };
      aps.unshift(ap);
    } else {
      ap.ownAccessPoint = true;
      ap.interface = radio.interface;
      ap.associated = true;
    }
  }
  if (uplink?.bssid) {
    let ap = aps.find((entry) => entry.bssid === uplinkBssid);
    if (!ap) {
      ap = {
        bssid: uplinkBssid,
        ssid: uplink.ssid || "",
        rssiDbm: uplink.rssiDbm ?? null,
        signalPercent: uplink.signalPercent ?? null,
        channel: uplink.channel,
        frequencyMhz: uplink.frequencyMhz,
        band: uplink.band,
        widthMhz: uplink.widthMhz,
        centerFrequencyMhz: uplink.centerFrequencyMhz,
        security: "",
        standard: null,
        lastSeenMs: null,
        locallyAdministered: false,
        associated: true,
        sameChannel: false,
        adjacentChannel: false,
        overlapPercent: null,
        interface: uplink.interface || null,
        ownAccessPoint: false,
        uplinkAccessPoint: true,
        clients: [],
      };
      aps.push(ap);
    } else {
      ap.uplinkAccessPoint = true;
      ap.associated = true;
    }
  }
  for (const station of stations) {
    if (station.role === "client") {
      let ap =
        aps.find(
          (entry) => entry.ownAccessPoint && entry.interface === station.interface,
        ) || aps.find((entry) => entry.ownAccessPoint);
      if (!ap) {
        ap = {
          bssid: "",
          ssid: `access point (${station.interface || "AP"})`,
          rssiDbm: null,
          signalPercent: null,
          channel: null,
          frequencyMhz: null,
          band: null,
          widthMhz: null,
          centerFrequencyMhz: null,
          security: "",
          standard: null,
          lastSeenMs: null,
          locallyAdministered: false,
          associated: true,
          sameChannel: false,
          adjacentChannel: false,
          overlapPercent: null,
          interface: station.interface || null,
          ownAccessPoint: true,
          uplinkAccessPoint: false,
          clients: [],
        };
        aps.unshift(ap);
      }
      ap.clients.push({ station, uplink: false });
    } else {
      const ap =
        aps.find((entry) => entry.uplinkAccessPoint) ||
        aps.find(
          (entry) =>
            entry.bssid && entry.bssid === (station.mac || "").toLowerCase(),
        );
      if (ap) ap.clients.push({ station, uplink: true });
    }
  }
  for (const client of monitor?.scan?.clients || []) {
    const bssid = (client.bssid || "").toLowerCase();
    let ap = bssid ? aps.find((entry) => entry.bssid === bssid) : null;
    if (!ap) {
      ap = {
        bssid,
        ssid: "",
        rssiDbm: null,
        signalPercent: null,
        channel: client.channel ?? null,
        frequencyMhz: null,
        band: null,
        widthMhz: null,
        centerFrequencyMhz: null,
        security: "",
        standard: null,
        lastSeenMs: null,
        locallyAdministered: false,
        associated: false,
        sameChannel: false,
        adjacentChannel: false,
        overlapPercent: null,
        interface: null,
        ownAccessPoint: false,
        uplinkAccessPoint: false,
        monitorOnly: true,
        clients: [],
      };
      aps.push(ap);
    }
    if (!ap.monitorClients) ap.monitorClients = [];
    ap.monitorClients.push(client);
  }
  aps.sort((left, right) => {
    const rank = (ap) => (ap.ownAccessPoint ? 0 : ap.uplinkAccessPoint ? 1 : 2);
    return rank(left) - rank(right);
  });
  if (!aps.length) {
    ui.wifiDiagApsCount.textContent = "none";
    diagEmpty(
      ui.wifiDiagAps,
      "no access points in the cached scan; run Scan to populate it",
    );
    return;
  }
  const stationClients = aps.reduce((total, ap) => total + ap.clients.length, 0);
  const monitoredClients = aps.reduce(
    (total, ap) => total + (ap.monitorClients?.length || 0),
    0,
  );
  const hiddenNeighbours = aps.filter(
    (ap) =>
      !ap.ownAccessPoint &&
      !ap.uplinkAccessPoint &&
      !ap.clients.length &&
      !(ap.monitorClients?.length),
  ).length;
  ui.wifiDiagApsCount.textContent =
    `${aps.length} AP(s) · ${stationClients + monitoredClients} visible client(s)` +
    (monitoredClients ? ` (${monitoredClients} monitor)` : "") +
    (hiddenNeighbours
      ? ` · clients hidden for ${hiddenNeighbours} neighbour(s)`
      : "");
  const fragment = document.createDocumentFragment();
  for (const ap of aps) {
    const card = document.createElement("div");
    card.className = "wifi-ap";
    if (ap.ownAccessPoint) card.classList.add("own");
    else if (ap.adjacentChannel) card.classList.add("adjacent");
    const head = document.createElement("div");
    head.className = "wifi-ap-head";
    const name = document.createElement("b");
    name.textContent = ap.ssid || "(hidden)";
    head.append(name);
    if (ap.rssiDbm != null) {
      const signal = document.createElement("span");
      signal.className =
        "meta " +
        (ap.rssiDbm <= -80 ? "bad-text" : ap.rssiDbm <= -70 ? "warn-text" : "");
      signal.textContent = `${ap.rssiDbm} dBm (${ap.signalPercent ?? "—"}%)`;
      head.append(signal);
    } else {
      const signal = document.createElement("span");
      signal.className = "meta";
      signal.textContent = ap.ownAccessPoint ? "own AP" : "signal —";
      head.append(signal);
    }
    const channel = document.createElement("span");
    channel.className = "meta";
    const channelParts = [diagChannel(ap.channel, ap.band, null)];
    if (ap.widthMhz && ap.widthMhz > 20) channelParts.push(`${ap.widthMhz} MHz`);
    if (
      ap.centerFrequencyMhz != null &&
      ap.frequencyMhz != null &&
      ap.centerFrequencyMhz !== ap.frequencyMhz
    ) {
      channelParts.push(`center ${diagMhz(ap.centerFrequencyMhz)}`);
    }
    if (ap.security) channelParts.push(ap.security);
    if (ap.standard) channelParts.push(ap.standard);
    channel.textContent = channelParts.join(" · ");
    const flags = [];
    if (ap.ownAccessPoint) flags.push("own access point");
    else if (ap.uplinkAccessPoint) flags.push("uplink access point");
    else if (ap.associated) flags.push("associated");
    if (ap.sameChannel) flags.push("same channel");
    else if (ap.adjacentChannel) {
      flags.push(`overlaps ${diagPercent(ap.overlapPercent)} of own channel`);
    } else if (ap.channel != null && ap.overlapPercent != null) {
      flags.push("other channel");
    }
    if (ap.locallyAdministered) flags.push("local/random MAC");
    if (ap.monitorOnly) flags.push("monitor scan only");
    const seen = diagLastSeen(ap.lastSeenMs);
    if (seen) flags.push(`last seen ${seen}`);
    const meta = document.createElement("span");
    meta.className = "meta";
    meta.textContent = [ap.bssid, ...flags].filter(Boolean).join(" · ");
    head.append(channel, meta);
    const clients = document.createElement("div");
    clients.className = "wifi-clients";
    for (const entry of ap.clients) {
      const radio = entry.uplink
        ? radios.find((candidate) => candidate.interface === entry.station.interface)
        : null;
      clients.append(
        renderWifiClient(entry.station, entry.uplink, radio ? radio.mac : null),
      );
    }
    for (const client of ap.monitorClients || []) {
      clients.append(renderMonitorClient(client));
    }
    if (!ap.clients.length && !(ap.monitorClients?.length)) {
      if (ap.ownAccessPoint) {
        wifiClientNote(clients, "no clients connected");
      } else if (ap.uplinkAccessPoint) {
        wifiClientNote(clients, "uplink peer is not reported by the station dump");
      } else if (monitor?.scan) {
        wifiClientNote(clients, "no clients observed in the monitor scan");
      } else {
        wifiClientNote(clients, "clients not visible without a monitor scan");
      }
    }
    card.append(head, clients);
    fragment.append(card);
  }
  ui.wifiDiagAps.append(fragment);
}

function renderWifiIssues(issues) {
  ui.wifiDiagIssues.replaceChildren();
  if (!issues.length) {
    const li = document.createElement("li");
    li.className = "diag-finding";
    const summary = document.createElement("p");
    summary.className = "diag-finding-summary";
    summary.textContent = "no diagnostics reported";
    li.append(summary);
    ui.wifiDiagIssues.append(li);
    return;
  }
  const fragment = document.createDocumentFragment();
  for (const issue of issues) {
    const li = document.createElement("li");
    li.className =
      "diag-finding" +
      (issue.severity === "bad" ? " critical" : issue.severity === "warn" ? " warn" : "");
    const head = document.createElement("div");
    head.className = "diag-finding-head";
    const code = document.createElement("b");
    code.textContent = issue.code;
    const severity = document.createElement("span");
    severity.className =
      "small " +
      (issue.severity === "bad"
        ? "bad-text"
        : issue.severity === "warn"
          ? "warn-text"
          : "muted");
    severity.textContent = issue.severity;
    head.append(code, severity);
    const summary = document.createElement("p");
    summary.className = "diag-finding-summary";
    summary.textContent = issue.message;
    li.append(head, summary);
    fragment.append(li);
  }
  ui.wifiDiagIssues.append(fragment);
}

async function connectNetwork() {
  const ssid = ui.netSsid.value.trim() || ui.netList.value;
  const password = ui.netPassword.value;
  if (!ssid) {
    ui.netStatus.textContent = "choose or type an SSID";
    return;
  }
  ui.netConnect.disabled = true;
  ui.netStatus.textContent = "connecting…";
  try {
    await api("/api/network/connect", {
      method: "POST",
      body: JSON.stringify({ ssid, password }),
    });
    ui.netStatus.textContent = `connected to ${ssid}`;
    ui.netPassword.value = "";
    await refreshInterfaces();
  } catch (error) {
    if (error.message !== "unauthorized") ui.netStatus.textContent = error.message;
  } finally {
    ui.netConnect.disabled = false;
  }
}

async function handleProfileAction(event) {
  const button = event.target.closest("button[data-action]");
  if (!button || button.disabled) return;
  const { action, uuid, ssid } = button.dataset;
  if (action === "activate") {
    await activateProfile(button, uuid, ssid);
  } else if (action === "delete") {
    await deleteProfile(button, uuid, ssid);
  }
}

async function activateProfile(button, uuid, ssid) {
  button.disabled = true;
  ui.profilesStatus.textContent = `switching to ${ssid}…`;
  try {
    await api("/api/network/profiles/activate", {
      method: "POST",
      body: JSON.stringify({ uuid }),
    });
    ui.profilesStatus.textContent = `switched to ${ssid}`;
    await refreshInterfaces();
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.profilesStatus.textContent = error.message;
      // A profile that kept its passphrase in a keyring cannot be activated
      // from here; the join form is the only place that can supply one.
      if (error.message.includes("no saved password")) {
        ui.netSsid.value = ssid;
        ui.netPassword.focus();
      }
      button.disabled = false;
    }
  }
}

async function deleteProfile(button, uuid, ssid) {
  if (!window.confirm(`Delete the saved profile for ${ssid}?`)) return;
  button.disabled = true;
  ui.profilesStatus.textContent = `deleting ${ssid}…`;
  try {
    await api("/api/network/profiles/delete", {
      method: "POST",
      body: JSON.stringify({ uuid }),
    });
    ui.profilesStatus.textContent = `deleted ${ssid}`;
    await refreshInterfaces();
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.profilesStatus.textContent = error.message;
      button.disabled = false;
    }
  }
}

boot();
