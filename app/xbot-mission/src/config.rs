//! Runtime configuration for the mission service.
//!
//! Numeric robot limits come from `robot.toml` at build time. This file owns
//! only deployment facts: bind address, serial device and the local web
//! password.

use std::fs;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use xbot_nav_core::{GridSpec, Point};

/// Minimum password length accepted by the service. The installer generates a
/// longer random value; this guard only prevents an accidental empty login.
const MIN_PASSWORD_LEN: usize = 8;

#[derive(Clone, Debug, Deserialize)]
pub struct Config {
    pub server: ServerConfig,
    pub link: LinkConfig,
    #[serde(default)]
    pub lidar: LidarConfig,
    #[serde(default)]
    pub audio: AudioConfig,
    #[serde(default)]
    pub camera: CameraConfig,
    #[serde(default)]
    pub ui: UiConfig,
    #[serde(default)]
    pub logging: LoggingConfig,
    #[serde(default)]
    pub swd: SwdConfig,
    #[serde(default)]
    pub gauge: GaugeConfig,
    #[serde(default)]
    pub recording: RecordingConfig,
    #[serde(default)]
    pub motion_recording: MotionRecordingConfig,
    #[serde(default)]
    pub navigation: NavigationConfig,
    #[serde(default)]
    pub mapping: MappingConfig,
    #[serde(default)]
    pub wifi_monitor: WifiMonitorConfig,
}

#[derive(Clone, Debug, Deserialize)]
pub struct ServerConfig {
    pub bind: String,
    pub password: String,
    #[serde(default = "default_tls_dir")]
    pub tls_dir: PathBuf,
    #[serde(default = "default_tls_names")]
    pub tls_names: Vec<String>,
}

fn default_tls_dir() -> PathBuf {
    PathBuf::from("/var/lib/xbot/tls")
}

fn default_tls_names() -> Vec<String> {
    // The default hotspot gateway plus loopback names cover the normal
    // browser entry points; an uplink address must be added explicitly.
    vec![
        "xbot.local".to_owned(),
        "localhost".to_owned(),
        "192.168.11.1".to_owned(),
        "127.0.0.1".to_owned(),
    ]
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkConfig {
    pub device: String,
}

/// LiDAR serial port. The enumerable name comes from the deployment udev rule;
/// tuning numbers live in `robot.toml`, not here.
#[derive(Clone, Debug, Deserialize)]
pub struct LidarConfig {
    #[serde(default = "default_lidar_enabled")]
    pub enabled: bool,
    #[serde(default = "default_lidar_device")]
    pub device: String,
}

fn default_lidar_enabled() -> bool {
    true
}

fn default_lidar_device() -> String {
    "/dev/xbot-lidar".to_owned()
}

impl Default for LidarConfig {
    fn default() -> Self {
        Self {
            enabled: default_lidar_enabled(),
            device: default_lidar_device(),
        }
    }
}

/// Microphone and amplifier on the shared I2S card. The device is an ALSA PCM
/// name, not a pin or a rate: the sample rate and the VAD gate live in
/// `robot.toml`, and the child processes are the only things that know about
/// libasound. Playback commands are deployment facts so tests and images can
/// point at another binary.
#[derive(Clone, Debug, Deserialize)]
pub struct AudioConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_audio_device")]
    pub device: String,
    #[serde(default = "default_audio_directory")]
    pub directory: PathBuf,
    #[serde(default = "default_audio_max_files")]
    pub max_files: u32,
    #[serde(default = "default_audio_max_total_mb")]
    pub max_total_mb: u64,
    #[serde(default = "default_audio_aplay_command")]
    pub aplay_command: String,
    #[serde(default = "default_audio_mpg123_command")]
    pub mpg123_command: String,
    #[serde(default = "default_audio_speech_command")]
    pub speech_command: String,
}

fn default_audio_device() -> String {
    // The fixed card name comes from the `xbot-audio` overlay, so a second USB
    // audio device cannot shift the index.
    "plughw:CARD=xbotmic,DEV=0".to_owned()
}

fn default_audio_directory() -> PathBuf {
    PathBuf::from("/var/lib/xbot/recordings")
}

fn default_audio_max_files() -> u32 {
    128
}

fn default_audio_max_total_mb() -> u64 {
    64
}

fn default_audio_aplay_command() -> String {
    "aplay".to_owned()
}

fn default_audio_mpg123_command() -> String {
    "mpg123".to_owned()
}

fn default_audio_speech_command() -> String {
    "espeak-ng".to_owned()
}

impl Default for AudioConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            device: default_audio_device(),
            directory: default_audio_directory(),
            max_files: default_audio_max_files(),
            max_total_mb: default_audio_max_total_mb(),
            aplay_command: default_audio_aplay_command(),
            mpg123_command: default_audio_mpg123_command(),
            speech_command: default_audio_speech_command(),
        }
    }
}

/// CSI camera on the mission computer. Disabled until the deployment enables
/// it and the operator requests a stream or snapshot; no process runs at
/// startup. The commands are the libcamera `rpicam-*` binaries, kept as
/// deployment facts so tests and images can point at another path.
#[derive(Clone, Debug, Deserialize)]
pub struct CameraConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_camera_device")]
    pub device: String,
    #[serde(default = "default_camera_still_command")]
    pub still_command: String,
    #[serde(default = "default_camera_video_command")]
    pub video_command: String,
    #[serde(default = "default_camera_directory")]
    pub directory: PathBuf,
    #[serde(default = "default_camera_rotation")]
    pub rotation: u16,
    #[serde(default = "default_camera_max_files")]
    pub max_files: u32,
    #[serde(default = "default_camera_max_total_mb")]
    pub max_total_mb: u64,
}

fn default_camera_device() -> String {
    "0".to_owned()
}

fn default_camera_still_command() -> String {
    "rpicam-still".to_owned()
}

fn default_camera_video_command() -> String {
    "rpicam-vid".to_owned()
}

fn default_camera_directory() -> PathBuf {
    PathBuf::from("/var/lib/xbot/recordings/camera")
}

fn default_camera_rotation() -> u16 {
    0
}

fn default_camera_max_files() -> u32 {
    256
}

fn default_camera_max_total_mb() -> u64 {
    128
}

impl Default for CameraConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            device: default_camera_device(),
            still_command: default_camera_still_command(),
            video_command: default_camera_video_command(),
            directory: default_camera_directory(),
            rotation: default_camera_rotation(),
            max_files: default_camera_max_files(),
            max_total_mb: default_camera_max_total_mb(),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct UiConfig {
    #[serde(default = "default_name")]
    pub name: String,
    /// Persistent display and recording preferences shared by every browser,
    /// such as the ToF overlay alignment and motion recording Auto-activate.
    /// The file is created on the first change.
    #[serde(default = "default_ui_settings_file")]
    pub settings_file: PathBuf,
}

/// Durable log settings. The service always keeps the in-memory tail; these
/// fields control the JSONL archive and its rotation.
#[derive(Clone, Debug, Deserialize)]
pub struct LoggingConfig {
    #[serde(default = "default_logging_enabled")]
    pub enabled: bool,
    #[serde(default = "default_log_directory")]
    pub directory: PathBuf,
    #[serde(default = "default_max_file_mb")]
    pub max_file_mb: u64,
    #[serde(default = "default_max_files")]
    pub max_files: u32,
    #[serde(default = "default_telemetry_hz")]
    pub telemetry_hz: u32,
}

fn default_logging_enabled() -> bool {
    true
}

fn default_log_directory() -> PathBuf {
    PathBuf::from("/var/lib/xbot/logs")
}

fn default_max_file_mb() -> u64 {
    64
}

fn default_max_files() -> u32 {
    32
}

fn default_telemetry_hz() -> u32 {
    10
}

impl Default for LoggingConfig {
    fn default() -> Self {
        Self {
            enabled: default_logging_enabled(),
            directory: default_log_directory(),
            max_file_mb: default_max_file_mb(),
            max_files: default_max_files(),
            telemetry_hz: default_telemetry_hz(),
        }
    }
}

/// Offline run recording. Off by default: a mapping run turns it on in
/// `mission.toml`, and every start opens a new file.
#[derive(Clone, Debug, Deserialize)]
pub struct RecordingConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_recording_directory")]
    pub directory: String,
}

fn default_recording_directory() -> String {
    "/var/lib/xbot/runs".to_owned()
}

impl Default for RecordingConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            directory: default_recording_directory(),
        }
    }
}

/// Runtime-toggled 50 Hz motion recorder. Unlike `[recording]`, nothing is
/// written at startup: the page starts and stops a bounded JSONL run while
/// the robot moves. The directory and hard bounds are deployment facts.
#[derive(Clone, Debug, Deserialize)]
pub struct MotionRecordingConfig {
    #[serde(default = "default_motion_recording_directory")]
    pub directory: String,
    #[serde(default = "default_motion_max_file_mb")]
    pub max_file_mb: u64,
    #[serde(default = "default_motion_max_files")]
    pub max_files: u32,
    #[serde(default = "default_motion_max_duration_s")]
    pub max_duration_s: u64,
}

fn default_motion_recording_directory() -> String {
    "/var/lib/xbot/motion-runs".to_owned()
}

fn default_motion_max_file_mb() -> u64 {
    64
}

fn default_motion_max_files() -> u32 {
    16
}

fn default_motion_max_duration_s() -> u64 {
    600
}

impl Default for MotionRecordingConfig {
    fn default() -> Self {
        Self {
            directory: default_motion_recording_directory(),
            max_file_mb: default_motion_max_file_mb(),
            max_files: default_motion_max_files(),
            max_duration_s: default_motion_max_duration_s(),
        }
    }
}

impl MotionRecordingConfig {
    pub fn max_file_bytes(&self) -> u64 {
        self.max_file_mb.saturating_mul(1024 * 1024)
    }

    pub fn max_duration_ms(&self) -> u64 {
        self.max_duration_s.saturating_mul(1000)
    }
}

/// Waypoint navigation against a saved map. Off by default: the operator arms
/// it from the page, and without a map the service keeps the manual path only.
/// The map path and the enable flag are deployment facts; the speeds live in
/// `robot.toml`.
#[derive(Clone, Debug, Deserialize)]
pub struct NavigationConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default)]
    pub remote: bool,
    #[serde(default = "default_navigation_map")]
    pub map: String,
}

fn default_navigation_map() -> String {
    "/var/lib/xbot/maps/room.map".to_owned()
}

impl Default for NavigationConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            remote: false,
            map: default_navigation_map(),
        }
    }
}

/// Live bench mapping of the newest LiDAR revolutions. Off by default: this is
/// an uncalibrated test-rig aid, while the robot mapping path stays the
/// recorded run replayed through `xbot-map` with wheel odometry.
#[derive(Clone, Debug, Deserialize)]
pub struct MappingConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default)]
    pub mode: MappingMode,
    #[serde(default = "default_mapping_origin_m")]
    pub origin_m: [f64; 2],
    #[serde(default = "default_mapping_cells")]
    pub cells: [usize; 2],
    #[serde(default = "default_mapping_resolution_m")]
    pub resolution_m: f64,
    /// Where mapping session JSONL files and finished `.map` files are saved.
    #[serde(default = "default_mapping_directory")]
    pub directory: String,
}

/// How the live mapper places a revolution.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum MappingMode {
    /// Calibrated wheel + gyro odometry corrected by scan matching against
    /// the growing occupancy map; falls back to the odometry pose on a weak
    /// match or before the map has walls.
    #[default]
    Wheel,
    /// Match consecutive revolutions by scan matching when odometry is absent.
    Handheld,
    /// Integrate every revolution at the start pose for a fixed point scan.
    Stationary,
}

impl MappingMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Wheel => "wheel",
            Self::Handheld => "handheld",
            Self::Stationary => "stationary",
        }
    }
}

/// Smallest and largest square mapping grid the page may select, metres.
pub const MAPPING_GRID_MIN_M: f64 = 4.0;
pub const MAPPING_GRID_MAX_M: f64 = 64.0;

impl MappingConfig {
    /// Returns a copy on a square grid centred on the start pose. The page
    /// changes the physical span without editing mission.toml; resolution and
    /// directory stay deployment facts.
    pub fn with_grid_m(&self, grid_m: f64) -> Result<Self, String> {
        if !grid_m.is_finite() || !(MAPPING_GRID_MIN_M..=MAPPING_GRID_MAX_M).contains(&grid_m) {
            return Err(format!(
                "[mapping] grid_m must be in {MAPPING_GRID_MIN_M}..={MAPPING_GRID_MAX_M}"
            ));
        }
        if !self.resolution_m.is_finite() || self.resolution_m <= 0.0 {
            return Err("[mapping] resolution_m must be positive".to_owned());
        }
        let cells = (grid_m / self.resolution_m).round() as usize;
        if cells == 0 {
            return Err("[mapping] grid_m is smaller than one cell".to_owned());
        }
        let span = cells as f64 * self.resolution_m;
        let next = Self {
            origin_m: [-span / 2.0, -span / 2.0],
            cells: [cells, cells],
            ..self.clone()
        };
        let spec = GridSpec::new(
            Point::new(next.origin_m[0], next.origin_m[1]),
            next.resolution_m,
            next.cells[0],
            next.cells[1],
        )
        .map_err(|error| format!("[mapping] grid: {error}"))?;
        if spec.index(Point::ORIGIN).is_none() {
            return Err("[mapping] grid must contain the start pose (0, 0)".to_owned());
        }
        Ok(next)
    }
}

fn default_mapping_origin_m() -> [f64; 2] {
    [-12.0, -12.0]
}

fn default_mapping_cells() -> [usize; 2] {
    [960, 960]
}

fn default_mapping_resolution_m() -> f64 {
    0.025
}

fn default_mapping_directory() -> String {
    "/var/lib/xbot/maps".to_owned()
}

impl Default for MappingConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            mode: MappingMode::Wheel,
            origin_m: default_mapping_origin_m(),
            cells: default_mapping_cells(),
            resolution_m: default_mapping_resolution_m(),
            directory: default_mapping_directory(),
        }
    }
}

/// Read-only SWD diagnostics for the Pico link. The device is the same SPI0
/// node the deployment scripts flash on; the service only ever attaches.
#[derive(Clone, Debug, Deserialize)]
pub struct SwdConfig {
    #[serde(default = "default_swd_device")]
    pub device: String,
    #[serde(default = "default_swd_speed_khz")]
    pub speed_khz: u32,
}

fn default_swd_device() -> String {
    "/dev/spidev0.0".to_owned()
}

fn default_swd_speed_khz() -> u32 {
    1000
}

impl Default for SwdConfig {
    fn default() -> Self {
        Self {
            device: default_swd_device(),
            speed_khz: default_swd_speed_khz(),
        }
    }
}

/// BQ34Z100-G1 pack gauge on the Raspberry Pi I2C bus. The device and address
/// are deployment facts; the gauge is read only for the Settings card.
#[derive(Clone, Debug, Deserialize)]
pub struct GaugeConfig {
    #[serde(default = "default_gauge_enabled")]
    pub enabled: bool,
    #[serde(default = "default_gauge_device")]
    pub device: String,
    #[serde(default = "default_gauge_address")]
    pub address: u8,
    /// Days of voltage/current samples kept in memory and on disk.
    #[serde(default = "default_gauge_history_days")]
    pub history_days: u32,
    /// Append-only history survives a service restart; the sampler prunes the
    /// file back to the configured retention window on startup.
    #[serde(default = "default_gauge_history_file")]
    pub history_file: PathBuf,
}

fn default_gauge_history_days() -> u32 {
    30
}

fn default_gauge_enabled() -> bool {
    true
}

fn default_gauge_device() -> String {
    "/dev/i2c-1".to_owned()
}

fn default_gauge_address() -> u8 {
    0x55
}

fn default_gauge_history_file() -> PathBuf {
    PathBuf::from("/var/lib/xbot/gauge-history.csv")
}

impl Default for GaugeConfig {
    fn default() -> Self {
        Self {
            enabled: default_gauge_enabled(),
            device: default_gauge_device(),
            address: default_gauge_address(),
            history_days: default_gauge_history_days(),
            history_file: default_gauge_history_file(),
        }
    }
}

/// Passive 802.11 capture for client discovery on neighbouring access points.
/// The stock Pi radio serves the uplink and access point, so a monitor
/// interface normally comes from a dedicated adapter already in monitor mode.
#[derive(Clone, Debug, Deserialize)]
pub struct WifiMonitorConfig {
    /// Optional interface name; empty auto-detects an existing monitor VIF.
    #[serde(default)]
    pub interface: String,
    /// Operator-triggered passive capture duration per scan, in seconds.
    #[serde(default = "default_wifi_monitor_scan_seconds")]
    pub scan_seconds: u64,
}

fn default_wifi_monitor_scan_seconds() -> u64 {
    8
}

impl Default for WifiMonitorConfig {
    fn default() -> Self {
        Self {
            interface: String::new(),
            scan_seconds: default_wifi_monitor_scan_seconds(),
        }
    }
}

fn default_name() -> String {
    "XBOT".to_owned()
}

fn default_ui_settings_file() -> PathBuf {
    PathBuf::from("/var/lib/xbot/ui-settings.json")
}

impl Default for UiConfig {
    fn default() -> Self {
        Self {
            name: default_name(),
            settings_file: default_ui_settings_file(),
        }
    }
}

impl Config {
    /// Reads and validates the deployment configuration.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        Self::parse(&text)
    }

    /// Parses a configuration string. Kept separate so tests do not touch the
    /// filesystem.
    pub fn parse(text: &str) -> Result<Self, String> {
        let config: Self =
            toml::from_str(text).map_err(|error| format!("invalid config: {error}"))?;
        config.validate()?;
        Ok(config)
    }

    pub fn validate(&self) -> Result<(), String> {
        let bind: SocketAddr = self
            .server
            .bind
            .parse()
            .map_err(|error| format!("invalid [server] bind: {error}"))?;
        if bind.port() == 0 {
            return Err("[server] bind must use a non-zero port".to_owned());
        }
        if self.server.password.len() < MIN_PASSWORD_LEN {
            return Err(format!(
                "[server] password must contain at least {MIN_PASSWORD_LEN} characters"
            ));
        }
        if !self.server.tls_dir.is_absolute() {
            return Err("[server] tls_dir must be an absolute path".to_owned());
        }
        if self.server.tls_names.is_empty() {
            return Err("[server] tls_names must name at least one host or address".to_owned());
        }
        if self
            .server
            .tls_names
            .iter()
            .any(|name| name.is_empty() || name.bytes().any(|byte| byte.is_ascii_whitespace()))
        {
            return Err(
                "[server] tls_names must contain non-empty names without whitespace".to_owned(),
            );
        }
        if self.link.device.trim().is_empty() {
            return Err("[link] device must not be empty".to_owned());
        }
        if self.lidar.enabled && self.lidar.device.trim().is_empty() {
            return Err("[lidar] device must not be empty while enabled".to_owned());
        }
        if self.audio.enabled {
            if self.audio.device.trim().is_empty() {
                return Err("[audio] device must not be empty while enabled".to_owned());
            }
            if !self.audio.directory.is_absolute() {
                return Err("[audio] directory must be an absolute path".to_owned());
            }
            if !(1..=1_024).contains(&self.audio.max_files) {
                return Err("[audio] max_files must be in 1..=1024".to_owned());
            }
            if !(1..=4_096).contains(&self.audio.max_total_mb) {
                return Err("[audio] max_total_mb must be in 1..=4096".to_owned());
            }
            if self.audio.aplay_command.trim().is_empty() {
                return Err("[audio] aplay_command must not be empty while enabled".to_owned());
            }
            if self.audio.mpg123_command.trim().is_empty() {
                return Err("[audio] mpg123_command must not be empty while enabled".to_owned());
            }
            if self.audio.speech_command.trim().is_empty() {
                return Err("[audio] speech_command must not be empty while enabled".to_owned());
            }
        }
        if self.camera.enabled {
            if self.camera.device.trim().is_empty() {
                return Err("[camera] device must not be empty while enabled".to_owned());
            }
            if self.camera.still_command.trim().is_empty() {
                return Err("[camera] still_command must not be empty while enabled".to_owned());
            }
            if self.camera.video_command.trim().is_empty() {
                return Err("[camera] video_command must not be empty while enabled".to_owned());
            }
            if !self.camera.directory.is_absolute() {
                return Err("[camera] directory must be an absolute path".to_owned());
            }
            if !matches!(self.camera.rotation, 0 | 180) {
                return Err("[camera] rotation must be 0 or 180".to_owned());
            }
            if !(1..=1_024).contains(&self.camera.max_files) {
                return Err("[camera] max_files must be in 1..=1024".to_owned());
            }
            if !(1..=4_096).contains(&self.camera.max_total_mb) {
                return Err("[camera] max_total_mb must be in 1..=4096".to_owned());
            }
        }
        if !self.wifi_monitor.interface.is_empty() {
            let interface = self.wifi_monitor.interface.trim();
            if interface.is_empty()
                || interface.len() > 15
                || interface
                    .bytes()
                    .any(|byte| byte.is_ascii_whitespace() || byte == b'/')
            {
                return Err(
                    "[wifi_monitor] interface must be an interface name of at most 15 characters"
                        .to_owned(),
                );
            }
        }
        if !(1..=30).contains(&self.wifi_monitor.scan_seconds) {
            return Err("[wifi_monitor] scan_seconds must be in 1..=30".to_owned());
        }
        if self.ui.name.trim().is_empty() {
            return Err("[ui] name must not be empty".to_owned());
        }
        if !self.ui.settings_file.is_absolute() {
            return Err("[ui] settings_file must be an absolute path".to_owned());
        }
        if self.logging.directory.as_os_str().is_empty() {
            return Err("[logging] directory must not be empty".to_owned());
        }
        if self.swd.device.trim().is_empty() {
            return Err("[swd] device must not be empty".to_owned());
        }
        if !(1..=24_000).contains(&self.swd.speed_khz) {
            return Err("[swd] speed_khz must be in 1..=24000".to_owned());
        }
        if self.gauge.enabled && self.gauge.device.trim().is_empty() {
            return Err("[gauge] device must not be empty while enabled".to_owned());
        }
        if self.gauge.enabled && !self.gauge.history_file.is_absolute() {
            return Err("[gauge] history_file must be an absolute path".to_owned());
        }
        if self.gauge.enabled && !(1..=365).contains(&self.gauge.history_days) {
            return Err("[gauge] history_days must be in 1..=365".to_owned());
        }
        if !(0x08..=0x77).contains(&self.gauge.address) {
            return Err("[gauge] address must be a valid 7-bit I2C address".to_owned());
        }
        if self.logging.max_file_mb == 0 {
            return Err("[logging] max_file_mb must be at least 1".to_owned());
        }
        if !(1..=64).contains(&self.logging.max_files) {
            return Err("[logging] max_files must be in 1..=64".to_owned());
        }
        if !(1..=50).contains(&self.logging.telemetry_hz) {
            return Err("[logging] telemetry_hz must be in 1..=50".to_owned());
        }
        if self.recording.enabled && self.recording.directory.trim().is_empty() {
            return Err("[recording] directory must not be empty while enabled".to_owned());
        }
        if self.motion_recording.directory.trim().is_empty()
            || !Path::new(&self.motion_recording.directory).is_absolute()
        {
            return Err("[motion_recording] directory must be an absolute path".to_owned());
        }
        if !(1..=4_096).contains(&self.motion_recording.max_file_mb) {
            return Err("[motion_recording] max_file_mb must be in 1..=4096".to_owned());
        }
        if !(1..=1_024).contains(&self.motion_recording.max_files) {
            return Err("[motion_recording] max_files must be in 1..=1024".to_owned());
        }
        if !(1..=86_400).contains(&self.motion_recording.max_duration_s) {
            return Err("[motion_recording] max_duration_s must be in 1..=86400".to_owned());
        }
        if self.navigation.enabled && self.navigation.map.trim().is_empty() {
            return Err("[navigation] map must not be empty while enabled".to_owned());
        }
        if self.mapping.enabled {
            if self.mapping.directory.trim().is_empty()
                || !Path::new(&self.mapping.directory).is_absolute()
            {
                return Err("[mapping] directory must be an absolute path".to_owned());
            }
            let spec = GridSpec::new(
                Point::new(self.mapping.origin_m[0], self.mapping.origin_m[1]),
                self.mapping.resolution_m,
                self.mapping.cells[0],
                self.mapping.cells[1],
            )
            .map_err(|error| format!("[mapping] grid: {error}"))?;
            if spec.index(Point::ORIGIN).is_none() {
                return Err("[mapping] grid must contain the start pose (0, 0)".to_owned());
            }
        }
        Ok(())
    }

    pub fn bind_address(&self) -> Result<SocketAddr, String> {
        self.server
            .bind
            .parse()
            .map_err(|error| format!("invalid [server] bind: {error}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> &'static str {
        r#"
[server]
bind = "0.0.0.0:443"
password = "correct horse battery"

[link]
device = "/dev/serial0"

[ui]
name = "XBOT bench"
"#
    }

    #[test]
    fn a_complete_configuration_parses() {
        let config = Config::parse(sample()).unwrap();
        assert_eq!(config.ui.name, "XBOT bench");
        assert_eq!(config.bind_address().unwrap().port(), 443);
    }

    #[test]
    fn tls_defaults_cover_the_hotspot_and_loopback() {
        let config = Config::parse(sample()).unwrap();
        assert_eq!(config.server.tls_dir, PathBuf::from("/var/lib/xbot/tls"));
        assert_eq!(
            config.server.tls_names,
            vec![
                "xbot.local".to_owned(),
                "localhost".to_owned(),
                "192.168.11.1".to_owned(),
                "127.0.0.1".to_owned()
            ]
        );
    }

    #[test]
    fn tls_directory_and_names_are_validated() {
        let relative = sample().replace(
            "password = \"correct horse battery\"",
            "password = \"correct horse battery\"\ntls_dir = \"tls\"",
        );
        let error = Config::parse(&relative).unwrap_err();
        assert!(error.contains("[server] tls_dir"), "{error}");

        let empty = sample().replace(
            "password = \"correct horse battery\"",
            "password = \"correct horse battery\"\ntls_names = []",
        );
        let error = Config::parse(&empty).unwrap_err();
        assert!(error.contains("[server] tls_names"), "{error}");

        let spaced = sample().replace(
            "password = \"correct horse battery\"",
            "password = \"correct horse battery\"\ntls_names = [\" xbot.local\"]",
        );
        let error = Config::parse(&spaced).unwrap_err();
        assert!(error.contains("[server] tls_names"), "{error}");
    }

    #[test]
    fn monitor_capture_defaults_to_auto_detect_and_eight_seconds() {
        let config = Config::parse(sample()).unwrap();
        assert!(config.wifi_monitor.interface.is_empty());
        assert_eq!(config.wifi_monitor.scan_seconds, 8);
    }

    #[test]
    fn monitor_capture_settings_are_validated() {
        let text = format!(
            "{}\n[wifi_monitor]\ninterface = \"mon0\"\nscan_seconds = 5\n",
            sample()
        );
        let config = Config::parse(&text).unwrap();
        assert_eq!(config.wifi_monitor.interface, "mon0");
        assert_eq!(config.wifi_monitor.scan_seconds, 5);

        for interface in ["mon 0", "0123456789abcdef", "mon/0"] {
            let text = format!(
                "{}\n[wifi_monitor]\ninterface = \"{interface}\"\n",
                sample()
            );
            let error = Config::parse(&text).unwrap_err();
            assert!(error.contains("[wifi_monitor] interface"), "{error}");
        }
        for seconds in [0, 31] {
            let text = format!("{}\n[wifi_monitor]\nscan_seconds = {seconds}\n", sample());
            let error = Config::parse(&text).unwrap_err();
            assert!(error.contains("[wifi_monitor] scan_seconds"), "{error}");
        }
    }

    #[test]
    fn an_absent_ui_section_uses_the_default_name() {
        let text = sample().replace("[ui]\nname = \"XBOT bench\"\n", "");
        let config = Config::parse(&text).unwrap();
        assert_eq!(config.ui.name, "XBOT");
        assert_eq!(
            config.ui.settings_file,
            PathBuf::from("/var/lib/xbot/ui-settings.json")
        );
    }

    #[test]
    fn ui_settings_file_must_be_absolute() {
        let text = sample().replace(
            "name = \"XBOT bench\"",
            "name = \"XBOT bench\"\nsettings_file = \"ui-settings.json\"",
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[ui] settings_file"), "{error}");
    }

    #[test]
    fn recording_is_off_until_a_run_asks_for_it() {
        let config = Config::parse(sample()).unwrap();
        assert!(!config.recording.enabled);
        assert_eq!(config.recording.directory, "/var/lib/xbot/runs");
    }

    #[test]
    fn audio_is_off_and_uses_the_named_card_until_configured() {
        let config = Config::parse(sample()).unwrap();
        assert!(!config.audio.enabled);
        assert_eq!(config.audio.device, "plughw:CARD=xbotmic,DEV=0");
        assert_eq!(
            config.audio.directory,
            PathBuf::from("/var/lib/xbot/recordings")
        );
        assert_eq!(config.audio.aplay_command, "aplay");
        assert_eq!(config.audio.mpg123_command, "mpg123");
        assert_eq!(config.audio.speech_command, "espeak-ng");
    }

    #[test]
    fn an_enabled_audio_section_needs_a_device_and_an_absolute_directory() {
        let text = format!("{}\n[audio]\nenabled = true\ndevice = \"\"\n", sample());
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[audio] device"), "{error}");

        let text = format!(
            "{}\n[audio]\nenabled = true\ndevice = \"plughw:0,0\"\ndirectory = \"recordings\"\n",
            sample()
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[audio] directory"), "{error}");
    }

    #[test]
    fn an_enabled_audio_section_needs_playback_commands() {
        let cases = [
            (
                "aplay_command",
                "aplay_command = \" \"\nmpg123_command = \"mpg123\"\nspeech_command = \"espeak-ng\"",
            ),
            (
                "mpg123_command",
                "aplay_command = \"aplay\"\nmpg123_command = \" \"\nspeech_command = \"espeak-ng\"",
            ),
            (
                "speech_command",
                "aplay_command = \"aplay\"\nmpg123_command = \"mpg123\"\nspeech_command = \" \"",
            ),
        ];
        for (field, commands) in cases {
            let text = format!(
                "{}\n[audio]\nenabled = true\ndevice = \"plughw:0,0\"\ndirectory = \"/var/lib/xbot/recordings\"\n{commands}\n",
                sample()
            );
            let error = Config::parse(&text).unwrap_err();
            assert!(error.contains(field), "{error}");
        }
    }

    #[test]
    fn camera_is_off_until_configured() {
        let config = Config::parse(sample()).unwrap();
        assert!(!config.camera.enabled);
        assert_eq!(config.camera.device, "0");
        assert_eq!(config.camera.still_command, "rpicam-still");
        assert_eq!(config.camera.video_command, "rpicam-vid");
        assert_eq!(
            config.camera.directory,
            PathBuf::from("/var/lib/xbot/recordings/camera")
        );
        assert_eq!(config.camera.rotation, 0);
    }

    #[test]
    fn an_enabled_camera_needs_commands_and_an_absolute_directory() {
        let text = format!(
            "{}\n[camera]\nenabled = true\nstill_command = \" \"\n",
            sample()
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[camera] still_command"), "{error}");

        let text = format!(
            "{}\n[camera]\nenabled = true\nvideo_command = \" \"\n",
            sample()
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[camera] video_command"), "{error}");

        let text = format!(
            "{}\n[camera]\nenabled = true\ndirectory = \"snapshots\"\n",
            sample()
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[camera] directory"), "{error}");

        let text = format!("{}\n[camera]\nenabled = true\nmax_files = 0\n", sample());
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[camera] max_files"), "{error}");

        let text = format!("{}\n[camera]\nenabled = true\nrotation = 90\n", sample());
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[camera] rotation"), "{error}");
    }

    #[test]
    fn an_enabled_recording_needs_a_directory() {
        let text = format!(
            "{}\n[recording]\nenabled = true\ndirectory = \"  \"\n",
            sample()
        );
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[recording] directory"), "{error}");
    }

    #[test]
    fn an_absent_logging_section_uses_safe_defaults() {
        let config = Config::parse(sample()).unwrap();
        assert!(config.logging.enabled);
        assert_eq!(
            config.logging.directory,
            PathBuf::from("/var/lib/xbot/logs")
        );
        assert_eq!(config.logging.max_file_mb, 64);
        assert_eq!(config.logging.max_files, 32);
        assert_eq!(config.logging.telemetry_hz, 10);
    }

    #[test]
    fn logging_limits_are_validated() {
        let zero_file = format!("{}\n[logging]\nmax_file_mb = 0\n", sample());
        assert!(Config::parse(&zero_file).is_err());
        let many_files = format!("{}\n[logging]\nmax_files = 100\n", sample());
        assert!(Config::parse(&many_files).is_err());
        let fast = format!("{}\n[logging]\ntelemetry_hz = 500\n", sample());
        assert!(Config::parse(&fast).is_err());
    }

    #[test]
    fn navigation_is_off_until_a_map_asks_for_it() {
        let config = Config::parse(sample()).unwrap();
        assert!(!config.navigation.enabled);
        assert_eq!(config.navigation.map, "/var/lib/xbot/maps/room.map");

        let text = format!("{}\n[navigation]\nenabled = true\nmap = \"  \"\n", sample());
        let error = Config::parse(&text).unwrap_err();
        assert!(error.contains("[navigation] map"), "{error}");
    }

    #[test]
    fn mapping_is_off_until_the_bench_asks_for_it() {
        let config = Config::parse(sample()).unwrap();
        assert!(!config.mapping.enabled);
        assert_eq!(config.mapping.mode, MappingMode::Wheel);
        assert_eq!(config.mapping.origin_m, [-12.0, -12.0]);
        assert_eq!(config.mapping.cells, [960, 960]);
        assert_eq!(config.mapping.resolution_m, 0.025);
        assert_eq!(config.mapping.directory, "/var/lib/xbot/maps");

        let text = format!(
            "{}\n[mapping]\nenabled = true\nmode = \"stationary\"\n",
            sample()
        );
        let config = Config::parse(&text).unwrap();
        assert_eq!(config.mapping.mode, MappingMode::Stationary);

        let bad_mode = format!("{}\n[mapping]\nenabled = true\nmode = \"spin\"\n", sample());
        assert!(Config::parse(&bad_mode).is_err());

        let zero = format!(
            "{}\n[mapping]\nenabled = true\ncells = [0, 240]\n",
            sample()
        );
        let error = Config::parse(&zero).unwrap_err();
        assert!(error.contains("[mapping]"), "{error}");

        let outside = format!(
            "{}\n[mapping]\nenabled = true\norigin_m = [1.0, 1.0]\n",
            sample()
        );
        let error = Config::parse(&outside).unwrap_err();
        assert!(error.contains("start pose"), "{error}");

        let resolution = format!(
            "{}\n[mapping]\nenabled = true\nresolution_m = 0.0\n",
            sample()
        );
        let error = Config::parse(&resolution).unwrap_err();
        assert!(error.contains("[mapping] grid"), "{error}");

        let relative = format!(
            "{}\n[mapping]\nenabled = true\ndirectory = \"maps\"\n",
            sample()
        );
        let error = Config::parse(&relative).unwrap_err();
        assert!(error.contains("[mapping] directory"), "{error}");
    }

    #[test]
    fn mapping_grid_presets_are_centred_on_the_start_pose() {
        let base = MappingConfig::default();
        let twelve = base.with_grid_m(12.0).unwrap();
        assert_eq!(twelve.origin_m, [-6.0, -6.0]);
        assert_eq!(twelve.cells, [480, 480]);
        let twenty_four = base.with_grid_m(24.0).unwrap();
        assert_eq!(twenty_four.origin_m, [-12.0, -12.0]);
        assert_eq!(twenty_four.cells, [960, 960]);
        assert_eq!(twenty_four.directory, base.directory);
        assert!(base.with_grid_m(0.0).is_err());
        assert!(base.with_grid_m(f64::NAN).is_err());
        assert!(base.with_grid_m(1_000.0).is_err());
    }

    #[test]
    fn an_absent_swd_section_uses_the_robot_link() {
        let config = Config::parse(sample()).unwrap();
        assert_eq!(config.swd.device, "/dev/spidev0.0");
        assert_eq!(config.swd.speed_khz, 1000);
    }

    #[test]
    fn swd_settings_are_validated() {
        let empty = format!("{}\n[swd]\ndevice = \" \"\n", sample());
        assert!(Config::parse(&empty).is_err());
        let zero = format!("{}\n[swd]\nspeed_khz = 0\n", sample());
        assert!(Config::parse(&zero).is_err());
        let fast = format!("{}\n[swd]\nspeed_khz = 50000\n", sample());
        assert!(Config::parse(&fast).is_err());
    }

    #[test]
    fn an_absent_gauge_section_uses_the_installed_i2c_bus() {
        let config = Config::parse(sample()).unwrap();
        assert!(config.gauge.enabled);
        assert_eq!(config.gauge.device, "/dev/i2c-1");
        assert_eq!(config.gauge.address, 0x55);
        assert_eq!(config.gauge.history_days, 30);
        assert_eq!(
            config.gauge.history_file,
            PathBuf::from("/var/lib/xbot/gauge-history.csv")
        );
    }

    #[test]
    fn gauge_settings_are_validated() {
        let empty = format!("{}\n[gauge]\nenabled = true\ndevice = \" \"\n", sample());
        assert!(Config::parse(&empty).is_err());
        let bad_address = format!("{}\n[gauge]\naddress = 7\n", sample());
        assert!(Config::parse(&bad_address).is_err());
        let relative_history = format!("{}\n[gauge]\nhistory_file = \"gauge.csv\"\n", sample());
        assert!(Config::parse(&relative_history).is_err());
        let zero_days = format!("{}\n[gauge]\nhistory_days = 0\n", sample());
        assert!(Config::parse(&zero_days).is_err());
        let long_history = format!("{}\n[gauge]\nhistory_days = 366\n", sample());
        assert!(Config::parse(&long_history).is_err());
        let disabled = format!("{}\n[gauge]\nenabled = false\ndevice = \"\"\n", sample());
        assert!(Config::parse(&disabled).is_ok());
    }

    #[test]
    fn an_absent_lidar_section_defaults_to_the_udev_name() {
        let config = Config::parse(sample()).unwrap();
        assert!(config.lidar.enabled);
        assert_eq!(config.lidar.device, "/dev/xbot-lidar");
    }

    #[test]
    fn a_disabled_lidar_needs_no_device_but_an_enabled_one_does() {
        let disabled = format!("{}\n[lidar]\nenabled = false\ndevice = \"\"\n", sample());
        assert!(Config::parse(&disabled).is_ok());
        let enabled = format!("{}\n[lidar]\ndevice = \" \"\n", sample());
        assert!(Config::parse(&enabled).is_err());
    }

    #[test]
    fn short_passwords_and_bad_addresses_are_rejected() {
        let short = sample().replace("correct horse battery", "short");
        assert!(Config::parse(&short).is_err());
        let bad = sample().replace("0.0.0.0:443", "not-an-address");
        assert!(Config::parse(&bad).is_err());
    }
}
