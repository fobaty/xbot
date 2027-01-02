//! Shared mission state: link health, telemetry, the web deadman and events.
//!
//! The service is not an authority on its own. It requests mission arming
//! from an explicit ARM click, keeps the arm flag in its outgoing SETPOINT
//! frames during degraded tick stalls after the first accepted tick, and the
//! Pico applies its own arming gate and expires mission authority without a
//! fresh heartbeat.

use std::collections::hash_map::RandomState;
use std::collections::{HashMap, VecDeque};
use std::hash::{BuildHasher, Hasher};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::Serialize;
use tokio::sync::{Mutex, Notify, RwLock};
use xbot_core::state::State;
use xbot_lidar::{ParserStats, Scan, ScanStats};
use xbot_nav_core::{
    attitude_at_before, project_scan_timed, scan_period_s, Attitude, AttitudePoint, Point, Pose,
    ProjectedScan,
};
use xbot_record::{Record, ScanAttitude, ScanAttitudeSample};
use xbot_remote::{FeedMeta, FeedOdom, FeedScan, ObservationFeed, PROTOCOL_VERSION};

use crate::mapper::{
    MappingCommand, MappingControl, MappingRecorder, MappingStartError, MappingStopError,
    MappingUpdateError, SavedMap,
};
use crate::mapview::{LiveMapView, MapView};
use crate::nav::{
    delete_map_file, NavCommand, NavControl, NavDeleteError, NavPoseError, NavSelectError,
};

use crate::audio::Audio;
use crate::camera::Camera;
use crate::config::{
    AudioConfig, CameraConfig, GaugeConfig, LidarConfig, LoggingConfig, MappingConfig, MappingMode,
    MotionRecordingConfig, NavigationConfig, RecordingConfig, SwdConfig,
};
use crate::control::{
    apply_deadband, clamp_axis, forward_speed_mps, setpoint_from_wheels, DriveSmoother, WheelScale,
};
use crate::devices;
use crate::diagnostics::{Diagnostics, DiagnosticsInfo, RuntimeCounters};
use crate::gauge;
use crate::motion_record::{HoldStatusRef, LidarRef, MotionLog, MotionRunInfo, MotionStartError};
use crate::network;
use crate::odometry::{OdomStatus, OdometryInfo};
use crate::protocol::{
    BenchGains, BenchMotorCommand, BenchTuneCommand, Detail, HoldStatus, HomeBaseStatus, HomeMode,
    HomeStatus, ImuCalibration, Motion, RadioChannels, RadioLink, Telemetry, TofFrame,
    TofGridChunk, TofGridReassembler, TofZone, AUTHORITY_CONSOLE, AUTHORITY_MISSION,
    AUTHORITY_RADIO,
};
use crate::record::{telemetry_decimation, Recorder, SampleFields};
use crate::runlog::{odom_info, scan_info, RunInfo, RunLog};
use crate::ui_settings;

include!(concat!(env!("OUT_DIR"), "/mission_config.rs"));

const SESSION_TIMEOUT: Duration = Duration::from_secs(12 * 60 * 60);
const EVENT_CAPACITY: usize = 200;
/// DETAIL arrives at 10 Hz; the archive keeps one second of it. The live page
/// still gets every frame through the in-memory tail.
const DETAIL_LOG_EVERY: u64 = 10;
/// A DISARM burst covers five frames at the 20 ms control period: enough that
/// one lost UART frame cannot swallow an operator stop.
const DISARM_BURST_FRAMES: u8 = 5;
/// While the Pico has not confirmed `IDLE`, repeat the burst once per second.
const DISARM_RETRY_FRAMES: u16 = 50;
/// Home commands repeat over three control periods; the Pico acts once.
const HOME_COMMAND_REPEAT: u8 = 3;
/// Sleep commands repeat like a home command: one lost frame must not leave
/// the page and the Pico disagreeing about whether the robot is awake.
const SLEEP_COMMAND_REPEAT: u8 = 3;
/// A released bench motor demand and a tune command repeat a few times so one
/// lost UART frame cannot leave the Pico holding the old demand or gains.
const BENCH_COMMAND_REPEAT: u8 = 3;
/// The page refreshes a held bench demand at 10 Hz; stop repeating well before
/// the Pico's own hold timeout would drop it so the service controls release.
const BENCH_REFRESH_TIMEOUT: Duration = Duration::from_millis(BENCH_HOLD_MS);
/// A sleep request that is not confirmed within this window is treated as
/// failed, so a Pico reboot cannot leave the page waiting forever.
const SLEEP_CONFIRM_GRACE: Duration = Duration::from_secs(2);
/// A host-side gap at or above this counts as a runtime stall in the Live
/// diagnostics counters and classifies a telemetry-stale arm release as a host
/// stall rather than a link/Pico loss. It is well above normal jitter at the
/// 20 ms control period and below the 500 ms telemetry timeout.
const HOST_STALL_MIN_MS: u64 = 250;
/// Per-frame faults (CRC retries, short IMU or mainboard gaps) only bump the
/// Pico counters and are too frequent to log one line per frame. The archive
/// keeps the running total in telemetry, so the event log only speaks when the
/// counters change behaviour. A minute is the comparison window.
const FAULT_SUMMARY_INTERVAL: Duration = Duration::from_secs(60);
/// A guard that was already ticking is a change worth a line when it moves at
/// least this many increments faster than in the previous window, or three
/// times as fast. A steady line-noise background must stay quiet.
const FAULT_RATE_JUMP_ABS: u32 = 100;
const FAULT_RATE_JUMP_FACTOR: u32 = 3;
/// Unified journal row period. One sample per second matches the DETAIL log
/// rate and keeps a long archive small enough for per-mode analysis.
const JOURNAL_INTERVAL: Duration = Duration::from_secs(1);
/// Telemetry attitude samples kept so the average for a revolution can find
/// the sample that precedes its start and interpolate across the window.
const ATTITUDE_HISTORY: Duration = Duration::from_millis(500);
/// Nominal revolution window when no scan period is available. The chassis
/// sway is about 1.15 Hz, so averaging half a second lagged and damped the
/// tilt; averaging the actual revolution follows the scan plane that produced
/// the points.
const ATTITUDE_NOMINAL_WINDOW: Duration = Duration::from_millis(100);
/// Window bounds for one revolution, matching the scan-period clamp.
const ATTITUDE_MIN_WINDOW: Duration = Duration::from_millis(20);
const ATTITUDE_MAX_WINDOW: Duration = Duration::from_millis(200);
/// Newest attitude sample older than this is stale: tilt compensation falls
/// back to level instead of projecting with an old chassis angle.
const ATTITUDE_MAX_AGE: Duration = Duration::from_millis(250);
/// DETAIL `imu_age_ms` above this marks the Pico's latest IMU sample stale.
const ATTITUDE_IMU_STALE_MS: u32 = 250;
/// Hard cap on buffered attitude samples even if telemetry runs faster.
const ATTITUDE_SAMPLE_LIMIT: usize = 64;
/// The gauge background sampler runs every 5 s; a reading older than this is
/// treated as absent so stale current is never integrated as fresh energy.
const GAUGE_FRESH_MS: u64 = 12_000;
/// A stalled journal task must not attribute a large gap to one mode/sample.
const JOURNAL_MAX_GAP: Duration = Duration::from_secs(5);

/// Why a control request was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlError {
    LinkDown,
    TelemetryStale,
    NotIdle,
    Stopped,
    LeaseExpired,
    OutOfRange,
    /// The navigation task owns the wheels; a manual setpoint is refused.
    NavigationActive,
    /// `[navigation] enabled` is false, so no goal can be accepted.
    NavigationOff,
    /// No goal is engaged, so a navigation setpoint has nothing to serve.
    NavigationIdle,
    /// A navigation route was empty, too long or contained a non-finite point.
    NavigationGoal,
    /// `[navigation] remote` is false, so no command-post setpoint is accepted.
    RemoteOff,
    /// The command post owns the wheels; a manual setpoint is refused.
    RemoteActive,
    /// Sleep mode holds the Pico dark and disarmed; wake it first.
    Sleeping,
    /// Sleep was requested while the chassis still balances or holds authority.
    NotStill,
    /// The bench test requires IDLE with no arm authority.
    BenchNotIdle,
    /// A bench motor demand was outside -1..=1 or not finite.
    BenchOutOfRange,
    /// A bench gain set was outside 0..=1 or not finite.
    BenchInvalidGains,
}

impl ControlError {
    pub const fn message(self) -> &'static str {
        match self {
            Self::LinkDown => "mission link is not open",
            Self::TelemetryStale => "robot telemetry is stale",
            Self::NotIdle => "robot is not idle; ARM is refused",
            Self::Stopped => "STOP is latched; press ARM to release",
            Self::LeaseExpired => "web control lease expired before the first tick",
            Self::OutOfRange => "setpoint must be within -1..=1",
            Self::NavigationActive => "navigation owns the wheels; press NAV STOP first",
            Self::NavigationOff => "navigation is disabled in [navigation]",
            Self::NavigationIdle => "no navigation goal is engaged",
            Self::NavigationGoal => "navigation route must be a non-empty list of finite points",
            Self::RemoteOff => "remote command post is disabled in [navigation]",
            Self::RemoteActive => "remote command post owns the wheels; release it first",
            Self::Sleeping => "robot is asleep; wake it before arming",
            Self::NotStill => "sleep requires a disarmed, still robot",
            Self::BenchNotIdle => "bench test requires IDLE with no arm authority",
            Self::BenchOutOfRange => "bench demand must be within -1..=1",
            Self::BenchInvalidGains => "bench gains must be finite and within 0..=1",
        }
    }
}

/// Refusal text used in the event log and live diagnostics. Arm-gate reasons
/// reuse the Pico rejection labels so both REST errors and Pico rejections link
/// to the same `refusal.arm.*` catalog entry.
fn arm_refusal_reason(error: ControlError) -> &'static str {
    match error {
        ControlError::NotIdle => "robot is not idle (press DISARM first)",
        ControlError::Sleeping => "sleep mode is active",
        ControlError::TelemetryStale => "robot telemetry is stale",
        ControlError::LinkDown => "mission link is not open",
        other => other.message(),
    }
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct EventInfo {
    pub at_ms: u64,
    pub level: &'static str,
    pub text: String,
}

#[derive(Clone, Debug)]
struct EventEntry {
    at: Instant,
    level: &'static str,
    text: String,
}

#[derive(Clone, Debug)]
struct LinkStatus {
    open: bool,
    device: String,
    last_error: Option<String>,
    last_frame_at: Option<Instant>,
    frames: u64,
    crc_errors: u64,
    reconnects: u64,
}

#[derive(Clone, Copy, Debug)]
struct BenchDemand {
    throttle: f32,
    steer: f32,
    at: Instant,
}

#[derive(Clone, Debug)]
struct ControlState {
    /// Setpoint shaped for the next outgoing frame. During degraded mode this
    /// is the reduced-speed output, not the unscaled last command.
    throttle: f32,
    steer: f32,
    /// Last accepted command before degraded scaling: deadbanded manual stick
    /// input or navigation follower axes. Holding this separately keeps the
    /// reduced speed from compounding on every frame of a stall.
    command_throttle: f32,
    command_steer: f32,
    arm_requested: bool,
    arm_requested_at: Option<Instant>,
    last_setpoint_at: Option<Instant>,
    last_tick_at: Option<Instant>,
    lease_until: Option<Instant>,
    /// True while the browser tick link is degraded: after the first accepted
    /// tick, no tick has arrived for longer than `[time] command_timeout_ms`.
    /// The arm heartbeat stays alive and the last accepted manual command is
    /// held at the reduced speed fraction until ticks resume; navigation keeps
    /// fresh autonomous setpoints at full speed.
    link_degraded: bool,
    degraded_since: Option<Instant>,
    degraded_cause: Option<String>,
    /// Speed scale applied to accepted commands. 1.0 when healthy; slewed
    /// toward `MISSION_DEGRADED_SPEED_FRACTION` while degraded and back to
    /// 1.0 when ticks return so speed changes do not step.
    degraded_scale: f32,
    degraded_scale_at: Option<Instant>,
    /// Set by an explicit DISARM or STOP and cleared once telemetry proves the
    /// Pico reached `IDLE`. Authority expiry must never set it: that would stop
    /// the Pico instead of only removing thrust.
    disarm_pending: bool,
    /// Frames left in the current DISARM burst. The flag must repeat a few
    /// times because one lost frame would otherwise leave the robot balancing,
    /// but it must not stay asserted forever: the Pico treats every frame with
    /// it as a fresh stop request.
    disarm_burst: u8,
    /// Frames to wait before repeating the burst while the Pico still has not
    /// confirmed `IDLE`.
    disarm_retry: u16,
    /// Home capture requested by the page, repeated a few times so one lost
    /// UART frame cannot swallow an operator action.
    home_request: Option<HomeMode>,
    home_repeat: u8,
    /// Sleep state requested by the page, repeated like a home command.
    sleep_request: Option<bool>,
    sleep_repeat: u8,
    /// Bench open-loop demand refreshed by the page; `None` unless held.
    bench_motor: Option<BenchDemand>,
    /// Pending BENCH_MOTOR_OFF frames after release, expiry or a state change.
    bench_motor_off: u8,
    /// Pending tune command repeated like a home request.
    bench_tune_pending: Option<(BenchTuneCommand, u8)>,
    /// Last tune override requested from the page, for the settings card.
    bench_tune_active: Option<BenchGains>,
    /// Accepted ticks and the widest gap between them since this ARM. The
    /// browser cannot report a gap it never saw because the request aborted
    /// before reaching the Pi, so the server keeps its own copy for the page.
    ticks: u64,
    tick_gap_max_ms: u64,
}

/// Navigation possession requested from the page.
///
/// The page authorizes navigation instead of driving manually; the navigation
/// task then owns the axes until the operator stops it, disarms, another
/// authority takes over, or telemetry/link is lost. A browser tick stall keeps
/// the goal engaged with fresh follower setpoints. There is no second control
/// path: the task writes through the same [`MissionState::tick_navigation`]
/// gate the manual stick uses.
#[derive(Clone, Debug, Default)]
struct NavState {
    /// Ordered waypoints in the map frame; empty until the operator posts a route.
    route: Vec<Point>,
    /// Bumped on every operator route post so the navigation task recognises a
    /// re-post of the same waypoint list as a new command.
    revision: u64,
    /// True while the page has engaged navigation and not stopped it.
    authorized: bool,
}

/// Upper bound on waypoints in one posted route: far more than any indoor
/// trip needs while keeping the snapshot and planner work bounded.
const MAX_NAV_ROUTE_WAYPOINTS: usize = 256;

/// Command-post wheel proposals. The host owns the planner and the robot only
/// executes; expiration is a hard zero so a vanished host cannot leave motion.
#[derive(Clone, Debug, Default)]
struct RemoteState {
    active: bool,
    last_setpoint_at: Option<Instant>,
}

/// What the navigation task last did, for the page.
#[derive(Clone, Debug, Default)]
pub struct NavigationReport {
    pub pose: Option<Pose>,
    /// Active waypoint the follower is serving, when a route is engaged.
    pub goal: Option<Point>,
    /// Index of the active waypoint in the engaged route.
    pub waypoint_index: usize,
    /// Length of the current path, metres.
    pub path_m: Option<f64>,
    /// Planned path waypoints in the map frame.
    pub path_points: Vec<Point>,
    pub plan_error: Option<String>,
    /// Map-frame prior after applying the odometry anchor.
    pub prior_pose: Option<Pose>,
    pub match_rms_m: Option<f64>,
    pub match_inliers: Option<usize>,
    pub match_used: Option<usize>,
    pub match_converged: Option<bool>,
    pub match_error: Option<String>,
    pub relocalized: bool,
    pub relocalize_attempts: u64,
    pub relocalize_last_ms: Option<u64>,
    pub relocalize_max_ms: u64,
    pub anchor: Option<Pose>,
    pub anchor_source: String,
    pub state: String,
    pub left_mps: f64,
    pub right_mps: f64,
    pub steps: u64,
    pub holds: u64,
    pub scan_stamp_ms: Option<u64>,
}

/// What the live bench mapper last did, for the page.
#[derive(Clone, Debug, Default)]
pub struct MappingReport {
    pub pose: Option<Pose>,
    pub state: String,
    pub scans: u64,
    pub skipped_scans: u64,
    pub rays: u64,
    pub occupied_updates: u64,
    pub free_updates: u64,
    pub outside: u64,
    pub occupied_cells: usize,
    pub free_cells: usize,
    pub moving_cells: usize,
    pub moving_tracks: usize,
    /// Bumped whenever a revolution was integrated into the map.
    pub revision: u64,
    /// Revision covered by the published map view.
    pub view_revision: u64,
    /// Cells with tilt-derived height evidence and the number of height bands
    /// they cover.
    pub height_cells: usize,
    pub height_layers: usize,
    pub height_min_m: Option<f64>,
    pub height_max_m: Option<f64>,
    /// Wheel-mode scan-to-map tracker diagnostics; `None` in bench modes.
    pub tracking: Option<MappingTrackingReport>,
}

/// Scan-to-map tracking diagnostics for wheel-mode mapping.
#[derive(Clone, Debug, Default)]
pub struct MappingTrackingReport {
    pub matched: u64,
    pub rejected: u64,
    pub consecutive_rejected: u32,
    /// True after enough consecutive rejected matches to warn the operator.
    pub degraded: bool,
    pub last_attempted: bool,
    pub last_accepted: bool,
    pub last_rms_m: Option<f64>,
    pub last_inliers: Option<usize>,
    pub last_used: Option<usize>,
    pub last_correction_m: Option<f64>,
    pub last_correction_deg: Option<f64>,
    pub last_reason: Option<String>,
    /// Distance and heading between the corrected pose and raw odometry.
    pub odom_offset_m: f64,
    pub odom_offset_deg: f64,
}

/// Lifecycle of a runtime mapping session, separate from the live preview.
#[derive(Clone, Debug, Default)]
pub struct MappingSessionStatus {
    pub active: bool,
    pub busy: bool,
    pub session_path: Option<String>,
    pub saved_path: Option<String>,
    pub saved_scans: u64,
    pub saved_skipped_scans: u64,
    pub saved_occupied_cells: usize,
    pub saved_free_cells: usize,
    pub saved_outside: u64,
    pub saved_matched_scans: u64,
    pub saved_rejected_matches: u64,
    pub saved_keyframes: u64,
    pub saved_loop_closures: u64,
    pub saved_graph_correction_m: f64,
    pub saved_height_cells: usize,
    pub saved_height_layers: usize,
    pub saved_height_min_m: Option<f64>,
    pub saved_height_max_m: Option<f64>,
    pub error: Option<String>,
}

impl ControlState {
    const fn new() -> Self {
        Self {
            throttle: 0.0,
            steer: 0.0,
            command_throttle: 0.0,
            command_steer: 0.0,
            arm_requested: false,
            arm_requested_at: None,
            last_setpoint_at: None,
            last_tick_at: None,
            lease_until: None,
            link_degraded: false,
            degraded_since: None,
            degraded_cause: None,
            degraded_scale: 1.0,
            degraded_scale_at: None,
            disarm_pending: false,
            disarm_burst: 0,
            disarm_retry: 0,
            home_request: None,
            home_repeat: 0,
            sleep_request: None,
            sleep_repeat: 0,
            bench_motor: None,
            bench_motor_off: 0,
            bench_tune_pending: None,
            bench_tune_active: None,
            ticks: 0,
            tick_gap_max_ms: 0,
        }
    }

    fn zero(&mut self) {
        self.throttle = 0.0;
        self.steer = 0.0;
        self.command_throttle = 0.0;
        self.command_steer = 0.0;
        self.last_setpoint_at = None;
    }

    fn clear_degraded(&mut self, now: Option<Instant>) {
        self.link_degraded = false;
        self.degraded_since = None;
        self.degraded_cause = None;
        self.degraded_scale = 1.0;
        self.degraded_scale_at = now;
    }

    /// Latches an operator stop and starts a fresh DISARM burst.
    fn request_disarm(&mut self) {
        self.disarm_pending = true;
        self.disarm_burst = DISARM_BURST_FRAMES;
        self.disarm_retry = 0;
    }

    fn clear_disarm(&mut self) {
        self.disarm_pending = false;
        self.disarm_burst = 0;
        self.disarm_retry = 0;
    }

    /// Returns the DISARM flag for one outgoing frame. The flag is a burst, not
    /// a level: the Pico runs its stop path on every frame that carries it, so a
    /// permanently asserted bit would cancel any console or radio authority.
    fn next_disarm_flag(&mut self) -> bool {
        if !self.disarm_pending {
            return false;
        }
        if self.disarm_burst == 0 && self.disarm_retry > 0 {
            self.disarm_retry -= 1;
            return false;
        }
        if self.disarm_burst == 0 {
            self.disarm_burst = DISARM_BURST_FRAMES;
        }
        self.disarm_burst -= 1;
        if self.disarm_burst == 0 {
            self.disarm_retry = DISARM_RETRY_FRAMES;
        }
        true
    }

    fn request_home(&mut self, mode: HomeMode) {
        self.home_request = Some(mode);
        self.home_repeat = HOME_COMMAND_REPEAT;
    }

    fn next_home_command(&mut self) -> Option<HomeMode> {
        let mode = self.home_request?;
        if self.home_repeat == 0 {
            self.home_request = None;
            return None;
        }
        self.home_repeat -= 1;
        Some(mode)
    }

    fn clear_home_request(&mut self) {
        self.home_request = None;
        self.home_repeat = 0;
    }

    fn request_sleep(&mut self, sleeping: bool) {
        self.sleep_request = Some(sleeping);
        self.sleep_repeat = SLEEP_COMMAND_REPEAT;
    }

    fn next_sleep_command(&mut self) -> Option<bool> {
        let sleeping = self.sleep_request?;
        if self.sleep_repeat == 0 {
            self.sleep_request = None;
            return None;
        }
        self.sleep_repeat -= 1;
        Some(sleeping)
    }

    fn clear_sleep_request(&mut self) {
        self.sleep_request = None;
        self.sleep_repeat = 0;
    }

    fn request_bench_motor(&mut self, now: Instant, throttle: f32, steer: f32) {
        self.bench_motor = Some(BenchDemand {
            throttle,
            steer,
            at: now,
        });
        self.bench_motor_off = 0;
    }

    /// Drops a live demand and schedules the bounded OFF burst. A demand that
    /// was already absent does not queue redundant frames.
    fn clear_bench_motor(&mut self) {
        if self.bench_motor.take().is_some() {
            self.bench_motor_off = BENCH_COMMAND_REPEAT;
        }
    }

    fn next_bench_motor(&mut self, now: Instant) -> Option<BenchMotorCommand> {
        if let Some(demand) = self.bench_motor {
            if now.saturating_duration_since(demand.at) <= BENCH_REFRESH_TIMEOUT {
                return Some(BenchMotorCommand::Apply {
                    throttle: demand.throttle,
                    steer: demand.steer,
                });
            }
            self.bench_motor = None;
            self.bench_motor_off = BENCH_COMMAND_REPEAT;
        }
        if self.bench_motor_off > 0 {
            self.bench_motor_off -= 1;
            return Some(BenchMotorCommand::Off);
        }
        None
    }

    fn request_bench_tune(&mut self, command: BenchTuneCommand) {
        self.bench_tune_pending = Some((command, BENCH_COMMAND_REPEAT));
        if let BenchTuneCommand::Apply(gains) = command {
            self.bench_tune_active = Some(gains);
        } else {
            self.bench_tune_active = None;
        }
    }

    fn next_bench_tune(&mut self) -> Option<BenchTuneCommand> {
        let (command, repeat) = self.bench_tune_pending?;
        if repeat == 0 {
            self.bench_tune_pending = None;
            return None;
        }
        if repeat == 1 {
            self.bench_tune_pending = None;
        } else {
            self.bench_tune_pending = Some((command, repeat - 1));
        }
        Some(command)
    }

    fn clear_bench_requests(&mut self) {
        self.bench_motor = None;
        self.bench_motor_off = 0;
        self.bench_tune_pending = None;
    }
}

/// Live LiDAR health. The newest scan is kept here even while the port is down,
/// and `scan_at` is the host monotonic time of its closing revolution.
#[derive(Clone, Debug)]
struct LidarStatus {
    enabled: bool,
    open: bool,
    device: String,
    last_error: Option<String>,
    reconnects: u64,
    parser: ParserStats,
    scan_stats: ScanStats,
    frames_per_second: u32,
    scan: Option<Scan>,
    scan_at: Option<Instant>,
    /// Chassis attitude captured with `scan`; `None` when the IMU sample was
    /// missing or stale, in which case consumers fall back to a level plane.
    scan_attitude: Option<Attitude>,
    /// Per-bin attitude timeline captured with `scan` over the revolution window.
    scan_attitude_timeline: Vec<AttitudePoint>,
}

impl LidarStatus {
    fn new(device: String, enabled: bool) -> Self {
        Self {
            enabled,
            open: false,
            device,
            last_error: None,
            reconnects: 0,
            parser: ParserStats::default(),
            scan_stats: ScanStats::default(),
            frames_per_second: 0,
            scan: None,
            scan_at: None,
            scan_attitude: None,
            scan_attitude_timeline: Vec::new(),
        }
    }

    fn snapshot(&self, now: Instant) -> LidarInfo {
        let scan_age_ms = self
            .scan_at
            .map(|at| now.saturating_duration_since(at).as_millis() as u64);
        // A disabled driver or a revolution older than the window is "no scan"
        // for every consumer, whatever the counters say.
        let stale = !self.enabled || scan_age_ms.is_none_or(|age| age > LIDAR_SCAN_STALE_MS);
        LidarInfo {
            enabled: self.enabled,
            open: self.open,
            device: self.device.clone(),
            last_error: self.last_error.clone(),
            reconnects: self.reconnects,
            frames: self.parser.frames,
            crc_errors: self.parser.crc_errors,
            skipped: self.parser.skipped,
            implausible: self.parser.implausible,
            // The rate is measured inside the read loop, so a dead stream
            // would otherwise keep showing its last healthy value.
            frames_per_second: if stale { 0 } else { self.frames_per_second },
            revolutions: self.scan_stats.revolutions,
            bins: self.scan.as_ref().map_or(0, Scan::bins),
            coverage: self.scan.as_ref().map_or(0.0, Scan::coverage),
            points: self.scan.as_ref().map_or(0, |scan| scan.points),
            scan_age_ms,
            stale,
            stale_ms: LIDAR_SCAN_STALE_MS,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct AttitudeSample {
    at: Instant,
    pitch_rad: f64,
    roll_rad: f64,
}

/// Host-side arrival gaps measured as the mission sees them. Observe-only:
/// nothing here changes control or safety timeouts.
#[derive(Clone, Debug, Default)]
struct HostTiming {
    last_telemetry_at: Option<Instant>,
    telemetry_gap_last_ms: u64,
    telemetry_gap_max_ms: u64,
    last_next_frame_at: Option<Instant>,
    tick_gap_last_ms: u64,
    tick_gap_max_ms: u64,
    host_stalls: u64,
    last_host_stall_ms: u64,
    last_host_stall_at: Option<Instant>,
}

impl HostTiming {
    fn record_telemetry(&mut self, now: Instant) {
        if let Some(previous) = self.last_telemetry_at {
            let gap_ms = now.saturating_duration_since(previous).as_millis() as u64;
            self.telemetry_gap_last_ms = gap_ms;
            self.telemetry_gap_max_ms = self.telemetry_gap_max_ms.max(gap_ms);
            self.note_stall(now, gap_ms);
        }
        self.last_telemetry_at = Some(now);
    }

    fn record_next_frame(&mut self, now: Instant) {
        if let Some(previous) = self.last_next_frame_at {
            let gap_ms = now.saturating_duration_since(previous).as_millis() as u64;
            self.tick_gap_last_ms = gap_ms;
            self.tick_gap_max_ms = self.tick_gap_max_ms.max(gap_ms);
            self.note_stall(now, gap_ms);
        }
        self.last_next_frame_at = Some(now);
    }

    fn note_stall(&mut self, now: Instant, gap_ms: u64) {
        if gap_ms >= HOST_STALL_MIN_MS {
            self.host_stalls = self.host_stalls.saturating_add(1);
            self.last_host_stall_ms = gap_ms;
            self.last_host_stall_at = Some(now);
        }
    }

    fn recent_host_stall(&self, now: Instant) -> bool {
        self.last_host_stall_at.is_some_and(|at| {
            self.last_host_stall_ms >= HOST_STALL_MIN_MS
                && now.saturating_duration_since(at) <= Duration::from_millis(200)
        })
    }
}

#[derive(Clone)]
struct Inner {
    started: Instant,
    telemetry: Option<Telemetry>,
    telemetry_at: Option<Instant>,
    detail: Option<Detail>,
    detail_at: Option<Instant>,
    /// Recent chassis pitch/roll samples from BNO055 telemetry, averaged over
    /// one scan revolution to attach synchronized attitude to each scan.
    attitude_samples: VecDeque<AttitudeSample>,
    motion: Option<Motion>,
    motion_at: Option<Instant>,
    hold_status: Option<HoldStatus>,
    hold_status_at: Option<Instant>,
    radio: Option<RadioLink>,
    radio_at: Option<Instant>,
    radio_channels: Option<(RadioChannels, Instant)>,
    imu_calibration: Option<ImuCalibration>,
    /// Arrival of the latest IMU_CALIBRATION frame, even when it reports no
    /// calibration read yet, so the page can separate a missing frame from a
    /// missing sensor read.
    imu_calibration_at: Option<Instant>,
    tof: Option<TofFrame>,
    tof_at: Option<Instant>,
    home: Option<HomeStatus>,
    home_at: Option<Instant>,
    home_base: Option<HomeBaseStatus>,
    home_base_at: Option<Instant>,
    lidar: LidarStatus,
    odometry: OdomStatus,
    detail_frames: u64,
    last_detail_fault: Option<&'static str>,
    link: LinkStatus,
    control: ControlState,
    timing: HostTiming,
    /// Mission-layer ramp for manual setpoints. The mapping session selects
    /// its capped profile; ordinary stick driving uses full-range limits.
    /// Reset by any stop, disarm, stale command or navigation takeover.
    drive_smoother: DriveSmoother,
    nav: NavState,
    remote: RemoteState,
    navigation_enabled: bool,
    remote_enabled: bool,
    navigation: NavigationReport,
    navigation_map: String,
    mapping: MappingReport,
    mapping_session: MappingSessionStatus,
    mapping_enabled: bool,
    mapping_mode: String,
    mapping_origin_m: [f64; 2],
    mapping_cells: [usize; 2],
    mapping_resolution_m: f64,
    /// Sleep mode as requested by the page and the time of that request.
    /// `None` once confirmed or abandoned; the Pico confirms it in SLEEP.
    sleep_requested_at: Option<Instant>,
    /// Confirmed Pico sleep state and the time of the frame that reported it.
    sleep_confirmed: Option<(bool, Instant)>,
    stop_latched: bool,
    mission_was_armed: bool,
    events: VecDeque<EventEntry>,
    logger: Recorder,
    runs: RunLog,
    motion_log: MotionLog,
    diagnostics: Diagnostics,
    mapping_log: MappingRecorder,
    telemetry_every: u32,
    telemetry_frames: u64,
    journal_last_at: Option<Instant>,
    /// Start of the current one-minute fault window. `None` until the first
    /// telemetry frame after start or after a Pico reboot.
    fault_window_started: Option<Instant>,
    /// Counter totals captured at the window start. Only DETAIL carries them,
    /// so no window can be classified before the first DETAIL frame.
    window_start_counters: Option<[u32; 4]>,
    /// Per-counter deltas of the previous window. `None` until one full window
    /// has been observed: "changed" needs a baseline.
    previous_window_deltas: Option<[u32; 4]>,
    /// Perception handle used to request bounded event snapshots. It never
    /// participates in control decisions.
    camera: Arc<Camera>,
}

impl Inner {
    #[allow(clippy::too_many_arguments)]
    fn new(
        device: String,
        lidar: LidarStatus,
        navigation: &NavigationConfig,
        mapping: &MappingConfig,
        now: Instant,
        logger: Recorder,
        runs: RunLog,
        motion_log: MotionLog,
        mapping_log: MappingRecorder,
        camera: Arc<Camera>,
    ) -> Self {
        let mut inner = Self {
            started: now,
            telemetry: None,
            telemetry_at: None,
            detail: None,
            detail_at: None,
            attitude_samples: VecDeque::new(),
            motion: None,
            motion_at: None,
            hold_status: None,
            hold_status_at: None,
            radio: None,
            radio_at: None,
            radio_channels: None,
            imu_calibration: None,
            imu_calibration_at: None,
            tof: None,
            tof_at: None,
            home: None,
            home_at: None,
            home_base: None,
            home_base_at: None,
            lidar,
            odometry: OdomStatus::from_robot(),
            detail_frames: 0,
            last_detail_fault: None,
            link: LinkStatus {
                open: false,
                device,
                last_error: None,
                last_frame_at: None,
                frames: 0,
                crc_errors: 0,
                reconnects: 0,
            },
            control: ControlState::new(),
            timing: HostTiming::default(),
            drive_smoother: DriveSmoother::default(),
            nav: NavState::default(),
            remote: RemoteState::default(),
            // `remote = true` hands planning to a command post: the in-process
            // navigator must not run and compete for the same wheel authority.
            navigation_enabled: navigation.enabled && !navigation.remote,
            remote_enabled: navigation.remote,
            navigation: NavigationReport::default(),
            navigation_map: navigation.map.clone(),
            mapping: MappingReport {
                state: "idle".to_owned(),
                ..MappingReport::default()
            },
            mapping_session: MappingSessionStatus::default(),
            mapping_enabled: mapping.enabled,
            mapping_mode: mapping.mode.label().to_owned(),
            mapping_origin_m: mapping.origin_m,
            mapping_cells: mapping.cells,
            mapping_resolution_m: mapping.resolution_m,
            sleep_requested_at: None,
            sleep_confirmed: None,
            stop_latched: false,
            mission_was_armed: false,
            events: VecDeque::new(),
            telemetry_every: logger.telemetry_every().max(1),
            logger,
            runs,
            motion_log,
            diagnostics: Diagnostics::in_memory(),
            mapping_log,
            telemetry_frames: 0,
            journal_last_at: None,
            fault_window_started: None,
            window_start_counters: None,
            previous_window_deltas: None,
            camera,
        };
        inner.record_event(now, "info", "mission service started");
        inner
    }

    fn uptime_ms(&self, now: Instant) -> u64 {
        now.saturating_duration_since(self.started).as_millis() as u64
    }

    fn record_event(&mut self, now: Instant, level: &'static str, text: impl Into<String>) {
        let text = text.into();
        let uptime_ms = self.uptime_ms(now);
        let mode = self.mode(now);
        self.logger.record_event(uptime_ms, level, &text, mode);
        self.runs
            .send(Record::event(uptime_ms, format!("{level}: {text}")));
        self.motion_log.record_event(uptime_ms, level, &text);
        self.diagnostics.observe_event(uptime_ms, level, &text);
        if self.events.len() == EVENT_CAPACITY {
            let _ = self.events.pop_front();
        }
        self.events.push_back(EventEntry {
            at: now,
            level,
            text: text.clone(),
        });
        self.camera.on_event(level, &text);
    }

    /// Classifies the current operating mode for events and journal samples.
    /// Offline wins over every stored state so a dead link never attributes
    /// time or energy to the last Pico mode.
    fn mode(&self, now: Instant) -> &'static str {
        if !self.link.open || !self.telemetry_fresh(now) {
            return "offline";
        }
        let Some(telemetry) = self.telemetry else {
            return "offline";
        };
        if self.sleep_active(now) {
            return "sleep";
        }
        match State::from_tag(telemetry.state) {
            Some(State::Fault) => return "fault",
            Some(State::EStop) => return "e-stop",
            Some(State::Shutdown) => return "shutdown",
            Some(State::Boot) => return "boot",
            Some(State::SelfTest) => return "self-test",
            _ => {}
        }
        if self.nav.authorized {
            return "navigation";
        }
        match State::from_tag(telemetry.state) {
            Some(State::Idle) => "idle",
            Some(State::Balance) => "balance",
            Some(State::Damping) => "damping",
            _ => "unknown",
        }
    }

    /// Writes one unified 1 Hz sample: the current mode, Pico telemetry and
    /// DETAIL, the fresh gauge reading and the energy increment since the last
    /// tick. The first tick has no preceding interval, so it writes no energy.
    fn record_journal_sample(&mut self, now: Instant, gauge_reading: Option<&gauge::Readings>) {
        let dt_ms = match self.journal_last_at {
            Some(previous) => {
                let elapsed = now.saturating_duration_since(previous);
                if elapsed > JOURNAL_MAX_GAP {
                    0
                } else {
                    (elapsed.as_millis() as u32).min(JOURNAL_MAX_GAP.as_millis() as u32)
                }
            }
            None => 0,
        };
        self.journal_last_at = Some(now);
        let mode = self.mode(now);
        let telemetry = self.telemetry;
        let detail = self.detail;
        let delta = gauge_reading
            .map(|readings| gauge::energy_delta(readings, dt_ms))
            .unwrap_or_default();
        let sample = SampleFields {
            mode: mode.to_owned(),
            dt_ms,
            state: telemetry.map(|telemetry| telemetry.state_name().to_owned()),
            armed: telemetry.is_some_and(|telemetry| telemetry.mission_armed()),
            authority: telemetry.map_or(0, |telemetry| telemetry.authority),
            rejection: telemetry.map_or(0, |telemetry| telemetry.rejection),
            navigation: self.nav.authorized,
            sleep: self.sleep_active(now),
            pitch_deg: telemetry.map(|telemetry| telemetry.pitch_deg),
            roll_deg: telemetry.map(|telemetry| telemetry.roll_deg),
            speed_r_rpm: telemetry.map(|telemetry| telemetry.speed_r_rpm),
            speed_l_rpm: telemetry.map(|telemetry| telemetry.speed_l_rpm),
            forward_mps: telemetry.map(|telemetry| {
                forward_speed_mps(telemetry.speed_r_rpm, telemetry.speed_l_rpm, WHEEL_RADIUS_M)
            }),
            battery_v: telemetry.map(|telemetry| telemetry.battery_v),
            faults: telemetry.map(|telemetry| telemetry.faults),
            heading_deg: detail.map(|detail| detail.heading_deg),
            gyro_x_deg_s: detail.map(|detail| detail.gyro_x_deg_s),
            gyro_y_deg_s: detail.map(|detail| detail.gyro_y_deg_s),
            gyro_z_deg_s: detail.map(|detail| detail.gyro_z_deg_s),
            imu_temp_c: detail.map(|detail| detail.imu_temp_c),
            current_r_a: detail.map(|detail| detail.current_r_a),
            current_l_a: detail.map(|detail| detail.current_l_a),
            board_temp_c: detail.map(|detail| detail.board_temp_c),
            mainboard_status: detail
                .and_then(|detail| detail.mainboard_status)
                .map(str::to_owned),
            last_fault: detail
                .and_then(|detail| detail.last_fault)
                .map(str::to_owned),
            gauge_voltage_mv: gauge_reading.map(|readings| readings.voltage_mv),
            gauge_current_ma: gauge_reading.map(|readings| readings.current_ma),
            gauge_soc_percent: gauge_reading.map(|readings| readings.state_of_charge_percent),
            power_w: gauge_reading.map(|_| delta.power_w as f32),
            energy_wh: delta.energy_wh,
            charge_mah: delta.charge_mah,
        };
        self.logger
            .record_sample(crate::record::unix_ms(), self.uptime_ms(now), &sample);
    }

    fn telemetry_age(&self, now: Instant) -> Option<Duration> {
        self.telemetry_at
            .map(|at| now.saturating_duration_since(at))
    }

    fn telemetry_fresh(&self, now: Instant) -> bool {
        self.telemetry_age(now)
            .is_some_and(|age| age <= Duration::from_millis(MISSION_TELEMETRY_TIMEOUT_MS))
    }

    /// Confirmed sleep, not the last request: a lost link must not let the
    /// page claim the robot is dark, and a stale confirmation expires with the
    /// telemetry it arrived on.
    fn sleep_active(&self, now: Instant) -> bool {
        self.sleep_confirmed.is_some_and(|(sleeping, at)| {
            sleeping
                && now.saturating_duration_since(at)
                    <= Duration::from_millis(MISSION_TELEMETRY_TIMEOUT_MS)
        })
    }

    /// Refusal reason for powering off the Raspberry Pi. Shutting the mission
    /// host down must not cut telemetry and the deadman while the robot is
    /// armed or balancing; a closed link or missing fresh telemetry is already
    /// offline and safe to leave. A disconnected Pico leaves the Pi UART device
    /// open, so freshness is what distinguishes it from a live robot.
    fn shutdown_blocker(&self, now: Instant) -> Option<&'static str> {
        if self.control.arm_requested {
            return Some("disarm mission authority before shutdown");
        }
        if self.control.bench_motor.is_some() || self.control.bench_motor_off > 0 {
            return Some("release the bench motor demand before shutdown");
        }
        if self.nav.authorized {
            return Some("stop navigation before shutdown");
        }
        if !self.link.open {
            return None;
        }
        let telemetry = self.telemetry.filter(|_| self.telemetry_fresh(now))?;
        let state = State::from_tag(telemetry.state);
        let armed = telemetry.mission_armed() || telemetry.authority != 0;
        if armed || matches!(state, Some(State::Balance | State::Damping)) {
            return Some("robot is armed or balancing; disarm and wait for IDLE");
        }
        if state != Some(State::Idle) {
            return Some("Pico is not IDLE; wait until the robot is idle");
        }
        None
    }

    fn release_cause(&self, now: Instant, reason: &str) -> &'static str {
        if reason.starts_with("telemetry stale") {
            if self.timing.recent_host_stall(now) {
                "host_stall"
            } else {
                "link_pico"
            }
        } else if reason.starts_with("web control lease expired") {
            if self.timing.recent_host_stall(now) {
                "host_stall"
            } else {
                "web"
            }
        } else if reason.starts_with("mission link lost") {
            "link"
        } else if reason.starts_with("Pico released") || reason.starts_with("Pico entered sleep") {
            "pico"
        } else if reason.starts_with("DISARM") || reason.starts_with("STOP") {
            "operator"
        } else if reason.starts_with("ARM refused") {
            "arm_gate"
        } else {
            "other"
        }
    }

    /// Reports the telemetry gap and control tick gap visible at `now`. The
    /// telemetry figure is the age of the last frame, so a release triggered
    /// by the stale timeout before the next telemetry frame decodes still
    /// records the full observed gap rather than the previous normal interval.
    fn release_gaps(&self, now: Instant) -> (u64, u64) {
        let telemetry_gap_ms = self
            .telemetry_at
            .map(|at| now.saturating_duration_since(at).as_millis() as u64)
            .unwrap_or_default()
            .max(self.timing.telemetry_gap_last_ms);
        (telemetry_gap_ms, self.timing.tick_gap_last_ms)
    }

    fn note_arm_release(&mut self, now: Instant, reason: &str, cause: &'static str) {
        let (telemetry_gap_ms, tick_gap_ms) = self.release_gaps(now);
        let uptime_ms = self.uptime_ms(now);
        self.diagnostics.observe_arm_release(
            uptime_ms,
            reason,
            cause,
            telemetry_gap_ms,
            tick_gap_ms,
        );
    }

    fn release_arm(&mut self, now: Instant, reason: &str) {
        if self.control.arm_requested
            || self.control.lease_until.is_some()
            || self.control.link_degraded
        {
            let cause = self.release_cause(now, reason);
            let (telemetry_gap_ms, tick_gap_ms) = self.release_gaps(now);
            self.control.arm_requested = false;
            self.control.arm_requested_at = None;
            self.control.lease_until = None;
            self.control.clear_degraded(Some(now));
            self.control.zero();
            self.drive_smoother.reset();
            self.clear_navigation();
            let text = format!(
                "{reason} [cause: {cause}; telemetry gap {telemetry_gap_ms} ms; control tick gap {tick_gap_ms} ms]"
            );
            self.record_event(now, "warn", text);
            self.note_arm_release(now, reason, cause);
        }
    }

    fn runtime_counters(&self) -> RuntimeCounters {
        RuntimeCounters {
            telemetry_gap_max_ms: self.timing.telemetry_gap_max_ms,
            telemetry_gap_last_ms: self.timing.telemetry_gap_last_ms,
            control_tick_gap_max_ms: self.timing.tick_gap_max_ms,
            control_tick_gap_last_ms: self.timing.tick_gap_last_ms,
            host_stalls: self.timing.host_stalls,
            last_host_stall_ms: self.timing.last_host_stall_ms,
            relocalize_attempts: self.navigation.relocalize_attempts,
            relocalize_last_ms: self.navigation.relocalize_last_ms,
            relocalize_max_ms: self.navigation.relocalize_max_ms,
        }
    }

    fn lease_expired(&self, now: Instant) -> bool {
        self.control
            .lease_until
            .is_none_or(|until| now.saturating_duration_since(until) > Duration::ZERO)
    }

    /// Names the startup stall that let ARM expire before any browser tick
    /// arrived. Once one tick has been accepted, the authority window no longer
    /// releases the arm: a stale tick stream enters degraded mode instead.
    fn lease_expiry_text(&self, now: Instant, context: &str) -> String {
        let window_ms = (MISSION_AUTHORITY_WINDOW_MS.round() as u64).max(MISSION_ARM_ACK_MS);
        match self.control.arm_requested_at {
            Some(armed_at) => {
                let waited = now.saturating_duration_since(armed_at).as_millis() as u64;
                format!(
                    "web control lease expired{context} before the first tick: waited {waited} ms after ARM (ack window {window_ms} ms); thrust released, Pico keeps balancing"
                )
            }
            None => format!(
                "web control lease expired{context} before the first tick (ack window {window_ms} ms); thrust released, Pico keeps balancing"
            ),
        }
    }

    fn expire_lease(&mut self, now: Instant, context: &str) {
        let reason = self.lease_expiry_text(now, context);
        self.release_arm(now, &reason);
    }

    /// Enters semi-managed degraded control when a browser tick gap passes the
    /// command timeout after the first accepted tick. Mission authority is not
    /// released: the last accepted command is held at reduced speed and the
    /// Pico ToF gate stays active until ticks resume.
    fn update_link_degraded(&mut self, now: Instant, context: &str) {
        if self.control.link_degraded {
            return;
        }
        let Some(last) = self.control.last_tick_at else {
            return;
        };
        let timeout_ms = COMMAND_TIMEOUT_MS.round() as u64;
        let age = now.saturating_duration_since(last);
        if age <= Duration::from_millis(timeout_ms) {
            return;
        }
        let gap = age.as_millis() as u64;
        let percent = (MISSION_DEGRADED_SPEED_FRACTION * 100.0).round() as u64;
        self.control.link_degraded = true;
        self.control.degraded_since = Some(now);
        self.control.degraded_cause = Some("browser-to-Pi tick stalled".to_owned());
        // Navigation and the command post are autonomous and keep refreshing
        // their setpoints, so slowing them would create a stall rather than
        // hold a stale manual stick.
        let held = if self.nav.authorized {
            "navigation keeps fresh setpoints at full speed".to_owned()
        } else if self.remote.active {
            "remote command post keeps fresh setpoints at full speed".to_owned()
        } else {
            format!("holding last command at {percent}% speed")
        };
        self.record_event(
            now,
            "warn",
            format!(
                "web link degraded{context}: no tick for {gap} ms (command timeout {timeout_ms} ms); {held}, arm authority kept, waiting for reconnect"
            ),
        );
    }

    /// Ends degraded mode on the next accepted browser tick. The speed scale
    /// ramps back to full rather than stepping, while the lease and any
    /// navigation goal stay engaged.
    fn end_link_degraded(&mut self, now: Instant, gap_ms: u64) {
        if !self.control.link_degraded {
            return;
        }
        let since_ms = self
            .control
            .degraded_since
            .map(|at| now.saturating_duration_since(at).as_millis() as u64)
            .unwrap_or(0);
        self.control.link_degraded = false;
        self.control.degraded_since = None;
        self.control.degraded_cause = None;
        self.record_event(
            now,
            "info",
            format!(
                "web link restored: ticks resumed after {gap_ms} ms gap (degraded {since_ms} ms); arm authority retained, speed ramping to full"
            ),
        );
    }

    /// Slews the degraded speed scale toward its current target. Uses the
    /// manual drive rate cap from robot.toml so entering degraded mode and
    /// recovering never step the setpoint. A wall-clock stall longer than the
    /// transition snaps directly to the target so a late frame cannot keep an
    /// expired speed scale.
    fn advance_degraded_scale(&mut self, now: Instant) {
        let target = if self.control.link_degraded {
            MISSION_DEGRADED_SPEED_FRACTION
        } else {
            1.0
        };
        if !self.control.degraded_scale.is_finite() {
            self.control.degraded_scale = target;
        }
        let dt = self
            .control
            .degraded_scale_at
            .map(|at| now.saturating_duration_since(at).as_secs_f32())
            .unwrap_or(0.0);
        self.control.degraded_scale_at = Some(now);
        let max_step = MANUAL_DRIVE_MAX_RATE_PER_S * dt;
        let delta = target - self.control.degraded_scale;
        if !max_step.is_finite() || delta.abs() <= max_step {
            self.control.degraded_scale = target;
        } else {
            self.control.degraded_scale += delta.signum() * max_step;
        }
    }

    /// Manual command path: shape `[drive]` or `[mapping]`-limited targets
    /// through the drive smoother at the current degraded scale.
    fn step_manual_command(&mut self, now: Instant) {
        let scale = self.control.degraded_scale;
        let throttle = self.control.command_throttle * scale;
        let steer = self.control.command_steer * scale;
        let (throttle, steer) = if self.mapping_session.active {
            self.drive_smoother.step_mapping(now, throttle, steer)
        } else {
            self.drive_smoother.step_manual(now, throttle, steer)
        };
        self.control.throttle = throttle;
        self.control.steer = steer;
    }

    /// Navigation already shapes its follower output and refreshes it from the
    /// autonomous task, so degraded link scaling never shrinks it. A stalled
    /// browser cannot turn a live navigation command into a crawl.
    fn refresh_navigation_output(&mut self) {
        self.control.throttle = self.control.command_throttle;
        self.control.steer = self.control.command_steer;
    }

    fn arm(&mut self, now: Instant) -> Result<(), ControlError> {
        let result = self.try_arm(now);
        if let Err(error) = result {
            self.record_event(
                now,
                "warn",
                format!("ARM refused: {}", arm_refusal_reason(error)),
            );
        }
        result
    }

    fn try_arm(&mut self, now: Instant) -> Result<(), ControlError> {
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        let already_armed = self
            .telemetry
            .is_some_and(|telemetry| telemetry.mission_armed());
        if !already_armed
            && self
                .telemetry
                .is_some_and(|telemetry| telemetry.state != State::Idle.tag())
        {
            return Err(ControlError::NotIdle);
        }
        if self.stop_latched {
            self.stop_latched = false;
        }
        self.control.arm_requested = true;
        self.control.arm_requested_at = Some(now);
        self.control.last_tick_at = None;
        self.control.ticks = 0;
        self.control.tick_gap_max_ms = 0;
        // The page cannot send its first tick until `/api/arm` answers, so a
        // busy Wi-Fi link or service must not expire the startup lease before
        // that response lands. The arm-ack window bounds only the wait for the
        // first accepted tick; later ticks refresh the displayed lease margin.
        self.control.lease_until = Some(
            now + Duration::from_millis(
                (MISSION_AUTHORITY_WINDOW_MS.round() as u64).max(MISSION_ARM_ACK_MS),
            ),
        );
        self.control.clear_disarm();
        self.control.clear_degraded(Some(now));
        self.control.zero();
        self.drive_smoother.reset();
        self.record_event(now, "warn", "ARM requested by web operator");
        Ok(())
    }

    /// Queues a home capture. The Pico decides whether the current state and
    /// sensors allow it; stale telemetry or a closed link is refused here so an
    /// unplugged robot does not look like it accepted the request.
    fn request_home(&mut self, now: Instant, mode: HomeMode) -> Result<(), ControlError> {
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        self.control.request_home(mode);
        let message = match mode {
            HomeMode::Restore => "home baseline restore requested".to_owned(),
            _ => format!("home calibration requested ({})", mode.label()),
        };
        self.record_event(now, "warn", message);
        Ok(())
    }

    fn take_home_command(&mut self) -> Option<HomeMode> {
        self.control.next_home_command()
    }

    /// Queues a sleep or wake request. Sleep releases every authority first, so
    /// the Pico never sees a setpoint and a sleep command in the same tick. A
    /// balancing chassis is refused here as well as on the Pico: the page must
    /// not show a mode the robot will reject.
    fn request_sleep(&mut self, now: Instant, sleeping: bool) -> Result<(), ControlError> {
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        if sleeping {
            let moving = self.telemetry.is_some_and(|telemetry| {
                telemetry.authority != 0
                    || matches!(
                        State::from_tag(telemetry.state),
                        Some(State::Balance | State::Damping)
                    )
            });
            if moving || self.control.arm_requested {
                return Err(ControlError::NotStill);
            }
            if !self.sleep_active(now) {
                self.control.clear_bench_motor();
                self.disarm(now);
                self.control.request_sleep(true);
                self.sleep_requested_at = Some(now);
            }
            self.record_event(
                now,
                "warn",
                "SLEEP requested: LED dark, arm authority released",
            );
        } else {
            if self.sleep_active(now) || self.sleep_requested_at.is_some() {
                self.control.request_sleep(false);
            }
            self.sleep_requested_at = None;
            self.record_event(now, "info", "WAKE requested");
        }
        Ok(())
    }

    fn take_sleep_command(&mut self) -> Option<bool> {
        self.control.next_sleep_command()
    }

    /// Validates a bench demand from the authenticated mission service. The
    /// Pico re-checks the same guards; this refuses early so the page never
    /// shows a hold that the robot will reject.
    fn request_bench_motor(
        &mut self,
        now: Instant,
        throttle: f32,
        steer: f32,
    ) -> Result<(), ControlError> {
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        let idle = self.telemetry.is_some_and(|telemetry| {
            telemetry.state == State::Idle.tag()
                && telemetry.authority == 0
                && !telemetry.mission_armed()
        });
        if !idle || self.control.arm_requested || self.control.disarm_pending {
            return Err(ControlError::BenchNotIdle);
        }
        if !throttle.is_finite()
            || !steer.is_finite()
            || !(-1.0..=1.0).contains(&throttle)
            || !(-1.0..=1.0).contains(&steer)
        {
            return Err(ControlError::BenchOutOfRange);
        }
        let starting = self.control.bench_motor.is_none();
        self.control.request_bench_motor(now, throttle, steer);
        if starting {
            self.record_event(
                now,
                "warn",
                format!("bench motor demand throttle {throttle:+.2}, steer {steer:+.2}"),
            );
        }
        Ok(())
    }

    fn clear_bench_motor(&mut self) {
        self.control.clear_bench_motor();
    }

    fn take_bench_motor_command(&mut self, now: Instant) -> Option<BenchMotorCommand> {
        let had_demand = self.control.bench_motor.is_some();
        let command = self.control.next_bench_motor(now);
        if had_demand
            && self.control.bench_motor.is_none()
            && matches!(command, Some(BenchMotorCommand::Off))
        {
            self.record_event(now, "warn", "bench motor demand expired or released");
        }
        command
    }

    /// Installs a bench gain override. Tune changes take effect at the next
    /// arm; the Pico keeps the current session's controller untouched and
    /// rejects the frame outside IDLE.
    fn request_bench_tune(&mut self, now: Instant, gains: BenchGains) -> Result<(), ControlError> {
        if gains.validate().is_err() {
            return Err(ControlError::BenchInvalidGains);
        }
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        let idle = self.telemetry.is_some_and(|telemetry| {
            telemetry.state == State::Idle.tag()
                && telemetry.authority == 0
                && !telemetry.mission_armed()
        });
        if !idle || self.control.arm_requested || self.control.disarm_pending {
            return Err(ControlError::BenchNotIdle);
        }
        self.control
            .request_bench_tune(BenchTuneCommand::Apply(gains));
        let values = gains.values();
        self.record_event(
            now,
            "warn",
            format!(
                "bench tune tilt {} {} {} / speed {} {} {} (next ARM)",
                values[0], values[1], values[2], values[3], values[4], values[5]
            ),
        );
        Ok(())
    }

    fn clear_bench_tune(&mut self, now: Instant) {
        self.control.request_bench_tune(BenchTuneCommand::Off);
        self.record_event(now, "info", "bench tune cleared: compiled gains restored");
    }

    fn take_bench_tune_command(&mut self) -> Option<BenchTuneCommand> {
        self.control.next_bench_tune()
    }

    fn update_sleep(&mut self, now: Instant, sleeping: bool) {
        let previous = self.sleep_confirmed.map(|(sleeping, _)| sleeping);
        self.sleep_confirmed = Some((sleeping, now));
        if sleeping {
            // Confirmed entry satisfies the page's request; the wake frame is
            // still on the wire and must not be repeated.
            self.control.clear_bench_motor();
            self.sleep_requested_at = None;
            if previous != Some(true) {
                self.release_arm(now, "Pico entered sleep: web arm released");
            }
        } else {
            // An awake frame may already be in flight while the entry request
            // travels the other way. Keep the queued command until the request
            // either confirms or ages out, so a Pico reboot does not leave the
            // page waiting on a frame that will never be answered.
            if self
                .sleep_requested_at
                .is_some_and(|at| now.saturating_duration_since(at) >= SLEEP_CONFIRM_GRACE)
            {
                self.sleep_requested_at = None;
                self.control.clear_sleep_request();
            }
            if previous == Some(true) {
                self.control.clear_sleep_request();
                self.record_event(now, "info", "Pico is awake");
            }
        }
    }

    fn disarm(&mut self, now: Instant) {
        let was_active = self.control.arm_requested
            || self.control.lease_until.is_some()
            || self.control.link_degraded;
        self.control.clear_bench_motor();
        self.control.arm_requested = false;
        self.control.arm_requested_at = None;
        self.control.last_tick_at = None;
        self.control.lease_until = None;
        self.control.clear_degraded(Some(now));
        self.control.zero();
        self.drive_smoother.reset();
        self.control.request_disarm();
        self.clear_navigation();
        self.stop_latched = false;
        self.record_event(now, "warn", "DISARM by web operator");
        if was_active {
            self.note_arm_release(now, "DISARM by web operator", "operator");
        }
    }

    fn stop(&mut self, now: Instant) {
        // STOP latches motion at zero but keeps the arm heartbeat alive so the
        // Pico holds BALANCE instead of dropping the chassis. Only an explicit
        // DISARM asks the Pico to leave BALANCE for IDLE.
        self.control.clear_bench_motor();
        self.control.clear_degraded(Some(now));
        self.control.zero();
        self.drive_smoother.reset();
        self.clear_navigation();
        self.stop_latched = true;
        self.record_event(
            now,
            "error",
            "STOP: mission setpoints zeroed, commands latched until ARM",
        );
    }

    fn clear_navigation(&mut self) {
        self.nav.route.clear();
        self.nav.authorized = false;
        self.remote = RemoteState::default();
    }

    fn stop_remote(&mut self, now: Instant, reason: &str) {
        if self.remote.active || self.remote.last_setpoint_at.is_some() {
            self.remote = RemoteState::default();
            self.control.zero();
            self.drive_smoother.reset();
            self.record_event(now, "warn", reason);
        }
    }

    fn expire_remote_if_stale(&mut self, now: Instant) {
        if !self.remote.active {
            return;
        }
        let timeout_ms = COMMAND_TIMEOUT_MS.round() as u64;
        let stale = self.remote.last_setpoint_at.is_none_or(|last| {
            now.saturating_duration_since(last) > Duration::from_millis(timeout_ms)
        });
        if stale {
            self.stop_remote(
                now,
                "remote command timed out: command post silent, wheels zeroed; Pico keeps balancing",
            );
        }
    }

    fn engage_navigation(&mut self, now: Instant, goal: Point) -> Result<(), ControlError> {
        self.engage_navigation_route(now, vec![goal])
    }

    fn engage_navigation_route(
        &mut self,
        now: Instant,
        route: Vec<Point>,
    ) -> Result<(), ControlError> {
        if !self.navigation_enabled {
            return Err(ControlError::NavigationOff);
        }
        if route.is_empty()
            || route.len() > MAX_NAV_ROUTE_WAYPOINTS
            || route.iter().any(|point| !point.is_finite())
        {
            return Err(ControlError::NavigationGoal);
        }
        self.nav.route = route;
        self.nav.revision = self.nav.revision.wrapping_add(1);
        self.nav.authorized = true;
        // The task owns the axes from here; a manual value left behind must not
        // be the first thing the follower's failure surfaces.
        self.control.zero();
        self.drive_smoother.reset();
        let first = self.nav.route[0];
        let text = if self.nav.route.len() == 1 {
            format!("NAV goal {:.2} m, {:.2} m engaged", first.x_m, first.y_m)
        } else {
            format!(
                "NAV route {} waypoints engaged (first {:.2} m, {:.2} m)",
                self.nav.route.len(),
                first.x_m,
                first.y_m
            )
        };
        self.record_event(now, "info", &text);
        Ok(())
    }

    fn disengage_navigation(&mut self, now: Instant) {
        if !self.nav.route.is_empty() || self.nav.authorized {
            self.clear_navigation();
            self.control.zero();
            self.drive_smoother.reset();
            self.record_event(now, "info", "NAV stopped by web operator");
        }
    }

    fn navigation_goal(&self) -> Option<Point> {
        if self.nav.authorized {
            self.nav.route.last().copied()
        } else {
            None
        }
    }

    fn navigation_route(&self) -> Option<(u64, Vec<Point>)> {
        if self.nav.authorized && !self.nav.route.is_empty() {
            Some((self.nav.revision, self.nav.route.clone()))
        } else {
            None
        }
    }

    /// A setpoint from the navigation task.
    ///
    /// It writes through the same state as the manual stick, so the Pico sees
    /// one authority. The page keeps the arm heartbeat and degraded detection
    /// alive; after the first tick a stale page enters degraded mode instead of
    /// releasing, and the task keeps steering with fresh follower setpoints.
    fn tick_navigation(
        &mut self,
        now: Instant,
        throttle: f32,
        steer: f32,
    ) -> Result<(), ControlError> {
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if self.nav.route.is_empty() || !self.nav.authorized {
            return Err(ControlError::NavigationIdle);
        }
        if self.stop_latched {
            return Err(ControlError::Stopped);
        }
        if !self.control.arm_requested {
            return Err(ControlError::LeaseExpired);
        }
        // Before the first browser tick the startup lease still bounds how
        // long the page may take to acknowledge ARM.
        if self.control.last_tick_at.is_none() && self.lease_expired(now) {
            self.expire_lease(now, " during navigation");
            return Err(ControlError::LeaseExpired);
        }
        let throttle = clamp_axis(throttle).map_err(|_| ControlError::OutOfRange)?;
        let steer = clamp_axis(steer).map_err(|_| ControlError::OutOfRange)?;
        self.update_link_degraded(now, " during navigation");
        // No deadband: the follower is already slow near the goal, and a
        // deadband would turn its final approach into a series of jumps.
        self.drive_smoother.reset();
        self.control.command_throttle = throttle;
        self.control.command_steer = steer;
        self.advance_degraded_scale(now);
        self.refresh_navigation_output();
        self.control.last_setpoint_at = Some(now);
        Ok(())
    }

    fn tick(
        &mut self,
        now: Instant,
        throttle: f32,
        steer: f32,
        nav: bool,
    ) -> Result<(), ControlError> {
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if self.stop_latched {
            return Err(ControlError::Stopped);
        }
        if !self.control.arm_requested {
            return Err(ControlError::LeaseExpired);
        }
        // Before the first tick the startup lease is the bounded ARM
        // acknowledgement window. A tick after that deadline releases arm.
        if self.control.last_tick_at.is_none() && self.lease_expired(now) {
            self.expire_lease(now, "");
            return Err(ControlError::LeaseExpired);
        }
        if self.nav.authorized && !nav {
            return Err(ControlError::NavigationActive);
        }
        let throttle = clamp_axis(throttle).map_err(|_| ControlError::OutOfRange)?;
        let steer = clamp_axis(steer).map_err(|_| ControlError::OutOfRange)?;
        let manual_zero = apply_deadband(throttle, MISSION_DEADBAND_FRACTION) == 0.0
            && apply_deadband(steer, MISSION_DEADBAND_FRACTION) == 0.0;
        if self.remote.active && !nav && !manual_zero {
            return Err(ControlError::RemoteActive);
        }
        // After the first tick the gap between accepted ticks is what the
        // degraded mode measures. The latency from ARM to the first tick is
        // the `/api/arm` response delay, not a heartbeat gap.
        let gap = self
            .control
            .last_tick_at
            .map(|previous| now.saturating_duration_since(previous).as_millis() as u64);
        if gap.is_some() {
            // A stall that ended before next_frame noticed it still gets a
            // degraded entry/restore pair, so the operator sees the cause.
            self.update_link_degraded(now, "");
        }
        if let (Some(gap_ms), true) = (gap, self.control.link_degraded) {
            self.end_link_degraded(now, gap_ms);
        }
        if let Some(gap_ms) = gap {
            self.control.tick_gap_max_ms = self.control.tick_gap_max_ms.max(gap_ms);
        }
        self.control.ticks = self.control.ticks.saturating_add(1);
        self.control.last_tick_at = Some(now);
        self.control.lease_until =
            Some(now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS.round() as u64));
        self.advance_degraded_scale(now);
        if nav {
            // The task owns the axes only while there is a goal to serve; a
            // heartbeat without one leaves the stick usable.
            self.nav.authorized = !self.nav.route.is_empty();
        } else if !self.remote.active {
            let throttle = apply_deadband(throttle, MISSION_DEADBAND_FRACTION);
            let steer = apply_deadband(steer, MISSION_DEADBAND_FRACTION);
            self.control.command_throttle = throttle;
            self.control.command_steer = steer;
            self.step_manual_command(now);
            self.control.last_setpoint_at = Some(now);
        }
        // While the command post owns the wheels, a zero manual tick only
        // refreshes the browser arm lease; it must not touch the remote axes
        // or its freshness timestamp.
        Ok(())
    }

    /// Command-post wheel speeds through the same arm, STOP and sleep gate as
    /// the local navigation task.
    fn tick_remote(
        &mut self,
        now: Instant,
        left_mps: f64,
        right_mps: f64,
    ) -> Result<(), ControlError> {
        if !self.remote_enabled {
            return Err(ControlError::RemoteOff);
        }
        if !left_mps.is_finite() || !right_mps.is_finite() {
            self.stop_remote(now, "remote setpoint refused: wheel speeds must be finite");
            return Err(ControlError::OutOfRange);
        }
        if self.sleep_active(now) {
            return Err(ControlError::Sleeping);
        }
        if self.stop_latched {
            return Err(ControlError::Stopped);
        }
        if !self.control.arm_requested {
            return Err(ControlError::LeaseExpired);
        }
        if self.control.last_tick_at.is_none() && self.lease_expired(now) {
            self.expire_lease(now, " during remote control");
            return Err(ControlError::LeaseExpired);
        }
        if self.nav.authorized {
            self.stop_remote(now, "remote setpoint refused: navigation owns the wheels");
            return Err(ControlError::NavigationActive);
        }
        let scale = WheelScale::from_robot();
        let (throttle, steer) = setpoint_from_wheels(left_mps, right_mps, &scale);
        self.remote.active = true;
        self.remote.last_setpoint_at = Some(now);
        self.drive_smoother.reset();
        self.control.command_throttle = throttle;
        self.control.command_steer = steer;
        self.control.throttle = throttle;
        self.control.steer = steer;
        self.control.last_setpoint_at = Some(now);
        Ok(())
    }

    /// Produces the next outgoing frame. Explicit stops, disarmed state,
    /// telemetry loss and the startup-without-first-tick deadline release the
    /// arm here; a browser tick gap after the first tick keeps the arm
    /// heartbeat alive in degraded mode at reduced speed instead.
    fn next_frame(&mut self, now: Instant) -> (f32, f32, bool, bool) {
        self.timing.record_next_frame(now);
        // Confirmation, not assumption: the stop is retried until the Pico
        // reports `IDLE` without mission authority, but only after at least one
        // flagged frame actually went out. Clearing on stale `IDLE` telemetry
        // could otherwise swallow an operator press made right after ARM.
        let idle = self.telemetry.is_some_and(|telemetry| {
            telemetry.state == State::Idle.tag() && !telemetry.mission_armed()
        });
        if self.control.disarm_pending && idle && self.control.disarm_burst < DISARM_BURST_FRAMES {
            self.control.clear_disarm();
        }
        let disarm = self.control.next_disarm_flag();
        if self.sleep_active(now) {
            self.drive_smoother.reset();
            return (0.0, 0.0, false, disarm);
        }
        if self.stop_latched {
            // Keep sending an arm-flagged zero setpoint while STOP is latched:
            // the page stopped ticking, and dropping the arm heartbeat here
            // would release mission thrust instead of holding the chassis.
            self.drive_smoother.reset();
            self.control.throttle = 0.0;
            self.control.steer = 0.0;
            self.control.command_throttle = 0.0;
            self.control.command_steer = 0.0;
            return (0.0, 0.0, self.control.arm_requested, disarm);
        }
        if !self.control.arm_requested {
            self.drive_smoother.reset();
            return (0.0, 0.0, false, disarm);
        }
        if !self.telemetry_fresh(now) {
            self.release_arm(now, "telemetry stale: mission arm released");
            return (0.0, 0.0, false, false);
        }
        let mission_armed = self
            .telemetry
            .is_some_and(|telemetry| telemetry.mission_armed());
        if !mission_armed {
            let waited = self
                .control
                .arm_requested_at
                .map(|at| now.saturating_duration_since(at))
                .unwrap_or_default();
            if waited.as_millis() as u64 >= MISSION_ARM_ACK_MS {
                let reason = self
                    .telemetry
                    .and_then(|telemetry| telemetry.rejection_label())
                    .filter(|label| *label != "none")
                    .unwrap_or("no arm acknowledgement");
                let text = format!("ARM refused: {reason}");
                self.release_arm(now, &text);
                return (0.0, 0.0, false, false);
            }
        }
        // The startup lease is the only lease that releases: the page has not
        // delivered a first tick inside the ARM acknowledgement window yet.
        if self.control.last_tick_at.is_none() && self.lease_expired(now) {
            self.expire_lease(now, "");
            return (0.0, 0.0, false, false);
        }
        if !mission_armed {
            // Keep the heartbeat running while the Pico evaluates the request.
            self.drive_smoother.reset();
            return (0.0, 0.0, true, false);
        }
        self.expire_remote_if_stale(now);
        if self.control.last_tick_at.is_some() {
            let context = if self.nav.authorized {
                " during navigation"
            } else if self.remote.active {
                " during remote control"
            } else {
                ""
            };
            self.update_link_degraded(now, context);
            self.advance_degraded_scale(now);
            if self.control.link_degraded {
                if self.nav.authorized {
                    self.refresh_navigation_output();
                } else if !self.remote.active {
                    self.step_manual_command(now);
                }
                return (self.control.throttle, self.control.steer, true, false);
            }
        }
        let setpoint_fresh = self.control.last_setpoint_at.is_some_and(|at| {
            now.saturating_duration_since(at)
                <= Duration::from_millis(COMMAND_TIMEOUT_MS.round() as u64)
        });
        if setpoint_fresh {
            if self.nav.authorized && self.control.degraded_scale < 1.0 {
                self.refresh_navigation_output();
            }
            (self.control.throttle, self.control.steer, true, false)
        } else {
            self.drive_smoother.reset();
            self.control.throttle = 0.0;
            self.control.steer = 0.0;
            self.control.command_throttle = 0.0;
            self.control.command_steer = 0.0;
            (0.0, 0.0, true, false)
        }
    }

    fn update_telemetry(&mut self, now: Instant, telemetry: Telemetry) {
        self.timing.record_telemetry(now);
        let previous_state = self.telemetry.map(|old| old.state);
        let previous_authority = self.telemetry.map_or(0, |old| old.authority);
        let previous_rejection = self.telemetry.map(|old| old.rejection);
        let previous_faults = self.telemetry.map(|old| old.faults);
        self.telemetry = Some(telemetry);
        self.telemetry_at = Some(now);
        self.push_attitude_sample(now, telemetry);
        // Transitions are never sampled out, even when the archive logs at a
        // lower rate than the Pico frame rate.
        let changed = previous_state != Some(telemetry.state)
            || previous_authority != telemetry.authority
            || previous_rejection != Some(telemetry.rejection);
        self.telemetry_frames = self.telemetry_frames.wrapping_add(1);
        if changed
            || self
                .telemetry_frames
                .is_multiple_of(u64::from(self.telemetry_every))
        {
            self.logger
                .record_telemetry(self.uptime_ms(now), &telemetry);
        }
        if previous_state != Some(telemetry.state) {
            let level =
                if telemetry.state == State::Fault.tag() || telemetry.state == State::EStop.tag() {
                    "error"
                } else {
                    "info"
                };
            self.record_event(
                now,
                level,
                format!("state {}", crate::protocol::state_name(telemetry.state)),
            );
        }
        if previous_faults.is_some_and(|previous| telemetry.faults < previous) {
            // Counters live in RAM: a drop means the Pico rebooted. The window
            // baseline belongs to the previous session, so start over instead
            // of reporting a delta against a total that no longer includes it.
            self.fault_window_started = None;
            self.window_start_counters = None;
            self.previous_window_deltas = None;
            self.record_event(
                now,
                "warn",
                format!(
                    "Pico restarted: fault counters reset {} -> {}",
                    previous_faults.unwrap_or(0),
                    telemetry.faults
                ),
            );
        }
        self.update_fault_window(now, telemetry.faults);
        if telemetry.state != State::Idle.tag() || telemetry.authority != 0 {
            self.control.clear_bench_motor();
        }
        let now_armed = telemetry.mission_armed();
        if self.mission_was_armed && !now_armed {
            // A drop we did not ask for: the mission still held the heartbeat,
            // so the Pico refused it or left BALANCE. When the mission released
            // first (`release_arm`, `disarm`, `stop`) the reason is already in
            // the log; repeating it here would push the actual cause out of the
            // newest-event position the banner reads.
            if self.control.arm_requested {
                self.control.arm_requested = false;
                self.control.arm_requested_at = None;
                self.control.lease_until = None;
                self.control.clear_degraded(Some(now));
                self.control.zero();
                self.drive_smoother.reset();
                self.clear_navigation();
                let reason = format!(
                    "Pico released mission authority while armed: state {}",
                    crate::protocol::state_name(telemetry.state)
                );
                self.record_event(now, "warn", reason.clone());
                self.note_arm_release(now, &reason, "pico");
            }
        }
        self.mission_was_armed = now_armed;
        if previous_authority != telemetry.authority {
            let mut sources = Vec::new();
            if telemetry.authority & AUTHORITY_CONSOLE != 0 {
                sources.push("console");
            }
            if telemetry.authority & AUTHORITY_RADIO != 0 {
                sources.push("radio");
            }
            if telemetry.authority & AUTHORITY_MISSION != 0 {
                sources.push("mission");
            }
            let text = if sources.is_empty() {
                "arm authorities: none".to_owned()
            } else {
                format!("arm authorities: {}", sources.join(", "))
            };
            self.record_event(now, "info", text);
        }
    }

    fn push_attitude_sample(&mut self, now: Instant, telemetry: Telemetry) {
        let pitch_rad = f64::from(telemetry.pitch_deg).to_radians();
        let roll_rad = f64::from(telemetry.roll_deg).to_radians();
        if !pitch_rad.is_finite() || !roll_rad.is_finite() {
            return;
        }
        if self
            .attitude_samples
            .back()
            .is_some_and(|last| now < last.at)
        {
            // A test or clock reset moved backwards; old samples no longer
            // describe the current revolution window.
            self.attitude_samples.clear();
        }
        self.attitude_samples.push_back(AttitudeSample {
            at: now,
            pitch_rad,
            roll_rad,
        });
        while self.attitude_samples.len() > ATTITUDE_SAMPLE_LIMIT {
            self.attitude_samples.pop_front();
        }
        while self
            .attitude_samples
            .front()
            .is_some_and(|sample| now.saturating_duration_since(sample.at) > ATTITUDE_HISTORY)
        {
            self.attitude_samples.pop_front();
        }
    }

    /// Checks freshness and returns the revolution window ending at `now`.
    ///
    /// `period_s` is the revolution duration between scan stamps; without a
    /// usable value the nominal 100 ms window is used.
    fn attitude_window(&self, now: Instant, period_s: f64) -> Option<Duration> {
        let newest = self.attitude_samples.back()?;
        if now.saturating_duration_since(newest.at) > ATTITUDE_MAX_AGE {
            return None;
        }
        if let (Some(detail), Some(at)) = (self.detail, self.detail_at) {
            if now.saturating_duration_since(at) <= Duration::from_millis(250)
                && detail
                    .imu_age_ms
                    .is_some_and(|age| age > ATTITUDE_IMU_STALE_MS)
            {
                return None;
            }
        }
        Some(if period_s.is_finite() && period_s > 0.0 {
            Duration::from_secs_f64(period_s).clamp(ATTITUDE_MIN_WINDOW, ATTITUDE_MAX_WINDOW)
        } else {
            ATTITUDE_NOMINAL_WINDOW
        })
    }

    /// Chassis attitude averaged over the revolution ending at `now`.
    ///
    /// Samples are held between their timestamps and weighted by the part of
    /// the revolution they cover, so a sparse boundary sample cannot pull the
    /// average. Returns `None` when no fresh BNO055 sample covers the scan, so
    /// consumers fall back to the level 2D plane instead of projecting with
    /// stale tilt.
    fn capture_attitude(&self, now: Instant, period_s: f64) -> Option<Attitude> {
        let window = self.attitude_window(now, period_s)?;
        let newest = self.attitude_samples.back()?;
        let from = now.checked_sub(window).unwrap_or(now);
        let mut pitch = 0.0;
        let mut roll = 0.0;
        let mut covered = 0.0;
        for (index, sample) in self.attitude_samples.iter().enumerate() {
            if sample.at > now {
                continue;
            }
            let hold_end = self
                .attitude_samples
                .get(index + 1)
                .map_or(now, |next| next.at.min(now));
            if hold_end <= from || hold_end <= sample.at {
                continue;
            }
            let start = sample.at.max(from);
            let seconds = hold_end.saturating_duration_since(start).as_secs_f64();
            if seconds <= 0.0 {
                continue;
            }
            pitch += sample.pitch_rad * seconds;
            roll += sample.roll_rad * seconds;
            covered += seconds;
        }
        let attitude = if covered > 0.0 {
            Attitude {
                pitch_rad: pitch / covered,
                roll_rad: roll / covered,
            }
        } else {
            // A single sample stamped exactly at `now` has no hold interval;
            // use the newest fresh sample instead of dropping a valid tilt.
            Attitude {
                pitch_rad: newest.pitch_rad,
                roll_rad: newest.roll_rad,
            }
        };
        attitude.is_finite().then_some(attitude)
    }

    /// Chassis attitude timeline held over the revolution ending at `now`.
    ///
    /// The first point is the last sample before the window so replay can hold
    /// it over the start of the window exactly like the live weighted average.
    fn capture_attitude_timeline(&self, now: Instant, period_s: f64) -> Vec<AttitudePoint> {
        let Some(window) = self.attitude_window(now, period_s) else {
            return Vec::new();
        };
        let from = now.checked_sub(window).unwrap_or(now);
        let mut timeline = Vec::new();
        let mut before_from: Option<&AttitudeSample> = None;
        for sample in &self.attitude_samples {
            if sample.at > now {
                continue;
            }
            if sample.at < from {
                before_from = Some(sample);
                continue;
            }
            if timeline.is_empty() {
                if let Some(previous) = before_from {
                    timeline.push(AttitudePoint {
                        offset_ms: -(now.saturating_duration_since(previous.at).as_millis() as i64),
                        attitude: Attitude {
                            pitch_rad: previous.pitch_rad,
                            roll_rad: previous.roll_rad,
                        },
                    });
                }
            }
            timeline.push(AttitudePoint {
                offset_ms: -(now.saturating_duration_since(sample.at).as_millis() as i64),
                attitude: Attitude {
                    pitch_rad: sample.pitch_rad,
                    roll_rad: sample.roll_rad,
                },
            });
        }
        if timeline.is_empty() {
            if let Some(previous) = before_from {
                timeline.push(AttitudePoint {
                    offset_ms: -(now.saturating_duration_since(previous.at).as_millis() as i64),
                    attitude: Attitude {
                        pitch_rad: previous.pitch_rad,
                        roll_rad: previous.roll_rad,
                    },
                });
            }
        }
        timeline
    }

    /// Average attitude and per-bin timeline captured in one window check.
    fn capture_attitude_window(
        &self,
        now: Instant,
        period_s: f64,
    ) -> (Option<Attitude>, Vec<AttitudePoint>) {
        (
            self.capture_attitude(now, period_s),
            self.capture_attitude_timeline(now, period_s),
        )
    }

    /// Closes a fault window and speaks only when the counters changed
    /// behaviour: a guard that was quiet started, a guard that was ticking
    /// stopped, or the rate jumped. A steady background of CRC retries is
    /// normal on the mainboard line; repeating it every minute buries the
    /// transitions that actually matter. The numbers stay in telemetry and on
    /// the drive page.
    fn update_fault_window(&mut self, now: Instant, total: u32) {
        let Some(named) = self.detail.map(|detail| detail.fault_counters()) else {
            return;
        };
        let counters = named.map(|(_, value)| value);
        let Some(base) = self.window_start_counters else {
            self.window_start_counters = Some(counters);
            self.fault_window_started = Some(now);
            return;
        };
        let Some(started) = self.fault_window_started else {
            self.fault_window_started = Some(now);
            return;
        };
        if now.saturating_duration_since(started) < FAULT_SUMMARY_INTERVAL {
            return;
        }
        let mut deltas = [0u32; 4];
        for (index, delta) in deltas.iter_mut().enumerate() {
            *delta = counters[index].saturating_sub(base[index]);
        }
        let mut started_guards = Vec::new();
        let mut stopped_guards = Vec::new();
        let mut jumped = false;
        if let Some(previous) = self.previous_window_deltas {
            for (index, (label, _)) in named.iter().enumerate() {
                let delta = deltas[index];
                let was = previous[index];
                if was == 0 && delta > 0 {
                    started_guards.push(*label);
                }
                if was > 0 && delta == 0 {
                    stopped_guards.push(*label);
                }
                if delta >= was.saturating_add(FAULT_RATE_JUMP_ABS)
                    || (was > 0 && delta >= was.saturating_mul(FAULT_RATE_JUMP_FACTOR))
                {
                    jumped = true;
                }
            }
        }
        let pending = deltas
            .iter()
            .fold(0u32, |sum, &delta| sum.saturating_add(delta));
        let window_s = now.saturating_duration_since(started).as_secs();
        if !started_guards.is_empty() || jumped {
            let breakdown = named
                .iter()
                .zip(deltas.iter())
                .filter(|(_, &delta)| delta > 0)
                .map(|((label, _), delta)| format!("{label} +{delta}"))
                .collect::<Vec<_>>()
                .join(", ");
            let mut text = if breakdown.is_empty() {
                format!(
                    "Pico fault counters +{pending} in the last {window_s} s ({total} total); the counter alone does not name the cause"
                )
            } else {
                format!(
                    "Pico fault counters +{pending} in the last {window_s} s ({total} total): {breakdown}"
                )
            };
            if !stopped_guards.is_empty() {
                text.push_str(&format!("; stopped: {}", stopped_guards.join(", ")));
            }
            self.record_event(now, "warn", text);
        } else if !stopped_guards.is_empty() {
            self.record_event(
                now,
                "info",
                format!("Pico fault counters stopped: {}", stopped_guards.join(", ")),
            );
        }
        self.fault_window_started = Some(now);
        self.window_start_counters = Some(counters);
        self.previous_window_deltas = Some(deltas);
    }

    fn update_detail(&mut self, now: Instant, detail: Detail) {
        let stamp_ms = self.uptime_ms(now);
        // Raw inputs are recorded before calibration too: a hand-carried
        // replay ignores them, while a calibrated run needs every sample.
        let odom = || Record::odom(stamp_ms, detail.pos_l, detail.pos_r, detail.gyro_z_deg_s);
        if self.runs.enabled() {
            self.runs.send(odom());
        }
        if self.mapping_log.enabled() {
            self.mapping_log.send(odom());
        }
        self.odometry.observe(now, &detail, stamp_ms);
        let counters = detail.fault_counters().map(|(_, total)| total);
        if detail.last_fault != self.last_detail_fault {
            // The fault counter only grows; the label says which fault the Pico
            // recorded last. Without it a `state FAULT` row is undiagnosable.
            if let Some(label) = detail.last_fault {
                self.record_event(now, "error", format!("Pico fault: {label}"));
            }
        }
        if let Some(previous) = self
            .detail
            .map(|old| old.fault_counters().map(|(_, total)| total))
        {
            if counters.iter().zip(previous).any(|(&now, was)| now < was) {
                // Counters live in RAM; a drop is a reboot, not a delta. Drop
                // the window so the new session is compared with itself.
                self.fault_window_started = None;
                self.window_start_counters = None;
                self.previous_window_deltas = None;
            }
        }
        self.last_detail_fault = detail.last_fault;
        self.detail = Some(detail);
        self.detail_at = Some(now);
        self.detail_frames = self.detail_frames.wrapping_add(1);
        // Compass, gyro and mainboard detail are diagnostic; one record per
        // second is enough for the archive while the page tails every frame.
        if self.detail_frames.is_multiple_of(DETAIL_LOG_EVERY) {
            self.logger.record_detail(self.uptime_ms(now), &detail);
        }
    }

    fn update_radio(&mut self, now: Instant, radio: RadioLink) {
        self.radio = Some(radio);
        self.radio_at = Some(now);
    }

    fn update_radio_channels(&mut self, now: Instant, channels: RadioChannels) {
        self.radio_channels = Some((channels, now));
    }

    fn update_imu_calibration(&mut self, now: Instant, calibration: Option<ImuCalibration>) {
        // An absent read clears the last levels instead of leaving them on
        // screen; the frame itself still arrived, so its age starts here.
        self.imu_calibration = calibration;
        self.imu_calibration_at = Some(now);
    }

    fn clear_radio(&mut self) {
        // A RADIO frame without a sample is a deliberate statement from the
        // Pico that the receiver has not reported a link yet. Keeping the last
        // sample would show a link that no longer exists.
        self.radio = None;
        self.radio_at = None;
    }

    fn frame_received(&mut self, now: Instant) {
        self.link.frames = self.link.frames.saturating_add(1);
        self.link.last_frame_at = Some(now);
        // Every caller decodes a frame with the current layout, so a recorded
        // layout mismatch no longer applies. Leaving it set keeps the operator
        // staring at a reflash prompt the peer already satisfies.
        self.link.last_error = None;
    }

    fn update_tof(&mut self, now: Instant, tof: TofFrame) {
        self.tof = Some(tof);
        self.tof_at = Some(now);
    }

    fn update_motion(&mut self, now: Instant, motion: Motion) {
        self.motion = Some(motion);
        self.motion_at = Some(now);
        let uptime_ms = self.uptime_ms(now);
        let lidar = self.lidar_ref(now);
        let hold_status = self.hold_status_ref(now);
        self.diagnostics.observe_motion(uptime_ms, now, motion);
        self.motion_log
            .record_motion(uptime_ms, motion, lidar, hold_status);
    }

    fn update_hold_status(&mut self, now: Instant, hold: HoldStatus) {
        self.hold_status = Some(hold);
        self.hold_status_at = Some(now);
    }

    fn hold_status_ref(&self, now: Instant) -> Option<HoldStatusRef> {
        let hold = self.hold_status?;
        let age_ms = self
            .hold_status_at
            .map(|at| now.saturating_duration_since(at).as_millis() as u64)
            .unwrap_or(u64::MAX);
        Some(HoldStatusRef {
            age_ms,
            stale: age_ms > COMMAND_TIMEOUT_MS.round() as u64,
            hold,
        })
    }

    fn lidar_ref(&self, now: Instant) -> Option<LidarRef> {
        let scan = self.lidar.scan.as_ref()?;
        let at = self.lidar.scan_at?;
        let age_ms = now.saturating_duration_since(at).as_millis() as u64;
        Some(LidarRef {
            stamp_ms: scan.stamp_ms,
            age_ms,
            stale: !self.lidar.enabled || age_ms > LIDAR_SCAN_STALE_MS,
            points: scan.points,
            coverage: scan.coverage(),
            front_clearance_mm: front_clearance_mm(scan),
        })
    }

    fn update_home(&mut self, now: Instant, home: HomeStatus) {
        let changed = self.home.map(|old| (old.phase, old.reject, old.trim_deg))
            != Some((home.phase, home.reject, home.trim_deg));
        if changed {
            match home.phase {
                // Applied / rejected are the two terminal phases; progress
                // updates in between must not flood the event log.
                2 => {
                    let message = home.trim_deg.map_or_else(
                        || "home applied without a trim value".to_owned(),
                        |trim| format!("home trim applied: {trim:+.2} deg"),
                    );
                    self.record_event(now, "info", message);
                }
                3 => {
                    self.record_event(
                        now,
                        "warn",
                        format!("home calibration rejected: {}", home.reject_label()),
                    );
                }
                _ => {}
            }
        }
        self.home = Some(home);
        self.home_at = Some(now);
    }

    fn update_home_base(&mut self, now: Instant, base: HomeBaseStatus) {
        self.home_base = Some(base);
        self.home_base_at = Some(now);
    }

    fn lidar_opened(&mut self, now: Instant, device: &str) {
        self.lidar.open = true;
        self.lidar.device = device.to_owned();
        self.lidar.last_error = None;
        self.lidar.reconnects = self.lidar.reconnects.saturating_add(1);
        self.record_event(now, "info", format!("LiDAR open on {device}"));
    }

    fn lidar_lost(&mut self, now: Instant, reason: &str) {
        // The open-close edge is the event; the retry loop would otherwise
        // write the same line twice a second for as long as the cable is out.
        if self.lidar.open {
            self.lidar.open = false;
            self.record_event(now, "warn", format!("LiDAR lost: {reason}"));
        }
        self.lidar.last_error = Some(reason.to_owned());
    }

    fn lidar_error(&mut self, reason: String) {
        self.lidar.last_error = Some(reason);
    }

    #[allow(clippy::too_many_arguments)]
    fn lidar_update(
        &mut self,
        now: Instant,
        parser: ParserStats,
        scan_stats: ScanStats,
        frames_per_second: u32,
        scan: Option<Scan>,
        attitude: Option<Attitude>,
        attitude_timeline: Vec<AttitudePoint>,
    ) {
        if parser.frames > self.lidar.parser.frames {
            // A decoded frame proves the port and the adapter are alive again;
            // a stale open error must not outlive the condition it described.
            self.lidar.last_error = None;
        }
        self.lidar.parser = parser;
        self.lidar.scan_stats = scan_stats;
        self.lidar.frames_per_second = frames_per_second;
        if let Some(scan) = scan {
            self.lidar.scan = Some(scan);
            self.lidar.scan_at = Some(now);
            self.lidar.scan_attitude = attitude;
            self.lidar.scan_attitude_timeline = attitude_timeline;
        }
    }

    fn bench_snapshot(&self, now: Instant) -> BenchInfo {
        let demand = self
            .control
            .bench_motor
            .filter(|demand| now.saturating_duration_since(demand.at) <= BENCH_REFRESH_TIMEOUT);
        BenchInfo {
            motor_active: demand.is_some(),
            motor_throttle: demand.map_or(0.0, |demand| demand.throttle),
            motor_steer: demand.map_or(0.0, |demand| demand.steer),
            motor_age_ms: demand
                .map(|demand| now.saturating_duration_since(demand.at).as_millis() as u64),
            tune: self.control.bench_tune_active,
            defaults: compiled_gains(),
            speed_limit: BENCH_SPEED_LIMIT,
            hold_ms: BENCH_HOLD_MS,
            settle_ms: BENCH_SETTLE_MS,
        }
    }

    fn snapshot(&self, now: Instant, name: &str) -> Snapshot {
        let telemetry = self.telemetry.map(|telemetry| TelemetryInfo {
            state: telemetry.state,
            state_name: telemetry.state_name().to_owned(),
            pitch_deg: telemetry.pitch_deg,
            roll_deg: telemetry.roll_deg,
            speed_r_rpm: telemetry.speed_r_rpm,
            speed_l_rpm: telemetry.speed_l_rpm,
            forward_speed_mps: forward_speed_mps(
                telemetry.speed_r_rpm,
                telemetry.speed_l_rpm,
                WHEEL_RADIUS_M,
            ),
            battery_v: telemetry.battery_v,
            faults: telemetry.faults,
            authority: AuthorityInfo {
                console: telemetry.authority & AUTHORITY_CONSOLE != 0,
                radio: telemetry.authority & AUTHORITY_RADIO != 0,
                mission: telemetry.authority & AUTHORITY_MISSION != 0,
            },
            rejection: telemetry.rejection,
            rejection_label: telemetry.rejection_label().map(str::to_owned),
            age_ms: self
                .telemetry_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(0),
        });
        let lease_ms = self
            .control
            .lease_until
            .map(|until| until.saturating_duration_since(now).as_millis() as u64)
            .unwrap_or(0);
        let radio = self.radio.map(|radio| RadioInfo {
            rssi_dbm: radio.rssi_dbm,
            lq: radio.lq,
            snr_db: radio.snr_db,
            active_antenna: radio.active_antenna,
            rf_mode: radio.rf_mode,
            tx_power: radio.tx_power,
            age_ms: u64::from(radio.age_ms)
                + self
                    .radio_at
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                    .unwrap_or(0),
        });
        // The payload age is measured when the Pico sends the frame; a stalled
        // link must make the sample look older here, not freeze it.
        let radio_channels = self.radio_channels.map(|(channels, at)| {
            let mut channels = channels;
            let elapsed = now.saturating_duration_since(at).as_millis() as u32;
            if channels.present {
                channels.age_ms = channels.age_ms.saturating_add(elapsed);
            }
            // The UART diagnostics age with the snapshot too, so a stalled
            // link cannot keep claiming the receiver was active moments ago.
            if let Some(age) = channels.last_rx_age_ms.as_mut() {
                *age = age.saturating_add(elapsed);
            }
            channels
        });
        let imu_calibration_at = self
            .imu_calibration_at
            .map(|at| now.saturating_duration_since(at).as_millis() as u64);
        let imu_calibration = self.imu_calibration.map(|calibration| ImuCalibrationInfo {
            sys: calibration.sys,
            gyro: calibration.gyro,
            accel: calibration.accel,
            mag: calibration.mag,
            ready: calibration.gyro == 3
                && (calibration.accel == 3 || calibration.profile_restored),
            profile_saved: calibration.profile_saved,
            profile_restored: calibration.profile_restored,
            // The Pico's age is measured at frame send time; a stalled link
            // must make the status look older here rather than freeze it.
            age_ms: u64::from(calibration.age_ms) + imu_calibration_at.unwrap_or(0),
        });
        let tof = self.tof.map(|tof| TofInfo {
            present: tof.present,
            fresh: tof.fresh,
            blocked: tof.blocked,
            nearest_mm: tof.nearest_mm,
            zones: tof.zones,
            zone_mask: TOF_ZONE_MASK,
            stop_mm: TOF_STOP_MM,
            max_mm: TOF_MAX_VALID_MM,
            age_ms: u64::from(tof.age_ms.unwrap_or(u16::MAX))
                + self
                    .tof_at
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                    .unwrap_or(0),
        });
        let motion = self.motion.map(|motion| {
            let age_ms = self
                .motion_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(u64::MAX);
            MotionInfo {
                age_ms,
                stale: age_ms > COMMAND_TIMEOUT_MS.round() as u64,
                state_name: motion.state_name(),
                profile_name: motion.profile_name(),
                motion,
            }
        });
        let hold_status = self.hold_status.map(|hold| {
            let age_ms = self
                .hold_status_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(u64::MAX);
            HoldStatusInfo {
                age_ms,
                stale: age_ms > COMMAND_TIMEOUT_MS.round() as u64,
                state_name: hold.state_name(),
                hold,
            }
        });
        let home_base = self.home_base;
        let home = self.home.map(|home| HomeInfo {
            phase: home.phase,
            phase_label: home.phase_label().to_owned(),
            reject: home.reject,
            reject_label: home.reject_label().to_owned(),
            progress: home.progress,
            mode: home.mode,
            mode_label: home.mode_label().to_owned(),
            trim_deg: home.trim_deg,
            baseline_trim_deg: home_base.and_then(|base| base.baseline_trim_deg),
            baseline_known: home_base.is_some(),
            age_ms: self
                .home_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(0),
        });
        Snapshot {
            now_ms: now.saturating_duration_since(self.started).as_millis() as u64,
            server: ServerInfo {
                name: name.to_owned(),
                version: env!("CARGO_PKG_VERSION").to_owned(),
                uptime_s: now.saturating_duration_since(self.started).as_secs(),
            },
            link: LinkInfo {
                open: self.link.open,
                device: self.link.device.clone(),
                last_error: self.link.last_error.clone(),
                last_frame_ms: self
                    .link
                    .last_frame_at
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64),
                frames: self.link.frames,
                crc_errors: self.link.crc_errors,
                reconnects: self.link.reconnects,
            },
            telemetry,
            detail: self.detail,
            motion,
            hold_status,
            radio,
            radio_channels,
            imu_calibration,
            imu_calibration_frame_age_ms: imu_calibration_at,
            tof,
            lidar: self.lidar.snapshot(now),
            odometry: self.odometry.info(),
            navigation: NavigationInfo {
                enabled: self.navigation_enabled,
                map: self.navigation_map.clone(),
                engaged: self.nav.authorized,
                goal_x_m: self
                    .nav
                    .authorized
                    .then(|| {
                        self.navigation
                            .goal
                            .or_else(|| self.nav.route.last().copied())
                    })
                    .flatten()
                    .map(|goal| goal.x_m),
                goal_y_m: self
                    .nav
                    .authorized
                    .then(|| {
                        self.navigation
                            .goal
                            .or_else(|| self.nav.route.last().copied())
                    })
                    .flatten()
                    .map(|goal| goal.y_m),
                route_points: if self.nav.authorized {
                    self.nav
                        .route
                        .iter()
                        .map(|point| [point.x_m, point.y_m])
                        .collect()
                } else {
                    Vec::new()
                },
                waypoint_index: self.navigation.waypoint_index,
                x_m: self.navigation.pose.map(|pose| pose.x_m),
                y_m: self.navigation.pose.map(|pose| pose.y_m),
                yaw_deg: self.navigation.pose.map(|pose| pose.yaw_rad.to_degrees()),
                path_m: self.navigation.path_m,
                path_points: self
                    .navigation
                    .path_points
                    .iter()
                    .map(|point| [point.x_m, point.y_m])
                    .collect(),
                plan_error: self.navigation.plan_error.clone(),
                prior_x_m: self.navigation.prior_pose.map(|pose| pose.x_m),
                prior_y_m: self.navigation.prior_pose.map(|pose| pose.y_m),
                prior_yaw_deg: self
                    .navigation
                    .prior_pose
                    .map(|pose| pose.yaw_rad.to_degrees()),
                match_rms_m: self.navigation.match_rms_m,
                match_inliers: self.navigation.match_inliers,
                match_used: self.navigation.match_used,
                match_converged: self.navigation.match_converged,
                match_error: self.navigation.match_error.clone(),
                relocalized: self.navigation.relocalized,
                relocalize_attempts: self.navigation.relocalize_attempts,
                relocalize_last_ms: self.navigation.relocalize_last_ms,
                relocalize_max_ms: self.navigation.relocalize_max_ms,
                anchor_x_m: self.navigation.anchor.map(|pose| pose.x_m),
                anchor_y_m: self.navigation.anchor.map(|pose| pose.y_m),
                anchor_yaw_deg: self.navigation.anchor.map(|pose| pose.yaw_rad.to_degrees()),
                anchor_source: self.navigation.anchor_source.clone(),
                state: self.navigation.state.clone(),
                left_mps: self.navigation.left_mps,
                right_mps: self.navigation.right_mps,
                steps: self.navigation.steps,
                holds: self.navigation.holds,
                scan_stamp_ms: self.navigation.scan_stamp_ms,
            },
            mapping: MappingInfo {
                enabled: self.mapping_enabled,
                mode: self.mapping_mode.clone(),
                origin_m: self.mapping_origin_m,
                cells: self.mapping_cells,
                resolution_m: self.mapping_resolution_m,
                state: self.mapping.state.clone(),
                active: self.mapping_session.active,
                busy: self.mapping_session.busy,
                session_path: self.mapping_session.session_path.clone(),
                saved_path: self.mapping_session.saved_path.clone(),
                saved_scans: self.mapping_session.saved_scans,
                saved_skipped_scans: self.mapping_session.saved_skipped_scans,
                saved_occupied_cells: self.mapping_session.saved_occupied_cells,
                saved_free_cells: self.mapping_session.saved_free_cells,
                saved_outside: self.mapping_session.saved_outside,
                saved_matched_scans: self.mapping_session.saved_matched_scans,
                saved_rejected_matches: self.mapping_session.saved_rejected_matches,
                saved_keyframes: self.mapping_session.saved_keyframes,
                saved_loop_closures: self.mapping_session.saved_loop_closures,
                saved_graph_correction_m: self.mapping_session.saved_graph_correction_m,
                saved_height_cells: self.mapping_session.saved_height_cells,
                saved_height_layers: self.mapping_session.saved_height_layers,
                saved_height_min_m: self.mapping_session.saved_height_min_m,
                saved_height_max_m: self.mapping_session.saved_height_max_m,
                error: self.mapping_session.error.clone(),
                x_m: self.mapping.pose.map(|pose| pose.x_m),
                y_m: self.mapping.pose.map(|pose| pose.y_m),
                yaw_deg: self.mapping.pose.map(|pose| pose.yaw_rad.to_degrees()),
                scans: self.mapping.scans,
                skipped_scans: self.mapping.skipped_scans,
                rays: self.mapping.rays,
                occupied_updates: self.mapping.occupied_updates,
                free_updates: self.mapping.free_updates,
                outside: self.mapping.outside,
                occupied_cells: self.mapping.occupied_cells,
                free_cells: self.mapping.free_cells,
                moving_cells: self.mapping.moving_cells,
                moving_tracks: self.mapping.moving_tracks,
                revision: self.mapping.revision,
                view_revision: self.mapping.view_revision,
                height_cells: self.mapping.height_cells,
                height_layers: self.mapping.height_layers,
                height_min_m: self.mapping.height_min_m,
                height_max_m: self.mapping.height_max_m,
                tracking: self
                    .mapping
                    .tracking
                    .as_ref()
                    .map(|tracking| MappingTrackingInfo {
                        matched: tracking.matched,
                        rejected: tracking.rejected,
                        consecutive_rejected: tracking.consecutive_rejected,
                        degraded: tracking.degraded,
                        last_attempted: tracking.last_attempted,
                        last_accepted: tracking.last_accepted,
                        last_rms_m: tracking.last_rms_m,
                        last_inliers: tracking.last_inliers,
                        last_used: tracking.last_used,
                        last_correction_m: tracking.last_correction_m,
                        last_correction_deg: tracking.last_correction_deg,
                        last_reason: tracking.last_reason.clone(),
                        odom_offset_m: tracking.odom_offset_m,
                        odom_offset_deg: tracking.odom_offset_deg,
                    }),
            },
            recording: self.runs.info(),
            motion_recording: self.motion_log.info(),
            motion_auto_activate: false,
            diagnostics: self.diagnostics.info_with_runtime(
                now,
                self.uptime_ms(now),
                self.runtime_counters(),
            ),
            home,
            sleep: SleepInfo {
                requested: self.sleep_requested_at.is_some(),
                active: self.sleep_active(now),
                confirmed_age_ms: self
                    .sleep_confirmed
                    .map(|(_, at)| now.saturating_duration_since(at).as_millis() as u64),
            },
            detail_age_ms: self
                .detail_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(0),
            control: ControlInfo {
                arm_requested: self.control.arm_requested,
                armed: self
                    .telemetry
                    .is_some_and(|telemetry| telemetry.mission_armed()),
                stop_latched: self.stop_latched,
                lease_ms,
                lease_window_ms: MISSION_AUTHORITY_WINDOW_MS.round() as u64,
                ticks: self.control.ticks,
                tick_gap_max_ms: self.control.tick_gap_max_ms,
                tick_age_ms: self
                    .control
                    .last_tick_at
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64),
                link_degraded: self.control.link_degraded,
                link_degraded_ms: self
                    .control
                    .degraded_since
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                    .unwrap_or(0),
                link_degraded_cause: self.control.degraded_cause.clone(),
                degraded_speed_fraction: MISSION_DEGRADED_SPEED_FRACTION,
                throttle: self.control.throttle,
                steer: self.control.steer,
            },
            limits: LimitInfo {
                voltage_warn_v: VOLTAGE_WARN_V,
                voltage_derate_v: VOLTAGE_DERATE_V,
                voltage_stop_v: VOLTAGE_STOP_V,
                tilt_limit_deg: TILT_LIMIT_DEG,
                wheel_speed_limit_rpm: WHEEL_SPEED_LIMIT_RPM,
                drive_speed_limit_rpm: DRIVE_SPEED_LIMIT_RPM,
                deadband_fraction: MISSION_DEADBAND_FRACTION,
                telemetry_timeout_ms: MISSION_TELEMETRY_TIMEOUT_MS,
                command_timeout_ms: COMMAND_TIMEOUT_MS.round() as u64,
            },
            tuning: TuningInfo {
                gains: compiled_gains(),
                arm_still_rate_deg_s: ARM_STILL_RATE_DEG_S,
                arm_tilt_limit_deg: ARM_TILT_LIMIT_DEG,
                arm_settle_ms: BALANCE_SETTLE_MS,
                integral_limit: INTEGRAL_LIMIT,
                drive_speed_limit_rpm: DRIVE_SPEED_LIMIT_RPM,
                drive_tilt_limit_deg: DRIVE_TILT_LIMIT_DEG,
                speed_limit: BALANCE_SPEED_LIMIT,
                steering_gain: STEERING_GAIN,
                mainboard_rpm_per_command: MAINBOARD_RPM_PER_COMMAND,
                wheel_speed_limit_rpm: WHEEL_SPEED_LIMIT_RPM,
                tilt_limit_deg: TILT_LIMIT_DEG,
                deadband_fraction: MISSION_DEADBAND_FRACTION,
                pitch_trim_deg: PITCH_TRIM_DEG,
                tof_gate_enabled: TOF_ENABLED,
                tof_stop_mm: TOF_STOP_MM,
                tof_clear_mm: TOF_CLEAR_MM,
            },
            events: self
                .events
                .iter()
                .rev()
                .take(100)
                .map(|event| EventInfo {
                    at_ms: event.at.saturating_duration_since(self.started).as_millis() as u64,
                    level: event.level,
                    text: event.text.clone(),
                })
                .collect(),
            bench: Some(self.bench_snapshot(now)),
            logging: LoggingInfo {
                enabled: self.logger.enabled(),
                directory: self
                    .logger
                    .directory()
                    .map(|path| path.display().to_string()),
                dropped: self.logger.dropped(),
                written: self.logger.written(),
                telemetry_every: self.telemetry_every,
            },
        }
    }
}

/// Axum-facing shared service state.
pub struct MissionState {
    inner: RwLock<Inner>,
    /// Service start on the monotonic clock: telemetry, scans and recording all
    /// stamp against it.
    started: Instant,
    /// Service start wall-clock time, used to tag saved map anchors with the
    /// odometry session that produced them.
    started_unix_ms: u64,
    pub sessions: Mutex<HashMap<String, Instant>>,
    pub logs: Recorder,
    /// Offline run recording; `send` is a no-op unless `[recording] enabled`.
    pub runs: RunLog,
    /// Runtime-toggled 50 Hz motion recorder, independent of the startup run.
    pub motion_log: MotionLog,
    /// Serializes automatic ARM-triggered start/stop with manual recording.
    motion_auto_lock: Mutex<()>,
    /// Runtime mapping session and its dedicated recording.
    mapping_control: MappingControl,
    mapping_log: MappingRecorder,
    /// Immutable deployment facts behind the page-selectable mapping mode and
    /// grid: directory, resolution and enabled flag.
    mapping_base: MappingConfig,
    /// Runtime navigation map selection and map-switch requests.
    nav_control: NavControl,
    /// Rasterised map published once by the navigation task. Kept outside the
    /// state lock because the snapshot is polled and the bitmap is fetched on
    /// demand.
    nav_view: RwLock<Option<MapView>>,
    /// Rasterised map rebuilt by the live bench mapper on demand.
    mapping_view: RwLock<Option<LiveMapView>>,
    /// Wakes the bench mapper as soon as a new revolution is published.
    scan_notify: Notify,
    /// Read-only diagnostics for the Pico link on SPI0.
    pub swd: SwdConfig,
    /// Read-only BQ34Z100-G1 pack gauge on the Pi I2C bus, with its history.
    pub gauge: Arc<gauge::Monitor>,
    /// On-demand read-only bus inventory and gauge link stability checks.
    pub devices: Arc<devices::Monitor>,
    /// Read-only Raspberry Pi host telemetry for the Settings page.
    pub rpi: Arc<crate::rpi::Monitor>,
    /// Read-only Wi-Fi channel diagnostics for the Settings page.
    pub network: Arc<network::Monitor>,
    /// Capture-only microphone. Independent of the control path: the request
    /// path can save a clip, never a setpoint.
    pub audio: Arc<Audio>,
    /// Read-only camera. Lazy: no child process exists until activation,
    /// streaming or a snapshot request, and nothing here touches control.
    pub camera: Arc<Camera>,
    /// Incomplete 8×8 ToF chunks for the frame currently arriving on the link.
    tof_reassembler: Mutex<TofGridReassembler>,
    /// Display settings shared by every browser, such as the ToF overlay
    /// alignment. Display-only: nothing here reaches the control path.
    pub ui_settings: Arc<ui_settings::Store>,
    password: String,
    name: String,
}

/// Everything the service needs to start, in one value.
///
/// The fields come from `mission.toml`; the numbers behind them come from
/// `robot.toml`. Grouping them keeps the constructor readable and makes a test
/// state one literal.
pub struct ServiceOptions {
    pub password: String,
    pub name: String,
    pub device: String,
    pub lidar: LidarConfig,
    pub audio: AudioConfig,
    pub camera: CameraConfig,
    pub navigation: NavigationConfig,
    pub mapping: MappingConfig,
    pub logging: LoggingConfig,
    pub swd: SwdConfig,
    pub gauge: GaugeConfig,
    pub recording: RecordingConfig,
    pub motion_recording: MotionRecordingConfig,
    pub wifi_monitor: crate::config::WifiMonitorConfig,
}

impl ServiceOptions {
    /// A test state: production callers pass every field from `mission.toml`.
    #[cfg(test)]
    pub fn new(password: String, name: String, device: String) -> Self {
        Self {
            password,
            name,
            device,
            lidar: LidarConfig::default(),
            audio: AudioConfig::default(),
            camera: CameraConfig::default(),
            navigation: NavigationConfig::default(),
            mapping: MappingConfig::default(),
            logging: LoggingConfig::default(),
            swd: SwdConfig::default(),
            gauge: GaugeConfig::default(),
            recording: RecordingConfig::default(),
            motion_recording: MotionRecordingConfig::default(),
            wifi_monitor: crate::config::WifiMonitorConfig::default(),
        }
    }
}

impl MissionState {
    pub fn new(options: ServiceOptions) -> Arc<Self> {
        let ServiceOptions {
            password,
            name,
            device,
            lidar,
            audio,
            camera,
            navigation,
            mapping,
            logging,
            swd,
            gauge,
            recording,
            motion_recording,
            wifi_monitor,
        } = options;
        // Logging is diagnostic, never a reason to keep the robot offline. A
        // read-only or missing directory downgrades to the in-memory tail only.
        let logger = Recorder::start(
            &logging,
            telemetry_decimation(logging.telemetry_hz, ROBOT_TELEMETRY_PERIOD_MS),
        );
        let devices = Arc::new(devices::Monitor::new(
            gauge.clone(),
            device.clone(),
            lidar.clone(),
        ));
        let lidar = LidarStatus::new(lidar.device, lidar.enabled);
        let runs = RunLog::start(&recording);
        let diagnostics = Diagnostics::new(&motion_recording.directory);
        let motion_log = MotionLog::new(motion_recording);
        let mapping_control = MappingControl::new(&mapping);
        let mapping_log = mapping_control.recorder();
        let mapping_base = mapping.clone();
        let nav_control = NavControl::new(navigation.enabled && !navigation.remote);
        let audio = if audio.enabled {
            Audio::start(&audio)
        } else {
            Audio::disabled()
        };
        // Camera creation is lazy: it never spawns rpicam-* at startup.
        let camera = if camera.enabled {
            Camera::start(&camera)
        } else {
            Camera::disabled()
        };
        let gauge = gauge::Monitor::new(gauge);
        let rpi = Arc::new(crate::rpi::Monitor::new());
        let network = Arc::new(network::Monitor::new(wifi_monitor));
        let started = Instant::now();
        let started_unix_ms = crate::record::unix_ms();
        let mut inner = Inner::new(
            device,
            lidar,
            &navigation,
            &mapping,
            started,
            logger.clone(),
            runs.clone(),
            motion_log.clone(),
            mapping_log.clone(),
            camera.clone(),
        );
        inner.diagnostics = diagnostics;
        Arc::new(Self {
            inner: RwLock::new(inner),
            started,
            started_unix_ms,
            sessions: Mutex::new(HashMap::new()),
            nav_view: RwLock::new(None),
            mapping_view: RwLock::new(None),
            scan_notify: Notify::new(),
            logs: logger,
            runs,
            motion_log,
            motion_auto_lock: Mutex::new(()),
            mapping_control,
            mapping_log,
            mapping_base,
            nav_control,
            swd,
            gauge,
            devices,
            rpi,
            network,
            audio,
            camera,
            tof_reassembler: Mutex::new(TofGridReassembler::default()),
            ui_settings: ui_settings::Store::new(),
            password,
            name,
        })
    }

    pub fn check_password(&self, candidate: &str) -> bool {
        constant_time_eq(self.password.as_bytes(), candidate.as_bytes())
    }

    pub async fn create_session(&self) -> String {
        let token = random_token();
        self.sessions
            .lock()
            .await
            .insert(token.clone(), Instant::now());
        token
    }

    pub async fn session_valid(&self, token: &str) -> bool {
        let now = Instant::now();
        let mut sessions = self.sessions.lock().await;
        sessions.retain(|_, created| now.saturating_duration_since(*created) < SESSION_TIMEOUT);
        sessions
            .get_mut(token)
            .map(|created| {
                *created = now;
            })
            .is_some()
    }

    pub async fn remove_session(&self, token: &str) {
        self.sessions.lock().await.remove(token);
    }

    pub async fn snapshot(&self, now: Instant) -> Snapshot {
        let mut snapshot = self.inner.read().await.snapshot(now, &self.name);
        snapshot.motion_auto_activate = self.ui_settings.motion_auto_activate();
        snapshot
    }

    /// Read-only live diagnostics snapshot for `/api/diagnostics`.
    pub async fn diagnostics(&self, now: Instant) -> DiagnosticsInfo {
        let inner = self.inner.read().await;
        inner.diagnostics.info(now, inner.uptime_ms(now))
    }

    /// Reason the Pi must stay powered, or `None` when poweroff is safe.
    pub async fn shutdown_blocker(&self, now: Instant) -> Option<&'static str> {
        self.inner.read().await.shutdown_blocker(now)
    }

    pub async fn arm(&self, now: Instant) -> Result<(), ControlError> {
        self.inner.write().await.arm(now)
    }

    pub async fn request_home(&self, now: Instant, mode: HomeMode) -> Result<(), ControlError> {
        self.inner.write().await.request_home(now, mode)
    }

    pub async fn take_home_command(&self) -> Option<HomeMode> {
        self.inner.write().await.take_home_command()
    }

    pub async fn request_sleep(&self, now: Instant, sleeping: bool) -> Result<(), ControlError> {
        let result = self.inner.write().await.request_sleep(now, sleeping);
        if sleeping && result.is_ok() {
            self.stop_auto_motion(now).await;
        }
        result
    }

    pub async fn take_sleep_command(&self) -> Option<bool> {
        self.inner.write().await.take_sleep_command()
    }

    pub async fn request_bench_motor(
        &self,
        now: Instant,
        throttle: f32,
        steer: f32,
    ) -> Result<(), ControlError> {
        self.inner
            .write()
            .await
            .request_bench_motor(now, throttle, steer)
    }

    pub async fn clear_bench_motor(&self, now: Instant) {
        let mut inner = self.inner.write().await;
        if inner.control.bench_motor.is_some() {
            inner.record_event(now, "warn", "bench motor demand released");
        }
        inner.clear_bench_motor();
    }

    pub async fn take_bench_motor_command(&self, now: Instant) -> Option<BenchMotorCommand> {
        self.inner.write().await.take_bench_motor_command(now)
    }

    pub async fn request_bench_tune(
        &self,
        now: Instant,
        gains: BenchGains,
    ) -> Result<(), ControlError> {
        self.inner.write().await.request_bench_tune(now, gains)
    }

    pub async fn clear_bench_tune(&self, now: Instant) {
        self.inner.write().await.clear_bench_tune(now);
    }

    pub async fn take_bench_tune_command(&self) -> Option<BenchTuneCommand> {
        self.inner.write().await.take_bench_tune_command()
    }

    pub async fn update_sleep(&self, now: Instant, sleeping: bool) {
        self.inner.write().await.update_sleep(now, sleeping);
        if sleeping {
            self.stop_auto_motion(now).await;
        }
    }

    pub async fn disarm(&self, now: Instant) {
        self.inner.write().await.disarm(now);
        self.stop_auto_motion(now).await;
    }

    pub async fn stop(&self, now: Instant) {
        self.inner.write().await.stop(now);
        self.stop_auto_motion(now).await;
    }

    pub async fn tick(&self, now: Instant, throttle: f32, steer: f32) -> Result<(), ControlError> {
        let result = {
            let mut inner = self.inner.write().await;
            let was_requested = inner.control.arm_requested;
            let result = inner.tick(now, throttle, steer, false);
            let released = was_requested && !inner.control.arm_requested;
            (result, released)
        };
        if result.1 {
            self.stop_auto_motion(now).await;
        }
        result.0
    }

    /// One setpoint from the navigation task. Refused unless the page engaged
    /// navigation and mission arm is active.
    pub async fn tick_navigation(
        &self,
        now: Instant,
        throttle: f32,
        steer: f32,
    ) -> Result<(), ControlError> {
        let result = {
            let mut inner = self.inner.write().await;
            let was_requested = inner.control.arm_requested;
            let result = inner.tick_navigation(now, throttle, steer);
            let released = was_requested && !inner.control.arm_requested;
            (result, released)
        };
        if result.1 {
            self.stop_auto_motion(now).await;
        }
        result.0
    }

    /// The page's navigation heartbeat: authorization without axes.
    pub async fn tick_navigation_authority(&self, now: Instant) -> Result<(), ControlError> {
        let (result, released) = {
            let mut inner = self.inner.write().await;
            let was_requested = inner.control.arm_requested;
            let result = inner.tick(now, 0.0, 0.0, true);
            let released = was_requested && !inner.control.arm_requested;
            (result, released)
        };
        if released {
            self.stop_auto_motion(now).await;
        }
        result
    }

    /// One wheel-speed proposal from the remote command post. Refused unless
    /// `[navigation] remote` is enabled and the page holds an arm session.
    pub async fn tick_remote(
        &self,
        now: Instant,
        left_mps: f64,
        right_mps: f64,
    ) -> Result<(), ControlError> {
        let (result, released) = {
            let mut inner = self.inner.write().await;
            let was_requested = inner.control.arm_requested;
            let result = inner.tick_remote(now, left_mps, right_mps);
            let released = was_requested && !inner.control.arm_requested;
            (result, released)
        };
        if released {
            self.stop_auto_motion(now).await;
        }
        result
    }

    /// Latest scan, odometry samples and geometry for a command post.
    ///
    /// Read-only and authenticated at the HTTP layer. The feed carries raw
    /// inputs plus the integrated pose so mapping and planning never need a
    /// second control path on the robot.
    pub async fn remote_observation(
        &self,
        after_scan_ms: Option<u64>,
        after_odom_ms: Option<u64>,
    ) -> ObservationFeed {
        let inner = self.inner.read().await;
        let now = Instant::now();
        let scan = inner
            .lidar
            .scan
            .as_ref()
            .filter(|scan| after_scan_ms.is_none_or(|after| scan.stamp_ms > after))
            .map(|scan| {
                let attitude = inner.lidar.scan_attitude.map(|attitude| ScanAttitude {
                    pitch_rad: attitude.pitch_rad,
                    roll_rad: attitude.roll_rad,
                });
                let attitude_timeline = inner
                    .lidar
                    .scan_attitude_timeline
                    .iter()
                    .filter(|point| point.attitude.is_finite())
                    .map(|point| ScanAttitudeSample {
                        offset_ms: point.offset_ms,
                        pitch_rad: point.attitude.pitch_rad,
                        roll_rad: point.attitude.roll_rad,
                    })
                    .collect();
                FeedScan {
                    stamp_ms: scan.stamp_ms,
                    lidar_ms: scan.lidar_timestamp_ms,
                    frames: scan.frames,
                    points: scan.points,
                    ranges_mm: scan.ranges_mm.clone(),
                    intensities: scan.intensities.clone(),
                    attitude,
                    attitude_timeline,
                }
            });
        let odom = inner
            .odometry
            .samples_after(after_odom_ms)
            .into_iter()
            .map(|sample| FeedOdom {
                stamp_ms: sample.stamp_ms,
                pos_l: sample.left_ticks,
                pos_r: sample.right_ticks,
                gyro_z_dps: sample.yaw_rate_rad_s.to_degrees() as f32,
                x_m: sample.pose.x_m,
                y_m: sample.pose.y_m,
                yaw_rad: sample.pose.yaw_rad,
            })
            .collect();
        ObservationFeed {
            v: PROTOCOL_VERSION,
            now_ms: self.uptime_ms(now),
            session: self.odometry_session(),
            calibrated: inner.odometry.calibrated(),
            meta: FeedMeta {
                source: format!("xbot-mission {}", env!("CARGO_PKG_VERSION")),
                scan: scan_info(),
                odom: odom_info(),
            },
            scan,
            odom,
        }
    }

    pub async fn engage_navigation(&self, now: Instant, goal: Point) -> Result<(), ControlError> {
        self.inner.write().await.engage_navigation(now, goal)
    }

    pub async fn engage_navigation_route(
        &self,
        now: Instant,
        route: Vec<Point>,
    ) -> Result<(), ControlError> {
        self.inner.write().await.engage_navigation_route(now, route)
    }

    pub async fn disengage_navigation(&self, now: Instant) {
        self.inner.write().await.disengage_navigation(now);
    }

    /// Final goal the page engaged, or `None` when navigation is not authorized.
    pub async fn navigation_goal(&self) -> Option<Point> {
        self.inner.read().await.navigation_goal()
    }

    /// Authorized route and its revision, or `None` when navigation is idle.
    pub async fn navigation_route(&self) -> Option<(u64, Vec<Point>)> {
        self.inner.read().await.navigation_route()
    }

    pub async fn update_navigation(&self, report: NavigationReport) {
        self.inner.write().await.navigation = report;
    }

    /// Publishes the map the navigation task loaded, for the dashboard canvas.
    pub async fn set_navigation_view(&self, view: MapView) {
        *self.nav_view.write().await = Some(view);
    }

    /// The rasterised map, or `None` while navigation has no map.
    pub async fn navigation_view(&self) -> Option<MapView> {
        self.nav_view.read().await.clone()
    }

    /// Applies the effective startup settings before the background tasks are
    /// spawned, so the first snapshot already shows persisted page choices.
    pub async fn apply_runtime_configuration(&self, mapping: &MappingConfig, navigation_map: &str) {
        let mut inner = self.inner.write().await;
        inner.mapping_mode = mapping.mode.label().to_owned();
        inner.mapping_origin_m = mapping.origin_m;
        inner.mapping_cells = mapping.cells;
        inner.mapping_resolution_m = mapping.resolution_m;
        inner.navigation_map = navigation_map.to_owned();
    }

    pub fn mapping_directory(&self) -> &str {
        &self.mapping_base.directory
    }

    pub async fn configure_mapping(
        &self,
        mode: MappingMode,
        grid_m: f64,
    ) -> Result<(), MappingUpdateError> {
        let next = self
            .mapping_base
            .with_grid_m(grid_m)
            .map_err(MappingUpdateError::Invalid)?;
        let next = MappingConfig { mode, ..next };
        self.mapping_control.configure(next.clone()).await?;
        *self.mapping_view.write().await = None;
        {
            let mut inner = self.inner.write().await;
            inner.mapping = MappingReport {
                state: "idle".to_owned(),
                ..MappingReport::default()
            };
            inner.mapping_mode = mode.label().to_owned();
            inner.mapping_origin_m = next.origin_m;
            inner.mapping_cells = next.cells;
            inner.mapping_resolution_m = next.resolution_m;
        }
        if let Err(error) = self.ui_settings.set_mapping_choice(mode, grid_m).await {
            log::warn!("mapping choice was not persisted: {error}");
        }
        Ok(())
    }

    pub async fn take_nav_commands(&self) -> Option<tokio::sync::mpsc::Receiver<NavCommand>> {
        self.nav_control.take_commands().await
    }

    pub async fn select_navigation_map(&self, path: String) -> Result<(), NavSelectError> {
        if self.inner.read().await.nav.authorized {
            return Err(NavSelectError::Engaged);
        }
        self.nav_control.select_map(path.clone()).await?;
        if let Err(error) = self.ui_settings.set_navigation_map(&path).await {
            log::warn!("navigation map choice was not persisted: {error}");
        }
        Ok(())
    }

    /// Binds the active saved map to the current odometry pose from an
    /// operator-supplied map pose. Only allowed while navigation is idle, so a
    /// live route can never drive on a frame that changed under it.
    pub async fn set_navigation_pose(&self, pose: Pose) -> Result<(), NavPoseError> {
        if !pose.is_finite() {
            return Err(NavPoseError::Invalid(
                "pose must have finite x, y and yaw".to_owned(),
            ));
        }
        if self.inner.read().await.nav.authorized {
            return Err(NavPoseError::Engaged);
        }
        self.nav_control.set_pose(pose).await
    }

    pub async fn set_navigation_map(&self, path: String) {
        self.inner.write().await.navigation_map = path;
    }

    /// Deletes a saved map from the list while navigation is idle. The active
    /// map stays protected because the navigator still owns its decoded copy
    /// and the restart preference must not point at a missing file.
    pub async fn delete_navigation_map(&self, name: &str) -> Result<(), NavDeleteError> {
        let inner = self.inner.read().await;
        if inner.nav.authorized {
            return Err(NavDeleteError::Engaged);
        }
        let path = delete_map_file(self.mapping_directory(), name, &inner.navigation_map)?;
        log::info!("navigation map deleted: {}", path.display());
        Ok(())
    }

    /// Publishes the map the live bench mapper last built, for its card.
    pub async fn set_mapping_view(&self, view: LiveMapView) {
        *self.mapping_view.write().await = Some(view);
    }

    /// The live bench map, or `None` before the first scan was integrated.
    pub async fn mapping_view(&self) -> Option<LiveMapView> {
        self.mapping_view.read().await.clone()
    }

    /// Replaces the live bench mapper report for the page.
    pub async fn update_mapping(&self, report: MappingReport) {
        self.inner.write().await.mapping = report;
    }

    /// Records one service event from a background task such as live mapping.
    pub async fn record_event(&self, level: &'static str, text: impl Into<String>) {
        self.inner
            .write()
            .await
            .record_event(Instant::now(), level, text);
    }

    /// Serialises start/stop against the mapper task.
    pub async fn start_mapping(&self) -> Result<(), MappingStartError> {
        self.mapping_control.start().await
    }

    pub async fn stop_mapping(&self) -> Result<(), MappingStopError> {
        self.mapping_control.stop().await
    }

    pub async fn take_mapping_commands(
        &self,
    ) -> Option<tokio::sync::mpsc::Receiver<MappingCommand>> {
        self.mapping_control.take_commands().await
    }

    pub fn mapping_recorder(&self) -> MappingRecorder {
        self.mapping_control.recorder()
    }

    /// Resets the live preview and records a fresh session in the snapshot.
    pub async fn begin_mapping_session(&self, report: MappingReport, session_path: String) {
        *self.mapping_view.write().await = None;
        let mut inner = self.inner.write().await;
        inner.mapping = report;
        inner.mapping_session = MappingSessionStatus {
            active: true,
            session_path: Some(session_path),
            ..MappingSessionStatus::default()
        };
        inner.drive_smoother.reset();
    }

    /// Publishes that a stopped session is being replayed into a `.map` file.
    pub async fn mark_mapping_saving(&self, report: MappingReport) {
        let mut inner = self.inner.write().await;
        inner.mapping = report;
        inner.mapping_session.active = false;
        inner.mapping_session.busy = true;
        inner.mapping_session.error = None;
        inner.mapping_session.saved_path = None;
        inner.drive_smoother.reset();
    }

    /// Publishes the outcome of the replay and automatic save.
    pub async fn finish_mapping_session(
        &self,
        report: MappingReport,
        result: Result<SavedMap, String>,
    ) {
        let mut inner = self.inner.write().await;
        inner.mapping = report;
        inner.drive_smoother.reset();
        let session = &mut inner.mapping_session;
        session.active = false;
        session.busy = false;
        match result {
            Ok(saved) => {
                session.saved_path = Some(saved.path);
                session.saved_scans = saved.scans;
                session.saved_skipped_scans = saved.skipped_scans;
                session.saved_occupied_cells = saved.occupied_cells;
                session.saved_free_cells = saved.free_cells;
                session.saved_outside = saved.outside;
                session.saved_matched_scans = saved.matched_scans;
                session.saved_rejected_matches = saved.rejected_matches;
                session.saved_keyframes = saved.keyframes;
                session.saved_loop_closures = saved.loop_closures;
                session.saved_graph_correction_m = saved.graph_correction_m;
                session.saved_height_cells = saved.height_cells;
                session.saved_height_layers = saved.height_layers;
                session.saved_height_min_m = saved.height_min_m;
                session.saved_height_max_m = saved.height_max_m;
                session.error = None;
            }
            Err(message) => {
                session.saved_path = None;
                session.saved_scans = 0;
                session.saved_skipped_scans = 0;
                session.saved_occupied_cells = 0;
                session.saved_free_cells = 0;
                session.saved_outside = 0;
                session.saved_matched_scans = 0;
                session.saved_rejected_matches = 0;
                session.saved_keyframes = 0;
                session.saved_loop_closures = 0;
                session.saved_graph_correction_m = 0.0;
                session.saved_height_cells = 0;
                session.saved_height_layers = 0;
                session.saved_height_min_m = None;
                session.saved_height_max_m = None;
                session.error = Some(message);
            }
        }
    }

    /// Reports why a start request could not open a session.
    pub async fn fail_mapping_start(&self, message: String) {
        let mut inner = self.inner.write().await;
        inner.mapping_session.active = false;
        inner.mapping_session.busy = false;
        inner.drive_smoother.reset();
        inner.mapping_session.error = Some(message.clone());
        inner.mapping.state = format!("map error: {message}");
    }

    /// Clears the active flag when the service shuts down mid-session.
    pub async fn cancel_mapping_session(&self) {
        let mut inner = self.inner.write().await;
        inner.mapping_session.active = false;
        inner.mapping_session.busy = false;
        inner.drive_smoother.reset();
    }

    /// Resolves when a new revolution is published, or after a short wait so a
    /// missed notification cannot stop the mapper.
    pub async fn scan_ready(&self) {
        self.scan_notify.notified().await;
    }

    /// Newest complete revolution, whatever its age. The navigation task
    /// checks the stamp itself so a stale scan is a visible hold, not silence.
    pub async fn latest_scan(&self) -> Option<Scan> {
        self.inner.read().await.lidar.scan.clone()
    }

    /// Newest revolution together with the chassis attitude captured when it
    /// closed, read atomically so a newer scan cannot lend its tilt to an older
    /// range set.
    #[cfg(test)]
    pub async fn latest_scan_with_attitude(&self) -> Option<(Scan, Option<Attitude>)> {
        let inner = self.inner.read().await;
        let scan = inner.lidar.scan.clone()?;
        Some((scan, inner.lidar.scan_attitude))
    }

    /// Newest revolution with both the revolution-average attitude and the
    /// per-bin timeline captured when it closed.
    pub async fn latest_scan_timed(&self) -> Option<(Scan, Option<Attitude>, Vec<AttitudePoint>)> {
        let inner = self.inner.read().await;
        let scan = inner.lidar.scan.clone()?;
        Some((
            scan,
            inner.lidar.scan_attitude,
            inner.lidar.scan_attitude_timeline.clone(),
        ))
    }

    /// Chassis pitch/roll averaged over the revolution closing at `now`, with
    /// the revolution duration between scan stamps.
    #[cfg(test)]
    pub async fn capture_attitude(&self, now: Instant, period_s: f64) -> Option<Attitude> {
        self.inner.read().await.capture_attitude(now, period_s)
    }

    /// Average attitude and per-bin timeline captured in one window check.
    pub async fn capture_attitude_window(
        &self,
        now: Instant,
        period_s: f64,
    ) -> (Option<Attitude>, Vec<AttitudePoint>) {
        self.inner
            .read()
            .await
            .capture_attitude_window(now, period_s)
    }

    /// Odometry pose used as the matching prior. `None` until the geometry is
    /// calibrated: an unmoving zero pose would look like a real measurement.
    pub async fn localization_prior(&self) -> Option<Pose> {
        let inner = self.inner.read().await;
        inner.odometry.calibrated().then(|| inner.odometry.pose())
    }

    /// Projects one wheel-mapped revolution without a per-bin attitude
    /// timeline, using the legacy single attitude for every bin.
    #[cfg(test)]
    pub async fn project_wheel_scan(
        &self,
        scan: &Scan,
        attitude: Option<Attitude>,
        previous_stamp_ms: Option<u64>,
    ) -> (Vec<Point>, Option<Pose>) {
        self.project_wheel_scan_timed(scan, attitude, &[], previous_stamp_ms)
            .await
    }

    /// Projects one wheel-mapped revolution exactly as `xbot-map` replay does
    /// and returns the odometry prior at the scan stamp.
    ///
    /// Every bin is transformed from the pose at its own measurement time into
    /// the pose at the scan stamp, so translation and rotation are both
    /// deskewed. The attitude at that same measurement time drives tilt and
    /// floor-hit projection. When the odometry history cannot cover the
    /// revolution, the projection falls back to a yaw-only rotation using the
    /// midpoint gyro rate for compatibility with uncalibrated recordings.
    pub async fn project_wheel_scan_timed(
        &self,
        scan: &Scan,
        attitude: Option<Attitude>,
        attitude_timeline: &[AttitudePoint],
        previous_stamp_ms: Option<u64>,
    ) -> (Vec<Point>, Option<Pose>) {
        let (projected, prior) = self
            .project_wheel_scan_timed_projected(
                scan,
                attitude,
                attitude_timeline,
                previous_stamp_ms,
            )
            .await;
        (projected.points, prior)
    }

    /// Same as [`Self::project_wheel_scan_timed`] but keeps per-return
    /// tilt-derived heights for height-aware mapping.
    pub async fn project_wheel_scan_timed_projected(
        &self,
        scan: &Scan,
        attitude: Option<Attitude>,
        attitude_timeline: &[AttitudePoint],
        previous_stamp_ms: Option<u64>,
    ) -> (ProjectedScan, Option<Pose>) {
        let period_s = scan_period_s(previous_stamp_ms, scan.stamp_ms);
        let inner = self.inner.read().await;
        let prior = inner
            .odometry
            .pose_at(scan.stamp_ms)
            .filter(|_| inner.odometry.calibrated());
        let timeline_usable = inner.odometry.motion_timeline_usable(scan.stamp_ms);
        let fallback_rate = if timeline_usable {
            0.0
        } else {
            let period_ms = (period_s * 1000.0).round() as u64;
            let midpoint_ms = scan.stamp_ms.saturating_sub(period_ms / 2);
            let odom_rate = inner
                .odometry
                .calibrated()
                .then(|| inner.odometry.yaw_rate_at(midpoint_ms))
                .flatten();
            let fresh_detail = inner.detail.and_then(|detail| {
                let at = inner.detail_at?;
                if Instant::now().saturating_duration_since(at) > Duration::from_millis(250)
                    || detail.imu_age_ms.is_some_and(|age| age > 250)
                    || !detail.gyro_z_deg_s.is_finite()
                {
                    return None;
                }
                Some(f64::from(detail.gyro_z_deg_s).to_radians())
            });
            odom_rate.or(fresh_detail).unwrap_or(0.0)
        };
        let end_stamp = scan.stamp_ms;
        let pose_at = |seconds_before: f64| -> Pose {
            if timeline_usable {
                let elapsed_ms = if seconds_before.is_finite() && seconds_before > 0.0 {
                    (seconds_before * 1000.0).round() as u64
                } else {
                    0
                };
                inner
                    .odometry
                    .pose_at(end_stamp.saturating_sub(elapsed_ms))
                    .unwrap_or(Pose::ZERO)
            } else {
                let seconds = if seconds_before.is_finite() {
                    seconds_before
                } else {
                    0.0
                };
                Pose {
                    x_m: 0.0,
                    y_m: 0.0,
                    yaw_rad: -fallback_rate * seconds,
                }
            }
        };
        let attitude_at = |seconds_before: f64| {
            attitude_at_before(attitude_timeline, seconds_before).or(attitude)
        };
        let projected = project_scan_timed(
            &scan.ranges_mm,
            period_s,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            &pose_at,
            &attitude_at,
        );
        (projected, prior)
    }

    /// Calibrated odometry pose placed at a scan timestamp. A scan that
    /// arrived after the newest DETAIL frame is extrapolated across the short
    /// gap; an older one is interpolated between the bracketing samples.
    pub async fn localization_prior_at(&self, stamp_ms: u64) -> Option<Pose> {
        let inner = self.inner.read().await;
        if !inner.odometry.calibrated() {
            return None;
        }
        inner.odometry.pose_at(stamp_ms)
    }

    /// Gyro yaw rate at a timestamp derived from the odometry sample history,
    /// used to deskew a scan about its midpoint.
    #[cfg(test)]
    pub async fn gyro_yaw_rate_at(&self, stamp_ms: u64) -> Option<f64> {
        let inner = self.inner.read().await;
        if !inner.odometry.calibrated() {
            return None;
        }
        inner.odometry.yaw_rate_at(stamp_ms)
    }

    /// Fresh gyro yaw rate for per-scan deskew, in radians per second CCW.
    /// `None` when DETAIL is missing or stale: an old rate would keep bending
    /// new scans after the robot had already stopped.
    #[cfg(test)]
    pub async fn gyro_yaw_rate_rad_s(&self, now: Instant) -> Option<f64> {
        let inner = self.inner.read().await;
        let detail = inner.detail?;
        let at = inner.detail_at?;
        if now.saturating_duration_since(at) > Duration::from_millis(250)
            || detail.imu_age_ms.is_some_and(|age| age > 250)
            || !detail.gyro_z_deg_s.is_finite()
        {
            return None;
        }
        Some(f64::from(detail.gyro_z_deg_s).to_radians())
    }

    pub async fn next_frame(&self, now: Instant) -> (f32, f32, bool, bool) {
        let (frame, released) = {
            let mut inner = self.inner.write().await;
            let was_requested = inner.control.arm_requested;
            let frame = inner.next_frame(now);
            let released = was_requested && !inner.control.arm_requested;
            (frame, released)
        };
        if released {
            self.stop_auto_motion(now).await;
        }
        frame
    }

    pub async fn update_telemetry(&self, now: Instant, telemetry: Telemetry) {
        let now_armed = telemetry.mission_armed();
        let previously_armed = {
            let mut inner = self.inner.write().await;
            let previously_armed = inner.mission_was_armed;
            inner.update_telemetry(now, telemetry);
            previously_armed
        };
        if previously_armed == now_armed {
            return;
        }
        if now_armed {
            self.auto_start_motion(now).await;
        } else {
            self.stop_auto_motion(now).await;
        }
    }

    pub async fn update_detail(&self, now: Instant, detail: Detail) {
        self.inner.write().await.update_detail(now, detail);
    }

    pub async fn update_radio(&self, now: Instant, radio: RadioLink) {
        self.inner.write().await.update_radio(now, radio);
    }

    pub async fn update_radio_channels(&self, now: Instant, channels: RadioChannels) {
        self.inner
            .write()
            .await
            .update_radio_channels(now, channels);
    }

    pub async fn update_imu_calibration(&self, now: Instant, calibration: Option<ImuCalibration>) {
        self.inner
            .write()
            .await
            .update_imu_calibration(now, calibration);
    }

    pub async fn update_tof(&self, now: Instant, tof: TofFrame) {
        self.inner.write().await.update_tof(now, tof);
    }

    pub async fn update_motion(&self, now: Instant, motion: Motion) {
        self.inner.write().await.update_motion(now, motion);
    }

    pub async fn update_hold_status(&self, now: Instant, hold: HoldStatus) {
        self.inner.write().await.update_hold_status(now, hold);
    }

    pub fn motion_recording(&self) -> MotionRunInfo {
        self.motion_log.info()
    }

    pub async fn start_motion_recording(&self) -> Result<MotionRunInfo, MotionStartError> {
        let _guard = self.motion_auto_lock.lock().await;
        self.motion_log.start().await?;
        let now = Instant::now();
        self.inner
            .write()
            .await
            .record_event(now, "info", "motion recording started");
        Ok(self.motion_log.info())
    }

    pub async fn stop_motion_recording(&self) -> bool {
        let _guard = self.motion_auto_lock.lock().await;
        if self.motion_log.info().active {
            let now = Instant::now();
            self.inner
                .write()
                .await
                .record_event(now, "info", "motion recording stopped");
        }
        self.motion_log.stop().await
    }

    async fn auto_start_motion(&self, now: Instant) {
        let _guard = self.motion_auto_lock.lock().await;
        if !self.ui_settings.motion_auto_activate() || self.motion_log.info().active {
            return;
        }
        match self.motion_log.start_auto().await {
            Ok(()) => {
                self.inner.write().await.record_event(
                    now,
                    "info",
                    "motion recording auto-started on ARM",
                );
            }
            Err(MotionStartError::Busy) => {}
            Err(MotionStartError::Failed(message)) => {
                log::warn!("motion recording auto-start failed: {message}");
                self.inner.write().await.record_event(
                    now,
                    "warn",
                    format!("motion recording auto-start failed: {message}"),
                );
            }
        }
    }

    async fn stop_auto_motion(&self, now: Instant) {
        let _guard = self.motion_auto_lock.lock().await;
        let info = self.motion_log.info();
        if !info.active || !info.auto {
            return;
        }
        self.inner.write().await.record_event(
            now,
            "info",
            "motion recording auto-stopped on arm release",
        );
        self.motion_log.stop().await;
    }

    /// Adds one chunk of a chunked 8×8 TOF frame; returns the complete frame
    /// once all five chunks of its frame id have arrived.
    pub async fn push_tof_chunk(&self, chunk: TofGridChunk) -> Option<TofFrame> {
        self.tof_reassembler.lock().await.push(chunk)
    }

    pub async fn update_home(&self, now: Instant, home: HomeStatus) {
        self.inner.write().await.update_home(now, home);
    }

    pub async fn update_home_base(&self, now: Instant, base: HomeBaseStatus) {
        self.inner.write().await.update_home_base(now, base);
    }

    /// Host monotonic milliseconds, the one clock shared by telemetry, scans
    /// and any later recording.
    pub fn uptime_ms(&self, now: Instant) -> u64 {
        now.saturating_duration_since(self.started).as_millis() as u64
    }

    /// Identifier of this service run's odometry session.
    pub fn odometry_session(&self) -> u64 {
        self.started_unix_ms
    }

    /// Copies the finished revolution into the run file and any active mapping
    /// session. Called once per scan, so a recording always holds the same
    /// ranges the dashboard shows.
    #[cfg(test)]
    pub fn record_scan(&self, scan: &Scan, attitude: Option<Attitude>) {
        self.record_scan_timed(scan, attitude, &[]);
    }

    /// Copies a revolution with its per-bin attitude timeline into the run
    /// file and any active mapping session.
    pub fn record_scan_timed(
        &self,
        scan: &Scan,
        attitude: Option<Attitude>,
        attitude_timeline: &[AttitudePoint],
    ) {
        let runs = self.runs.enabled();
        let mapping = self.mapping_log.enabled();
        if !runs && !mapping {
            return;
        }
        let attitude = attitude.map(|attitude| ScanAttitude {
            pitch_rad: attitude.pitch_rad,
            roll_rad: attitude.roll_rad,
        });
        let attitude_timeline: Vec<ScanAttitudeSample> = attitude_timeline
            .iter()
            .filter(|point| point.attitude.is_finite())
            .map(|point| ScanAttitudeSample {
                offset_ms: point.offset_ms,
                pitch_rad: point.attitude.pitch_rad,
                roll_rad: point.attitude.roll_rad,
            })
            .collect();
        let make = || {
            Record::scan_with_attitude_timeline(
                scan.stamp_ms,
                scan.lidar_timestamp_ms,
                scan.frames,
                scan.points,
                scan.ranges_mm.clone(),
                scan.intensities.clone(),
                attitude,
                attitude_timeline.clone(),
            )
        };
        if runs {
            self.runs.send(make());
        }
        if mapping {
            self.mapping_log.send(make());
        }
    }

    /// Samples the driver counters about once per second.
    pub fn record_health(
        &self,
        now: Instant,
        parser: ParserStats,
        scan_stats: ScanStats,
        frames_per_second: u32,
        coverage: f32,
    ) {
        let runs = self.runs.enabled();
        let mapping = self.mapping_log.enabled();
        if !runs && !mapping {
            return;
        }
        let make = || {
            Record::health(
                self.uptime_ms(now),
                parser.crc_errors,
                parser.skipped,
                parser.implausible,
                frames_per_second,
                scan_stats.revolutions,
                coverage,
            )
        };
        if runs {
            self.runs.send(make());
        }
        if mapping {
            self.mapping_log.send(make());
        }
    }

    pub async fn lidar_opened(&self, now: Instant, device: &str) {
        self.inner.write().await.lidar_opened(now, device);
    }

    pub async fn lidar_lost(&self, now: Instant, reason: &str) {
        self.inner.write().await.lidar_lost(now, reason);
    }

    pub async fn lidar_error(&self, reason: String) {
        self.inner.write().await.lidar_error(reason);
    }

    #[allow(clippy::too_many_arguments)]
    pub async fn lidar_update(
        &self,
        now: Instant,
        parser: ParserStats,
        scan_stats: ScanStats,
        frames_per_second: u32,
        scan: Option<Scan>,
        attitude: Option<Attitude>,
        attitude_timeline: Vec<AttitudePoint>,
    ) {
        let has_scan = scan.is_some();
        self.inner.write().await.lidar_update(
            now,
            parser,
            scan_stats,
            frames_per_second,
            scan,
            attitude,
            attitude_timeline,
        );
        if has_scan {
            self.scan_notify.notify_one();
        }
    }

    pub async fn clear_radio(&self) {
        self.inner.write().await.clear_radio();
    }

    pub async fn link_opened(&self, now: Instant) {
        let mut inner = self.inner.write().await;
        inner.link.open = true;
        inner.link.last_error = None;
        inner.link.reconnects = inner.link.reconnects.saturating_add(1);
        let device = inner.link.device.clone();
        inner.record_event(now, "info", format!("mission link open: {device}"));
    }

    pub async fn link_lost(&self, now: Instant, reason: &str) {
        let mut inner = self.inner.write().await;
        inner.link.open = false;
        inner.link.last_error = Some(reason.to_owned());
        inner.stop_latched = true;
        inner.control.clear_home_request();
        inner.control.clear_bench_requests();
        inner.release_arm(now, "mission link lost: ARM latched off");
        inner.record_event(now, "error", format!("mission link lost: {reason}"));
        drop(inner);
        self.stop_auto_motion(now).await;
    }

    pub async fn link_error(&self, now: Instant, reason: String) {
        let mut inner = self.inner.write().await;
        if inner.link.last_error.as_deref() != Some(reason.as_str()) {
            inner.link.last_error = Some(reason.clone());
            inner.record_event(now, "error", format!("mission link: {reason}"));
        }
    }

    pub async fn frame_received(&self, now: Instant) {
        self.inner.write().await.frame_received(now);
    }

    pub async fn crc_error(&self) {
        let mut inner = self.inner.write().await;
        inner.link.crc_errors = inner.link.crc_errors.saturating_add(1);
    }

    /// Captures one unified journal sample with the newest fresh gauge reading.
    pub async fn record_journal(&self, now: Instant) {
        let gauge = self
            .gauge
            .latest_at(crate::record::unix_ms(), GAUGE_FRESH_MS);
        self.inner
            .write()
            .await
            .record_journal_sample(now, gauge.as_ref());
    }
}

/// Writes a unified journal sample once per second until shutdown.
pub async fn run_journal(state: Arc<MissionState>, shutdown: Arc<Notify>) {
    let mut interval = tokio::time::interval(JOURNAL_INTERVAL);
    interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    loop {
        tokio::select! {
            _ = interval.tick() => state.record_journal(Instant::now()).await,
            _ = shutdown.notified() => break,
        }
    }
}

/// Best-effort constant-time comparison for the deployment password.
fn constant_time_eq(expected: &[u8], candidate: &[u8]) -> bool {
    if expected.len() != candidate.len() {
        return false;
    }
    let mut difference = 0u8;
    for (left, right) in expected.iter().zip(candidate) {
        difference |= left ^ right;
    }
    difference == 0
}

/// Builds a 256-bit session token from the per-process randomised `RandomState`
/// keys, so the service needs no extra entropy crate.
fn random_token() -> String {
    let source = RandomState::new();
    let mut token = String::with_capacity(64);
    for counter in 0u64..4 {
        let mut hasher = source.build_hasher();
        hasher.write_u64(std::process::id().into());
        hasher.write_u64(counter);
        hasher.write_u128(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0),
        );
        token.push_str(&format!("{:016x}", hasher.finish()));
    }
    token
}

/// Compiled `[control]` gains shared by the bench card and the tuned working
/// point card, so both read the same robot.toml values.
pub(crate) fn compiled_gains() -> BenchGains {
    BenchGains {
        tilt_kp: BENCH_DEFAULT_TILT_KP,
        tilt_ki: BENCH_DEFAULT_TILT_KI,
        tilt_kd: BENCH_DEFAULT_TILT_KD,
        speed_kp: BENCH_DEFAULT_SPEED_KP,
        speed_ki: BENCH_DEFAULT_SPEED_KI,
        speed_kd: BENCH_DEFAULT_SPEED_KD,
    }
}

/// Latest 50 Hz Pico motion frame plus host freshness. Nested in the snapshot
/// as `motion`; `stale` is true once the frame is older than the Pico command
/// timeout, even when the Pico marked its own inputs fresh at send time.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionInfo {
    pub age_ms: u64,
    pub stale: bool,
    pub state_name: &'static str,
    pub profile_name: &'static str,
    #[serde(flatten)]
    pub motion: Motion,
}

/// Latest 50 Hz Pico `HOLD_STATUS` frame plus host freshness. Nested in the
/// snapshot as `holdStatus`, separate from `motion` so the P7 fields stay on
/// their own validated wire frame.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HoldStatusInfo {
    pub age_ms: u64,
    pub stale: bool,
    pub state_name: &'static str,
    #[serde(flatten)]
    pub hold: HoldStatus,
}

/// Closest valid return inside the +/-30 degree forward sector.
fn front_clearance_mm(scan: &Scan) -> Option<u16> {
    let bins = scan.bins();
    if bins == 0 {
        return None;
    }
    let mut nearest: Option<u16> = None;
    for (index, &range) in scan.ranges_mm.iter().enumerate() {
        if range == 0 {
            continue;
        }
        let angle = scan.bin_angle_deg(index);
        if angle.min(360.0 - angle) <= 30.0 {
            nearest = Some(nearest.map_or(range, |current: u16| current.min(range)));
        }
    }
    nearest
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Snapshot {
    pub now_ms: u64,
    pub server: ServerInfo,
    pub link: LinkInfo,
    pub telemetry: Option<TelemetryInfo>,
    pub detail: Option<Detail>,
    pub radio: Option<RadioInfo>,
    pub radio_channels: Option<RadioChannels>,
    pub imu_calibration: Option<ImuCalibrationInfo>,
    /// Age of the latest IMU_CALIBRATION frame; `None` before the first one.
    pub imu_calibration_frame_age_ms: Option<u64>,
    pub tof: Option<TofInfo>,
    pub lidar: LidarInfo,
    pub odometry: OdometryInfo,
    pub navigation: NavigationInfo,
    pub mapping: MappingInfo,
    pub recording: RunInfo,
    pub motion_recording: MotionRunInfo,
    /// Persisted Motion recording Auto-activate preference.
    pub motion_auto_activate: bool,
    pub diagnostics: DiagnosticsInfo,
    pub motion: Option<MotionInfo>,
    pub hold_status: Option<HoldStatusInfo>,
    pub home: Option<HomeInfo>,
    /// Sleep mode: the page's intent and the Pico's confirmed state.
    pub sleep: SleepInfo,
    pub detail_age_ms: u64,
    pub control: ControlInfo,
    pub limits: LimitInfo,
    /// Tuned working point compiled from `robot.toml` and shown in Settings.
    pub tuning: TuningInfo,
    pub bench: Option<BenchInfo>,
    pub events: Vec<EventInfo>,
    pub logging: LoggingInfo,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ServerInfo {
    pub name: String,
    pub version: String,
    pub uptime_s: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LinkInfo {
    pub open: bool,
    pub device: String,
    pub last_error: Option<String>,
    pub last_frame_ms: Option<u64>,
    pub frames: u64,
    pub crc_errors: u64,
    pub reconnects: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TelemetryInfo {
    pub state: u8,
    pub state_name: String,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub forward_speed_mps: f32,
    pub battery_v: f32,
    pub faults: u32,
    pub authority: AuthorityInfo,
    pub rejection: u8,
    pub rejection_label: Option<String>,
    pub age_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RadioInfo {
    pub rssi_dbm: i16,
    pub lq: u8,
    pub snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub tx_power: u8,
    pub age_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TofInfo {
    pub present: bool,
    pub fresh: bool,
    pub blocked: bool,
    pub nearest_mm: Option<u16>,
    #[serde(serialize_with = "crate::protocol::serialize_tof_zones")]
    pub zones: [TofZone; xbot_core::tof::ZONES_8X8],
    /// Bit `index` is set when zone `index` is in the gate mask.
    pub zone_mask: u64,
    /// Forward gate stop threshold from `robot.toml`.
    pub stop_mm: u16,
    /// Sensor maximum valid range from `robot.toml`.
    pub max_mm: u16,
    /// Frame age reported by the Pico plus the time since this service saw it.
    pub age_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ImuCalibrationInfo {
    pub sys: u8,
    pub gyro: u8,
    pub accel: u8,
    pub mag: u8,
    /// IMUPLUS readiness: accelerometer and gyro both at level 3.
    pub ready: bool,
    /// The active ready calibration is backed by the profile saved in Pico flash.
    pub profile_saved: bool,
    /// The saved profile supplies the accelerometer calibration while the live
    /// `CALIB_STAT` accelerometer level is below 3.
    pub profile_restored: bool,
    /// Age of the Pico's `CALIB_STAT` read plus the time since the frame arrived.
    pub age_ms: u64,
}

/// Sleep mode shown by the page. `active` is the Pico's confirmation, never
/// the last request: a link that dies while asleep must stop claiming it.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SleepInfo {
    pub requested: bool,
    pub active: bool,
    pub confirmed_age_ms: Option<u64>,
}

/// Health of the 360-degree LiDAR. The scan itself is not shipped to the page:
/// the tile needs counters, and later consumers read the scan directly.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LidarInfo {
    pub enabled: bool,
    pub open: bool,
    pub device: String,
    pub last_error: Option<String>,
    pub reconnects: u64,
    pub frames: u64,
    pub crc_errors: u64,
    pub skipped: u64,
    pub implausible: u64,
    pub frames_per_second: u32,
    pub revolutions: u64,
    pub bins: usize,
    pub coverage: f32,
    pub points: u32,
    /// Age of the newest completed revolution, `None` before the first one.
    pub scan_age_ms: Option<u64>,
    /// A disabled driver or an old revolution: consumers must treat it as no
    /// scan.
    pub stale: bool,
    pub stale_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HomeInfo {
    pub phase: u8,
    pub phase_label: String,
    pub reject: u8,
    pub reject_label: String,
    pub progress: u8,
    pub mode: u8,
    pub mode_label: String,
    pub trim_deg: Option<f32>,
    /// Compiled `[control] pitch_trim_deg`, when a HOME_BASE frame arrived.
    pub baseline_trim_deg: Option<f32>,
    pub baseline_known: bool,
    pub age_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AuthorityInfo {
    pub console: bool,
    pub radio: bool,
    pub mission: bool,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ControlInfo {
    pub arm_requested: bool,
    pub armed: bool,
    pub stop_latched: bool,
    pub lease_ms: u64,
    /// Full lease window, so the page can show the remaining margin instead of
    /// a number whose scale only exists in robot.toml.
    pub lease_window_ms: u64,
    /// Accepted ticks and the widest gap between them since this ARM.
    pub ticks: u64,
    pub tick_gap_max_ms: u64,
    pub tick_age_ms: Option<u64>,
    /// True while the browser tick gap passed the command timeout after the
    /// first accepted tick. Mission authority and arm heartbeat stay alive;
    /// a held manual command is scaled to the reduced speed fraction while
    /// navigation keeps fresh autonomous setpoints at full speed.
    pub link_degraded: bool,
    /// Time spent in degraded mode in milliseconds; zero when healthy.
    pub link_degraded_ms: u64,
    /// Operator-facing cause while degraded, e.g. the stalled tick channel.
    pub link_degraded_cause: Option<String>,
    /// Configured speed fraction held in degraded mode.
    pub degraded_speed_fraction: f32,
    pub throttle: f32,
    pub steer: f32,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LimitInfo {
    pub voltage_warn_v: f32,
    pub voltage_derate_v: f32,
    pub voltage_stop_v: f32,
    pub tilt_limit_deg: f32,
    pub wheel_speed_limit_rpm: f32,
    pub drive_speed_limit_rpm: f32,
    pub deadband_fraction: f32,
    pub telemetry_timeout_ms: u64,
    /// The Pico refuses an arm when mainboard feedback is older than this.
    pub command_timeout_ms: u64,
}

/// Tuned working point and guard values compiled from `robot.toml`.
/// Auto-home refinements and runtime `TUNE` overrides are session-local and
/// reported through `home` and `bench.tune` instead.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TuningInfo {
    pub gains: BenchGains,
    pub arm_still_rate_deg_s: f32,
    pub arm_tilt_limit_deg: f32,
    pub arm_settle_ms: u32,
    pub integral_limit: f32,
    pub drive_speed_limit_rpm: f32,
    pub drive_tilt_limit_deg: f32,
    pub speed_limit: f32,
    pub steering_gain: f64,
    pub mainboard_rpm_per_command: f64,
    pub wheel_speed_limit_rpm: f32,
    pub tilt_limit_deg: f32,
    pub deadband_fraction: f32,
    pub pitch_trim_deg: Option<f32>,
    pub tof_gate_enabled: bool,
    pub tof_stop_mm: u16,
    pub tof_clear_mm: u16,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NavigationInfo {
    pub enabled: bool,
    /// Map file the task loaded, for the page.
    pub map: String,
    /// The page has engaged navigation and not stopped it.
    pub engaged: bool,
    /// Active waypoint the follower is serving.
    pub goal_x_m: Option<f64>,
    pub goal_y_m: Option<f64>,
    /// Ordered engaged route, including already reached waypoints.
    pub route_points: Vec<[f64; 2]>,
    /// Index of the active waypoint in `route_points`.
    pub waypoint_index: usize,
    pub x_m: Option<f64>,
    pub y_m: Option<f64>,
    pub yaw_deg: Option<f64>,
    pub path_m: Option<f64>,
    /// Planned path waypoints `[x_m, y_m]` in the map frame.
    pub path_points: Vec<[f64; 2]>,
    pub plan_error: Option<String>,
    pub prior_x_m: Option<f64>,
    pub prior_y_m: Option<f64>,
    pub prior_yaw_deg: Option<f64>,
    pub match_rms_m: Option<f64>,
    pub match_inliers: Option<usize>,
    pub match_used: Option<usize>,
    pub match_converged: Option<bool>,
    pub match_error: Option<String>,
    pub relocalized: bool,
    pub relocalize_attempts: u64,
    pub relocalize_last_ms: Option<u64>,
    pub relocalize_max_ms: u64,
    pub anchor_x_m: Option<f64>,
    pub anchor_y_m: Option<f64>,
    pub anchor_yaw_deg: Option<f64>,
    pub anchor_source: String,
    /// Supervisor state of the last tick, or empty before the first one.
    pub state: String,
    pub left_mps: f64,
    pub right_mps: f64,
    pub steps: u64,
    pub holds: u64,
    pub scan_stamp_ms: Option<u64>,
}

/// Live bench mapper status shown by the Map card. Off unless `[mapping]`
/// enables the uncalibrated test-rig mode.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MappingInfo {
    pub enabled: bool,
    pub mode: String,
    /// Current grid origin, cell counts and resolution for the page controls.
    pub origin_m: [f64; 2],
    pub cells: [usize; 2],
    pub resolution_m: f64,
    /// `idle`, `waiting for scan`, `mapping`, `saving map`, `saved map`, or
    /// a `map error: ...` reason.
    pub state: String,
    /// True while a mapping session records scans and updates the preview.
    pub active: bool,
    /// True while a stopped session is replayed and saved.
    pub busy: bool,
    pub session_path: Option<String>,
    pub saved_path: Option<String>,
    pub saved_scans: u64,
    pub saved_skipped_scans: u64,
    pub saved_occupied_cells: usize,
    pub saved_free_cells: usize,
    pub saved_outside: u64,
    pub saved_matched_scans: u64,
    pub saved_rejected_matches: u64,
    pub saved_keyframes: u64,
    pub saved_loop_closures: u64,
    pub saved_graph_correction_m: f64,
    pub saved_height_cells: usize,
    pub saved_height_layers: usize,
    pub saved_height_min_m: Option<f64>,
    pub saved_height_max_m: Option<f64>,
    pub error: Option<String>,
    pub x_m: Option<f64>,
    pub y_m: Option<f64>,
    pub yaw_deg: Option<f64>,
    pub scans: u64,
    pub skipped_scans: u64,
    pub rays: u64,
    pub occupied_updates: u64,
    pub free_updates: u64,
    pub outside: u64,
    pub occupied_cells: usize,
    pub free_cells: usize,
    pub moving_cells: usize,
    pub moving_tracks: usize,
    pub revision: u64,
    pub view_revision: u64,
    pub height_cells: usize,
    pub height_layers: usize,
    pub height_min_m: Option<f64>,
    pub height_max_m: Option<f64>,
    /// Wheel-mode scan-to-map tracker diagnostics; `None` in bench modes.
    pub tracking: Option<MappingTrackingInfo>,
}

/// JSON shape of [`MappingTrackingReport`] for the live map card.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MappingTrackingInfo {
    pub matched: u64,
    pub rejected: u64,
    pub consecutive_rejected: u32,
    pub degraded: bool,
    pub last_attempted: bool,
    pub last_accepted: bool,
    pub last_rms_m: Option<f64>,
    pub last_inliers: Option<usize>,
    pub last_used: Option<usize>,
    pub last_correction_m: Option<f64>,
    pub last_correction_deg: Option<f64>,
    pub last_reason: Option<String>,
    pub odom_offset_m: f64,
    pub odom_offset_deg: f64,
}

/// Bench motor and tune status shown by the settings card. The demand is
/// service-side intent; the Pico independently enforces IDLE, sensors, tilt
/// and the hold timeout.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct BenchInfo {
    pub motor_active: bool,
    pub motor_throttle: f32,
    pub motor_steer: f32,
    pub motor_age_ms: Option<u64>,
    /// Bench gain override currently requested from the Pico, if any.
    pub tune: Option<BenchGains>,
    /// Compiled `[control]` gains, so the page can show and restore them.
    pub defaults: BenchGains,
    pub speed_limit: f32,
    pub hold_ms: u64,
    pub settle_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LoggingInfo {
    pub enabled: bool,
    pub directory: Option<String>,
    pub dropped: u64,
    pub written: u64,
    pub telemetry_every: u32,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{AUTHORITY_CONSOLE, AUTHORITY_MISSION};
    use xbot_nav_core::project_scan;

    fn telemetry(state: u8, authority: u8, rejection: u8) -> Telemetry {
        Telemetry {
            state,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority,
            rejection,
        }
    }

    fn inner_at(now: Instant) -> Inner {
        let lidar = LidarStatus::new("/dev/xbot-lidar".to_owned(), true);
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            lidar,
            &NavigationConfig {
                enabled: true,
                ..NavigationConfig::default()
            },
            &MappingConfig::default(),
            now,
            Recorder::disabled(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );
        inner.link.open = true;
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner
    }

    fn detail(last_fault: Option<&'static str>, crc_failure: u32) -> Detail {
        Detail {
            heading_deg: 0.0,
            gyro_x_deg_s: 0.0,
            gyro_y_deg_s: 0.0,
            gyro_z_deg_s: 0.0,
            imu_temp_c: 24.0,
            imu_age_ms: Some(8),
            mainboard_age_ms: Some(8),
            pos_r: 0,
            pos_l: 0,
            current_r_a: 0.0,
            current_l_a: 0.0,
            board_temp_c: 30.0,
            status_code: 0,
            mainboard_status: None,
            compass_point: "N",
            charging: false,
            last_fault,
            imu_timeout_count: 0,
            mainboard_link_lost_count: 0,
            crc_failure_count: crc_failure,
            radio_failsafe_count: 0,
        }
    }

    #[test]
    fn journal_modes_follow_state_navigation_sleep_and_freshness() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert_eq!(inner.mode(now), "idle");

        inner.update_telemetry(now, telemetry(3, 0, 0));
        assert_eq!(inner.mode(now), "balance");

        inner.engage_navigation(now, Point::new(1.0, 0.0)).unwrap();
        assert_eq!(inner.mode(now), "navigation");
        inner.update_telemetry(now, telemetry(5, 0, 0));
        assert_eq!(inner.mode(now), "fault", "fault overrides navigation");
        inner.update_telemetry(now, telemetry(7, 0, 0));
        assert_eq!(inner.mode(now), "e-stop");
        inner.update_telemetry(now, telemetry(3, 0, 0));
        assert_eq!(inner.mode(now), "navigation");
        inner.disengage_navigation(now);
        assert_eq!(inner.mode(now), "balance");

        inner.update_sleep(now, true);
        assert_eq!(inner.mode(now), "sleep");
        inner.update_sleep(now, false);
        assert_eq!(inner.mode(now), "balance");

        inner.update_telemetry(now, telemetry(6, 0, 0));
        assert_eq!(inner.mode(now), "shutdown");
        inner.update_telemetry(now, telemetry(0, 0, 0));
        assert_eq!(inner.mode(now), "boot");
        inner.update_telemetry(now, telemetry(1, 0, 0));
        assert_eq!(inner.mode(now), "self-test");

        inner.link.open = false;
        assert_eq!(inner.mode(now), "offline");
        inner.link.open = true;
        let stale =
            now + Duration::from_millis(MISSION_TELEMETRY_TIMEOUT_MS) + Duration::from_millis(1);
        assert_eq!(inner.mode(stale), "offline");
    }

    #[test]
    fn shutdown_is_allowed_only_when_idle_and_disarmed_or_offline() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert!(
            inner.shutdown_blocker(now).is_some(),
            "console authority must block shutdown"
        );

        inner.update_telemetry(now, telemetry(2, 0, 0));
        assert_eq!(inner.shutdown_blocker(now), None);

        inner.update_telemetry(now, telemetry(3, 0, 0));
        assert!(inner.shutdown_blocker(now).is_some());
        inner.update_telemetry(now, telemetry(2, AUTHORITY_MISSION, 0));
        assert!(inner.shutdown_blocker(now).is_some());

        inner.arm(now).unwrap();
        assert!(inner.shutdown_blocker(now).is_some());
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        assert!(inner.shutdown_blocker(now).is_some());

        inner.disarm(now);
        inner.update_telemetry(now, telemetry(2, 0, 0));
        assert_eq!(inner.shutdown_blocker(now), None);

        inner.link.open = false;
        assert_eq!(inner.shutdown_blocker(now), None);
        let stale =
            now + Duration::from_millis(MISSION_TELEMETRY_TIMEOUT_MS) + Duration::from_millis(1);
        inner.link.open = true;
        assert_eq!(inner.shutdown_blocker(stale), None);
    }

    #[test]
    fn shutdown_is_allowed_without_any_pico_telemetry() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.telemetry = None;
        inner.telemetry_at = None;
        inner.link.open = true;
        assert_eq!(inner.shutdown_blocker(now), None);
    }

    #[test]
    fn journal_samples_combine_mode_sensors_and_energy() {
        let now = Instant::now();
        let logger = Recorder::start(
            &LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            1,
        );
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            LidarStatus::new("/dev/xbot-lidar".to_owned(), true),
            &NavigationConfig::default(),
            &MappingConfig::default(),
            now,
            logger.clone(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );
        inner.link.open = true;
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.update_detail(now, detail(None, 0));
        let readings = gauge::Readings {
            voltage_mv: 40_000,
            current_ma: -1_500,
            average_current_ma: -1_500,
            state_of_charge_percent: 80,
            remaining_capacity_mah: 3_000,
            full_charge_capacity_mah: 4_400,
            temperature_c: 25.0,
            flags: 0,
            flags_set: Vec::new(),
        };

        inner.record_journal_sample(now, Some(&readings));
        let later = now + Duration::from_secs(1);
        inner.update_telemetry(later, telemetry(3, AUTHORITY_MISSION, 0));
        inner.record_journal_sample(later, Some(&readings));

        let page = logger.tail(0, 100, true);
        let samples: Vec<serde_json::Value> = page
            .lines
            .iter()
            .filter(|line| line.kind == "sample")
            .map(|line| serde_json::from_str(&line.json).expect("sample json"))
            .collect();
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0]["mode"], "balance");
        assert_eq!(samples[0]["dt_ms"], 0);
        assert_eq!(samples[0]["energy_wh"], 0.0);
        assert_eq!(samples[0]["charge_mah"], 0.0);
        assert_eq!(samples[0]["state"], "BALANCE");
        assert_eq!(samples[0]["armed"], true);
        assert_eq!(samples[0]["navigation"], false);
        assert_eq!(samples[0]["gauge_voltage_mv"], 40_000);
        assert_eq!(samples[0]["gauge_current_ma"], -1_500);
        assert_eq!(samples[0]["gauge_soc_percent"], 80);
        assert_eq!(samples[0]["power_w"], 60.0);

        assert_eq!(samples[1]["mode"], "balance");
        assert_eq!(samples[1]["dt_ms"], 1_000);
        assert!((samples[1]["energy_wh"].as_f64().unwrap() - 60.0 / 3_600.0).abs() < 1e-6);
        assert!((samples[1]["charge_mah"].as_f64().unwrap() - 1_500.0 / 3_600.0).abs() < 1e-6);
        assert_eq!(samples[1]["heading_deg"], 0.0);
        assert_eq!(samples[1]["board_temp_c"], 30.0);
        assert_eq!(samples[1]["mainboard_status"], serde_json::Value::Null);
    }

    #[test]
    fn the_snapshot_publishes_odometry_even_before_it_is_calibrated() {
        let now = Instant::now();
        let lidar = LidarStatus::new("/dev/xbot-lidar".to_owned(), true);
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            lidar,
            &NavigationConfig::default(),
            &MappingConfig::default(),
            now,
            Recorder::disabled(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );

        // Force the uncalibrated branch regardless of the compiled robot.toml
        // geometry, so the snapshot contract is tested without bench numbers.
        inner.odometry = OdomStatus::with_geometry(None);
        inner.update_detail(now, detail(None, 0));
        let snapshot = inner.snapshot(now, "test");

        assert!(!snapshot.odometry.calibrated);
        assert_eq!(snapshot.odometry.steps, 0);
        assert_eq!(snapshot.odometry.x_m, 0.0);
        assert_eq!(snapshot.odometry.stamp_ms, None);
    }

    #[test]
    fn arm_is_refused_unless_telemetry_is_fresh() {
        let now = Instant::now();
        let lidar = LidarStatus::new("/dev/xbot-lidar".to_owned(), true);
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            lidar,
            &NavigationConfig::default(),
            &MappingConfig::default(),
            now,
            Recorder::disabled(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );
        inner.link.open = true;
        assert_eq!(inner.arm(now), Err(ControlError::TelemetryStale));
    }

    #[test]
    fn a_delayed_first_tick_is_accepted_then_a_tick_gap_degrades_without_releasing() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert_eq!(inner.arm(now), Ok(()));
        let (_, _, arm, disarm) = inner.next_frame(now);
        assert!(arm);
        assert!(!disarm);

        // `/api/arm` response latency and page start-up can exceed one normal
        // window before the first tick; the Pico ack window holds the startup
        // lease so a slow response is not mistaken for a dead heartbeat.
        let delayed = now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS.round() as u64 + 50);
        inner.update_telemetry(delayed, telemetry(2, AUTHORITY_CONSOLE, 0));
        let (_, _, arm, _) = inner.next_frame(delayed);
        assert!(arm, "startup grace must still emit the arm heartbeat");
        inner.tick(delayed, 0.25, 0.0, false).unwrap();
        assert_eq!(inner.control.ticks, 1);
        assert_eq!(
            inner.control.tick_gap_max_ms, 0,
            "ARM response latency is not a gap between accepted ticks"
        );
        inner.update_telemetry(delayed, telemetry(3, AUTHORITY_MISSION, 0));

        // Ramp up the held command at the normal cadence.
        let mut now = delayed;
        for _ in 0..60 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.25, 0.0, false).unwrap();
            inner.next_frame(now);
        }
        let healthy = inner.next_frame(now).0;
        assert!((healthy - 0.20).abs() < 0.02, "healthy {healthy}");

        // A stall past the command timeout enters degraded mode instead of
        // releasing: arm authority stays, the command is held at the configured
        // reduced speed fraction, and the snapshot names the cause.
        let late = now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS as u64 + 1);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, _, arm, disarm) = inner.next_frame(late);
        assert!(arm && !disarm);
        assert!(inner.control.arm_requested);
        assert!(inner.control.link_degraded);
        assert!(throttle > 0.0 && throttle < healthy, "degraded {throttle}");
        let snapshot = inner.snapshot(late, "test");
        assert!(snapshot.control.link_degraded);
        assert_eq!(
            snapshot.control.link_degraded_cause.as_deref(),
            Some("browser-to-Pi tick stalled")
        );
        assert!(
            (snapshot.control.degraded_speed_fraction - MISSION_DEGRADED_SPEED_FRACTION).abs()
                < 1e-6
        );

        // Even a long stall past the old window plus recovery deadline keeps
        // the authority and a reduced command alive.
        let mut stalled = late;
        for _ in 0..100 {
            stalled += Duration::from_millis(50);
            inner.update_telemetry(stalled, telemetry(3, AUTHORITY_MISSION, 0));
            let (_, _, arm, disarm) = inner.next_frame(stalled);
            assert!(arm && !disarm);
            assert!(inner.control.arm_requested);
        }
        let (throttle, _, _, _) = inner.next_frame(stalled);
        let reduced = 0.20 * MISSION_DEGRADED_SPEED_FRACTION;
        assert!(
            (throttle - reduced).abs() < 0.02,
            "reduced {throttle} vs {reduced}"
        );
        assert!(
            stalled.saturating_duration_since(now) > Duration::from_millis(2_100),
            "the test gap must exceed the removed lease + recovery deadline"
        );
        let snapshot = inner.snapshot(stalled, "test");
        assert!(snapshot.control.link_degraded);
        assert!(snapshot.control.link_degraded_ms >= 5_000);

        // The next accepted tick ends degraded mode and ramps speed back
        // without latching the stick or releasing authority.
        let resumed = stalled + Duration::from_millis(50);
        inner.update_telemetry(resumed, telemetry(3, AUTHORITY_MISSION, 0));
        assert_eq!(inner.tick(resumed, 0.25, 0.0, false), Ok(()));
        assert!(inner.control.arm_requested);
        assert!(!inner.control.link_degraded);
        let snapshot = inner.snapshot(resumed, "test");
        assert!(!snapshot.control.link_degraded);
        assert_eq!(snapshot.control.link_degraded_ms, 0);
        assert!(snapshot.control.link_degraded_cause.is_none());
        let mut recovered = resumed;
        for _ in 0..60 {
            recovered += Duration::from_millis(50);
            inner.update_telemetry(recovered, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(recovered, 0.25, 0.0, false).unwrap();
            inner.next_frame(recovered);
        }
        let (throttle, _, arm, _) = inner.next_frame(recovered);
        assert!(arm);
        assert!((throttle - 0.20).abs() < 0.02, "restored {throttle}");
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains("web link degraded"), "{text}");
        assert!(text.contains("no tick for 601 ms"), "{text}");
        assert!(text.contains("holding last command at 25% speed"), "{text}");
        assert!(
            text.contains("web link restored: ticks resumed after"),
            "{text}"
        );
    }
    #[test]
    fn an_arm_without_a_first_tick_still_expires_at_the_ack_deadline() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        let late = now + Duration::from_millis(MISSION_ARM_ACK_MS + 1);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm, disarm) = inner.next_frame(late);
        assert_eq!((throttle, steer, arm), (0.0, 0.0, false));
        assert!(!disarm, "startup lease expiry must only drop thrust");
        assert!(!inner.control.arm_requested);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains("before the first tick"), "{text}");
        assert!(
            text.contains(&format!("waited {} ms after ARM", MISSION_ARM_ACK_MS + 1)),
            "{text}"
        );
        assert!(!text.contains("no tick for 0 ms"), "{text}");
    }

    #[test]
    fn a_tick_after_a_long_gap_logs_degraded_and_restored() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.2, 0.0, false).unwrap();
        let gap = 2_110u64;
        let late = now + Duration::from_millis(gap);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        assert_eq!(inner.tick(late, 0.2, 0.0, false), Ok(()));
        assert!(inner.control.arm_requested);
        assert!(!inner.control.link_degraded);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(
            text.contains(&format!("web link degraded: no tick for {gap} ms")),
            "{text}"
        );
        assert!(
            text.contains(&format!(
                "web link restored: ticks resumed after {gap} ms gap"
            )),
            "{text}"
        );
    }
    #[test]
    fn a_centered_tick_after_degraded_mode_does_not_latch_at_zero() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.2, false).unwrap();
            inner.next_frame(now);
        }
        assert!(inner.next_frame(now).0 > 0.3);

        let gap = 645u64;
        let late = now + Duration::from_millis(gap);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm, disarm) = inner.next_frame(late);
        assert!(arm && !disarm);
        assert!(throttle > 0.0 && steer > 0.0);
        assert!(inner.control.arm_requested);
        assert!(inner.control.link_degraded);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(
            text.contains(&format!("web link degraded: no tick for {gap} ms")),
            "{text}"
        );
        assert!(text.contains("waiting for reconnect"), "{text}");

        // A centred tick restores the lease directly: no neutral latch waits
        // for a separate release, and a fresh command drives immediately.
        assert_eq!(inner.tick(late, 0.0, 0.0, false), Ok(()));
        assert!(inner.control.arm_requested);
        assert!(!inner.control.link_degraded);
        assert_eq!(inner.control.command_throttle, 0.0);
        assert_eq!(inner.control.command_steer, 0.0);
        let centred = late + Duration::from_millis(50);
        inner.update_telemetry(centred, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(centred, 0.0, 0.0, false).unwrap();
        assert!(inner.next_frame(centred).0 < throttle);
        let resumed = centred + Duration::from_millis(50);
        inner.update_telemetry(resumed, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(resumed, 0.2, 0.0, false).unwrap();
        let mut frame = 0.0;
        let mut tick_at = resumed;
        for _ in 0..20 {
            tick_at += Duration::from_millis(50);
            inner.update_telemetry(tick_at, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(tick_at, 0.2, 0.0, false).unwrap();
            frame = inner.next_frame(tick_at).0;
        }
        assert!(frame > 0.05, "drive resumed after centred tick: {frame}");
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(!text.contains("stick not centred"), "{text}");
        assert!(!text.contains("stick centred"), "{text}");
    }
    #[test]
    fn a_link_gap_past_the_old_grace_keeps_the_arm_until_an_explicit_stop() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.4, 0.0, false).unwrap();
        }
        let late = now + Duration::from_millis(3_000);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, _, arm, disarm) = inner.next_frame(late);
        assert!(arm && !disarm);
        assert!(throttle > 0.0);
        assert!(inner.control.arm_requested);
        assert!(inner.control.link_degraded);

        inner.stop(late);
        // STOP keeps the arm heartbeat at zero without asking for DISARM, so
        // the Pico stays in BALANCE while every command stays latched.
        assert!(inner.control.arm_requested);
        assert!(inner.stop_latched);
        assert!(!inner.control.link_degraded);
        let (throttle, steer, arm, disarm) = inner.next_frame(late);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm && !disarm);
    }
    #[test]
    fn stop_latches_until_a_new_arm_click() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.tick(now, 0.5, -0.5, false).unwrap();
        inner.stop(now);
        assert!(inner.stop_latched);
        assert!(inner.control.arm_requested);
        assert_eq!(inner.tick(now, 0.0, 0.0, false), Err(ControlError::Stopped));
        let (throttle, steer, arm, disarm) = inner.next_frame(now);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm && !disarm);
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        assert_eq!(inner.arm(now), Ok(()));
        assert!(!inner.stop_latched);
        inner.tick(now, 0.5, -0.5, false).unwrap();
    }

    #[test]
    fn a_tick_gap_holds_the_last_command_at_reduced_speed_and_keeps_the_heartbeat() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, -0.5, false).unwrap();
            inner.next_frame(now);
        }
        let (throttle, steer, arm, _) = inner.next_frame(now);
        assert!(arm);
        assert!((throttle - 0.45).abs() < 1e-4);
        assert!((steer + 0.45).abs() < 1e-4);

        let mut late = now + Duration::from_millis(COMMAND_TIMEOUT_MS as u64 + 1);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm, _) = inner.next_frame(late);
        assert!(arm);
        assert!(throttle > 0.0 && steer < 0.0);
        assert!(throttle < 0.45 && steer > -0.45);
        for _ in 0..40 {
            late += Duration::from_millis(50);
            inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
            inner.next_frame(late);
        }
        let (throttle, steer, arm, _) = inner.next_frame(late);
        assert!(arm);
        let reduced = 0.45 * MISSION_DEGRADED_SPEED_FRACTION;
        assert!((throttle - reduced).abs() < 0.02, "{throttle}");
        assert!((steer + reduced).abs() < 0.02, "{steer}");
    }
    #[test]
    fn explicit_disarm_is_a_burst_that_stops_once_the_pico_is_idle() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        let balancing = now + Duration::from_millis(40);
        inner.update_telemetry(balancing, telemetry(3, AUTHORITY_MISSION, 0));
        inner.disarm(balancing);

        // The stop must survive a lost frame, so it repeats.
        let mut pulses = 0;
        for _ in 0..DISARM_BURST_FRAMES {
            let (throttle, steer, arm, disarm) = inner.next_frame(balancing);
            assert_eq!((throttle, steer, arm), (0.0, 0.0, false));
            assert!(disarm);
            pulses += 1;
        }
        assert_eq!(pulses, DISARM_BURST_FRAMES);
        // Then it idles the line instead of asserting the flag on every frame.
        assert!(!inner.next_frame(balancing).3);

        // A silent Pico is retried once per second.
        let mut repeated = false;
        for _ in 0..=DISARM_RETRY_FRAMES {
            repeated |= inner.next_frame(balancing).3;
        }
        assert!(repeated, "an unconfirmed stop must be retried");

        // The Pico's own telemetry ends the retries.
        let idle = now + Duration::from_millis(2_000);
        inner.update_telemetry(idle, telemetry(2, AUTHORITY_CONSOLE, 0));
        assert!(!inner.next_frame(idle).3);
        assert!(!inner.control.disarm_pending);
        assert!(!inner.next_frame(idle).3);
    }

    #[test]
    fn navigation_owns_the_setpoints_only_after_a_goal_is_engaged() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));

        // No goal yet: the task has nothing to serve.
        assert_eq!(
            inner.tick_navigation(now, 0.2, 0.0),
            Err(ControlError::NavigationIdle)
        );

        // A nav heartbeat without a goal keeps the lease but not the stick.
        inner.tick(now, 0.0, 0.0, true).unwrap();
        inner.tick(now, 0.4, 0.0, false).unwrap();

        inner.engage_navigation(now, Point::new(1.0, -0.5)).unwrap();
        // The page authorizes navigation with its heartbeat; the axes are the
        // task's to write.
        inner.tick(now, 0.7, 0.7, true).unwrap();
        inner.tick_navigation(now, 0.2, -0.1).unwrap();
        let (throttle, steer, arm, _) = inner.next_frame(now);
        assert!(arm);
        assert!((throttle - 0.2).abs() < 1e-6);
        assert!((steer + 0.1).abs() < 1e-6);

        let snapshot = inner.snapshot(now, "test");
        assert!(snapshot.navigation.enabled);
        assert!(snapshot.navigation.engaged);
        assert_eq!(snapshot.navigation.goal_x_m, Some(1.0));
        assert_eq!(snapshot.navigation.goal_y_m, Some(-0.5));

        // A manual stick must not fight the task while it owns the wheels.
        assert_eq!(
            inner.tick(now, 0.5, 0.5, false),
            Err(ControlError::NavigationActive)
        );
        inner.disengage_navigation(now);
        assert!(!inner.snapshot(now, "test").navigation.engaged);
        let mut now = now;
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.5, false).unwrap();
        }
        let (throttle, _, _, _) = inner.next_frame(now);
        assert!((throttle - 0.45).abs() < 1e-4);
    }

    #[test]
    fn a_stop_or_a_lost_arm_releases_navigation_and_a_tick_gap_does_not() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.engage_navigation(now, Point::new(1.0, 1.0)).unwrap();
        inner.tick(now, 0.0, 0.0, true).unwrap();

        inner.stop(now);
        assert_eq!(inner.navigation_goal(), None);
        // The goal went with the stop, so the task has nothing left to serve.
        assert_eq!(
            inner.tick_navigation(now, 0.2, 0.0),
            Err(ControlError::NavigationIdle)
        );

        // A browser tick gap keeps both authority and the navigation goal:
        // the autonomous task continues steering with fresh follower setpoints
        // until the page returns or an explicit stop or Pico release ends the
        // session.
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.engage_navigation(now, Point::new(1.0, 1.0)).unwrap();
        inner.tick(now, 0.0, 0.0, true).unwrap();
        let late = now + Duration::from_millis(3_000);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm, disarm) = inner.next_frame(late);
        assert!(arm && !disarm);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(inner.control.arm_requested);
        assert!(inner.control.link_degraded);
        assert_eq!(inner.navigation_goal(), Some(Point::new(1.0, 1.0)));
        assert_eq!(inner.tick_navigation(late, 0.2, -0.1), Ok(()));
        let (throttle, steer, arm, _) = inner.next_frame(late);
        assert!(arm);
        assert!((throttle - 0.2).abs() < 1e-5, "{throttle}");
        assert!((steer + 0.1).abs() < 1e-5, "{steer}");

        // Pico authority loss drops the degraded hold and the goal at once.
        let dropped = late + Duration::from_millis(50);
        inner.update_telemetry(dropped, telemetry(2, 0, 0));
        assert!(!inner.control.arm_requested);
        assert!(!inner.control.link_degraded);
        assert_eq!(inner.navigation_goal(), None);
    }
    #[test]
    fn routes_validate_and_each_post_bumps_the_revision() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));

        assert_eq!(
            inner.engage_navigation_route(now, Vec::new()),
            Err(ControlError::NavigationGoal)
        );
        assert_eq!(
            inner.engage_navigation_route(now, vec![Point::new(f64::NAN, 0.0)]),
            Err(ControlError::NavigationGoal)
        );
        assert_eq!(
            inner.engage_navigation_route(
                now,
                vec![Point::new(0.0, 0.0); MAX_NAV_ROUTE_WAYPOINTS + 1]
            ),
            Err(ControlError::NavigationGoal)
        );
        assert_eq!(inner.navigation_route(), None);
        assert_eq!(inner.navigation_goal(), None);

        let route = vec![Point::new(0.5, 0.0), Point::new(1.0, 0.5)];
        inner.engage_navigation_route(now, route.clone()).unwrap();
        let (first_revision, engaged) = inner.navigation_route().unwrap();
        assert_eq!(engaged, route);
        assert_eq!(inner.navigation_goal(), Some(Point::new(1.0, 0.5)));
        let snapshot = inner.snapshot(now, "test");
        assert_eq!(
            snapshot.navigation.route_points,
            vec![[0.5, 0.0], [1.0, 0.5]]
        );
        assert_eq!(snapshot.navigation.waypoint_index, 0);
        assert_eq!(snapshot.navigation.goal_x_m, Some(1.0));
        assert_eq!(snapshot.navigation.goal_y_m, Some(0.5));

        // Re-posting the identical route still restarts it, so the revision
        // must change even when the waypoints do not.
        inner.engage_navigation_route(now, route.clone()).unwrap();
        let (second_revision, engaged) = inner.navigation_route().unwrap();
        assert_eq!(engaged, route);
        assert!(second_revision > first_revision);

        inner.navigation = NavigationReport {
            goal: Some(route[1]),
            waypoint_index: 1,
            ..Default::default()
        };
        let snapshot = inner.snapshot(now, "test");
        assert_eq!(snapshot.navigation.waypoint_index, 1);
        assert_eq!(snapshot.navigation.goal_x_m, Some(1.0));

        inner.stop(now);
        assert_eq!(inner.navigation_route(), None);
        assert_eq!(inner.navigation_goal(), None);
        let snapshot = inner.snapshot(now, "test");
        assert!(snapshot.navigation.route_points.is_empty());
        assert_eq!(snapshot.navigation.goal_x_m, None);
    }

    #[test]
    fn navigation_is_refused_when_the_section_is_disabled() {
        let now = Instant::now();
        let lidar = LidarStatus::new("/dev/xbot-lidar".to_owned(), true);
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            lidar,
            &NavigationConfig::default(),
            &MappingConfig::default(),
            now,
            Recorder::disabled(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );
        inner.link.open = true;
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));

        assert_eq!(
            inner.engage_navigation(now, Point::new(0.5, 0.5)),
            Err(ControlError::NavigationOff)
        );
    }

    #[test]
    fn an_arm_click_cancels_a_pending_disarm() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.disarm(now);
        assert!(inner.control.disarm_pending);
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner.arm(now).unwrap();
        assert!(!inner.control.disarm_pending);
        assert!(!inner.next_frame(now).3);
    }

    #[test]
    fn an_operator_disarm_does_not_also_report_a_pico_release() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(2, AUTHORITY_MISSION, 0));
        inner.disarm(now);
        inner.update_telemetry(now, telemetry(2, 0, 0));
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains("DISARM by web operator"), "{text}");
        // The release follows from the operator's stop, so repeating it as a
        // warning would hide the reason the banner should show.
        assert!(!text.contains("released mission authority"), "{text}");
    }

    #[test]
    fn a_pico_release_while_the_mission_is_armed_names_the_state() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(2, AUTHORITY_MISSION, 0));
        inner.update_telemetry(now, telemetry(2, 0, 0));
        assert!(!inner.control.arm_requested);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(
            text.contains("Pico released mission authority while armed: state IDLE"),
            "{text}"
        );
    }

    #[test]
    fn a_new_pico_fault_is_announced_once() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        let mut detail = detail(Some("tilt_cutoff"), 0);
        inner.update_detail(now, detail);
        inner.update_detail(now, detail);
        let faults = inner
            .events
            .iter()
            .filter(|event| event.text == "Pico fault: tilt_cutoff")
            .count();
        assert_eq!(faults, 1);

        // A different fault is a new event; the same one is not.
        detail.last_fault = Some("watchdog_bite");
        inner.update_detail(now, detail);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains("Pico fault: watchdog_bite"), "{text}");
    }

    fn fault_events(inner: &Inner) -> Vec<String> {
        inner
            .events
            .iter()
            .filter(|event| event.text.starts_with("Pico fault counters"))
            .map(|event| event.text.clone())
            .collect()
    }

    fn drive_counters(inner: &mut Inner, now: Instant, second: u64, crc: u32) {
        let at = now + Duration::from_secs(second);
        inner.update_detail(at, detail(None, crc));
        let mut frame = telemetry(2, AUTHORITY_CONSOLE, 0);
        frame.faults = crc;
        inner.update_telemetry(at, frame);
    }

    #[test]
    fn a_steady_fault_background_is_not_logged() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        // Five minutes of the same line noise: five CRC rejects per second,
        // above the absolute jump threshold but perfectly steady. Nothing
        // changed, so nothing is logged.
        for second in 0..300u64 {
            drive_counters(&mut inner, now, second, (second as u32 + 1) * 5);
        }
        assert!(
            fault_events(&inner).is_empty(),
            "{:?}",
            fault_events(&inner)
        );
    }

    #[test]
    fn a_fault_rate_jump_is_summarised() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        drive_counters(&mut inner, now, 0, 0);
        drive_counters(&mut inner, now, 60, 20);
        drive_counters(&mut inner, now, 120, 40);
        assert!(
            fault_events(&inner).is_empty(),
            "{:?}",
            fault_events(&inner)
        );

        // The decoder wedges: every feedback frame is rejected.
        drive_counters(&mut inner, now, 180, 3040);
        let events = fault_events(&inner);
        assert_eq!(events.len(), 1, "{events:?}");
        assert!(events[0].contains("+3000"), "{}", events[0]);
        assert!(events[0].contains("crc_failure +3000"), "{}", events[0]);
    }

    #[test]
    fn a_guard_that_starts_and_stops_is_named() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        drive_counters(&mut inner, now, 0, 0);
        drive_counters(&mut inner, now, 60, 0);
        drive_counters(&mut inner, now, 120, 0);
        assert!(
            fault_events(&inner).is_empty(),
            "{:?}",
            fault_events(&inner)
        );

        // Silent so far, now ticking: that is a change.
        drive_counters(&mut inner, now, 180, 10);
        let events = fault_events(&inner);
        assert_eq!(events.len(), 1, "{events:?}");
        assert!(events[0].contains("crc_failure +10"), "{}", events[0]);
        assert_eq!(
            inner
                .events
                .iter()
                .find(|event| event.text.contains("Pico fault counters"))
                .map(|event| event.level),
            Some("warn")
        );

        // Ticking so far, now quiet: also a change, but not a warning.
        drive_counters(&mut inner, now, 240, 10);
        let events = fault_events(&inner);
        assert_eq!(events.len(), 2, "{events:?}");
        assert!(events[1].contains("stopped: crc_failure"), "{}", events[1]);
        assert_eq!(
            inner
                .events
                .iter()
                .find(|event| event.text.contains("Pico fault counters stopped"))
                .map(|event| event.level),
            Some("info")
        );
    }

    #[test]
    fn a_counter_drop_is_a_pico_restart_not_a_huge_delta() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        drive_counters(&mut inner, now, 0, 360);
        drive_counters(&mut inner, now, 60, 380);
        assert!(
            fault_events(&inner).is_empty(),
            "{:?}",
            fault_events(&inner)
        );

        // The Pico rebooted; counters are RAM and start over. The stale window
        // must be dropped instead of being reported against the new total.
        drive_counters(&mut inner, now, 70, 2);
        assert!(inner.previous_window_deltas.is_none());
        assert!(inner
            .events
            .iter()
            .any(|event| event.text == "Pico restarted: fault counters reset 380 -> 2"));

        // New session, same steady noise: nothing to report.
        drive_counters(&mut inner, now, 130, 4);
        drive_counters(&mut inner, now, 190, 6);
        assert!(
            fault_events(&inner).is_empty(),
            "{:?}",
            fault_events(&inner)
        );
    }

    #[test]
    fn a_long_tick_gap_is_logged_with_its_duration() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.1, 0.0, false).unwrap();
        let gap = 2_500u64;
        let late = now + Duration::from_millis(gap);
        // Keep telemetry fresh: the Pico link stays alive over UART while the
        // browser tick channel is what stalled.
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, _, arm, disarm) = inner.next_frame(late);
        assert!(arm && !disarm);
        assert!(throttle > 0.0);
        assert!(inner.control.arm_requested);
        assert!(inner.control.link_degraded);
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains(&format!("no tick for {gap} ms")), "{text}");
        assert!(text.contains("holding last command at 25% speed"), "{text}");
    }
    #[test]
    fn ticks_and_the_widest_gap_are_counted_per_arm() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.tick(now, 0.1, 0.0, false).unwrap();
        inner
            .tick(now + Duration::from_millis(50), 0.1, 0.0, false)
            .unwrap();
        inner
            .tick(now + Duration::from_millis(250), 0.1, 0.0, false)
            .unwrap();
        assert_eq!(inner.control.ticks, 3);
        assert_eq!(inner.control.tick_gap_max_ms, 200);

        // A new arm is a new session: the previous gap says nothing about it.
        inner.disarm(now);
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner.arm(now).unwrap();
        assert_eq!(inner.control.ticks, 0);
        assert_eq!(inner.control.tick_gap_max_ms, 0);
    }

    #[test]
    fn a_host_stall_release_is_classified_and_counted() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        let (_, _, arm, disarm) = inner.next_frame(now);
        assert!(arm && !disarm);

        // The host stalls for 800 ms: no outgoing frame and no telemetry
        // decode happens during the gap, so the next frame must release.
        let stalled = now + Duration::from_millis(800);
        let (_, _, arm, disarm) = inner.next_frame(stalled);
        assert!(!arm && !disarm, "stale telemetry releases the arm");
        assert!(!inner.control.arm_requested);

        let snapshot = inner.snapshot(stalled, "test");
        assert_eq!(snapshot.diagnostics.runtime.host_stalls, 1);
        assert_eq!(snapshot.diagnostics.runtime.control_tick_gap_max_ms, 800);
        assert_eq!(snapshot.diagnostics.runtime.control_tick_gap_last_ms, 800);
        let release = snapshot.diagnostics.arm_release.expect("arm release");
        assert_eq!(release.cause, "host_stall");
        assert_eq!(release.telemetry_gap_ms, 800);
        assert_eq!(release.control_tick_gap_ms, 800);
        assert_eq!(release.reason, "telemetry stale: mission arm released");
        let text = inner
            .events
            .iter()
            .map(|event| event.text.as_str())
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(text.contains("cause: host_stall"), "{text}");
        assert!(text.contains("control tick gap 800 ms"), "{text}");
    }

    #[test]
    fn a_link_or_pico_loss_is_not_misclassified_as_a_host_stall() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        let mut last = (0.0, 0.0, true, false);
        for step in 1..=30u64 {
            last = inner.next_frame(now + Duration::from_millis(step * 20));
        }
        assert!(!last.2, "telemetry stale after 500 ms releases");
        assert!(!inner.control.arm_requested);
        let snapshot = inner.snapshot(now + Duration::from_millis(600), "test");
        assert_eq!(snapshot.diagnostics.runtime.host_stalls, 0);
        assert_eq!(snapshot.diagnostics.runtime.control_tick_gap_max_ms, 20);
        let release = snapshot.diagnostics.arm_release.expect("arm release");
        assert_eq!(release.cause, "link_pico");
        assert_eq!(release.telemetry_gap_ms, 520);
        assert_eq!(release.control_tick_gap_ms, 20);
    }

    #[test]
    fn runtime_counters_expose_relocalize_timing() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.navigation = NavigationReport {
            relocalize_attempts: 2,
            relocalize_last_ms: Some(1300),
            relocalize_max_ms: 1400,
            ..NavigationReport::default()
        };
        let snapshot = inner.snapshot(now, "test");
        assert_eq!(snapshot.navigation.relocalize_last_ms, Some(1300));
        assert_eq!(snapshot.navigation.relocalize_max_ms, 1400);
        assert_eq!(snapshot.diagnostics.runtime.relocalize_attempts, 2);
        assert_eq!(snapshot.diagnostics.runtime.relocalize_last_ms, Some(1300));
        assert_eq!(snapshot.diagnostics.runtime.relocalize_max_ms, 1400);
    }

    #[test]
    fn a_refused_arm_stops_after_the_ack_window() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        let late = now + Duration::from_millis(MISSION_ARM_ACK_MS + 1);
        inner.update_telemetry(late, telemetry(2, AUTHORITY_CONSOLE, 5));
        let (_, _, arm, _) = inner.next_frame(late);
        assert!(!arm);
        assert!(!inner.control.arm_requested);
    }

    #[test]
    fn a_pico_disarm_clears_the_web_request() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.update_telemetry(
            now + Duration::from_millis(100),
            telemetry(2, AUTHORITY_CONSOLE, 0),
        );
        assert!(!inner.control.arm_requested);
    }

    #[test]
    fn a_decoded_frame_clears_a_stale_rejection() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.link.last_error =
            Some("DETAIL frame rejected: reflash the Pico with this build".to_owned());
        inner.frame_received(now + Duration::from_millis(10));
        assert!(inner.link.last_error.is_none());
        assert_eq!(inner.link.frames, 1);
    }

    #[test]
    fn imu_calibration_age_grows_between_frames() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert!(inner
            .snapshot(now, "XBOT")
            .imu_calibration_frame_age_ms
            .is_none());
        inner.update_imu_calibration(
            now,
            Some(ImuCalibration {
                sys: 1,
                gyro: 3,
                accel: 3,
                mag: 0,
                profile_saved: true,
                profile_restored: false,
                age_ms: 250,
            }),
        );
        let snapshot = inner.snapshot(now + Duration::from_millis(500), "XBOT");
        let calibration = snapshot.imu_calibration.expect("calibration status");
        assert!(calibration.ready);
        assert!(calibration.profile_saved);
        assert_eq!(calibration.age_ms, 750);
        assert_eq!(snapshot.imu_calibration_frame_age_ms, Some(500));

        // An explicit "no CALIB_STAT read yet" clears the levels but not the
        // arrival age: the frame arrived, the sensor just has nothing to say.
        inner.update_imu_calibration(now + Duration::from_millis(600), None);
        let snapshot = inner.snapshot(now + Duration::from_millis(700), "XBOT");
        assert!(snapshot.imu_calibration.is_none());
        assert_eq!(snapshot.imu_calibration_frame_age_ms, Some(100));
    }

    #[test]
    fn imu_calibration_ready_ignores_sys_and_mag() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.update_imu_calibration(
            now,
            Some(ImuCalibration {
                sys: 0,
                gyro: 3,
                accel: 3,
                mag: 0,
                profile_saved: false,
                profile_restored: false,
                age_ms: 0,
            }),
        );
        assert!(inner.snapshot(now, "XBOT").imu_calibration.unwrap().ready);

        // A restored flash profile satisfies the accelerometer requirement
        // even while the live CALIB_STAT accelerometer level is below 3.
        for accel in [0, 1, 2] {
            inner.update_imu_calibration(
                now,
                Some(ImuCalibration {
                    sys: 0,
                    gyro: 3,
                    accel,
                    mag: 0,
                    profile_saved: true,
                    profile_restored: true,
                    age_ms: 0,
                }),
            );
            let restored = inner.snapshot(now, "XBOT").imu_calibration.unwrap();
            assert!(restored.ready);
            assert!(restored.profile_saved);
            assert!(restored.profile_restored);
        }

        inner.update_imu_calibration(
            now,
            Some(ImuCalibration {
                sys: 3,
                gyro: 3,
                accel: 2,
                mag: 3,
                profile_saved: false,
                profile_restored: false,
                age_ms: 0,
            }),
        );
        let calibration = inner.snapshot(now, "XBOT").imu_calibration.unwrap();
        assert!(!calibration.ready);
    }

    #[test]
    fn snapshot_reports_the_documented_fields() {
        let now = Instant::now();
        let inner = inner_at(now);
        let snapshot = inner.snapshot(now, "XBOT");
        assert_eq!(snapshot.server.name, "XBOT");
        assert_eq!(snapshot.telemetry.unwrap().state_name, "IDLE");
        assert!(!snapshot.control.armed);
        assert_eq!(snapshot.tuning.gains, compiled_gains());
        assert_eq!(snapshot.tuning.arm_tilt_limit_deg, ARM_TILT_LIMIT_DEG);
        assert_eq!(snapshot.tuning.speed_limit, BALANCE_SPEED_LIMIT);
        assert_eq!(snapshot.tuning.steering_gain, STEERING_GAIN);
        assert_eq!(snapshot.tuning.wheel_speed_limit_rpm, WHEEL_SPEED_LIMIT_RPM);
        assert_eq!(snapshot.tuning.pitch_trim_deg, PITCH_TRIM_DEG);
        assert_eq!(snapshot.tuning.tof_gate_enabled, TOF_ENABLED);
    }

    #[test]
    fn snapshot_carries_live_diagnostics_and_arm_refusal_events() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.update_motion(now, motion_frame());
        let snapshot = inner.snapshot(now + Duration::from_millis(25), "XBOT");
        assert_eq!(snapshot.diagnostics.status, "live");
        assert_eq!(snapshot.diagnostics.sample_age_ms, Some(25));
        assert_eq!(snapshot.diagnostics.counters.samples, 1);
        assert_eq!(snapshot.diagnostics.sample_rate_hz, 0.0);

        inner.record_event(
            now + Duration::from_millis(30),
            "warn",
            "ARM refused: tilt limit exceeded",
        );
        let snapshot = inner.snapshot(now + Duration::from_millis(40), "XBOT");
        let refusal = snapshot.diagnostics.arm_refusal.expect("last refusal");
        assert_eq!(
            refusal.catalog_id.as_deref(),
            Some("refusal.arm.tilt_limit")
        );
        assert_eq!(refusal.age_ms, 10);
        assert!(snapshot
            .diagnostics
            .active
            .iter()
            .any(|finding| finding.rule == crate::diagnostics::RULE_ARM_REFUSAL));
    }

    #[test]
    fn bench_motor_requires_idle_and_expires_into_an_off_burst() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert_eq!(
            inner.request_bench_motor(now, 0.2, 0.0),
            Err(ControlError::BenchNotIdle)
        );
        inner.update_telemetry(now, telemetry(2, 0, 0));
        inner.request_bench_motor(now, 0.2, -0.1).unwrap();
        let snapshot = inner.snapshot(now + Duration::from_millis(10), "XBOT");
        let bench = snapshot.bench.expect("bench status");
        assert!(bench.motor_active);
        assert_eq!(bench.motor_throttle, 0.2);
        assert_eq!(bench.motor_steer, -0.1);
        assert_eq!(bench.speed_limit, BENCH_SPEED_LIMIT);
        assert_eq!(bench.hold_ms, BENCH_HOLD_MS);
        assert_eq!(bench.settle_ms, BENCH_SETTLE_MS);
        assert_eq!(
            inner.take_bench_motor_command(now),
            Some(BenchMotorCommand::Apply {
                throttle: 0.2,
                steer: -0.1
            })
        );

        let expired = now + Duration::from_millis(BENCH_HOLD_MS + 1);
        for _ in 0..BENCH_COMMAND_REPEAT {
            assert_eq!(
                inner.take_bench_motor_command(expired),
                Some(BenchMotorCommand::Off)
            );
        }
        assert_eq!(inner.take_bench_motor_command(expired), None);
        assert!(!inner.snapshot(expired, "XBOT").bench.unwrap().motor_active);

        // STOP clears a held demand and still queues the bounded OFF burst.
        inner.update_telemetry(expired, telemetry(2, 0, 0));
        inner
            .request_bench_motor(expired, 0.3, 0.0)
            .expect("fresh IDLE telemetry");
        inner.stop(expired);
        assert_eq!(
            inner.take_bench_motor_command(expired),
            Some(BenchMotorCommand::Off)
        );
    }

    #[test]
    fn bench_motor_clears_when_state_leaves_idle() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.update_telemetry(now, telemetry(2, 0, 0));
        inner.request_bench_motor(now, 0.5, 0.0).unwrap();
        inner.update_telemetry(now, telemetry(3, 0, 0));
        assert!(!inner.snapshot(now, "XBOT").bench.unwrap().motor_active);
        assert_eq!(
            inner.take_bench_motor_command(now),
            Some(BenchMotorCommand::Off)
        );
    }

    #[test]
    fn forward_clearance_ignores_side_returns_and_zeros() {
        let mut scan = Scan {
            ranges_mm: vec![1200, 800, 100, 0, 0, 0, 0, 0, 0, 0, 200, 500],
            intensities: vec![0; 12],
            stamp_ms: 7,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: 6,
        };
        assert_eq!(front_clearance_mm(&scan), Some(500));
        scan.ranges_mm.fill(0);
        assert_eq!(front_clearance_mm(&scan), None);
    }

    fn motion_frame() -> Motion {
        let mut payload = [0u8; crate::protocol::MOTION_PAYLOAD_LEN];
        payload[0] = crate::protocol::MOTION_IMU_PRESENT
            | crate::protocol::MOTION_IMU_FRESH
            | crate::protocol::MOTION_HOLD_ACTIVE;
        payload[1] = State::Balance.tag();
        payload[3] = crate::protocol::PROFILE_SPEED_CASCADE;
        payload[4..6].copy_from_slice(&125i16.to_le_bytes());
        payload[24..26].copy_from_slice(&crate::protocol::MOTION_TOF_NONE.to_le_bytes());
        crate::protocol::decode_motion(&payload).unwrap()
    }

    #[tokio::test]
    async fn the_motion_recorder_records_frames_events_and_lidar_refs() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "state-motion-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            motion_recording: MotionRecordingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let now = Instant::now();
        let info = state.start_motion_recording().await.unwrap();
        assert!(info.active);
        state
            .lidar_update(
                now,
                ParserStats::default(),
                ScanStats::default(),
                10,
                Some(Scan {
                    ranges_mm: vec![1200, 800, 100, 0, 0, 0, 0, 0, 0, 0, 200, 500],
                    intensities: vec![0; 12],
                    stamp_ms: 42,
                    lidar_timestamp_ms: 0,
                    frames: 1,
                    points: 6,
                }),
                None,
                Vec::new(),
            )
            .await;
        let hold = crate::protocol::decode_hold_status(&[
            0x07, 0x03, 0xD4, 0xFE, 0x2C, 0x01, 0x02, 0x00, 0x00, 0x00,
        ])
        .unwrap();
        state.update_hold_status(now, hold).await;
        state.update_motion(now, motion_frame()).await;
        let snapshot = state.snapshot(now).await;
        let motion = snapshot.motion.expect("motion snapshot");
        assert_eq!(motion.motion.pitch_deg, 1.25);
        assert_eq!(motion.state_name, "BALANCE");
        assert!(!motion.stale);
        let hold = snapshot.hold_status.expect("hold status snapshot");
        assert!(hold.hold.active && hold.hold.frozen && hold.hold.at_bound);
        assert_eq!(hold.hold.rollback_count, 2);
        assert_eq!(hold.state_name, "BALANCE");
        assert!(!hold.stale);
        assert!(snapshot.motion_recording.active);
        assert!(state.stop_motion_recording().await);
        let info = state.motion_recording();
        assert!(!info.active);
        let content = std::fs::read_to_string(info.path.expect("run path")).expect("run file");
        let mut lines = content.lines();
        let meta: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
        assert_eq!(meta["kind"], "meta");
        assert_eq!(meta["profileName"], "speed_cascade");
        assert!(content.contains("motion recording started"), "{content}");
        let motion_line = content
            .lines()
            .find(|line| line.contains("\"kind\":\"motion\""))
            .expect("motion line");
        let motion: serde_json::Value = serde_json::from_str(motion_line).unwrap();
        assert_eq!(motion["pitchDeg"], 1.25);
        assert_eq!(motion["lidar"]["frontClearanceMm"], 500);
        assert_eq!(motion["lidar"]["stampMs"], 42);
        assert_eq!(motion["holdStatus"]["atBound"], true);
        assert_eq!(motion["holdStatus"]["rollbackCount"], 2);
        assert_eq!(motion["holdStatus"]["limitDeg"], 3.0);
        let _ = std::fs::remove_dir_all(&directory);
    }

    async fn wait_for_run_analysis(state: &MissionState, path: &str) -> MotionRunInfo {
        for _ in 0..400 {
            let info = state.motion_recording();
            if info.analysis.run_file.as_deref() == Some(path)
                && (info.analysis.status == "complete" || info.analysis.status == "error")
            {
                return info;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        panic!(
            "analysis did not finish for {path}: {:?}",
            state.motion_recording().analysis
        );
    }

    #[tokio::test]
    async fn auto_activate_records_on_confirmed_arm_and_never_stops_manual_runs() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "state-motion-auto-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let settings_path = directory.join("ui-settings.json");
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            motion_recording: MotionRecordingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        state.ui_settings.open(&settings_path);
        let now = state.started + Duration::from_millis(50);
        state.update_telemetry(now, telemetry(2, 0, 0)).await;
        // Disabled by default: a confirmed ARM does not open a run.
        state
            .update_telemetry(
                now + Duration::from_millis(20),
                telemetry(3, AUTHORITY_MISSION, 0),
            )
            .await;
        assert!(!state.motion_recording().active);
        state
            .update_telemetry(now + Duration::from_millis(40), telemetry(2, 0, 0))
            .await;
        assert!(!state.motion_recording().active);

        state
            .ui_settings
            .set_motion_auto_activate(true)
            .await
            .unwrap();
        assert!(state.snapshot(now).await.motion_auto_activate);
        state.start_motion_recording().await.unwrap();
        assert!(!state.motion_recording().auto);
        state
            .update_telemetry(
                now + Duration::from_millis(60),
                telemetry(3, AUTHORITY_MISSION, 0),
            )
            .await;
        assert!(state.motion_recording().active);
        assert!(!state.motion_recording().auto);
        state
            .update_telemetry(now + Duration::from_millis(80), telemetry(2, 0, 0))
            .await;
        assert!(
            state.motion_recording().active,
            "manual recording must survive arm release"
        );
        assert!(state.stop_motion_recording().await);
        let manual_path = state.motion_recording().path.expect("manual run path");

        state
            .update_telemetry(
                now + Duration::from_millis(100),
                telemetry(3, AUTHORITY_MISSION, 0),
            )
            .await;
        let info = state.motion_recording();
        assert!(info.active);
        assert!(info.auto);
        state
            .update_motion(now + Duration::from_millis(110), motion_frame())
            .await;
        state
            .update_telemetry(now + Duration::from_millis(120), telemetry(2, 0, 0))
            .await;
        let info = state.motion_recording();
        assert!(!info.active);
        let first_path = info.path.expect("first auto run path");
        let first = wait_for_run_analysis(&state, &first_path).await;
        assert_eq!(first.analysis.status, "complete");
        assert_eq!(first.analysis.findings_total, 0);
        assert_eq!(
            first.analysis.previous_file.as_deref(),
            Some(manual_path.as_str())
        );
        assert!(first.analysis.diff.is_some());

        state
            .update_telemetry(
                now + Duration::from_millis(200),
                telemetry(3, AUTHORITY_MISSION, 0),
            )
            .await;
        assert!(state.motion_recording().active);
        assert!(state.motion_recording().auto);
        state
            .update_motion(now + Duration::from_millis(210), motion_frame())
            .await;
        state
            .update_telemetry(now + Duration::from_millis(220), telemetry(2, 0, 0))
            .await;
        let second_path = state.motion_recording().path.expect("second auto run path");
        let second = wait_for_run_analysis(&state, &second_path).await;
        assert_eq!(second.analysis.status, "complete");
        assert_eq!(
            second.analysis.previous_file.as_deref(),
            Some(first_path.as_str())
        );
        assert!(second.analysis.diff.is_some());
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[tokio::test]
    async fn wheel_scan_projection_uses_per_bin_pose_history_and_scan_stamp_prior() {
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let start = state.started;
        let mut first = detail(None, 0);
        first.gyro_z_deg_s = 0.0;
        state
            .update_detail(start + Duration::from_millis(1000), first)
            .await;
        let mut second = detail(None, 0);
        second.pos_l = 10;
        second.pos_r = 10;
        second.gyro_z_deg_s = 90.0;
        state
            .update_detail(start + Duration::from_millis(1100), second)
            .await;
        let mut third = detail(None, 0);
        third.pos_l = 20;
        third.pos_r = 20;
        third.gyro_z_deg_s = 90.0;
        let detail_at = start + Duration::from_millis(1150);
        state.update_detail(detail_at, third).await;

        let mut ranges = vec![0u16; 720];
        ranges[0] = 1000;
        ranges[90] = 1000;
        ranges[180] = 1000;
        ranges[270] = 1000;
        let scan = Scan {
            ranges_mm: ranges.clone(),
            intensities: vec![0; 720],
            stamp_ms: 1100,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: 4,
        };
        let attitude = Some(Attitude {
            pitch_rad: 0.05,
            roll_rad: -0.02,
        });
        let (points, prior) = state.project_wheel_scan(&scan, attitude, Some(1000)).await;
        let expected_prior = state
            .localization_prior_at(1100)
            .await
            .expect("calibrated prior");
        assert_eq!(prior, Some(expected_prior));
        let current = state.localization_prior().await.expect("calibrated");
        assert!(
            (current.x_m - expected_prior.x_m).abs() > 1e-9
                || (current.y_m - expected_prior.y_m).abs() > 1e-9
        );

        // With enough odometry history the projection places every bin at its
        // own timestamp along the recorded trajectory instead of rotating the
        // whole scan by one midpoint rate.
        let odometry = state.inner.read().await.odometry.clone();
        let expected = project_scan_timed(
            &ranges,
            0.1,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            &|seconds_before| {
                let elapsed_ms = if seconds_before > 0.0 {
                    (seconds_before * 1000.0).round() as u64
                } else {
                    0
                };
                odometry
                    .pose_at(1100u64.saturating_sub(elapsed_ms))
                    .unwrap_or(Pose::ZERO)
            },
            &|_| attitude,
        )
        .points;
        assert_eq!(points, expected);

        let midpoint_rate = state.gyro_yaw_rate_at(1050).await.expect("midpoint rate");
        assert!((midpoint_rate - 45.0_f64.to_radians()).abs() < 1e-9);
        let midpoint_points = project_scan(
            &ranges,
            midpoint_rate,
            0.1,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            attitude,
        )
        .points;
        assert_ne!(points, midpoint_points);

        // The fresh 1150 ms DETAIL rate is 90 deg/s, not the 45 deg/s midpoint
        // rate; using it would bend this scan differently from replay.
        let fresh_rate = state
            .gyro_yaw_rate_rad_s(detail_at)
            .await
            .expect("fresh rate");
        assert!((fresh_rate - 90.0_f64.to_radians()).abs() < 1e-9);
        let fresh_points = project_scan(
            &ranges,
            fresh_rate,
            0.1,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            attitude,
        )
        .points;
        assert_ne!(points, fresh_points);
    }

    #[tokio::test]
    async fn wheel_scan_projection_falls_back_to_midpoint_gyro_rate_without_history() {
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let start = state.started;
        let mut first = detail(None, 0);
        first.gyro_z_deg_s = 90.0;
        state
            .update_detail(start + Duration::from_millis(1000), first)
            .await;

        let mut ranges = vec![0u16; 720];
        ranges[0] = 1000;
        ranges[180] = 1000;
        let scan = Scan {
            ranges_mm: ranges.clone(),
            intensities: vec![0; 720],
            stamp_ms: 1100,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: 2,
        };
        let attitude = Some(Attitude {
            pitch_rad: 0.0,
            roll_rad: 0.0,
        });
        let (points, prior) = state.project_wheel_scan(&scan, attitude, Some(1000)).await;
        assert_eq!(prior, Some(Pose::ZERO));
        let midpoint_rate = state.gyro_yaw_rate_at(1050).await.expect("midpoint rate");
        assert!((midpoint_rate - 90.0_f64.to_radians()).abs() < 1e-9);
        let expected = project_scan(
            &ranges,
            midpoint_rate,
            0.1,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            attitude,
        )
        .points;
        assert_eq!(points, expected);
    }

    #[tokio::test]
    async fn detail_frames_are_recorded_as_odometry_samples() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "state-run-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            recording: RecordingConfig {
                enabled: true,
                directory: directory.display().to_string(),
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let mut sample = detail(None, 0);
        sample.pos_l = 120;
        sample.pos_r = -40;
        sample.gyro_z_deg_s = 12.5;
        state
            .update_detail(state.started + Duration::from_millis(250), sample)
            .await;
        state.runs.close().await;

        let info = state.runs.info();
        let content = std::fs::read_to_string(info.path.expect("run path")).expect("run file");
        let odom = content
            .lines()
            .find(|line| line.contains("\"kind\":\"odom\""))
            .expect("odom line");
        let odom: serde_json::Value = serde_json::from_str(odom).expect("json");
        assert_eq!(odom["stamp_ms"], 250);
        assert_eq!(odom["pos_l"], 120);
        assert_eq!(odom["pos_r"], -40);
        assert!((odom["gyro_z_dps"].as_f64().unwrap() - 12.5).abs() < 1e-4);
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[test]
    fn bench_tune_validates_and_repeats_three_frames() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.update_telemetry(now, telemetry(2, 0, 0));
        let gains = BenchGains {
            tilt_kp: 0.012,
            tilt_ki: 0.06,
            tilt_kd: 0.0005,
            speed_kp: 0.01,
            speed_ki: 0.0,
            speed_kd: 0.0,
        };
        inner.request_bench_tune(now, gains).unwrap();
        assert_eq!(inner.snapshot(now, "XBOT").bench.unwrap().tune, Some(gains));
        for _ in 0..3 {
            assert_eq!(
                inner.take_bench_tune_command(),
                Some(BenchTuneCommand::Apply(gains))
            );
        }
        assert_eq!(inner.take_bench_tune_command(), None);
        let invalid = BenchGains {
            tilt_kp: f32::NAN,
            ..gains
        };
        assert_eq!(
            inner.request_bench_tune(now, invalid),
            Err(ControlError::BenchInvalidGains)
        );
        let out_of_range = BenchGains {
            speed_kp: 1.5,
            ..gains
        };
        assert_eq!(
            inner.request_bench_tune(now, out_of_range),
            Err(ControlError::BenchInvalidGains)
        );
        inner.update_telemetry(now, telemetry(3, 0, 0));
        assert_eq!(
            inner.request_bench_tune(now, gains),
            Err(ControlError::BenchNotIdle)
        );

        inner.clear_bench_tune(now);
        assert!(inner.snapshot(now, "XBOT").bench.unwrap().tune.is_none());
        for _ in 0..3 {
            assert_eq!(inner.take_bench_tune_command(), Some(BenchTuneCommand::Off));
        }
        assert_eq!(inner.take_bench_tune_command(), None);
    }

    #[test]
    fn attitude_capture_averages_fresh_samples_and_rejects_stale_ones() {
        let start = Instant::now();
        let mut inner = inner_at(start);
        let mut first = telemetry(2, AUTHORITY_CONSOLE, 0);
        first.pitch_deg = 1.0;
        first.roll_deg = -2.0;
        inner.update_telemetry(start + Duration::from_millis(50), first);
        let mut second = telemetry(2, AUTHORITY_CONSOLE, 0);
        second.pitch_deg = 3.0;
        second.roll_deg = -4.0;
        let second_at = start + Duration::from_millis(100);
        inner.update_telemetry(second_at, second);

        // inner_at contributed one level sample at `start`. Over the 100 ms
        // revolution ending at 120 ms, the samples hold for 30 ms (level),
        // 50 ms (1 deg) and 20 ms (3 deg).
        let attitude = inner
            .capture_attitude(start + Duration::from_millis(120), 0.1)
            .expect("fresh attitude");
        assert!((attitude.pitch_rad.to_degrees() - 1.1).abs() < 1e-9);
        assert!((attitude.roll_rad.to_degrees() + 1.8).abs() < 1e-9);

        // A shorter revolution drops the oldest hold instead of averaging it.
        let short = inner
            .capture_attitude(start + Duration::from_millis(120), 0.05)
            .expect("short revolution attitude");
        assert!((short.pitch_rad.to_degrees() - 1.8).abs() < 1e-9);
        assert!((short.roll_rad.to_degrees() + 2.8).abs() < 1e-9);

        assert!(inner
            .capture_attitude(second_at + ATTITUDE_MAX_AGE + Duration::from_millis(1), 0.1)
            .is_none());

        let mut stale_detail = detail(None, 0);
        stale_detail.imu_age_ms = Some(ATTITUDE_IMU_STALE_MS + 1);
        inner.update_detail(second_at, stale_detail);
        assert!(inner
            .capture_attitude(second_at + Duration::from_millis(10), 0.1)
            .is_none());
        let mut fresh_detail = detail(None, 0);
        fresh_detail.imu_age_ms = Some(ATTITUDE_IMU_STALE_MS);
        inner.update_detail(second_at, fresh_detail);
        assert!(inner
            .capture_attitude(second_at + Duration::from_millis(10), 0.1)
            .is_some());

        let mut invalid = telemetry(2, AUTHORITY_CONSOLE, 0);
        invalid.pitch_deg = f32::NAN;
        let samples_before = inner.attitude_samples.len();
        inner.update_telemetry(second_at + Duration::from_millis(20), invalid);
        assert_eq!(inner.attitude_samples.len(), samples_before);
    }

    #[tokio::test]
    async fn a_recorded_scan_carries_the_captured_revolution_attitude() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "state-attitude-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            recording: RecordingConfig {
                enabled: true,
                directory: directory.display().to_string(),
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let now = state.started + Duration::from_millis(50);
        let mut tilted = telemetry(2, AUTHORITY_CONSOLE, 0);
        tilted.pitch_deg = 1.5;
        tilted.roll_deg = -0.75;
        state.update_telemetry(now, tilted).await;
        let attitude = state
            .capture_attitude(now + Duration::from_millis(10), 0.1)
            .await
            .expect("fresh attitude");
        let scan = Scan {
            ranges_mm: vec![1000; 12],
            intensities: vec![0; 12],
            stamp_ms: 42,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: 12,
        };
        state.record_scan(&scan, Some(attitude));
        state
            .lidar_update(
                now + Duration::from_millis(10),
                ParserStats::default(),
                ScanStats::default(),
                10,
                Some(scan),
                Some(attitude),
                Vec::new(),
            )
            .await;
        let (_, stored) = state
            .latest_scan_with_attitude()
            .await
            .expect("stored scan");
        assert_eq!(stored, Some(attitude));
        state.runs.close().await;

        let info = state.runs.info();
        let content = std::fs::read_to_string(info.path.expect("run path")).expect("run file");
        let line = content
            .lines()
            .find(|line| line.contains("\"kind\":\"scan\""))
            .expect("scan line");
        let record: serde_json::Value = serde_json::from_str(line).expect("json");
        let recorded = record["attitude"].as_object().expect("attitude field");
        assert!((recorded["pitch_rad"].as_f64().unwrap() - attitude.pitch_rad).abs() < 1e-12);
        assert!((recorded["roll_rad"].as_f64().unwrap() - attitude.roll_rad).abs() < 1e-12);
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[test]
    fn manual_drive_ramps_release_and_direction_change() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        let (initial, _, _, _) = inner.next_frame(now);
        assert_eq!(initial, 0.0);
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        let (held, _, _, _) = inner.next_frame(now);
        assert!((held - 0.45).abs() < 1e-4, "{held}");

        // Releasing the stick must not step the setpoint back to zero.
        now += Duration::from_millis(50);
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.0, 0.0, false).unwrap();
        let (released, _, _, _) = inner.next_frame(now);
        assert!(released > 0.0 && released < held, "{held} -> {released}");
        let mut previous = released;
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.0, 0.0, false).unwrap();
            let (value, _, _, _) = inner.next_frame(now);
            assert!(value <= previous + 1e-6, "{previous} -> {value}");
            previous = value;
        }
        assert!(previous.abs() < 1e-3, "{previous}");

        // Forward to reverse also passes through the ramp.
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        let mut previous = inner.next_frame(now).0;
        let mut crossed = false;
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, -0.5, 0.0, false).unwrap();
            let (value, _, _, _) = inner.next_frame(now);
            if value < 0.0 {
                crossed = true;
            }
            assert!(value <= previous + 1e-5, "{previous} -> {value}");
            previous = value;
        }
        assert!(crossed, "reversal never reached reverse");
        assert!((previous + 0.45).abs() < 1e-4, "{previous}");
    }

    #[test]
    fn explicit_stop_and_disarm_zero_the_smoother_and_clear_degraded_mode() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        assert!(inner.next_frame(now).0 > 0.3);

        inner.stop(now);
        let (throttle, steer, arm, disarm) = inner.next_frame(now);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm && !disarm);
        assert!(inner.stop_latched);
        assert_eq!(
            inner.drive_smoother.clone().step_manual(now, 0.5, 0.0),
            (0.0, 0.0)
        );

        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        assert!(inner.next_frame(now).0 > 0.3);
        inner.disarm(now);
        assert_eq!(inner.next_frame(now).0, 0.0);
        assert_eq!(
            inner.drive_smoother.clone().step_manual(now, 0.5, 0.0),
            (0.0, 0.0)
        );

        // An explicit stop during degraded mode still wins immediately.
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        let late = now + Duration::from_millis(1_000);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, _, arm, _) = inner.next_frame(late);
        assert!(arm && throttle > 0.0);
        assert!(inner.control.link_degraded);
        inner.stop(late);
        assert!(!inner.control.link_degraded);
        assert!(inner.stop_latched);
        let (throttle, steer, arm, disarm) = inner.next_frame(late);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm && !disarm);
        assert_eq!(
            inner
                .drive_smoother
                .clone()
                .step_manual(late + Duration::from_millis(50), 0.5, 0.0),
            (0.0, 0.0)
        );
    }
    #[test]
    fn a_small_steering_nudge_is_prompt_and_stops_on_release() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.0, 0.1, false).unwrap();
        assert_eq!(inner.next_frame(now).1, 0.0);
        now += Duration::from_millis(50);
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.0, 0.1, false).unwrap();
        let (_, steer, _, _) = inner.next_frame(now);
        let expected = 0.1 - MISSION_DEADBAND_FRACTION;
        assert!((steer - expected).abs() < 1e-5, "{steer}");
        now += Duration::from_millis(50);
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.0, 0.0, false).unwrap();
        assert_eq!(inner.next_frame(now).1, 0.0);
    }

    #[test]
    fn sleep_and_link_loss_zero_the_drive_ramp_immediately() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        let ramp_to_held = |inner: &mut Inner, now: &mut Instant| {
            inner.arm(*now).unwrap();
            inner.update_telemetry(*now, telemetry(3, AUTHORITY_MISSION, 0));
            for _ in 0..80 {
                *now += Duration::from_millis(50);
                inner.update_telemetry(*now, telemetry(3, AUTHORITY_MISSION, 0));
                inner.tick(*now, 0.5, 0.0, false).unwrap();
            }
            assert!(inner.next_frame(*now).0 > 0.3);
        };

        ramp_to_held(&mut inner, &mut now);
        inner.update_sleep(now, true);
        assert_eq!(inner.next_frame(now).0, 0.0);
        assert_eq!(
            inner
                .drive_smoother
                .clone()
                .step_manual(now + Duration::from_millis(50), 0.5, 0.0),
            (0.0, 0.0)
        );

        inner.update_sleep(now, false);
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        ramp_to_held(&mut inner, &mut now);
        inner.link.open = false;
        inner.stop_latched = true;
        inner.release_arm(now, "mission link lost: ARM latched off");
        assert_eq!(inner.next_frame(now).0, 0.0);
        assert_eq!(
            inner
                .drive_smoother
                .clone()
                .step_manual(now + Duration::from_millis(50), 0.5, 0.0),
            (0.0, 0.0)
        );
    }

    #[test]
    fn a_degraded_tick_gap_holds_speed_and_resumes_without_zeroing_the_ramp() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        assert!(inner.next_frame(now).0 > 0.3);
        let late = now + Duration::from_millis(COMMAND_TIMEOUT_MS as u64 + 1);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        assert!(inner.next_frame(late).0 > 0.0);
        assert!(inner.control.link_degraded);
        inner.tick(late, 0.5, 0.0, false).unwrap();
        assert!(!inner.control.link_degraded);
        assert!(inner.next_frame(late).0 > 0.0);
        let mut resumed = late;
        for _ in 0..40 {
            resumed += Duration::from_millis(50);
            inner.update_telemetry(resumed, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(resumed, 0.5, 0.0, false).unwrap();
            inner.next_frame(resumed);
        }
        assert!(inner.next_frame(resumed).0 > 0.3);
    }
    #[test]
    fn navigation_takeover_resets_the_manual_drive_ramp() {
        let mut now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        for _ in 0..80 {
            now += Duration::from_millis(50);
            inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
            inner.tick(now, 0.5, 0.0, false).unwrap();
        }
        inner.engage_navigation(now, Point::new(1.0, 0.0)).unwrap();
        inner.tick(now, 0.0, 0.0, true).unwrap();
        inner.tick_navigation(now, 0.2, 0.0).unwrap();
        let (throttle, _, _, _) = inner.next_frame(now);
        assert!((throttle - 0.2).abs() < 1e-6);
        inner.disengage_navigation(now);
        inner.tick(now, 0.5, 0.0, false).unwrap();
        assert_eq!(inner.next_frame(now).0, 0.0);
    }

    fn remote_inner(now: Instant) -> Inner {
        let lidar = LidarStatus::new("/dev/xbot-lidar".to_owned(), true);
        let mut inner = Inner::new(
            "/dev/null".to_owned(),
            lidar,
            &NavigationConfig {
                enabled: false,
                remote: true,
                ..NavigationConfig::default()
            },
            &MappingConfig::default(),
            now,
            Recorder::disabled(),
            RunLog::disabled(),
            MotionLog::new(MotionRecordingConfig::default()),
            MappingRecorder::default(),
            Camera::disabled(),
        );
        inner.link.open = true;
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner
    }

    #[test]
    fn remote_setpoints_require_opt_in_arm_and_expire_to_zero() {
        let now = Instant::now();
        let mut disabled = inner_at(now);
        assert_eq!(
            disabled.tick_remote(now, 0.2, 0.2),
            Err(ControlError::RemoteOff)
        );

        let mut inner = remote_inner(now);
        assert_eq!(
            inner.tick_remote(now, 0.2, 0.2),
            Err(ControlError::LeaseExpired)
        );
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick_remote(now, 0.3, 0.3).unwrap();
        let (throttle, steer, arm, _) = inner.next_frame(now);
        assert!(arm);
        assert!(throttle > 0.0, "{throttle}");
        assert!(steer.abs() < 1e-6, "{steer}");
        let remote_throttle = inner.control.throttle;

        // The browser deadman keeps supplying the arm heartbeat but cannot
        // overwrite remote axes or its freshness timestamp with a zero tick.
        assert_eq!(
            inner.tick(now, 0.2, 0.0, false),
            Err(ControlError::RemoteActive)
        );
        let heartbeat = now + Duration::from_millis(50);
        inner.update_telemetry(heartbeat, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(heartbeat, 0.0, 0.0, false).unwrap();
        assert_eq!(inner.control.throttle, remote_throttle);
        assert_eq!(inner.remote.last_setpoint_at, Some(now));
        assert_eq!(inner.control.last_tick_at, Some(heartbeat));

        inner.tick_remote(heartbeat, 0.3, 0.3).unwrap();
        let stale = heartbeat + Duration::from_millis(COMMAND_TIMEOUT_MS as u64 + 1);
        inner.update_telemetry(stale, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm, _) = inner.next_frame(stale);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm, "Pico keeps balancing after the command post stops");
        assert!(inner.control.arm_requested);
        assert!(!inner.remote.active);
        assert_eq!(inner.control.command_throttle, 0.0);
    }

    #[test]
    fn remote_setpoints_are_refused_while_sleeping_stopped_or_navigating() {
        let now = Instant::now();
        let mut sleeping = remote_inner(now);
        sleeping.arm(now).unwrap();
        sleeping.update_sleep(now, true);
        assert_eq!(
            sleeping.tick_remote(now, 0.2, 0.2),
            Err(ControlError::Sleeping)
        );

        let mut inner = remote_inner(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        assert_eq!(
            inner.tick_remote(now, f64::NAN, 0.2),
            Err(ControlError::OutOfRange)
        );
        inner.nav.authorized = true;
        assert_eq!(
            inner.tick_remote(now, 0.2, 0.2),
            Err(ControlError::NavigationActive)
        );
        assert!(!inner.remote.active);
        inner.nav.authorized = false;
        inner.tick_remote(now, 0.2, 0.2).unwrap();
        inner.stop(now);
        assert_eq!(inner.tick_remote(now, 0.2, 0.2), Err(ControlError::Stopped));
    }

    #[tokio::test]
    async fn remote_observation_honours_scan_and_odometry_cursors() {
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: NavigationConfig {
                enabled: false,
                remote: true,
                ..NavigationConfig::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let start = state.started;
        state
            .update_detail(start + Duration::from_millis(1100), detail(None, 0))
            .await;
        let mut moved = detail(None, 0);
        moved.pos_l = 12;
        moved.pos_r = 12;
        state
            .update_detail(start + Duration::from_millis(1150), moved)
            .await;
        let scan = Scan {
            ranges_mm: vec![0, 1000, 0, 2000],
            intensities: vec![0; 4],
            stamp_ms: 1200,
            lidar_timestamp_ms: 7,
            frames: 2,
            points: 2,
        };
        state
            .lidar_update(
                start + Duration::from_millis(1200),
                ParserStats::default(),
                ScanStats::default(),
                10,
                Some(scan.clone()),
                Some(Attitude {
                    pitch_rad: 0.01,
                    roll_rad: -0.02,
                }),
                Vec::new(),
            )
            .await;
        let before = state.uptime_ms(Instant::now());
        let feed = state.remote_observation(None, None).await;
        assert_eq!(feed.check_version(), Ok(()));
        assert!(feed.now_ms >= before, "{} < {before}", feed.now_ms);
        assert_eq!(feed.session, state.odometry_session());
        assert!(feed.calibrated);
        assert_eq!(feed.scan.as_ref().unwrap().ranges_mm, scan.ranges_mm);
        assert_eq!(feed.scan.as_ref().unwrap().lidar_ms, 7);
        assert_eq!(
            feed.scan.as_ref().unwrap().attitude.unwrap().pitch_rad,
            0.01
        );
        assert_eq!(feed.odom.len(), 2);
        assert_eq!(feed.odom[1].pos_l, 12);
        assert!(feed.meta.odom.wheel_radius_m.is_some());

        let filtered = state.remote_observation(Some(1200), Some(1100)).await;
        assert!(filtered.scan.is_none());
        assert_eq!(filtered.odom.len(), 1);
        assert_eq!(filtered.odom[0].stamp_ms, 1150);
        let empty = state.remote_observation(Some(1200), Some(1150)).await;
        assert!(empty.scan.is_none());
        assert!(empty.odom.is_empty());
    }
}
