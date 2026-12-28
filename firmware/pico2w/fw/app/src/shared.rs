//! Bounded mailboxes and the single owner of runtime safety state.
//!
//! All control-path queues are latest-value: the reader drains everything and
//! keeps only the newest item. Telemetry consumers may drop samples.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use heapless::{String, Vec as HeaplessVec};
use xbot_core::arm::{check_start, heartbeat_expired, ArmEvidence, ArmRejection};
use xbot_core::bench::{self, MotorDemand, MotorOutput};
use xbot_core::calibration::{HomeCalibration, HomeMode, HomePhase, HomeReject, HomeSample};
use xbot_core::config::RobotConfig;
use xbot_core::control::{
    SpeedBalanceConfig, SpeedBalanceController, SpeedBalanceDiagnostics, PROFILE_INACTIVE,
};
use xbot_core::protocol::sequence_is_newer;
use xbot_core::state::{transition, Event, Fault, FaultCode, FaultLog, State};
use xbot_core::tof::{ObstacleGate, Zone, ZONES_8X8};
use xbot_core::units::{checked, home_relative_pitch, radians_to_degrees, setpoint_axis};
use xbot_fw_codec::arbitration::{select_source, SetpointSource};
use xbot_fw_codec::console::LedOverride;
use xbot_fw_codec::imu::{Calibration, ImuSample, OperationMode};
use xbot_fw_codec::mainboard::{Command, Feedback};
use xbot_fw_codec::radio::{LinkStatistics, RadioInput};

use crate::config::{BENCH_HOLD_MS, BENCH_SETTLE_MS, BENCH_SPEED_LIMIT};

pub const FAULT_LOG_CAPACITY: usize = 16;
pub const LOG_CAPACITY: usize = 32;
pub const LOG_MESSAGE_CAPACITY: usize = 96;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogLevel {
    Error,
    Warn,
    Info,
    Debug,
}

impl LogLevel {
    /// Single-character level used on the console wire.
    pub const fn code(self) -> char {
        match self {
            Self::Error => 'E',
            Self::Warn => 'W',
            Self::Info => 'I',
            Self::Debug => 'D',
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// Why a debug setpoint was not stored, so the console can answer precisely.
pub enum SetpointRejection {
    /// `OPERATOR ON` has not been sent.
    NoConsent,
    /// An axis was outside `±xbot_core::units::SETPOINT_LIMIT`.
    OutOfRange,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
/// Why a bench motor demand was refused, so the console can answer precisely.
pub enum MotorRejection {
    /// The state machine is not `IDLE`.
    NotIdle,
    /// Sleep mode holds every output off.
    Sleeping,
    /// `OPERATOR ON` has not been sent.
    NoConsent,
    /// No fresh IMU sample to check the tilt guard.
    ImuStale,
    /// The chassis is leaning beyond the tilt limit.
    TiltLimit,
    /// No fresh mainboard feedback to trust the motor path.
    MainboardStale,
    /// An axis was outside the normalised range or not finite.
    OutOfRange,
}

/// Why a bench gain override was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
pub enum TuneRejection {
    /// The balance loop must be disarmed so the next arm starts cleanly.
    NotIdle,
    /// Sleep mode holds every output off.
    Sleeping,
    /// The caller does not hold operator consent.
    NoConsent,
    /// `robot.toml` carries no compiled balance gains.
    GainsAbsent,
    /// A gain was outside `0..=1` or not a finite controller input.
    InvalidGains,
}

#[derive(Clone, Debug)]
pub struct LogEntry {
    pub seq: u32,
    pub level: LogLevel,
    pub message: String<LOG_MESSAGE_CAPACITY>,
}

impl LogEntry {
    const fn empty() -> Self {
        Self {
            seq: 0,
            level: LogLevel::Info,
            message: String::new(),
        }
    }
}

/// Bounded deferred log ring. Never touched from the balance task or an ISR.
#[derive(Debug, Default)]
pub struct LogRing {
    entries: HeaplessVec<LogEntry, LOG_CAPACITY>,
}

impl LogRing {
    const fn new() -> Self {
        Self {
            entries: HeaplessVec::new(),
        }
    }

    fn push(&mut self, entry: LogEntry) {
        if self.entries.is_full() {
            let _ = self.entries.remove(0);
        }
        let _ = self.entries.push(entry);
    }

    pub fn iter(&self) -> impl Iterator<Item = &LogEntry> {
        self.entries.iter()
    }
}

static LOG_SEQ: AtomicU32 = AtomicU32::new(0);
static LOG: BlockingMutex<CriticalSectionRawMutex, RefCell<LogRing>> =
    BlockingMutex::new(RefCell::new(LogRing::new()));

/// Records a console-visible log line. `defmt` RTT stays independent.
pub fn log_push(level: LogLevel, message: &str) {
    let seq = LOG_SEQ.fetch_add(1, Ordering::Relaxed);
    let mut entry = LogEntry::empty();
    entry.seq = seq;
    entry.level = level;
    let _ = entry.message.push_str(message);
    LOG.lock(|ring| ring.borrow_mut().push(entry));
}

/// Runs a closure against the ring without holding an async lock across awaits.
pub fn with_logs<R>(f: impl FnOnce(&LogRing) -> R) -> R {
    LOG.lock(|ring| f(&ring.borrow()))
}

#[macro_export]
macro_rules! xlog {
    ($level:ident, $code:expr, $($arg:tt)*) => {{
        defmt::$level!($($arg)*);
        let mut text = heapless::String::<{ $crate::shared::LOG_MESSAGE_CAPACITY }>::new();
        let _ = core::fmt::Write::write_fmt(&mut text, format_args!($($arg)*));
        $crate::shared::log_push($code, text.as_str());
    }};
}

#[macro_export]
macro_rules! xerror {
    ($($arg:tt)*) => {
        $crate::xlog!(error, $crate::shared::LogLevel::Error, $($arg)*)
    };
}

#[macro_export]
macro_rules! xwarn {
    ($($arg:tt)*) => {
        $crate::xlog!(warn, $crate::shared::LogLevel::Warn, $($arg)*)
    };
}

#[macro_export]
macro_rules! xinfo {
    ($($arg:tt)*) => {
        $crate::xlog!(info, $crate::shared::LogLevel::Info, $($arg)*)
    };
}

#[macro_export]
macro_rules! xdebug {
    ($($arg:tt)*) => {
        $crate::xlog!(debug, $crate::shared::LogLevel::Debug, $($arg)*)
    };
}

pub static IMU_SAMPLES: Channel<CriticalSectionRawMutex, ImuSample, 4> = Channel::new();
pub static FEEDBACK_FRAMES: Channel<CriticalSectionRawMutex, Feedback, 4> = Channel::new();
pub static COMMANDS: Channel<CriticalSectionRawMutex, Command, 4> = Channel::new();
/// Latest forward ToF grid. The balance task drains it before the gate update;
/// a full channel means an older frame is superseded, which is intended.
pub static TOF_SAMPLES: Channel<CriticalSectionRawMutex, TofSample, 4> = Channel::new();
/// Latest Pico sleep transition for the ToF task: `true` stops ranging and
/// drives LPn low, `false` raises LPn and re-runs the full initialisation.
/// Single-slot so a quick sleep/wake pair coalesces to the latest request; the
/// mission receiver never waits on I2C0.
pub static TOF_STANDBY: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Requests the ToF task to park the sensor in LPn standby or wake it.
pub fn request_tof_standby(standby: bool) {
    TOF_STANDBY.signal(standby);
}

/// The producer may enqueue up to ten frames in one tick (telemetry, sleep,
/// detail, home, home baseline, calibration, motion, one ToF chunk, radio and
/// radio channels), so the depth must exceed that burst or the trailing frames
/// are discarded by `try_send` before the UART drains them.
pub static TELEMETRY_TX: Channel<CriticalSectionRawMutex, ([u8; 128], usize), 16> = Channel::new();

/// One converted 8×8 frame from the ToF task.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TofSample {
    pub zones: [Zone; ZONES_8X8],
    pub at_ms: u32,
}

/// Reserved byte count for the unused right-cable debug bridge. Nothing
/// increments it, so it stays zero; the field is kept for wire compatibility.
pub static BRIDGE_BYTES: AtomicU32 = AtomicU32::new(0);

pub struct RuntimeState {
    pub state: State,
    pub faults: FaultLog<FAULT_LOG_CAPACITY>,
    pub last_healthy_ms: u32,
    pub last_imu_ms: u32,
    pub last_feedback_ms: u32,
    /// Latest forward ToF grid, retained even while stale so the dashboard can
    /// show how old the last frame is.
    pub tof_zones: Option<[Zone; ZONES_8X8]>,
    pub last_tof_ms: u32,
    /// Gate state from the last balance update; telemetry reports it so the
    /// page can distinguish "nothing in front" from "forward removed".
    pub tof_blocked: bool,
    pub tof_distance_mm: Option<u16>,
    pub tof_gate: ObstacleGate,
    pub telemetry_enabled: bool,
    pub console_arm_attempts: u32,
    /// Last rejection reason reported to the log, so a 10 Hz heartbeat that
    /// keeps failing does not drown the deferred ring.
    pub last_arm_rejection: Option<&'static str>,
    /// True while the console holds a fresh arming heartbeat.
    pub console_armed: bool,
    pub console_arm_ms: u32,
    /// True while the mission computer holds a fresh arming heartbeat.
    pub mission_armed: bool,
    pub mission_arm_ms: u32,
    /// Last refusal seen by the mission arm gate, reported in telemetry so the
    /// web page can name the missing precondition.
    pub mission_arm_rejection: Option<ArmRejection>,
    /// Explicit consent for debug setpoints from the USB console.
    pub operator_enabled: bool,
    /// Bench-only gain override from the console `TUNE` command. It replaces
    /// the gains compiled from `robot.toml` for the next armed session.
    pub tune: Option<SpeedBalanceConfig>,
    /// Latest accepted debug setpoint as (throttle, steer).
    pub debug_setpoint: Option<(f32, f32)>,
    pub last_setpoint_ms: u32,
    /// Bench colour forced by the console `LED` command. The indicator task
    /// reads it instead of the measured motion while it is set.
    pub led_override: Option<LedOverride>,
    /// Web sleep mode holds the strip dark and every authority disarmed while
    /// the Pi and Pico stay online. RAM only: a reboot always wakes.
    pub sleeping: bool,
    /// Open-loop bench demand, never used outside `IDLE`.
    pub motor_demand: Option<MotorDemand>,
    /// Latest samples retained for deferred console telemetry.
    pub last_imu: Option<ImuSample>,
    /// Last BNO055 calibration status read by the IMU task.
    pub imu_calibration: Option<Calibration>,
    /// Time of the last `CALIB_STAT` read, for the reported sample age.
    pub imu_calibration_ms: u32,
    /// True while the active ready calibration is backed by the saved profile.
    pub imu_profile_saved: bool,
    /// True while the verified profile was restored from flash and remains
    /// the accelerometer backing for this boot session.
    pub imu_profile_restored: bool,
    pub last_feedback: Option<Feedback>,
    /// Radio intent: only the transmitter can arm, and its setpoints are
    /// latest-value with an explicit reassert window.
    pub radio_setpoint: Option<(f32, f32)>,
    pub radio_ms: u32,
    pub radio_armed: bool,
    pub last_deflection_ms: u32,
    /// Latest decoded RC frame, retained for the console channel monitor.
    pub radio_input: Option<RadioInput>,
    pub radio_input_ms: u32,
    /// Latest CRSF link statistics sample and when it arrived.
    pub radio_link: Option<LinkStatistics>,
    pub radio_link_ms: u32,
    /// Receiver UART diagnostics: when any block last arrived, and the
    /// decoder's cumulative rejection totals. They survive a silent receiver.
    pub radio_last_rx_ms: Option<u32>,
    pub radio_crc_errors: u16,
    pub radio_uart_errors: u8,
    /// Effective equilibrium pitch. Initialised from `robot.toml`, replaced by
    /// a successful capture. RAM only: a reboot always returns to the compiled
    /// value.
    pub home_trim_deg: Option<f32>,
    pub home: HomeCalibration,
    /// Requested capture mode or baseline restore, consumed by the balance task
    /// on its next tick.
    pub home_request: Option<HomeRequest>,
    /// Latest attitude before the home trim was subtracted. Calibration must
    /// record this raw angle, not the already-referenced one.
    pub raw_pitch_deg: Option<f32>,
    pub raw_pitch_rate_deg_s: Option<f32>,
    /// Mission setpoints, accepted only with a newer sequence number.
    pub mission_setpoint: Option<(f32, f32)>,
    pub mission_ms: u32,
    pub mission_seq: Option<u16>,
    /// Bit mask of structured console telemetry sections.
    pub telemetry_sections: u8,
    pub log_stream: bool,
    /// Last throttle/steer that actually reached the speed controller. Cleared
    /// on session exit so motion telemetry cannot show a stale command.
    pub applied_throttle: f32,
    pub applied_steer: f32,
    /// Active controller profile identifier for MOTION; 0 is inactive.
    pub controller_profile: u8,
    /// Behavior-neutral controller diagnostics, refreshed on successful update.
    pub controller_diagnostics: SpeedBalanceDiagnostics,
    /// Zero-command equilibrium hold state for MOTION.
    pub hold_active: bool,
    pub hold_offset_deg: f32,
    /// Last wheel command sent to the mainboard, in raw milli-command units.
    pub applied_left_command: i16,
    pub applied_right_command: i16,
}

/// Arm intent carried by one accepted SETPOINT frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissionArm {
    /// Bit 0: refresh authority and apply the setpoint.
    Arm,
    /// Neither flag: drop authority but keep balancing.
    Release,
    /// Bit 1: explicit operator stop.
    Stop,
}

/// What the host asked the Pico to do with the home trim.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomeRequest {
    /// Record a new equilibrium in the given mode.
    Capture(HomeMode),
    /// Drop the RAM capture and return to `[control] pitch_trim_deg`.
    Restore,
}

impl RuntimeState {
    pub const fn new() -> Self {
        Self {
            state: State::Boot,
            faults: FaultLog::new(),
            last_healthy_ms: 0,
            last_imu_ms: 0,
            last_feedback_ms: 0,
            tof_zones: None,
            last_tof_ms: 0,
            tof_blocked: false,
            tof_distance_mm: None,
            tof_gate: ObstacleGate::new(),
            telemetry_enabled: false,
            console_arm_attempts: 0,
            last_arm_rejection: None,
            console_armed: false,
            console_arm_ms: 0,
            mission_armed: false,
            mission_arm_ms: 0,
            mission_arm_rejection: None,
            operator_enabled: false,
            tune: None,
            debug_setpoint: None,
            last_setpoint_ms: 0,
            led_override: None,
            sleeping: false,
            motor_demand: None,
            last_imu: None,
            imu_calibration: None,
            imu_calibration_ms: 0,
            imu_profile_saved: false,
            imu_profile_restored: false,
            last_feedback: None,
            radio_setpoint: None,
            radio_ms: 0,
            radio_armed: false,
            last_deflection_ms: 0,
            radio_input: None,
            radio_input_ms: 0,
            radio_link: None,
            radio_link_ms: 0,
            radio_last_rx_ms: None,
            radio_crc_errors: 0,
            radio_uart_errors: 0,
            home_trim_deg: None,
            home: HomeCalibration::new(),
            home_request: None,
            raw_pitch_deg: None,
            raw_pitch_rate_deg_s: None,
            mission_setpoint: None,
            mission_ms: 0,
            mission_seq: None,
            telemetry_sections: 0,
            log_stream: false,
            applied_throttle: 0.0,
            applied_steer: 0.0,
            controller_profile: PROFILE_INACTIVE,
            controller_diagnostics: SpeedBalanceDiagnostics::ZERO,
            hold_active: false,
            hold_offset_deg: 0.0,
            applied_left_command: 0,
            applied_right_command: 0,
        }
    }

    /// Clears motion-only state when an armed session starts or ends. Control
    /// outputs are unaffected because this only touches diagnostic mirrors.
    pub fn clear_motion(&mut self) {
        self.applied_throttle = 0.0;
        self.applied_steer = 0.0;
        self.controller_profile = PROFILE_INACTIVE;
        self.controller_diagnostics = SpeedBalanceDiagnostics::default();
        self.hold_active = false;
        self.hold_offset_deg = 0.0;
        self.applied_left_command = 0;
        self.applied_right_command = 0;
    }

    pub fn apply(&mut self, event: Event) -> State {
        // A capture is only valid for the state it started in. Arm, disarm and
        // a fault all end it, so a later status cannot claim a trim measured
        // across the transition.
        if matches!(
            event,
            Event::ArmRequest
                | Event::Disarm
                | Event::TiltCutoff
                | Event::KillSwitch
                | Event::WatchdogBite
        ) && self.home.is_capturing()
        {
            self.home.abort(HomeReject::Cancelled);
        }
        self.state = transition(self.state, event);
        self.state
    }

    pub fn record(&mut self, code: FaultCode) {
        self.faults.record(Fault::new(code, now_ms()));
        if xbot_core::state::severity(code) == xbot_core::state::Severity::Critical
            && self.state == State::Balance
        {
            // The state machine zeroes the command on the next step; the log
            // entry is what tells the bench operator which guard fired.
            crate::xwarn!("critical fault: {}", code.label());
            self.state = State::Fault;
        }
    }

    /// Rejected frames are counted without emitting a log entry per frame.
    pub fn record_counter(&mut self, code: FaultCode) {
        self.faults.counters.record(code);
    }

    /// Enters sleep mode. The robot must already be disarmed and still: a
    /// balancing or damping chassis is refused so a web request can never cut
    /// the bridges mid-correction. The Pico keeps sending disabled commands so
    /// the mainboard stays in its safe state and can be woken from the page.
    pub fn enter_sleep(&mut self) -> bool {
        if self.armed() || matches!(self.state, State::Balance | State::Damping) {
            return false;
        }
        self.sleeping = true;
        self.motor_demand = None;
        self.mission_setpoint = None;
        self.radio_setpoint = None;
        self.debug_setpoint = None;
        true
    }

    /// Leaves sleep mode. The operator must still arm explicitly; waking never
    /// restores the previous session.
    pub fn exit_sleep(&mut self) {
        self.sleeping = false;
    }

    /// Installs a bench gain override; it takes effect at the next arm.
    pub fn set_tune(&mut self, config: SpeedBalanceConfig) {
        self.tune = Some(config);
    }

    /// Validates and installs a bench override for the next armed session.
    /// Consent is passed by the caller so both the USB console and the
    /// authenticated mission link share the same state and gain checks.
    #[allow(clippy::too_many_arguments)]
    pub fn accept_tune(
        &mut self,
        tilt_kp: f32,
        tilt_ki: f32,
        tilt_kd: f32,
        speed_kp: f32,
        speed_ki: f32,
        speed_kd: f32,
        consent: bool,
    ) -> Result<(), TuneRejection> {
        if self.sleeping {
            return Err(TuneRejection::Sleeping);
        }
        if self.state != State::Idle {
            return Err(TuneRejection::NotIdle);
        }
        if !consent {
            return Err(TuneRejection::NoConsent);
        }
        let base = self
            .tune
            .or(crate::config::BALANCE_CONFIG)
            .ok_or(TuneRejection::GainsAbsent)?;
        if [tilt_kp, tilt_ki, tilt_kd, speed_kp, speed_ki, speed_kd]
            .iter()
            .any(|value| !value.is_finite() || !(0.0..=1.0).contains(value))
        {
            return Err(TuneRejection::InvalidGains);
        }
        let gains = SpeedBalanceConfig {
            tilt_kp,
            tilt_ki,
            tilt_kd,
            speed_kp,
            speed_ki,
            speed_kd,
            ..base
        };
        SpeedBalanceController::new(gains).map_err(|_| TuneRejection::InvalidGains)?;
        self.set_tune(gains);
        Ok(())
    }

    /// Drops the bench override and returns to the compiled gains.
    pub fn clear_tune(&mut self) {
        self.tune = None;
    }

    /// Replaces the effective home trim. Only boot and a completed capture call
    /// this; it is not persisted, so a reboot restores `robot.toml`.
    pub fn set_home_trim(&mut self, trim: Option<f32>) {
        if trim.is_some_and(|value| value.is_finite()) {
            self.home_trim_deg = trim;
        }
    }

    /// Folds a confirmed equilibrium-hold offset into the effective home trim.
    ///
    /// The offset is already subtracted from the controller angle, so moving
    /// it into the stored trim and clearing the hold leaves the effective trim
    /// unchanged. The learned correction then survives the rest of the armed
    /// session and is reported as an auto-home refinement. Refuses an
    /// out-of-range result without touching either value.
    pub fn fold_home_trim(&mut self, offset_deg: f32, tilt_limit_deg: f32) -> Option<f32> {
        let trim = self.home_trim_deg?;
        let offset = checked(offset_deg).ok()?;
        let limit = checked(tilt_limit_deg).ok()?;
        if limit <= 0.0 {
            return None;
        }
        let folded = checked(trim + offset).ok()?;
        if folded.abs() >= limit {
            return None;
        }
        self.home_trim_deg = Some(folded);
        self.home.record_hold_fold();
        crate::xinfo!("home trim refined from equilibrium hold: {} deg", folded);
        Some(folded)
    }

    /// Stores the latest BNO055 calibration status for the arm gate, console
    /// and mission page. `profile_saved` means flash backs the active
    /// calibration; `profile_restored` means that backing is a verified
    /// profile restored from flash and still supplying the accelerometer while
    /// its live level is below 3. It clears once a fresh profile replaces it.
    pub fn set_imu_calibration(
        &mut self,
        calibration: Calibration,
        profile_saved: bool,
        profile_restored: bool,
    ) {
        self.imu_calibration = Some(calibration);
        self.imu_calibration_ms = now_ms();
        self.imu_profile_saved = profile_saved;
        self.imu_profile_restored = profile_restored;
    }

    /// A restored profile satisfies the accelerometer requirement while its
    /// offsets are active and `CALIB_STAT` reports accelerometer below 3.
    pub fn imu_profile_restored_active(&self) -> bool {
        self.imu_profile_saved
            && self.imu_profile_restored
            && self.imu_calibration.is_some_and(|c| c.accel < 3)
    }

    /// Age of the latest calibration status read, wrapped with the 32-bit clock.
    pub fn imu_calibration_age_ms(&self) -> u32 {
        now_ms().wrapping_sub(self.imu_calibration_ms)
    }

    /// True once the IMU task satisfies the IMUPLUS arm gate: gyro at level 3
    /// and accelerometer either live at level 3 or supplied by the restored
    /// saved profile.
    pub fn imu_calibrated(&self) -> bool {
        let restored = self.imu_profile_restored_active();
        self.imu_calibration.is_some_and(|calibration| {
            calibration.is_ready_with_restored_profile(OperationMode::ImuPlus, restored)
        })
    }

    /// Latest home-relative pitch rate for the arm stillness gate, in degrees
    /// per second. `NaN` when no sample has arrived.
    pub fn pitch_rate_deg_s(&self) -> f32 {
        self.last_imu
            .and_then(|sample| radians_to_degrees(sample.pitch_rate_rad_s()).ok())
            .unwrap_or(f32::NAN)
    }

    /// Queues a capture request. The balance task validates the state and
    /// freshness on its next tick, so the mission reader never blocks on an IMU
    /// sample.
    pub fn request_home(&mut self, request: HomeRequest) {
        self.home_request = Some(request);
    }

    fn home_sample(&self, now: u32, timeout_ms: u32, require_speed: bool) -> Option<HomeSample> {
        let speed_rpm = self
            .last_feedback
            .filter(|_| now.wrapping_sub(self.last_feedback_ms) <= timeout_ms)
            .map(|frame| frame.forward_speed_rpm());
        if require_speed && speed_rpm.is_none() {
            return None;
        }
        Some(HomeSample {
            pitch_deg: self.raw_pitch_deg?,
            rate_deg_s: self.raw_pitch_rate_deg_s?,
            speed_rpm: speed_rpm.unwrap_or(0.0),
        })
    }

    /// Advances home calibration from the control loop.
    ///
    /// Manual capture needs `IDLE` with no bench demand, so the operator can
    /// hold the chassis without the wheels moving. Auto capture needs `BALANCE`
    /// and fresh wheel feedback so its mean speed gate is meaningful.
    pub fn poll_home(&mut self, now: u32, fresh: bool, config: &RobotConfig) {
        let timeout_ms = config.timing.command_timeout_ms as u32;
        if let Some(request) = self.home_request.take() {
            match request {
                HomeRequest::Capture(mode) => {
                    let permitted = match mode {
                        HomeMode::Manual => {
                            self.state == State::Idle && self.motor_demand.is_none()
                        }
                        HomeMode::Auto => self.state == State::Balance,
                    };
                    if !permitted {
                        let reason = match mode {
                            HomeMode::Manual => HomeReject::NotIdle,
                            HomeMode::Auto => HomeReject::NotBalancing,
                        };
                        self.home.reject_now(reason);
                    } else if self.imu_age_ms() > timeout_ms {
                        self.home.reject_now(HomeReject::ImuStale);
                    } else if let Some(sample) =
                        self.home_sample(now, timeout_ms, mode == HomeMode::Auto)
                    {
                        if let Err(reason) =
                            self.home
                                .start(mode, now, sample, config.limits.tilt_limit_deg)
                        {
                            self.home.reject_now(reason);
                        }
                    } else {
                        self.home.reject_now(HomeReject::ImuStale);
                    }
                }
                HomeRequest::Restore => {
                    // Restoring while the motors are live would step the pitch
                    // reference mid-balance, so keep it to the same safe state
                    // as a manual capture.
                    if self.home.is_capturing() {
                        self.home.reject_now(HomeReject::Busy);
                    } else if self.state != State::Idle || self.motor_demand.is_some() {
                        self.home.reject_now(HomeReject::NotIdle);
                    } else {
                        self.home_trim_deg = config
                            .control
                            .pitch_trim_deg
                            .filter(|trim| trim.is_finite());
                        self.home.reset_status();
                        crate::xinfo!("home trim restored from robot.toml");
                    }
                }
            }
        }

        if !self.home.is_capturing() {
            return;
        }
        let still_valid = match self.home.mode() {
            HomeMode::Manual => self.state == State::Idle && self.motor_demand.is_none(),
            HomeMode::Auto => self.state == State::Balance,
        };
        if !still_valid {
            self.home.abort(HomeReject::Cancelled);
            return;
        }
        // Duplicate IMU samples would bias the mean toward whichever tick
        // happened to hold the newest frame; feed only a fresh attitude.
        let sample = if fresh && self.imu_age_ms() <= timeout_ms {
            self.home_sample(now, timeout_ms, self.home.mode() == HomeMode::Auto)
        } else {
            None
        };
        let before_phase = self.home.phase();
        if let Some(trim) = self.home.poll(now, sample, config.limits.tilt_limit_deg) {
            self.home_trim_deg = Some(trim);
            crate::xinfo!("home trim captured: {} deg", trim);
        } else if before_phase == HomePhase::Capturing && self.home.phase() == HomePhase::Rejected {
            crate::xwarn!("home capture rejected: {}", self.home.reject().label());
        }
    }

    /// Latest IMU and feedback values, dropping anything older in the queue.
    ///
    /// The active home trim moves the IMU pitch into the balance frame once, at
    /// ingestion, so the controller, the tilt guard, the arming gate and the
    /// console all see the same home-relative angle. The raw angle is kept for
    /// home calibration, which must record the chassis rather than the current
    /// reference.
    pub fn drain_inputs(&mut self) -> (Option<ImuSample>, Option<Feedback>) {
        let mut imu = None;
        while let Ok(sample) = IMU_SAMPLES.try_receive() {
            imu = Some(sample);
        }
        if let Some(sample) = imu.as_mut() {
            self.raw_pitch_deg = radians_to_degrees(sample.pitch_rad).ok();
            self.raw_pitch_rate_deg_s = radians_to_degrees(sample.pitch_rate_rad_s()).ok();
            if let Some(trim) = self.home_trim_deg {
                if let Ok(relative) = home_relative_pitch(sample.pitch_rad, trim) {
                    sample.pitch_rad = relative;
                }
            }
        }
        let mut feedback = None;
        while let Ok(frame) = FEEDBACK_FRAMES.try_receive() {
            feedback = Some(frame);
        }
        while let Ok(sample) = TOF_SAMPLES.try_receive() {
            self.tof_zones = Some(sample.zones);
            self.last_tof_ms = sample.at_ms;
        }
        if imu.is_some() {
            self.last_imu_ms = now_ms();
            self.last_imu = imu;
        }
        if feedback.is_some() {
            self.last_feedback_ms = now_ms();
            self.last_feedback = feedback;
        }
        (imu, feedback)
    }

    /// Total recorded faults across all counters.
    pub fn fault_count(&self) -> u32 {
        let counters = &self.faults.counters;
        counters.imu_timeout
            + counters.mainboard_link_lost
            + counters.tilt_cutoff
            + counters.watchdog_bite
            + counters.battery_critical
            + counters.radio_failsafe
            + counters.crc_failure
    }

    /// Stores a debug setpoint only after explicit operator consent and only
    /// when both axes are inside the normalised range.
    pub fn accept_debug_setpoint(
        &mut self,
        throttle: f32,
        steer: f32,
    ) -> Result<(), SetpointRejection> {
        if !self.operator_enabled {
            return Err(SetpointRejection::NoConsent);
        }
        let throttle = setpoint_axis(throttle).map_err(|_| SetpointRejection::OutOfRange)?;
        let steer = setpoint_axis(steer).map_err(|_| SetpointRejection::OutOfRange)?;
        self.debug_setpoint = Some((throttle, steer));
        self.last_setpoint_ms = now_ms();
        Ok(())
    }

    /// Starts or refreshes a console-armed session.
    ///
    /// The console is an additional authority, not a bypass: gains, consent,
    /// fresh IMU and mainboard evidence and the tilt guard all still apply.
    /// Once armed, each `ARM` is a heartbeat; a gap disarms.
    pub fn console_arm(
        &mut self,
        config: &RobotConfig,
        gains_present: bool,
    ) -> Result<(), ArmRejection> {
        if self.sleeping {
            return Err(ArmRejection::Sleeping);
        }
        if self.console_armed {
            self.console_arm_ms = now_ms();
            return Ok(());
        }
        let now = now_ms();
        let evidence = ArmEvidence {
            state: self.state,
            consent: self.operator_enabled,
            gains_present,
            home_present: self.home_trim_deg.is_some(),
            imu_age_ms: self.imu_age_ms(),
            mainboard_age_ms: now.wrapping_sub(self.last_feedback_ms),
            imu_calibrated: self.imu_calibrated(),
            pitch_rate_deg_s: self.pitch_rate_deg_s(),
            tilt_deg: self
                .last_imu
                .and_then(|sample| radians_to_degrees(sample.pitch_rad).ok())
                .unwrap_or(f32::NAN),
            radio_armed: self.radio_armed,
            mission_armed: self.mission_armed,
            console_armed: false,
        };
        check_start(
            &evidence,
            config.timing.console_arm_timeout_ms as u32,
            config.control.arm_tilt_limit_deg,
            config.control.arm_still_rate_deg_s,
        )?;
        self.console_armed = true;
        self.console_arm_ms = now;
        self.apply(Event::ArmRequest);
        Ok(())
    }

    /// Drops every command when the last authority went away, but keeps the
    /// current state. Cutting the bridges in the middle of a balance leaves
    /// nothing to recover with, so heartbeat loss only removes thrust.
    fn release_setpoints_if_no_authority(&mut self) {
        if self.radio_armed || self.console_armed || self.mission_armed {
            return;
        }
        self.mission_setpoint = None;
        self.radio_setpoint = None;
        self.debug_setpoint = None;
    }

    /// Explicit operator stop. Only a deliberate DISARM may leave BALANCE or
    /// DAMPING for IDLE and de-energise the bridges.
    fn stop_if_no_authority(&mut self) {
        if !self.radio_armed && !self.console_armed && !self.mission_armed {
            self.release_setpoints_if_no_authority();
            self.apply(Event::Disarm);
        }
    }

    /// Explicit console disarm. Other authorities are untouched.
    pub fn console_disarm(&mut self) {
        if self.console_armed {
            self.console_armed = false;
            self.stop_if_no_authority();
        }
    }

    /// Disarms when the console stopped refreshing `ARM`. Returns true on the
    /// edge so the caller can log it once.
    pub fn expire_console_arm(&mut self, timeout_ms: u32) -> bool {
        if !self.console_armed {
            return false;
        }
        if heartbeat_expired(now_ms(), self.console_arm_ms, timeout_ms) {
            self.console_armed = false;
            self.release_setpoints_if_no_authority();
            return true;
        }
        false
    }

    /// Losing the USB link drops every console-granted privilege at once.
    pub fn console_link_lost(&mut self) {
        self.console_armed = false;
        self.release_setpoints_if_no_authority();
        self.operator_enabled = false;
        self.debug_setpoint = None;
        self.motor_demand = None;
    }

    /// Starts or refreshes the web mission-computer arm session. The same
    /// gains, home, fresh-sensor and tilt evidence as the console applies;
    /// the explicit web login plus ARM click is the operator consent.
    pub fn mission_arm(
        &mut self,
        config: &RobotConfig,
        gains_present: bool,
    ) -> Result<(), ArmRejection> {
        if self.sleeping {
            return Err(ArmRejection::Sleeping);
        }
        if self.mission_armed {
            self.mission_arm_ms = now_ms();
            return Ok(());
        }
        let now = now_ms();
        let evidence = ArmEvidence {
            state: self.state,
            consent: true,
            gains_present,
            home_present: self.home_trim_deg.is_some(),
            imu_age_ms: self.imu_age_ms(),
            mainboard_age_ms: now.wrapping_sub(self.last_feedback_ms),
            imu_calibrated: self.imu_calibrated(),
            pitch_rate_deg_s: self.pitch_rate_deg_s(),
            tilt_deg: self
                .last_imu
                .and_then(|sample| radians_to_degrees(sample.pitch_rad).ok())
                .unwrap_or(f32::NAN),
            radio_armed: self.radio_armed,
            mission_armed: false,
            console_armed: self.console_armed,
        };
        check_start(
            &evidence,
            config.timing.mission_authority_window_ms as u32,
            config.control.arm_tilt_limit_deg,
            config.control.arm_still_rate_deg_s,
        )?;
        self.mission_armed = true;
        self.mission_arm_ms = now;
        self.mission_arm_rejection = None;
        self.apply(Event::ArmRequest);
        Ok(())
    }

    /// Releases mission authority. The robot keeps balancing if the radio or
    /// the console still holds it, and also when nothing does: losing the
    /// heartbeat must not cut the bridges mid-balance.
    pub fn release_mission_arm(&mut self) {
        if self.mission_armed {
            self.mission_armed = false;
            self.release_setpoints_if_no_authority();
        }
    }

    /// Disarms when the mission computer stopped refreshing its arm heartbeat.
    pub fn expire_mission_arm(&mut self, timeout_ms: u32) -> bool {
        if !self.mission_armed {
            return false;
        }
        if heartbeat_expired(now_ms(), self.mission_arm_ms, timeout_ms) {
            self.mission_armed = false;
            self.release_setpoints_if_no_authority();
            return true;
        }
        false
    }

    /// True when any authority holds the robot armed.
    pub fn armed(&self) -> bool {
        self.radio_armed || self.console_armed || self.mission_armed
    }

    /// Authority bits carried in mission telemetry.
    pub fn authority_bits(&self) -> u8 {
        let mut bits = 0u8;
        if self.console_armed {
            bits |= 0x01;
        }
        if self.radio_armed {
            bits |= 0x02;
        }
        if self.mission_armed {
            bits |= 0x04;
        }
        bits
    }

    pub fn imu_age_ms(&self) -> u32 {
        now_ms().wrapping_sub(self.last_imu_ms)
    }

    pub fn mainboard_age_ms(&self) -> u32 {
        now_ms().wrapping_sub(self.last_feedback_ms)
    }

    /// Age of the newest ToF frame, or `None` if the sensor never produced one.
    pub fn tof_age_ms(&self) -> Option<u32> {
        self.tof_zones
            .map(|_| now_ms().wrapping_sub(self.last_tof_ms))
    }

    /// True when the newest frame is inside the configured freshness window.
    pub fn tof_fresh(&self, stale_ms: u32) -> bool {
        self.tof_age_ms().is_some_and(|age| age <= stale_ms)
    }

    /// Applies the stop-only forward assist to an arbitrated setpoint.
    ///
    /// The gate runs on the same update as the controller, so the release hold
    /// is measured in controller steps. A stale or missing frame opens the gate:
    /// losing the assist must not stop a balancing robot. `enabled = false`
    /// keeps evaluating the zones for telemetry but returns the setpoint as is.
    pub fn gate_setpoint(&mut self, config: &RobotConfig, throttle: f32, steer: f32) -> (f32, f32) {
        let now = now_ms();
        let zones = self.tof_zones;
        let age = zones.map(|_| now.wrapping_sub(self.last_tof_ms));
        let decision = self.tof_gate.update(
            zones.as_ref().map(|zones| zones.as_slice()),
            age,
            now,
            &config.tof.gate,
        );
        self.tof_distance_mm = decision.distance_mm;
        self.tof_blocked = decision.blocked && config.tof.enabled;
        if config.tof.enabled {
            decision.limit_setpoint(throttle, steer)
        } else {
            (throttle, steer)
        }
    }

    /// Starts or refreshes the open-loop bench motor test.
    ///
    /// The test is not arming and never feeds the balance path, so it is
    /// refused outside `IDLE`, without consent, or whenever the tilt and link
    /// evidence it relies on is missing. Keeping the guard here means the
    /// console cannot invent its own rules.
    pub fn accept_motor_test(
        &mut self,
        throttle: f32,
        steer: f32,
        consent: bool,
        config: &RobotConfig,
    ) -> Result<(), MotorRejection> {
        if self.sleeping {
            return Err(MotorRejection::Sleeping);
        }
        if self.state != State::Idle || self.armed() {
            return Err(MotorRejection::NotIdle);
        }
        if !consent {
            return Err(MotorRejection::NoConsent);
        }
        let now = now_ms();
        let timeout = config.timing.command_timeout_ms as u32;
        let imu = self
            .last_imu
            .filter(|_| now.wrapping_sub(self.last_imu_ms) <= timeout)
            .ok_or(MotorRejection::ImuStale)?;
        let tilt_deg = radians_to_degrees(imu.pitch_rad).map_err(|_| MotorRejection::OutOfRange)?;
        if tilt_deg.abs() > config.limits.tilt_limit_deg {
            return Err(MotorRejection::TiltLimit);
        }
        if self.last_feedback.is_none() || now.wrapping_sub(self.last_feedback_ms) > timeout {
            return Err(MotorRejection::MainboardStale);
        }
        let started_ms = self.motor_demand.map(|demand| demand.started_ms);
        let demand = MotorDemand::new(throttle, steer, now, started_ms)
            .map_err(|_| MotorRejection::OutOfRange)?;
        self.motor_demand = Some(demand);
        Ok(())
    }

    /// Mainboard command for the active bench demand. An expired or unusable
    /// demand disables the drivers and forgets the test, so a lost console can
    /// never leave the wheels energised.
    pub fn motor_output(&mut self) -> MotorOutput {
        let output = bench::output(
            self.motor_demand,
            now_ms(),
            BENCH_SPEED_LIMIT,
            BENCH_HOLD_MS,
            BENCH_SETTLE_MS,
        );
        if !output.enable {
            self.motor_demand = None;
        }
        output
    }

    /// Stops the bench motor test, if one is running.
    pub fn clear_motor_test(&mut self) {
        self.motor_demand = None;
    }

    /// Stores the latest CRSF link statistics sample.
    pub fn note_radio_link(&mut self, link: LinkStatistics) {
        self.radio_link = Some(link);
        self.radio_link_ms = now_ms();
    }

    /// Age of the latest link statistics sample, in milliseconds.
    pub fn radio_link_age_ms(&self) -> u32 {
        now_ms().wrapping_sub(self.radio_link_ms)
    }

    /// Marks a completed receiver UART read and mirrors the decoder's rejection
    /// total. This is what tells an idle receiver from a mis-bauded one.
    pub fn note_radio_rx(&mut self, crc_errors: u32) {
        self.radio_last_rx_ms = Some(now_ms());
        self.radio_crc_errors = u16::try_from(crc_errors).unwrap_or(u16::MAX);
    }

    /// Counts a UART-level receiver error (framing, overrun or break).
    pub fn note_radio_uart_error(&mut self) {
        self.radio_uart_errors = self.radio_uart_errors.saturating_add(1);
    }

    /// Age of the latest receiver UART read, or `None` before any byte arrives.
    pub fn radio_rx_age_ms(&self) -> Option<u32> {
        self.radio_last_rx_ms.map(|at| now_ms().wrapping_sub(at))
    }

    /// Stores the latest radio setpoint and input. Arm authority is granted by
    /// the radio task only after the shared arm self-check accepts the request.
    pub fn note_radio(&mut self, input: RadioInput) {
        let now = now_ms();
        self.radio_setpoint = Some((input.throttle, input.steer));
        self.radio_ms = now;
        self.radio_input = Some(input);
        self.radio_input_ms = now;
        if input.steer != 0.0 || input.throttle != 0.0 {
            self.last_deflection_ms = now;
        }
    }

    /// Age of the latest decoded RC frame, or `None` before the first one.
    pub fn radio_input_age_ms(&self) -> Option<u32> {
        self.radio_input
            .map(|_| now_ms().wrapping_sub(self.radio_input_ms))
    }

    /// Drops radio authority and its setpoint after a link gap. The state is
    /// untouched, so the robot keeps balancing on zero; returning radio input
    /// must pass the arm latch's release window before it can command again.
    pub fn note_radio_loss(&mut self) {
        self.radio_armed = false;
        self.radio_setpoint = None;
    }

    /// Accepts a mission setpoint and arm heartbeat only when the sequence
    /// number is newer. `MissionArm::Release` drops authority but keeps the
    /// robot balancing; only `MissionArm::Stop` may leave BALANCE for IDLE.
    pub fn note_mission(
        &mut self,
        throttle: f32,
        steer: f32,
        sequence: u16,
        arm: MissionArm,
        config: &RobotConfig,
        gains_present: bool,
    ) -> bool {
        let now = now_ms();
        // After a gap longer than the authority window the host is a new
        // session and may restart its sequence at zero; without this reset a
        // service restart would have its frames rejected for up to 65536
        // periods. Frames inside the window still have to advance the sequence.
        let new_session =
            now.wrapping_sub(self.mission_ms) > config.timing.mission_authority_window_ms as u32;
        if !new_session
            && self
                .mission_seq
                .is_some_and(|last| !sequence_is_newer(sequence, last))
        {
            return false;
        }
        self.mission_seq = Some(sequence);
        self.mission_ms = now;
        if self.sleeping {
            // The heartbeat is still consumed so the sequence keeps advancing,
            // but no setpoint survives sleep and ARM is reported as refused.
            self.mission_setpoint = None;
            self.release_mission_arm();
            self.mission_arm_rejection = (arm == MissionArm::Arm).then_some(ArmRejection::Sleeping);
            return true;
        }
        if arm == MissionArm::Stop {
            self.mission_setpoint = None;
            self.motor_demand = None;
            self.mission_arm_rejection = None;
            self.release_mission_arm();
            self.stop_if_no_authority();
            return true;
        }
        self.mission_setpoint = Some((throttle, steer));
        if arm == MissionArm::Arm {
            match self.mission_arm(config, gains_present) {
                Ok(()) => self.mission_arm_rejection = None,
                Err(rejection) => self.mission_arm_rejection = Some(rejection),
            }
        } else {
            self.mission_arm_rejection = None;
            self.release_mission_arm();
            self.mission_setpoint = None;
        }
        true
    }

    /// Applies the documented precedence order to all available sources.
    pub fn select_setpoint(&self, config: &RobotConfig) -> Option<(f32, f32)> {
        if self.sleeping {
            return None;
        }
        let now = now_ms();
        let timeout = config.timing.command_timeout_ms as u32;
        let window = config.timing.mission_authority_window_ms as u32;
        let reassert = config.timing.radio_reassert_ms as u32;

        let radio = self
            .radio_setpoint
            .filter(|_| now.wrapping_sub(self.radio_ms) <= timeout);
        let mission = self
            .mission_setpoint
            .filter(|_| self.mission_armed && now.wrapping_sub(self.mission_ms) <= window);
        let console = self
            .debug_setpoint
            .filter(|_| now.wrapping_sub(self.last_setpoint_ms) <= timeout);
        let reassert_active =
            radio.is_some() && now.wrapping_sub(self.last_deflection_ms) <= reassert;

        match select_source(
            self.armed(),
            mission.is_some(),
            reassert_active,
            console.is_some(),
            radio.is_some(),
        ) {
            SetpointSource::Radio => radio,
            SetpointSource::Mission => mission,
            SetpointSource::Console => console,
            SetpointSource::None => None,
        }
    }

    pub fn note_healthy_cycle(&mut self) {
        self.last_healthy_ms = now_ms();
    }

    pub fn bridge_bytes(&self) -> u32 {
        BRIDGE_BYTES.load(Ordering::Relaxed)
    }
}

impl Default for RuntimeState {
    fn default() -> Self {
        Self::new()
    }
}

pub static RUNTIME: Mutex<CriticalSectionRawMutex, RuntimeState> = Mutex::new(RuntimeState::new());

pub fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}
