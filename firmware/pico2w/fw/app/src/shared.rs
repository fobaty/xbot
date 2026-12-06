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
use embassy_time::Instant;
use heapless::{String, Vec as HeaplessVec};
use xbot_core::arm::{check_start, heartbeat_expired, ArmEvidence, ArmRejection};
use xbot_core::bench::{self, MotorDemand, MotorOutput};
use xbot_core::config::RobotConfig;
use xbot_core::control::SpeedBalanceConfig;
use xbot_core::protocol::sequence_is_newer;
use xbot_core::state::{transition, Event, Fault, FaultCode, FaultLog, State};
use xbot_core::units::{home_relative_pitch, radians_to_degrees, setpoint_axis};
use xbot_fw_codec::arbitration::{select_source, SetpointSource};
use xbot_fw_codec::imu::ImuSample;
use xbot_fw_codec::mainboard::{Command, Feedback};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// Why a bench motor demand was refused, so the console can answer precisely.
pub enum MotorRejection {
    /// The state machine is not `IDLE`.
    NotIdle,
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
pub static TELEMETRY_TX: Channel<CriticalSectionRawMutex, ([u8; 128], usize), 4> = Channel::new();

/// Raw byte count from the right-cable debug bridge. The wire semantics are
/// not defined in `docs/protocol.md`, so no frame is inferred here.
pub static BRIDGE_BYTES: AtomicU32 = AtomicU32::new(0);

pub struct RuntimeState {
    pub state: State,
    pub faults: FaultLog<FAULT_LOG_CAPACITY>,
    pub last_healthy_ms: u32,
    pub last_imu_ms: u32,
    pub last_feedback_ms: u32,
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
    /// Open-loop bench demand, never used outside `IDLE`.
    pub motor_demand: Option<MotorDemand>,
    /// Latest samples retained for deferred console telemetry.
    pub last_imu: Option<ImuSample>,
    pub last_feedback: Option<Feedback>,
    /// Radio intent: only the transmitter can arm, and its setpoints are
    /// latest-value with an explicit reassert window.
    pub radio_setpoint: Option<(f32, f32)>,
    pub radio_ms: u32,
    pub radio_armed: bool,
    pub last_deflection_ms: u32,
    /// Mission setpoints, accepted only with a newer sequence number.
    pub mission_setpoint: Option<(f32, f32)>,
    pub mission_ms: u32,
    pub mission_seq: Option<u16>,
    /// Bit mask of structured console telemetry sections.
    pub telemetry_sections: u8,
    pub log_stream: bool,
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

impl RuntimeState {
    pub const fn new() -> Self {
        Self {
            state: State::Boot,
            faults: FaultLog::new(),
            last_healthy_ms: 0,
            last_imu_ms: 0,
            last_feedback_ms: 0,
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
            motor_demand: None,
            last_imu: None,
            last_feedback: None,
            radio_setpoint: None,
            radio_ms: 0,
            radio_armed: false,
            last_deflection_ms: 0,
            mission_setpoint: None,
            mission_ms: 0,
            mission_seq: None,
            telemetry_sections: 0,
            log_stream: false,
        }
    }

    pub fn apply(&mut self, event: Event) -> State {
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

    /// Installs a bench gain override; it takes effect at the next arm.
    pub fn set_tune(&mut self, config: SpeedBalanceConfig) {
        self.tune = Some(config);
    }

    /// Drops the bench override and returns to the compiled gains.
    pub fn clear_tune(&mut self) {
        self.tune = None;
    }

    /// Latest IMU and feedback values, dropping anything older in the queue.
    ///
    /// `pitch_trim_deg` moves the IMU pitch into the balance frame once, at
    /// ingestion, so the controller, the tilt guard, the arming gate and the
    /// console all see the same home-relative angle.
    pub fn drain_inputs(
        &mut self,
        pitch_trim_deg: Option<f32>,
    ) -> (Option<ImuSample>, Option<Feedback>) {
        let mut imu = None;
        while let Ok(sample) = IMU_SAMPLES.try_receive() {
            imu = Some(sample);
        }
        if let (Some(sample), Some(trim)) = (imu.as_mut(), pitch_trim_deg) {
            if let Ok(relative) = home_relative_pitch(sample.pitch_rad, trim) {
                sample.pitch_rad = relative;
            }
        }
        let mut feedback = None;
        while let Ok(frame) = FEEDBACK_FRAMES.try_receive() {
            feedback = Some(frame);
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
            + counters.charger_interlock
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
        if self.console_armed {
            self.console_arm_ms = now_ms();
            return Ok(());
        }
        let now = now_ms();
        let evidence = ArmEvidence {
            state: self.state,
            consent: self.operator_enabled,
            gains_present,
            home_present: config.control.pitch_trim_deg.is_some(),
            imu_age_ms: self.imu_age_ms(),
            mainboard_age_ms: now.wrapping_sub(self.last_feedback_ms),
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
            config.limits.tilt_limit_deg,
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
        if self.mission_armed {
            self.mission_arm_ms = now_ms();
            return Ok(());
        }
        let now = now_ms();
        let evidence = ArmEvidence {
            state: self.state,
            consent: true,
            gains_present,
            home_present: config.control.pitch_trim_deg.is_some(),
            imu_age_ms: self.imu_age_ms(),
            mainboard_age_ms: now.wrapping_sub(self.last_feedback_ms),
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
            config.limits.tilt_limit_deg,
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
        config: &RobotConfig,
    ) -> Result<(), MotorRejection> {
        if self.state != State::Idle {
            return Err(MotorRejection::NotIdle);
        }
        if !self.operator_enabled {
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

    /// Stores the latest radio intent and the arm request from the transmitter.
    pub fn note_radio(&mut self, throttle: f32, steer: f32, arm_request: bool) {
        let now = now_ms();
        self.radio_setpoint = Some((throttle, steer));
        self.radio_ms = now;
        self.radio_armed = arm_request;
        if steer != 0.0 || throttle != 0.0 {
            self.last_deflection_ms = now;
        }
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
        if arm == MissionArm::Stop {
            self.mission_setpoint = None;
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
