//! Home pitch calibration.
//!
//! The operator records the chassis angle at its mechanical equilibrium, so
//! every later pitch is measured from that stance. The state machine is
//! I/O-free: the firmware feeds it one filtered IMU sample per fresh attitude
//! and applies the resulting trim itself.
//!
//! Manual capture is gated by the caller to `IDLE`, with the motors off, so the
//! operator can hold the chassis at the wanted stance. Auto capture is an
//! explicit request while balancing and averages every fresh attitude over a
//! continuous window, so the natural standstill sway cancels instead of being
//! sampled only at the instants the wheel correction crosses zero. Window-level
//! spread and mean wheel speed reject motion and oscillation before the trim is
//! applied. The result is applied only after the collection window closes; the
//! caller decides whether the robot is still in a state where that is safe.
//!
//! Routine equilibrium refinement does not repeat that raw-pitch capture.
//! [`HoldController`] owns the explicit zero-command HOLD condition and its
//! bounded ephemeral offset. The offset is never folded into the calibrated
//! home trim; persistent trim changes happen only through `HOME_CMD`.

use crate::config::HoldConfig;
use crate::units::{checked, clamp};

/// Averaging window for a manual capture, about a hundred samples at the IMU
/// rate.
pub const HOME_AVERAGE_MS: u32 = 1_000;
/// Collection window for an explicitly requested auto capture. Two standstill
/// sway cycles at the chassis rate let the mean settle without holding the
/// operator for the full timeout.
pub const HOME_AUTO_WINDOW_MS: u32 = 2_000;
/// Upper bound for either mode, so a forgotten request cannot stay pending.
pub const HOME_TIMEOUT_MS: u32 = 10_000;
/// Samples needed to close a manual capture before the mean is trusted.
pub const HOME_MIN_SAMPLES: u32 = 10;
/// Samples needed in an auto window, about half of the 100 Hz IMU rate over
/// two seconds so a few dropped frames do not reject an otherwise full window.
pub const HOME_AUTO_MIN_SAMPLES: u32 = 100;
/// Maximum pitch spread over an auto window, in degrees.
///
/// The assembled chassis sways by roughly +-2 deg at zero throttle, so the
/// spread rejects falls and large oscillations rather than normal sway.
pub const HOME_AUTO_MAX_STDDEV_DEG: f32 = 4.0;
/// Maximum mean wheel speed over an auto window, in rpm.
///
/// A small slow drift is still a valid standstill to correct; driving and
/// coasting after a release are not.
pub const HOME_AUTO_MAX_MEAN_SPEED_RPM: f32 = 10.0;

/// Requested capture mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomeMode {
    /// Start averaging at once; the operator holds the chassis at the stance.
    Manual,
    /// Average a continuous still window while balancing with centred sticks.
    Auto,
}

impl HomeMode {
    pub const fn code(self) -> u8 {
        match self {
            Self::Manual => 0,
            Self::Auto => 1,
        }
    }

    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Manual),
            1 => Some(Self::Auto),
            _ => None,
        }
    }
}

/// Published capture phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomePhase {
    /// No capture since boot.
    Idle,
    /// A capture is in progress.
    Capturing,
    /// The last capture set the trim.
    Applied,
    /// The last capture was refused.
    Rejected,
}

impl HomePhase {
    pub const fn code(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Capturing => 1,
            Self::Applied => 2,
            Self::Rejected => 3,
        }
    }

    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Idle),
            1 => Some(Self::Capturing),
            2 => Some(Self::Applied),
            3 => Some(Self::Rejected),
            _ => None,
        }
    }
}

/// Why a capture did not produce a trim.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomeReject {
    None,
    /// Manual capture was requested outside `IDLE`.
    NotIdle,
    /// Auto capture was requested outside `BALANCE`.
    NotBalancing,
    /// A capture is already running.
    Busy,
    /// No fresh IMU sample.
    ImuStale,
    /// The measured angle is outside the configured tilt limit.
    TiltLimit,
    /// The auto window was too short, too spread out or never still enough.
    Unstable,
    /// A value was not finite or did not fit the wire format.
    OutOfRange,
    /// A state transition (arm, disarm, tilt or fault) ended the capture.
    Cancelled,
}

impl HomeReject {
    pub const fn code(self) -> u8 {
        match self {
            Self::None => 0,
            Self::NotIdle => 1,
            Self::NotBalancing => 2,
            Self::Busy => 3,
            Self::ImuStale => 4,
            Self::TiltLimit => 5,
            Self::Unstable => 6,
            Self::OutOfRange => 7,
            Self::Cancelled => 8,
        }
    }

    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::None),
            1 => Some(Self::NotIdle),
            2 => Some(Self::NotBalancing),
            3 => Some(Self::Busy),
            4 => Some(Self::ImuStale),
            5 => Some(Self::TiltLimit),
            6 => Some(Self::Unstable),
            7 => Some(Self::OutOfRange),
            8 => Some(Self::Cancelled),
            _ => None,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::NotIdle => "DISARM before manual home",
            Self::NotBalancing => "auto home needs BALANCE",
            Self::Busy => "calibration already running",
            Self::ImuStale => "IMU data is stale",
            Self::TiltLimit => "angle outside the tilt limit",
            Self::Unstable => "standstill was not quiet enough",
            Self::OutOfRange => "angle is not finite",
            Self::Cancelled => "calibration cancelled by a state change",
        }
    }
}

/// One filtered attitude sample fed to the calibration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HomeSample {
    pub pitch_deg: f32,
    pub rate_deg_s: f32,
    /// Measured mean forward wheel speed, rpm. Manual mode ignores it.
    pub speed_rpm: f32,
}

/// I/O-free capture state machine.
#[derive(Clone, Copy, Debug)]
pub struct HomeCalibration {
    mode: HomeMode,
    phase: HomePhase,
    reject: HomeReject,
    started_ms: u32,
    average_since_ms: Option<u32>,
    sum_deg: f32,
    sum_sq_deg: f32,
    sum_speed_rpm: f32,
    samples: u32,
    progress: u8,
}

impl HomeCalibration {
    pub const fn new() -> Self {
        Self {
            mode: HomeMode::Manual,
            phase: HomePhase::Idle,
            reject: HomeReject::None,
            started_ms: 0,
            average_since_ms: None,
            sum_deg: 0.0,
            sum_sq_deg: 0.0,
            sum_speed_rpm: 0.0,
            samples: 0,
            progress: 0,
        }
    }

    pub const fn phase(&self) -> HomePhase {
        self.phase
    }

    pub const fn reject(&self) -> HomeReject {
        self.reject
    }

    pub const fn progress(&self) -> u8 {
        self.progress
    }

    pub const fn mode(&self) -> HomeMode {
        self.mode
    }

    pub const fn is_capturing(&self) -> bool {
        matches!(self.phase, HomePhase::Capturing)
    }

    /// Marks a refusal without starting a capture. A running capture is left
    /// untouched so a second request cannot hide its progress.
    pub fn reject_now(&mut self, reason: HomeReject) {
        if self.is_capturing() {
            return;
        }
        self.phase = HomePhase::Rejected;
        self.reject = reason;
        self.progress = 0;
    }

    /// Aborts a running capture with a reason.
    pub fn abort(&mut self, reason: HomeReject) {
        self.phase = HomePhase::Rejected;
        self.reject = reason;
        self.progress = 0;
        self.average_since_ms = None;
    }

    /// Clears the published status after the caller restored a trim without a
    /// capture. The effective trim itself lives in the runtime, not here.
    pub fn reset_status(&mut self) {
        self.phase = HomePhase::Idle;
        self.reject = HomeReject::None;
        self.progress = 0;
        self.average_since_ms = None;
    }

    /// Starts a capture. `sample` is the attitude at the moment of the request.
    pub fn start(
        &mut self,
        mode: HomeMode,
        now_ms: u32,
        sample: HomeSample,
        tilt_limit_deg: f32,
    ) -> Result<(), HomeReject> {
        if self.is_capturing() {
            return Err(HomeReject::Busy);
        }
        let pitch = checked(sample.pitch_deg).map_err(|_| HomeReject::OutOfRange)?;
        let limit = checked(tilt_limit_deg).map_err(|_| HomeReject::OutOfRange)?;
        if limit <= 0.0 {
            return Err(HomeReject::OutOfRange);
        }
        if pitch.abs() >= limit {
            return Err(HomeReject::TiltLimit);
        }
        self.mode = mode;
        self.phase = HomePhase::Capturing;
        self.reject = HomeReject::None;
        self.started_ms = now_ms;
        self.average_since_ms = Some(now_ms);
        self.sum_deg = 0.0;
        self.sum_sq_deg = 0.0;
        self.sum_speed_rpm = 0.0;
        self.samples = 0;
        self.progress = 0;
        Ok(())
    }

    /// Advances a running capture and returns the trim once the window closes.
    ///
    /// `sample` is `None` when the caller has no fresh attitude; the capture
    /// keeps waiting until its timeout unless the caller aborts it first.
    pub fn poll(
        &mut self,
        now_ms: u32,
        sample: Option<HomeSample>,
        tilt_limit_deg: f32,
    ) -> Option<f32> {
        if !self.is_capturing() {
            return None;
        }
        let limit = match checked(tilt_limit_deg) {
            Ok(limit) if limit > 0.0 => limit,
            _ => {
                self.abort(HomeReject::OutOfRange);
                return None;
            }
        };
        let elapsed = now_ms.wrapping_sub(self.started_ms);
        if elapsed >= HOME_TIMEOUT_MS {
            self.abort(HomeReject::Unstable);
            return None;
        }
        let Some(average_since) = self.average_since_ms else {
            self.abort(HomeReject::OutOfRange);
            return None;
        };
        let window = match self.mode {
            HomeMode::Manual => HOME_AVERAGE_MS,
            HomeMode::Auto => HOME_AUTO_WINDOW_MS,
        };
        let window_elapsed = now_ms.wrapping_sub(average_since);

        if let Some(sample) = sample {
            let pitch = match checked(sample.pitch_deg) {
                Ok(pitch) => pitch,
                Err(_) => {
                    self.abort(HomeReject::OutOfRange);
                    return None;
                }
            };
            if pitch.abs() >= limit {
                self.abort(HomeReject::TiltLimit);
                return None;
            }
            if checked(sample.rate_deg_s).is_err() {
                self.abort(HomeReject::OutOfRange);
                return None;
            }
            let speed_rpm = match checked(sample.speed_rpm) {
                Ok(speed_rpm) => speed_rpm,
                Err(_) => {
                    self.abort(HomeReject::OutOfRange);
                    return None;
                }
            };
            // Auto uses every fresh attitude in the window: the standstill
            // sway is symmetric around equilibrium, while selecting only the
            // low-correction passes biases the mean toward the transient that
            // happened to cross zero. Manual trusts the operator to hold still.
            self.sum_deg += pitch;
            self.sum_sq_deg += pitch * pitch;
            self.sum_speed_rpm += speed_rpm;
            self.samples += 1;
        }
        self.progress = (window_elapsed * 100 / window).min(99) as u8;
        if window_elapsed < window {
            return None;
        }
        let min_samples = match self.mode {
            HomeMode::Manual => HOME_MIN_SAMPLES,
            HomeMode::Auto => HOME_AUTO_MIN_SAMPLES,
        };
        if self.samples < min_samples {
            self.abort(match self.mode {
                HomeMode::Manual => HomeReject::ImuStale,
                HomeMode::Auto => HomeReject::Unstable,
            });
            return None;
        }
        let mean = self.sum_deg / self.samples as f32;
        if checked(mean).is_err() {
            self.abort(HomeReject::OutOfRange);
            return None;
        }
        if self.mode == HomeMode::Auto {
            let variance = (self.sum_sq_deg / self.samples as f32 - mean * mean).max(0.0);
            if !variance.is_finite()
                || variance > HOME_AUTO_MAX_STDDEV_DEG * HOME_AUTO_MAX_STDDEV_DEG
            {
                self.abort(HomeReject::Unstable);
                return None;
            }
            let mean_speed_rpm = self.sum_speed_rpm / self.samples as f32;
            if !mean_speed_rpm.is_finite() || mean_speed_rpm.abs() > HOME_AUTO_MAX_MEAN_SPEED_RPM {
                self.abort(HomeReject::Unstable);
                return None;
            }
        }
        if mean.abs() >= limit {
            self.abort(HomeReject::TiltLimit);
            return None;
        }
        self.phase = HomePhase::Applied;
        self.reject = HomeReject::None;
        self.progress = 100;
        self.average_since_ms = None;
        Some(mean)
    }
}

impl Default for HomeCalibration {
    fn default() -> Self {
        Self::new()
    }
}

/// Explicit zero-command HOLD state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoldState {
    /// No HOLD condition is engaged; the offset is zero unless the controller
    /// has not yet been reset after a session exit.
    Inactive,
    /// Commands are centred and the configured settle time is running.
    Settling,
    /// The settle time elapsed and the bounded compensation can adapt.
    Active,
    /// A command, capture or stale feedback paused adaptation while the
    /// current offset is retained.
    Frozen,
}

/// Inputs for one balance-loop hold evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoldInput {
    pub in_balance: bool,
    pub command_centred: bool,
    pub capture_active: bool,
    pub feedback_fresh: bool,
    /// Latest forward wheel speed, rpm. `None` when no fresh feedback exists.
    pub speed_rpm: Option<f32>,
}

/// Behavior-neutral snapshot published in `HOLD_STATUS` and MOTION.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoldTelemetry {
    pub state: HoldState,
    pub active: bool,
    pub frozen: bool,
    pub at_bound: bool,
    pub offset_deg: f32,
    pub limit_deg: f32,
    pub rollback_count: u32,
}

/// Ephemeral bounded zero-command compensation owned by the balance task.
///
/// The explicit HOLD condition enters after the arbitrated/rate-limited
/// setpoint stays inside the deadband for the configured settle time. While
/// active it averages forward wheel speed over a full window and moves a
/// bounded offset toward zero speed. Commands, captures or stale feedback
/// freeze the offset; leaving `BALANCE` or any fault/trim change during the
/// session rolls a non-zero offset back to zero and increments the counter.
#[derive(Clone, Copy, Debug)]
pub struct HoldController {
    config: HoldConfig,
    state: HoldState,
    offset_deg: f32,
    settle_since_ms: Option<u32>,
    window_since_ms: Option<u32>,
    sum_speed_rpm: f32,
    samples: u32,
    last_window_mean_rpm: Option<f32>,
    at_bound: bool,
    rollback_count: u32,
}

impl HoldController {
    pub const fn new(config: HoldConfig) -> Self {
        Self {
            config,
            state: HoldState::Inactive,
            offset_deg: 0.0,
            settle_since_ms: None,
            window_since_ms: None,
            sum_speed_rpm: 0.0,
            samples: 0,
            last_window_mean_rpm: None,
            at_bound: false,
            rollback_count: 0,
        }
    }

    pub const fn state(&self) -> HoldState {
        self.state
    }

    pub const fn offset_deg(&self) -> f32 {
        self.offset_deg
    }

    pub const fn at_bound(&self) -> bool {
        self.at_bound
    }

    pub const fn rollback_count(&self) -> u32 {
        self.rollback_count
    }

    /// Mean forward speed from the most recently completed window, if any.
    pub const fn last_window_mean_rpm(&self) -> Option<f32> {
        self.last_window_mean_rpm
    }

    pub const fn active(&self) -> bool {
        matches!(self.state, HoldState::Active)
    }

    pub const fn frozen(&self) -> bool {
        matches!(self.state, HoldState::Frozen) || self.at_bound
    }

    pub fn telemetry(&self) -> HoldTelemetry {
        HoldTelemetry {
            state: self.state,
            active: self.active(),
            frozen: self.frozen(),
            at_bound: self.at_bound,
            offset_deg: self.offset_deg,
            limit_deg: self.config.limit_deg,
            rollback_count: self.rollback_count,
        }
    }

    /// Rolls a held or settling offset back to zero. A non-zero offset bumps
    /// the cumulative rollback counter so telemetry can report forced resets.
    pub fn reset(&mut self) {
        if self.offset_deg != 0.0 {
            self.rollback_count = self.rollback_count.saturating_add(1);
        }
        self.offset_deg = 0.0;
        self.at_bound = false;
        self.state = HoldState::Inactive;
        self.settle_since_ms = None;
        self.clear_window();
        self.last_window_mean_rpm = None;
    }

    fn clear_window(&mut self) {
        self.window_since_ms = None;
        self.sum_speed_rpm = 0.0;
        self.samples = 0;
    }

    fn pause(&mut self) {
        self.clear_window();
        self.settle_since_ms = None;
        self.state = HoldState::Frozen;
    }

    /// Advances the explicit HOLD state machine by one balance step.
    pub fn step(&mut self, now_ms: u32, input: HoldInput) -> HoldTelemetry {
        if !input.in_balance {
            self.reset();
            return self.telemetry();
        }
        let fresh_speed = input
            .feedback_fresh
            .then_some(input.speed_rpm)
            .flatten()
            .filter(|speed| checked(*speed).is_ok());
        let eligible = input.command_centred
            && !input.capture_active
            && input.feedback_fresh
            && fresh_speed.is_some();
        if !eligible {
            if self.state == HoldState::Active || self.state == HoldState::Settling {
                self.pause();
            } else {
                self.clear_window();
                self.settle_since_ms = None;
            }
            return self.telemetry();
        }

        match self.state {
            HoldState::Inactive | HoldState::Frozen => {
                self.state = HoldState::Settling;
                self.settle_since_ms = Some(now_ms);
                self.clear_window();
                return self.telemetry();
            }
            HoldState::Settling => {
                let since = self.settle_since_ms.unwrap_or(now_ms);
                if now_ms.wrapping_sub(since) < self.config.settle_ms {
                    return self.telemetry();
                }
                self.state = HoldState::Active;
                self.settle_since_ms = None;
                self.clear_window();
            }
            HoldState::Active => {}
        }

        if self.at_bound {
            self.clear_window();
            return self.telemetry();
        }
        let Some(speed_rpm) = fresh_speed else {
            self.clear_window();
            return self.telemetry();
        };
        let since = match self.window_since_ms {
            Some(since) => since,
            None => {
                self.window_since_ms = Some(now_ms);
                now_ms
            }
        };
        self.sum_speed_rpm += speed_rpm;
        self.samples += 1;
        let elapsed = now_ms.wrapping_sub(since);
        if elapsed < self.config.window_ms {
            return self.telemetry();
        }
        let samples = self.samples;
        let mean = self.sum_speed_rpm / samples as f32;
        self.clear_window();
        let quiet = samples >= self.config.min_samples
            && mean.is_finite()
            && mean.abs() <= self.config.speed_deadband_rpm;
        if samples >= self.config.min_samples && mean.is_finite() {
            self.last_window_mean_rpm = Some(mean);
        }
        if quiet || samples < self.config.min_samples || !mean.is_finite() {
            return self.telemetry();
        }
        let Some(delta) = clamp(
            -self.config.gain_deg_per_rpm_s * mean * (elapsed as f32 / 1000.0),
            -self.config.max_step_deg,
            self.config.max_step_deg,
        )
        .ok() else {
            return self.telemetry();
        };
        let limit = self.config.limit_deg;
        let next = match clamp(self.offset_deg + delta, -limit, limit) {
            Ok(next) => next,
            Err(_) => return self.telemetry(),
        };
        self.offset_deg = next;
        if next.abs() >= limit {
            // A bound is sticky: stop adapting and report it until an exit or
            // fault rolls the offset back to zero.
            self.offset_deg = if next > 0.0 { limit } else { -limit };
            self.at_bound = true;
            self.clear_window();
        }
        self.telemetry()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(pitch_deg: f32, rate_deg_s: f32, speed_rpm: f32) -> HomeSample {
        HomeSample {
            pitch_deg,
            rate_deg_s,
            speed_rpm,
        }
    }

    fn steady(pitch_deg: f32) -> HomeSample {
        sample(pitch_deg, 0.0, 0.0)
    }

    #[test]
    fn manual_capture_averages_the_window_and_applies() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Manual, 0, steady(-1.4), 12.0)
            .unwrap();
        let mut result = None;
        for step in 1..=10 {
            result = calibration.poll(step * 100, Some(steady(-1.4)), 12.0);
        }
        assert!((result.unwrap() + 1.4).abs() < 1e-6);
        assert_eq!(calibration.phase(), HomePhase::Applied);
        assert_eq!(calibration.progress(), 100);
        assert_eq!(calibration.reject(), HomeReject::None);
    }

    #[test]
    fn a_trim_at_or_past_the_tilt_limit_is_refused() {
        let mut calibration = HomeCalibration::new();
        assert_eq!(
            calibration.start(HomeMode::Manual, 0, steady(12.0), 12.0),
            Err(HomeReject::TiltLimit)
        );
        assert!(!calibration.is_capturing());
    }

    #[test]
    fn auto_averages_the_whole_still_window() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(0.5, 20.0, 8.0), 12.0)
            .unwrap();
        // The chassis sways around its equilibrium. Every fresh attitude is
        // part of the mean; the asymmetric sway and speed cancel across cycles.
        let mut result = None;
        for step in 1..=200 {
            let high = step % 2 == 0;
            let sample = if high {
                sample(3.5, 30.0, -6.0)
            } else {
                sample(0.5, 30.0, 6.0)
            };
            result = calibration.poll(step * 10, Some(sample), 12.0);
        }
        assert!((result.unwrap() - 2.0).abs() < 1e-6);
        assert_eq!(calibration.phase(), HomePhase::Applied);
        assert_eq!(calibration.samples, 200);
    }

    #[test]
    fn auto_rejects_a_window_that_spans_an_oscillation() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, steady(-5.0), 12.0)
            .unwrap();
        let mut result = None;
        for step in 1..=200 {
            let pitch = if step % 2 == 0 { -5.0 } else { 5.0 };
            result = calibration.poll(step * 10, Some(steady(pitch)), 12.0);
        }
        assert_eq!(result, None);
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn auto_rejects_driving_speed_in_the_window() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(2.0, 0.0, 12.0), 12.0)
            .unwrap();
        let mut result = None;
        for step in 1..=200 {
            result = calibration.poll(step * 10, Some(sample(2.0, 0.0, 12.0)), 12.0);
        }
        assert_eq!(result, None);
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn auto_needs_enough_samples_in_the_window() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, steady(1.0), 12.0)
            .unwrap();
        for step in 1..=200 {
            let sample = if step <= 50 { Some(steady(1.0)) } else { None };
            calibration.poll(step * 10, sample, 12.0);
        }
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn auto_times_out_when_no_window_close_is_possible() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, steady(1.0), 12.0)
            .unwrap();
        // A caller that never reaches the window boundary must not leave the
        // capture pending forever.
        assert_eq!(
            calibration.poll(HOME_TIMEOUT_MS, Some(steady(1.0)), 12.0),
            None
        );
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn a_second_request_does_not_hide_a_running_capture() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Manual, 0, steady(0.0), 12.0)
            .unwrap();
        assert_eq!(
            calibration.start(HomeMode::Manual, 10, steady(0.0), 12.0),
            Err(HomeReject::Busy)
        );
        assert!(calibration.is_capturing());
        assert_eq!(calibration.reject(), HomeReject::None);
    }

    #[test]
    fn a_window_with_too_few_samples_is_stale() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Manual, 0, steady(0.0), 12.0)
            .unwrap();
        assert_eq!(calibration.poll(1000, None, 12.0), None);
        assert_eq!(calibration.reject(), HomeReject::ImuStale);
        assert_eq!(calibration.phase(), HomePhase::Rejected);
    }

    #[test]
    fn reset_status_clears_a_rejection_without_a_capture() {
        let mut calibration = HomeCalibration::new();
        calibration.reject_now(HomeReject::NotIdle);
        calibration.reset_status();
        assert_eq!(calibration.phase(), HomePhase::Idle);
        assert_eq!(calibration.reject(), HomeReject::None);
        assert_eq!(calibration.progress(), 0);
    }

    #[test]
    fn codes_round_trip_for_the_wire() {
        for mode in [HomeMode::Manual, HomeMode::Auto] {
            assert_eq!(HomeMode::from_code(mode.code()), Some(mode));
        }
        for phase in [
            HomePhase::Idle,
            HomePhase::Capturing,
            HomePhase::Applied,
            HomePhase::Rejected,
        ] {
            assert_eq!(HomePhase::from_code(phase.code()), Some(phase));
        }
        for reject in [
            HomeReject::None,
            HomeReject::NotIdle,
            HomeReject::NotBalancing,
            HomeReject::Busy,
            HomeReject::ImuStale,
            HomeReject::TiltLimit,
            HomeReject::Unstable,
            HomeReject::OutOfRange,
            HomeReject::Cancelled,
        ] {
            assert_eq!(HomeReject::from_code(reject.code()), Some(reject));
        }
    }

    fn hold_config() -> HoldConfig {
        HoldConfig {
            command_deadband: 0.05,
            settle_ms: 500,
            window_ms: 1500,
            min_samples: 40,
            speed_deadband_rpm: 0.5,
            gain_deg_per_rpm_s: 0.02,
            max_step_deg: 0.4,
            limit_deg: 3.0,
        }
    }

    fn step_hold(
        hold: &mut HoldController,
        now: &mut u32,
        centred: bool,
        feedback_fresh: bool,
        speed_rpm: f32,
    ) -> HoldTelemetry {
        *now += 10;
        hold.step(
            *now,
            HoldInput {
                in_balance: true,
                command_centred: centred,
                capture_active: false,
                feedback_fresh,
                speed_rpm: Some(speed_rpm),
            },
        )
    }

    fn enter_hold(hold: &mut HoldController, now: &mut u32) {
        let mut telemetry = hold.telemetry();
        while !telemetry.active {
            telemetry = step_hold(hold, now, true, true, 0.0);
        }
    }

    fn close_window(hold: &mut HoldController, now: &mut u32, speed_rpm: f32) -> HoldTelemetry {
        let mut telemetry = hold.telemetry();
        let start_samples = hold.samples;
        let start_window = hold.window_since_ms;
        while hold.window_since_ms == start_window && hold.samples >= start_samples {
            telemetry = step_hold(hold, now, true, true, speed_rpm);
            if telemetry.at_bound {
                break;
            }
            if hold.window_since_ms.is_none() {
                break;
            }
        }
        telemetry
    }

    #[test]
    fn hold_enters_after_the_settle_time_and_not_before() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        let mut telemetry = step_hold(&mut hold, &mut now, true, true, 0.0);
        assert_eq!(telemetry.state, HoldState::Settling);
        assert!(!telemetry.active);
        while now < 500 {
            telemetry = step_hold(&mut hold, &mut now, true, true, 0.0);
            assert!(!telemetry.active, "entered early at {now} ms");
        }
        telemetry = step_hold(&mut hold, &mut now, true, true, 0.0);
        assert_eq!(telemetry.state, HoldState::Active);
        assert!(telemetry.active);
        assert!(!telemetry.frozen);
        assert!(!telemetry.at_bound);
    }

    #[test]
    fn hold_moves_the_offset_toward_zero_speed_and_respects_step() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        let telemetry = close_window(&mut hold, &mut now, 6.0);
        let expected = -0.02 * (6.0 * 150.0 / 151.0) * 1.5;
        assert!(
            (telemetry.offset_deg - expected).abs() < 1e-4,
            "{telemetry:?}"
        );
        assert!(!telemetry.at_bound);

        let mut fast = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut fast, &mut now);
        let telemetry = close_window(&mut fast, &mut now, 20.0);
        assert!((telemetry.offset_deg + 0.4).abs() < 1e-4);
        assert!(!telemetry.at_bound);
    }

    #[test]
    fn hold_ignores_zero_mean_sway_and_quiet_windows() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        for step in 1..=151 {
            let speed = if step % 2 == 0 { 1.5 } else { -1.5 };
            step_hold(&mut hold, &mut now, true, true, speed);
        }
        assert_eq!(hold.offset_deg(), 0.0);
        assert!(hold
            .last_window_mean_rpm()
            .is_some_and(|mean| mean.abs() < 0.1));

        let telemetry = close_window(&mut hold, &mut now, 0.4);
        assert_eq!(telemetry.offset_deg, 0.0);
        assert!(!telemetry.at_bound);
    }

    #[test]
    fn command_or_stale_feedback_freezes_and_preserves_offset() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        let moved = close_window(&mut hold, &mut now, 6.0).offset_deg;
        assert!(moved < 0.0);

        let command = step_hold(&mut hold, &mut now, false, true, 6.0);
        assert_eq!(command.state, HoldState::Frozen);
        assert!(!command.active);
        assert!(command.frozen);
        assert_eq!(command.offset_deg, moved);

        let stale = step_hold(&mut hold, &mut now, true, false, 6.0);
        assert_eq!(stale.state, HoldState::Frozen);
        assert!(stale.frozen);
        assert_eq!(stale.offset_deg, moved);

        let mut telemetry = step_hold(&mut hold, &mut now, true, true, 0.0);
        assert_eq!(telemetry.state, HoldState::Settling);
        while !telemetry.active {
            telemetry = step_hold(&mut hold, &mut now, true, true, 0.0);
        }
        assert_eq!(hold.offset_deg(), moved);
    }

    #[test]
    fn leaving_balance_rolls_back_to_zero_and_counts_rollbacks() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        close_window(&mut hold, &mut now, 6.0);
        assert!(hold.offset_deg() < 0.0);
        let before = hold.rollback_count();
        hold.step(
            now + 10,
            HoldInput {
                in_balance: false,
                command_centred: true,
                capture_active: false,
                feedback_fresh: true,
                speed_rpm: Some(0.0),
            },
        );
        assert_eq!(hold.state(), HoldState::Inactive);
        assert_eq!(hold.offset_deg(), 0.0);
        assert_eq!(hold.rollback_count(), before + 1);

        // Resetting an already-zero hold is not a rollback event.
        hold.reset();
        assert_eq!(hold.rollback_count(), before + 1);
    }

    #[test]
    fn bound_freezes_at_the_limit_without_extending_until_reset() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        let mut telemetry = hold.telemetry();
        for _ in 0..20 {
            if telemetry.at_bound {
                break;
            }
            telemetry = close_window(&mut hold, &mut now, 20.0);
        }
        assert!(telemetry.at_bound);
        assert!(telemetry.active);
        assert!(telemetry.frozen);
        assert!((telemetry.offset_deg + 3.0).abs() < 1e-5);

        // Further active windows cannot move or extend the bound.
        for _ in 0..10 {
            telemetry = close_window(&mut hold, &mut now, 20.0);
            assert_eq!(telemetry.offset_deg, -3.0);
        }
        // Command pauses the condition but keeps the bound sticky.
        let frozen = step_hold(&mut hold, &mut now, false, true, 0.0);
        assert_eq!(frozen.state, HoldState::Frozen);
        assert!(frozen.frozen);
        assert!(frozen.at_bound);
        assert_eq!(frozen.offset_deg, -3.0);

        hold.reset();
        assert_eq!(hold.offset_deg(), 0.0);
        assert!(!hold.at_bound());
        assert_eq!(hold.rollback_count(), 1);
    }

    #[test]
    fn capture_freezes_and_reset_clears_the_partial_window() {
        let mut hold = HoldController::new(hold_config());
        let mut now = 0;
        enter_hold(&mut hold, &mut now);
        let capture = hold.step(
            now + 10,
            HoldInput {
                in_balance: true,
                command_centred: true,
                capture_active: true,
                feedback_fresh: true,
                speed_rpm: Some(6.0),
            },
        );
        assert!(capture.frozen);
        assert_eq!(hold.window_since_ms, None);
        assert_eq!(hold.samples, 0);
    }
}
