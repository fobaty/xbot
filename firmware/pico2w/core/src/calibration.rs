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
//! [`EquilibriumHold`] learns a residual trim correction from zero-command wheel
//! speed and offers it for a neutral fold into the stored trim once the drift
//! is significant and a quiet window confirms it.

use crate::units::{checked, clamp};

/// Averaging window for a manual capture, about a hundred samples at the IMU
/// rate.
pub const HOME_AVERAGE_MS: u32 = 1_000;
/// Collection window for an explicitly requested auto capture. Two standstill
/// sway cycles at the chassis rate let the mean settle without holding the
/// operator for the full timeout.
pub const HOME_AUTO_WINDOW_MS: u32 = 2_000;
/// Normalised throttle or steer below which the sticks count as centred.
pub const HOME_AUTO_ZERO_COMMAND: f32 = 0.05;
/// Upper bound for either mode, so a forgotten request cannot stay pending.
pub const HOME_TIMEOUT_MS: u32 = 10_000;
/// Samples needed to close a manual capture before the mean is trusted.
pub const HOME_MIN_SAMPLES: u32 = 10;
/// Samples needed in an auto window, about half of the 100 Hz IMU rate over
/// two seconds so a few dropped frames do not reject an otherwise full window.
pub const HOME_AUTO_MIN_SAMPLES: u32 = 100;
/// Hold-offset magnitude that is folded into the RAM home trim.
///
/// Folding is neutral to the controller: the effective trim is unchanged, so
/// the offset already proven by zero-command speed evidence simply becomes the
/// stored trim instead of a fresh noisy pitch capture. The threshold keeps
/// sub-noise corrections ephemeral and only rewrites the trim when the
/// equilibrium has drifted noticeably.
pub const HOME_AUTO_FOLD_MIN_DEG: f32 = 0.20;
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

/// Continuous zero-command time before the equilibrium hold adapts.
///
/// The standstill speed loop runs at 40 % gain, so a residual trim error turns
/// into a larger creep than at the old full gain. A shorter window keeps the
/// hold responsive enough to cancel that creep before auto-home can capture
/// the standstill, while still spanning more than one sway cycle.
pub const HOLD_WINDOW_MS: u32 = 1_500;
/// Fresh wheel-speed samples needed to close a hold window.
pub const HOLD_MIN_SAMPLES: u32 = 40;
/// Mean wheel speed below which the hold leaves its trim offset alone, rpm.
///
/// The 1.5 s window averages standstill sway to a fraction of an rpm; a lower
/// deadband keeps a small trim bias from settling into a visible slow pull.
pub const HOLD_SPEED_DEADBAND_RPM: f32 = 0.5;
/// Gain from mean zero-command speed to effective trim, degrees per rpm-second.
///
/// Keeps the per-window loop gain below one with the 40 % standstill speed
/// loop; it corrects the residual P-only speed-loop offset without chasing the
/// standstill sway or winding up like the speed integral.
pub const HOLD_GAIN_DEG_PER_RPM_S: f32 = 0.02;
/// Maximum trim change from one hold window, in degrees.
pub const HOLD_MAX_STEP_DEG: f32 = 0.4;
/// Bound on the ephemeral hold trim offset from the home trim, in degrees.
pub const HOLD_TRIM_LIMIT_DEG: f32 = 3.0;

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

    /// Records a RAM trim refined from the equilibrium hold instead of a new
    /// pitch capture. A running capture is left untouched.
    pub fn record_hold_fold(&mut self) {
        if self.is_capturing() {
            return;
        }
        self.mode = HomeMode::Auto;
        self.phase = HomePhase::Applied;
        self.reject = HomeReject::None;
        self.progress = 100;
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

/// Ephemeral zero-command trim adaptation.
///
/// While balancing with centred sticks the outer speed loop is proportional, so
/// a small home-trim error turns into a steady creep. This averages wheel speed
/// over a full standstill window and moves a bounded trim offset toward the
/// angle that gives zero mean speed. The offset is separate from the calibrated
/// home trim, is frozen whenever a command or capture is active, and the caller
/// resets it when the armed session ends.
#[derive(Clone, Copy, Debug)]
pub struct EquilibriumHold {
    offset_deg: f32,
    window_since_ms: Option<u32>,
    sum_speed_rpm: f32,
    samples: u32,
    last_window_mean_rpm: Option<f32>,
}

impl EquilibriumHold {
    pub const fn new() -> Self {
        Self {
            offset_deg: 0.0,
            window_since_ms: None,
            sum_speed_rpm: 0.0,
            samples: 0,
            last_window_mean_rpm: None,
        }
    }

    pub const fn offset_deg(&self) -> f32 {
        self.offset_deg
    }

    /// Mean forward speed from the most recently completed window, if any.
    pub const fn last_window_mean_rpm(&self) -> Option<f32> {
        self.last_window_mean_rpm
    }

    /// True when the last completed window was inside the hold deadband.
    pub fn last_window_quiet(&self) -> bool {
        self.last_window_mean_rpm
            .is_some_and(|mean| mean.is_finite() && mean.abs() <= HOLD_SPEED_DEADBAND_RPM)
    }

    /// Offset that is ready to fold into the home trim.
    ///
    /// The hold must have accumulated at least `min_deg` and completed a quiet
    /// window, so the fold only commits a correction already confirmed by zero
    /// mean wheel speed. Folding leaves the effective trim unchanged.
    pub fn fold_ready(&self, min_deg: f32) -> Option<f32> {
        if self.offset_deg.is_finite()
            && self.offset_deg.abs() >= min_deg
            && self.last_window_quiet()
        {
            Some(self.offset_deg)
        } else {
            None
        }
    }

    /// Drops the learned offset and any partial window.
    pub fn reset(&mut self) {
        self.offset_deg = 0.0;
        self.pause();
    }

    /// Clears a partial window while holding the current offset.
    pub fn pause(&mut self) {
        self.clear_window();
        self.last_window_mean_rpm = None;
    }

    fn clear_window(&mut self) {
        self.window_since_ms = None;
        self.sum_speed_rpm = 0.0;
        self.samples = 0;
    }

    /// Adds one fresh wheel-speed sample and returns the new offset when a
    /// complete window adjusted it.
    pub fn update(&mut self, now_ms: u32, speed_rpm: f32) -> Option<f32> {
        let speed = match checked(speed_rpm) {
            Ok(speed) => speed,
            Err(_) => {
                self.pause();
                return None;
            }
        };
        let since = match self.window_since_ms {
            Some(since) => since,
            None => {
                self.window_since_ms = Some(now_ms);
                now_ms
            }
        };
        self.sum_speed_rpm += speed;
        self.samples += 1;
        let elapsed = now_ms.wrapping_sub(since);
        if elapsed < HOLD_WINDOW_MS {
            return None;
        }
        let samples = self.samples;
        let mean = self.sum_speed_rpm / samples as f32;
        self.clear_window();
        let quiet = samples >= HOLD_MIN_SAMPLES
            && mean.is_finite()
            && mean.abs() <= HOLD_SPEED_DEADBAND_RPM;
        if samples >= HOLD_MIN_SAMPLES && mean.is_finite() {
            self.last_window_mean_rpm = Some(mean);
        }
        if quiet || samples < HOLD_MIN_SAMPLES || !mean.is_finite() {
            return None;
        }
        let delta = clamp(
            -HOLD_GAIN_DEG_PER_RPM_S * mean * (elapsed as f32 / 1000.0),
            -HOLD_MAX_STEP_DEG,
            HOLD_MAX_STEP_DEG,
        )
        .ok()?;
        let previous = self.offset_deg;
        let next = clamp(previous + delta, -HOLD_TRIM_LIMIT_DEG, HOLD_TRIM_LIMIT_DEG).ok()?;
        self.offset_deg = next;
        if (next - previous).abs() > 0.0 {
            Some(next)
        } else {
            None
        }
    }
}

impl Default for EquilibriumHold {
    fn default() -> Self {
        Self::new()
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

    const HOLD_STEP_MS: u32 = 10;
    const HOLD_WINDOW_STEPS: u32 = HOLD_WINDOW_MS / HOLD_STEP_MS;

    fn close_hold_window(
        hold: &mut EquilibriumHold,
        now_ms: &mut u32,
        speed_rpm: f32,
    ) -> Option<f32> {
        let mut adjusted = None;
        for _ in 0..=HOLD_WINDOW_STEPS {
            *now_ms += HOLD_STEP_MS;
            adjusted = hold.update(*now_ms, speed_rpm);
        }
        adjusted
    }

    #[test]
    fn hold_moves_the_trim_toward_zero_speed() {
        let mut hold = EquilibriumHold::new();
        let mut now = 0;
        let adjusted = close_hold_window(&mut hold, &mut now, 6.0).unwrap();
        let expected = -HOLD_GAIN_DEG_PER_RPM_S * 6.0 * (HOLD_WINDOW_MS as f32 / 1000.0);
        assert!((adjusted - expected).abs() < 1e-5, "{adjusted}");
        assert!((hold.offset_deg() - expected).abs() < 1e-5);
        assert!(!hold.last_window_quiet());

        let mut fast = EquilibriumHold::new();
        let mut now = 0;
        let adjusted = close_hold_window(&mut fast, &mut now, 20.0).unwrap();
        // Positive forward speed lowers the effective trim so the speed loop
        // leans back; the offset is capped to one step per window.
        assert_eq!(adjusted, -HOLD_MAX_STEP_DEG);
        assert!((fast.offset_deg() + HOLD_MAX_STEP_DEG).abs() < 1e-6);

        let mut reverse = EquilibriumHold::new();
        let mut now = 0;
        close_hold_window(&mut reverse, &mut now, -6.0);
        assert!((reverse.offset_deg() - expected.abs()).abs() < 1e-5);
    }

    #[test]
    fn hold_ignores_incomplete_windows_and_zero_mean_sway() {
        let mut hold = EquilibriumHold::new();
        for step in 1..HOLD_WINDOW_STEPS {
            assert_eq!(hold.update(step * HOLD_STEP_MS, 25.0), None);
        }
        assert_eq!(hold.offset_deg(), 0.0);
        assert_eq!(hold.last_window_mean_rpm(), None);
        hold.pause();

        // Zero-mean standstill sway and a tiny creep inside the deadband stay
        // quiet and do not rewrite the offset or request a trim fold.
        let mut hold = EquilibriumHold::new();
        let mut adjusted = None;
        for step in 1..=HOLD_WINDOW_STEPS + 1 {
            let speed = if step % 2 == 0 { 1.5 } else { -1.5 };
            adjusted = hold.update(step * HOLD_STEP_MS, speed);
        }
        assert_eq!(adjusted, None);
        assert_eq!(hold.offset_deg(), 0.0);
        assert!(hold.last_window_mean_rpm().unwrap().abs() < 0.05);
        assert!(hold.last_window_quiet());
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), None);

        let mut now = (HOLD_WINDOW_STEPS + 1) * HOLD_STEP_MS;
        assert_eq!(close_hold_window(&mut hold, &mut now, 0.4), None);
        assert_eq!(hold.offset_deg(), 0.0);
        assert!(hold.last_window_quiet());

        close_hold_window(&mut hold, &mut now, 1.5);
        assert!(hold.offset_deg().abs() < HOME_AUTO_FOLD_MIN_DEG);
        assert!(!hold.last_window_quiet());

        hold.pause();
        assert_eq!(hold.last_window_mean_rpm(), None);
        assert!(!hold.last_window_quiet());
    }

    #[test]
    fn hold_corrects_slow_creep_above_the_deadband() {
        let mut hold = EquilibriumHold::new();
        let mut now = 0;
        let adjusted = close_hold_window(&mut hold, &mut now, 1.0).unwrap();
        let expected = -HOLD_GAIN_DEG_PER_RPM_S * 1.0 * (HOLD_WINDOW_MS as f32 / 1000.0);
        assert!((adjusted - expected).abs() < 1e-5, "{adjusted} {expected}");
        assert!(!hold.last_window_quiet());
    }

    #[test]
    fn hold_fold_needs_threshold_and_a_quiet_confirmation() {
        let mut hold = EquilibriumHold::new();
        let mut now = 0;
        let mut offset = 0.0;
        for _ in 0..7 {
            if let Some(adjusted) = close_hold_window(&mut hold, &mut now, 1.0) {
                offset = adjusted;
            }
        }
        assert!(offset <= -HOME_AUTO_FOLD_MIN_DEG);
        assert!(!hold.last_window_quiet());
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), None);

        assert_eq!(close_hold_window(&mut hold, &mut now, 0.0), None);
        assert!(hold.last_window_quiet());
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), Some(offset));

        // Folding is neutral: trim + offset before equals the folded trim with
        // an empty offset afterward.
        let trim = 0.81;
        let effective_before = trim + hold.offset_deg();
        let folded = trim + hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG).unwrap();
        hold.reset();
        let effective_after = folded + hold.offset_deg();
        assert!((effective_before - effective_after).abs() < 1e-5);
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), None);
    }

    #[test]
    fn hold_fold_ignores_sub_threshold_noise() {
        let mut hold = EquilibriumHold::new();
        let mut now = 0;
        let adjusted = close_hold_window(&mut hold, &mut now, 1.0).unwrap();
        assert!(adjusted.abs() < HOME_AUTO_FOLD_MIN_DEG);
        assert_eq!(close_hold_window(&mut hold, &mut now, 0.0), None);
        assert!(hold.last_window_quiet());
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), None);
    }

    #[test]
    fn hold_does_not_fold_zero_mean_sway_into_trim() {
        let mut hold = EquilibriumHold::new();
        let mut now = 0;
        for _ in 0..10 {
            for step in 0..=HOLD_WINDOW_STEPS {
                now += HOLD_STEP_MS;
                let speed = if step % 2 == 0 { 4.0 } else { -4.0 };
                assert_eq!(hold.update(now, speed), None);
            }
        }
        assert_eq!(hold.offset_deg(), 0.0);
        assert_eq!(hold.fold_ready(HOME_AUTO_FOLD_MIN_DEG), None);
    }

    #[test]
    fn record_hold_fold_updates_status_but_not_a_running_capture() {
        let mut calibration = HomeCalibration::new();
        calibration.record_hold_fold();
        assert_eq!(calibration.phase(), HomePhase::Applied);
        assert_eq!(calibration.mode(), HomeMode::Auto);
        assert_eq!(calibration.progress(), 100);
        assert_eq!(calibration.reject(), HomeReject::None);

        let mut running = HomeCalibration::new();
        running
            .start(HomeMode::Manual, 0, steady(0.0), 12.0)
            .unwrap();
        running.record_hold_fold();
        assert!(running.is_capturing());
        assert_eq!(running.mode(), HomeMode::Manual);
    }

    #[test]
    fn hold_clamps_at_the_limit_and_resets_to_zero() {
        let mut hold = EquilibriumHold::new();
        for step in 1..=10_000 {
            hold.update(step * HOLD_STEP_MS, 20.0);
        }
        assert!((hold.offset_deg() + HOLD_TRIM_LIMIT_DEG).abs() < 1e-6);
        hold.pause();
        assert!((hold.offset_deg() + HOLD_TRIM_LIMIT_DEG).abs() < 1e-6);
        assert_eq!(hold.last_window_mean_rpm(), None);
        hold.reset();
        assert_eq!(hold.offset_deg(), 0.0);
    }
}
