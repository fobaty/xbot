//! Home pitch calibration.
//!
//! The operator records the chassis angle at its mechanical equilibrium, so
//! every later pitch is measured from that stance. The state machine is
//! I/O-free: the firmware feeds it one filtered IMU sample per fresh attitude
//! and applies the resulting trim itself.
//!
//! Manual capture is gated by the caller to `IDLE`, with the motors off, so the
//! operator can hold the chassis at the wanted stance. Auto capture runs while
//! balancing and keeps only the samples where the wheel correction is almost
//! zero: those are the moments the chassis passes through its natural
//! equilibrium, so their mean is the angle the motors barely have to correct.
//! The result is applied only after the collection window closes; the caller
//! decides whether the robot is still in a state where that is safe.

use crate::units::checked;

/// Averaging window for a manual capture, about a hundred samples at the IMU
/// rate.
pub const HOME_AVERAGE_MS: u32 = 1_000;
/// Collection window for auto capture. Long enough to include several low
/// correction passes without holding the operator for a full timeout.
pub const HOME_AUTO_WINDOW_MS: u32 = 3_000;
/// Upper bound for either mode, so a forgotten request cannot stay pending.
pub const HOME_TIMEOUT_MS: u32 = 10_000;
/// Pitch rate below which a pass counts as a low-correction sample, degrees/s.
pub const HOME_STILL_RATE_DEG_S: f32 = 8.0;
/// Normalised wheel command below which auto mode treats the robot as
/// balanced.
pub const HOME_STILL_EFFORT: f32 = 0.05;
/// An auto capture with fewer low-correction samples is rejected.
pub const HOME_MIN_SAMPLES: u32 = 10;
/// Maximum spread of the low-correction samples in auto mode, in degrees.
///
/// A trim is a single equilibrium angle. An oscillation that only briefly
/// crosses near-zero wheel command can still produce enough samples while
/// spanning both extremes; rejecting that spread keeps the baseline instead
/// of applying the oscillation's midpoint.
pub const HOME_MAX_STDDEV_DEG: f32 = 3.0;

/// Requested capture mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomeMode {
    /// Start averaging at once; the operator holds the chassis at the stance.
    Manual,
    /// Collect the passes where the wheels barely correct.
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
    /// Auto never saw enough low-correction samples.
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
            Self::Unstable => "not enough low-correction samples",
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
    /// Normalised wheel command; zero means the controller is not correcting.
    /// Manual mode ignores it.
    pub effort: f32,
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
            let rate = match checked(sample.rate_deg_s) {
                Ok(rate) => rate,
                Err(_) => {
                    self.abort(HomeReject::OutOfRange);
                    return None;
                }
            };
            let effort = match checked(sample.effort) {
                Ok(effort) => effort,
                Err(_) => {
                    self.abort(HomeReject::OutOfRange);
                    return None;
                }
            };
            // Manual trusts the operator to hold the chassis. Auto keeps only
            // the passes where the controller is barely working, because those
            // are the moments the chassis is at its natural equilibrium.
            let use_sample = match self.mode {
                HomeMode::Manual => true,
                HomeMode::Auto => {
                    effort.abs() <= HOME_STILL_EFFORT && rate.abs() <= HOME_STILL_RATE_DEG_S
                }
            };
            if use_sample {
                self.sum_deg += pitch;
                self.sum_sq_deg += pitch * pitch;
                self.samples += 1;
            }
        }
        self.progress = (window_elapsed * 100 / window).min(99) as u8;
        if window_elapsed < window {
            return None;
        }
        if self.samples < HOME_MIN_SAMPLES {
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
            if !variance.is_finite() || variance > HOME_MAX_STDDEV_DEG * HOME_MAX_STDDEV_DEG {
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

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(pitch_deg: f32, rate_deg_s: f32, effort: f32) -> HomeSample {
        HomeSample {
            pitch_deg,
            rate_deg_s,
            effort,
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
    fn auto_averages_only_the_low_correction_passes() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(2.0, 20.0, 0.5), 12.0)
            .unwrap();
        // Half the passes are under correction and must be ignored; the low
        // correction pitch is the equilibrium the motors barely fight.
        let mut result = None;
        for step in 1..=30 {
            let sample = if step % 2 == 0 {
                sample(2.0, 0.5, 0.01)
            } else {
                sample(4.0, 10.0, 0.5)
            };
            result = calibration.poll(step * 100, Some(sample), 12.0);
        }
        assert!((result.unwrap() - 2.0).abs() < 1e-6);
        assert_eq!(calibration.phase(), HomePhase::Applied);
        assert_eq!(calibration.samples, 15);
    }

    #[test]
    fn auto_rejects_a_window_that_spans_an_oscillation() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(-5.0, 0.5, 0.01), 12.0)
            .unwrap();
        let mut result = None;
        for step in 1..=30 {
            let pitch = if step % 2 == 0 { -5.0 } else { 5.0 };
            result = calibration.poll(step * 100, Some(sample(pitch, 0.5, 0.01)), 12.0);
        }
        assert_eq!(result, None);
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn auto_needs_enough_low_correction_samples() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(1.0, 20.0, 0.4), 12.0)
            .unwrap();
        for step in 1..=30 {
            calibration.poll(step * 100, Some(sample(1.0, 20.0, 0.4)), 12.0);
        }
        assert_eq!(calibration.phase(), HomePhase::Rejected);
        assert_eq!(calibration.reject(), HomeReject::Unstable);
    }

    #[test]
    fn auto_times_out_when_no_window_close_is_possible() {
        let mut calibration = HomeCalibration::new();
        calibration
            .start(HomeMode::Auto, 0, sample(1.0, 0.0, 0.0), 12.0)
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
}
