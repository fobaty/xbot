//! Small deterministic filters used between sensor samples.

use crate::error::CoreError;
use crate::units::checked;

/// First-order low-pass filter with a caller-supplied coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlphaFilter {
    alpha: f32,
    value: f32,
    initialised: bool,
}

impl AlphaFilter {
    /// Creates a filter. The coefficient must be in `[0, 1]`.
    pub fn new(alpha: f32) -> Result<Self, CoreError> {
        let coefficient = checked(alpha)?;
        if !(0.0..=1.0).contains(&coefficient) {
            return Err(CoreError::OutOfRange);
        }
        Ok(Self {
            alpha: coefficient,
            value: 0.0,
            initialised: false,
        })
    }

    /// Applies one sample and returns the current filtered value.
    pub fn update(&mut self, sample: f32) -> Result<f32, CoreError> {
        self.update_with_alpha(sample, self.alpha)
    }

    /// Applies one sample with a coefficient for this step.
    ///
    /// The balance loop advances on fresh IMU samples, so its step is close to
    /// but not exactly the nominal period. Deriving the coefficient from the
    /// measured `dt` keeps the cutoff independent of that jitter.
    pub fn update_with_alpha(&mut self, sample: f32, alpha: f32) -> Result<f32, CoreError> {
        let sample = checked(sample)?;
        let coefficient = checked(alpha)?;
        if !(0.0..=1.0).contains(&coefficient) {
            return Err(CoreError::OutOfRange);
        }
        if self.initialised {
            self.value += coefficient * (sample - self.value);
        } else {
            self.value = sample;
            self.initialised = true;
        }
        Ok(self.value)
    }

    /// Returns the last filtered value without advancing the filter.
    pub const fn value(&self) -> f32 {
        self.value
    }

    /// Clears the filter state.
    pub fn reset(&mut self) {
        self.value = 0.0;
        self.initialised = false;
    }
}

impl Default for AlphaFilter {
    fn default() -> Self {
        Self {
            alpha: 1.0,
            value: 0.0,
            initialised: false,
        }
    }
}

/// Roll and pitch in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attitude {
    pub roll_rad: f32,
    pub pitch_rad: f32,
}

impl Attitude {
    /// Propagates attitude using gyro rates between fusion samples.
    pub fn propagate(
        self,
        roll_rate_rad_s: f32,
        pitch_rate_rad_s: f32,
        dt_s: f32,
    ) -> Result<Self, CoreError> {
        let roll_rate = checked(roll_rate_rad_s)?;
        let pitch_rate = checked(pitch_rate_rad_s)?;
        let dt = checked(dt_s)?;
        if dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        Ok(Self {
            roll_rad: self.roll_rad + roll_rate * dt,
            pitch_rad: self.pitch_rad + pitch_rate * dt,
        })
    }

    /// Blends a fusion sample into the propagated attitude.
    pub fn blend(self, fused: Self, alpha: f32) -> Result<Self, CoreError> {
        let coefficient = checked(alpha)?;
        if !(0.0..=1.0).contains(&coefficient) {
            return Err(CoreError::OutOfRange);
        }
        Ok(Self {
            roll_rad: self.roll_rad + coefficient * (fused.roll_rad - self.roll_rad),
            pitch_rad: self.pitch_rad + coefficient * (fused.pitch_rad - self.pitch_rad),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alpha_filter_first_sample_is_passthrough() {
        let mut filter = AlphaFilter::new(0.25).unwrap();
        assert_eq!(filter.update(4.0), Ok(4.0));
        assert_eq!(filter.update(8.0), Ok(5.0));
        filter.reset();
        assert_eq!(filter.update(2.0), Ok(2.0));
    }

    #[test]
    fn alpha_filter_accepts_a_per_step_coefficient() {
        let mut filter = AlphaFilter::new(1.0).unwrap();
        assert_eq!(filter.update_with_alpha(4.0, 0.5), Ok(4.0));
        assert_eq!(filter.update_with_alpha(8.0, 0.5), Ok(6.0));
        assert_eq!(
            filter.update_with_alpha(0.0, 1.1),
            Err(CoreError::OutOfRange)
        );
    }

    #[test]
    fn alpha_filter_rejects_bad_coefficients() {
        assert_eq!(AlphaFilter::new(-0.1), Err(CoreError::OutOfRange));
        assert_eq!(AlphaFilter::new(1.1), Err(CoreError::OutOfRange));
        assert_eq!(AlphaFilter::new(f32::NAN), Err(CoreError::NonFiniteValue));
    }

    #[test]
    fn gyro_propagation_matches_analytic_result() {
        let mut attitude = Attitude {
            roll_rad: 0.0,
            pitch_rad: 0.0,
        };
        for _ in 0..10 {
            attitude = attitude.propagate(0.1, -0.2, 0.01).unwrap();
        }
        assert!((attitude.roll_rad - 0.01).abs() < 1e-6);
        assert!((attitude.pitch_rad + 0.02).abs() < 1e-6);
    }

    #[test]
    fn attitude_blend_and_validation() {
        let current = Attitude {
            roll_rad: 0.0,
            pitch_rad: 0.0,
        };
        let fused = Attitude {
            roll_rad: 0.4,
            pitch_rad: 0.8,
        };
        let blended = current.blend(fused, 0.5).unwrap();
        assert!((blended.roll_rad - 0.2).abs() < 1e-6);
        assert!((blended.pitch_rad - 0.4).abs() < 1e-6);
        assert_eq!(
            current.propagate(0.0, 0.0, f32::NAN),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(current.propagate(0.0, 0.0, 0.0), Err(CoreError::OutOfRange));
    }
}
