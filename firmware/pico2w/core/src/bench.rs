//! Open-loop motor test for bench work.
//!
//! This is not arming and not balancing: the caller may only use the output
//! while the state machine is idle, and the demand is scaled by a limit from
//! `robot.toml`. Keeping the arithmetic here makes the settle window and the
//! hold timeout host-testable without a mainboard.

use crate::error::CoreError;
use crate::units::setpoint_axis;

/// One operator demand, timestamped so a lost console stops the motors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorDemand {
    /// Normalised throttle in `-1..=1`, scaled by the caller's limit.
    pub throttle: f32,
    /// Normalised differential in `-1..=1`, scaled by the caller's limit.
    pub steer: f32,
    /// When the demand was last refreshed.
    pub at_ms: u32,
    /// When this motor test started, kept across refreshes so the mainboard
    /// sees a single enable edge.
    pub started_ms: u32,
}

/// Mainboard-ready bench command in normalised wheel-speed units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorOutput {
    pub enable: bool,
    pub left: f32,
    pub right: f32,
}

impl MotorOutput {
    pub const DISABLED: Self = Self {
        enable: false,
        left: 0.0,
        right: 0.0,
    };
}

impl MotorDemand {
    /// Validates both axes and stamps the demand. `started_ms` is carried over
    /// from the previous demand so a refreshed hold does not restart the
    /// settle window.
    pub fn new(
        throttle: f32,
        steer: f32,
        now_ms: u32,
        started_ms: Option<u32>,
    ) -> Result<Self, CoreError> {
        Ok(Self {
            throttle: setpoint_axis(throttle)?,
            steer: setpoint_axis(steer)?,
            at_ms: now_ms,
            started_ms: started_ms.unwrap_or(now_ms),
        })
    }
}

/// Scales a fresh demand into per-wheel commands.
///
/// The mainboard only enables its motors while both inputs sit near centre,
/// so the first `settle_ms` of a test enable the drivers with zero command.
/// A demand older than `hold_ms` disables the drivers instead of holding the
/// last value.
pub fn output(
    demand: Option<MotorDemand>,
    now_ms: u32,
    limit: f32,
    hold_ms: u32,
    settle_ms: u32,
) -> MotorOutput {
    let Some(demand) = demand else {
        return MotorOutput::DISABLED;
    };
    let usable = limit.is_finite() && limit > 0.0 && limit <= 1.0;
    if !usable || hold_ms == 0 || settle_ms == 0 || settle_ms > hold_ms {
        return MotorOutput::DISABLED;
    }
    if now_ms.wrapping_sub(demand.at_ms) > hold_ms {
        return MotorOutput::DISABLED;
    }
    if now_ms.wrapping_sub(demand.started_ms) < settle_ms {
        return MotorOutput {
            enable: true,
            left: 0.0,
            right: 0.0,
        };
    }
    // The mainboard runs tank steering, so the two fields are the two wheels
    // directly: throttle drives both, steer adds the differential.
    let left = ((demand.throttle - demand.steer) * limit).clamp(-limit, limit);
    let right = ((demand.throttle + demand.steer) * limit).clamp(-limit, limit);
    MotorOutput {
        enable: true,
        left,
        right,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMIT: f32 = 0.1;
    const HOLD_MS: u32 = 500;
    const SETTLE_MS: u32 = 200;

    fn demand(throttle: f32, steer: f32, at: u32) -> MotorDemand {
        MotorDemand::new(throttle, steer, at, None).expect("valid demand")
    }

    #[test]
    fn absent_demand_keeps_the_drivers_off() {
        assert_eq!(
            output(None, 0, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput::DISABLED
        );
    }

    #[test]
    fn settle_window_enables_with_zero_command() {
        let demand = demand(1.0, 0.0, 1_000);
        assert_eq!(
            output(Some(demand), 1_000, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput {
                enable: true,
                left: 0.0,
                right: 0.0
            }
        );
        assert_eq!(
            output(Some(demand), 1_199, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput {
                enable: true,
                left: 0.0,
                right: 0.0
            }
        );
    }

    #[test]
    fn command_starts_after_the_settle_window() {
        let demand = demand(1.0, 0.0, 1_000);
        assert_eq!(
            output(Some(demand), 1_200, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput {
                enable: true,
                left: LIMIT,
                right: LIMIT
            }
        );
    }

    #[test]
    fn steering_is_differential_and_limited() {
        let left_turn = demand(0.0, -1.0, 0);
        let command = output(Some(left_turn), SETTLE_MS, LIMIT, HOLD_MS, SETTLE_MS);
        assert!((command.left - LIMIT).abs() < f32::EPSILON);
        assert!((command.right + LIMIT).abs() < f32::EPSILON);

        // Full throttle plus full steer would exceed the limit without a clamp.
        let corner = demand(1.0, 1.0, 0);
        let command = output(Some(corner), SETTLE_MS, LIMIT, HOLD_MS, SETTLE_MS);
        assert_eq!(command.left, 0.0);
        assert_eq!(command.right, LIMIT);
    }

    #[test]
    fn refreshing_a_demand_keeps_the_settle_start() {
        let first = demand(0.5, 0.0, 1_000);
        let refreshed = MotorDemand::new(0.5, 0.0, 1_400, Some(first.started_ms))
            .expect("valid refreshed demand");
        assert_eq!(refreshed.started_ms, first.started_ms);
        assert_eq!(
            output(Some(refreshed), 1_400, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput {
                enable: true,
                left: 0.05,
                right: 0.05
            }
        );
    }

    #[test]
    fn a_stale_demand_disables_the_drivers() {
        let demand = demand(1.0, 0.0, 1_000);
        assert_eq!(
            output(Some(demand), 1_000 + HOLD_MS + 1, LIMIT, HOLD_MS, SETTLE_MS),
            MotorOutput::DISABLED
        );
    }

    #[test]
    fn demands_outside_the_normalised_range_are_refused() {
        assert_eq!(
            MotorDemand::new(1.1, 0.0, 0, None),
            Err(CoreError::OutOfRange)
        );
        assert_eq!(
            MotorDemand::new(0.0, -1.1, 0, None),
            Err(CoreError::OutOfRange)
        );
        assert_eq!(
            MotorDemand::new(f32::NAN, 0.0, 0, None),
            Err(CoreError::NonFiniteValue)
        );
    }

    #[test]
    fn an_unusable_configuration_keeps_the_drivers_off() {
        let demand = demand(1.0, 0.0, 0);
        for (limit, hold, settle) in [
            (0.0, HOLD_MS, SETTLE_MS),
            (1.5, HOLD_MS, SETTLE_MS),
            (f32::NAN, HOLD_MS, SETTLE_MS),
            (LIMIT, 0, SETTLE_MS),
            (LIMIT, HOLD_MS, 0),
            (LIMIT, 100, 200),
        ] {
            assert_eq!(
                output(Some(demand), 0, limit, hold, settle),
                MotorOutput::DISABLED,
                "limit {limit} hold {hold} settle {settle}"
            );
        }
    }
}
