//! Radio channel mapping and deadband handling for the mission computer.

use xbot_core::error::CoreError;
use xbot_core::protocol::{normalise_channel, CRSF_CHANNEL_COUNT};
use xbot_core::units::checked;

/// Mapping of CRSF channels to normalized controls. Assignments from
/// `docs/protocol.md` remain unverified until binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChannelMap {
    pub steering: usize,
    pub throttle: usize,
    pub arm: usize,
    pub mode: usize,
    pub rate_limit: usize,
    pub center: u16,
    pub half_span: u16,
}

/// Setpoints proposed by the mission computer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setpoint {
    pub throttle: f32,
    pub steer: f32,
    pub armed: bool,
}

/// Applies a symmetric deadband without introducing a discontinuity at zero.
pub fn apply_deadband(value: f32, deadband: f32) -> Result<f32, CoreError> {
    let value = checked(value)?;
    if !(0.0..=1.0).contains(&deadband) {
        return Err(CoreError::InvalidConfiguration);
    }
    if value.abs() <= deadband {
        Ok(0.0)
    } else if value > 0.0 {
        Ok(value - deadband)
    } else {
        Ok(value + deadband)
    }
}

/// Converts raw CRSF channels into a normalized setpoint proposal.
pub fn map_channels(
    channels: &[u16; CRSF_CHANNEL_COUNT],
    map: &ChannelMap,
    deadband: f32,
) -> Result<Setpoint, CoreError> {
    for index in [
        map.steering,
        map.throttle,
        map.arm,
        map.mode,
        map.rate_limit,
    ] {
        if index >= CRSF_CHANNEL_COUNT {
            return Err(CoreError::InvalidConfiguration);
        }
    }
    if !(0.0..=1.0).contains(&deadband) {
        return Err(CoreError::InvalidConfiguration);
    }
    let steering = normalise_channel(channels[map.steering], map.center, map.half_span)?;
    let throttle = normalise_channel(channels[map.throttle], map.center, map.half_span)?;
    let arm = normalise_channel(channels[map.arm], map.center, map.half_span)?;
    Ok(Setpoint {
        steer: apply_deadband(steering, deadband)?,
        throttle: apply_deadband(throttle, deadband)?,
        armed: arm > 0.5,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map() -> ChannelMap {
        ChannelMap {
            steering: 0,
            throttle: 1,
            arm: 2,
            mode: 3,
            rate_limit: 4,
            center: 992,
            half_span: 819,
        }
    }

    #[test]
    fn centered_sticks_produce_zero_setpoints() {
        let channels = [992u16; CRSF_CHANNEL_COUNT];
        let setpoint = map_channels(&channels, &map(), 0.15).unwrap();
        assert_eq!(setpoint.steer, 0.0);
        assert_eq!(setpoint.throttle, 0.0);
        assert!(!setpoint.armed);
    }

    #[test]
    fn arm_channel_above_half_scale_sets_armed_flag() {
        let mut channels = [992u16; CRSF_CHANNEL_COUNT];
        channels[2] = 1811;
        let setpoint = map_channels(&channels, &map(), 0.15).unwrap();
        assert!(setpoint.armed);
    }

    #[test]
    fn deadband_suppresses_small_deflections() {
        assert_eq!(apply_deadband(0.1, 0.15), Ok(0.0));
        assert_eq!(apply_deadband(-0.1, 0.15), Ok(0.0));
        let positive = apply_deadband(0.5, 0.15).unwrap();
        let negative = apply_deadband(-0.5, 0.15).unwrap();
        assert!((positive - 0.35).abs() < 1e-6);
        assert!((negative + 0.35).abs() < 1e-6);
    }

    #[test]
    fn invalid_configuration_is_rejected() {
        let mut bad_map = map();
        bad_map.steering = CRSF_CHANNEL_COUNT;
        let channels = [992u16; CRSF_CHANNEL_COUNT];
        assert_eq!(
            map_channels(&channels, &bad_map, 0.15),
            Err(CoreError::InvalidConfiguration)
        );
        assert_eq!(
            apply_deadband(0.5, 1.5),
            Err(CoreError::InvalidConfiguration)
        );
    }
}
