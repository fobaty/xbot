//! CRSF channel decoding and the RC transmitter authority gate.
//!
//! Channel functions are marked `UNVERIFIED after binding` in `docs/protocol.md`.
//! Endpoints are therefore supplied by the caller and never hard-coded here.

use xbot_core::error::CoreError;
use xbot_core::protocol::{
    crsf_frame_valid, normalise_channel, unpack_crsf_channels, CRSF_CHANNEL_COUNT,
};
use xbot_core::units::checked;

pub const CH_STEER: usize = 0;
pub const CH_THROTTLE: usize = 1;
pub const CH_ARM: usize = 2;
pub const CH_MODE: usize = 3;
pub const CH_RATE: usize = 4;

/// CRSF endpoints and the arm threshold, all measured after binding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelMap {
    pub center: u16,
    pub half_span: u16,
    pub arm_threshold: u16,
    pub deadband: f32,
}

impl ChannelMap {
    pub fn validate(&self) -> Result<(), CoreError> {
        if self.half_span == 0 || self.center >= self.arm_threshold {
            return Err(CoreError::InvalidConfiguration);
        }
        if !self.deadband.is_finite() || !(0.0..=1.0).contains(&self.deadband) {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(())
    }
}

/// Latest radio intent. Only the transmitter can raise `arm_request`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadioInput {
    pub steer: f32,
    pub throttle: f32,
    pub arm_request: bool,
}

/// Continuous deadband with no jump at the threshold edge.
pub fn apply_deadband(value: f32, deadband: f32) -> Result<f32, CoreError> {
    let value = checked(value)?;
    if !deadband.is_finite() || !(0.0..=1.0).contains(&deadband) {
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

/// Validates a CRSF frame and maps the five active channels.
pub fn decode_radio(frame: &[u8], map: &ChannelMap) -> Result<RadioInput, CoreError> {
    map.validate()?;
    let payload_len = crsf_frame_valid(frame)?;
    let payload = &frame[3..3 + payload_len];
    let mut channels = [0u16; CRSF_CHANNEL_COUNT];
    unpack_crsf_channels(payload, &mut channels)?;

    let steer = normalise_channel(channels[CH_STEER], map.center, map.half_span)?;
    let throttle = normalise_channel(channels[CH_THROTTLE], map.center, map.half_span)?;
    Ok(RadioInput {
        steer: apply_deadband(steer, map.deadband)?,
        throttle: apply_deadband(throttle, map.deadband)?,
        arm_request: channels[CH_ARM] >= map.arm_threshold,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use xbot_core::protocol::{crc8_dvb_s2, CRSF_RC_PAYLOAD_LEN, CRSF_RC_TYPE, CRSF_SYNC};

    fn map() -> ChannelMap {
        ChannelMap {
            center: 992,
            half_span: 819,
            arm_threshold: 1500,
            deadband: 0.15,
        }
    }

    fn frame(steer: u16, throttle: u16, arm: u16) -> [u8; 26] {
        let mut frame = [0u8; 26];
        frame[0] = CRSF_SYNC;
        frame[1] = 1 + CRSF_RC_PAYLOAD_LEN as u8;
        frame[2] = CRSF_RC_TYPE;
        for (channel, value) in [steer, throttle, arm].into_iter().enumerate() {
            for bit in 0..11 {
                if value & (1 << bit) != 0 {
                    let index = channel * 11 + bit;
                    frame[3 + index / 8] |= 1 << (index % 8);
                }
            }
        }
        frame[25] = crc8_dvb_s2(&frame[2..25]);
        frame
    }

    #[test]
    fn centred_sticks_do_not_arm() {
        let decoded = decode_radio(&frame(992, 992, 992), &map()).unwrap();
        assert_eq!(decoded.steer, 0.0);
        assert_eq!(decoded.throttle, 0.0);
        assert!(!decoded.arm_request);
    }

    #[test]
    fn arm_channel_above_threshold_and_deadband_on_sticks() {
        let decoded = decode_radio(&frame(1200, 992, 1811), &map()).unwrap();
        assert!(decoded.arm_request);
        assert!(decoded.steer > 0.0);
        assert_eq!(decoded.throttle, 0.0);
    }

    #[test]
    fn corrupt_frame_and_bad_map_are_rejected() {
        let mut damaged = frame(992, 992, 992);
        damaged[25] ^= 1;
        assert!(decode_radio(&damaged, &map()).is_err());
        let bad = ChannelMap {
            half_span: 0,
            ..map()
        };
        assert_eq!(bad.validate(), Err(CoreError::InvalidConfiguration));
    }
}
