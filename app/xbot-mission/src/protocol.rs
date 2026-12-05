//! Mission-link payloads from `docs/protocol.md`.
//!
//! Framing, COBS and CRC live in `xbot-core`; this module owns the mission
//! payload layouts used by the Raspberry Pi service.

use serde::Serialize;
use xbot_core::error::CoreError;
use xbot_core::protocol::{
    encode_mission, MissionHeader, MISSION_FLAG_ARM, MISSION_VERSION, TYPE_SETPOINT,
};
use xbot_core::state::State;

pub const TELEMETRY_PAYLOAD_LEN: usize = 17;
pub const COMMAND_SCALE: f32 = 1000.0;

pub const AUTHORITY_CONSOLE: u8 = 0x01;
pub const AUTHORITY_RADIO: u8 = 0x02;
pub const AUTHORITY_MISSION: u8 = 0x04;

/// Decoded TELEMETRY payload.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Telemetry {
    pub state: u8,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub battery_v: f32,
    pub faults: u32,
    pub authority: u8,
    pub rejection: u8,
}

impl Telemetry {
    pub fn state_name(&self) -> &'static str {
        state_name(self.state)
    }

    pub fn mission_armed(&self) -> bool {
        self.authority & AUTHORITY_MISSION != 0
    }

    pub fn rejection_label(&self) -> Option<&'static str> {
        rejection_label(self.rejection)
    }
}

/// Encodes a SETPOINT frame. `arm` sets the level-triggered arm heartbeat flag.
pub fn encode_setpoint(
    sequence: u16,
    timestamp_us: u32,
    throttle: f32,
    steer: f32,
    arm: bool,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let throttle = quantise(throttle)?;
    let steer = quantise(steer)?;
    let payload = [throttle.to_le_bytes(), steer.to_le_bytes()].concat();
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_SETPOINT,
        flags: if arm { MISSION_FLAG_ARM } else { 0 },
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &payload, output)
}

/// Decodes a TELEMETRY payload. Unknown state or rejection values are rejected
/// instead of being displayed as a plausible but wrong state.
pub fn decode_telemetry(payload: &[u8]) -> Result<Telemetry, CoreError> {
    if payload.len() != TELEMETRY_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let state = payload[0];
    if State::from_tag(state).is_none() {
        return Err(CoreError::OutOfRange);
    }
    let pitch_deg = f32::from(i16::from_le_bytes([payload[1], payload[2]])) / 100.0;
    let roll_deg = f32::from(i16::from_le_bytes([payload[3], payload[4]])) / 100.0;
    let speed_r_rpm = i16::from_le_bytes([payload[5], payload[6]]);
    let speed_l_rpm = i16::from_le_bytes([payload[7], payload[8]]);
    let battery_v = f32::from(i16::from_le_bytes([payload[9], payload[10]])) / 100.0;
    let faults = u32::from_le_bytes([payload[11], payload[12], payload[13], payload[14]]);
    let authority = payload[15];
    if authority & !(AUTHORITY_CONSOLE | AUTHORITY_RADIO | AUTHORITY_MISSION) != 0 {
        return Err(CoreError::OutOfRange);
    }
    let rejection = payload[16];
    if rejection != 0 && rejection_label(rejection).is_none() {
        return Err(CoreError::OutOfRange);
    }
    Ok(Telemetry {
        state,
        pitch_deg,
        roll_deg,
        speed_r_rpm,
        speed_l_rpm,
        battery_v,
        faults,
        authority,
        rejection,
    })
}

pub fn state_name(tag: u8) -> &'static str {
    match State::from_tag(tag) {
        Some(State::Boot) => "BOOT",
        Some(State::SelfTest) => "SELF_TEST",
        Some(State::Idle) => "IDLE",
        Some(State::Balance) => "BALANCE",
        Some(State::Damping) => "DAMPING",
        Some(State::Fault) => "FAULT",
        Some(State::Shutdown) => "SHUTDOWN",
        Some(State::EStop) => "E_STOP",
        None => "UNKNOWN",
    }
}

pub fn rejection_label(code: u8) -> Option<&'static str> {
    match code {
        0 => Some("none"),
        1 => Some("balance gains are absent"),
        2 => Some("equilibrium pitch is not recorded"),
        3 => Some("state is not idle"),
        4 => Some("radio already armed"),
        5 => Some("operator consent required"),
        6 => Some("IMU data is stale"),
        7 => Some("mainboard data is stale"),
        8 => Some("tilt limit exceeded"),
        9 => Some("mission computer already armed"),
        10 => Some("console already armed"),
        _ => None,
    }
}

fn quantise(value: f32) -> Result<i16, CoreError> {
    if !value.is_finite() {
        return Err(CoreError::NonFiniteValue);
    }
    if !(-1.0..=1.0).contains(&value) {
        return Err(CoreError::OutOfRange);
    }
    Ok((value * COMMAND_SCALE).round() as i16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setpoint_frame_matches_the_documented_golden_vector() {
        let mut output = [0u8; 128];
        let length = encode_setpoint(1, 0, 1.0, -0.25, false, &mut output).unwrap();
        assert_eq!(
            &output[..length],
            &[
                0x03, 0x02, 0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x07, 0xE8, 0x03, 0x06, 0xFF,
                0xD5, 0x22, 0x00
            ]
        );
    }

    #[test]
    fn arm_flag_is_the_only_bit_in_the_header() {
        let mut output = [0u8; 128];
        let length = encode_setpoint(2, 3, 0.0, 0.0, true, &mut output).unwrap();
        let mut decoded = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut decoded).unwrap();
        assert_eq!(frame.header.flags, MISSION_FLAG_ARM);
        assert_eq!(frame.header.version, MISSION_VERSION);
    }

    #[test]
    fn telemetry_decodes_every_field() {
        let payload = [
            3, 0x7D, 0x00, 0xCE, 0xFF, 0x0C, 0x00, 0xF9, 0xFF, 0x68, 0x10, 0x09, 0x00, 0x00, 0x00,
            0x04, 0x00,
        ];
        let telemetry = decode_telemetry(&payload).unwrap();
        assert_eq!(telemetry.state_name(), "BALANCE");
        assert_eq!(telemetry.pitch_deg, 1.25);
        assert_eq!(telemetry.roll_deg, -0.5);
        assert_eq!(telemetry.speed_r_rpm, 12);
        assert_eq!(telemetry.speed_l_rpm, -7);
        assert_eq!(telemetry.battery_v, 42.0);
        assert_eq!(telemetry.faults, 9);
        assert!(telemetry.mission_armed());
        assert_eq!(telemetry.rejection_label(), Some("none"));
    }

    #[test]
    fn bad_telemetry_is_rejected_instead_of_guessed() {
        assert_eq!(decode_telemetry(&[0u8; 16]), Err(CoreError::InvalidLength));
        let mut payload = [0u8; TELEMETRY_PAYLOAD_LEN];
        payload[0] = 99;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
        payload[0] = 2;
        payload[15] = 0x80;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
        payload[15] = 0;
        payload[16] = 200;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
    }

    #[test]
    fn out_of_range_setpoints_are_rejected() {
        let mut output = [0u8; 128];
        assert_eq!(
            encode_setpoint(0, 0, 1.1, 0.0, false, &mut output),
            Err(CoreError::OutOfRange)
        );
        assert_eq!(
            encode_setpoint(0, 0, 0.0, f32::NAN, false, &mut output),
            Err(CoreError::NonFiniteValue)
        );
    }
}
