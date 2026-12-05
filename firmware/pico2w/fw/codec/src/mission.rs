//! Payload codecs for the RPi mission link. Header, CRC and COBS live in
//! `xbot-core`; only the frozen payload layouts live here.
//!
//! `docs/protocol.md` owns every byte. Values are normalised to `[-1, 1]`.

use xbot_core::error::CoreError;
use xbot_core::units::{checked, clamp};

pub const SETPOINT_PAYLOAD_LEN: usize = 4;
pub const TELEMETRY_PAYLOAD_LEN: usize = 17;
pub const COMMAND_SCALE: f32 = 1000.0;

/// TELEMETRY authority bits. The mission service reports each source
/// independently so the page can show which heartbeat keeps the robot armed.
pub const AUTHORITY_CONSOLE: u8 = 0x01;
pub const AUTHORITY_RADIO: u8 = 0x02;
pub const AUTHORITY_MISSION: u8 = 0x04;

/// SETPOINT payload: little-endian `i16` throttle and steer in -1000..1000.
pub fn decode_setpoint_payload(payload: &[u8]) -> Result<(f32, f32), CoreError> {
    if payload.len() != SETPOINT_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let normalise = |bytes: [u8; 2]| -> Result<f32, CoreError> {
        let raw = i16::from_le_bytes(bytes);
        clamp(f32::from(raw) / COMMAND_SCALE, -1.0, 1.0)
    };
    Ok((
        normalise([payload[0], payload[1]])?,
        normalise([payload[2], payload[3]])?,
    ))
}

fn to_centidegrees(value: f32) -> Result<i16, CoreError> {
    let scaled = checked(value)? * 100.0;
    if scaled > f32::from(i16::MAX) || scaled < f32::from(i16::MIN) {
        return Err(CoreError::OutOfRange);
    }
    Ok(scaled as i16)
}

/// Values encoded into a TELEMETRY payload.
pub struct TelemetrySnapshot {
    pub state: u8,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub battery_centi_v: i16,
    pub faults: u32,
    pub authority: u8,
    pub rejection: u8,
}

/// TELEMETRY payload per `docs/protocol.md`. All inputs come from the latest
/// validated samples; no value is invented here.
pub fn encode_telemetry_payload(
    snapshot: &TelemetrySnapshot,
    output: &mut [u8; TELEMETRY_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    output[0] = snapshot.state;
    output[1..3].copy_from_slice(&to_centidegrees(snapshot.pitch_deg)?.to_le_bytes());
    output[3..5].copy_from_slice(&to_centidegrees(snapshot.roll_deg)?.to_le_bytes());
    output[5..7].copy_from_slice(&snapshot.speed_r_rpm.to_le_bytes());
    output[7..9].copy_from_slice(&snapshot.speed_l_rpm.to_le_bytes());
    output[9..11].copy_from_slice(&snapshot.battery_centi_v.to_le_bytes());
    output[11..15].copy_from_slice(&snapshot.faults.to_le_bytes());
    output[15] = snapshot.authority;
    output[16] = snapshot.rejection;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setpoint_payload_decodes_both_axes() {
        let payload = [0xE8, 0x03, 0x06, 0xFF];
        assert_eq!(decode_setpoint_payload(&payload).unwrap(), (1.0, -0.25));
    }

    #[test]
    fn bad_setpoint_length_is_rejected() {
        assert_eq!(
            decode_setpoint_payload(&[0u8; 3]),
            Err(CoreError::InvalidLength)
        );
    }

    #[test]
    fn telemetry_payload_matches_the_documented_layout() {
        let mut output = [0u8; TELEMETRY_PAYLOAD_LEN];
        let snapshot = TelemetrySnapshot {
            state: 3,
            pitch_deg: 1.25,
            roll_deg: -0.5,
            speed_r_rpm: 12,
            speed_l_rpm: -7,
            battery_centi_v: 4200,
            faults: 9,
            authority: AUTHORITY_MISSION,
            rejection: 0,
        };
        encode_telemetry_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[0], 3);
        assert_eq!(i16::from_le_bytes([output[1], output[2]]), 125);
        assert_eq!(i16::from_le_bytes([output[3], output[4]]), -50);
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), 12);
        assert_eq!(i16::from_le_bytes([output[7], output[8]]), -7);
        assert_eq!(i16::from_le_bytes([output[9], output[10]]), 4200);
        assert_eq!(
            u32::from_le_bytes([output[11], output[12], output[13], output[14]]),
            9
        );
        assert_eq!(output[15], AUTHORITY_MISSION);
        assert_eq!(output[16], 0);
    }

    #[test]
    fn non_finite_telemetry_is_rejected() {
        let mut output = [0u8; TELEMETRY_PAYLOAD_LEN];
        let snapshot = TelemetrySnapshot {
            state: 3,
            pitch_deg: f32::NAN,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_centi_v: 0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        assert!(encode_telemetry_payload(&snapshot, &mut output).is_err());
    }
}
