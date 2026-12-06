//! Payload codecs for the RPi mission link. Header, CRC and COBS live in
//! `xbot-core`; only the frozen payload layouts live here.
//!
//! `docs/protocol.md` owns every byte. Values are normalised to `[-1, 1]`.

use xbot_core::error::CoreError;
use xbot_core::units::{checked, clamp};

pub const SETPOINT_PAYLOAD_LEN: usize = 4;
pub const TELEMETRY_PAYLOAD_LEN: usize = 17;
pub const DETAIL_PAYLOAD_LEN: usize = 31;
pub const COMMAND_SCALE: f32 = 1000.0;

/// `last_fault` sentinel: no fault has been recorded since boot.
pub const DETAIL_NO_FAULT: u8 = 0xFF;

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

/// Values encoded into a DETAIL payload. Every field is optional upstream: a
/// missing sensor is reported as age `u16::MAX` and zeroed raw values, so the
/// host can distinguish "no sample" from a real zero.
pub struct DetailSnapshot {
    pub heading_deg: f32,
    pub gyro_x_mrad_s: f32,
    pub gyro_y_mrad_s: f32,
    pub gyro_z_mrad_s: f32,
    pub imu_temp_centi_c: f32,
    pub imu_age_ms: u32,
    pub mainboard_age_ms: u32,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r_centi_a: i16,
    pub current_l_centi_a: i16,
    pub board_temp_deci_c: i16,
    pub status_code: u8,
    pub charging: u8,
    /// `FaultCode::index` of the most recent fault, or `DETAIL_NO_FAULT`.
    pub last_fault: u8,
}

fn scaled_i16(value: f32, scale: f32) -> Result<i16, CoreError> {
    let scaled = checked(value)? * scale;
    if scaled > f32::from(i16::MAX) || scaled < f32::from(i16::MIN) {
        return Err(CoreError::OutOfRange);
    }
    Ok(scaled as i16)
}

fn heading_centideg(value: f32) -> Result<u16, CoreError> {
    let scaled = checked(value)? * 100.0;
    if scaled > i32::MAX as f32 || scaled < i32::MIN as f32 {
        return Err(CoreError::OutOfRange);
    }
    // Integer `rem_euclid` keeps this in `core`: the firmware target does not
    // link libm, so `f32::rem_euclid`/`round` are unavailable.
    Ok((scaled as i32).rem_euclid(36_000) as u16)
}

fn age_u16(age_ms: u32) -> u16 {
    u16::try_from(age_ms).unwrap_or(u16::MAX)
}

/// DETAIL payload per `docs/protocol.md`: heading, gyro, sensor ages and the
/// raw mainboard feedback that TELEMETRY has no room for.
pub fn encode_detail_payload(
    snapshot: &DetailSnapshot,
    output: &mut [u8; DETAIL_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    output[0..2].copy_from_slice(&heading_centideg(snapshot.heading_deg)?.to_le_bytes());
    output[2..4].copy_from_slice(&scaled_i16(snapshot.gyro_x_mrad_s, 1.0)?.to_le_bytes());
    output[4..6].copy_from_slice(&scaled_i16(snapshot.gyro_y_mrad_s, 1.0)?.to_le_bytes());
    output[6..8].copy_from_slice(&scaled_i16(snapshot.gyro_z_mrad_s, 1.0)?.to_le_bytes());
    output[8..10].copy_from_slice(&scaled_i16(snapshot.imu_temp_centi_c, 1.0)?.to_le_bytes());
    output[10..12].copy_from_slice(&age_u16(snapshot.imu_age_ms).to_le_bytes());
    output[12..14].copy_from_slice(&age_u16(snapshot.mainboard_age_ms).to_le_bytes());
    output[14..18].copy_from_slice(&snapshot.pos_r.to_le_bytes());
    output[18..22].copy_from_slice(&snapshot.pos_l.to_le_bytes());
    output[22..24].copy_from_slice(&snapshot.current_r_centi_a.to_le_bytes());
    output[24..26].copy_from_slice(&snapshot.current_l_centi_a.to_le_bytes());
    output[26..28].copy_from_slice(&snapshot.board_temp_deci_c.to_le_bytes());
    output[28] = snapshot.status_code;
    output[29] = snapshot.charging;
    output[30] = snapshot.last_fault;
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

    fn detail() -> DetailSnapshot {
        DetailSnapshot {
            heading_deg: 359.5,
            gyro_x_mrad_s: 1200.0,
            gyro_y_mrad_s: -340.0,
            gyro_z_mrad_s: 0.0,
            imu_temp_centi_c: 2450.0,
            imu_age_ms: 18,
            mainboard_age_ms: 700,
            pos_r: -123_456,
            pos_l: 654_321,
            current_r_centi_a: -120,
            current_l_centi_a: 340,
            board_temp_deci_c: 412,
            status_code: 3,
            charging: 1,
            last_fault: 2,
        }
    }

    #[test]
    fn detail_payload_matches_the_documented_layout() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        encode_detail_payload(&detail(), &mut output).unwrap();
        assert_eq!(u16::from_le_bytes([output[0], output[1]]), 35_950);
        assert_eq!(i16::from_le_bytes([output[2], output[3]]), 1200);
        assert_eq!(i16::from_le_bytes([output[4], output[5]]), -340);
        assert_eq!(i16::from_le_bytes([output[6], output[7]]), 0);
        assert_eq!(i16::from_le_bytes([output[8], output[9]]), 2450);
        assert_eq!(u16::from_le_bytes([output[10], output[11]]), 18);
        assert_eq!(u16::from_le_bytes([output[12], output[13]]), 700);
        assert_eq!(
            i32::from_le_bytes([output[14], output[15], output[16], output[17]]),
            -123_456
        );
        assert_eq!(
            i32::from_le_bytes([output[18], output[19], output[20], output[21]]),
            654_321
        );
        assert_eq!(i16::from_le_bytes([output[22], output[23]]), -120);
        assert_eq!(i16::from_le_bytes([output[24], output[25]]), 340);
        assert_eq!(i16::from_le_bytes([output[26], output[27]]), 412);
        assert_eq!(output[28], 3);
        assert_eq!(output[29], 1);
        assert_eq!(output[30], 2);
    }

    #[test]
    fn heading_is_normalised_into_one_turn() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        for (heading, expected) in [(-90.0, 27_000), (360.0, 0), (0.0, 0), (45.25, 4_525)] {
            let mut snapshot = detail();
            snapshot.heading_deg = heading;
            encode_detail_payload(&snapshot, &mut output).unwrap();
            assert_eq!(u16::from_le_bytes([output[0], output[1]]), expected);
        }
    }

    #[test]
    fn non_finite_detail_is_rejected() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        let mut snapshot = detail();
        snapshot.heading_deg = f32::NAN;
        assert!(encode_detail_payload(&snapshot, &mut output).is_err());
        snapshot = detail();
        snapshot.gyro_x_mrad_s = f32::INFINITY;
        assert!(encode_detail_payload(&snapshot, &mut output).is_err());
    }
}
