//! Wire codecs. Byte layouts mirror `docs/protocol.md` exactly.

use crate::error::CoreError;
use crate::units::clamp;

pub const MISSION_VERSION: u8 = 2;
pub const MISSION_HEADER_LEN: usize = 9;
pub const MISSION_MAX_PAYLOAD: usize = 53;
pub const MISSION_MAX_FRAME: usize = 64;
pub const MISSION_CRC_LEN: usize = 2;

pub const TYPE_SETPOINT: u8 = 0x01;
pub const TYPE_TELEMETRY: u8 = 0x02;
pub const TYPE_PING: u8 = 0x03;
/// Extended diagnostics: attitude, gyro, sensor ages and mainboard feedback.
pub const TYPE_DETAIL: u8 = 0x04;
/// Radio link quality reported by the CRSF receiver.
pub const TYPE_RADIO: u8 = 0x05;
/// Host request to capture the home pitch, payload `HomeMode` code.
pub const TYPE_HOME_CMD: u8 = 0x06;
/// Pico home-calibration status and the effective trim.
pub const TYPE_HOME: u8 = 0x07;
/// Compiled `[control] pitch_trim_deg` baseline, so the host can show the
/// deviation of a captured trim and offer a restore.
pub const TYPE_HOME_BASE: u8 = 0x08;
/// Forward multizone ToF snapshot and the gate decision.
pub const TYPE_TOF: u8 = 0x09;
/// Raw CRSF channel monitor and the compiled `[radio]` map.
pub const TYPE_RADIO_CHANNELS: u8 = 0x0A;
/// Host request to enter or leave sleep, payload `0` (awake) or `1` (sleep).
pub const TYPE_SLEEP_CMD: u8 = 0x0B;
/// Pico sleep state, sent beside telemetry so the page shows the confirmed
/// state rather than the last request.
pub const TYPE_SLEEP: u8 = 0x0C;
/// BNO055 calibration levels and whether the active profile is saved in flash.
pub const TYPE_IMU_CALIBRATION: u8 = 0x0D;
/// Chunked 8×8 forward ToF snapshot and the gate decision.
pub const TYPE_TOF_GRID: u8 = 0x0E;
/// Host request to run or stop the open-loop bench motor test.
pub const TYPE_BENCH_MOTOR_CMD: u8 = 0x0F;
/// Host request to install or clear the bench gain override.
pub const TYPE_BENCH_TUNE_CMD: u8 = 0x10;
/// 50 Hz motion diagnostics: state, IMU, feedback, ToF gate, applied setpoint,
/// controller terms and hold offset.
pub const TYPE_MOTION: u8 = 0x11;
/// 50 Hz HOLD condition state: active/frozen/at-bound flags, bounded offset,
/// configured limit and cumulative rollback count.
pub const TYPE_HOLD_STATUS: u8 = 0x12;

/// SETPOINT flag: the mission computer requests or refreshes its arm heartbeat.
/// Clearing it releases the mission authority on the next accepted frame.
pub const MISSION_FLAG_ARM: u8 = 0x01;
/// SETPOINT flag: explicit stop request. Unlike losing `MISSION_FLAG_ARM`, it
/// drops the Pico to `IDLE` even if it was balancing when the frame arrived.
pub const MISSION_FLAG_DISARM: u8 = 0x02;

pub const CRSF_SYNC: u8 = 0xC8;
pub const CRSF_RC_TYPE: u8 = 0x16;
pub const CRSF_CHANNEL_COUNT: usize = 16;
pub const CRSF_RC_PAYLOAD_LEN: usize = 22;
/// CRSF link statistics frame type, sent by the receiver at about 1 Hz.
pub const CRSF_LINK_STAT_TYPE: u8 = 0x14;
pub const CRSF_LINK_STAT_PAYLOAD_LEN: usize = 10;
/// CRSF telemetry the Pico sends back through the receiver: battery voltage,
/// current, consumed capacity and remaining percent.
pub const CRSF_BATTERY_TYPE: u8 = 0x08;
pub const CRSF_BATTERY_PAYLOAD_LEN: usize = 8;
/// CRSF telemetry the Pico sends back through the receiver: flight-mode text.
pub const CRSF_FLIGHT_MODE_TYPE: u8 = 0x21;
/// Longest flight-mode string the transmitter stores, in bytes.
pub const CRSF_FLIGHT_MODE_MAX: usize = 16;

/// CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection.
pub fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// CRSF CRC-8: polynomial 0xD5, initial 0x00.
pub fn crc8_dvb_s2(data: &[u8]) -> u8 {
    let mut crc: u8 = 0x00;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// XOR checksum used by the mainboard link, whose field layout is still
/// pending the pinned firmware snapshot.
pub fn xor_checksum(data: &[u8]) -> u8 {
    data.iter()
        .fold(0u8, |accumulator, &byte| accumulator ^ byte)
}

/// 16-bit XOR over little-endian words, with a trailing odd byte folded into
/// the low half. The pinned mainboard XORs packed fields as 16-bit values,
/// which is not the same as XORing every byte into a single accumulator.
pub fn xor_checksum16(data: &[u8]) -> u16 {
    let (words, tail) = data.as_chunks::<2>();
    let mut sum = 0u16;
    for [low, high] in words {
        sum ^= u16::from_le_bytes([*low, *high]);
    }
    if let [byte] = tail {
        sum ^= u16::from(*byte);
    }
    sum
}

/// Consistent Overhead Byte Stuffing with a `0x00` delimiter.
pub fn cobs_encode(input: &[u8], output: &mut [u8]) -> Result<usize, CoreError> {
    let required = input.len() + input.len() / 254 + 2;
    if output.len() < required {
        return Err(CoreError::BufferFull);
    }
    let mut code_position = 0usize;
    let mut write = 1usize;
    let mut code = 1u8;
    output[code_position] = 0;
    for &byte in input {
        if byte == 0 {
            output[code_position] = code;
            code_position = write;
            write += 1;
            output[write - 1] = 0;
            code = 1;
        } else {
            if code == 0xFF {
                output[code_position] = code;
                code_position = write;
                write += 1;
                output[write - 1] = 0;
                code = 1;
            }
            output[write] = byte;
            write += 1;
            code += 1;
        }
    }
    output[code_position] = code;
    output[write] = 0;
    Ok(write + 1)
}

/// Decodes a COBS block including its trailing delimiter.
pub fn cobs_decode(input: &[u8], output: &mut [u8]) -> Result<usize, CoreError> {
    if input.is_empty() || input[input.len() - 1] != 0 {
        return Err(CoreError::FramingError);
    }
    let encoded = &input[..input.len() - 1];
    let mut read = 0usize;
    let mut write = 0usize;
    while read < encoded.len() {
        let code = encoded[read];
        read += 1;
        if code == 0 {
            return Err(CoreError::FramingError);
        }
        let count = usize::from(code - 1);
        for _ in 0..count {
            if read >= encoded.len() {
                return Err(CoreError::TruncatedFrame);
            }
            if write >= output.len() {
                return Err(CoreError::BufferFull);
            }
            output[write] = encoded[read];
            write += 1;
            read += 1;
        }
        if code != 0xFF && read < encoded.len() {
            if write >= output.len() {
                return Err(CoreError::BufferFull);
            }
            output[write] = 0;
            write += 1;
        }
    }
    Ok(write)
}

/// First nine bytes of a mission frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MissionHeader {
    pub version: u8,
    pub kind: u8,
    pub flags: u8,
    pub seq: u16,
    pub timestamp_us: u32,
}

impl MissionHeader {
    /// Writes the header in little-endian order.
    pub fn encode_to(&self, buffer: &mut [u8]) -> Result<(), CoreError> {
        if buffer.len() < MISSION_HEADER_LEN {
            return Err(CoreError::BufferFull);
        }
        buffer[0] = self.version;
        buffer[1] = self.kind;
        buffer[2] = self.flags;
        buffer[3..5].copy_from_slice(&self.seq.to_le_bytes());
        buffer[5..9].copy_from_slice(&self.timestamp_us.to_le_bytes());
        Ok(())
    }

    /// Reads a header from a decoded frame.
    pub fn decode_from(buffer: &[u8]) -> Result<Self, CoreError> {
        if buffer.len() < MISSION_HEADER_LEN {
            return Err(CoreError::InvalidLength);
        }
        Ok(Self {
            version: buffer[0],
            kind: buffer[1],
            flags: buffer[2],
            seq: u16::from_le_bytes([buffer[3], buffer[4]]),
            timestamp_us: u32::from_le_bytes([buffer[5], buffer[6], buffer[7], buffer[8]]),
        })
    }
}

/// Decoded mission frame borrowing the caller's scratch buffer.
#[derive(Clone, Copy, Debug)]
pub struct MissionFrame<'a> {
    pub header: MissionHeader,
    pub payload: &'a [u8],
}

/// Encodes a mission frame: header, payload, CRC-16, then COBS.
pub fn encode_mission(
    header: &MissionHeader,
    payload: &[u8],
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let frame_len = MISSION_HEADER_LEN + payload.len() + MISSION_CRC_LEN;
    if payload.len() > MISSION_MAX_PAYLOAD || frame_len > MISSION_MAX_FRAME {
        return Err(CoreError::InvalidLength);
    }
    let mut scratch = [0u8; MISSION_MAX_FRAME];
    header.encode_to(&mut scratch[..MISSION_HEADER_LEN])?;
    scratch[MISSION_HEADER_LEN..MISSION_HEADER_LEN + payload.len()].copy_from_slice(payload);
    let crc = crc16_ccitt_false(&scratch[..MISSION_HEADER_LEN + payload.len()]);
    scratch[frame_len - 2..frame_len].copy_from_slice(&crc.to_le_bytes());
    cobs_encode(&scratch[..frame_len], output)
}

/// Decodes, length-checks, version-checks and CRC-checks a mission frame.
pub fn decode_mission<'a>(
    encoded: &[u8],
    scratch: &'a mut [u8],
) -> Result<MissionFrame<'a>, CoreError> {
    let decoded_len = cobs_decode(encoded, scratch)?;
    if decoded_len < MISSION_HEADER_LEN + MISSION_CRC_LEN {
        return Err(CoreError::InvalidLength);
    }
    let frame = &scratch[..decoded_len];
    let header = MissionHeader::decode_from(&frame[..MISSION_HEADER_LEN])?;
    if header.version != MISSION_VERSION {
        return Err(CoreError::UnsupportedVersion);
    }
    let crc_index = decoded_len - MISSION_CRC_LEN;
    let expected = u16::from_le_bytes([frame[crc_index], frame[crc_index + 1]]);
    let actual = crc16_ccitt_false(&frame[..crc_index]);
    if expected != actual {
        return Err(CoreError::ChecksumMismatch);
    }
    Ok(MissionFrame {
        header,
        payload: &frame[MISSION_HEADER_LEN..crc_index],
    })
}

/// Decodes a COBS block that was collected without its trailing delimiter.
///
/// Receive loops consume `0x00` as the frame terminator, while `decode_mission`
/// expects it in the input, so the block is completed in place.
pub fn decode_mission_block<'a>(
    block: &mut [u8],
    filled: usize,
    scratch: &'a mut [u8],
) -> Result<MissionFrame<'a>, CoreError> {
    if filled == 0 || filled >= block.len() {
        return Err(CoreError::InvalidLength);
    }
    block[filled] = 0;
    decode_mission(&block[..=filled], scratch)
}

/// Wrapping-aware sequence acceptance, valid across the `u16` rollover.
pub fn sequence_is_newer(candidate: u16, last: u16) -> bool {
    let delta = candidate.wrapping_sub(last);
    delta != 0 && delta < 0x8000
}

/// Monotonic-time freshness check, valid across the `u32` rollover.
pub fn frame_is_fresh(timestamp_us: u32, now_us: u32, window_us: u32) -> bool {
    now_us.wrapping_sub(timestamp_us) <= window_us
}

/// Validates CRSF framing and CRC, returning the payload length.
///
/// The CRSF length byte counts the type, payload and CRC bytes, so the full
/// frame is `sync + length + declared` and the CRC covers everything between
/// the length byte and the trailing CRC.
pub fn crsf_frame_valid(frame: &[u8]) -> Result<usize, CoreError> {
    if frame.len() < 4 || frame[0] != CRSF_SYNC {
        return Err(CoreError::InvalidLength);
    }
    let declared = usize::from(frame[1]);
    if declared < 2 {
        return Err(CoreError::InvalidLength);
    }
    let total = declared + 2;
    if frame.len() < total {
        return Err(CoreError::TruncatedFrame);
    }
    let crc = crc8_dvb_s2(&frame[2..total - 1]);
    if crc != frame[total - 1] {
        return Err(CoreError::ChecksumMismatch);
    }
    Ok(declared - 2)
}

/// Unpacks 16 eleven-bit channels from a CRSF RC channels payload.
pub fn unpack_crsf_channels(
    payload: &[u8],
    channels: &mut [u16; CRSF_CHANNEL_COUNT],
) -> Result<(), CoreError> {
    if payload.len() < CRSF_RC_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    for (channel, output) in channels.iter_mut().enumerate() {
        let base = channel * 11;
        let mut value = 0u16;
        for bit in 0..11 {
            let index = base + bit;
            if payload[index / 8] & (1 << (index % 8)) != 0 {
                value |= 1 << bit;
            }
        }
        *output = value;
    }
    Ok(())
}

/// Normalises a CRSF channel to `[-1, 1]` around a configured centre.
pub fn normalise_channel(raw: u16, center: u16, half_span: u16) -> Result<f32, CoreError> {
    if half_span == 0 {
        return Err(CoreError::InvalidConfiguration);
    }
    let delta = i32::from(raw) - i32::from(center);
    let value = delta as f32 / f32::from(half_span);
    clamp(value, -1.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_vectors_match_documented_values() {
        assert_eq!(crc8_dvb_s2(b"123456789"), 0xBC);
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
        assert_eq!(xor_checksum(&[1, 2, 3, 4]), 4);
        assert_eq!(xor_checksum16(&[0xCD, 0xAB, 0, 0, 0, 0, 0]), 0xABCD);
    }

    #[test]
    fn cobs_matches_golden_vector() {
        let frame = [
            0x01, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22, 0xF1,
        ];
        let mut encoded = [0u8; 32];
        let len = cobs_encode(&frame, &mut encoded).unwrap();
        assert_eq!(
            &encoded[..len],
            &[0x03, 0x01, 0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x22, 0xF1, 0x00]
        );
        let mut decoded = [0u8; 32];
        assert_eq!(cobs_decode(&encoded[..len], &mut decoded), Ok(frame.len()));
        assert_eq!(&decoded[..frame.len()], &frame);
    }

    #[test]
    fn mission_frame_matches_golden_vector() {
        let header = MissionHeader {
            version: MISSION_VERSION,
            kind: TYPE_SETPOINT,
            flags: 0,
            seq: 1,
            timestamp_us: 0,
        };
        let mut encoded = [0u8; 128];
        let len = encode_mission(&header, &[], &mut encoded).unwrap();
        assert_eq!(
            &encoded[..len],
            &[0x03, 0x02, 0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x66, 0xDC, 0x00]
        );
        let mut scratch = [0u8; MISSION_MAX_FRAME];
        let decoded = decode_mission(&encoded[..len], &mut scratch).unwrap();
        assert_eq!(decoded.header, header);
        assert!(decoded.payload.is_empty());
    }

    #[test]
    fn collected_mission_block_decodes_with_its_delimiter() {
        let header = MissionHeader {
            version: MISSION_VERSION,
            kind: TYPE_SETPOINT,
            flags: MISSION_FLAG_ARM,
            seq: 7,
            timestamp_us: 0,
        };
        let payload = [0x11, 0x22, 0x33, 0x44];
        let mut encoded = [0u8; 128];
        let len = encode_mission(&header, &payload, &mut encoded).unwrap();
        assert_eq!(encoded[len - 1], 0);

        let mut scratch = [0u8; MISSION_MAX_FRAME];
        let decoded = decode_mission_block(&mut encoded, len - 1, &mut scratch).unwrap();
        assert_eq!(decoded.header, header);
        assert_eq!(decoded.payload, payload.as_slice());
    }

    #[test]
    fn collected_mission_block_rejects_empty_and_overlong_blocks() {
        let mut block = [0u8; 4];
        let len = block.len();
        let mut scratch = [0u8; MISSION_MAX_FRAME];
        assert_eq!(
            decode_mission_block(&mut block, 0, &mut scratch).unwrap_err(),
            CoreError::InvalidLength
        );
        assert_eq!(
            decode_mission_block(&mut block, len, &mut scratch).unwrap_err(),
            CoreError::InvalidLength
        );
    }

    #[test]
    fn mission_frame_rejects_corruption_and_bad_versions() {
        let header = MissionHeader {
            version: MISSION_VERSION,
            kind: TYPE_PING,
            flags: 0,
            seq: 7,
            timestamp_us: 42,
        };
        let mut encoded = [0u8; 128];
        let len = encode_mission(&header, &[0xAA, 0xBB], &mut encoded).unwrap();
        let mut scratch = [0u8; MISSION_MAX_FRAME];
        encoded[4] ^= 0x40;
        assert_eq!(
            decode_mission(&encoded[..len], &mut scratch).unwrap_err(),
            CoreError::ChecksumMismatch
        );

        let bad = MissionHeader {
            version: 1,
            ..header
        };
        let mut encoded = [0u8; 128];
        let len = encode_mission(&bad, &[], &mut encoded).unwrap();
        assert_eq!(
            decode_mission(&encoded[..len], &mut scratch).unwrap_err(),
            CoreError::UnsupportedVersion
        );
        assert_eq!(
            decode_mission(&[0x01, 0x00, 0x01, 0x00], &mut scratch).unwrap_err(),
            CoreError::FramingError
        );
    }

    #[test]
    fn mission_frame_rejects_oversized_payload() {
        let header = MissionHeader {
            version: MISSION_VERSION,
            kind: TYPE_SETPOINT,
            flags: 0,
            seq: 0,
            timestamp_us: 0,
        };
        let payload = [0u8; MISSION_MAX_PAYLOAD + 1];
        let mut encoded = [0u8; 128];
        assert_eq!(
            encode_mission(&header, &payload, &mut encoded),
            Err(CoreError::InvalidLength)
        );
    }

    #[test]
    fn sequence_and_age_checks_handle_rollover() {
        assert!(sequence_is_newer(10, 9));
        assert!(!sequence_is_newer(9, 9));
        assert!(!sequence_is_newer(9, 10));
        assert!(sequence_is_newer(0, u16::MAX));
        assert!(frame_is_fresh(100, 150, 300));
        assert!(frame_is_fresh(u32::MAX - 5, 2, 100));
        assert!(!frame_is_fresh(100, 401, 300));
    }

    fn build_crsf_frame(channels: &[u16; CRSF_CHANNEL_COUNT]) -> [u8; 26] {
        let mut frame = [0u8; 26];
        frame[0] = CRSF_SYNC;
        // CRSF length counts type, payload and CRC; the sync and length bytes
        // are excluded. The RC frame is therefore 0x18 bytes of length.
        frame[1] = 2 + CRSF_RC_PAYLOAD_LEN as u8;
        frame[2] = CRSF_RC_TYPE;
        for (channel, &value) in channels.iter().enumerate() {
            for bit in 0..11 {
                let index = channel * 11 + bit;
                if value & (1 << bit) != 0 {
                    frame[3 + index / 8] |= 1 << (index % 8);
                }
            }
        }
        frame[25] = crc8_dvb_s2(&frame[2..25]);
        frame
    }

    #[test]
    fn crsf_channels_round_trip() {
        let mut expected = [0u16; CRSF_CHANNEL_COUNT];
        expected[0] = 1500;
        expected[1] = 992;
        expected[2] = 1811;
        let frame = build_crsf_frame(&expected);
        assert_eq!(frame[1], 0x18);
        assert_eq!(crsf_frame_valid(&frame), Ok(CRSF_RC_PAYLOAD_LEN));
        let mut decoded = [0u16; CRSF_CHANNEL_COUNT];
        unpack_crsf_channels(&frame[3..25], &mut decoded).unwrap();
        assert_eq!(decoded, expected);
        assert_eq!(normalise_channel(992, 992, 819), Ok(0.0));
        assert_eq!(normalise_channel(1811, 992, 819), Ok(1.0));
        assert_eq!(
            normalise_channel(0, 0, 0),
            Err(CoreError::InvalidConfiguration)
        );
    }

    #[test]
    fn crsf_rejects_bad_crc_and_short_frames() {
        let channels = [0u16; CRSF_CHANNEL_COUNT];
        let mut frame = build_crsf_frame(&channels);
        frame[25] ^= 0x01;
        assert_eq!(crsf_frame_valid(&frame), Err(CoreError::ChecksumMismatch));
        assert_eq!(
            crsf_frame_valid(&[0xC8, 0x17, 0x16, 0x00, 0x00]),
            Err(CoreError::TruncatedFrame)
        );
    }

    fn next_byte(state: &mut u64) -> u8 {
        *state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (*state >> 56) as u8
    }

    #[test]
    fn cobs_round_trips_random_streams() {
        let mut state = 0x1234_5678_9ABC_DEF0u64;
        let mut input = [0u8; MISSION_MAX_FRAME];
        let mut encoded = [0u8; 128];
        let mut decoded = [0u8; 128];
        for len in 0..=MISSION_MAX_FRAME {
            for byte in input.iter_mut().take(len) {
                *byte = next_byte(&mut state);
            }
            let encoded_len = cobs_encode(&input[..len], &mut encoded).unwrap();
            let decoded_len = cobs_decode(&encoded[..encoded_len], &mut decoded).unwrap();
            assert_eq!(decoded_len, len);
            assert_eq!(&decoded[..len], &input[..len]);
        }
    }

    #[test]
    fn corrupted_random_frames_are_detected() {
        let mut state = 0x0FED_CBA9_8765_4321u64;
        let header = MissionHeader {
            version: 1,
            kind: TYPE_TELEMETRY,
            flags: 0,
            seq: 1,
            timestamp_us: 1,
        };
        let mut encoded = [0u8; 128];
        let mut scratch = [0u8; MISSION_MAX_FRAME];
        for _ in 0..64 {
            let payload = [
                next_byte(&mut state),
                next_byte(&mut state),
                next_byte(&mut state),
            ];
            let len = encode_mission(&header, &payload, &mut encoded).unwrap();
            encoded[3] ^= 0x80;
            assert!(decode_mission(&encoded[..len], &mut scratch).is_err());
        }
    }
}
