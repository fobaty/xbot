//! Command and feedback frames for the left cable to the STM32F103.
//!
//! Layouts are frozen in `docs/protocol.md`; the XOR primitive comes from
//! `xbot-core`. The 9-byte command is sent to PA3, the 30-byte feedback arrives
//! from PA2 on GP12/GP13 respectively.

use xbot_core::error::CoreError;
use xbot_core::protocol::xor_checksum16;
use xbot_core::units::clamp;

pub const COMMAND_LEN: usize = 9;
pub const FEEDBACK_LEN: usize = 30;
// The packed `SerialCommand`/`SerialFeedback` structs are little-endian, so the
// 16-bit 0xABCD start word goes on the wire as CD AB.
pub const START_LOW: u8 = 0xCD;
pub const START_HIGH: u8 = 0xAB;
pub const CHECKSUM_LEN: usize = 2;
pub const FEEDBACK_CRC_OFFSET: usize = 28;
pub const FEEDBACK_STATUS_OFFSET: usize = 26;
pub const FEEDBACK_CHARGING_OFFSET: usize = 27;
const POS_R_OFFSET: usize = 10;
const POS_L_OFFSET: usize = 14;
const CURRENT_R_OFFSET: usize = 18;
pub const COMMAND_SCALE: f32 = 1000.0;

/// Mirrors the mainboard's field-wise XOR in `main.c`.
///
/// The C expression XORs 16-bit fields, then `statusCode` and `isCharging` as
/// separate `uint8_t` values. Both bytes therefore land in the low half of the
/// accumulator; packing bytes 26..28 into one little-endian word would put
/// `isCharging` in the high half and break every frame while charging.
///
/// `posR` and `posL` are XORed as `int32_t` and the result is truncated to
/// `uint16_t`, so only their low halves reach the accumulator. XOR-ing every
/// wire word would fold the upper halves in too and invert the value whenever
/// the positions differ in sign.
fn feedback_checksum(frame: &[u8]) -> u16 {
    let mut sum = xor_checksum16(&frame[..POS_R_OFFSET]);
    sum ^= u16::from_le_bytes([frame[POS_R_OFFSET], frame[POS_R_OFFSET + 1]]);
    sum ^= u16::from_le_bytes([frame[POS_L_OFFSET], frame[POS_L_OFFSET + 1]]);
    sum ^= xor_checksum16(&frame[CURRENT_R_OFFSET..FEEDBACK_STATUS_OFFSET]);
    sum ^= u16::from(frame[FEEDBACK_STATUS_OFFSET]);
    sum ^= u16::from(frame[FEEDBACK_CHARGING_OFFSET]);
    sum
}

/// Latest-value command. The motors stay disabled unless `enable` is set.
///
/// The STM32 build defines `TANK_STEERING`, so it does not mix these fields:
/// `steer` is the left wheel command and `speed` is the right wheel command,
/// each in `-1000..=1000`. Both are wheel-speed setpoints because the
/// mainboard runs `SPD_MODE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command {
    pub steer: i16,
    pub speed: i16,
    pub enable: bool,
}

impl Command {
    /// Safe command: both wheel commands zero and motor enable cleared.
    pub const fn disabled() -> Self {
        Self {
            steer: 0,
            speed: 0,
            enable: false,
        }
    }

    /// Zero wheel commands with the bridges enabled.
    ///
    /// The mainboard enables its bridges only while both commanded speeds are
    /// below 50 units, so every balance session starts with this command for
    /// `[control] arm_settle_ms`.
    pub const fn zero_enabled() -> Self {
        Self {
            steer: 0,
            speed: 0,
            enable: true,
        }
    }

    /// Encodes into the caller's buffer, including the little-endian XOR sum.
    pub fn encode(self, out: &mut [u8; COMMAND_LEN]) {
        out[0] = START_LOW;
        out[1] = START_HIGH;
        out[2..4].copy_from_slice(&self.steer.to_le_bytes());
        out[4..6].copy_from_slice(&self.speed.to_le_bytes());
        out[6] = u8::from(self.enable);
        let checksum = xor_checksum16(&out[..7]);
        out[7..9].copy_from_slice(&checksum.to_le_bytes());
    }
}

/// Decoded feedback frame. Raw units are kept: scaled integers belong to the
/// wire, conversion to physical units belongs to the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    pub cmd1: i16,
    pub cmd2: i16,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r_centi_a: i16,
    pub current_l_centi_a: i16,
    pub battery_centi_v: i16,
    /// Board temperature in tenths of a degree Celsius.
    pub board_temp_deci_c: i16,
    pub status_code: u8,
    pub charging: u8,
}

impl Feedback {
    /// Validates framing and checksum before exposing any field.
    pub fn decode(frame: &[u8]) -> Result<Self, CoreError> {
        if frame.len() < FEEDBACK_LEN {
            return Err(CoreError::InvalidLength);
        }
        if frame[0] != START_LOW || frame[1] != START_HIGH {
            return Err(CoreError::FramingError);
        }
        let expected =
            u16::from_le_bytes([frame[FEEDBACK_CRC_OFFSET], frame[FEEDBACK_CRC_OFFSET + 1]]);
        let actual = feedback_checksum(frame);
        if expected != actual {
            return Err(CoreError::ChecksumMismatch);
        }
        Ok(Self {
            cmd1: i16::from_le_bytes([frame[2], frame[3]]),
            cmd2: i16::from_le_bytes([frame[4], frame[5]]),
            speed_r_rpm: i16::from_le_bytes([frame[6], frame[7]]),
            speed_l_rpm: i16::from_le_bytes([frame[8], frame[9]]),
            pos_r: i32::from_le_bytes([frame[10], frame[11], frame[12], frame[13]]),
            pos_l: i32::from_le_bytes([frame[14], frame[15], frame[16], frame[17]]),
            current_r_centi_a: i16::from_le_bytes([frame[18], frame[19]]),
            current_l_centi_a: i16::from_le_bytes([frame[20], frame[21]]),
            battery_centi_v: i16::from_le_bytes([frame[22], frame[23]]),
            board_temp_deci_c: i16::from_le_bytes([frame[24], frame[25]]),
            status_code: frame[26],
            charging: frame[27],
        })
    }

    /// Mean forward wheel speed, in rpm.
    ///
    /// The two motors are mounted mirrored, so a forward roll reports opposite
    /// signs in `speed_r_rpm` and `speed_l_rpm`. `calcAvgSpeed` in the mainboard
    /// firmware averages `speed_l - speed_r` and calls a positive value forward,
    /// so the sign here must match it: an inverted estimate turns the outer
    /// speed loop into positive feedback.
    pub fn forward_speed_rpm(&self) -> f32 {
        (f32::from(self.speed_l_rpm) - f32::from(self.speed_r_rpm)) * 0.5
    }
}

/// Streaming decoder with a fixed buffer; resynchronises on the start marker.
pub struct FeedbackDecoder {
    buffer: [u8; FEEDBACK_LEN],
    filled: usize,
    crc_errors: u32,
}

impl FeedbackDecoder {
    pub const fn new() -> Self {
        Self {
            buffer: [0; FEEDBACK_LEN],
            filled: 0,
            crc_errors: 0,
        }
    }

    pub const fn crc_errors(&self) -> u32 {
        self.crc_errors
    }

    /// Consumes one byte and returns a frame only after length, framing and
    /// checksum validation. Corrupt frames are counted, never emitted.
    pub fn feed(&mut self, byte: u8) -> Option<Feedback> {
        if self.filled == FEEDBACK_LEN {
            self.buffer.copy_within(1.., 0);
            self.filled -= 1;
        }
        self.buffer[self.filled] = byte;
        self.filled += 1;
        if self.filled < FEEDBACK_LEN {
            return None;
        }

        if self.buffer[0] != START_LOW || self.buffer[1] != START_HIGH {
            let mut resume = self.filled;
            for index in 0..self.filled - 1 {
                if self.buffer[index] == START_LOW && self.buffer[index + 1] == START_HIGH {
                    resume = index;
                    break;
                }
            }
            if resume == self.filled {
                self.filled = 0;
            } else {
                self.buffer.copy_within(resume..self.filled, 0);
                self.filled -= resume;
            }
            return None;
        }

        let result = Feedback::decode(&self.buffer[..FEEDBACK_LEN]);
        self.filled = 0;
        match result {
            Ok(feedback) => Some(feedback),
            Err(CoreError::ChecksumMismatch) => {
                self.crc_errors = self.crc_errors.saturating_add(1);
                None
            }
            Err(_) => None,
        }
    }
}

impl Default for FeedbackDecoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Converts bounded per-wheel commands into the left-cable fields.
///
/// The STM32 defines `TANK_STEERING`, so there is no mixer on either side:
/// the `steer` field drives the left wheel and `speed` drives the right wheel.
/// Both values are wheel-speed setpoints (`SPD_MODE`), normalised to
/// `-1000..=1000`. Feeding them through a differential/common-mode mixer would
/// leave one wheel still while the other spins.
pub fn command_from_wheels(left: f32, right: f32, enable: bool) -> Result<Command, CoreError> {
    let to_i16 = |value: f32| -> Result<i16, CoreError> {
        Ok((clamp(value, -1.0, 1.0)? * COMMAND_SCALE) as i16)
    };
    Ok(Command {
        steer: to_i16(left)?,
        speed: to_i16(right)?,
        enable,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn golden_feedback() -> [u8; FEEDBACK_LEN] {
        let mut frame = [0u8; FEEDBACK_LEN];
        frame[0] = START_LOW;
        frame[1] = START_HIGH;
        frame[6..8].copy_from_slice(&12i16.to_le_bytes());
        frame[8..10].copy_from_slice(&(-7i16).to_le_bytes());
        frame[10..14].copy_from_slice(&1234i32.to_le_bytes());
        frame[14..18].copy_from_slice(&(-5i32).to_le_bytes());
        frame[18..20].copy_from_slice(&(-250i16).to_le_bytes());
        frame[22..24].copy_from_slice(&(4200i16).to_le_bytes());
        frame[26] = 3;
        frame[27] = 1;
        seal_checksum(&mut frame);
        frame
    }

    /// Independent copy of the `main.c` expression: XOR each 16-bit field, then
    /// the two trailing `uint8_t` values folded into the low half individually.
    fn seal_checksum(frame: &mut [u8; FEEDBACK_LEN]) {
        let mut crc = 0u16;
        for offset in [0, 2, 4, 6, 8, 10, 14, 18, 20, 22, 24] {
            crc ^= u16::from_le_bytes([frame[offset], frame[offset + 1]]);
        }
        crc ^= u16::from(frame[FEEDBACK_STATUS_OFFSET]);
        crc ^= u16::from(frame[FEEDBACK_CHARGING_OFFSET]);
        frame[FEEDBACK_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
    }

    #[test]
    fn command_matches_documented_layout() {
        let mut bytes = [0u8; COMMAND_LEN];
        Command {
            steer: -1000,
            speed: 500,
            enable: true,
        }
        .encode(&mut bytes);
        assert_eq!(&bytes[0..2], &[0xCD, 0xAB]);
        assert_eq!(i16::from_le_bytes([bytes[2], bytes[3]]), -1000);
        assert_eq!(i16::from_le_bytes([bytes[4], bytes[5]]), 500);
        assert_eq!(bytes[6], 1);
        assert_eq!(
            u16::from_le_bytes([bytes[7], bytes[8]]),
            xor_checksum16(&bytes[..7])
        );
    }

    #[test]
    fn disabled_command_is_centred_and_not_enabled() {
        let mut bytes = [0u8; COMMAND_LEN];
        Command::disabled().encode(&mut bytes);
        assert_eq!(bytes[2..7], [0, 0, 0, 0, 0]);
    }

    #[test]
    fn feedback_decodes_golden_frame() {
        let frame = golden_feedback();
        assert_eq!(&frame[0..2], &[0xCD, 0xAB]);
        let decoded = Feedback::decode(&frame).unwrap();
        assert_eq!(decoded.speed_r_rpm, 12);
        assert_eq!(decoded.speed_l_rpm, -7);
        assert_eq!(decoded.pos_r, 1234);
        assert_eq!(decoded.pos_l, -5);
        assert_eq!(decoded.current_r_centi_a, -250);
        assert_eq!(decoded.battery_centi_v, 4200);
        assert_eq!(decoded.status_code, 3);
        assert_eq!(decoded.charging, 1);
    }

    #[test]
    fn feedback_positions_contribute_only_their_low_half() {
        let mut frame = golden_feedback();
        // Clear the trailing bytes so only the position halves separate the
        // two interpretations.
        frame[FEEDBACK_STATUS_OFFSET] = 0;
        frame[FEEDBACK_CHARGING_OFFSET] = 0;
        seal_checksum(&mut frame);
        // posL = -5 has 0xFFFF in its upper half, so folding every wire word
        // would add 0xFFFF that the mainboard never includes.
        let all_words = xor_checksum16(&frame[..FEEDBACK_CRC_OFFSET]);
        assert_eq!(all_words ^ feedback_checksum(&frame), 0xFFFF);
        assert!(Feedback::decode(&frame).is_ok());
    }

    #[test]
    fn feedback_tail_bytes_are_folded_individually() {
        let mut frame = golden_feedback();
        // Zero both positions so only the trailing bytes separate the two
        // interpretations.
        frame[POS_R_OFFSET..CURRENT_R_OFFSET].fill(0);
        seal_checksum(&mut frame);
        // statusCode = 3, isCharging = 1: the mainboard XORs both as separate
        // low-half values, not as one little-endian word (0x0103).
        let packed = xor_checksum16(&frame[..FEEDBACK_CRC_OFFSET]);
        assert_eq!(packed ^ feedback_checksum(&frame), 0x0101);
        assert!(Feedback::decode(&frame).is_ok());
    }

    #[test]
    fn feedback_accepts_captured_bench_frame() {
        // Captured from PA2 with the wheels lifted on 2026-12-03. posR = -2 and
        // posL = 2 make the upper halves differ, which is the case the previous
        // whole-word XOR rejected.
        let frame = [
            0xCD, 0xAB, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE, 0xFF, 0xFF, 0xFF,
            0x02, 0x00, 0x00, 0x00, 0x0E, 0x00, 0x0C, 0x00, 0xA1, 0x0F, 0x30, 0x01, 0x00, 0x00,
            0xA2, 0x5A,
        ];
        let decoded = Feedback::decode(&frame).unwrap();
        assert_eq!(decoded.pos_r, -2);
        assert_eq!(decoded.pos_l, 2);
        assert_eq!(decoded.current_r_centi_a, 14);
        assert_eq!(decoded.current_l_centi_a, 12);
        assert_eq!(decoded.battery_centi_v, 4001);
        assert_eq!(decoded.board_temp_deci_c, 304);
    }

    #[test]
    fn feedback_rejects_short_corrupt_and_misframed_frames() {
        let mut frame = golden_feedback();
        assert_eq!(
            Feedback::decode(&frame[..FEEDBACK_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        frame[3] ^= 0x01;
        assert_eq!(Feedback::decode(&frame), Err(CoreError::ChecksumMismatch));
        frame = golden_feedback();
        frame[0] = 0x00;
        assert_eq!(Feedback::decode(&frame), Err(CoreError::FramingError));
    }

    #[test]
    fn decoder_resynchronises_and_counts_crc_failures() {
        let mut decoder = FeedbackDecoder::new();
        let frame = golden_feedback();
        for byte in [0x55, 0x00, 0xFF] {
            assert!(decoder.feed(byte).is_none());
        }
        let mut corrupt = frame;
        corrupt[3] ^= 0x80;
        for byte in corrupt {
            assert!(decoder.feed(byte).is_none());
        }
        assert_eq!(decoder.crc_errors(), 1);
        for (index, &byte) in frame.iter().enumerate() {
            let emitted = decoder.feed(byte);
            assert_eq!(emitted.is_some(), index == FEEDBACK_LEN - 1);
        }
        assert_eq!(decoder.crc_errors(), 1);
    }

    #[test]
    fn wheel_mapping_is_bounded_and_tank_steered() {
        let forward = command_from_wheels(0.5, 0.5, true).unwrap();
        assert_eq!(forward.steer, 500);
        assert_eq!(forward.speed, 500);
        let turn = command_from_wheels(-1.0, 1.0, true).unwrap();
        assert_eq!(turn.steer, -1000);
        assert_eq!(turn.speed, 1000);
        assert!(command_from_wheels(f32::NAN, 0.0, true).is_err());
        assert_eq!(
            command_from_wheels(4.0, -4.0, false).unwrap(),
            Command {
                steer: 1000,
                speed: -1000,
                enable: false,
            }
        );
    }

    #[test]
    fn forward_speed_uses_the_mirrored_wheel_difference() {
        let feedback = Feedback {
            cmd1: 0,
            cmd2: 0,
            speed_r_rpm: -40,
            speed_l_rpm: 40,
            pos_r: 0,
            pos_l: 0,
            current_r_centi_a: 0,
            current_l_centi_a: 0,
            battery_centi_v: 4000,
            board_temp_deci_c: 250,
            status_code: 0,
            charging: 0,
        };
        assert_eq!(feedback.forward_speed_rpm(), 40.0);
    }
}
