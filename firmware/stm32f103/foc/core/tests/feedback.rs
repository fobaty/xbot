//! Host tests for the feedback frame, following `docs/specs/foc/feedback.md`.

use xbot_foc_core::feedback::{wire_position, Feedback, StatusCode, FEEDBACK_LEN};
use xbot_foc_core::START_WORD;

/// The golden frame from the specification.
fn golden() -> Feedback {
    Feedback {
        cmd1: 100,
        cmd2: -100,
        speed_r_meas: 200,
        speed_l_meas: -200,
        pos_r: 0x0000_1234,
        pos_l: -0x1234,
        current_left_centi_a: -250,
        current_right_centi_a: 350,
        bat_voltage_centi_v: 2400,
        board_temp_deci_c: 275,
        status: StatusCode::NoError,
        charging: true,
    }
}

const GOLDEN_BYTES: [u8; FEEDBACK_LEN] = [
    0xCD, 0xAB, 0x64, 0x00, 0x9C, 0xFF, 0xC8, 0x00, 0x38, 0xFF, 0x34, 0x12, 0x00, 0x00, 0xCC, 0xED,
    0xFF, 0xFF, 0x06, 0xFF, 0x5E, 0x01, 0x60, 0x09, 0x13, 0x01, 0x00, 0x01, 0x17, 0xA2,
];

/// Independent oracle: XOR each field widened to 16 bits, starting at the
/// start word.
fn oracle(frame: &Feedback) -> u16 {
    let mut sum = START_WORD;
    sum ^= frame.cmd1 as u16;
    sum ^= frame.cmd2 as u16;
    sum ^= frame.speed_r_meas as u16;
    sum ^= frame.speed_l_meas as u16;
    sum ^= frame.pos_r as u16;
    sum ^= frame.pos_l as u16;
    sum ^= frame.bat_voltage_centi_v as u16;
    sum ^= frame.board_temp_deci_c as u16;
    sum ^= u16::from(frame.status.as_u8());
    sum ^= u16::from(frame.charging);
    sum ^= frame.current_left_centi_a as u16;
    sum ^= frame.current_right_centi_a as u16;
    sum
}

fn read_i16(bytes: &[u8], offset: usize) -> i16 {
    i16::from_le_bytes([bytes[offset], bytes[offset + 1]])
}

fn read_i32(bytes: &[u8], offset: usize) -> i32 {
    i32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

mod layout {
    use super::*;

    /// The complete byte image, not just the checksum.
    #[test]
    fn golden_frame_is_byte_exact() {
        assert_eq!(golden().encode(), GOLDEN_BYTES);
        assert_eq!(golden().checksum(), 0xA217);
    }

    /// Every field is little-endian and at its documented offset.
    #[test]
    fn fields_round_trip_from_the_wire_image() {
        let frame = golden();
        let bytes = frame.encode();
        assert_eq!(u16::from_le_bytes([bytes[0], bytes[1]]), START_WORD);
        assert_eq!(read_i16(&bytes, 2), frame.cmd1);
        assert_eq!(read_i16(&bytes, 4), frame.cmd2);
        assert_eq!(read_i16(&bytes, 6), frame.speed_r_meas);
        assert_eq!(read_i16(&bytes, 8), frame.speed_l_meas);
        assert_eq!(read_i32(&bytes, 10), frame.pos_r);
        assert_eq!(read_i32(&bytes, 14), frame.pos_l);
        assert_eq!(bytes[26], frame.status.as_u8());
        assert_eq!(bytes[27], 1);
        assert_eq!(u16::from_le_bytes([bytes[28], bytes[29]]), frame.checksum());
    }

    /// `currentR` on the wire is the left controller's current.
    #[test]
    fn currents_are_crossed() {
        let frame = Feedback {
            current_left_centi_a: 111,
            current_right_centi_a: -222,
            ..Feedback::default()
        };
        let bytes = frame.encode();
        assert_eq!(read_i16(&bytes, 18), 111, "wire currentR");
        assert_eq!(read_i16(&bytes, 20), -222, "wire currentL");
    }

    /// Default frame: zero fields, start word, checksum equal to the start.
    #[test]
    fn default_frame() {
        let bytes = Feedback::default().encode();
        assert_eq!(bytes[..2], [0xCD, 0xAB]);
        assert_eq!(bytes[26], 0);
        assert_eq!(bytes[27], 0);
        assert_eq!(u16::from_le_bytes([bytes[28], bytes[29]]), 0xABCD);
    }
}

mod positions {
    use super::*;

    /// The wire position is the sign-extended low half of the counter.
    #[test]
    fn low_half_is_sign_extended() {
        assert_eq!(wire_position(0x0000_1234), 0x0000_1234);
        assert_eq!(wire_position(0x0001_2345), 0x2345);
        assert_eq!(wire_position(0x0000_8000), -32768);
        assert_eq!(wire_position(0x0001_8000), -32768);
        assert_eq!(wire_position(-1), -1);
        assert_eq!(wire_position(-32_769), 0x7FFF);
    }

    /// The encoded position occupies four bytes; the checksum only sees the
    /// low half, but the high half is still written by the encoder.
    #[test]
    fn checksum_ignores_the_high_half() {
        let low = Feedback {
            pos_r: 0x0000_1234,
            ..Feedback::default()
        };
        let high = Feedback {
            pos_r: 0xFFFF_1234u32 as i32,
            ..Feedback::default()
        };
        assert_eq!(low.checksum(), high.checksum());
        assert_eq!(read_i32(&low.encode(), 10), 0x0000_1234);
        assert_eq!(read_i32(&high.encode(), 10), 0xFFFF_1234_u32 as i32);
    }

    /// A counter that wraps 16 bits is reported as the wrapped value.
    #[test]
    fn counter_wraps_at_16_bits() {
        assert_eq!(wire_position(32_768), -32_768);
        assert_eq!(wire_position(32_769), -32_767);
        assert_eq!(wire_position(-32_769), 32_767);
    }
}

mod status {
    use super::*;

    /// Wire values are stable.
    #[test]
    fn codes_have_fixed_values() {
        let codes = [
            (StatusCode::NoError, 0u8),
            (StatusCode::Battery, 1),
            (StatusCode::Temperature, 2),
            (StatusCode::HallLeft, 3),
            (StatusCode::HallRight, 4),
            (StatusCode::Inactivity, 5),
        ];
        for (code, value) in codes {
            assert_eq!(code.as_u8(), value);
            let bytes = Feedback {
                status: code,
                ..Feedback::default()
            }
            .encode();
            assert_eq!(bytes[26], value);
        }
    }

    /// The charging flag is a single byte and contributes to the low half.
    #[test]
    fn charging_contributes_to_the_low_half() {
        let idle = Feedback::default();
        let charging = Feedback {
            charging: true,
            ..Feedback::default()
        };
        assert_eq!(charging.encode()[27], 1);
        assert_eq!(charging.checksum(), idle.checksum() ^ 0x0001);
    }
}

mod checksum {
    use super::*;

    /// Every field contributes exactly once.
    #[test]
    fn every_field_changes_the_sum() {
        let base = golden();
        let mutated = [
            Feedback {
                cmd1: base.cmd1 ^ 1,
                ..base
            },
            Feedback {
                cmd2: base.cmd2 ^ 1,
                ..base
            },
            Feedback {
                speed_r_meas: base.speed_r_meas ^ 1,
                ..base
            },
            Feedback {
                speed_l_meas: base.speed_l_meas ^ 1,
                ..base
            },
            Feedback {
                pos_r: base.pos_r ^ 1,
                ..base
            },
            Feedback {
                pos_l: base.pos_l ^ 1,
                ..base
            },
            Feedback {
                bat_voltage_centi_v: base.bat_voltage_centi_v ^ 1,
                ..base
            },
            Feedback {
                board_temp_deci_c: base.board_temp_deci_c ^ 1,
                ..base
            },
            Feedback {
                status: StatusCode::Battery,
                ..base
            },
            Feedback {
                charging: !base.charging,
                ..base
            },
            Feedback {
                current_left_centi_a: base.current_left_centi_a ^ 1,
                ..base
            },
            Feedback {
                current_right_centi_a: base.current_right_centi_a ^ 1,
                ..base
            },
        ];
        for frame in mutated {
            assert_eq!(frame.checksum(), oracle(&frame));
            assert_ne!(frame.checksum(), base.checksum());
        }
    }

    /// A deterministic sweep matches an independent oracle on every field.
    #[test]
    fn matches_the_oracle() {
        let mut state = 0x1234_5678u32;
        for _ in 0..512 {
            let mut next = || {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (state >> 16) as i16
            };
            let frame = Feedback {
                cmd1: next(),
                cmd2: next(),
                speed_r_meas: next(),
                speed_l_meas: next(),
                pos_r: wire_position(next() as i32),
                pos_l: wire_position(next() as i32),
                current_left_centi_a: next(),
                current_right_centi_a: next(),
                bat_voltage_centi_v: next(),
                board_temp_deci_c: next(),
                status: StatusCode::HallRight,
                charging: (state & 1) == 1,
            };
            assert_eq!(frame.checksum(), oracle(&frame));
            let bytes = frame.encode();
            assert_eq!(u16::from_le_bytes([bytes[28], bytes[29]]), frame.checksum());
            assert_eq!(read_i32(&bytes, 10), frame.pos_r);
            assert_eq!(read_i32(&bytes, 14), frame.pos_l);
        }
    }
}
