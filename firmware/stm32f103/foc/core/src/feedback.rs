//! Builder for the 30-byte USART2 feedback frame.
//!
//! The Pico consumes one frame every 10 ms. This module owns the byte image and
//! the checksum; the transmit path (DMA, ready/busy, abort timeout) belongs to
//! the firmware layer. The contract is `docs/specs/foc/feedback.md`; the layout
//! is owned by `docs/protocol.md`.
//!
//! Two shipped asymmetries are preserved on purpose:
//!
//! - the wire field `currentR` carries the left controller's DC-link current
//!   and `currentL` the right one;
//! - the wire position fields carry only the sign-extended low 16 bits of the
//!   32-bit odometry counters.

use crate::link::START_WORD;

/// Length of one feedback frame on the wire, in bytes.
pub const FEEDBACK_LEN: usize = 30;

/// Error code reported in the frame.
///
/// The numeric values are the wire values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum StatusCode {
    /// Everything is healthy.
    #[default]
    NoError = 0,
    /// Battery is empty; the board powers off.
    Battery = 1,
    /// Mainboard is too hot; the board powers off.
    Temperature = 2,
    /// Left hall sensor error; motors are disabled.
    HallLeft = 3,
    /// Right hall sensor error; motors are disabled.
    HallRight = 4,
    /// No motion for too long; the board powers off.
    Inactivity = 5,
}

impl StatusCode {
    /// Wire value of the code.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }
}

/// One feedback frame, described by physical signals.
///
/// The current fields are named by the controller that produced them, not by
/// the wire field name: `current_left_centi_a` is encoded into the field the
/// protocol calls `currentR`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Feedback {
    /// Left wheel command, already mapped and limited, as sent to the motor.
    pub cmd1: i16,
    /// Right wheel command, already mapped and limited, as sent to the motor.
    pub cmd2: i16,
    /// Right controller measured speed, rpm.
    pub speed_r_meas: i16,
    /// Left controller measured speed, rpm.
    pub speed_l_meas: i16,
    /// Right controller odometry in hall ticks, as reported on the wire.
    ///
    /// Build it with [`wire_position`] to reproduce the shipped 16-bit range.
    pub pos_r: i32,
    /// Left controller odometry in hall ticks, as reported on the wire.
    pub pos_l: i32,
    /// Left controller DC-link current, hundredths of an ampere.
    pub current_left_centi_a: i16,
    /// Right controller DC-link current, hundredths of an ampere.
    pub current_right_centi_a: i16,
    /// Calibrated battery voltage, hundredths of a volt.
    pub bat_voltage_centi_v: i16,
    /// Board temperature, tenths of a degree Celsius.
    pub board_temp_deci_c: i16,
    /// Error code.
    pub status: StatusCode,
    /// True while the charger pin reads active.
    pub charging: bool,
}

/// Narrow a 32-bit odometry counter to the value the frame reports.
///
/// The shipped build reads the counter through a 16-bit view, so the frame only
/// ever carries `counter as i16`, sign-extended back to `i32`. Callers pass the
/// full counter here instead of casting ad hoc.
#[must_use]
pub const fn wire_position(odometry: i32) -> i32 {
    (odometry as i16) as i32
}

impl Feedback {
    /// Field-wise wrapping XOR checksum, truncated to the wire width.
    ///
    /// `pos_r` and `pos_l` participate at full 32-bit width; only the low 16
    /// bits survive the truncation. `charging` is folded into the low half and
    /// the status code is zero-extended.
    #[must_use]
    pub const fn checksum(&self) -> u16 {
        let mut sum = START_WORD
            ^ (self.cmd1 as u16)
            ^ (self.cmd2 as u16)
            ^ (self.speed_r_meas as u16)
            ^ (self.speed_l_meas as u16)
            ^ (self.pos_r as u16)
            ^ (self.pos_l as u16);
        sum ^= self.bat_voltage_centi_v as u16;
        sum ^= self.board_temp_deci_c as u16;
        sum ^= self.status.as_u8() as u16;
        if self.charging {
            sum ^= 1;
        }
        sum ^= self.current_left_centi_a as u16;
        sum ^= self.current_right_centi_a as u16;
        sum
    }

    /// Complete 30-byte little-endian image, checksum included.
    ///
    /// The checksum is computed from the current field values on every call.
    #[must_use]
    pub fn encode(&self) -> [u8; FEEDBACK_LEN] {
        let mut out = [0u8; FEEDBACK_LEN];
        out[0..2].copy_from_slice(&START_WORD.to_le_bytes());
        out[2..4].copy_from_slice(&self.cmd1.to_le_bytes());
        out[4..6].copy_from_slice(&self.cmd2.to_le_bytes());
        out[6..8].copy_from_slice(&self.speed_r_meas.to_le_bytes());
        out[8..10].copy_from_slice(&self.speed_l_meas.to_le_bytes());
        out[10..14].copy_from_slice(&self.pos_r.to_le_bytes());
        out[14..18].copy_from_slice(&self.pos_l.to_le_bytes());
        out[18..20].copy_from_slice(&self.current_left_centi_a.to_le_bytes());
        out[20..22].copy_from_slice(&self.current_right_centi_a.to_le_bytes());
        out[22..24].copy_from_slice(&self.bat_voltage_centi_v.to_le_bytes());
        out[24..26].copy_from_slice(&self.board_temp_deci_c.to_le_bytes());
        out[26] = self.status.as_u8();
        out[27] = u8::from(self.charging);
        out[28..30].copy_from_slice(&self.checksum().to_le_bytes());
        out
    }
}
