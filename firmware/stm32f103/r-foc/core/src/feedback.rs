//! The `SerialFeedback` frame sent to the mission computer.
//!
//! Source of truth: the packed `SerialFeedback` struct and the checksum
//! expression in `xbot-fork/Src/main.c` for the active
//! `FEEDBACK_SERIAL_USART2` build.
//!
//! The struct is `__attribute__((packed))`, 30 bytes, all multi-byte fields
//! little-endian on the Cortex-M3. The checksum XORs every field except itself
//! after the C integer promotions, i.e. the signed `int16_t` fields are
//! sign-extended to 32 bits before the XOR and the result is truncated to
//! `uint16_t`.

/// `sizeof(SerialFeedback)`.
pub const FEEDBACK_LEN: usize = 30;

/// `status_code_mcb_t`.
pub mod status {
    pub const NO_ERROR_MCB: u8 = 0;
    pub const ERROR_MCB_BATTERY: u8 = 1;
    pub const ERROR_MCB_TEMP: u8 = 2;
    pub const ERROR_MCB_HALL_L: u8 = 3;
    pub const ERROR_MCB_HALL_R: u8 = 4;
    pub const ERROR_MCB_INACTIVITY: u8 = 5;
}

/// Field-for-field `SerialFeedback`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Feedback {
    pub start: u16,
    pub cmd1: i16,
    pub cmd2: i16,
    pub speed_r_meas: i16,
    pub speed_l_meas: i16,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r: i16,
    pub current_l: i16,
    pub bat_voltage: i16,
    pub board_temp: i16,
    pub status_code: u8,
    pub is_charging: u8,
    pub checksum: u16,
}

impl Feedback {
    pub const ZERO: Self = Self {
        start: 0,
        cmd1: 0,
        cmd2: 0,
        speed_r_meas: 0,
        speed_l_meas: 0,
        pos_r: 0,
        pos_l: 0,
        current_r: 0,
        current_l: 0,
        bat_voltage: 0,
        board_temp: 0,
        status_code: status::NO_ERROR_MCB,
        is_charging: 0,
        checksum: 0,
    };

    /// The checksum expression from `main.c`, including the C integer
    /// promotions.
    pub fn checksum(&self) -> u16 {
        let xor = i32::from(self.start)
            ^ i32::from(self.cmd1)
            ^ i32::from(self.cmd2)
            ^ i32::from(self.speed_r_meas)
            ^ i32::from(self.speed_l_meas)
            ^ self.pos_r
            ^ self.pos_l
            ^ i32::from(self.bat_voltage)
            ^ i32::from(self.board_temp)
            ^ i32::from(self.status_code)
            ^ i32::from(self.is_charging)
            ^ i32::from(self.current_r)
            ^ i32::from(self.current_l);
        xor as u16
    }

    /// Fill the checksum field the way `main.c` does before transmitting.
    pub fn with_checksum(mut self) -> Self {
        self.checksum = self.checksum();
        self
    }

    /// Packed little-endian wire image.
    pub fn encode(&self) -> [u8; FEEDBACK_LEN] {
        let mut bytes = [0u8; FEEDBACK_LEN];
        bytes[0..2].copy_from_slice(&self.start.to_le_bytes());
        bytes[2..4].copy_from_slice(&self.cmd1.to_le_bytes());
        bytes[4..6].copy_from_slice(&self.cmd2.to_le_bytes());
        bytes[6..8].copy_from_slice(&self.speed_r_meas.to_le_bytes());
        bytes[8..10].copy_from_slice(&self.speed_l_meas.to_le_bytes());
        bytes[10..14].copy_from_slice(&self.pos_r.to_le_bytes());
        bytes[14..18].copy_from_slice(&self.pos_l.to_le_bytes());
        bytes[18..20].copy_from_slice(&self.current_r.to_le_bytes());
        bytes[20..22].copy_from_slice(&self.current_l.to_le_bytes());
        bytes[22..24].copy_from_slice(&self.bat_voltage.to_le_bytes());
        bytes[24..26].copy_from_slice(&self.board_temp.to_le_bytes());
        bytes[26] = self.status_code;
        bytes[27] = self.is_charging;
        bytes[28..30].copy_from_slice(&self.checksum.to_le_bytes());
        bytes
    }
}

impl Default for Feedback {
    fn default() -> Self {
        Self::ZERO
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Feedback {
        Feedback {
            start: 0xABCD,
            cmd1: 123,
            cmd2: -456,
            speed_r_meas: 78,
            speed_l_meas: -90,
            pos_r: 1_234_567,
            pos_l: -7_654_321,
            current_r: 250,
            current_l: -125,
            bat_voltage: 1503,
            board_temp: 25,
            status_code: status::ERROR_MCB_HALL_L,
            is_charging: 1,
            checksum: 0,
        }
    }

    #[test]
    fn layout_matches_the_packed_c_struct() {
        let bytes = sample().with_checksum().encode();
        assert_eq!(bytes.len(), FEEDBACK_LEN);
        // Printed by `tools/feedback_oracle.c` compiled with `cc -O0 -fwrapv`.
        assert_eq!(
            bytes,
            [
                0xCD, 0xAB, 0x7B, 0x00, 0x38, 0xFE, 0x4E, 0x00, 0xA6, 0xFF, 0x87, 0xD6, 0x12, 0x00,
                0x4F, 0x34, 0x8B, 0xFF, 0xFA, 0x00, 0x83, 0xFF, 0xDF, 0x05, 0x19, 0x00, 0x03, 0x01,
                0x13, 0xB2,
            ]
        );
    }

    #[test]
    fn checksum_uses_c_integer_promotion() {
        let feedback = sample();
        // Negative fields are sign-extended before the XOR; the result is
        // truncated to 16 bits. Printed by `tools/feedback_oracle.c`.
        assert_eq!(feedback.checksum(), 0xB213);
    }

    #[test]
    fn checksum_is_excluded_from_its_own_xor() {
        let feedback = sample().with_checksum();
        let mut other = feedback;
        other.checksum ^= 0xFFFF;
        assert_eq!(feedback.checksum(), other.checksum());
    }

    #[test]
    fn all_zero_frame_matches_the_c_initializer() {
        let feedback = Feedback::ZERO;
        assert_eq!(feedback.checksum(), 0);
        assert_eq!(feedback.encode(), [0u8; FEEDBACK_LEN]);
        assert_eq!(feedback.status_code, status::NO_ERROR_MCB);
    }
}
