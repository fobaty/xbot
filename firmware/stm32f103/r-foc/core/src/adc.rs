//! ADC acquisition layout shared with the C firmware.
//!
//! Source of truth: `adc_buf_t` (`Inc/defines.h`), `MX_ADC1_Init` and
//! `MX_ADC2_Init` (`Src/setup.c`).
//!
//! The two ADCs run in regular simultaneous dual mode. The common data
//! register (`ADC1->DR`) packs the master result in the low half-word and the
//! slave result in the high half-word, so a single 32-bit DMA word carries one
//! rank of both ADCs. `DMA1_Channel1` transfers five such words into
//! [`AdcBuffer`], which is exactly the ten half-words of the C struct.
//!
//! | DMA word | Low half-word (`ADC1`) | High half-word (`ADC2`) |
//! |---|---|---|
//! | 0 | `dc_r` (rank 1, ch11) | `dc_l` (rank 1, ch10) |
//! | 1 | `rl_a` (rank 2, ch0) | `rl_b` (rank 2, ch13) |
//! | 2 | `rr_b` (rank 3, ch14) | `rr_c` (rank 3, ch15) |
//! | 3 | `batt1` (rank 4, ch12) | `l_tx2` (rank 4, ch2) |
//! | 4 | `temp` (rank 5, ch16) | `l_rx2` (rank 5, ch3) |
//!
//! The C names are kept in the field docs; the Rust names are snake_case.

/// Number of 32-bit DMA words per ADC trigger.
pub const DMA_WORDS: usize = 5;

/// Number of ADC conversions in each regular sequence.
pub const SEQUENCE_LEN: u8 = 5;

/// ADC regular-sequence length field (`SQR1.L`) value: `NbrOfConversion - 1`.
pub const SQR1_L: u32 = SEQUENCE_LEN as u32 - 1;

/// Sampling-time encoding shared by all channels (`SMPR1`/`SMPR2`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum SampleTime {
    Cycles1_5 = 0,
    Cycles7_5 = 1,
    Cycles13_5 = 2,
    Cycles28_5 = 3,
    Cycles41_5 = 4,
    Cycles55_5 = 5,
    Cycles71_5 = 6,
    Cycles239_5 = 7,
}

/// One entry of a regular conversion sequence.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct AdcStep {
    pub channel: u8,
    pub sample: SampleTime,
}

/// `MX_ADC1_Init`: master sequence. Rank order is the order written to `SQR3`.
pub const ADC1_SEQUENCE: [AdcStep; SEQUENCE_LEN as usize] = [
    // pc1 left cur  ->  right
    AdcStep {
        channel: 11,
        sample: SampleTime::Cycles1_5,
    },
    // pa0 right a   ->  left
    AdcStep {
        channel: 0,
        sample: SampleTime::Cycles7_5,
    },
    // pc4 left b   -> right
    AdcStep {
        channel: 14,
        sample: SampleTime::Cycles7_5,
    },
    // pc2 vbat
    AdcStep {
        channel: 12,
        sample: SampleTime::Cycles7_5,
    },
    // internal temperature sensor
    AdcStep {
        channel: 16,
        sample: SampleTime::Cycles239_5,
    },
];

/// `MX_ADC2_Init`: slave sequence. Rank order is the order written to `SQR3`.
pub const ADC2_SEQUENCE: [AdcStep; SEQUENCE_LEN as usize] = [
    // pc0 right cur   -> left
    AdcStep {
        channel: 10,
        sample: SampleTime::Cycles1_5,
    },
    // pc3 right b   -> left
    AdcStep {
        channel: 13,
        sample: SampleTime::Cycles7_5,
    },
    // pc5 left c   -> right
    AdcStep {
        channel: 15,
        sample: SampleTime::Cycles7_5,
    },
    // pa2 uart-l-tx
    AdcStep {
        channel: 2,
        sample: SampleTime::Cycles7_5,
    },
    // pa3 uart-l-rx
    AdcStep {
        channel: 3,
        sample: SampleTime::Cycles7_5,
    },
];

/// The internal temperature sensor channel.
pub const TEMP_SENSOR_CHANNEL: u8 = 16;

/// DMA target: the ten half-words of the C `adc_buf_t`, in the same order.
///
/// `align(4)` matches the 32-bit DMA transfers and keeps the base address
/// suitable for word access.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(C, align(4))]
pub struct AdcBuffer {
    /// `dcr`: ADC1 rank 1, right DC-link current (PC1).
    pub dc_r: u16,
    /// `dcl`: ADC2 rank 1, left DC-link current (PC0).
    pub dc_l: u16,
    /// `rlA`: ADC1 rank 2, left phase A (PA0).
    pub rl_a: u16,
    /// `rlB`: ADC2 rank 2, left phase B (PC3).
    pub rl_b: u16,
    /// `rrB`: ADC1 rank 3, right phase B (PC4).
    pub rr_b: u16,
    /// `rrC`: ADC2 rank 3, right phase C (PC5).
    pub rr_c: u16,
    /// `batt1`: ADC1 rank 4, battery voltage (PC2).
    pub batt1: u16,
    /// `l_tx2`: ADC2 rank 4, PA2.
    pub l_tx2: u16,
    /// `temp`: ADC1 rank 5, internal temperature sensor.
    pub temp: u16,
    /// `l_rx2`: ADC2 rank 5, PA3.
    pub l_rx2: u16,
}

impl AdcBuffer {
    pub const ZERO: Self = Self {
        dc_r: 0,
        dc_l: 0,
        rl_a: 0,
        rl_b: 0,
        rr_b: 0,
        rr_c: 0,
        batt1: 0,
        l_tx2: 0,
        temp: 0,
        l_rx2: 0,
    };
}

/// `ADC_SQR3` value for a regular sequence: five 5-bit channel numbers.
pub const fn sqr3_value(sequence: &[AdcStep; SEQUENCE_LEN as usize]) -> u32 {
    let mut value = 0;
    let mut rank = 0;
    while rank < SEQUENCE_LEN as usize {
        value |= (sequence[rank].channel as u32) << (5 * rank);
        rank += 1;
    }
    value
}

/// `ADC_SMPR1` value: 3 bits per channel for channels 10..=17.
pub const fn smpr1_value(sequence: &[AdcStep; SEQUENCE_LEN as usize]) -> u32 {
    let mut value = 0;
    let mut rank = 0;
    while rank < SEQUENCE_LEN as usize {
        let channel = sequence[rank].channel as u32;
        if channel >= 10 {
            value |= (sequence[rank].sample as u32) << (3 * (channel - 10));
        }
        rank += 1;
    }
    value
}

/// `ADC_SMPR2` value: 3 bits per channel for channels 0..=9.
pub const fn smpr2_value(sequence: &[AdcStep; SEQUENCE_LEN as usize]) -> u32 {
    let mut value = 0;
    let mut rank = 0;
    while rank < SEQUENCE_LEN as usize {
        let channel = sequence[rank].channel as u32;
        if channel < 10 {
            value |= (sequence[rank].sample as u32) << (3 * channel);
        }
        rank += 1;
    }
    value
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, offset_of, size_of};

    #[test]
    fn buffer_matches_c_layout() {
        assert_eq!(size_of::<AdcBuffer>(), 20);
        assert_eq!(align_of::<AdcBuffer>(), 4);
        assert_eq!(offset_of!(AdcBuffer, dc_r), 0);
        assert_eq!(offset_of!(AdcBuffer, dc_l), 2);
        assert_eq!(offset_of!(AdcBuffer, rl_a), 4);
        assert_eq!(offset_of!(AdcBuffer, rl_b), 6);
        assert_eq!(offset_of!(AdcBuffer, rr_b), 8);
        assert_eq!(offset_of!(AdcBuffer, rr_c), 10);
        assert_eq!(offset_of!(AdcBuffer, batt1), 12);
        assert_eq!(offset_of!(AdcBuffer, l_tx2), 14);
        assert_eq!(offset_of!(AdcBuffer, temp), 16);
        assert_eq!(offset_of!(AdcBuffer, l_rx2), 18);
    }

    #[test]
    fn adc1_sequence_matches_setup_c() {
        assert_eq!(sqr3_value(&ADC1_SEQUENCE), 0x0106_380B);
        assert_eq!(smpr1_value(&ADC1_SEQUENCE), 0x001C_1040);
        assert_eq!(smpr2_value(&ADC1_SEQUENCE), 0x0000_0001);
    }

    #[test]
    fn adc2_sequence_matches_setup_c() {
        assert_eq!(sqr3_value(&ADC2_SEQUENCE), 0x0031_3DAA);
        assert_eq!(smpr1_value(&ADC2_SEQUENCE), 0x0000_8200);
        assert_eq!(smpr2_value(&ADC2_SEQUENCE), 0x0000_0240);
    }

    #[test]
    fn sequence_length_matches_five_conversions() {
        assert_eq!(SEQUENCE_LEN, 5);
        assert_eq!(SQR1_L, 4);
        assert_eq!(DMA_WORDS, 5);
        assert_eq!(TEMP_SENSOR_CHANNEL, ADC1_SEQUENCE[4].channel);
    }
}
