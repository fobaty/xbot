//! Streaming CRSF codec for the XR1 receiver on UART1.
//!
//! Framing and CRC are delegated to `xbot-core`. The decoder resynchronises
//! after noise and counts corrupt frames instead of emitting them; the
//! telemetry writers build the frames the Pico sends back through the receiver.

use xbot_core::error::CoreError;
use xbot_core::protocol::{
    crc8_dvb_s2, crsf_frame_valid, CRSF_BATTERY_PAYLOAD_LEN, CRSF_BATTERY_TYPE,
    CRSF_FLIGHT_MODE_MAX, CRSF_FLIGHT_MODE_TYPE, CRSF_SYNC,
};

pub const CRSF_MAX_FRAME: usize = 64;

/// Sync, length, type and CRC around an empty payload.
const CRSF_FRAME_OVERHEAD: usize = 4;
pub const CRSF_BATTERY_FRAME_LEN: usize = CRSF_BATTERY_PAYLOAD_LEN + CRSF_FRAME_OVERHEAD;
pub const CRSF_FLIGHT_MODE_FRAME_LEN: usize = CRSF_FLIGHT_MODE_MAX + CRSF_FRAME_OVERHEAD;

/// Writes one complete frame and returns its length, or `None` when `out` is
/// too small. Callers pass fixed buffers, so a failure is a programming error.
fn write_frame(out: &mut [u8], kind: u8, payload: &[u8]) -> Option<usize> {
    let total = payload.len() + CRSF_FRAME_OVERHEAD;
    if payload.len() > 60 || out.len() < total {
        return None;
    }
    out[0] = CRSF_SYNC;
    // The length byte counts the type, payload and CRC, not sync and length.
    out[1] = (payload.len() + 2) as u8;
    out[2] = kind;
    out[3..3 + payload.len()].copy_from_slice(payload);
    out[total - 1] = crc8_dvb_s2(&out[2..total - 1]);
    Some(total)
}

/// Builds a battery-sensor frame from centi-unit inputs: the caller passes
/// centivolts and centiamps, the wire gets the CRSF 0.1 V and 0.1 A steps.
///
/// EdgeTX scales those fields by one decimal, so forwarding centi-units would
/// read ten times too high on the handset. Capacity stays in mAh and the
/// percentage is already whole percent.
pub fn battery_frame(
    voltage_centi_v: u16,
    current_centi_a: u16,
    capacity_mah: u32,
    remaining_pct: u8,
    out: &mut [u8; CRSF_BATTERY_FRAME_LEN],
) -> usize {
    let mut payload = [0u8; CRSF_BATTERY_PAYLOAD_LEN];
    let voltage_deci_v = voltage_centi_v.saturating_add(5) / 10;
    let current_deci_a = current_centi_a.saturating_add(5) / 10;
    payload[0..2].copy_from_slice(&voltage_deci_v.to_be_bytes());
    payload[2..4].copy_from_slice(&current_deci_a.to_be_bytes());
    payload[4..7].copy_from_slice(&capacity_mah.min(0x00FF_FFFF).to_be_bytes()[1..]);
    payload[7] = remaining_pct.min(100);
    write_frame(out, CRSF_BATTERY_TYPE, &payload).unwrap_or(0)
}

/// Builds a flight-mode frame from ASCII text. A longer label is truncated at
/// the CRSF limit rather than rejected, so a state rename cannot silence the
/// transmitter display.
pub fn flight_mode_frame(mode: &str, out: &mut [u8; CRSF_FLIGHT_MODE_FRAME_LEN]) -> usize {
    let bytes = mode.as_bytes();
    let length = bytes.len().min(CRSF_FLIGHT_MODE_MAX);
    write_frame(out, CRSF_FLIGHT_MODE_TYPE, &bytes[..length]).unwrap_or(0)
}

/// Reassembles CRSF frames from a byte stream.
pub struct CrsfDecoder {
    buffer: [u8; CRSF_MAX_FRAME],
    filled: usize,
    crc_errors: u32,
}

impl CrsfDecoder {
    pub const fn new() -> Self {
        Self {
            buffer: [0; CRSF_MAX_FRAME],
            filled: 0,
            crc_errors: 0,
        }
    }

    pub const fn crc_errors(&self) -> u32 {
        self.crc_errors
    }

    /// Returns a validated frame and its length, or `None` while incomplete.
    pub fn feed(&mut self, byte: u8) -> Option<([u8; CRSF_MAX_FRAME], usize)> {
        if self.filled == CRSF_MAX_FRAME {
            self.buffer.copy_within(1.., 0);
            self.filled -= 1;
        }
        self.buffer[self.filled] = byte;
        self.filled += 1;
        if self.filled < 3 {
            return None;
        }
        if self.buffer[0] != CRSF_SYNC {
            let mut resume = self.filled;
            for index in 0..self.filled {
                if self.buffer[index] == CRSF_SYNC {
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

        // CRSF length counts type, payload and CRC; the sync and length bytes
        // are not part of it.
        let total = usize::from(self.buffer[1]) + 2;
        if total > CRSF_MAX_FRAME {
            self.filled = 0;
            return None;
        }
        if self.filled < total {
            return None;
        }

        let result = crsf_frame_valid(&self.buffer[..total]);
        self.filled = 0;
        match result {
            Ok(_) => Some((self.buffer, total)),
            Err(CoreError::ChecksumMismatch) => {
                self.crc_errors = self.crc_errors.saturating_add(1);
                None
            }
            Err(_) => None,
        }
    }
}

impl Default for CrsfDecoder {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use xbot_core::protocol::{crc8_dvb_s2, CRSF_RC_PAYLOAD_LEN, CRSF_RC_TYPE};

    fn golden_frame() -> [u8; 26] {
        let mut frame = [0u8; 26];
        frame[0] = CRSF_SYNC;
        frame[1] = 2 + CRSF_RC_PAYLOAD_LEN as u8;
        frame[2] = CRSF_RC_TYPE;
        frame[3] = 0x80;
        frame[25] = crc8_dvb_s2(&frame[2..25]);
        frame
    }

    #[test]
    fn resynchronises_and_returns_valid_frame() {
        let mut decoder = CrsfDecoder::new();
        let frame = golden_frame();
        for byte in [0x11, 0x22] {
            assert!(decoder.feed(byte).is_none());
        }
        let mut emitted = None;
        for (index, &byte) in frame.iter().enumerate() {
            let result = decoder.feed(byte);
            if index == frame.len() - 1 {
                emitted = result;
            } else {
                assert!(result.is_none());
            }
        }
        let (bytes, len) = emitted.expect("frame");
        assert_eq!(len, frame.len());
        assert_eq!(&bytes[..len], &frame);
    }

    #[test]
    fn back_to_back_frames_do_not_steal_each_others_sync() {
        let mut decoder = CrsfDecoder::new();
        let frame = golden_frame();
        let mut emitted = 0;
        for _ in 0..2 {
            for &byte in &frame {
                if decoder.feed(byte).is_some() {
                    emitted += 1;
                }
            }
        }
        assert_eq!(emitted, 2);
        assert_eq!(decoder.crc_errors(), 0);
    }

    #[test]
    fn corrupt_frame_is_counted_not_emitted() {
        let mut decoder = CrsfDecoder::new();
        let mut frame = golden_frame();
        frame[25] ^= 0x01;
        for byte in frame {
            assert!(decoder.feed(byte).is_none());
        }
        assert_eq!(decoder.crc_errors(), 1);
    }

    #[test]
    fn oversized_declared_length_is_dropped() {
        let mut decoder = CrsfDecoder::new();
        for byte in [CRSF_SYNC, 0xFF, 0x16] {
            assert!(decoder.feed(byte).is_none());
        }
        assert_eq!(decoder.crc_errors(), 0);
    }

    #[test]
    fn battery_frame_matches_the_crsf_layout() {
        let mut frame = [0u8; CRSF_BATTERY_FRAME_LEN];
        // 36.58 V and 12.34 A in centi-units become 366 and 123 on the wire.
        let length = battery_frame(3658, 1234, 0x01_0203, 87, &mut frame);
        assert_eq!(length, CRSF_BATTERY_FRAME_LEN);
        assert_eq!(crsf_frame_valid(&frame), Ok(CRSF_BATTERY_PAYLOAD_LEN));
        assert_eq!(frame[2], CRSF_BATTERY_TYPE);
        assert_eq!(&frame[3..5], &366u16.to_be_bytes());
        assert_eq!(&frame[5..7], &123u16.to_be_bytes());
        assert_eq!(&frame[7..10], &[0x01, 0x02, 0x03]);
        assert_eq!(frame[10], 87);
    }

    #[test]
    fn battery_rounds_to_the_wire_step() {
        let mut frame = [0u8; CRSF_BATTERY_FRAME_LEN];
        battery_frame(3654, 1234, 0, 50, &mut frame);
        assert_eq!(&frame[3..5], &365u16.to_be_bytes());
        battery_frame(3655, 1235, 0, 50, &mut frame);
        assert_eq!(&frame[3..5], &366u16.to_be_bytes());
        assert_eq!(&frame[5..7], &124u16.to_be_bytes());
    }

    #[test]
    fn battery_capacity_and_percent_saturate() {
        let mut frame = [0u8; CRSF_BATTERY_FRAME_LEN];
        battery_frame(0, 0, u32::MAX, 250, &mut frame);
        assert_eq!(crsf_frame_valid(&frame), Ok(CRSF_BATTERY_PAYLOAD_LEN));
        assert_eq!(&frame[7..10], &[0xFF, 0xFF, 0xFF]);
        assert_eq!(frame[10], 100);
    }

    #[test]
    fn flight_mode_is_truncated_to_the_transmitter_limit() {
        let mut frame = [0u8; CRSF_FLIGHT_MODE_FRAME_LEN];
        let length = flight_mode_frame("BALANCE REASSERTED", &mut frame);
        assert_eq!(length, CRSF_FLIGHT_MODE_FRAME_LEN);
        assert_eq!(crsf_frame_valid(&frame), Ok(CRSF_FLIGHT_MODE_MAX));
        assert_eq!(frame[2], CRSF_FLIGHT_MODE_TYPE);
        assert_eq!(&frame[3..3 + CRSF_FLIGHT_MODE_MAX], b"BALANCE REASSERT");
    }

    #[test]
    fn encoded_frames_round_trip_through_the_decoder() {
        let mut decoder = CrsfDecoder::new();
        let mut battery = [0u8; CRSF_BATTERY_FRAME_LEN];
        let mut mode = [0u8; CRSF_FLIGHT_MODE_FRAME_LEN];
        let battery_len = battery_frame(4100, 25, 0, 100, &mut battery);
        let mode_len = flight_mode_frame("BALANCE", &mut mode);
        let mut emitted = 0;
        for &byte in battery[..battery_len].iter().chain(&mode[..mode_len]) {
            if let Some((_, length)) = decoder.feed(byte) {
                assert!(length > 0);
                emitted += 1;
            }
        }
        assert_eq!(emitted, 2);
        assert_eq!(decoder.crc_errors(), 0);
    }
}
