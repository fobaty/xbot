//! Streaming CRSF decoder for the XR1 receiver on UART1.
//!
//! Framing and CRC are delegated to `xbot-core`. The decoder resynchronises
//! after noise and counts corrupt frames instead of emitting them.

use xbot_core::error::CoreError;
use xbot_core::protocol::{crsf_frame_valid, CRSF_SYNC};

pub const CRSF_MAX_FRAME: usize = 64;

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
}
