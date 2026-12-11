//! One 47-byte STL-27L data frame and the byte-stream parser.
//!
//! The layout is fixed by the vendor SDK (`lipkg.h`, `LiDARFrameTypeDef`):
//!
//! ```text
//! offset  size  field
//! 0       1     header        0x54
//! 1       1     version/length 0x2C
//! 2       2     speed         degrees per second, little endian
//! 4       2     start_angle   hundredths of a degree
//! 6       36    12 points     distance mm (u16) + intensity (u8)
//! 42      2     end_angle     hundredths of a degree
//! 44      2     timestamp     milliseconds, wraps every 65.5 s
//! 46      1     CRC-8 over bytes 0..46
//! ```

use crate::crc::crc8;
use crate::{
    ANGLE_LSB_DEG, FRAME_LEN, HEADER, POINTS_PER_FRAME, SAMPLE_HZ, SPEED_LSB_DPS, VERSION_LEN,
};

/// One measurement point. `distance_mm` of zero means the sensor saw no return.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    pub distance_mm: u16,
    pub intensity: u8,
}

/// A decoded frame with the angles converted to degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Rotation speed reported by the motor, in degrees per second.
    pub speed_dps: f32,
    /// Angle of the first point, in degrees clockwise from the forward mark.
    pub start_deg: f32,
    /// Angle of the last point, in degrees clockwise from the forward mark.
    pub end_deg: f32,
    /// Sensor timestamp of the frame, in milliseconds.
    pub timestamp_ms: u16,
    /// Twelve points from `start_deg` to `end_deg`.
    pub points: [Point; POINTS_PER_FRAME],
}

impl Frame {
    /// Angular width of the frame, corrected for the 360-degree wrap.
    pub fn span_deg(&self) -> f32 {
        (self.end_deg - self.start_deg).rem_euclid(360.0)
    }

    /// Angle of point `index`, interpolated exactly as the vendor SDK does.
    pub fn point_angle_deg(&self, index: usize) -> f32 {
        let step = self.span_deg() / (POINTS_PER_FRAME as f32 - 1.0);
        (self.start_deg + index as f32 * step).rem_euclid(360.0)
    }

    /// Rejects frames that decode and pass CRC but cannot describe a real sweep.
    ///
    /// A CRC-valid frame with a stopped motor or a corrupt angle pair would
    /// otherwise place a full turn of points at a single angle. The vendor SDK
    /// bounds the span by `speed * points / sample_rate * 1.5`; the same bound
    /// is used here.
    pub fn plausible(&self) -> bool {
        let max_span = self.speed_dps * POINTS_PER_FRAME as f32 / SAMPLE_HZ as f32 * 1.5;
        self.speed_dps > 0.0 && self.span_deg() <= max_span + ANGLE_LSB_DEG
    }
}

/// Reasons `decode` refuses a fixed-size frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// The slice is not exactly [`FRAME_LEN`] bytes.
    Length,
    /// Byte 0 is not [`HEADER`].
    Header,
    /// Byte 1 is not [`VERSION_LEN`].
    Version,
    /// The CRC trailer does not match the payload.
    Crc,
}

/// Decodes one complete frame. No stream state is involved; see [`FrameParser`].
pub fn decode(bytes: &[u8]) -> Result<Frame, FrameError> {
    if bytes.len() != FRAME_LEN {
        return Err(FrameError::Length);
    }
    if bytes[0] != HEADER {
        return Err(FrameError::Header);
    }
    if bytes[1] != VERSION_LEN {
        return Err(FrameError::Version);
    }
    if crc8(&bytes[..FRAME_LEN - 1]) != bytes[FRAME_LEN - 1] {
        return Err(FrameError::Crc);
    }

    let word = |offset: usize| u16::from_le_bytes([bytes[offset], bytes[offset + 1]]);
    let mut points = [Point::default(); POINTS_PER_FRAME];
    for (index, point) in points.iter_mut().enumerate() {
        let offset = 6 + index * 3;
        point.distance_mm = word(offset);
        point.intensity = bytes[offset + 2];
    }

    Ok(Frame {
        speed_dps: word(2) as f32 * SPEED_LSB_DPS,
        start_deg: word(4) as f32 * ANGLE_LSB_DEG,
        end_deg: word(42) as f32 * ANGLE_LSB_DEG,
        timestamp_ms: word(44),
        points,
    })
}

/// Counters for a live stream. They never reset, so a UI can show rates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ParserStats {
    /// Bytes pushed into the parser.
    pub bytes: u64,
    /// Frames accepted (CRC valid and plausible).
    pub frames: u64,
    /// Frames dropped because the CRC trailer did not match.
    pub crc_errors: u64,
    /// Bytes discarded while searching for a header.
    pub skipped: u64,
    /// CRC-valid frames rejected by [`Frame::plausible`].
    pub implausible: u64,
}

/// Byte-stream parser with the vendor's header/version/data state machine.
///
/// Byte-at-a-time resynchronisation matters: a single dropped byte in the
/// 47-byte frame must cost one frame, not the rest of the revolution.
#[derive(Clone, Debug)]
pub struct FrameParser {
    buffer: [u8; FRAME_LEN],
    length: usize,
    stats: ParserStats,
}

impl Default for FrameParser {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameParser {
    pub const fn new() -> Self {
        Self {
            buffer: [0; FRAME_LEN],
            length: 0,
            stats: ParserStats {
                bytes: 0,
                frames: 0,
                crc_errors: 0,
                skipped: 0,
                implausible: 0,
            },
        }
    }

    /// Cumulative counters since construction.
    pub fn stats(&self) -> ParserStats {
        self.stats
    }

    /// Number of bytes buffered toward the next frame.
    pub fn pending(&self) -> usize {
        self.length
    }

    /// Drops a partially buffered frame and keeps the counters. A reopened
    /// port restarts mid-stream, so bytes from after the gap must not complete
    /// a frame from before it.
    pub fn reset_stream(&mut self) {
        self.length = 0;
    }

    /// Feeds raw bytes and appends every accepted frame to `out`.
    ///
    /// Returns the number of frames appended in this call.
    pub fn feed(&mut self, bytes: &[u8], out: &mut Vec<Frame>) -> usize {
        let before = out.len();
        for &byte in bytes {
            self.stats.bytes += 1;
            match self.length {
                0 => self.start(byte),
                1 => self.version(byte),
                _ => self.data(byte, out),
            }
        }
        out.len() - before
    }

    fn start(&mut self, byte: u8) {
        if byte == HEADER {
            self.buffer[0] = byte;
            self.length = 1;
        } else {
            self.stats.skipped += 1;
        }
    }

    fn version(&mut self, byte: u8) {
        if byte == VERSION_LEN {
            self.buffer[1] = byte;
            self.length = 2;
        } else if byte != HEADER {
            self.length = 0;
            self.stats.skipped += 1;
        }
    }

    fn data(&mut self, byte: u8, out: &mut Vec<Frame>) {
        self.buffer[self.length] = byte;
        self.length += 1;
        if self.length < FRAME_LEN {
            return;
        }
        self.length = 0;
        match decode(&self.buffer) {
            Ok(frame) if frame.plausible() => {
                self.stats.frames += 1;
                out.push(frame);
            }
            Ok(_) => self.stats.implausible += 1,
            Err(_) => self.stats.crc_errors += 1,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::encode;

    /// Frame generated from the vendor table so the bytes are fixed evidence.
    const GOLDEN: [u8; FRAME_LEN] = [
        0x54, 0x2c, 0x10, 0x0e, 0x39, 0x30, 0xe8, 0x03, 0x00, 0x4c, 0x04, 0x14, 0xb0, 0x04, 0x28,
        0x14, 0x05, 0x3c, 0x78, 0x05, 0x50, 0xdc, 0x05, 0x64, 0x40, 0x06, 0x78, 0xa4, 0x06, 0x8c,
        0x08, 0x07, 0xa0, 0x6c, 0x07, 0xb4, 0xd0, 0x07, 0xc8, 0x34, 0x08, 0xdc, 0x17, 0x31, 0xe1,
        0x10, 0xa0,
    ];

    #[test]
    fn golden_frame_decodes() {
        let frame = decode(&GOLDEN).expect("golden frame");
        assert_eq!(frame.speed_dps, 3600.0);
        assert!((frame.start_deg - 123.45).abs() < 1e-3);
        assert!((frame.end_deg - 125.67).abs() < 1e-3);
        assert_eq!(frame.timestamp_ms, 4321);
        assert_eq!(frame.points[0].distance_mm, 1000);
        assert_eq!(frame.points[0].intensity, 0);
        assert_eq!(frame.points[11].distance_mm, 2100);
        assert_eq!(frame.points[11].intensity, 220);
        assert!((frame.span_deg() - 2.22).abs() < 1e-3);
        assert!(frame.plausible());
    }

    #[test]
    fn corrupt_crc_is_refused() {
        let mut bytes = GOLDEN;
        bytes[10] ^= 0x01;
        assert_eq!(decode(&bytes), Err(FrameError::Crc));
    }

    #[test]
    fn wrong_header_and_version_are_refused() {
        let mut bytes = GOLDEN;
        bytes[0] = 0x55;
        assert_eq!(decode(&bytes), Err(FrameError::Header));
        let mut bytes = GOLDEN;
        bytes[1] = 0x2d;
        assert_eq!(decode(&bytes), Err(FrameError::Version));
        assert_eq!(decode(&GOLDEN[..10]), Err(FrameError::Length));
    }

    #[test]
    fn point_angles_include_the_wrap() {
        let frame = decode(&GOLDEN).unwrap();
        for index in 0..POINTS_PER_FRAME {
            let expected = 123.45 + index as f32 * (2.22 / 11.0);
            assert!((frame.point_angle_deg(index) - expected).abs() < 1e-3);
        }
        let wrapping = Frame {
            start_deg: 359.0,
            end_deg: 1.0,
            ..frame
        };
        assert!((wrapping.span_deg() - 2.0).abs() < 1e-3);
        assert!(wrapping.point_angle_deg(11) < 2.0);
    }

    #[test]
    fn implausible_frames_are_refused() {
        let frame = decode(&GOLDEN).unwrap();
        assert!(!Frame {
            speed_dps: 0.0,
            ..frame
        }
        .plausible());
        assert!(!Frame {
            end_deg: 180.0,
            ..frame
        }
        .plausible());
        assert!(Frame {
            speed_dps: 360.0,
            end_deg: 123.65,
            ..frame
        }
        .plausible());
    }

    #[test]
    fn parser_finds_a_frame_after_garbage() {
        let mut parser = FrameParser::new();
        let mut frames = Vec::new();
        let garbage = [0x00, 0x54, 0x00, 0x2c, 0x11];
        parser.feed(&garbage, &mut frames);
        assert!(frames.is_empty());
        parser.feed(&GOLDEN, &mut frames);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.stats().frames, 1);
        assert!(parser.stats().skipped >= 4);
        assert_eq!(parser.pending(), 0);
    }

    #[test]
    fn parser_recovers_after_a_bad_frame() {
        let mut parser = FrameParser::new();
        let mut broken = GOLDEN;
        broken[20] ^= 0xff;
        let mut stream = Vec::new();
        stream.extend_from_slice(&broken);
        stream.extend_from_slice(&GOLDEN);
        let mut frames = Vec::new();
        parser.feed(&stream, &mut frames);
        assert_eq!(parser.stats().crc_errors, 1);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0], decode(&GOLDEN).unwrap());
    }

    #[test]
    fn resetting_the_stream_keeps_the_counters() {
        let mut parser = FrameParser::new();
        let mut frames = Vec::new();
        parser.feed(&GOLDEN[..20], &mut frames);
        assert_eq!(parser.pending(), 20);
        assert_eq!(parser.stats().bytes, 20);
        parser.reset_stream();
        assert_eq!(parser.pending(), 0);
        assert_eq!(parser.stats().bytes, 20);
        parser.feed(&GOLDEN, &mut frames);
        assert_eq!(parser.stats().frames, 1);
        assert_eq!(parser.stats().bytes, 20 + FRAME_LEN as u64);
        assert_eq!(parser.pending(), 0);
    }

    #[test]
    fn parser_survives_split_reads() {
        let mut parser = FrameParser::new();
        let mut frames = Vec::new();
        for chunk in GOLDEN.chunks(7) {
            parser.feed(chunk, &mut frames);
        }
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.stats().bytes, FRAME_LEN as u64);
    }

    #[test]
    fn encoder_round_trips() {
        let bytes = encode(10.0, 2.0, 3600.0, 99, &[1; 12], &[2; 12]);
        let frame = decode(&bytes).unwrap();
        assert_eq!(
            frame.points[0],
            Point {
                distance_mm: 1,
                intensity: 2
            }
        );
        assert_eq!(frame.timestamp_ms, 99);
    }
}
