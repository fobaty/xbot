//! LDROBOT STL-27L (D800) frame parser and revolution builder.
//!
//! This crate is the I/O-free part of the LiDAR driver: bytes in, one polar
//! scan per revolution out. Opening the serial port, setting 921600 8N1 and
//! sending the motor command belong to the caller, so every rule here is
//! host-tested without hardware and the same code serves live capture and
//! replay.
//!
//! The wire format, timing and angle convention are documented in
//! `docs/lidar.md`. Numeric limits used by the scan builder are passed in by
//! the caller; nothing here reads `robot.toml`.

#![forbid(unsafe_code)]

pub mod crc;
pub mod frame;
pub mod scan;

#[cfg(test)]
mod testgen;

pub use frame::{Frame, FrameError, FrameParser, ParserStats, Point};
pub use scan::{Scan, ScanBuilder, ScanConfig, ScanConfigError, ScanStats};

/// Bytes in one STL-27L data frame, including the CRC trailer.
pub const FRAME_LEN: usize = 47;

/// Measurement points carried by one frame.
pub const POINTS_PER_FRAME: usize = 12;

/// Frame header byte.
pub const HEADER: u8 = 0x54;

/// Frame version/length byte (`0x2C` is the only value the model sends).
pub const VERSION_LEN: u8 = 0x2C;

/// Internal measurement rate of the STL-27L, in samples per second.
pub const SAMPLE_HZ: u32 = 21_600;

/// Degrees per angle unit in the frame (`start_angle`, `end_angle`).
pub const ANGLE_LSB_DEG: f32 = 0.01;

/// Motor speed unit in the frame: whole degrees per second.
pub const SPEED_LSB_DPS: f32 = 1.0;
