//! Pure Pico firmware codecs. No hardware access, host-tested.
//!
//! Byte layouts live in `docs/protocol.md`. This crate only encodes, decodes
//! and arbitrates values; it never touches a peripheral.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod arbitration;
pub mod console;
pub mod crsf;
pub mod imu;
pub mod mainboard;
pub mod mission;
pub mod radio;
