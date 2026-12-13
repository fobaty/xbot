//! I/O-free computation core for XBOT.
//!
//! Every module here is host-tested and independent of hardware. Numeric
//! limits are supplied by the caller from `robot.toml`; no value is hard-coded.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod arm;
pub mod bench;
pub mod calibration;
pub mod config;
pub mod control;
pub mod error;
pub mod filter;
pub mod indicator;
pub mod protocol;
pub mod state;
pub mod tof;
pub mod units;

pub use error::CoreError;
