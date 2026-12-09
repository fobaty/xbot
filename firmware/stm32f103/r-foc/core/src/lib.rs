//! I/O-free core for the XBOT STM32F103 FOC firmware.
//!
//! Everything here is pure computation and host-tested. Hardware access lives
//! in the `r-foc-fw` crate. The clock and timer numbers mirror the pinned C
//! firmware so the Rust port keeps the same real-time timing.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod adc;
pub mod buzzer;
pub mod clock;
pub mod comms;
pub mod config;
pub mod control;
pub mod eeprom;
pub mod feedback;
pub mod fixmath;
pub mod foc;
pub mod input;
pub mod melody;
pub mod motor;
pub mod persist;
