//! MIT-licensed, hardware-free core of the xbot STM32F103 FOC firmware.
//!
//! This crate is implemented from the behavioural specifications in
//! `docs/specs/foc/` and the public protocol documents. It carries no HAL, no
//! register access and no `unsafe`; the firmware layer feeds it observations
//! and turns its results into peripheral traffic.
//!
//! Module 1 ([`link`]) receives the 9-byte USART2 command frame from the Pico,
//! validates it, keeps the last accepted command and raises the safe state when
//! commands stop arriving. Module 2 ([`feedback`]) builds the 30-byte feedback
//! frame. Module 3 ([`input`] with [`fixmath`] and [`config`]) applies the axis
//! limits, deadband and output range. Later modules add persistence, clocking,
//! control and the FOC core.

#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod config;
pub mod feedback;
pub mod fixmath;
pub mod input;
pub mod link;

pub use feedback::{wire_position, Feedback, StatusCode, FEEDBACK_LEN};
pub use fixmath::{abs_i16, clamp_i16, clamp_i32, filter_low_pass_32, map, rate_limiter_16};
pub use input::{calc_avg_speed, check_input_type, AvgSpeed, Input};
pub use link::{
    checksum, Command, Delivery, DmaBuffer, Frame, FrameError, Link, ModeRequest, Outputs,
    DMA_BUFFER_LEN, FRAME_LEN, START_WORD, TIMEOUT_TICKS,
};
