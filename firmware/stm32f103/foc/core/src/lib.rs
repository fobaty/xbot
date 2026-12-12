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
//! frame. Later modules add the input stage, persistence, clocking, control and
//! the FOC core.

#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod feedback;
pub mod link;

pub use feedback::{wire_position, Feedback, StatusCode, FEEDBACK_LEN};
pub use link::{
    checksum, Command, Delivery, DmaBuffer, Frame, FrameError, Link, ModeRequest, Outputs,
    DMA_BUFFER_LEN, FRAME_LEN, START_WORD, TIMEOUT_TICKS,
};
