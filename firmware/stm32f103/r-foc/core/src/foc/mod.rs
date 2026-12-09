//! 1:1 port of the Simulink FOC controller and its parameter tables.
//!
//! The C firmware links a Simulink Coder generated model (`BLDC_controller`)
//! twice, once per wheel. This module reproduces it function by function.
//! `tables.rs` is generated from the C initializer; `params.rs` mirrors
//! `BLDC_Init`; `blocks.rs` holds the reusable generated helpers; `lut.rs` the
//! runtime lookup helpers; `model.rs` the step and initialize functions.

pub mod blocks;
pub mod lut;
pub mod model;
pub mod params;
pub mod tables;
