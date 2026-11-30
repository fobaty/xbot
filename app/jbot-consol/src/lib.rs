//! Host-side pieces of the development debug console.
//!
//! The console is not part of the control path and can never arm the robot.

pub mod cli;
pub mod console;
pub mod link;
pub mod model;
pub mod telemetry;
