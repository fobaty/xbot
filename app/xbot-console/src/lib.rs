//! Host-side pieces of the XBOT Pico 2 W debug console.
//!
//! The console can request arming (heartbeat-gated) but never bypasses the
//! firmware safety evidence. Parsing, state, and recording are pure so they are
//! host-tested without a serial port or a window.

pub mod app;
pub mod attitude;
pub mod check;
pub mod check_run;
pub mod cli;
pub mod console;
pub mod joystick;
pub mod link;
pub mod model;
pub mod protocol;
pub mod record;
pub mod telemetry;
pub mod theme;
pub mod trend;
