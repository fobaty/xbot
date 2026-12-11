//! Offline occupancy mapping from a recorded run.
//!
//! A run is the only input and a map file is the only output. The replay
//! recomputes the pose from the recorded wheel positions and gyro rate with the
//! same odometry model the robot uses, then integrates every revolution at that
//! pose. Nothing here reads a sensor or a clock, so the same library can build
//! a map on the robot or on a command post.
//!
//! The format of a run and of a map is documented in `docs/navigation.md`.

#![forbid(unsafe_code)]

mod replay;

pub use replay::{Replay, ReplayConfig, ReplayError, ReplayStats};
