//! I/O-free navigation math.
//!
//! The crate holds the algorithms the navigation binary runs: odometry and
//! scan matching today, mapping and planning next. It opens no device, reads no
//! file and owns no clock, so every rule is host-tested with synthetic inputs
//! and the same code runs on the robot or on a command post.
//!
//! Geometry comes from the caller (the `[geometry]` block in `robot.toml`);
//! nothing here parses a config file. The pose convention, the odometry model
//! and the bench calibration steps are documented in `docs/navigation.md`.

#![forbid(unsafe_code)]

mod field;
mod geometry;
mod keyframe;
mod odometry;
mod scan_match;

pub mod synthetic;

pub use field::{DistanceField, FieldError, FieldSample, FieldSpec, MAX_FIELD_CELLS};
pub use geometry::{Point, Pose};
pub use keyframe::{Keyframe, KeyframeError, KeyframePolicy};
pub use odometry::{GeometryError, Odometry, WheelGeometry};
pub use scan_match::{match_scan, MatchConfig, MatchError, MatchResult};
