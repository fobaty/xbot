//! Offline analysis of 50 Hz motion recordings.
//!
//! The reader consumes the JSONL file written by `xbot-mission`'s runtime
//! motion recorder. Features are derived only from recorded fields; the crate
//! never edits `robot.toml`, firmware or a recording. The output is a human
//! report and a machine-readable candidate set (see [`candidates`]).

#![forbid(unsafe_code)]

mod candidates;
mod features;
mod record;
mod report;

pub use candidates::{
    candidate_set, CandidateEvidence, CandidateSet, ProfileCandidate, CANDIDATE_SCHEMA_VERSION,
};
pub use features::{
    analyze, AuthorityFeatures, EventFeatures, FrameTiming, HoldFeatures, LidarFeatures,
    PitchFeatures, PowerFeatures, ProfileFeatures, ProfileTransition, RunFeatures, SensorFeatures,
    SlipFeatures, SpeedFeatures, Stats, TofFeatures,
};
pub use record::{
    read_recording, Event, Frame, Gains, Geometry, LidarRef, Meta, MotionFrame, MotionRun,
    RecordError, FORMAT_VERSION,
};
pub use report::render_report;
