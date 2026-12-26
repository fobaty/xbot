//! Offline analysis of 50 Hz motion recordings.
//!
//! The reader consumes the JSONL file written by `xbot-mission`'s runtime
//! motion recorder. Features are derived only from recorded fields; the crate
//! never edits `robot.toml`, firmware or a recording. The output is a human
//! report, a machine-readable candidate set and an evidence-bearing findings
//! set (see [`candidates`] and [`findings`]). [`catalog`] is the registry of
//! robot-facing entities and their diagnostic contracts.

#![forbid(unsafe_code)]

pub mod batch;
mod candidates;
pub mod catalog;
mod features;
pub mod findings;
mod record;
mod report;

pub use batch::{
    analyze_directory, analyze_file, analyze_file_with_findings, analyze_path, diff, render_batch,
    render_diff, BatchFailure, BatchRun, BatchSummary, DiffReport, FileAnalysis, RuleDelta,
    SeverityDelta, BATCH_SCHEMA_VERSION,
};
pub use candidates::{
    candidate_set, CandidateEvidence, CandidateSet, ProfileCandidate, CANDIDATE_SCHEMA_VERSION,
};
pub use features::{
    analyze, AuthorityFeatures, EventFeatures, FrameTiming, HoldFeatures, LidarFeatures,
    PitchFeatures, PowerFeatures, ProfileFeatures, ProfileTransition, RunFeatures, SensorFeatures,
    SlipFeatures, SpeedFeatures, Stats, TofFeatures,
};
pub use findings::{
    analyze_findings, Evidence, Finding, FindingSet, FindingSeverity, FINDING_SCHEMA_VERSION,
};
pub use record::{
    read_recording, Event, Frame, Gains, Geometry, LidarRef, Meta, MotionFrame, MotionRun,
    RecordError, FORMAT_VERSION,
};
pub use report::render_report;
