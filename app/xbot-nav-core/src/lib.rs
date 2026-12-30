//! I/O-free navigation math.
//!
//! The crate holds the algorithms the navigation binary runs: odometry, scan
//! matching, mapping, localisation, planning, path following and the supervisor
//! that turns every refusal into zero motion. It opens no device, reads no file
//! and owns no clock, so every rule is host-tested with synthetic inputs and the
//! same code runs on the robot or on a command post. The occupancy map follows
//! the same rule: it encodes to bytes and the caller owns the file.
//!
//! Geometry comes from the caller (the `[geometry]` block in `robot.toml`);
//! nothing here parses a config file. The pose convention, the odometry model
//! and the bench calibration steps are documented in `docs/navigation.md`.

#![forbid(unsafe_code)]

mod field;
mod follow;
mod geometry;
mod grid;
mod handheld;
mod keyframe;
mod localize;
mod loop_closure;
mod map_tracker;
mod navigate;
mod occupancy;
mod odometry;
mod plan;
mod pose_graph;
mod scan;
mod scan_match;
mod supervise;

pub mod synthetic;

pub use field::{DistanceField, FieldError, FieldSample};
pub use follow::{FollowConfig, FollowError, FollowMode, FollowOutput, Follower};
pub use geometry::{Point, Pose};
pub use grid::{GridError, GridSpec, MAX_GRID_CELLS};
pub use handheld::HandheldTracker;
pub use keyframe::{Keyframe, KeyframeError, KeyframePolicy};
pub use localize::{LocalizeError, MapLocalizer, RelocalizeConfig};
pub use loop_closure::{
    AddedKeyframe, LoopClosure, LoopClosureConfig, LoopClosureEngine, LoopClosureError,
};
pub use map_tracker::{MapTracker, TrackOutcome};
pub use navigate::{
    AnchorSource, NavConfig, NavError, Navigator, OdometryObservation, RelocalizeJob,
    RelocalizeOutcome,
};
pub use occupancy::{
    CellHeight, CellState, HeightStats, IntegrateReport, MapConfig, MapCounts, MapError, MapPoint3,
    OccupancyMap, HEIGHT_LAYER_COUNT, HEIGHT_LAYER_METERS, VOXEL_MIN_HITS, VOXEL_RESOLUTION_M,
};
pub use odometry::{
    pose_between, yaw_rate_between, GeometryError, Odometry, OdometrySample, WheelGeometry,
};
pub use plan::{plan_path, Path, PlanConfig, PlanError};
pub use pose_graph::{
    EdgeWeight, OptimizationReport, OptimizeConfig, PoseGraph, PoseGraphEdge, PoseGraphError,
};
pub use scan::{
    attitude_at_before, points_from_ranges, points_from_ranges_deskewed, project_scan,
    project_scan_timed, scan_period_s, Attitude, AttitudePoint, ProjectedScan,
    FLOOR_HIT_CLEARANCE_M, NOMINAL_SCAN_PERIOD_S,
};
pub use scan_match::{match_scan, MatchConfig, MatchError, MatchResult};
pub use supervise::{GuardOutput, GuardState, SuperviseConfig, SuperviseError, Supervisor};
