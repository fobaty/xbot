//! The supervisor: one gate between navigation and the chassis.
//!
//! Every refusal, every missing input and every follower error passes through
//! this type, and each of them yields zero wheel speeds. The follower is only
//! allowed to propose motion from a fresh scan, a trusted localisation and a
//! planned path; anything else is a hold.
//!
//! The supervisor is not a second safety layer over the Pico. The Pico still
//! arbitrates every setpoint, the RC stick still wins and the mission lease
//! still expires there. This gate keeps the navigation side from proposing
//! motion it cannot justify: a stale scan, a match that did not converge or a
//! path that does not exist.
//!
//! The supervisor owns no clock and opens nothing. It is called at the control
//! rate with the mission uptime and the outputs of the rest of the pipeline.

use crate::follow::{FollowError, FollowMode, FollowOutput, Follower};
use crate::plan::Path;
use crate::scan_match::MatchResult;

/// Thresholds for trusting the navigation inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SuperviseConfig {
    /// A scan older than this is no scan. The mission service already uses the
    /// same window for the dashboard.
    pub scan_stale_ms: u64,
    /// Largest accepted RMS field distance of a match, in metres.
    pub match_rms_m: f64,
    /// Fewest accepted inlier points in a match.
    pub min_inliers: usize,
}

impl Default for SuperviseConfig {
    fn default() -> Self {
        Self {
            scan_stale_ms: 300,
            match_rms_m: 0.05,
            min_inliers: 60,
        }
    }
}

impl SuperviseConfig {
    fn validate(&self) -> Result<(), SuperviseError> {
        if self.scan_stale_ms == 0
            || !(self.match_rms_m.is_finite() && self.match_rms_m > 0.0)
            || self.min_inliers == 0
        {
            return Err(SuperviseError::Config);
        }
        Ok(())
    }
}

/// A supervisor that cannot be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SuperviseError {
    /// A threshold or the follower is unusable.
    Config,
}

impl core::fmt::Display for SuperviseError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            SuperviseError::Config => formatter.write_str("supervisor configuration is unusable"),
        }
    }
}

impl std::error::Error for SuperviseError {}

/// Why the supervisor is driving or holding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GuardState {
    /// The follower is proposing motion.
    Driving,
    /// The robot is inside the arrival radius.
    Arrived,
    /// No scan stamp was supplied.
    NoScan,
    /// The scan stamp is missing, in the future or older than the window.
    StaleScan,
    /// The scan was not localised.
    NoPose,
    /// The match did not converge or fell outside the RMS and inlier limits.
    WeakPose,
    /// The planner produced no path.
    NoPath,
    /// The follower refused the inputs.
    Follower(FollowError),
}

impl core::fmt::Display for GuardState {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            GuardState::Driving => "driving",
            GuardState::Arrived => "arrived",
            GuardState::NoScan => "no scan",
            GuardState::StaleScan => "stale scan",
            GuardState::NoPose => "no pose",
            GuardState::WeakPose => "weak pose",
            GuardState::NoPath => "no path",
            GuardState::Follower(_) => "follower refused",
        };
        formatter.write_str(text)
    }
}

/// Wheel speeds for one tick, already gated.
///
/// A hold and an arrival always carry zero speeds; there is no way to read a
/// refused tick as motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuardOutput {
    pub left_mps: f64,
    pub right_mps: f64,
    pub state: GuardState,
}

impl GuardOutput {
    fn hold(state: GuardState) -> Self {
        Self {
            left_mps: 0.0,
            right_mps: 0.0,
            state,
        }
    }
}

/// Gated path following.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Supervisor {
    follower: Follower,
    config: SuperviseConfig,
}

impl Supervisor {
    pub fn new(follower: Follower, config: SuperviseConfig) -> Result<Self, SuperviseError> {
        config.validate()?;
        Ok(Self { follower, config })
    }

    pub fn config(&self) -> SuperviseConfig {
        self.config
    }

    /// Wheel speeds for this tick.
    ///
    /// `scan_stamp_ms` and `matched` must describe the same scan; the caller
    /// localises and passes both. A scan stamp in the future is treated as
    /// stale, because it means two clocks disagree and the age cannot be
    /// trusted.
    pub fn step(
        &self,
        now_ms: u64,
        scan_stamp_ms: Option<u64>,
        matched: Option<&MatchResult>,
        path: Option<&Path>,
    ) -> GuardOutput {
        let Some(stamp) = scan_stamp_ms else {
            return GuardOutput::hold(GuardState::NoScan);
        };
        if stamp > now_ms || now_ms - stamp > self.config.scan_stale_ms {
            return GuardOutput::hold(GuardState::StaleScan);
        }

        let Some(matched) = matched else {
            return GuardOutput::hold(GuardState::NoPose);
        };
        if !self.trusted(matched) {
            return GuardOutput::hold(GuardState::WeakPose);
        }

        let Some(path) = path else {
            return GuardOutput::hold(GuardState::NoPath);
        };

        match self.follower.command(path, matched.pose) {
            Ok(FollowOutput {
                mode: FollowMode::Arrived,
                ..
            }) => GuardOutput::hold(GuardState::Arrived),
            Ok(output) => GuardOutput {
                left_mps: output.left_mps,
                right_mps: output.right_mps,
                state: GuardState::Driving,
            },
            Err(error) => GuardOutput::hold(GuardState::Follower(error)),
        }
    }

    /// Whether a match meets the RMS, inlier and convergence limits.
    pub fn trusts(&self, matched: &MatchResult) -> bool {
        self.trusted(matched)
    }

    fn trusted(&self, matched: &MatchResult) -> bool {
        matched.converged
            && matched.rms_m.is_finite()
            && matched.rms_m <= self.config.match_rms_m
            && matched.inliers >= self.config.min_inliers
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plan::plan_path;
    use crate::{
        plan::PlanConfig, CellState, FollowConfig, GridSpec, MapConfig, OccupancyMap, Point, Pose,
    };

    const RESOLUTION_M: f64 = 0.1;
    const WHEELBASE_M: f64 = 0.5;

    fn room() -> OccupancyMap {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, 60, 30).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        for x in 0..60 {
            map.set_cell_state(x, 0, CellState::Occupied);
            map.set_cell_state(x, 29, CellState::Occupied);
        }
        for y in 0..30 {
            map.set_cell_state(0, y, CellState::Occupied);
            map.set_cell_state(59, y, CellState::Occupied);
        }
        for y in 1..29 {
            for x in 1..59 {
                map.set_cell_state(x, y, CellState::Free);
            }
        }
        map
    }

    fn supervisor() -> Supervisor {
        Supervisor::new(
            Follower::new(WHEELBASE_M, FollowConfig::default()).expect("follower"),
            SuperviseConfig::default(),
        )
        .expect("supervisor")
    }

    fn match_result(pose: Pose, rms_m: f64, inliers: usize) -> MatchResult {
        MatchResult {
            pose,
            rms_m,
            inliers,
            used: 720,
            iterations: 4,
            converged: true,
        }
    }

    fn setup() -> (Supervisor, Path, MatchResult) {
        let pose = Pose {
            x_m: 0.5,
            y_m: 1.5,
            yaw_rad: 0.0,
        };
        let path =
            plan_path(&room(), pose, Point::new(5.5, 1.5), PlanConfig::default()).expect("plan");
        let matched = match_result(pose, 0.012, 600);
        (supervisor(), path, matched)
    }

    #[test]
    fn a_fresh_scan_a_good_match_and_a_path_drive() {
        let (supervisor, path, matched) = setup();

        let output = supervisor.step(1_000, Some(980), Some(&matched), Some(&path));

        assert_eq!(output.state, GuardState::Driving);
        assert!(output.left_mps > 0.0 && output.right_mps > 0.0);
    }

    #[test]
    fn an_absent_or_stale_scan_holds() {
        let (supervisor, path, matched) = setup();

        let output = supervisor.step(1_000, None, Some(&matched), Some(&path));
        assert_eq!(output.state, GuardState::NoScan);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));

        let output = supervisor.step(1_000, Some(699), Some(&matched), Some(&path));
        assert_eq!(output.state, GuardState::StaleScan);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));

        // A stamp from the future means the clocks disagree.
        let output = supervisor.step(1_000, Some(1_001), Some(&matched), Some(&path));
        assert_eq!(output.state, GuardState::StaleScan);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn a_missing_or_weak_match_holds() {
        let (supervisor, path, matched) = setup();

        let output = supervisor.step(1_000, Some(980), None, Some(&path));
        assert_eq!(output.state, GuardState::NoPose);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));

        let mut weak = matched;
        weak.rms_m = 0.2;
        let output = supervisor.step(1_000, Some(980), Some(&weak), Some(&path));
        assert_eq!(output.state, GuardState::WeakPose);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));

        let mut weak = matched;
        weak.inliers = 3;
        let output = supervisor.step(1_000, Some(980), Some(&weak), Some(&path));
        assert_eq!(output.state, GuardState::WeakPose);

        let mut weak = matched;
        weak.converged = false;
        let output = supervisor.step(1_000, Some(980), Some(&weak), Some(&path));
        assert_eq!(output.state, GuardState::WeakPose);

        let mut weak = matched;
        weak.rms_m = f64::NAN;
        let output = supervisor.step(1_000, Some(980), Some(&weak), Some(&path));
        assert_eq!(output.state, GuardState::WeakPose);
    }

    #[test]
    fn a_missing_path_holds() {
        let (supervisor, _path, matched) = setup();

        let output = supervisor.step(1_000, Some(980), Some(&matched), None);
        assert_eq!(output.state, GuardState::NoPath);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn arrival_is_a_hold_with_zero_speeds() {
        let (supervisor, _, _) = setup();
        let pose = Pose {
            x_m: 1.5,
            y_m: 1.5,
            yaw_rad: 0.0,
        };
        let slow =
            plan_path(&room(), pose, Point::new(1.54, 1.5), PlanConfig::default()).expect("plan");
        let matched = match_result(pose, 0.012, 600);

        let output = supervisor.step(1_000, Some(980), Some(&matched), Some(&slow));

        assert_eq!(output.state, GuardState::Arrived);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn unusable_configs_are_refused() {
        let follower = Follower::new(WHEELBASE_M, FollowConfig::default()).expect("follower");
        assert_eq!(
            Supervisor::new(
                follower,
                SuperviseConfig {
                    scan_stale_ms: 0,
                    ..SuperviseConfig::default()
                }
            ),
            Err(SuperviseError::Config)
        );
        assert_eq!(
            Supervisor::new(
                follower,
                SuperviseConfig {
                    match_rms_m: f64::INFINITY,
                    ..SuperviseConfig::default()
                }
            ),
            Err(SuperviseError::Config)
        );
        assert_eq!(
            Supervisor::new(
                follower,
                SuperviseConfig {
                    min_inliers: 0,
                    ..SuperviseConfig::default()
                }
            ),
            Err(SuperviseError::Config)
        );
    }
}
