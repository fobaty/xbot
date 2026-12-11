//! The navigation loop: localise, plan, follow, gate.
//!
//! [`Navigator`] is the one type the navigation binary pumps. It owns a saved
//! map, a localiser, a planner configuration, a goal and the follower and the
//! supervisor that already exist. One call takes a scan and a pose prior, the
//! next returns wheel speeds that are already safe; nothing in between can
//! produce motion without a fresh scan, a trusted match and a path.
//!
//! The navigator is fed, never reading: the caller converts the LiDAR
//! revolution into robot-frame points and the odometry into a prior pose. That
//! keeps the same loop usable inside the mission service and on a command post,
//! and it keeps the port wiring out of the algorithms.
//!
//! The map is the saved reference, not a live map. Mapping is its own pass:
//! integrate revolutions while driving slowly, save the file, then navigate
//! against it. Without loop closure a live map drifts, and a navigator that
//! plans on a drifting map would not know which of the two is wrong.

use crate::follow::{FollowError, Follower};
use crate::geometry::{Point, Pose};
use crate::localize::{LocalizeError, MapLocalizer};
use crate::occupancy::OccupancyMap;
use crate::plan::{plan_path, Path, PlanConfig, PlanError};
use crate::scan_match::{MatchConfig, MatchResult};
use crate::supervise::{GuardOutput, SuperviseConfig, SuperviseError, Supervisor};

/// Tuning for the whole loop.
///
/// The follower, planner and supervisor keep their own defaults; this only adds
/// the replanning policy and the matcher settings the navigator owns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavConfig {
    /// Matcher settings used for every localisation.
    pub match_config: MatchConfig,
    /// Planner safety rules.
    pub plan: PlanConfig,
    /// Pure-pursuit tuning.
    pub follow: crate::follow::FollowConfig,
    /// Input-trust thresholds.
    pub supervise: SuperviseConfig,
    /// Replan once the pose has moved this far from where the current path was
    /// planned. A short path is cheap, but replanning every tick would waste
    /// the Zero 2 W's headroom for no gain.
    pub replan_distance_m: f64,
    /// Wait this long before retrying a goal that the planner refused. The map
    /// does not change while navigating, so a refusal is retried only often
    /// enough to notice the robot reaching a different cell.
    pub replan_period_ms: u64,
}

impl Default for NavConfig {
    fn default() -> Self {
        Self {
            match_config: MatchConfig::default(),
            plan: PlanConfig::default(),
            follow: crate::follow::FollowConfig::default(),
            supervise: SuperviseConfig::default(),
            replan_distance_m: 0.5,
            replan_period_ms: 500,
        }
    }
}

impl NavConfig {
    fn validate(&self) -> Result<(), NavError> {
        if !(self.replan_distance_m.is_finite() && self.replan_distance_m > 0.0)
            || self.replan_period_ms == 0
        {
            return Err(NavError::Config);
        }
        Ok(())
    }
}

/// A navigator that cannot be built, or a goal that cannot be accepted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavError {
    /// The map has no occupied cell, so it cannot place a scan.
    Map,
    /// A follower, supervisor or navigator value is unusable.
    Config,
    /// The goal is not finite.
    Goal,
}

impl From<LocalizeError> for NavError {
    fn from(_: LocalizeError) -> Self {
        NavError::Map
    }
}

impl From<FollowError> for NavError {
    fn from(_: FollowError) -> Self {
        NavError::Config
    }
}

impl From<SuperviseError> for NavError {
    fn from(_: SuperviseError) -> Self {
        NavError::Config
    }
}

impl core::fmt::Display for NavError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            NavError::Map => "map has no occupied cells",
            NavError::Config => "navigator configuration is unusable",
            NavError::Goal => "goal must be finite",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for NavError {}

/// Localisation, planning and execution bound to one saved map.
#[derive(Clone, Debug, PartialEq)]
pub struct Navigator {
    map: OccupancyMap,
    localizer: MapLocalizer,
    supervisor: Supervisor,
    config: NavConfig,
    goal: Option<Point>,
    path: Option<Path>,
    plan_error: Option<PlanError>,
    /// Pose the current path was planned from, for the replanning distance.
    planned_from: Option<Pose>,
    /// Time of the last planning attempt, successful or not.
    attempted_at: Option<u64>,
    matched: Option<MatchResult>,
    scan_stamp: Option<u64>,
}

impl Navigator {
    /// Prepares the saved map for matching and builds the follower.
    pub fn new(map: OccupancyMap, wheelbase_m: f64, config: NavConfig) -> Result<Self, NavError> {
        config.validate()?;
        let localizer = MapLocalizer::new(&map)?;
        let follower = Follower::new(wheelbase_m, config.follow)?;
        let supervisor = Supervisor::new(follower, config.supervise)?;
        Ok(Self {
            map,
            localizer,
            supervisor,
            config,
            goal: None,
            path: None,
            plan_error: None,
            planned_from: None,
            attempted_at: None,
            matched: None,
            scan_stamp: None,
        })
    }

    pub fn config(&self) -> NavConfig {
        self.config
    }

    pub fn map(&self) -> &OccupancyMap {
        &self.map
    }

    pub fn goal(&self) -> Option<Point> {
        self.goal
    }

    pub fn path(&self) -> Option<&Path> {
        self.path.as_ref()
    }

    /// Why the current goal has no path. Cleared when a plan succeeds.
    pub fn plan_error(&self) -> Option<PlanError> {
        self.plan_error
    }

    /// Last matched pose, or `None` until a scan has been placed.
    pub fn pose(&self) -> Option<Pose> {
        self.matched.as_ref().map(|matched| matched.pose)
    }

    /// Accepts a goal and drops the current path so the next tick replans.
    ///
    /// The goal is only checked for finiteness here; whether the map can reach
    /// it is the planner's answer and lands in [`Navigator::plan_error`].
    pub fn set_goal(&mut self, goal: Point) -> Result<(), NavError> {
        if !goal.is_finite() {
            return Err(NavError::Goal);
        }
        if self.goal != Some(goal) {
            self.goal = Some(goal);
            self.path = None;
            self.plan_error = None;
            self.planned_from = None;
            self.attempted_at = None;
        }
        Ok(())
    }

    /// Stops navigating. The supervisor then has no path and holds.
    pub fn clear_goal(&mut self) {
        self.goal = None;
        self.path = None;
        self.plan_error = None;
        self.planned_from = None;
        self.attempted_at = None;
    }

    /// Places one revolution against the saved map from the odometry prior.
    ///
    /// A scan the matcher refuses clears the stored pose: the supervisor then
    /// holds with `NoPose` instead of driving from a stale match. The scan
    /// stamp is kept either way, so the reason for the hold is the match and
    /// not a missing scan.
    pub fn observe(&mut self, stamp_ms: u64, points: &[Point], prior: Pose) -> Option<MatchResult> {
        let matched = self
            .localizer
            .localize(points, prior, &self.config.match_config)
            .ok();
        self.scan_stamp = Some(stamp_ms);
        self.matched = matched;
        matched
    }

    /// Wheel speeds for this tick, already gated.
    ///
    /// Replanning happens only when the current path is missing, belongs to a
    /// different goal, or was planned from a pose the robot has left by more
    /// than `replan_distance_m`. A refused goal is retried no more often than
    /// `replan_period_ms`.
    pub fn step(&mut self, now_ms: u64) -> GuardOutput {
        if let Some(goal) = self.goal {
            self.replan(now_ms, goal);
        }
        self.supervisor.step(
            now_ms,
            self.scan_stamp,
            self.matched.as_ref(),
            self.path.as_ref(),
        )
    }

    fn replan(&mut self, now_ms: u64, goal: Point) {
        let Some(pose) = self.pose() else {
            return;
        };
        let due = match &self.path {
            Some(path) => {
                path.goal() != Some(goal)
                    || self
                        .planned_from
                        .is_none_or(|from| pose.distance_to(&from) > self.config.replan_distance_m)
            }
            None => self
                .attempted_at
                .is_none_or(|at| now_ms.saturating_sub(at) >= self.config.replan_period_ms),
        };
        if !due {
            return;
        }

        self.attempted_at = Some(now_ms);
        match plan_path(&self.map, pose, goal, self.config.plan) {
            Ok(path) => {
                self.path = Some(path);
                self.plan_error = None;
                self.planned_from = Some(pose);
            }
            Err(error) => {
                self.path = None;
                self.plan_error = Some(error);
                self.planned_from = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::Room;
    use crate::{CellState, GridSpec, MapConfig};

    const RESOLUTION_M: f64 = 0.05;
    const BEAMS: usize = 720;
    const WHEELBASE_M: f64 = 0.5;
    const STEP_S: f64 = 0.05;
    const STEP_MS: u64 = 50;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room")
    }

    /// A map built the way the robot builds it: three revolutions from one pose.
    fn map() -> OccupancyMap {
        let spec = GridSpec::new(Point::new(-3.5, -2.5), RESOLUTION_M, 140, 100).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let pose = Pose {
            x_m: 0.4,
            y_m: -0.3,
            yaw_rad: 0.2,
        };
        let scan = room().scan(pose, BEAMS, 0.01, 5);
        for _ in 0..3 {
            map.integrate(pose, &scan).expect("integrate");
        }
        map
    }

    fn navigator() -> Navigator {
        Navigator::new(map(), WHEELBASE_M, NavConfig::default()).expect("navigator")
    }

    /// One exact-arc step with the odometry model, at the control period.
    fn drive(pose: &mut Pose, left: f64, right: f64) {
        let distance = (left + right) / 2.0 * STEP_S;
        let turn = (right - left) / WHEELBASE_M * STEP_S;
        if turn.abs() < 1e-12 {
            pose.x_m += distance * pose.yaw_rad.cos();
            pose.y_m += distance * pose.yaw_rad.sin();
        } else {
            let radius = distance / turn;
            pose.x_m += radius * ((pose.yaw_rad + turn).sin() - pose.yaw_rad.sin());
            pose.y_m -= radius * ((pose.yaw_rad + turn).cos() - pose.yaw_rad.cos());
            pose.yaw_rad += turn;
        }
    }

    #[test]
    fn a_goal_in_the_room_is_planned_driven_and_reached() {
        let mut navigator = navigator();
        let goal = Point::new(2.2, 1.3);
        navigator.set_goal(goal).expect("goal");

        let mut robot = Pose {
            x_m: -1.6,
            y_m: -1.1,
            yaw_rad: 0.3,
        };
        // The prior drifts on purpose: the matcher must pull it back, or the
        // follower would steer at a pose the scan never confirmed.
        let drift = Pose {
            x_m: 0.04,
            y_m: -0.03,
            yaw_rad: 0.03,
        };
        let mut now_ms = 0;
        let mut state = None;
        for _ in 0..2400 {
            now_ms += STEP_MS;
            let points = room().scan(robot, BEAMS, 0.01, now_ms);
            let prior = Pose {
                x_m: robot.x_m + drift.x_m,
                y_m: robot.y_m + drift.y_m,
                yaw_rad: robot.yaw_rad + drift.yaw_rad,
            };
            navigator.observe(now_ms - 10, &points, prior);
            let output = navigator.step(now_ms);
            state = Some(output.state);
            if output.state == crate::GuardState::Arrived {
                break;
            }
            assert_eq!(
                navigator.map().state(Point::new(robot.x_m, robot.y_m)),
                Some(CellState::Free),
                "{robot:?}"
            );
            drive(&mut robot, output.left_mps, output.right_mps);
        }

        assert_eq!(state, Some(crate::GuardState::Arrived), "{robot:?}");
        assert!(
            robot.distance_to(&Pose {
                x_m: goal.x_m,
                y_m: goal.y_m,
                yaw_rad: 0.0,
            }) <= 0.08
        );
        assert!(navigator.path().is_some());
        assert_eq!(navigator.plan_error(), None);
    }

    #[test]
    fn the_navigator_holds_until_a_scan_is_placed() {
        let mut navigator = navigator();
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");

        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::NoScan);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));

        // A placed scan makes the same goal plannable and drives.
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        assert!(navigator.observe(980, &points, pose).is_some());
        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::Driving);
        assert_eq!(navigator.plan_error(), None);
    }

    #[test]
    fn a_stale_scan_holds_even_with_a_path() {
        let mut navigator = navigator();
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(100, &points, pose);

        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::StaleScan);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn an_unreachable_goal_holds_and_reports_the_reason() {
        let mut navigator = navigator();
        // Far outside the 140 x 100 grid at (-3.5, -2.5).
        navigator.set_goal(Point::new(40.0, 40.0)).expect("goal");
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(980, &points, pose);

        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::NoPath);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
        assert_eq!(navigator.plan_error(), Some(PlanError::GoalOutside));
        assert!(navigator.path().is_none());

        // Retrying is rate-limited, not free: a second tick at the same time
        // does not plan again, and after the period it does.
        let before = navigator.attempted_at;
        navigator.step(1_010);
        assert_eq!(navigator.attempted_at, before);
        navigator.step(1_000 + navigator.config.replan_period_ms);
        assert_eq!(
            navigator.attempted_at,
            Some(1_000 + navigator.config.replan_period_ms)
        );
    }

    #[test]
    fn clearing_the_goal_holds_with_no_path() {
        let mut navigator = navigator();
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(980, &points, pose);
        assert_eq!(navigator.step(1_000).state, crate::GuardState::Driving);

        navigator.clear_goal();
        let output = navigator.step(1_010);
        assert_eq!(output.state, crate::GuardState::NoPath);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
        assert!(navigator.goal().is_none());
    }

    #[test]
    fn a_refused_match_holds_without_a_pose() {
        let mut navigator = navigator();
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");

        assert!(navigator.observe(980, &[], Pose::ZERO).is_none());
        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::NoPose);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn the_goal_is_remembered_between_identical_requests() {
        let mut navigator = navigator();
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(980, &points, pose);
        navigator.step(1_000);
        let planned = navigator.path().cloned();

        // The same goal must not throw the path away.
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");
        navigator.step(1_010);
        assert_eq!(navigator.path(), planned.as_ref());
        assert_eq!(navigator.goal(), Some(Point::new(2.0, 1.0)));
    }

    #[test]
    fn unusable_inputs_are_refused() {
        assert_eq!(
            Navigator::new(
                map(),
                WHEELBASE_M,
                NavConfig {
                    replan_distance_m: 0.0,
                    ..NavConfig::default()
                },
            ),
            Err(NavError::Config)
        );

        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, 10, 10).expect("grid");
        let empty = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        assert_eq!(
            Navigator::new(empty, WHEELBASE_M, NavConfig::default()),
            Err(NavError::Map)
        );

        let mut navigator = navigator();
        assert_eq!(
            navigator.set_goal(Point::new(f64::NAN, 0.0)),
            Err(NavError::Goal)
        );
        assert!(navigator.goal().is_none());
    }

    #[test]
    fn the_follower_reports_arrival_on_the_last_tick() {
        // Guards the loop's own use of the follower: a navigator that arrives
        // must stop proposing motion on the same tick.
        let mut navigator = navigator();
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(980, &points, pose);
        navigator
            .set_goal(Point::new(pose.x_m, pose.y_m + 0.01))
            .expect("goal");
        let output = navigator.step(1_000);
        assert_eq!(output.state, crate::GuardState::Arrived);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }
}
