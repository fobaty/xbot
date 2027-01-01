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
use crate::localize::{LocalizeError, MapLocalizer, RelocalizeConfig};
use crate::occupancy::OccupancyMap;
use crate::plan::{plan_path, Path, PlanConfig, PlanError};
use crate::scan_match::{MatchConfig, MatchError, MatchResult};
use crate::supervise::{GuardOutput, GuardState, SuperviseConfig, SuperviseError, Supervisor};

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
    /// Wait this long between full-map relocalization attempts. A sweep over
    /// every position and heading is expensive; it is a recovery path for a
    /// missing or wrong odometry anchor, not a per-tick fallback.
    pub relocalize_period_ms: u64,
    /// Consecutive agreeing global sweeps required before an anchorless map
    /// learns an anchor. One sweep can land on a symmetric alias; repeated
    /// agreement across scans is the cheapest guard against adopting it.
    pub relocalize_confirmations: u32,
    /// Largest difference between two relocalization anchors still counted
    /// as agreeing, in metres.
    pub relocalize_confirm_distance_m: f64,
    /// Largest heading difference between two relocalization anchors still
    /// counted as agreeing.
    pub relocalize_confirm_turn_rad: f64,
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
            relocalize_period_ms: 1_000,
            relocalize_confirmations: 3,
            relocalize_confirm_distance_m: 0.20,
            relocalize_confirm_turn_rad: 10.0_f64.to_radians(),
        }
    }
}

impl NavConfig {
    fn validate(&self) -> Result<(), NavError> {
        if !(self.replan_distance_m.is_finite() && self.replan_distance_m > 0.0)
            || self.replan_period_ms == 0
            || self.relocalize_period_ms == 0
            || self.relocalize_confirmations == 0
            || !(self.relocalize_confirm_distance_m.is_finite()
                && self.relocalize_confirm_distance_m > 0.0)
            || !(self.relocalize_confirm_turn_rad.is_finite()
                && self.relocalize_confirm_turn_rad > 0.0)
        {
            return Err(NavError::Config);
        }
        Ok(())
    }
}

/// Where the odometry-to-map anchor came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnchorSource {
    /// The map carried no anchor and no trusted match has supplied one.
    None,
    /// The anchor stored in a session-tagged map file.
    Stored,
    /// Set by the operator from a map pose and the live odometry pose.
    Manual,
    /// Derived from an accepted global relocalization.
    Relocalized,
}

impl AnchorSource {
    pub fn as_str(&self) -> &'static str {
        match self {
            AnchorSource::None => "none",
            AnchorSource::Stored => "stored",
            AnchorSource::Manual => "manual",
            AnchorSource::Relocalized => "relocalized",
        }
    }
}

impl core::fmt::Display for AnchorSource {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(self.as_str())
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
    /// A manual pose or the odometry it is bound to is not finite.
    Pose,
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
            NavError::Goal => "goal must be finite and non-empty",
            NavError::Pose => "pose must be finite",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for NavError {}

/// A global relocalization sweep captured from one revolution.
///
/// The map's distance field is shared, so building a job is cheap. Running the
/// sweep is CPU-heavy and must happen on a worker thread, never on the async
/// worker that also services the serial link.
#[derive(Clone, Debug)]
pub struct RelocalizeJob {
    localizer: MapLocalizer,
    config: RelocalizeConfig,
    points: Vec<Point>,
    stamp_ms: u64,
    odometry: Pose,
}

/// Result of one off-thread global relocalization sweep.
#[derive(Clone, Debug)]
pub struct RelocalizeOutcome {
    /// Scan stamp the sweep was started for.
    pub stamp_ms: u64,
    /// Service odometry captured with the scan.
    pub odometry: Pose,
    pub result: Result<MatchResult, MatchError>,
}

impl RelocalizeJob {
    pub fn stamp_ms(&self) -> u64 {
        self.stamp_ms
    }

    /// Runs the deterministic global sweep and returns its match for `odometry`.
    pub fn run(self) -> RelocalizeOutcome {
        let result = self.localizer.relocalize(&self.points, &self.config);
        RelocalizeOutcome {
            stamp_ms: self.stamp_ms,
            odometry: self.odometry,
            result,
        }
    }
}

/// Result of placing one revolution, including any relocalization job the
/// caller must run off the async worker.
#[derive(Clone, Debug)]
pub struct OdometryObservation {
    pub matched: Option<MatchResult>,
    pub relocalize: Option<RelocalizeJob>,
}

/// Localisation, planning and execution bound to one saved map.
#[derive(Clone, Debug, PartialEq)]
pub struct Navigator {
    map: OccupancyMap,
    localizer: MapLocalizer,
    supervisor: Supervisor,
    config: NavConfig,
    /// Operator waypoints in map metres; the active goal is
    /// `route[waypoint_index]`.
    route: Vec<Point>,
    waypoint_index: usize,
    path: Option<Path>,
    plan_error: Option<PlanError>,
    /// Pose the current path was planned from, for the replanning distance.
    planned_from: Option<Pose>,
    /// Time of the last planning attempt, successful or not.
    attempted_at: Option<u64>,
    matched: Option<MatchResult>,
    scan_stamp: Option<u64>,
    /// Service odometry pose at map origin. `None` means the map has no
    /// odometry link until a trusted match supplies one.
    anchor: Option<Pose>,
    anchor_source: AnchorSource,
    last_prior: Option<Pose>,
    last_error: Option<MatchError>,
    last_relocalized: bool,
    relocalize_attempted_at: Option<u64>,
    relocalize_attempts: u64,
    /// Stamp of the single relocalization sweep currently running off-thread.
    relocalize_inflight: Option<u64>,
    relocalize_pending_anchor: Option<Pose>,
    relocalize_streak: u32,
}

impl Navigator {
    /// Prepares the saved map for matching and builds the follower.
    ///
    /// A stored anchor is trusted unconditionally. Callers that know the
    /// current odometry session should use [`Navigator::new_for_session`] so a
    /// map saved by an earlier service run cannot inject a stale prior.
    pub fn new(map: OccupancyMap, wheelbase_m: f64, config: NavConfig) -> Result<Self, NavError> {
        Self::build(map, wheelbase_m, config, None)
    }

    /// Prepares a saved map whose stored anchor belongs to `session`.
    ///
    /// The mission service resets odometry on restart, so only an anchor
    /// tagged with the live session may become the odometry frame. A legacy
    /// anchor without a tag is treated as stale and recovered by confirmed
    /// global relocalization instead of silently steering from the wrong pose.
    pub fn new_for_session(
        map: OccupancyMap,
        wheelbase_m: f64,
        config: NavConfig,
        session: u64,
    ) -> Result<Self, NavError> {
        Self::build(map, wheelbase_m, config, Some(session))
    }

    fn build(
        map: OccupancyMap,
        wheelbase_m: f64,
        config: NavConfig,
        session: Option<u64>,
    ) -> Result<Self, NavError> {
        config.validate()?;
        let localizer = MapLocalizer::new(&map)?;
        let follower = Follower::new(wheelbase_m, config.follow)?;
        let supervisor = Supervisor::new(follower, config.supervise)?;
        let stored_anchor = map.anchor();
        let anchor = match (stored_anchor, session) {
            (Some(anchor), Some(session)) if map.anchor_session() == Some(session) => Some(anchor),
            (Some(anchor), None) => Some(anchor),
            _ => None,
        };
        let anchor_source = if anchor.is_some() {
            AnchorSource::Stored
        } else {
            AnchorSource::None
        };
        Ok(Self {
            map,
            localizer,
            supervisor,
            config,
            route: Vec::new(),
            waypoint_index: 0,
            path: None,
            plan_error: None,
            planned_from: None,
            attempted_at: None,
            matched: None,
            scan_stamp: None,
            anchor,
            anchor_source,
            last_prior: None,
            last_error: None,
            last_relocalized: false,
            relocalize_attempted_at: None,
            relocalize_attempts: 0,
            relocalize_inflight: None,
            relocalize_pending_anchor: None,
            relocalize_streak: 0,
        })
    }

    pub fn config(&self) -> NavConfig {
        self.config
    }

    pub fn map(&self) -> &OccupancyMap {
        &self.map
    }

    /// Active waypoint, which is the goal the planner and follower serve now.
    pub fn goal(&self) -> Option<Point> {
        self.route.get(self.waypoint_index).copied()
    }

    /// Full operator route, including waypoints already reached.
    pub fn route(&self) -> &[Point] {
        &self.route
    }

    /// Index of the active waypoint in [`Navigator::route`].
    pub fn waypoint_index(&self) -> usize {
        self.waypoint_index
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

    /// Full evidence behind the last localisation attempt.
    pub fn match_result(&self) -> Option<&MatchResult> {
        self.matched.as_ref()
    }

    /// Why the last localisation produced no pose.
    pub fn match_error(&self) -> Option<MatchError> {
        self.last_error
    }

    /// Map-frame prior after applying the odometry anchor.
    pub fn prior_pose(&self) -> Option<Pose> {
        self.last_prior
    }

    /// Effective service odometry pose at map origin, when known.
    pub fn anchor(&self) -> Option<Pose> {
        self.anchor
    }

    pub fn anchor_source(&self) -> AnchorSource {
        self.anchor_source
    }

    /// True when the current match came from a global relocalization.
    pub fn relocalized(&self) -> bool {
        self.last_relocalized
    }

    /// Number of global relocalization sweeps attempted.
    pub fn relocalize_attempts(&self) -> u64 {
        self.relocalize_attempts
    }

    /// Expresses a service odometry pose in the map frame.
    ///
    /// With a stored map anchor this is the exact relative motion since
    /// mapping started. Without one the odometry is passed through, which is the old
    /// behaviour and only correct when the map origin was odometry zero.
    pub fn odometry_prior(&self, odometry: Pose) -> Pose {
        match self.anchor {
            Some(anchor) if anchor.is_finite() && odometry.is_finite() => {
                anchor.relative_to(odometry)
            }
            _ => odometry,
        }
    }

    /// Accepts a goal and drops the current path so the next tick replans.
    ///
    /// The goal is only checked for finiteness here; whether the map can reach
    /// it is the planner's answer and lands in [`Navigator::plan_error`].
    pub fn set_goal(&mut self, goal: Point) -> Result<(), NavError> {
        self.set_route(&[goal])
    }

    /// Accepts an ordered route of waypoints and drops the current path.
    ///
    /// Each waypoint is checked for finiteness here; reachability stays the
    /// planner's answer and is reported through [`Navigator::plan_error`].
    /// Posting the same route while it is still on its first leg keeps the
    /// current path, so a heartbeat-like re-post does not waste a replan.
    pub fn set_route(&mut self, waypoints: &[Point]) -> Result<(), NavError> {
        if waypoints.is_empty() || waypoints.iter().any(|point| !point.is_finite()) {
            return Err(NavError::Goal);
        }
        if self.route == waypoints && self.waypoint_index == 0 {
            return Ok(());
        }
        self.route = waypoints.to_vec();
        self.waypoint_index = 0;
        self.path = None;
        self.plan_error = None;
        self.planned_from = None;
        self.attempted_at = None;
        Ok(())
    }

    /// Stops navigating. The supervisor then has no path and holds.
    pub fn clear_goal(&mut self) {
        self.route.clear();
        self.waypoint_index = 0;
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
        let result = self
            .localizer
            .localize(points, prior, &self.config.match_config);
        self.scan_stamp = Some(stamp_ms);
        self.last_prior = Some(prior);
        self.last_relocalized = false;
        self.remember(result)
    }

    /// Binds the map frame to the live odometry frame from an operator-supplied
    /// map pose.
    ///
    /// This is the deterministic recovery path when a saved map has no anchor
    /// or global relocalization cannot find a trustworthy match. The next scan
    /// is matched from the supplied pose, and the anchor keeps source `manual`.
    pub fn set_manual_pose(&mut self, odometry: Pose, map_pose: Pose) -> Result<(), NavError> {
        if !odometry.is_finite() || !map_pose.is_finite() {
            return Err(NavError::Pose);
        }
        self.anchor = Some(odometry.compose(map_pose.inverse()));
        self.anchor_source = AnchorSource::Manual;
        self.clear_relocalize_pending();
        self.relocalize_inflight = None;
        self.last_relocalized = false;
        self.last_error = None;
        self.matched = None;
        self.scan_stamp = None;
        self.last_prior = Some(map_pose);
        self.clear_goal();
        Ok(())
    }

    /// Places one revolution using raw service odometry.
    ///
    /// The result is expressed in the map frame: a stored, manual or
    /// relocalized anchor converts the odometry pose into the map frame first.
    /// On an anchorless map the odometry prior is unverified, so no local match
    /// is trusted until global relocalization confirms an anchor: a local match
    /// from the startup zero pose could otherwise lock onto a plausible wall and
    /// teach a wrong anchor that then disables global recovery forever. A
    /// global relocalization job is returned for the caller to run off the async
    /// worker; [`Navigator::apply_relocalize`] consumes its result once it
    /// finishes. An existing anchor is authoritative: no global sweep is ever
    /// started, because the sweep result could not replace the verified
    /// odometry frame. Only an anchorless map may learn an anchor from
    /// relocalization, and only after several agreeing sweeps.
    pub fn observe_odometry(
        &mut self,
        stamp_ms: u64,
        points: &[Point],
        odometry: Pose,
    ) -> OdometryObservation {
        let prior = self.odometry_prior(odometry);
        self.scan_stamp = Some(stamp_ms);
        self.last_prior = Some(prior);
        self.last_relocalized = false;
        if self.anchor.is_none() {
            self.matched = None;
            self.last_error = Some(MatchError::Unanchored);
            let relocalize = self.schedule_relocalize(stamp_ms, points, odometry);
            return OdometryObservation {
                matched: None,
                relocalize,
            };
        }

        let result = self
            .localizer
            .localize(points, prior, &self.config.match_config);
        let local_trusted = result
            .as_ref()
            .is_ok_and(|matched| self.supervisor.trusts(matched));
        if local_trusted {
            // A trusted local match is the reference correcting the odometry
            // frame. Tracking the implied anchor feeds that correction into
            // the next prior instead of letting wheel/gyro drift accumulate
            // until the local basin is lost. The provenance of the initial lock
            // stays, because only the odometry relation is refreshed here.
            if let Ok(matched) = &result {
                let source = self.anchor_source;
                self.learn_anchor(odometry, matched.pose, source);
            }
            return OdometryObservation {
                matched: self.remember(result),
                relocalize: None,
            };
        }

        OdometryObservation {
            matched: self.remember(result),
            relocalize: None,
        }
    }

    fn schedule_relocalize(
        &mut self,
        stamp_ms: u64,
        points: &[Point],
        odometry: Pose,
    ) -> Option<RelocalizeJob> {
        let due = self
            .relocalize_attempted_at
            .is_none_or(|at| stamp_ms.saturating_sub(at) >= self.config.relocalize_period_ms);
        if !due || self.relocalize_inflight.is_some() {
            return None;
        }
        self.relocalize_attempted_at = Some(stamp_ms);
        self.relocalize_attempts += 1;
        self.relocalize_inflight = Some(stamp_ms);
        // The global sweep keeps its strict RMS gate even when the local
        // tracking gate is relaxed for a real map: searching every position
        // and heading on a noisy map finds plausible wrong aliases that a
        // prior-constrained local match never sees.
        Some(RelocalizeJob {
            localizer: self.localizer.clone(),
            config: RelocalizeConfig {
                match_config: self.config.match_config,
                min_inliers: self.supervisor.config().min_inliers,
                ..RelocalizeConfig::default()
            },
            points: points.to_vec(),
            stamp_ms,
            odometry,
        })
    }

    /// Applies the result of a global relocalization sweep started by
    /// [`Navigator::observe_odometry`].
    ///
    /// A result from an older scan, a replaced map or a navigator that has
    /// since been given a manual anchor is discarded. Otherwise an agreeing
    /// streak of sweeps learns the anchor on an anchorless map; a conflicting
    /// sweep on a map that still has an anchor is ignored.
    pub fn apply_relocalize(&mut self, outcome: RelocalizeOutcome) -> Option<MatchResult> {
        if self.relocalize_inflight != Some(outcome.stamp_ms) {
            return None;
        }
        self.relocalize_inflight = None;
        if self.anchor.is_some() {
            self.clear_relocalize_pending();
            return None;
        }
        match outcome.result {
            Ok(matched) => {
                let odometry = outcome.odometry;
                if odometry.is_finite() {
                    let candidate = odometry.compose(matched.pose.inverse());
                    let agrees = self.relocalize_pending_anchor.is_some_and(|pending| {
                        pending.distance_to(&candidate) <= self.config.relocalize_confirm_distance_m
                            && pending.turn_to(&candidate).abs()
                                <= self.config.relocalize_confirm_turn_rad
                    });
                    if agrees {
                        self.relocalize_streak = self.relocalize_streak.saturating_add(1);
                    } else {
                        self.relocalize_pending_anchor = Some(candidate);
                        self.relocalize_streak = 1;
                    }
                    if self.relocalize_streak >= self.config.relocalize_confirmations {
                        self.learn_anchor(odometry, matched.pose, AnchorSource::Relocalized);
                        self.clear_relocalize_pending();
                        self.last_relocalized = true;
                        self.last_error = None;
                        self.matched = Some(matched);
                        return Some(matched);
                    }
                } else {
                    self.clear_relocalize_pending();
                }
            }
            Err(_) => self.clear_relocalize_pending(),
        }
        None
    }

    fn clear_relocalize_pending(&mut self) {
        self.relocalize_pending_anchor = None;
        self.relocalize_streak = 0;
    }

    fn learn_anchor(&mut self, odometry: Pose, map_pose: Pose, source: AnchorSource) {
        if !odometry.is_finite() || !map_pose.is_finite() {
            return;
        }
        self.anchor = Some(odometry.compose(map_pose.inverse()));
        self.anchor_source = source;
    }

    fn remember(&mut self, result: Result<MatchResult, MatchError>) -> Option<MatchResult> {
        match result {
            Ok(matched) => {
                self.last_error = None;
                self.matched = Some(matched);
                Some(matched)
            }
            Err(error) => {
                self.last_error = Some(error);
                self.matched = None;
                None
            }
        }
    }

    /// Wheel speeds for this tick, already gated.
    ///
    /// Replanning happens only when the current path is missing, belongs to a
    /// different goal, or was planned from a pose the robot has left by more
    /// than `replan_distance_m`. A refused goal is retried no more often than
    /// `replan_period_ms`.
    pub fn step(&mut self, now_ms: u64) -> GuardOutput {
        if let Some(goal) = self.goal() {
            self.replan(now_ms, goal);
        }
        let output = self.supervisor.step(
            now_ms,
            self.scan_stamp,
            self.matched.as_ref(),
            self.path.as_ref(),
        );
        // Arrival at one leg advances the router for the next tick. The
        // arrival tick itself stays zero motion, so the next leg is planned
        // from the freshly matched pose rather than carried over.
        if output.state == GuardState::Arrived && self.waypoint_index + 1 < self.route.len() {
            self.waypoint_index += 1;
            self.path = None;
            self.plan_error = None;
            self.planned_from = None;
            self.attempted_at = None;
        }
        output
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

    /// A partial wall inside the room breaks the 180-degree symmetry of the
    /// plain rectangle so a global relocalization has one right answer.
    const WALL: (Point, Point) = (Point::new(1.0, -0.5), Point::new(1.0, 0.8));

    fn asymmetric_map() -> OccupancyMap {
        let spec = GridSpec::new(Point::new(-3.5, -2.5), RESOLUTION_M, 140, 100).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let pose = Pose {
            x_m: 0.4,
            y_m: -0.3,
            yaw_rad: 0.2,
        };
        let scan = room().scan_with_wall(pose, BEAMS, 0.01, 5, WALL);
        for _ in 0..3 {
            map.integrate(pose, &scan).expect("integrate");
        }
        map
    }

    fn asymmetric_scan(pose: Pose, seed: u64) -> Vec<Point> {
        room().scan_with_wall(pose, BEAMS, 0.01, seed, WALL)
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
    fn a_stored_anchor_from_an_earlier_service_session_is_not_trusted() {
        let anchor = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let mut saved = map();
        saved
            .set_anchor_with_session(anchor, Some(10))
            .expect("anchor");
        let current =
            Navigator::new_for_session(saved.clone(), WHEELBASE_M, NavConfig::default(), 20)
                .expect("navigator");
        assert_eq!(current.anchor(), None);
        assert_eq!(current.anchor_source(), AnchorSource::None);

        let trusted = Navigator::new_for_session(saved, WHEELBASE_M, NavConfig::default(), 10)
            .expect("navigator");
        assert_eq!(trusted.anchor(), Some(anchor));
        assert_eq!(trusted.anchor_source(), AnchorSource::Stored);
    }

    #[test]
    fn a_stored_map_anchor_converts_service_odometry_to_the_map_frame() {
        let anchor = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let mut saved = map();
        saved.set_anchor(anchor).expect("anchor");
        let mut navigator =
            Navigator::new(saved, WHEELBASE_M, NavConfig::default()).expect("navigator");
        assert_eq!(navigator.anchor_source(), AnchorSource::Stored);

        let robot = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let odometry = anchor.compose(robot);
        let prior = navigator.odometry_prior(odometry);
        assert!(prior.distance_to(&robot) < 1e-9, "{prior:?}");
        assert!(prior.turn_to(&robot).abs() < 1e-9, "{prior:?}");

        let points = room().scan(robot, BEAMS, 0.01, 3);
        let observation = navigator.observe_odometry(980, &points, odometry);
        assert!(observation.relocalize.is_none());
        let matched = observation.matched.expect("match");
        assert!(
            matched.pose.distance_to(&robot) < 0.02,
            "{:?}",
            matched.pose
        );
        assert!(!navigator.relocalized());
        assert_eq!(navigator.anchor_source(), AnchorSource::Stored);

        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");
        assert_eq!(navigator.step(1_000).state, crate::GuardState::Driving);
    }

    #[test]
    fn a_wrong_odometry_prior_recovers_after_confirming_relocalization() {
        let mut navigator =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        assert_eq!(navigator.anchor_source(), AnchorSource::None);
        let robot = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let bogus = Pose {
            x_m: 5.0,
            y_m: -3.0,
            yaw_rad: 2.0,
        };
        let points = asymmetric_scan(robot, 3);
        // One sweep is not enough to adopt an anchor from a map without one.
        for stamp in [980u64, 1_980] {
            let observation = navigator.observe_odometry(stamp, &points, bogus);
            let job = observation.relocalize.expect("relocalize job");
            assert!(navigator.apply_relocalize(job.run()).is_none());
        }
        assert!(!navigator.relocalized());
        assert_eq!(navigator.anchor_source(), AnchorSource::None);
        assert_eq!(navigator.relocalize_attempts(), 2);

        let observation = navigator.observe_odometry(2_980, &points, bogus);
        // Only one sweep may run at a time; a second scan before the first
        // finishes must not start another sweep.
        assert!(navigator
            .observe_odometry(2_990, &points, bogus)
            .relocalize
            .is_none());
        let job = observation.relocalize.expect("relocalize job");
        let matched = navigator
            .apply_relocalize(job.run())
            .expect("relocalized match");
        assert!(navigator.relocalized());
        assert_eq!(navigator.relocalize_attempts(), 3);
        assert_eq!(navigator.anchor_source(), AnchorSource::Relocalized);
        assert!(
            matched.pose.distance_to(&robot) < 0.02,
            "{:?}",
            matched.pose
        );

        let expected = bogus.compose(robot.inverse());
        let anchor = navigator.anchor().expect("anchor");
        assert!(
            anchor.distance_to(&expected) < 0.05,
            "{anchor:?} vs {expected:?}"
        );
        assert!(anchor.turn_to(&expected).abs() < 2.0_f64.to_radians());

        // The confirmed anchor keeps the next tick on the cheap local path.
        let odometry = anchor.compose(robot);
        let observation = navigator.observe_odometry(3_980, &points, odometry);
        assert!(observation.relocalize.is_none());
        let next = observation.matched.expect("local match");
        assert!(!navigator.relocalized());
        assert_eq!(navigator.relocalize_attempts(), 3);
        assert!(next.pose.distance_to(&robot) < 0.02, "{:?}", next.pose);
    }

    #[test]
    fn a_conflicting_relocalization_does_not_replace_a_stored_anchor() {
        let stored = Pose {
            x_m: 5.0,
            y_m: -3.0,
            yaw_rad: 2.0,
        };
        let mut saved = asymmetric_map();
        saved.set_anchor(stored).expect("anchor");
        let mut navigator = Navigator::new(saved, WHEELBASE_M, NavConfig::default()).expect("nav");
        assert_eq!(navigator.anchor_source(), AnchorSource::Stored);
        let robot = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let bogus = Pose {
            x_m: -4.0,
            y_m: 3.0,
            yaw_rad: -1.0,
        };
        let points = asymmetric_scan(robot, 3);
        for tick in 1..=3u64 {
            let observation = navigator.observe_odometry(tick * 1_000, &points, bogus);
            assert!(observation.matched.is_none());
            // A stored anchor makes a global sweep pointless work: none is
            // started and the attempt counter stays at zero.
            assert!(observation.relocalize.is_none());
            assert!(!navigator.relocalized());
            assert_eq!(navigator.anchor(), Some(stored));
            assert_eq!(navigator.anchor_source(), AnchorSource::Stored);
        }
        assert_eq!(navigator.relocalize_attempts(), 0);
    }

    #[test]
    fn an_anchorless_map_waits_for_global_relocalization_not_a_local_match() {
        let mut navigator =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        let robot = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = asymmetric_scan(robot, 3);
        navigator.set_goal(Point::new(2.0, 1.0)).expect("goal");

        // The odometry prior happens to equal the true map pose, so a local
        // match would be trusted by the old code. Without an anchor it must not
        // establish one, and the supervisor must not drive from it.
        for stamp in [980u64, 1_980] {
            let observation = navigator.observe_odometry(stamp, &points, robot);
            assert!(observation.matched.is_none());
            let job = observation.relocalize.expect("relocalize job");
            assert_eq!(navigator.anchor_source(), AnchorSource::None);
            assert_eq!(navigator.match_error(), Some(MatchError::Unanchored));
            assert_eq!(navigator.step(stamp + 50).state, crate::GuardState::NoPose);
            assert!(navigator.apply_relocalize(job.run()).is_none());
        }
        let observation = navigator.observe_odometry(2_980, &points, robot);
        assert!(observation.matched.is_none());
        let job = observation.relocalize.expect("relocalize job");
        let matched = navigator
            .apply_relocalize(job.run())
            .expect("relocalized match");
        assert!(matched.pose.distance_to(&robot) < 0.02);
        assert_eq!(navigator.anchor_source(), AnchorSource::Relocalized);
    }

    #[test]
    fn a_manual_pose_binds_the_anchor_and_the_next_scan_tracks_it() {
        let mut navigator =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        let truth = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let odometry = Pose {
            x_m: 4.0,
            y_m: 2.0,
            yaw_rad: 2.5,
        };
        navigator
            .set_manual_pose(odometry, truth)
            .expect("manual pose");
        assert_eq!(navigator.anchor_source(), AnchorSource::Manual);
        let expected = odometry.compose(truth.inverse());
        let anchor = navigator.anchor().expect("anchor");
        assert!(anchor.distance_to(&expected) < 1e-9, "{anchor:?}");
        assert!(anchor.turn_to(&expected).abs() < 1e-9, "{anchor:?}");

        let points = asymmetric_scan(truth, 3);
        let observation = navigator.observe_odometry(980, &points, odometry);
        assert!(observation.relocalize.is_none());
        let matched = observation.matched.expect("local match");
        assert!(
            matched.pose.distance_to(&truth) < 0.02,
            "{:?}",
            matched.pose
        );
        assert_eq!(navigator.anchor_source(), AnchorSource::Manual);
        assert_eq!(navigator.match_error(), None);

        assert_eq!(
            navigator.set_manual_pose(
                odometry,
                Pose {
                    x_m: f64::NAN,
                    ..truth
                }
            ),
            Err(NavError::Pose)
        );
    }

    #[test]
    fn a_stale_relocalize_result_is_discarded() {
        let mut navigator =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        let robot = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let bogus = Pose {
            x_m: 5.0,
            y_m: -3.0,
            yaw_rad: 2.0,
        };
        let points = asymmetric_scan(robot, 3);
        let observation = navigator.observe_odometry(980, &points, bogus);
        let job = observation.relocalize.expect("relocalize job");
        // One job in flight: a second bad scan must not start another sweep.
        let observation = navigator.observe_odometry(1_980, &points, bogus);
        assert!(observation.relocalize.is_none());
        assert_eq!(navigator.relocalize_attempts(), 1);

        // An operator pose set before the sweep returns supersedes it; its
        // late result must not replace the manual anchor.
        navigator
            .set_manual_pose(robot, robot)
            .expect("manual pose");
        assert!(navigator.apply_relocalize(job.run()).is_none());
        assert_eq!(navigator.anchor_source(), AnchorSource::Manual);

        // A result started against another navigator/map is likewise ignored.
        let mut replacement =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        let observation = replacement.observe_odometry(980, &points, bogus);
        let job = observation.relocalize.expect("relocalize job");
        let mut other =
            Navigator::new(asymmetric_map(), WHEELBASE_M, NavConfig::default()).expect("nav");
        assert!(other.apply_relocalize(job.run()).is_none());
    }

    #[test]
    fn a_relaxed_local_rms_gate_does_not_relax_global_relocalization() {
        let mut navigator = Navigator::new(
            asymmetric_map(),
            WHEELBASE_M,
            NavConfig {
                supervise: SuperviseConfig {
                    match_rms_m: 0.15,
                    ..SuperviseConfig::default()
                },
                ..NavConfig::default()
            },
        )
        .expect("nav");
        let other = Room::new(Point::new(-0.3, -0.2), Point::new(0.3, 0.2)).expect("room");
        let scan = other.scan(Pose::ZERO, BEAMS, 0.01, 3);
        let bogus = Pose {
            x_m: 5.0,
            y_m: -3.0,
            yaw_rad: 2.0,
        };
        let observation = navigator.observe_odometry(980, &scan, bogus);
        assert!(observation.matched.is_none());
        let job = observation.relocalize.expect("relocalize job");
        assert!(navigator.apply_relocalize(job.run()).is_none());
        assert_eq!(navigator.relocalize_attempts(), 1);
        assert!(!navigator.relocalized());
        assert_eq!(navigator.anchor_source(), AnchorSource::None);
    }

    #[test]
    fn tracking_corrects_accumulated_odometry_drift_while_driving() {
        let anchor = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let mut saved = map();
        saved.set_anchor(anchor).expect("anchor");
        let mut navigator =
            Navigator::new(saved, WHEELBASE_M, NavConfig::default()).expect("navigator");
        assert_eq!(navigator.anchor_source(), AnchorSource::Stored);

        let mut truth = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let mut odometry = anchor.compose(truth);
        let true_step = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.18,
        };
        // The wheel scale is 20% long and the gyro over-reports every turn.
        // Without feeding the local match back into the anchor, the prior
        // would drift out of the matcher basin over the run.
        let drifted_step = Pose {
            x_m: 0.144,
            y_m: 0.0,
            yaw_rad: 0.20,
        };
        for tick in 0..18u64 {
            let prior = navigator.odometry_prior(odometry);
            assert!(
                prior.distance_to(&truth) < 0.05 && prior.turn_to(&truth).abs() < 0.05,
                "tick {tick}: prior {prior:?} drifted from truth {truth:?}"
            );
            let points = room().scan(truth, BEAMS, 0.01, 9);
            let observation = navigator.observe_odometry(tick * 100 + 100, &points, odometry);
            assert!(observation.relocalize.is_none());
            let matched = observation.matched.expect("tracked match");
            assert!(
                matched.pose.distance_to(&truth) < 0.03,
                "tick {tick}: matched {:?} vs truth {truth:?}",
                matched.pose
            );
            truth = truth.compose(true_step);
            odometry = odometry.compose(drifted_step);
        }
        let expected_anchor = odometry.compose(truth.inverse());
        let tracked = navigator.anchor().expect("anchor");
        assert!(
            tracked.distance_to(&expected_anchor) < 0.08,
            "{tracked:?} vs {expected_anchor:?}"
        );
        assert_eq!(navigator.anchor_source(), AnchorSource::Stored);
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

#[cfg(test)]
mod route_tests {
    use super::*;
    use crate::synthetic::Room;
    use crate::{GridSpec, MapConfig};

    const RESOLUTION_M: f64 = 0.05;
    const BEAMS: usize = 720;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room")
    }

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

    #[test]
    fn a_route_rejects_empty_and_non_finite_waypoints() {
        let mut navigator = Navigator::new(map(), 0.5, NavConfig::default()).expect("navigator");
        assert_eq!(navigator.set_route(&[]), Err(NavError::Goal));
        assert_eq!(
            navigator.set_route(&[Point::new(0.0, 0.0), Point::new(f64::NAN, 0.0)]),
            Err(NavError::Goal)
        );
        assert!(navigator.route().is_empty());
        assert!(navigator.goal().is_none());
    }

    #[test]
    fn arrival_on_one_waypoint_advances_to_the_next() {
        let mut navigator = Navigator::new(map(), 0.5, NavConfig::default()).expect("navigator");
        let first = Point::new(-1.5, -1.0);
        let second = Point::new(2.0, 1.0);
        navigator.set_route(&[first, second]).expect("route");
        assert_eq!(navigator.route(), &[first, second]);
        assert_eq!(navigator.waypoint_index(), 0);
        assert_eq!(navigator.goal(), Some(first));

        let pose = Pose {
            x_m: first.x_m,
            y_m: first.y_m,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 7);
        navigator.observe(980, &points, pose);
        assert_eq!(navigator.step(1_000).state, GuardState::Arrived);
        // The arrival tick advances the router and clears the old path.
        assert_eq!(navigator.waypoint_index(), 1);
        assert_eq!(navigator.goal(), Some(second));
        assert!(navigator.path().is_none());
        // The next tick plans the second leg and drives.
        assert_eq!(navigator.step(1_020).state, GuardState::Driving);

        // Reposting the same route restarts it from the first waypoint.
        navigator.set_route(&[first, second]).expect("repost");
        assert_eq!(navigator.waypoint_index(), 0);
        assert_eq!(navigator.goal(), Some(first));
    }

    #[test]
    fn reposting_the_same_single_goal_keeps_the_planned_path() {
        let mut navigator = Navigator::new(map(), 0.5, NavConfig::default()).expect("navigator");
        let goal = Point::new(2.0, 1.0);
        navigator.set_goal(goal).expect("goal");
        let pose = Pose {
            x_m: -1.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = room().scan(pose, BEAMS, 0.01, 3);
        navigator.observe(980, &points, pose);
        navigator.step(1_000);
        let planned = navigator.path().cloned();
        assert!(planned.is_some());
        navigator.set_goal(goal).expect("same goal");
        assert_eq!(navigator.path(), planned.as_ref());
    }
}
