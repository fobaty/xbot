//! Scan-to-map pose tracking for wheel-and-gyro mapping.
//!
//! Wheel odometry is locally smooth but its heading and scale errors accumulate
//! over a drive: a real 176 s run ended about 0.8 m from the start frame it had
//! revisited, and drawing every scan at the raw odometry pose doubled the walls.
//! The growing occupancy map already contains the previously mapped walls, so
//! each revolution is aligned against a distance field built from its occupied
//! cells, starting from the odometry-predicted pose. A trusted match replaces
//! the prediction; a weak or out-of-gate match keeps the odometry pose so one
//! bad revolution cannot tear the map.
//!
//! Rasterising the whole grid and its exact transform is the dominant CPU cost
//! on the Zero 2 W, so the field is rebuilt every few scans rather than on every
//! revolution. Between rebuilds the stale field still carries the walls mapped
//! so far, which is what constrains the pose.

use crate::geometry::{Point, Pose};
use crate::localize::MapLocalizer;
use crate::occupancy::OccupancyMap;
use crate::scan_match::{MatchConfig, MatchError, MatchResult};

/// Scans accumulated before the first map match. Three hits are needed for a
/// cell to reach the occupied threshold, so a field built from fewer scans is
/// noisy or empty.
const WARMUP_SCANS: u64 = 5;

/// Scans between distance-field rebuilds. Five revolutions is half a second at
/// the nominal 10 Hz: long enough to cut field construction cost, short enough
/// that newly mapped walls enter the reference while the robot is still inside
/// the same room.
const REBUILD_SCANS: u64 = 5;

/// Largest mean residual accepted for a map match, in metres.
const MAX_RMS_M: f64 = 0.10;

/// Fewest inlier points for a trustworthy match.
const MIN_INLIERS: usize = 60;

/// Fraction of the revolution's usable points that must be inliers.
const MIN_INLIER_FRACTION: f64 = 1.0 / 3.0;

/// Largest correction from the odometry-predicted pose, in metres.
const MAX_CORRECTION_M: f64 = 0.25;

/// Largest heading correction from the odometry-predicted pose.
const MAX_CORRECTION_RAD: f64 = 10.0_f64.to_radians();

/// Tighter than the navigation defaults so a walking person or distant clutter
/// is rejected instead of being fitted as wall.
const MATCH_CONFIG: MatchConfig = MatchConfig {
    max_iterations: 30,
    max_step_m: 0.5,
    max_turn_rad: 0.5,
    huber_m: 0.04,
    max_residual_m: 0.12,
    min_inliers: MIN_INLIERS,
    translation_tolerance_m: 1e-3,
    rotation_tolerance_rad: 1e-4,
    damping: 1e-4,
};

/// Tracks the mapping pose by correcting wheel odometry against the map built
/// so far.
///
/// The caller feeds each revolution with its robot-frame points and the
/// odometry pose for the same instant, then integrates the scan into the map
/// at the returned pose. The first call seeds the pose from odometry; every
/// later call applies the odometry delta since the previous call to the
/// previously corrected pose, matching against the map before the new scan is
/// folded in.
#[derive(Clone, Debug)]
pub struct MapTracker {
    pose: Pose,
    last_odom: Option<Pose>,
    scans: u64,
    localizer: Option<MapLocalizer>,
    localizer_scans: u64,
    matched: u64,
    rejected: u64,
    last: Option<TrackOutcome>,
}

/// Diagnostics from the latest [`MapTracker::track`] call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackOutcome {
    /// A scan-to-map match was attempted against mapped walls.
    pub attempted: bool,
    /// The attempted match passed every trust gate and moved the pose.
    pub accepted: bool,
    /// Matcher residual at the candidate pose, when the matcher returned.
    pub rms_m: Option<f64>,
    /// Inlier points at the candidate pose.
    pub inliers: Option<usize>,
    /// Finite points handed to the matcher.
    pub used: Option<usize>,
    /// Applied correction from the odometry-predicted pose, in metres.
    pub correction_m: f64,
    /// Applied heading correction from the odometry prediction, in radians.
    pub correction_rad: f64,
    /// Why this call did not use a matched pose; `None` when accepted.
    pub reason: Option<&'static str>,
}

impl MapTracker {
    pub fn new() -> Self {
        Self {
            pose: Pose::ZERO,
            last_odom: None,
            scans: 0,
            localizer: None,
            localizer_scans: 0,
            matched: 0,
            rejected: 0,
            last: None,
        }
    }

    /// Current pose estimate in the map frame.
    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Matches accepted since creation.
    pub fn matched_scans(&self) -> u64 {
        self.matched
    }

    /// Matches attempted after warmup that were rejected and fell back to
    /// odometry.
    pub fn rejected_matches(&self) -> u64 {
        self.rejected
    }

    /// Diagnostics from the latest call, or `None` before the first scan.
    pub fn last_outcome(&self) -> Option<TrackOutcome> {
        self.last
    }

    /// Returns the pose to integrate this revolution at.
    ///
    /// `points` are robot-frame points at the scan stamp and `odom_pose` is
    /// the raw wheel+gyro pose for that stamp in the same map frame. A
    /// non-finite odometry pose cannot move the tracker, so the previous pose
    /// is held.
    pub fn track(&mut self, map: &OccupancyMap, points: &[Point], odom_pose: Pose) -> Pose {
        if !odom_pose.is_finite() {
            self.scans = self.scans.saturating_add(1);
            self.last = Some(TrackOutcome {
                attempted: false,
                accepted: false,
                rms_m: None,
                inliers: None,
                used: None,
                correction_m: 0.0,
                correction_rad: 0.0,
                reason: Some("odometry pose is not finite"),
            });
            return self.pose;
        }
        let prior = match self.last_odom {
            Some(last) => {
                let predicted = self.pose.compose(last.relative_to(odom_pose));
                if predicted.is_finite() {
                    predicted
                } else {
                    self.pose
                }
            }
            None => odom_pose,
        };

        let mut pose = prior;
        let mut outcome = TrackOutcome {
            attempted: false,
            accepted: false,
            rms_m: None,
            inliers: None,
            used: None,
            correction_m: 0.0,
            correction_rad: 0.0,
            reason: None,
        };
        if self.scans < WARMUP_SCANS {
            outcome.reason = Some("warming up");
        } else if points.is_empty() {
            outcome.reason = Some("scan has no finite points");
        } else {
            let refresh = self.localizer.is_none()
                || self.scans.saturating_sub(self.localizer_scans) >= REBUILD_SCANS;
            if refresh {
                self.localizer = MapLocalizer::new(map).ok();
                self.localizer_scans = self.scans;
            }
            if let Some(localizer) = self.localizer.as_ref() {
                outcome.attempted = true;
                match localizer.localize(points, prior, &MATCH_CONFIG) {
                    Ok(result) => {
                        outcome.rms_m = Some(result.rms_m);
                        outcome.inliers = Some(result.inliers);
                        outcome.used = Some(result.used);
                        if let Some(reason) = rejection_reason(&result, &prior) {
                            outcome.reason = Some(reason);
                            self.rejected += 1;
                        } else {
                            pose = result.pose;
                            outcome.accepted = true;
                            outcome.correction_m = pose.distance_to(&prior);
                            outcome.correction_rad = pose.turn_to(&prior);
                            self.matched += 1;
                        }
                    }
                    Err(error) => {
                        outcome.reason = Some(match error {
                            MatchError::Config => "invalid matcher configuration",
                            MatchError::Prior => "prior pose is not finite",
                            MatchError::Unanchored => "map localisation is unanchored",
                            MatchError::TooFewInliers { .. } => {
                                "too few usable points near mapped walls"
                            }
                            MatchError::Singular => "match normal equations are singular",
                        });
                        self.rejected += 1;
                    }
                }
            } else {
                outcome.reason = Some("no mapped walls yet");
            }
        }
        self.pose = pose;
        self.last_odom = Some(odom_pose);
        self.scans = self.scans.saturating_add(1);
        self.last = Some(outcome);
        pose
    }
}

impl Default for MapTracker {
    fn default() -> Self {
        Self::new()
    }
}

fn rejection_reason(result: &MatchResult, prior: &Pose) -> Option<&'static str> {
    if !result.converged {
        Some("match did not converge")
    } else if !result.pose.is_finite() {
        Some("match pose is not finite")
    } else if !result.rms_m.is_finite() {
        Some("match RMS is not finite")
    } else if result.rms_m > MAX_RMS_M {
        Some("match RMS is too high")
    } else if result.inliers < MIN_INLIERS {
        Some("too few match inliers")
    } else if result.used == 0 {
        Some("no usable scan points")
    } else if (result.inliers as f64) < result.used as f64 * MIN_INLIER_FRACTION {
        Some("match inlier fraction is too low")
    } else if result.pose.distance_to(prior) > MAX_CORRECTION_M {
        Some("correction exceeds the distance gate")
    } else if result.pose.turn_to(prior).abs() > MAX_CORRECTION_RAD {
        Some("correction exceeds the turn gate")
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::GridSpec;
    use crate::occupancy::MapConfig;
    use crate::synthetic::Room;

    const BINS: usize = 720;

    fn map() -> OccupancyMap {
        let spec = GridSpec::new(Point::new(-4.0, -3.0), 0.05, 160, 120).expect("spec");
        OccupancyMap::new(spec, MapConfig::default()).expect("map")
    }

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room")
    }

    /// Feeds warmup scans at the origin so the map has occupied walls.
    fn seed(tracker: &mut MapTracker, map: &mut OccupancyMap, scan: &[Point]) {
        for _ in 0..WARMUP_SCANS {
            let pose = tracker.track(map, scan, Pose::ZERO);
            assert_eq!(pose, Pose::ZERO);
            map.integrate(pose, scan).expect("integrate");
        }
    }

    #[test]
    fn warmup_keeps_odometry_and_a_mapped_room_pulls_the_pose_back() {
        let scan = room().scan(Pose::ZERO, BINS, 0.01, 1);
        let mut map = map();
        let mut tracker = MapTracker::new();
        seed(&mut tracker, &mut map, &scan);
        assert_eq!(tracker.matched_scans(), 0);
        assert_eq!(tracker.rejected_matches(), 0);
        let warmup = tracker.last_outcome().expect("warmup outcome");
        assert!(!warmup.attempted);
        assert!(!warmup.accepted);
        assert_eq!(warmup.reason, Some("warming up"));

        // The robot is still at the origin but odometry has drifted by almost
        // the full correction gate. The mapped walls must pull it back.
        let drifted = Pose {
            x_m: 0.18,
            y_m: -0.06,
            yaw_rad: 5.0_f64.to_radians(),
        };
        let pose = tracker.track(&map, &scan, drifted);
        assert!(pose.distance_to(&Pose::ZERO) < 0.04, "{pose:?}");
        assert!(
            pose.turn_to(&Pose::ZERO).abs() < 1.5_f64.to_radians(),
            "{pose:?}"
        );
        assert_eq!(tracker.matched_scans(), 1);
        assert_eq!(tracker.pose(), pose);
        let accepted = tracker.last_outcome().expect("accepted outcome");
        assert!(accepted.attempted);
        assert!(accepted.accepted);
        assert!(accepted.reason.is_none());
        assert!(accepted.rms_m.expect("rms") <= MAX_RMS_M);
        assert!(accepted.inliers.expect("inliers") >= MIN_INLIERS);
        assert!(accepted.used.expect("used") >= accepted.inliers.expect("inliers"));
        assert!((accepted.correction_m - drifted.distance_to(&Pose::ZERO)).abs() < 0.03);
        assert!(accepted.correction_rad.abs() > 0.05);
    }

    #[test]
    fn odometry_steps_accumulate_from_the_last_corrected_pose() {
        let room = room();
        let mut map = map();
        let mut tracker = MapTracker::new();
        let origin_scan = room.scan(Pose::ZERO, BINS, 0.01, 1);
        seed(&mut tracker, &mut map, &origin_scan);

        // Next revolution at x = 0.1 while odometry says x = 0.2: the tracker
        // must apply the odometry delta to the corrected pose, not to raw
        // odometry, then snap back to the mapped wall.
        let truth = Pose {
            x_m: 0.1,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let odom = Pose {
            x_m: 0.2,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let scan = room.scan(truth, BINS, 0.01, 2);
        let pose = tracker.track(&map, &scan, odom);
        assert!(pose.distance_to(&truth) < 0.04, "{pose:?}");
        map.integrate(pose, &scan).expect("integrate");
    }

    #[test]
    fn a_weak_observation_falls_back_to_odometry_instead_of_moving() {
        let scan = room().scan(Pose::ZERO, BINS, 0.01, 1);
        let mut map = map();
        let mut tracker = MapTracker::new();
        seed(&mut tracker, &mut map, &scan);

        // Returns from far outside the grid cannot constrain a pose.
        let outside: Vec<Point> = (0..200).map(|_| Point::new(50.0, 50.0)).collect();
        let prior = Pose {
            x_m: 0.12,
            y_m: 0.03,
            yaw_rad: 0.02,
        };
        let pose = tracker.track(&map, &outside, prior);
        assert_eq!(pose, prior);
        assert_eq!(tracker.matched_scans(), 0);
        assert_eq!(tracker.rejected_matches(), 1);
        let rejected = tracker.last_outcome().expect("rejected outcome");
        assert!(rejected.attempted);
        assert!(!rejected.accepted);
        assert_eq!(
            rejected.reason,
            Some("too few usable points near mapped walls")
        );
        assert_eq!(rejected.correction_m, 0.0);
        assert!(rejected.rms_m.is_none());
    }

    #[test]
    fn an_unmapped_grid_and_a_non_finite_prior_hold_the_previous_pose() {
        let scan = room().scan(Pose::ZERO, BINS, 0.01, 1);
        let map = map();
        let mut tracker = MapTracker::new();
        for _ in 0..WARMUP_SCANS + 2 {
            let pose = tracker.track(&map, &scan, Pose::ZERO);
            assert_eq!(pose, Pose::ZERO);
        }
        let start = tracker.pose();
        let held = tracker.track(&map, &scan, Pose::ZERO);
        assert_eq!(held, start);
        let empty = tracker.last_outcome().expect("empty map outcome");
        assert!(!empty.attempted);
        assert_eq!(empty.reason, Some("no mapped walls yet"));
        let held = tracker.track(&map, &[], Pose::ZERO);
        assert_eq!(held, start);
        let no_points = tracker.last_outcome().expect("no points outcome");
        assert!(!no_points.attempted);
        assert_eq!(no_points.reason, Some("scan has no finite points"));
        let held = tracker.track(
            &map,
            &scan,
            Pose {
                x_m: f64::NAN,
                y_m: 0.0,
                yaw_rad: 0.0,
            },
        );
        assert_eq!(held, start);
        let non_finite = tracker.last_outcome().expect("non-finite outcome");
        assert!(!non_finite.attempted);
        assert_eq!(non_finite.reason, Some("odometry pose is not finite"));
    }
}
