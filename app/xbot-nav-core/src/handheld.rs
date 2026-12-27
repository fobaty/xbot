//! Hand-carried pose tracking from consecutive revolutions.
//!
//! Without calibrated wheel odometry a scan mapper can still recover the pose
//! by matching each revolution against a held keyframe. This is a bench aid,
//! not the robot path: the match is local, so drift accumulates between
//! keyframes and the result is only trusted while the inlier count, RMS and
//! overlap stay inside the gates below. A weak scan is skipped instead of
//! moving the pose, and sub-cell jitter is held instead of walking a stationary
//! rig across the map.

use crate::geometry::{wrap, Point, Pose};
use crate::keyframe::{Keyframe, KeyframeError, KeyframePolicy};
use crate::scan_match::{MatchConfig, MatchResult};

/// Margin around a keyframe's endpoints for its distance field.
const KEYFRAME_MARGIN_M: f64 = 0.3;

/// Fewer returns than this cannot anchor a hand-carried keyframe.
const MIN_HANDHELD_POINTS: usize = 50;

/// Largest mean residual accepted for a hand-carried scan match.
const HANDHELD_MAX_RMS_M: f64 = 0.10;

/// Position change below this is scan noise, not motion. Keeping the held pose
/// stops a stationary rig from jittering the live map and from feeding its own
/// noise back as velocity. Two centimetres is under half a 5 cm map cell.
const HOLD_TRANSLATION_M: f64 = 0.02;

/// Heading change below this is scan noise. Half a degree is one bin of a
/// 720-bin revolution.
const HOLD_ROTATION_RAD: f64 = core::f64::consts::PI / 360.0;

/// How far a scan match may move an external (wheel + gyro) prior. A larger
/// correction is more likely a wrong local minimum against a symmetric wall
/// than real odometry error, so the prior wins until the next scan.
const PRIOR_MATCH_GATE_M: f64 = 0.5;
const PRIOR_MATCH_GATE_RAD: f64 = core::f64::consts::PI / 6.0;

/// Tracks a hand-carried sensor pose by matching consecutive revolutions.
///
/// The caller owns the occupancy map and integrates only the poses returned by
/// [`HandheldTracker::update`]. The tracker keeps one reference keyframe until
/// [`KeyframePolicy`] says the sensor has really moved, the last pose and the
/// previous velocity so a scan that skips a revolution still has a plausible
/// prior.
#[derive(Clone, Debug)]
pub struct HandheldTracker {
    bins: usize,
    resolution_m: f64,
    match_config: MatchConfig,
    keyframe: Option<Keyframe>,
    policy: KeyframePolicy,
    velocity: Pose,
    pose: Pose,
}

impl HandheldTracker {
    /// Starts at `start` with no keyframe yet. `bins` is the scan width used to
    /// recognise a partial first revolution.
    pub fn new(start: Pose, bins: usize, resolution_m: f64) -> Self {
        Self {
            bins,
            resolution_m,
            match_config: MatchConfig::default(),
            keyframe: None,
            policy: KeyframePolicy::default(),
            velocity: Pose::ZERO,
            pose: start,
        }
    }

    /// Current pose estimate.
    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Feeds one revolution in robot-frame points.
    ///
    /// Returns `Some(pose)` when the scan should be integrated at that pose, and
    /// `None` when the scan was skipped as partial, too sparse or unmatched.
    pub fn update(&mut self, points: &[Point]) -> Result<Option<Pose>, KeyframeError> {
        self.update_inner(points, None)
    }

    /// Feeds one revolution together with an external odometry prior (wheel
    /// translation and gyro heading).
    ///
    /// A trusted scan match corrects the prior when it stays inside the prior
    /// gate. If matching fails or jumps too far, the odometry pose is kept
    /// instead of dropping the revolution; the keyframe still advances once the
    /// policy says the robot has moved far enough, so a weak match cannot leave
    /// a stale field behind. Partial and too-sparse revolutions are still
    /// skipped.
    pub fn update_with_prior(
        &mut self,
        points: &[Point],
        prior: Pose,
    ) -> Result<Option<Pose>, KeyframeError> {
        if !prior.is_finite() {
            return Err(KeyframeError::Pose);
        }
        self.update_inner(points, Some(prior))
    }

    fn update_inner(
        &mut self,
        points: &[Point],
        external_prior: Option<Pose>,
    ) -> Result<Option<Pose>, KeyframeError> {
        if points.len() < MIN_HANDHELD_POINTS {
            return Ok(None);
        }
        if self.keyframe.is_none() {
            // The first revolution after the serial port opens is partial; a
            // keyframe from it would cover only part of the room.
            if points.len() * 5 < self.bins * 4 {
                return Ok(None);
            }
            let start = external_prior.unwrap_or(self.pose);
            let keyframe = Keyframe::new(start, points, self.resolution_m, KEYFRAME_MARGIN_M)?;
            self.keyframe = Some(keyframe);
            self.pose = start;
            self.velocity = Pose::ZERO;
            return Ok(Some(start));
        }

        let mut matched = None;
        {
            let keyframe = self.keyframe.as_ref().expect("checked above");
            let min_inliers = (points.len() / 3).max(60);
            if let Some(prior) = external_prior {
                if let Ok(result) = keyframe.align(points, prior, &self.match_config) {
                    let trusted = result.inliers >= min_inliers
                        && result.inliers * 3 >= result.used
                        && result.rms_m <= HANDHELD_MAX_RMS_M
                        && result.pose.distance_to(&prior) <= PRIOR_MATCH_GATE_M
                        && result.pose.turn_to(&prior).abs() <= PRIOR_MATCH_GATE_RAD;
                    if trusted {
                        matched = Some(result);
                    }
                }
            } else {
                for factor in [1.0, 0.5, 0.0] {
                    let prior = compose(self.pose, scaled(self.velocity, factor));
                    let Ok(result) = keyframe.align(points, prior, &self.match_config) else {
                        continue;
                    };
                    // The nearest-point field is piecewise constant at cell edges,
                    // so RMS and inlier counts are the trustworthy evidence. Among
                    // the priors, the best fit wins; a stale velocity guess must
                    // not lock the tracker to a worse local minimum.
                    let trusted = result.inliers >= min_inliers
                        && result.inliers * 3 >= result.used
                        && result.rms_m <= HANDHELD_MAX_RMS_M;
                    if trusted
                        && matched
                            .as_ref()
                            .is_none_or(|best: &MatchResult| result.rms_m < best.rms_m)
                    {
                        matched = Some(result);
                    }
                }
            }
        }
        let previous = self.pose;
        let (pose, moved) = if let Some(prior) = external_prior {
            // With wheel/gyro odometry as the prior, a trusted match is already
            // a full pose estimate; holding it below the handheld deadband would
            // quantise slow motion and discard the small per-scan drift
            // corrections that keep a driven map aligned.
            match matched {
                Some(result) => (result.pose, true),
                None => (
                    prior,
                    prior.distance_to(&previous) >= HOLD_TRANSLATION_M
                        || prior.turn_to(&previous).abs() >= HOLD_ROTATION_RAD,
                ),
            }
        } else {
            let candidate = match matched {
                Some(result) => result.pose,
                None => return Ok(None),
            };
            let moved = candidate.distance_to(&previous) >= HOLD_TRANSLATION_M
                || candidate.turn_to(&previous).abs() >= HOLD_ROTATION_RAD;
            (if moved { candidate } else { previous }, moved)
        };

        // Keep matching against the same keyframe until the sensor has really
        // travelled: rebuilding it every revolution would fold each scan's
        // noise into the next reference and walk a stationary map away.
        let reference = self.keyframe.as_ref().expect("checked above").pose();
        let replacement = if self.policy.is_distinct(&reference, &pose) {
            Some(Keyframe::new(
                pose,
                points,
                self.resolution_m,
                KEYFRAME_MARGIN_M,
            )?)
        } else {
            None
        };
        self.pose = pose;
        self.velocity = if moved {
            relative(previous, pose)
        } else {
            Pose::ZERO
        };
        if let Some(keyframe) = replacement {
            self.keyframe = Some(keyframe);
        }
        Ok(Some(pose))
    }
}

fn compose(first: Pose, second: Pose) -> Pose {
    let (sin_yaw, cos_yaw) = first.yaw_rad.sin_cos();
    Pose {
        x_m: first.x_m + cos_yaw * second.x_m - sin_yaw * second.y_m,
        y_m: first.y_m + sin_yaw * second.x_m + cos_yaw * second.y_m,
        yaw_rad: wrap(first.yaw_rad + second.yaw_rad),
    }
}

fn relative(from: Pose, to: Pose) -> Pose {
    compose(from.inverse(), to)
}

fn scaled(delta: Pose, factor: f64) -> Pose {
    Pose {
        x_m: delta.x_m * factor,
        y_m: delta.y_m * factor,
        yaw_rad: wrap(delta.yaw_rad * factor),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::Room;
    use core::f64::consts::TAU;

    const BINS: usize = 720;

    fn room_scan(pose: Pose) -> Vec<Point> {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        (0..BINS)
            .filter_map(|beam| {
                let robot_angle = beam as f64 * TAU / BINS as f64;
                let range = room.range(origin, pose.yaw_rad + robot_angle);
                (range > 0.0)
                    .then(|| Point::new(range * robot_angle.cos(), range * robot_angle.sin()))
            })
            .collect()
    }

    #[test]
    fn consecutive_scans_advance_without_wheel_geometry() {
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        assert_eq!(
            tracker.update(&room_scan(Pose::ZERO)).unwrap(),
            Some(Pose::ZERO)
        );

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.03,
        };
        let pose = tracker.update(&room_scan(truth)).unwrap().expect("match");
        assert!(pose.distance_to(&truth) < 0.02, "{pose:?}");
        assert!(
            pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{pose:?}"
        );
        assert_eq!(tracker.pose(), pose);
    }

    #[test]
    fn a_partial_first_revolution_is_skipped() {
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        let partial: Vec<Point> = room_scan(Pose::ZERO).into_iter().take(BINS / 2).collect();
        assert_eq!(tracker.update(&partial).unwrap(), None);
        assert_eq!(
            tracker.update(&room_scan(Pose::ZERO)).unwrap(),
            Some(Pose::ZERO)
        );
    }

    #[test]
    fn too_few_returns_are_skipped_without_moving() {
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        assert_eq!(tracker.update(&[]).unwrap(), None);
        assert_eq!(tracker.pose(), Pose::ZERO);
    }

    #[test]
    fn a_stationary_sensor_against_a_wall_does_not_drift() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let truth = Pose {
            x_m: 0.0,
            y_m: 1.85,
            yaw_rad: 0.0,
        };
        let mut tracker = HandheldTracker::new(truth, BINS, 0.05);
        for index in 1..=150u64 {
            // Fresh noise every revolution at the fixture the assembled robot
            // leans against: the old per-scan keyframe drifted 0.77 m upward
            // over 150 revolutions.
            let scan = room.scan(truth, BINS, 0.01, index);
            let pose = tracker.update(&scan).unwrap().expect("match");
            assert!(
                pose.distance_to(&truth) < HOLD_TRANSLATION_M,
                "revolution {index} drifted to {pose:?}"
            );
            assert!(
                pose.turn_to(&truth).abs() < HOLD_ROTATION_RAD,
                "revolution {index} turned to {pose:?}"
            );
        }
        assert_eq!(tracker.pose(), truth);
    }

    #[test]
    fn an_odometry_prior_seeds_and_corrects_the_tracker() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        let zero = Pose::ZERO;
        assert_eq!(
            tracker
                .update_with_prior(&room.scan(zero, BINS, 0.01, 1), zero)
                .unwrap(),
            Some(zero)
        );

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.04,
            yaw_rad: 0.04,
        };
        // A small odometry error is inside the gate, so the match wins.
        let prior = Pose {
            x_m: 0.08,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let pose = tracker
            .update_with_prior(&room.scan(truth, BINS, 0.01, 2), prior)
            .unwrap()
            .expect("match");
        assert!(pose.distance_to(&truth) < 0.02, "{pose:?}");
        assert!(
            pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{pose:?}"
        );
    }

    #[test]
    fn an_untrusted_match_falls_back_to_the_odometry_prior() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        let zero = Pose::ZERO;
        assert_eq!(
            tracker
                .update_with_prior(&room.scan(zero, BINS, 0.01, 1), zero)
                .unwrap(),
            Some(zero)
        );

        // The prior lies outside the keyframe field; the matcher cannot move
        // it inside the gate, so the odometry pose is kept instead of skipping
        // the whole revolution.
        let prior = Pose {
            x_m: 5.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let pose = tracker
            .update_with_prior(&room.scan(zero, BINS, 0.01, 2), prior)
            .unwrap()
            .expect("fallback pose");
        assert_eq!(pose, prior);
    }

    #[test]
    fn advancing_keyframes_keeps_a_walk_on_track() {
        assert_motion(|index| {
            let step = index as f64 * 0.05;
            Pose {
                x_m: step,
                y_m: 0.0,
                yaw_rad: 0.0,
            }
        });
    }

    #[test]
    fn a_turn_advances_the_keyframe_without_losing_heading() {
        assert_motion(|index| Pose {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: index as f64 * 2.0_f64.to_radians(),
        });
    }

    fn assert_motion(truth_at: impl Fn(u64) -> Pose) {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let mut tracker = HandheldTracker::new(Pose::ZERO, BINS, 0.05);
        for index in 0..=40u64 {
            let truth = truth_at(index);
            let scan = room.scan(truth, BINS, 0.01, index + 1);
            let pose = tracker.update(&scan).unwrap().expect("match");
            assert!(
                pose.distance_to(&truth) < 0.05,
                "revolution {index}: {pose:?} vs {truth:?}"
            );
            assert!(
                pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
                "revolution {index}: {pose:?} vs {truth:?}"
            );
        }
    }
}
