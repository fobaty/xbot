//! Hand-carried pose tracking from consecutive revolutions.
//!
//! Without calibrated wheel odometry a scan mapper can still recover the pose
//! by matching each revolution against the previous keyframe. This is a bench
//! aid, not the robot path: the match is local, so drift accumulates and the
//! result is only trusted while the inlier count, RMS and overlap stay inside
//! the gates below. A weak scan is skipped instead of moving the pose.

use crate::geometry::{wrap, Point, Pose};
use crate::keyframe::{Keyframe, KeyframeError};
use crate::scan_match::MatchConfig;

/// Margin around a keyframe's endpoints for its distance field.
const KEYFRAME_MARGIN_M: f64 = 0.3;

/// Fewer returns than this cannot anchor a hand-carried keyframe.
const MIN_HANDHELD_POINTS: usize = 50;

/// Largest mean residual accepted for a hand-carried scan match.
const HANDHELD_MAX_RMS_M: f64 = 0.10;

/// Tracks a hand-carried sensor pose by matching consecutive revolutions.
///
/// The caller owns the occupancy map and integrates only the poses returned by
/// [`HandheldTracker::update`]. The tracker keeps the latest keyframe, the last
/// pose and the previous velocity so a scan that skips a revolution still has
/// a plausible prior.
#[derive(Clone, Debug)]
pub struct HandheldTracker {
    bins: usize,
    resolution_m: f64,
    match_config: MatchConfig,
    keyframe: Option<Keyframe>,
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
        if points.len() < MIN_HANDHELD_POINTS {
            return Ok(None);
        }
        if self.keyframe.is_none() {
            // The first revolution after the serial port opens is partial; a
            // keyframe from it would cover only part of the room.
            if points.len() * 5 < self.bins * 4 {
                return Ok(None);
            }
            let keyframe = Keyframe::new(self.pose, points, self.resolution_m, KEYFRAME_MARGIN_M)?;
            self.keyframe = Some(keyframe);
            self.velocity = Pose::ZERO;
            return Ok(Some(self.pose));
        }

        let mut matched = None;
        {
            let keyframe = self.keyframe.as_ref().expect("checked above");
            for factor in [1.0, 0.5, 0.0] {
                let prior = compose(self.pose, scaled(self.velocity, factor));
                let Ok(result) = keyframe.align(points, prior, &self.match_config) else {
                    continue;
                };
                let min_inliers = (points.len() / 3).max(60);
                // The nearest-point field is piecewise constant at cell edges,
                // so RMS and inlier counts are the trustworthy evidence.
                if result.inliers >= min_inliers
                    && result.inliers * 3 >= result.used
                    && result.rms_m <= HANDHELD_MAX_RMS_M
                {
                    matched = Some(result);
                    break;
                }
            }
        }
        let Some(result) = matched else {
            return Ok(None);
        };

        let pose = result.pose;
        let keyframe = Keyframe::new(pose, points, self.resolution_m, KEYFRAME_MARGIN_M)?;
        self.velocity = relative(self.pose, pose);
        self.pose = pose;
        self.keyframe = Some(keyframe);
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
}
