//! A reference scan together with its world pose and distance field.
//!
//! A keyframe is the map slice a new scan is matched against. Keeping the
//! transformed points and the field in one type means the pose and the geometry
//! cannot drift apart, and the selection rule
//! ([`KeyframePolicy`]) is a plain comparison the caller can test.

use crate::field::{DistanceField, FieldError};
use crate::geometry::{Point, Pose};
use crate::grid::GridSpec;
use crate::scan_match::{match_scan, MatchConfig, MatchError, MatchResult};

/// When a pose is far enough from the last keyframe to start a new one.
///
/// The thresholds trade map resolution against scan-matching cost: every
/// keyframe carries a field, and a new scan is matched against one keyframe at
/// a time. Defaults are one robot width of translation or ten degrees of turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyframePolicy {
    /// Metres from the keyframe pose that make a new keyframe worthwhile.
    pub min_translation_m: f64,
    /// Radians from the keyframe heading that make one worthwhile.
    pub min_rotation_rad: f64,
}

impl Default for KeyframePolicy {
    fn default() -> Self {
        Self {
            min_translation_m: 0.4,
            min_rotation_rad: 10.0_f64.to_radians(),
        }
    }
}

impl KeyframePolicy {
    /// Whether `candidate` has moved far enough from `reference` to become the
    /// next keyframe. Either translation or rotation is enough.
    pub fn is_distinct(&self, reference: &Pose, candidate: &Pose) -> bool {
        reference.distance_to(candidate) >= self.min_translation_m
            || reference.turn_to(candidate).abs() >= self.min_rotation_rad
    }
}

/// A keyframe that cannot be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyframeError {
    /// The pose is not finite.
    Pose,
    /// The point cloud cannot cover a distance field.
    Field(FieldError),
}

impl core::fmt::Display for KeyframeError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            KeyframeError::Pose => formatter.write_str("keyframe pose must be finite"),
            KeyframeError::Field(error) => write!(formatter, "keyframe field: {error}"),
        }
    }
}

impl std::error::Error for KeyframeError {}

/// A reference scan in the floor frame, with a distance field over its
/// endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct Keyframe {
    pose: Pose,
    points: Vec<Point>,
    field: DistanceField,
}

impl Keyframe {
    /// Transforms a scan into the floor frame and builds the field around it.
    ///
    /// Non-finite points are dropped; an empty cloud, a bad resolution or a
    /// grid over [`MAX_GRID_CELLS`](crate::MAX_GRID_CELLS) is refused.
    pub fn new(
        pose: Pose,
        points: &[Point],
        resolution_m: f64,
        margin_m: f64,
    ) -> Result<Self, KeyframeError> {
        if !pose.is_finite() {
            return Err(KeyframeError::Pose);
        }
        let world: Vec<Point> = points
            .iter()
            .filter(|point| point.is_finite())
            .map(|point| pose.transform(*point))
            .collect();
        let spec = GridSpec::around_points(&world, resolution_m, margin_m)
            .map_err(|error| KeyframeError::Field(error.into()))?;
        let field = DistanceField::from_points(&world, spec);
        Ok(Self {
            pose,
            points: world,
            field,
        })
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Endpoints in the floor frame.
    pub fn points(&self) -> &[Point] {
        &self.points
    }

    pub fn field(&self) -> &DistanceField {
        &self.field
    }

    /// Aligns a robot-frame scan against this keyframe from `prior`.
    pub fn align(
        &self,
        points: &[Point],
        prior: Pose,
        config: &MatchConfig,
    ) -> Result<MatchResult, MatchError> {
        match_scan(&self.field, points, prior, config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::field::FieldError;
    use crate::grid::GridError;
    use crate::synthetic::Room;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("test room")
    }

    fn pose() -> Pose {
        Pose {
            x_m: 0.5,
            y_m: 0.1,
            yaw_rad: 0.3,
        }
    }

    #[test]
    fn a_keyframe_places_the_scan_and_its_field_in_the_floor_frame() {
        let pose = pose();
        let scan = room().scan(pose, 720, 0.0, 1);
        let keyframe = Keyframe::new(pose, &scan, 0.05, 0.2).expect("keyframe");

        assert_eq!(keyframe.pose(), pose);
        assert_eq!(keyframe.points().len(), scan.len());
        assert_eq!(keyframe.field().spec().resolution_m(), 0.05);
        for point in keyframe.points() {
            let sample = keyframe.field().sample(*point).expect("inside the field");
            // Every endpoint is inside an occupied cell, so the field can only
            // report the cell-centre error, below one resolution cell.
            assert!(sample.distance_m <= 0.05, "{}", sample.distance_m);
        }
    }

    #[test]
    fn a_keyframe_matches_a_scan_from_a_neighbouring_pose() {
        let reference = Pose {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let truth = Pose {
            x_m: 0.9,
            y_m: -0.4,
            yaw_rad: 0.12,
        };
        let keyframe = Keyframe::new(reference, &room().scan(reference, 720, 0.01, 3), 0.05, 0.3)
            .expect("keyframe");
        let observation = room().scan(truth, 720, 0.01, 4);
        let prior = Pose {
            x_m: truth.x_m + 0.1,
            y_m: truth.y_m + 0.1,
            yaw_rad: truth.yaw_rad - 0.07,
        };

        let result = keyframe
            .align(&observation, prior, &MatchConfig::default())
            .expect("match");

        assert!(result.pose.distance_to(&truth) < 0.02, "{:?}", result.pose);
        assert!(
            result.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            result.pose
        );
    }

    #[test]
    fn an_empty_keyframe_is_refused() {
        assert_eq!(
            Keyframe::new(pose(), &[], 0.05, 0.2),
            Err(KeyframeError::Field(FieldError::Grid(GridError::Empty)))
        );
    }

    #[test]
    fn only_a_far_enough_pose_starts_a_new_keyframe() {
        let policy = KeyframePolicy::default();
        let reference = Pose::ZERO;

        assert!(!policy.is_distinct(
            &reference,
            &Pose {
                x_m: 0.2,
                y_m: 0.1,
                yaw_rad: 0.05,
            }
        ));
        assert!(policy.is_distinct(
            &reference,
            &Pose {
                x_m: 0.45,
                y_m: 0.0,
                yaw_rad: 0.0,
            }
        ));
        assert!(policy.is_distinct(
            &reference,
            &Pose {
                x_m: 0.0,
                y_m: 0.0,
                yaw_rad: 0.3,
            }
        ));
    }
}
