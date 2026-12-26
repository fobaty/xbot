//! Planar geometry shared by odometry and scan matching.
//!
//! A [`Pose`] places the robot frame in the floor frame; a [`Point`] is a
//! position in whichever frame the caller names. Lengths are metres, yaw is
//! counter-clockwise from `+x`, and the same convention is documented in
//! `docs/navigation.md`.

use core::f64::consts::PI;

/// A position on the floor plane, in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x_m: f64,
    pub y_m: f64,
}

impl Point {
    pub const ORIGIN: Point = Point { x_m: 0.0, y_m: 0.0 };

    pub const fn new(x_m: f64, y_m: f64) -> Self {
        Self { x_m, y_m }
    }

    pub fn distance_to(&self, other: Point) -> f64 {
        (other.x_m - self.x_m).hypot(other.y_m - self.y_m)
    }

    pub fn is_finite(&self) -> bool {
        self.x_m.is_finite() && self.y_m.is_finite()
    }
}

/// Planar pose on the floor. Yaw is counter-clockwise from +x when the robot
/// starts facing +x, matching the mirroring convention of [`xbot_lidar::Scan`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x_m: f64,
    pub y_m: f64,
    /// Radians, wrapped to `(-pi, pi]`.
    pub yaw_rad: f64,
}

impl Pose {
    /// Pose at the origin, facing +x.
    pub const ZERO: Pose = Pose {
        x_m: 0.0,
        y_m: 0.0,
        yaw_rad: 0.0,
    };

    /// Maps a point from the robot frame into the floor frame.
    pub fn transform(&self, point: Point) -> Point {
        let (sin_yaw, cos_yaw) = self.yaw_rad.sin_cos();
        Point {
            x_m: self.x_m + cos_yaw * point.x_m - sin_yaw * point.y_m,
            y_m: self.y_m + sin_yaw * point.x_m + cos_yaw * point.y_m,
        }
    }

    /// Maps a point from the floor frame into the robot frame.
    pub fn inverse_transform(&self, point: Point) -> Point {
        let (sin_yaw, cos_yaw) = self.yaw_rad.sin_cos();
        let dx = point.x_m - self.x_m;
        let dy = point.y_m - self.y_m;
        Point {
            x_m: cos_yaw * dx + sin_yaw * dy,
            y_m: -sin_yaw * dx + cos_yaw * dy,
        }
    }

    /// The pose that undoes this one.
    pub fn inverse(&self) -> Pose {
        let (sin_yaw, cos_yaw) = self.yaw_rad.sin_cos();
        Pose {
            x_m: -(cos_yaw * self.x_m + sin_yaw * self.y_m),
            y_m: -(-sin_yaw * self.x_m + cos_yaw * self.y_m),
            yaw_rad: wrap(-self.yaw_rad),
        }
    }

    /// Composition `self ∘ other`: apply `other` in this pose's frame, then
    /// this pose.
    pub fn compose(&self, other: Pose) -> Pose {
        let point = self.transform(Point::new(other.x_m, other.y_m));
        Pose {
            x_m: point.x_m,
            y_m: point.y_m,
            yaw_rad: wrap(self.yaw_rad + other.yaw_rad),
        }
    }

    /// Expresses `other` in this pose's frame: `self^-1 ∘ other`.
    pub fn relative_to(&self, other: Pose) -> Pose {
        let point = self.inverse_transform(Point::new(other.x_m, other.y_m));
        Pose {
            x_m: point.x_m,
            y_m: point.y_m,
            yaw_rad: self.turn_to(&other),
        }
    }

    /// Distance between the two origins, ignoring heading.
    pub fn distance_to(&self, other: &Pose) -> f64 {
        (other.x_m - self.x_m).hypot(other.y_m - self.y_m)
    }

    /// Wrapped heading change from this pose to `other`.
    pub fn turn_to(&self, other: &Pose) -> f64 {
        wrap(other.yaw_rad - self.yaw_rad)
    }

    pub fn is_finite(&self) -> bool {
        self.x_m.is_finite() && self.y_m.is_finite() && self.yaw_rad.is_finite()
    }
}

/// Keeps yaw small enough that long runs do not lose precision to large
/// angles; the wrapped value is the same heading.
pub(crate) fn wrap(yaw: f64) -> f64 {
    let mut wrapped = yaw % (2.0 * PI);
    if wrapped > PI {
        wrapped -= 2.0 * PI;
    } else if wrapped <= -PI {
        wrapped += 2.0 * PI;
    }
    wrapped
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose() -> Pose {
        Pose {
            x_m: 1.5,
            y_m: -0.75,
            yaw_rad: PI / 3.0,
        }
    }

    #[test]
    fn a_pose_maps_a_point_back_and_forth() {
        let pose = pose();
        let point = Point::new(0.4, -0.2);

        let robot = pose.inverse_transform(pose.transform(point));

        assert!((robot.x_m - point.x_m).abs() < 1e-12);
        assert!((robot.y_m - point.y_m).abs() < 1e-12);
    }

    #[test]
    fn the_inverse_pose_matches_the_inverse_transform() {
        let pose = pose();
        let point = Point::new(-0.3, 1.1);

        let via_pose = pose.inverse().transform(point);
        let via_transform = pose.inverse_transform(point);

        assert!((via_pose.x_m - via_transform.x_m).abs() < 1e-12);
        assert!((via_pose.y_m - via_transform.y_m).abs() < 1e-12);
    }

    #[test]
    fn an_identity_pose_leaves_a_point_untouched() {
        assert_eq!(
            Pose::ZERO.transform(Point::new(3.0, -2.0)),
            Point::new(3.0, -2.0)
        );
        assert_eq!(
            Pose::ZERO.inverse_transform(Point::new(3.0, -2.0)),
            Point::new(3.0, -2.0)
        );
    }

    #[test]
    fn composition_and_relative_pose_invert_each_other() {
        let base = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let local = Pose {
            x_m: 0.2,
            y_m: -0.1,
            yaw_rad: -0.2,
        };
        let absolute = base.compose(local);
        let relative = base.relative_to(absolute);

        assert!(relative.distance_to(&local) < 1e-12, "{relative:?}");
        assert!(relative.turn_to(&local).abs() < 1e-12, "{relative:?}");
        assert!(base.relative_to(base).distance_to(&Pose::ZERO) < 1e-12);
        assert!(base.relative_to(base).yaw_rad.abs() < 1e-12);
    }

    #[test]
    fn distance_and_turn_are_symmetric_and_wrapped() {
        let origin = Pose::ZERO;
        let other = Pose {
            x_m: 0.3,
            y_m: 0.4,
            yaw_rad: 3.0,
        };

        assert!((origin.distance_to(&other) - 0.5).abs() < 1e-12);
        assert!((other.distance_to(&origin) - 0.5).abs() < 1e-12);
        assert!((other.turn_to(&origin) - wrap(-3.0)).abs() < 1e-12);
    }
}
