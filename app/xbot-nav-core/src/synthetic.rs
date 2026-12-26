//! Deterministic synthetic scans of an axis-aligned room.
//!
//! The scan matcher cannot be verified against hardware from a host, so its
//! tests and its timing example ray-cast a known rectangle: the ground truth
//! pose is an input, not an estimate. This module is test and bench material;
//! the robot never calls it.

use core::f64::consts::TAU;

use crate::geometry::{Point, Pose};

/// A rectangular, obstacle-free room. Coordinates are the inner wall faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Room {
    min: Point,
    max: Point,
}

impl Room {
    /// Returns `None` for a degenerate or non-finite rectangle.
    pub fn new(min: Point, max: Point) -> Option<Self> {
        let valid = min.is_finite() && max.is_finite() && min.x_m < max.x_m && min.y_m < max.y_m;
        valid.then_some(Self { min, max })
    }

    /// Distance from an interior point along a floor-frame direction to the
    /// nearest wall. The caller is responsible for the point being inside.
    pub fn range(&self, origin: Point, direction_rad: f64) -> f64 {
        let dx = direction_rad.cos();
        let dy = direction_rad.sin();
        let tx = axis_range(origin.x_m, dx, self.min.x_m, self.max.x_m);
        let ty = axis_range(origin.y_m, dy, self.min.y_m, self.max.y_m);
        tx.min(ty)
    }

    /// One full revolution of `beams` rays cast from `pose`, with uniform
    /// range noise of `noise_m` and millimetre quantisation like the sensor.
    /// The returned points are in the robot frame.
    ///
    /// The noise source is a small deterministic generator, so a failing test
    /// repeats exactly without a random-number dependency.
    pub fn scan(&self, pose: Pose, beams: usize, noise_m: f64, seed: u64) -> Vec<Point> {
        if beams == 0 {
            return Vec::new();
        }
        let noise = if noise_m.is_finite() && noise_m > 0.0 {
            noise_m
        } else {
            0.0
        };
        let origin = Point::new(pose.x_m, pose.y_m);
        let mut noise_source = Lcg(seed);
        let mut points = Vec::with_capacity(beams);
        for beam in 0..beams {
            let angle = pose.yaw_rad + beam as f64 * TAU / beams as f64;
            let range = self.range(origin, angle) + noise * (2.0 * noise_source.unit() - 1.0);
            if !range.is_finite() || range < 0.0 {
                continue;
            }
            let range = (range * 1000.0).round() / 1000.0;
            let world = Point::new(
                origin.x_m + range * angle.cos(),
                origin.y_m + range * angle.sin(),
            );
            points.push(pose.inverse_transform(world));
        }
        points
    }
}

fn axis_range(origin: f64, direction: f64, min: f64, max: f64) -> f64 {
    if direction > 0.0 {
        (max - origin) / direction
    } else if direction < 0.0 {
        (min - origin) / direction
    } else {
        f64::INFINITY
    }
}

struct Lcg(u64);

impl Lcg {
    fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 11) as f64) / ((1_u64 << 53) as f64)
    }
}

#[cfg(test)]
impl Room {
    /// Like [`Room::scan`], but with an extra wall segment inside the room.
    /// The segment breaks the rectangle's 180-degree symmetry so a global
    /// relocalization test has a single geometric answer.
    pub(crate) fn scan_with_wall(
        &self,
        pose: Pose,
        beams: usize,
        noise_m: f64,
        seed: u64,
        wall: (Point, Point),
    ) -> Vec<Point> {
        if beams == 0 {
            return Vec::new();
        }
        let noise = if noise_m.is_finite() && noise_m > 0.0 {
            noise_m
        } else {
            0.0
        };
        let origin = Point::new(pose.x_m, pose.y_m);
        let mut noise_source = Lcg(seed);
        let mut points = Vec::with_capacity(beams);
        for beam in 0..beams {
            let angle = pose.yaw_rad + beam as f64 * TAU / beams as f64;
            let direction = Point::new(angle.cos(), angle.sin());
            let mut range = self.range(origin, angle);
            if let Some(t) = ray_segment_range(origin, direction, wall) {
                if t < range {
                    range = t;
                }
            }
            range += noise * (2.0 * noise_source.unit() - 1.0);
            if !range.is_finite() || range < 0.0 {
                continue;
            }
            let range = (range * 1000.0).round() / 1000.0;
            let world = Point::new(
                origin.x_m + range * direction.x_m,
                origin.y_m + range * direction.y_m,
            );
            points.push(pose.inverse_transform(world));
        }
        points
    }
}

#[cfg(test)]
fn ray_segment_range(origin: Point, direction: Point, wall: (Point, Point)) -> Option<f64> {
    let (a, b) = wall;
    let ex = b.x_m - a.x_m;
    let ey = b.y_m - a.y_m;
    let denom = direction.x_m * ey - direction.y_m * ex;
    if denom.abs() < 1e-12 {
        return None;
    }
    let ax = a.x_m - origin.x_m;
    let ay = a.y_m - origin.y_m;
    let t = (ax * ey - ay * ex) / denom;
    let u = (ax * direction.y_m - ay * direction.x_m) / denom;
    (t >= 0.0 && (0.0..=1.0).contains(&u)).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("test room")
    }

    #[test]
    fn a_ray_forward_and_sideways_hits_the_expected_wall() {
        let room = room();
        let origin = Point::new(1.0, 0.0);

        assert!((room.range(origin, 0.0) - 2.0).abs() < 1e-12);
        assert!((room.range(origin, core::f64::consts::PI) - 4.0).abs() < 1e-12);
        assert!((room.range(origin, core::f64::consts::FRAC_PI_2) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_scan_lands_on_the_walls_in_the_robot_frame() {
        let pose = Pose {
            x_m: 0.5,
            y_m: 0.25,
            yaw_rad: 0.4,
        };
        let points = room().scan(pose, 72, 0.0, 1);
        assert_eq!(points.len(), 72);
        for point in points {
            let world = pose.transform(point);
            // Ranges are quantised to the millimetre, so a shallow hit can sit
            // up to a millimetre inside the wall plane.
            let on_wall = (world.x_m + 3.0).abs() < 2e-3
                || (world.x_m - 3.0).abs() < 2e-3
                || (world.y_m + 2.0).abs() < 2e-3
                || (world.y_m - 2.0).abs() < 2e-3;
            assert!(on_wall, "{world:?} is not on a wall");
        }
    }

    #[test]
    fn the_same_seed_produces_the_same_scan() {
        let pose = Pose {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        assert_eq!(
            room().scan(pose, 180, 0.01, 7),
            room().scan(pose, 180, 0.01, 7)
        );
    }

    #[test]
    fn a_degenerate_room_is_refused() {
        assert!(Room::new(Point::ORIGIN, Point::ORIGIN).is_none());
        assert!(Room::new(Point::new(1.0, 0.0), Point::new(0.0, 1.0)).is_none());
    }
}
