//! Turning a LiDAR revolution into robot-frame points.
//!
//! The driver owns the wire format and the angle convention: bin `i` of a
//! mirrored scan is centred on `i * 360 / bins` degrees, counter-clockwise from
//! forward, and a zero range means no return. This module is the one place that
//! turns those bins into the point cloud the matcher expects, so the same loop
//! can run on the robot and on a command post.
//!
//! Conversion is deliberately not a `Scan` type: `xbot-nav-core` has no
//! dependency on the driver, and a slice of millimetres is all the algorithm
//! needs.

use crate::geometry::Point;

/// Robot-frame points for one complete revolution.
///
/// The slice is the whole revolution, so the angle of bin `i` is
/// `i * TAU / len`. Zero ranges are skipped, including a partial revolution
/// whose empty bins mean the beam saw nothing.
pub fn points_from_ranges(ranges_mm: &[u16]) -> Vec<Point> {
    let bins = ranges_mm.len();
    if bins == 0 {
        return Vec::new();
    }
    let step = core::f64::consts::TAU / bins as f64;
    let mut points = Vec::with_capacity(bins);
    for (index, range_mm) in ranges_mm.iter().enumerate() {
        if *range_mm == 0 {
            continue;
        }
        let angle = index as f64 * step;
        let range_m = f64::from(*range_mm) / 1000.0;
        points.push(Point::new(range_m * angle.cos(), range_m * angle.sin()));
    }
    points
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::TAU;

    #[test]
    fn four_bins_land_on_the_axes() {
        let points = points_from_ranges(&[1000, 1000, 1000, 1000]);

        assert_eq!(points.len(), 4);
        assert!((points[0].x_m - 1.0).abs() < 1e-12 && points[0].y_m.abs() < 1e-12);
        assert!(points[1].x_m.abs() < 1e-12 && (points[1].y_m - 1.0).abs() < 1e-12);
        assert!((points[2].x_m + 1.0).abs() < 1e-12 && points[2].y_m.abs() < 1e-12);
        assert!(points[3].x_m.abs() < 1e-12 && (points[3].y_m + 1.0).abs() < 1e-12);
    }

    #[test]
    fn every_point_keeps_the_range_of_its_bin() {
        let mut ranges = vec![1000u16; 720];
        ranges[360] = 4000;
        let points = points_from_ranges(&ranges);

        assert_eq!(points.len(), 720);
        for (index, point) in points.iter().enumerate() {
            let expected = if index == 360 { 4.0 } else { 1.0 };
            assert!((point.distance_to(Point::ORIGIN) - expected).abs() < 1e-12);
        }
        // Bin 360 of 720 is half a turn from forward.
        assert!((points[360].x_m + 4.0).abs() < 1e-12);
    }

    #[test]
    fn angles_are_counter_clockwise_and_evenly_spaced() {
        let points = points_from_ranges(&[1000; 360]);
        for (index, point) in points.iter().enumerate() {
            let angle = point.y_m.atan2(point.x_m).rem_euclid(TAU);
            let expected = index as f64 * TAU / 360.0;
            assert!((angle - expected).abs() < 1e-11, "{index}");
        }
    }

    #[test]
    fn empty_bins_and_empty_scans_are_skipped() {
        assert!(points_from_ranges(&[]).is_empty());
        assert_eq!(points_from_ranges(&[0, 1500, 0]).len(), 1);
    }
}
