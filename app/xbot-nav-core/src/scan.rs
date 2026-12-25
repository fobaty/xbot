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

/// Nominal revolution period of the spinning LiDAR, used when a caller has
/// no valid pair of scan timestamps yet.
pub const NOMINAL_SCAN_PERIOD_S: f64 = 0.1;

/// Plausible revolution period bounds. A stamped gap outside them is a missed
/// scan or a stalled stream, not the current spin period.
const MIN_SCAN_PERIOD_S: f64 = 0.02;
const MAX_SCAN_PERIOD_S: f64 = 0.2;

/// Largest robot rotation credited to one deskew. Anything larger is a gyro
/// glitch or a spin no chassis can hold; leaving the scan unrotated is safer
/// than bending every bin around the pose.
const MAX_DESKEW_YAW_RAD: f64 = core::f64::consts::FRAC_PI_3;

/// Period of a revolution from two publication stamps. Falls back to the
/// nominal 10 Hz period when a stamp is missing or the gap is not plausible.
pub fn scan_period_s(previous_stamp_ms: Option<u64>, stamp_ms: u64) -> f64 {
    let Some(previous) = previous_stamp_ms else {
        return NOMINAL_SCAN_PERIOD_S;
    };
    let Some(dt_ms) = stamp_ms.checked_sub(previous) else {
        return NOMINAL_SCAN_PERIOD_S;
    };
    let period = dt_ms as f64 / 1000.0;
    if (MIN_SCAN_PERIOD_S..=MAX_SCAN_PERIOD_S).contains(&period) {
        period
    } else {
        NOMINAL_SCAN_PERIOD_S
    }
}

/// Robot-frame points for one complete revolution.
///
/// The slice is the whole revolution, so the angle of bin `i` is
/// `i * TAU / len`. Zero ranges are skipped, including a partial revolution
/// whose empty bins mean the beam saw nothing.
pub fn points_from_ranges(ranges_mm: &[u16]) -> Vec<Point> {
    convert_ranges(ranges_mm, 0.0, 0.0, true)
}

/// Robot-frame points with per-bin yaw deskew.
///
/// `yaw_rate_rad_s` is the robot's CCW yaw rate while the revolution was
/// taken, `period_s` the revolution period, and `mount_yaw_deg`/`mirror` the
/// driver scan settings that turned a mechanical clockwise sweep into bins.
/// Each point is rotated back to the end-of-revolution pose that stamps the
/// scan: bin `i` was measured some fraction of a turn before the end, so it
/// is rotated by `-yaw_rate * period * remaining_turn`. The correction is a
/// pure approximation: there are no per-point timestamps and yaw rate is held
/// constant over one revolution.
pub fn points_from_ranges_deskewed(
    ranges_mm: &[u16],
    yaw_rate_rad_s: f64,
    period_s: f64,
    mount_yaw_deg: f64,
    mirror: bool,
) -> Vec<Point> {
    if ranges_mm.is_empty() {
        return Vec::new();
    }
    let raw_delta = yaw_rate_rad_s * period_s;
    let yaw_delta = if period_s.is_finite()
        && period_s > 0.0
        && raw_delta.is_finite()
        && mount_yaw_deg.is_finite()
    {
        raw_delta.clamp(-MAX_DESKEW_YAW_RAD, MAX_DESKEW_YAW_RAD)
    } else {
        0.0
    };
    convert_ranges(ranges_mm, yaw_delta, mount_yaw_deg, mirror)
}

fn convert_ranges(
    ranges_mm: &[u16],
    yaw_delta_rad: f64,
    mount_yaw_deg: f64,
    mirror: bool,
) -> Vec<Point> {
    let bins = ranges_mm.len();
    if bins == 0 {
        return Vec::new();
    }
    let step = core::f64::consts::TAU / bins as f64;
    let mount_turn = if mount_yaw_deg.is_finite() {
        mount_yaw_deg / 360.0
    } else {
        0.0
    };
    let yaw_delta_rad = if yaw_delta_rad.is_finite() {
        yaw_delta_rad
    } else {
        0.0
    };
    let mut points = Vec::with_capacity(bins);
    for (index, range_mm) in ranges_mm.iter().enumerate() {
        if *range_mm == 0 {
            continue;
        }
        let bin_turn = index as f64 / bins as f64;
        // Mechanical sensor angles grow clockwise while raw time grows with
        // them; mirroring reverses bin order, so the time remaining before
        // the stamped wrap depends on both the mirror and the mount yaw.
        let remaining_turn = if mirror {
            (bin_turn - mount_turn).rem_euclid(1.0)
        } else {
            (1.0 - bin_turn + mount_turn).rem_euclid(1.0)
        };
        let angle = index as f64 * step - yaw_delta_rad * remaining_turn;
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

    #[test]
    fn zero_rotation_and_implausible_rates_leave_points_unchanged() {
        let ranges = [1000, 0, 2000, 1500, 0, 1200, 1800, 900];
        let base = points_from_ranges(&ranges);
        let still = points_from_ranges_deskewed(&ranges, 0.0, 0.1, -90.0, true);
        for (a, b) in base.iter().zip(&still) {
            assert!(a.distance_to(*b) < 1e-12);
        }
        let zero = points_from_ranges_deskewed(&ranges, 0.0, 0.0, 0.0, false);
        for (a, b) in base.iter().zip(&zero) {
            assert!(a.distance_to(*b) < 1e-12);
        }
        for (rate, period, mount) in [
            (f64::NAN, 0.1, 0.0),
            (1.0, f64::NAN, 0.0),
            (1.0, 0.0, 0.0),
            (1.0, -0.1, 0.0),
            (1.0, 0.1, f64::INFINITY),
        ] {
            let invalid = points_from_ranges_deskewed(&ranges, rate, period, mount, true);
            for (a, b) in base.iter().zip(&invalid) {
                assert!(a.distance_to(*b) < 1e-12, "{rate} {period} {mount}");
            }
        }
    }

    #[test]
    fn deskew_rotates_each_bin_to_the_end_of_the_revolution() {
        // A 45-degree CCW turn during one revolution is inside the deskew
        // cap; four bins so the timing is exact. Without a mount offset,
        // mirrored sensor angles mean bin 0 is at the end (remaining 0), bin
        // 1 is a quarter revolution before the end, bin 2 half, bin 3 three
        // quarters.
        let ranges = [1000, 1000, 1000, 1000];
        let turn = core::f64::consts::FRAC_PI_4;
        let points = points_from_ranges_deskewed(&ranges, turn, 1.0, 0.0, true);
        let expected = [
            0.0,
            core::f64::consts::FRAC_PI_2 - turn * 0.25,
            core::f64::consts::PI - turn * 0.5,
            3.0 * core::f64::consts::FRAC_PI_2 - turn * 0.75,
        ];
        for (point, angle) in points.iter().zip(expected) {
            assert!((point.x_m - angle.cos()).abs() < 1e-12);
            assert!((point.y_m - angle.sin()).abs() < 1e-12);
        }
    }

    #[test]
    fn mount_yaw_moves_the_bin_timing_but_a_constant_rate_is_bounded() {
        let ranges = [1000; 720];
        // The assembled sensor is mirrored and mounted at -90 degrees: bin 0
        // (robot forward) sits a quarter revolution before the stamped end.
        let turn = core::f64::consts::FRAC_PI_4;
        let points = points_from_ranges_deskewed(&ranges, turn / 0.1, 0.1, -90.0, true);
        let correction = turn / 4.0;
        assert!((points[0].x_m - correction.cos()).abs() < 1e-9);
        assert!((points[0].y_m + correction.sin()).abs() < 1e-9);
        // A large glitch is capped at 60 degrees over a full revolution; the
        // opposite bin without a mirror offset is half a revolution before
        // the end, so a quarter turn of that correction is removed.
        let glitch = points_from_ranges_deskewed(&ranges, 1000.0, 0.1, 0.0, false);
        let angle = glitch[360].y_m.atan2(glitch[360].x_m).rem_euclid(TAU);
        let expected = core::f64::consts::PI - core::f64::consts::FRAC_PI_6;
        assert!((angle - expected).abs() < 1e-9, "{angle}");
    }

    #[test]
    fn scan_period_uses_valid_gaps_and_falls_back_to_nominal() {
        assert_eq!(scan_period_s(None, 100), NOMINAL_SCAN_PERIOD_S);
        assert!((scan_period_s(Some(100), 200) - 0.1).abs() < 1e-12);
        assert_eq!(scan_period_s(Some(200), 200), NOMINAL_SCAN_PERIOD_S);
        assert_eq!(scan_period_s(Some(300), 100), NOMINAL_SCAN_PERIOD_S);
        assert_eq!(scan_period_s(Some(0), 1000), NOMINAL_SCAN_PERIOD_S);
        assert_eq!(scan_period_s(Some(0), 10), NOMINAL_SCAN_PERIOD_S);
    }
}
