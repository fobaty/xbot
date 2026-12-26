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

/// Returns within this height above the floor plane are treated as floor hits
/// and discarded when tilt compensation is active. Chosen above the sensor's
/// 15-30 mm accuracy so a tilted beam grazing the floor does not paint a wall.
pub const FLOOR_HIT_CLEARANCE_M: f64 = 0.03;

/// Chassis attitude from the BNO055, radians.
///
/// Signs follow the firmware chassis frame: `pitch_rad` is positive nose-down
/// and `roll_rad` is positive with the left side down (a lean to the right is
/// negative). Both are measured about the wheel contact point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attitude {
    pub pitch_rad: f64,
    pub roll_rad: f64,
}

impl Attitude {
    pub const LEVEL: Self = Self {
        pitch_rad: 0.0,
        roll_rad: 0.0,
    };

    pub fn is_finite(self) -> bool {
        self.pitch_rad.is_finite() && self.roll_rad.is_finite()
    }
}

/// Floor-frame points projected from one revolution.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProjectedScan {
    pub points: Vec<Point>,
    /// Beams dropped because the tilted scan plane hit the floor.
    pub floor_hits: usize,
}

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
    project_scan(ranges_mm, 0.0, 0.0, 0.0, true, 0.0, None).points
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
    project_scan(
        ranges_mm,
        yaw_rate_rad_s,
        period_s,
        mount_yaw_deg,
        mirror,
        0.0,
        None,
    )
    .points
}

/// Projects one revolution into the floor plane with yaw deskew and per-scan
/// chassis tilt compensation.
///
/// The LiDAR sits at `(0, 0, mount_height_m)` in the chassis frame above the
/// wheel contact point, so a scan plane tilted by `attitude` rotates both the
/// beam and the sensor origin about the base. Each return is transformed by
/// `Ry(pitch) * Rx(-roll)` into the horizontal robot frame; returns whose
/// resulting height is at or below [`FLOOR_HIT_CLEARANCE_M`] are floor hits
/// and are counted and dropped instead of becoming phantom walls.
///
/// A zero/invalid `mount_height_m` or a missing/non-finite attitude disables
/// tilt compensation and leaves the old 2D conversion unchanged, so older runs
/// and stale IMU samples degrade safely.
#[allow(clippy::too_many_arguments)]
pub fn project_scan(
    ranges_mm: &[u16],
    yaw_rate_rad_s: f64,
    period_s: f64,
    mount_yaw_deg: f64,
    mirror: bool,
    mount_height_m: f64,
    attitude: Option<Attitude>,
) -> ProjectedScan {
    if ranges_mm.is_empty() {
        return ProjectedScan::default();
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
    let tilt = match attitude {
        Some(attitude)
            if attitude.is_finite() && mount_height_m.is_finite() && mount_height_m > 0.0 =>
        {
            Some((attitude, mount_height_m))
        }
        _ => None,
    };
    convert_ranges(
        ranges_mm,
        yaw_delta,
        mount_yaw_deg,
        mirror,
        tilt,
        FLOOR_HIT_CLEARANCE_M,
    )
}

fn convert_ranges(
    ranges_mm: &[u16],
    yaw_delta_rad: f64,
    mount_yaw_deg: f64,
    mirror: bool,
    tilt: Option<(Attitude, f64)>,
    floor_clearance_m: f64,
) -> ProjectedScan {
    let bins = ranges_mm.len();
    if bins == 0 {
        return ProjectedScan::default();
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
    let (pitch_sin, pitch_cos, roll_rh_sin, roll_rh_cos) = match tilt {
        Some((attitude, _)) => {
            // Positive chassis roll leans left; a right-handed rotation about
            // chassis +x leans right, so the roll angle is negated here.
            let (pitch_sin, pitch_cos) = attitude.pitch_rad.sin_cos();
            let (roll_rh_sin, roll_rh_cos) = (-attitude.roll_rad).sin_cos();
            (pitch_sin, pitch_cos, roll_rh_sin, roll_rh_cos)
        }
        None => (0.0, 1.0, 0.0, 1.0),
    };
    let mut points = Vec::with_capacity(bins);
    let mut floor_hits = 0usize;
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
        let (angle_sin, angle_cos) = angle.sin_cos();
        let range_m = f64::from(*range_mm) / 1000.0;
        if let Some((_, mount_height_m)) = tilt {
            let vx = range_m * angle_cos;
            let vy = range_m * angle_sin;
            let vz = mount_height_m;
            // Rx(-roll) then Ry(pitch): the chassis pitch axis is +y (left).
            let y1 = vy * roll_rh_cos - vz * roll_rh_sin;
            let z1 = vy * roll_rh_sin + vz * roll_rh_cos;
            let x2 = vx * pitch_cos + z1 * pitch_sin;
            let z2 = -vx * pitch_sin + z1 * pitch_cos;
            if z2 <= floor_clearance_m {
                floor_hits += 1;
                continue;
            }
            points.push(Point::new(x2, y1));
        } else {
            points.push(Point::new(range_m * angle_cos, range_m * angle_sin));
        }
    }
    ProjectedScan { points, floor_hits }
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

    #[test]
    fn level_attitude_and_missing_tilt_leave_points_unchanged() {
        let ranges = [1000, 0, 2000, 1500, 0, 1200, 1800, 900];
        let base = points_from_ranges(&ranges);
        let level = project_scan(&ranges, 0.0, 0.0, 0.0, true, 0.375, Some(Attitude::LEVEL));
        assert_eq!(level.floor_hits, 0);
        for (a, b) in base.iter().zip(&level.points) {
            assert!(a.distance_to(*b) < 1e-12);
        }
        let missing = project_scan(&ranges, 0.0, 0.0, 0.0, true, 0.375, None);
        assert_eq!(missing.points, base);
        let invalid = project_scan(
            &ranges,
            0.0,
            0.0,
            0.0,
            true,
            0.375,
            Some(Attitude {
                pitch_rad: f64::NAN,
                roll_rad: 0.1,
            }),
        );
        assert_eq!(invalid.points, base);
        let no_height = project_scan(
            &ranges,
            0.0,
            0.0,
            0.0,
            true,
            0.0,
            Some(Attitude {
                pitch_rad: 0.1,
                roll_rad: 0.0,
            }),
        );
        assert_eq!(no_height.points, base);
    }

    #[test]
    fn nose_down_pitch_drops_forward_floor_returns_only() {
        // Four bins: +x forward, +y left, -x back, -y right.
        let ranges = [5000, 0, 5000, 0];
        let pitch = 5.0f64.to_radians();
        let projected = project_scan(
            &ranges,
            0.0,
            0.0,
            0.0,
            true,
            0.375,
            Some(Attitude {
                pitch_rad: pitch,
                roll_rad: 0.0,
            }),
        );
        // Forward beam hits the floor at 0.375 / tan(5 deg) ~= 4.29 m, so the
        // 5 m return is a floor hit; the rear beam tilts up and survives.
        assert_eq!(projected.floor_hits, 1);
        assert_eq!(projected.points.len(), 1);
        let rear = projected.points[0];
        let expected_x = -5.0 * pitch.cos() + 0.375 * pitch.sin();
        let expected_z = 5.0 * pitch.sin() + 0.375 * pitch.cos();
        assert!(expected_z > FLOOR_HIT_CLEARANCE_M);
        assert!((rear.x_m - expected_x).abs() < 1e-9);
        assert!(rear.y_m.abs() < 1e-12);
    }

    #[test]
    fn forward_point_tracks_the_pitch_lever_arm() {
        let pitch = 5.0f64.to_radians();
        let projected = project_scan(
            &[1000, 0, 0, 0],
            0.0,
            0.0,
            0.0,
            true,
            0.375,
            Some(Attitude {
                pitch_rad: pitch,
                roll_rad: 0.0,
            }),
        );
        assert_eq!(projected.floor_hits, 0);
        assert_eq!(projected.points.len(), 1);
        let point = projected.points[0];
        let expected_x = 1.0 * pitch.cos() + 0.375 * pitch.sin();
        let expected_z = -pitch.sin() + 0.375 * pitch.cos();
        assert!(expected_z > FLOOR_HIT_CLEARANCE_M);
        assert!((point.x_m - expected_x).abs() < 1e-9);
    }

    #[test]
    fn roll_signs_drop_the_low_side_floor_returns() {
        let roll = 5.0f64.to_radians();
        // Bins 0..4: forward, left, rear, right. The side beams are 5 m out.
        let ranges = [0, 5000, 0, 5000];
        // Positive chassis roll leans left, so the left beam drops and the
        // right beam rises.
        let left_down = project_scan(
            &ranges,
            0.0,
            0.0,
            0.0,
            true,
            0.375,
            Some(Attitude {
                pitch_rad: 0.0,
                roll_rad: roll,
            }),
        );
        assert_eq!(left_down.floor_hits, 1);
        assert_eq!(left_down.points.len(), 1);
        assert!(left_down.points[0].y_m < 0.0);
        // A lean to the right is negative chassis roll: the right beam drops.
        let right_down = project_scan(
            &ranges,
            0.0,
            0.0,
            0.0,
            true,
            0.375,
            Some(Attitude {
                pitch_rad: 0.0,
                roll_rad: -roll,
            }),
        );
        assert_eq!(right_down.floor_hits, 1);
        assert_eq!(right_down.points.len(), 1);
        assert!(right_down.points[0].y_m > 0.0);
    }
}
