//! Differential-drive odometry: wheel positions in, planar pose out.
//!
//! Two inputs are available on the robot and they fail differently. Hall
//! positions are exact per wheel but drift when a wheel slips; the gyro is
//! immune to slip but drifts with its bias. The model therefore keeps distance
//! from the wheels and takes the heading from whichever source the caller
//! trusts for that step.

use core::f64::consts::PI;

use crate::geometry::{wrap, Pose};

/// Curvature below this is treated as a straight line. The arc formula loses
/// precision through cancellation once the radius is kilometres long, and a
/// near-zero turn with a real distance is an ordinary wheel-jitter case.
const STRAIGHT_EPSILON: f64 = 1e-6;

/// Wheel measurements needed to turn ticks into metres.
///
/// The fields are private so an unchecked zero or NaN cannot reach the
/// integrator: every value here divides something.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelGeometry {
    wheel_radius_m: f64,
    wheelbase_m: f64,
    ticks_per_rev: u32,
}

/// A geometry value that cannot be used for odometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryError {
    Radius,
    Wheelbase,
    Ticks,
}

impl WheelGeometry {
    pub fn new(
        wheel_radius_m: f64,
        wheelbase_m: f64,
        ticks_per_rev: u32,
    ) -> Result<Self, GeometryError> {
        if !(wheel_radius_m.is_finite() && wheel_radius_m > 0.0) {
            return Err(GeometryError::Radius);
        }
        if !(wheelbase_m.is_finite() && wheelbase_m > 0.0) {
            return Err(GeometryError::Wheelbase);
        }
        if ticks_per_rev == 0 {
            return Err(GeometryError::Ticks);
        }
        Ok(Self {
            wheel_radius_m,
            wheelbase_m,
            ticks_per_rev,
        })
    }

    pub fn wheel_radius_m(&self) -> f64 {
        self.wheel_radius_m
    }

    pub fn wheelbase_m(&self) -> f64 {
        self.wheelbase_m
    }

    pub fn ticks_per_rev(&self) -> u32 {
        self.ticks_per_rev
    }

    /// Straight-line distance one tick of one wheel covers.
    pub fn meters_per_tick(&self) -> f64 {
        2.0 * PI * self.wheel_radius_m / f64::from(self.ticks_per_rev)
    }
}

impl core::fmt::Display for GeometryError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            GeometryError::Radius => "wheel radius must be a positive, finite number",
            GeometryError::Wheelbase => "wheelbase must be a positive, finite number",
            GeometryError::Ticks => "ticks per revolution must be non-zero",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for GeometryError {}

/// Integrates wheel positions into a pose.
#[derive(Clone, Debug)]
pub struct Odometry {
    geometry: WheelGeometry,
    pose: Pose,
    path_m: f64,
}

impl Odometry {
    pub fn new(geometry: WheelGeometry) -> Self {
        Self {
            geometry,
            pose: Pose::ZERO,
            path_m: 0.0,
        }
    }

    pub fn geometry(&self) -> WheelGeometry {
        self.geometry
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Distance covered along the path, ignoring direction. The bench uses it
    /// to compare a straight run against a tape measure.
    pub fn path_m(&self) -> f64 {
        self.path_m
    }

    /// Moves the pose without touching the geometry, for a start marker or a
    /// relocalisation. The path counter restarts because the robot did not
    /// physically travel to the new pose.
    pub fn reset(&mut self, pose: Pose) {
        self.pose = pose;
        self.path_m = 0.0;
    }

    /// Differential drive: both distance and heading come from the wheel
    /// difference. Use this when the gyro is unavailable or distrusted.
    ///
    /// Positive ticks move a wheel forward. The caller negates a wheel whose
    /// mainboard reports the opposite sign, once, at the protocol edge.
    pub fn drive(&mut self, left_ticks: i64, right_ticks: i64) -> Pose {
        let per_tick = self.geometry.meters_per_tick();
        let left = left_ticks as f64 * per_tick;
        let right = right_ticks as f64 * per_tick;
        let distance = (left + right) / 2.0;
        let turn = (right - left) / self.geometry.wheelbase_m;
        let yaw = self.pose.yaw_rad;

        if turn.abs() < STRAIGHT_EPSILON {
            self.pose.x_m += distance * yaw.cos();
            self.pose.y_m += distance * yaw.sin();
        } else {
            // Exact arc: the robot moves along a circle of radius d / turn
            // around a point beside the wheelbase centre.
            let radius = distance / turn;
            self.pose.x_m += radius * ((yaw + turn).sin() - yaw.sin());
            self.pose.y_m -= radius * ((yaw + turn).cos() - yaw.cos());
        }
        self.pose.yaw_rad = wrap(yaw + turn);
        self.path_m += distance.abs();
        self.pose
    }

    /// Distance from the wheels, heading from the gyro.
    ///
    /// The translation uses the mean heading across the step, which is what a
    /// constant-rate turn does and is within a millimetre of the exact arc at
    /// the 50 ms mission period. Slip that fools the wheel difference cannot
    /// fool the gyro, so this is the mode the robot uses when the IMU is fresh.
    pub fn drive_with_yaw(
        &mut self,
        left_ticks: i64,
        right_ticks: i64,
        yaw_delta_rad: f64,
    ) -> Pose {
        let per_tick = self.geometry.meters_per_tick();
        let distance = (left_ticks as f64 + right_ticks as f64) / 2.0 * per_tick;
        let heading = self.pose.yaw_rad + yaw_delta_rad / 2.0;
        self.pose.x_m += distance * heading.cos();
        self.pose.y_m += distance * heading.sin();
        self.pose.yaw_rad = wrap(self.pose.yaw_rad + yaw_delta_rad);
        self.path_m += distance.abs();
        self.pose
    }
}

/// One wheel+gyro sample with the pose integrated up to its timestamp.
///
/// Odometry samples and LiDAR revolutions arrive on independent schedules, so
/// a scan timestamp falls between two samples rather than on one. Keeping the
/// sample list lets the mapper place each revolution at its own stamp instead
/// of at the stamp of the most recent odometry frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OdometrySample {
    pub stamp_ms: u64,
    pub left_ticks: i32,
    pub right_ticks: i32,
    /// Gyro yaw rate reported by this sample, radians per second CCW.
    pub yaw_rate_rad_s: f64,
    /// Pose integrated up to `stamp_ms`.
    pub pose: Pose,
}

/// Pose at `stamp_ms` along the step from `first` to `second`.
///
/// The whole-step pose in `second` already integrates wheel distance and yaw;
/// scaling both by the elapsed fraction keeps the model continuous at both
/// sample boundaries: fraction 0 is `first.pose`, fraction 1 is `second.pose`.
/// Fractions outside (0, 1) extrapolate at the step's constant velocity and
/// callers bound how far they extend.
pub fn pose_between(
    geometry: &WheelGeometry,
    first: &OdometrySample,
    second: &OdometrySample,
    stamp_ms: u64,
) -> Option<Pose> {
    let span_ms = second.stamp_ms.checked_sub(first.stamp_ms)?;
    if span_ms == 0 {
        return None;
    }
    let frac = (stamp_ms as f64 - first.stamp_ms as f64) / span_ms as f64;
    if !frac.is_finite() {
        return None;
    }
    let left = i64::from(second.left_ticks.wrapping_sub(first.left_ticks)) as f64;
    let right = i64::from(second.right_ticks.wrapping_sub(first.right_ticks)) as f64;
    let distance = (left + right) / 2.0 * geometry.meters_per_tick() * frac;
    let yaw_step = wrap(second.pose.yaw_rad - first.pose.yaw_rad);
    let yaw_delta = yaw_step * frac;
    let heading = first.pose.yaw_rad + yaw_delta / 2.0;
    let pose = Pose {
        x_m: first.pose.x_m + distance * heading.cos(),
        y_m: first.pose.y_m + distance * heading.sin(),
        yaw_rad: wrap(first.pose.yaw_rad + yaw_delta),
    };
    pose.is_finite().then_some(pose)
}

/// Gyro yaw rate at `stamp_ms`, linearly interpolated between two samples and
/// clamped outside their timestamps.
pub fn yaw_rate_between(
    first: &OdometrySample,
    second: &OdometrySample,
    stamp_ms: u64,
) -> Option<f64> {
    let span_ms = second.stamp_ms.checked_sub(first.stamp_ms)?;
    if span_ms == 0 || !first.yaw_rate_rad_s.is_finite() || !second.yaw_rate_rad_s.is_finite() {
        return None;
    }
    let frac = ((stamp_ms as f64 - first.stamp_ms as f64) / span_ms as f64).clamp(0.0, 1.0);
    Some(first.yaw_rate_rad_s + (second.yaw_rate_rad_s - first.yaw_rate_rad_s) * frac)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;

    fn geometry() -> WheelGeometry {
        WheelGeometry::new(0.0825, 0.4, 1024).expect("test geometry")
    }

    fn per_tick() -> f64 {
        geometry().meters_per_tick()
    }

    #[test]
    fn a_straight_run_moves_only_along_x() {
        let mut odometry = Odometry::new(geometry());
        let pose = odometry.drive(1000, 1000);
        let distance = 1000.0 * per_tick();

        assert!((pose.x_m - distance).abs() < 1e-9);
        assert!(pose.y_m.abs() < 1e-12);
        assert!(pose.yaw_rad.abs() < 1e-12);
        assert!((odometry.path_m() - distance).abs() < 1e-9);
    }

    #[test]
    fn reverse_ticks_move_backwards() {
        let mut odometry = Odometry::new(geometry());
        let pose = odometry.drive(-1000, -1000);

        assert!((pose.x_m + 1000.0 * per_tick()).abs() < 1e-9);
        assert!((odometry.path_m() - 1000.0 * per_tick()).abs() < 1e-9);
    }

    #[test]
    fn an_opposite_pair_spins_without_moving() {
        let mut odometry = Odometry::new(geometry());
        let expected = (2.0 * 500.0 * per_tick()) / geometry().wheelbase_m();
        let pose = odometry.drive(-500, 500);

        assert!(pose.x_m.abs() < 1e-12);
        assert!(pose.y_m.abs() < 1e-12);
        assert!((pose.yaw_rad - expected).abs() < 1e-9);
    }

    #[test]
    fn an_arc_ends_on_its_own_circle() {
        let mut odometry = Odometry::new(geometry());
        let (left_ticks, right_ticks) = (1000_i64, 2242_i64);
        let left = left_ticks as f64 * per_tick();
        let right = right_ticks as f64 * per_tick();
        let distance = (left + right) / 2.0;
        let turn = (right - left) / geometry().wheelbase_m();
        let radius = distance / turn;

        let pose = odometry.drive(left_ticks, right_ticks);

        assert!((pose.yaw_rad - turn).abs() < 1e-9);
        // A left turn of `turn` from the origin ends at
        // (r sin turn, r (1 - cos turn)); the chord is 2 r sin(turn / 2).
        assert!((pose.x_m - radius * turn.sin()).abs() < 1e-9);
        assert!((pose.y_m - radius * (1.0 - turn.cos())).abs() < 1e-9);
        let chord = (pose.x_m * pose.x_m + pose.y_m * pose.y_m).sqrt();
        assert!((chord - 2.0 * radius * (turn / 2.0).sin()).abs() < 1e-9);
    }

    #[test]
    fn a_gyro_heading_steers_the_translation() {
        let mut odometry = Odometry::new(geometry());
        let distance = 500.0 * per_tick();
        let pose = odometry.drive_with_yaw(500, 500, PI / 2.0);

        assert!((pose.x_m - distance / 2.0_f64.sqrt()).abs() < 1e-9);
        assert!((pose.y_m - distance / 2.0_f64.sqrt()).abs() < 1e-9);
        assert!((pose.yaw_rad - PI / 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_gyro_turn_without_ticks_does_not_translate() {
        let mut odometry = Odometry::new(geometry());
        let pose = odometry.drive_with_yaw(0, 0, -0.75);

        assert_eq!(pose.x_m, 0.0);
        assert_eq!(pose.y_m, 0.0);
        assert!((pose.yaw_rad + 0.75).abs() < 1e-12);
        assert_eq!(odometry.path_m(), 0.0);
    }

    #[test]
    fn yaw_stays_wrapped_after_more_than_a_turn() {
        let mut odometry = Odometry::new(geometry());
        let pose = odometry.drive_with_yaw(0, 0, 3.0 * PI / 2.0);

        assert!((pose.yaw_rad + PI / 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_reset_keeps_the_geometry_and_clears_the_path() {
        let mut odometry = Odometry::new(geometry());
        odometry.drive(100, 100);
        odometry.reset(Pose {
            x_m: 1.0,
            y_m: 2.0,
            yaw_rad: 0.5,
        });

        assert_eq!(
            odometry.pose(),
            Pose {
                x_m: 1.0,
                y_m: 2.0,
                yaw_rad: 0.5
            }
        );
        assert_eq!(odometry.path_m(), 0.0);
        assert_eq!(odometry.geometry(), geometry());
    }

    #[test]
    fn unusable_geometry_is_refused() {
        assert_eq!(
            WheelGeometry::new(0.0, 0.4, 1024),
            Err(GeometryError::Radius)
        );
        assert_eq!(
            WheelGeometry::new(f64::NAN, 0.4, 1024),
            Err(GeometryError::Radius)
        );
        assert_eq!(
            WheelGeometry::new(0.0825, 0.0, 1024),
            Err(GeometryError::Wheelbase)
        );
        assert_eq!(
            WheelGeometry::new(0.0825, 0.4, 0),
            Err(GeometryError::Ticks)
        );
    }

    fn sample_pair() -> (OdometrySample, OdometrySample) {
        let geometry = geometry();
        let first = OdometrySample {
            stamp_ms: 0,
            left_ticks: 0,
            right_ticks: 0,
            yaw_rate_rad_s: 0.0,
            pose: Pose::ZERO,
        };
        let mut odometry = Odometry::new(geometry);
        let ticks = (1.0 / geometry.meters_per_tick()).round() as i64;
        let second_pose = odometry.drive_with_yaw(ticks, ticks, 0.2);
        let second = OdometrySample {
            stamp_ms: 100,
            left_ticks: ticks as i32,
            right_ticks: ticks as i32,
            yaw_rate_rad_s: 2.0,
            pose: second_pose,
        };
        (first, second)
    }

    #[test]
    fn a_fractional_step_sits_between_the_two_samples() {
        let geometry = geometry();
        let (first, second) = sample_pair();
        let distance = f64::from(second.left_ticks - first.left_ticks) * geometry.meters_per_tick();
        let mid = pose_between(&geometry, &first, &second, 50).expect("mid pose");
        let expected = Pose {
            x_m: 0.5 * distance * 0.05_f64.cos(),
            y_m: 0.5 * distance * 0.05_f64.sin(),
            yaw_rad: 0.1,
        };
        assert!((mid.x_m - expected.x_m).abs() < 1e-12);
        assert!((mid.y_m - expected.y_m).abs() < 1e-12);
        assert!((mid.yaw_rad - expected.yaw_rad).abs() < 1e-12);
        let end = pose_between(&geometry, &first, &second, 100).expect("end pose");
        assert!((end.x_m - second.pose.x_m).abs() < 1e-12);
        assert!((end.y_m - second.pose.y_m).abs() < 1e-12);
        assert!((end.yaw_rad - second.pose.yaw_rad).abs() < 1e-12);
        assert_eq!(
            pose_between(&geometry, &first, &second, 100),
            Some(second.pose)
        );
    }

    #[test]
    fn a_fraction_retained_past_the_second_sample_extrapolates() {
        let geometry = geometry();
        let (first, second) = sample_pair();
        let distance = f64::from(second.left_ticks - first.left_ticks) * geometry.meters_per_tick();
        let beyond = pose_between(&geometry, &first, &second, 150).expect("extrapolated");
        assert!((beyond.x_m - 1.5 * distance * 0.15_f64.cos()).abs() < 1e-12);
        assert!((beyond.y_m - 1.5 * distance * 0.15_f64.sin()).abs() < 1e-12);
        assert!((beyond.yaw_rad - 0.3).abs() < 1e-12);
        assert!(pose_between(&geometry, &first, &first, 50).is_none());
    }

    #[test]
    fn gyro_rate_interpolates_and_clamps_between_samples() {
        let (first, second) = sample_pair();
        assert_eq!(yaw_rate_between(&first, &second, 0), Some(0.0));
        assert_eq!(yaw_rate_between(&first, &second, 100), Some(2.0));
        assert!((yaw_rate_between(&first, &second, 25).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(yaw_rate_between(&first, &second, 500), Some(2.0));
        assert_eq!(yaw_rate_between(&first, &first, 50), None);
    }
}
