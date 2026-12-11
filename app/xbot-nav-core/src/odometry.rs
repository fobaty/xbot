//! Differential-drive odometry: wheel positions in, planar pose out.
//!
//! Two inputs are available on the robot and they fail differently. Hall
//! positions are exact per wheel but drift when a wheel slips; the gyro is
//! immune to slip but drifts with its bias. The model therefore keeps distance
//! from the wheels and takes the heading from whichever source the caller
//! trusts for that step.

use core::f64::consts::PI;

/// Curvature below this is treated as a straight line. The arc formula loses
/// precision through cancellation once the radius is kilometres long, and a
/// near-zero turn with a real distance is an ordinary wheel-jitter case.
const STRAIGHT_EPSILON: f64 = 1e-6;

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
}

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

/// Keeps yaw small enough that long runs do not lose precision to large
/// angles; the wrapped value is the same heading.
fn wrap(yaw: f64) -> f64 {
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
}
