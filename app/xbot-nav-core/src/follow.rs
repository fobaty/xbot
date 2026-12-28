//! Path following with pure pursuit.
//!
//! The follower turns a planned path and the current pose into wheel speeds.
//! It looks ahead along the path, steers at the lookahead point with the
//! classic pure-pursuit curvature `2 sin(a) / L`, and slows for a large heading
//! error and near the goal. When the target is behind the robot it rotates in
//! place instead of driving a wide arc, because a differential chassis can.
//!
//! Wheel speeds are metres per second at the wheel, positive forward, and yaw
//! is counter-clockwise, matching the odometry model and `docs/navigation.md`.
//! The follower never arms, never raises a limit and owns no clock: the
//! supervisor runs it at the control rate and turns any error into zero motion.

use core::f64::consts::FRAC_PI_2;

use crate::geometry::{Point, Pose};
use crate::plan::Path;

/// Tuning for the follower. These are algorithm defaults, not robot numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FollowConfig {
    /// Distance ahead on the path that the controller steers at.
    pub lookahead_m: f64,
    /// Forward speed and wheel authority while driving.
    pub drive_mps: f64,
    /// Minimum forward wheel speed while driving, above static-friction breakaway.
    pub min_drive_mps: f64,
    /// Wheel speed while turning in place.
    pub turn_mps: f64,
    /// Distance to the goal at which the follower reports arrival.
    pub arrival_m: f64,
}

impl Default for FollowConfig {
    fn default() -> Self {
        Self {
            lookahead_m: 0.4,
            drive_mps: 0.30,
            min_drive_mps: 0.15,
            turn_mps: 0.15,
            arrival_m: 0.05,
        }
    }
}

impl FollowConfig {
    fn validate(&self) -> Result<(), FollowError> {
        let values = [
            self.lookahead_m,
            self.drive_mps,
            self.min_drive_mps,
            self.turn_mps,
            self.arrival_m,
        ];
        let positive = values.iter().all(|value| value.is_finite() && *value > 0.0);
        if !positive || self.min_drive_mps > self.drive_mps {
            return Err(FollowError::Config);
        }
        Ok(())
    }
}

/// A follower that cannot be built or a command that cannot be computed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FollowError {
    /// A wheelbase, a config value or their combination is unusable.
    Config,
    /// The pose is not finite.
    Pose,
    /// The path holds a non-finite point.
    Path,
}

impl core::fmt::Display for FollowError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            FollowError::Config => "follower configuration is unusable",
            FollowError::Pose => "pose must be finite",
            FollowError::Path => "path holds a non-finite point",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for FollowError {}

/// What the follower is doing this tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FollowMode {
    /// The robot is at the goal; both wheel speeds are zero.
    Arrived,
    /// The lookahead target is behind the robot; it turns in place.
    Rotate,
    /// The robot follows the path.
    Drive,
}

/// Wheel speeds for one control tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FollowOutput {
    pub mode: FollowMode,
    /// Left wheel speed, metres per second, positive forward.
    pub left_mps: f64,
    /// Right wheel speed, metres per second, positive forward.
    pub right_mps: f64,
}

impl FollowOutput {
    fn stopped(mode: FollowMode) -> Self {
        Self {
            mode,
            left_mps: 0.0,
            right_mps: 0.0,
        }
    }
}

/// Pure-pursuit controller bound to one chassis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Follower {
    wheelbase_m: f64,
    config: FollowConfig,
}

impl Follower {
    pub fn new(wheelbase_m: f64, config: FollowConfig) -> Result<Self, FollowError> {
        if !(wheelbase_m.is_finite() && wheelbase_m > 0.0) {
            return Err(FollowError::Config);
        }
        config.validate()?;
        Ok(Self {
            wheelbase_m,
            config,
        })
    }

    pub fn config(&self) -> FollowConfig {
        self.config
    }

    /// Wheel speeds for the current tick.
    ///
    /// The path is the planner's output: first point at the pose it was planned
    /// from, last point at the goal. A pose off the path is projected onto it,
    /// so the follower pulls back to the path instead of chasing a stale point.
    pub fn command(&self, path: &Path, pose: Pose) -> Result<FollowOutput, FollowError> {
        if !pose.is_finite() {
            return Err(FollowError::Pose);
        }
        let points = path.points();
        if points.iter().any(|point| !point.is_finite()) {
            return Err(FollowError::Path);
        }

        let goal = *points.last().expect("a path is never empty");
        let goal_pose = Pose {
            x_m: goal.x_m,
            y_m: goal.y_m,
            yaw_rad: 0.0,
        };
        if pose.distance_to(&goal_pose) <= self.config.arrival_m {
            return Ok(FollowOutput::stopped(FollowMode::Arrived));
        }

        let (along_m, remaining_m) = project(points, pose);
        let target = target_at(points, along_m + self.config.lookahead_m);
        let local = pose.inverse_transform(target);
        let alpha = local.y_m.atan2(local.x_m);

        if alpha.abs() >= FRAC_PI_2 {
            let direction = alpha.signum();
            return Ok(FollowOutput {
                mode: FollowMode::Rotate,
                left_mps: -self.config.turn_mps * direction,
                right_mps: self.config.turn_mps * direction,
            });
        }

        // Pure pursuit: curvature from the chord to the lookahead point.
        let chord = local.x_m.hypot(local.y_m).max(f64::MIN_POSITIVE);
        let curvature = 2.0 * alpha.sin() / chord;
        // Slow down for a heading error and for the last lookahead to the goal.
        // The floor stays above the floor static-friction breakaway; dropping
        // to a crawl makes the P-only speed loop command too little lean to
        // restart the wheels.
        let heading_scale = (1.0 - alpha.abs() / FRAC_PI_2).clamp(0.25, 1.0);
        let approach_scale = (remaining_m / self.config.lookahead_m).clamp(0.2, 1.0);
        let speed =
            (self.config.drive_mps * heading_scale * approach_scale).max(self.config.min_drive_mps);
        let yaw_rate = speed * curvature;

        let half = self.wheelbase_m / 2.0;
        let left = speed - yaw_rate * half;
        let right = speed + yaw_rate * half;
        // Keep the commanded ratio but never ask for more than the drive
        // authority: an inner wheel can run backwards, rolling the robot
        // tighter, which is what a differential chassis does best.
        let peak = left.abs().max(right.abs());
        let (left, right) = if peak > self.config.drive_mps {
            let scale = self.config.drive_mps / peak;
            (left * scale, right * scale)
        } else {
            (left, right)
        };

        Ok(FollowOutput {
            mode: FollowMode::Drive,
            left_mps: left,
            right_mps: right,
        })
    }
}

/// Arc length of the nearest point on the path and the distance left to the
/// goal, both measured along the path.
fn project(points: &[Point], pose: Pose) -> (f64, f64) {
    if points.len() == 1 {
        return (0.0, 0.0);
    }

    let mut segment_start = 0.0;
    let mut best = (f64::INFINITY, 0.0);
    for pair in points.windows(2) {
        let (start, end) = (pair[0], pair[1]);
        let length = start.distance_to(end);
        let (closest_along, distance) = project_onto(start, end, pose);
        if distance < best.0 {
            best = (distance, segment_start + closest_along);
        }
        segment_start += length;
    }
    (best.1, (segment_start - best.1).max(0.0))
}

fn project_onto(start: Point, end: Point, pose: Pose) -> (f64, f64) {
    let dx = end.x_m - start.x_m;
    let dy = end.y_m - start.y_m;
    let length_squared = dx * dx + dy * dy;
    if length_squared <= f64::MIN_POSITIVE {
        return (0.0, start.distance_to(Point::new(pose.x_m, pose.y_m)));
    }
    let along = ((pose.x_m - start.x_m) * dx + (pose.y_m - start.y_m) * dy) / length_squared;
    let along = along.clamp(0.0, 1.0);
    let point = Point::new(start.x_m + dx * along, start.y_m + dy * along);
    (
        along * length_squared.sqrt(),
        point.distance_to(Point::new(pose.x_m, pose.y_m)),
    )
}

/// The point at `distance` along the path, clamped to the goal.
fn target_at(points: &[Point], distance: f64) -> Point {
    let mut travelled = 0.0;
    for pair in points.windows(2) {
        let (start, end) = (pair[0], pair[1]);
        let length = start.distance_to(end);
        if travelled + length >= distance {
            let t = if length > 0.0 {
                ((distance - travelled) / length).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return Point::new(
                start.x_m + (end.x_m - start.x_m) * t,
                start.y_m + (end.y_m - start.y_m) * t,
            );
        }
        travelled += length;
    }
    *points.last().expect("a path is never empty")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plan::plan_path;
    use crate::{
        plan::PlanConfig, CellState, GridSpec, MapConfig, OccupancyMap, Point, WheelGeometry,
    };

    const RESOLUTION_M: f64 = 0.1;
    const WHEELBASE_M: f64 = 0.5;
    const STEP_S: f64 = 0.05;

    fn room(width: usize, height: usize) -> OccupancyMap {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, width, height).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        for x in 0..width {
            map.set_cell_state(x, 0, CellState::Occupied);
            map.set_cell_state(x, height - 1, CellState::Occupied);
        }
        for y in 0..height {
            map.set_cell_state(0, y, CellState::Occupied);
            map.set_cell_state(width - 1, y, CellState::Occupied);
        }
        for y in 1..height - 1 {
            for x in 1..width - 1 {
                map.set_cell_state(x, y, CellState::Free);
            }
        }
        map
    }

    fn pose(x_m: f64, y_m: f64, yaw_rad: f64) -> Pose {
        Pose { x_m, y_m, yaw_rad }
    }

    fn follower() -> Follower {
        Follower::new(WHEELBASE_M, FollowConfig::default()).expect("follower")
    }

    /// One exact-arc step with the odometry model, at the control period.
    fn drive(pose: &mut Pose, left: f64, right: f64) {
        let distance = (left + right) / 2.0 * STEP_S;
        let turn = (right - left) / WHEELBASE_M * STEP_S;
        if turn.abs() < 1e-12 {
            pose.x_m += distance * pose.yaw_rad.cos();
            pose.y_m += distance * pose.yaw_rad.sin();
        } else {
            let radius = distance / turn;
            pose.x_m += radius * ((pose.yaw_rad + turn).sin() - pose.yaw_rad.sin());
            pose.y_m -= radius * ((pose.yaw_rad + turn).cos() - pose.yaw_rad.cos());
            pose.yaw_rad += turn;
        }
    }

    #[test]
    fn a_straight_path_is_driven_to_the_goal() {
        let map = room(60, 30);
        let path = plan_path(
            &map,
            pose(0.5, 1.5, 0.0),
            Point::new(5.5, 1.5),
            PlanConfig::default(),
        )
        .expect("plan");

        let mut robot = pose(0.5, 1.5, 0.0);
        let mut mode = FollowMode::Drive;
        for _ in 0..1200 {
            let output = follower().command(&path, robot).expect("command");
            mode = output.mode;
            if mode == FollowMode::Arrived {
                break;
            }
            drive(&mut robot, output.left_mps, output.right_mps);
            assert_ne!(
                map.state(Point::new(robot.x_m, robot.y_m)),
                Some(CellState::Occupied),
                "{robot:?}"
            );
        }

        assert_eq!(mode, FollowMode::Arrived, "{robot:?}");
        assert!(robot.distance_to(&pose(5.5, 1.5, 0.0)) <= 0.08, "{robot:?}");
    }

    #[test]
    fn a_path_around_a_wall_is_followed_without_touching_it() {
        let mut map = room(60, 30);
        for y in 1..=18 {
            for x in 24..=30 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        let start = pose(0.5, 0.9, 0.0);
        let goal = Point::new(5.5, 0.9);
        let path = plan_path(
            &map,
            start,
            goal,
            PlanConfig {
                allow_unknown: false,
                min_clearance_m: 0.15,
            },
        )
        .expect("plan");

        let mut robot = start;
        let mut mode = FollowMode::Drive;
        let mut steps = 0;
        while steps < 2000 {
            let output = follower().command(&path, robot).expect("command");
            mode = output.mode;
            if mode == FollowMode::Arrived {
                break;
            }
            drive(&mut robot, output.left_mps, output.right_mps);
            assert_ne!(
                map.state(Point::new(robot.x_m, robot.y_m)),
                Some(CellState::Occupied),
                "step {steps}: {robot:?}"
            );
            steps += 1;
        }

        assert_eq!(mode, FollowMode::Arrived, "{robot:?}");
        assert!(
            robot.distance_to(&Pose {
                x_m: goal.x_m,
                y_m: goal.y_m,
                yaw_rad: 0.0,
            }) <= 0.08,
            "{robot:?}"
        );
    }

    #[test]
    fn a_target_behind_the_robot_turns_in_place() {
        let map = room(40, 30);
        let robot = pose(3.0, 1.5, 0.0);
        let path =
            plan_path(&map, robot, Point::new(0.5, 1.5), PlanConfig::default()).expect("plan");

        let output = follower().command(&path, robot).expect("command");

        assert_eq!(output.mode, FollowMode::Rotate);
        assert!(output.left_mps < 0.0 && output.right_mps > 0.0);
        assert!((output.left_mps + output.right_mps).abs() < 1e-12);
    }

    #[test]
    fn the_follower_stops_at_the_goal() {
        let map = room(30, 30);
        let robot = pose(1.5, 1.5, 0.7);
        let path =
            plan_path(&map, robot, Point::new(1.54, 1.5), PlanConfig::default()).expect("plan");

        let output = follower().command(&path, robot).expect("command");

        assert_eq!(output.mode, FollowMode::Arrived);
        assert_eq!((output.left_mps, output.right_mps), (0.0, 0.0));
    }

    #[test]
    fn slowdown_never_drops_below_the_breakaway_floor() {
        let map = room(60, 30);
        let path = plan_path(
            &map,
            pose(0.5, 1.5, 0.0),
            Point::new(5.5, 1.5),
            PlanConfig::default(),
        )
        .expect("plan");
        let config = FollowConfig {
            lookahead_m: 0.35,
            drive_mps: 0.36,
            min_drive_mps: 0.30,
            turn_mps: 0.25,
            arrival_m: 0.08,
        };
        let follower = Follower::new(WHEELBASE_M, config).expect("follower");
        // Inside the approach slowdown and with a heading error, the follower
        // must still ask for the floor speed instead of a crawl.
        let robot = pose(5.25, 1.5, 0.1);
        let output = follower.command(&path, robot).expect("command");
        assert_eq!(output.mode, FollowMode::Drive);
        let average = (output.left_mps + output.right_mps) / 2.0;
        assert!((average - config.min_drive_mps).abs() < 1e-12, "{output:?}");
        assert!(
            output.left_mps > 0.0 && output.right_mps > 0.0,
            "{output:?}"
        );
    }

    #[test]
    fn unusable_inputs_are_refused() {
        assert_eq!(
            Follower::new(0.0, FollowConfig::default()),
            Err(FollowError::Config)
        );
        assert_eq!(
            Follower::new(
                WHEELBASE_M,
                FollowConfig {
                    lookahead_m: f64::NAN,
                    ..FollowConfig::default()
                }
            ),
            Err(FollowError::Config)
        );
        assert_eq!(
            Follower::new(
                WHEELBASE_M,
                FollowConfig {
                    drive_mps: 0.3,
                    min_drive_mps: 0.31,
                    ..FollowConfig::default()
                }
            ),
            Err(FollowError::Config)
        );

        let map = room(30, 30);
        let path = plan_path(
            &map,
            pose(1.5, 1.5, 0.0),
            Point::new(2.5, 1.5),
            PlanConfig::default(),
        )
        .expect("plan");
        assert_eq!(
            follower().command(&path, pose(f64::INFINITY, 1.5, 0.0)),
            Err(FollowError::Pose)
        );
    }

    #[test]
    fn the_odometry_model_agrees_on_the_wheel_signs() {
        // Positive wheel speeds must move the pose the same way the follower's
        // forward direction does, or every path would be driven mirrored.
        let geometry = WheelGeometry::new(0.08, WHEELBASE_M, 1000).expect("geometry");
        let mut odometry = crate::Odometry::new(geometry);
        let ticks = 1000_i64;
        let expected = ticks as f64 * geometry.meters_per_tick();
        let after = odometry.drive(ticks, ticks);
        assert!((after.x_m - expected).abs() < 1e-12);
        let mut robot = pose(0.0, 0.0, 0.0);
        drive(&mut robot, 0.2, 0.2);
        assert!(robot.x_m > 0.0);
    }
}
