//! Builds an occupancy map from a recorded run.
//!
//! Mapping is a separate pass from navigation: record a slow drive with
//! `[recording] enabled = true`, then map the file on the Pi or on a workstation
//! and point `mission.toml [navigation] map` at the result.

use std::env;
use std::fs::{self, File};
use std::io::{BufReader, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use xbot_map::{Replay, ReplayConfig, ReplayMode};
use xbot_nav_core::{plan_path, GridSpec, MapConfig, OccupancyMap, PlanConfig, Point, Pose};
use xbot_record::{Reader, Record};

const USAGE: &str = "\
usage: xbot-map <run.jsonl> <out.map> [options]

  --origin X Y       lower-left corner of the grid in metres (default -10 -10)
  --cells W H        grid size in cells (default 800 800)
  --resolution M     cell size in metres (default 0.025)
  --start X Y YAW    pose at the start of the run, yaw in degrees
  --matched          wheel + gyro odometry corrected by scan matching
  --handheld         match scans when wheel odometry is unavailable
  --stationary       integrate every scan at the start pose (one fixed point)
  --goal X Y         after mapping, plan from the end pose to this goal
  --clearance M      distance the checked path must keep from a wall (default 0;
                     pass robot.toml [navigation] clearance_m for a real check)

By default the pose is recomputed from the recorded wheel positions and gyro
rate. The run must then carry the wheel geometry in its meta line; a recording
made before the bench calibration can be read but cannot be mapped. --matched
uses the same odometry as the prior and corrects it against the last keyframe,
falling back to the odometry pose when a scan match is weak. --handheld and
--stationary are bench modes for an uncalibrated rig and need no wheel
geometry; they ignore recorded odometry.

The goal check reports what the planner in the robot would do with this map: the
same code, the same rules, the same pose the run ended at. A refused goal is an
error, so a scripted check fails before the wheels move.
";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("xbot-map: {message}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let Some(options) = Options::parse(&arguments)? else {
        print!("{USAGE}");
        return Ok(());
    };

    let file = File::open(&options.run)
        .map_err(|error| format!("cannot open {}: {error}", options.run.display()))?;
    let mut reader = Reader::new(BufReader::new(file));
    let mut replay = None;
    let mut line = 0u64;

    while let Some(record) = reader.next_record() {
        line += 1;
        let record =
            record.map_err(|error| format!("{} line {line}: {error}", options.run.display()))?;
        match record {
            Record::Meta { scan, odom, .. } => {
                let config = ReplayConfig {
                    grid: options.grid,
                    map: MapConfig::default(),
                    start: options.start,
                    mode: options.mode,
                };
                replay =
                    Some(Replay::new(scan, odom, config).map_err(|error| {
                        format!("{} line {line}: {error}", options.run.display())
                    })?);
            }
            record => {
                let replay = replay
                    .as_mut()
                    .ok_or("the recording starts without a meta line")?;
                replay
                    .push(&record)
                    .map_err(|error| format!("{} line {line}: {error}", options.run.display()))?;
            }
        }
    }

    let Some(replay) = replay else {
        return Err("the recording is empty".to_owned());
    };
    let (map, stats) = replay
        .finish()
        .map_err(|error| format!("{}: {error}", options.run.display()))?;
    if stats.scans == 0 {
        return Err("the recording contains no complete scans".to_owned());
    }

    let bytes = map.encode();
    // Decode before writing: a map that cannot be read back must not replace a
    // working file.
    OccupancyMap::decode(&bytes).map_err(|error| format!("encoded map is invalid: {error}"))?;
    fs::write(&options.out, &bytes)
        .map_err(|error| format!("cannot write {}: {error}", options.out.display()))?;

    let counts = map.counts();
    let spec = map.spec();
    println!(
        "{}: {} scans ({} skipped), {} wheel samples ({} rejected), {} rays",
        options.out.display(),
        stats.scans,
        stats.skipped_scans,
        stats.odom_samples,
        stats.rejected_steps,
        stats.rays
    );
    println!(
        "grid {} x {} at {:.3} m from ({:.2}, {:.2}); {} occupied, {} free, {} unknown",
        spec.width(),
        spec.height(),
        spec.resolution_m(),
        spec.origin().x_m,
        spec.origin().y_m,
        counts.occupied,
        counts.free,
        counts.unknown
    );
    println!(
        "pose at end: ({:.3}, {:.3}) m, {:.1} deg",
        stats.pose.x_m,
        stats.pose.y_m,
        stats.pose.yaw_rad.to_degrees()
    );
    if stats.matched_scans > 0 || stats.rejected_matches > 0 {
        println!(
            "scan tracking: {} matched, {} rejected against mapped walls",
            stats.matched_scans, stats.rejected_matches
        );
    }
    if stats.loop_closures > 0 {
        println!(
            "loop closure: {} closures across {} keyframes, {} pose-graph iterations, max correction {:.3} m / {:.1} deg",
            stats.loop_closures,
            stats.keyframes,
            stats.graph_iterations,
            stats.graph_correction_m,
            stats.graph_correction_rad.to_degrees()
        );
    }
    if stats.outside > 0 {
        println!(
            "{} beams ended outside the grid; widen --origin/--cells if the map is cut off",
            stats.outside
        );
    }
    if stats.height_cells > 0 {
        let range = match (stats.height_min_m, stats.height_max_m) {
            (Some(min_m), Some(max_m)) => format!(", range {min_m:.2}..{max_m:.2} m"),
            _ => String::new(),
        };
        println!(
            "height evidence: {} cells, {} of {} layers used{}",
            stats.height_cells,
            stats.height_layers,
            xbot_nav_core::HEIGHT_LAYER_COUNT,
            range
        );
    } else {
        println!("height evidence: none (recording lacks attitude or LiDAR mount height)");
    }
    let voxels = map.voxel_count();
    if voxels > 0 {
        println!(
            "3D evidence: {} repeated voxels at {:.0} cm",
            voxels,
            xbot_nav_core::VOXEL_RESOLUTION_M * 100.0
        );
    }
    check_goal(&map, &options, stats.pose)?;
    std::io::stdout()
        .flush()
        .map_err(|error| format!("cannot flush stdout: {error}"))
}

/// Plans the requested goal on the finished map from the pose the run ended at.
///
/// The map is already on disk when this runs, so a refusal cannot destroy the
/// mapping result; it fails the command instead, which is what a pre-run check
/// is for.
fn check_goal(map: &OccupancyMap, options: &Options, from: Pose) -> Result<(), String> {
    let Some(goal) = options.goal else {
        return Ok(());
    };
    let config = PlanConfig {
        allow_unknown: false,
        min_clearance_m: options.clearance_m,
    };
    match plan_path(map, from, goal, config) {
        Ok(path) => {
            println!(
                "goal ({:.2}, {:.2}) m from the end pose: reachable, {:.2} m, {} waypoints",
                goal.x_m,
                goal.y_m,
                path.length_m(),
                path.points().len()
            );
            Ok(())
        }
        Err(error) => Err(format!(
            "map written to {}, but the goal ({:.2}, {:.2}) m is refused: {error}",
            options.out.display(),
            goal.x_m,
            goal.y_m
        )),
    }
}

/// Parsed command line. `None` means `--help` was requested.
#[derive(Clone, Debug, PartialEq)]
struct Options {
    run: PathBuf,
    out: PathBuf,
    grid: GridSpec,
    start: Pose,
    mode: ReplayMode,
    goal: Option<Point>,
    clearance_m: f64,
}

impl Options {
    fn parse(arguments: &[String]) -> Result<Option<Self>, String> {
        let mut positional = Vec::new();
        let mut origin = Point::new(-10.0, -10.0);
        let mut cells = (800usize, 800usize);
        let mut resolution = 0.025;
        let mut start = (0.0, 0.0, 0.0);
        let mut matched = false;
        let mut handheld = false;
        let mut stationary = false;
        let mut goal = None;
        let mut clearance = 0.0;

        let mut index = 0;
        while index < arguments.len() {
            let argument = arguments[index].as_str();
            match argument {
                "--help" | "-h" => return Ok(None),
                "--origin" => {
                    let (x, y) = pair(arguments, index, "--origin")?;
                    origin = Point::new(x, y);
                    index += 2;
                }
                "--cells" => {
                    let (width, height) = pair(arguments, index, "--cells")?;
                    let width = cells_value(width, "--cells width")?;
                    let height = cells_value(height, "--cells height")?;
                    cells = (width, height);
                    index += 2;
                }
                "--resolution" => {
                    resolution = value(arguments, index, "--resolution")?;
                    index += 1;
                }
                "--start" => {
                    if index + 3 >= arguments.len() {
                        return Err("--start needs X Y and yaw in degrees".to_owned());
                    }
                    let x = number(&arguments[index + 1], "--start x")?;
                    let y = number(&arguments[index + 2], "--start y")?;
                    let yaw = number(&arguments[index + 3], "--start yaw")?;
                    start = (x, y, yaw);
                    index += 3;
                }
                "--matched" => matched = true,
                "--handheld" => handheld = true,
                "--stationary" => stationary = true,
                "--goal" => {
                    let (x, y) = pair(arguments, index, "--goal")?;
                    goal = Some(Point::new(x, y));
                    index += 2;
                }
                "--clearance" => {
                    clearance = value(arguments, index, "--clearance")?;
                    if clearance < 0.0 {
                        return Err("--clearance must not be negative".to_owned());
                    }
                    index += 1;
                }
                other if other.starts_with('-') => {
                    return Err(format!("unknown option {other}"));
                }
                other => positional.push(other.to_owned()),
            }
            index += 1;
        }

        if positional.len() != 2 {
            return Err("expected a run file and an output map".to_owned());
        }
        if handheld && stationary {
            return Err("--handheld and --stationary are mutually exclusive".to_owned());
        }
        if matched && (handheld || stationary) {
            return Err("--matched cannot be combined with --handheld/--stationary".to_owned());
        }
        let mode = if stationary {
            ReplayMode::Stationary
        } else if handheld {
            ReplayMode::Handheld
        } else if matched {
            ReplayMode::WheelMatched
        } else {
            ReplayMode::Wheel
        };
        let grid = GridSpec::new(origin, resolution, cells.0, cells.1)
            .map_err(|error| format!("grid: {error}"))?;
        Ok(Some(Self {
            run: PathBuf::from(positional.remove(0)),
            out: PathBuf::from(positional.remove(0)),
            grid,
            start: Pose {
                x_m: start.0,
                y_m: start.1,
                yaw_rad: start.2.to_radians(),
            },
            mode,
            goal,
            clearance_m: clearance,
        }))
    }
}

fn value(arguments: &[String], index: usize, name: &str) -> Result<f64, String> {
    let raw = arguments
        .get(index + 1)
        .ok_or_else(|| format!("{name} needs a value"))?;
    number(raw, name)
}

fn pair(arguments: &[String], index: usize, name: &str) -> Result<(f64, f64), String> {
    if index + 2 >= arguments.len() {
        return Err(format!("{name} needs two values"));
    }
    Ok((
        number(&arguments[index + 1], name)?,
        number(&arguments[index + 2], name)?,
    ))
}

fn number(raw: &str, name: &str) -> Result<f64, String> {
    let value: f64 = raw
        .parse()
        .map_err(|_| format!("{name}: {raw:?} is not a number"))?;
    if !value.is_finite() {
        return Err(format!("{name} must be finite"));
    }
    Ok(value)
}

fn cells_value(raw: f64, name: &str) -> Result<usize, String> {
    if raw < 1.0 || raw.fract() != 0.0 || raw > 100_000.0 {
        return Err(format!("{name} must be a whole number of cells"));
    }
    Ok(raw as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|value| value.to_string()).collect()
    }

    #[test]
    fn defaults_cover_a_room() {
        let options = Options::parse(&args(&["run.jsonl", "room.map"]))
            .expect("parse")
            .expect("not help");
        assert_eq!(options.grid.width(), 800);
        assert_eq!(options.grid.height(), 800);
        assert_eq!(options.grid.resolution_m(), 0.025);
        assert_eq!(options.grid.origin(), Point::new(-10.0, -10.0));
        assert_eq!(options.start, Pose::ZERO);
    }

    #[test]
    fn options_change_the_grid_and_the_start_pose() {
        let options = Options::parse(&args(&[
            "run.jsonl",
            "room.map",
            "--origin",
            "-2.5",
            "1",
            "--cells",
            "100",
            "80",
            "--resolution",
            "0.1",
            "--start",
            "1",
            "2",
            "90",
        ]))
        .expect("parse")
        .expect("not help");
        assert_eq!(options.grid.origin(), Point::new(-2.5, 1.0));
        assert_eq!((options.grid.width(), options.grid.height()), (100, 80));
        assert_eq!(options.grid.resolution_m(), 0.1);
        assert!((options.start.yaw_rad - core::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(options.goal, None);
        assert_eq!(options.clearance_m, 0.0);
    }

    #[test]
    fn a_goal_and_a_clearance_are_parsed() {
        let options = Options::parse(&args(&[
            "run.jsonl",
            "room.map",
            "--goal",
            "-1.2",
            "2.5",
            "--clearance",
            "0.15",
        ]))
        .expect("parse")
        .expect("not help");
        assert_eq!(options.goal, Some(Point::new(-1.2, 2.5)));
        assert_eq!(options.clearance_m, 0.15);
    }

    #[test]
    fn a_bad_goal_or_clearance_is_refused() {
        assert!(Options::parse(&args(&["a", "b", "--goal", "1"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--goal", "NaN", "1"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--clearance"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--clearance", "-0.1"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--clearance", "inf"])).is_err());
    }

    /// One room mapped the way the robot maps it, three revolutions from the
    /// start pose, so the check runs against real evidence and not a stub map.
    fn room_map() -> (OccupancyMap, Pose) {
        use xbot_nav_core::synthetic::Room;

        let from = Pose::ZERO;
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let spec = GridSpec::new(Point::new(-3.5, -2.5), 0.05, 140, 100).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let points = room.scan(from, 720, 0.0, 7);
        for _ in 0..3 {
            map.integrate(from, &points).expect("integrate");
        }
        (map, from)
    }

    fn options_with_goal(spec: GridSpec, start: Pose, goal: Option<Point>) -> Options {
        Options {
            run: PathBuf::from("run.jsonl"),
            out: PathBuf::from("room.map"),
            grid: spec,
            start,
            mode: ReplayMode::Wheel,
            goal,
            clearance_m: 0.15,
        }
    }

    #[test]
    fn matched_mode_uses_wheel_geometry_and_refuses_bench_modes() {
        let matched = Options::parse(&args(&["run.jsonl", "room.map", "--matched"]))
            .expect("parse")
            .expect("not help");
        assert_eq!(matched.mode, ReplayMode::WheelMatched);
        assert!(
            Options::parse(&args(&["run.jsonl", "room.map", "--matched", "--handheld"])).is_err()
        );
    }

    #[test]
    fn handheld_and_stationary_modes_are_exclusive() {
        let default = Options::parse(&args(&["run.jsonl", "room.map"]))
            .expect("parse")
            .expect("not help");
        assert_eq!(default.mode, ReplayMode::Wheel);
        let handheld = Options::parse(&args(&["run.jsonl", "room.map", "--handheld"]))
            .expect("parse")
            .expect("not help");
        assert_eq!(handheld.mode, ReplayMode::Handheld);
        let stationary = Options::parse(&args(&["run.jsonl", "room.map", "--stationary"]))
            .expect("parse")
            .expect("not help");
        assert_eq!(stationary.mode, ReplayMode::Stationary);
        let both = Options::parse(&args(&[
            "run.jsonl",
            "room.map",
            "--handheld",
            "--stationary",
        ]));
        assert!(both.is_err());
    }

    #[test]
    fn the_goal_check_reports_a_reachable_goal() {
        let (map, from) = room_map();
        let options = options_with_goal(map.spec(), from, Some(Point::new(2.0, 1.0)));
        assert_eq!(check_goal(&map, &options, from), Ok(()));
    }

    #[test]
    fn the_goal_check_fails_on_a_goal_inside_a_wall() {
        let (map, from) = room_map();
        let options = options_with_goal(map.spec(), from, Some(Point::new(3.0, 2.0)));
        let error = check_goal(&map, &options, from).expect_err("a wall is not a goal");
        assert!(error.contains("refused"), "{error}");
        assert!(error.contains("room.map"), "{error}");
    }

    #[test]
    fn without_a_goal_the_map_is_not_checked() {
        let (map, from) = room_map();
        let options = options_with_goal(map.spec(), from, None);
        assert_eq!(check_goal(&map, &options, from), Ok(()));
    }

    #[test]
    fn help_and_usage_errors_are_reported() {
        assert_eq!(Options::parse(&args(&["--help"])).unwrap(), None);
        assert!(Options::parse(&args(&["run.jsonl"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--cells", "0", "10"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--cells", "1.5", "10"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--resolution", "0"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--start", "NaN"])).is_err());
        assert!(Options::parse(&args(&["a", "b", "--bogus"])).is_err());
    }
}
