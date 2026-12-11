//! Times one scan match on a synthetic room.
//!
//! N3 asks for the CPU cost on the Zero 2 W; no hardware is needed, only a
//! release build of this example on the Pi:
//!
//! ```sh
//! cargo run -p xbot-nav-core --release --example scan_match_timing
//! ```
//!
//! The room, the noise and the prior error are fixed, so repeated runs are
//! comparable. The printed error against the known pose says whether the
//! timing came from a real match rather than a stalled one.

use std::time::Instant;

use xbot_nav_core::synthetic::Room;
use xbot_nav_core::{match_scan, DistanceField, FieldSpec, MatchConfig, Point, Pose};

const BEAMS: usize = 720;
const RESOLUTION_M: f64 = 0.05;
const RUNS: u32 = 200;

fn main() {
    let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
    let reference = Pose {
        x_m: 0.0,
        y_m: 0.0,
        yaw_rad: 0.0,
    };
    let truth = Pose {
        x_m: 1.2,
        y_m: -0.3,
        yaw_rad: 0.4,
    };
    let prior = Pose {
        x_m: truth.x_m + 0.12,
        y_m: truth.y_m - 0.08,
        yaw_rad: truth.yaw_rad + 0.06,
    };

    let world: Vec<Point> = room
        .scan(reference, BEAMS, 0.01, 7)
        .iter()
        .map(|point| reference.transform(*point))
        .collect();
    let spec = FieldSpec::around_points(&world, RESOLUTION_M, 0.3).expect("spec");
    let field = DistanceField::from_points(&world, spec);
    let observation = room.scan(truth, BEAMS, 0.01, 8);
    let config = MatchConfig::default();

    let first = match_scan(&field, &observation, prior, &config).expect("warm-up match");
    println!(
        "field {} x {} cells, {} occupied, {} points per scan",
        field.spec().width(),
        field.spec().height(),
        field.occupied_cells(),
        observation.len()
    );
    println!(
        "warm-up: {} iterations, rms {:.4} m, position error {:.4} m, heading error {:.4} deg",
        first.iterations,
        first.rms_m,
        first.pose.distance_to(&truth),
        first.pose.turn_to(&truth).to_degrees()
    );

    let started = Instant::now();
    let mut iterations = 0_u32;
    let mut last = first.pose;
    for _ in 0..RUNS {
        let matched = match_scan(&field, &observation, prior, &config).expect("match");
        iterations += matched.iterations;
        last = matched.pose;
    }
    let elapsed = started.elapsed();

    let per_match_ms = elapsed.as_secs_f64() * 1000.0 / f64::from(RUNS);
    println!(
        "{RUNS} matches in {:.1} ms: {:.3} ms per match, {} iterations per match",
        elapsed.as_secs_f64() * 1000.0,
        per_match_ms,
        iterations / RUNS
    );
    println!(
        "last: position error {:.4} m, heading error {:.4} deg",
        last.distance_to(&truth),
        last.turn_to(&truth).to_degrees()
    );
}
