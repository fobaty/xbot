//! Times a plan on a synthetic-room map.
//!
//! The Zero 2 W figure for N4 is needed before the navigation binary settles on
//! a map size; run the example there as well:
//!
//! ```sh
//! cargo run -p xbot-nav-core --release --example plan_timing
//! ```
//!
//! The map, the start and the goal are fixed, so repeated runs are comparable.
//! Both planner modes are timed: a plain free-space search, and the same search
//! with a clearance margin, which also pays for the distance field over the
//! whole map.

use std::time::Instant;

use xbot_nav_core::synthetic::Room;
use xbot_nav_core::{plan_path, GridSpec, MapConfig, OccupancyMap, PlanConfig, Point, Pose};

const BEAMS: usize = 720;
const RESOLUTION_M: f64 = 0.05;
const REVOLUTIONS: usize = 3;
const RUNS: u32 = 100;
const CLEARANCE_RUNS: u32 = 20;

fn main() {
    let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
    let spec = GridSpec::new(Point::new(-3.5, -2.5), RESOLUTION_M, 140, 100).expect("grid");
    let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
    let scan = room.scan(Pose::ZERO, BEAMS, 0.01, 5);
    for _ in 0..REVOLUTIONS {
        map.integrate(Pose::ZERO, &scan).expect("integrate");
    }

    let counts = map.counts();
    println!(
        "map {} x {} cells: {} free, {} occupied, {} unknown",
        spec.width(),
        spec.height(),
        counts.free,
        counts.occupied,
        counts.unknown
    );

    let start = Pose::ZERO;
    let goal = Point::new(2.0, 1.0);

    let plain = PlanConfig::default();
    let first = plan_path(&map, start, goal, plain).expect("warm-up plan");
    println!(
        "plain: {} points, {:.2} m",
        first.points().len(),
        first.length_m()
    );
    let elapsed = time(RUNS, || {
        plan_path(&map, start, goal, plain).expect("plan");
    });
    println!(
        "{RUNS} plans in {:.1} ms: {:.3} ms per plan",
        elapsed.as_secs_f64() * 1000.0,
        elapsed.as_secs_f64() * 1000.0 / f64::from(RUNS)
    );

    let clearance = PlanConfig {
        allow_unknown: false,
        min_clearance_m: 0.2,
    };
    let guarded = plan_path(&map, start, goal, clearance).expect("warm-up guarded plan");
    println!(
        "clearance: {} points, {:.2} m",
        guarded.points().len(),
        guarded.length_m()
    );
    let elapsed = time(CLEARANCE_RUNS, || {
        plan_path(&map, start, goal, clearance).expect("guarded plan");
    });
    println!(
        "{CLEARANCE_RUNS} guarded plans in {:.1} ms: {:.3} ms per plan (field included)",
        elapsed.as_secs_f64() * 1000.0,
        elapsed.as_secs_f64() * 1000.0 / f64::from(CLEARANCE_RUNS)
    );
}

fn time(runs: u32, mut body: impl FnMut()) -> std::time::Duration {
    let started = Instant::now();
    for _ in 0..runs {
        body();
    }
    started.elapsed()
}
