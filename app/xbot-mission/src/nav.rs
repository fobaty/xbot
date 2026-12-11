//! Waypoint navigation inside the mission service.
//!
//! The task owns no algorithm: [`Navigator`] localises, plans and follows, and
//! this module is the pump between it and the rest of the service. It reads the
//! newest revolution and the odometry prior from shared state, writes the
//! gated wheel speeds back through the mission gate, and publishes what it did
//! for the page.
//!
//! Navigation is not an authority. It is refused unless the page engaged a goal
//! and the arm lease is alive, and every hold is written as zero. The Pico still
//! arbitrates each setpoint and the RC stick still wins.

use std::fs;
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::sync::Notify;
use tokio::time::MissedTickBehavior;
use xbot_nav_core::{
    points_from_ranges, FollowConfig, GuardState, NavConfig, Navigator, OccupancyMap, PlanConfig,
    SuperviseConfig,
};

use crate::control::{setpoint_from_wheels, WheelScale};
use crate::mapview::MapView;
use crate::state::{
    MissionState, NavigationReport, LIDAR_SCAN_STALE_MS, MISSION_CONTROL_PERIOD_MS, NAV_ARRIVAL_M,
    NAV_CLEARANCE_M, NAV_DRIVE_MPS, NAV_LOOKAHEAD_M, NAV_TURN_MPS, WHEELBASE_M,
};

/// Reads and decodes the saved map.
///
/// The map is published for the page even when the rest of the setup fails: a
/// preview costs no authority, and seeing the reference is how the operator
/// decides whether the recording is worth calibrating against.
fn load(map_path: &str) -> Result<OccupancyMap, String> {
    let bytes = fs::read(map_path).map_err(|error| format!("{map_path}: {error}"))?;
    OccupancyMap::decode(&bytes).map_err(|error| format!("{map_path}: {error}"))
}

/// Builds the navigator from `robot.toml`.
///
/// Every failure here is fatal for the task and harmless for the robot: the
/// service keeps serving, the page shows why, and the manual path is untouched.
fn build(map: OccupancyMap) -> Result<Navigator, String> {
    let wheelbase_m = WHEELBASE_M
        .ok_or_else(|| "robot.toml [geometry] wheelbase_m is not measured yet".to_owned())?;
    let config = NavConfig {
        follow: FollowConfig {
            lookahead_m: NAV_LOOKAHEAD_M,
            drive_mps: NAV_DRIVE_MPS,
            turn_mps: NAV_TURN_MPS,
            arrival_m: NAV_ARRIVAL_M,
        },
        plan: PlanConfig {
            allow_unknown: false,
            min_clearance_m: NAV_CLEARANCE_M,
        },
        // One window for the dashboard and the gate: a scan the page calls
        // stale must not still drive the follower.
        supervise: SuperviseConfig {
            scan_stale_ms: LIDAR_SCAN_STALE_MS,
            ..SuperviseConfig::default()
        },
        ..NavConfig::default()
    };
    Navigator::new(map, wheelbase_m, config).map_err(|error| error.to_string())
}

/// Runs at the mission control period until shutdown.
pub async fn run(state: Arc<MissionState>, map_path: String, shutdown: Arc<Notify>) {
    let map = match load(&map_path) {
        Ok(map) => map,
        Err(message) => {
            log::error!("navigation unavailable: {message}");
            state
                .update_navigation(NavigationReport {
                    state: format!("map error: {message}"),
                    ..NavigationReport::default()
                })
                .await;
            return;
        }
    };
    // The page draws the same saved map the navigator drives on, so a goal is
    // clicked against the reference the plan is checked against. This happens
    // before the wheelbase check: the map is worth seeing while the bench
    // calibration is still pending.
    state.set_navigation_view(MapView::build(&map)).await;

    let mut navigator = match build(map) {
        Ok(navigator) => navigator,
        Err(message) => {
            log::error!("navigation unavailable: {message}");
            state
                .update_navigation(NavigationReport {
                    state: format!("map error: {message}"),
                    ..NavigationReport::default()
                })
                .await;
            return;
        }
    };
    log::info!(
        "navigation ready: {} with {} x {} cells",
        map_path,
        navigator.map().spec().width(),
        navigator.map().spec().height()
    );

    let scale = WheelScale::from_robot();
    let mut ticker = tokio::time::interval(Duration::from_millis(MISSION_CONTROL_PERIOD_MS));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut last_scan_stamp = None;
    let mut blocked: Option<String> = None;
    let mut steps = 0u64;
    let mut holds = 0u64;

    loop {
        tokio::select! {
            _ = shutdown.notified() => return,
            _ = ticker.tick() => {}
        }

        let now = Instant::now();
        let now_ms = state.uptime_ms(now);

        // The page owns the goal. Losing the goal must reach the navigator on
        // the same tick, or a stopped page would leave a live path behind.
        match state.navigation_goal().await {
            Some(goal) if navigator.goal() != Some(goal) => {
                if navigator.set_goal(goal).is_err() {
                    navigator.clear_goal();
                    blocked = Some("goal refused: it is not a finite point".to_owned());
                }
            }
            None if navigator.goal().is_some() => navigator.clear_goal(),
            _ => {}
        }

        if let Some(scan) = state.latest_scan().await {
            if last_scan_stamp != Some(scan.stamp_ms) {
                last_scan_stamp = Some(scan.stamp_ms);
                match state.localization_prior().await {
                    Some(prior) => {
                        let points = points_from_ranges(&scan.ranges_mm);
                        navigator.observe(scan.stamp_ms, &points, prior);
                        blocked = None;
                    }
                    None => {
                        blocked = Some(
                            "odometry uncalibrated: measure [geometry] ticks_per_rev and \
                             wheelbase_m"
                                .to_owned(),
                        );
                    }
                }
            }
        }

        let output = navigator.step(now_ms);
        let label = match &blocked {
            Some(text) => text.clone(),
            None => output.state.to_string(),
        };
        let (throttle, steer) = setpoint_from_wheels(output.left_mps, output.right_mps, &scale);
        let driving = blocked.is_none() && output.state == GuardState::Driving;
        if driving {
            steps += 1;
            if let Err(error) = state.tick_navigation(now, throttle, steer).await {
                // The page stopped authorizing between the goal read and the
                // write; the setpoint freshness window is the backstop.
                log::debug!("navigation setpoint refused: {}", error.message());
            }
        } else {
            holds += 1;
            // A hold must reach the wheels as zero, not as the last command
            // left over from the previous tick.
            let _ = state.tick_navigation(now, 0.0, 0.0).await;
        }

        state
            .update_navigation(NavigationReport {
                pose: navigator.pose(),
                path_m: navigator.path().map(|path| path.length_m()),
                plan_error: navigator.plan_error().map(|error| error.to_string()),
                state: label,
                left_mps: if driving { output.left_mps } else { 0.0 },
                right_mps: if driving { output.right_mps } else { 0.0 },
                steps,
                holds,
                scan_stamp_ms: last_scan_stamp,
            })
            .await;
    }
}
