//! Waypoint navigation inside the mission service.
//!
//! The task owns no algorithm: [`Navigator`] localises, plans and follows, and
//! this module is the pump between it and the rest of the service. It reads the
//! newest revolution and the odometry prior from shared state, writes the
//! gated wheel speeds back through the mission gate, and publishes what it did
//! for the page.
//!
//! Navigation is not an authority. It is refused unless the page engaged a goal
//! and mission arm is active, and every hold is written as zero. A browser tick
//! stall keeps the goal engaged with fresh follower setpoints at full speed;
//! the navigator itself is still producing them, so only the manual hold is
//! slowed. The Pico still arbitrates each setpoint and the RC stick still wins.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, UNIX_EPOCH};

use serde::Serialize;
use tokio::sync::{mpsc, oneshot, Mutex, Notify};
use tokio::time::MissedTickBehavior;
use xbot_nav_core::{
    FollowConfig, GuardState, NavConfig, Navigator, OccupancyMap, PlanConfig, Pose,
    RelocalizeOutcome, SuperviseConfig,
};

use crate::control::{setpoint_from_wheels, WheelScale};
use crate::mapview::MapView;
use crate::state::{
    ControlError, MissionState, NavigationReport, LIDAR_SCAN_STALE_MS, MISSION_CONTROL_PERIOD_MS,
    NAV_ARRIVAL_M, NAV_CLEARANCE_M, NAV_DRIVE_MPS, NAV_LOOKAHEAD_M, NAV_MATCH_RMS_M,
    NAV_MIN_DRIVE_MPS, NAV_TURN_MPS, WHEELBASE_M,
};

/// Turns a refused navigation setpoint into an operator-visible hold reason.
///
/// The supervisor can be ready to drive while the mission gate still refuses
/// because the page is unarmed, STOP is latched or the robot is asleep. Leaving
/// the raw guard label would claim motion that never reached the Pico.
fn refusal_label(error: ControlError) -> String {
    match error {
        ControlError::LeaseExpired => {
            "hold: not armed or ARM expired before the first tick; press ARM and keep this tab visible"
                .to_owned()
        }
        ControlError::NavigationIdle => "hold: no goal engaged".to_owned(),
        ControlError::Stopped => "hold: STOP latched; press ARM to release".to_owned(),
        ControlError::Sleeping => "hold: robot asleep; wake it before arming".to_owned(),
        _ => format!("hold: {}", error.message()),
    }
}

/// One saved map offered in the Navigation card. Only `.map` files directly
/// inside `[mapping] directory` are listed so the page cannot point the loader
/// at arbitrary files.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MapFile {
    pub name: String,
    pub path: String,
    pub size_bytes: u64,
    pub modified_ms: u64,
}

/// Lists saved maps newest first; a missing directory is an empty list.
pub fn list_map_files(directory: &str) -> Result<Vec<MapFile>, String> {
    let entries = match fs::read_dir(directory) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(error) => return Err(format!("{directory}: {error}")),
    };
    let mut maps = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|error| format!("{directory}: {error}"))?;
        let file_type = entry
            .file_type()
            .map_err(|error| format!("{directory}: {error}"))?;
        let path = entry.path();
        if !file_type.is_file() || path.extension().and_then(|ext| ext.to_str()) != Some("map") {
            continue;
        }
        let Some(name) = path.file_name().and_then(|name| name.to_str()) else {
            continue;
        };
        let metadata = entry
            .metadata()
            .map_err(|error| format!("{}: {error}", path.display()))?;
        let modified_ms = metadata
            .modified()
            .ok()
            .and_then(|time| time.duration_since(UNIX_EPOCH).ok())
            .map(|duration| duration.as_millis() as u64)
            .unwrap_or(0);
        maps.push(MapFile {
            name: name.to_owned(),
            path: path.display().to_string(),
            size_bytes: metadata.len(),
            modified_ms,
        });
    }
    maps.sort_by(|left, right| {
        right
            .modified_ms
            .cmp(&left.modified_ms)
            .then_with(|| right.name.cmp(&left.name))
    });
    Ok(maps)
}

/// Resolves a map file name from the page inside the configured directory.
pub fn resolve_map_file(directory: &str, name: &str) -> Result<PathBuf, String> {
    let name = name.trim();
    if name.is_empty()
        || name == "."
        || name == ".."
        || name.contains('/')
        || name.contains('\\')
        || Path::new(name).file_name().and_then(|part| part.to_str()) != Some(name)
        || Path::new(name).extension().and_then(|ext| ext.to_str()) != Some("map")
    {
        return Err("map must be a .map file name without directories".to_owned());
    }
    let path = Path::new(directory).join(name);
    match fs::symlink_metadata(&path) {
        Ok(metadata) if metadata.file_type().is_file() => Ok(path),
        Ok(_) => Err(format!("map {name} is not a regular file")),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            Err(format!("map {name} does not exist in {directory}"))
        }
        Err(error) => Err(format!("map {name}: {error}")),
    }
}

/// Why the page could not switch the navigation map.
#[derive(Debug, PartialEq, Eq)]
pub enum NavSelectError {
    Disabled,
    Engaged,
    Invalid(String),
    Unavailable(String),
}

impl std::fmt::Display for NavSelectError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("navigation is disabled in [navigation]"),
            Self::Engaged => formatter.write_str("stop navigation before switching maps"),
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for NavSelectError {}

/// Why the page could not delete a saved navigation map.
#[derive(Debug, PartialEq, Eq)]
pub enum NavDeleteError {
    Engaged,
    Active,
    Invalid(String),
    Unavailable(String),
}

impl std::fmt::Display for NavDeleteError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Engaged => formatter.write_str("stop navigation before deleting maps"),
            Self::Active => formatter.write_str("cannot delete the active navigation map"),
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for NavDeleteError {}

/// Why the page could not bind an operator-supplied map pose.
#[derive(Debug, PartialEq, Eq)]
pub enum NavPoseError {
    Disabled,
    Engaged,
    NoMap,
    Uncalibrated,
    Invalid(String),
    Unavailable(String),
}

impl std::fmt::Display for NavPoseError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("navigation is disabled in [navigation]"),
            Self::Engaged => formatter.write_str("stop navigation before setting the initial pose"),
            Self::NoMap => formatter.write_str("no navigation map loaded"),
            Self::Uncalibrated => formatter.write_str(
                "odometry uncalibrated: measure [geometry] ticks_per_rev and wheelbase_m",
            ),
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for NavPoseError {}

fn same_map_path(left: &Path, right: &Path) -> bool {
    if left == right {
        return true;
    }
    match (fs::canonicalize(left), fs::canonicalize(right)) {
        (Ok(left), Ok(right)) => left == right,
        _ => false,
    }
}

/// Deletes one saved map inside the configured directory, refusing the map
/// the navigator currently holds so a restart cannot select a missing file.
pub fn delete_map_file(
    directory: &str,
    name: &str,
    active_map: &str,
) -> Result<PathBuf, NavDeleteError> {
    let path = resolve_map_file(directory, name).map_err(NavDeleteError::Invalid)?;
    if same_map_path(&path, Path::new(active_map)) {
        return Err(NavDeleteError::Active);
    }
    match fs::remove_file(&path) {
        Ok(()) => Ok(path),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Err(NavDeleteError::Invalid(
            format!("map {name} does not exist in {directory}"),
        )),
        Err(error) => Err(NavDeleteError::Unavailable(format!(
            "{}: {error}",
            path.display()
        ))),
    }
}

pub enum NavCommand {
    SelectMap {
        path: String,
        reply: oneshot::Sender<Result<(), NavSelectError>>,
    },
    SetPose {
        pose: Pose,
        reply: oneshot::Sender<Result<(), NavPoseError>>,
    },
}

/// Serialises map selection and pose binding and wakes the navigation task without owning it.
pub struct NavControl {
    enabled: bool,
    lifecycle: Mutex<()>,
    sender: Option<mpsc::Sender<NavCommand>>,
    receiver: Mutex<Option<mpsc::Receiver<NavCommand>>>,
    online: AtomicBool,
}

impl NavControl {
    pub fn new(enabled: bool) -> Self {
        let (sender, receiver) = if enabled {
            let (sender, receiver) = mpsc::channel(4);
            (Some(sender), Some(receiver))
        } else {
            (None, None)
        };
        Self {
            enabled,
            lifecycle: Mutex::new(()),
            sender,
            receiver: Mutex::new(receiver),
            online: AtomicBool::new(false),
        }
    }

    pub async fn take_commands(&self) -> Option<mpsc::Receiver<NavCommand>> {
        let receiver = self.receiver.lock().await.take();
        if receiver.is_some() {
            self.online.store(true, Ordering::Release);
        }
        receiver
    }

    pub async fn select_map(&self, path: String) -> Result<(), NavSelectError> {
        let _guard = self.lifecycle.lock().await;
        if !self.enabled {
            return Err(NavSelectError::Disabled);
        }
        if !self.online.load(Ordering::Acquire) {
            return Err(NavSelectError::Unavailable(
                "navigation task is not running".to_owned(),
            ));
        }
        let sender = self
            .sender
            .as_ref()
            .ok_or(NavSelectError::Disabled)?
            .clone();
        let (reply, reply_rx) = oneshot::channel();
        sender
            .send(NavCommand::SelectMap { path, reply })
            .await
            .map_err(|_| {
                NavSelectError::Unavailable("navigation task is not running".to_owned())
            })?;
        reply_rx
            .await
            .map_err(|_| NavSelectError::Unavailable("navigation task stopped".to_owned()))?
    }

    pub async fn set_pose(&self, pose: Pose) -> Result<(), NavPoseError> {
        let _guard = self.lifecycle.lock().await;
        if !self.enabled {
            return Err(NavPoseError::Disabled);
        }
        if !pose.is_finite() {
            return Err(NavPoseError::Invalid(
                "pose must have finite x, y and yaw".to_owned(),
            ));
        }
        if !self.online.load(Ordering::Acquire) {
            return Err(NavPoseError::Unavailable(
                "navigation task is not running".to_owned(),
            ));
        }
        let sender = self.sender.as_ref().ok_or(NavPoseError::Disabled)?.clone();
        let (reply, reply_rx) = oneshot::channel();
        sender
            .send(NavCommand::SetPose { pose, reply })
            .await
            .map_err(|_| NavPoseError::Unavailable("navigation task is not running".to_owned()))?;
        reply_rx
            .await
            .map_err(|_| NavPoseError::Unavailable("navigation task stopped".to_owned()))?
    }
}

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
fn build(map: OccupancyMap, session: u64) -> Result<Navigator, String> {
    let wheelbase_m = WHEELBASE_M
        .ok_or_else(|| "robot.toml [geometry] wheelbase_m is not measured yet".to_owned())?;
    let config = NavConfig {
        follow: FollowConfig {
            lookahead_m: NAV_LOOKAHEAD_M,
            drive_mps: NAV_DRIVE_MPS,
            min_drive_mps: NAV_MIN_DRIVE_MPS,
            turn_mps: NAV_TURN_MPS,
            arrival_m: NAV_ARRIVAL_M,
        },
        plan: PlanConfig {
            allow_unknown: false,
            min_clearance_m: NAV_CLEARANCE_M,
        },
        // One window for the dashboard and the gate: a scan the page calls
        // stale must not still drive the follower. The RMS gate is a robot
        // calibration: a real 5 cm map smears by cell quantisation and run
        // drift, so `robot.toml` sets it above the synthetic-room default.
        supervise: SuperviseConfig {
            scan_stale_ms: LIDAR_SCAN_STALE_MS,
            match_rms_m: NAV_MATCH_RMS_M,
            ..SuperviseConfig::default()
        },
        ..NavConfig::default()
    };
    Navigator::new_for_session(map, wheelbase_m, config, session).map_err(|error| error.to_string())
}

/// Loads a saved map and prepares both the navigator and its preview.
fn prepare(map_path: &str, session: u64) -> Result<(Navigator, MapView), String> {
    let map = load(map_path)?;
    let view = MapView::build_full(&map);
    let navigator = build(map, session)?;
    Ok((navigator, view))
}

async fn install_initial_map(state: &MissionState, map_path: &str) -> Result<Navigator, String> {
    let (navigator, view) = prepare(map_path, state.odometry_session())?;
    state.set_navigation_view(view).await;
    log::info!(
        "navigation ready: {} with {} x {} cells",
        map_path,
        navigator.map().spec().width(),
        navigator.map().spec().height()
    );
    Ok(navigator)
}

/// Runs at the mission control period until shutdown. The navigation task stays
/// alive without a map so the page can select a saved one at runtime.
pub async fn run(
    state: Arc<MissionState>,
    map_path: String,
    mut commands: mpsc::Receiver<NavCommand>,
    shutdown: Arc<Notify>,
) {
    let mut map_error = None;
    let mut navigator = match install_initial_map(&state, &map_path).await {
        Ok(navigator) => {
            state.set_navigation_map(map_path.clone()).await;
            Some(navigator)
        }
        Err(message) => {
            log::error!("navigation unavailable: {message}");
            let label = format!("map error: {message}");
            state
                .update_navigation(NavigationReport {
                    state: label.clone(),
                    ..NavigationReport::default()
                })
                .await;
            map_error = Some(label);
            None
        }
    };

    let scale = WheelScale::from_robot();
    let mut ticker = tokio::time::interval(Duration::from_millis(MISSION_CONTROL_PERIOD_MS));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut last_scan_stamp = None;
    let mut last_route_revision = 0u64;
    let mut blocked: Option<String> = None;
    let mut steps = 0u64;
    let mut holds = 0u64;
    // At most one global relocalization sweep runs at a time, on Tokio's
    // blocking pool so the async workers stay free for the serial link.
    let mut relocalize_job: Option<(tokio::task::JoinHandle<RelocalizeOutcome>, Instant)> = None;
    let mut relocalize_last_ms: Option<u64> = None;
    let mut relocalize_max_ms = 0u64;

    loop {
        tokio::select! {
            _ = shutdown.notified() => {
                // Returning drops any in-flight sweep handle, so its result
                // is discarded instead of being applied later.
                return;
            }
            command = commands.recv() => {
                match command {
                    Some(NavCommand::SelectMap { path, reply }) => {
                        match prepare(&path, state.odometry_session()) {
                            Ok((next, view)) => {
                                let anchor = next.anchor();
                                let anchor_source = next.anchor_source().to_string();
                                navigator = Some(next);
                                map_error = None;
                                last_scan_stamp = None;
                                last_route_revision = 0;
                                blocked = None;
                                steps = 0;
                                holds = 0;
                                // A sweep started against the old map must not
                                // be applied to the new one.
                                relocalize_job = None;
                                relocalize_last_ms = None;
                                relocalize_max_ms = 0;
                                state.disengage_navigation(Instant::now()).await;
                                state.set_navigation_map(path.clone()).await;
                                state.set_navigation_view(view).await;
                                state
                                    .update_navigation(NavigationReport {
                                        state: "ready".to_owned(),
                                        anchor,
                                        anchor_source,
                                        ..NavigationReport::default()
                                    })
                                    .await;
                                log::info!("navigation map selected: {path}");
                                let _ = reply.send(Ok(()));
                            }
                            Err(message) => {
                                log::warn!("navigation map rejected: {message}");
                                let _ = reply.send(Err(NavSelectError::Invalid(message)));
                            }
                        }
                    }
                    Some(NavCommand::SetPose { pose, reply }) => {
                        let result = match navigator.as_mut() {
                            None => Err(NavPoseError::NoMap),
                            Some(nav) => match state.localization_prior().await {
                                None => Err(NavPoseError::Uncalibrated),
                                Some(odometry) => match nav.set_manual_pose(odometry, pose) {
                                    Ok(()) => {
                                        // The manual anchor supersedes any sweep
                                        // started for the old unanchored map.
                                        relocalize_job = None;
                                        last_scan_stamp = None;
                                        blocked = None;
                                        log::info!("navigation initial pose set manually");
                                        Ok(())
                                    }
                                    Err(error) => {
                                        log::warn!("navigation pose rejected: {error}");
                                        Err(NavPoseError::Invalid(error.to_string()))
                                    }
                                },
                            },
                        };
                        let _ = reply.send(result);
                    }
                    None => return,
                }
                continue;
            }
            _ = ticker.tick() => {}
        }

        let now = Instant::now();
        let now_ms = state.uptime_ms(now);
        let Some(nav) = navigator.as_mut() else {
            holds += 1;
            if state.navigation_goal().await.is_some() {
                let _ = state.tick_navigation(now, 0.0, 0.0).await;
            }
            let label = map_error
                .clone()
                .unwrap_or_else(|| "no navigation map loaded".to_owned());
            state
                .update_navigation(NavigationReport {
                    state: label,
                    holds,
                    scan_stamp_ms: None,
                    ..NavigationReport::default()
                })
                .await;
            continue;
        };

        if relocalize_job
            .as_ref()
            .is_some_and(|(handle, _)| handle.is_finished())
        {
            let (handle, started) = relocalize_job.take().expect("finished job");
            let elapsed_ms = started.elapsed().as_millis() as u64;
            relocalize_last_ms = Some(elapsed_ms);
            relocalize_max_ms = relocalize_max_ms.max(elapsed_ms);
            match handle.await {
                Ok(outcome) => {
                    nav.apply_relocalize(outcome);
                }
                Err(error) => {
                    log::warn!("navigation relocalize task failed: {error}");
                }
            }
        }

        // The page owns the route. Losing it must reach the navigator on the
        // same tick, or a stopped page would leave a live path behind. The
        // revision makes re-posting the same waypoints restart the route.
        match state.navigation_route().await {
            Some((revision, route)) if revision != last_route_revision => {
                last_route_revision = revision;
                if nav.set_route(&route).is_err() {
                    nav.clear_goal();
                    blocked = Some("route refused: waypoints must be finite".to_owned());
                } else if blocked
                    .as_deref()
                    .is_some_and(|reason| reason.starts_with("route refused"))
                {
                    blocked = None;
                }
            }
            None if last_route_revision != 0 || !nav.route().is_empty() => {
                last_route_revision = 0;
                nav.clear_goal();
            }
            _ => {}
        }

        if let Some((scan, attitude, attitude_timeline)) = state.latest_scan_timed().await {
            if last_scan_stamp != Some(scan.stamp_ms) {
                let previous_stamp = last_scan_stamp;
                last_scan_stamp = Some(scan.stamp_ms);
                // Project and place the revolution with the same wheel-mode
                // path the live mapper and replay use: per-bin motion and
                // attitude timeline and the odometry pose at the scan stamp.
                let (points, prior) = state
                    .project_wheel_scan_timed(&scan, attitude, &attitude_timeline, previous_stamp)
                    .await;
                match prior {
                    Some(prior) => {
                        let observation = nav.observe_odometry(scan.stamp_ms, &points, prior);
                        if let Some(job) = observation.relocalize {
                            // The navigator only emits a job when it considers
                            // itself idle; replacing a handle whose result it
                            // has already superseded discards that result.
                            let started = Instant::now();
                            relocalize_job =
                                Some((tokio::task::spawn_blocking(move || job.run()), started));
                        }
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

        let output = nav.step(now_ms);
        let (throttle, steer) = setpoint_from_wheels(output.left_mps, output.right_mps, &scale);
        let mut label = match &blocked {
            Some(text) => text.clone(),
            None => output.state.to_string(),
        };
        let mut driving = false;
        let mut zeroed = false;
        if blocked.is_none() && output.state == GuardState::Driving {
            match state.tick_navigation(now, throttle, steer).await {
                Ok(()) => {
                    driving = true;
                    steps += 1;
                }
                Err(error) => {
                    // The page stopped authorizing, arm authority was lost or
                    // STOP was latched between the goal read and the write. Report
                    // the refusal as a hold and zero the axes on the same gate.
                    log::debug!("navigation setpoint refused: {}", error.message());
                    label = refusal_label(error);
                    let _ = state.tick_navigation(now, 0.0, 0.0).await;
                    zeroed = true;
                }
            }
        }
        if !driving {
            holds += 1;
            if !zeroed {
                // A hold must reach the wheels as zero, not as the last command
                // left over from the previous tick.
                let _ = state.tick_navigation(now, 0.0, 0.0).await;
            }
        }

        let matched = nav.match_result();
        state
            .update_navigation(NavigationReport {
                pose: nav.pose(),
                goal: nav.goal(),
                waypoint_index: nav.waypoint_index(),
                path_m: nav.path().map(|path| path.length_m()),
                path_points: nav
                    .path()
                    .map(|path| path.points().to_vec())
                    .unwrap_or_default(),
                plan_error: nav.plan_error().map(|error| error.to_string()),
                prior_pose: nav.prior_pose(),
                match_rms_m: matched.map(|matched| matched.rms_m),
                match_inliers: matched.map(|matched| matched.inliers),
                match_used: matched.map(|matched| matched.used),
                match_converged: matched.map(|matched| matched.converged),
                match_error: nav.match_error().map(|error| error.to_string()),
                relocalized: nav.relocalized(),
                relocalize_attempts: nav.relocalize_attempts(),
                relocalize_last_ms,
                relocalize_max_ms,
                anchor: nav.anchor(),
                anchor_source: nav.anchor_source().to_string(),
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{LoggingConfig, NavigationConfig};
    use crate::state::ServiceOptions;
    use xbot_nav_core::{GridSpec, MapConfig, Point, Pose};

    #[test]
    fn refused_navigation_setpoints_become_operator_holds() {
        assert_eq!(
            refusal_label(ControlError::LeaseExpired),
            "hold: not armed or ARM expired before the first tick; press ARM and keep this tab visible"
        );
        assert_eq!(
            refusal_label(ControlError::Stopped),
            "hold: STOP latched; press ARM to release"
        );
        assert_eq!(
            refusal_label(ControlError::NavigationIdle),
            "hold: no goal engaged"
        );
        assert_eq!(
            refusal_label(ControlError::Sleeping),
            "hold: robot asleep; wake it before arming"
        );
        assert!(refusal_label(ControlError::OutOfRange).starts_with("hold: "));
    }

    fn scratch(name: &str) -> PathBuf {
        let directory = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("nav-maps-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&directory);
        fs::create_dir_all(&directory).expect("scratch directory");
        directory
    }

    #[test]
    fn map_listing_keeps_only_direct_map_files_and_resolves_names_safely() {
        let directory = scratch("listing");
        fs::write(directory.join("map-a.map"), b"a").unwrap();
        fs::write(directory.join("map-b.map"), b"bb").unwrap();
        fs::write(directory.join("notes.txt"), b"x").unwrap();
        fs::create_dir_all(directory.join("nested.map")).unwrap();

        let maps = list_map_files(directory.to_str().unwrap()).expect("list");
        let names: Vec<&str> = maps.iter().map(|map| map.name.as_str()).collect();
        assert!(names.contains(&"map-a.map"));
        assert!(names.contains(&"map-b.map"));
        assert!(!names.contains(&"notes.txt"));
        assert!(!names.contains(&"nested.map"));

        assert_eq!(
            resolve_map_file(directory.to_str().unwrap(), "map-a.map").unwrap(),
            directory.join("map-a.map")
        );
        for bad in [
            "",
            "../map-a.map",
            "nested/map-a.map",
            "map-a.txt",
            "missing.map",
        ] {
            assert!(
                resolve_map_file(directory.to_str().unwrap(), bad).is_err(),
                "{bad} should be rejected"
            );
        }
        let _ = fs::remove_dir_all(directory);
    }

    #[test]
    fn map_deletion_rejects_traversal_active_and_missing_files() {
        let directory = scratch("delete");
        fs::write(directory.join("active.map"), b"active").unwrap();
        fs::write(directory.join("trial.map"), b"trial").unwrap();
        fs::write(directory.join("notes.txt"), b"notes").unwrap();
        fs::create_dir_all(directory.join("nested.map")).unwrap();
        let active = directory.join("active.map").display().to_string();

        let deleted = delete_map_file(directory.to_str().unwrap(), "trial.map", &active)
            .expect("delete idle trial map");
        assert_eq!(deleted, directory.join("trial.map"));
        assert!(!directory.join("trial.map").exists());
        assert!(directory.join("active.map").exists());

        assert_eq!(
            delete_map_file(directory.to_str().unwrap(), "active.map", &active),
            Err(NavDeleteError::Active)
        );
        assert!(directory.join("active.map").exists());
        for bad in [
            "",
            "../active.map",
            "nested/map.map",
            "notes.txt",
            "missing.map",
        ] {
            assert!(
                matches!(
                    delete_map_file(directory.to_str().unwrap(), bad, &active),
                    Err(NavDeleteError::Invalid(_))
                ),
                "{bad} should be rejected"
            );
        }
        assert!(matches!(
            delete_map_file(directory.to_str().unwrap(), "nested.map", &active),
            Err(NavDeleteError::Invalid(_))
        ));
        let _ = fs::remove_dir_all(directory);
    }

    fn write_map(path: &Path, width: usize, height: usize) {
        let spec = GridSpec::new(Point::new(-2.0, -2.0), 0.05, width, height).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let pose = Pose {
            x_m: -0.5,
            y_m: -1.0,
            yaw_rad: 0.0,
        };
        let points = [
            Point::new(0.5, -1.0),
            Point::new(-0.5, -0.5),
            Point::new(-1.0, -1.0),
            Point::new(-0.5, -1.5),
        ];
        for _ in 0..8 {
            map.integrate(pose, &points).expect("integrate");
        }
        assert!(!map.occupied_points().is_empty());
        fs::write(path, map.encode()).expect("write map");
    }

    #[tokio::test]
    async fn a_missing_start_map_keeps_the_task_alive_for_a_runtime_choice() {
        let directory = scratch("runtime-select");
        let initial = directory.join("missing.map");
        let chosen = directory.join("chosen.map");
        write_map(&chosen, 60, 40);
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: NavigationConfig {
                enabled: true,
                remote: false,
                map: initial.display().to_string(),
            },
            mapping: crate::config::MappingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let commands = state.take_nav_commands().await.expect("nav commands");
        let shutdown = Arc::new(Notify::new());
        let task = tokio::spawn(run(
            state.clone(),
            initial.display().to_string(),
            commands,
            shutdown.clone(),
        ));
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = state.snapshot(Instant::now()).await;
            if snapshot.navigation.state.starts_with("map error:") {
                break;
            }
            assert!(Instant::now() < deadline, "initial map error not published");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        state
            .select_navigation_map(chosen.display().to_string())
            .await
            .expect("select map");
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.navigation.map, chosen.display().to_string());
        assert_eq!(snapshot.navigation.state, "ready");
        let view = state.navigation_view().await.expect("map view");
        assert_eq!((view.width, view.height), (60, 40));

        let bad = state
            .select_navigation_map(directory.join("bad.map").display().to_string())
            .await;
        assert!(matches!(bad, Err(NavSelectError::Invalid(_))));
        assert_eq!(
            state.snapshot(Instant::now()).await.navigation.map,
            chosen.display().to_string()
        );

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
        let _ = fs::remove_dir_all(directory);
    }
}
