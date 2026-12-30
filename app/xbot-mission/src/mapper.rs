//! Live bench mapping of the newest LiDAR revolutions.
//!
//! This is a test-rig aid for a bare LiDAR on the test Pi, not the calibrated
//! robot mapping path: without wheel odometry it either integrates every
//! revolution at the start pose or tracks the sensor with the same hand-carried
//! matcher `xbot-map --handheld` uses. The task stays idle until the page starts
//! a session, records the walk in a dedicated JSONL file, publishes the live
//! preview, and on stop replays the closed file into a production-threshold
//! `.map` saved beside it. The task never touches control.

use std::collections::{HashSet, VecDeque};
use std::fs;
use std::io::{BufReader, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex as StdMutex};
use std::time::{Duration, Instant};

use tokio::sync::{mpsc, oneshot, Mutex, Notify};
use tokio::time::MissedTickBehavior;
use xbot_map::{Replay, ReplayConfig, ReplayMode};
use xbot_nav_core::{
    GridSpec, HandheldTracker, MapConfig, MapTracker, OccupancyMap, Point, Pose, TrackOutcome,
};
use xbot_record::{Reader, Record};

use crate::config::{MappingConfig, MappingMode};
use crate::mapview::{LiveMapView, MotionArrow};
use crate::runlog::{unix_ms, RunInfo, RunLog};
use crate::state::{
    MappingReport, MappingTrackingReport, MissionState, LIDAR_BINS, LIDAR_MIRROR,
    LIDAR_MOUNT_YAW_DEG, LIDAR_MOUNT_Z_M,
};

/// How often the bitmap is rebuilt while scans keep arriving. The page polls
/// at 4 Hz and only needs a preview, while building the view walks every cell.
const VIEW_PERIOD: Duration = Duration::from_millis(250);

/// Fallback wake-up for the loop when a scan notification is missed.
const POLL_PERIOD: Duration = Duration::from_millis(100);

/// Hits after which an endpoint cell is treated as a static surface rather
/// than part of a moving cluster. A walking body crosses a 5 cm cell in one
/// or two scans; a wall is hit every scan.
const PERSISTENT_HITS: u16 = 12;

/// Scans skipped before motion detection starts, so every wall has reached
/// `PERSISTENT_HITS` and is not reported as a fresh cluster.
const WARMUP_SCANS: u64 = 15;

/// Clusters smaller than this are noise specks; larger ones are map-wide
/// artefacts rather than one body.
const MIN_CLUSTER_CELLS: usize = 4;
const MAX_CLUSTER_CELLS: usize = 240;

/// Nearest-centroid gate for associating a cluster with an existing track.
const TRACK_GATE_M: f64 = 0.8;

/// Scans a track may go unmatched before it is dropped.
const TRACK_MISSED_SCANS: u32 = 8;

/// Window over which a track's velocity is measured. Averaging over half a
/// second suppresses the one-cell jitter of a 5 cm grid.
const MOTION_WINDOW_MS: u64 = 500;

/// Fewest milliseconds between the oldest and newest sample for a velocity.
const MOTION_MIN_SPAN_MS: u64 = 150;

/// Speed above which a track is drawn as moving with a direction arrow.
const MOTION_MIN_SPEED_MPS: f64 = 0.12;

/// Consecutive rejected wheel scan matches that mark tracking as degraded.
const TRACK_REJECT_WARN: u32 = 5;
/// Minimum saved-map match attempts before a rejection ratio can warn.
const TRACK_SAVE_MIN_ATTEMPTS: u64 = 10;
/// Rejected share of saved-map matches that triggers a warning event.
const TRACK_SAVE_REJECT_FRACTION_WARN: f64 = 0.30;

#[derive(Debug, PartialEq, Eq)]
pub enum MappingStartError {
    Disabled,
    Busy,
    Failed(String),
}

impl std::fmt::Display for MappingStartError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("live mapping is disabled in mission.toml"),
            Self::Busy => formatter.write_str("a mapping session is already active"),
            Self::Failed(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for MappingStartError {}

#[derive(Debug, PartialEq, Eq)]
pub enum MappingStopError {
    Disabled,
    NotActive,
    Failed(String),
}

impl std::fmt::Display for MappingStopError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("live mapping is disabled in mission.toml"),
            Self::NotActive => formatter.write_str("no mapping session is active"),
            Self::Failed(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for MappingStopError {}

#[derive(Debug, PartialEq, Eq)]
pub enum MappingUpdateError {
    Disabled,
    Busy,
    Invalid(String),
    Failed(String),
}

impl std::fmt::Display for MappingUpdateError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("live mapping is disabled in mission.toml"),
            Self::Busy => {
                formatter.write_str("stop the mapping session before changing mode or grid")
            }
            Self::Invalid(message) | Self::Failed(message) => formatter.write_str(message),
        }
    }
}

impl std::error::Error for MappingUpdateError {}

pub enum MappingCommand {
    Start {
        reply: oneshot::Sender<Result<(), MappingStartError>>,
    },
    Stop {
        reply: oneshot::Sender<Result<(), MappingStopError>>,
    },
    Configure {
        config: MappingConfig,
        reply: oneshot::Sender<Result<(), MappingUpdateError>>,
    },
}

/// A finished map saved by a mapping session.
#[derive(Clone, Debug)]
pub struct SavedMap {
    pub path: String,
    pub scans: u64,
    pub skipped_scans: u64,
    pub occupied_cells: usize,
    pub free_cells: usize,
    pub outside: u64,
    pub matched_scans: u64,
    pub rejected_matches: u64,
    pub keyframes: u64,
    pub loop_closures: u64,
    pub graph_correction_m: f64,
    pub height_cells: usize,
    pub height_layers: usize,
    pub height_min_m: Option<f64>,
    pub height_max_m: Option<f64>,
}

/// Holds the live session recording independently of the startup run log.
#[derive(Clone, Default)]
pub struct MappingRecorder {
    current: Arc<StdMutex<Option<RunLog>>>,
}

impl MappingRecorder {
    pub fn enabled(&self) -> bool {
        self.current
            .lock()
            .expect("mapping recorder lock")
            .is_some()
    }

    pub fn start(&self, directory: &Path, created_ms: u64) -> Result<PathBuf, String> {
        let mut guard = self.current.lock().expect("mapping recorder lock");
        if guard.is_some() {
            return Err("a mapping recording is already active".to_owned());
        }
        let (run, path) = RunLog::create_new(directory, "mapping", created_ms)?;
        *guard = Some(run);
        Ok(path)
    }

    pub fn send(&self, record: Record) {
        let guard = self.current.lock().expect("mapping recorder lock");
        if let Some(run) = guard.as_ref() {
            run.send(record);
        }
    }

    pub async fn close(&self) -> Option<RunInfo> {
        let run = self.current.lock().expect("mapping recorder lock").take()?;
        run.close().await;
        Some(run.info())
    }
}

/// Serialises session commands and wakes the mapper task without owning it.
pub struct MappingControl {
    enabled: bool,
    recorder: MappingRecorder,
    lifecycle: Mutex<()>,
    sender: Option<mpsc::Sender<MappingCommand>>,
    receiver: Mutex<Option<mpsc::Receiver<MappingCommand>>>,
    /// Set once a mapper task has taken the command receiver, so a request
    /// without a running task fails fast instead of waiting for a reply.
    online: AtomicBool,
}

impl MappingControl {
    pub fn new(config: &MappingConfig) -> Self {
        let (sender, receiver) = if config.enabled {
            let (sender, receiver) = mpsc::channel(4);
            (Some(sender), Some(receiver))
        } else {
            (None, None)
        };
        Self {
            enabled: config.enabled,
            recorder: MappingRecorder::default(),
            lifecycle: Mutex::new(()),
            sender,
            receiver: Mutex::new(receiver),
            online: AtomicBool::new(false),
        }
    }

    pub fn recorder(&self) -> MappingRecorder {
        self.recorder.clone()
    }

    pub async fn take_commands(&self) -> Option<mpsc::Receiver<MappingCommand>> {
        let receiver = self.receiver.lock().await.take();
        if receiver.is_some() {
            self.online.store(true, Ordering::Release);
        }
        receiver
    }

    pub async fn start(&self) -> Result<(), MappingStartError> {
        let _guard = self.lifecycle.lock().await;
        if !self.enabled {
            return Err(MappingStartError::Disabled);
        }
        if !self.online.load(Ordering::Acquire) {
            return Err(MappingStartError::Failed(
                "mapping task is not running".to_owned(),
            ));
        }
        let sender = self
            .sender
            .as_ref()
            .ok_or(MappingStartError::Disabled)?
            .clone();
        let (reply, reply_rx) = oneshot::channel();
        sender
            .send(MappingCommand::Start { reply })
            .await
            .map_err(|_| MappingStartError::Failed("mapping task is not running".to_owned()))?;
        reply_rx
            .await
            .map_err(|_| MappingStartError::Failed("mapping task stopped".to_owned()))?
    }

    pub async fn stop(&self) -> Result<(), MappingStopError> {
        let _guard = self.lifecycle.lock().await;
        if !self.enabled {
            return Err(MappingStopError::Disabled);
        }
        if !self.online.load(Ordering::Acquire) {
            return Err(MappingStopError::Failed(
                "mapping task is not running".to_owned(),
            ));
        }
        let sender = self
            .sender
            .as_ref()
            .ok_or(MappingStopError::Disabled)?
            .clone();
        let (reply, reply_rx) = oneshot::channel();
        sender
            .send(MappingCommand::Stop { reply })
            .await
            .map_err(|_| MappingStopError::Failed("mapping task is not running".to_owned()))?;
        reply_rx
            .await
            .map_err(|_| MappingStopError::Failed("mapping task stopped".to_owned()))?
    }

    pub async fn configure(&self, config: MappingConfig) -> Result<(), MappingUpdateError> {
        let _guard = self.lifecycle.lock().await;
        if !self.enabled {
            return Err(MappingUpdateError::Disabled);
        }
        if !self.online.load(Ordering::Acquire) {
            return Err(MappingUpdateError::Failed(
                "mapping task is not running".to_owned(),
            ));
        }
        let sender = self
            .sender
            .as_ref()
            .ok_or(MappingUpdateError::Disabled)?
            .clone();
        let (reply, reply_rx) = oneshot::channel();
        sender
            .send(MappingCommand::Configure { config, reply })
            .await
            .map_err(|_| MappingUpdateError::Failed("mapping task is not running".to_owned()))?;
        reply_rx
            .await
            .map_err(|_| MappingUpdateError::Failed("mapping task stopped".to_owned()))?
    }
}

/// A connected group of transient return cells in the latest scan.
struct MotionCluster {
    cells: Vec<(usize, usize)>,
    x_m: f64,
    y_m: f64,
}

/// One moving body followed across scans.
#[derive(Clone, Debug)]
struct MotionTrack {
    x_m: f64,
    y_m: f64,
    samples: Vec<(u64, f64, f64)>,
    cells: Vec<(usize, usize)>,
    vx_mps: f64,
    vy_mps: f64,
    missed: u32,
}

/// Owns the map, the pose policy and the moving-return detector for one live
/// mapping session.
struct LiveMapper {
    mode: MappingMode,
    map: OccupancyMap,
    tracker: Option<HandheldTracker>,
    map_tracker: Option<MapTracker>,
    /// Service odometry pose when the session opened. Wheel mode maps poses
    /// relative to it so the live frame matches the zero-origin replay.
    odom_base: Pose,
    pose: Pose,
    scans: u64,
    skipped_scans: u64,
    rays: u64,
    occupied_updates: u64,
    free_updates: u64,
    outside: u64,
    revision: u64,
    /// Per-cell endpoint hits in consecutive scans, saturated at
    /// `PERSISTENT_HITS`.
    hit_counts: Vec<u16>,
    /// Last integrated scan number that hit each cell.
    last_hit: Vec<u64>,
    /// Cells currently belonging to a moving track.
    motion_cells: Vec<(usize, usize)>,
    tracks: Vec<MotionTrack>,
    arrows: Vec<MotionArrow>,
    last_track: Option<TrackOutcome>,
    consecutive_rejected: u32,
    odom_offset_m: f64,
    odom_offset_deg: f64,
}

impl LiveMapper {
    fn new(config: &MappingConfig, bins: usize) -> Result<Self, String> {
        let spec = GridSpec::new(
            Point::new(config.origin_m[0], config.origin_m[1]),
            config.resolution_m,
            config.cells[0],
            config.cells[1],
        )
        .map_err(|error| format!("grid: {error}"))?;
        let cells = spec.width() * spec.height();
        // The preview uses the same production thresholds as the saved map so
        // one noisy return cannot paint a thick trail around every wall.
        let map = OccupancyMap::new(spec, MapConfig::default())
            .map_err(|error| format!("map: {error}"))?;
        let tracker = (config.mode == MappingMode::Handheld)
            .then(|| HandheldTracker::new(Pose::ZERO, bins, spec.resolution_m()));
        let map_tracker = (config.mode == MappingMode::Wheel).then(MapTracker::new);
        Ok(Self {
            mode: config.mode,
            map,
            tracker,
            map_tracker,
            odom_base: Pose::ZERO,
            pose: Pose::ZERO,
            scans: 0,
            skipped_scans: 0,
            rays: 0,
            occupied_updates: 0,
            free_updates: 0,
            outside: 0,
            revision: 0,
            hit_counts: vec![0; cells],
            last_hit: vec![0; cells],
            motion_cells: Vec::new(),
            tracks: Vec::new(),
            arrows: Vec::new(),
            last_track: None,
            consecutive_rejected: 0,
            odom_offset_m: 0.0,
            odom_offset_deg: 0.0,
        })
    }

    /// Feeds one revolution and reports whether the map changed.
    #[cfg(test)]
    fn push(&mut self, points: &[Point], stamp_ms: u64) -> Result<bool, String> {
        self.push_with_prior(points, stamp_ms, None, None)
    }

    /// Feeds one revolution with the current service odometry pose when the
    /// mode uses wheel odometry as its matching prior.
    fn push_with_prior(
        &mut self,
        points: &[Point],
        stamp_ms: u64,
        odometry: Option<Pose>,
        heights_m: Option<&[Option<f64>]>,
    ) -> Result<bool, String> {
        match self.mode {
            MappingMode::Stationary => {
                self.integrate(self.pose, points, heights_m)?;
                self.detect_motion(self.pose, points, stamp_ms);
                Ok(true)
            }
            MappingMode::Wheel => {
                let odometry = odometry.filter(|pose| pose.is_finite());
                let tracked = match (odometry, self.map_tracker.as_mut()) {
                    (Some(odometry), Some(tracker)) => {
                        let relative = self.odom_base.relative_to(odometry);
                        let pose = tracker.track(&self.map, points, relative);
                        Some((
                            pose,
                            tracker.last_outcome(),
                            pose.distance_to(&relative),
                            pose.turn_to(&relative).to_degrees(),
                        ))
                    }
                    _ => None,
                };
                if let Some((pose, outcome, offset_m, offset_deg)) = tracked {
                    self.pose = pose;
                    self.last_track = outcome;
                    self.odom_offset_m = offset_m;
                    self.odom_offset_deg = offset_deg;
                    if let Some(outcome) = outcome.filter(|outcome| outcome.attempted) {
                        if outcome.accepted {
                            self.consecutive_rejected = 0;
                        } else {
                            self.consecutive_rejected = self.consecutive_rejected.saturating_add(1);
                        }
                    }
                } else {
                    self.last_track = Some(TrackOutcome {
                        attempted: false,
                        accepted: false,
                        rms_m: None,
                        inliers: None,
                        used: None,
                        correction_m: 0.0,
                        correction_rad: 0.0,
                        reason: Some("waiting for calibrated odometry"),
                    });
                }
                let pose = self.pose;
                self.integrate(pose, points, heights_m)?;
                self.detect_motion(pose, points, stamp_ms);
                Ok(true)
            }
            MappingMode::Handheld => {
                let tracker = self
                    .tracker
                    .as_mut()
                    .expect("handheld mapper has a tracker");
                let pose = tracker
                    .update(points)
                    .map_err(|error| format!("keyframe: {error}"))?;
                let Some(pose) = pose else {
                    self.skipped_scans += 1;
                    return Ok(false);
                };
                self.pose = pose;
                self.integrate(pose, points, heights_m)?;
                self.detect_motion(pose, points, stamp_ms);
                Ok(true)
            }
        }
    }

    fn integrate(
        &mut self,
        pose: Pose,
        points: &[Point],
        heights_m: Option<&[Option<f64>]>,
    ) -> Result<(), String> {
        let report = match heights_m {
            Some(heights) => self.map.integrate_with_heights(pose, points, heights),
            None => self.map.integrate(pose, points),
        }
        .map_err(|error| format!("map: {error}"))?;
        self.scans += 1;
        self.rays += report.rays as u64;
        self.free_updates += report.free_updates as u64;
        self.occupied_updates += report.occupied_updates as u64;
        self.outside += report.outside as u64;
        self.revision += 1;
        Ok(())
    }

    /// Finds transient endpoint clusters, follows them and refreshes the
    /// moving-cell mask and arrows. Static surfaces are those hit on
    /// `PERSISTENT_HITS` scans; a body that stays still long enough becomes
    /// part of the static map instead of a moving target.
    fn detect_motion(&mut self, pose: Pose, points: &[Point], stamp_ms: u64) {
        self.motion_cells.clear();
        self.arrows.clear();

        let spec = self.map.spec();
        let width = spec.width();
        let height = spec.height();
        let mut hit_cells: Vec<u32> = Vec::with_capacity(points.len());
        for point in points {
            if !point.is_finite() {
                continue;
            }
            let world = pose.transform(*point);
            if let Some((x, y)) = spec.cell_of(world) {
                hit_cells.push((y * width + x) as u32);
            }
        }
        hit_cells.sort_unstable();
        hit_cells.dedup();

        let scan = self.scans;
        for &index in &hit_cells {
            let cell = index as usize;
            let slot = &mut self.hit_counts[cell];
            // A gap means the endpoint moved on; count the cell as fresh when
            // something returns later instead of treating history as static.
            if self.last_hit[cell] + 1 == scan {
                *slot = (*slot + 1).min(PERSISTENT_HITS);
            } else {
                *slot = 1;
            }
            self.last_hit[cell] = scan;
        }
        if self.scans <= WARMUP_SCANS {
            self.tracks.clear();
            return;
        }
        let mut candidates = Vec::new();
        for &index in &hit_cells {
            if self.hit_counts[index as usize] < PERSISTENT_HITS {
                let index = index as usize;
                candidates.push((index % width, index / width));
            }
        }

        let origin = spec.origin();
        let resolution = spec.resolution_m();
        let mut remaining: HashSet<(usize, usize)> = candidates.into_iter().collect();
        let mut clusters = Vec::new();
        while let Some(&start) = remaining.iter().next() {
            remaining.remove(&start);
            let mut queue = VecDeque::new();
            queue.push_back(start);
            let mut cells = Vec::new();
            while let Some((cx, cy)) = queue.pop_front() {
                cells.push((cx, cy));
                for dy in -1isize..=1 {
                    for dx in -1isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = cx as isize + dx;
                        let ny = cy as isize + dy;
                        if nx < 0 || ny < 0 || nx as usize >= width || ny as usize >= height {
                            continue;
                        }
                        let neighbor = (nx as usize, ny as usize);
                        if remaining.remove(&neighbor) {
                            queue.push_back(neighbor);
                        }
                    }
                }
            }
            if cells.len() < MIN_CLUSTER_CELLS || cells.len() > MAX_CLUSTER_CELLS {
                continue;
            }
            let count = cells.len() as f64;
            let x_m = cells
                .iter()
                .map(|&(cx, _)| origin.x_m + (cx as f64 + 0.5) * resolution)
                .sum::<f64>()
                / count;
            let y_m = cells
                .iter()
                .map(|&(_, cy)| origin.y_m + (cy as f64 + 0.5) * resolution)
                .sum::<f64>()
                / count;
            clusters.push(MotionCluster { cells, x_m, y_m });
        }
        clusters.sort_by_key(|cluster| std::cmp::Reverse(cluster.cells.len()));

        let existing_tracks = self.tracks.len();
        let mut matched = vec![false; existing_tracks];
        for cluster in clusters {
            let mut best = None;
            for (index, track) in self.tracks.iter().enumerate().take(existing_tracks) {
                if matched[index] {
                    continue;
                }
                let distance = (track.x_m - cluster.x_m).hypot(track.y_m - cluster.y_m);
                if distance <= TRACK_GATE_M && best.is_none_or(|(_, d): (usize, f64)| distance < d)
                {
                    best = Some((index, distance));
                }
            }
            if let Some((index, _)) = best {
                matched[index] = true;
                let track = &mut self.tracks[index];
                track.x_m = cluster.x_m;
                track.y_m = cluster.y_m;
                track.cells = cluster.cells;
                track.missed = 0;
                update_track(track, stamp_ms);
            } else {
                let mut track = MotionTrack {
                    x_m: cluster.x_m,
                    y_m: cluster.y_m,
                    samples: Vec::new(),
                    cells: cluster.cells,
                    vx_mps: 0.0,
                    vy_mps: 0.0,
                    missed: 0,
                };
                update_track(&mut track, stamp_ms);
                self.tracks.push(track);
            }
        }
        for (index, track) in self.tracks.iter_mut().enumerate().take(existing_tracks) {
            if !matched[index] {
                track.missed = track.missed.saturating_add(1);
            }
        }
        self.tracks
            .retain(|track| track.missed <= TRACK_MISSED_SCANS);

        for track in &self.tracks {
            if track.missed > 0 {
                continue;
            }
            let speed = track.vx_mps.hypot(track.vy_mps);
            if speed < MOTION_MIN_SPEED_MPS {
                continue;
            }
            self.motion_cells.extend_from_slice(&track.cells);
            self.arrows.push(MotionArrow {
                x_m: track.x_m,
                y_m: track.y_m,
                vx_mps: track.vx_mps,
                vy_mps: track.vy_mps,
            });
        }
    }

    /// The map with the moving-return overlay, as served to the page.
    fn view(&self) -> LiveMapView {
        LiveMapView::build(&self.map, &self.motion_cells, self.arrows.clone())
    }

    fn report(
        &self,
        state: String,
        occupied_cells: usize,
        free_cells: usize,
        view_revision: u64,
    ) -> MappingReport {
        let heights = self.map.height_stats();
        MappingReport {
            pose: Some(self.pose),
            state,
            scans: self.scans,
            skipped_scans: self.skipped_scans,
            rays: self.rays,
            occupied_updates: self.occupied_updates,
            free_updates: self.free_updates,
            outside: self.outside,
            occupied_cells,
            free_cells,
            moving_cells: self.motion_cells.len(),
            moving_tracks: self.arrows.len(),
            revision: self.revision,
            view_revision,
            height_cells: heights.cells,
            height_layers: heights.used_layers(),
            height_min_m: heights.min_m,
            height_max_m: heights.max_m,
            tracking: self.tracking_report(),
        }
    }

    /// Wheel-mode scan matching diagnostics for the live card and event log.
    fn tracking_report(&self) -> Option<MappingTrackingReport> {
        let tracker = self.map_tracker.as_ref()?;
        let outcome = self.last_track;
        Some(MappingTrackingReport {
            matched: tracker.matched_scans(),
            rejected: tracker.rejected_matches(),
            consecutive_rejected: self.consecutive_rejected,
            degraded: self.consecutive_rejected >= TRACK_REJECT_WARN,
            last_attempted: outcome.is_some_and(|outcome| outcome.attempted),
            last_accepted: outcome.is_some_and(|outcome| outcome.accepted),
            last_rms_m: outcome.and_then(|outcome| outcome.rms_m),
            last_inliers: outcome.and_then(|outcome| outcome.inliers),
            last_used: outcome.and_then(|outcome| outcome.used),
            last_correction_m: outcome.map(|outcome| outcome.correction_m),
            last_correction_deg: outcome.map(|outcome| outcome.correction_rad.to_degrees()),
            last_reason: outcome
                .and_then(|outcome| outcome.reason)
                .map(str::to_owned),
            odom_offset_m: self.odom_offset_m,
            odom_offset_deg: self.odom_offset_deg,
        })
    }
}

/// Appends the newest centroid to a track's window and recomputes velocity
/// from the oldest remaining sample to the newest.
fn update_track(track: &mut MotionTrack, stamp_ms: u64) {
    track.samples.push((stamp_ms, track.x_m, track.y_m));
    let cutoff = stamp_ms.saturating_sub(MOTION_WINDOW_MS);
    while track.samples.len() > 1 && track.samples[0].0 < cutoff {
        track.samples.remove(0);
    }
    let first = track.samples[0];
    let last = *track.samples.last().expect("track has a sample");
    let span_ms = last.0.saturating_sub(first.0);
    if span_ms >= MOTION_MIN_SPAN_MS {
        let dt = span_ms as f64 / 1000.0;
        track.vx_mps = (last.1 - first.1) / dt;
        track.vy_mps = (last.2 - first.2) / dt;
    } else {
        track.vx_mps = 0.0;
        track.vy_mps = 0.0;
    }
}

/// State for one active live mapping session.
struct ActiveMapping {
    mapper: LiveMapper,
    last_stamp: Option<u64>,
    last_view: Option<Instant>,
    last_error: Option<String>,
    occupied_cells: usize,
    free_cells: usize,
    view_revision: u64,
    tracking_watch: TrackingWatch,
}

/// Emits one event when live wheel tracking degrades and one on recovery.
#[derive(Default)]
struct TrackingWatch {
    degraded: bool,
}

impl TrackingWatch {
    fn observe(
        &mut self,
        tracking: Option<&MappingTrackingReport>,
    ) -> Option<(&'static str, String)> {
        let tracking = tracking?;
        if tracking.degraded && !self.degraded {
            self.degraded = true;
            let reason = tracking
                .last_reason
                .as_deref()
                .unwrap_or("scan match was not trusted");
            return Some((
                "warn",
                format!(
                    "mapping tracker rejected {} consecutive scans (last: {reason}); pose is following wheel odometry",
                    tracking.consecutive_rejected
                ),
            ));
        }
        if self.degraded
            && tracking.last_accepted
            && tracking.matched > 0
            && tracking.consecutive_rejected == 0
        {
            self.degraded = false;
            let detail = match (
                tracking.last_rms_m,
                tracking.last_inliers,
                tracking.last_used,
            ) {
                (Some(rms), Some(inliers), Some(used)) => {
                    format!(" (RMS {rms:.3} m, {inliers}/{used} inliers)")
                }
                _ => String::new(),
            };
            return Some((
                "info",
                format!("mapping tracker recovered{detail}: map match accepted again"),
            ));
        }
        None
    }
}

impl ActiveMapping {
    fn final_report(&mut self, state: String) -> MappingReport {
        let counts = self.mapper.map.counts();
        self.occupied_cells = counts.occupied;
        self.free_cells = counts.free;
        self.mapper.report(
            state,
            self.occupied_cells,
            self.free_cells,
            self.view_revision,
        )
    }
}

fn replay_mode(mode: MappingMode) -> ReplayMode {
    match mode {
        MappingMode::Wheel => ReplayMode::Wheel,
        MappingMode::Handheld => ReplayMode::Handheld,
        MappingMode::Stationary => ReplayMode::Stationary,
    }
}

/// Replays the closed session file into a production map and saves it next to
/// the recording. Runs on the blocking pool so a long walk never stalls scans.
fn save_mapping_file(
    session_path: &Path,
    config: &MappingConfig,
    anchor: Option<Pose>,
    anchor_session: Option<u64>,
    saved_ms: u64,
) -> Result<SavedMap, String> {
    let file = fs::File::open(session_path)
        .map_err(|error| format!("cannot open {}: {error}", session_path.display()))?;
    let grid = GridSpec::new(
        Point::new(config.origin_m[0], config.origin_m[1]),
        config.resolution_m,
        config.cells[0],
        config.cells[1],
    )
    .map_err(|error| format!("grid: {error}"))?;
    let mut reader = Reader::new(BufReader::new(file));
    let mut replay = None;
    let mut line = 0u64;
    while let Some(record) = reader.next_record() {
        line += 1;
        let record =
            record.map_err(|error| format!("{} line {line}: {error}", session_path.display()))?;
        match record {
            Record::Meta { scan, odom, .. } => {
                replay = Some(
                    Replay::new(
                        scan,
                        odom,
                        ReplayConfig {
                            grid,
                            map: MapConfig::default(),
                            start: Pose::ZERO,
                            mode: replay_mode(config.mode),
                        },
                    )
                    .map_err(|error| format!("{} line {line}: {error}", session_path.display()))?,
                );
            }
            record => {
                let replay = replay.as_mut().ok_or_else(|| {
                    format!(
                        "{} line {line}: the recording starts without a meta line",
                        session_path.display()
                    )
                })?;
                replay
                    .push(&record)
                    .map_err(|error| format!("{} line {line}: {error}", session_path.display()))?;
            }
        }
    }
    let Some(replay) = replay else {
        return Err("the recording is empty".to_owned());
    };
    let (mut map, stats) = replay
        .finish()
        .map_err(|error| format!("{}: {error}", session_path.display()))?;
    if stats.scans == 0 {
        return Err("the recording contains no complete scans".to_owned());
    }
    if let Some(anchor) = anchor {
        map.set_anchor_with_session(anchor, anchor_session)
            .map_err(|error| format!("map anchor: {error}"))?;
    }
    let counts = map.counts();
    let bytes = map.encode();
    // Validate before writing so a damaged encoding never replaces a good map.
    OccupancyMap::decode(&bytes).map_err(|error| format!("encoded map is invalid: {error}"))?;
    let path = unique_map_path(Path::new(&config.directory), saved_ms)?;
    write_map_atomic(&path, &bytes)?;
    Ok(SavedMap {
        path: path.display().to_string(),
        scans: stats.scans,
        skipped_scans: stats.skipped_scans,
        occupied_cells: counts.occupied,
        free_cells: counts.free,
        outside: stats.outside,
        matched_scans: stats.matched_scans,
        rejected_matches: stats.rejected_matches,
        keyframes: stats.keyframes,
        loop_closures: stats.loop_closures,
        graph_correction_m: stats.graph_correction_m,
        height_cells: stats.height_cells,
        height_layers: stats.height_layers,
        height_min_m: stats.height_min_m,
        height_max_m: stats.height_max_m,
    })
}

fn unique_map_path(directory: &Path, stamp_ms: u64) -> Result<PathBuf, String> {
    fs::create_dir_all(directory)
        .map_err(|error| format!("cannot create {}: {error}", directory.display()))?;
    for suffix in 0u32..1000 {
        let name = if suffix == 0 {
            format!("map-{stamp_ms}.map")
        } else {
            format!("map-{stamp_ms}-{suffix}.map")
        };
        let path = directory.join(name);
        if !path.exists() {
            return Ok(path);
        }
    }
    Err(format!(
        "cannot name a map in {}: too many files share this timestamp",
        directory.display()
    ))
}

fn write_map_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let name = path
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("map");
    let temp = path.with_file_name(format!(".{name}.tmp-{}", std::process::id()));
    let _ = fs::remove_file(&temp);
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temp)
        .map_err(|error| format!("cannot create {}: {error}", temp.display()))?;
    if let Err(error) = file.write_all(bytes).and_then(|_| file.sync_all()) {
        let _ = fs::remove_file(&temp);
        return Err(format!("cannot write {}: {error}", temp.display()));
    }
    drop(file);
    if let Err(error) = fs::rename(&temp, path) {
        let _ = fs::remove_file(&temp);
        return Err(format!("cannot replace {}: {error}", path.display()));
    }
    Ok(())
}

async fn live_mapper_for(
    state: &MissionState,
    config: &MappingConfig,
) -> Result<LiveMapper, String> {
    // Wheel mode anchors the mapping frame at the odometry pose when the
    // preview or session starts; without calibrated geometry the prior would be
    // meaningless, so refuse before allocating the grid.
    let odom_base = if config.mode == MappingMode::Wheel {
        Some(
            state
                .localization_prior()
                .await
                .ok_or_else(|| "wheel mapping needs calibrated wheel geometry".to_owned())?,
        )
    } else {
        None
    };
    let mut mapper = LiveMapper::new(config, LIDAR_BINS)?;
    if let Some(base) = odom_base {
        mapper.odom_base = base;
    }
    Ok(mapper)
}

async fn start_mapping_session(
    state: &MissionState,
    recorder: &MappingRecorder,
    config: &MappingConfig,
) -> Result<ActiveMapping, MappingStartError> {
    let mapper = match live_mapper_for(state, config).await {
        Ok(mapper) => mapper,
        Err(message) => {
            state.fail_mapping_start(message.clone()).await;
            return Err(MappingStartError::Failed(message));
        }
    };
    let session_path = match recorder.start(Path::new(&config.directory), unix_ms()) {
        Ok(path) => path,
        Err(message) => {
            log::error!("mapping session cannot start: {message}");
            state.fail_mapping_start(message.clone()).await;
            return Err(MappingStartError::Failed(message));
        }
    };
    // Only revolutions newer than this point feed the preview. While the
    // recording closes, one scan published before the file opened may be
    // skipped from the preview; it is safer than previewing a scan the saved
    // file does not hold.
    let start_after = state.latest_scan().await.map(|scan| scan.stamp_ms);
    log::info!("mapping session recording to {}", session_path.display());
    let report = mapper.report("waiting for scan".to_owned(), 0, 0, 0);
    state
        .begin_mapping_session(report, session_path.display().to_string())
        .await;
    Ok(ActiveMapping {
        mapper,
        last_stamp: start_after,
        last_view: None,
        last_error: None,
        occupied_cells: 0,
        free_cells: 0,
        view_revision: 0,
        tracking_watch: TrackingWatch::default(),
    })
}

async fn stop_mapping_session(
    state: &MissionState,
    recorder: &MappingRecorder,
    config: &MappingConfig,
    mut current: ActiveMapping,
) -> (Result<(), MappingStopError>, ActiveMapping) {
    let Some(info) = recorder.close().await else {
        let message = "mapping recording was not active".to_owned();
        let report = current.final_report(format!("map error: {message}"));
        state
            .finish_mapping_session(report, Err(message.clone()))
            .await;
        return (Err(MappingStopError::Failed(message)), current);
    };
    if let Some(error) = info.last_error {
        let message = format!("mapping recording failed: {error}");
        log::error!("{message}");
        let report = current.final_report(format!("map error: {message}"));
        state
            .finish_mapping_session(report, Err(message.clone()))
            .await;
        return (Err(MappingStopError::Failed(message)), current);
    }
    if info.dropped > 0 {
        let message = format!("mapping recording dropped {} records", info.dropped);
        log::error!("{message}");
        let report = current.final_report(format!("map error: {message}"));
        state
            .finish_mapping_session(report, Err(message.clone()))
            .await;
        return (Err(MappingStopError::Failed(message)), current);
    }
    let Some(session_path) = info.path.map(PathBuf::from) else {
        let message = "mapping recording has no path".to_owned();
        let report = current.final_report(format!("map error: {message}"));
        state
            .finish_mapping_session(report, Err(message.clone()))
            .await;
        return (Err(MappingStopError::Failed(message)), current);
    };
    let report = current.final_report("saving map".to_owned());
    state.mark_mapping_saving(report).await;
    log::info!(
        "mapping session stopped; replaying {} into a map",
        session_path.display()
    );
    let replay_config = config.clone();
    let replay_path = session_path.clone();
    let anchor = (config.mode == MappingMode::Wheel).then_some(current.mapper.odom_base);
    let anchor_session = anchor.map(|_| state.odometry_session());
    let saved_ms = unix_ms();
    let result = match tokio::task::spawn_blocking(move || {
        save_mapping_file(
            &replay_path,
            &replay_config,
            anchor,
            anchor_session,
            saved_ms,
        )
    })
    .await
    {
        Ok(result) => result,
        Err(error) => Err(format!("map replay task failed: {error}")),
    };
    let mut save_warning = None;
    match &result {
        Ok(saved) => {
            log::info!(
                "mapping session saved {}: {} scans ({} skipped), {} occupied / {} free cells, {} matched / {} rejected matches, {} keyframes / {} loop closures",
                saved.path,
                saved.scans,
                saved.skipped_scans,
                saved.occupied_cells,
                saved.free_cells,
                saved.matched_scans,
                saved.rejected_matches,
                saved.keyframes,
                saved.loop_closures
            );
            let attempts = saved.matched_scans + saved.rejected_matches;
            if attempts >= TRACK_SAVE_MIN_ATTEMPTS
                && saved.rejected_matches as f64 / attempts as f64
                    >= TRACK_SAVE_REJECT_FRACTION_WARN
            {
                save_warning = Some(format!(
                    "saved map tracking rejected {} of {} scan matches; check map alignment and wheel calibration",
                    saved.rejected_matches, attempts
                ));
            }
        }
        Err(message) => log::error!("mapping session save failed: {message}"),
    }
    if let Some(text) = save_warning {
        log::warn!("{text}");
        state.record_event("warn", text).await;
    }
    let report = current.final_report(match &result {
        Ok(_) => "saved map".to_owned(),
        Err(message) => format!("map error: {message}"),
    });
    state.finish_mapping_session(report, result.clone()).await;
    let outcome = result.map(|_| ()).map_err(MappingStopError::Failed);
    (outcome, current)
}

async fn process_mapping_scan(
    state: &MissionState,
    current: &mut ActiveMapping,
    label: &str,
    session_active: bool,
) {
    let Some((scan, attitude, attitude_timeline)) = state.latest_scan_timed().await else {
        return;
    };
    if current.last_stamp.is_some_and(|last| scan.stamp_ms <= last) {
        return;
    }
    let previous_stamp = current.last_stamp;
    current.last_stamp = Some(scan.stamp_ms);
    let (projected, odometry) = if current.mapper.mode == MappingMode::Wheel {
        // Wheel mapping replays with deskew enabled; the live preview applies
        // the same correction, recorded tilt and scan-stamp prior so the
        // operator sees the pose the saved map will use.
        state
            .project_wheel_scan_timed_projected(&scan, attitude, &attitude_timeline, previous_stamp)
            .await
    } else {
        // Bench modes stay at one pose, but bins still have measurement times,
        // so the recorded attitude timeline drives per-bin tilt projection just
        // like wheel mode and replay.
        let period_s = xbot_nav_core::scan_period_s(previous_stamp, scan.stamp_ms);
        let attitude_at = |seconds_before: f64| {
            xbot_nav_core::attitude_at_before(&attitude_timeline, seconds_before).or(attitude)
        };
        let projected = xbot_nav_core::project_scan_timed(
            &scan.ranges_mm,
            period_s,
            LIDAR_MOUNT_YAW_DEG,
            LIDAR_MIRROR,
            LIDAR_MOUNT_Z_M,
            &|_| xbot_nav_core::Pose::ZERO,
            &attitude_at,
        );
        let odometry = state.localization_prior_at(scan.stamp_ms).await;
        (projected, odometry)
    };
    let label = match current.mapper.push_with_prior(
        &projected.points,
        scan.stamp_ms,
        odometry,
        Some(&projected.heights_m),
    ) {
        Ok(changed) => {
            current.last_error = None;
            if changed {
                let now = Instant::now();
                let due = current
                    .last_view
                    .is_none_or(|at| now.saturating_duration_since(at) >= VIEW_PERIOD);
                if due {
                    let counts = current.mapper.map.counts();
                    current.occupied_cells = counts.occupied;
                    current.free_cells = counts.free;
                    state.set_mapping_view(current.mapper.view()).await;
                    current.view_revision = current.mapper.revision;
                    current.last_view = Some(now);
                }
            }
            label.to_owned()
        }
        Err(message) => {
            let text = format!("map error: {message}");
            if current.last_error.as_deref() != Some(message.as_str()) {
                log::error!("bench mapping: {message}");
                current.last_error = Some(message);
            }
            text
        }
    };
    let report = current.mapper.report(
        label,
        current.occupied_cells,
        current.free_cells,
        current.view_revision,
    );
    let event = if session_active {
        current.tracking_watch.observe(report.tracking.as_ref())
    } else {
        None
    };
    state.update_mapping(report).await;
    if let Some((level, text)) = event {
        if level == "warn" {
            log::warn!("{text}");
        } else {
            log::info!("{text}");
        }
        state.record_event(level, text).await;
    }
}

/// Runs until shutdown. While idle it keeps a live preview of the newest
/// revolutions so moving returns stay visible without recording; a session
/// records scans and odometry, replays the closed file into a ready `.map` on
/// stop, and hands the live preview back to the idle monitor.
pub async fn run(
    state: Arc<MissionState>,
    mut config: MappingConfig,
    mut commands: mpsc::Receiver<MappingCommand>,
    shutdown: Arc<Notify>,
) {
    let recorder = state.mapping_recorder();
    state
        .update_mapping(MappingReport {
            state: "idle".to_owned(),
            ..MappingReport::default()
        })
        .await;
    log::info!("bench mapping armed in {} mode", config.mode.label());

    let mut active: Option<ActiveMapping> = None;
    let mut preview: Option<ActiveMapping> = None;
    let mut preview_error: Option<String> = None;
    let mut ticker = tokio::time::interval(POLL_PERIOD);
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);

    loop {
        if active.is_some() {
            tokio::select! {
                _ = shutdown.notified() => {
                    let _ = recorder.close().await;
                    state.cancel_mapping_session().await;
                    return;
                }
                command = commands.recv() => {
                    match command {
                        Some(MappingCommand::Start { reply }) => {
                            let _ = reply.send(Err(MappingStartError::Busy));
                        }
                        Some(MappingCommand::Stop { reply }) => {
                            let current = active.take().expect("active mapping session");
                            let (outcome, mut current) =
                                stop_mapping_session(&state, &recorder, &config, current).await;
                            // Keep the stopped mapper as the live preview so
                            // the page keeps showing scans and moving targets.
                            current.last_error = None;
                            preview = Some(current);
                            preview_error = None;
                            let _ = reply.send(outcome);
                        }
                        Some(MappingCommand::Configure { reply, .. }) => {
                            let _ = reply.send(Err(MappingUpdateError::Busy));
                        }
                        None => {
                            let _ = recorder.close().await;
                            return;
                        }
                    }
                }
                _ = state.scan_ready() => {
                    if let Some(current) = active.as_mut() {
                        process_mapping_scan(&state, current, "mapping", true).await;
                    }
                }
                _ = ticker.tick() => {
                    if let Some(current) = active.as_mut() {
                        process_mapping_scan(&state, current, "mapping", true).await;
                    }
                }
            }
        } else {
            tokio::select! {
                _ = shutdown.notified() => return,
                command = commands.recv() => {
                    match command {
                        Some(MappingCommand::Start { reply }) => {
                            preview = None;
                            preview_error = None;
                            let outcome = start_mapping_session(&state, &recorder, &config).await;
                            let result = match outcome {
                                Ok(current) => {
                                    active = Some(current);
                                    Ok(())
                                }
                                Err(error) => Err(error),
                            };
                            let _ = reply.send(result);
                        }
                        Some(MappingCommand::Stop { reply }) => {
                            let _ = reply.send(Err(MappingStopError::NotActive));
                        }
                        Some(MappingCommand::Configure { config: next, reply }) => {
                            config = next;
                            preview = None;
                            preview_error = None;
                            let _ = reply.send(Ok(()));
                        }
                        None => return,
                    }
                }
                _ = state.scan_ready() => {
                    process_idle_preview(
                        &state,
                        &config,
                        &mut preview,
                        &mut preview_error,
                    )
                    .await;
                }
                _ = ticker.tick() => {
                    process_idle_preview(
                        &state,
                        &config,
                        &mut preview,
                        &mut preview_error,
                    )
                    .await;
                }
            }
        }
    }
}

async fn process_idle_preview(
    state: &MissionState,
    config: &MappingConfig,
    preview: &mut Option<ActiveMapping>,
    preview_error: &mut Option<String>,
) {
    if preview.is_none() {
        match start_idle_preview(state, config).await {
            Ok(current) => {
                *preview = Some(current);
                *preview_error = None;
            }
            Err(message) => {
                if preview_error.as_deref() != Some(message.as_str()) {
                    log::warn!("live preview unavailable: {message}");
                    *preview_error = Some(message.clone());
                    state
                        .update_mapping(MappingReport {
                            state: format!("map error: {message}"),
                            ..MappingReport::default()
                        })
                        .await;
                }
                return;
            }
        }
    }
    if let Some(current) = preview.as_mut() {
        process_mapping_scan(state, current, "live preview", false).await;
    }
}

async fn start_idle_preview(
    state: &MissionState,
    config: &MappingConfig,
) -> Result<ActiveMapping, String> {
    let mapper = live_mapper_for(state, config).await?;
    let last_stamp = state.latest_scan().await.map(|scan| scan.stamp_ms);
    Ok(ActiveMapping {
        mapper,
        last_stamp,
        last_view: None,
        last_error: None,
        occupied_cells: 0,
        free_cells: 0,
        view_revision: 0,
        tracking_watch: TrackingWatch::default(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::TAU;
    use std::time::Duration as StdDuration;
    use xbot_lidar::{ParserStats, Scan, ScanStats};

    const BINS: usize = 720;

    fn mapping_config(mode: MappingMode) -> MappingConfig {
        MappingConfig {
            enabled: true,
            mode,
            origin_m: [-4.0, -3.0],
            cells: [160, 120],
            resolution_m: 0.05,
            directory: "/var/lib/xbot/maps".to_owned(),
        }
    }

    fn room_points(pose: Pose) -> Vec<Point> {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        room.scan(pose, BINS, 0.0, 1)
    }

    fn scan_record(pose: Pose, stamp_ms: u64) -> Scan {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        let mut ranges_mm = Vec::with_capacity(BINS);
        for beam in 0..BINS {
            let angle = beam as f64 * TAU / BINS as f64;
            let range = room.range(origin, pose.yaw_rad + angle);
            ranges_mm.push((range * 1000.0).round() as u16);
        }
        Scan {
            ranges_mm,
            intensities: vec![0; BINS],
            stamp_ms,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: BINS as u32,
        }
    }

    #[test]
    fn stationary_mode_integrates_every_scan_at_the_start_pose() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let points = room_points(Pose::ZERO);
        for index in 1..=3u64 {
            assert!(mapper.push(&points, index * 100).expect("integrate"));
        }
        assert_eq!(mapper.scans, 3);
        assert_eq!(mapper.skipped_scans, 0);
        assert_eq!(mapper.pose, Pose::ZERO);
        assert_eq!(mapper.revision, 3);
        assert_eq!(
            mapper.map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn height_aware_scans_populate_report_and_map_evidence() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let points = room_points(Pose::ZERO);
        let heights: Vec<Option<f64>> = points
            .iter()
            .map(|point| Some(0.375 + 0.1 * (point.y_m.atan2(point.x_m).sin())))
            .collect();
        for index in 1..=3u64 {
            mapper
                .push_with_prior(&points, index * 100, None, Some(&heights))
                .expect("height scan");
        }
        let report = mapper.report("mapping".to_owned(), 0, 0, 0);
        assert!(report.height_cells > 0);
        assert!(report.height_layers >= 1);
        let min_m = report.height_min_m.expect("min height");
        let max_m = report.height_max_m.expect("max height");
        assert!(min_m >= 0.0 && max_m > min_m);
        let stats = mapper.map.height_stats();
        assert_eq!(stats.cells, report.height_cells);
        assert_eq!(stats.used_layers(), report.height_layers);
    }

    #[test]
    fn a_noisy_single_return_cannot_paint_the_live_map() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        // Replace the beams that would reach the far wall around +x with a
        // surface one metre from the sensor: the near wall occludes the far
        // one, as a real object in the scan plane does.
        let mut points = Vec::new();
        for (beam, point) in room_points(Pose::ZERO).into_iter().enumerate() {
            let angle = beam as f64 * TAU / BINS as f64;
            let near = Point::new(angle.cos(), angle.sin());
            let close_to_x_axis = (angle.sin().abs()) < 0.08 && angle.cos() > 0.0;
            points.push(if close_to_x_axis { near } else { point });
        }
        let target = Point::new(1.0, 0.0);
        // One revolution is +0.4 against a 0.9 occupancy threshold.
        assert!(mapper.push(&points, 100).expect("single scan"));
        assert_ne!(
            mapper.map.state(target),
            Some(xbot_nav_core::CellState::Occupied)
        );
        // The same target over three revolutions becomes a real wall.
        assert!(mapper.push(&points, 200).expect("second scan"));
        assert!(mapper.push(&points, 300).expect("third scan"));
        assert_eq!(
            mapper.map.state(target),
            Some(xbot_nav_core::CellState::Occupied)
        );

        // Clean passes clear it: four hits are +1.2 and each pass is -0.4, so
        // six clean scans take the cell below free and out of the map.
        let clean = room_points(Pose::ZERO);
        for index in 4..=9u64 {
            assert!(mapper.push(&clean, index * 100).expect("clean scan"));
        }
        assert_eq!(
            mapper.map.state(target),
            Some(xbot_nav_core::CellState::Free)
        );
    }

    #[test]
    fn a_moving_cluster_is_marked_with_a_direction_arrow() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let clean = room_points(Pose::ZERO);
        let mut stamp = 0u64;
        for _ in 0..20 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("warmup");
        }
        assert!(mapper.motion_cells.is_empty());
        assert!(mapper.arrows.is_empty());

        // Walk a vertical segment across the room at 0.6 m/s.
        let mut x = 0.8;
        for _ in 0..10 {
            stamp += 100;
            let mut points = clean.clone();
            for step in 0..16 {
                let y = -0.15 + 0.02 * step as f64;
                points.push(Point::new(x, y));
            }
            // A second body far enough away to form its own cluster in the
            // same scan, guarding simultaneous track creation.
            for step in 0..16 {
                let y = 1.55 + 0.02 * step as f64;
                points.push(Point::new(-x, y));
            }
            mapper.push(&points, stamp).expect("object scan");
            x += 0.06;
        }
        assert!(!mapper.motion_cells.is_empty());
        assert_eq!(mapper.arrows.len(), 2);
        let forward = mapper
            .arrows
            .iter()
            .find(|arrow| arrow.vx_mps > 0.0)
            .expect("forward arrow");
        assert!(forward.x_m > 1.0, "{forward:?}");
        assert!(forward.vx_mps > 0.3, "{forward:?}");
        assert!(forward.vy_mps.abs() < 0.2, "{forward:?}");
        let backward = mapper
            .arrows
            .iter()
            .find(|arrow| arrow.vx_mps < 0.0)
            .expect("backward arrow");
        assert!(backward.x_m < -1.0, "{backward:?}");
        assert!(backward.vx_mps < -0.3, "{backward:?}");

        // The moving cell mask reaches the published view as moving pixels.
        let view = mapper.view();
        assert!(view.motion.contains('1'));
        assert_eq!(view.arrows.len(), mapper.arrows.len());

        for _ in 0..20 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("clean");
        }
        assert!(mapper.arrows.is_empty());
        assert!(mapper.motion_cells.is_empty());
    }

    #[test]
    fn a_revisited_cell_is_moving_again_after_a_clear_scan() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let clean = room_points(Pose::ZERO);
        let mut stamp = 0u64;
        for _ in 0..20 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("warmup");
        }

        // Hold a vertical surface at +x long enough for every cell on it to be
        // treated as static.
        let x = 1.0;
        let pole: Vec<Point> = (0..26)
            .map(|step| Point::new(x, -0.5 + 0.04 * step as f64))
            .collect();
        for _ in 0..PERSISTENT_HITS + 2 {
            stamp += 100;
            let mut points = clean.clone();
            points.extend(pole.iter().copied());
            mapper.push(&points, stamp).expect("pole");
        }
        let spec = mapper.map.spec();
        let (cx, cy) = spec.cell_of(Point::new(x, 0.0)).expect("pole cell");
        assert_eq!(mapper.hit_counts[cy * spec.width() + cx], PERSISTENT_HITS);

        // Once it leaves, a later body crossing the same empty cells must be
        // detected again instead of inheriting the old static history.
        for _ in 0..3 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("clear");
        }
        let mut offset = -0.2;
        let mut detected = false;
        for _ in 0..12 {
            stamp += 100;
            let mut points = clean.clone();
            for step in 0..8 {
                points.push(Point::new(x, offset - 0.15 + 0.04 * step as f64));
            }
            mapper.push(&points, stamp).expect("moving");
            if mapper.arrows.len() == 1 && mapper.motion_cells.len() >= MIN_CLUSTER_CELLS {
                detected = true;
                break;
            }
            offset += 0.06;
        }
        assert!(detected, "moving body after a cleared area was not tracked");
    }

    #[test]
    fn handheld_mode_skips_weak_scans_and_advances_on_a_match() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Handheld), BINS).expect("mapper");
        assert!(mapper.push(&room_points(Pose::ZERO), 100).expect("first"));
        assert!(!mapper
            .push(&Vec::new(), 200)
            .expect("empty scan is skipped"));
        assert_eq!(mapper.skipped_scans, 1);

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.03,
        };
        assert!(mapper.push(&room_points(truth), 300).expect("match"));
        assert_eq!(mapper.scans, 2);
        assert!(mapper.pose.distance_to(&truth) < 0.02, "{:?}", mapper.pose);
        assert!(
            mapper.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            mapper.pose
        );
    }

    fn composed(base: Pose, local: Pose) -> Pose {
        base.compose(local)
    }

    #[test]
    fn relative_pose_removes_the_session_start_odometry_pose() {
        let base = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let local = Pose {
            x_m: 0.2,
            y_m: -0.1,
            yaw_rad: -0.2,
        };
        let relative = base.relative_to(base.compose(local));
        assert!(relative.distance_to(&local) < 1e-12, "{relative:?}");
        assert!(relative.turn_to(&local).abs() < 1e-12, "{relative:?}");
    }

    #[test]
    fn wheel_mode_places_scans_at_the_odometry_pose() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Wheel), BINS).expect("mapper");
        let base = Pose {
            x_m: 0.8,
            y_m: 1.3,
            yaw_rad: 0.4,
        };
        mapper.odom_base = base;
        assert!(mapper
            .push_with_prior(&room_points(Pose::ZERO), 100, Some(base), None)
            .expect("first"));
        assert_eq!(mapper.pose, Pose::ZERO);

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.03,
            yaw_rad: 0.05,
        };
        assert!(mapper
            .push_with_prior(&room_points(truth), 200, Some(composed(base, truth)), None)
            .expect("second"));
        assert_eq!(mapper.scans, 2);
        assert!(mapper.pose.distance_to(&truth) < 0.02, "{:?}", mapper.pose);
        assert!(
            mapper.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            mapper.pose
        );
        let report = mapper.report("mapping".to_owned(), 0, 0, 0);
        let tracking = report.tracking.expect("wheel tracking report");
        assert_eq!(tracking.matched, 0);
        assert_eq!(tracking.rejected, 0);
        assert!(!tracking.last_attempted);
        assert_eq!(tracking.last_reason.as_deref(), Some("warming up"));
    }

    #[test]
    fn wheel_mode_corrects_accumulated_odometry_drift_against_the_live_map() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Wheel), BINS).expect("mapper");
        let steps = 16u64;
        let step = 0.08;
        let biased_steps = 8u64;
        let odom_bias = 0.04;
        for index in 0..steps {
            let stamp = index * 100;
            let odom_x =
                step * index as f64 + odom_bias * index.saturating_sub(biased_steps) as f64;
            let odom = Pose {
                x_m: odom_x,
                y_m: 0.0,
                yaw_rad: 0.0,
            };
            let truth = Pose {
                x_m: step * index as f64,
                y_m: 0.0,
                yaw_rad: 0.0,
            };
            let points = room_points(truth);
            assert!(mapper
                .push_with_prior(&points, stamp, Some(odom), None)
                .expect("scan"));
        }
        let truth = Pose {
            x_m: step * (steps - 1) as f64,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        assert!(
            mapper.pose.distance_to(&truth) < 0.05,
            "pose {:?} truth {truth:?}",
            mapper.pose
        );
        assert_eq!(
            mapper.map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
        let tracking = mapper
            .report("mapping".to_owned(), 0, 0, 0)
            .tracking
            .expect("wheel tracking report");
        assert!(tracking.matched > 0, "no accepted map match was reported");
        assert_eq!(tracking.consecutive_rejected, 0);
        assert!(!tracking.degraded);
        assert!(tracking.last_accepted);
        assert!(tracking.last_rms_m.expect("rms") <= 0.10);
        assert!(tracking.last_inliers.expect("inliers") >= 60);
        assert!(tracking.last_correction_m.is_some());
        assert!(tracking.odom_offset_m > 0.1, "{tracking:?}");
    }

    #[test]
    fn wheel_mode_reports_consecutive_rejections_until_a_match_recovers() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Wheel), BINS).expect("mapper");
        let scan = room_points(Pose::ZERO);
        for index in 0..5u64 {
            mapper
                .push_with_prior(&scan, index * 100, Some(Pose::ZERO), None)
                .expect("warmup scan");
        }
        let outside: Vec<Point> = (0..200).map(|_| Point::new(50.0, 50.0)).collect();
        for index in 5..10u64 {
            mapper
                .push_with_prior(&outside, index * 100, Some(Pose::ZERO), None)
                .expect("unmatched scan");
        }
        let tracking = mapper
            .report("mapping".to_owned(), 0, 0, 0)
            .tracking
            .expect("wheel tracking report");
        assert_eq!(tracking.matched, 0);
        assert_eq!(tracking.rejected, 5);
        assert_eq!(tracking.consecutive_rejected, 5);
        assert!(tracking.degraded);
        assert!(tracking.last_attempted);
        assert!(!tracking.last_accepted);
        assert_eq!(
            tracking.last_reason.as_deref(),
            Some("too few usable points near mapped walls")
        );

        mapper
            .push_with_prior(&scan, 1000, Some(Pose::ZERO), None)
            .expect("recovered scan");
        let tracking = mapper
            .report("mapping".to_owned(), 0, 0, 0)
            .tracking
            .expect("wheel tracking report");
        assert_eq!(tracking.matched, 1);
        assert_eq!(tracking.consecutive_rejected, 0);
        assert!(!tracking.degraded);
        assert!(tracking.last_accepted);
    }

    #[test]
    fn tracking_watch_reports_degradation_and_recovery_once() {
        let mut watch = TrackingWatch::default();
        assert!(watch.observe(None).is_none());
        let mut tracking = MappingTrackingReport {
            matched: 4,
            rejected: 5,
            consecutive_rejected: 5,
            degraded: true,
            last_attempted: true,
            last_accepted: false,
            last_reason: Some("match RMS is too high".to_owned()),
            ..MappingTrackingReport::default()
        };
        let (level, text) = watch.observe(Some(&tracking)).expect("degrade event");
        assert_eq!(level, "warn");
        assert!(text.contains("5 consecutive"));
        assert!(text.contains("match RMS is too high"));
        assert!(watch.observe(Some(&tracking)).is_none());

        tracking.matched = 5;
        tracking.consecutive_rejected = 0;
        tracking.degraded = false;
        tracking.last_accepted = true;
        tracking.last_rms_m = Some(0.041);
        tracking.last_inliers = Some(140);
        tracking.last_used = Some(180);
        let (level, text) = watch.observe(Some(&tracking)).expect("recovery event");
        assert_eq!(level, "info");
        assert!(text.contains("RMS 0.041 m"));
        assert!(text.contains("140/180"));
        assert!(watch.observe(Some(&tracking)).is_none());
    }

    fn temp_dir(name: &str) -> PathBuf {
        // Unit tests run with the crate as the working directory; keep the
        // scratch files under the workspace target so nothing lands in /tmp.
        let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        path.push("../../target/tmp");
        path.push(name);
        let _ = fs::remove_dir_all(&path);
        path
    }

    fn session_config(mode: MappingMode, directory: &Path) -> MappingConfig {
        MappingConfig {
            directory: directory.display().to_string(),
            ..mapping_config(mode)
        }
    }

    fn detail() -> crate::protocol::Detail {
        crate::protocol::Detail {
            heading_deg: 0.0,
            gyro_x_deg_s: 0.0,
            gyro_y_deg_s: 0.0,
            gyro_z_deg_s: 0.0,
            imu_temp_c: 24.0,
            imu_age_ms: Some(8),
            mainboard_age_ms: Some(8),
            pos_r: 0,
            pos_l: 0,
            current_r_a: 0.0,
            current_l_a: 0.0,
            board_temp_c: 30.0,
            status_code: 0,
            mainboard_status: None,
            compass_point: "N",
            charging: false,
            last_fault: None,
            imu_timeout_count: 0,
            mainboard_link_lost_count: 0,
            crc_failure_count: 0,
            radio_failsafe_count: 0,
        }
    }

    async fn spawn_mapper(
        state: &Arc<MissionState>,
        config: MappingConfig,
    ) -> (Arc<Notify>, tokio::task::JoinHandle<()>) {
        let commands = state
            .take_mapping_commands()
            .await
            .expect("mapping commands");
        let shutdown = Arc::new(Notify::new());
        let task = tokio::spawn(run(state.clone(), config, commands, shutdown.clone()));
        (shutdown, task)
    }

    async fn wait_for_scans(state: &Arc<MissionState>, scans: u64) {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = state.snapshot(Instant::now()).await;
            if snapshot.mapping.scans >= scans {
                return;
            }
            assert!(
                tokio::time::Instant::now() < deadline,
                "mapper did not integrate {scans} scans"
            );
            tokio::time::sleep(StdDuration::from_millis(10)).await;
        }
    }

    async fn publish_scan(state: &Arc<MissionState>, scan: Scan) {
        state.record_scan(&scan, None);
        state
            .lidar_update(
                Instant::now(),
                ParserStats::default(),
                ScanStats::default(),
                0,
                Some(scan),
                None,
                Vec::new(),
            )
            .await;
    }

    #[tokio::test]
    async fn the_task_publishes_a_live_map_and_report() {
        use crate::state::ServiceOptions;

        let directory = temp_dir("mapping-live-preview");
        let config = session_config(MappingMode::Stationary, &directory);
        let state = MissionState::new(ServiceOptions {
            mapping: config.clone(),
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let (shutdown, task) = spawn_mapper(&state, config).await;

        let idle = state.snapshot(Instant::now()).await;
        assert!(!idle.mapping.active);
        assert_eq!(idle.mapping.state, "idle");

        // A scan published before start must not leak into the fresh session.
        publish_scan(&state, scan_record(Pose::ZERO, 50)).await;
        tokio::time::sleep(StdDuration::from_millis(120)).await;
        state.start_mapping().await.expect("start mapping");
        tokio::time::sleep(StdDuration::from_millis(150)).await;
        assert_eq!(state.snapshot(Instant::now()).await.mapping.scans, 0);

        for stamp in 1..=3u64 {
            let scan = scan_record(Pose::ZERO, 100 + stamp * 100);
            publish_scan(&state, scan).await;
            wait_for_scans(&state, stamp).await;
            let snapshot = state.snapshot(Instant::now()).await;
            assert!(snapshot.mapping.enabled);
            assert!(snapshot.mapping.active);
            assert_eq!(snapshot.mapping.mode, "stationary");
            assert_eq!(snapshot.mapping.state, "mapping");
            assert!(snapshot.mapping.view_revision >= 1);
        }

        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.mapping.scans, 3);
        assert!(snapshot.mapping.occupied_cells > 0);
        let view = state.mapping_view().await.expect("live map view");
        assert_eq!((view.map.width, view.map.height), (160, 120));
        assert!(view.map.pixels.contains('2'));
        assert_eq!(view.motion.len(), view.map.width * view.map.height);

        state.stop_mapping().await.expect("stop mapping");
        let saved = state.snapshot(Instant::now()).await;
        assert!(!saved.mapping.active);
        assert!(!saved.mapping.busy);
        assert_eq!(saved.mapping.state, "saved map");
        assert_eq!(saved.mapping.saved_scans, 3);

        // After stopping and saving, the live preview keeps following scans so
        // moving targets stay visible without reopening a recording.
        let saved_revision = saved.mapping.view_revision;
        publish_scan(&state, scan_record(Pose::ZERO, 500)).await;
        tokio::time::sleep(StdDuration::from_millis(300)).await;
        publish_scan(&state, scan_record(Pose::ZERO, 600)).await;
        wait_for_scans(&state, 5).await;
        let live = state.snapshot(Instant::now()).await;
        assert!(!live.mapping.active);
        assert!(!live.mapping.busy);
        assert_eq!(live.mapping.state, "live preview");
        assert_eq!(live.mapping.saved_scans, 3);
        assert!(live.mapping.view_revision > saved_revision);

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
        let _ = fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn stop_records_the_walk_and_saves_a_valid_map() {
        use crate::state::ServiceOptions;

        let directory = temp_dir("mapping-session-save");
        let config = session_config(MappingMode::Stationary, &directory);
        let state = MissionState::new(ServiceOptions {
            mapping: config.clone(),
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let (shutdown, task) = spawn_mapper(&state, config).await;

        state.start_mapping().await.expect("start mapping");
        assert!(matches!(
            state.start_mapping().await,
            Err(MappingStartError::Busy)
        ));
        state.update_detail(Instant::now(), detail()).await;

        for stamp in 1..=3u64 {
            let scan = scan_record(Pose::ZERO, stamp * 100);
            publish_scan(&state, scan).await;
            wait_for_scans(&state, stamp).await;
        }

        let active = state.snapshot(Instant::now()).await;
        assert!(active.mapping.active);
        assert!(!active.mapping.busy);
        let session_path = PathBuf::from(active.mapping.session_path.expect("session path"));
        assert!(session_path.exists());
        assert!(active.mapping.view_revision >= 1);
        assert!(state.mapping_view().await.is_some());

        state.stop_mapping().await.expect("stop and save");
        let snapshot = state.snapshot(Instant::now()).await;
        let mapping = snapshot.mapping;
        assert!(!mapping.active);
        assert!(!mapping.busy);
        assert_eq!(mapping.state, "saved map");
        assert_eq!(mapping.error, None);
        assert_eq!(mapping.saved_scans, 3);
        assert_eq!(mapping.saved_skipped_scans, 0);
        assert_eq!(mapping.saved_outside, 0);
        let saved_path = PathBuf::from(mapping.saved_path.expect("saved path"));
        assert!(saved_path.exists());
        assert_eq!(
            saved_path.parent(),
            Some(directory.as_path()),
            "map is saved beside the session recording"
        );

        let bytes = fs::read(&saved_path).expect("map bytes");
        let decoded = OccupancyMap::decode(&bytes).expect("saved map decodes");
        let spec = decoded.spec();
        assert_eq!((spec.width(), spec.height()), (160, 120));
        let counts = decoded.counts();
        assert_eq!(mapping.saved_occupied_cells, counts.occupied);
        assert_eq!(mapping.saved_free_cells, counts.free);
        assert!(counts.occupied > 0);

        // The session file is independent of the startup [recording] run and
        // holds the meta line, scans and raw odometry for offline replay.
        let content = fs::read_to_string(&session_path).expect("session file");
        let kinds: Vec<String> = content
            .lines()
            .map(|line| {
                let record: serde_json::Value = serde_json::from_str(line).expect("JSON line");
                record["kind"].as_str().expect("record kind").to_owned()
            })
            .collect();
        assert_eq!(kinds[0], "meta");
        assert_eq!(
            kinds.iter().filter(|kind| kind.as_str() == "scan").count(),
            3
        );
        assert_eq!(
            kinds.iter().filter(|kind| kind.as_str() == "odom").count(),
            1
        );

        // A fresh session clears the preview and the previous saved metadata.
        state.start_mapping().await.expect("second start");
        let fresh = state.snapshot(Instant::now()).await;
        assert!(fresh.mapping.active);
        assert_eq!(fresh.mapping.saved_path, None);
        assert_eq!(fresh.mapping.saved_scans, 0);
        assert_eq!(fresh.mapping.scans, 0);
        assert!(fresh.mapping.session_path.is_some());
        assert!(state.mapping_view().await.is_none());
        state.stop_mapping().await.expect_err("empty session fails");

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
        let _ = fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn wheel_mapping_replays_byte_identical_odometry_and_saves_a_map() {
        use crate::state::ServiceOptions;

        let directory = temp_dir("mapping-wheel-save");
        let config = session_config(MappingMode::Wheel, &directory);
        let state = MissionState::new(ServiceOptions {
            mapping: config.clone(),
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let (shutdown, task) = spawn_mapper(&state, config).await;

        state.start_mapping().await.expect("start mapping");
        let start = Instant::now();
        let mut position = 0i32;
        state.update_detail(start, detail()).await;
        tokio::time::sleep(StdDuration::from_millis(60)).await;

        let per_tick = std::f64::consts::TAU * 0.0825 / 90.0;
        for scan_index in 1..=2u64 {
            position += 15;
            let mut sample = detail();
            sample.pos_l = position;
            sample.pos_r = position;
            state
                .update_detail(start + StdDuration::from_millis(60 * scan_index), sample)
                .await;
            let truth = Pose {
                x_m: per_tick * f64::from(position),
                y_m: 0.0,
                yaw_rad: 0.0,
            };
            publish_scan(&state, scan_record(truth, 100 * scan_index)).await;
            wait_for_scans(&state, scan_index).await;
        }

        state.stop_mapping().await.expect("stop and save");
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.mapping.state, "saved map");
        assert_eq!(snapshot.mapping.saved_scans, 2);
        assert_eq!(snapshot.mapping.saved_skipped_scans, 0);
        assert_eq!(snapshot.mapping.saved_matched_scans, 0);
        assert_eq!(snapshot.mapping.saved_rejected_matches, 0);
        assert!(snapshot.mapping.saved_path.is_some());

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
        let _ = fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn an_empty_mapping_session_reports_no_scans() {
        let directory = temp_dir("mapping-session-empty");
        let config = session_config(MappingMode::Stationary, &directory);
        let state = MissionState::new(crate::state::ServiceOptions {
            mapping: config.clone(),
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..crate::state::ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let (shutdown, task) = spawn_mapper(&state, config).await;

        state.start_mapping().await.expect("start mapping");
        let outcome = tokio::time::timeout(Duration::from_secs(5), state.stop_mapping())
            .await
            .expect("stop completes");
        assert!(matches!(outcome, Err(MappingStopError::Failed(_))));
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(!snapshot.mapping.active);
        assert!(!snapshot.mapping.busy);
        assert_eq!(snapshot.mapping.saved_path, None);
        assert_eq!(snapshot.mapping.saved_scans, 0);
        assert!(snapshot.mapping.state.starts_with("map error:"));
        assert!(snapshot
            .mapping
            .error
            .as_deref()
            .is_some_and(|message| message.contains("no complete scans")));

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
        let _ = fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn start_fails_fast_without_a_mapper_task() {
        let directory = temp_dir("mapping-no-task");
        let config = session_config(MappingMode::Stationary, &directory);
        let state = MissionState::new(crate::state::ServiceOptions {
            mapping: config,
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..crate::state::ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let outcome = tokio::time::timeout(Duration::from_secs(1), state.start_mapping())
            .await
            .expect("start does not wait for a missing task");
        assert_eq!(
            outcome,
            Err(MappingStartError::Failed(
                "mapping task is not running".to_owned()
            ))
        );
    }
}
