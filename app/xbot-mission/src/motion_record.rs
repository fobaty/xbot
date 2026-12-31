//! Runtime-toggled 50 Hz motion recording into its own JSONL file.
//!
//! This archive is deliberately separate from the startup `[recording]` run
//! log: the page toggles it while the robot is moving, and each start opens a
//! new bounded file. Frames enter through a non-blocking bounded queue, so a
//! slow card costs records and increments a visible counter instead of
//! stalling the link task.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::io::AsyncWriteExt;
use tokio::sync::{mpsc, Notify};
use xbot_metrics::{BatchSummary, DiffReport, Finding};

use crate::config::MotionRecordingConfig;
use crate::protocol::{profile_name, BenchGains, HoldStatus, Motion, PROFILE_SPEED_CASCADE};
use crate::state::{
    compiled_gains, DRIVE_SPEED_LIMIT_RPM, IMU_MOUNT, LIDAR_BINS, LIDAR_MAX_RANGE_MM,
    LIDAR_MIN_RANGE_MM, ROBOT_TOML_HASH, TOF_CLEAR_MM, TOF_ENABLED, TOF_STOP_MM, TOF_ZONE_MASK,
    WHEELBASE_M, WHEEL_RADIUS_M, WHEEL_SPEED_LIMIT_RPM, WHEEL_TICKS_PER_REV,
};

/// Schema version carried on every motion record line.
pub const MOTION_RECORD_VERSION: u32 = 1;

/// 50 Hz frames plus events and bursts; a slow writer hits the drop counter
/// before memory grows unbounded.
const QUEUE_CAPACITY: usize = 1024;
/// Detailed findings kept in the snapshot; the batch summary still carries the
/// complete rule and severity counts for a long run.
const ANALYSIS_FINDINGS_LIMIT: usize = 100;

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionGeometry {
    pub wheel_radius_m: f32,
    pub wheelbase_m: Option<f64>,
    pub ticks_per_rev: Option<u32>,
}

/// Snapshot of the LiDAR used alongside a 50 Hz motion frame. It is a reference
/// (stamp, age and forward clearance), not the full range array.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LidarRef {
    pub stamp_ms: u64,
    pub age_ms: u64,
    pub stale: bool,
    pub points: u32,
    pub coverage: f32,
    /// Closest return inside +/-30 degrees of forward; `None` when no bin in
    /// that sector held a valid return.
    pub front_clearance_mm: Option<u16>,
}

/// Latest decoded `HOLD_STATUS` frame paired with one 50 Hz MOTION frame.
/// `stale` uses the same command timeout as `snapshot.motion`.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HoldStatusRef {
    pub age_ms: u64,
    pub stale: bool,
    #[serde(flatten)]
    pub hold: HoldStatus,
}

/// One line of a motion recording.
#[derive(Clone, Debug, Serialize)]
#[serde(
    tag = "kind",
    rename_all = "snake_case",
    rename_all_fields = "camelCase"
)]
pub enum MotionRecord {
    Meta {
        v: u32,
        created_ms: u64,
        source: String,
        robot_toml_hash: &'static str,
        gains: BenchGains,
        geometry: MotionGeometry,
        imu_mount: &'static str,
        profile: u8,
        profile_name: &'static str,
        drive_speed_limit_rpm: f32,
        wheel_speed_limit_rpm: f32,
        tof_enabled: bool,
        tof_zone_mask: u64,
        tof_stop_mm: u16,
        tof_clear_mm: u16,
        lidar_bins: usize,
        lidar_min_range_mm: u16,
        lidar_max_range_mm: u16,
    },
    Motion {
        v: u32,
        uptime_ms: u64,
        unix_ms: u64,
        #[serde(flatten)]
        motion: Motion,
        lidar: Option<LidarRef>,
        #[serde(skip_serializing_if = "Option::is_none")]
        hold_status: Option<HoldStatusRef>,
    },
    Event {
        v: u32,
        uptime_ms: u64,
        unix_ms: u64,
        level: String,
        text: String,
    },
}

/// Result of the automatic offline analysis run when a motion run completes.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionAnalysisInfo {
    /// `idle`, `running`, `complete` or `error`.
    pub status: &'static str,
    pub run_file: Option<String>,
    pub previous_file: Option<String>,
    pub analyzed_unix_ms: Option<u64>,
    pub summary: Option<BatchSummary>,
    pub findings: Vec<Finding>,
    pub findings_total: u64,
    pub diff: Option<DiffReport>,
    pub error: Option<String>,
}

impl Default for MotionAnalysisInfo {
    fn default() -> Self {
        Self {
            status: "idle",
            run_file: None,
            previous_file: None,
            analyzed_unix_ms: None,
            summary: None,
            findings: Vec::new(),
            findings_total: 0,
            diff: None,
            error: None,
        }
    }
}

/// Recording status published in `snapshot.motionRecording`, separate from the
/// startup run log in `snapshot.recording`.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionRunInfo {
    pub active: bool,
    /// True when this run was started automatically by the ARM transition.
    pub auto: bool,
    pub path: Option<String>,
    pub written: u64,
    pub bytes: u64,
    pub dropped: u64,
    pub last_error: Option<String>,
    pub stop_reason: Option<String>,
    pub started_unix_ms: Option<u64>,
    pub max_file_bytes: u64,
    pub max_duration_ms: u64,
    pub robot_toml_hash: &'static str,
    pub imu_mount: &'static str,
    pub analysis: MotionAnalysisInfo,
}

#[derive(Debug, PartialEq, Eq)]
pub enum MotionStartError {
    Busy,
    Failed(String),
}

impl std::fmt::Display for MotionStartError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Busy => formatter.write_str("motion recording is already active"),
            Self::Failed(message) => formatter.write_str(message),
        }
    }
}

/// Handle shared by the link task, event log and web routes.
#[derive(Clone)]
pub struct MotionLog {
    config: MotionRecordingConfig,
    current: Arc<Mutex<Option<Arc<Run>>>>,
    lifecycle: Arc<tokio::sync::Mutex<()>>,
    analysis: Arc<Mutex<AnalysisState>>,
}

struct Run {
    sender: mpsc::Sender<MotionRecord>,
    stop: Arc<Notify>,
    task: Mutex<Option<tokio::task::JoinHandle<()>>>,
    path: PathBuf,
    auto: bool,
    written: AtomicU64,
    bytes: AtomicU64,
    dropped: AtomicU64,
    last_error: Mutex<Option<String>>,
    stop_reason: Mutex<Option<String>>,
    accepting: AtomicBool,
    running: AtomicBool,
    started_unix_ms: u64,
    max_file_bytes: u64,
    max_duration_ms: u64,
}

#[derive(Default)]
struct AnalysisState {
    info: MotionAnalysisInfo,
    generation: u64,
}

impl MotionLog {
    pub fn new(config: MotionRecordingConfig) -> Self {
        Self {
            config,
            current: Arc::new(Mutex::new(None)),
            lifecycle: Arc::new(tokio::sync::Mutex::new(())),
            analysis: Arc::new(Mutex::new(AnalysisState::default())),
        }
    }

    pub fn info(&self) -> MotionRunInfo {
        let analysis = self
            .analysis
            .lock()
            .expect("motion analysis lock")
            .info
            .clone();
        let run = self.current.lock().expect("motion log lock").clone();
        let Some(run) = run else {
            return MotionRunInfo {
                active: false,
                auto: false,
                path: None,
                written: 0,
                bytes: 0,
                dropped: 0,
                last_error: None,
                stop_reason: None,
                started_unix_ms: None,
                max_file_bytes: self.config.max_file_bytes(),
                max_duration_ms: self.config.max_duration_ms(),
                robot_toml_hash: ROBOT_TOML_HASH,
                imu_mount: IMU_MOUNT,
                analysis,
            };
        };
        let last_error = run.last_error.lock().expect("motion error lock").clone();
        let stop_reason = run.stop_reason.lock().expect("motion stop lock").clone();
        MotionRunInfo {
            active: run.accepting.load(Ordering::Acquire),
            auto: run.auto,
            path: Some(run.path.display().to_string()),
            written: run.written.load(Ordering::Relaxed),
            bytes: run.bytes.load(Ordering::Relaxed),
            dropped: run.dropped.load(Ordering::Relaxed),
            last_error,
            stop_reason,
            started_unix_ms: Some(run.started_unix_ms),
            max_file_bytes: run.max_file_bytes,
            max_duration_ms: run.max_duration_ms,
            robot_toml_hash: ROBOT_TOML_HASH,
            imu_mount: IMU_MOUNT,
            analysis,
        }
    }

    /// Opens a new bounded file for a manual start. Fails while a run is
    /// still active.
    pub async fn start(&self) -> Result<(), MotionStartError> {
        self.start_run(false).await
    }

    /// Opens a new bounded file for an ARM-triggered automatic start.
    pub async fn start_auto(&self) -> Result<(), MotionStartError> {
        self.start_run(true).await
    }

    async fn start_run(&self, auto: bool) -> Result<(), MotionStartError> {
        let _guard = self.lifecycle.lock().await;
        let previous = self.current.lock().expect("motion log lock").clone();
        if let Some(previous) = previous {
            if previous.accepting.load(Ordering::Acquire) {
                return Err(MotionStartError::Busy);
            }
            let task = previous.task.lock().expect("motion task lock").take();
            if let Some(task) = task {
                let _ = task.await;
            }
        }

        let directory = PathBuf::from(&self.config.directory);
        std::fs::create_dir_all(&directory).map_err(|error| {
            MotionStartError::Failed(format!("cannot create {}: {error}", directory.display()))
        })?;
        let created_ms = unix_ms();
        let (path, file) = create_run_file(&directory, created_ms).map_err(|error| {
            MotionStartError::Failed(format!("cannot create motion run: {error}"))
        })?;
        prune_old_runs(&directory, self.config.max_files);
        log::info!("motion recording to {}", path.display());

        let meta = MotionRecord::Meta {
            v: MOTION_RECORD_VERSION,
            created_ms,
            source: format!("xbot-mission {}", env!("CARGO_PKG_VERSION")),
            robot_toml_hash: ROBOT_TOML_HASH,
            gains: compiled_gains(),
            geometry: MotionGeometry {
                wheel_radius_m: WHEEL_RADIUS_M,
                wheelbase_m: WHEELBASE_M,
                ticks_per_rev: WHEEL_TICKS_PER_REV,
            },
            imu_mount: IMU_MOUNT,
            profile: PROFILE_SPEED_CASCADE,
            profile_name: profile_name(PROFILE_SPEED_CASCADE),
            drive_speed_limit_rpm: DRIVE_SPEED_LIMIT_RPM,
            wheel_speed_limit_rpm: WHEEL_SPEED_LIMIT_RPM,
            tof_enabled: TOF_ENABLED,
            tof_zone_mask: TOF_ZONE_MASK,
            tof_stop_mm: TOF_STOP_MM,
            tof_clear_mm: TOF_CLEAR_MM,
            lidar_bins: LIDAR_BINS,
            lidar_min_range_mm: LIDAR_MIN_RANGE_MM,
            lidar_max_range_mm: LIDAR_MAX_RANGE_MM,
        };

        let (sender, receiver) = mpsc::channel(QUEUE_CAPACITY);
        let stop = Arc::new(Notify::new());
        let max_file_bytes = self.config.max_file_bytes();
        let max_duration_ms = self.config.max_duration_ms();
        let run = Arc::new(Run {
            sender,
            stop: stop.clone(),
            task: Mutex::new(None),
            path,
            auto,
            written: AtomicU64::new(0),
            bytes: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            last_error: Mutex::new(None),
            stop_reason: Mutex::new(None),
            accepting: AtomicBool::new(true),
            running: AtomicBool::new(true),
            started_unix_ms: created_ms,
            max_file_bytes,
            max_duration_ms,
        });
        let writer_run = run.clone();
        let task = tokio::spawn(writer_task(
            tokio::fs::File::from_std(file),
            receiver,
            stop,
            meta,
            writer_run,
            self.analysis.clone(),
        ));
        *run.task.lock().expect("motion task lock") = Some(task);
        *self.current.lock().expect("motion log lock") = Some(run);
        Ok(())
    }

    /// Stops accepting records, flushes the queue and waits for the file.
    pub async fn stop(&self) -> bool {
        let _guard = self.lifecycle.lock().await;
        let run = self.current.lock().expect("motion log lock").clone();
        let Some(run) = run else {
            return false;
        };
        let was_active = run.accepting.swap(false, Ordering::AcqRel);
        run.stop.notify_one();
        let task = run.task.lock().expect("motion task lock").take();
        if let Some(task) = task {
            let _ = task.await;
        }
        run.running.store(false, Ordering::Release);
        was_active
    }

    fn send(&self, make: impl FnOnce() -> MotionRecord) {
        let run = self.current.lock().expect("motion log lock").clone();
        let Some(run) = run else {
            return;
        };
        if !run.accepting.load(Ordering::Acquire) {
            return;
        }
        match run.sender.try_send(make()) {
            Ok(()) => {}
            Err(mpsc::error::TrySendError::Full(_)) | Err(mpsc::error::TrySendError::Closed(_)) => {
                run.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    pub fn record_motion(
        &self,
        uptime_ms: u64,
        motion: Motion,
        lidar: Option<LidarRef>,
        hold_status: Option<HoldStatusRef>,
    ) {
        self.send(|| MotionRecord::Motion {
            v: MOTION_RECORD_VERSION,
            uptime_ms,
            unix_ms: unix_ms(),
            motion,
            lidar,
            hold_status,
        });
    }

    pub fn record_event(&self, uptime_ms: u64, level: &str, text: &str) {
        self.send(|| MotionRecord::Event {
            v: MOTION_RECORD_VERSION,
            uptime_ms,
            unix_ms: unix_ms(),
            level: level.to_owned(),
            text: text.to_owned(),
        });
    }
}

fn create_run_file(directory: &Path, created_ms: u64) -> std::io::Result<(PathBuf, std::fs::File)> {
    for suffix in 0u32..1000 {
        let name = if suffix == 0 {
            format!("motion-{created_ms}.jsonl")
        } else {
            format!("motion-{created_ms}-{suffix}.jsonl")
        };
        let path = directory.join(name);
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path)
        {
            Ok(file) => return Ok((path, file)),
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        }
    }
    Err(std::io::Error::new(
        std::io::ErrorKind::AlreadyExists,
        "too many motion run files with the same timestamp",
    ))
}

/// Orders `motion-<ms>.jsonl` and same-millisecond `motion-<ms>-<n>.jsonl`
/// runs chronologically; plain lexicographic order sorts the suffix before the
/// unsuffixed file because `-` precedes `.`.
fn motion_run_key(path: &Path) -> Option<(u64, u32)> {
    let name = path.file_name()?.to_str()?;
    let rest = name.strip_prefix("motion-")?.strip_suffix(".jsonl")?;
    match rest.split_once('-') {
        Some((created_ms, suffix)) => Some((created_ms.parse().ok()?, suffix.parse().ok()?)),
        None => Some((rest.parse().ok()?, 0)),
    }
}

fn prune_old_runs(directory: &Path, max_files: u32) {
    let entries = match std::fs::read_dir(directory) {
        Ok(entries) => entries,
        Err(error) => {
            log::warn!("cannot list {}: {error}", directory.display());
            return;
        }
    };
    let mut files: Vec<(u64, u32, PathBuf)> = entries
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter_map(|path| {
            let key = motion_run_key(&path)?;
            Some((key.0, key.1, path))
        })
        .collect();
    files.sort_by_key(|(created_ms, suffix, _)| (*created_ms, *suffix));
    let keep = max_files.max(1) as usize;
    let remove = files.len().saturating_sub(keep);
    for (_, _, path) in files.into_iter().take(remove) {
        if let Err(error) = std::fs::remove_file(&path) {
            log::warn!("cannot prune {}: {error}", path.display());
        }
    }
}

fn encode(record: &MotionRecord) -> Result<String, serde_json::Error> {
    serde_json::to_string(record)
}

async fn writer_task(
    mut file: tokio::fs::File,
    mut receiver: mpsc::Receiver<MotionRecord>,
    stop: Arc<Notify>,
    meta: MotionRecord,
    run: Arc<Run>,
    analysis: Arc<Mutex<AnalysisState>>,
) {
    let started = tokio::time::Instant::now();
    let mut outcome: Result<Option<&'static str>, String> =
        write_meta(&mut file, &meta, &run).await;
    if outcome.is_ok() {
        loop {
            tokio::select! {
                biased;
                record = receiver.recv() => match record {
                    Some(record) => match write_one(&mut file, &record, &run, started).await {
                        Ok(None) => {}
                        Ok(Some(reason)) => {
                            outcome = Ok(Some(reason));
                            break;
                        }
                        Err(error) => {
                            outcome = Err(error);
                            break;
                        }
                    },
                    None => break,
                },
                _ = stop.notified() => {
                    // Stop accepting new records and drain everything already
                    // queued so an explicit stop flushes a clean tail.
                    receiver.close();
                    while let Ok(record) = receiver.try_recv() {
                        match write_one(&mut file, &record, &run, started).await {
                            Ok(None) => {}
                            Ok(Some(reason)) => {
                                outcome = Ok(Some(reason));
                                break;
                            }
                            Err(error) => {
                                outcome = Err(error);
                                break;
                            }
                        }
                    }
                    break;
                }
            }
        }
    }

    run.accepting.store(false, Ordering::Release);
    match &outcome {
        Ok(Some(reason)) => {
            *run.stop_reason.lock().expect("motion stop lock") = Some((*reason).to_owned());
            log::info!("motion recording stopped: {reason}");
        }
        Err(error) => {
            log::error!("motion recording stopped: {error}");
            *run.last_error.lock().expect("motion error lock") = Some(error.clone());
        }
        Ok(None) => {}
    }
    if let Err(error) = file.flush().await {
        log::error!("cannot flush motion recording: {error}");
        *run.last_error.lock().expect("motion error lock") = Some(error.to_string());
    } else if let Err(error) = file.sync_all().await {
        log::error!("cannot sync motion recording: {error}");
        *run.last_error.lock().expect("motion error lock") = Some(error.to_string());
    }
    run.running.store(false, Ordering::Release);
    drop(file);
    spawn_analysis(analysis, run.path.clone());
}

fn spawn_analysis(analysis: Arc<Mutex<AnalysisState>>, path: PathBuf) {
    let generation = {
        let mut state = analysis.lock().expect("motion analysis lock");
        state.generation = state.generation.wrapping_add(1);
        let generation = state.generation;
        state.info = MotionAnalysisInfo {
            status: "running",
            run_file: Some(path.display().to_string()),
            ..MotionAnalysisInfo::default()
        };
        generation
    };
    let task = tokio::task::spawn_blocking(move || analyze_completed_run(&path));
    tokio::spawn(async move {
        let result = match task.await {
            Ok(result) => result,
            Err(error) => Err(format!("analysis task failed: {error}")),
        };
        let mut state = analysis.lock().expect("motion analysis lock");
        if state.generation != generation {
            return;
        }
        match result {
            Ok(info) => state.info = info,
            Err(error) => {
                let run_file = state.info.run_file.clone();
                state.info = MotionAnalysisInfo {
                    status: "error",
                    run_file,
                    error: Some(error),
                    ..MotionAnalysisInfo::default()
                };
            }
        }
    });
}

fn analyze_completed_run(path: &Path) -> Result<MotionAnalysisInfo, String> {
    let previous = previous_run_file(path);
    let analysis = xbot_metrics::analyze_file_with_findings(path)?;
    let summary = analysis.summary;
    if let Some(error) = summary
        .failures
        .first()
        .map(|failure| failure.error.clone())
    {
        return Ok(MotionAnalysisInfo {
            status: "error",
            run_file: Some(path.display().to_string()),
            previous_file: previous.map(|path| path.display().to_string()),
            analyzed_unix_ms: Some(unix_ms()),
            summary: Some(summary),
            error: Some(error),
            ..MotionAnalysisInfo::default()
        });
    }
    let diff = previous.as_ref().and_then(|previous| {
        xbot_metrics::analyze_file(previous)
            .ok()
            .map(|base| xbot_metrics::diff(&base, &summary))
    });
    let findings_total = analysis.findings.len() as u64;
    Ok(MotionAnalysisInfo {
        status: "complete",
        run_file: Some(path.display().to_string()),
        previous_file: previous.map(|path| path.display().to_string()),
        analyzed_unix_ms: Some(unix_ms()),
        summary: Some(summary),
        findings: analysis
            .findings
            .into_iter()
            .take(ANALYSIS_FINDINGS_LIMIT)
            .collect(),
        findings_total,
        diff,
        error: None,
    })
}

/// Finds the `motion-*.jsonl` file immediately before `current` in directory
/// order, skipping the current file and non-motion files.
fn previous_run_file(current: &Path) -> Option<PathBuf> {
    let directory = current.parent()?;
    let current_key = motion_run_key(current)?;
    let entries = std::fs::read_dir(directory).ok()?;
    let mut files: Vec<((u64, u32), PathBuf)> = entries
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter_map(|path| {
            let key = motion_run_key(&path)?;
            Some((key, path))
        })
        .collect();
    files.sort_by_key(|(key, _)| *key);
    let index = files.iter().position(|(key, _)| *key == current_key)?;
    index
        .checked_sub(1)
        .map(|previous| files[previous].1.clone())
}

async fn write_meta(
    file: &mut tokio::fs::File,
    meta: &MotionRecord,
    run: &Run,
) -> Result<Option<&'static str>, String> {
    let line = encode(meta).map_err(|error| error.to_string())?;
    file.write_all(line.as_bytes())
        .await
        .map_err(|error| error.to_string())?;
    file.write_all(b"\n")
        .await
        .map_err(|error| error.to_string())?;
    run.written.fetch_add(1, Ordering::Relaxed);
    run.bytes
        .fetch_add(line.len() as u64 + 1, Ordering::Relaxed);
    Ok(None)
}

async fn write_one(
    file: &mut tokio::fs::File,
    record: &MotionRecord,
    run: &Run,
    started: tokio::time::Instant,
) -> Result<Option<&'static str>, String> {
    if started.elapsed().as_millis() as u64 >= run.max_duration_ms {
        return Ok(Some("max duration reached"));
    }
    let line = encode(record).map_err(|error| error.to_string())?;
    let next = run.bytes.load(Ordering::Relaxed) + line.len() as u64 + 1;
    if next > run.max_file_bytes {
        return Ok(Some("max file size reached"));
    }
    file.write_all(line.as_bytes())
        .await
        .map_err(|error| error.to_string())?;
    file.write_all(b"\n")
        .await
        .map_err(|error| error.to_string())?;
    run.written.fetch_add(1, Ordering::Relaxed);
    run.bytes
        .fetch_add(line.len() as u64 + 1, Ordering::Relaxed);
    Ok(None)
}

fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_millis() as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config(directory: PathBuf) -> MotionRecordingConfig {
        MotionRecordingConfig {
            directory: directory.display().to_string(),
            max_file_mb: 64,
            max_files: 4,
            max_duration_s: 600,
        }
    }

    fn temp_dir(name: &str) -> PathBuf {
        let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        path.push("../../target/tmp");
        path.push(name);
        let _ = std::fs::remove_dir_all(&path);
        path
    }

    fn motion() -> Motion {
        let mut payload = [0u8; crate::protocol::MOTION_PAYLOAD_LEN];
        payload[0] = crate::protocol::MOTION_HOLD_ACTIVE;
        payload[1] = xbot_core::state::State::Balance.tag();
        payload[3] = PROFILE_SPEED_CASCADE;
        payload[24..26].copy_from_slice(&crate::protocol::MOTION_TOF_NONE.to_le_bytes());
        crate::protocol::decode_motion(&payload).unwrap()
    }

    #[tokio::test]
    async fn a_toggled_run_writes_meta_then_motion_and_stops_cleanly() {
        let directory = temp_dir("motion-order");
        let log = MotionLog::new(config(directory.clone()));
        assert!(!log.info().active);
        log.start().await.unwrap();
        assert!(log.info().active);
        assert_eq!(log.start().await, Err(MotionStartError::Busy));

        log.record_event(5, "info", "armed");
        log.record_motion(10, motion(), None, None);
        assert!(log.stop().await);
        assert!(!log.info().active);
        let info = log.info();
        assert_eq!(info.written, 3, "meta, event and motion");
        assert_eq!(info.dropped, 0);
        assert_eq!(info.last_error, None);
        assert!(info.robot_toml_hash.len() == 16);

        let path = PathBuf::from(info.path.expect("path"));
        let text = std::fs::read_to_string(&path).expect("file");
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 3);
        assert!(lines[0].contains("\"kind\":\"meta\""));
        assert!(lines[0].contains("\"robotTomlHash\""));
        assert!(lines[0].contains("\"imuMount\":\"X rear, Y right, Z up\""));
        assert!(lines[1].contains("\"kind\":\"event\""));
        assert!(lines[2].contains("\"kind\":\"motion\""));
        assert!(lines[2].contains("\"pitchDeg\""));
        assert!(lines[2].contains("\"tofDistanceMm\":null"));
        let parsed = xbot_metrics::read_recording(std::io::BufReader::new(
            std::fs::File::open(&path).expect("reopen"),
        ))
        .expect("extractor reads the recorder schema");
        assert_eq!(parsed.meta.robot_toml_hash, crate::state::ROBOT_TOML_HASH);
        assert_eq!(parsed.meta.imu_mount, crate::state::IMU_MOUNT);
        assert!((parsed.meta.geometry.wheel_radius_m - f64::from(WHEEL_RADIUS_M)).abs() < 1e-6);
        assert_eq!(
            parsed.meta.drive_speed_limit_rpm,
            f64::from(DRIVE_SPEED_LIMIT_RPM)
        );
        assert_eq!(parsed.frames.len(), 1);
        assert_eq!(parsed.events.len(), 1);
        let features = xbot_metrics::analyze(&parsed);
        assert_eq!(features.samples, 1);
        assert_eq!(features.profiles.speed_cascade_samples, 1);
        assert_eq!(features.tof.enabled, TOF_ENABLED);
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn duration_bound_stops_a_run_and_records_the_reason() {
        let directory = temp_dir("motion-duration");
        let log = MotionLog::new(MotionRecordingConfig {
            directory: directory.display().to_string(),
            max_file_mb: 64,
            max_files: 4,
            max_duration_s: 0,
        });
        log.start().await.unwrap();
        log.record_motion(10, motion(), None, None);
        // The writer stops itself on the first frame after the meta line.
        for _ in 0..100 {
            if !log.info().active {
                break;
            }
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        assert!(!log.info().active);
        assert_eq!(
            log.info().stop_reason.as_deref(),
            Some("max duration reached")
        );
        log.stop().await;
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn old_files_are_pruned_to_the_configured_count() {
        let directory = temp_dir("motion-prune");
        std::fs::create_dir_all(&directory).expect("dir");
        for index in 0..5 {
            std::fs::write(directory.join(format!("motion-{index:013}.jsonl")), b"{}\n")
                .expect("seed");
        }
        let log = MotionLog::new(config(directory.clone()));
        log.start().await.unwrap();
        log.stop().await;
        let mut names: Vec<String> = std::fs::read_dir(&directory)
            .unwrap()
            .filter_map(Result::ok)
            .filter_map(|entry| entry.file_name().into_string().ok())
            .collect();
        names.sort();
        assert_eq!(names.len(), 4, "{names:?}");
        assert!(!names.contains(&"motion-0000000000000.jsonl".to_owned()));
        let _ = std::fs::remove_dir_all(directory);
    }

    async fn wait_for_analysis(log: &MotionLog, path: &str) -> MotionRunInfo {
        for _ in 0..400 {
            let info = log.info();
            if info.analysis.run_file.as_deref() == Some(path)
                && (info.analysis.status == "complete" || info.analysis.status == "error")
            {
                return info;
            }
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        panic!(
            "analysis did not finish for {path}: {:?}",
            log.info().analysis
        );
    }

    #[tokio::test]
    async fn completed_runs_are_analyzed_and_compared_with_the_previous_run() {
        let directory = temp_dir("motion-analysis");
        let log = MotionLog::new(config(directory.clone()));

        log.start().await.unwrap();
        log.record_motion(10, motion(), None, None);
        assert!(log.stop().await);
        let first_path = log.info().path.expect("first path");
        let first = wait_for_analysis(&log, &first_path).await;
        assert_eq!(first.analysis.status, "complete");
        assert_eq!(first.analysis.findings_total, 0);
        assert_eq!(first.analysis.summary.as_ref().unwrap().runs.len(), 1);
        assert!(first.analysis.diff.is_none(), "first run has no baseline");

        log.start().await.unwrap();
        log.record_motion(10, motion(), None, None);
        assert!(log.stop().await);
        let second_path = log.info().path.expect("second path");
        assert_ne!(first_path, second_path);
        let second = wait_for_analysis(&log, &second_path).await;
        assert_eq!(second.analysis.status, "complete");
        assert_eq!(
            second.analysis.previous_file.as_deref(),
            Some(first_path.as_str())
        );
        let diff = second.analysis.diff.expect("diff against previous run");
        assert_eq!(diff.base_runs, 1);
        assert_eq!(diff.candidate_runs, 1);
        assert_eq!(diff.base_findings, 0);
        assert_eq!(diff.candidate_findings, 0);
        assert!(diff.rules.is_empty());
        assert!(second.analysis.findings.is_empty());
        let _ = std::fs::remove_dir_all(directory);
    }

    #[test]
    fn a_malformed_run_is_reported_as_an_analysis_error() {
        let directory = temp_dir("motion-analysis-bad");
        std::fs::create_dir_all(&directory).unwrap();
        let path = directory.join("motion-1.jsonl");
        std::fs::write(&path, b"not json\n").unwrap();
        let info = analyze_completed_run(&path).expect("handled failure");
        assert_eq!(info.status, "error");
        assert!(info.error.is_some());
        assert_eq!(info.summary.as_ref().unwrap().failures.len(), 1);
        let _ = std::fs::remove_dir_all(directory);
    }

    #[test]
    fn same_millisecond_suffixes_sort_after_the_base_run() {
        let directory = temp_dir("motion-order-key");
        std::fs::create_dir_all(&directory).unwrap();
        let base = directory.join("motion-1000.jsonl");
        let suffix = directory.join("motion-1000-1.jsonl");
        std::fs::write(&base, b"").unwrap();
        std::fs::write(&suffix, b"").unwrap();
        assert_eq!(previous_run_file(&suffix), Some(base));
        let _ = std::fs::remove_dir_all(directory);
    }
}
