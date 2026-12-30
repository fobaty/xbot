//! Run recording: scans, odometry and health into one JSONL file.
//!
//! The mission service is the only writer. Records arrive from the LiDAR task,
//! the link task and the event log, so a single writer keeps their order and the
//! file stays append-only. Recording is diagnostic and offline work, never a
//! reason to stall a read loop: a full queue drops records and counts them
//! instead of waiting.

use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::io::AsyncWriteExt;
use tokio::sync::{mpsc, Notify};
use xbot_record::{OdomInfo, Record, ScanInfo};

use crate::config::RecordingConfig;
use crate::state::{
    LIDAR_BINS, LIDAR_MAX_RANGE_MM, LIDAR_MIN_RANGE_MM, LIDAR_MIRROR, LIDAR_MOUNT_YAW_DEG,
    LIDAR_MOUNT_Z_M,
};
use crate::state::{WHEELBASE_M, WHEEL_RADIUS_M, WHEEL_TICKS_PER_REV};

/// Records buffered before the writer falls behind. At 10 scans per second a
/// card that cannot keep up is already a fault; the queue only absorbs a burst.
const QUEUE_CAPACITY: usize = 256;

/// Recording status as the snapshot publishes it.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RunInfo {
    pub enabled: bool,
    pub path: Option<String>,
    pub written: u64,
    pub bytes: u64,
    /// Records the queue refused because the writer was behind.
    pub dropped: u64,
    pub last_error: Option<String>,
}

/// Handle to the run writer. Cloning shares one file; `send` never blocks.
#[derive(Clone, Debug, Default)]
pub struct RunLog {
    inner: Option<Arc<RunInner>>,
}

struct RunInner {
    sender: mpsc::Sender<Record>,
    stop: Arc<Notify>,
    task: tokio::sync::Mutex<Option<tokio::task::JoinHandle<()>>>,
    path: PathBuf,
    written: Arc<AtomicU64>,
    bytes: Arc<AtomicU64>,
    dropped: AtomicU64,
    error: Arc<Mutex<Option<String>>>,
}

impl std::fmt::Debug for RunInner {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("RunInner")
            .field("path", &self.path)
            .field("written", &self.written.load(Ordering::Relaxed))
            .finish()
    }
}

impl RunLog {
    /// Disabled logger: every call is a no-op and nothing touches disk.
    pub fn disabled() -> Self {
        Self { inner: None }
    }

    /// Opens a new run file when `[recording] enabled` is true.
    ///
    /// A missing or read-only directory disables the archive with one error in
    /// the log: losing offline data must not keep the robot offline.
    pub fn start(config: &RecordingConfig) -> Self {
        if !config.enabled {
            return Self::disabled();
        }
        let directory = PathBuf::from(&config.directory);
        if let Err(error) = std::fs::create_dir_all(&directory) {
            log::error!(
                "cannot create {}: {error}; run recording disabled",
                directory.display()
            );
            return Self::disabled();
        }
        let created_ms = unix_ms();
        let path = directory.join(format!("run-{created_ms}.jsonl"));
        let file = match File::create(&path) {
            Ok(file) => file,
            Err(error) => {
                log::error!(
                    "cannot create {}: {error}; run recording disabled",
                    path.display()
                );
                return Self::disabled();
            }
        };
        log::info!("recording the run to {}", path.display());
        Self::spawn(path, file, created_ms)
    }

    /// Opens a fresh named JSONL file for a runtime session such as mapping.
    /// Unlike `start`, failure is returned because the operator asked for this
    /// recording and a silently disabled session would hide the problem.
    pub fn create_new(
        directory: &Path,
        prefix: &str,
        created_ms: u64,
    ) -> Result<(Self, PathBuf), String> {
        std::fs::create_dir_all(directory)
            .map_err(|error| format!("cannot create {}: {error}", directory.display()))?;
        for suffix in 0u32..1000 {
            let name = if suffix == 0 {
                format!("{prefix}-{created_ms}.jsonl")
            } else {
                format!("{prefix}-{created_ms}-{suffix}.jsonl")
            };
            let path = directory.join(name);
            match std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)
            {
                Ok(file) => {
                    log::info!("recording the run to {}", path.display());
                    let path_copy = path.clone();
                    return Ok((Self::spawn(path, file, created_ms), path_copy));
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(error) => {
                    return Err(format!("cannot create {}: {error}", path.display()));
                }
            }
        }
        Err(format!(
            "cannot create a {prefix} recording in {}: too many files share this timestamp",
            directory.display()
        ))
    }

    fn spawn(path: PathBuf, file: File, created_ms: u64) -> Self {
        let written = Arc::new(AtomicU64::new(0));
        let bytes = Arc::new(AtomicU64::new(0));
        let error = Arc::new(Mutex::new(None));
        let meta = Record::meta(
            created_ms,
            format!("xbot-mission {}", env!("CARGO_PKG_VERSION")),
            scan_info(),
            odom_info(),
        );
        let (sender, receiver) = mpsc::channel(QUEUE_CAPACITY);
        let stop = Arc::new(Notify::new());
        let task = tokio::spawn(writer_task(
            tokio::fs::File::from_std(file),
            receiver,
            stop.clone(),
            meta,
            Counters {
                written: written.clone(),
                bytes: bytes.clone(),
                error: error.clone(),
            },
        ));
        Self {
            inner: Some(Arc::new(RunInner {
                sender,
                stop,
                task: tokio::sync::Mutex::new(Some(task)),
                path,
                written,
                bytes,
                dropped: AtomicU64::new(0),
                error,
            })),
        }
    }

    pub fn enabled(&self) -> bool {
        self.inner.is_some()
    }

    pub fn info(&self) -> RunInfo {
        match &self.inner {
            Some(inner) => RunInfo {
                enabled: true,
                path: Some(inner.path.display().to_string()),
                written: inner.written.load(Ordering::Relaxed),
                bytes: inner.bytes.load(Ordering::Relaxed),
                dropped: inner.dropped.load(Ordering::Relaxed),
                last_error: inner.error.lock().expect("error lock").clone(),
            },
            None => RunInfo {
                enabled: false,
                path: None,
                written: 0,
                bytes: 0,
                dropped: 0,
                last_error: None,
            },
        }
    }

    /// Queues a record. Never blocks: a slow card costs records, not scans.
    pub fn send(&self, record: Record) {
        let Some(inner) = &self.inner else {
            return;
        };
        if let Err(mpsc::error::TrySendError::Full(_)) = inner.sender.try_send(record) {
            inner.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Stops the writer and waits for the queued records to reach the file.
    pub async fn close(&self) {
        let Some(inner) = &self.inner else {
            return;
        };
        inner.stop.notify_one();
        if let Some(task) = inner.task.lock().await.take() {
            let _ = task.await;
        }
    }
}

pub(crate) fn scan_info() -> ScanInfo {
    ScanInfo {
        bins: LIDAR_BINS,
        min_range_mm: LIDAR_MIN_RANGE_MM,
        max_range_mm: LIDAR_MAX_RANGE_MM,
        mirror: LIDAR_MIRROR,
        mount_yaw_deg: LIDAR_MOUNT_YAW_DEG,
        mount_z_m: LIDAR_MOUNT_Z_M,
    }
}

pub(crate) fn odom_info() -> OdomInfo {
    OdomInfo {
        wheel_radius_m: Some(f64::from(WHEEL_RADIUS_M)),
        wheelbase_m: WHEELBASE_M,
        ticks_per_rev: WHEEL_TICKS_PER_REV,
    }
}

pub(crate) fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_millis() as u64)
}

struct Counters {
    written: Arc<AtomicU64>,
    bytes: Arc<AtomicU64>,
    error: Arc<Mutex<Option<String>>>,
}

async fn writer_task(
    mut file: tokio::fs::File,
    mut receiver: mpsc::Receiver<Record>,
    stop: Arc<Notify>,
    meta: Record,
    counters: Counters,
) {
    if let Err(error) = write_record(&mut file, &meta, &counters).await {
        log::error!("run recording stopped: {error}");
        counters.set_error(error.to_string());
        return;
    }
    loop {
        tokio::select! {
            biased;
            record = receiver.recv() => match record {
                Some(record) => {
                    if let Err(error) = write_record(&mut file, &record, &counters).await {
                        log::error!("run recording stopped: {error}");
                        counters.set_error(error.to_string());
                        return;
                    }
                }
                None => break,
            },
            _ = stop.notified() => break,
        }
    }
    if let Err(error) = file.flush().await {
        log::error!("cannot flush the run file: {error}");
        counters.set_error(error.to_string());
    }
}

async fn write_record(
    file: &mut tokio::fs::File,
    record: &Record,
    counters: &Counters,
) -> std::io::Result<()> {
    let line = record
        .to_line()
        .map_err(|error| std::io::Error::new(std::io::ErrorKind::InvalidData, error))?;
    file.write_all(line.as_bytes()).await?;
    file.write_all(b"\n").await?;
    counters.written.fetch_add(1, Ordering::Relaxed);
    counters
        .bytes
        .fetch_add(line.len() as u64 + 1, Ordering::Relaxed);
    Ok(())
}

impl Counters {
    fn set_error(&self, message: String) {
        *self.error.lock().expect("error lock") = Some(message);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config(directory: PathBuf) -> RecordingConfig {
        RecordingConfig {
            enabled: true,
            directory: directory.display().to_string(),
        }
    }

    fn temp_dir(name: &str) -> PathBuf {
        // Unit tests run with the crate as the working directory; keep the
        // scratch files under the workspace target so nothing lands in /tmp.
        let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        path.push("../../target/tmp");
        path.push(name);
        let _ = std::fs::remove_dir_all(&path);
        path
    }

    #[tokio::test]
    async fn a_run_writes_meta_then_records_in_order() {
        let directory = temp_dir("run-order");
        let run = RunLog::start(&config(directory.clone()));
        assert!(run.enabled());

        run.send(Record::odom(10, 0, 0, 0.0));
        run.send(Record::event(11, "armed".to_owned()));
        run.close().await;

        let info = run.info();
        assert_eq!(info.written, 3, "meta plus two records");
        assert_eq!(info.dropped, 0);
        assert_eq!(info.last_error, None);

        let path = PathBuf::from(info.path.expect("path"));
        let text = std::fs::read_to_string(&path).expect("file");
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 3);
        assert!(lines[0].contains("\"kind\":\"meta\""));
        assert!(lines[1].contains("\"kind\":\"odom\""));
        assert!(lines[2].contains("\"kind\":\"event\""));
        assert!(info.bytes > 0);

        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn a_disabled_run_touches_nothing() {
        let directory = temp_dir("run-disabled");
        let run = RunLog::start(&RecordingConfig {
            enabled: false,
            directory: directory.display().to_string(),
        });

        assert!(!run.enabled());
        run.send(Record::odom(1, 0, 0, 0.0));
        run.close().await;
        assert!(!directory.exists());
        assert_eq!(run.info().written, 0);
    }

    #[tokio::test]
    async fn a_read_only_directory_degrades_to_disabled() {
        let directory = temp_dir("run-unwritable");
        std::fs::create_dir_all(&directory).expect("dir");
        let blocker = directory.join("file");
        std::fs::write(&blocker, b"x").expect("file");

        // The run directory is a regular file, so create_dir_all must fail.
        let run = RunLog::start(&RecordingConfig {
            enabled: true,
            directory: blocker.join("child").display().to_string(),
        });

        assert!(!run.enabled());
        assert_eq!(run.info().written, 0);
        let _ = std::fs::remove_dir_all(directory);
    }
}
