//! Durable JSONL logging and the in-memory tail served to the web page.
//!
//! The control path never waits on disk: records enter a bounded queue and a
//! single writer task owns the file and its rotation. Telemetry is logged at a
//! configurable rate, but every state, authority, rejection or fault change is
//! written even when it falls on a decimated frame.

use std::collections::VecDeque;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::io::AsyncWriteExt;
use tokio::sync::mpsc;

use crate::config::LoggingConfig;
use crate::control::forward_speed_mps;
use crate::protocol::{Detail, Telemetry};
use crate::state::WHEEL_RADIUS_M;

const FILE_NAME: &str = "xbot-mission.jsonl";
const QUEUE_CAPACITY: usize = 2048;
// Events and sampled telemetry share the page, but not the same ring. At the
// default 10 Hz a single ring of 400 lines would evict every event within
// about half a minute, which makes the page look empty on a quiet robot.
const EVENT_CAPACITY: usize = 400;
const SAMPLE_CAPACITY: usize = 400;
const KIND_TELEMETRY: &str = "telemetry";
const KIND_DETAIL: &str = "detail";
const KIND_EVENT: &str = "event";

/// One record in the in-memory tail. `json` is the exact line that was queued
/// for the file, so the page and the archive always agree.
#[derive(Clone, Debug)]
pub struct TailLine {
    pub id: u64,
    pub kind: &'static str,
    pub json: String,
}

/// Page of the tail returned to the HTTP layer.
#[derive(Clone, Debug)]
pub struct TailPage {
    pub lines: Vec<TailLine>,
    pub last: u64,
}

#[derive(Clone)]
pub struct Recorder {
    inner: Option<Arc<RecorderInner>>,
}

impl std::fmt::Debug for Recorder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Recorder")
            .field("enabled", &self.enabled())
            .finish()
    }
}

struct RecorderInner {
    /// Present only while the JSONL writer is running; the in-memory tail is
    /// independent so a read-only or missing directory still leaves the page
    /// with a live log.
    queue: Option<mpsc::Sender<String>>,
    tail: Mutex<Tail>,
    dropped: AtomicU64,
    written: AtomicU64,
    directory: Option<PathBuf>,
    telemetry_every: u32,
}

struct Tail {
    next_id: u64,
    events: VecDeque<TailLine>,
    samples: VecDeque<TailLine>,
}

impl Recorder {
    /// Disabled recorder: every method is a no-op and nothing touches disk.
    #[cfg(test)]
    pub fn disabled() -> Self {
        Self { inner: None }
    }

    /// Creates the in-memory tail and, when the directory is writable, starts
    /// the JSONL writer. A missing or read-only directory is not fatal: the
    /// page still gets a live log, only the archive is skipped.
    pub fn start(config: &LoggingConfig, telemetry_every: u32) -> Self {
        let writer = if config.enabled {
            match std::fs::create_dir_all(&config.directory) {
                Ok(()) => Some(mpsc::channel(QUEUE_CAPACITY)),
                Err(error) => {
                    log::error!(
                        "cannot create {}: {error}; archive disabled, in-memory log stays live",
                        config.directory.display()
                    );
                    None
                }
            }
        } else {
            None
        };
        let (queue, receiver) = match writer {
            Some((sender, receiver)) => (Some(sender), Some(receiver)),
            None => (None, None),
        };
        let directory = receiver.as_ref().map(|_| config.directory.clone());
        let inner = Arc::new(RecorderInner {
            queue,
            tail: Mutex::new(Tail {
                next_id: 1,
                events: VecDeque::with_capacity(EVENT_CAPACITY),
                samples: VecDeque::with_capacity(SAMPLE_CAPACITY),
            }),
            dropped: AtomicU64::new(0),
            written: AtomicU64::new(0),
            directory,
            telemetry_every: telemetry_every.max(1),
        });
        if let Some(receiver) = receiver {
            let max_bytes = config.max_file_mb.saturating_mul(1024 * 1024).max(1024);
            let max_files = config.max_files;
            let path = config.directory.join(FILE_NAME);
            let writer_inner = inner.clone();
            tokio::spawn(async move {
                write_loop(receiver, writer_inner, path, max_bytes, max_files).await;
            });
        }
        Self { inner: Some(inner) }
    }

    /// True only while the durable writer is running. The in-memory tail is
    /// reported separately by the log API.
    pub fn enabled(&self) -> bool {
        self.inner
            .as_ref()
            .is_some_and(|inner| inner.queue.is_some())
    }

    pub fn directory(&self) -> Option<&Path> {
        self.inner
            .as_ref()
            .and_then(|inner| inner.directory.as_deref())
    }

    pub fn telemetry_every(&self) -> u32 {
        self.inner.as_ref().map_or(1, |inner| inner.telemetry_every)
    }

    pub fn dropped(&self) -> u64 {
        self.inner
            .as_ref()
            .map_or(0, |inner| inner.dropped.load(Ordering::Relaxed))
    }

    pub fn written(&self) -> u64 {
        self.inner
            .as_ref()
            .map_or(0, |inner| inner.written.load(Ordering::Relaxed))
    }

    pub fn record_event(&self, uptime_ms: u64, level: &str, text: &str) {
        let line = EventLine {
            t: unix_ms(),
            up: uptime_ms,
            kind: KIND_EVENT,
            level,
            text,
        };
        if let Ok(json) = serde_json::to_string(&line) {
            self.emit(KIND_EVENT, json);
        }
    }

    pub fn record_telemetry(&self, uptime_ms: u64, telemetry: &Telemetry) {
        let line = TelemetryLine {
            t: unix_ms(),
            up: uptime_ms,
            kind: KIND_TELEMETRY,
            state: telemetry.state_name(),
            pitch_deg: telemetry.pitch_deg,
            roll_deg: telemetry.roll_deg,
            speed_r_rpm: telemetry.speed_r_rpm,
            speed_l_rpm: telemetry.speed_l_rpm,
            forward_mps: forward_speed_mps(
                telemetry.speed_r_rpm,
                telemetry.speed_l_rpm,
                WHEEL_RADIUS_M,
            ),
            battery_v: telemetry.battery_v,
            faults: telemetry.faults,
            authority: telemetry.authority,
            armed: telemetry.mission_armed(),
            rejection: telemetry.rejection,
            rejection_label: telemetry.rejection_label(),
        };
        if let Ok(json) = serde_json::to_string(&line) {
            self.emit(KIND_TELEMETRY, json);
        }
    }

    pub fn record_detail(&self, uptime_ms: u64, detail: &Detail) {
        let line = DetailLine {
            t: unix_ms(),
            up: uptime_ms,
            kind: KIND_DETAIL,
            heading_deg: detail.heading_deg,
            compass: detail.compass_point(),
            gyro_x_deg_s: detail.gyro_x_deg_s,
            gyro_y_deg_s: detail.gyro_y_deg_s,
            gyro_z_deg_s: detail.gyro_z_deg_s,
            imu_temp_c: detail.imu_temp_c,
            imu_age_ms: detail.imu_age_ms,
            mainboard_age_ms: detail.mainboard_age_ms,
            pos_r: detail.pos_r,
            pos_l: detail.pos_l,
            current_r_a: detail.current_r_a,
            current_l_a: detail.current_l_a,
            board_temp_c: detail.board_temp_c,
            status_code: detail.status_code,
            mainboard_status: detail.mainboard_status,
            charging: detail.charging,
            last_fault: detail.last_fault,
        };
        if let Ok(json) = serde_json::to_string(&line) {
            self.emit(KIND_DETAIL, json);
        }
    }

    /// Returns records after `after`. `after == 0` means "the newest page", so
    /// a freshly loaded page is not forced to replay the entire file.
    ///
    /// Events live in their own ring: telemetry and detail can never push a
    /// state change, a fault or a link error out of the page.
    pub fn tail(&self, after: u64, limit: usize, include_telemetry: bool) -> TailPage {
        let Some(inner) = self.inner.as_ref() else {
            return TailPage {
                lines: Vec::new(),
                last: 0,
            };
        };
        let tail = inner
            .tail
            .lock()
            .unwrap_or_else(|poison| poison.into_inner());
        let limit = limit.max(1);
        let wanted = |line: &TailLine| after == 0 || line.id > after;
        let mut lines: Vec<&TailLine> = tail.events.iter().filter(|line| wanted(line)).collect();
        if include_telemetry {
            lines.extend(tail.samples.iter().filter(|line| wanted(line)));
        }
        lines.sort_unstable_by_key(|line| line.id);
        let lines: Vec<TailLine> = if after == 0 {
            lines.into_iter().rev().take(limit).rev().cloned().collect()
        } else {
            lines.into_iter().take(limit).cloned().collect()
        };
        let last = lines
            .last()
            .map_or(tail.next_id.saturating_sub(1), |line| line.id);
        TailPage { lines, last }
    }

    fn emit(&self, kind: &'static str, json: String) {
        let Some(inner) = self.inner.as_ref() else {
            return;
        };
        {
            let mut tail = inner
                .tail
                .lock()
                .unwrap_or_else(|poison| poison.into_inner());
            let id = tail.next_id;
            tail.next_id = tail.next_id.wrapping_add(1);
            let (ring, capacity) = if kind == KIND_EVENT {
                (&mut tail.events, EVENT_CAPACITY)
            } else {
                (&mut tail.samples, SAMPLE_CAPACITY)
            };
            ring.push_back(TailLine {
                id,
                kind,
                json: json.clone(),
            });
            if ring.len() > capacity {
                ring.pop_front();
            }
        }
        if let Some(queue) = inner.queue.as_ref() {
            if queue.try_send(json).is_err() {
                inner.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

#[derive(Serialize)]
struct EventLine<'a> {
    t: u64,
    up: u64,
    kind: &'static str,
    level: &'a str,
    text: &'a str,
}

#[derive(Serialize)]
struct TelemetryLine<'a> {
    t: u64,
    up: u64,
    kind: &'static str,
    state: &'a str,
    pitch_deg: f32,
    roll_deg: f32,
    speed_r_rpm: i16,
    speed_l_rpm: i16,
    forward_mps: f32,
    battery_v: f32,
    faults: u32,
    authority: u8,
    armed: bool,
    rejection: u8,
    rejection_label: Option<&'a str>,
}

#[derive(Serialize)]
struct DetailLine<'a> {
    t: u64,
    up: u64,
    kind: &'static str,
    heading_deg: f32,
    compass: &'a str,
    gyro_x_deg_s: f32,
    gyro_y_deg_s: f32,
    gyro_z_deg_s: f32,
    imu_temp_c: f32,
    imu_age_ms: Option<u32>,
    mainboard_age_ms: Option<u32>,
    pos_r: i32,
    pos_l: i32,
    current_r_a: f32,
    current_l_a: f32,
    board_temp_c: f32,
    status_code: u8,
    mainboard_status: Option<&'a str>,
    charging: bool,
    last_fault: Option<&'a str>,
}

fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_millis() as u64)
}

/// Derives how many Pico telemetry frames make one log record.
pub fn telemetry_decimation(telemetry_hz: u32, frame_period_ms: f32) -> u32 {
    if telemetry_hz == 0 || frame_period_ms <= 0.0 {
        return 1;
    }
    let frames_per_second = 1000.0 / frame_period_ms;
    (frames_per_second / telemetry_hz as f32).round().max(1.0) as u32
}

async fn write_loop(
    mut receiver: mpsc::Receiver<String>,
    inner: Arc<RecorderInner>,
    path: PathBuf,
    max_bytes: u64,
    max_files: u32,
) {
    let mut file = match open_append(&path).await {
        Ok(file) => file,
        Err(error) => {
            log::error!("cannot open {}: {error}", path.display());
            return;
        }
    };
    let mut size = tokio::fs::metadata(&path)
        .await
        .map(|metadata| metadata.len())
        .unwrap_or(0);
    while let Some(line) = receiver.recv().await {
        let mut bytes = Vec::with_capacity(line.len() + 1);
        bytes.extend_from_slice(line.as_bytes());
        bytes.push(b'\n');
        if size > 0 && size + bytes.len() as u64 > max_bytes {
            match rotate(&path, max_files).await {
                Ok(()) => match open_append(&path).await {
                    Ok(reopened) => {
                        file = reopened;
                        size = 0;
                    }
                    Err(error) => {
                        log::error!("cannot reopen {}: {error}", path.display());
                        return;
                    }
                },
                Err(error) => log::warn!("log rotation failed: {error}"),
            }
        }
        if let Err(error) = file.write_all(&bytes).await {
            log::error!("log write failed: {error}");
            return;
        }
        size += bytes.len() as u64;
        inner.written.fetch_add(1, Ordering::Relaxed);
    }
    let _ = file.flush().await;
}

async fn open_append(path: &Path) -> io::Result<tokio::fs::File> {
    tokio::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .await
}

async fn rotate(path: &Path, max_files: u32) -> io::Result<()> {
    if max_files <= 1 {
        return match tokio::fs::remove_file(path).await {
            Ok(()) => Ok(()),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(()),
            Err(error) => Err(error),
        };
    }
    let oldest = archive_path(path, max_files - 1);
    if tokio::fs::try_exists(&oldest).await? {
        tokio::fs::remove_file(&oldest).await?;
    }
    for index in (1..max_files - 1).rev() {
        let from = archive_path(path, index);
        if tokio::fs::try_exists(&from).await? {
            tokio::fs::rename(&from, archive_path(path, index + 1)).await?;
        }
    }
    if tokio::fs::try_exists(path).await? {
        tokio::fs::rename(path, archive_path(path, 1)).await?;
    }
    Ok(())
}

fn archive_path(path: &Path, index: u32) -> PathBuf {
    let mut name = path.as_os_str().to_owned();
    name.push(format!(".{index}"));
    PathBuf::from(name)
}

/// Waits for the writer to drain; used by tests only.
#[cfg(test)]
async fn settle(recorder: &Recorder, expected: u64) {
    for _ in 0..200 {
        if recorder.written() >= expected {
            return;
        }
        tokio::time::sleep(std::time::Duration::from_millis(5)).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::LoggingConfig;

    fn directory(name: &str) -> PathBuf {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test-logs")
            .join(format!("{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        path
    }

    fn config(path: PathBuf) -> LoggingConfig {
        LoggingConfig {
            enabled: true,
            directory: path,
            max_file_mb: 1,
            max_files: 2,
            telemetry_hz: 10,
        }
    }

    #[tokio::test]
    async fn events_and_telemetry_are_json_lines() {
        let path = directory("record-lines");
        let recorder = Recorder::start(&config(path.clone()), 5);
        recorder.record_event(7, "warn", "quoted \"text\" and newline\n");
        let telemetry = Telemetry {
            state: 3,
            pitch_deg: 1.25,
            roll_deg: -0.5,
            speed_r_rpm: 12,
            speed_l_rpm: -7,
            battery_v: 42.0,
            faults: 9,
            authority: 0x04,
            rejection: 3,
        };
        recorder.record_telemetry(9, &telemetry);
        settle(&recorder, 2).await;

        let page = recorder.tail(0, 10, true);
        assert_eq!(page.lines.len(), 2);
        let event: serde_json::Value =
            serde_json::from_str(&page.lines[0].json).expect("event json");
        assert_eq!(event["kind"], "event");
        assert_eq!(event["text"], "quoted \"text\" and newline\n");
        let line: serde_json::Value =
            serde_json::from_str(&page.lines[1].json).expect("telemetry json");
        assert_eq!(line["kind"], "telemetry");
        assert_eq!(line["state"], "BALANCE");
        assert_eq!(line["armed"], true);
        assert_eq!(
            line["rejection_label"],
            "robot is not idle (press DISARM first)"
        );

        let text = std::fs::read_to_string(path.join(FILE_NAME)).unwrap();
        assert_eq!(text.lines().count(), 2);
        assert!(text.ends_with('\n'));
    }

    #[tokio::test]
    async fn telemetry_can_be_hidden_from_the_tail() {
        let path = directory("record-filter");
        let recorder = Recorder::start(&config(path), 1);
        recorder.record_event(1, "info", "first");
        let telemetry = Telemetry {
            state: 3,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        recorder.record_telemetry(2, &telemetry);
        settle(&recorder, 2).await;
        let page = recorder.tail(0, 10, false);
        assert_eq!(page.lines.len(), 1);
        assert_eq!(page.lines[0].kind, "event");
    }

    #[tokio::test]
    async fn detail_is_a_json_line_and_hidden_with_telemetry() {
        let path = directory("record-detail");
        let recorder = Recorder::start(&config(path), 1);
        recorder.record_event(1, "info", "first");
        let detail = Detail {
            heading_deg: 359.5,
            gyro_x_deg_s: 68.75,
            gyro_y_deg_s: -19.48,
            gyro_z_deg_s: 0.0,
            imu_temp_c: 24.5,
            imu_age_ms: Some(18),
            mainboard_age_ms: None,
            pos_r: -123_456,
            pos_l: 654_321,
            current_r_a: -1.2,
            current_l_a: 3.4,
            board_temp_c: 41.2,
            status_code: 3,
            mainboard_status: Some("hall L"),
            compass_point: "N",
            charging: true,
            last_fault: Some("tilt_cutoff"),
            imu_timeout_count: 0,
            mainboard_link_lost_count: 0,
            crc_failure_count: 0,
            radio_failsafe_count: 0,
        };
        recorder.record_detail(2, &detail);
        settle(&recorder, 2).await;

        let page = recorder.tail(0, 10, true);
        assert_eq!(page.lines.len(), 2);
        let line: serde_json::Value =
            serde_json::from_str(&page.lines[1].json).expect("detail json");
        assert_eq!(line["kind"], "detail");
        assert_eq!(line["heading_deg"], 359.5);
        assert_eq!(line["compass"], "N");
        assert_eq!(line["imu_age_ms"], 18);
        assert!(line["mainboard_age_ms"].is_null());
        assert_eq!(line["charging"], true);
        assert_eq!(line["last_fault"], "tilt_cutoff");

        // The page hides detail together with telemetry: both are the 10 Hz
        // stream, while the service events stay readable.
        let page = recorder.tail(0, 10, false);
        assert_eq!(page.lines.len(), 1);
        assert_eq!(page.lines[0].kind, "event");
    }

    #[tokio::test]
    async fn rotation_keeps_only_the_configured_archives() {
        let path = directory("record-rotate");
        let recorder = Recorder::start(&config(path.clone()), 1);
        let big = "x".repeat(700 * 1024);
        for _ in 0..3 {
            recorder.emit(KIND_EVENT, big.clone());
        }
        settle(&recorder, 3).await;
        assert!(tokio::fs::try_exists(path.join(FILE_NAME)).await.unwrap());
        assert!(
            tokio::fs::try_exists(archive_path(&path.join(FILE_NAME), 1))
                .await
                .unwrap()
        );
        assert!(
            !tokio::fs::try_exists(archive_path(&path.join(FILE_NAME), 2))
                .await
                .unwrap()
        );
    }

    #[tokio::test]
    async fn the_page_merges_events_and_samples_by_id() {
        let path = directory("record-merge");
        let recorder = Recorder::start(&config(path), 1);
        let telemetry = Telemetry {
            state: 3,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        recorder.record_event(1, "info", "first");
        recorder.record_telemetry(2, &telemetry);
        recorder.record_event(3, "warn", "second");
        recorder.record_telemetry(4, &telemetry);

        let page = recorder.tail(0, 10, true);
        let kinds: Vec<&str> = page.lines.iter().map(|line| line.kind).collect();
        assert_eq!(kinds, ["event", "telemetry", "event", "telemetry"]);
        let ids: Vec<u64> = page.lines.iter().map(|line| line.id).collect();
        assert_eq!(ids, [1, 2, 3, 4]);
        assert_eq!(page.last, 4);

        let events = recorder.tail(0, 10, false);
        assert_eq!(events.lines.len(), 2);
        assert_eq!(events.lines[0].id, 1);
        assert_eq!(events.lines[1].id, 3);
    }

    #[tokio::test]
    async fn events_survive_a_telemetry_flood() {
        let path = directory("record-event-ring");
        let recorder = Recorder::start(&config(path), 1);
        let telemetry = Telemetry {
            state: 3,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        recorder.record_event(1, "info", "oldest event");
        for frame in 0..(SAMPLE_CAPACITY + 100) {
            recorder.record_telemetry(frame as u64, &telemetry);
        }
        recorder.record_event(2, "warn", "newest event");

        let page = recorder.tail(0, 10, false);
        let texts: Vec<String> = page
            .lines
            .iter()
            .map(|line| {
                serde_json::from_str::<serde_json::Value>(&line.json).unwrap()["text"]
                    .as_str()
                    .unwrap()
                    .to_owned()
            })
            .collect();
        assert_eq!(
            texts,
            ["oldest event".to_owned(), "newest event".to_owned()]
        );
        assert_eq!(page.last, page.lines[1].id);
    }

    #[tokio::test]
    async fn unwritable_archive_keeps_the_in_memory_log() {
        let path = directory("record-no-archive");
        std::fs::create_dir_all(&path).unwrap();
        let blocker = path.join("not-a-directory");
        std::fs::write(&blocker, b"x").unwrap();

        let recorder = Recorder::start(&config(blocker), 1);
        assert!(!recorder.enabled());
        assert!(recorder.directory().is_none());
        recorder.record_event(1, "info", "tail still works");
        let page = recorder.tail(0, 10, false);
        assert_eq!(page.lines.len(), 1);
        assert_eq!(page.lines[0].kind, "event");
    }

    #[test]
    fn decimation_never_goes_below_one_frame() {
        assert_eq!(telemetry_decimation(10, 20.0), 5);
        assert_eq!(telemetry_decimation(50, 20.0), 1);
        assert_eq!(telemetry_decimation(1000, 20.0), 1);
        assert_eq!(telemetry_decimation(0, 20.0), 1);
    }
}
