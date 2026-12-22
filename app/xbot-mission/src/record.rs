//! Durable JSONL logging and the in-memory tail served to the web page.
//!
//! The control path never waits on disk: records enter a bounded queue and a
//! single writer task owns the file and its rotation. Telemetry is logged at a
//! configurable rate, but every state, authority, rejection or fault change is
//! written even when it falls on a decimated frame.

use std::collections::{BTreeMap, VecDeque};
use std::fs::File;
use std::io::{self, BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use tokio::io::AsyncWriteExt;
use tokio::sync::{mpsc, Mutex as AsyncMutex};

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
const KIND_SAMPLE: &str = "sample";
/// Chart cap for the durable mission log; the mode summary still uses every
/// stored sample in the requested period.
const HISTORY_POINT_MAX: usize = 900;
/// Bound the event list returned by one history query; the newest events are
/// kept and the response carries the total count.
const HISTORY_EVENT_MAX: usize = 1000;
/// Reuse a completed history scan for identical back-to-back queries. The
/// archive is append-only, so a short window is enough to keep a page poll
/// from reading every rotated file on each request.
const HISTORY_CACHE_TTL: Duration = Duration::from_secs(10);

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
    archive_files: u32,
    telemetry_every: u32,
    history_cache: AsyncMutex<Option<HistoryCache>>,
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
            archive_files: config.max_files.max(1),
            telemetry_every: telemetry_every.max(1),
            history_cache: AsyncMutex::new(None),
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

    pub fn record_event(&self, uptime_ms: u64, level: &str, text: &str, mode: &str) {
        let line = EventLine {
            t: unix_ms(),
            up: uptime_ms,
            kind: KIND_EVENT,
            mode,
            level,
            text,
        };
        if let Ok(json) = serde_json::to_string(&line) {
            self.emit(KIND_EVENT, json);
        }
    }

    /// Records one unified journal sample. The state composes the fields and
    /// the energy increment; the recorder owns the wall-clock stamp and ring.
    pub fn record_sample(&self, t_ms: u64, uptime_ms: u64, sample: &SampleFields) {
        let line = SampleLine {
            t: t_ms,
            up: uptime_ms,
            kind: KIND_SAMPLE,
            sample,
        };
        if let Ok(json) = serde_json::to_string(&line) {
            self.emit(KIND_SAMPLE, json);
        }
    }

    /// Reads the durable archive for a period and returns the chart points,
    /// event timeline and per-mode energy totals. Archive I/O runs on the
    /// blocking pool; a disabled or unreadable archive returns an empty
    /// response with `archive = false` (or no data) instead of failing.
    pub async fn history(&self, from_ms: Option<u64>, to_ms: Option<u64>) -> LogHistory {
        let Some(inner) = self.inner.as_ref() else {
            return LogHistory::default();
        };
        let Some(directory) = inner.directory.clone() else {
            return LogHistory::default();
        };
        // A page may poll history while another client asks for the same
        // period. Serialize scans and serve an identical recent result instead
        // of reading every rotated file again.
        let mut cache = inner.history_cache.lock().await;
        if let Some(cached) = cache.as_ref() {
            if cached.from_ms == from_ms
                && cached.to_ms == to_ms
                && cached.computed_at.elapsed() < HISTORY_CACHE_TTL
            {
                return cached.data.clone();
            }
        }
        let max_files = inner.archive_files;
        let result = tokio::task::spawn_blocking(move || {
            read_history(&directory, max_files, from_ms, to_ms)
        })
        .await;
        let history = match result {
            Ok(history) => history,
            Err(error) => {
                log::error!("log history task failed: {error}");
                LogHistory {
                    archive: true,
                    ..Default::default()
                }
            }
        };
        *cache = Some(HistoryCache {
            from_ms,
            to_ms,
            computed_at: Instant::now(),
            data: history.clone(),
        });
        history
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
    mode: &'a str,
    level: &'a str,
    text: &'a str,
}

/// Event as returned by the history query. The archive line has the same
/// shape, so the history response needs no translation.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct EventRecord {
    pub t: u64,
    pub up: u64,
    pub mode: String,
    pub level: String,
    pub text: String,
}

/// Unified 1 Hz journal fields. The archive stores them snake_case next to
/// `t`, `up` and `kind`; the history API returns camelCase chart/summary data.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SampleFields {
    pub mode: String,
    pub dt_ms: u32,
    pub state: Option<String>,
    pub armed: bool,
    pub authority: u8,
    pub rejection: u8,
    pub navigation: bool,
    pub sleep: bool,
    pub pitch_deg: Option<f32>,
    pub roll_deg: Option<f32>,
    pub speed_r_rpm: Option<i16>,
    pub speed_l_rpm: Option<i16>,
    pub forward_mps: Option<f32>,
    pub battery_v: Option<f32>,
    pub faults: Option<u32>,
    pub heading_deg: Option<f32>,
    pub gyro_x_deg_s: Option<f32>,
    pub gyro_y_deg_s: Option<f32>,
    pub gyro_z_deg_s: Option<f32>,
    pub imu_temp_c: Option<f32>,
    pub current_r_a: Option<f32>,
    pub current_l_a: Option<f32>,
    pub board_temp_c: Option<f32>,
    pub mainboard_status: Option<String>,
    pub last_fault: Option<String>,
    pub gauge_voltage_mv: Option<u16>,
    pub gauge_current_ma: Option<i16>,
    pub gauge_soc_percent: Option<u8>,
    pub power_w: Option<f32>,
    pub energy_wh: f64,
    pub charge_mah: f64,
}

#[derive(Serialize)]
struct SampleLine<'a> {
    t: u64,
    up: u64,
    kind: &'static str,
    #[serde(flatten)]
    sample: &'a SampleFields,
}

#[derive(Deserialize)]
struct StoredSample {
    t: u64,
    #[serde(flatten)]
    sample: SampleFields,
}

#[derive(Deserialize)]
struct StoredEvent {
    t: u64,
    #[serde(flatten)]
    event: StoredEventFields,
}

#[derive(Deserialize)]
struct StoredEventFields {
    up: u64,
    mode: String,
    level: String,
    text: String,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LogPoint {
    pub ms: u64,
    pub mode: String,
    pub power_w: Option<f32>,
    pub energy_wh: f64,
    pub charge_mah: f64,
    pub forward_mps: Option<f32>,
    pub pitch_deg: Option<f32>,
    pub roll_deg: Option<f32>,
    pub battery_v: Option<f32>,
    pub voltage_mv: Option<f32>,
    pub soc_percent: Option<f32>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ModeEnergy {
    pub mode: String,
    pub seconds: f64,
    pub samples: u64,
    pub energy_wh: f64,
    pub charge_mah: f64,
    pub average_power_w: Option<f32>,
    pub gauge_seconds: f64,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ModeSegment {
    pub start_ms: u64,
    pub end_ms: u64,
    pub mode: String,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LogHistory {
    pub archive: bool,
    pub samples: usize,
    pub events_total: usize,
    pub covered_seconds: f64,
    pub gauge_seconds: f64,
    pub total_energy_wh: f64,
    pub total_charge_mah: f64,
    pub bucket_seconds: f32,
    pub start_ms: Option<u64>,
    pub end_ms: Option<u64>,
    pub points: Vec<LogPoint>,
    pub modes: Vec<ModeEnergy>,
    pub segments: Vec<ModeSegment>,
    pub events: Vec<EventRecord>,
}

struct HistoryCache {
    from_ms: Option<u64>,
    to_ms: Option<u64>,
    computed_at: Instant,
    data: LogHistory,
}

#[derive(Default)]
struct Average {
    sum: f64,
    count: u32,
}

impl Average {
    fn add(&mut self, value: Option<f32>) {
        if let Some(value) = value {
            if value.is_finite() {
                self.sum += f64::from(value);
                self.count += 1;
            }
        }
    }

    fn merge(&mut self, other: &Self) {
        self.sum += other.sum;
        self.count += other.count;
    }

    fn value(&self) -> Option<f32> {
        (self.count > 0).then(|| (self.sum / f64::from(self.count)) as f32)
    }
}

#[derive(Clone, Default)]
struct ModeSeconds {
    seconds: f64,
    gauge_seconds: f64,
    samples: u64,
    energy_wh: f64,
    charge_mah: f64,
    mode_seconds: Vec<(String, f64)>,
}

impl ModeSeconds {
    fn add(&mut self, mode: &str, dt_ms: f64, gauge_dt_ms: f64, sample: &SampleFields) {
        self.seconds += dt_ms / 1000.0;
        self.gauge_seconds += gauge_dt_ms / 1000.0;
        self.samples += 1;
        self.energy_wh += sample.energy_wh;
        self.charge_mah += sample.charge_mah;
        let weight = dt_ms.max(1.0);
        if let Some((_, value)) = self.mode_seconds.iter_mut().find(|(name, _)| name == mode) {
            *value += weight;
        } else {
            self.mode_seconds.push((mode.to_owned(), weight));
        }
    }

    fn merge(&mut self, other: &Self) {
        self.seconds += other.seconds;
        self.gauge_seconds += other.gauge_seconds;
        self.samples += other.samples;
        self.energy_wh += other.energy_wh;
        self.charge_mah += other.charge_mah;
        for (mode, weight) in &other.mode_seconds {
            if let Some((_, value)) = self.mode_seconds.iter_mut().find(|(name, _)| name == mode) {
                *value += weight;
            } else {
                self.mode_seconds.push((mode.clone(), *weight));
            }
        }
    }

    fn dominant_mode(&self) -> String {
        self.mode_seconds
            .iter()
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map_or_else(|| "unknown".to_owned(), |(mode, _)| mode.clone())
    }
}

#[derive(Default)]
struct Bucket {
    start_ms: Option<u64>,
    seconds: ModeSeconds,
    pitch: Average,
    roll: Average,
    forward: Average,
    battery: Average,
    voltage: Average,
    soc: Average,
}

impl Bucket {
    fn add(&mut self, t: u64, sample: &SampleFields) {
        if self.start_ms.is_none() {
            self.start_ms = Some(t);
        }
        let dt = f64::from(sample.dt_ms);
        let gauge_dt = if sample.power_w.is_some() { dt } else { 0.0 };
        self.seconds.add(&sample.mode, dt, gauge_dt, sample);
        self.pitch.add(sample.pitch_deg);
        self.roll.add(sample.roll_deg);
        self.forward.add(sample.forward_mps);
        self.battery.add(sample.battery_v);
        self.voltage.add(
            sample
                .gauge_voltage_mv
                .map(|voltage| f64::from(voltage) as f32),
        );
        self.soc
            .add(sample.gauge_soc_percent.map(|soc| f64::from(soc) as f32));
    }

    fn merge(&mut self, other: &Self) {
        if self.start_ms.is_none() {
            self.start_ms = other.start_ms;
        }
        self.seconds.merge(&other.seconds);
        self.pitch.merge(&other.pitch);
        self.roll.merge(&other.roll);
        self.forward.merge(&other.forward);
        self.battery.merge(&other.battery);
        self.voltage.merge(&other.voltage);
        self.soc.merge(&other.soc);
    }

    fn finish(&self) -> LogPoint {
        let gauge_seconds = self.seconds.gauge_seconds;
        let power_w =
            (gauge_seconds > 0.0).then(|| (self.seconds.energy_wh / gauge_seconds * 3600.0) as f32);
        LogPoint {
            ms: self.start_ms.unwrap_or(0),
            mode: self.seconds.dominant_mode(),
            power_w,
            energy_wh: round6(self.seconds.energy_wh),
            charge_mah: round6(self.seconds.charge_mah),
            forward_mps: self.forward.value(),
            pitch_deg: self.pitch.value(),
            roll_deg: self.roll.value(),
            battery_v: self.battery.value(),
            voltage_mv: self.voltage.value(),
            soc_percent: self.soc.value(),
        }
    }
}

fn halve_buckets(buckets: &mut Vec<Bucket>) {
    let mut merged = Vec::with_capacity(buckets.len().div_ceil(2));
    let mut iter = std::mem::take(buckets).into_iter();
    while let Some(mut left) = iter.next() {
        if let Some(right) = iter.next() {
            left.merge(&right);
        }
        merged.push(left);
    }
    *buckets = merged;
}

fn round6(value: f64) -> f64 {
    (value * 1_000_000.0).round() / 1_000_000.0
}

fn read_history(
    directory: &Path,
    max_files: u32,
    from_ms: Option<u64>,
    to_ms: Option<u64>,
) -> LogHistory {
    let path = directory.join(FILE_NAME);
    let mut files = Vec::new();
    for index in (1..max_files.max(1)).rev() {
        files.push(archive_path(&path, index));
    }
    files.push(path);

    let mut history = LogHistory {
        archive: true,
        ..Default::default()
    };
    let mut buckets: Vec<Bucket> = Vec::new();
    let mut modes: BTreeMap<String, ModeSeconds> = BTreeMap::new();
    let mut events: VecDeque<EventRecord> = VecDeque::new();
    let mut first_sample: Option<u64> = None;
    let mut last_sample: Option<u64> = None;

    for file_path in files {
        // A rotated file ends before its modification time, so a start bound
        // later than that time cannot select anything from it. Skipping these
        // files keeps a "last hour" query from scanning days of archives.
        if from_ms.is_some_and(|from| file_modified_before(&file_path, from)) {
            continue;
        }
        let file = match File::open(&file_path) {
            Ok(file) => file,
            Err(error) if error.kind() == io::ErrorKind::NotFound => continue,
            Err(error) => {
                log::warn!("cannot read {}: {error}", file_path.display());
                continue;
            }
        };
        let mut reader = BufReader::new(file);
        let mut buffer = Vec::new();
        loop {
            buffer.clear();
            match reader.read_until(b'\n', &mut buffer) {
                Ok(0) => break,
                Ok(_) => {}
                Err(error) => {
                    log::warn!("log history read failed: {error}");
                    break;
                }
            }
            let line = trim_line(&buffer);
            if line.is_empty() {
                continue;
            }
            if contains_bytes(line, b"\"kind\":\"event\"") {
                let Ok(record) = serde_json::from_slice::<StoredEvent>(line) else {
                    continue;
                };
                if !in_period(record.t, from_ms, to_ms) {
                    continue;
                }
                history.events_total += 1;
                events.push_back(EventRecord {
                    t: record.t,
                    up: record.event.up,
                    mode: record.event.mode,
                    level: record.event.level,
                    text: record.event.text,
                });
                if events.len() > HISTORY_EVENT_MAX {
                    events.pop_front();
                }
            } else if contains_bytes(line, b"\"kind\":\"sample\"") {
                let Ok(record) = serde_json::from_slice::<StoredSample>(line) else {
                    continue;
                };
                if !in_period(record.t, from_ms, to_ms) {
                    continue;
                }
                let sample = record.sample;
                history.samples += 1;
                first_sample = Some(first_sample.map_or(record.t, |first| first.min(record.t)));
                if let Some(segment) = history.segments.last_mut() {
                    if segment.mode == sample.mode {
                        segment.end_ms = record.t;
                    } else {
                        segment.end_ms = record.t;
                        history.segments.push(ModeSegment {
                            start_ms: record.t,
                            end_ms: record.t,
                            mode: sample.mode.clone(),
                        });
                    }
                } else {
                    history.segments.push(ModeSegment {
                        start_ms: record.t,
                        end_ms: record.t,
                        mode: sample.mode.clone(),
                    });
                }
                let dt = f64::from(sample.dt_ms);
                let gauge_dt = if sample.power_w.is_some() { dt } else { 0.0 };
                modes.entry(sample.mode.clone()).or_default().add(
                    &sample.mode,
                    dt,
                    gauge_dt,
                    &sample,
                );
                let mut bucket = Bucket::default();
                bucket.add(record.t, &sample);
                buckets.push(bucket);
                last_sample = Some(last_sample.map_or(record.t, |last| last.max(record.t)));
                if buckets.len() >= HISTORY_POINT_MAX * 2 {
                    halve_buckets(&mut buckets);
                }
            }
        }
    }

    history.start_ms = first_sample;
    history.end_ms = last_sample;
    history.events = events.into_iter().collect();
    while buckets.len() > HISTORY_POINT_MAX {
        halve_buckets(&mut buckets);
    }
    history.points = buckets.iter().map(Bucket::finish).collect();
    if let (Some(start), Some(end)) = (first_sample, last_sample) {
        let span_seconds = end.saturating_sub(start) as f32 / 1000.0;
        history.bucket_seconds = span_seconds / history.points.len().max(1) as f32;
    }
    let mut mode_list: Vec<ModeEnergy> = modes
        .into_iter()
        .map(|(mode, accum)| ModeEnergy {
            mode,
            seconds: round6(accum.seconds),
            samples: accum.samples,
            energy_wh: round6(accum.energy_wh),
            charge_mah: round6(accum.charge_mah),
            average_power_w: (accum.gauge_seconds > 0.0)
                .then(|| (accum.energy_wh / accum.gauge_seconds * 3600.0) as f32),
            gauge_seconds: round6(accum.gauge_seconds),
        })
        .collect();
    mode_list.sort_by(|a, b| {
        b.energy_wh
            .total_cmp(&a.energy_wh)
            .then_with(|| b.seconds.total_cmp(&a.seconds))
            .then_with(|| a.mode.cmp(&b.mode))
    });
    history.covered_seconds = round6(mode_list.iter().map(|mode| mode.seconds).sum());
    history.gauge_seconds = round6(mode_list.iter().map(|mode| mode.gauge_seconds).sum());
    history.total_energy_wh = round6(mode_list.iter().map(|mode| mode.energy_wh).sum());
    history.total_charge_mah = round6(mode_list.iter().map(|mode| mode.charge_mah).sum());
    history.modes = mode_list;
    history
}

fn file_modified_before(path: &Path, from_ms: u64) -> bool {
    std::fs::metadata(path)
        .and_then(|metadata| metadata.modified())
        .ok()
        .and_then(|modified| modified.duration_since(UNIX_EPOCH).ok())
        .is_some_and(|modified| (modified.as_millis() as u64) < from_ms)
}

fn trim_line(buffer: &[u8]) -> &[u8] {
    let mut start = 0;
    let mut end = buffer.len();
    while start < end && buffer[start].is_ascii_whitespace() {
        start += 1;
    }
    while end > start && buffer[end - 1].is_ascii_whitespace() {
        end -= 1;
    }
    &buffer[start..end]
}

fn contains_bytes(haystack: &[u8], needle: &[u8]) -> bool {
    !needle.is_empty()
        && haystack.len() >= needle.len()
        && haystack
            .windows(needle.len())
            .any(|window| window == needle)
}

fn in_period(t: u64, from_ms: Option<u64>, to_ms: Option<u64>) -> bool {
    from_ms.is_none_or(|from| t >= from) && to_ms.is_none_or(|to| t <= to)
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

pub(crate) fn unix_ms() -> u64 {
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
        recorder.record_event(7, "warn", "quoted \"text\" and newline\n", "idle");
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
        assert_eq!(event["mode"], "idle");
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
        recorder.record_event(1, "info", "first", "idle");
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
        recorder.record_event(1, "info", "first", "idle");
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
        recorder.record_event(1, "info", "first", "idle");
        recorder.record_telemetry(2, &telemetry);
        recorder.record_event(3, "warn", "second", "idle");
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
        recorder.record_event(1, "info", "oldest event", "idle");
        for frame in 0..(SAMPLE_CAPACITY + 100) {
            recorder.record_telemetry(frame as u64, &telemetry);
        }
        recorder.record_event(2, "warn", "newest event", "idle");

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
        recorder.record_event(1, "info", "tail still works", "idle");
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

    fn sample_line(
        t: u64,
        mode: &str,
        dt_ms: u32,
        power_w: Option<f32>,
        energy_wh: f64,
        charge_mah: f64,
    ) -> String {
        let sample = SampleFields {
            mode: mode.to_owned(),
            dt_ms,
            state: Some("BALANCE".to_owned()),
            armed: true,
            navigation: mode == "navigation",
            gauge_voltage_mv: power_w.map(|_| 40_000),
            gauge_current_ma: power_w.map(|_| -1_000),
            gauge_soc_percent: power_w.map(|_| 80),
            power_w,
            energy_wh,
            charge_mah,
            ..Default::default()
        };
        serde_json::to_string(&SampleLine {
            t,
            up: t,
            kind: KIND_SAMPLE,
            sample: &sample,
        })
        .unwrap()
    }

    fn event_line(t: u64, mode: &str, level: &str, text: &str) -> String {
        serde_json::to_string(&EventLine {
            t,
            up: t,
            kind: KIND_EVENT,
            mode,
            level,
            text,
        })
        .unwrap()
    }

    #[tokio::test]
    async fn unified_samples_are_json_lines_and_hidden_like_telemetry() {
        let path = directory("record-sample");
        let recorder = Recorder::start(&config(path.clone()), 1);
        let sample = SampleFields {
            mode: "balance".to_owned(),
            dt_ms: 1_000,
            state: Some("BALANCE".to_owned()),
            armed: true,
            authority: 0x04,
            navigation: false,
            sleep: false,
            pitch_deg: Some(1.5),
            roll_deg: Some(-0.5),
            forward_mps: Some(0.25),
            battery_v: Some(40.0),
            gauge_voltage_mv: Some(40_100),
            gauge_current_ma: Some(-1_500),
            gauge_soc_percent: Some(85),
            power_w: Some(60.15),
            energy_wh: 0.016_708,
            charge_mah: 0.416_667,
            ..Default::default()
        };
        recorder.record_event(1, "info", "first", "idle");
        recorder.record_sample(1_700_000_000_000, 1_000, &sample);
        settle(&recorder, 2).await;

        let page = recorder.tail(0, 10, true);
        assert_eq!(page.lines.len(), 2);
        assert_eq!(page.lines[1].kind, "sample");
        let line: serde_json::Value =
            serde_json::from_str(&page.lines[1].json).expect("sample json");
        assert_eq!(line["kind"], "sample");
        assert_eq!(line["t"], 1_700_000_000_000u64);
        assert_eq!(line["mode"], "balance");
        assert_eq!(line["state"], "BALANCE");
        assert_eq!(line["gauge_current_ma"], -1_500);
        assert_eq!(line["energy_wh"], 0.016_708);
        assert_eq!(line["charge_mah"], 0.416_667);

        assert_eq!(recorder.tail(0, 10, false).lines.len(), 1);
        let text = std::fs::read_to_string(path.join(FILE_NAME)).unwrap();
        assert_eq!(text.lines().count(), 2);
    }

    #[test]
    fn history_groups_energy_by_mode_and_filters_the_period() {
        let path = directory("record-history-modes");
        std::fs::create_dir_all(&path).unwrap();
        let lines = [
            sample_line(1_000, "idle", 1_000, Some(10.0), 10.0 / 3_600.0, 0.25),
            event_line(1_500, "idle", "info", "ARM requested"),
            sample_line(2_000, "idle", 1_000, Some(10.0), 10.0 / 3_600.0, 0.25),
            sample_line(3_000, "balance", 2_000, Some(20.0), 20.0 / 1_800.0, 1.0),
            event_line(3_500, "balance", "info", "state BALANCE"),
            sample_line(6_000, "offline", 1_000, None, 0.0, 0.0),
        ];
        std::fs::write(path.join(FILE_NAME), lines.join("\n") + "\n").unwrap();

        let all = read_history(&path, 2, None, None);
        assert!(all.archive);
        assert_eq!(all.samples, 4);
        assert_eq!(all.events_total, 2);
        assert_eq!(all.events.len(), 2);
        assert_eq!(all.start_ms, Some(1_000));
        assert_eq!(all.end_ms, Some(6_000));
        assert_eq!(all.points.len(), 4);
        assert_eq!(all.segments.len(), 3);
        assert_eq!(all.segments[0].mode, "idle");
        assert_eq!(all.segments[0].start_ms, 1_000);
        assert_eq!(
            all.segments[0].end_ms, 3_000,
            "a segment ends at the mode change"
        );
        assert_eq!(all.segments[1].mode, "balance");
        assert_eq!(all.segments[2].mode, "offline");
        assert!((all.covered_seconds - 5.0).abs() < 1e-6);
        assert!((all.gauge_seconds - 4.0).abs() < 1e-6);
        assert!((all.total_energy_wh - 0.016_667).abs() < 1e-5);
        assert!((all.total_charge_mah - 1.5).abs() < 1e-6);
        assert_eq!(all.modes[0].mode, "balance", "sorted by energy");
        assert_eq!(all.modes[0].seconds, 2.0);
        assert_eq!(all.modes[0].samples, 1);
        assert!((all.modes[0].average_power_w.unwrap() - 20.0).abs() < 1e-4);
        assert_eq!(all.modes[1].mode, "idle");
        assert_eq!(all.modes[1].seconds, 2.0);
        assert_eq!(all.modes[1].samples, 2);
        assert!((all.modes[1].average_power_w.unwrap() - 10.0).abs() < 1e-4);
        assert_eq!(all.modes[2].mode, "offline");
        assert!(all.modes[2].average_power_w.is_none());

        let window = read_history(&path, 2, Some(2_000), Some(4_000));
        assert_eq!(window.samples, 2);
        assert_eq!(window.events_total, 1);
        assert_eq!(window.events[0].text, "state BALANCE");
        assert_eq!(window.modes.len(), 2);
        assert_eq!(window.start_ms, Some(2_000));
        assert_eq!(window.end_ms, Some(3_000));

        let empty = read_history(&path, 2, Some(10_000), Some(20_000));
        assert_eq!(empty.samples, 0);
        assert!(empty.points.is_empty());
        assert!(empty.events.is_empty());
        assert_eq!(empty.start_ms, None);
        assert_eq!(empty.bucket_seconds, 0.0);
    }

    #[test]
    fn history_reads_archives_oldest_first_and_skips_corrupt_lines() {
        let path = directory("record-history-archives");
        std::fs::create_dir_all(&path).unwrap();
        let base = path.join(FILE_NAME);
        let older = archive_path(&base, 1);
        std::fs::write(
            &older,
            [
                sample_line(1_000, "idle", 1_000, Some(10.0), 0.01, 0.2),
                "not json".to_owned(),
                sample_line(2_000, "idle", 1_000, Some(10.0), 0.01, 0.2),
            ]
            .join("\n")
                + "\n",
        )
        .unwrap();
        std::fs::write(
            &base,
            sample_line(3_000, "balance", 1_000, Some(30.0), 0.03, 0.6) + "\n",
        )
        .unwrap();

        let history = read_history(&path, 2, None, None);
        assert_eq!(history.samples, 3);
        assert_eq!(history.points.len(), 3);
        assert_eq!(history.points[0].ms, 1_000);
        assert_eq!(history.points[2].mode, "balance");
        assert!((history.total_energy_wh - 0.05).abs() < 1e-6);
        assert_eq!(history.segments.len(), 2);
    }

    #[test]
    fn history_can_skip_a_file_that_ends_before_the_period() {
        let path = directory("record-history-skip");
        std::fs::create_dir_all(&path).unwrap();
        let file = path.join(FILE_NAME);
        std::fs::write(
            &file,
            sample_line(1_000, "idle", 1_000, Some(10.0), 0.01, 0.2) + "\n",
        )
        .unwrap();
        std::fs::File::options()
            .write(true)
            .open(&file)
            .unwrap()
            .set_modified(UNIX_EPOCH + Duration::from_secs(1))
            .unwrap();

        assert!(file_modified_before(&file, 2_000));
        assert!(!file_modified_before(&file, 500));
        assert!(!file_modified_before(&path.join("missing.jsonl"), 2_000));
    }

    #[tokio::test]
    async fn history_reuses_an_identical_recent_query() {
        let path = directory("record-history-cache");
        std::fs::create_dir_all(&path).unwrap();
        std::fs::write(
            path.join(FILE_NAME),
            sample_line(1_000, "idle", 1_000, Some(10.0), 0.01, 0.2) + "\n",
        )
        .unwrap();
        let recorder = Recorder::start(&config(path.clone()), 1);

        let first = recorder.history(None, None).await;
        assert_eq!(first.samples, 1);

        // The second identical query must not touch the archive. Removing it
        // would make a fresh scan return an empty history.
        std::fs::remove_file(path.join(FILE_NAME)).unwrap();
        let second = recorder.history(None, None).await;
        assert_eq!(second.samples, 1, "identical query served from cache");

        let different = recorder.history(Some(0), None).await;
        assert_eq!(different.samples, 0, "a different query scans again");
    }

    #[test]
    fn history_downsamples_long_periods_without_losing_totals() {
        let path = directory("record-history-downsample");
        std::fs::create_dir_all(&path).unwrap();
        let mut lines = Vec::new();
        for index in 0..2_000u64 {
            lines.push(sample_line(
                1_000 + index * 1_000,
                "balance",
                1_000,
                Some(36.0),
                0.01,
                0.2,
            ));
        }
        std::fs::write(path.join(FILE_NAME), lines.join("\n") + "\n").unwrap();

        let history = read_history(&path, 1, None, None);
        assert_eq!(history.samples, 2_000);
        assert!(history.points.len() <= HISTORY_POINT_MAX);
        assert!(history.points.len() > HISTORY_POINT_MAX / 2);
        assert_eq!(history.points.first().unwrap().ms, 1_000);
        assert!((history.covered_seconds - 2_000.0).abs() < 1e-6);
        assert!((history.total_energy_wh - 20.0).abs() < 1e-5);
        assert!((history.total_charge_mah - 400.0).abs() < 1e-4);
        assert_eq!(history.modes.len(), 1);
        assert_eq!(history.modes[0].samples, 2_000);
        assert!((history.modes[0].average_power_w.unwrap() - 36.0).abs() < 1e-4);
        assert!(history.bucket_seconds > 1.0);
    }

    #[test]
    fn history_keeps_the_newest_events_when_the_period_is_large() {
        let path = directory("record-history-events");
        std::fs::create_dir_all(&path).unwrap();
        let mut lines = Vec::new();
        for index in 0..(HISTORY_EVENT_MAX + 5) {
            lines.push(event_line(
                1_000 + index as u64,
                "idle",
                "info",
                &format!("event {index}"),
            ));
        }
        std::fs::write(path.join(FILE_NAME), lines.join("\n") + "\n").unwrap();

        let history = read_history(&path, 1, None, None);
        assert_eq!(history.events_total, HISTORY_EVENT_MAX + 5);
        assert_eq!(history.events.len(), HISTORY_EVENT_MAX);
        assert_eq!(history.events[0].text, "event 5");
        assert_eq!(
            history.events.last().unwrap().text,
            format!("event {}", HISTORY_EVENT_MAX + 4)
        );
    }

    #[tokio::test]
    async fn history_is_empty_when_the_archive_is_unavailable() {
        let recorder = Recorder::disabled();
        let history = recorder.history(None, None).await;
        assert!(!history.archive);
        assert_eq!(history.samples, 0);

        let path = directory("record-history-disabled");
        let config = LoggingConfig {
            enabled: false,
            ..config(path)
        };
        let recorder = Recorder::start(&config, 1);
        let history = recorder.history(None, None).await;
        assert!(!history.archive);
    }
}
