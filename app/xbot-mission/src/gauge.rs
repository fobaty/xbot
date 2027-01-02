//! Read-only BQ34Z100-G1 pack gauge on the Raspberry Pi I2C bus.
//!
//! The gauge is a monitor only. The header readout and Settings page poll it;
//! nothing in the control or safety path consumes these values, and the BMS
//! plus the Pico voltage thresholds remain authoritative.

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::fd::AsRawFd;
use std::os::raw::{c_int, c_ulong, c_void};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::sync::Notify;

use crate::config::GaugeConfig;

const I2C_RDWR: c_ulong = 0x0707;
const I2C_M_RD: u16 = 0x0001;

const REG_STATE_OF_CHARGE: u8 = 0x02;
const REG_REMAINING_CAPACITY: u8 = 0x04;
const REG_FULL_CHARGE_CAPACITY: u8 = 0x06;
const REG_VOLTAGE: u8 = 0x08;
const REG_AVERAGE_CURRENT: u8 = 0x0a;
const REG_TEMPERATURE: u8 = 0x0c;
const REG_FLAGS: u8 = 0x0e;
const REG_CURRENT: u8 = 0x10;

/// The background sampler covers the time the Settings page is closed; the
/// page's own 2 s polls add denser points while it is open. Both share one
/// bounded ring, so a long browsing session cannot grow memory.
const HISTORY_INTERVAL: Duration = Duration::from_secs(5);
const HISTORY_MIN_SPACING_MS: u64 = 1_000;
const HISTORY_POINT_MAX: usize = 900;
const HISTORY_HEADER: &str = "ms,voltage_mv,current_ma,remaining_mah,soc_percent";
/// Longer intervals are treated as gaps: either reconciled from the gauge's
/// remaining-capacity delta or skipped, never integrated from one old current.
const HISTORY_MAX_GAP_MS: u64 = 15_000;
/// Rewrite the append-only file after this many appends so points outside the
/// retention window leave the disk as well as the ring. At the 5 s sampler
/// rate that is one compaction per 12 hours.
const HISTORY_COMPACT_AFTER: usize = 8_640;

fn retention_window_ms(days: u32) -> u64 {
    u64::from(days) * 24 * 60 * 60 * 1_000
}

const FLAG_NAMES: [(u16, &str); 13] = [
    (1 << 0, "DSG"),
    (1 << 1, "SOCF"),
    (1 << 2, "SOC1"),
    (1 << 4, "CF"),
    (1 << 7, "OCVTAKEN"),
    (1 << 8, "CHG"),
    (1 << 9, "FC"),
    (1 << 10, "XCHG"),
    (1 << 11, "CHG_INH"),
    (1 << 12, "BATLOW"),
    (1 << 13, "BATHI"),
    (1 << 14, "OTD"),
    (1 << 15, "OTC"),
];

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Snapshot {
    pub available: bool,
    pub error: Option<String>,
    pub device: String,
    /// 7-bit I2C address, as shown on the Settings card.
    pub address: u8,
    /// True while the service is allowed to poll the gauge over I2C.
    pub polling: bool,
    /// True when `[gauge] enabled` permits polling at all.
    pub configured: bool,
    pub readings: Option<Readings>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Readings {
    pub voltage_mv: u16,
    /// Signed as reported by `Current()`; units are mA.
    pub current_ma: i16,
    pub average_current_ma: i16,
    pub state_of_charge_percent: u8,
    pub remaining_capacity_mah: u16,
    pub full_charge_capacity_mah: u16,
    pub temperature_c: f32,
    pub flags: u16,
    pub flags_set: Vec<&'static str>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HistoryPoint {
    pub ms: u64,
    pub voltage_mv: u16,
    pub current_ma: i16,
    /// Stored in the CSV to reconcile Pi-off gaps; not needed by the chart.
    #[serde(skip)]
    pub remaining_capacity_mah: Option<u16>,
    #[serde(skip)]
    pub state_of_charge_percent: Option<u8>,
}

/// Downsampled voltage/current timeline for the Settings chart. `samples` is
/// the number of stored readings before bucketing, so the page can say how
/// many points the chart represents. Charge and discharge totals are computed
/// from the full-resolution samples in the requested period, before bucketing.
#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct History {
    pub samples: usize,
    pub bucket_seconds: f32,
    pub points: Vec<HistoryPoint>,
    pub charged_mah: f64,
    pub charged_wh: f64,
    pub discharged_mah: f64,
    pub discharged_wh: f64,
    pub measured_seconds: f64,
    pub gap_count: usize,
    pub reconciled_gaps: usize,
}

/// Owns the gauge's background history. Reads remain on-demand; the sampler
/// only records what a live I2C read returned, so a missing gauge leaves gaps
/// rather than inventing values.
pub struct Monitor {
    config: GaugeConfig,
    /// Runtime polling switch persisted by the Settings checkbox. The sampler
    /// and the on-demand endpoint both consult it before touching I2C.
    polling: AtomicBool,
    samples: Mutex<VecDeque<HistoryPoint>>,
    /// Newest successful reading and the epoch millisecond it was taken. The
    /// journal sampler reuses it instead of adding I2C traffic on its own.
    latest: Mutex<Option<(u64, Readings)>>,
    /// Append-only CSV attached by the service; `None` keeps the monitor in
    /// memory only, which is what unit tests use.
    store: Mutex<Option<HistoryStore>>,
}

struct HistoryStore {
    path: PathBuf,
    file: File,
    appended: usize,
}

impl Monitor {
    pub fn new(config: GaugeConfig) -> Arc<Self> {
        let polling = config.enabled;
        Arc::new(Self {
            config,
            polling: AtomicBool::new(polling),
            samples: Mutex::new(VecDeque::new()),
            latest: Mutex::new(None),
            store: Mutex::new(None),
        })
    }

    /// Loads surviving points from the history CSV and appends every later
    /// sample to it. Best effort: an unwritable path logs once and leaves the
    /// in-memory ring working, so persistence can never block sampling.
    pub fn open_history(&self, path: &Path) {
        if !self.config.enabled {
            return;
        }
        let now = now_millis();
        let mut samples = self
            .samples
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut merged = Vec::new();
        match fs::read_to_string(path) {
            Ok(text) => {
                for line in text.lines() {
                    if let Some(point) = parse_history_line(line) {
                        if point.ms >= now.saturating_sub(self.retention_window_ms()) {
                            merged.push(point);
                        }
                    }
                }
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => {
                log::warn!(
                    "battery gauge history: cannot read {}: {error}",
                    path.display()
                );
            }
        }
        if !samples.is_empty() {
            let mut existing: Vec<HistoryPoint> = samples.drain(..).collect();
            merged.append(&mut existing);
        }
        merged.sort_by_key(|point| point.ms);
        merged.dedup_by_key(|point| point.ms);
        *samples = merged.into_iter().collect();

        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                if let Err(error) = fs::create_dir_all(parent) {
                    log::warn!(
                        "battery gauge history: cannot create {}: {error}",
                        parent.display()
                    );
                }
            }
        }
        if path.exists() {
            if let Err(error) = write_history(path, &samples) {
                log::warn!(
                    "battery gauge history: cannot rewrite {}: {error}",
                    path.display()
                );
            }
        }
        match OpenOptions::new().create(true).append(true).open(path) {
            Ok(mut file) => {
                if file.metadata().map(|meta| meta.len() == 0).unwrap_or(false) {
                    let _ = writeln!(file, "{HISTORY_HEADER}");
                }
                *self
                    .store
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(HistoryStore {
                    path: path.to_path_buf(),
                    file,
                    appended: 0,
                });
            }
            Err(error) => {
                log::warn!(
                    "battery gauge history: cannot append to {}: {error}",
                    path.display()
                );
                *self
                    .store
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner()) = None;
            }
        }
    }

    pub fn enabled(&self) -> bool {
        self.config.enabled
    }

    /// True when `[gauge] enabled` permits polling regardless of the UI switch.
    pub fn configured(&self) -> bool {
        self.config.enabled
    }

    pub fn polling(&self) -> bool {
        self.config.enabled && self.polling.load(Ordering::SeqCst)
    }

    /// Applies the persisted UI polling preference and returns the effective
    /// state. A deployment with `[gauge] enabled = false` can never be turned on
    /// from the page.
    pub fn set_polling(&self, enabled: bool) -> bool {
        let effective = enabled && self.config.enabled;
        self.polling.store(effective, Ordering::SeqCst);
        effective
    }

    fn retention_window_ms(&self) -> u64 {
        retention_window_ms(self.config.history_days)
    }

    /// Reads the gauge once and records a history point when the read worked.
    pub async fn snapshot(&self) -> Snapshot {
        if !self.polling() {
            let reason = if self.config.enabled {
                "battery gauge polling is off"
            } else {
                "battery gauge disabled in [gauge]"
            };
            return Snapshot {
                available: false,
                error: Some(reason.to_owned()),
                device: self.config.device.clone(),
                address: self.config.address,
                polling: false,
                configured: self.config.enabled,
                readings: None,
            };
        }
        let mut snapshot = snapshot(&self.config).await;
        snapshot.polling = true;
        snapshot.configured = self.config.enabled;
        if let Some(readings) = &snapshot.readings {
            self.record(now_millis(), readings);
        }
        snapshot
    }

    pub async fn sample(&self) {
        let _ = self.snapshot().await;
    }

    pub fn record(&self, ms: u64, readings: &Readings) {
        *self
            .latest
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some((ms, readings.clone()));
        let mut samples = self
            .samples
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if let Some(last) = samples.back() {
            if ms.saturating_sub(last.ms) < HISTORY_MIN_SPACING_MS {
                return;
            }
        }
        let cutoff = ms.saturating_sub(retention_window_ms(self.config.history_days));
        while samples.front().is_some_and(|sample| sample.ms < cutoff) {
            samples.pop_front();
        }
        let point = HistoryPoint {
            ms,
            voltage_mv: readings.voltage_mv,
            current_ma: readings.current_ma,
            remaining_capacity_mah: Some(readings.remaining_capacity_mah),
            state_of_charge_percent: Some(readings.state_of_charge_percent),
        };
        samples.push_back(point.clone());
        self.append_history(&samples, &point);
    }

    fn append_history(&self, samples: &VecDeque<HistoryPoint>, point: &HistoryPoint) {
        let mut guard = self
            .store
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let Some(store) = guard.as_mut() else {
            return;
        };
        let outcome = (|| -> io::Result<()> {
            store
                .file
                .write_all(format!("{}\n", history_line(point)).as_bytes())?;
            store.appended += 1;
            if store.appended >= HISTORY_COMPACT_AFTER {
                write_history(&store.path, samples)?;
                store.file = OpenOptions::new().append(true).open(&store.path)?;
                store.appended = 0;
            }
            Ok(())
        })();
        if let Err(error) = outcome {
            log::warn!(
                "battery gauge history: cannot append to {}: {error}",
                store.path.display()
            );
            *guard = None;
        }
    }

    /// Newest reading if it is no older than `max_age_ms`. The journal uses
    /// this freshness gate so a missing gauge leaves energy at zero instead of
    /// integrating a stale current forever.
    pub fn latest_at(&self, now_ms: u64, max_age_ms: u64) -> Option<Readings> {
        let latest = self
            .latest
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        latest.as_ref().and_then(|(ms, readings)| {
            (now_ms.saturating_sub(*ms) <= max_age_ms).then(|| readings.clone())
        })
    }

    #[cfg(test)]
    pub fn history(&self) -> History {
        self.history_between(None, None)
    }

    /// Returns the stored samples between `from_ms` and `to_ms` (inclusive,
    /// either side optional) before downsampling to the chart cap.
    pub fn history_between(&self, from_ms: Option<u64>, to_ms: Option<u64>) -> History {
        let samples = self
            .samples
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        history_from(&samples, from_ms, to_ms)
    }
}

/// Records one point every `HISTORY_INTERVAL` until shutdown. I2C transfers
/// still run on the blocking pool inside `snapshot`.
pub async fn run(monitor: Arc<Monitor>, shutdown: Arc<Notify>) {
    loop {
        monitor.sample().await;
        tokio::select! {
            _ = tokio::time::sleep(HISTORY_INTERVAL) => {}
            _ = shutdown.notified() => break,
        }
    }
}

#[derive(Default)]
struct HistoryTotals {
    charged_mah: f64,
    charged_wh: f64,
    discharged_mah: f64,
    discharged_wh: f64,
    measured_seconds: f64,
    gap_count: usize,
    reconciled_gaps: usize,
}

impl HistoryTotals {
    fn add_pair(&mut self, first: &HistoryPoint, second: &HistoryPoint) {
        let dt_ms = second.ms.saturating_sub(first.ms);
        if dt_ms == 0 {
            return;
        }
        let voltage_v = (f64::from(first.voltage_mv) + f64::from(second.voltage_mv)) / 2_000.0;
        if dt_ms > HISTORY_MAX_GAP_MS {
            self.gap_count += 1;
            let (Some(first_remaining), Some(second_remaining)) =
                (first.remaining_capacity_mah, second.remaining_capacity_mah)
            else {
                return;
            };
            self.reconciled_gaps += 1;
            let delta_mah = f64::from(i32::from(second_remaining) - i32::from(first_remaining));
            if delta_mah > 0.0 {
                self.charged_mah += delta_mah;
                self.charged_wh += voltage_v * delta_mah / 1_000.0;
            } else if delta_mah < 0.0 {
                let discharged_mah = -delta_mah;
                self.discharged_mah += discharged_mah;
                self.discharged_wh += voltage_v * discharged_mah / 1_000.0;
            }
            return;
        }
        self.measured_seconds += dt_ms as f64 / 1_000.0;
        let dt_hours = dt_ms as f64 / 3_600_000.0;
        let (charged_mah, discharged_mah) = split_current_integral(
            f64::from(first.current_ma),
            f64::from(second.current_ma),
            dt_hours,
        );
        self.charged_mah += charged_mah;
        self.charged_wh += voltage_v * charged_mah / 1_000.0;
        self.discharged_mah += discharged_mah;
        self.discharged_wh += voltage_v * discharged_mah / 1_000.0;
    }
}

/// Integrates a linearly varying current over one interval, keeping positive
/// (charging) and negative (discharging) charge separate even when the sign
/// crosses inside the interval.
fn split_current_integral(first_ma: f64, second_ma: f64, dt_hours: f64) -> (f64, f64) {
    if first_ma >= 0.0 && second_ma >= 0.0 {
        (((first_ma + second_ma) / 2.0) * dt_hours, 0.0)
    } else if first_ma <= 0.0 && second_ma <= 0.0 {
        (0.0, (-(first_ma + second_ma) / 2.0) * dt_hours)
    } else if first_ma < 0.0 {
        let crossing = first_ma / (first_ma - second_ma);
        (
            0.5 * second_ma * (1.0 - crossing) * dt_hours,
            0.5 * -first_ma * crossing * dt_hours,
        )
    } else {
        let crossing = first_ma / (first_ma - second_ma);
        (
            0.5 * first_ma * crossing * dt_hours,
            0.5 * -second_ma * (1.0 - crossing) * dt_hours,
        )
    }
}

fn round6(value: f64) -> f64 {
    (value * 1_000_000.0).round() / 1_000_000.0
}

fn history_from(
    samples: &VecDeque<HistoryPoint>,
    from_ms: Option<u64>,
    to_ms: Option<u64>,
) -> History {
    let selected: Vec<&HistoryPoint> = samples
        .iter()
        .filter(|sample| {
            from_ms.is_none_or(|from| sample.ms >= from) && to_ms.is_none_or(|to| sample.ms <= to)
        })
        .collect();
    if selected.is_empty() {
        return History::default();
    }
    let mut totals = HistoryTotals::default();
    for pair in selected.windows(2) {
        totals.add_pair(pair[0], pair[1]);
    }
    let step = selected.len().div_ceil(HISTORY_POINT_MAX).max(1);
    let points: Vec<HistoryPoint> = selected
        .chunks(step)
        .map(|chunk| {
            let voltage = chunk
                .iter()
                .map(|sample| sample.voltage_mv as f64)
                .sum::<f64>()
                / chunk.len() as f64;
            let current = chunk
                .iter()
                .map(|sample| sample.current_ma as f64)
                .sum::<f64>()
                / chunk.len() as f64;
            HistoryPoint {
                ms: chunk[0].ms,
                voltage_mv: voltage.round().clamp(0.0, u16::MAX as f64) as u16,
                current_ma: current.round().clamp(i16::MIN as f64, i16::MAX as f64) as i16,
                remaining_capacity_mah: None,
                state_of_charge_percent: None,
            }
        })
        .collect();
    let first = selected.first().map(|sample| sample.ms).unwrap_or(0);
    let last = selected.last().map(|sample| sample.ms).unwrap_or(first);
    let span_seconds = last.saturating_sub(first) as f32 / 1_000.0;
    History {
        samples: selected.len(),
        bucket_seconds: span_seconds / points.len() as f32,
        points,
        charged_mah: round6(totals.charged_mah),
        charged_wh: round6(totals.charged_wh),
        discharged_mah: round6(totals.discharged_mah),
        discharged_wh: round6(totals.discharged_wh),
        measured_seconds: round6(totals.measured_seconds),
        gap_count: totals.gap_count,
        reconciled_gaps: totals.reconciled_gaps,
    }
}

fn now_millis() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

fn parse_history_line(line: &str) -> Option<HistoryPoint> {
    let line = line.trim();
    if line.is_empty() || line.starts_with("ms,") {
        return None;
    }
    let mut fields = line.split(',');
    let ms = fields.next()?.parse::<u64>().ok()?;
    let voltage_mv = fields.next()?.parse::<u16>().ok()?;
    let current_ma = fields.next()?.parse::<i16>().ok()?;
    let remaining_capacity_mah = fields.next().and_then(|value| value.parse::<u16>().ok());
    let state_of_charge_percent = fields.next().and_then(|value| value.parse::<u8>().ok());
    if fields.next().is_some() {
        return None;
    }
    Some(HistoryPoint {
        ms,
        voltage_mv,
        current_ma,
        remaining_capacity_mah,
        state_of_charge_percent,
    })
}

fn history_line(point: &HistoryPoint) -> String {
    let remaining = point
        .remaining_capacity_mah
        .map_or_else(String::new, |value| value.to_string());
    let soc = point
        .state_of_charge_percent
        .map_or_else(String::new, |value| value.to_string());
    format!(
        "{},{},{},{},{}",
        point.ms, point.voltage_mv, point.current_ma, remaining, soc
    )
}

/// Writes the ring to a sibling temporary file and renames it over the live
/// history, so a crash during compaction leaves the previous file readable.
fn write_history(path: &Path, samples: &VecDeque<HistoryPoint>) -> io::Result<()> {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(".tmp");
    let temporary = PathBuf::from(temporary);
    let mut file = File::create(&temporary)?;
    writeln!(file, "{HISTORY_HEADER}")?;
    for point in samples {
        writeln!(file, "{}", history_line(point))?;
    }
    file.sync_all()?;
    fs::rename(&temporary, path)
}

/// Energy consumed over one journal interval. Positive values mean discharge;
/// charging (positive gauge current) yields negative consumption so a period's
/// total remains net energy taken from the pack.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnergyDelta {
    pub charge_mah: f64,
    pub energy_wh: f64,
    pub power_w: f64,
}

pub fn energy_delta(readings: &Readings, dt_ms: u32) -> EnergyDelta {
    let voltage_v = f64::from(readings.voltage_mv) / 1000.0;
    let current_a = f64::from(readings.current_ma) / 1000.0;
    let power_w = -(voltage_v * current_a);
    let dt_hours = f64::from(dt_ms) / 3_600_000.0;
    EnergyDelta {
        charge_mah: -f64::from(readings.current_ma) * dt_hours,
        energy_wh: power_w * dt_hours,
        power_w,
    }
}

#[repr(C)]
struct I2cMsg {
    addr: u16,
    flags: u16,
    len: u16,
    buf: *mut u8,
}

#[repr(C)]
struct I2cRdwrIoctlData {
    msgs: *mut I2cMsg,
    nmsgs: u32,
}

extern "C" {
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
}

trait RegisterReader {
    fn read_register(&mut self, register: u8, output: &mut [u8]) -> io::Result<()>;
}

struct I2cGauge {
    file: File,
    address: u16,
}

impl I2cGauge {
    fn open(device: &str, address: u8) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(device)?;
        Ok(Self {
            file,
            address: u16::from(address),
        })
    }
}

impl RegisterReader for I2cGauge {
    fn read_register(&mut self, register: u8, output: &mut [u8]) -> io::Result<()> {
        let length = u16::try_from(output.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "I2C read is too long"))?;
        let mut command = [register];
        let mut messages = [
            I2cMsg {
                addr: self.address,
                flags: 0,
                len: 1,
                buf: command.as_mut_ptr(),
            },
            I2cMsg {
                addr: self.address,
                flags: I2C_M_RD,
                len: length,
                buf: output.as_mut_ptr(),
            },
        ];
        let mut data = I2cRdwrIoctlData {
            msgs: messages.as_mut_ptr(),
            nmsgs: messages.len() as u32,
        };
        // SAFETY: the file descriptor is open for the lifetime of the call and
        // both messages point into buffers that outlive the ioctl.
        let result = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                I2C_RDWR,
                &mut data as *mut I2cRdwrIoctlData as *mut c_void,
            )
        };
        if result < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }
}

/// Reads the gauge once. Blocking I2C transfers run on the blocking pool so a
/// stuck bus cannot stall the async runtime.
pub async fn snapshot(config: &GaugeConfig) -> Snapshot {
    let device = config.device.clone();
    let address = config.address;
    if !config.enabled {
        return Snapshot {
            available: false,
            error: Some("battery gauge disabled in [gauge]".to_owned()),
            device,
            address,
            polling: false,
            configured: false,
            readings: None,
        };
    }
    let read_device = device.clone();
    let result = tokio::task::spawn_blocking(move || read_snapshot(&read_device, address)).await;
    match result {
        Ok(Ok(readings)) => Snapshot {
            available: true,
            error: None,
            device,
            address,
            polling: true,
            configured: true,
            readings: Some(readings),
        },
        Ok(Err(error)) => Snapshot {
            available: false,
            error: Some(error),
            device,
            address,
            polling: true,
            configured: true,
            readings: None,
        },
        Err(error) => Snapshot {
            available: false,
            error: Some(format!("battery gauge read task failed: {error}")),
            device,
            address,
            polling: true,
            configured: true,
            readings: None,
        },
    }
}

fn read_snapshot(device: &str, address: u8) -> Result<Readings, String> {
    let mut gauge = I2cGauge::open(device, address)
        .map_err(|error| format!("cannot open {device}: {error}"))?;
    read_readings(&mut gauge).map_err(|error| format!("cannot read {address:#04x}: {error}"))
}

fn read_readings(reader: &mut impl RegisterReader) -> io::Result<Readings> {
    let state_of_charge_percent = read_u8(reader, REG_STATE_OF_CHARGE)?;
    let remaining_capacity_mah = read_u16(reader, REG_REMAINING_CAPACITY)?;
    let full_charge_capacity_mah = read_u16(reader, REG_FULL_CHARGE_CAPACITY)?;
    let voltage_mv = read_u16(reader, REG_VOLTAGE)?;
    let average_current_ma = read_u16(reader, REG_AVERAGE_CURRENT)? as i16;
    let temperature_deci_kelvin = read_u16(reader, REG_TEMPERATURE)?;
    let flags = read_u16(reader, REG_FLAGS)?;
    let current_ma = read_u16(reader, REG_CURRENT)? as i16;
    Ok(Readings {
        voltage_mv,
        current_ma,
        average_current_ma,
        state_of_charge_percent,
        remaining_capacity_mah,
        full_charge_capacity_mah,
        temperature_c: temperature_deci_kelvin as f32 / 10.0 - 273.15,
        flags,
        flags_set: flag_names(flags),
    })
}

fn read_u8(reader: &mut impl RegisterReader, register: u8) -> io::Result<u8> {
    let mut bytes = [0u8; 1];
    reader.read_register(register, &mut bytes)?;
    Ok(bytes[0])
}

fn read_u16(reader: &mut impl RegisterReader, register: u8) -> io::Result<u16> {
    let mut bytes = [0u8; 2];
    reader.read_register(register, &mut bytes)?;
    Ok(u16::from_le_bytes(bytes))
}

fn flag_names(flags: u16) -> Vec<&'static str> {
    FLAG_NAMES
        .iter()
        .filter_map(|(bit, name)| (flags & bit != 0).then_some(*name))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    struct FakeGauge {
        registers: HashMap<u8, Vec<u8>>,
    }

    impl RegisterReader for FakeGauge {
        fn read_register(&mut self, register: u8, output: &mut [u8]) -> io::Result<()> {
            let bytes = self.registers.get(&register).ok_or_else(|| {
                io::Error::new(io::ErrorKind::NotFound, format!("missing {register:#04x}"))
            })?;
            output.copy_from_slice(bytes);
            Ok(())
        }
    }

    fn sample() -> FakeGauge {
        let mut registers = HashMap::new();
        registers.insert(REG_STATE_OF_CHARGE, vec![87]);
        registers.insert(REG_REMAINING_CAPACITY, vec![0x10, 0x0e]); // 3600
        registers.insert(REG_FULL_CHARGE_CAPACITY, vec![0x30, 0x11]); // 4400
        registers.insert(REG_VOLTAGE, vec![0x30, 0x75]); // 30000 mV
        registers.insert(REG_AVERAGE_CURRENT, vec![0x18, 0xfc]); // -1000 mA
        registers.insert(REG_TEMPERATURE, vec![0xb3, 0x0b]); // 299.5 K
        registers.insert(REG_FLAGS, vec![0x01, 0x02]); // DSG + FC
        registers.insert(REG_CURRENT, vec![0xd0, 0x07]); // 2000 mA
        FakeGauge { registers }
    }

    #[test]
    fn decodes_little_endian_words_and_signed_currents() {
        let readings = read_readings(&mut sample()).unwrap();
        assert_eq!(readings.voltage_mv, 30_000);
        assert_eq!(readings.current_ma, 2_000);
        assert_eq!(readings.average_current_ma, -1_000);
        assert_eq!(readings.state_of_charge_percent, 87);
        assert_eq!(readings.remaining_capacity_mah, 3_600);
        assert_eq!(readings.full_charge_capacity_mah, 4_400);
        assert!((readings.temperature_c - 26.35).abs() < 0.001);
        assert_eq!(readings.flags, 0x0201);
        assert_eq!(readings.flags_set, vec!["DSG", "FC"]);
    }

    #[test]
    fn flags_use_the_gauge_bit_layout() {
        assert_eq!(
            flag_names(0xff02),
            vec!["SOCF", "CHG", "FC", "XCHG", "CHG_INH", "BATLOW", "BATHI", "OTD", "OTC"]
        );
        assert!(flag_names(0).is_empty());
    }

    #[test]
    fn a_missing_register_is_an_error() {
        let mut gauge = sample();
        gauge.registers.remove(&REG_VOLTAGE);
        let error = read_readings(&mut gauge).unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::NotFound);
    }

    #[tokio::test]
    async fn a_disabled_gauge_reports_the_reason() {
        let config = GaugeConfig {
            enabled: false,
            ..Default::default()
        };
        let snapshot = snapshot(&config).await;
        assert!(!snapshot.available);
        assert_eq!(
            snapshot.error.as_deref(),
            Some("battery gauge disabled in [gauge]")
        );
        assert!(!snapshot.polling);
        assert!(!snapshot.configured);
        assert!(snapshot.readings.is_none());
    }

    #[tokio::test]
    async fn paused_polling_skips_i2c_and_reports_the_reason() {
        let monitor = Monitor::new(GaugeConfig {
            device: "/nonexistent/xbot-i2c".to_owned(),
            ..Default::default()
        });
        assert!(monitor.polling());
        assert!(!monitor.set_polling(false));
        assert!(!monitor.polling());
        assert!(monitor.configured());

        let snapshot = monitor.snapshot().await;
        assert!(!snapshot.available);
        assert!(!snapshot.polling);
        assert!(snapshot.configured);
        assert_eq!(
            snapshot.error.as_deref(),
            Some("battery gauge polling is off")
        );
        assert!(snapshot.readings.is_none());

        assert!(monitor.set_polling(true));
        assert!(monitor.polling());
    }

    #[test]
    fn a_disabled_deployment_cannot_be_enabled_from_the_page() {
        let monitor = Monitor::new(GaugeConfig {
            enabled: false,
            ..Default::default()
        });
        assert!(!monitor.configured());
        assert!(!monitor.polling());
        assert!(!monitor.set_polling(true));
        assert!(!monitor.polling());
    }

    fn readings(voltage_mv: u16, current_ma: i16) -> Readings {
        Readings {
            voltage_mv,
            current_ma,
            average_current_ma: current_ma,
            state_of_charge_percent: 50,
            remaining_capacity_mah: 2_200,
            full_charge_capacity_mah: 4_400,
            temperature_c: 25.0,
            flags: 0,
            flags_set: Vec::new(),
        }
    }

    #[test]
    fn gauge_history_spaces_points_and_prunes_the_window() {
        let monitor = Monitor::new(GaugeConfig::default());
        assert!(monitor.enabled());
        assert!(monitor.history().points.is_empty());

        let mut reading = readings(40_000, -1_000);
        monitor.record(1_000, &reading);
        monitor.record(1_500, &reading);
        assert_eq!(monitor.history().samples, 1, "sub-second polls are ignored");
        reading.voltage_mv = 40_100;
        reading.current_ma = -1_500;
        monitor.record(2_000, &reading);
        let history = monitor.history();
        assert_eq!(history.samples, 2);
        assert_eq!(history.points.len(), 2);
        assert_eq!(history.points[0].ms, 1_000);
        assert_eq!(history.points[0].voltage_mv, 40_000);
        assert_eq!(history.points[1].current_ma, -1_500);
        assert!((history.bucket_seconds - 0.5).abs() < 0.01);

        let old = 2_000;
        let fresh = old + retention_window_ms(monitor.config.history_days) + 1;
        monitor.record(fresh, &reading);
        let history = monitor.history();
        assert_eq!(
            history.samples, 1,
            "points older than the window are dropped"
        );
        assert_eq!(history.points[0].ms, fresh);
    }

    #[test]
    fn gauge_history_retains_the_configured_days() {
        let monitor = Monitor::new(GaugeConfig {
            history_days: 3,
            ..Default::default()
        });
        let reading = readings(40_000, -1_000);
        let window = retention_window_ms(3);
        let now = 10 * window;
        monitor.record(now - window - 1, &reading);
        monitor.record(now - window / 2, &reading);
        let history = monitor.history();
        assert_eq!(history.samples, 2);
        monitor.record(now, &reading);
        let history = monitor.history();
        assert_eq!(history.samples, 2);
        assert_eq!(history.points.first().unwrap().ms, now - window / 2);
    }

    #[test]
    fn gauge_history_filters_the_requested_period() {
        let monitor = Monitor::new(GaugeConfig::default());
        let reading = readings(40_000, -1_000);
        for index in 0..=5u64 {
            monitor.record(1_000 + index * 1_000, &reading);
        }

        let window = monitor.history_between(Some(2_000), Some(4_000));
        assert_eq!(window.samples, 3);
        assert_eq!(window.points.len(), 3);
        assert_eq!(window.points[0].ms, 2_000);
        assert_eq!(window.points[2].ms, 4_000);
        assert!((window.bucket_seconds - 2.0 / 3.0).abs() < 0.01);

        assert_eq!(monitor.history_between(Some(4_000), None).samples, 3);
        assert_eq!(monitor.history_between(None, Some(2_000)).samples, 2);
        let empty = monitor.history_between(Some(10_000), Some(20_000));
        assert_eq!(empty.samples, 0);
        assert!(empty.points.is_empty());
    }

    #[test]
    fn gauge_history_survives_a_restart_and_compacts_the_file() {
        let path = std::env::temp_dir().join(format!(
            "xbot-gauge-history-{}-{}.csv",
            std::process::id(),
            now_millis()
        ));
        let now = now_millis();
        let old = now - retention_window_ms(30) - 60_000;
        let first = now - 120_000;
        let second = now - 60_000;
        fs::write(
            &path,
            format!(
                "{HISTORY_HEADER}\nnot,a,row\n{old},41000,100\n{first},40000,-500\n{second},40100,-600\n"
            ),
        )
        .unwrap();

        let monitor = Monitor::new(GaugeConfig::default());
        monitor.open_history(&path);
        let history = monitor.history();
        assert_eq!(history.samples, 2, "old and malformed rows are dropped");
        assert_eq!(history.points[0].ms, first);
        assert_eq!(history.points[1].ms, second);
        let text = fs::read_to_string(&path).unwrap();
        assert!(text.starts_with(HISTORY_HEADER));
        assert!(!text.contains("not,a,row"));
        assert!(!text.contains(&old.to_string()));

        let reading = readings(40_200, -700);
        monitor.record(now, &reading);
        let text = fs::read_to_string(&path).unwrap();
        assert!(text
            .lines()
            .last()
            .unwrap()
            .ends_with(",40200,-700,2200,50"));
        drop(monitor);

        let reopened = Monitor::new(GaugeConfig::default());
        reopened.open_history(&path);
        let history = reopened.history();
        assert_eq!(history.samples, 3);
        assert_eq!(history.points[2].ms, now);
        assert_eq!(history.points[2].voltage_mv, 40_200);
        assert_eq!(history.points[2].current_ma, -700);
        let _ = fs::remove_file(&path);
        let _ = fs::remove_file(path.with_extension("csv.tmp"));
    }

    #[test]
    fn gauge_history_downsamples_to_the_chart_cap() {
        let monitor = Monitor::new(GaugeConfig::default());
        let reading = readings(39_000, 500);
        for index in 0..2_000u64 {
            monitor.record(1_000 + index * 2_000, &reading);
        }
        let history = monitor.history();
        assert_eq!(history.samples, 2_000);
        assert!(history.points.len() <= HISTORY_POINT_MAX);
        assert_eq!(history.points.first().unwrap().ms, 1_000);
        assert_eq!(history.points.last().unwrap().ms, 1_000 + 1_998 * 2_000);
        assert!(history
            .points
            .iter()
            .all(|point| { point.voltage_mv == 39_000 && point.current_ma == 500 }));
        assert!(history.bucket_seconds > 5.0 && history.bucket_seconds < 7.0);
    }

    #[test]
    fn latest_reading_tracks_freshness_without_waiting_for_history_spacing() {
        let monitor = Monitor::new(GaugeConfig::default());
        assert!(monitor.latest_at(1_000, 12_000).is_none());

        let mut reading = readings(40_000, -1_000);
        monitor.record(1_000, &reading);
        assert_eq!(
            monitor
                .latest_at(13_000, 12_000)
                .map(|latest| latest.voltage_mv),
            Some(40_000)
        );
        assert!(monitor.latest_at(13_001, 12_000).is_none());

        reading.voltage_mv = 39_500;
        monitor.record(1_500, &reading);
        assert_eq!(
            monitor
                .latest_at(1_500, 12_000)
                .map(|latest| latest.voltage_mv),
            Some(39_500)
        );
        assert_eq!(monitor.history().samples, 1, "history spacing is unchanged");
    }

    #[test]
    fn gauge_history_splits_charge_and_discharge_totals() {
        let charge = Monitor::new(GaugeConfig::default());
        charge.record(1_000, &readings(40_000, 1_000));
        charge.record(11_000, &readings(40_000, 1_000));
        let history = charge.history();
        assert!((history.charged_mah - 1_000.0 * 10.0 / 3_600.0).abs() < 1e-5);
        assert!((history.charged_wh - 40.0 * 10.0 / 3_600.0).abs() < 1e-5);
        assert_eq!(history.discharged_mah, 0.0);
        assert_eq!(history.discharged_wh, 0.0);
        assert!((history.measured_seconds - 10.0).abs() < 1e-6);
        assert_eq!(history.gap_count, 0);

        let discharge = Monitor::new(GaugeConfig::default());
        discharge.record(1_000, &readings(40_000, -2_000));
        discharge.record(11_000, &readings(40_000, -2_000));
        let history = discharge.history();
        assert_eq!(history.charged_mah, 0.0);
        assert_eq!(history.charged_wh, 0.0);
        assert!((history.discharged_mah - 2_000.0 * 10.0 / 3_600.0).abs() < 1e-5);
        assert!((history.discharged_wh - 40.0 * 20.0 / 3_600.0).abs() < 1e-5);
    }

    #[test]
    fn a_sign_crossing_interval_contributes_to_both_directions() {
        let (charged, discharged) = split_current_integral(1_000.0, -1_000.0, 1.0);
        assert!((charged - 250.0).abs() < 1e-9);
        assert!((discharged - 250.0).abs() < 1e-9);
    }

    #[test]
    fn gauge_history_reconciles_off_time_gaps_from_remaining_capacity() {
        let monitor = Monitor::new(GaugeConfig::default());
        let mut first = readings(40_000, -500);
        first.remaining_capacity_mah = 2_000;
        first.state_of_charge_percent = 45;
        let mut second = readings(42_000, 500);
        second.remaining_capacity_mah = 2_600;
        second.state_of_charge_percent = 59;
        let mut third = readings(41_000, -500);
        third.remaining_capacity_mah = 2_500;
        third.state_of_charge_percent = 57;

        monitor.record(1_000, &first);
        monitor.record(3_601_000, &second);
        monitor.record(7_201_000, &third);
        let history = monitor.history();
        assert_eq!(history.gap_count, 2);
        assert_eq!(history.reconciled_gaps, 2);
        assert_eq!(history.measured_seconds, 0.0);
        assert!((history.charged_mah - 600.0).abs() < 1e-6);
        assert!((history.charged_wh - 41.0 * 600.0 / 1_000.0).abs() < 1e-3);
        assert!((history.discharged_mah - 100.0).abs() < 1e-6);
        assert!((history.discharged_wh - 41.5 * 100.0 / 1_000.0).abs() < 1e-3);
    }

    #[test]
    fn gauge_history_skips_gaps_without_remaining_capacity() {
        let mut samples = VecDeque::new();
        samples.push_back(HistoryPoint {
            ms: 1_000,
            voltage_mv: 40_000,
            current_ma: -500,
            remaining_capacity_mah: None,
            state_of_charge_percent: None,
        });
        samples.push_back(HistoryPoint {
            ms: 100_000,
            voltage_mv: 40_000,
            current_ma: -500,
            remaining_capacity_mah: None,
            state_of_charge_percent: None,
        });
        let history = history_from(&samples, None, None);
        assert_eq!(history.gap_count, 1);
        assert_eq!(history.reconciled_gaps, 0);
        assert_eq!(history.charged_mah, 0.0);
        assert_eq!(history.discharged_mah, 0.0);
    }

    #[test]
    fn history_lines_keep_legacy_three_column_rows_readable() {
        let legacy = parse_history_line("1000,40000,-500").unwrap();
        assert_eq!(legacy.voltage_mv, 40_000);
        assert_eq!(legacy.remaining_capacity_mah, None);
        assert_eq!(legacy.state_of_charge_percent, None);

        let current = parse_history_line("1000,40000,-500,2200,50").unwrap();
        assert_eq!(current.remaining_capacity_mah, Some(2_200));
        assert_eq!(current.state_of_charge_percent, Some(50));
    }

    #[test]
    fn energy_delta_is_positive_for_discharge_and_negative_for_charge() {
        let discharge = energy_delta(&readings(40_000, -1_000), 1_000);
        assert!((discharge.power_w - 40.0).abs() < 1e-6);
        assert!((discharge.energy_wh - 40.0 / 3_600.0).abs() < 1e-6);
        assert!((discharge.charge_mah - 1_000.0 / 3_600.0).abs() < 1e-6);

        let charge = energy_delta(&readings(40_000, 500), 3_600_000);
        assert!((charge.power_w + 20.0).abs() < 1e-6);
        assert!((charge.energy_wh + 20.0).abs() < 1e-6);
        assert!((charge.charge_mah + 500.0).abs() < 1e-6);

        let zero = energy_delta(&readings(40_000, -1_000), 0);
        assert_eq!(zero.energy_wh, 0.0);
        assert_eq!(zero.charge_mah, 0.0);
    }
}
