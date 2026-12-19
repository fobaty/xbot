//! Read-only BQ34Z100-G1 pack gauge on the Raspberry Pi I2C bus.
//!
//! The gauge is a monitor only. The header readout and Settings page poll it;
//! nothing in the control or safety path consumes these values, and the BMS
//! plus the Pico voltage thresholds remain authoritative.

use std::collections::VecDeque;
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::raw::{c_int, c_ulong, c_void};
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
const HISTORY_WINDOW_MS: u64 = 12 * 60 * 60 * 1_000;
const HISTORY_POINT_MAX: usize = 900;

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
}

/// Downsampled voltage/current timeline for the Settings chart. `samples` is
/// the number of stored readings before bucketing, so the page can say how
/// many points the chart represents.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct History {
    pub samples: usize,
    pub bucket_seconds: f32,
    pub points: Vec<HistoryPoint>,
}

/// Owns the gauge's background history. Reads remain on-demand; the sampler
/// only records what a live I2C read returned, so a missing gauge leaves gaps
/// rather than inventing values.
pub struct Monitor {
    config: GaugeConfig,
    samples: Mutex<VecDeque<HistoryPoint>>,
    /// Newest successful reading and the epoch millisecond it was taken. The
    /// journal sampler reuses it instead of adding I2C traffic on its own.
    latest: Mutex<Option<(u64, Readings)>>,
}

impl Monitor {
    pub fn new(config: GaugeConfig) -> Arc<Self> {
        Arc::new(Self {
            config,
            samples: Mutex::new(VecDeque::new()),
            latest: Mutex::new(None),
        })
    }

    pub fn enabled(&self) -> bool {
        self.config.enabled
    }

    /// Reads the gauge once and records a history point when the read worked.
    pub async fn snapshot(&self) -> Snapshot {
        let snapshot = snapshot(&self.config).await;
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
        let cutoff = ms.saturating_sub(HISTORY_WINDOW_MS);
        while samples.front().is_some_and(|sample| sample.ms < cutoff) {
            samples.pop_front();
        }
        samples.push_back(HistoryPoint {
            ms,
            voltage_mv: readings.voltage_mv,
            current_ma: readings.current_ma,
        });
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
        return History {
            samples: 0,
            bucket_seconds: 0.0,
            points: Vec::new(),
        };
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
    }
}

fn now_millis() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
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
            readings: Some(readings),
        },
        Ok(Err(error)) => Snapshot {
            available: false,
            error: Some(error),
            device,
            address,
            readings: None,
        },
        Err(error) => Snapshot {
            available: false,
            error: Some(format!("battery gauge read task failed: {error}")),
            device,
            address,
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
        assert!(snapshot.readings.is_none());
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
        let fresh = old + HISTORY_WINDOW_MS + 1;
        monitor.record(fresh, &reading);
        let history = monitor.history();
        assert_eq!(history.samples, 1, "points older than 12 h are dropped");
        assert_eq!(history.points[0].ms, fresh);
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
