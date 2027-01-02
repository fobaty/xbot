//! Read-only Raspberry Pi bus inventory and BQ34Z100-G1 link stability probe.
//!
//! The scan enumerates I2C, 1-Wire, USB and serial devices from devfs/sysfs.
//! I2C is probed actively with an SMBus quick address write on every bus, and
//! the stability test performs bounded voltage-register reads against the
//! configured gauge. Nothing here writes to a device, opens the mission link,
//! or enters the control and safety path.

use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::raw::{c_int, c_ulong, c_void};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::Serialize;

use crate::config::{GaugeConfig, LidarConfig};

const I2C_SMBUS: c_ulong = 0x0720;
const I2C_RDWR: c_ulong = 0x0707;
const I2C_M_RD: u16 = 0x0001;
const SMBUS_QUICK: u32 = 0;
const SMBUS_WRITE: u8 = 0;

const I2C_FIRST_ADDRESS: u8 = 0x03;
const I2C_LAST_ADDRESS: u8 = 0x77;

const GAUGE_STABILITY_ATTEMPTS: u32 = 20;
const GAUGE_STABILITY_GAP: Duration = Duration::from_millis(20);
const REG_VOLTAGE: u8 = 0x08;

const USB_LIDAR_VENDOR: &str = "10c4";
const USB_LIDAR_PRODUCT: &str = "ea60";

// Linux errno values. The I2C probe only runs on the Pi; these constants keep
// the module buildable and testable on a desktop host.
const ERRNO_EIO: i32 = 5;
const ERRNO_ENXIO: i32 = 6;
const ERRNO_ENODEV: i32 = 19;
const ERRNO_ETIMEDOUT: i32 = 110;
const ERRNO_EREMOTEIO: i32 = 121;

#[repr(C)]
struct I2cSmbusIoctlData {
    read_write: u8,
    command: u8,
    size: u32,
    data: *mut c_void,
}

#[repr(C, align(2))]
struct SmbusData([u8; 34]);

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

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ScanSnapshot {
    pub scanned_at_ms: u64,
    pub duration_ms: u64,
    pub i2c: I2cReport,
    pub one_wire: OneWireReport,
    pub usb: UsbReport,
    pub uart: UartReport,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct I2cReport {
    pub available: bool,
    pub error: Option<String>,
    pub buses: Vec<I2cBus>,
    pub expected: Vec<ExpectedDevice>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct I2cBus {
    pub device: String,
    pub name: Option<String>,
    pub addresses: Vec<I2cAddress>,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct I2cAddress {
    pub address: u8,
    pub name: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct OneWireReport {
    pub available: bool,
    pub error: Option<String>,
    pub masters: Vec<String>,
    pub devices: Vec<OneWireDevice>,
    pub expected: Vec<ExpectedDevice>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct OneWireDevice {
    pub id: String,
    pub family: String,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct UsbReport {
    pub available: bool,
    pub error: Option<String>,
    pub devices: Vec<UsbDevice>,
    pub expected: Vec<ExpectedDevice>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct UsbDevice {
    pub bus: String,
    pub vendor_id: String,
    pub product_id: String,
    pub name: String,
    pub manufacturer: Option<String>,
    pub serial: Option<String>,
    pub speed_mbps: Option<f32>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct UartReport {
    pub available: bool,
    pub error: Option<String>,
    pub ports: Vec<UartPort>,
    pub expected: Vec<ExpectedDevice>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct UartPort {
    pub device: String,
    pub name: String,
    pub driver: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ExpectedDevice {
    pub name: String,
    pub target: String,
    pub configured: bool,
    pub present: bool,
    pub detail: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct GaugeStability {
    pub device: String,
    pub address: u8,
    pub enabled: bool,
    pub attempts: u32,
    pub successes: u32,
    pub failures: u32,
    pub success_percent: f32,
    pub min_ms: Option<f32>,
    pub avg_ms: Option<f32>,
    pub max_ms: Option<f32>,
    pub last_voltage_mv: Option<u16>,
    pub errors: Vec<GaugeProbeError>,
    /// `stable`, `unstable`, `no-link` or `disabled`.
    pub verdict: &'static str,
    pub summary: String,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct GaugeProbeError {
    pub message: String,
    pub count: u32,
}

/// Owns the deployment facts the scanner compares against. Expected entries
/// come from `mission.toml` sections already used by the service; no separate
/// device table exists.
pub struct Monitor {
    gauge: GaugeConfig,
    link_device: String,
    lidar: LidarConfig,
    /// Serialises active probes so two browser tabs cannot scan the same bus
    /// while a link stability test is measuring it.
    probe: tokio::sync::Mutex<()>,
}

impl Monitor {
    pub fn new(gauge: GaugeConfig, link_device: String, lidar: LidarConfig) -> Self {
        Self {
            gauge,
            link_device,
            lidar,
            probe: tokio::sync::Mutex::new(()),
        }
    }

    /// Enumerates all four buses. Runs on the blocking pool because I2C probes
    /// and sysfs reads can wait on a wedged bus.
    pub async fn scan(&self) -> ScanSnapshot {
        let _guard = self.probe.lock().await;
        let gauge = self.gauge.clone();
        let link_device = self.link_device.clone();
        let lidar = self.lidar.clone();
        let result =
            tokio::task::spawn_blocking(move || scan_blocking(&gauge, &link_device, &lidar)).await;
        match result {
            Ok(snapshot) => snapshot,
            Err(error) => {
                log::error!("device scan task failed: {error}");
                failed_snapshot(format!("device scan task failed: {error}"))
            }
        }
    }

    /// Repeats voltage-register reads on the configured gauge to show whether
    /// the I2C link is present and stable. The result never changes polling or
    /// control state.
    pub async fn gauge_stability(&self) -> GaugeStability {
        let _guard = self.probe.lock().await;
        let config = self.gauge.clone();
        let result = tokio::task::spawn_blocking(move || probe_gauge_stability(&config)).await;
        match result {
            Ok(report) => report,
            Err(error) => {
                let message = format!("gauge stability task failed: {error}");
                log::error!("{message}");
                GaugeStability {
                    device: self.gauge.device.clone(),
                    address: self.gauge.address,
                    enabled: self.gauge.enabled,
                    attempts: 0,
                    successes: 0,
                    failures: 0,
                    success_percent: 0.0,
                    min_ms: None,
                    avg_ms: None,
                    max_ms: None,
                    last_voltage_mv: None,
                    errors: Vec::new(),
                    verdict: "no-link",
                    summary: message.clone(),
                    error: Some(message),
                }
            }
        }
    }
}

fn scan_blocking(gauge: &GaugeConfig, link_device: &str, lidar: &LidarConfig) -> ScanSnapshot {
    let started = Instant::now();
    let scanned_at_ms = now_millis();
    let i2c = scan_i2c(Path::new("/dev"), Path::new("/sys/class/i2c-dev"), gauge);
    let one_wire = scan_w1(Path::new("/sys/bus/w1/devices"));
    let usb = scan_usb(Path::new("/sys/bus/usb/devices"), lidar);
    let uart = scan_uart(Path::new("/sys/class/tty"), link_device, lidar);
    ScanSnapshot {
        scanned_at_ms,
        duration_ms: started.elapsed().as_millis().min(u128::from(u64::MAX)) as u64,
        i2c,
        one_wire,
        usb,
        uart,
    }
}

fn failed_snapshot(message: String) -> ScanSnapshot {
    let error = Some(message);
    ScanSnapshot {
        scanned_at_ms: now_millis(),
        duration_ms: 0,
        i2c: I2cReport {
            available: false,
            error: error.clone(),
            buses: Vec::new(),
            expected: Vec::new(),
        },
        one_wire: OneWireReport {
            available: false,
            error: error.clone(),
            masters: Vec::new(),
            devices: Vec::new(),
            expected: Vec::new(),
        },
        usb: UsbReport {
            available: false,
            error: error.clone(),
            devices: Vec::new(),
            expected: Vec::new(),
        },
        uart: UartReport {
            available: false,
            error,
            ports: Vec::new(),
            expected: Vec::new(),
        },
    }
}

fn scan_i2c(dev_dir: &Path, sys_i2c: &Path, gauge: &GaugeConfig) -> I2cReport {
    let buses = match list_i2c_devices(dev_dir) {
        Ok(buses) => buses,
        Err(error) => {
            return I2cReport {
                available: false,
                error: Some(error),
                buses: Vec::new(),
                expected: vec![expected_i2c(gauge, &[])],
            };
        }
    };
    if buses.is_empty() {
        return I2cReport {
            available: false,
            error: Some(
                "no I2C buses found (/dev/i2c-* absent; load i2c-dev or enable dtparam=i2c_arm=on)"
                    .to_owned(),
            ),
            buses: Vec::new(),
            expected: vec![expected_i2c(gauge, &[])],
        };
    }
    let mut reports = Vec::new();
    for (number, path) in buses {
        let device = path.to_string_lossy().into_owned();
        let name = fs::read_to_string(sys_i2c.join(format!("i2c-{number}")).join("name"))
            .ok()
            .map(|text| text.trim().to_owned())
            .filter(|text| !text.is_empty());
        let report = match OpenOptions::new().read(true).write(true).open(&path) {
            Ok(file) => probe_i2c_bus(&file, device, name, gauge),
            Err(error) => I2cBus {
                device,
                name,
                addresses: Vec::new(),
                error: Some(format!("cannot open {}: {error}", path.display())),
            },
        };
        reports.push(report);
    }
    let expected = vec![expected_i2c(gauge, &reports)];
    I2cReport {
        available: true,
        error: None,
        buses: reports,
        expected,
    }
}

fn list_i2c_devices(dev_dir: &Path) -> Result<Vec<(u32, PathBuf)>, String> {
    let entries = fs::read_dir(dev_dir)
        .map_err(|error| format!("cannot list {}: {error}", dev_dir.display()))?;
    let mut devices = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(suffix) = name.strip_prefix("i2c-") else {
            continue;
        };
        if let Ok(number) = suffix.parse::<u32>() {
            devices.push((number, entry.path()));
        }
    }
    devices.sort_by_key(|(number, _)| *number);
    Ok(devices)
}

fn probe_i2c_bus(file: &File, device: String, name: Option<String>, gauge: &GaugeConfig) -> I2cBus {
    let mut addresses = Vec::new();
    let mut error = None;
    for address in I2C_FIRST_ADDRESS..=I2C_LAST_ADDRESS {
        match smbus_quick_probe(file, address) {
            Ok(true) => addresses.push(I2cAddress {
                address,
                name: (device == gauge.device && address == gauge.address)
                    .then(|| "BQ34Z100-G1".to_owned()),
            }),
            Ok(false) => {}
            Err(probe_error) => {
                error = Some(format!("probe {address:#04x} failed: {probe_error}"));
                break;
            }
        }
    }
    I2cBus {
        device,
        name,
        addresses,
        error,
    }
}

fn smbus_quick_probe(file: &File, address: u8) -> io::Result<bool> {
    if address > 0x7f {
        return Ok(false);
    }
    set_i2c_slave(file, u16::from(address))?;
    let mut data = SmbusData([0; 34]);
    let mut args = I2cSmbusIoctlData {
        read_write: SMBUS_WRITE,
        command: 0,
        size: SMBUS_QUICK,
        data: data.0.as_mut_ptr().cast(),
    };
    // SAFETY: the file descriptor is open for the call and `args` points to a
    // live stack buffer that outlives the ioctl.
    let result = unsafe {
        ioctl(
            file.as_raw_fd(),
            I2C_SMBUS,
            &mut args as *mut I2cSmbusIoctlData as *mut c_void,
        )
    };
    if result >= 0 {
        return Ok(true);
    }
    let error = io::Error::last_os_error();
    match error.raw_os_error() {
        Some(ERRNO_EIO | ERRNO_ENXIO | ERRNO_ENODEV | ERRNO_ETIMEDOUT | ERRNO_EREMOTEIO) => {
            Ok(false)
        }
        _ => Err(error),
    }
}

fn set_i2c_slave(file: &File, address: u16) -> io::Result<()> {
    const I2C_SLAVE: c_ulong = 0x0703;
    // SAFETY: the ioctl takes the address by value; the descriptor is open.
    let result = unsafe { ioctl(file.as_raw_fd(), I2C_SLAVE, c_ulong::from(address)) };
    if result < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn expected_i2c(gauge: &GaugeConfig, buses: &[I2cBus]) -> ExpectedDevice {
    let bus = buses.iter().find(|bus| bus.device == gauge.device);
    let present = bus.is_some_and(|bus| {
        bus.addresses
            .iter()
            .any(|entry| entry.address == gauge.address)
    });
    let detail = if !gauge.enabled {
        Some("disabled in [gauge]".to_owned())
    } else if present {
        None
    } else if let Some(bus) = bus {
        match &bus.error {
            Some(error) => Some(error.clone()),
            None => Some(format!("no device at {:#04x}", gauge.address)),
        }
    } else {
        Some(format!("{} not found", gauge.device))
    };
    ExpectedDevice {
        name: "BQ34Z100-G1".to_owned(),
        target: format!("{} @ {:#04x}", gauge.device, gauge.address),
        configured: gauge.enabled,
        present,
        detail,
    }
}

fn scan_w1(devices_dir: &Path) -> OneWireReport {
    let entries = match fs::read_dir(devices_dir) {
        Ok(entries) => entries,
        Err(error) => {
            let message = if error.kind() == io::ErrorKind::NotFound {
                "no 1-Wire master (w1-gpio overlay not enabled)".to_owned()
            } else {
                format!("cannot read {}: {error}", devices_dir.display())
            };
            return OneWireReport {
                available: false,
                error: Some(message),
                masters: Vec::new(),
                devices: Vec::new(),
                expected: Vec::new(),
            };
        }
    };
    let mut masters = Vec::new();
    let mut devices = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with("w1_bus_master") {
            masters.push(name);
        } else if let Some((family, _)) = name.split_once('-') {
            devices.push(OneWireDevice {
                id: name.clone(),
                family: family.to_owned(),
            });
        }
    }
    masters.sort();
    devices.sort_by(|left, right| left.id.cmp(&right.id));
    if masters.is_empty() {
        return OneWireReport {
            available: false,
            error: Some("no 1-Wire master (w1-gpio overlay not enabled)".to_owned()),
            masters,
            devices,
            expected: Vec::new(),
        };
    }
    OneWireReport {
        available: true,
        error: None,
        masters,
        devices,
        expected: Vec::new(),
    }
}

fn scan_usb(devices_dir: &Path, lidar: &LidarConfig) -> UsbReport {
    let entries = match fs::read_dir(devices_dir) {
        Ok(entries) => entries,
        Err(error) => {
            return UsbReport {
                available: false,
                error: Some(format!("cannot read {}: {error}", devices_dir.display())),
                devices: Vec::new(),
                expected: vec![expected_lidar_usb(lidar, &[])],
            };
        }
    };
    let mut devices = Vec::new();
    for entry in entries.flatten() {
        let bus = entry.file_name().to_string_lossy().into_owned();
        if bus.starts_with("usb") {
            continue;
        }
        let path = entry.path();
        let Some(vendor_id) = read_trimmed(&path.join("idVendor")) else {
            continue;
        };
        let Some(product_id) = read_trimmed(&path.join("idProduct")) else {
            continue;
        };
        if vendor_id == "1d6b" {
            continue;
        }
        let product = read_trimmed(&path.join("product"));
        let manufacturer = read_trimmed(&path.join("manufacturer"));
        let serial = read_trimmed(&path.join("serial"));
        let speed_mbps = read_trimmed(&path.join("speed"))
            .and_then(|text| text.parse::<f32>().ok())
            .filter(|speed| speed.is_finite());
        devices.push(UsbDevice {
            bus,
            vendor_id: vendor_id.to_ascii_lowercase(),
            product_id: product_id.to_ascii_lowercase(),
            name: product.unwrap_or_else(|| "USB device".to_owned()),
            manufacturer,
            serial,
            speed_mbps,
        });
    }
    devices.sort_by(|left, right| left.bus.cmp(&right.bus));
    let expected = vec![expected_lidar_usb(lidar, &devices)];
    UsbReport {
        available: true,
        error: None,
        devices,
        expected,
    }
}

fn expected_lidar_usb(lidar: &LidarConfig, devices: &[UsbDevice]) -> ExpectedDevice {
    let found = devices.iter().find(|device| {
        device.vendor_id == USB_LIDAR_VENDOR && device.product_id == USB_LIDAR_PRODUCT
    });
    let present = found.is_some();
    let detail = if !lidar.enabled {
        Some("disabled in [lidar]".to_owned())
    } else if let Some(device) = found {
        Some(format!("bus {}", device.bus))
    } else {
        Some(format!("no {USB_LIDAR_VENDOR}:{USB_LIDAR_PRODUCT} adapter"))
    };
    ExpectedDevice {
        name: "LiDAR USB adapter (CP2102)".to_owned(),
        target: format!("{USB_LIDAR_VENDOR}:{USB_LIDAR_PRODUCT}"),
        configured: lidar.enabled,
        present,
        detail,
    }
}

fn scan_uart(sys_tty: &Path, link_device: &str, lidar: &LidarConfig) -> UartReport {
    let expected = vec![expected_uart_link(link_device), expected_uart_lidar(lidar)];
    let entries = match fs::read_dir(sys_tty) {
        Ok(entries) => entries,
        Err(error) => {
            return UartReport {
                available: false,
                error: Some(format!("cannot read {}: {error}", sys_tty.display())),
                ports: Vec::new(),
                expected,
            };
        }
    };
    let mut ports = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(suffix) = name.strip_prefix("tty") else {
            continue;
        };
        if name == "ttyprintk" || suffix.chars().all(|character| character.is_ascii_digit()) {
            continue;
        }
        let path = entry.path();
        if !path.join("device").exists() {
            continue;
        }
        let driver = fs::read_link(path.join("device/driver"))
            .or_else(|_| fs::read_link(path.join("driver")))
            .ok()
            .and_then(|target| {
                target
                    .file_name()
                    .map(|name| name.to_string_lossy().into_owned())
            });
        ports.push(UartPort {
            device: format!("/dev/{name}"),
            name,
            driver,
        });
    }
    ports.sort_by(|left, right| left.name.cmp(&right.name));
    UartReport {
        available: true,
        error: None,
        ports,
        expected,
    }
}

fn expected_uart_link(link_device: &str) -> ExpectedDevice {
    let present = Path::new(link_device).exists();
    ExpectedDevice {
        name: "Pico mission link".to_owned(),
        target: link_device.to_owned(),
        configured: true,
        present,
        detail: if present {
            device_link_detail(link_device)
        } else {
            Some("device missing".to_owned())
        },
    }
}

fn expected_uart_lidar(lidar: &LidarConfig) -> ExpectedDevice {
    let present = Path::new(&lidar.device).exists();
    let detail = if !lidar.enabled {
        Some("disabled in [lidar]".to_owned())
    } else if present {
        device_link_detail(&lidar.device)
    } else {
        Some("device missing".to_owned())
    };
    ExpectedDevice {
        name: "LiDAR serial port".to_owned(),
        target: lidar.device.clone(),
        configured: lidar.enabled,
        present,
        detail,
    }
}

fn device_link_detail(device: &str) -> Option<String> {
    let path = Path::new(device);
    if let Ok(target) = fs::read_link(path) {
        return Some(format!("-> {}", target.display()));
    }
    let target = fs::canonicalize(path).ok()?;
    (target != path).then(|| format!("-> {}", target.display()))
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path)
        .ok()
        .map(|text| text.trim().to_owned())
        .filter(|text| !text.is_empty())
}

fn probe_gauge_stability(config: &GaugeConfig) -> GaugeStability {
    if !config.enabled {
        return GaugeStability {
            device: config.device.clone(),
            address: config.address,
            enabled: false,
            attempts: 0,
            successes: 0,
            failures: 0,
            success_percent: 0.0,
            min_ms: None,
            avg_ms: None,
            max_ms: None,
            last_voltage_mv: None,
            errors: Vec::new(),
            verdict: "disabled",
            summary: "battery gauge disabled in [gauge]".to_owned(),
            error: None,
        };
    }
    let device = config.device.clone();
    let address = config.address;
    let file = match OpenOptions::new().read(true).write(true).open(&device) {
        Ok(file) => file,
        Err(error) => {
            let message = format!("cannot open {device}: {error}");
            return GaugeStability {
                device,
                address,
                enabled: true,
                attempts: 0,
                successes: 0,
                failures: 0,
                success_percent: 0.0,
                min_ms: None,
                avg_ms: None,
                max_ms: None,
                last_voltage_mv: None,
                errors: Vec::new(),
                verdict: "no-link",
                summary: message.clone(),
                error: Some(message),
            };
        }
    };
    let mut latencies = Vec::new();
    let mut errors: BTreeMap<String, u32> = BTreeMap::new();
    let mut last_voltage_mv = None;
    for attempt in 0..GAUGE_STABILITY_ATTEMPTS {
        let started = Instant::now();
        let result = read_gauge_u16(&file, address, REG_VOLTAGE);
        let elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        match result {
            Ok(voltage_mv) => {
                last_voltage_mv = Some(voltage_mv);
                latencies.push(elapsed_ms);
            }
            Err(error) => {
                *errors.entry(error.to_string()).or_insert(0) += 1;
            }
        }
        if attempt + 1 < GAUGE_STABILITY_ATTEMPTS {
            thread::sleep(GAUGE_STABILITY_GAP);
        }
    }
    stability_report(
        device,
        address,
        GAUGE_STABILITY_ATTEMPTS,
        &latencies,
        &errors,
        last_voltage_mv,
    )
}

fn read_gauge_u16(file: &File, address: u8, register: u8) -> io::Result<u16> {
    let mut command = [register];
    let mut output = [0u8; 2];
    let mut messages = [
        I2cMsg {
            addr: u16::from(address),
            flags: 0,
            len: 1,
            buf: command.as_mut_ptr(),
        },
        I2cMsg {
            addr: u16::from(address),
            flags: I2C_M_RD,
            len: 2,
            buf: output.as_mut_ptr(),
        },
    ];
    let mut data = I2cRdwrIoctlData {
        msgs: messages.as_mut_ptr(),
        nmsgs: messages.len() as u32,
    };
    // SAFETY: the descriptor is open for the call and both messages point to
    // stack buffers that outlive the ioctl.
    let result = unsafe {
        ioctl(
            file.as_raw_fd(),
            I2C_RDWR,
            &mut data as *mut I2cRdwrIoctlData as *mut c_void,
        )
    };
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(u16::from_le_bytes(output))
}

fn stability_report(
    device: String,
    address: u8,
    attempts: u32,
    latencies: &[f64],
    errors: &BTreeMap<String, u32>,
    last_voltage_mv: Option<u16>,
) -> GaugeStability {
    let successes = u32::try_from(latencies.len())
        .unwrap_or(u32::MAX)
        .min(attempts);
    let failures = attempts.saturating_sub(successes);
    let success_percent = if attempts == 0 {
        0.0
    } else {
        successes as f32 * 100.0 / attempts as f32
    };
    let (min_ms, avg_ms, max_ms) = if latencies.is_empty() {
        (None, None, None)
    } else {
        let min = latencies.iter().copied().fold(f64::INFINITY, f64::min);
        let max = latencies.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let average = latencies.iter().sum::<f64>() / latencies.len() as f64;
        (Some(min as f32), Some(average as f32), Some(max as f32))
    };
    let mut error_counts: Vec<GaugeProbeError> = errors
        .iter()
        .map(|(message, count)| GaugeProbeError {
            message: message.clone(),
            count: *count,
        })
        .collect();
    error_counts.sort_by(|left, right| {
        right
            .count
            .cmp(&left.count)
            .then_with(|| left.message.cmp(&right.message))
    });
    let verdict = if attempts > 0 && successes == attempts {
        "stable"
    } else if successes > 0 {
        "unstable"
    } else {
        "no-link"
    };
    let first_error = error_counts
        .first()
        .map(|entry| format!("{}x {}", entry.count, entry.message));
    let summary = match verdict {
        "stable" => format!(
            "{successes}/{attempts} reads OK (avg {:.2} ms, max {:.2} ms) · connection stable",
            avg_ms.unwrap_or_default(),
            max_ms.unwrap_or_default()
        ),
        "unstable" => format!(
            "{successes}/{attempts} reads OK · intermittent ({failures} failed: {})",
            first_error.as_deref().unwrap_or("unknown error")
        ),
        _ => format!(
            "no response from {device} at {address:#04x} ({})",
            first_error.as_deref().unwrap_or("no successful read")
        ),
    };
    GaugeStability {
        device,
        address,
        enabled: true,
        attempts,
        successes,
        failures,
        success_percent,
        min_ms,
        avg_ms,
        max_ms,
        last_voltage_mv,
        errors: error_counts,
        verdict,
        summary,
        error: None,
    }
}

fn now_millis() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        // Unit tests run with the crate as the working directory; keep the
        // scratch files under the workspace target so nothing lands in /tmp.
        let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        path.push("../../target/tmp/devices");
        path.push(name);
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("scratch directory");
        path
    }

    fn write(path: &Path, text: &str) {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).expect("parent directory");
        }
        fs::write(path, text).expect("write fixture");
    }

    #[test]
    fn usb_scan_reads_sysfs_and_skips_root_hubs() {
        let root = temp_dir("usb");
        let devices = root.join("devices");
        fs::create_dir_all(devices.join("usb1")).unwrap();
        write(&devices.join("usb1/idVendor"), "1d6b\n");
        write(&devices.join("usb1/idProduct"), "0002\n");
        write(&devices.join("1-1/idVendor"), "10C4\n");
        write(&devices.join("1-1/idProduct"), "EA60\n");
        write(&devices.join("1-1/product"), "CP2102 USB to UART bridge\n");
        write(&devices.join("1-1/manufacturer"), "Silicon Labs\n");
        write(&devices.join("1-1/serial"), "0001\n");
        write(&devices.join("1-1/speed"), "12\n");
        let lidar = LidarConfig::default();
        let report = scan_usb(&devices, &lidar);
        assert!(report.available);
        assert!(report.error.is_none());
        assert_eq!(report.devices.len(), 1);
        let device = &report.devices[0];
        assert_eq!(device.bus, "1-1");
        assert_eq!(device.vendor_id, "10c4");
        assert_eq!(device.product_id, "ea60");
        assert_eq!(device.name, "CP2102 USB to UART bridge");
        assert_eq!(device.serial.as_deref(), Some("0001"));
        assert_eq!(device.speed_mbps, Some(12.0));
        assert_eq!(report.expected.len(), 1);
        assert!(report.expected[0].present);
        assert!(report.expected[0].configured);
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn usb_report_marks_a_disabled_lidar_as_configured_false() {
        let root = temp_dir("usb-disabled");
        let devices = root.join("devices");
        fs::create_dir_all(&devices).unwrap();
        let lidar = LidarConfig {
            enabled: false,
            device: "/dev/xbot-lidar".to_owned(),
        };
        let report = scan_usb(&devices, &lidar);
        assert!(report.available);
        assert_eq!(report.expected.len(), 1);
        assert!(!report.expected[0].configured);
        assert!(!report.expected[0].present);
        assert_eq!(
            report.expected[0].detail.as_deref(),
            Some("disabled in [lidar]")
        );
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn one_wire_reports_missing_master_and_slaves() {
        let root = temp_dir("w1");
        let empty = root.join("empty");
        fs::create_dir_all(&empty).unwrap();
        let missing = scan_w1(&empty);
        assert!(!missing.available);
        assert!(missing
            .error
            .as_deref()
            .is_some_and(|error| error.contains("1-Wire master")));

        let bus = root.join("bus");
        fs::create_dir_all(bus.join("w1_bus_master1")).unwrap();
        fs::create_dir_all(bus.join("28-00000abc")).unwrap();
        let report = scan_w1(&bus);
        assert!(report.available);
        assert!(report.error.is_none());
        assert_eq!(report.masters, vec!["w1_bus_master1"]);
        assert_eq!(report.devices.len(), 1);
        assert_eq!(report.devices[0].id, "28-00000abc");
        assert_eq!(report.devices[0].family, "28");
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn uart_scan_finds_serial_ports_and_expected_endpoints() {
        let root = temp_dir("uart");
        let tty = root.join("tty");
        let device = tty.join("ttyAMA0/device");
        fs::create_dir_all(device.join("driver")).unwrap();
        write(&device.join("driver/name"), "uart-pl011\n");
        fs::create_dir_all(tty.join("tty0")).unwrap();
        fs::create_dir_all(tty.join("ttyprintk")).unwrap();
        let lidar = LidarConfig {
            enabled: false,
            device: "/dev/xbot-missing".to_owned(),
        };
        let report = scan_uart(&tty, "/dev/null", &lidar);
        assert!(report.available);
        assert_eq!(report.ports.len(), 1);
        assert_eq!(report.ports[0].name, "ttyAMA0");
        assert_eq!(report.ports[0].device, "/dev/ttyAMA0");
        assert_eq!(report.expected.len(), 2);
        assert!(report.expected[0].present);
        assert!(!report.expected[1].configured);
        assert!(!report.expected[1].present);
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn missing_sysfs_trees_report_bus_errors() {
        let root = temp_dir("missing-sysfs");
        let lidar = LidarConfig::default();
        let usb = scan_usb(&root.join("usb"), &lidar);
        assert!(!usb.available);
        assert!(usb.error.is_some());
        assert_eq!(usb.expected.len(), 1);
        assert!(!usb.expected[0].present);

        let uart = scan_uart(&root.join("tty"), "/dev/null", &lidar);
        assert!(!uart.available);
        assert!(uart.error.is_some());
        assert_eq!(uart.expected.len(), 2);
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn lidar_uart_expectation_tracks_presence_and_configuration() {
        let missing = expected_uart_lidar(&LidarConfig {
            enabled: true,
            device: "/dev/xbot-missing".to_owned(),
        });
        assert!(missing.configured);
        assert!(!missing.present);
        assert_eq!(missing.detail.as_deref(), Some("device missing"));

        let present = expected_uart_lidar(&LidarConfig {
            enabled: true,
            device: "/dev/null".to_owned(),
        });
        assert!(present.configured);
        assert!(present.present);

        let disabled = expected_uart_lidar(&LidarConfig {
            enabled: false,
            device: "/dev/null".to_owned(),
        });
        assert!(!disabled.configured);
        assert!(disabled.present);
        assert_eq!(disabled.detail.as_deref(), Some("disabled in [lidar]"));
    }

    #[test]
    fn i2c_expected_device_reports_presence_and_missing_reason() {
        let enabled = GaugeConfig::default();
        let bus = I2cBus {
            device: "/dev/i2c-1".to_owned(),
            name: Some("bcm2835".to_owned()),
            addresses: vec![I2cAddress {
                address: 0x55,
                name: Some("BQ34Z100-G1".to_owned()),
            }],
            error: None,
        };
        let present = expected_i2c(&enabled, std::slice::from_ref(&bus));
        assert!(present.present);
        assert!(present.configured);
        assert!(present.detail.is_none());
        assert_eq!(present.target, "/dev/i2c-1 @ 0x55");

        let empty = I2cBus {
            addresses: Vec::new(),
            ..bus.clone()
        };
        let missing = expected_i2c(&enabled, &[empty]);
        assert!(!missing.present);
        assert_eq!(missing.detail.as_deref(), Some("no device at 0x55"));

        let disabled = GaugeConfig {
            enabled: false,
            ..enabled
        };
        let disabled_report = expected_i2c(&disabled, std::slice::from_ref(&bus));
        assert!(disabled_report.present);
        assert!(!disabled_report.configured);
        assert_eq!(
            disabled_report.detail.as_deref(),
            Some("disabled in [gauge]")
        );
    }

    #[test]
    fn i2c_scan_reports_missing_bus_nodes() {
        let root = temp_dir("i2c-empty");
        let report = scan_i2c(&root, &root.join("sys"), &GaugeConfig::default());
        assert!(!report.available);
        assert!(report
            .error
            .as_deref()
            .is_some_and(|error| error.contains("no I2C buses")));
        assert_eq!(report.expected.len(), 1);
        assert!(!report.expected[0].present);
        assert_eq!(
            report.expected[0].detail.as_deref(),
            Some("/dev/i2c-1 not found")
        );
        fs::remove_dir_all(root).ok();
    }

    #[test]
    fn stability_summary_distinguishes_stable_unstable_and_no_link() {
        let stable_latencies = [0.4, 0.6, 0.5];
        let stable = stability_report(
            "/dev/i2c-1".to_owned(),
            0x55,
            3,
            &stable_latencies,
            &BTreeMap::new(),
            Some(41_870),
        );
        assert_eq!(stable.verdict, "stable");
        assert_eq!(stable.successes, 3);
        assert_eq!(stable.failures, 0);
        assert!((stable.success_percent - 100.0).abs() < f32::EPSILON);
        assert_eq!(stable.min_ms, Some(0.4));
        assert_eq!(stable.max_ms, Some(0.6));
        assert_eq!(stable.last_voltage_mv, Some(41_870));
        assert!(stable.summary.contains("3/3 reads OK"));

        let mut errors = BTreeMap::new();
        errors.insert("Remote I/O error (os error 121)".to_owned(), 1);
        let unstable = stability_report(
            "/dev/i2c-1".to_owned(),
            0x55,
            3,
            &[0.4, 0.5],
            &errors,
            Some(41_870),
        );
        assert_eq!(unstable.verdict, "unstable");
        assert_eq!(unstable.successes, 2);
        assert_eq!(unstable.failures, 1);
        assert!(unstable.summary.contains("intermittent"));
        assert_eq!(unstable.errors[0].count, 1);

        let no_link = stability_report("/dev/i2c-1".to_owned(), 0x55, 3, &[], &errors, None);
        assert_eq!(no_link.verdict, "no-link");
        assert_eq!(no_link.successes, 0);
        assert_eq!(no_link.failures, 3);
        assert!(no_link
            .summary
            .contains("no response from /dev/i2c-1 at 0x55"));
        assert!(no_link.min_ms.is_none());
    }

    #[test]
    fn disabled_gauge_stability_does_not_touch_the_bus() {
        let config = GaugeConfig {
            enabled: false,
            device: "/dev/does-not-exist".to_owned(),
            ..Default::default()
        };
        let report = probe_gauge_stability(&config);
        assert_eq!(report.verdict, "disabled");
        assert!(!report.enabled);
        assert_eq!(report.attempts, 0);
        assert!(report.error.is_none());
        assert_eq!(report.summary, "battery gauge disabled in [gauge]");
    }

    #[test]
    fn missing_device_is_reported_as_no_link() {
        let config = GaugeConfig {
            enabled: true,
            device: "/dev/does-not-exist-i2c".to_owned(),
            ..Default::default()
        };
        let report = probe_gauge_stability(&config);
        assert_eq!(report.verdict, "no-link");
        assert_eq!(report.attempts, 0);
        assert!(report
            .error
            .as_deref()
            .is_some_and(|error| error.contains("cannot open")));
    }
}
