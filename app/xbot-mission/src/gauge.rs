//! Read-only BQ34Z100-G1 pack gauge on the Raspberry Pi I2C bus.
//!
//! The gauge is a monitor only. The Settings page reads it on demand; nothing
//! in the control or safety path consumes these values, and the BMS plus the
//! Pico voltage thresholds remain authoritative.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::raw::{c_int, c_ulong, c_void};

use serde::Serialize;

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
}
