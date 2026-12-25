//! Raspberry Pi host telemetry and power control for the Settings page.
//!
//! Values come from procfs/sysfs and a single `df` probe. Nothing here enters
//! the control or safety path: the page displays host health, and poweroff is
//! gated by `MissionState` before this module asks systemd to stop the Pi.

use std::collections::HashMap;
use std::fs;
use std::process::Stdio;
use std::sync::Mutex;
use std::time::Duration;

use serde::Serialize;
use tokio::process::Command;
use tokio::time::timeout;

const PROC_STAT: &str = "/proc/stat";
const PROC_MEMINFO: &str = "/proc/meminfo";
const PROC_UPTIME: &str = "/proc/uptime";
const PROC_LOADAVG: &str = "/proc/loadavg";
const PROC_HOSTNAME: &str = "/proc/sys/kernel/hostname";
const PROC_OSRELEASE: &str = "/proc/sys/kernel/osrelease";
const PROC_MODEL: &str = "/proc/device-tree/model";
const PROC_MODEL_FALLBACK: &str = "/sys/firmware/devicetree/base/model";
const THERMAL_ZONE: &str = "/sys/class/thermal/thermal_zone0/temp";
const OS_RELEASE: &str = "/etc/os-release";
const ROOT_PATH: &str = "/";
const COMMAND_TIMEOUT: Duration = Duration::from_secs(5);
const KIB: u64 = 1024;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct CpuTimes {
    total: u64,
    idle: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct MemoryInfo {
    total_kb: u64,
    available_kb: u64,
    used_kb: u64,
    swap_total_kb: u64,
    swap_used_kb: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DiskInfo {
    total_bytes: u64,
    used_bytes: u64,
    available_bytes: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Snapshot {
    /// Both `/proc/stat` and `/proc/meminfo` were readable.
    pub available: bool,
    pub error: Option<String>,
    pub hostname: Option<String>,
    pub model: Option<String>,
    pub os: Option<String>,
    pub kernel: Option<String>,
    pub uptime_s: Option<u64>,
    pub cores: Option<u32>,
    pub cpu_usage_percent: Option<f32>,
    pub load_average: Option<[f32; 3]>,
    pub temperature_c: Option<f32>,
    pub memory_total_kb: Option<u64>,
    pub memory_used_kb: Option<u64>,
    pub memory_available_kb: Option<u64>,
    pub swap_total_kb: Option<u64>,
    pub swap_used_kb: Option<u64>,
    pub disk_total_bytes: Option<u64>,
    pub disk_used_bytes: Option<u64>,
    pub disk_available_bytes: Option<u64>,
}

/// Holds the previous `/proc/stat` counters so CPU usage is a delta between
/// requests instead of a bogus lifetime average.
pub struct Monitor {
    cpu: Mutex<Option<CpuTimes>>,
}

impl Monitor {
    pub fn new() -> Self {
        let cpu = fs::read_to_string(PROC_STAT)
            .ok()
            .and_then(|text| parse_cpu_times(&text));
        Self {
            cpu: Mutex::new(cpu),
        }
    }

    pub async fn snapshot(&self) -> Snapshot {
        let (stat, stat_error) = read_required(PROC_STAT).await;
        let (meminfo, mem_error) = read_required(PROC_MEMINFO).await;
        let cpu_usage_percent = stat
            .as_deref()
            .and_then(parse_cpu_times)
            .and_then(|next| self.sample_cpu(next));
        let memory = meminfo.as_deref().and_then(parse_meminfo);
        let hostname = read_optional(PROC_HOSTNAME).await;
        let model = match read_optional(PROC_MODEL).await {
            Some(model) => Some(model),
            None => read_optional(PROC_MODEL_FALLBACK).await,
        };
        let os = read_optional(OS_RELEASE)
            .await
            .and_then(|text| parse_os_release(&text));
        let kernel = read_optional(PROC_OSRELEASE).await;
        let uptime_s = read_optional(PROC_UPTIME)
            .await
            .and_then(|text| parse_uptime(&text));
        let load_average = read_optional(PROC_LOADAVG)
            .await
            .and_then(|text| parse_load_average(&text));
        let temperature_c = read_optional(THERMAL_ZONE)
            .await
            .and_then(|text| parse_temperature(&text));
        let disk = disk_usage().await;
        let cores = std::thread::available_parallelism()
            .ok()
            .and_then(|count| u32::try_from(count.get()).ok());

        let available = stat.is_some() && meminfo.is_some();
        let error = if available {
            None
        } else {
            let details: Vec<String> = [stat_error, mem_error].into_iter().flatten().collect();
            Some(format!(
                "Raspberry Pi telemetry unavailable: {}",
                details.join("; ")
            ))
        };

        Snapshot {
            available,
            error,
            hostname,
            model,
            os,
            kernel,
            uptime_s,
            cores,
            cpu_usage_percent,
            load_average,
            temperature_c,
            memory_total_kb: memory.map(|info| info.total_kb),
            memory_used_kb: memory.map(|info| info.used_kb),
            memory_available_kb: memory.map(|info| info.available_kb),
            swap_total_kb: memory.map(|info| info.swap_total_kb),
            swap_used_kb: memory.map(|info| info.swap_used_kb),
            disk_total_bytes: disk.map(|info| info.total_bytes),
            disk_used_bytes: disk.map(|info| info.used_bytes),
            disk_available_bytes: disk.map(|info| info.available_bytes),
        }
    }

    fn sample_cpu(&self, next: CpuTimes) -> Option<f32> {
        let mut previous = self
            .cpu
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let usage = previous.and_then(|previous| cpu_usage(previous, next));
        *previous = Some(next);
        usage
    }
}

impl Default for Monitor {
    fn default() -> Self {
        Self::new()
    }
}

/// Asks systemd to power off the Pi. The safety gate runs before this call.
pub async fn poweroff() -> Result<(), String> {
    let output = timeout(
        COMMAND_TIMEOUT,
        Command::new("systemctl")
            .args(["--no-block", "poweroff"])
            .stdin(Stdio::null())
            .output(),
    )
    .await
    .map_err(|_| "systemctl poweroff timed out".to_owned())?
    .map_err(|error| format!("cannot run systemctl: {error}"))?;
    if output.status.success() {
        return Ok(());
    }
    let stderr = String::from_utf8_lossy(&output.stderr);
    let message = stderr.trim();
    if message.is_empty() {
        Err(format!("systemctl poweroff exited with {}", output.status))
    } else {
        let short: String = message.chars().take(300).collect();
        Err(format!("systemctl poweroff failed: {short}"))
    }
}

async fn read_required(path: &str) -> (Option<String>, Option<String>) {
    match tokio::fs::read_to_string(path).await {
        Ok(text) => (Some(text), None),
        Err(error) => (None, Some(format!("{path}: {error}"))),
    }
}

async fn read_optional(path: &str) -> Option<String> {
    tokio::fs::read_to_string(path)
        .await
        .ok()
        .map(|text| clean_text(&text))
        .filter(|text| !text.is_empty())
}

async fn disk_usage() -> Option<DiskInfo> {
    let output = timeout(
        COMMAND_TIMEOUT,
        Command::new("df")
            .args(["-Pk", ROOT_PATH])
            .stdin(Stdio::null())
            .output(),
    )
    .await
    .ok()?
    .ok()?;
    if !output.status.success() {
        return None;
    }
    parse_df(&String::from_utf8_lossy(&output.stdout))
}

fn clean_text(text: &str) -> String {
    text.trim_matches(|character: char| character == '\0' || character.is_whitespace())
        .to_owned()
}

fn parse_cpu_times(text: &str) -> Option<CpuTimes> {
    let line = text
        .lines()
        .find(|line| line.split_whitespace().next() == Some("cpu"))?;
    let values: Vec<u64> = line
        .split_whitespace()
        .skip(1)
        .take(8)
        .map(str::parse)
        .collect::<Result<_, _>>()
        .ok()?;
    if values.len() < 4 {
        return None;
    }
    // iowait counts as idle; guest/guest_nice repeat user/nice in procfs and
    // are deliberately excluded by `take(8)`.
    let idle = values[3].saturating_add(values.get(4).copied().unwrap_or(0));
    let total = values.iter().copied().fold(0u64, u64::saturating_add);
    (total > 0).then_some(CpuTimes { total, idle })
}

fn cpu_usage(previous: CpuTimes, next: CpuTimes) -> Option<f32> {
    let total = next.total.checked_sub(previous.total)?;
    if total == 0 {
        return None;
    }
    let idle = next.idle.saturating_sub(previous.idle).min(total);
    let busy = total - idle;
    Some((busy as f64 * 100.0 / total as f64).clamp(0.0, 100.0) as f32)
}

fn parse_meminfo(text: &str) -> Option<MemoryInfo> {
    let mut fields = HashMap::new();
    for line in text.lines() {
        let Some((key, rest)) = line.split_once(':') else {
            continue;
        };
        let Some(value) = rest
            .split_whitespace()
            .next()
            .and_then(|value| value.parse::<u64>().ok())
        else {
            continue;
        };
        fields.insert(key.trim(), value);
    }
    let total_kb = *fields.get("MemTotal")?;
    let available_kb = fields
        .get("MemAvailable")
        .copied()
        .unwrap_or_else(|| {
            let free = fields.get("MemFree").copied().unwrap_or(0);
            let buffers = fields.get("Buffers").copied().unwrap_or(0);
            let cached = fields.get("Cached").copied().unwrap_or(0);
            free.saturating_add(buffers).saturating_add(cached)
        })
        .min(total_kb);
    let swap_total_kb = fields.get("SwapTotal").copied().unwrap_or(0);
    let swap_free_kb = fields
        .get("SwapFree")
        .copied()
        .unwrap_or(0)
        .min(swap_total_kb);
    Some(MemoryInfo {
        total_kb,
        available_kb,
        used_kb: total_kb.saturating_sub(available_kb),
        swap_total_kb,
        swap_used_kb: swap_total_kb.saturating_sub(swap_free_kb),
    })
}

fn parse_uptime(text: &str) -> Option<u64> {
    let seconds: f64 = text.split_whitespace().next()?.parse().ok()?;
    (seconds.is_finite() && seconds >= 0.0).then_some(seconds.floor() as u64)
}

fn parse_load_average(text: &str) -> Option<[f32; 3]> {
    let values: Vec<f32> = text
        .split_whitespace()
        .take(3)
        .map(|field| field.parse().ok())
        .collect::<Option<_>>()?;
    let [first, second, third] = values.as_slice() else {
        return None;
    };
    if !values
        .iter()
        .all(|value| value.is_finite() && *value >= 0.0)
    {
        return None;
    }
    Some([*first, *second, *third])
}

fn parse_temperature(text: &str) -> Option<f32> {
    let millidegrees: f64 = text.trim().parse().ok()?;
    let celsius = millidegrees / 1000.0;
    celsius.is_finite().then_some(celsius as f32)
}

fn parse_os_release(text: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let (key, value) = line.split_once('=')?;
        if key.trim() != "PRETTY_NAME" {
            return None;
        }
        let value = value
            .trim()
            .trim_matches(|character| character == '"' || character == '\'');
        (!value.is_empty()).then(|| value.to_owned())
    })
}

fn parse_df(text: &str) -> Option<DiskInfo> {
    text.lines().skip(1).find_map(|line| {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() < 4 {
            return None;
        }
        let blocks: u64 = fields[1].parse().ok()?;
        let used: u64 = fields[2].parse().ok()?;
        let available: u64 = fields[3].parse().ok()?;
        Some(DiskInfo {
            total_bytes: blocks.saturating_mul(KIB),
            used_bytes: used.saturating_mul(KIB),
            available_bytes: available.saturating_mul(KIB),
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proc_stat_parses_the_aggregate_cpu_line() {
        let text = "\
cpu  100 20 30 400 50 10 5 15 0 0
cpu0 10 2 3 40 5 1 0 1 0 0
";
        let times = parse_cpu_times(text).expect("aggregate cpu line");
        assert_eq!(times.total, 630);
        assert_eq!(times.idle, 450);
        assert_eq!(parse_cpu_times("cpu0 1 2 3 4\n"), None);
        assert_eq!(parse_cpu_times("cpu 1 2 3\n"), None);
    }

    #[test]
    fn cpu_usage_uses_the_delta_and_clamps_idle_drift() {
        let previous = CpuTimes {
            total: 630,
            idle: 450,
        };
        let next = CpuTimes {
            total: 730,
            idle: 540,
        };
        assert!((cpu_usage(previous, next).unwrap() - 10.0).abs() < 1e-4);
        assert_eq!(
            cpu_usage(
                previous,
                CpuTimes {
                    total: 630,
                    idle: 450
                }
            ),
            None
        );
        let idle = cpu_usage(
            previous,
            CpuTimes {
                total: 700,
                idle: 999,
            },
        )
        .unwrap();
        assert_eq!(idle, 0.0);
    }

    #[test]
    fn monitor_keeps_the_previous_sample_between_requests() {
        let monitor = Monitor {
            cpu: Mutex::new(Some(CpuTimes {
                total: 100,
                idle: 50,
            })),
        };
        let usage = monitor
            .sample_cpu(CpuTimes {
                total: 200,
                idle: 120,
            })
            .unwrap();
        assert!((usage - 30.0).abs() < 1e-4);
        assert_eq!(
            monitor.sample_cpu(CpuTimes {
                total: 200,
                idle: 120
            }),
            None
        );
    }

    #[test]
    fn meminfo_reports_used_memory_and_swap() {
        let text = "\
MemTotal:        4000000 kB
MemFree:          500000 kB
MemAvailable:    3000000 kB
SwapTotal:       1000000 kB
SwapFree:         750000 kB
";
        let memory = parse_meminfo(text).expect("meminfo");
        assert_eq!(memory.total_kb, 4_000_000);
        assert_eq!(memory.available_kb, 3_000_000);
        assert_eq!(memory.used_kb, 1_000_000);
        assert_eq!(memory.swap_total_kb, 1_000_000);
        assert_eq!(memory.swap_used_kb, 250_000);

        let fallback = "\
MemTotal: 1000 kB
MemFree: 100 kB
Buffers: 50 kB
Cached: 200 kB
";
        let memory = parse_meminfo(fallback).expect("fallback meminfo");
        assert_eq!(memory.available_kb, 350);
        assert_eq!(memory.used_kb, 650);
        assert_eq!(memory.swap_total_kb, 0);
        assert_eq!(memory.swap_used_kb, 0);
        assert_eq!(parse_meminfo("MemFree: 10 kB\n"), None);
    }

    #[test]
    fn uptime_load_and_temperature_parse_sysfs_formats() {
        assert_eq!(parse_uptime("12345.67 234.50\n"), Some(12_345));
        assert_eq!(parse_uptime("-1.0 0.0\n"), None);
        let load = parse_load_average("0.12 0.34 0.56 1/123 456\n").unwrap();
        assert!((load[0] - 0.12).abs() < 1e-6);
        assert!((load[1] - 0.34).abs() < 1e-6);
        assert!((load[2] - 0.56).abs() < 1e-6);
        assert_eq!(parse_load_average("0.12 0.34\n"), None);
        let temperature = parse_temperature("47226\n").unwrap();
        assert!((temperature - 47.226).abs() < 1e-3);
        assert_eq!(parse_temperature("nan\n"), None);
    }

    #[test]
    fn os_release_prefers_pretty_name_and_trims_quotes() {
        let text = "\
NAME=\"Raspbian GNU/Linux\"
PRETTY_NAME=\"Raspbian GNU/Linux 12 (bookworm)\"
VERSION_ID=\"12\"
";
        assert_eq!(
            parse_os_release(text).as_deref(),
            Some("Raspbian GNU/Linux 12 (bookworm)")
        );
        assert_eq!(parse_os_release("NAME=Debian\n"), None);
    }

    #[test]
    fn device_tree_model_drops_the_trailing_nul() {
        assert_eq!(
            clean_text("Raspberry Pi Zero 2 W Rev 1.0\0\n"),
            "Raspberry Pi Zero 2 W Rev 1.0"
        );
        assert_eq!(clean_text("  host\n"), "host");
    }

    #[test]
    fn df_parses_posix_1024_block_rows() {
        let text = "\
Filesystem     1024-blocks     Used Available Capacity Mounted on
/dev/mmcblk0p2    30453504 12345678  16600000      43% /
";
        let disk = parse_df(text).expect("df row");
        assert_eq!(disk.total_bytes, 30_453_504 * 1024);
        assert_eq!(disk.used_bytes, 12_345_678 * 1024);
        assert_eq!(disk.available_bytes, 16_600_000 * 1024);
        assert_eq!(parse_df("Filesystem 1024-blocks Used Available\n"), None);
    }
}
