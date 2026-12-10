//! Read-only SWD diagnostics for the Pico link on the Pi's SPI0 port.
//!
//! The mission service is not a debug owner: the same bit-banged link the
//! deployment scripts flash over also answers an OpenOCD attach without halting
//! or writing the target. This module reports that attach so a wiring fault or
//! a core left halted is visible before a flash attempt fails.
//!
//! Nothing here resets, halts or writes the Pico. `probe-rs read` only walks
//! the debug MEM-AP, which leaves the core running.

use std::process::Stdio;
use std::time::Duration;

use serde::Serialize;
use tokio::process::Command;
use tokio::time::timeout;

use crate::config::SwdConfig;

const TARGET_CFG: &str = "target/rp2350.cfg";
const CHIP: &str = "RP235x";
const COMMAND_TIMEOUT: Duration = Duration::from_secs(8);

const DHCSR: u32 = 0xe000_edf0;
const DFSR: u32 = 0xe000_ed30;
const VECTOR_TABLE: u32 = 0x1000_0000;
/// `POWMAN_CHIP_RESET`: latched cause of the last chip reset.
const CHIP_RESET: u32 = 0x4010_002c;
/// `TIMEHR`/`TIMELR` pair: 64-bit microseconds since the timer was reset.
const TIMER_HIGH: u32 = 0x400b_0008;

/// RP2350 SRAM is 520 KiB from `0x2000_0000`; the top stack pointer may sit just
/// below it. The vector table must point into the XIP flash window.
const RAM: std::ops::RangeInclusive<u32> = 0x2000_0000..=0x2008_2000;
const XIP: std::ops::Range<u32> = 0x1000_0000..0x1040_0000;

const S_HALT: u32 = 1 << 17;
const S_SLEEP: u32 = 1 << 18;
const S_LOCKUP: u32 = 1 << 19;

/// Reset cause bits from `POWMAN_CHIP_RESET`, named as the operator sees them.
/// The three watchdog bits and two debugger bits share a label so one reset
/// never reads as "watchdog + watchdog + watchdog".
const RESET_BITS: [(u32, &str); 12] = [
    (0x0001_0000, "power-on"),
    (0x0002_0000, "brown-out"),
    (0x0004_0000, "supply dip"),
    (0x0008_0000, "debugger"),
    (0x0020_0000, "rescue"),
    (0x0040_0000, "watchdog"),
    (0x0080_0000, "watchdog"),
    (0x0100_0000, "watchdog"),
    (0x0200_0000, "core power-down"),
    (0x0400_0000, "power glitch"),
    (0x0800_0000, "hazard debugger"),
    (0x1000_0000, "watchdog"),
];

const DFSR_BKPT: u32 = 1 << 1;
const DFSR_DWTTRAP: u32 = 1 << 2;
const DFSR_VCATCH: u32 = 1 << 3;
const DFSR_EXTERNAL: u32 = 1 << 4;

/// Serialises the one SPI0 link. Two attaches at once, or an attach during a
/// flash, would corrupt each other's bit-banged frames.
static LINK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Snapshot {
    /// The debug port answered and the identity was parsed.
    pub available: bool,
    /// Link-level failure only; a missing core-state read is not an error.
    pub error: Option<String>,
    pub device: String,
    pub clock_khz: u32,
    pub dpidr: Option<String>,
    pub dp_version: Option<String>,
    pub targets: Vec<Target>,
    /// `running`, `halted`, `sleeping`, `locked-up` or `unknown`.
    pub core_state: &'static str,
    /// Why the core is halted, when `DHCSR` says it is.
    pub halt_reason: Option<String>,
    /// Microseconds since the RP2350 timer was reset, truncated to ms.
    pub uptime_ms: Option<u64>,
    /// Latched cause of the last chip reset.
    pub reset_cause: Option<String>,
    pub stack_pointer: Option<String>,
    pub reset_vector: Option<String>,
    /// The vector table looks like a bootable RP2350 image.
    pub image_valid: Option<bool>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Target {
    pub name: String,
    pub processor: String,
    pub revision: String,
    pub breakpoints: Option<u32>,
    pub watchpoints: Option<u32>,
}

/// Attaches, reads the identity and the core state, and detaches. Best effort
/// for the parts after the attach: a link that answers but refuses a read still
/// reports the identity it did return.
pub async fn snapshot(config: &SwdConfig) -> Snapshot {
    let _guard = LINK.lock().await;
    let mut snapshot = Snapshot {
        available: false,
        error: None,
        device: config.device.clone(),
        clock_khz: config.speed_khz,
        dpidr: None,
        dp_version: None,
        targets: Vec::new(),
        core_state: "unknown",
        halt_reason: None,
        uptime_ms: None,
        reset_cause: None,
        stack_pointer: None,
        reset_vector: None,
        image_valid: None,
    };

    let text = match openocd(config).await {
        Ok(text) => text,
        Err(message) => {
            snapshot.error = Some(message);
            return snapshot;
        }
    };
    let report = parse_openocd(&text);
    snapshot.dpidr = report.dpidr;
    snapshot.dp_version = report.dp_version;
    snapshot.targets = report.targets;
    if snapshot.dpidr.is_none() {
        snapshot.error = Some(
            report
                .error
                .unwrap_or_else(|| "no SWD response from the target".to_owned()),
        );
        return snapshot;
    }
    snapshot.available = true;

    if let Ok(words) = probe_read(config, DHCSR, 1).await {
        snapshot.core_state = core_state(words[0]);
    }
    if snapshot.core_state == "halted" {
        if let Ok(words) = probe_read(config, DFSR, 1).await {
            snapshot.halt_reason = Some(halt_reason(words[0]));
        }
    }
    if let Ok(words) = probe_read(config, CHIP_RESET, 1).await {
        snapshot.reset_cause = Some(reset_cause(words[0]));
    }
    if let Ok(words) = probe_read(config, TIMER_HIGH, 2).await {
        let micros = (u64::from(words[0]) << 32) | u64::from(words[1]);
        snapshot.uptime_ms = Some(micros / 1_000);
    }
    if let Ok(words) = probe_read(config, VECTOR_TABLE, 2).await {
        snapshot.stack_pointer = Some(format!("0x{:08x}", words[0]));
        snapshot.reset_vector = Some(format!("0x{:08x}", words[1]));
        snapshot.image_valid = Some(image_valid(words[0], words[1]));
    }
    snapshot
}

async fn openocd(config: &SwdConfig) -> Result<String, String> {
    let args = vec![
        "-c".to_owned(),
        "adapter driver linuxspidev".to_owned(),
        "-c".to_owned(),
        format!("spidev path {}", config.device),
        "-c".to_owned(),
        format!("adapter speed {}", config.speed_khz),
        "-c".to_owned(),
        "transport select swd".to_owned(),
        "-f".to_owned(),
        TARGET_CFG.to_owned(),
        "-c".to_owned(),
        "gdb port disabled".to_owned(),
        "-c".to_owned(),
        "init".to_owned(),
        "-c".to_owned(),
        "shutdown".to_owned(),
    ];
    run("openocd", &args).await
}

async fn probe_read(config: &SwdConfig, address: u32, count: u32) -> Result<Vec<u32>, String> {
    let args = vec![
        "read".to_owned(),
        "b32".to_owned(),
        format!("{address:#010x}"),
        count.to_string(),
        "--probe".to_owned(),
        format!("0:0:{}", config.device),
        "--protocol".to_owned(),
        "swd".to_owned(),
        "--chip".to_owned(),
        CHIP.to_owned(),
        "--speed".to_owned(),
        config.speed_khz.to_string(),
    ];
    let text = run("probe-rs", &args).await?;
    parse_read(&text, count as usize).ok_or_else(|| "unreadable reply".to_owned())
}

async fn run(program: &str, args: &[String]) -> Result<String, String> {
    let output = timeout(
        COMMAND_TIMEOUT,
        Command::new(program)
            .args(args)
            .stdin(Stdio::null())
            .kill_on_drop(true)
            .output(),
    )
    .await
    .map_err(|_| format!("{program} timed out"))?
    .map_err(|error| format!("cannot run {program}: {error}"))?;

    // OpenOCD logs to stderr and leaves stdout empty; probe-rs uses stdout.
    // Parsing reads whichever stream carried the report, so both are kept.
    let mut text = String::from_utf8_lossy(&output.stdout).into_owned();
    text.push('\n');
    text.push_str(&String::from_utf8_lossy(&output.stderr));
    Ok(text)
}

#[derive(Default)]
struct Report {
    dpidr: Option<String>,
    dp_version: Option<String>,
    targets: Vec<Target>,
    error: Option<String>,
}

fn parse_openocd(text: &str) -> Report {
    let mut report = Report::default();
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.split_once("SWD DPIDR ").map(|(_, rest)| rest) {
            let mut tokens = rest.split_whitespace();
            let dpidr = tokens.next();
            let dp_version = tokens.next();
            // The ADI specification fixes bit 0 of a real DPIDR; a zero or
            // missing value is the bit-bang link failing to read the port.
            if let Some(dpidr) = dpidr.filter(|value| valid_dpidr(value)) {
                report.dpidr = Some(dpidr.to_owned());
                report.dp_version = dp_version.map(str::to_owned);
            }
            continue;
        }
        if let Some(rest) = line
            .strip_prefix("Error:")
            .or_else(|| line.strip_prefix("Error :"))
        {
            report.error = Some(rest.trim().to_owned());
            continue;
        }
        let Some((name, rest)) = bracket_content(line) else {
            continue;
        };
        if let Some(revision) = rest.strip_prefix("Cortex-M33 ") {
            let mut tokens = revision.split_whitespace();
            report.targets.push(Target {
                name: name.to_owned(),
                processor: "Cortex-M33".to_owned(),
                revision: tokens.next().unwrap_or_default().to_owned(),
                breakpoints: None,
                watchpoints: None,
            });
        } else if let Some(counts) = rest.strip_prefix("target has ") {
            let mut tokens = counts.split_whitespace();
            let breakpoints = tokens.next().and_then(|word| word.parse().ok());
            let _count_noun = tokens.next();
            let watchpoints = tokens.next().and_then(|word| word.parse().ok());
            if let Some(target) = report
                .targets
                .iter_mut()
                .rev()
                .find(|target| target.name == name)
            {
                target.breakpoints = breakpoints;
                target.watchpoints = watchpoints;
            }
        }
    }
    report
}

/// A real DPIDR has bit 0 set; the bit-bang link leaves it zero when the port
/// does not answer.
fn valid_dpidr(text: &str) -> bool {
    u32::from_str_radix(text.trim_start_matches("0x"), 16).is_ok_and(|value| value & 1 == 1)
}

/// Splits `Info : [rp2350.cm0] Cortex-M33 r1p0 processor detected` into the
/// bracketed target name and the words after it.
fn bracket_content(line: &str) -> Option<(&str, &str)> {
    let start = line.find('[')?;
    let end = start + line[start..].find(']')?;
    Some((&line[start + 1..end], line[end + 1..].trim()))
}

/// Parses the single `address: word word ...` line `probe-rs read` prints.
fn parse_read(text: &str, count: usize) -> Option<Vec<u32>> {
    for line in text.lines() {
        let Some((address, rest)) = line.split_once(':') else {
            continue;
        };
        let address = address.trim();
        let hex = address.strip_prefix("0x").unwrap_or(address);
        if hex.is_empty() || u32::from_str_radix(hex, 16).is_err() {
            continue;
        }
        let words: Option<Vec<u32>> = rest
            .split_whitespace()
            .map(|word| u32::from_str_radix(word, 16).ok())
            .collect();
        if let Some(words) = words {
            if words.len() == count {
                return Some(words);
            }
        }
    }
    None
}

fn core_state(dhcsr: u32) -> &'static str {
    if dhcsr & S_LOCKUP != 0 {
        "locked-up"
    } else if dhcsr & S_HALT != 0 {
        "halted"
    } else if dhcsr & S_SLEEP != 0 {
        "sleeping"
    } else {
        "running"
    }
}

fn image_valid(stack_pointer: u32, reset_vector: u32) -> bool {
    RAM.contains(&stack_pointer)
        && stack_pointer.is_multiple_of(8)
        && reset_vector & 1 == 1
        && XIP.contains(&(reset_vector & !1))
}

fn reset_cause(value: u32) -> String {
    let mut causes: Vec<&str> = Vec::new();
    for (bit, label) in RESET_BITS {
        if value & bit != 0 && !causes.contains(&label) {
            causes.push(label);
        }
    }
    if causes.is_empty() {
        "unknown".to_owned()
    } else {
        causes.join(" + ")
    }
}

fn halt_reason(dfsr: u32) -> String {
    let mut reasons: Vec<&str> = Vec::new();
    for (bit, label) in [
        (DFSR_BKPT, "breakpoint"),
        (DFSR_DWTTRAP, "watchpoint"),
        (DFSR_VCATCH, "vector catch"),
        (DFSR_EXTERNAL, "debug request"),
    ] {
        if dfsr & bit != 0 {
            reasons.push(label);
        }
    }
    if reasons.is_empty() {
        "unknown".to_owned()
    } else {
        reasons.join(" + ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Captured from the robot Pi; this is what a healthy attach prints.
    const HEALTHY: &str = r#"Info : SPI SWD driver
Info : Opened SPI device at /dev/spidev0.0 in mode 0x3 with 8 bits 
Info : clock speed 1000 kHz
Info : SWD DPIDR 0x4c013477 DPv3
Info : [rp2350.cm0] Cortex-M33 r1p0 processor detected
Info : [rp2350.cm0] target has 8 breakpoints, 4 watchpoints
Info : [rp2350.cm0] Examination succeed
Info : [rp2350.cm1] Cortex-M33 r1p0 processor detected
Info : [rp2350.cm1] target has 8 breakpoints, 4 watchpoints
Info : [rp2350.cm1] Examination succeed
Info : [rp2350.cm0] gdb port disabled
Info : [rp2350.cm1] gdb port disabled
"#;

    #[test]
    fn a_healthy_attach_reports_the_identity() {
        let report = parse_openocd(HEALTHY);
        assert_eq!(report.dpidr.as_deref(), Some("0x4c013477"));
        assert_eq!(report.dp_version.as_deref(), Some("DPv3"));
        assert!(report.error.is_none());
        assert_eq!(report.targets.len(), 2);
        assert_eq!(report.targets[0].name, "rp2350.cm0");
        assert_eq!(report.targets[0].processor, "Cortex-M33");
        assert_eq!(report.targets[0].revision, "r1p0");
        assert_eq!(report.targets[0].breakpoints, Some(8));
        assert_eq!(report.targets[0].watchpoints, Some(4));
        assert_eq!(report.targets[1].name, "rp2350.cm1");
    }

    #[test]
    fn an_unreachable_target_keeps_the_openocd_error() {
        let text = "Info : SWD DPIDR 0x00000000\n\
                    Error: Error connecting DP: cannot read IDR\n";
        let report = parse_openocd(text);
        assert!(report.dpidr.is_none());
        assert_eq!(
            report.error.as_deref(),
            Some("Error connecting DP: cannot read IDR")
        );
    }

    #[test]
    fn probe_output_parses_address_and_words() {
        let text = "e000edf0: 05100001\n";
        assert_eq!(parse_read(text, 1), Some(vec![0x0510_0001]));
        let text = "10000000: 20080000 10000129\n";
        assert_eq!(parse_read(text, 2), Some(vec![0x2008_0000, 0x1000_0129]));
    }

    #[test]
    fn probe_output_with_an_error_is_not_a_read() {
        let text = "Error: cannot read IDR\n";
        assert_eq!(parse_read(text, 1), None);
        // A short reply is rejected rather than padded.
        assert_eq!(parse_read("10000000: 20080000\n", 2), None);
    }

    #[test]
    fn the_core_state_comes_from_dhcsr_status_bits() {
        assert_eq!(core_state(0x0510_0001), "running");
        assert_eq!(core_state(1 << 17), "halted");
        assert_eq!(core_state((1 << 18) | (1 << 17)), "halted");
        assert_eq!(core_state(1 << 18), "sleeping");
        assert_eq!(core_state(1 << 19), "locked-up");
    }

    #[test]
    fn the_reset_cause_names_the_latched_bits() {
        // The live value after a normal power-up.
        assert_eq!(reset_cause(0x0001_0000), "power-on");
        assert_eq!(reset_cause(0x0002_0000), "brown-out");
        assert_eq!(
            reset_cause(0x0002_0000 | 0x0004_0000),
            "brown-out + supply dip"
        );
        // Three watchdog bits are one cause, not three.
        assert_eq!(reset_cause(0x0040_0000 | 0x1000_0000), "watchdog");
        assert_eq!(reset_cause(0), "unknown");
    }

    #[test]
    fn the_halt_reason_names_the_debug_event() {
        assert_eq!(halt_reason(1 << 1), "breakpoint");
        assert_eq!(halt_reason(1 << 2), "watchpoint");
        assert_eq!(halt_reason(1 << 3), "vector catch");
        assert_eq!(halt_reason(1 << 4), "debug request");
        assert_eq!(
            halt_reason((1 << 2) | (1 << 4)),
            "watchpoint + debug request"
        );
        assert_eq!(halt_reason(0), "unknown");
    }

    #[test]
    fn the_vector_table_is_checked_against_the_rp2350_windows() {
        // The live image on the robot: SRAM top and a Thumb reset handler.
        assert!(image_valid(0x2008_0000, 0x1000_0129));
        // Stack pointer in flash.
        assert!(!image_valid(0x1000_0000, 0x1000_0129));
        // Odd reset handler outside the XIP window.
        assert!(!image_valid(0x2008_0000, 0x2000_0001));
        // Even reset handler is not Thumb.
        assert!(!image_valid(0x2008_0000, 0x1000_0128));
    }
}
