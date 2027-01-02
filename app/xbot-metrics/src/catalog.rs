//! Registry of robot-facing entities and their diagnostic contracts.
//!
//! The catalog is assembled from the existing single sources of truth rather
//! than maintained as a hand-copied list: firmware enums and protocol
//! constants, `robot.toml`, the console parser and the mission HTTP router.
//! Curated metadata (preconditions, observables and the highest permitted
//! automatic reaction) is attached by stable ID. Tests fail when a source
//! grows an entity the catalog does not know about.

use std::collections::BTreeMap;

use serde::Serialize;
use xbot_core::state::{severity, FaultCode, State};

/// Schema version of the serialized catalog.
pub const CATALOG_SCHEMA_VERSION: u32 = 1;

const ROBOT_TOML: &str = include_str!("../../../robot.toml");
const CORE_ARM_SRC: &str = include_str!("../../../firmware/pico2w/core/src/arm.rs");
const CORE_ERROR_SRC: &str = include_str!("../../../firmware/pico2w/core/src/error.rs");
const CORE_PROTOCOL_SRC: &str = include_str!("../../../firmware/pico2w/core/src/protocol.rs");
const CODEC_CONSOLE_SRC: &str = include_str!("../../../firmware/pico2w/fw/codec/src/console.rs");
const MISSION_SERVER_SRC: &str = include_str!("../../xbot-mission/src/server.rs");

/// Entity class in the catalog.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Action,
    Command,
    Error,
    Fault,
    Flag,
    Frame,
    Link,
    Monitor,
    Parameter,
    Refusal,
    State,
}

/// Highest automatic reaction a finding about this entity may request.
///
/// The ladder is deliberately narrow: offline analysis never acts, firmware
/// owns faults and balance, and the mission computer may only propose bounded
/// adaptations or protective reductions declared here.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Reaction {
    /// Record the finding only.
    Observe,
    /// Surface a reason or hint to the operator.
    Advise,
    /// Adjust a declared adaptable parameter within its existing mechanism.
    BoundedAdaptation,
    /// Reduce motion demand to protect the hardware or the operator.
    Protective,
    /// Owned by the Pico safety state machine; no host-side reaction.
    FaultOwned,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct CatalogEntry {
    pub id: String,
    pub kind: Kind,
    pub source: String,
    pub summary: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub precondition: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub postcondition: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub observable: Option<String>,
    pub reaction: Reaction,
    pub adaptable: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub value: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub code: Option<u32>,
}

impl CatalogEntry {
    fn new(id: impl Into<String>, kind: Kind, source: &str, summary: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            kind,
            source: source.to_owned(),
            summary: summary.into(),
            precondition: None,
            postcondition: None,
            observable: None,
            reaction: Reaction::Observe,
            adaptable: false,
            value: None,
            code: None,
        }
    }

    fn precondition(mut self, text: impl Into<String>) -> Self {
        self.precondition = Some(text.into());
        self
    }

    fn postcondition(mut self, text: impl Into<String>) -> Self {
        self.postcondition = Some(text.into());
        self
    }

    fn observable(mut self, text: impl Into<String>) -> Self {
        self.observable = Some(text.into());
        self
    }

    fn reaction(mut self, reaction: Reaction) -> Self {
        self.reaction = reaction;
        self
    }

    fn adaptable(mut self) -> Self {
        self.adaptable = true;
        self.reaction = Reaction::BoundedAdaptation;
        self
    }

    fn value(mut self, value: impl Into<String>) -> Self {
        self.value = Some(value.into());
        self
    }

    fn code(mut self, code: u32) -> Self {
        self.code = Some(code);
        self
    }
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Catalog {
    pub schema_version: u32,
    pub entries: Vec<CatalogEntry>,
}

impl Catalog {
    /// Returns the entry with `id`, if present.
    pub fn get(&self, id: &str) -> Option<&CatalogEntry> {
        self.entries.iter().find(|entry| entry.id == id)
    }

    /// Entries of one kind, in catalog order.
    pub fn by_kind(&self, kind: Kind) -> impl Iterator<Item = &CatalogEntry> {
        self.entries.iter().filter(move |entry| entry.kind == kind)
    }

    /// Counts per kind, used to make completeness visible in reports.
    pub fn counts(&self) -> BTreeMap<Kind, usize> {
        let mut counts = BTreeMap::new();
        for entry in &self.entries {
            *counts.entry(entry.kind).or_insert(0) += 1;
        }
        counts
    }
}

/// Builds the catalog from embedded repository sources.
pub fn build() -> Catalog {
    let mut entries = Vec::new();
    entries.extend(states());
    entries.extend(faults());
    entries.extend(refusals());
    entries.extend(errors());
    entries.extend(frames_and_flags());
    entries.extend(parameters());
    entries.extend(console_commands());
    entries.extend(http_commands());
    entries.extend(links());
    entries.extend(actions());
    entries.extend(monitors());

    let mut seen = std::collections::BTreeSet::new();
    for entry in &entries {
        assert!(
            seen.insert(entry.id.clone()),
            "duplicate catalog id {}",
            entry.id
        );
    }
    Catalog {
        schema_version: CATALOG_SCHEMA_VERSION,
        entries,
    }
}

/// Converts a CamelCase enum variant into snake_case for a stable ID.
fn snake_case(name: &str) -> String {
    let mut out = String::with_capacity(name.len() + 4);
    let chars: Vec<char> = name.chars().collect();
    for (index, ch) in chars.iter().copied().enumerate() {
        let previous = index.checked_sub(1).and_then(|i| chars.get(i)).copied();
        let next = chars.get(index + 1).copied();
        if ch.is_uppercase() && index > 0 {
            let previous_lower = previous.is_some_and(|c| c.is_lowercase() || c.is_numeric());
            let acronym_end = previous.is_some_and(|c| c.is_uppercase())
                && next.is_some_and(|c| c.is_lowercase());
            if previous_lower || acronym_end {
                out.push('_');
            }
        }
        out.extend(ch.to_lowercase());
    }
    out
}

fn states() -> Vec<CatalogEntry> {
    (0u8..=7)
        .map(|tag| State::from_tag(tag).expect("state tag 0..=7 is defined"))
        .map(|state| {
            let name = snake_case(&format!("{state:?}"));
            let (summary, observable) = match state {
                State::Boot => ("power-on boot", "TELEMETRY state 0"),
                State::SelfTest => ("startup self-test", "TELEMETRY state 1"),
                State::Idle => ("disarmed idle", "TELEMETRY state 2"),
                State::Balance => ("armed balance control", "TELEMETRY state 3; MOTION 0x11"),
                State::Damping => ("tilt cutoff damping", "TELEMETRY state 4"),
                State::Fault => ("latched or active fault state", "TELEMETRY state 5"),
                State::Shutdown => ("shutdown requested", "TELEMETRY state 6"),
                State::EStop => ("latched emergency stop", "TELEMETRY state 7"),
            };
            CatalogEntry::new(
                format!("state.{name}"),
                Kind::State,
                "firmware/pico2w/core/src/state.rs",
                summary,
            )
            .observable(observable)
            .code(u32::from(state.tag()))
        })
        .collect()
}

const FAULT_SUMMARIES: &[(&str, &str)] = &[
    ("imu_timeout", "IMU sample stopped arriving"),
    ("mainboard_link_lost", "mainboard feedback stopped arriving"),
    ("tilt_cutoff", "chassis lean exceeded the tilt cutoff"),
    ("watchdog_bite", "firmware watchdog fired"),
    (
        "battery_critical",
        "pack voltage reached the stop threshold",
    ),
    (
        "radio_failsafe",
        "radio authority was lost or the receiver reported a failsafe",
    ),
    ("crc_failure", "a frame failed checksum or CRC validation"),
];

fn faults() -> Vec<CatalogEntry> {
    (0u8..=8)
        .filter_map(FaultCode::from_index)
        .map(|code| {
            let label = code.label();
            let summary = FAULT_SUMMARIES
                .iter()
                .find(|(name, _)| *name == label)
                .map(|(_, text)| *text)
                .unwrap_or(label);
            CatalogEntry::new(
                format!("fault.{label}"),
                Kind::Fault,
                "firmware/pico2w/core/src/state.rs",
                summary,
            )
            .observable(format!(
                "DETAIL last_fault_index={} ({label}); fault counters; TELEMETRY FAULTS",
                code.index()
            ))
            .reaction(Reaction::FaultOwned)
            .code(u32::from(code.index()))
            .value(format!("{:?}", severity(code)))
        })
        .collect()
}

fn enum_variants(source: &str, enum_name: &str) -> Vec<String> {
    let marker = format!("pub enum {enum_name} {{");
    let Some(start) = source.find(&marker) else {
        return Vec::new();
    };
    let body = &source[start + marker.len()..];
    let mut variants = Vec::new();
    for line in body.lines() {
        let trimmed = line.trim();
        if trimmed == "}" {
            break;
        }
        if trimmed.is_empty() || trimmed.starts_with("//") || trimmed.starts_with('#') {
            continue;
        }
        let token = trimmed
            .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
            .next()
            .unwrap_or("");
        if token.chars().next().is_some_and(|c| c.is_uppercase()) {
            variants.push(token.to_owned());
        }
    }
    variants
}

/// Reads the `Self::Variant => ...` arms of a method in an enum impl.
fn variant_arms<'a>(source: &'a str, fn_name: &str) -> Vec<(&'a str, &'a str)> {
    let marker = format!("fn {fn_name}");
    let Some(start) = source.find(&marker) else {
        return Vec::new();
    };
    let body = &source[start..];
    let mut arms = Vec::new();
    for line in body.lines() {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix("Self::") else {
            continue;
        };
        let Some((variant, tail)) = rest.split_once("=>") else {
            continue;
        };
        let variant = variant.trim();
        let value = tail.trim().trim_end_matches(',').trim();
        if !variant.is_empty() && !value.is_empty() {
            arms.push((variant, value));
        }
        if trimmed.ends_with('}') && !arms.is_empty() {
            break;
        }
    }
    arms
}

fn refusals() -> Vec<CatalogEntry> {
    let variants = enum_variants(CORE_ARM_SRC, "ArmRejection");
    let codes: BTreeMap<&str, u32> = variant_arms(CORE_ARM_SRC, "code")
        .into_iter()
        .filter_map(|(variant, value)| value.parse::<u32>().ok().map(|code| (variant, code)))
        .collect();
    let labels: BTreeMap<&str, &str> = variant_arms(CORE_ARM_SRC, "label")
        .into_iter()
        .filter_map(|(variant, value)| {
            value
                .strip_prefix('"')
                .and_then(|text| text.strip_suffix('"'))
                .map(|label| (variant, label))
        })
        .collect();
    variants
        .into_iter()
        .map(|variant| {
            let label = labels.get(variant.as_str()).copied().unwrap_or("");
            let code = codes.get(variant.as_str()).copied();
            let mut entry = CatalogEntry::new(
                format!("refusal.arm.{}", snake_case(&variant)),
                Kind::Refusal,
                "firmware/pico2w/core/src/arm.rs",
                if label.is_empty() {
                    variant.clone()
                } else {
                    label.to_owned()
                },
            )
            .reaction(Reaction::Advise)
            .observable("mission arm rejection code / console REJECTED reply / event log");
            if let Some(code) = code {
                entry = entry.code(code);
            }
            entry
        })
        .collect()
}

fn errors() -> Vec<CatalogEntry> {
    let variants = enum_variants(CORE_ERROR_SRC, "CoreError");
    let labels: BTreeMap<&str, &str> = variant_arms(CORE_ERROR_SRC, "fmt")
        .into_iter()
        .filter_map(|(variant, value)| {
            value
                .strip_prefix('"')
                .and_then(|text| text.strip_suffix('"'))
                .map(|label| (variant, label))
        })
        .collect();
    variants
        .into_iter()
        .map(|variant| {
            let label = labels.get(variant.as_str()).copied().unwrap_or("");
            CatalogEntry::new(
                format!("error.{}", snake_case(&variant)),
                Kind::Error,
                "firmware/pico2w/core/src/error.rs",
                if label.is_empty() {
                    variant.clone()
                } else {
                    label.to_owned()
                },
            )
            .reaction(Reaction::Observe)
        })
        .collect()
}

fn protocol_constants(source: &str, prefix: &str) -> Vec<(String, u32)> {
    let mut constants = Vec::new();
    for line in source.lines() {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix("pub const ") else {
            continue;
        };
        let Some((name, tail)) = rest.split_once(':') else {
            continue;
        };
        if !name.starts_with(prefix) {
            continue;
        }
        let Some((_, value)) = tail.split_once('=') else {
            continue;
        };
        let value = value.trim().trim_end_matches(';').trim();
        let parsed = if let Some(hex) = value.strip_prefix("0x") {
            u32::from_str_radix(hex, 16).ok()
        } else {
            value.parse::<u32>().ok()
        };
        if let Some(parsed) = parsed {
            constants.push((name.to_owned(), parsed));
        }
    }
    constants
}

fn frames_and_flags() -> Vec<CatalogEntry> {
    let mut entries = Vec::new();
    for (name, code) in protocol_constants(CORE_PROTOCOL_SRC, "TYPE_") {
        let short = name.trim_start_matches("TYPE_").to_ascii_lowercase();
        entries.push(
            CatalogEntry::new(
                format!("frame.{short}"),
                Kind::Frame,
                "firmware/pico2w/core/src/protocol.rs",
                format!("mission protocol frame {name}"),
            )
            .observable("mission UART frame type byte")
            .code(code),
        );
    }
    for (name, code) in protocol_constants(CORE_PROTOCOL_SRC, "MISSION_FLAG_") {
        let short = name
            .trim_start_matches("MISSION_FLAG_")
            .to_ascii_lowercase();
        entries.push(
            CatalogEntry::new(
                format!("flag.mission.{short}"),
                Kind::Flag,
                "firmware/pico2w/core/src/protocol.rs",
                format!("mission SETPOINT flag {name}"),
            )
            .observable("SETPOINT frame flags byte")
            .code(code),
        );
    }
    entries
}

fn toml_leaves(prefix: &str, value: &toml::Value, out: &mut BTreeMap<String, String>) {
    match value {
        toml::Value::Table(table) => {
            for (key, value) in table {
                let path = if prefix.is_empty() {
                    key.clone()
                } else {
                    format!("{prefix}.{key}")
                };
                toml_leaves(&path, value, out);
            }
        }
        other => {
            out.insert(prefix.to_owned(), other.to_string());
        }
    }
}

/// Parameter IDs that existing bounded runtime mechanisms may adjust in RAM.
/// `robot.toml` itself is never edited by the host tools.
const ADAPTABLE_PARAMETERS: &[&str] = &["param.control.pitch_trim_deg"];

fn parameters() -> Vec<CatalogEntry> {
    let document: toml::Value = toml::from_str(ROBOT_TOML).expect("robot.toml parses");
    let mut leaves = BTreeMap::new();
    toml_leaves("", &document, &mut leaves);
    leaves
        .into_iter()
        .map(|(path, value)| {
            let id = format!("param.{path}");
            let mut entry = CatalogEntry::new(
                id.clone(),
                Kind::Parameter,
                "robot.toml",
                format!("tunable parameter [{path}]"),
            )
            .observable("compiled into firmware and mission metadata")
            .value(value);
            if ADAPTABLE_PARAMETERS.contains(&id.as_str()) {
                entry = entry.adaptable();
            }
            entry
        })
        .collect()
}

fn console_verbs(source: &str) -> Vec<String> {
    let needle = "verb.eq_ignore_ascii_case(\"";
    let mut verbs = Vec::new();
    let mut rest = source;
    while let Some(index) = rest.find(needle) {
        let after = &rest[index + needle.len()..];
        let Some(end) = after.find('"') else {
            break;
        };
        let verb = after[..end].to_ascii_uppercase();
        if !verb.is_empty() && !verbs.contains(&verb) {
            verbs.push(verb);
        }
        rest = &after[end + 1..];
    }
    verbs
}

struct CommandContract {
    verb: &'static str,
    summary: &'static str,
    precondition: Option<&'static str>,
    postcondition: Option<&'static str>,
    observable: &'static str,
    reaction: Reaction,
}

const CONSOLE_CONTRACTS: &[CommandContract] = &[
    CommandContract {
        verb: "PING",
        summary: "console liveness probe",
        precondition: None,
        postcondition: None,
        observable: "PONG",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "STATUS",
        summary: "console status summary",
        precondition: None,
        postcondition: None,
        observable: "STATE ... FAULTS ... ARM ... CONSOLE_ARM ...",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "TELEM",
        summary: "select structured console telemetry sections",
        precondition: None,
        postcondition: Some("selected telemetry sections emitted at console_telemetry_period_ms"),
        observable: "TELEM CORE/IMU/MB/ALL/ON/OFF reply",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "LOG",
        summary: "stream or dump the firmware log ring",
        precondition: None,
        postcondition: None,
        observable: "LOG ON/OFF/DUMP reply and log lines",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "RXB",
        summary: "show the last raw mainboard feedback block",
        precondition: None,
        postcondition: None,
        observable: "RXB reply",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "OPERATOR",
        summary: "toggle explicit operator consent for console setpoints",
        precondition: Some("console link fresh"),
        postcondition: Some("console setpoint consent changed"),
        observable: "OK reply; STATUS CONSOLE_ARM",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "SET",
        summary: "set console throttle and steer",
        precondition: Some("OPERATOR ON; fresh console authority"),
        postcondition: Some("setpoint applied or lapses after command_timeout_ms"),
        observable: "MOTION applied throttle/steer; console OK/REJECTED",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "ARM",
        summary: "console arm start and heartbeat",
        precondition: Some("IDLE, operator consent, fresh IMU and mainboard, tilt and pitch rate inside arm limits"),
        postcondition: Some("BALANCE after arm_settle_ms while the heartbeat stays fresh"),
        observable: "STATUS ARM/CONSOLE_ARM; telemetry state; REJECTED reason",
        reaction: Reaction::Advise,
    },
    CommandContract {
        verb: "DISARM",
        summary: "drop console arm authority immediately",
        precondition: None,
        postcondition: Some("IDLE and bridges de-energised"),
        observable: "STATUS ARM 0; telemetry state IDLE",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "CLEAR",
        summary: "clear a latched fault",
        precondition: Some("a latched fault is present and its source is healthy"),
        postcondition: Some("IDLE"),
        observable: "OK/REJECTED reply; STATUS FAULTS",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "FAULTS",
        summary: "per-counter fault breakdown",
        precondition: None,
        postcondition: None,
        observable: "FAULTS reply",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "RADIO",
        summary: "raw CRSF channels and decoded radio state",
        precondition: None,
        postcondition: None,
        observable: "RADIO CH ... lines or RADIO NONE",
        reaction: Reaction::Advise,
    },
    CommandContract {
        verb: "LED",
        summary: "bench override of the indicator pixel",
        precondition: None,
        postcondition: Some("pixel override changed until reboot or LED AUTO"),
        observable: "OK reply and pixel colour",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "MOTOR",
        summary: "open-loop bench motor demand",
        precondition: Some("IDLE, no authority, fresh telemetry"),
        postcondition: Some("motors disabled after motor_hold_ms without refresh or MOTOR OFF"),
        observable: "OK/REJECTED reply; wheel motion",
        reaction: Reaction::Observe,
    },
    CommandContract {
        verb: "TUNE",
        summary: "install or restore bench balance gains",
        precondition: Some("bench tuning conditions; gains inside 0..=1"),
        postcondition: Some("override applies at the next ARM or is restored by TUNE OFF"),
        observable: "OK/REJECTED reply; MOTION gains metadata",
        reaction: Reaction::Observe,
    },
];

fn console_commands() -> Vec<CatalogEntry> {
    let mut entries = Vec::new();
    let verbs = console_verbs(CODEC_CONSOLE_SRC);
    for verb in &verbs {
        let contract = CONSOLE_CONTRACTS.iter().find(|item| item.verb == verb);
        let mut entry = match contract {
            Some(contract) => CatalogEntry::new(
                format!("cmd.console.{verb}"),
                Kind::Command,
                "firmware/pico2w/fw/codec/src/console.rs",
                contract.summary,
            )
            .observable(contract.observable)
            .reaction(contract.reaction),
            None => CatalogEntry::new(
                format!("cmd.console.{verb}"),
                Kind::Command,
                "firmware/pico2w/fw/codec/src/console.rs",
                format!("console command {verb}"),
            )
            .observable("console reply"),
        };
        if let Some(contract) = contract {
            if let Some(precondition) = contract.precondition {
                entry = entry.precondition(precondition);
            }
            if let Some(postcondition) = contract.postcondition {
                entry = entry.postcondition(postcondition);
            }
        }
        entries.push(entry);
    }
    entries
}

struct HttpContract {
    method: &'static str,
    path: &'static str,
    summary: &'static str,
    precondition: Option<&'static str>,
    observable: &'static str,
    reaction: Reaction,
}

const HTTP_CONTRACTS: &[HttpContract] = &[
    HttpContract {
        method: "post",
        path: "/api/arm",
        summary: "mission arm request and heartbeat",
        precondition: Some("BALANCE gate: IDLE, consent, fresh sensors, tilt and rate limits"),
        observable: "/api/state armed flag; mission arm rejection code",
        reaction: Reaction::Advise,
    },
    HttpContract {
        method: "post",
        path: "/api/disarm",
        summary: "mission disarm request",
        precondition: None,
        observable: "/api/state armed flag; telemetry state",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/stop",
        summary: "mission stop: zero setpoints and disarm",
        precondition: None,
        observable: "/api/state; applied throttle zero",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/tick",
        summary: "mission setpoint and arm lease refresh",
        precondition: Some("operator consent; fresh mission authority"),
        observable: "MOTION applied throttle/steer and authority bits",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/bench/motor",
        summary: "open-loop bench motor demand",
        precondition: Some("IDLE, no authority, fresh telemetry"),
        observable: "MOTION wheel commands; wheel motion",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/bench/tune",
        summary: "install bench balance gains for the next ARM",
        precondition: Some("bench tuning conditions"),
        observable: "MOTION gains metadata",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "get",
        path: "/api/ui/motion-auto-activate",
        summary: "read the persisted motion recording Auto-activate preference",
        precondition: None,
        observable: "JSON enabled and persisted flags",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/ui/motion-auto-activate",
        summary: "persist the motion recording Auto-activate preference",
        precondition: Some("authenticated session; display-only setting"),
        observable: "persisted ui-settings.json and console checkbox",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/devices/scan",
        summary: "read-only Raspberry Pi bus inventory",
        precondition: Some("authenticated session; active I2C quick probes, UART never opened"),
        observable: "JSON I2C, 1-Wire, USB and UART reports with expected-device status",
        reaction: Reaction::Observe,
    },
    HttpContract {
        method: "post",
        path: "/api/devices/gauge-stability",
        summary: "read-only BQ34Z100-G1 I2C link stability check",
        precondition: Some("authenticated session; bounded voltage-register reads only"),
        observable: "JSON success rate, latency, error counts and stability verdict",
        reaction: Reaction::Observe,
    },
];

/// Extracts `(method, path)` pairs from the axum router source.
fn http_routes(source: &str) -> Vec<(String, String)> {
    let mut routes = Vec::new();
    let mut rest = source;
    while let Some(index) = rest.find(".route(") {
        let after = &rest[index + ".route(".len()..];
        let end = after
            .find(".route(")
            .into_iter()
            .chain(after.find(".with_state("))
            .min()
            .unwrap_or(after.len());
        let chunk = &after[..end];
        let Some(open) = chunk.find('"') else {
            rest = &after[end..];
            continue;
        };
        let Some(close) = chunk[open + 1..].find('"').map(|i| open + 1 + i) else {
            rest = &after[end..];
            continue;
        };
        let path = chunk[open + 1..close].to_owned();
        let tail = &chunk[close + 1..];
        for method in ["get", "post"] {
            let needle = format!("{method}(");
            if tail.contains(&needle) {
                routes.push((method.to_owned(), path.clone()));
            }
        }
        rest = &after[end..];
    }
    routes
}

fn http_commands() -> Vec<CatalogEntry> {
    http_routes(MISSION_SERVER_SRC)
        .into_iter()
        .map(|(method, path)| {
            let contract = HTTP_CONTRACTS
                .iter()
                .find(|item| item.method == method && item.path == path);
            let id = format!("cmd.http.{method}.{path}");
            let mut entry = match contract {
                Some(contract) => CatalogEntry::new(
                    id,
                    Kind::Command,
                    "app/xbot-mission/src/server.rs",
                    contract.summary,
                )
                .observable(contract.observable)
                .reaction(contract.reaction),
                None => CatalogEntry::new(
                    id,
                    Kind::Command,
                    "app/xbot-mission/src/server.rs",
                    format!("HTTP {} {path}", method.to_ascii_uppercase()),
                )
                .observable("HTTP response and service log"),
            };
            if let Some(contract) = contract {
                if let Some(precondition) = contract.precondition {
                    entry = entry.precondition(precondition);
                }
            }
            entry
        })
        .collect()
}

fn links() -> Vec<CatalogEntry> {
    const ITEMS: &[(&str, &str, &str, &str)] = &[
        (
            "link.mainboard",
            "Pico UART0 command and feedback link to the STM32 mainboard",
            "mainboard_baud; fresh feedback in TELEMETRY/MOTION",
            "docs/wiring.md",
        ),
        (
            "link.radio",
            "Pico UART1 CRSF link to the ExpressLRS receiver",
            "RADIO/RADIO_CHANNELS telemetry, link statistics and CRC counters",
            "docs/protocol.md",
        ),
        (
            "link.console",
            "USB debug console on the Pico",
            "console commands and STATUS/REJECTED replies",
            "docs/protocol.md",
        ),
        (
            "link.mission",
            "Pico PIO UART mission link to the Raspberry Pi",
            "MISSION/TELEMETRY/MOTION frames, sequence and age checks",
            "docs/protocol.md",
        ),
        (
            "link.imu",
            "Pico I2C1 link to the BNO055 IMU",
            "IMU presence/freshness and calibration in telemetry",
            "docs/wiring.md",
        ),
        (
            "link.tof",
            "Pico I2C0 link to the forward VL53L5CX ToF",
            "ToF fresh/blocked flags and distance in MOTION",
            "docs/wiring.md",
        ),
        (
            "link.lidar",
            "Raspberry Pi USB link to the STL-27L LiDAR",
            "scan health counters and recording references",
            "docs/lidar.md",
        ),
        (
            "link.network",
            "Wi-Fi and HTTPS link between browser and mission service",
            "mission service health, client link and lease timeouts",
            "docs/apps.md",
        ),
    ];
    ITEMS
        .iter()
        .map(|(id, summary, observable, source)| {
            CatalogEntry::new(*id, Kind::Link, source, *summary)
                .observable(*observable)
                .reaction(Reaction::Observe)
        })
        .collect()
}

fn actions() -> Vec<CatalogEntry> {
    let items: &[(&str, &str, &str, &str, &str, Reaction)] = &[
        (
            "action.arm_start",
            "evaluate the arm gate and enter BALANCE after the settle window",
            "IDLE, consent and fresh sensors",
            "BALANCE with zero wheel command during arm_settle_ms",
            "telemetry state, applied wheel commands, arm rejection code",
            Reaction::Advise,
        ),
        (
            "action.zero_command_hold",
            "explicit bounded zero-command HOLD during BALANCE",
            "BALANCE with applied centred throttle for hold_settle_ms and fresh feedback",
            "ephemeral offset frozen or rolled back at its configured bound",
            "HOLD_STATUS flags, offset, limit and rollback count; MOTION pitch",
            Reaction::BoundedAdaptation,
        ),
        (
            "action.auto_home",
            "explicit HOME_CMD capture of equilibrium pitch trim in RAM",
            "manual capture in IDLE or auto capture in BALANCE via HOME_CMD",
            "RAM trim replaced by a quiet-window capture; HOLD never folds into it",
            "HOME capture telemetry and console log",
            Reaction::BoundedAdaptation,
        ),
        (
            "action.tilt_cutoff",
            "enter DAMPING when chassis lean exceeds the cutoff",
            "BALANCE and measured lean above tilt_cutoff",
            "DAMPING until the tilt recovers",
            "state transition and pitch telemetry",
            Reaction::FaultOwned,
        ),
        (
            "action.tof_gate",
            "remove the forward setpoint component when a masked ToF zone is close",
            "fresh ToF frame and a masked zone at or below stop_mm",
            "forward component withheld until release_hold_ms",
            "MOTION tof_fresh/tof_blocked flags",
            Reaction::Protective,
        ),
        (
            "action.setpoint_arbitration",
            "arbitrate console, radio and mission setpoints under operator consent",
            "at least one fresh authority",
            "applied throttle and steer in MOTION",
            "MOTION throttle, steer and authority bits",
            Reaction::Observe,
        ),
        (
            "action.speed_loop",
            "outer speed loop turning wheel-speed error into lean reference",
            "BALANCE with a fresh speed estimate",
            "reference_tilt_deg and wheel command in MOTION",
            "MOTION reference_tilt_deg, speed and tracking error",
            Reaction::Observe,
        ),
        (
            "action.balance_loop",
            "inner angle loop keeping the chassis upright",
            "BALANCE with fresh IMU sample",
            "wheel command keeping pitch inside the tilt guard",
            "MOTION pitch, pitch_rate and common command",
            Reaction::Observe,
        ),
        (
            "action.motion_recording",
            "bounded JSONL recording of 50 Hz MOTION frames and events",
            "operator-started recording session",
            "motion-run JSONL consumed by xbot-metrics",
            "recording status endpoint and file on disk",
            Reaction::Observe,
        ),
    ];
    items
        .iter()
        .map(
            |(id, summary, precondition, postcondition, observable, reaction)| {
                CatalogEntry::new(*id, Kind::Action, "docs/architecture.md", *summary)
                    .precondition(*precondition)
                    .postcondition(*postcondition)
                    .observable(*observable)
                    .reaction(*reaction)
            },
        )
        .collect()
}

fn monitors() -> Vec<CatalogEntry> {
    let items: &[(&str, &str, &str, Reaction)] = &[
        (
            "monitor.command_response_divergence",
            "sustained high throttle without the commanded wheel speed",
            "MOTION throttle, wheel speeds, currents and battery voltage",
            Reaction::Observe,
        ),
        (
            "monitor.oscillation",
            "periodic pitch oscillation while balancing",
            "MOTION pitch and pitch rate over one-second windows",
            Reaction::BoundedAdaptation,
        ),
        (
            "monitor.balance_hold",
            "chassis lean or pitch RMS during zero-command balance",
            "MOTION pitch, pitch rate, throttle and hold flags; HOLD_STATUS",
            Reaction::BoundedAdaptation,
        ),
        (
            "monitor.power_sag",
            "pack voltage sag during high current or high demand",
            "MOTION battery voltage, motor currents and throttle",
            Reaction::Protective,
        ),
        (
            "monitor.smoothness",
            "abrupt applied setpoint steps while balancing",
            "MOTION applied throttle and steer changes over time",
            Reaction::Observe,
        ),
        (
            "monitor.arm_refusal",
            "arm request refused by the safety gate",
            "console/mission rejected events and arm rejection codes",
            Reaction::Advise,
        ),
    ];
    items
        .iter()
        .map(|(id, summary, observable, reaction)| {
            CatalogEntry::new(*id, Kind::Monitor, "docs/diagnostics.md", *summary)
                .observable(*observable)
                .reaction(*reaction)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_covers_every_source_entity() {
        let catalog = build();
        for (tag, state) in (0u8..=7).filter_map(|tag| State::from_tag(tag).map(|s| (tag, s))) {
            let id = format!("state.{}", snake_case(&format!("{state:?}")));
            assert_eq!(
                catalog.get(&id).and_then(|entry| entry.code),
                Some(u32::from(tag)),
                "missing {id}"
            );
        }
        for index in 0u8..=8 {
            if let Some(fault) = FaultCode::from_index(index) {
                let id = format!("fault.{}", fault.label());
                let entry = catalog.get(&id).unwrap_or_else(|| panic!("missing {id}"));
                assert_eq!(entry.code, Some(u32::from(index)));
                assert_eq!(entry.reaction, Reaction::FaultOwned);
            }
        }
        assert!(catalog.by_kind(Kind::State).count() == 8);
        assert!(catalog.by_kind(Kind::Fault).count() >= 7);
        assert_eq!(
            catalog.by_kind(Kind::Frame).count(),
            protocol_constants(CORE_PROTOCOL_SRC, "TYPE_").len()
        );
        assert_eq!(
            catalog.by_kind(Kind::Flag).count(),
            protocol_constants(CORE_PROTOCOL_SRC, "MISSION_FLAG_").len()
        );
    }

    #[test]
    fn catalog_tracks_arm_refusals_and_errors() {
        let catalog = build();
        let refusals = enum_variants(CORE_ARM_SRC, "ArmRejection");
        assert!(refusals.len() >= 13);
        for variant in &refusals {
            let id = format!("refusal.arm.{}", snake_case(variant));
            let entry = catalog.get(&id).unwrap_or_else(|| panic!("missing {id}"));
            assert!(entry.code.is_some(), "{id} has no rejection code");
            assert!(!entry.summary.is_empty(), "{id} has no label");
        }
        let errors = enum_variants(CORE_ERROR_SRC, "CoreError");
        assert!(errors.len() >= 10);
        for variant in &errors {
            let id = format!("error.{}", snake_case(variant));
            assert!(catalog.get(&id).is_some(), "missing {id}");
        }
    }

    #[test]
    fn catalog_covers_every_parameter_and_has_declared_adaptable_set() {
        let catalog = build();
        let document: toml::Value = toml::from_str(ROBOT_TOML).expect("robot.toml parses");
        let mut leaves = BTreeMap::new();
        toml_leaves("", &document, &mut leaves);
        assert!(leaves.len() > 100, "expected the full robot.toml tree");
        for path in leaves.keys() {
            let id = format!("param.{path}");
            assert!(catalog.get(&id).is_some(), "missing {id}");
        }
        assert_eq!(
            catalog.by_kind(Kind::Parameter).count(),
            leaves.len(),
            "catalog has a parameter robot.toml does not define"
        );
        let adaptable: Vec<&str> = catalog
            .by_kind(Kind::Parameter)
            .filter(|entry| entry.adaptable)
            .map(|entry| entry.id.as_str())
            .collect();
        assert_eq!(adaptable, ADAPTABLE_PARAMETERS.to_vec());
        for id in ADAPTABLE_PARAMETERS {
            let entry = catalog.get(id).unwrap();
            assert_eq!(entry.reaction, Reaction::BoundedAdaptation);
        }
    }

    #[test]
    fn catalog_covers_console_verbs_and_http_routes() {
        let catalog = build();
        let verbs = console_verbs(CODEC_CONSOLE_SRC);
        assert!(verbs.len() >= 15);
        for verb in &verbs {
            let id = format!("cmd.console.{verb}");
            let entry = catalog.get(&id).unwrap_or_else(|| panic!("missing {id}"));
            assert_eq!(entry.kind, Kind::Command);
        }
        assert_eq!(
            catalog
                .by_kind(Kind::Command)
                .filter(|e| e.id.starts_with("cmd.console."))
                .count(),
            verbs.len()
        );

        let routes = http_routes(MISSION_SERVER_SRC);
        assert!(routes.len() >= 50, "expected the whole mission router");
        let catalog_routes: Vec<(String, String)> = catalog
            .by_kind(Kind::Command)
            .filter_map(|entry| entry.id.strip_prefix("cmd.http."))
            .map(|rest| {
                let (method, path) = rest.split_once('.').expect("method separator");
                (method.to_owned(), path.to_owned())
            })
            .collect();
        for route in &routes {
            assert!(
                catalog_routes.contains(route),
                "missing HTTP route {} {}",
                route.0,
                route.1
            );
        }
        assert_eq!(catalog_routes.len(), routes.len());
    }

    #[test]
    fn curated_contracts_reference_existing_entities() {
        let catalog = build();
        for contract in CONSOLE_CONTRACTS {
            let id = format!("cmd.console.{}", contract.verb);
            assert!(
                catalog.get(&id).is_some(),
                "curated console ID missing: {id}"
            );
        }
        for contract in HTTP_CONTRACTS {
            let id = format!("cmd.http.{}.{}", contract.method, contract.path);
            assert!(catalog.get(&id).is_some(), "curated HTTP ID missing: {id}");
        }
        for id in [
            "monitor.command_response_divergence",
            "monitor.oscillation",
            "monitor.balance_hold",
            "monitor.power_sag",
            "monitor.smoothness",
            "monitor.arm_refusal",
        ] {
            let entry = catalog.get(id).unwrap_or_else(|| panic!("missing {id}"));
            assert_eq!(entry.kind, Kind::Monitor);
        }
    }

    #[test]
    fn ids_are_unique_and_snake_case_survives_acronyms() {
        let catalog = build();
        assert_eq!(snake_case("EStop"), "e_stop");
        assert_eq!(snake_case("ImuTimeout"), "imu_timeout");
        let mut ids: Vec<&str> = catalog
            .entries
            .iter()
            .map(|entry| entry.id.as_str())
            .collect();
        ids.sort_unstable();
        let before = ids.len();
        ids.dedup();
        assert_eq!(ids.len(), before);
    }
}
