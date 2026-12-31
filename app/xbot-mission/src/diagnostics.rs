//! Observe-only live diagnostics over the 50 Hz `MOTION` stream.
//!
//! The monitors mirror the offline rules in `xbot-metrics` (`findings.rs`) with
//! the same catalog IDs, thresholds and evidence fields, but keep bounded
//! streaming state so a 50 Hz frame costs no unbounded memory. Nothing here
//! arms, clears faults, edits `robot.toml`, changes a setpoint or touches the
//! Pico safety state machine; findings are shown and logged for review only.

use std::collections::{BTreeMap, VecDeque};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use serde::Serialize;
use xbot_core::state::State;

use crate::protocol::{rejection_label, Motion};

/// Schema version carried on every diagnostic JSONL record.
pub const DIAGNOSTIC_LOG_VERSION: u32 = 1;

/// A motion stream older than this is shown as stale.
pub const LIVE_STALE_MS: u64 = 500;
/// Bounded in-memory finding history and event tail.
const RECENT_CAPACITY: usize = 50;
const EVENT_CAPACITY: usize = 100;
/// Bounded diagnostic JSONL file and queue. The previous file is kept as `.1`.
const DIAGNOSTIC_LOG_MAX_BYTES: u64 = 2 * 1024 * 1024;
const DIAGNOSTIC_LOG_QUEUE: usize = 256;
/// A grouped arm-refusal finding leaves the active panel after this long
/// without another refusal of the same reason.
pub const ARM_REFUSAL_ACTIVE_MS: u64 = 60_000;
/// Longest oscillation episode kept in memory before rolling into a new
/// finding; at 50 Hz this is one minute.
const MAX_OSCILLATION_EPISODE_SAMPLES: usize = 3_000;
/// Defensive bound for window buffers if timestamps repeat unexpectedly.
const MAX_WINDOW_SAMPLES: usize = 400;

// The offline monitors are the reference contract. Tests compare these values
// against `xbot-metrics` so the live and offline rules cannot drift silently.
pub const DRIVE_THROTTLE_MIN: f64 = 0.8;
pub const DRIVE_RESPONSE_RATIO_MAX: f64 = 0.5;
pub const DRIVE_MIN_SAMPLES: u64 = 50;

pub const WINDOW_MS: u64 = 1_000;
pub const WINDOW_MIN_SAMPLES: usize = 40;
pub const OSCILLATION_EPISODE_GAP_MS: u64 = 250;
pub const OSCILLATION_RMS_DEG: f64 = 0.75;
pub const OSCILLATION_MIN_HZ: f64 = 0.5;
pub const OSCILLATION_MAX_HZ: f64 = 12.0;

pub const HOLD_THROTTLE_MAX: f64 = 0.05;
pub const HOLD_MIN_SAMPLES: usize = 25;
pub const HOLD_RMS_DEG: f64 = 0.5;
pub const HOLD_MAX_PITCH_DEG: f64 = 2.0;

pub const POWER_WINDOW_MS: u64 = 2_000;
pub const POWER_SAG_V: f64 = 1.5;
pub const POWER_LOAD_CURRENT_A: f64 = 2.0;
pub const POWER_LOAD_THROTTLE: f64 = 0.5;

pub const SMOOTHNESS_MIN_STEP: f64 = 0.1;
pub const SMOOTHNESS_MAX_RATE_PER_S: f64 = 5.0;

pub const RULE_COMMAND_RESPONSE: &str = "monitor.command_response_divergence";
pub const RULE_OSCILLATION: &str = "monitor.oscillation";
pub const RULE_BALANCE_HOLD: &str = "monitor.balance_hold";
pub const RULE_POWER_SAG: &str = "monitor.power_sag";
pub const RULE_SMOOTHNESS: &str = "monitor.smoothness";
pub const RULE_ARM_REFUSAL: &str = "monitor.arm_refusal";

/// Catalog variant suffixes and firmware labels for arm refusals. Kept in one
/// table so a refusal reason always links to its `refusal.arm.*` catalog ID.
const REFUSALS: [(u8, &str, &str); 13] = [
    (1, "gains_absent", "balance gains are absent"),
    (2, "home_absent", "equilibrium pitch is not recorded"),
    (3, "not_armed", "state is not idle"),
    (4, "radio_armed", "radio already armed"),
    (5, "no_consent", "operator consent required"),
    (6, "imu_stale", "IMU data is stale"),
    (7, "mainboard_stale", "mainboard data is stale"),
    (8, "tilt_limit", "tilt limit exceeded"),
    (9, "mission_armed", "mission computer already armed"),
    (10, "console_armed", "console already armed"),
    (11, "sleeping", "sleep mode is active"),
    (12, "imu_uncalibrated", "IMU calibration is incomplete"),
    (13, "chassis_moving", "chassis is still moving"),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FindingSeverity {
    Info,
    Warn,
    /// Reserved for future rules; kept for schema parity with `xbot-metrics`.
    #[allow(dead_code)]
    Critical,
}

/// Typed rule evidence, serialized with the same shape as `xbot-metrics`.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(
    tag = "kind",
    rename_all = "snake_case",
    rename_all_fields = "camelCase"
)]
pub enum Evidence {
    CommandResponse {
        throttle_mean: f64,
        command_rpm_mean: f64,
        measured_rpm_mean: f64,
        tracking_error_rpm_mean: f64,
        response_ratio: Option<f64>,
        speed_change_rpm: f64,
        battery_min_v: f64,
        battery_sag_v: f64,
        max_abs_current_a: f64,
        full_scale_fraction: Option<f64>,
    },
    Oscillation {
        mean_pitch_deg: f64,
        rms_pitch_deg: f64,
        peak_to_peak_deg: f64,
        frequency_hz: f64,
        rms_pitch_rate_mrad_s: f64,
    },
    BalanceHold {
        mean_abs_pitch_deg: f64,
        max_abs_pitch_deg: f64,
        rms_pitch_deg: f64,
        rms_pitch_rate_mrad_s: f64,
    },
    PowerSag {
        battery_max_v: f64,
        battery_min_v: f64,
        sag_v: f64,
        max_abs_current_a: f64,
        mean_abs_throttle: f64,
    },
    Smoothness {
        abrupt_steps: u64,
        max_throttle_step: f64,
        max_throttle_rate_per_s: f64,
        max_steer_step: f64,
        max_steer_rate_per_s: f64,
    },
    ArmRefusal {
        reason: String,
        count: u64,
        first_ms: u64,
        last_ms: u64,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LiveFinding {
    pub id: u64,
    pub rule: String,
    pub severity: FindingSeverity,
    pub start_ms: u64,
    pub end_ms: u64,
    pub samples: u64,
    pub summary: String,
    pub related: Vec<String>,
    pub evidence: Evidence,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DiagnosticEvent {
    pub v: u32,
    pub seq: u64,
    pub at_ms: u64,
    pub kind: &'static str,
    pub event: &'static str,
    pub finding_id: u64,
    pub rule: String,
    pub severity: FindingSeverity,
    pub start_ms: u64,
    pub end_ms: u64,
    pub samples: u64,
    pub summary: String,
    pub related: Vec<String>,
    pub evidence: Evidence,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SeverityCounters {
    pub info: u64,
    pub warn: u64,
    pub critical: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DiagnosticCounters {
    pub samples: u64,
    pub findings_total: u64,
    pub by_rule: BTreeMap<String, u64>,
    pub by_severity: SeverityCounters,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ArmRefusalInfo {
    pub reason: String,
    pub catalog_id: Option<String>,
    pub at_ms: u64,
    pub age_ms: u64,
}

/// Host-side timing counters and the latest classified arm release. These are
/// counters, never safety inputs: they explain a stall after the fact.
#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RuntimeCounters {
    pub telemetry_gap_max_ms: u64,
    pub telemetry_gap_last_ms: u64,
    pub control_tick_gap_max_ms: u64,
    pub control_tick_gap_last_ms: u64,
    pub host_stalls: u64,
    pub last_host_stall_ms: u64,
    pub relocalize_attempts: u64,
    pub relocalize_last_ms: Option<u64>,
    pub relocalize_max_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ArmReleaseInfo {
    pub reason: String,
    /// `host_stall`, `link_pico`, `link`, `pico`, `operator`, `arm_gate`,
    /// `web` or `other`.
    pub cause: String,
    pub at_ms: u64,
    pub age_ms: u64,
    pub telemetry_gap_ms: u64,
    pub control_tick_gap_ms: u64,
}

#[derive(Clone, Debug)]
struct LastArmRelease {
    reason: String,
    cause: &'static str,
    at_ms: u64,
    telemetry_gap_ms: u64,
    control_tick_gap_ms: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DiagnosticLogInfo {
    pub enabled: bool,
    pub path: Option<String>,
    pub bytes: u64,
    pub written: u64,
    pub dropped: u64,
    pub last_error: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DiagnosticsInfo {
    /// `live`, `stale` or `off` for the 50 Hz motion stream.
    pub status: &'static str,
    pub sample_age_ms: Option<u64>,
    pub sample_rate_hz: f64,
    pub stale_after_ms: u64,
    pub counters: DiagnosticCounters,
    pub active: Vec<LiveFinding>,
    pub recent: Vec<LiveFinding>,
    pub arm_refusal: Option<ArmRefusalInfo>,
    pub arm_release: Option<ArmReleaseInfo>,
    pub runtime: RuntimeCounters,
    pub events: Vec<DiagnosticEvent>,
    pub log: DiagnosticLogInfo,
}

#[derive(Clone)]
pub struct Diagnostics {
    last_sample_at: Option<Instant>,
    recent_sample_uptimes: VecDeque<u64>,
    counters: DiagnosticCounters,
    active: Vec<ActiveFinding>,
    recent: VecDeque<LiveFinding>,
    events: VecDeque<DiagnosticEvent>,
    next_finding_id: u64,
    next_event_seq: u64,
    command_response: CommandResponseState,
    oscillation: OscillationState,
    balance_hold: BalanceHoldState,
    power_sag: PowerSagState,
    smoothness: SmoothnessState,
    refusals: ArmRefusalState,
    arm_release: Option<LastArmRelease>,
    log: DiagnosticLog,
}

impl Diagnostics {
    /// Creates the live engine with a bounded JSONL journal in `directory`.
    pub fn new(directory: impl AsRef<Path>) -> Self {
        Self::with_log(DiagnosticLog::new(
            directory.as_ref().join("diagnostics.jsonl"),
        ))
    }

    /// Creates the live engine without disk persistence (tests and inert use).
    pub fn in_memory() -> Self {
        Self::with_log(DiagnosticLog::in_memory())
    }

    fn with_log(log: DiagnosticLog) -> Self {
        Self {
            last_sample_at: None,
            recent_sample_uptimes: VecDeque::new(),
            counters: DiagnosticCounters::default(),
            active: Vec::new(),
            recent: VecDeque::new(),
            events: VecDeque::new(),
            next_finding_id: 1,
            next_event_seq: 1,
            command_response: CommandResponseState::default(),
            oscillation: OscillationState::default(),
            balance_hold: BalanceHoldState::default(),
            power_sag: PowerSagState::default(),
            smoothness: SmoothnessState::default(),
            refusals: ArmRefusalState::default(),
            arm_release: None,
            log,
        }
    }

    /// Consumes one decoded 50 Hz frame. Observe-only; never blocks on disk.
    pub fn observe_motion(&mut self, uptime_ms: u64, now: Instant, motion: Motion) {
        self.last_sample_at = Some(now);
        self.counters.samples = self.counters.samples.wrapping_add(1);
        self.recent_sample_uptimes.push_back(uptime_ms);
        while self.recent_sample_uptimes.len() > 2 {
            let Some(front) = self.recent_sample_uptimes.front().copied() else {
                break;
            };
            if uptime_ms.saturating_sub(front) <= 2_000 {
                break;
            }
            self.recent_sample_uptimes.pop_front();
        }
        self.recent_sample_uptimes.truncate(MAX_WINDOW_SAMPLES);

        let mut out = Vec::new();
        self.expire_refusals(uptime_ms, &mut out);
        let sample = FrameSample::from_motion(uptime_ms, &motion);
        let drive_limit = f64::from(crate::state::DRIVE_SPEED_LIMIT_RPM);
        self.observe_command_response(&sample, drive_limit, &mut out);
        self.observe_oscillation(&sample, &mut out);
        self.observe_balance_hold(&sample, &mut out);
        self.observe_power_sag(&sample, &mut out);
        self.observe_smoothness(&sample, &mut out);
        self.apply(out);
    }

    /// Consumes one mission event, looking only for arm-gate refusals.
    pub fn observe_event(&mut self, uptime_ms: u64, _level: &str, text: &str) {
        if !is_arm_refusal_event(text) {
            return;
        }
        let (reason, catalog_id) = classify_refusal(text);
        let mut out = Vec::new();
        self.expire_refusals(uptime_ms, &mut out);
        let group_key = reason.to_ascii_lowercase();
        let group = self
            .refusals
            .groups
            .entry(group_key.clone())
            .or_insert_with(|| ArmRefusalGroup {
                reason: reason.clone(),
                related: catalog_id.clone(),
                count: 0,
                first_ms: uptime_ms,
                last_ms: uptime_ms,
            });
        group.count = group.count.saturating_add(1);
        group.last_ms = uptime_ms;
        if group.related.is_none() && catalog_id.is_some() {
            group.related = catalog_id.clone();
        }
        let draft = refusal_draft(&group_key, group);
        self.refusals.last_refusal = Some(LastRefusal {
            reason: group.reason.clone(),
            related: group.related.clone(),
            at_ms: uptime_ms,
        });
        out.push(Emission::Upsert(draft));
        self.apply(out);
    }

    /// Records the latest arm release with its timing-based cause.
    pub fn observe_arm_release(
        &mut self,
        uptime_ms: u64,
        reason: &str,
        cause: &'static str,
        telemetry_gap_ms: u64,
        control_tick_gap_ms: u64,
    ) {
        self.arm_release = Some(LastArmRelease {
            reason: reason.to_owned(),
            cause,
            at_ms: uptime_ms,
            telemetry_gap_ms,
            control_tick_gap_ms,
        });
    }

    /// Builds the read-only diagnostics snapshot served in `/api/state` and
    /// `/api/diagnostics`.
    pub fn info(&self, now: Instant, uptime_ms: u64) -> DiagnosticsInfo {
        self.info_with_runtime(now, uptime_ms, RuntimeCounters::default())
    }

    /// Same as [`Diagnostics::info`], including host timing counters supplied
    /// by the caller that owns the serial link and control tick.
    pub fn info_with_runtime(
        &self,
        now: Instant,
        uptime_ms: u64,
        runtime: RuntimeCounters,
    ) -> DiagnosticsInfo {
        let sample_age_ms = self
            .last_sample_at
            .map(|at| now.saturating_duration_since(at).as_millis() as u64);
        let status = match sample_age_ms {
            None => "off",
            Some(age) if age <= LIVE_STALE_MS => "live",
            Some(_) => "stale",
        };
        let sample_rate_hz = if status == "live" {
            self.sample_rate_hz()
        } else {
            0.0
        };
        let mut active: Vec<LiveFinding> = self
            .active
            .iter()
            .filter(|entry| {
                if entry.finding.rule != RULE_ARM_REFUSAL {
                    return true;
                }
                match &entry.finding.evidence {
                    Evidence::ArmRefusal { last_ms, .. } => {
                        uptime_ms.saturating_sub(*last_ms) <= ARM_REFUSAL_ACTIVE_MS
                    }
                    _ => true,
                }
            })
            .map(|entry| entry.finding.clone())
            .collect();
        active.sort_by(|left, right| {
            right
                .severity
                .cmp(&left.severity)
                .then_with(|| left.rule.cmp(&right.rule))
                .then_with(|| left.start_ms.cmp(&right.start_ms))
        });
        let recent = self.recent.iter().rev().cloned().collect();
        let events = self.events.iter().rev().cloned().collect();
        let arm_refusal = self
            .refusals
            .last_refusal
            .as_ref()
            .map(|last| ArmRefusalInfo {
                reason: last.reason.clone(),
                catalog_id: last.related.clone(),
                at_ms: last.at_ms,
                age_ms: uptime_ms.saturating_sub(last.at_ms),
            });
        let arm_release = self.arm_release.as_ref().map(|last| ArmReleaseInfo {
            reason: last.reason.clone(),
            cause: last.cause.to_owned(),
            at_ms: last.at_ms,
            age_ms: uptime_ms.saturating_sub(last.at_ms),
            telemetry_gap_ms: last.telemetry_gap_ms,
            control_tick_gap_ms: last.control_tick_gap_ms,
        });
        DiagnosticsInfo {
            status,
            sample_age_ms,
            sample_rate_hz,
            stale_after_ms: LIVE_STALE_MS,
            counters: self.counters.clone(),
            active,
            recent,
            arm_refusal,
            arm_release,
            runtime,
            events,
            log: self.log.info(),
        }
    }

    fn sample_rate_hz(&self) -> f64 {
        let Some(first) = self.recent_sample_uptimes.front().copied() else {
            return 0.0;
        };
        let Some(last) = self.recent_sample_uptimes.back().copied() else {
            return 0.0;
        };
        if last <= first || self.recent_sample_uptimes.len() < 2 {
            return 0.0;
        }
        let seconds = (last - first) as f64 / 1_000.0;
        ((self.recent_sample_uptimes.len() - 1) as f64 / seconds * 10.0).round() / 10.0
    }

    fn apply(&mut self, emissions: Vec<Emission>) {
        for emission in emissions {
            match emission {
                Emission::Upsert(draft) => self.upsert(draft),
                Emission::Resolve { key, at_ms } => self.resolve(&key, at_ms),
            }
        }
    }

    fn upsert(&mut self, draft: FindingDraft) {
        if let Some(existing) = self.active.iter_mut().find(|entry| entry.key == draft.key) {
            existing.finding.rule = draft.rule.to_owned();
            existing.finding.severity = draft.severity;
            existing.finding.start_ms = draft.start_ms;
            existing.finding.end_ms = draft.end_ms;
            existing.finding.samples = draft.samples;
            existing.finding.summary = draft.summary;
            existing.finding.related = draft.related;
            existing.finding.evidence = draft.evidence;
            return;
        }
        let id = self.next_finding_id;
        self.next_finding_id = self.next_finding_id.wrapping_add(1);
        let finding = LiveFinding {
            id,
            rule: draft.rule.to_owned(),
            severity: draft.severity,
            start_ms: draft.start_ms,
            end_ms: draft.end_ms,
            samples: draft.samples,
            summary: draft.summary,
            related: draft.related,
            evidence: draft.evidence,
        };
        self.counters.findings_total = self.counters.findings_total.wrapping_add(1);
        *self
            .counters
            .by_rule
            .entry(finding.rule.clone())
            .or_insert(0) += 1;
        match finding.severity {
            FindingSeverity::Info => self.counters.by_severity.info += 1,
            FindingSeverity::Warn => self.counters.by_severity.warn += 1,
            FindingSeverity::Critical => self.counters.by_severity.critical += 1,
        }
        self.push_event("started", finding.end_ms, &finding);
        self.active.push(ActiveFinding {
            key: draft.key,
            finding,
        });
    }

    fn resolve(&mut self, key: &str, at_ms: u64) {
        let Some(index) = self.active.iter().position(|entry| entry.key == key) else {
            return;
        };
        let entry = self.active.remove(index);
        self.push_event("resolved", at_ms, &entry.finding);
        if self.recent.len() >= RECENT_CAPACITY {
            self.recent.pop_front();
        }
        self.recent.push_back(entry.finding);
    }

    fn push_event(&mut self, event: &'static str, at_ms: u64, finding: &LiveFinding) {
        let record = DiagnosticEvent {
            v: DIAGNOSTIC_LOG_VERSION,
            seq: self.next_event_seq,
            at_ms,
            kind: "finding",
            event,
            finding_id: finding.id,
            rule: finding.rule.clone(),
            severity: finding.severity,
            start_ms: finding.start_ms,
            end_ms: finding.end_ms,
            samples: finding.samples,
            summary: finding.summary.clone(),
            related: finding.related.clone(),
            evidence: finding.evidence.clone(),
        };
        self.next_event_seq = self.next_event_seq.wrapping_add(1);
        if self.events.len() >= EVENT_CAPACITY {
            self.events.pop_front();
        }
        self.events.push_back(record.clone());
        self.log.send(record);
    }

    fn observe_command_response(
        &mut self,
        sample: &FrameSample,
        limit: f64,
        out: &mut Vec<Emission>,
    ) {
        let qualifies = limit > 0.0
            && sample.balancing()
            && sample.feedback_valid()
            && sample.throttle.abs() >= DRIVE_THROTTLE_MIN
            && {
                let command = sample.throttle * limit;
                if command > 0.0 {
                    sample.forward_rpm() < DRIVE_RESPONSE_RATIO_MAX * command
                } else {
                    sample.forward_rpm() > DRIVE_RESPONSE_RATIO_MAX * command
                }
            };
        if !qualifies {
            if self.command_response.active {
                out.push(Emission::Resolve {
                    key: RULE_COMMAND_RESPONSE.to_owned(),
                    at_ms: sample.uptime_ms,
                });
            }
            self.command_response = CommandResponseState::default();
            return;
        }
        let state = &mut self.command_response;
        if !state.started {
            state.started = true;
            state.first_ms = sample.uptime_ms;
            state.battery_max = sample.battery_v;
            state.battery_min = sample.battery_v;
            state.first_measured = sample.forward_rpm();
        }
        let command = sample.throttle * limit;
        let measured = sample.forward_rpm();
        state.samples += 1;
        state.last_ms = sample.uptime_ms;
        state.throttle_sum += sample.throttle;
        state.command_sum += command;
        state.measured_sum += measured;
        state.error_sum += measured - command;
        state.battery_max = state.battery_max.max(sample.battery_v);
        state.battery_min = state.battery_min.min(sample.battery_v);
        state.max_current = state.max_current.max(sample.max_abs_current());
        if sample.wheel_left.abs() >= 950.0 || sample.wheel_right.abs() >= 950.0 {
            state.saturated += 1;
        }
        state.last_measured = measured;
        if state.samples < DRIVE_MIN_SAMPLES {
            return;
        }
        state.active = true;
        let samples = state.samples as f64;
        let throttle_mean = state.throttle_sum / samples;
        let command_mean = state.command_sum / samples;
        let measured_mean = state.measured_sum / samples;
        let speed_change = state.last_measured - state.first_measured;
        let direction = if command_mean >= 0.0 {
            "forward"
        } else {
            "reverse"
        };
        let trend = if speed_change < -1.0 {
            format!("; speed fell by {:.1} rpm", -speed_change)
        } else if speed_change > 1.0 {
            format!("; speed rose by {:.1} rpm", speed_change)
        } else {
            String::new()
        };
        let response_ratio = if command_mean.abs() > 1e-6 {
            Some(round(measured_mean / command_mean))
        } else {
            None
        };
        out.push(Emission::Upsert(FindingDraft {
            key: RULE_COMMAND_RESPONSE.to_owned(),
            rule: RULE_COMMAND_RESPONSE,
            severity: FindingSeverity::Warn,
            start_ms: state.first_ms,
            end_ms: state.last_ms,
            samples: state.samples,
            summary: format!(
                "{direction} throttle {:.2} commanded {:.1} rpm but measured {:.1} rpm for {} samples{trend}",
                throttle_mean, command_mean, measured_mean, state.samples
            ),
            related: vec![
                "state.balance".to_owned(),
                "action.speed_loop".to_owned(),
                "param.control.drive_speed_limit_rpm".to_owned(),
            ],
            evidence: Evidence::CommandResponse {
                throttle_mean: round(throttle_mean),
                command_rpm_mean: round(command_mean),
                measured_rpm_mean: round(measured_mean),
                tracking_error_rpm_mean: round(state.error_sum / samples),
                response_ratio,
                speed_change_rpm: round(speed_change),
                battery_min_v: round(state.battery_min),
                battery_sag_v: round(state.battery_max - state.battery_min),
                max_abs_current_a: round(state.max_current),
                full_scale_fraction: Some(round(state.saturated as f64 / samples)),
            },
        }));
    }

    fn observe_oscillation(&mut self, sample: &FrameSample, out: &mut Vec<Emission>) {
        let qualifies = sample.balancing() && sample.imu_valid();
        if !qualifies {
            if !self.oscillation.window.is_empty() {
                self.close_oscillation_window(out);
            }
            if self.oscillation.episode_active {
                out.push(Emission::Resolve {
                    key: RULE_OSCILLATION.to_owned(),
                    at_ms: sample.uptime_ms,
                });
                self.oscillation.episode_active = false;
                self.oscillation.episode.clear();
            }
            return;
        }
        let osc_sample = OscSample {
            uptime_ms: sample.uptime_ms,
            pitch: sample.pitch_deg,
            pitch_rate: sample.pitch_rate_mrad_s,
        };
        let close_window = match self.oscillation.window.first() {
            Some(first) => {
                sample.uptime_ms.saturating_sub(first.uptime_ms) >= WINDOW_MS
                    || self.oscillation.window.len() >= MAX_WINDOW_SAMPLES
            }
            None => false,
        };
        if close_window {
            self.close_oscillation_window(out);
        }
        self.oscillation.window.push(osc_sample);
    }

    fn close_oscillation_window(&mut self, out: &mut Vec<Emission>) {
        let window = std::mem::take(&mut self.oscillation.window);
        if window.is_empty() {
            return;
        }
        let flagged = window.len() >= WINDOW_MIN_SAMPLES
            && oscillation_stats(&window).is_some_and(|stats| {
                stats.rms >= OSCILLATION_RMS_DEG
                    && (OSCILLATION_MIN_HZ..=OSCILLATION_MAX_HZ).contains(&stats.frequency)
            });
        if !flagged {
            if self.oscillation.episode_active {
                out.push(Emission::Resolve {
                    key: RULE_OSCILLATION.to_owned(),
                    at_ms: window.last().map_or(0, |sample| sample.uptime_ms),
                });
                self.oscillation.episode_active = false;
                self.oscillation.episode.clear();
            }
            return;
        }
        let first_ms = window.first().map_or(0, |sample| sample.uptime_ms);
        let episode_last = self
            .oscillation
            .episode
            .last()
            .map(|sample| sample.uptime_ms);
        let gap = episode_last.map_or(u64::MAX, |last| first_ms.saturating_sub(last));
        let exceeds_cap =
            self.oscillation.episode.len() + window.len() > MAX_OSCILLATION_EPISODE_SAMPLES;
        if self.oscillation.episode_active && (gap > OSCILLATION_EPISODE_GAP_MS || exceeds_cap) {
            out.push(Emission::Resolve {
                key: RULE_OSCILLATION.to_owned(),
                at_ms: episode_last.unwrap_or(first_ms),
            });
            self.oscillation.episode.clear();
            self.oscillation.episode_active = false;
        }
        if !self.oscillation.episode_active {
            self.oscillation.episode.clear();
            self.oscillation.episode_active = true;
        }
        self.oscillation.episode.extend_from_slice(&window);
        let Some(stats) = oscillation_stats(&self.oscillation.episode) else {
            return;
        };
        let episode = &self.oscillation.episode;
        let start_ms = episode.first().map_or(first_ms, |sample| sample.uptime_ms);
        let end_ms = episode.last().map_or(start_ms, |sample| sample.uptime_ms);
        let duration_ms = end_ms.saturating_sub(start_ms);
        let pitch_rates: Vec<f64> = episode.iter().map(|sample| sample.pitch_rate).collect();
        out.push(Emission::Upsert(FindingDraft {
            key: RULE_OSCILLATION.to_owned(),
            rule: RULE_OSCILLATION,
            severity: FindingSeverity::Warn,
            start_ms,
            end_ms,
            samples: episode.len() as u64,
            summary: format!(
                "pitch oscillates at {:.1} Hz with {:.2} deg RMS ({:.2} deg peak-to-peak) over {:.1} s",
                stats.frequency,
                stats.rms,
                stats.peak_to_peak,
                duration_ms as f64 / 1000.0
            ),
            related: vec![
                "state.balance".to_owned(),
                "action.balance_loop".to_owned(),
            ],
            evidence: Evidence::Oscillation {
                mean_pitch_deg: round(stats.mean),
                rms_pitch_deg: round(stats.rms),
                peak_to_peak_deg: round(stats.peak_to_peak),
                frequency_hz: round(stats.frequency),
                rms_pitch_rate_mrad_s: round(rms(&pitch_rates)),
            },
        }));
    }

    fn observe_balance_hold(&mut self, sample: &FrameSample, out: &mut Vec<Emission>) {
        let qualifies = sample.balancing()
            && sample.imu_valid()
            && sample.feedback_valid()
            && sample.throttle.abs() <= HOLD_THROTTLE_MAX;
        if !qualifies {
            if self.balance_hold.published {
                out.push(Emission::Resolve {
                    key: RULE_BALANCE_HOLD.to_owned(),
                    at_ms: sample.uptime_ms,
                });
            }
            self.balance_hold = BalanceHoldState::default();
            return;
        }
        let state = &mut self.balance_hold;
        if !state.started {
            state.started = true;
            state.first_ms = sample.uptime_ms;
        }
        state.samples += 1;
        state.last_ms = sample.uptime_ms;
        state.pitch_abs_sum += sample.pitch_deg.abs();
        state.pitch_sq_sum += sample.pitch_deg * sample.pitch_deg;
        state.rate_sq_sum += sample.pitch_rate_mrad_s * sample.pitch_rate_mrad_s;
        state.max_abs = state.max_abs.max(sample.pitch_deg.abs());
        if state.samples < HOLD_MIN_SAMPLES as u64 {
            return;
        }
        let samples = state.samples as f64;
        let pitch_rms = (state.pitch_sq_sum / samples).sqrt();
        let flagged = pitch_rms >= HOLD_RMS_DEG || state.max_abs >= HOLD_MAX_PITCH_DEG;
        if !flagged {
            if state.published {
                state.published = false;
                out.push(Emission::Resolve {
                    key: RULE_BALANCE_HOLD.to_owned(),
                    at_ms: sample.uptime_ms,
                });
            }
            return;
        }
        state.published = true;
        out.push(Emission::Upsert(FindingDraft {
            key: RULE_BALANCE_HOLD.to_owned(),
            rule: RULE_BALANCE_HOLD,
            severity: FindingSeverity::Warn,
            start_ms: state.first_ms,
            end_ms: state.last_ms,
            samples: state.samples,
            summary: format!(
                "zero-command hold pitch RMS {:.2} deg, peak {:.2} deg over {} samples",
                pitch_rms, state.max_abs, state.samples
            ),
            related: vec![
                "action.zero_command_hold".to_owned(),
                "action.auto_home".to_owned(),
                "param.control.pitch_trim_deg".to_owned(),
            ],
            evidence: Evidence::BalanceHold {
                mean_abs_pitch_deg: round(state.pitch_abs_sum / samples),
                max_abs_pitch_deg: round(state.max_abs),
                rms_pitch_deg: round(pitch_rms),
                rms_pitch_rate_mrad_s: round((state.rate_sq_sum / samples).sqrt()),
            },
        }));
    }

    fn observe_power_sag(&mut self, sample: &FrameSample, out: &mut Vec<Emission>) {
        let qualifies = sample.balancing() && sample.feedback_valid();
        if !qualifies {
            self.close_power_window(out);
            if self.power_sag.active {
                out.push(Emission::Resolve {
                    key: RULE_POWER_SAG.to_owned(),
                    at_ms: sample.uptime_ms,
                });
                self.power_sag.active = false;
            }
            return;
        }
        let close_window = match self.power_sag.window.first() {
            Some(first) => {
                sample.uptime_ms.saturating_sub(first.uptime_ms) >= POWER_WINDOW_MS
                    || self.power_sag.window.len() >= MAX_WINDOW_SAMPLES
            }
            None => false,
        };
        if close_window {
            self.close_power_window(out);
        }
        self.power_sag.window.push(SagSample {
            uptime_ms: sample.uptime_ms,
            battery_v: sample.battery_v,
            throttle_abs: sample.throttle.abs(),
            current_abs: sample.max_abs_current(),
        });
    }

    fn close_power_window(&mut self, out: &mut Vec<Emission>) {
        let window = std::mem::take(&mut self.power_sag.window);
        if window.is_empty() {
            return;
        }
        let end_ms = window.last().map_or(0, |sample| sample.uptime_ms);
        let flagged = if window.len() < WINDOW_MIN_SAMPLES {
            false
        } else {
            let battery_max = window
                .iter()
                .map(|sample| sample.battery_v)
                .fold(f64::NEG_INFINITY, f64::max);
            let battery_min = window
                .iter()
                .map(|sample| sample.battery_v)
                .fold(f64::INFINITY, f64::min);
            let sag = battery_max - battery_min;
            let max_current = window
                .iter()
                .map(|sample| sample.current_abs)
                .fold(0.0_f64, f64::max);
            let mean_abs_throttle = mean(
                &window
                    .iter()
                    .map(|sample| sample.throttle_abs)
                    .collect::<Vec<_>>(),
            );
            if sag >= POWER_SAG_V
                && (max_current >= POWER_LOAD_CURRENT_A || mean_abs_throttle >= POWER_LOAD_THROTTLE)
            {
                if self.power_sag.active {
                    out.push(Emission::Resolve {
                        key: RULE_POWER_SAG.to_owned(),
                        at_ms: end_ms,
                    });
                }
                let start_ms = window.first().map_or(0, |sample| sample.uptime_ms);
                self.power_sag.active = true;
                out.push(Emission::Upsert(FindingDraft {
                    key: RULE_POWER_SAG.to_owned(),
                    rule: RULE_POWER_SAG,
                    severity: FindingSeverity::Warn,
                    start_ms,
                    end_ms,
                    samples: window.len() as u64,
                    summary: format!(
                        "battery sagged {:.2} V ({:.2} V to {:.2} V) with up to {:.1} A",
                        sag, battery_max, battery_min, max_current
                    ),
                    related: vec![
                        "state.balance".to_owned(),
                        "param.voltage.warn_v".to_owned(),
                        "link.mainboard".to_owned(),
                    ],
                    evidence: Evidence::PowerSag {
                        battery_max_v: round(battery_max),
                        battery_min_v: round(battery_min),
                        sag_v: round(sag),
                        max_abs_current_a: round(max_current),
                        mean_abs_throttle: round(mean_abs_throttle),
                    },
                }));
                true
            } else {
                false
            }
        };
        if !flagged && self.power_sag.active {
            out.push(Emission::Resolve {
                key: RULE_POWER_SAG.to_owned(),
                at_ms: end_ms,
            });
            self.power_sag.active = false;
        }
    }

    fn observe_smoothness(&mut self, sample: &FrameSample, out: &mut Vec<Emission>) {
        let qualifies = sample.balancing() && sample.feedback_valid();
        if !qualifies {
            if self.smoothness.abrupt > 0 {
                out.push(Emission::Resolve {
                    key: RULE_SMOOTHNESS.to_owned(),
                    at_ms: sample.uptime_ms,
                });
            }
            self.smoothness = SmoothnessState::default();
            return;
        }
        let state = &mut self.smoothness;
        let index = state.frames_seen;
        let mut dirty = false;
        if let Some(previous) = state.previous {
            let dt_ms = sample.uptime_ms.saturating_sub(previous.uptime_ms);
            if dt_ms > 0 && dt_ms <= 500 {
                let dt_s = dt_ms as f64 / 1000.0;
                let throttle_step = (sample.throttle - previous.throttle).abs();
                let steer_step = (sample.steer - previous.steer).abs();
                let throttle_rate = throttle_step / dt_s;
                let steer_rate = steer_step / dt_s;
                let old = (
                    state.max_throttle_step,
                    state.max_throttle_rate,
                    state.max_steer_step,
                    state.max_steer_rate,
                );
                state.max_throttle_step = state.max_throttle_step.max(throttle_step);
                state.max_steer_step = state.max_steer_step.max(steer_step);
                state.max_throttle_rate = state.max_throttle_rate.max(throttle_rate);
                state.max_steer_rate = state.max_steer_rate.max(steer_rate);
                if old
                    != (
                        state.max_throttle_step,
                        state.max_throttle_rate,
                        state.max_steer_step,
                        state.max_steer_rate,
                    )
                {
                    dirty = true;
                }
                let abrupt_throttle = throttle_step >= SMOOTHNESS_MIN_STEP
                    && throttle_rate >= SMOOTHNESS_MAX_RATE_PER_S;
                let abrupt_steer =
                    steer_step >= SMOOTHNESS_MIN_STEP && steer_rate >= SMOOTHNESS_MAX_RATE_PER_S;
                if abrupt_throttle || abrupt_steer {
                    state.abrupt += 1;
                    if state.first_index.is_none() {
                        state.first_index = Some(index.saturating_sub(1));
                        state.first_ms = previous.uptime_ms;
                    }
                    state.last_index = index;
                    state.last_ms = sample.uptime_ms;
                    dirty = true;
                }
            }
        }
        state.frames_seen += 1;
        state.previous = Some(*sample);
        if state.abrupt == 0 || !dirty {
            return;
        }
        let Some(first_index) = state.first_index else {
            return;
        };
        let samples = state.last_index.saturating_sub(first_index) + 1;
        out.push(Emission::Upsert(FindingDraft {
            key: RULE_SMOOTHNESS.to_owned(),
            rule: RULE_SMOOTHNESS,
            severity: FindingSeverity::Warn,
            start_ms: state.first_ms,
            end_ms: state.last_ms,
            samples,
            summary: format!(
                "{} abrupt setpoint step(s); max throttle rate {:.1}/s, steer rate {:.1}/s",
                state.abrupt, state.max_throttle_rate, state.max_steer_rate
            ),
            related: vec![
                "cmd.console.SET".to_owned(),
                "cmd.http.post./api/tick".to_owned(),
                "param.mapping.max_rate_per_s".to_owned(),
            ],
            evidence: Evidence::Smoothness {
                abrupt_steps: state.abrupt,
                max_throttle_step: round(state.max_throttle_step),
                max_throttle_rate_per_s: round(state.max_throttle_rate),
                max_steer_step: round(state.max_steer_step),
                max_steer_rate_per_s: round(state.max_steer_rate),
            },
        }));
    }

    fn expire_refusals(&mut self, uptime_ms: u64, out: &mut Vec<Emission>) {
        let expired: Vec<String> = self
            .refusals
            .groups
            .iter()
            .filter(|(_, group)| uptime_ms.saturating_sub(group.last_ms) > ARM_REFUSAL_ACTIVE_MS)
            .map(|(key, _)| key.clone())
            .collect();
        for key in expired {
            self.refusals.groups.remove(&key);
            out.push(Emission::Resolve {
                key: format!("{RULE_ARM_REFUSAL}:{key}"),
                at_ms: uptime_ms,
            });
        }
    }
}

#[derive(Clone)]
struct ActiveFinding {
    key: String,
    finding: LiveFinding,
}

struct FindingDraft {
    key: String,
    rule: &'static str,
    severity: FindingSeverity,
    start_ms: u64,
    end_ms: u64,
    samples: u64,
    summary: String,
    related: Vec<String>,
    evidence: Evidence,
}

enum Emission {
    Upsert(FindingDraft),
    Resolve { key: String, at_ms: u64 },
}

#[derive(Clone, Copy)]
struct FrameSample {
    uptime_ms: u64,
    state: u8,
    imu_present: bool,
    imu_fresh: bool,
    feedback_present: bool,
    feedback_fresh: bool,
    pitch_deg: f64,
    pitch_rate_mrad_s: f64,
    speed_l_rpm: f64,
    speed_r_rpm: f64,
    current_r_a: f64,
    current_l_a: f64,
    battery_v: f64,
    throttle: f64,
    steer: f64,
    wheel_left: f64,
    wheel_right: f64,
}

impl FrameSample {
    fn from_motion(uptime_ms: u64, motion: &Motion) -> Self {
        Self {
            uptime_ms,
            state: motion.state,
            imu_present: motion.imu_present,
            imu_fresh: motion.imu_fresh,
            feedback_present: motion.feedback_present,
            feedback_fresh: motion.feedback_fresh,
            pitch_deg: f64::from(motion.pitch_deg),
            pitch_rate_mrad_s: f64::from(motion.pitch_rate_mrad_s),
            speed_l_rpm: f64::from(motion.speed_l_rpm),
            speed_r_rpm: f64::from(motion.speed_r_rpm),
            current_r_a: f64::from(motion.current_r_a),
            current_l_a: f64::from(motion.current_l_a),
            battery_v: f64::from(motion.battery_v),
            throttle: f64::from(motion.throttle),
            steer: f64::from(motion.steer),
            wheel_left: f64::from(motion.wheel_left),
            wheel_right: f64::from(motion.wheel_right),
        }
    }

    fn balancing(&self) -> bool {
        self.state == State::Balance.tag()
    }

    fn imu_valid(&self) -> bool {
        self.imu_present && self.imu_fresh
    }

    fn feedback_valid(&self) -> bool {
        self.feedback_present && self.feedback_fresh
    }

    fn forward_rpm(&self) -> f64 {
        0.5 * (self.speed_l_rpm - self.speed_r_rpm)
    }

    fn max_abs_current(&self) -> f64 {
        self.current_r_a.abs().max(self.current_l_a.abs())
    }
}

#[derive(Clone, Default)]
struct CommandResponseState {
    started: bool,
    active: bool,
    samples: u64,
    first_ms: u64,
    last_ms: u64,
    throttle_sum: f64,
    command_sum: f64,
    measured_sum: f64,
    error_sum: f64,
    battery_max: f64,
    battery_min: f64,
    max_current: f64,
    saturated: u64,
    first_measured: f64,
    last_measured: f64,
}

#[derive(Clone, Copy)]
struct OscSample {
    uptime_ms: u64,
    pitch: f64,
    pitch_rate: f64,
}

struct OscillationStats {
    mean: f64,
    rms: f64,
    peak_to_peak: f64,
    frequency: f64,
}

fn oscillation_stats(samples: &[OscSample]) -> Option<OscillationStats> {
    if samples.len() < 2 {
        return None;
    }
    let duration_ms = samples
        .last()?
        .uptime_ms
        .saturating_sub(samples.first()?.uptime_ms);
    if duration_ms == 0 {
        return None;
    }
    let pitches: Vec<f64> = samples.iter().map(|sample| sample.pitch).collect();
    let pitch_mean = mean(&pitches);
    let deviation: Vec<f64> = pitches.iter().map(|value| value - pitch_mean).collect();
    let peak_to_peak = pitches.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - pitches.iter().copied().fold(f64::INFINITY, f64::min);
    let mut crossings = Vec::new();
    for (index, pair) in deviation.windows(2).enumerate() {
        if pair[0] * pair[1] < 0.0 {
            let span = pair[0].abs() + pair[1].abs();
            crossings.push(index as f64 + pair[0].abs() / span);
        }
    }
    if crossings.len() < 2 {
        return None;
    }
    let half_period = crossings
        .windows(2)
        .map(|pair| pair[1] - pair[0])
        .sum::<f64>()
        / (crossings.len() - 1) as f64;
    if half_period <= 0.0 {
        return None;
    }
    let period_samples = 2.0 * half_period;
    let sample_rate = (pitches.len() - 1) as f64 / (duration_ms as f64 / 1000.0);
    Some(OscillationStats {
        mean: pitch_mean,
        rms: rms(&deviation),
        peak_to_peak,
        frequency: sample_rate / period_samples,
    })
}

#[derive(Clone, Default)]
struct OscillationState {
    window: Vec<OscSample>,
    episode: Vec<OscSample>,
    episode_active: bool,
}

#[derive(Clone, Default)]
struct BalanceHoldState {
    started: bool,
    published: bool,
    samples: u64,
    first_ms: u64,
    last_ms: u64,
    pitch_abs_sum: f64,
    pitch_sq_sum: f64,
    rate_sq_sum: f64,
    max_abs: f64,
}

#[derive(Clone, Copy)]
struct SagSample {
    uptime_ms: u64,
    battery_v: f64,
    throttle_abs: f64,
    current_abs: f64,
}

#[derive(Clone, Default)]
struct PowerSagState {
    window: Vec<SagSample>,
    active: bool,
}

#[derive(Clone, Default)]
struct SmoothnessState {
    previous: Option<FrameSample>,
    frames_seen: u64,
    abrupt: u64,
    first_index: Option<u64>,
    last_index: u64,
    first_ms: u64,
    last_ms: u64,
    max_throttle_step: f64,
    max_throttle_rate: f64,
    max_steer_step: f64,
    max_steer_rate: f64,
}

#[derive(Clone, Default)]
struct ArmRefusalState {
    groups: BTreeMap<String, ArmRefusalGroup>,
    last_refusal: Option<LastRefusal>,
}

#[derive(Clone)]
struct ArmRefusalGroup {
    reason: String,
    related: Option<String>,
    count: u64,
    first_ms: u64,
    last_ms: u64,
}

#[derive(Clone)]
struct LastRefusal {
    reason: String,
    related: Option<String>,
    at_ms: u64,
}

fn refusal_draft(key: &str, group: &ArmRefusalGroup) -> FindingDraft {
    let related: Vec<String> = group.related.iter().cloned().collect();
    let link = group
        .related
        .as_deref()
        .map(|id| format!(" ({id})"))
        .unwrap_or_default();
    FindingDraft {
        key: format!("{RULE_ARM_REFUSAL}:{key}"),
        rule: RULE_ARM_REFUSAL,
        severity: FindingSeverity::Info,
        start_ms: group.first_ms,
        end_ms: group.last_ms,
        samples: group.count,
        summary: format!("arm refused {}x: {}{link}", group.count, group.reason),
        related,
        evidence: Evidence::ArmRefusal {
            reason: group.reason.clone(),
            count: group.count,
            first_ms: group.first_ms,
            last_ms: group.last_ms,
        },
    }
}

fn is_arm_refusal_event(text: &str) -> bool {
    let lower = text.to_ascii_lowercase();
    // Same predicate as the offline monitor: a link or home-calibration
    // rejection must not masquerade as an ARM refusal.
    lower.contains("arm") && (lower.contains("reject") || lower.contains("refused"))
}

fn classify_refusal(text: &str) -> (String, Option<String>) {
    let lower = text.to_ascii_lowercase();
    for (code, variant, firmware_label) in REFUSALS {
        let firmware = firmware_label.to_ascii_lowercase();
        let protocol = rejection_label(code)
            .unwrap_or_default()
            .to_ascii_lowercase();
        let matched = (!firmware.is_empty() && lower.contains(&firmware))
            || (!protocol.is_empty() && protocol != "none" && lower.contains(&protocol));
        if matched {
            return (
                firmware_label.to_owned(),
                Some(format!("refusal.arm.{variant}")),
            );
        }
    }
    let extracted = if let Some(index) = lower.find("refused:") {
        text[index + "refused:".len()..].trim()
    } else if let Some(index) = lower.find("rejected:") {
        text[index + "rejected:".len()..].trim()
    } else if let Some(index) = lower.find("reject:") {
        text[index + "reject:".len()..].trim()
    } else {
        text.trim()
    };
    (extracted.to_ascii_lowercase(), None)
}

fn mean(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.iter().sum::<f64>() / values.len() as f64
}

fn rms(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    (values.iter().map(|value| value * value).sum::<f64>() / values.len() as f64).sqrt()
}

fn round(value: f64) -> f64 {
    (value * 1000.0).round() / 1000.0
}

// ------------------------------------------------------------ JSONL journal

#[derive(Clone)]
struct DiagnosticLog {
    shared: Option<Arc<DiagnosticLogShared>>,
}

struct DiagnosticLogShared {
    path: PathBuf,
    status: Arc<Mutex<DiagnosticLogStatus>>,
    sender: Mutex<Option<SyncSender<DiagnosticEvent>>>,
}

#[derive(Default)]
struct DiagnosticLogStatus {
    path: Option<String>,
    bytes: u64,
    written: u64,
    dropped: u64,
    last_error: Option<String>,
}

impl DiagnosticLog {
    fn in_memory() -> Self {
        Self { shared: None }
    }

    fn new(path: PathBuf) -> Self {
        let status = DiagnosticLogStatus {
            path: Some(path.display().to_string()),
            ..Default::default()
        };
        Self {
            shared: Some(Arc::new(DiagnosticLogShared {
                path,
                status: Arc::new(Mutex::new(status)),
                sender: Mutex::new(None),
            })),
        }
    }

    fn info(&self) -> DiagnosticLogInfo {
        let Some(shared) = &self.shared else {
            return DiagnosticLogInfo::default();
        };
        let status = shared.status.lock().expect("diagnostic log status lock");
        DiagnosticLogInfo {
            enabled: status.path.is_some(),
            path: status.path.clone(),
            bytes: status.bytes,
            written: status.written,
            dropped: status.dropped,
            last_error: status.last_error.clone(),
        }
    }

    fn send(&self, event: DiagnosticEvent) {
        let Some(shared) = &self.shared else {
            return;
        };
        let mut sender = shared.sender.lock().expect("diagnostic sender lock");
        if sender.is_none() {
            let (tx, rx) = mpsc::sync_channel(DIAGNOSTIC_LOG_QUEUE);
            let path = shared.path.clone();
            let status = shared.status.clone();
            let spawned = std::thread::Builder::new()
                .name("xbot-diagnostics-log".to_owned())
                .spawn(move || writer_loop(rx, path, status));
            match spawned {
                Ok(_) => *sender = Some(tx),
                Err(error) => {
                    let mut status = shared.status.lock().expect("diagnostic log status lock");
                    status.last_error =
                        Some(format!("cannot start diagnostic log writer: {error}"));
                    return;
                }
            }
        }
        let Some(tx) = sender.as_ref() else {
            return;
        };
        if tx.try_send(event).is_err() {
            let mut status = shared.status.lock().expect("diagnostic log status lock");
            status.dropped = status.dropped.saturating_add(1);
        }
    }
}

fn writer_loop(
    receiver: Receiver<DiagnosticEvent>,
    path: PathBuf,
    status: Arc<Mutex<DiagnosticLogStatus>>,
) {
    while let Ok(event) = receiver.recv() {
        let result = write_diagnostic_event(&path, &event);
        let mut guard = status.lock().expect("diagnostic log status lock");
        match result {
            Ok(bytes) => {
                guard.bytes = bytes;
                guard.written = guard.written.saturating_add(1);
                guard.last_error = None;
            }
            Err(error) => {
                guard.last_error = Some(error.to_string());
            }
        }
    }
}

fn write_diagnostic_event(path: &Path, event: &DiagnosticEvent) -> io::Result<u64> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    let line = serde_json::to_string(event).map_err(io::Error::other)?;
    append_log_line(path, DIAGNOSTIC_LOG_MAX_BYTES, &line)
}

/// Appends one JSON line, rotating to `<name>.1` once the bounded size is hit.
fn append_log_line(path: &Path, max_bytes: u64, line: &str) -> io::Result<u64> {
    let line_bytes = line.len() as u64 + 1;
    let existing = std::fs::metadata(path).map(|meta| meta.len()).unwrap_or(0);
    let mut size = existing;
    if existing > 0 && existing.saturating_add(line_bytes) > max_bytes {
        let mut rotated = path.as_os_str().to_os_string();
        rotated.push(".1");
        let rotated = PathBuf::from(rotated);
        let _ = std::fs::remove_file(&rotated);
        std::fs::rename(path, &rotated)?;
        size = 0;
    }
    let mut file = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)?;
    file.write_all(line.as_bytes())?;
    file.write_all(b"\n")?;
    Ok(size.saturating_add(line_bytes))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{Motion, AUTHORITY_MISSION};
    use std::time::Duration;

    fn motion(_at: u64) -> Motion {
        Motion {
            imu_present: true,
            imu_fresh: true,
            feedback_present: true,
            feedback_fresh: true,
            tof_fresh: false,
            tof_blocked: false,
            hold_active: false,
            state: State::Balance.tag(),
            authority: AUTHORITY_MISSION,
            profile: 1,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            pitch_rate_mrad_s: 0,
            roll_rate_mrad_s: 0,
            yaw_rate_mrad_s: 0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            current_r_a: 0.0,
            current_l_a: 0.0,
            battery_v: 40.0,
            tof_distance_mm: None,
            throttle: 0.0,
            steer: 0.0,
            reference_tilt_deg: 0.0,
            angle_integral: 0,
            common: 0,
            differential: 0,
            wheel_left: 0,
            wheel_right: 0,
            hold_offset_deg: 0.0,
            pos_r: 0,
            pos_l: 0,
            status_code: 0,
        }
    }

    fn feed(diag: &mut Diagnostics, start: Instant, uptime_ms: u64, motion: Motion) {
        diag.observe_motion(uptime_ms, start + Duration::from_millis(uptime_ms), motion);
    }

    #[test]
    fn thresholds_and_rule_ids_match_the_offline_contract() {
        use xbot_metrics::findings as offline;
        assert_eq!(DRIVE_THROTTLE_MIN, offline::DRIVE_THROTTLE_MIN);
        assert_eq!(DRIVE_RESPONSE_RATIO_MAX, offline::DRIVE_RESPONSE_RATIO_MAX);
        assert_eq!(DRIVE_MIN_SAMPLES, offline::DRIVE_MIN_SAMPLES);
        assert_eq!(WINDOW_MS, offline::WINDOW_MS);
        assert_eq!(WINDOW_MIN_SAMPLES, offline::WINDOW_MIN_SAMPLES);
        assert_eq!(
            OSCILLATION_EPISODE_GAP_MS,
            offline::OSCILLATION_EPISODE_GAP_MS
        );
        assert_eq!(OSCILLATION_RMS_DEG, offline::OSCILLATION_RMS_DEG);
        assert_eq!(OSCILLATION_MIN_HZ, offline::OSCILLATION_MIN_HZ);
        assert_eq!(OSCILLATION_MAX_HZ, offline::OSCILLATION_MAX_HZ);
        assert_eq!(HOLD_THROTTLE_MAX, offline::HOLD_THROTTLE_MAX);
        assert_eq!(HOLD_MIN_SAMPLES, offline::HOLD_MIN_SAMPLES);
        assert_eq!(HOLD_RMS_DEG, offline::HOLD_RMS_DEG);
        assert_eq!(HOLD_MAX_PITCH_DEG, offline::HOLD_MAX_PITCH_DEG);
        assert_eq!(POWER_WINDOW_MS, offline::POWER_WINDOW_MS);
        assert_eq!(POWER_SAG_V, offline::POWER_SAG_V);
        assert_eq!(POWER_LOAD_CURRENT_A, offline::POWER_LOAD_CURRENT_A);
        assert_eq!(POWER_LOAD_THROTTLE, offline::POWER_LOAD_THROTTLE);
        assert_eq!(SMOOTHNESS_MIN_STEP, offline::SMOOTHNESS_MIN_STEP);
        assert_eq!(
            SMOOTHNESS_MAX_RATE_PER_S,
            offline::SMOOTHNESS_MAX_RATE_PER_S
        );

        let catalog = xbot_metrics::catalog::build();
        for rule in [
            RULE_COMMAND_RESPONSE,
            RULE_OSCILLATION,
            RULE_BALANCE_HOLD,
            RULE_POWER_SAG,
            RULE_SMOOTHNESS,
            RULE_ARM_REFUSAL,
        ] {
            assert!(catalog.get(rule).is_some(), "missing catalog id {rule}");
        }
        for (_, variant, _) in REFUSALS {
            let id = format!("refusal.arm.{variant}");
            assert!(catalog.get(&id).is_some(), "missing catalog id {id}");
        }
    }

    #[test]
    fn status_moves_from_off_to_live_to_stale_with_sample_age_and_rate() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        let off = diag.info(started, 0);
        assert_eq!(off.status, "off");
        assert_eq!(off.sample_age_ms, None);
        assert_eq!(off.sample_rate_hz, 0.0);

        feed(&mut diag, started, 0, motion(0));
        feed(&mut diag, started, 20, motion(20));
        let live = diag.info(started + Duration::from_millis(25), 25);
        assert_eq!(live.status, "live");
        assert_eq!(live.sample_age_ms, Some(5));
        assert_eq!(live.sample_rate_hz, 50.0);
        assert_eq!(live.counters.samples, 2);

        let stale = diag.info(started + Duration::from_millis(800), 800);
        assert_eq!(stale.status, "stale");
        assert_eq!(stale.sample_age_ms, Some(780));
        assert_eq!(stale.sample_rate_hz, 0.0);
    }

    #[test]
    fn oscillation_windows_merge_into_one_active_episode_and_resolve() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        for index in 0..101u64 {
            let uptime_ms = index * 20;
            let t = uptime_ms as f64 / 1000.0;
            let mut sample = motion(uptime_ms);
            sample.pitch_deg = (2.0 * (std::f64::consts::TAU * 2.0 * t).sin()) as f32;
            sample.pitch_rate_mrad_s = 0;
            feed(&mut diag, started, uptime_ms, sample);
        }
        let info = diag.info(started + Duration::from_millis(2020), 2020);
        let oscillation: Vec<&LiveFinding> = info
            .active
            .iter()
            .filter(|finding| finding.rule == RULE_OSCILLATION)
            .collect();
        assert_eq!(oscillation.len(), 1, "{:?}", info.active);
        let finding = oscillation[0];
        assert_eq!(finding.severity, FindingSeverity::Warn);
        assert_eq!(finding.samples, 100);
        assert!(finding.summary.contains("Hz"), "{}", finding.summary);
        match &finding.evidence {
            Evidence::Oscillation {
                rms_pitch_deg,
                frequency_hz,
                ..
            } => {
                assert!(*rms_pitch_deg > 0.75);
                assert!((1.5..=2.5).contains(frequency_hz), "{frequency_hz}");
            }
            other => panic!("unexpected evidence {other:?}"),
        }
        assert_eq!(info.counters.by_rule[RULE_OSCILLATION], 1);
        let oscillation_events: Vec<&DiagnosticEvent> = info
            .events
            .iter()
            .filter(|event| event.rule == RULE_OSCILLATION)
            .collect();
        assert_eq!(oscillation_events.len(), 1);
        assert_eq!(oscillation_events[0].event, "started");

        let mut idle = motion(2020);
        idle.state = State::Idle.tag();
        feed(&mut diag, started, 2020, idle);
        let info = diag.info(started + Duration::from_millis(2040), 2040);
        assert!(info
            .active
            .iter()
            .all(|finding| finding.rule != RULE_OSCILLATION));
        assert!(info
            .recent
            .iter()
            .any(|finding| finding.rule == RULE_OSCILLATION));
        let oscillation_events: Vec<&DiagnosticEvent> = info
            .events
            .iter()
            .filter(|event| event.rule == RULE_OSCILLATION)
            .collect();
        assert_eq!(oscillation_events.len(), 2);
        assert_eq!(oscillation_events[0].event, "resolved");
    }

    #[test]
    fn command_response_divergence_tracks_sustained_shortfall() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        for index in 0..50u64 {
            let uptime_ms = index * 20;
            let mut sample = motion(uptime_ms);
            sample.throttle = 1.0;
            sample.speed_l_rpm = 5;
            sample.speed_r_rpm = -5;
            sample.battery_v = 38.0;
            feed(&mut diag, started, uptime_ms, sample);
        }
        let info = diag.info(started + Duration::from_millis(1000), 1000);
        let finding = info
            .active
            .iter()
            .find(|finding| finding.rule == RULE_COMMAND_RESPONSE)
            .expect("active command response finding");
        assert_eq!(finding.samples, 50);
        assert_eq!(finding.start_ms, 0);
        assert_eq!(finding.end_ms, 980);
        match &finding.evidence {
            Evidence::CommandResponse {
                command_rpm_mean,
                measured_rpm_mean,
                response_ratio,
                ..
            } => {
                assert!(
                    (*command_rpm_mean - f64::from(crate::state::DRIVE_SPEED_LIMIT_RPM)).abs()
                        < 1e-3
                );
                assert_eq!(*measured_rpm_mean, 5.0);
                assert!(*response_ratio < Some(0.5));
            }
            other => panic!("unexpected evidence {other:?}"),
        }

        let mut idle = motion(1000);
        idle.state = State::Idle.tag();
        feed(&mut diag, started, 1000, idle);
        let info = diag.info(started + Duration::from_millis(1000), 1000);
        assert!(info.active.is_empty());
        assert_eq!(info.recent[0].rule, RULE_COMMAND_RESPONSE);
    }

    #[test]
    fn balance_hold_flags_zero_command_lean_and_resolves() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        for index in 0..25u64 {
            let uptime_ms = index * 20;
            let mut sample = motion(uptime_ms);
            sample.pitch_deg = 3.0;
            sample.throttle = 0.0;
            feed(&mut diag, started, uptime_ms, sample);
        }
        let info = diag.info(started + Duration::from_millis(500), 500);
        let finding = info
            .active
            .iter()
            .find(|finding| finding.rule == RULE_BALANCE_HOLD)
            .expect("active balance hold finding");
        assert_eq!(finding.samples, 25);
        match &finding.evidence {
            Evidence::BalanceHold {
                rms_pitch_deg,
                max_abs_pitch_deg,
                ..
            } => {
                assert_eq!(*rms_pitch_deg, 3.0);
                assert_eq!(*max_abs_pitch_deg, 3.0);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
        let mut idle = motion(500);
        idle.state = State::Idle.tag();
        feed(&mut diag, started, 500, idle);
        let info = diag.info(started + Duration::from_millis(500), 500);
        assert!(info.active.is_empty());
        assert_eq!(info.recent[0].rule, RULE_BALANCE_HOLD);
    }

    #[test]
    fn power_sag_flags_a_load_window_and_smoothness_flags_abrupt_step() {
        let started = Instant::now();
        let mut sag = Diagnostics::in_memory();
        for index in 0..101u64 {
            let uptime_ms = index * 20;
            let mut sample = motion(uptime_ms);
            sample.battery_v = if index < 50 { 40.0 } else { 38.0 };
            sample.current_r_a = 5.0;
            feed(&mut sag, started, uptime_ms, sample);
        }
        let info = sag.info(started + Duration::from_millis(2020), 2020);
        let finding = info
            .active
            .iter()
            .find(|finding| finding.rule == RULE_POWER_SAG)
            .expect("active power sag finding");
        assert_eq!(finding.samples, 100);
        assert_eq!(finding.end_ms, 1980);
        match &finding.evidence {
            Evidence::PowerSag {
                battery_max_v,
                battery_min_v,
                sag_v,
                max_abs_current_a,
                ..
            } => {
                assert_eq!(*battery_max_v, 40.0);
                assert_eq!(*battery_min_v, 38.0);
                assert_eq!(*sag_v, 2.0);
                assert_eq!(*max_abs_current_a, 5.0);
            }
            other => panic!("unexpected evidence {other:?}"),
        }

        let mut smooth = Diagnostics::in_memory();
        let mut first = motion(0);
        first.throttle = 0.0;
        feed(&mut smooth, started, 0, first);
        let mut second = motion(20);
        second.throttle = 0.5;
        feed(&mut smooth, started, 20, second);
        let info = smooth.info(started + Duration::from_millis(20), 20);
        let finding = info
            .active
            .iter()
            .find(|finding| finding.rule == RULE_SMOOTHNESS)
            .expect("active smoothness finding");
        assert_eq!(finding.start_ms, 0);
        assert_eq!(finding.end_ms, 20);
        assert_eq!(finding.samples, 2);
        match &finding.evidence {
            Evidence::Smoothness {
                abrupt_steps,
                max_throttle_step,
                max_throttle_rate_per_s,
                ..
            } => {
                assert_eq!(*abrupt_steps, 1);
                assert_eq!(*max_throttle_step, 0.5);
                assert_eq!(*max_throttle_rate_per_s, 25.0);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn arm_refusal_groups_events_links_the_catalog_id_and_expires() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        diag.observe_event(
            100,
            "warn",
            "ARM refused: robot is not idle (press DISARM first)",
        );
        diag.observe_event(
            200,
            "warn",
            "ARM refused: robot is not idle (press DISARM first)",
        );
        let info = diag.info(started + Duration::from_millis(250), 250);
        let finding = info
            .active
            .iter()
            .find(|finding| finding.rule == RULE_ARM_REFUSAL)
            .expect("active refusal finding");
        assert_eq!(finding.severity, FindingSeverity::Info);
        assert_eq!(finding.related, vec!["refusal.arm.not_armed".to_owned()]);
        assert!(finding.summary.contains("2x"), "{}", finding.summary);
        let refusal = info.arm_refusal.expect("last refusal");
        assert_eq!(refusal.reason, "state is not idle");
        assert_eq!(refusal.catalog_id.as_deref(), Some("refusal.arm.not_armed"));
        assert_eq!(refusal.age_ms, 50);

        feed(
            &mut diag,
            started,
            ARM_REFUSAL_ACTIVE_MS + 500,
            motion(ARM_REFUSAL_ACTIVE_MS + 500),
        );
        let info = diag.info(started, ARM_REFUSAL_ACTIVE_MS + 500);
        assert!(info.active.is_empty());
        let recent = info
            .recent
            .iter()
            .find(|finding| finding.rule == RULE_ARM_REFUSAL)
            .expect("resolved refusal finding");
        match &recent.evidence {
            Evidence::ArmRefusal { count, .. } => assert_eq!(*count, 2),
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn linked_frame_rejections_do_not_masquerade_as_arm_refusals() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        diag.observe_event(
            100,
            "error",
            "DETAIL frame rejected: reflash the Pico with this build",
        );
        let info = diag.info(started + Duration::from_millis(100), 100);
        assert!(info.active.is_empty());
        assert!(info.arm_refusal.is_none());
    }

    #[test]
    fn jsonl_log_appends_and_rotates_with_a_bounded_size() {
        let directory = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("diagnostics-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&directory);
        std::fs::create_dir_all(&directory).unwrap();
        let path = directory.join("diagnostics.jsonl");
        let line = "{\"kind\":\"finding\"}";
        let max_bytes = (line.len() as u64 + 1) * 2;
        assert_eq!(
            append_log_line(&path, max_bytes, line).unwrap(),
            line.len() as u64 + 1
        );
        assert_eq!(
            append_log_line(&path, max_bytes, line).unwrap(),
            (line.len() as u64 + 1) * 2
        );
        append_log_line(&path, max_bytes, line).unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap().lines().count(), 1);
        let rotated = directory.join("diagnostics.jsonl.1");
        assert_eq!(
            std::fs::read_to_string(&rotated).unwrap().lines().count(),
            2
        );
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[test]
    fn live_diagnostics_journal_writes_finding_events_on_a_background_thread() {
        let directory = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("diagnostics-live-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&directory);
        let started = Instant::now();
        let mut diag = Diagnostics::new(&directory);
        diag.observe_event(100, "warn", "ARM refused: tilt limit exceeded");
        let path = directory.join("diagnostics.jsonl");
        let mut content = String::new();
        for _ in 0..100 {
            if let Ok(text) = std::fs::read_to_string(&path) {
                if !text.is_empty() {
                    content = text;
                    break;
                }
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        let first = content.lines().next().expect("diagnostic log line");
        let value: serde_json::Value = serde_json::from_str(first).unwrap();
        assert_eq!(value["v"], DIAGNOSTIC_LOG_VERSION);
        assert_eq!(value["kind"], "finding");
        assert_eq!(value["event"], "started");
        assert_eq!(value["rule"], RULE_ARM_REFUSAL);
        assert_eq!(value["severity"], "info");
        assert_eq!(value["related"][0], "refusal.arm.tilt_limit");
        let info = diag.info(started + Duration::from_millis(120), 120);
        assert!(info.log.enabled);
        assert_eq!(info.log.path.as_deref(), Some(path.to_str().unwrap()));
        for _ in 0..100 {
            if diag.info(started, 120).log.written >= 1 {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(diag.info(started, 120).log.written, 1);
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[test]
    fn recent_findings_and_event_tail_stay_bounded() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        const SEGMENTS: u64 = (RECENT_CAPACITY as u64) + 5;
        let mut uptime_ms = 0;
        for _ in 0..SEGMENTS {
            for _ in 0..25 {
                let mut sample = motion(uptime_ms);
                sample.pitch_deg = 3.0;
                feed(&mut diag, started, uptime_ms, sample);
                uptime_ms += 20;
            }
            let mut idle = motion(uptime_ms);
            idle.state = State::Idle.tag();
            feed(&mut diag, started, uptime_ms, idle);
            uptime_ms += 20;
        }
        let info = diag.info(started + Duration::from_millis(uptime_ms), uptime_ms);
        assert_eq!(info.counters.findings_total, SEGMENTS);
        assert_eq!(info.recent.len(), RECENT_CAPACITY);
        assert_eq!(info.events.len(), EVENT_CAPACITY);
        assert!(info.active.is_empty());
    }

    fn to_offline_frame(uptime_ms: u64, motion: &Motion) -> xbot_metrics::Frame {
        let m = *motion;
        xbot_metrics::Frame {
            uptime_ms,
            unix_ms: 1_000 + uptime_ms,
            motion: xbot_metrics::MotionFrame {
                imu_present: m.imu_present,
                imu_fresh: m.imu_fresh,
                feedback_present: m.feedback_present,
                feedback_fresh: m.feedback_fresh,
                tof_fresh: m.tof_fresh,
                tof_blocked: m.tof_blocked,
                hold_active: m.hold_active,
                state: m.state,
                authority: m.authority,
                profile: m.profile,
                pitch_deg: f64::from(m.pitch_deg),
                roll_deg: f64::from(m.roll_deg),
                pitch_rate_mrad_s: f64::from(m.pitch_rate_mrad_s),
                roll_rate_mrad_s: f64::from(m.roll_rate_mrad_s),
                yaw_rate_mrad_s: f64::from(m.yaw_rate_mrad_s),
                speed_r_rpm: f64::from(m.speed_r_rpm),
                speed_l_rpm: f64::from(m.speed_l_rpm),
                current_r_a: f64::from(m.current_r_a),
                current_l_a: f64::from(m.current_l_a),
                battery_v: f64::from(m.battery_v),
                tof_distance_mm: m.tof_distance_mm,
                throttle: f64::from(m.throttle),
                steer: f64::from(m.steer),
                reference_tilt_deg: f64::from(m.reference_tilt_deg),
                angle_integral: m.angle_integral,
                common: m.common,
                differential: m.differential,
                wheel_left: m.wheel_left,
                wheel_right: m.wheel_right,
                hold_offset_deg: f64::from(m.hold_offset_deg),
                pos_r: m.pos_r,
                pos_l: m.pos_l,
                status_code: m.status_code,
                hold_status: None,
            },
            lidar: None,
        }
    }

    fn live_finding_value(finding: &LiveFinding) -> serde_json::Value {
        serde_json::json!({
            "rule": finding.rule,
            "severity": serde_json::to_value(finding.severity).unwrap(),
            "startMs": finding.start_ms,
            "endMs": finding.end_ms,
            "samples": finding.samples,
            "summary": finding.summary,
            "related": finding.related,
            "evidence": serde_json::to_value(&finding.evidence).unwrap(),
        })
    }

    fn finding_sort_key(value: &serde_json::Value) -> (u64, String, u64, u64) {
        (
            value["startMs"].as_u64().unwrap_or(0),
            value["rule"].as_str().unwrap_or("").to_owned(),
            value["endMs"].as_u64().unwrap_or(0),
            value["samples"].as_u64().unwrap_or(0),
        )
    }

    #[test]
    fn live_monitors_match_the_offline_findings_contract_on_a_mixed_run() {
        let started = Instant::now();
        let mut diag = Diagnostics::in_memory();
        let mut frames: Vec<xbot_metrics::Frame> = Vec::new();
        let mut uptime_ms = 0u64;
        let record = |diag: &mut Diagnostics,
                      frames: &mut Vec<xbot_metrics::Frame>,
                      uptime_ms: u64,
                      motion: Motion| {
            feed(diag, started, uptime_ms, motion);
            frames.push(to_offline_frame(uptime_ms, &motion));
        };

        // Sustained command shortfall segment.
        for _ in 0..60u64 {
            let mut sample = motion(uptime_ms);
            sample.throttle = 1.0;
            sample.speed_l_rpm = 5;
            sample.speed_r_rpm = -5;
            sample.battery_v = 40.0;
            sample.current_l_a = 3.0;
            sample.current_r_a = 2.0;
            record(&mut diag, &mut frames, uptime_ms, sample);
            uptime_ms += 20;
        }
        let mut idle = motion(uptime_ms);
        idle.state = State::Idle.tag();
        record(&mut diag, &mut frames, uptime_ms, idle);
        uptime_ms += 20;

        // Sway, zero-command hold and a loaded sag window.
        for index in 0..250u64 {
            let time = index as f64 * 0.02;
            let mut sample = motion(uptime_ms);
            sample.pitch_deg = (2.0 * (std::f64::consts::TAU * 2.0 * time).sin()) as f32;
            sample.throttle = 0.0;
            sample.battery_v = if index < 50 { 40.0 } else { 38.0 };
            sample.current_r_a = 3.0;
            record(&mut diag, &mut frames, uptime_ms, sample);
            uptime_ms += 20;
        }
        let mut idle = motion(uptime_ms);
        idle.state = State::Idle.tag();
        record(&mut diag, &mut frames, uptime_ms, idle);
        uptime_ms += 20;

        // One abrupt setpoint step without enough throttle for the speed monitor.
        for index in 0..10u64 {
            let mut sample = motion(uptime_ms);
            sample.throttle = if index == 0 { 0.0 } else { 0.5 };
            sample.speed_l_rpm = 15;
            sample.speed_r_rpm = -15;
            record(&mut diag, &mut frames, uptime_ms, sample);
            uptime_ms += 20;
        }
        let mut idle = motion(uptime_ms);
        idle.state = State::Idle.tag();
        record(&mut diag, &mut frames, uptime_ms, idle);
        uptime_ms += 20;

        let event_at = uptime_ms + 100;
        let events = vec![
            xbot_metrics::Event {
                uptime_ms: event_at,
                unix_ms: 1_000 + event_at,
                level: "warn".to_owned(),
                text: "ARM refused: tilt limit exceeded".to_owned(),
            },
            xbot_metrics::Event {
                uptime_ms: event_at + 100,
                unix_ms: 1_100 + event_at,
                level: "warn".to_owned(),
                text: "ARM refused: tilt limit exceeded".to_owned(),
            },
            xbot_metrics::Event {
                uptime_ms: event_at + 200,
                unix_ms: 1_200 + event_at,
                level: "info".to_owned(),
                text: "balanced".to_owned(),
            },
        ];
        for event in &events {
            diag.observe_event(event.uptime_ms, &event.level, &event.text);
        }

        let meta = xbot_metrics::Meta {
            v: 1,
            created_ms: 0,
            source: "parity-test".to_owned(),
            robot_toml_hash: "test".to_owned(),
            gains: xbot_metrics::Gains {
                tilt_kp: 0.0,
                tilt_ki: 0.0,
                tilt_kd: 0.0,
                speed_kp: 0.0,
                speed_ki: 0.0,
                speed_kd: 0.0,
            },
            geometry: xbot_metrics::Geometry {
                wheel_radius_m: 0.0825,
                wheelbase_m: None,
                ticks_per_rev: None,
            },
            imu_mount: "test".to_owned(),
            profile: 1,
            profile_name: "speed_cascade".to_owned(),
            drive_speed_limit_rpm: f64::from(crate::state::DRIVE_SPEED_LIMIT_RPM),
            wheel_speed_limit_rpm: 0.0,
            tof_enabled: false,
            tof_zone_mask: 0,
            tof_stop_mm: 0,
            tof_clear_mm: 0,
            lidar_bins: 0,
            lidar_min_range_mm: 0,
            lidar_max_range_mm: 0,
        };
        let offline = xbot_metrics::analyze_findings(&xbot_metrics::MotionRun {
            meta,
            frames,
            events,
        });
        let mut offline_values: Vec<_> = offline
            .findings
            .iter()
            .map(|finding| serde_json::to_value(finding).unwrap())
            .collect();
        offline_values.sort_by_key(finding_sort_key);

        let info = diag.info(started + Duration::from_millis(uptime_ms), uptime_ms);
        let mut live_values: Vec<_> = info
            .active
            .iter()
            .chain(info.recent.iter())
            .map(live_finding_value)
            .collect();
        live_values.sort_by_key(finding_sort_key);
        assert_eq!(live_values, offline_values);
        for rule in [
            RULE_COMMAND_RESPONSE,
            RULE_OSCILLATION,
            RULE_BALANCE_HOLD,
            RULE_POWER_SAG,
            RULE_SMOOTHNESS,
            RULE_ARM_REFUSAL,
        ] {
            assert!(
                offline_values.iter().any(|value| value["rule"] == rule),
                "parity run did not exercise {rule}"
            );
        }
    }
}
