//! Offline diagnostic monitors over a 50 Hz motion recording.
//!
//! Monitors emit evidence-bearing findings linked to catalog IDs; they never
//! edit firmware, `robot.toml` or a recording and never command the robot.
//! Thresholds below are offline heuristics chosen to surface suspicious
//! windows for review, not safety limits and not pass/fail verdicts.

use std::collections::BTreeMap;

use serde::Serialize;
use xbot_core::state::State;

use crate::catalog::{self, Kind};
use crate::record::{Frame, Meta, MotionRun};

/// Schema version of the serialized findings document.
pub const FINDING_SCHEMA_VERSION: u32 = 1;

/// Minimum absolute applied throttle for a drive-response window.
pub const DRIVE_THROTTLE_MIN: f64 = 0.8;
/// Measured speed must stay below this fraction of commanded speed.
pub const DRIVE_RESPONSE_RATIO_MAX: f64 = 0.5;
/// Minimum length of a suspicious drive-response window (1 s at 50 Hz).
pub const DRIVE_MIN_SAMPLES: u64 = 50;

/// Fixed analysis window for oscillation and hold checks.
pub const WINDOW_MS: u64 = 1_000;
/// Minimum samples in an analysis window before it is evaluated.
pub const WINDOW_MIN_SAMPLES: usize = 40;
/// Adjacent flagged oscillation windows become one episode unless separated by
/// a longer gap; this keeps a sustained sway from producing one finding per
/// second while still splitting distinct bursts.
pub const OSCILLATION_EPISODE_GAP_MS: u64 = 250;
/// Pitch AC RMS that marks a sustained oscillation candidate.
pub const OSCILLATION_RMS_DEG: f64 = 0.75;
/// Accepted oscillation frequency band; slower drift is not a sway finding.
pub const OSCILLATION_MIN_HZ: f64 = 0.5;
pub const OSCILLATION_MAX_HZ: f64 = 12.0;

/// Zero-command throttle deadband for balance-hold checks.
pub const HOLD_THROTTLE_MAX: f64 = 0.05;
/// Minimum length of a zero-command hold segment (0.5 s at 50 Hz).
pub const HOLD_MIN_SAMPLES: usize = 25;
/// Pitch RMS or peak absolute pitch that marks an unstable zero-command hold.
pub const HOLD_RMS_DEG: f64 = 0.5;
pub const HOLD_MAX_PITCH_DEG: f64 = 2.0;

/// Power-sag analysis window.
pub const POWER_WINDOW_MS: u64 = 2_000;
/// Battery drop inside one window that counts as a sag candidate.
pub const POWER_SAG_V: f64 = 1.5;
/// Load needed to attribute a voltage drop to demand.
pub const POWER_LOAD_CURRENT_A: f64 = 2.0;
pub const POWER_LOAD_THROTTLE: f64 = 0.5;

/// Smallest applied setpoint step counted by the smoothness check.
pub const SMOOTHNESS_MIN_STEP: f64 = 0.1;
/// Setpoint change rate that counts as an abrupt step.
pub const SMOOTHNESS_MAX_RATE_PER_S: f64 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FindingSeverity {
    Info,
    Warn,
    Critical,
}

/// Typed rule evidence. Every variant carries the measurements used to decide
/// the finding so an operator can re-check the window by hand.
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
pub struct Finding {
    /// Catalog ID of the monitor rule (`monitor.*`).
    pub rule: String,
    pub severity: FindingSeverity,
    pub start_ms: u64,
    pub end_ms: u64,
    pub samples: u64,
    pub summary: String,
    /// Catalog IDs of related entities, such as the refusal reason.
    pub related: Vec<String>,
    pub evidence: Evidence,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FindingSet {
    pub schema_version: u32,
    pub meta: Meta,
    pub findings: Vec<Finding>,
}

fn forward_rpm(frame: &Frame) -> f64 {
    0.5 * (frame.motion.speed_l_rpm - frame.motion.speed_r_rpm)
}

fn feedback_valid(frame: &Frame) -> bool {
    frame.motion.feedback_present && frame.motion.feedback_fresh
}

fn imu_valid(frame: &Frame) -> bool {
    frame.motion.imu_present && frame.motion.imu_fresh
}

fn balancing(frame: &Frame) -> bool {
    frame.motion.state == State::Balance.tag()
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

/// Splits frames into contiguous runs satisfying `predicate`.
fn segments(frames: &[Frame], predicate: impl Fn(&Frame) -> bool) -> Vec<Vec<&Frame>> {
    let mut result: Vec<Vec<&Frame>> = Vec::new();
    let mut current: Vec<&Frame> = Vec::new();
    for frame in frames {
        if predicate(frame) {
            current.push(frame);
        } else if !current.is_empty() {
            result.push(std::mem::take(&mut current));
        }
    }
    if !current.is_empty() {
        result.push(current);
    }
    result
}

/// Splits one segment into non-overlapping fixed-duration windows.
fn window_ranges(segment: &[&Frame], duration_ms: u64) -> Vec<(usize, usize)> {
    let mut ranges = Vec::new();
    let mut start = 0;
    while start < segment.len() {
        let origin = segment[start].uptime_ms;
        let mut end = start + 1;
        while end < segment.len() && segment[end].uptime_ms.saturating_sub(origin) < duration_ms {
            end += 1;
        }
        ranges.push((start, end));
        start = end;
    }
    ranges
}

fn command_response_findings(run: &MotionRun) -> Vec<Finding> {
    let limit = run.meta.drive_speed_limit_rpm;
    if limit <= 0.0 {
        return Vec::new();
    }
    let active: Vec<Vec<&Frame>> = segments(&run.frames, |frame| {
        if !balancing(frame) || !feedback_valid(frame) {
            return false;
        }
        let throttle = frame.motion.throttle;
        if throttle.abs() < DRIVE_THROTTLE_MIN {
            return false;
        }
        let command_rpm = throttle * limit;
        let measured = forward_rpm(frame);
        if command_rpm > 0.0 {
            measured < DRIVE_RESPONSE_RATIO_MAX * command_rpm
        } else {
            measured > DRIVE_RESPONSE_RATIO_MAX * command_rpm
        }
    });
    let mut findings = Vec::new();
    for segment in active {
        if (segment.len() as u64) < DRIVE_MIN_SAMPLES {
            continue;
        }
        let throttles: Vec<f64> = segment.iter().map(|frame| frame.motion.throttle).collect();
        let commands: Vec<f64> = throttles.iter().map(|value| value * limit).collect();
        let measured: Vec<f64> = segment.iter().map(|frame| forward_rpm(frame)).collect();
        let errors: Vec<f64> = measured
            .iter()
            .zip(&commands)
            .map(|(actual, commanded)| actual - commanded)
            .collect();
        let batteries: Vec<f64> = segment.iter().map(|frame| frame.motion.battery_v).collect();
        let battery_max = batteries.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let battery_min = batteries.iter().copied().fold(f64::INFINITY, f64::min);
        let max_current = segment
            .iter()
            .map(|frame| {
                frame
                    .motion
                    .current_r_a
                    .abs()
                    .max(frame.motion.current_l_a.abs())
            })
            .fold(0.0_f64, f64::max);
        let saturated = segment
            .iter()
            .filter(|frame| {
                frame.motion.wheel_left.abs() >= 950 || frame.motion.wheel_right.abs() >= 950
            })
            .count();
        let command_mean = mean(&commands);
        let measured_mean = mean(&measured);
        let response_ratio = if command_mean.abs() > 1e-6 {
            Some(round(measured_mean / command_mean))
        } else {
            None
        };
        let first_ms = segment.first().map(|frame| frame.uptime_ms).unwrap_or(0);
        let last_ms = segment
            .last()
            .map(|frame| frame.uptime_ms)
            .unwrap_or(first_ms);
        let speed_change =
            measured.last().copied().unwrap_or(0.0) - measured.first().copied().unwrap_or(0.0);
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
        findings.push(Finding {
            rule: "monitor.command_response_divergence".to_owned(),
            severity: FindingSeverity::Warn,
            start_ms: first_ms,
            end_ms: last_ms,
            samples: segment.len() as u64,
            summary: format!(
                "{direction} throttle {:.2} commanded {:.1} rpm but measured {:.1} rpm for {} samples{trend}",
                mean(&throttles),
                command_mean,
                measured_mean,
                segment.len()
            ),
            related: vec![
                "state.balance".to_owned(),
                "action.speed_loop".to_owned(),
                "param.control.drive_speed_limit_rpm".to_owned(),
            ],
            evidence: Evidence::CommandResponse {
                throttle_mean: round(mean(&throttles)),
                command_rpm_mean: round(command_mean),
                measured_rpm_mean: round(measured_mean),
                tracking_error_rpm_mean: round(mean(&errors)),
                response_ratio,
                speed_change_rpm: round(speed_change),
                battery_min_v: round(battery_min),
                battery_sag_v: round(battery_max - battery_min),
                max_abs_current_a: round(max_current),
                full_scale_fraction: if segment.is_empty() {
                    None
                } else {
                    Some(round(saturated as f64 / segment.len() as f64))
                },
            },
        });
    }
    findings
}

struct OscillationStats {
    mean: f64,
    rms: f64,
    peak_to_peak: f64,
    frequency: f64,
}

fn oscillation_stats(pitches: &[f64], duration_ms: u64) -> Option<OscillationStats> {
    if pitches.len() < 2 || duration_ms == 0 {
        return None;
    }
    let pitch_mean = mean(pitches);
    let deviation: Vec<f64> = pitches.iter().map(|value| value - pitch_mean).collect();
    let peak_to_peak = pitches.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - pitches.iter().copied().fold(f64::INFINITY, f64::min);
    // Estimate the period from interpolated mean-crossing spacing so a
    // truncated window boundary does not bias the frequency.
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

fn oscillation_findings(run: &MotionRun) -> Vec<Finding> {
    let segments = segments(&run.frames, |frame| balancing(frame) && imu_valid(frame));
    let mut findings = Vec::new();
    for segment in segments {
        let mut flagged: Vec<(usize, usize)> = Vec::new();
        for (start, end) in window_ranges(&segment, WINDOW_MS) {
            let window = &segment[start..end];
            if window.len() < WINDOW_MIN_SAMPLES {
                continue;
            }
            let duration_ms = window
                .last()
                .map(|frame| frame.uptime_ms)
                .unwrap_or(0)
                .saturating_sub(window.first().map(|frame| frame.uptime_ms).unwrap_or(0));
            let pitches: Vec<f64> = window.iter().map(|frame| frame.motion.pitch_deg).collect();
            let Some(stats) = oscillation_stats(&pitches, duration_ms) else {
                continue;
            };
            if stats.rms < OSCILLATION_RMS_DEG
                || !(OSCILLATION_MIN_HZ..=OSCILLATION_MAX_HZ).contains(&stats.frequency)
            {
                continue;
            }
            flagged.push((start, end));
        }
        let mut episodes: Vec<(usize, usize)> = Vec::new();
        for (start, end) in flagged {
            if let Some(previous) = episodes.last_mut() {
                let gap_ms = segment[start]
                    .uptime_ms
                    .saturating_sub(segment[previous.1 - 1].uptime_ms);
                if gap_ms <= OSCILLATION_EPISODE_GAP_MS {
                    previous.1 = end;
                    continue;
                }
            }
            episodes.push((start, end));
        }
        for (start, end) in episodes {
            let window = &segment[start..end];
            let duration_ms = window
                .last()
                .map(|frame| frame.uptime_ms)
                .unwrap_or(0)
                .saturating_sub(window.first().map(|frame| frame.uptime_ms).unwrap_or(0));
            let pitches: Vec<f64> = window.iter().map(|frame| frame.motion.pitch_deg).collect();
            let rates: Vec<f64> = window
                .iter()
                .map(|frame| frame.motion.pitch_rate_mrad_s)
                .collect();
            let Some(stats) = oscillation_stats(&pitches, duration_ms) else {
                continue;
            };
            let start_ms = window.first().map(|frame| frame.uptime_ms).unwrap_or(0);
            let end_ms = window
                .last()
                .map(|frame| frame.uptime_ms)
                .unwrap_or(start_ms);
            findings.push(Finding {
                rule: "monitor.oscillation".to_owned(),
                severity: FindingSeverity::Warn,
                start_ms,
                end_ms,
                samples: window.len() as u64,
                summary: format!(
                    "pitch oscillates at {:.1} Hz with {:.2} deg RMS ({:.2} deg peak-to-peak) over {:.1} s",
                    stats.frequency,
                    stats.rms,
                    stats.peak_to_peak,
                    duration_ms as f64 / 1000.0
                ),
                related: vec!["state.balance".to_owned(), "action.balance_loop".to_owned()],
                evidence: Evidence::Oscillation {
                    mean_pitch_deg: round(stats.mean),
                    rms_pitch_deg: round(stats.rms),
                    peak_to_peak_deg: round(stats.peak_to_peak),
                    frequency_hz: round(stats.frequency),
                    rms_pitch_rate_mrad_s: round(rms(&rates)),
                },
            });
        }
    }
    findings
}

fn balance_hold_findings(run: &MotionRun) -> Vec<Finding> {
    let segments = segments(&run.frames, |frame| {
        balancing(frame)
            && imu_valid(frame)
            && feedback_valid(frame)
            && frame.motion.throttle.abs() <= HOLD_THROTTLE_MAX
    });
    let mut findings = Vec::new();
    for segment in segments {
        if segment.len() < HOLD_MIN_SAMPLES {
            continue;
        }
        let pitches: Vec<f64> = segment.iter().map(|frame| frame.motion.pitch_deg).collect();
        let rates: Vec<f64> = segment
            .iter()
            .map(|frame| frame.motion.pitch_rate_mrad_s)
            .collect();
        let mean_abs = mean(&pitches.iter().map(|value| value.abs()).collect::<Vec<_>>());
        let max_abs = pitches
            .iter()
            .map(|value| value.abs())
            .fold(0.0_f64, f64::max);
        let pitch_rms = rms(&pitches);
        if pitch_rms < HOLD_RMS_DEG && max_abs < HOLD_MAX_PITCH_DEG {
            continue;
        }
        let start_ms = segment.first().map(|frame| frame.uptime_ms).unwrap_or(0);
        let end_ms = segment
            .last()
            .map(|frame| frame.uptime_ms)
            .unwrap_or(start_ms);
        findings.push(Finding {
            rule: "monitor.balance_hold".to_owned(),
            severity: FindingSeverity::Warn,
            start_ms,
            end_ms,
            samples: segment.len() as u64,
            summary: format!(
                "zero-command hold pitch RMS {:.2} deg, peak {:.2} deg over {} samples",
                pitch_rms,
                max_abs,
                segment.len()
            ),
            related: vec![
                "action.zero_command_hold".to_owned(),
                "action.auto_home".to_owned(),
                "param.control.pitch_trim_deg".to_owned(),
            ],
            evidence: Evidence::BalanceHold {
                mean_abs_pitch_deg: round(mean_abs),
                max_abs_pitch_deg: round(max_abs),
                rms_pitch_deg: round(pitch_rms),
                rms_pitch_rate_mrad_s: round(rms(&rates)),
            },
        });
    }
    findings
}

fn power_sag_findings(run: &MotionRun) -> Vec<Finding> {
    let segments = segments(&run.frames, |frame| {
        balancing(frame) && feedback_valid(frame)
    });
    let mut findings = Vec::new();
    for segment in segments {
        for (start, end) in window_ranges(&segment, POWER_WINDOW_MS) {
            let window = &segment[start..end];
            if window.len() < WINDOW_MIN_SAMPLES {
                continue;
            }
            let batteries: Vec<f64> = window.iter().map(|frame| frame.motion.battery_v).collect();
            let battery_max = batteries.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let battery_min = batteries.iter().copied().fold(f64::INFINITY, f64::min);
            let sag = battery_max - battery_min;
            let max_current = window
                .iter()
                .map(|frame| {
                    frame
                        .motion
                        .current_r_a
                        .abs()
                        .max(frame.motion.current_l_a.abs())
                })
                .fold(0.0_f64, f64::max);
            let mean_abs_throttle = mean(
                &window
                    .iter()
                    .map(|frame| frame.motion.throttle.abs())
                    .collect::<Vec<_>>(),
            );
            if sag < POWER_SAG_V
                || (max_current < POWER_LOAD_CURRENT_A && mean_abs_throttle < POWER_LOAD_THROTTLE)
            {
                continue;
            }
            let start_ms = window.first().map(|frame| frame.uptime_ms).unwrap_or(0);
            let end_ms = window
                .last()
                .map(|frame| frame.uptime_ms)
                .unwrap_or(start_ms);
            findings.push(Finding {
                rule: "monitor.power_sag".to_owned(),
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
            });
        }
    }
    findings
}

fn smoothness_findings(run: &MotionRun) -> Vec<Finding> {
    let segments = segments(&run.frames, |frame| {
        balancing(frame) && feedback_valid(frame)
    });
    let mut findings = Vec::new();
    for segment in segments {
        if segment.len() < 2 {
            continue;
        }
        let mut abrupt = 0u64;
        let mut first_ms = None;
        let mut last_ms = 0u64;
        let mut max_throttle_step = 0.0_f64;
        let mut max_throttle_rate = 0.0_f64;
        let mut max_steer_step = 0.0_f64;
        let mut max_steer_rate = 0.0_f64;
        for pair in segment.windows(2) {
            let dt_ms = pair[1].uptime_ms.saturating_sub(pair[0].uptime_ms);
            if dt_ms == 0 || dt_ms > 500 {
                continue;
            }
            let dt_s = dt_ms as f64 / 1000.0;
            let throttle_step = (pair[1].motion.throttle - pair[0].motion.throttle).abs();
            let steer_step = (pair[1].motion.steer - pair[0].motion.steer).abs();
            let throttle_rate = throttle_step / dt_s;
            let steer_rate = steer_step / dt_s;
            max_throttle_step = max_throttle_step.max(throttle_step);
            max_steer_step = max_steer_step.max(steer_step);
            max_throttle_rate = max_throttle_rate.max(throttle_rate);
            max_steer_rate = max_steer_rate.max(steer_rate);
            let abrupt_throttle =
                throttle_step >= SMOOTHNESS_MIN_STEP && throttle_rate >= SMOOTHNESS_MAX_RATE_PER_S;
            let abrupt_steer =
                steer_step >= SMOOTHNESS_MIN_STEP && steer_rate >= SMOOTHNESS_MAX_RATE_PER_S;
            if abrupt_throttle || abrupt_steer {
                abrupt += 1;
                if first_ms.is_none() {
                    first_ms = Some(pair[0].uptime_ms);
                }
                last_ms = pair[1].uptime_ms;
            }
        }
        if abrupt == 0 {
            continue;
        }
        let start_ms = first_ms.unwrap_or(segment[0].uptime_ms);
        let samples = segment
            .iter()
            .filter(|frame| frame.uptime_ms >= start_ms && frame.uptime_ms <= last_ms)
            .count() as u64;
        findings.push(Finding {
            rule: "monitor.smoothness".to_owned(),
            severity: FindingSeverity::Warn,
            start_ms,
            end_ms: last_ms,
            samples,
            summary: format!(
                "{abrupt} abrupt setpoint step(s); max throttle rate {:.1}/s, steer rate {:.1}/s",
                max_throttle_rate, max_steer_rate
            ),
            related: vec![
                "cmd.console.SET".to_owned(),
                "cmd.http.post./api/tick".to_owned(),
                "param.mapping.max_rate_per_s".to_owned(),
            ],
            evidence: Evidence::Smoothness {
                abrupt_steps: abrupt,
                max_throttle_step: round(max_throttle_step),
                max_throttle_rate_per_s: round(max_throttle_rate),
                max_steer_step: round(max_steer_step),
                max_steer_rate_per_s: round(max_steer_rate),
            },
        });
    }
    findings
}

fn refusal_reason(text: &str, catalog: &catalog::Catalog) -> (String, Option<String>) {
    let lower = text.to_ascii_lowercase();
    for entry in catalog.by_kind(Kind::Refusal) {
        let label = entry.summary.to_ascii_lowercase();
        if !label.is_empty() && lower.contains(&label) {
            return (entry.summary.clone(), Some(entry.id.clone()));
        }
    }
    // Mission telemetry carries the protocol label for NotArmed, which differs
    // from the firmware label used as the catalog summary.
    if lower.contains("robot is not idle") {
        if let Some(entry) = catalog.get("refusal.arm.not_armed") {
            return (entry.summary.clone(), Some(entry.id.clone()));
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

fn arm_refusal_findings(run: &MotionRun) -> Vec<Finding> {
    let catalog = catalog::build();
    let mut grouped: BTreeMap<String, (u64, u64, u64, Option<String>)> = BTreeMap::new();
    for event in &run.events {
        let lower = event.text.to_ascii_lowercase();
        let arm_event =
            lower.contains("arm") && (lower.contains("reject") || lower.contains("refused"));
        if !arm_event {
            continue;
        }
        let (reason, related) = refusal_reason(&event.text, &catalog);
        let entry =
            grouped
                .entry(reason)
                .or_insert((0, event.uptime_ms, event.uptime_ms, related.clone()));
        entry.0 += 1;
        entry.1 = entry.1.min(event.uptime_ms);
        entry.2 = entry.2.max(event.uptime_ms);
        if entry.3.is_none() {
            entry.3 = related;
        }
    }
    grouped
        .into_iter()
        .map(|(reason, (count, first_ms, last_ms, related))| {
            let related_ids: Vec<String> = related.iter().cloned().collect();
            let link = related
                .as_deref()
                .map(|id| format!(" ({id})"))
                .unwrap_or_default();
            Finding {
                rule: "monitor.arm_refusal".to_owned(),
                severity: FindingSeverity::Info,
                start_ms: first_ms,
                end_ms: last_ms,
                samples: count,
                summary: format!("arm refused {count}x: {reason}{link}"),
                related: related_ids,
                evidence: Evidence::ArmRefusal {
                    reason,
                    count,
                    first_ms,
                    last_ms,
                },
            }
        })
        .collect()
}

/// Runs every offline monitor over a recorded motion run.
pub fn analyze_findings(run: &MotionRun) -> FindingSet {
    let mut findings = Vec::new();
    findings.extend(command_response_findings(run));
    findings.extend(oscillation_findings(run));
    findings.extend(balance_hold_findings(run));
    findings.extend(power_sag_findings(run));
    findings.extend(smoothness_findings(run));
    findings.extend(arm_refusal_findings(run));
    findings.sort_by(|left, right| {
        left.start_ms
            .cmp(&right.start_ms)
            .then_with(|| left.rule.cmp(&right.rule))
    });
    FindingSet {
        schema_version: FINDING_SCHEMA_VERSION,
        meta: run.meta.clone(),
        findings,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog;
    use crate::record::{Event, Frame, Gains, Geometry, Meta, MotionFrame, MotionRun};

    fn meta() -> Meta {
        Meta {
            v: 1,
            created_ms: 0,
            source: "test".to_owned(),
            robot_toml_hash: "0123456789abcdef".to_owned(),
            gains: Gains {
                tilt_kp: 0.012,
                tilt_ki: 0.07,
                tilt_kd: 0.0006,
                speed_kp: 0.01,
                speed_ki: 0.0,
                speed_kd: 0.0,
            },
            geometry: Geometry {
                wheel_radius_m: 0.0825,
                wheelbase_m: Some(0.23),
                ticks_per_rev: Some(90),
            },
            imu_mount: "test".to_owned(),
            profile: 1,
            profile_name: "speed_cascade".to_owned(),
            drive_speed_limit_rpm: 60.0,
            wheel_speed_limit_rpm: 400.0,
            tof_enabled: false,
            tof_zone_mask: 0,
            tof_stop_mm: 400,
            tof_clear_mm: 600,
            lidar_bins: 720,
            lidar_min_range_mm: 30,
            lidar_max_range_mm: 8000,
        }
    }

    fn frame(seq: u64, motion: impl FnOnce(&mut MotionFrame)) -> Frame {
        let mut m = MotionFrame {
            imu_present: true,
            imu_fresh: true,
            feedback_present: true,
            feedback_fresh: true,
            tof_fresh: false,
            tof_blocked: false,
            hold_active: false,
            state: State::Balance.tag(),
            authority: 0x01,
            profile: 1,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            pitch_rate_mrad_s: 0.0,
            roll_rate_mrad_s: 0.0,
            yaw_rate_mrad_s: 0.0,
            speed_r_rpm: 0.0,
            speed_l_rpm: 0.0,
            current_r_a: 0.0,
            current_l_a: 0.0,
            battery_v: 38.0,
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
            hold_status: None,
        };
        motion(&mut m);
        Frame {
            uptime_ms: seq * 20,
            unix_ms: 1_000 + seq * 20,
            motion: m,
            lidar: None,
        }
    }

    fn run(frames: Vec<Frame>, events: Vec<Event>) -> MotionRun {
        MotionRun {
            meta: meta(),
            frames,
            events,
        }
    }

    #[test]
    fn sustained_shortfall_emits_command_response_finding() {
        let frames = (0..75)
            .map(|seq| {
                frame(seq, |m| {
                    m.throttle = 1.0;
                    // 60 rpm commanded, 10 rpm measured: response ratio 1/6.
                    m.speed_l_rpm = 5.0;
                    m.speed_r_rpm = -5.0;
                    m.current_l_a = 3.0;
                    m.current_r_a = 2.0;
                    m.battery_v = 40.0 - 0.02 * seq as f64;
                })
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        let finding = set
            .findings
            .iter()
            .find(|finding| finding.rule == "monitor.command_response_divergence")
            .expect("divergence finding");
        assert_eq!(finding.rule, "monitor.command_response_divergence");
        assert_eq!(finding.severity, FindingSeverity::Warn);
        match &finding.evidence {
            Evidence::CommandResponse {
                command_rpm_mean,
                measured_rpm_mean,
                response_ratio,
                max_abs_current_a,
                ..
            } => {
                assert!((command_rpm_mean - 60.0).abs() < 1e-6);
                assert!((measured_rpm_mean - 5.0).abs() < 1e-6);
                assert!(response_ratio.unwrap() < 0.2);
                assert!((max_abs_current_a - 3.0).abs() < 1e-6);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn matching_command_and_speed_do_not_emit_findings() {
        let frames = (0..75)
            .map(|seq| {
                frame(seq, |m| {
                    m.throttle = 1.0;
                    // 60 rpm commanded, 58 rpm measured: mirrored signs mean
                    // forward speed is (left - right) / 2.
                    m.speed_l_rpm = 58.0;
                    m.speed_r_rpm = -58.0;
                })
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        assert!(set.findings.is_empty(), "{:?}", set.findings);
    }

    #[test]
    fn oscillation_and_hold_checks_find_sway_at_zero_command() {
        let frames = (0..100)
            .map(|seq| {
                let time = seq as f64 * 0.02;
                let pitch = 1.5 * (2.0 * std::f64::consts::PI * 2.0 * time).sin();
                let rate = 1.5
                    * 2.0
                    * std::f64::consts::PI
                    * 2.0
                    * (2.0 * std::f64::consts::PI * 2.0 * time).cos()
                    * 1000.0;
                frame(seq, |m| {
                    m.pitch_deg = pitch;
                    m.pitch_rate_mrad_s = rate;
                })
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        let oscillations: Vec<&Finding> = set
            .findings
            .iter()
            .filter(|finding| finding.rule == "monitor.oscillation")
            .collect();
        assert_eq!(oscillations.len(), 1, "adjacent windows form one episode");
        let oscillation = oscillations[0];
        assert_eq!(oscillation.samples, 100);
        match &oscillation.evidence {
            Evidence::Oscillation {
                frequency_hz,
                rms_pitch_deg,
                ..
            } => {
                assert!(
                    (frequency_hz - 2.0).abs() < 0.25,
                    "frequency {frequency_hz}"
                );
                assert!(*rms_pitch_deg > 0.75);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
        assert!(set
            .findings
            .iter()
            .any(|finding| finding.rule == "monitor.balance_hold"));
    }

    #[test]
    fn separated_oscillation_bursts_stay_separate() {
        // Two 2 s bursts at 2 Hz separated by 1 s of flat pitch.
        let frames = (0..250)
            .map(|seq| {
                let time = seq as f64 * 0.02;
                let burst = !(100..150).contains(&seq);
                let pitch = if burst {
                    1.5 * (2.0 * std::f64::consts::PI * 2.0 * time).sin()
                } else {
                    0.0
                };
                frame(seq, |m| m.pitch_deg = pitch)
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        let oscillations: Vec<&Finding> = set
            .findings
            .iter()
            .filter(|finding| finding.rule == "monitor.oscillation")
            .collect();
        assert_eq!(oscillations.len(), 2, "{:?}", set.findings);
        assert!(oscillations[0].end_ms < oscillations[1].start_ms);
    }

    #[test]
    fn smooth_hold_does_not_emit_oscillation_or_hold() {
        let frames = (0..100)
            .map(|seq| {
                frame(seq, |m| {
                    m.pitch_deg = 0.05;
                    m.pitch_rate_mrad_s = 0.0;
                })
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        assert!(set.findings.is_empty(), "{:?}", set.findings);
    }

    #[test]
    fn power_sag_and_smoothness_checks_use_their_windows() {
        let frames = (0..150)
            .map(|seq| {
                frame(seq, |m| {
                    // Abrupt +1 throttle step at seq 10, then steady drive.
                    m.throttle = if seq >= 10 { 0.8 } else { 0.0 };
                    m.speed_l_rpm = 48.0;
                    m.speed_r_rpm = -48.0;
                    m.current_l_a = 4.0;
                    m.battery_v = if seq >= 60 { 36.0 } else { 38.0 };
                })
            })
            .collect();
        let set = analyze_findings(&run(frames, Vec::new()));
        let sag = set
            .findings
            .iter()
            .find(|finding| finding.rule == "monitor.power_sag")
            .expect("power sag finding");
        match &sag.evidence {
            Evidence::PowerSag { sag_v, .. } => assert!(*sag_v >= 1.5),
            other => panic!("unexpected evidence {other:?}"),
        }
        let smooth = set
            .findings
            .iter()
            .find(|finding| finding.rule == "monitor.smoothness")
            .expect("smoothness finding");
        match &smooth.evidence {
            Evidence::Smoothness {
                abrupt_steps,
                max_throttle_step,
                max_throttle_rate_per_s,
                ..
            } => {
                assert!(*abrupt_steps >= 1);
                assert!((max_throttle_step - 0.8).abs() < 1e-6);
                assert!(*max_throttle_rate_per_s > 5.0);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn arm_refusal_events_link_to_catalog_refusal() {
        let frames = (0..10)
            .map(|seq| {
                frame(seq, |m| {
                    m.state = State::Idle.tag();
                })
            })
            .collect();
        let events = vec![
            Event {
                uptime_ms: 100,
                unix_ms: 1_100,
                level: "WRN".to_owned(),
                text: "ARM REJECTED: tilt limit exceeded".to_owned(),
            },
            Event {
                uptime_ms: 200,
                unix_ms: 1_200,
                level: "WRN".to_owned(),
                text: "ARM REJECTED: tilt limit exceeded".to_owned(),
            },
            Event {
                uptime_ms: 300,
                unix_ms: 1_300,
                level: "INF".to_owned(),
                text: "balanced".to_owned(),
            },
        ];
        let set = analyze_findings(&run(frames, events));
        let finding = set
            .findings
            .iter()
            .find(|finding| finding.rule == "monitor.arm_refusal")
            .expect("arm refusal finding");
        assert_eq!(finding.severity, FindingSeverity::Info);
        assert_eq!(finding.samples, 2);
        assert_eq!(finding.related, vec!["refusal.arm.tilt_limit".to_owned()]);
        match &finding.evidence {
            Evidence::ArmRefusal { reason, count, .. } => {
                assert_eq!(reason, "tilt limit exceeded");
                assert_eq!(*count, 2);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn mission_arm_refused_events_normalize_protocol_labels_and_ignore_link_errors() {
        let frames = (0..5)
            .map(|seq| {
                frame(seq, |m| {
                    m.state = State::Idle.tag();
                })
            })
            .collect();
        let events = vec![
            Event {
                uptime_ms: 100,
                unix_ms: 1_100,
                level: "warn".to_owned(),
                text: "ARM refused: robot is not idle (press DISARM first)".to_owned(),
            },
            Event {
                uptime_ms: 200,
                unix_ms: 1_200,
                level: "error".to_owned(),
                text: "DETAIL frame rejected: reflash the Pico with this build".to_owned(),
            },
        ];
        let set = analyze_findings(&run(frames, events));
        let refusals: Vec<&Finding> = set
            .findings
            .iter()
            .filter(|finding| finding.rule == "monitor.arm_refusal")
            .collect();
        assert_eq!(refusals.len(), 1, "{:?}", refusals);
        assert_eq!(
            refusals[0].related,
            vec!["refusal.arm.not_armed".to_owned()]
        );
        match &refusals[0].evidence {
            Evidence::ArmRefusal { reason, count, .. } => {
                assert_eq!(reason, "state is not idle");
                assert_eq!(*count, 1);
            }
            other => panic!("unexpected evidence {other:?}"),
        }
    }

    #[test]
    fn every_finding_rule_and_related_id_exists_in_catalog() {
        let catalog = catalog::build();
        let frames = (0..150)
            .map(|seq| {
                let time = seq as f64 * 0.02;
                frame(seq, |m| {
                    m.throttle = if seq >= 10 { 1.0 } else { 0.0 };
                    m.pitch_deg = 1.5 * (2.0 * std::f64::consts::PI * 2.0 * time).sin();
                    m.speed_l_rpm = 5.0;
                    m.speed_r_rpm = -5.0;
                    m.current_l_a = 4.0;
                    m.battery_v = if seq >= 60 { 36.0 } else { 38.0 };
                })
            })
            .collect();
        let events = vec![Event {
            uptime_ms: 100,
            unix_ms: 1_100,
            level: "WRN".to_owned(),
            text: "ARM REJECTED: tilt limit exceeded".to_owned(),
        }];
        let set = analyze_findings(&run(frames, events));
        assert!(!set.findings.is_empty());
        for finding in &set.findings {
            let rule = catalog
                .get(&finding.rule)
                .unwrap_or_else(|| panic!("rule {} missing in catalog", finding.rule));
            assert_eq!(rule.kind, Kind::Monitor);
            for related in &finding.related {
                assert!(
                    catalog.get(related).is_some(),
                    "related id {related} missing in catalog"
                );
            }
        }
    }
}
