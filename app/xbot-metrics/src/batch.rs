//! Batch summaries and before/after diffs over recorded motion runs.
//!
//! A suite is a directory of `*.jsonl` motion recordings. Each readable run is
//! reduced to its key feature metrics and finding counts; unreadable files are
//! kept as failures so one corrupt recording does not hide the rest. Diffs
//! compare two suites by finding rule and severity.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::BufReader;
use std::path::{Path, PathBuf};

use serde::Serialize;

use crate::features::analyze;
use crate::findings::{analyze_findings, Finding, FindingSeverity};
use crate::record::{read_recording, MotionRun};

/// Schema version of the batch summary and diff documents.
pub const BATCH_SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct BatchRun {
    pub file: String,
    pub samples: u64,
    pub duration_ms: u64,
    pub pitch_rms_deg: Option<f64>,
    pub pitch_rate_rms_mrad_s: Option<f64>,
    pub speed_tracking_error_rms_rpm: Option<f64>,
    pub battery_min_v: Option<f64>,
    pub finding_counts: BTreeMap<String, u64>,
    pub severity_counts: BTreeMap<FindingSeverity, u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct BatchFailure {
    pub file: String,
    pub error: String,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct BatchSummary {
    pub schema_version: u32,
    pub runs: Vec<BatchRun>,
    pub failures: Vec<BatchFailure>,
    pub total_samples: u64,
    pub rule_counts: BTreeMap<String, u64>,
    pub severity_counts: BTreeMap<FindingSeverity, u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct RuleDelta {
    pub rule: String,
    pub base: u64,
    pub candidate: u64,
    pub delta: i64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SeverityDelta {
    pub severity: FindingSeverity,
    pub base: u64,
    pub candidate: u64,
    pub delta: i64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DiffReport {
    pub schema_version: u32,
    pub base_runs: usize,
    pub candidate_runs: usize,
    pub base_failures: usize,
    pub candidate_failures: usize,
    pub base_findings: u64,
    pub candidate_findings: u64,
    pub rules: Vec<RuleDelta>,
    pub severities: Vec<SeverityDelta>,
    pub new_rules: Vec<String>,
    pub resolved_rules: Vec<String>,
}

fn round(value: f64) -> f64 {
    (value * 1000.0).round() / 1000.0
}

fn file_label(path: &Path) -> String {
    path.file_name()
        .and_then(|name| name.to_str())
        .map(str::to_owned)
        .unwrap_or_else(|| path.display().to_string())
}

fn read_run(path: &Path) -> Result<MotionRun, String> {
    let file =
        File::open(path).map_err(|error| format!("cannot open {}: {error}", path.display()))?;
    read_recording(BufReader::new(file)).map_err(|error| format!("{}: {error}", path.display()))
}

fn summarize_run(file: String, run: &MotionRun) -> BatchRun {
    let findings = analyze_findings(run);
    summarize_run_with_findings(file, run, &findings.findings)
}

fn summarize_run_with_findings(file: String, run: &MotionRun, findings: &[Finding]) -> BatchRun {
    let features = analyze(run);
    let mut finding_counts = BTreeMap::new();
    let mut severity_counts = BTreeMap::new();
    for finding in findings {
        *finding_counts.entry(finding.rule.clone()).or_insert(0) += 1;
        *severity_counts.entry(finding.severity).or_insert(0) += 1;
    }
    BatchRun {
        file,
        samples: features.samples,
        duration_ms: features.timing.duration_ms,
        pitch_rms_deg: features
            .pitch
            .pitch_deg
            .as_ref()
            .map(|stats| round(stats.rms)),
        pitch_rate_rms_mrad_s: features
            .pitch
            .pitch_rate_mrad_s
            .as_ref()
            .map(|stats| round(stats.rms)),
        speed_tracking_error_rms_rpm: features
            .speed
            .tracking_error_rpm
            .as_ref()
            .map(|stats| round(stats.rms)),
        battery_min_v: features
            .power
            .battery_v
            .as_ref()
            .map(|stats| round(stats.min)),
        finding_counts,
        severity_counts,
    }
}

fn empty_summary() -> BatchSummary {
    BatchSummary {
        schema_version: BATCH_SCHEMA_VERSION,
        runs: Vec::new(),
        failures: Vec::new(),
        total_samples: 0,
        rule_counts: BTreeMap::new(),
        severity_counts: BTreeMap::new(),
    }
}

fn push_run(summary: &mut BatchSummary, run: BatchRun) {
    summary.total_samples += run.samples;
    for (rule, count) in &run.finding_counts {
        *summary.rule_counts.entry(rule.clone()).or_insert(0) += count;
    }
    for (severity, count) in &run.severity_counts {
        *summary.severity_counts.entry(*severity).or_insert(0) += count;
    }
    summary.runs.push(run);
}

fn collect_paths(directory: &Path) -> Result<Vec<PathBuf>, String> {
    let entries = fs::read_dir(directory)
        .map_err(|error| format!("cannot read {}: {error}", directory.display()))?;
    let mut paths = Vec::new();
    for entry in entries {
        let entry =
            entry.map_err(|error| format!("cannot read {}: {error}", directory.display()))?;
        let path = entry.path();
        if !entry
            .file_type()
            .map(|kind| kind.is_file())
            .unwrap_or(false)
        {
            continue;
        }
        if path.extension().and_then(|ext| ext.to_str()) != Some("jsonl") {
            continue;
        }
        paths.push(path);
    }
    paths.sort_by(|left, right| left.file_name().cmp(&right.file_name()));
    Ok(paths)
}

/// Analyzes every `*.jsonl` file in a directory.
pub fn analyze_directory(directory: &Path) -> Result<BatchSummary, String> {
    let mut summary = empty_summary();
    for path in collect_paths(directory)? {
        let label = file_label(&path);
        match read_run(&path) {
            Ok(run) => push_run(&mut summary, summarize_run(label, &run)),
            Err(error) => summary.failures.push(BatchFailure { file: label, error }),
        }
    }
    Ok(summary)
}

/// Analyzes one motion-run file as a one-run suite.
pub fn analyze_file(path: &Path) -> Result<BatchSummary, String> {
    let metadata =
        fs::metadata(path).map_err(|error| format!("cannot read {}: {error}", path.display()))?;
    if metadata.is_dir() {
        return analyze_directory(path);
    }
    let mut summary = empty_summary();
    let label = file_label(path);
    match read_run(path) {
        Ok(run) => push_run(&mut summary, summarize_run(label, &run)),
        Err(error) => summary.failures.push(BatchFailure { file: label, error }),
    }
    Ok(summary)
}

/// A single run's batch summary together with its evidence-bearing findings.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FileAnalysis {
    pub summary: BatchSummary,
    pub findings: Vec<Finding>,
}

/// Analyzes one motion-run file in a single read and keeps the detailed
/// findings. An unreadable file is reported in `summary.failures`, matching
/// `analyze_file`, with an empty findings list.
pub fn analyze_file_with_findings(path: &Path) -> Result<FileAnalysis, String> {
    let metadata =
        fs::metadata(path).map_err(|error| format!("cannot read {}: {error}", path.display()))?;
    if metadata.is_dir() {
        return Err(format!(
            "{} is a directory; expected a motion run file",
            path.display()
        ));
    }
    let mut summary = empty_summary();
    let label = file_label(path);
    match read_run(path) {
        Ok(run) => {
            let findings = analyze_findings(&run);
            let batch_run = summarize_run_with_findings(label, &run, &findings.findings);
            push_run(&mut summary, batch_run);
            Ok(FileAnalysis {
                summary,
                findings: findings.findings,
            })
        }
        Err(error) => {
            summary.failures.push(BatchFailure { file: label, error });
            Ok(FileAnalysis {
                summary,
                findings: Vec::new(),
            })
        }
    }
}

/// Analyzes a directory or a single file.
pub fn analyze_path(path: &Path) -> Result<BatchSummary, String> {
    analyze_file(path)
}

fn severity_count(summary: &BatchSummary, severity: FindingSeverity) -> u64 {
    summary.severity_counts.get(&severity).copied().unwrap_or(0)
}

fn total_findings(summary: &BatchSummary) -> u64 {
    summary.severity_counts.values().sum()
}

/// Compares two suites by finding rule and severity counts.
pub fn diff(base: &BatchSummary, candidate: &BatchSummary) -> DiffReport {
    let mut rules = Vec::new();
    let mut names: Vec<&String> = base
        .rule_counts
        .keys()
        .chain(candidate.rule_counts.keys())
        .collect();
    names.sort_unstable();
    names.dedup();
    let mut new_rules = Vec::new();
    let mut resolved_rules = Vec::new();
    for rule in names {
        let base_count = base.rule_counts.get(rule).copied().unwrap_or(0);
        let candidate_count = candidate.rule_counts.get(rule).copied().unwrap_or(0);
        if base_count == 0 && candidate_count > 0 {
            new_rules.push(rule.clone());
        }
        if base_count > 0 && candidate_count == 0 {
            resolved_rules.push(rule.clone());
        }
        rules.push(RuleDelta {
            rule: rule.clone(),
            base: base_count,
            candidate: candidate_count,
            delta: candidate_count as i64 - base_count as i64,
        });
    }
    let severities = [
        FindingSeverity::Info,
        FindingSeverity::Warn,
        FindingSeverity::Critical,
    ]
    .into_iter()
    .map(|severity| {
        let base_count = severity_count(base, severity);
        let candidate_count = severity_count(candidate, severity);
        SeverityDelta {
            severity,
            base: base_count,
            candidate: candidate_count,
            delta: candidate_count as i64 - base_count as i64,
        }
    })
    .collect();
    DiffReport {
        schema_version: BATCH_SCHEMA_VERSION,
        base_runs: base.runs.len(),
        candidate_runs: candidate.runs.len(),
        base_failures: base.failures.len(),
        candidate_failures: candidate.failures.len(),
        base_findings: total_findings(base),
        candidate_findings: total_findings(candidate),
        rules,
        severities,
        new_rules,
        resolved_rules,
    }
}

fn severity_line(counts: &BTreeMap<FindingSeverity, u64>) -> String {
    format!(
        "info={} warn={} critical={}",
        counts.get(&FindingSeverity::Info).copied().unwrap_or(0),
        counts.get(&FindingSeverity::Warn).copied().unwrap_or(0),
        counts.get(&FindingSeverity::Critical).copied().unwrap_or(0),
    )
}

fn optional(value: Option<f64>, suffix: &str) -> String {
    value
        .map(|value| format!("{value:.3}{suffix}"))
        .unwrap_or_else(|| "--".to_owned())
}

/// Renders a human-readable batch summary.
pub fn render_batch(summary: &BatchSummary) -> String {
    let mut out = String::new();
    writeln!(out, "XBOT findings batch").unwrap();
    writeln!(
        out,
        "runs: {}  failures: {}  samples: {}",
        summary.runs.len(),
        summary.failures.len(),
        summary.total_samples
    )
    .unwrap();
    writeln!(
        out,
        "findings: {}  severity: {}",
        total_findings(summary),
        severity_line(&summary.severity_counts)
    )
    .unwrap();
    if !summary.rule_counts.is_empty() {
        writeln!(out, "rules:").unwrap();
        for (rule, count) in &summary.rule_counts {
            writeln!(out, "  {rule}  {count}").unwrap();
        }
    }
    if !summary.runs.is_empty() {
        writeln!(out, "per run:").unwrap();
        for run in &summary.runs {
            writeln!(
                out,
                "  {}  samples={}  pitchRms={}  pitchRateRms={}  trackingErrRms={}  minBattery={}  {}",
                run.file,
                run.samples,
                optional(run.pitch_rms_deg, "deg"),
                optional(run.pitch_rate_rms_mrad_s, "mrad/s"),
                optional(run.speed_tracking_error_rms_rpm, "rpm"),
                optional(run.battery_min_v, "V"),
                severity_line(&run.severity_counts)
            )
            .unwrap();
            for (rule, count) in &run.finding_counts {
                writeln!(out, "    {rule} x{count}").unwrap();
            }
        }
    }
    if !summary.failures.is_empty() {
        writeln!(out, "failures:").unwrap();
        for failure in &summary.failures {
            writeln!(out, "  {}: {}", failure.file, failure.error).unwrap();
        }
    }
    out
}

/// Renders a human-readable diff between two suites.
pub fn render_diff(report: &DiffReport) -> String {
    let mut out = String::new();
    writeln!(out, "XBOT findings diff").unwrap();
    writeln!(
        out,
        "base: {} runs, {} failures, {} findings; candidate: {} runs, {} failures, {} findings",
        report.base_runs,
        report.base_failures,
        report.base_findings,
        report.candidate_runs,
        report.candidate_failures,
        report.candidate_findings
    )
    .unwrap();
    if report.rules.is_empty() {
        writeln!(out, "rules: no findings in either suite").unwrap();
    } else {
        writeln!(out, "rules:").unwrap();
        for delta in &report.rules {
            let marker = if delta.base == 0 && delta.candidate > 0 {
                "+"
            } else if delta.base > 0 && delta.candidate == 0 {
                "-"
            } else {
                "="
            };
            writeln!(
                out,
                "  {marker} {}  {} -> {} ({:+})",
                delta.rule, delta.base, delta.candidate, delta.delta
            )
            .unwrap();
        }
    }
    writeln!(out, "severity:").unwrap();
    for delta in &report.severities {
        let name = match delta.severity {
            FindingSeverity::Info => "info",
            FindingSeverity::Warn => "warn",
            FindingSeverity::Critical => "critical",
        };
        writeln!(
            out,
            "  {name}  {} -> {} ({:+})",
            delta.base, delta.candidate, delta.delta
        )
        .unwrap();
    }
    if !report.new_rules.is_empty() {
        writeln!(out, "new rules: {}", report.new_rules.join(", ")).unwrap();
    }
    if !report.resolved_rules.is_empty() {
        writeln!(out, "resolved rules: {}", report.resolved_rules.join(", ")).unwrap();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::record::{Frame, Gains, Geometry, Meta, MotionFrame, MotionRun};
    use std::fs;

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
            state: 3,
            authority: 1,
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

    fn divergence_run() -> MotionRun {
        MotionRun {
            meta: meta(),
            frames: (0..60)
                .map(|seq| {
                    frame(seq, |m| {
                        m.throttle = 1.0;
                        m.speed_l_rpm = 5.0;
                        m.speed_r_rpm = -5.0;
                    })
                })
                .collect(),
            events: Vec::new(),
        }
    }

    fn steady_run() -> MotionRun {
        MotionRun {
            meta: meta(),
            frames: (0..60)
                .map(|seq| {
                    frame(seq, |m| {
                        m.throttle = 0.2;
                        m.speed_l_rpm = 12.0;
                        m.speed_r_rpm = -12.0;
                    })
                })
                .collect(),
            events: Vec::new(),
        }
    }

    #[test]
    fn summary_aggregates_rule_metrics_and_severity() {
        let mut summary = empty_summary();
        push_run(
            &mut summary,
            summarize_run("bad.jsonl".to_owned(), &divergence_run()),
        );
        push_run(
            &mut summary,
            summarize_run("steady.jsonl".to_owned(), &steady_run()),
        );
        assert_eq!(summary.runs.len(), 2);
        assert_eq!(summary.total_samples, 120);
        assert_eq!(
            summary
                .rule_counts
                .get("monitor.command_response_divergence"),
            Some(&1)
        );
        assert_eq!(
            summary.severity_counts.get(&FindingSeverity::Warn),
            Some(&1)
        );
        assert!(summary.runs[1].finding_counts.is_empty());
        assert_eq!(summary.runs[0].samples, 60);
        assert!(summary.runs[0].speed_tracking_error_rms_rpm.unwrap() > 50.0);
        let text = render_batch(&summary);
        assert!(text.contains("XBOT findings batch"));
        assert!(text.contains("monitor.command_response_divergence  1"));
    }

    #[test]
    fn diff_reports_new_resolved_and_changed_rules() {
        let mut base = empty_summary();
        push_run(
            &mut base,
            summarize_run("run.jsonl".to_owned(), &divergence_run()),
        );
        let candidate = empty_summary();
        let report = diff(&base, &candidate);
        assert_eq!(report.base_findings, 1);
        assert_eq!(report.candidate_findings, 0);
        assert_eq!(report.rules.len(), 1);
        assert_eq!(report.rules[0].delta, -1);
        assert_eq!(
            report.resolved_rules,
            vec!["monitor.command_response_divergence"]
        );
        assert!(report.new_rules.is_empty());
        let reversed = diff(&candidate, &base);
        assert_eq!(
            reversed.new_rules,
            vec!["monitor.command_response_divergence"]
        );
        let text = render_diff(&report);
        assert!(text.contains("XBOT findings diff"));
        assert!(text.contains("resolved rules: monitor.command_response_divergence"));
    }

    #[test]
    fn directory_suite_keeps_failures_and_is_sorted() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("xbot-metrics-batch-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("bad.jsonl"), "not json\n").unwrap();
        // Minimal valid JSONL written by hand to exercise the real reader.
        let valid = format!(
            "{}\n{}\n",
            r#"{"kind":"meta","v":1,"createdMs":0,"source":"test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"test","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":400,"tofClearMm":600,"lidarBins":720,"lidarMinRangeMm":30,"lidarMaxRangeMm":8000}"#,
            r#"{"kind":"motion","v":1,"uptimeMs":0,"unixMs":1000,"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":false,"state":3,"authority":1,"profile":1,"pitchDeg":0.0,"rollDeg":0.0,"pitchRateMradS":0.0,"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":0.0,"speedLRpm":0.0,"currentRA":0.0,"currentLA":0.0,"batteryV":38.0,"tofDistanceMm":null,"throttle":0.0,"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}"#
        );
        fs::write(dir.join("good.jsonl"), valid).unwrap();
        fs::write(dir.join("ignore.txt"), "not a run\n").unwrap();
        let summary = analyze_directory(&dir).expect("suite");
        assert_eq!(summary.runs.len(), 1);
        assert_eq!(summary.runs[0].file, "good.jsonl");
        assert_eq!(summary.failures.len(), 1);
        assert_eq!(summary.failures[0].file, "bad.jsonl");

        let detail = analyze_file_with_findings(&dir.join("good.jsonl")).expect("detail");
        assert_eq!(detail.summary.runs.len(), 1);
        assert!(detail.findings.is_empty());
        let broken = analyze_file_with_findings(&dir.join("bad.jsonl")).expect("failure detail");
        assert_eq!(broken.summary.failures.len(), 1);
        assert!(broken.findings.is_empty());
        let _ = fs::remove_dir_all(&dir);
    }
}
