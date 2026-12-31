//! CLI checks for offline longitudinal replay using temporary recordings.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

const META: &str = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-sim test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#;

fn temp_dir(label: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-sim-{}-{label}", std::process::id()));
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("temp dir");
    path
}

fn motion_run(forward_rpms: &[f64]) -> String {
    let mut lines = vec![META.to_owned()];
    for (seq, forward_rpm) in forward_rpms.iter().enumerate() {
        let uptime_ms = seq as u64 * 20;
        lines.push(format!(
            r#"{{"kind":"motion","v":1,"uptimeMs":{uptime_ms},"unixMs":{},"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":false,"state":3,"authority":4,"profile":1,"pitchDeg":0.0,"rollDeg":0.0,"pitchRateMradS":0.0,"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":{},"speedLRpm":{},"currentRA":0.0,"currentLA":0.0,"batteryV":39.0,"tofDistanceMm":null,"throttle":0.5,"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}}"#,
            1_700_000_000_000u64 + uptime_ms,
            -forward_rpm,
            forward_rpm,
        ));
    }
    lines.join("\n") + "\n"
}

fn replay_args(path: &Path, tolerance: &str, format: &str) -> Vec<String> {
    [
        "--replay",
        path.to_str().unwrap(),
        "--motor-tau-s",
        "0.2",
        "--actuator-delay-ms",
        "0",
        "--friction-rpm-s2",
        "0",
        "--drag-per-s",
        "0",
        "--slope-rpm-s2",
        "0",
        "--pitch-gain-rpm-s2-deg",
        "0",
        "--traction-rpm-s2",
        "1000",
        "--quantization-rpm",
        "0.01",
        "--tolerance-rpm",
        tolerance,
        "--format",
        format,
    ]
    .into_iter()
    .map(str::to_owned)
    .collect()
}

fn run_cli(arguments: &[String]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_xbot-sim"))
        .args(arguments)
        .output()
        .expect("run xbot-sim")
}

#[test]
fn replay_cli_reports_trusted_and_untrusted_runs_without_editing_inputs() {
    let dir = temp_dir("cli");
    let level = dir.join("level.jsonl");
    fs::write(&level, motion_run(&[30.0; 10])).expect("write level run");
    let original = fs::read_to_string(&level).unwrap();

    let output = run_cli(&replay_args(&level, "1.0", "json"));
    assert!(output.status.success(), "{output:?}");
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["run"], "level.jsonl");
    assert_eq!(value["framesTotal"], 10);
    assert_eq!(value["framesUsed"], 10);
    assert_eq!(value["skippedFrames"], 0);
    assert_eq!(value["trusted"], true);
    assert_eq!(value["rmsErrorRpm"], 0.0);
    assert_eq!(value["toleranceRpm"], 1.0);
    assert_eq!(value["model"]["motorTauS"], 0.2);
    assert!(value["note"]
        .as_str()
        .unwrap()
        .contains("not sufficient for robot trust"));

    let report = dir.join("report.txt");
    let mut args = replay_args(&level, "1.0", "report");
    args.extend(["--out".to_owned(), report.to_str().unwrap().to_owned()]);
    let output = run_cli(&args);
    assert!(output.status.success(), "{output:?}");
    assert!(output.stdout.is_empty());
    let text = fs::read_to_string(&report).unwrap();
    assert!(text.contains("# replay: level.jsonl"));
    assert!(text.contains("# VERDICT: within tolerance"));
    assert!(text.contains("not sufficient for robot trust"));

    let jump = dir.join("jump.jsonl");
    let mut speeds = vec![0.0];
    speeds.extend([30.0; 9]);
    fs::write(&jump, motion_run(&speeds)).expect("write jump run");
    let output = run_cli(&replay_args(&jump, "2.0", "json"));
    assert!(!output.status.success());
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["trusted"], false);
    assert!(value["rmsErrorRpm"].as_f64().unwrap() > 15.0, "{value}");

    assert_eq!(fs::read_to_string(&level).unwrap(), original);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn replay_cli_reports_missing_and_malformed_inputs() {
    let dir = temp_dir("errors");
    let missing = dir.join("missing.jsonl");
    let output = run_cli(&replay_args(&missing, "1.0", "json"));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("cannot read"));

    let bad = dir.join("bad.jsonl");
    fs::write(&bad, "not json\n").unwrap();
    let output = run_cli(&replay_args(&bad, "1.0", "json"));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("invalid recording"));

    let _ = fs::remove_dir_all(&dir);
}
