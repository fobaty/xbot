//! End-to-end CLI check on a temporary recording inside the project tree.

use std::path::PathBuf;
use std::process::Command;

fn fixture() -> String {
    let meta = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-mission test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#;
    let frame = r#"{"kind":"motion","v":1,"uptimeMs":1000,"unixMs":1700000001000,"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":true,"state":3,"authority":4,"profile":1,"pitchDeg":1.25,"rollDeg":-0.5,"pitchRateMradS":120,"rollRateMradS":-34,"yawRateMradS":0,"speedRRpm":12,"speedLRpm":7,"currentRA":1.0,"currentLA":1.0,"batteryV":42.0,"tofDistanceMm":null,"throttle":0.5,"steer":0.0,"referenceTiltDeg":2.5,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":-150,"wheelRight":-350,"holdOffsetDeg":-0.75,"posR":0,"posL":0,"statusCode":0,"lidar":null}"#;
    let event = r#"{"kind":"event","v":1,"uptimeMs":1100,"unixMs":1700000001100,"level":"info","text":"armed"}"#;
    format!("{meta}\n{frame}\n{event}\n")
}

fn temp_dir(label: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-metrics-cli-{}-{label}", std::process::id()));
    let _ = std::fs::remove_dir_all(&path);
    std::fs::create_dir_all(&path).expect("temp dir");
    path
}

#[test]
fn report_and_candidate_set_are_written() {
    let dir = temp_dir("report");
    let input = dir.join("run.jsonl");
    std::fs::write(&input, fixture()).expect("fixture");
    let binary = env!("CARGO_BIN_EXE_xbot-metrics");

    let report = Command::new(binary)
        .arg(&input)
        .output()
        .expect("run report");
    assert!(report.status.success(), "{:?}", report);
    let report_text = String::from_utf8(report.stdout).unwrap();
    assert!(report_text.contains("XBOT motion feature report"));
    assert!(report_text.contains("profile: speed_cascade (1)"));
    assert!(report_text.contains("samples=1"));
    assert!(report_text.contains("events=1"));

    let json_out = dir.join("candidates.json");
    let json = Command::new(binary)
        .arg(&input)
        .args(["--format", "json", "--out"])
        .arg(&json_out)
        .output()
        .expect("run json");
    assert!(json.status.success(), "{:?}", json);
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&json_out).unwrap()).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["meta"]["robotTomlHash"], "0123456789abcdef");
    assert_eq!(value["candidates"][0]["profile"], "speed_cascade");
    assert_eq!(value["features"]["samples"], 1);
    assert_eq!(value["features"]["events"]["count"], 1);

    let missing = Command::new(binary)
        .arg(dir.join("missing.jsonl"))
        .output()
        .expect("run missing");
    assert!(!missing.status.success());
    assert!(String::from_utf8(missing.stderr)
        .unwrap()
        .contains("cannot open"));

    let _ = std::fs::remove_dir_all(&dir);
}

fn motion_run_fixture(throttle: f64, speed_left_rpm: f64, speed_right_rpm: f64) -> String {
    let meta = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"test","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":400,"tofClearMm":600,"lidarBins":720,"lidarMinRangeMm":30,"lidarMaxRangeMm":8000}"#;
    let mut lines = vec![meta.to_owned()];
    for seq in 0..60u64 {
        lines.push(format!(
            r#"{{"kind":"motion","v":1,"uptimeMs":{},"unixMs":{},"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":false,"state":3,"authority":4,"profile":1,"pitchDeg":0.0,"rollDeg":0.0,"pitchRateMradS":0.0,"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":{speed_right_rpm},"speedLRpm":{speed_left_rpm},"currentRA":2.0,"currentLA":3.0,"batteryV":39.0,"tofDistanceMm":null,"throttle":{throttle},"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}}"#,
            seq * 20,
            1_700_000_000_000u64 + seq * 20
        ));
    }
    lines.join("\n") + "\n"
}

#[test]
fn batch_summary_and_compare_work_from_the_cli() {
    let dir = temp_dir("batch");
    let binary = env!("CARGO_BIN_EXE_xbot-metrics");
    let base = dir.join("base");
    let candidate = dir.join("candidate");
    std::fs::create_dir_all(&base).unwrap();
    std::fs::create_dir_all(&candidate).unwrap();
    std::fs::write(
        base.join("motion-bad.jsonl"),
        motion_run_fixture(1.0, 5.0, -5.0),
    )
    .unwrap();
    std::fs::write(
        candidate.join("motion-good.jsonl"),
        motion_run_fixture(0.2, 12.0, -12.0),
    )
    .unwrap();

    let json = Command::new(binary)
        .args(["--findings-dir"])
        .arg(&base)
        .args(["--format", "json"])
        .output()
        .expect("batch json");
    assert!(json.status.success(), "{:?}", json);
    let value: serde_json::Value = serde_json::from_slice(&json.stdout).expect("batch JSON");
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["runs"][0]["file"], "motion-bad.jsonl");
    assert_eq!(value["runs"][0]["samples"], 60);
    assert_eq!(value["totalSamples"], 60);
    assert_eq!(
        value["ruleCounts"]["monitor.command_response_divergence"],
        1
    );
    assert_eq!(value["severityCounts"]["warn"], 1);

    let text = Command::new(binary)
        .arg("--findings-dir")
        .arg(&base)
        .output()
        .expect("batch text");
    assert!(text.status.success(), "{:?}", text);
    let text = String::from_utf8(text.stdout).unwrap();
    assert!(text.contains("XBOT findings batch"));
    assert!(text.contains("monitor.command_response_divergence"));

    let diff = Command::new(binary)
        .arg("--compare")
        .arg(&base)
        .arg(&candidate)
        .args(["--format", "json"])
        .output()
        .expect("compare json");
    assert!(diff.status.success(), "{:?}", diff);
    let value: serde_json::Value = serde_json::from_slice(&diff.stdout).expect("diff JSON");
    assert_eq!(value["baseFindings"], 1);
    assert_eq!(value["candidateFindings"], 0);
    assert_eq!(value["rules"][0]["delta"], -1);
    assert_eq!(
        value["resolvedRules"][0],
        "monitor.command_response_divergence"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn catalog_and_findings_are_available_from_the_cli() {
    let dir = temp_dir("diagnostics");
    let binary = env!("CARGO_BIN_EXE_xbot-metrics");

    let catalog = Command::new(binary)
        .arg("--catalog")
        .output()
        .expect("run catalog");
    assert!(catalog.status.success(), "{:?}", catalog);
    let catalog_value: serde_json::Value =
        serde_json::from_slice(&catalog.stdout).expect("catalog JSON");
    assert_eq!(catalog_value["schemaVersion"], 1);
    let entries = catalog_value["entries"].as_array().expect("entries");
    for id in [
        "state.balance",
        "fault.tilt_cutoff",
        "refusal.arm.tilt_limit",
        "frame.motion",
        "param.control.tilt_kp",
        "cmd.console.ARM",
        "cmd.http.post./api/arm",
        "monitor.command_response_divergence",
    ] {
        assert!(
            entries.iter().any(|entry| entry["id"] == id),
            "catalog missing {id}"
        );
    }

    // Sustained full throttle at a fraction of the commanded wheel speed,
    // plus an expected ARM refusal from tilt.
    let meta = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"test","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":400,"tofClearMm":600,"lidarBins":720,"lidarMinRangeMm":30,"lidarMaxRangeMm":8000}"#;
    let mut lines = vec![meta.to_owned()];
    for seq in 0..60u64 {
        lines.push(format!(
            r#"{{"kind":"motion","v":1,"uptimeMs":{},"unixMs":{},"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":false,"state":3,"authority":4,"profile":1,"pitchDeg":0.0,"rollDeg":0.0,"pitchRateMradS":0.0,"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":-5.0,"speedLRpm":5.0,"currentRA":2.0,"currentLA":3.0,"batteryV":39.0,"tofDistanceMm":null,"throttle":1.0,"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}}"#,
            seq * 20,
            1_700_000_000_000u64 + seq * 20
        ));
    }
    lines.push(
        r#"{"kind":"event","v":1,"uptimeMs":100,"unixMs":1700000000100,"level":"warn","text":"ARM REJECTED: tilt limit exceeded"}"#.to_owned(),
    );
    let input = dir.join("finding-run.jsonl");
    std::fs::write(&input, lines.join("\n") + "\n").expect("fixture");

    let findings = Command::new(binary)
        .arg(&input)
        .args(["--format", "findings"])
        .output()
        .expect("run findings");
    assert!(findings.status.success(), "{:?}", findings);
    let value: serde_json::Value = serde_json::from_slice(&findings.stdout).expect("findings JSON");
    assert_eq!(value["schemaVersion"], 1);
    let list = value["findings"].as_array().expect("findings");
    let divergence = list
        .iter()
        .find(|finding| finding["rule"] == "monitor.command_response_divergence")
        .expect("command response finding");
    assert_eq!(divergence["evidence"]["kind"], "command_response");
    let refusal = list
        .iter()
        .find(|finding| finding["rule"] == "monitor.arm_refusal")
        .expect("arm refusal finding");
    assert_eq!(refusal["related"][0], "refusal.arm.tilt_limit");

    let _ = std::fs::remove_dir_all(&dir);
}
