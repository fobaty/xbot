//! End-to-end CLI check on a temporary recording inside the project tree.

use std::path::PathBuf;
use std::process::Command;

fn fixture() -> String {
    let meta = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-mission test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#;
    let frame = r#"{"kind":"motion","v":1,"uptimeMs":1000,"unixMs":1700000001000,"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":true,"state":3,"authority":4,"profile":1,"pitchDeg":1.25,"rollDeg":-0.5,"pitchRateMradS":120,"rollRateMradS":-34,"yawRateMradS":0,"speedRRpm":12,"speedLRpm":7,"currentRA":1.0,"currentLA":1.0,"batteryV":42.0,"tofDistanceMm":null,"throttle":0.5,"steer":0.0,"referenceTiltDeg":2.5,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":-150,"wheelRight":-350,"holdOffsetDeg":-0.75,"posR":0,"posL":0,"statusCode":0,"lidar":null}"#;
    let event = r#"{"kind":"event","v":1,"uptimeMs":1100,"unixMs":1700000001100,"level":"info","text":"armed"}"#;
    format!("{meta}\n{frame}\n{event}\n")
}

fn temp_dir() -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-metrics-cli-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&path);
    std::fs::create_dir_all(&path).expect("temp dir");
    path
}

#[test]
fn report_and_candidate_set_are_written() {
    let dir = temp_dir();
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
