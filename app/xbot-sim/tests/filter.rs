//! CLI checks for offline candidate-profile envelope filtering.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

const CANDIDATE_SET: &str = r#"{
  "schemaVersion": 1,
  "tool": "xbot-metrics test",
  "candidates": [
    {
      "profile": "speed_cascade",
      "profileId": 1,
      "role": "compiled_baseline",
      "samples": 100,
      "sampleFraction": 1.0,
      "evidence": {}
    }
  ],
  "features": {
    "pitch": {
      "pitchDeg": {"std": 0.5, "maxAbs": 3.0},
      "pitchRateMradS": {"rms": 50.0}
    },
    "speed": {
      "forwardMeanRpm": {"maxAbs": 30.0},
      "wheelImbalanceRpm": {"maxAbs": 5.0},
      "trackingErrorRpm": {"rms": 10.0}
    },
    "slip": {"fraction": {"mean": 0.2}},
    "power": {
      "currentRightA": {"maxAbs": 2.0},
      "currentLeftA": {"maxAbs": 2.5}
    },
    "profiles": {"fallbackTransitions": 0}
  }
}"#;

const LIMITS: &str = r#"{
  "maxPitchStdDeg": 2.0,
  "maxPitchRateRmsMradS": 100.0,
  "maxAbsPitchDeg": 10.0,
  "maxAbsForwardSpeedRpm": 60.0,
  "maxWheelImbalanceRpm": 20.0,
  "maxTrackingErrorRmsRpm": 30.0,
  "maxAbsSlipMean": 1.0,
  "maxAbsCurrentA": 5.0,
  "maxFallbackTransitions": 0,
  "modelErrorMarginFraction": 0.1
}"#;

fn temp_dir(label: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-sim-filter-{}-{label}", std::process::id()));
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("temp dir");
    path
}

fn filter_args(candidates: &Path, limits: &Path, format: &str) -> Vec<String> {
    [
        "--filter",
        candidates.to_str().unwrap(),
        "--limits",
        limits.to_str().unwrap(),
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
fn filter_accepts_inside_limits_and_rejects_with_margin_or_fallbacks() {
    let dir = temp_dir("cli");
    let candidates = dir.join("candidates.json");
    let limits = dir.join("limits.json");
    fs::write(&candidates, CANDIDATE_SET).unwrap();
    fs::write(&limits, LIMITS).unwrap();
    let original = fs::read_to_string(&candidates).unwrap();

    let output = run_cli(&filter_args(&candidates, &limits, "json"));
    assert!(output.status.success(), "{output:?}");
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["candidateSet"], "candidates.json");
    assert_eq!(value["acceptedCount"], 1);
    assert_eq!(value["rejectedCount"], 0);
    assert_eq!(value["candidates"][0]["accepted"], true);
    assert_eq!(value["candidates"][0]["profile"], "speed_cascade");
    assert_eq!(value["candidates"][0]["metrics"]["absCurrentA"], 2.5);
    assert!(value["note"]
        .as_str()
        .unwrap()
        .contains("never a firmware or robot.toml edit"));

    let tight = dir.join("tight.json");
    fs::write(
        &tight,
        LIMITS.replace("\"maxPitchStdDeg\": 2.0", "\"maxPitchStdDeg\": 0.54"),
    )
    .unwrap();
    let output = run_cli(&filter_args(&candidates, &tight, "json"));
    assert_eq!(output.status.code(), Some(1));
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["acceptedCount"], 0);
    assert_eq!(value["rejectedCount"], 1);
    assert!(value["candidates"][0]["reasons"][0]
        .as_str()
        .unwrap()
        .contains("pitch_std_deg"));

    let report = dir.join("report.txt");
    let output = run_cli(&filter_args(&candidates, &limits, "report"));
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(text.contains("# ACCEPT profile speed_cascade"));
    assert!(text.contains("never a firmware or robot.toml edit"));
    assert!(fs::write(&report, &text).is_ok());
    assert_eq!(fs::read_to_string(&candidates).unwrap(), original);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn filter_rejects_missing_inputs_and_invalid_limits() {
    let dir = temp_dir("errors");
    let candidates = dir.join("candidates.json");
    let limits = dir.join("limits.json");
    fs::write(&candidates, CANDIDATE_SET).unwrap();
    fs::write(&limits, LIMITS).unwrap();

    let missing = dir.join("missing.json");
    let output = run_cli(&filter_args(&candidates, &missing, "json"));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("cannot read"));

    let bad = dir.join("bad-limits.json");
    fs::write(
        &bad,
        LIMITS.replace("\"maxAbsPitchDeg\": 10.0", "\"maxAbsPitchDeg\": -1.0"),
    )
    .unwrap();
    let output = run_cli(&filter_args(&candidates, &bad, "json"));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("invalid filter limit"));

    let malformed = dir.join("malformed.json");
    fs::write(&malformed, "{not json").unwrap();
    let output = run_cli(&filter_args(&malformed, &limits, "json"));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("invalid JSON"));
    let _ = fs::remove_dir_all(&dir);
}
