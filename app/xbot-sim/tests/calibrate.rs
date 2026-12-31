//! CLI checks for bounded deterministic longitudinal calibration.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

const META: &str = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-sim test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#;

const INITIAL_MODEL: &str = r#"{
  "motorTauS": 0.5,
  "actuatorDelayMs": 0.0,
  "frictionAccelRpmS2": 0.0,
  "dragPerS": 0.0,
  "slopeAccelRpmS2": 0.0,
  "pitchAccelPerDegRpmS2": 0.0,
  "tractionAccelRpmS2": 1000.0,
  "speedQuantizationRpm": 0.01
}"#;

const BOUNDS: &str = r#"{
  "motorTauS": {"min": 0.05, "max": 1.0},
  "actuatorDelayMs": {"min": 0.0, "max": 0.0},
  "frictionAccelRpmS2": {"min": 0.0, "max": 0.0},
  "dragPerS": {"min": 0.0, "max": 0.0},
  "slopeAccelRpmS2": {"min": 0.0, "max": 0.0},
  "pitchAccelPerDegRpmS2": {"min": 0.0, "max": 0.0},
  "tractionAccelRpmS2": {"min": 1000.0, "max": 1000.0},
  "speedQuantizationRpm": {"min": 0.01, "max": 0.01}
}"#;

fn temp_dir(label: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-sim-cal-{}-{label}", std::process::id()));
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("temp dir");
    path
}

fn synthetic_run() -> String {
    let mut lines = vec![META.to_owned()];
    let command = 0.5_f64 * 60.0;
    let tau = 0.2_f64;
    let dt = 0.02_f64;
    let quant = 0.01_f64;
    let mut speed = 0.0_f64;
    for seq in 0..80_u64 {
        if seq > 0 {
            speed += ((command - speed) / tau) * dt;
        }
        let measured = (speed / quant).round() * quant;
        let uptime_ms = seq * 20;
        lines.push(format!(
            r#"{{"kind":"motion","v":1,"uptimeMs":{uptime_ms},"unixMs":{},"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":false,"state":3,"authority":4,"profile":1,"pitchDeg":0.0,"rollDeg":0.0,"pitchRateMradS":0.0,"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":{},"speedLRpm":{},"currentRA":0.0,"currentLA":0.0,"batteryV":39.0,"tofDistanceMm":null,"throttle":0.5,"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}}"#,
            1_700_000_000_000u64 + uptime_ms,
            -measured,
            measured,
        ));
    }
    lines.join("\n") + "\n"
}

fn calibration_args(
    run: &Path,
    model: &Path,
    bounds: &Path,
    tolerance: &str,
    model_out: Option<&Path>,
) -> Vec<String> {
    let mut args: Vec<String> = vec![
        "--calibrate".to_owned(),
        run.to_str().unwrap().to_owned(),
        "--model".to_owned(),
        model.to_str().unwrap().to_owned(),
        "--bounds".to_owned(),
        bounds.to_str().unwrap().to_owned(),
        "--tolerance-rpm".to_owned(),
        tolerance.to_owned(),
        "--rounds".to_owned(),
        "12".to_owned(),
        "--format".to_owned(),
        "json".to_owned(),
    ];
    if let Some(path) = model_out {
        args.push("--model-out".to_owned());
        args.push(path.to_str().unwrap().to_owned());
    }
    args
}

fn run_cli(arguments: &[String]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_xbot-sim"))
        .args(arguments)
        .output()
        .expect("run xbot-sim")
}

#[test]
fn calibration_recovers_a_synthetic_trace_deterministically() {
    let dir = temp_dir("recover");
    let run = dir.join("run.jsonl");
    let model = dir.join("model.json");
    let bounds = dir.join("bounds.json");
    let calibrated_path = dir.join("calibrated.json");
    fs::write(&run, synthetic_run()).unwrap();
    fs::write(&model, INITIAL_MODEL).unwrap();
    fs::write(&bounds, BOUNDS).unwrap();
    let original_run = fs::read_to_string(&run).unwrap();

    let args = calibration_args(&run, &model, &bounds, "0.5", Some(&calibrated_path));
    let output = run_cli(&args);
    assert!(output.status.success(), "{output:?}");
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["run"], "run.jsonl");
    assert_eq!(value["trusted"], true);
    assert!((value["toleranceRpm"].as_f64().unwrap() - 0.5).abs() < 1e-6);
    assert!(value["initialRmsErrorRpm"].as_f64().unwrap() > 1.0);
    assert!(value["calibratedRmsErrorRpm"].as_f64().unwrap() <= 0.5);
    assert!(value["evaluations"].as_u64().unwrap() > 1);
    assert!(value["rounds"].as_u64().unwrap() >= 1);
    assert!(value["note"]
        .as_str()
        .unwrap()
        .contains("not robot numbers"));
    let tau = value["calibratedModel"]["motorTauS"].as_f64().unwrap();
    assert!((tau - 0.2).abs() < 0.02, "tau {tau}");
    assert_eq!(value["bounds"]["motorTauS"]["min"], 0.05);

    let calibrated_file: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(&calibrated_path).unwrap()).unwrap();
    assert_eq!(calibrated_file, value["calibratedModel"]);

    let second = run_cli(&calibration_args(&run, &model, &bounds, "0.5", None));
    assert!(second.status.success(), "{second:?}");
    let second_value: serde_json::Value = serde_json::from_slice(&second.stdout).unwrap();
    assert_eq!(second_value, value);
    assert_eq!(fs::read_to_string(&run).unwrap(), original_run);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn calibration_reports_untrusted_and_rejects_bad_bounds() {
    let dir = temp_dir("untrusted");
    let run = dir.join("run.jsonl");
    let model = dir.join("model.json");
    let bounds = dir.join("bounds.json");
    fs::write(&run, synthetic_run()).unwrap();
    fs::write(&model, INITIAL_MODEL).unwrap();
    fs::write(&bounds, BOUNDS).unwrap();

    let output = run_cli(&calibration_args(&run, &model, &bounds, "0.000001", None));
    assert!(!output.status.success());
    assert_eq!(output.status.code(), Some(1));
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["trusted"], false);

    let narrowed = bounds.with_file_name("narrow-bounds.json");
    fs::write(&narrowed, BOUNDS.replace(r#""max": 1.0"#, r#""max": 0.3"#)).unwrap();
    let output = run_cli(&calibration_args(&run, &model, &narrowed, "0.5", None));
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("outside its search bounds"));
    let _ = fs::remove_dir_all(&dir);
}
