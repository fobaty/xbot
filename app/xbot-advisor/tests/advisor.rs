//! End-to-end and library checks on temporary recordings inside the project tree.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use xbot_advisor::{
    load_dataset, load_model, predict_run, propose_profile, save_model, write_label, AdvisorError,
    Condition, Model, MODEL_SCHEMA_VERSION,
};

struct RunSpec {
    pitch_mean_deg: f64,
    pitch_amp_deg: f64,
    pitch_rate_mrad_s: f64,
    throttle: f64,
    speed_left_rpm: f64,
    speed_right_rpm: f64,
    current_a: f64,
    hold_active: bool,
}

fn motion_run(spec: &RunSpec) -> String {
    let meta = r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-advisor test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#;
    let mut lines = vec![meta.to_owned()];
    for seq in 0..60u64 {
        let pitch = spec.pitch_mean_deg + spec.pitch_amp_deg * (seq as f64 * 0.7).sin();
        lines.push(format!(
            r#"{{"kind":"motion","v":1,"uptimeMs":{},"unixMs":{},"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":{},"state":3,"authority":4,"profile":1,"pitchDeg":{pitch},"rollDeg":0.0,"pitchRateMradS":{},"rollRateMradS":0.0,"yawRateMradS":0.0,"speedRRpm":{},"speedLRpm":{},"currentRA":{},"currentLA":{},"batteryV":39.0,"tofDistanceMm":null,"throttle":{},"steer":0.0,"referenceTiltDeg":0.0,"angleIntegral":0,"common":0,"differential":0,"wheelLeft":0,"wheelRight":0,"holdOffsetDeg":0.0,"posR":0,"posL":0,"statusCode":0,"lidar":null}}"#,
            seq * 20,
            1_700_000_000_000u64 + seq * 20,
            spec.hold_active,
            spec.pitch_rate_mrad_s,
            spec.speed_right_rpm,
            spec.speed_left_rpm,
            spec.current_a,
            spec.current_a,
            spec.throttle,
        ));
    }
    lines.join("\n") + "\n"
}

fn smooth_spec(forward_rpm: f64) -> RunSpec {
    RunSpec {
        pitch_mean_deg: 0.0,
        pitch_amp_deg: 0.05,
        pitch_rate_mrad_s: 0.0,
        throttle: 0.5,
        speed_left_rpm: forward_rpm,
        speed_right_rpm: -forward_rpm,
        current_a: 1.0,
        hold_active: false,
    }
}

fn carpet_spec(forward_rpm: f64) -> RunSpec {
    RunSpec {
        pitch_mean_deg: -0.6,
        pitch_amp_deg: 0.6,
        pitch_rate_mrad_s: 220.0,
        throttle: 0.5,
        speed_left_rpm: forward_rpm + 1.5,
        speed_right_rpm: -forward_rpm + 1.5,
        current_a: 6.5,
        hold_active: true,
    }
}

fn uphill_spec(forward_rpm: f64) -> RunSpec {
    RunSpec {
        pitch_mean_deg: 3.0,
        pitch_amp_deg: 0.4,
        pitch_rate_mrad_s: 90.0,
        throttle: 0.5,
        speed_left_rpm: forward_rpm,
        speed_right_rpm: -forward_rpm,
        current_a: 4.0,
        hold_active: true,
    }
}

fn temp_dir(label: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("xbot-advisor-{}-{label}", std::process::id()));
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("temp dir");
    path
}

fn run_cli(arguments: &[&std::ffi::OsStr]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_xbot-advisor"))
        .args(arguments)
        .output()
        .expect("run xbot-advisor")
}

fn write_run(directory: &Path, name: &str, spec: &RunSpec) -> PathBuf {
    let path = directory.join(name);
    fs::write(&path, motion_run(spec)).expect("write run");
    path
}

#[test]
fn label_train_predict_flow_is_deterministic_and_read_only() {
    let dir = temp_dir("flow");
    let smooth_a = write_run(&dir, "smooth-a.jsonl", &smooth_spec(30.0));
    let smooth_b = write_run(&dir, "smooth-b.jsonl", &smooth_spec(28.0));
    let carpet_a = write_run(&dir, "carpet-a.jsonl", &carpet_spec(14.0));
    let carpet_b = write_run(&dir, "carpet-b.jsonl", &carpet_spec(16.0));
    let originals: Vec<String> = [&smooth_a, &smooth_b, &carpet_a, &carpet_b]
        .into_iter()
        .map(|path| fs::read_to_string(path).unwrap())
        .collect();

    let cases = [
        (&smooth_a, "smooth_floor", "level hallway"),
        (&smooth_b, "smooth_floor", "level hallway"),
        (&carpet_a, "carpet", "short pile"),
        (&carpet_b, "carpet", "short pile"),
    ];
    for (run, condition, notes) in cases {
        let output = run_cli(&[
            "label".as_ref(),
            run.as_os_str(),
            "--condition".as_ref(),
            condition.as_ref(),
            "--notes".as_ref(),
            notes.as_ref(),
        ]);
        assert!(output.status.success(), "{output:?}");
        let sidecar = run.with_file_name(format!(
            "{}.label.json",
            run.file_stem().unwrap().to_str().unwrap()
        ));
        let value: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&sidecar).unwrap()).unwrap();
        assert_eq!(value["schemaVersion"], 1);
        assert_eq!(value["run"], run.file_name().unwrap().to_str().unwrap());
        assert_eq!(value["condition"], condition);
        assert_eq!(value["notes"], notes);
    }

    let smooth_sidecar = smooth_a.with_file_name("smooth-a.label.json");
    let before_force = fs::read_to_string(&smooth_sidecar).unwrap();
    let refused = run_cli(&[
        "label".as_ref(),
        smooth_a.as_os_str(),
        "--condition".as_ref(),
        "carpet".as_ref(),
    ]);
    assert!(!refused.status.success());
    assert!(String::from_utf8_lossy(&refused.stderr).contains("already exists"));
    assert_eq!(fs::read_to_string(&smooth_sidecar).unwrap(), before_force);

    let forced = run_cli(&[
        "label".as_ref(),
        smooth_a.as_os_str(),
        "--condition".as_ref(),
        "smooth_floor".as_ref(),
        "--notes".as_ref(),
        "level hallway rechecked".as_ref(),
        "--force".as_ref(),
    ]);
    assert!(forced.status.success(), "{forced:?}");
    let value: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(&smooth_sidecar).unwrap()).unwrap();
    assert_eq!(value["notes"], "level hallway rechecked");

    let model_a = dir.join("model-a.json");
    let model_b = dir.join("model-b.json");
    for model in [&model_a, &model_b] {
        let output = run_cli(&[
            "train".as_ref(),
            dir.as_os_str(),
            "--model".as_ref(),
            model.as_os_str(),
        ]);
        assert!(output.status.success(), "{output:?}");
    }
    let model_text = fs::read_to_string(&model_a).unwrap();
    assert_eq!(model_text, fs::read_to_string(&model_b).unwrap());
    let model_value: serde_json::Value = serde_json::from_str(&model_text).unwrap();
    assert_eq!(model_value["schemaVersion"], MODEL_SCHEMA_VERSION);
    assert_eq!(model_value["featureNames"].as_array().unwrap().len(), 10);
    assert_eq!(model_value["conditions"][0], "smooth_floor");
    assert_eq!(model_value["conditions"][1], "carpet");
    assert_eq!(model_value["training"]["examples"], 4);
    assert_eq!(model_value["training"]["classCounts"]["smooth_floor"], 2);
    assert_eq!(model_value["training"]["classCounts"]["carpet"], 2);
    assert_eq!(model_value["training"]["runs"][0], "carpet-a.jsonl");

    let prediction = run_cli(&[
        "predict".as_ref(),
        smooth_b.as_os_str(),
        "--model".as_ref(),
        model_a.as_os_str(),
        "--format".as_ref(),
        "json".as_ref(),
    ]);
    assert!(prediction.status.success(), "{prediction:?}");
    let value: serde_json::Value = serde_json::from_slice(&prediction.stdout).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["run"], "smooth-b.jsonl");
    assert_eq!(value["condition"], "smooth_floor");
    assert_eq!(value["proposedProfile"]["id"], 1);
    assert_eq!(value["proposedProfile"]["name"], "speed_cascade");
    let probability_sum: f64 = value["probabilities"]
        .as_object()
        .unwrap()
        .values()
        .map(|value| value.as_f64().unwrap())
        .sum();
    assert!((probability_sum - 1.0).abs() < 1e-9);
    assert!(value["note"].as_str().unwrap().contains("advisory only"));

    let prediction = run_cli(&[
        "predict".as_ref(),
        carpet_b.as_os_str(),
        "--model".as_ref(),
        model_a.as_os_str(),
        "--format".as_ref(),
        "json".as_ref(),
    ]);
    assert!(prediction.status.success(), "{prediction:?}");
    let value: serde_json::Value = serde_json::from_slice(&prediction.stdout).unwrap();
    assert_eq!(value["condition"], "carpet");
    assert!(value["proposedProfile"].is_null());
    assert!(value["note"]
        .as_str()
        .unwrap()
        .contains("no validated compiled profile"));

    let out = dir.join("prediction.json");
    let report = run_cli(&[
        "predict".as_ref(),
        smooth_b.as_os_str(),
        "--model".as_ref(),
        model_a.as_os_str(),
        "--out".as_ref(),
        out.as_os_str(),
    ]);
    assert!(report.status.success(), "{report:?}");
    let text = fs::read_to_string(&out).unwrap();
    assert!(text.contains("condition: smooth_floor"));
    assert!(text.contains("proposed profile: speed_cascade (1)"));

    for (path, original) in [&smooth_a, &smooth_b, &carpet_a, &carpet_b]
        .into_iter()
        .zip(&originals)
    {
        assert_eq!(&fs::read_to_string(path).unwrap(), original);
    }

    let missing = run_cli(&[
        "predict".as_ref(),
        smooth_b.as_os_str(),
        "--model".as_ref(),
        dir.join("missing-model.json").as_os_str(),
    ]);
    assert!(!missing.status.success());
    assert!(String::from_utf8_lossy(&missing.stderr).contains("invalid model"));

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn dataset_and_label_errors_name_the_cause() {
    let dir = temp_dir("errors");
    let good = write_run(&dir, "good.jsonl", &smooth_spec(30.0));
    write_label(&good, Condition::SmoothFloor, "", false).expect("label good run");
    assert!(matches!(
        write_label(&good, Condition::Carpet, "", false),
        Err(AdvisorError::LabelExists(_))
    ));
    assert!(write_label(&good, Condition::Carpet, "", true).is_ok());
    let single = load_dataset(&dir).expect("single labeled run");
    assert_eq!(single.len(), 1);
    assert!(matches!(
        Model::train(&single),
        Err(AdvisorError::Training(_))
    ));

    let unlabeled = write_run(&dir, "unlabeled.jsonl", &smooth_spec(30.0));
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::MissingLabel(_))
    ));
    fs::remove_file(&unlabeled).unwrap();

    let orphan = dir.join("orphan.label.json");
    fs::write(&orphan, "{}").unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::OrphanLabel(_))
    ));
    fs::remove_file(&orphan).unwrap();

    let label_path = good.with_file_name("good.label.json");
    let mut label: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(&label_path).unwrap()).unwrap();
    label["run"] = serde_json::Value::String("other.jsonl".to_owned());
    fs::write(&label_path, label.to_string()).unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::Label { .. })
    ));

    label["run"] = serde_json::Value::String("good.jsonl".to_owned());
    label["schemaVersion"] = serde_json::Value::from(2);
    fs::write(&label_path, label.to_string()).unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::Label { .. })
    ));

    label["schemaVersion"] = serde_json::Value::from(1);
    label["condition"] = serde_json::Value::String("lava".to_owned());
    fs::write(&label_path, label.to_string()).unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::Label { .. })
    ));

    fs::write(&label_path, "{not json").unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::Label { .. })
    ));
    write_label(&good, Condition::SmoothFloor, "", true).expect("restore label");

    let corrupt = write_run(&dir, "corrupt.jsonl", &smooth_spec(30.0));
    let corrupt_label = corrupt.with_file_name("corrupt.label.json");
    fs::write(
        &corrupt_label,
        r#"{"schemaVersion":1,"run":"corrupt.jsonl","condition":"smooth_floor","notes":""}"#,
    )
    .unwrap();
    fs::write(&corrupt, "{\"kind\":\"meta\"}\n").unwrap();
    assert!(matches!(
        load_dataset(&dir),
        Err(AdvisorError::Recording { .. })
    ));
    fs::remove_file(&corrupt).unwrap();
    fs::remove_file(&corrupt_label).unwrap();

    let stationary = RunSpec {
        throttle: 0.0,
        speed_left_rpm: 0.0,
        speed_right_rpm: 0.0,
        ..smooth_spec(0.0)
    };
    let stationary_path = write_run(&dir, "stationary.jsonl", &stationary);
    assert!(matches!(
        write_label(&stationary_path, Condition::SmoothFloor, "", false),
        Err(AdvisorError::MissingFeature {
            feature: "slip_estimate_mean",
            ..
        })
    ));
    assert!(!stationary_path
        .with_file_name("stationary.label.json")
        .exists());

    assert!(matches!(
        write_label(&dir.join("notes.txt"), Condition::SmoothFloor, "", false),
        Err(AdvisorError::Label { .. })
    ));

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn evaluate_reports_holdout_accuracy_confusion_and_unseen_class() {
    let dir = temp_dir("evaluate");
    let train = dir.join("train");
    let holdout = dir.join("holdout");
    fs::create_dir_all(&train).unwrap();
    fs::create_dir_all(&holdout).unwrap();

    let smooth = write_run(&train, "smooth.jsonl", &smooth_spec(30.0));
    let carpet = write_run(&train, "carpet.jsonl", &carpet_spec(14.0));
    write_label(&smooth, Condition::SmoothFloor, "", false).unwrap();
    write_label(&carpet, Condition::Carpet, "", false).unwrap();
    let model = dir.join("model.json");
    let trained = run_cli(&[
        "train".as_ref(),
        train.as_os_str(),
        "--model".as_ref(),
        model.as_os_str(),
    ]);
    assert!(trained.status.success(), "{trained:?}");

    let hold_smooth = write_run(&holdout, "smooth-hold.jsonl", &smooth_spec(29.0));
    let hold_carpet = write_run(&holdout, "carpet-hold.jsonl", &carpet_spec(15.0));
    let hold_uphill = write_run(&holdout, "uphill-hold.jsonl", &uphill_spec(22.0));
    write_label(&hold_smooth, Condition::SmoothFloor, "", false).unwrap();
    write_label(&hold_carpet, Condition::Carpet, "", false).unwrap();
    write_label(&hold_uphill, Condition::Uphill, "", false).unwrap();
    let originals: Vec<String> = [&hold_smooth, &hold_carpet, &hold_uphill]
        .into_iter()
        .map(|path| fs::read_to_string(path).unwrap())
        .collect();

    let output = run_cli(&[
        "evaluate".as_ref(),
        holdout.as_os_str(),
        "--model".as_ref(),
        model.as_os_str(),
        "--format".as_ref(),
        "json".as_ref(),
    ]);
    assert!(output.status.success(), "{output:?}");
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(value["schemaVersion"], 1);
    assert_eq!(value["modelConditions"][0], "smooth_floor");
    assert_eq!(value["modelConditions"][1], "carpet");
    assert_eq!(value["examples"], 3);
    assert_eq!(value["correct"], 2);
    let accuracy = value["accuracy"].as_f64().unwrap();
    assert!((accuracy - 2.0 / 3.0).abs() < 1e-12);
    let classes: Vec<&str> = value["classes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|class| class.as_str().unwrap())
        .collect();
    assert_eq!(classes, ["smooth_floor", "carpet", "uphill"]);
    let confusion = value["confusion"].as_array().unwrap();
    assert_eq!(confusion.len(), 9);
    let cell_total: usize = confusion
        .iter()
        .map(|cell| cell["count"].as_u64().unwrap() as usize)
        .sum();
    assert_eq!(cell_total, 3);
    assert!(confusion
        .iter()
        .any(|cell| { cell["expected"] == "uphill" && cell["count"] == 1 }));

    let results = value["results"].as_array().unwrap();
    assert_eq!(results.len(), 3);
    let smooth_result = results
        .iter()
        .find(|result| result["run"] == "smooth-hold.jsonl")
        .unwrap();
    assert_eq!(smooth_result["expected"], "smooth_floor");
    assert_eq!(smooth_result["predicted"], "smooth_floor");
    assert_eq!(smooth_result["correct"], true);
    assert_eq!(smooth_result["proposedProfile"]["id"], 1);
    let uphill_result = results
        .iter()
        .find(|result| result["run"] == "uphill-hold.jsonl")
        .unwrap();
    assert_eq!(uphill_result["expected"], "uphill");
    assert_eq!(uphill_result["correct"], false);
    assert!(matches!(
        uphill_result["predicted"].as_str(),
        Some("smooth_floor" | "carpet")
    ));

    let report = run_cli(&[
        "evaluate".as_ref(),
        holdout.as_os_str(),
        "--model".as_ref(),
        model.as_os_str(),
    ]);
    assert!(report.status.success(), "{report:?}");
    let text = String::from_utf8(report.stdout).unwrap();
    assert!(text.contains("examples: 3"));
    assert!(text.contains("correct: 2"));
    assert!(text.contains("accuracy: 0.667"));
    assert!(text.contains("uphill-hold.jsonl"));
    assert!(text.contains("mismatch"));
    assert!(text.contains("no pass/fail threshold"));

    for (path, original) in [&hold_smooth, &hold_carpet, &hold_uphill]
        .into_iter()
        .zip(&originals)
    {
        assert_eq!(&fs::read_to_string(path).unwrap(), original);
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn model_validation_rejects_tampered_documents() {
    let dir = temp_dir("model");
    let smooth = write_run(&dir, "smooth.jsonl", &smooth_spec(30.0));
    let carpet = write_run(&dir, "carpet.jsonl", &carpet_spec(14.0));
    write_label(&smooth, Condition::SmoothFloor, "", false).unwrap();
    write_label(&carpet, Condition::Carpet, "", false).unwrap();
    let dataset = load_dataset(&dir).expect("labeled dataset");
    let model = Model::train(&dataset).expect("train model");
    let path = dir.join("model.json");
    save_model(&path, &model).expect("save model");
    assert_eq!(load_model(&path).expect("load model"), model);

    let prediction = predict_run(&smooth, &model).expect("predict");
    assert_eq!(prediction.condition, Condition::SmoothFloor);
    assert!(prediction.confidence > 0.5);
    assert_eq!(propose_profile(Condition::SmoothFloor).unwrap().id, 1);
    for condition in Condition::ALL {
        if condition != Condition::SmoothFloor {
            assert!(propose_profile(condition).is_none());
        }
    }

    let mut bad = model.clone();
    bad.schema_version = 2;
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("schemaVersion"))
    ));
    let mut bad = model.clone();
    bad.feature_names.swap(0, 1);
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("featureNames"))
    ));
    let mut bad = model.clone();
    bad.normalization.scale[0] = 0.0;
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("normalization"))
    ));
    let mut bad = model.clone();
    bad.weights[0][0] = f64::NAN;
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("weights"))
    ));
    let mut bad = model.clone();
    bad.biases[0] = f64::INFINITY;
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("biases"))
    ));
    let mut bad = model.clone();
    bad.training.examples += 1;
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("training"))
    ));
    let mut bad = model.clone();
    bad.training.class_counts.remove("carpet");
    assert!(matches!(
        bad.validate(),
        Err(AdvisorError::InvalidModel("training"))
    ));

    let mut tampered = serde_json::to_value(&model).unwrap();
    tampered["extra"] = serde_json::Value::Bool(true);
    fs::write(&path, tampered.to_string()).unwrap();
    assert!(matches!(load_model(&path), Err(AdvisorError::Model { .. })));

    let mut tampered = serde_json::to_value(&model).unwrap();
    tampered["schemaVersion"] = serde_json::Value::from(99);
    fs::write(&path, tampered.to_string()).unwrap();
    assert!(matches!(
        load_model(&path),
        Err(AdvisorError::InvalidModel("schemaVersion"))
    ));

    let _ = fs::remove_dir_all(&dir);
}
