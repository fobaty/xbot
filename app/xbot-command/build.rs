//! Generates command-post navigation constants from `robot.toml`.
//!
//! The command post runs the same follower, planner and supervisor gates as
//! the robot, so its speeds, clearance, stale-scan window and match gate come
//! from the same single numeric source instead of a second set of defaults.

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=../../robot.toml");
    let root = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let source = root.join("../../robot.toml");
    let text = fs::read_to_string(&source)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", source.display()));

    let mut sections: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
    let mut section = String::new();
    for (line_number, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or_default().trim();
        if line.is_empty() {
            continue;
        }
        if let Some(name) = line
            .strip_prefix('[')
            .and_then(|rest| rest.strip_suffix(']'))
        {
            section = name.trim().to_owned();
            sections.entry(section.clone()).or_default();
            continue;
        }
        let (key, value) = line.split_once('=').unwrap_or_else(|| {
            panic!("robot.toml:{}: expected key = value", line_number + 1);
        });
        sections
            .entry(section.clone())
            .or_default()
            .insert(key.trim().to_owned(), value.trim().to_owned());
    }

    let value = |group: &str, key: &str| -> f64 {
        let raw = sections
            .get(group)
            .and_then(|values| values.get(key))
            .unwrap_or_else(|| panic!("robot.toml: missing [{group}] {key}"));
        let parsed: f64 = raw
            .parse()
            .unwrap_or_else(|_| panic!("robot.toml: [{group}] {key} is not a number: {raw}"));
        assert!(
            parsed.is_finite() && parsed > 0.0,
            "robot.toml: [{group}] {key} must be positive"
        );
        parsed
    };

    let mut output = String::from("// Generated from robot.toml by build.rs. Do not edit.\n");
    for (constant, key) in [
        ("NAV_DRIVE_MPS", "drive_mps"),
        ("NAV_MIN_DRIVE_MPS", "min_drive_mps"),
        ("NAV_TURN_MPS", "turn_mps"),
        ("NAV_LOOKAHEAD_M", "lookahead_m"),
        ("NAV_ARRIVAL_M", "arrival_m"),
        ("NAV_CLEARANCE_M", "clearance_m"),
        ("NAV_MATCH_RMS_M", "match_rms_m"),
    ] {
        output.push_str(&format!(
            "pub const {constant}: f64 = {}f64;\n",
            value("navigation", key)
        ));
    }
    assert!(
        value("navigation", "min_drive_mps") <= value("navigation", "drive_mps"),
        "robot.toml: [navigation] min_drive_mps must not exceed drive_mps"
    );
    let stale = value("lidar", "scan_stale_ms").round() as u64;
    output.push_str(&format!(
        "pub const LIDAR_SCAN_STALE_MS: u64 = {stale}u64;\n"
    ));

    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    fs::write(out.join("command_config.rs"), output).expect("write command config");
}
