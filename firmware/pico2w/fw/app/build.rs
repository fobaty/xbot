//! Generates firmware constants from `robot.toml`, the only numeric source.
//!
//! No value is duplicated in the firmware source. A missing or malformed key
//! fails the build rather than silently substituting a tuned number.

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=../../../../robot.toml");
    println!("cargo:rerun-if-changed=../memory.x");
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    fs::write(out.join("memory.x"), include_bytes!("../memory.x"))
        .unwrap_or_else(|error| panic!("cannot copy memory.x: {error}"));
    println!("cargo:rustc-link-search={}", out.display());

    let root = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let source = root.join("../../../../robot.toml");
    let text = fs::read_to_string(&source).unwrap_or_else(|error| {
        panic!("cannot read {}: {error}", source.display());
    });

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
        let previous = sections
            .entry(section.clone())
            .or_default()
            .insert(key.trim().to_owned(), value.trim().to_owned());
        assert!(previous.is_none(), "robot.toml: duplicate key {key}");
    }

    let get = |group: &str, key: &str| -> String {
        sections
            .get(group)
            .and_then(|values| values.get(key))
            .unwrap_or_else(|| panic!("robot.toml: missing [{group}] {key}"))
            .clone()
    };
    let number = |group: &str, key: &str| -> String {
        let value = get(group, key);
        let parsed: f64 = value.parse().unwrap_or_else(|_| {
            panic!("robot.toml: [{group}] {key} is not a number: {value}");
        });
        assert!(
            parsed.is_finite(),
            "robot.toml: [{group}] {key} is not finite"
        );
        value
    };
    let integer = |group: &str, key: &str| -> String {
        let value = get(group, key);
        let parsed: u32 = value.parse().unwrap_or_else(|_| {
            panic!("robot.toml: [{group}] {key} is not u32: {value}");
        });
        parsed.to_string()
    };

    let mut output = String::from("// Generated from robot.toml by build.rs. Do not edit.\n");
    for (key, group) in [
        ("BALANCE_PERIOD_MS", "balance_period_ms"),
        ("IMU_PERIOD_MS", "imu_period_ms"),
        ("ANGLE_PERIOD_MS", "angle_period_ms"),
        ("COMMAND_TIMEOUT_MS", "command_timeout_ms"),
        ("MISSION_AUTHORITY_WINDOW_MS", "mission_authority_window_ms"),
        ("RADIO_REASSERT_MS", "radio_reassert_ms"),
        ("CONSOLE_TELEMETRY_PERIOD_MS", "console_telemetry_period_ms"),
        ("CONSOLE_ARM_TIMEOUT_MS", "console_arm_timeout_ms"),
    ] {
        output.push_str(&format!(
            "pub const {key}: f32 = {}f32;\n",
            number("time", group)
        ));
    }
    for (key, group) in [
        ("VOLTAGE_FULL_V", "full_v"),
        ("VOLTAGE_WARN_V", "warn_v"),
        ("VOLTAGE_DERATE_V", "derate_v"),
        ("VOLTAGE_STOP_V", "stop_v"),
        ("TILT_LIMIT_DEG", "tilt_limit_deg"),
        ("TILT_CUTOFF_MIN_DEG", "tilt_cutoff_min_deg"),
        ("TILT_CUTOFF_MAX_DEG", "tilt_cutoff_max_deg"),
        ("WHEEL_SPEED_LIMIT_RPM", "wheel_speed_limit_rpm"),
        ("MOTOR_CURRENT_LIMIT_A", "motor_current_limit_a"),
        ("RADIO_DEADBAND_FRACTION", "radio_deadband_fraction"),
        ("REGEN_SOC_LIMIT_PERCENT", "regen_soc_limit_percent"),
        ("WHEEL_RADIUS_M", "wheel_radius_m"),
    ] {
        let group_name = if key == "WHEEL_RADIUS_M" {
            "geometry"
        } else if key.starts_with("VOLTAGE") {
            "voltage"
        } else {
            "limits"
        };
        output.push_str(&format!(
            "pub const {key}: f32 = {}f32;\n",
            number(group_name, group)
        ));
    }
    for (key, group) in [
        ("RADIO_BAUD", "radio_baud"),
        ("MISSION_BAUD", "mission_baud"),
        ("IMU_I2C_HZ", "imu_i2c_hz"),
        ("TOF_I2C_HZ", "tof_i2c_hz"),
        ("MAINBOARD_UART_BAUD", "mainboard_uart_baud"),
    ] {
        output.push_str(&format!(
            "pub const {key}: u32 = {}u32;\n",
            integer("links", group)
        ));
    }
    let bench_limit = number("bench", "motor_speed_limit");
    let parsed_limit: f32 = bench_limit
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [bench] motor_speed_limit is not f32"));
    assert!(
        parsed_limit > 0.0 && parsed_limit <= 1.0,
        "robot.toml: [bench] motor_speed_limit must be in (0, 1]"
    );
    let bench_hold: u32 = integer("bench", "motor_hold_ms")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [bench] motor_hold_ms is not u32"));
    let bench_settle: u32 = integer("bench", "motor_settle_ms")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [bench] motor_settle_ms is not u32"));
    assert!(
        bench_settle > 0 && bench_settle <= bench_hold,
        "robot.toml: [bench] motor_settle_ms must be in 1..=motor_hold_ms"
    );
    output.push_str(&format!(
        "pub const BENCH_SPEED_LIMIT: f32 = {bench_limit}f32;\n"
    ));
    output.push_str(&format!(
        "pub const BENCH_HOLD_MS: u32 = {bench_hold}u32;\n"
    ));
    output.push_str(&format!(
        "pub const BENCH_SETTLE_MS: u32 = {bench_settle}u32;\n"
    ));

    // Forward ToF assist. Every threshold is validated again by
    // `xbot_core::config::TofConfig::validate` at boot; build.rs only refuses a
    // missing or malformed key, because a silent default would change behaviour.
    let tof_integer = |key: &str| -> u32 {
        integer("tof", key).parse().unwrap_or_else(|_| {
            panic!("robot.toml: [tof] {key} is not u32");
        })
    };
    let enabled = get("tof", "enabled");
    let enabled = match enabled.as_str() {
        "true" => true,
        "false" => false,
        other => panic!("robot.toml: [tof] enabled is not a bool: {other}"),
    };
    let range_hz: u32 = tof_integer("range_hz");
    assert!(
        (1..=15).contains(&range_hz),
        "robot.toml: [tof] range_hz must be in 1..=15 (8x8 maximum)"
    );
    let flip_180 = match get("tof", "flip_180").as_str() {
        "true" => true,
        "false" => false,
        other => panic!("robot.toml: [tof] flip_180 is not a bool: {other}"),
    };
    let stop_mm: u32 = tof_integer("stop_mm");
    let clear_mm: u32 = tof_integer("clear_mm");
    let min_valid_mm: u32 = tof_integer("min_valid_mm");
    let max_valid_mm: u32 = tof_integer("max_valid_mm");
    let release_hold_ms: u32 = tof_integer("release_hold_ms");
    let stale_ms: u32 = tof_integer("stale_ms");
    let zone_raw = get("tof", "zone_mask");
    let zone_mask: u64 = zone_raw
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [tof] zone_mask is not u64: {zone_raw}"));
    for (key, value) in [
        ("stop_mm", stop_mm),
        ("clear_mm", clear_mm),
        ("min_valid_mm", min_valid_mm),
        ("max_valid_mm", max_valid_mm),
    ] {
        assert!(
            value <= u32::from(u16::MAX),
            "robot.toml: [tof] {key} exceeds u16"
        );
    }
    output.push_str(&format!("pub const TOF_ENABLED: bool = {enabled};\n"));
    output.push_str(&format!("pub const TOF_RANGE_HZ: u8 = {range_hz}u8;\n"));
    output.push_str(&format!("pub const TOF_FLIP_180: bool = {flip_180};\n"));
    output.push_str(&format!("pub const TOF_STOP_MM: u16 = {stop_mm}u16;\n"));
    output.push_str(&format!("pub const TOF_CLEAR_MM: u16 = {clear_mm}u16;\n"));
    output.push_str(&format!(
        "pub const TOF_MIN_VALID_MM: u16 = {min_valid_mm}u16;\n"
    ));
    output.push_str(&format!(
        "pub const TOF_MAX_VALID_MM: u16 = {max_valid_mm}u16;\n"
    ));
    output.push_str(&format!(
        "pub const TOF_RELEASE_HOLD_MS: u32 = {release_hold_ms}u32;\n"
    ));
    output.push_str(&format!("pub const TOF_STALE_MS: u32 = {stale_ms}u32;\n"));
    output.push_str(&format!("pub const TOF_ZONE_MASK: u64 = {zone_mask}u64;\n"));

    // Motion LED indication. The numbers stay tunable from `robot.toml`, and
    // the core validates them again at boot.
    let indicator_enabled = match get("indicator", "enabled").as_str() {
        "true" => true,
        "false" => false,
        other => panic!("robot.toml: [indicator] enabled is not a bool: {other}"),
    };
    let motion_rpm = number("indicator", "motion_rpm");
    let parsed_motion_rpm: f32 = motion_rpm
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [indicator] motion_rpm is not f32"));
    assert!(
        parsed_motion_rpm > 0.0,
        "robot.toml: [indicator] motion_rpm must be positive"
    );
    let blink_period_ms: u32 = integer("indicator", "blink_period_ms")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [indicator] blink_period_ms is not u32"));
    assert!(
        (100..=5000).contains(&blink_period_ms),
        "robot.toml: [indicator] blink_period_ms must be in 100..=5000"
    );
    let brightness: u32 = integer("indicator", "brightness")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [indicator] brightness is not u32"));
    assert!(
        (1..=255).contains(&brightness),
        "robot.toml: [indicator] brightness must be in 1..=255"
    );
    output.push_str(&format!(
        "pub const INDICATOR_ENABLED: bool = {indicator_enabled};\n"
    ));
    output.push_str(&format!(
        "pub const INDICATOR_MOTION_RPM: f32 = {motion_rpm}f32;\n"
    ));
    output.push_str(&format!(
        "pub const INDICATOR_BLINK_PERIOD_MS: u32 = {blink_period_ms}u32;\n"
    ));
    output.push_str(&format!(
        "pub const INDICATOR_BRIGHTNESS: u8 = {brightness}u8;\n"
    ));

    // Balance authority is capped in `robot.toml` so a first powered run can
    // start well below full wheel speed without touching the firmware.
    let balance_limit = number("control", "speed_limit");
    let parsed_balance_limit: f32 = balance_limit
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [control] speed_limit is not f32"));
    assert!(
        parsed_balance_limit > 0.0 && parsed_balance_limit <= 1.0,
        "robot.toml: [control] speed_limit must be in (0, 1]"
    );
    output.push_str(&format!(
        "pub const BALANCE_SPEED_LIMIT: f32 = {balance_limit}f32;\n"
    ));
    let balance_settle: u32 = integer("control", "arm_settle_ms")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [control] arm_settle_ms is not u32"));
    assert!(
        balance_settle > 0,
        "robot.toml: [control] arm_settle_ms must be positive"
    );
    output.push_str(&format!(
        "pub const BALANCE_SETTLE_MS: u32 = {balance_settle}u32;\n"
    ));
    let arm_still_rate = number("control", "arm_still_rate_deg_s");
    output.push_str(&format!(
        "pub const ARM_STILL_RATE_DEG_S: f32 = {arm_still_rate}f32;\n"
    ));
    let arm_tilt_limit = number("control", "arm_tilt_limit_deg");
    output.push_str(&format!(
        "pub const ARM_TILT_LIMIT_DEG: f32 = {arm_tilt_limit}f32;\n"
    ));
    for (key, group) in [
        ("HOLD_COMMAND_DEADBAND", "hold_command_deadband"),
        ("HOLD_SPEED_DEADBAND_RPM", "hold_speed_deadband_rpm"),
        ("HOLD_GAIN_DEG_PER_RPM_S", "hold_gain_deg_per_rpm_s"),
        ("HOLD_MAX_STEP_DEG", "hold_max_step_deg"),
        ("HOLD_LIMIT_DEG", "hold_limit_deg"),
        (
            "SETPOINT_RAMP_THROTTLE_PER_S",
            "setpoint_ramp_throttle_per_s",
        ),
        ("SETPOINT_RAMP_STEER_PER_S", "setpoint_ramp_steer_per_s"),
    ] {
        output.push_str(&format!(
            "pub const {key}: f32 = {}f32;\n",
            number("control", group)
        ));
    }
    for (key, group) in [
        ("HOLD_SETTLE_MS", "hold_settle_ms"),
        ("HOLD_WINDOW_MS", "hold_window_ms"),
        ("HOLD_MIN_SAMPLES", "hold_min_samples"),
    ] {
        let value: u32 = integer("control", group)
            .parse()
            .unwrap_or_else(|_| panic!("robot.toml: [control] {group} is not u32"));
        assert!(value > 0, "robot.toml: [control] {group} must be positive");
        output.push_str(&format!("pub const {key}: u32 = {value}u32;\n"));
    }
    // The equilibrium pitch is optional: an absent key means "never measured",
    // which keeps arming refused instead of silently assuming a level sensor.
    match sections
        .get("control")
        .and_then(|values| values.get("pitch_trim_deg"))
    {
        Some(text) => output.push_str(&format!(
            "pub const PITCH_TRIM_DEG: Option<f32> = Some({text}f32);\n"
        )),
        None => output.push_str("pub const PITCH_TRIM_DEG: Option<f32> = None;\n"),
    }
    for (key, group) in [
        ("RADIO_CENTER", "center"),
        ("RADIO_HALF_SPAN", "half_span"),
        ("RADIO_ARM_THRESHOLD", "arm_threshold"),
        ("RADIO_ARM_STICK_WINDOW", "arm_stick_window"),
    ] {
        let value: u32 = get("radio", group)
            .parse()
            .unwrap_or_else(|_| panic!("robot.toml: [radio] {group} is not u32"));
        assert!(value <= u32::from(u16::MAX), "[radio] {group} exceeds u16");
        output.push_str(&format!("pub const {key}: u16 = {value}u16;\n"));
    }

    let mut radio_channels = Vec::new();
    for (key, group) in [
        ("RADIO_STEER_CHANNEL", "steer_channel"),
        ("RADIO_THROTTLE_CHANNEL", "throttle_channel"),
        ("RADIO_ARM_CHANNEL", "arm_channel"),
    ] {
        let value: u32 = get("radio", group)
            .parse()
            .unwrap_or_else(|_| panic!("robot.toml: [radio] {group} is not u32"));
        assert!(
            value < 16,
            "robot.toml: [radio] {group} must be in 0..=15 (CRSF has 16 channels)"
        );
        radio_channels.push(value);
        output.push_str(&format!("pub const {key}: usize = {value}usize;\n"));
    }
    assert!(
        radio_channels[0] != radio_channels[1]
            && radio_channels[0] != radio_channels[2]
            && radio_channels[1] != radio_channels[2],
        "robot.toml: [radio] steer, throttle and arm channels must be distinct"
    );
    let telemetry_period_ms: u32 = get("radio", "telemetry_period_ms")
        .parse()
        .unwrap_or_else(|_| panic!("robot.toml: [radio] telemetry_period_ms is not u32"));
    assert!(
        (100..=10_000).contains(&telemetry_period_ms),
        "robot.toml: [radio] telemetry_period_ms must be in 100..=10000"
    );
    output.push_str(&format!(
        "pub const RADIO_TELEMETRY_PERIOD_MS: u32 = {telemetry_period_ms}u32;\n"
    ));

    let control = sections.get("control");
    let angle_keys = ["tilt_kp", "tilt_ki", "tilt_kd"];
    let angle_present = angle_keys
        .iter()
        .all(|key| control.and_then(|values| values.get(*key)).is_some());
    let angle_any = angle_keys
        .iter()
        .any(|key| control.and_then(|values| values.get(*key)).is_some());
    assert!(
        !angle_any || angle_present,
        "robot.toml: [control] must define tilt_kp, tilt_ki and tilt_kd together"
    );
    // The speed loop is not optional: a wheel-speed command proportional to
    // tilt has no stiffness, so the mainboard's SPD_MODE needs the outer loop to
    // define a speed equilibrium. The firmware refuses to build a half cascade.
    let speed_keys = ["speed_kp", "speed_ki", "speed_kd"];
    let speed_present = speed_keys
        .iter()
        .all(|key| control.and_then(|values| values.get(*key)).is_some());
    let speed_any = speed_keys
        .iter()
        .any(|key| control.and_then(|values| values.get(*key)).is_some());
    assert!(
        !speed_any || speed_present,
        "robot.toml: [control] must define speed_kp, speed_ki and speed_kd together"
    );
    assert!(
        angle_present == speed_present,
        "robot.toml: [control] must define the angle and speed gains together"
    );
    if angle_present {
        output.push_str("pub const BALANCE_CONFIG: Option<xbot_core::control::SpeedBalanceConfig> = Some(xbot_core::control::SpeedBalanceConfig {\n");
        for key in angle_keys.iter().chain(speed_keys.iter()) {
            output.push_str(&format!("    {key}: {}f32,\n", number("control", key)));
        }
        for key in ["steering_gain", "integral_limit"] {
            output.push_str(&format!("    {key}: {}f32,\n", number("control", key)));
        }
        for key in ["drive_tilt_limit_deg", "drive_speed_limit_rpm"] {
            output.push_str(&format!("    {key}: {}f32,\n", number("control", key)));
        }
        let standstill_scale: f32 = number("control", "standstill_speed_scale")
            .parse()
            .unwrap_or_else(|_| panic!("robot.toml: [control] standstill_speed_scale is not f32"));
        assert!(
            (0.0..=1.0).contains(&standstill_scale),
            "robot.toml: [control] standstill_speed_scale must be in 0..=1"
        );
        let standstill_blend: f32 = number("control", "standstill_speed_blend_throttle")
            .parse()
            .unwrap_or_else(|_| {
                panic!("robot.toml: [control] standstill_speed_blend_throttle is not f32")
            });
        assert!(
            standstill_blend > 0.0 && standstill_blend <= 1.0,
            "robot.toml: [control] standstill_speed_blend_throttle must be in (0, 1]"
        );
        output.push_str(&format!(
            "    standstill_speed_scale: {standstill_scale}f32,\n"
        ));
        output.push_str(&format!(
            "    standstill_speed_blend_throttle: {standstill_blend}f32,\n"
        ));
        output.push_str("});\n");
    } else {
        output.push_str(
            "pub const BALANCE_CONFIG: Option<xbot_core::control::SpeedBalanceConfig> = None;\n",
        );
    }

    let destination = out.join("robot_config.rs");
    fs::write(&destination, output).unwrap_or_else(|error| {
        panic!("cannot write {}: {error}", destination.display());
    });
}
