//! Generates mission-service constants from `robot.toml`, the only numeric
//! source. The service must not duplicate a limit that the firmware also uses.

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=../../robot.toml");

    let root = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let source = root.join("../../robot.toml");
    let text = fs::read_to_string(&source).unwrap_or_else(|error| {
        panic!("cannot read {}: {error}", source.display());
    });

    // Stable source identity for recordings. FNV-1a is enough to tell two
    // robot.toml revisions apart and needs no extra build dependency.
    let source_hash = {
        let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
        for byte in text.as_bytes() {
            hash ^= u64::from(*byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
        format!("{hash:016x}")
    };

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
    let number = |group: &str, key: &str| -> f64 {
        let value = get(group, key);
        value.parse().unwrap_or_else(|_| {
            panic!("robot.toml: [{group}] {key} is not a number: {value}");
        })
    };
    let finite = |group: &str, key: &str| -> f64 {
        let value = number(group, key);
        assert!(
            value.is_finite(),
            "robot.toml: [{group}] {key} is not finite"
        );
        value
    };
    let integer = |group: &str, key: &str| -> u32 {
        let value = get(group, key);
        value.parse().unwrap_or_else(|_| {
            panic!("robot.toml: [{group}] {key} is not u32: {value}");
        })
    };
    let maybe = |group: &str, key: &str| -> Option<String> {
        sections
            .get(group)
            .and_then(|values| values.get(key))
            .cloned()
    };
    let boolean = |group: &str, key: &str| -> bool {
        let value = get(group, key);
        match value.as_str() {
            "true" => true,
            "false" => false,
            _ => panic!("robot.toml: [{group}] {key} is not true or false: {value}"),
        }
    };

    let mut output = String::from("// Generated from robot.toml by build.rs. Do not edit.\n");
    output.push_str(&format!(
        "pub const ROBOT_TOML_HASH: &str = \"{source_hash}\";\n"
    ));
    let imu_mount_raw = get("imu", "mount");
    let imu_mount = imu_mount_raw
        .strip_prefix('"')
        .and_then(|value| value.strip_suffix('"'))
        .unwrap_or(&imu_mount_raw);
    assert!(
        !imu_mount.trim().is_empty(),
        "robot.toml: [imu] mount must not be empty"
    );
    output.push_str(&format!("pub const IMU_MOUNT: &str = {imu_mount:?};\n"));
    let mission_baud = integer("links", "mission_baud");
    output.push_str(&format!(
        "pub const MISSION_BAUD: u32 = {mission_baud}u32;\n"
    ));

    let lidar_baud = integer("links", "lidar_baud");
    assert!(
        (9_600..=4_000_000).contains(&lidar_baud),
        "robot.toml: [links] lidar_baud is outside 9600..=4000000"
    );
    output.push_str(&format!("pub const LIDAR_BAUD: u32 = {lidar_baud}u32;\n"));

    // Whole-degree bins keep the angle mapping exact and make a scan easy to
    // compare against a manual protractor during calibration.
    let lidar_bins = integer("lidar", "bins");
    assert!(
        (360..=3600).contains(&lidar_bins) && lidar_bins % 360 == 0,
        "robot.toml: [lidar] bins must be a multiple of 360 in 360..=3600"
    );
    let lidar_min = integer("lidar", "min_range_mm");
    let lidar_max = integer("lidar", "max_range_mm");
    assert!(
        (30..=25_000).contains(&lidar_min) && lidar_min < lidar_max && lidar_max <= 25_000,
        "robot.toml: [lidar] ranges must satisfy 30 <= min < max <= 25000"
    );
    let lidar_stale = integer("lidar", "scan_stale_ms");
    assert!(
        lidar_stale > 0,
        "robot.toml: [lidar] scan_stale_ms must be positive"
    );
    output.push_str(&format!(
        "pub const LIDAR_BINS: usize = {lidar_bins}usize;\n"
    ));
    output.push_str(&format!(
        "pub const LIDAR_MIN_RANGE_MM: u16 = {lidar_min}u16;\n"
    ));
    output.push_str(&format!(
        "pub const LIDAR_MAX_RANGE_MM: u16 = {lidar_max}u16;\n"
    ));
    output.push_str(&format!(
        "pub const LIDAR_MIRROR: bool = {};\n",
        boolean("lidar", "mirror")
    ));
    let lidar_mount_yaw = finite("lidar", "mount_yaw_deg");
    output.push_str(&format!(
        "pub const LIDAR_MOUNT_YAW_DEG: f64 = {lidar_mount_yaw:?}f64;\n"
    ));
    let lidar_mount_z = finite("lidar", "mount_z_m");
    assert!(
        lidar_mount_z > 0.0 && lidar_mount_z <= 2.0,
        "robot.toml: [lidar] mount_z_m must be positive and at most 2 m"
    );
    output.push_str(&format!(
        "pub const LIDAR_MOUNT_Z_M: f64 = {lidar_mount_z:?}f64;\n"
    ));
    output.push_str(&format!(
        "pub const LIDAR_SCAN_STALE_MS: u64 = {lidar_stale}u64;\n"
    ));

    // Forward ToF visualization and mask metadata. The Pico owns the gate; the
    // page only displays the mask and thresholds the same robot.toml defines.
    let tof_zone_mask: u64 = get("tof", "zone_mask").parse().unwrap_or_else(|_| {
        panic!("robot.toml: [tof] zone_mask is not u64");
    });
    let tof_stop_mm = integer("tof", "stop_mm");
    let tof_clear_mm = integer("tof", "clear_mm");
    let tof_max_valid_mm = integer("tof", "max_valid_mm");
    let tof_enabled = boolean("tof", "enabled");
    output.push_str(&format!(
        "pub const TOF_ZONE_MASK: u64 = {tof_zone_mask}u64;\n"
    ));
    output.push_str(&format!("pub const TOF_ENABLED: bool = {tof_enabled};\n"));
    output.push_str(&format!("pub const TOF_STOP_MM: u16 = {tof_stop_mm}u16;\n"));
    output.push_str(&format!(
        "pub const TOF_CLEAR_MM: u16 = {tof_clear_mm}u16;\n"
    ));
    output.push_str(&format!(
        "pub const TOF_MAX_VALID_MM: u16 = {tof_max_valid_mm}u16;\n"
    ));

    // Audio capture is perception only. The rate is a robot number because the
    // same microphone will later feed the Pico wake path, and the VAD gate is
    // measured against the assembled chassis, not guessed in deployment.
    let audio_rate = integer("audio", "sample_rate_hz");
    assert!(
        (8_000..=48_000).contains(&audio_rate),
        "robot.toml: [audio] sample_rate_hz is outside 8000..=48000"
    );
    output.push_str(&format!(
        "pub const AUDIO_SAMPLE_RATE_HZ: u32 = {audio_rate}u32;\n"
    ));
    let audio_gain = finite("audio", "gain_db");
    assert!(
        (-24.0..=36.0).contains(&audio_gain),
        "robot.toml: [audio] gain_db is outside -24..=36"
    );
    output.push_str(&format!(
        "pub const AUDIO_GAIN_DB: f32 = {audio_gain}f32;\n"
    ));
    let audio_vad = finite("audio", "vad_dbfs");
    assert!(
        (-90.0..=-10.0).contains(&audio_vad),
        "robot.toml: [audio] vad_dbfs is outside -90..=-10"
    );
    output.push_str(&format!(
        "pub const AUDIO_VAD_DBFS: f32 = {audio_vad}f32;\n"
    ));
    let audio_hangover = integer("audio", "vad_hangover_ms");
    assert!(
        audio_hangover <= 2_000,
        "robot.toml: [audio] vad_hangover_ms is above 2000"
    );
    output.push_str(&format!(
        "pub const AUDIO_VAD_HANGOVER_MS: u32 = {audio_hangover}u32;\n"
    ));
    let audio_clip = finite("audio", "max_clip_seconds");
    assert!(
        (1.0..=30.0).contains(&audio_clip),
        "robot.toml: [audio] max_clip_seconds is outside 1..=30"
    );
    output.push_str(&format!(
        "pub const AUDIO_MAX_CLIP_SECONDS: f32 = {audio_clip}f32;\n"
    ));
    let noise_margin = finite("audio", "noise_event_margin_db");
    assert!(
        (3.0..=30.0).contains(&noise_margin),
        "robot.toml: [audio] noise_event_margin_db is outside 3..=30"
    );
    output.push_str(&format!(
        "pub const AUDIO_NOISE_EVENT_MARGIN_DB: f32 = {noise_margin}f32;\n"
    ));
    let noise_floor = finite("audio", "noise_event_floor_dbfs");
    assert!(
        (-80.0..=-20.0).contains(&noise_floor),
        "robot.toml: [audio] noise_event_floor_dbfs is outside -80..=-20"
    );
    output.push_str(&format!(
        "pub const AUDIO_NOISE_EVENT_FLOOR_DBFS: f32 = {noise_floor}f32;\n"
    ));
    let noise_clip = finite("audio", "noise_event_clip_seconds");
    assert!(
        (5.0..=30.0).contains(&noise_clip),
        "robot.toml: [audio] noise_event_clip_seconds is outside 5..=30"
    );
    output.push_str(&format!(
        "pub const AUDIO_NOISE_EVENT_CLIP_SECONDS: f32 = {noise_clip}f32;\n"
    ));
    let playback_volume = integer("audio", "playback_volume");
    assert!(
        playback_volume <= 100,
        "robot.toml: [audio] playback_volume is above 100"
    );
    output.push_str(&format!(
        "pub const AUDIO_PLAYBACK_VOLUME: u8 = {playback_volume}u8;\n"
    ));
    let speech_volume = integer("audio", "speech_volume");
    assert!(
        speech_volume <= 100,
        "robot.toml: [audio] speech_volume is above 100"
    );
    output.push_str(&format!(
        "pub const AUDIO_PLAYBACK_SPEECH_VOLUME: u8 = {speech_volume}u8;\n"
    ));
    let speech_rate = integer("audio", "speech_rate_wpm");
    assert!(
        (80..=450).contains(&speech_rate),
        "robot.toml: [audio] speech_rate_wpm is outside 80..=450"
    );
    output.push_str(&format!(
        "pub const AUDIO_SPEECH_RATE_WPM: u32 = {speech_rate}u32;\n"
    ));

    // Camera capture and the advisory vision heuristic are perception only.
    // Geometry and rates live here because they are robot numbers; whether a
    // camera is fitted and where snapshots go are deployment facts.
    let camera_width = integer("camera", "width");
    let camera_height = integer("camera", "height");
    assert!(
        (64..=1920).contains(&camera_width) && (64..=1080).contains(&camera_height),
        "robot.toml: [camera] width must be 64..=1920 and height 64..=1080"
    );
    output.push_str(&format!(
        "pub const CAMERA_WIDTH: u32 = {camera_width}u32;\n"
    ));
    output.push_str(&format!(
        "pub const CAMERA_HEIGHT: u32 = {camera_height}u32;\n"
    ));
    let camera_fps = integer("camera", "fps");
    assert!(
        (1..=30).contains(&camera_fps),
        "robot.toml: [camera] fps is outside 1..=30"
    );
    output.push_str(&format!("pub const CAMERA_FPS: u32 = {camera_fps}u32;\n"));
    let camera_quality = integer("camera", "quality");
    assert!(
        (10..=100).contains(&camera_quality),
        "robot.toml: [camera] quality is outside 10..=100"
    );
    output.push_str(&format!(
        "pub const CAMERA_JPEG_QUALITY: u8 = {camera_quality}u8;\n"
    ));
    let camera_timeout = integer("camera", "snapshot_timeout_ms");
    assert!(
        (500..=30_000).contains(&camera_timeout),
        "robot.toml: [camera] snapshot_timeout_ms is outside 500..=30000"
    );
    output.push_str(&format!(
        "pub const CAMERA_SNAPSHOT_TIMEOUT_MS: u64 = {camera_timeout}u64;\n"
    ));
    let camera_idle = integer("camera", "stream_idle_ms");
    assert!(
        (1_000..=600_000).contains(&camera_idle),
        "robot.toml: [camera] stream_idle_ms is outside 1000..=600000"
    );
    output.push_str(&format!(
        "pub const CAMERA_STREAM_IDLE_MS: u64 = {camera_idle}u64;\n"
    ));
    let advisory_interval = integer("camera", "advisory_interval_ms");
    assert!(
        (100..=10_000).contains(&advisory_interval),
        "robot.toml: [camera] advisory_interval_ms is outside 100..=10000"
    );
    output.push_str(&format!(
        "pub const CAMERA_ADVISORY_INTERVAL_MS: u64 = {advisory_interval}u64;\n"
    ));
    let advisory_grid = integer("camera", "advisory_grid");
    assert!(
        (4..=64).contains(&advisory_grid),
        "robot.toml: [camera] advisory_grid is outside 4..=64"
    );
    output.push_str(&format!(
        "pub const CAMERA_ADVISORY_GRID: usize = {advisory_grid}usize;\n"
    ));
    let camera_motion = finite("camera", "motion_threshold");
    let camera_scene = finite("camera", "scene_threshold");
    assert!(
        camera_motion > 0.0 && camera_scene > camera_motion,
        "robot.toml: [camera] thresholds must satisfy 0 < motion_threshold < scene_threshold"
    );
    output.push_str(&format!(
        "pub const CAMERA_MOTION_THRESHOLD: f32 = {camera_motion}f32;\n"
    ));
    output.push_str(&format!(
        "pub const CAMERA_SCENE_THRESHOLD: f32 = {camera_scene}f32;\n"
    ));
    let camera_dark = finite("camera", "dark_luma");
    assert!(
        (0.0..=128.0).contains(&camera_dark),
        "robot.toml: [camera] dark_luma is outside 0..=128"
    );
    output.push_str(&format!(
        "pub const CAMERA_DARK_LUMA: f32 = {camera_dark}f32;\n"
    ));
    let camera_cooldown = integer("camera", "event_cooldown_ms");
    assert!(
        camera_cooldown <= 600_000,
        "robot.toml: [camera] event_cooldown_ms is above 600000"
    );
    output.push_str(&format!(
        "pub const CAMERA_EVENT_COOLDOWN_MS: u64 = {camera_cooldown}u64;\n"
    ));

    let authority_window = finite("time", "mission_authority_window_ms");
    let command_timeout = finite("time", "command_timeout_ms");
    assert!(authority_window > 0.0);
    assert!(command_timeout > 0.0);
    output.push_str(&format!(
        "pub const MISSION_AUTHORITY_WINDOW_MS: f32 = {authority_window}f32;\n"
    ));
    output.push_str(&format!(
        "pub const COMMAND_TIMEOUT_MS: f32 = {command_timeout}f32;\n"
    ));
    let degraded_speed_fraction = finite("mission", "degraded_speed_fraction");
    assert!(
        degraded_speed_fraction > 0.0 && degraded_speed_fraction <= 1.0,
        "robot.toml: [mission] degraded_speed_fraction must be in (0, 1]"
    );
    output.push_str(&format!(
        "pub const MISSION_DEGRADED_SPEED_FRACTION: f32 = {degraded_speed_fraction}f32;\n"
    ));
    // The page must be told why an ARM request did not take. Four authority
    // windows leave room for a telemetry cycle without masking a refusal.
    output.push_str(&format!(
        "pub const MISSION_ARM_ACK_MS: u64 = {}u64;\n",
        (authority_window * 4.0).ceil() as u64
    ));

    for (key, group) in [
        ("VOLTAGE_WARN_V", "warn_v"),
        ("VOLTAGE_DERATE_V", "derate_v"),
        ("VOLTAGE_STOP_V", "stop_v"),
        ("WHEEL_SPEED_LIMIT_RPM", "wheel_speed_limit_rpm"),
        ("TILT_LIMIT_DEG", "tilt_limit_deg"),
    ] {
        let group_name = if key.starts_with("VOLTAGE") {
            "voltage"
        } else {
            "limits"
        };
        output.push_str(&format!(
            "pub const {key}: f32 = {}f32;\n",
            finite(group_name, group)
        ));
    }
    output.push_str(&format!(
        "pub const WHEEL_RADIUS_M: f32 = {}f32;\n",
        finite("geometry", "wheel_radius_m")
    ));

    // Odometry needs two bench measurements. They are optional so the service
    // builds and records before the bench exists; both or neither must be
    // present, because half a geometry cannot produce a pose.
    let ticks_per_rev = maybe("geometry", "ticks_per_rev");
    let wheelbase_m = maybe("geometry", "wheelbase_m");
    match (&ticks_per_rev, &wheelbase_m) {
        (Some(ticks), Some(base)) => {
            let ticks: u32 = ticks.parse().unwrap_or_else(|_| {
                panic!("robot.toml: [geometry] ticks_per_rev is not u32: {ticks}")
            });
            assert!(
                (1..=1_000_000).contains(&ticks),
                "robot.toml: [geometry] ticks_per_rev is outside 1..=1000000"
            );
            let base: f64 = base.parse().unwrap_or_else(|_| {
                panic!("robot.toml: [geometry] wheelbase_m is not a number: {base}")
            });
            assert!(
                (0.05..=2.0).contains(&base),
                "robot.toml: [geometry] wheelbase_m is outside 0.05..=2.0"
            );
            output.push_str(&format!(
                "pub const WHEEL_TICKS_PER_REV: Option<u32> = Some({ticks}u32);\n"
            ));
            output.push_str(&format!(
                "pub const WHEELBASE_M: Option<f64> = Some({base}f64);\n"
            ));
        }
        (None, None) => {
            output.push_str("pub const WHEEL_TICKS_PER_REV: Option<u32> = None;\n");
            output.push_str("pub const WHEELBASE_M: Option<f64> = None;\n");
        }
        _ => panic!("robot.toml: [geometry] needs both ticks_per_rev and wheelbase_m, or neither"),
    }
    output.push_str(&format!(
        "pub const DRIVE_SPEED_LIMIT_RPM: f32 = {}f32;\n",
        finite("control", "drive_speed_limit_rpm")
    ));
    let speed_limit = finite("control", "speed_limit");
    assert!(
        speed_limit > 0.0 && speed_limit <= 1.0,
        "robot.toml: [control] speed_limit must be in (0, 1]"
    );
    output.push_str(&format!(
        "pub const BALANCE_SPEED_LIMIT: f32 = {speed_limit}f32;\n"
    ));
    let arm_settle = integer("control", "arm_settle_ms");
    assert!(
        arm_settle > 0,
        "robot.toml: [control] arm_settle_ms must be positive"
    );
    output.push_str(&format!(
        "pub const BALANCE_SETTLE_MS: u32 = {arm_settle}u32;\n"
    ));
    output.push_str(&format!(
        "pub const ARM_STILL_RATE_DEG_S: f32 = {}f32;\n",
        finite("control", "arm_still_rate_deg_s")
    ));
    output.push_str(&format!(
        "pub const ARM_TILT_LIMIT_DEG: f32 = {}f32;\n",
        finite("control", "arm_tilt_limit_deg")
    ));
    output.push_str(&format!(
        "pub const INTEGRAL_LIMIT: f32 = {}f32;\n",
        finite("control", "integral_limit")
    ));
    output.push_str(&format!(
        "pub const DRIVE_TILT_LIMIT_DEG: f32 = {}f32;\n",
        finite("control", "drive_tilt_limit_deg")
    ));
    match maybe("control", "pitch_trim_deg") {
        Some(_) => output.push_str(&format!(
            "pub const PITCH_TRIM_DEG: Option<f32> = Some({}f32);\n",
            finite("control", "pitch_trim_deg")
        )),
        None => output.push_str("pub const PITCH_TRIM_DEG: Option<f32> = None;\n"),
    }
    // The follower works in metres per second; the mission link carries the
    // firmware's normalised axes. Both conversions need the differential gain,
    // so it comes from the same file the firmware reads.
    output.push_str(&format!(
        "pub const STEERING_GAIN: f64 = {}f64;\n",
        finite("control", "steering_gain")
    ));
    output.push_str(&format!(
        "pub const MAINBOARD_RPM_PER_COMMAND: f64 = {}f64;\n",
        finite("control", "mainboard_rpm_per_command")
    ));

    // Navigation tuning. It is a robot number like the rest: the follower and
    // the planner take their defaults from the algorithm, the mission service
    // takes the speeds from here.
    for (constant, key) in [
        ("NAV_DRIVE_MPS", "drive_mps"),
        ("NAV_MIN_DRIVE_MPS", "min_drive_mps"),
        ("NAV_TURN_MPS", "turn_mps"),
        ("NAV_LOOKAHEAD_M", "lookahead_m"),
        ("NAV_ARRIVAL_M", "arrival_m"),
        ("NAV_CLEARANCE_M", "clearance_m"),
        ("NAV_MATCH_RMS_M", "match_rms_m"),
    ] {
        let value = finite("navigation", key);
        assert!(
            value > 0.0,
            "robot.toml: [navigation] {key} must be positive"
        );
        output.push_str(&format!("pub const {constant}: f64 = {value}f64;\n"));
    }
    assert!(
        finite("navigation", "min_drive_mps") <= finite("navigation", "drive_mps"),
        "robot.toml: [navigation] min_drive_mps must not exceed drive_mps"
    );

    for (constant, key) in [
        ("MAPPING_DRIVE_MAX_THROTTLE", "max_throttle"),
        ("MAPPING_DRIVE_MAX_STEER", "max_steer"),
    ] {
        let value = finite("mapping", key);
        assert!(
            (0.0..=1.0).contains(&value) && value > 0.0,
            "robot.toml: [mapping] {key} must be in (0, 1]"
        );
        output.push_str(&format!("pub const {constant}: f32 = {value}f32;\n"));
    }
    for (constant, key) in [
        ("MAPPING_DRIVE_MAX_RATE_PER_S", "max_rate_per_s"),
        ("MAPPING_DRIVE_MAX_ACCEL_PER_S2", "max_accel_per_s2"),
        ("MAPPING_DRIVE_MAX_JERK_PER_S3", "max_jerk_per_s3"),
    ] {
        let value = finite("mapping", key);
        assert!(value > 0.0, "robot.toml: [mapping] {key} must be positive");
        output.push_str(&format!("pub const {constant}: f32 = {value}f32;\n"));
    }

    for (constant, key) in [
        ("MANUAL_DRIVE_MAX_RATE_PER_S", "max_rate_per_s"),
        ("MANUAL_DRIVE_MAX_ACCEL_PER_S2", "max_accel_per_s2"),
        ("MANUAL_DRIVE_MAX_JERK_PER_S3", "max_jerk_per_s3"),
        ("MANUAL_DRIVE_STEER_RATE_PER_S", "steer_rate_per_s"),
    ] {
        let value = finite("drive", key);
        assert!(value > 0.0, "robot.toml: [drive] {key} must be positive");
        output.push_str(&format!("pub const {constant}: f32 = {value}f32;\n"));
    }

    let deadband = finite("mission", "deadband_fraction");
    assert!(
        (0.0..1.0).contains(&deadband),
        "robot.toml: [mission] deadband_fraction must be in 0..1"
    );
    output.push_str(&format!(
        "pub const MISSION_DEADBAND_FRACTION: f32 = {deadband}f32;\n"
    ));

    let control_period = finite("mission", "control_period_ms");
    assert!(
        control_period > 0.0 && control_period < authority_window,
        "robot.toml: [mission] control_period_ms must be positive and shorter than \
         [time] mission_authority_window_ms"
    );
    output.push_str(&format!(
        "pub const MISSION_CONTROL_PERIOD_MS: u64 = {}u64;\n",
        control_period.round() as u64
    ));

    let telemetry_timeout = finite("mission", "telemetry_timeout_ms");
    assert!(
        telemetry_timeout > command_timeout,
        "robot.toml: [mission] telemetry_timeout_ms must exceed [time] command_timeout_ms"
    );
    output.push_str(&format!(
        "pub const MISSION_TELEMETRY_TIMEOUT_MS: u64 = {}u64;\n",
        telemetry_timeout.round() as u64
    ));

    // Bench limits are compiled from the same table as the Pico so the page
    // shows what the firmware will enforce, never a separately guessed number.
    let bench_limit = finite("bench", "motor_speed_limit");
    assert!(
        bench_limit > 0.0 && bench_limit <= 1.0,
        "robot.toml: [bench] motor_speed_limit must be in (0, 1]"
    );
    output.push_str(&format!(
        "pub const BENCH_SPEED_LIMIT: f32 = {bench_limit}f32;\n"
    ));
    let bench_hold = integer("bench", "motor_hold_ms");
    let bench_settle = integer("bench", "motor_settle_ms");
    assert!(
        bench_settle > 0 && bench_settle <= bench_hold,
        "robot.toml: [bench] motor_settle_ms must be in 1..=motor_hold_ms"
    );
    output.push_str(&format!(
        "pub const BENCH_HOLD_MS: u64 = {}u64;\n",
        bench_hold
    ));
    output.push_str(&format!(
        "pub const BENCH_SETTLE_MS: u64 = {}u64;\n",
        bench_settle
    ));
    for (constant, key) in [
        ("BENCH_DEFAULT_TILT_KP", "tilt_kp"),
        ("BENCH_DEFAULT_TILT_KI", "tilt_ki"),
        ("BENCH_DEFAULT_TILT_KD", "tilt_kd"),
        ("BENCH_DEFAULT_SPEED_KP", "speed_kp"),
        ("BENCH_DEFAULT_SPEED_KI", "speed_ki"),
        ("BENCH_DEFAULT_SPEED_KD", "speed_kd"),
    ] {
        let value = finite("control", key);
        assert!(
            (0.0..=1.0).contains(&value),
            "robot.toml: [control] {key} must be in 0..=1"
        );
        output.push_str(&format!("pub const {constant}: f32 = {value}f32;\n"));
    }

    let frame_period = finite("time", "console_telemetry_period_ms");
    assert!(
        frame_period > 0.0,
        "robot.toml: [time] console_telemetry_period_ms must be positive"
    );
    output.push_str(&format!(
        "pub const ROBOT_TELEMETRY_PERIOD_MS: f32 = {frame_period}f32;\n"
    ));

    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    fs::write(out.join("mission_config.rs"), output).expect("write mission config");
}
