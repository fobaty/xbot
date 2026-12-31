//! Human-readable feature report.

use std::fmt::Write as _;

use crate::candidates::notes;
use crate::features::{RunFeatures, Stats};
use crate::record::Meta;

/// Renders the feature report. The output is pure text; no file is touched.
pub fn render_report(meta: &Meta, features: &RunFeatures) -> String {
    let mut out = String::new();
    writeln!(out, "XBOT motion feature report").unwrap();
    writeln!(out, "source: {}", meta.source).unwrap();
    writeln!(out, "created: {} (unix ms)", meta.created_ms).unwrap();
    writeln!(out, "robot.toml hash: {}", meta.robot_toml_hash).unwrap();
    writeln!(out, "imu mount: {}", meta.imu_mount).unwrap();
    writeln!(out, "profile: {} ({})", meta.profile_name, meta.profile).unwrap();
    writeln!(
        out,
        "limits: drive {} rpm, wheel {} rpm",
        meta.drive_speed_limit_rpm, meta.wheel_speed_limit_rpm
    )
    .unwrap();
    writeln!(
        out,
        "gains: tilt kp={} ki={} kd={}, speed kp={} ki={} kd={}",
        meta.gains.tilt_kp,
        meta.gains.tilt_ki,
        meta.gains.tilt_kd,
        meta.gains.speed_kp,
        meta.gains.speed_ki,
        meta.gains.speed_kd
    )
    .unwrap();
    writeln!(
        out,
        "geometry: wheel radius {} m, wheelbase {}, ticks/rev {}",
        meta.geometry.wheel_radius_m,
        option_display(meta.geometry.wheelbase_m, "m"),
        option_display(meta.geometry.ticks_per_rev.map(|v| v as f64), "ticks"),
    )
    .unwrap();
    writeln!(
        out,
        "tof: {} (stop {} mm, clear {} mm, zone mask 0x{:x})",
        if meta.tof_enabled {
            "enabled"
        } else {
            "disabled"
        },
        meta.tof_stop_mm,
        meta.tof_clear_mm,
        meta.tof_zone_mask
    )
    .unwrap();
    writeln!(
        out,
        "lidar: {} bins, {}..{} mm",
        meta.lidar_bins, meta.lidar_min_range_mm, meta.lidar_max_range_mm
    )
    .unwrap();

    writeln!(out).unwrap();
    writeln!(out, "Frames").unwrap();
    writeln!(
        out,
        "  samples={} duration={} ms meanInterval={} ms estimatedHz={} maxInterval={} ms nonMonotonic={}",
        features.samples,
        features.timing.duration_ms,
        fmt_opt(features.timing.mean_interval_ms, 2),
        fmt_opt(features.timing.estimated_hz, 2),
        features
            .timing
            .max_interval_ms
            .map_or_else(|| "--".to_owned(), |value| value.to_string()),
        features.timing.non_monotonic_intervals,
    )
    .unwrap();
    writeln!(
        out,
        "  events={} {}",
        features.events.count,
        format_counts(&features.events.by_level)
    )
    .unwrap();

    writeln!(out).unwrap();
    writeln!(out, "Sensors and profiles").unwrap();
    writeln!(
        out,
        "  imu: present={} ({}), fresh={} ({} of frames)",
        features.sensors.imu_present,
        fmt_percent(features.sensors.imu_present, features.samples),
        features.sensors.imu_fresh,
        fmt_percent(features.sensors.imu_fresh, features.samples),
    )
    .unwrap();
    writeln!(
        out,
        "  feedback: present={} ({}), fresh={} ({} of frames)",
        features.sensors.feedback_present,
        fmt_percent(features.sensors.feedback_present, features.samples),
        features.sensors.feedback_fresh,
        fmt_percent(features.sensors.feedback_fresh, features.samples),
    )
    .unwrap();
    writeln!(
        out,
        "  authority samples: console={} radio={} mission={} none={}",
        features.authorities.console_samples,
        features.authorities.radio_samples,
        features.authorities.mission_samples,
        features.authorities.none_samples,
    )
    .unwrap();
    writeln!(
        out,
        "  profiles: speed_cascade={} inactive={} unknown={} transitions={} fallbacks={}",
        features.profiles.speed_cascade_samples,
        features.profiles.inactive_samples,
        features.profiles.unknown_samples,
        features.profiles.transitions,
        features.profiles.fallback_transitions,
    )
    .unwrap();
    if let Some(transition) = &features.profiles.last_transition {
        writeln!(
            out,
            "  last profile transition at {} ms: {} -> {}",
            transition.uptime_ms, transition.from, transition.to
        )
        .unwrap();
    }
    if !features.profiles.status_codes.is_empty() {
        writeln!(
            out,
            "  mainboard status codes: {}",
            format_counts(&features.profiles.status_codes)
        )
        .unwrap();
    }

    writeln!(out).unwrap();
    writeln!(out, "Zero-command hold").unwrap();
    writeln!(
        out,
        "  active samples={} ({} of frames)",
        features.hold.active_samples,
        fmt_percent(features.hold.active_samples, features.samples),
    )
    .unwrap();
    write_stats(
        &mut out,
        "hold offset deg",
        features.hold.offset_deg.as_ref(),
        "deg",
        3,
    );
    writeln!(
        out,
        "  HOLD_STATUS frames={} stale={} active={} frozen={} at_bound={} rollback_max={} limit={}",
        features.hold.status_samples,
        features.hold.status_stale_samples,
        features.hold.status_active_samples,
        features.hold.status_frozen_samples,
        features.hold.status_at_bound_samples,
        features
            .hold
            .rollback_count_max
            .map_or_else(|| "--".to_owned(), |value| value.to_string()),
        features
            .hold
            .limit_deg
            .map_or_else(|| "--".to_owned(), |value| format!("{value:.2} deg")),
    )
    .unwrap();

    writeln!(out).unwrap();
    writeln!(out, "Pitch and attitude").unwrap();
    write_stats(
        &mut out,
        "pitch",
        features.pitch.pitch_deg.as_ref(),
        "deg",
        3,
    );
    write_stats(
        &mut out,
        "pitch tracking error",
        features.pitch.tracking_error_deg.as_ref(),
        "deg",
        3,
    );
    write_stats(
        &mut out,
        "reference tilt",
        features.pitch.reference_tilt_deg.as_ref(),
        "deg",
        3,
    );
    write_stats(
        &mut out,
        "pitch rate",
        features.pitch.pitch_rate_mrad_s.as_ref(),
        "mrad/s",
        1,
    );
    write_stats(&mut out, "roll", features.pitch.roll_deg.as_ref(), "deg", 3);
    write_stats(
        &mut out,
        "yaw rate",
        features.pitch.yaw_rate_mrad_s.as_ref(),
        "mrad/s",
        1,
    );

    writeln!(out).unwrap();
    writeln!(out, "Speed and command tracking").unwrap();
    write_stats(
        &mut out,
        "throttle",
        features.speed.throttle.as_ref(),
        "",
        3,
    );
    write_stats(&mut out, "steer", features.speed.steer.as_ref(), "", 3);
    write_stats(
        &mut out,
        "commanded wheel rpm (throttle * drive limit)",
        features.speed.commanded_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "measured forward rpm",
        features.speed.forward_mean_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "speed tracking error",
        features.speed.tracking_error_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "right rpm",
        features.speed.speed_right_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "left rpm",
        features.speed.speed_left_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "wheel speed imbalance",
        features.speed.wheel_imbalance_rpm.as_ref(),
        "rpm",
        2,
    );
    write_stats(
        &mut out,
        "left wheel command",
        features.speed.wheel_left_command.as_ref(),
        "milli-command",
        1,
    );
    write_stats(
        &mut out,
        "right wheel command",
        features.speed.wheel_right_command.as_ref(),
        "milli-command",
        1,
    );
    writeln!(
        out,
        "  throttle/speed correlation: {}",
        fmt_opt(features.speed.throttle_speed_correlation, 3)
    )
    .unwrap();

    writeln!(out).unwrap();
    writeln!(
        out,
        "Longitudinal slip estimate (|commanded| >= {} rpm)",
        features.slip.threshold_rpm
    )
    .unwrap();
    writeln!(out, "  samples={}", features.slip.samples).unwrap();
    write_stats(
        &mut out,
        "slip fraction (commanded - measured) / commanded",
        features.slip.fraction.as_ref(),
        "",
        3,
    );

    writeln!(out).unwrap();
    writeln!(
        out,
        "ToF gate ({}; stop {} mm, clear {} mm)",
        if features.tof.enabled {
            "enabled"
        } else {
            "disabled"
        },
        features.tof.stop_mm,
        features.tof.clear_mm
    )
    .unwrap();
    writeln!(
        out,
        "  fresh samples={} ({}), blocked samples={} ({} of fresh), blocked episodes={}",
        features.tof.fresh_samples,
        fmt_percent(features.tof.fresh_samples, features.samples),
        features.tof.blocked_samples,
        fmt_percent(features.tof.blocked_samples, features.tof.fresh_samples),
        features.tof.blocked_episodes,
    )
    .unwrap();
    writeln!(
        out,
        "  blocked while forward throttle > 0: {} samples",
        features.tof.blocked_while_forward_command
    )
    .unwrap();
    write_stats(
        &mut out,
        "gate distance",
        features.tof.distance_mm.as_ref(),
        "mm",
        1,
    );

    writeln!(out).unwrap();
    writeln!(out, "LiDAR reference").unwrap();
    writeln!(
        out,
        "  refs={} missing={} stale={} ({} of refs), clearance refs={}",
        features.lidar.refs,
        features.lidar.missing_refs,
        features.lidar.stale_refs,
        fmt_percent(features.lidar.stale_refs, features.lidar.refs),
        features.lidar.clearance_refs,
    )
    .unwrap();
    write_stats(
        &mut out,
        "front clearance",
        features.lidar.front_clearance_mm.as_ref(),
        "mm",
        1,
    );
    write_stats(
        &mut out,
        "coverage",
        features.lidar.coverage.as_ref(),
        "",
        3,
    );
    write_stats(&mut out, "points", features.lidar.points.as_ref(), "", 1);
    write_stats(
        &mut out,
        "scan age",
        features.lidar.age_ms.as_ref(),
        "ms",
        1,
    );

    writeln!(out).unwrap();
    writeln!(out, "Power").unwrap();
    write_stats(
        &mut out,
        "battery",
        features.power.battery_v.as_ref(),
        "V",
        2,
    );
    write_stats(
        &mut out,
        "right current",
        features.power.current_right_a.as_ref(),
        "A",
        2,
    );
    write_stats(
        &mut out,
        "left current",
        features.power.current_left_a.as_ref(),
        "A",
        2,
    );

    writeln!(out).unwrap();
    writeln!(out, "Notes").unwrap();
    for note in notes(meta, features) {
        writeln!(out, "  - {note}").unwrap();
    }
    out
}

fn write_stats(out: &mut String, label: &str, stats: Option<&Stats>, unit: &str, digits: usize) {
    match stats {
        None => writeln!(out, "  {label}: --").unwrap(),
        Some(stats) => {
            let bracket = if unit.is_empty() {
                String::new()
            } else {
                format!(" [{unit}]")
            };
            writeln!(
                out,
                "  {label}: mean={} std={} p05..p95={}..{} min..max={}..{} rms={} maxAbs={} (n={}){bracket}",
                fmt_value(stats.mean, digits),
                fmt_value(stats.std, digits),
                fmt_value(stats.p05, digits),
                fmt_value(stats.p95, digits),
                fmt_value(stats.min, digits),
                fmt_value(stats.max, digits),
                fmt_value(stats.rms, digits),
                fmt_value(stats.max_abs, digits),
                stats.count,
            )
            .unwrap();
        }
    }
}

fn fmt_value(value: f64, digits: usize) -> String {
    let rendered = format!("{value:.digits$}");
    if rendered.starts_with('-') && rendered[1..].chars().all(|c| c == '0' || c == '.') {
        rendered.trim_start_matches('-').to_owned()
    } else {
        rendered
    }
}

fn fmt_opt(value: Option<f64>, digits: usize) -> String {
    value.map_or_else(|| "--".to_owned(), |value| fmt_value(value, digits))
}

fn option_display(value: Option<f64>, unit: &str) -> String {
    value.map_or_else(
        || "unavailable".to_owned(),
        |value| format!("{value} {unit}"),
    )
}

fn fmt_percent(part: u64, whole: u64) -> String {
    if whole == 0 {
        "--".to_owned()
    } else {
        format!("{:.1}%", part as f64 / whole as f64 * 100.0)
    }
}

fn format_counts(counts: &std::collections::BTreeMap<String, u64>) -> String {
    if counts.is_empty() {
        return "(none)".to_owned();
    }
    counts
        .iter()
        .map(|(key, value)| format!("{key}={value}"))
        .collect::<Vec<_>>()
        .join(" ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::analyze;
    use crate::record::{Frame, Gains, Geometry, LidarRef, Meta, MotionFrame, MotionRun};

    fn meta() -> Meta {
        Meta {
            v: 1,
            created_ms: 1_700_000_000_000,
            source: "xbot-mission test".to_owned(),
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
                wheelbase_m: None,
                ticks_per_rev: None,
            },
            imu_mount: "X rear, Y right, Z up".to_owned(),
            profile: 1,
            profile_name: "speed_cascade".to_owned(),
            drive_speed_limit_rpm: 60.0,
            wheel_speed_limit_rpm: 400.0,
            tof_enabled: false,
            tof_zone_mask: 0,
            tof_stop_mm: 250,
            tof_clear_mm: 400,
            lidar_bins: 720,
            lidar_min_range_mm: 50,
            lidar_max_range_mm: 8000,
        }
    }

    fn motion() -> MotionFrame {
        MotionFrame {
            imu_present: true,
            imu_fresh: true,
            feedback_present: true,
            feedback_fresh: true,
            tof_fresh: false,
            tof_blocked: false,
            hold_active: true,
            state: 3,
            authority: 4,
            profile: 1,
            pitch_deg: 1.25,
            roll_deg: -0.5,
            pitch_rate_mrad_s: 120.0,
            roll_rate_mrad_s: -34.0,
            yaw_rate_mrad_s: 0.0,
            speed_r_rpm: 12.0,
            speed_l_rpm: -7.0,
            current_r_a: -2.5,
            current_l_a: 4.0,
            battery_v: 42.0,
            tof_distance_mm: None,
            throttle: 1.0,
            steer: -0.25,
            reference_tilt_deg: 2.5,
            angle_integral: 125,
            common: -250,
            differential: 100,
            wheel_left: -150,
            wheel_right: -350,
            hold_offset_deg: -0.75,
            pos_r: -123456,
            pos_l: 654321,
            status_code: 3,
            hold_status: None,
        }
    }

    #[test]
    fn report_names_sections_and_values() {
        let run = MotionRun {
            meta: meta(),
            frames: vec![Frame {
                uptime_ms: 1000,
                unix_ms: 1,
                motion: motion(),
                lidar: Some(LidarRef {
                    stamp_ms: 42,
                    age_ms: 5,
                    stale: false,
                    points: 500,
                    coverage: 0.75,
                    front_clearance_mm: Some(1200),
                }),
            }],
            events: Vec::new(),
        };
        let features = analyze(&run);
        let text = render_report(&run.meta, &features);
        assert!(text.contains("XBOT motion feature report"));
        assert!(text.contains("profile: speed_cascade (1)"));
        assert!(text.contains("imu mount: X rear, Y right, Z up"));
        assert!(text.contains("front clearance: mean=1200.0"));
        assert!(text.contains("pitch: mean=1.250"));
        assert!(text.contains("active samples=1 (100.0% of frames)"));
        assert!(text.contains("slip fraction"));
        assert!(text.contains("ToF gate (disabled"));
        assert!(text.contains("wheel geometry is incomplete"));
        assert!(text.contains("never edits robot.toml"));
    }
}
