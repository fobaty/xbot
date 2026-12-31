//! Feature extraction from a recorded 50 Hz motion run.
//!
//! Every feature is a direct statistic over recorded fields; the report does
//! not assign surface labels or pass/fail verdicts. Longitudinal slip is an
//! estimate over samples with a clear command, defined as
//! `(commanded_rpm - measured_rpm) / commanded_rpm`, where the commanded speed
//! is `throttle * meta.driveSpeedLimitRpm`. It mixes real traction loss with
//! controller lag and wheel-speed-loop limits, so it is a feature for offline
//! comparison, never a safety decision.

use std::collections::BTreeMap;

use serde::Serialize;

use crate::record::{Frame, MotionRun};

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Stats {
    pub count: u64,
    pub mean: f64,
    pub std: f64,
    pub min: f64,
    pub max: f64,
    pub p05: f64,
    pub p50: f64,
    pub p95: f64,
    pub rms: f64,
    pub max_abs: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FrameTiming {
    pub samples: u64,
    pub duration_ms: u64,
    pub mean_interval_ms: Option<f64>,
    pub max_interval_ms: Option<u64>,
    pub estimated_hz: Option<f64>,
    pub non_monotonic_intervals: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SensorFeatures {
    pub samples: u64,
    pub imu_present: u64,
    pub imu_fresh: u64,
    pub feedback_present: u64,
    pub feedback_fresh: u64,
    pub tof_fresh: u64,
    pub tof_blocked: u64,
    pub imu_fresh_fraction: Option<f64>,
    pub feedback_fresh_fraction: Option<f64>,
    pub tof_fresh_fraction: Option<f64>,
    pub tof_blocked_fraction_of_fresh: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AuthorityFeatures {
    pub console_samples: u64,
    pub radio_samples: u64,
    pub mission_samples: u64,
    pub none_samples: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProfileTransition {
    pub uptime_ms: u64,
    pub from: u8,
    pub to: u8,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProfileFeatures {
    pub samples_by_profile: BTreeMap<String, u64>,
    pub inactive_samples: u64,
    pub speed_cascade_samples: u64,
    pub unknown_samples: u64,
    pub transitions: u64,
    pub fallback_transitions: u64,
    pub last_transition: Option<ProfileTransition>,
    pub status_codes: BTreeMap<String, u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HoldFeatures {
    /// MOTION bit 6 samples; kept for recordings predating `HOLD_STATUS`.
    pub active_samples: u64,
    pub active_fraction: Option<f64>,
    pub offset_deg: Option<Stats>,
    /// Frames carrying a validated P7 `HOLD_STATUS` snapshot.
    pub status_samples: u64,
    pub status_stale_samples: u64,
    pub status_active_samples: u64,
    pub status_frozen_samples: u64,
    pub status_at_bound_samples: u64,
    /// Highest rollback counter observed in the run, if P7 frames exist.
    pub rollback_count_max: Option<u32>,
    pub limit_deg: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PitchFeatures {
    pub pitch_deg: Option<Stats>,
    pub pitch_rate_mrad_s: Option<Stats>,
    pub reference_tilt_deg: Option<Stats>,
    pub tracking_error_deg: Option<Stats>,
    pub roll_deg: Option<Stats>,
    pub yaw_rate_mrad_s: Option<Stats>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SpeedFeatures {
    pub throttle: Option<Stats>,
    pub steer: Option<Stats>,
    pub wheel_left_command: Option<Stats>,
    pub wheel_right_command: Option<Stats>,
    pub speed_right_rpm: Option<Stats>,
    pub speed_left_rpm: Option<Stats>,
    pub forward_mean_rpm: Option<Stats>,
    pub abs_forward_rpm: Option<Stats>,
    pub wheel_imbalance_rpm: Option<Stats>,
    pub commanded_rpm: Option<Stats>,
    pub tracking_error_rpm: Option<Stats>,
    pub throttle_speed_correlation: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SlipFeatures {
    /// Minimum absolute commanded speed included in the estimate.
    pub threshold_rpm: f64,
    pub samples: u64,
    pub fraction: Option<Stats>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TofFeatures {
    pub enabled: bool,
    pub fresh_samples: u64,
    pub blocked_samples: u64,
    pub fresh_fraction: Option<f64>,
    pub blocked_fraction_of_fresh: Option<f64>,
    pub distance_mm: Option<Stats>,
    pub blocked_while_forward_command: u64,
    pub blocked_episodes: u64,
    pub stop_mm: u16,
    pub clear_mm: u16,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LidarFeatures {
    pub refs: u64,
    pub missing_refs: u64,
    pub stale_refs: u64,
    pub stale_fraction: Option<f64>,
    pub clearance_refs: u64,
    pub front_clearance_mm: Option<Stats>,
    pub points: Option<Stats>,
    pub coverage: Option<Stats>,
    pub age_ms: Option<Stats>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PowerFeatures {
    pub battery_v: Option<Stats>,
    pub current_right_a: Option<Stats>,
    pub current_left_a: Option<Stats>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct EventFeatures {
    pub count: u64,
    pub by_level: BTreeMap<String, u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RunFeatures {
    pub samples: u64,
    pub timing: FrameTiming,
    pub sensors: SensorFeatures,
    pub authorities: AuthorityFeatures,
    pub profiles: ProfileFeatures,
    pub hold: HoldFeatures,
    pub pitch: PitchFeatures,
    pub speed: SpeedFeatures,
    pub slip: SlipFeatures,
    pub tof: TofFeatures,
    pub lidar: LidarFeatures,
    pub power: PowerFeatures,
    pub events: EventFeatures,
}

/// Derives the per-run feature report.
pub fn analyze(run: &MotionRun) -> RunFeatures {
    let frames = &run.frames;
    let samples = frames.len() as u64;
    let timing = frame_timing(frames);

    let mut imu_present = 0u64;
    let mut imu_fresh = 0u64;
    let mut feedback_present = 0u64;
    let mut feedback_fresh = 0u64;
    let mut tof_fresh = 0u64;
    let mut tof_blocked = 0u64;
    let mut console_samples = 0u64;
    let mut radio_samples = 0u64;
    let mut mission_samples = 0u64;
    let mut none_authority_samples = 0u64;
    let mut samples_by_profile: BTreeMap<String, u64> = BTreeMap::new();
    let mut status_codes: BTreeMap<String, u64> = BTreeMap::new();
    let mut hold_samples = 0u64;
    let mut hold_status_samples = 0u64;
    let mut hold_status_stale_samples = 0u64;
    let mut hold_status_active_samples = 0u64;
    let mut hold_status_frozen_samples = 0u64;
    let mut hold_status_at_bound_samples = 0u64;
    let mut hold_rollback_count_max: Option<u32> = None;
    let mut hold_limit_deg: Option<f64> = None;
    let mut prev_profile: Option<u8> = None;
    let mut transitions = 0u64;
    let mut fallback_transitions = 0u64;
    let mut last_transition = None;
    let mut prev_tof_blocked = false;
    let mut blocked_episodes = 0u64;
    let mut blocked_while_forward_command = 0u64;

    let mut pitch_values = Vec::new();
    let mut pitch_rate_values = Vec::new();
    let mut reference_values = Vec::new();
    let mut tracking_error_values = Vec::new();
    let mut roll_values = Vec::new();
    let mut yaw_rate_values = Vec::new();
    let mut hold_offsets = Vec::new();

    let mut throttle_values = Vec::new();
    let mut steer_values = Vec::new();
    let mut wheel_left_values = Vec::new();
    let mut wheel_right_values = Vec::new();
    let mut speed_r_values = Vec::new();
    let mut speed_l_values = Vec::new();
    let mut forward_mean_values = Vec::new();
    let mut abs_forward_values = Vec::new();
    let mut wheel_imbalance_values = Vec::new();
    let mut commanded_values = Vec::new();
    let mut tracking_error_rpm_values = Vec::new();
    let mut correlation_throttle = Vec::new();
    let mut correlation_speed = Vec::new();
    let mut slip_values = Vec::new();

    let mut tof_distances = Vec::new();
    let mut lidar_refs = 0u64;
    let mut stale_refs = 0u64;
    let mut clearance_refs = 0u64;
    let mut clearances = Vec::new();
    let mut lidar_points = Vec::new();
    let mut lidar_coverage = Vec::new();
    let mut lidar_age = Vec::new();

    let mut battery_values = Vec::new();
    let mut current_r_values = Vec::new();
    let mut current_l_values = Vec::new();

    let drive_limit = run.meta.drive_speed_limit_rpm;
    let slip_threshold = if drive_limit > 0.0 {
        (drive_limit * 0.1).max(1.0)
    } else {
        1.0
    };

    for frame in frames {
        let motion = &frame.motion;
        if motion.imu_present {
            imu_present += 1;
            pitch_values.push(motion.pitch_deg);
            pitch_rate_values.push(motion.pitch_rate_mrad_s);
            reference_values.push(motion.reference_tilt_deg);
            tracking_error_values.push(motion.pitch_deg - motion.reference_tilt_deg);
            roll_values.push(motion.roll_deg);
            yaw_rate_values.push(motion.yaw_rate_mrad_s);
        }
        if motion.imu_fresh {
            imu_fresh += 1;
        }
        if motion.feedback_present {
            feedback_present += 1;
            speed_r_values.push(motion.speed_r_rpm);
            speed_l_values.push(motion.speed_l_rpm);
            // Mainboard wheel speeds use mirrored signs; forward is
            // `(left - right) / 2`, matching the Pico's `forward_speed_rpm`.
            let mean = 0.5 * (motion.speed_l_rpm - motion.speed_r_rpm);
            forward_mean_values.push(mean);
            abs_forward_values.push(mean.abs());
            wheel_imbalance_values.push((motion.speed_l_rpm + motion.speed_r_rpm).abs());
            battery_values.push(motion.battery_v);
            current_r_values.push(motion.current_r_a);
            current_l_values.push(motion.current_l_a);
            correlation_speed.push(mean);
            correlation_throttle.push(motion.throttle);
            let commanded = motion.throttle * drive_limit;
            tracking_error_rpm_values.push(mean - commanded);
            if commanded.abs() >= slip_threshold {
                slip_values.push((commanded - mean) / commanded);
            }
        }
        if motion.feedback_fresh {
            feedback_fresh += 1;
            *status_codes
                .entry(motion.status_code.to_string())
                .or_insert(0) += 1;
        }
        if motion.tof_fresh {
            tof_fresh += 1;
            if let Some(distance) = motion.tof_distance_mm {
                tof_distances.push(f64::from(distance));
            }
        }
        if motion.tof_blocked {
            tof_blocked += 1;
            if motion.throttle > 0.0 {
                blocked_while_forward_command += 1;
            }
        }
        if motion.tof_blocked && !prev_tof_blocked {
            blocked_episodes += 1;
        }
        prev_tof_blocked = motion.tof_blocked;

        if motion.authority & 0x01 != 0 {
            console_samples += 1;
        }
        if motion.authority & 0x02 != 0 {
            radio_samples += 1;
        }
        if motion.authority & 0x04 != 0 {
            mission_samples += 1;
        }
        if motion.authority == 0 {
            none_authority_samples += 1;
        }

        *samples_by_profile
            .entry(motion.profile.to_string())
            .or_insert(0) += 1;
        if let Some(previous) = prev_profile {
            if previous != motion.profile {
                transitions += 1;
                // Leaving BALANCE clears the active profile to inactive, which
                // is a normal state exit rather than a profile fallback.
                if previous == 1 && motion.profile != 1 && motion.state == 3 {
                    fallback_transitions += 1;
                }
                last_transition = Some(ProfileTransition {
                    uptime_ms: frame.uptime_ms,
                    from: previous,
                    to: motion.profile,
                });
            }
        }
        prev_profile = Some(motion.profile);

        if motion.hold_active {
            hold_samples += 1;
            hold_offsets.push(motion.hold_offset_deg);
        }
        if let Some(hold) = &motion.hold_status {
            hold_status_samples += 1;
            if hold.stale {
                hold_status_stale_samples += 1;
            }
            if hold.active {
                hold_status_active_samples += 1;
            }
            if hold.frozen {
                hold_status_frozen_samples += 1;
            }
            if hold.at_bound {
                hold_status_at_bound_samples += 1;
            }
            hold_rollback_count_max = Some(
                hold_rollback_count_max.map_or(hold.rollback_count, |current| {
                    current.max(hold.rollback_count)
                }),
            );
            hold_limit_deg = Some(hold.limit_deg);
        }

        throttle_values.push(motion.throttle);
        steer_values.push(motion.steer);
        wheel_left_values.push(f64::from(motion.wheel_left));
        wheel_right_values.push(f64::from(motion.wheel_right));
        commanded_values.push(motion.throttle * drive_limit);

        if let Some(lidar) = &frame.lidar {
            lidar_refs += 1;
            if lidar.stale {
                stale_refs += 1;
            }
            if let Some(clearance) = lidar.front_clearance_mm {
                clearance_refs += 1;
                clearances.push(f64::from(clearance));
            }
            lidar_points.push(f64::from(lidar.points));
            lidar_coverage.push(lidar.coverage);
            lidar_age.push(lidar.age_ms as f64);
        }
    }

    let mut by_level = BTreeMap::new();
    for event in &run.events {
        *by_level.entry(event.level.clone()).or_insert(0) += 1;
    }

    RunFeatures {
        samples,
        timing,
        sensors: SensorFeatures {
            samples,
            imu_present,
            imu_fresh,
            feedback_present,
            feedback_fresh,
            tof_fresh,
            tof_blocked,
            imu_fresh_fraction: fraction(imu_fresh, samples),
            feedback_fresh_fraction: fraction(feedback_fresh, samples),
            tof_fresh_fraction: fraction(tof_fresh, samples),
            tof_blocked_fraction_of_fresh: fraction(tof_blocked, tof_fresh),
        },
        authorities: AuthorityFeatures {
            console_samples,
            radio_samples,
            mission_samples,
            none_samples: none_authority_samples,
        },
        profiles: ProfileFeatures {
            inactive_samples: *samples_by_profile.get("0").unwrap_or(&0),
            speed_cascade_samples: *samples_by_profile.get("1").unwrap_or(&0),
            unknown_samples: samples_by_profile
                .iter()
                .filter(|(key, _)| key.as_str() != "0" && key.as_str() != "1")
                .map(|(_, count)| *count)
                .sum(),
            samples_by_profile,
            transitions,
            fallback_transitions,
            last_transition,
            status_codes,
        },
        hold: HoldFeatures {
            active_samples: hold_samples,
            active_fraction: fraction(hold_samples, samples),
            offset_deg: stats(&hold_offsets),
            status_samples: hold_status_samples,
            status_stale_samples: hold_status_stale_samples,
            status_active_samples: hold_status_active_samples,
            status_frozen_samples: hold_status_frozen_samples,
            status_at_bound_samples: hold_status_at_bound_samples,
            rollback_count_max: hold_rollback_count_max,
            limit_deg: hold_limit_deg,
        },
        pitch: PitchFeatures {
            pitch_deg: stats(&pitch_values),
            pitch_rate_mrad_s: stats(&pitch_rate_values),
            reference_tilt_deg: stats(&reference_values),
            tracking_error_deg: stats(&tracking_error_values),
            roll_deg: stats(&roll_values),
            yaw_rate_mrad_s: stats(&yaw_rate_values),
        },
        speed: SpeedFeatures {
            throttle: stats(&throttle_values),
            steer: stats(&steer_values),
            wheel_left_command: stats(&wheel_left_values),
            wheel_right_command: stats(&wheel_right_values),
            speed_right_rpm: stats(&speed_r_values),
            speed_left_rpm: stats(&speed_l_values),
            forward_mean_rpm: stats(&forward_mean_values),
            abs_forward_rpm: stats(&abs_forward_values),
            wheel_imbalance_rpm: stats(&wheel_imbalance_values),
            commanded_rpm: stats(&commanded_values),
            tracking_error_rpm: stats(&tracking_error_rpm_values),
            throttle_speed_correlation: correlation(&correlation_throttle, &correlation_speed),
        },
        slip: SlipFeatures {
            threshold_rpm: slip_threshold,
            samples: slip_values.len() as u64,
            fraction: stats(&slip_values),
        },
        tof: TofFeatures {
            enabled: run.meta.tof_enabled,
            fresh_samples: tof_fresh,
            blocked_samples: tof_blocked,
            fresh_fraction: fraction(tof_fresh, samples),
            blocked_fraction_of_fresh: fraction(tof_blocked, tof_fresh),
            distance_mm: stats(&tof_distances),
            blocked_while_forward_command,
            blocked_episodes,
            stop_mm: run.meta.tof_stop_mm,
            clear_mm: run.meta.tof_clear_mm,
        },
        lidar: LidarFeatures {
            refs: lidar_refs,
            missing_refs: samples.saturating_sub(lidar_refs),
            stale_refs,
            stale_fraction: fraction(stale_refs, lidar_refs),
            clearance_refs,
            front_clearance_mm: stats(&clearances),
            points: stats(&lidar_points),
            coverage: stats(&lidar_coverage),
            age_ms: stats(&lidar_age),
        },
        power: PowerFeatures {
            battery_v: stats(&battery_values),
            current_right_a: stats(&current_r_values),
            current_left_a: stats(&current_l_values),
        },
        events: EventFeatures {
            count: run.events.len() as u64,
            by_level,
        },
    }
}

fn frame_timing(frames: &[Frame]) -> FrameTiming {
    let samples = frames.len() as u64;
    let mut non_monotonic_intervals = 0u64;
    let mut intervals = Vec::new();
    let mut max_interval: Option<u64> = None;
    for pair in frames.windows(2) {
        let (previous, current) = (&pair[0], &pair[1]);
        if current.uptime_ms < previous.uptime_ms {
            non_monotonic_intervals += 1;
            continue;
        }
        let interval = current.uptime_ms - previous.uptime_ms;
        intervals.push(interval);
        max_interval = Some(max_interval.map_or(interval, |max| max.max(interval)));
    }
    let mean_interval_ms = if intervals.is_empty() {
        None
    } else {
        Some(intervals.iter().sum::<u64>() as f64 / intervals.len() as f64)
    };
    let estimated_hz = mean_interval_ms.and_then(|mean| (mean > 0.0).then(|| 1000.0 / mean));
    let duration_ms = match (frames.first(), frames.last()) {
        (Some(first), Some(last)) if last.uptime_ms >= first.uptime_ms => {
            last.uptime_ms - first.uptime_ms
        }
        _ => 0,
    };
    FrameTiming {
        samples,
        duration_ms,
        mean_interval_ms,
        max_interval_ms: max_interval,
        estimated_hz,
        non_monotonic_intervals,
    }
}

fn fraction(part: u64, whole: u64) -> Option<f64> {
    (whole > 0).then(|| part as f64 / whole as f64)
}

pub(crate) fn stats(values: &[f64]) -> Option<Stats> {
    let values: Vec<f64> = values.iter().copied().filter(|v| v.is_finite()).collect();
    if values.is_empty() {
        return None;
    }
    let count = values.len();
    let mean = values.iter().sum::<f64>() / count as f64;
    let variance = values
        .iter()
        .map(|value| {
            let diff = value - mean;
            diff * diff
        })
        .sum::<f64>()
        / count as f64;
    let rms = (values.iter().map(|value| value * value).sum::<f64>() / count as f64).sqrt();
    let min = values.iter().copied().fold(f64::INFINITY, f64::min);
    let max = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let max_abs = values.iter().map(|value| value.abs()).fold(0.0, f64::max);
    let mut sorted = values;
    sorted.sort_by(|a, b| a.total_cmp(b));
    Some(Stats {
        count: count as u64,
        mean,
        std: variance.sqrt(),
        min,
        max,
        p05: percentile(&sorted, 0.05),
        p50: percentile(&sorted, 0.50),
        p95: percentile(&sorted, 0.95),
        rms,
        max_abs,
    })
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.len() == 1 {
        return sorted[0];
    }
    let rank = p * (sorted.len() - 1) as f64;
    let lower = rank.floor() as usize;
    let upper = rank.ceil() as usize;
    let weight = rank - lower as f64;
    sorted[lower] + (sorted[upper] - sorted[lower]) * weight
}

fn correlation(xs: &[f64], ys: &[f64]) -> Option<f64> {
    if xs.len() != ys.len() || xs.len() < 2 {
        return None;
    }
    let count = xs.len() as f64;
    let mean_x = xs.iter().sum::<f64>() / count;
    let mean_y = ys.iter().sum::<f64>() / count;
    let mut covariance = 0.0;
    let mut variance_x = 0.0;
    let mut variance_y = 0.0;
    for (x, y) in xs.iter().zip(ys) {
        let dx = x - mean_x;
        let dy = y - mean_y;
        covariance += dx * dy;
        variance_x += dx * dx;
        variance_y += dy * dy;
    }
    if variance_x <= 0.0 || variance_y <= 0.0 {
        return None;
    }
    Some((covariance / (variance_x * variance_y).sqrt()).clamp(-1.0, 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::record::{
        Event, Frame, Gains, Geometry, HoldStatusRecord, LidarRef, Meta, MotionFrame,
    };

    fn meta() -> Meta {
        Meta {
            v: 1,
            created_ms: 1_700_000_000_000,
            source: "test".to_owned(),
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

    fn frame() -> MotionFrame {
        MotionFrame {
            imu_present: true,
            imu_fresh: true,
            feedback_present: true,
            feedback_fresh: true,
            tof_fresh: false,
            tof_blocked: false,
            hold_active: false,
            state: 3,
            authority: 4,
            profile: 1,
            pitch_deg: 1.0,
            roll_deg: 0.0,
            pitch_rate_mrad_s: 10.0,
            roll_rate_mrad_s: 0.0,
            yaw_rate_mrad_s: 0.0,
            speed_r_rpm: 0.0,
            speed_l_rpm: 0.0,
            current_r_a: 0.0,
            current_l_a: 0.0,
            battery_v: 40.0,
            tof_distance_mm: None,
            throttle: 0.0,
            steer: 0.0,
            reference_tilt_deg: 1.5,
            angle_integral: 0,
            common: 0,
            differential: 0,
            wheel_left: 0,
            wheel_right: 0,
            hold_offset_deg: 0.0,
            pos_r: 0,
            pos_l: 0,
            status_code: 0,
            hold_status: None,
        }
    }

    fn run(frames: Vec<Frame>, events: Vec<Event>) -> MotionRun {
        MotionRun {
            meta: meta(),
            frames,
            events,
        }
    }

    #[test]
    fn extracts_timing_attitude_and_control_features() {
        let mut first = frame();
        first.speed_r_rpm = -50.0;
        first.speed_l_rpm = 50.0;
        first.throttle = 1.0;
        first.pitch_deg = 1.0;
        first.hold_active = true;
        first.hold_offset_deg = -0.25;
        first.hold_status = Some(HoldStatusRecord {
            age_ms: 12,
            stale: false,
            active: true,
            frozen: true,
            at_bound: true,
            state: 3,
            offset_deg: -3.0,
            limit_deg: 3.0,
            rollback_count: 2,
        });

        let mut second = frame();
        second.speed_r_rpm = -30.0;
        second.speed_l_rpm = 30.0;
        second.throttle = -0.5;
        second.pitch_deg = 2.0;
        second.profile = 0;

        let mut third = frame();
        third.speed_r_rpm = 20.0;
        third.speed_l_rpm = -20.0;
        third.profile = 1;

        let recording = run(
            vec![
                Frame {
                    uptime_ms: 1000,
                    unix_ms: 10,
                    motion: first,
                    lidar: Some(LidarRef {
                        stamp_ms: 990,
                        age_ms: 10,
                        stale: false,
                        points: 500,
                        coverage: 0.75,
                        front_clearance_mm: Some(1500),
                    }),
                },
                Frame {
                    uptime_ms: 1020,
                    unix_ms: 30,
                    motion: second,
                    lidar: Some(LidarRef {
                        stamp_ms: 1000,
                        age_ms: 20,
                        stale: true,
                        points: 400,
                        coverage: 0.5,
                        front_clearance_mm: Some(900),
                    }),
                },
                Frame {
                    uptime_ms: 1040,
                    unix_ms: 50,
                    motion: third,
                    lidar: None,
                },
            ],
            vec![Event {
                uptime_ms: 1010,
                unix_ms: 20,
                level: "info".to_owned(),
                text: "armed".to_owned(),
            }],
        );
        let features = analyze(&recording);
        assert_eq!(features.samples, 3);
        assert_eq!(features.timing.duration_ms, 40);
        assert_eq!(features.timing.mean_interval_ms, Some(20.0));
        assert_eq!(features.timing.estimated_hz, Some(50.0));
        assert_eq!(features.sensors.imu_fresh_fraction, Some(1.0));
        assert_eq!(features.authorities.mission_samples, 3);
        assert_eq!(features.profiles.speed_cascade_samples, 2);
        assert_eq!(features.profiles.inactive_samples, 1);
        assert_eq!(features.profiles.transitions, 2);
        assert_eq!(features.profiles.fallback_transitions, 1);
        assert_eq!(
            features.profiles.last_transition,
            Some(ProfileTransition {
                uptime_ms: 1040,
                from: 0,
                to: 1,
            })
        );
        assert_eq!(features.hold.active_samples, 1);
        assert_eq!(features.hold.offset_deg.as_ref().unwrap().mean, -0.25);
        assert_eq!(features.hold.status_samples, 1);
        assert_eq!(features.hold.status_stale_samples, 0);
        assert_eq!(features.hold.status_active_samples, 1);
        assert_eq!(features.hold.status_frozen_samples, 1);
        assert_eq!(features.hold.status_at_bound_samples, 1);
        assert_eq!(features.hold.rollback_count_max, Some(2));
        assert_eq!(features.hold.limit_deg, Some(3.0));
        let pitch = features.pitch.pitch_deg.as_ref().unwrap();
        assert_eq!(pitch.count, 3);
        assert!((pitch.mean - (1.0 + 2.0 + 1.0) / 3.0).abs() < 1e-9);
        assert!((pitch.min - 1.0).abs() < 1e-9);
        assert!((pitch.max - 2.0).abs() < 1e-9);
        let tracking = features.pitch.tracking_error_deg.as_ref().unwrap();
        assert_eq!(tracking.count, 3);
        // Sample one: (60 - 50) / 60 = 1/6; sample two: (-30 - 30) / -30 = 2.
        let slip = features.slip.fraction.as_ref().unwrap();
        assert_eq!(features.slip.samples, 2);
        assert!((slip.mean - (1.0 / 6.0 + 2.0) / 2.0).abs() < 1e-9);
        assert_eq!(features.lidar.refs, 2);
        assert_eq!(features.lidar.missing_refs, 1);
        assert_eq!(features.lidar.stale_refs, 1);
        assert_eq!(features.lidar.clearance_refs, 2);
        assert_eq!(
            features.lidar.front_clearance_mm.as_ref().unwrap().min,
            900.0
        );
        assert_eq!(features.events.count, 1);
        assert_eq!(features.events.by_level.get("info"), Some(&1));
        assert!(features.speed.throttle_speed_correlation.unwrap() > 0.0);
    }

    #[test]
    fn forward_speed_uses_mirrored_wheel_signs() {
        let mut straight = frame();
        straight.speed_r_rpm = -40.0;
        straight.speed_l_rpm = 40.0;

        let mut turned = frame();
        turned.speed_r_rpm = -50.0;
        turned.speed_l_rpm = 30.0;

        let features = analyze(&run(
            vec![
                Frame {
                    uptime_ms: 1000,
                    unix_ms: 10,
                    motion: straight,
                    lidar: None,
                },
                Frame {
                    uptime_ms: 1020,
                    unix_ms: 30,
                    motion: turned,
                    lidar: None,
                },
            ],
            Vec::new(),
        ));
        let forward = features.speed.forward_mean_rpm.as_ref().unwrap();
        assert_eq!(forward.count, 2);
        assert!((forward.mean - 40.0).abs() < 1e-9);
        let imbalance = features.speed.wheel_imbalance_rpm.as_ref().unwrap();
        assert!((imbalance.mean - 10.0).abs() < 1e-9);
        assert!((imbalance.max - 20.0).abs() < 1e-9);
    }

    #[test]
    fn leaving_balance_is_not_a_profile_fallback() {
        let mut balancing = frame();
        balancing.state = 3;
        balancing.profile = 1;

        let mut idle = frame();
        idle.state = 2;
        idle.profile = 0;

        let features = analyze(&run(
            vec![
                Frame {
                    uptime_ms: 1000,
                    unix_ms: 10,
                    motion: balancing,
                    lidar: None,
                },
                Frame {
                    uptime_ms: 1020,
                    unix_ms: 30,
                    motion: idle,
                    lidar: None,
                },
            ],
            Vec::new(),
        ));
        assert_eq!(features.profiles.transitions, 1);
        assert_eq!(features.profiles.fallback_transitions, 0);
    }

    #[test]
    fn empty_runs_produce_no_statistics() {
        let features = analyze(&run(Vec::new(), Vec::new()));
        assert_eq!(features.samples, 0);
        assert_eq!(features.timing.estimated_hz, None);
        assert!(features.pitch.pitch_deg.is_none());
        assert!(features.speed.tracking_error_rpm.is_none());
        assert!(features.slip.fraction.is_none());
        assert!(features.lidar.front_clearance_mm.is_none());
        assert!(features.tof.fresh_fraction.is_none());
        assert_eq!(features.events.count, 0);
    }

    #[test]
    fn tof_blocks_and_forward_commands_are_counted() {
        let mut frames = Vec::new();
        for (index, (blocked, throttle)) in [(false, 0.0), (true, 0.5), (true, 0.5), (false, 0.0)]
            .into_iter()
            .enumerate()
        {
            let mut motion = frame();
            motion.tof_fresh = blocked;
            motion.tof_blocked = blocked;
            motion.tof_distance_mm = blocked.then_some(180);
            motion.throttle = throttle;
            frames.push(Frame {
                uptime_ms: 1000 + index as u64 * 20,
                unix_ms: 0,
                motion,
                lidar: None,
            });
        }
        let features = analyze(&run(frames, Vec::new()));
        assert_eq!(features.tof.fresh_samples, 2);
        assert_eq!(features.tof.blocked_samples, 2);
        assert_eq!(features.tof.blocked_episodes, 1);
        assert_eq!(features.tof.blocked_while_forward_command, 2);
        assert_eq!(features.tof.distance_mm.as_ref().unwrap().mean, 180.0);
    }

    #[test]
    fn non_monotonic_timestamps_are_counted_not_used() {
        let frames = vec![
            Frame {
                uptime_ms: 100,
                unix_ms: 0,
                motion: frame(),
                lidar: None,
            },
            Frame {
                uptime_ms: 90,
                unix_ms: 0,
                motion: frame(),
                lidar: None,
            },
            Frame {
                uptime_ms: 120,
                unix_ms: 0,
                motion: frame(),
                lidar: None,
            },
        ];
        let features = analyze(&run(frames, Vec::new()));
        assert_eq!(features.timing.non_monotonic_intervals, 1);
        assert_eq!(features.timing.mean_interval_ms, Some(30.0));
    }
}
