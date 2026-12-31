//! Machine-readable candidate set.
//!
//! The extractor never proposes numeric gain edits. A candidate lists an
//! observed compiled profile together with the derived feature evidence, so a
//! later simulator or safety pass can compare runs. The set is evidence for
//! offline analysis; it is not an instruction to change firmware.

use serde::Serialize;

use crate::features::RunFeatures;
use crate::record::Meta;

/// Schema version of the candidate-set JSON document.
pub const CANDIDATE_SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CandidateEvidence {
    pub hold_active_fraction: Option<f64>,
    pub pitch_std_deg: Option<f64>,
    pub pitch_rate_rms_mrad_s: Option<f64>,
    pub speed_tracking_error_rms_rpm: Option<f64>,
    pub slip_estimate_mean: Option<f64>,
    pub tof_blocked_samples: u64,
    pub tof_blocked_episodes: u64,
    pub lidar_min_front_clearance_mm: Option<f64>,
    pub profile_fallback_transitions: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProfileCandidate {
    pub profile: String,
    pub profile_id: u8,
    pub role: String,
    pub samples: u64,
    pub sample_fraction: f64,
    pub evidence: CandidateEvidence,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CandidateSet {
    pub schema_version: u32,
    pub tool: String,
    pub meta: Meta,
    pub features: RunFeatures,
    pub candidates: Vec<ProfileCandidate>,
    pub notes: Vec<String>,
}

/// Builds the candidate-set document from the run metadata and features.
pub fn candidate_set(meta: &Meta, features: &RunFeatures) -> CandidateSet {
    let evidence = CandidateEvidence {
        hold_active_fraction: features.hold.active_fraction,
        pitch_std_deg: features.pitch.pitch_deg.as_ref().map(|stats| stats.std),
        pitch_rate_rms_mrad_s: features
            .pitch
            .pitch_rate_mrad_s
            .as_ref()
            .map(|stats| stats.rms),
        speed_tracking_error_rms_rpm: features
            .speed
            .tracking_error_rpm
            .as_ref()
            .map(|stats| stats.rms),
        slip_estimate_mean: features.slip.fraction.as_ref().map(|stats| stats.mean),
        tof_blocked_samples: features.tof.blocked_samples,
        tof_blocked_episodes: features.tof.blocked_episodes,
        lidar_min_front_clearance_mm: features
            .lidar
            .front_clearance_mm
            .as_ref()
            .map(|stats| stats.min),
        profile_fallback_transitions: features.profiles.fallback_transitions,
    };

    let mut candidates = Vec::new();
    for (id, samples) in &features.profiles.samples_by_profile {
        let Ok(profile_id) = id.parse::<u8>() else {
            continue;
        };
        if profile_id == 0 || *samples == 0 {
            continue;
        }
        let profile = match profile_id {
            1 => "speed_cascade".to_owned(),
            other => format!("unknown_{other}"),
        };
        let role = if profile_id == 1 {
            "compiled_baseline"
        } else {
            "observed"
        };
        candidates.push(ProfileCandidate {
            profile,
            profile_id,
            role: role.to_owned(),
            samples: *samples,
            sample_fraction: *samples as f64 / features.samples.max(1) as f64,
            evidence: evidence.clone(),
        });
    }

    CandidateSet {
        schema_version: CANDIDATE_SCHEMA_VERSION,
        tool: format!("xbot-metrics {}", env!("CARGO_PKG_VERSION")),
        meta: meta.clone(),
        features: features.clone(),
        candidates,
        notes: notes(meta, features),
    }
}

pub(crate) fn notes(meta: &Meta, features: &RunFeatures) -> Vec<String> {
    let mut notes = Vec::new();
    if features.samples == 0 {
        notes.push("recording contains no motion frames".to_owned());
    }
    if meta.geometry.wheelbase_m.is_none() || meta.geometry.ticks_per_rev.is_none() {
        notes.push(
            "wheel geometry is incomplete; odometry and calibrated slip remain unavailable"
                .to_owned(),
        );
    }
    if !meta.tof_enabled {
        notes.push(
            "forward ToF is disabled in robot.toml; ToF features describe the disabled gate"
                .to_owned(),
        );
    } else if features.tof.fresh_samples == 0 {
        notes.push("forward ToF is enabled but no fresh ToF samples were recorded".to_owned());
    }
    if features.lidar.refs == 0 {
        notes.push("no LiDAR references were attached to motion frames".to_owned());
    }
    if features.profiles.fallback_transitions > 0 {
        notes.push(format!(
            "{} profile fallback transition(s) were recorded; inspect them before reusing the run",
            features.profiles.fallback_transitions
        ));
    }
    if !features
        .profiles
        .samples_by_profile
        .iter()
        .any(|(id, samples)| id != "0" && *samples > 0)
    {
        notes.push("no active compiled profile was observed in this run".to_owned());
    }
    notes.push(
        "evidence only; xbot-metrics never edits robot.toml, firmware or a recording".to_owned(),
    );
    notes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::analyze;
    use crate::record::{Frame, Gains, Geometry, Meta, MotionFrame, MotionRun};

    fn meta() -> Meta {
        Meta {
            v: 1,
            created_ms: 1,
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

    fn motion() -> MotionFrame {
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
            pitch_deg: 0.5,
            roll_deg: 0.0,
            pitch_rate_mrad_s: 5.0,
            roll_rate_mrad_s: 0.0,
            yaw_rate_mrad_s: 0.0,
            speed_r_rpm: 10.0,
            speed_l_rpm: 10.0,
            current_r_a: 1.0,
            current_l_a: 1.0,
            battery_v: 40.0,
            tof_distance_mm: None,
            throttle: 0.5,
            steer: 0.0,
            reference_tilt_deg: 0.5,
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

    #[test]
    fn candidate_set_records_observed_baseline_and_notes() {
        let run = MotionRun {
            meta: meta(),
            frames: vec![Frame {
                uptime_ms: 1000,
                unix_ms: 1,
                motion: motion(),
                lidar: None,
            }],
            events: Vec::new(),
        };
        let features = analyze(&run);
        let set = candidate_set(&run.meta, &features);
        assert_eq!(set.schema_version, CANDIDATE_SCHEMA_VERSION);
        assert_eq!(set.candidates.len(), 1);
        assert_eq!(set.candidates[0].profile, "speed_cascade");
        assert_eq!(set.candidates[0].role, "compiled_baseline");
        assert_eq!(set.candidates[0].samples, 1);
        assert!(set.notes.iter().any(|note| note.contains("wheel geometry")));
        assert!(set
            .notes
            .iter()
            .any(|note| note.contains("forward ToF is disabled")));
        let json = serde_json::to_value(&set).unwrap();
        assert_eq!(json["schemaVersion"], 1);
        assert_eq!(json["candidates"][0]["profileId"], 1);
        assert_eq!(json["meta"]["robotTomlHash"], "0123456789abcdef");
        assert!(json["features"]["speed"]["trackingErrorRpm"]["mean"].is_number());
    }

    #[test]
    fn an_inactive_run_has_no_profile_candidate() {
        let mut frame = motion();
        frame.profile = 0;
        let run = MotionRun {
            meta: meta(),
            frames: vec![Frame {
                uptime_ms: 1000,
                unix_ms: 1,
                motion: frame,
                lidar: None,
            }],
            events: Vec::new(),
        };
        let features = analyze(&run);
        let set = candidate_set(&run.meta, &features);
        assert!(set.candidates.is_empty());
        assert!(set
            .notes
            .iter()
            .any(|note| note.contains("no active compiled profile")));
    }

    #[test]
    fn statistics_serialize_with_expected_camel_case_keys() {
        let value = serde_json::to_value(crate::features::stats(&[1.0, 2.0]).unwrap()).unwrap();
        assert_eq!(value["maxAbs"], 2.0);
    }
}
