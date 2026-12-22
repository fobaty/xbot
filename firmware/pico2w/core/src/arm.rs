//! Arming gate for the USB console.
//!
//! The console is an additional arming authority, not a bypass: the same
//! measured gains, fresh sensors, consent and tilt guard are required, and a
//! lost heartbeat disarms. Keeping the decision pure makes the rules testable
//! without a Pico.

use crate::state::State;

/// Why an arm request was refused, so the console can answer precisely.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmRejection {
    /// `[control]` gains are absent, so no controller exists.
    GainsAbsent,
    /// `[control] pitch_trim_deg` is absent, so home was never recorded.
    HomeAbsent,
    /// The state machine is not `IDLE` and not already console-armed.
    NotArmed,
    /// The robot is already armed by the transmitter, which owns the disarming edge.
    RadioArmed,
    /// The robot is already armed by the web mission computer.
    MissionArmed,
    /// The robot is already armed by the USB console.
    ConsoleArmed,
    /// `OPERATOR ON` has not been sent.
    NoConsent,
    /// No fresh IMU sample for the tilt guard.
    ImuStale,
    /// The BNO055 accelerometer or gyro calibration is incomplete.
    ImuUncalibrated,
    /// The chassis pitch rate is above the configured stillness limit.
    ChassisMoving,
    /// No fresh mainboard feedback to trust the motor path.
    MainboardStale,
    /// The chassis is leaning beyond the tilt limit.
    TiltLimit,
    /// Sleep mode holds every authority off until the operator wakes the robot.
    Sleeping,
}

impl ArmRejection {
    /// Stable code carried in mission telemetry so the web UI can name the
    /// missing precondition. Zero means no rejection.
    pub const fn code(self) -> u8 {
        match self {
            Self::GainsAbsent => 1,
            Self::HomeAbsent => 2,
            Self::NotArmed => 3,
            Self::RadioArmed => 4,
            Self::NoConsent => 5,
            Self::ImuStale => 6,
            Self::MainboardStale => 7,
            Self::TiltLimit => 8,
            Self::MissionArmed => 9,
            Self::ConsoleArmed => 10,
            Self::Sleeping => 11,
            Self::ImuUncalibrated => 12,
            Self::ChassisMoving => 13,
        }
    }

    /// Stable code-name used by the mission telemetry decoder and event log.
    pub const fn label(self) -> &'static str {
        match self {
            Self::GainsAbsent => "balance gains are absent",
            Self::HomeAbsent => "equilibrium pitch is not recorded",
            Self::NotArmed => "state is not idle",
            Self::RadioArmed => "radio already armed",
            Self::MissionArmed => "mission computer already armed",
            Self::ConsoleArmed => "console already armed",
            Self::NoConsent => "operator consent required",
            Self::ImuStale => "IMU data is stale",
            Self::ImuUncalibrated => "IMU calibration is incomplete",
            Self::ChassisMoving => "chassis is still moving",
            Self::MainboardStale => "mainboard data is stale",
            Self::TiltLimit => "tilt limit exceeded",
            Self::Sleeping => "sleep mode is active",
        }
    }
}

/// Evidence read from runtime state at the moment of the request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmEvidence {
    pub state: State,
    pub consent: bool,
    pub gains_present: bool,
    pub home_present: bool,
    pub imu_age_ms: u32,
    pub mainboard_age_ms: u32,
    pub imu_calibrated: bool,
    pub pitch_rate_deg_s: f32,
    pub tilt_deg: f32,
    pub radio_armed: bool,
    pub mission_armed: bool,
    pub console_armed: bool,
}

/// Decides a console arm start. `still_rate_deg_s` bounds the chassis pitch
/// rate so arming while the operator is still setting the robot down is
/// refused instead of handing the controller a moving start.
/// A running console session refreshes on its heartbeat path instead of
/// calling this again.
pub fn check_start(
    evidence: &ArmEvidence,
    timeout_ms: u32,
    tilt_limit_deg: f32,
    still_rate_deg_s: f32,
) -> Result<(), ArmRejection> {
    if !evidence.gains_present {
        return Err(ArmRejection::GainsAbsent);
    }
    if !evidence.home_present {
        return Err(ArmRejection::HomeAbsent);
    }
    if evidence.radio_armed {
        return Err(ArmRejection::RadioArmed);
    }
    if evidence.mission_armed {
        return Err(ArmRejection::MissionArmed);
    }
    if evidence.console_armed {
        return Err(ArmRejection::ConsoleArmed);
    }
    if evidence.state != State::Idle {
        return Err(ArmRejection::NotArmed);
    }
    if !evidence.consent {
        return Err(ArmRejection::NoConsent);
    }
    if evidence.imu_age_ms > timeout_ms {
        return Err(ArmRejection::ImuStale);
    }
    if !evidence.imu_calibrated {
        return Err(ArmRejection::ImuUncalibrated);
    }
    if evidence.mainboard_age_ms > timeout_ms {
        return Err(ArmRejection::MainboardStale);
    }
    if !evidence.pitch_rate_deg_s.is_finite()
        || !still_rate_deg_s.is_finite()
        || still_rate_deg_s <= 0.0
        || evidence.pitch_rate_deg_s.abs() > still_rate_deg_s
    {
        return Err(ArmRejection::ChassisMoving);
    }
    if !evidence.tilt_deg.is_finite() || evidence.tilt_deg.abs() > tilt_limit_deg {
        return Err(ArmRejection::TiltLimit);
    }
    Ok(())
}

/// True when a console session stopped refreshing its heartbeat.
pub fn heartbeat_expired(now_ms: u32, last_ms: u32, timeout_ms: u32) -> bool {
    now_ms.wrapping_sub(last_ms) > timeout_ms
}

#[cfg(test)]
mod tests {
    use super::*;

    fn evidence() -> ArmEvidence {
        ArmEvidence {
            state: State::Idle,
            consent: true,
            gains_present: true,
            home_present: true,
            imu_age_ms: 10,
            mainboard_age_ms: 20,
            imu_calibrated: true,
            pitch_rate_deg_s: 0.0,
            tilt_deg: 1.0,
            radio_armed: false,
            mission_armed: false,
            console_armed: false,
        }
    }

    #[test]
    fn a_healthy_bench_request_is_accepted() {
        assert_eq!(check_start(&evidence(), 100, 30.0, 15.0), Ok(()));
    }

    #[test]
    fn arming_while_leaning_is_refused_below_the_tilt_guard() {
        // The first arm after the settle window in the bench capture started
        // at +4.3 deg, tipped to +6.1 deg during the zero-wheel window and
        // lurched forward on the first correction.
        let leaning = ArmEvidence {
            tilt_deg: 4.31,
            ..evidence()
        };
        assert_eq!(
            check_start(&leaning, 100, 3.0, 15.0),
            Err(ArmRejection::TiltLimit)
        );
        let backward = ArmEvidence {
            tilt_deg: -3.1,
            ..evidence()
        };
        assert_eq!(
            check_start(&backward, 100, 3.0, 15.0),
            Err(ArmRejection::TiltLimit)
        );
        let upright = ArmEvidence {
            tilt_deg: -2.9,
            ..evidence()
        };
        assert_eq!(check_start(&upright, 100, 3.0, 15.0), Ok(()));
    }

    #[test]
    fn every_missing_precondition_is_named() {
        let cases = [
            (
                ArmEvidence {
                    gains_present: false,
                    ..evidence()
                },
                ArmRejection::GainsAbsent,
            ),
            (
                ArmEvidence {
                    home_present: false,
                    ..evidence()
                },
                ArmRejection::HomeAbsent,
            ),
            (
                ArmEvidence {
                    radio_armed: true,
                    ..evidence()
                },
                ArmRejection::RadioArmed,
            ),
            (
                ArmEvidence {
                    mission_armed: true,
                    ..evidence()
                },
                ArmRejection::MissionArmed,
            ),
            (
                ArmEvidence {
                    console_armed: true,
                    ..evidence()
                },
                ArmRejection::ConsoleArmed,
            ),
            (
                ArmEvidence {
                    state: State::Fault,
                    ..evidence()
                },
                ArmRejection::NotArmed,
            ),
            (
                ArmEvidence {
                    consent: false,
                    ..evidence()
                },
                ArmRejection::NoConsent,
            ),
            (
                ArmEvidence {
                    imu_age_ms: 101,
                    ..evidence()
                },
                ArmRejection::ImuStale,
            ),
            (
                ArmEvidence {
                    imu_calibrated: false,
                    ..evidence()
                },
                ArmRejection::ImuUncalibrated,
            ),
            (
                ArmEvidence {
                    pitch_rate_deg_s: 15.1,
                    ..evidence()
                },
                ArmRejection::ChassisMoving,
            ),
            (
                ArmEvidence {
                    pitch_rate_deg_s: f32::NAN,
                    ..evidence()
                },
                ArmRejection::ChassisMoving,
            ),
            (
                ArmEvidence {
                    mainboard_age_ms: 101,
                    ..evidence()
                },
                ArmRejection::MainboardStale,
            ),
            (
                ArmEvidence {
                    tilt_deg: 31.0,
                    ..evidence()
                },
                ArmRejection::TiltLimit,
            ),
            (
                ArmEvidence {
                    tilt_deg: f32::NAN,
                    ..evidence()
                },
                ArmRejection::TiltLimit,
            ),
        ];
        for (evidence, expected) in cases {
            assert_eq!(check_start(&evidence, 100, 30.0, 15.0), Err(expected));
        }
    }

    #[test]
    fn an_uncalibrated_or_moving_chassis_is_refused_before_arming() {
        let mut moving = evidence();
        moving.pitch_rate_deg_s = -15.0;
        assert_eq!(check_start(&moving, 100, 30.0, 15.0), Ok(()));
        moving.pitch_rate_deg_s = -15.1;
        assert_eq!(
            check_start(&moving, 100, 30.0, 15.0),
            Err(ArmRejection::ChassisMoving)
        );
        // A non-positive configured limit cannot disable the stillness check.
        let still = evidence();
        assert_eq!(
            check_start(&still, 100, 30.0, 0.0),
            Err(ArmRejection::ChassisMoving)
        );
        let mut uncalibrated = evidence();
        uncalibrated.imu_calibrated = false;
        uncalibrated.tilt_deg = 40.0;
        assert_eq!(
            check_start(&uncalibrated, 100, 30.0, 15.0),
            Err(ArmRejection::ImuUncalibrated)
        );
    }

    #[test]
    fn rejection_codes_are_stable_and_unique() {
        let cases = [
            (ArmRejection::GainsAbsent, 1),
            (ArmRejection::HomeAbsent, 2),
            (ArmRejection::NotArmed, 3),
            (ArmRejection::RadioArmed, 4),
            (ArmRejection::NoConsent, 5),
            (ArmRejection::ImuStale, 6),
            (ArmRejection::MainboardStale, 7),
            (ArmRejection::TiltLimit, 8),
            (ArmRejection::MissionArmed, 9),
            (ArmRejection::ConsoleArmed, 10),
            (ArmRejection::Sleeping, 11),
            (ArmRejection::ImuUncalibrated, 12),
            (ArmRejection::ChassisMoving, 13),
        ];
        for (rejection, code) in cases {
            assert_eq!(rejection.code(), code);
            assert!(!rejection.label().is_empty());
        }
    }

    #[test]
    fn heartbeat_expires_only_after_the_timeout() {
        assert!(!heartbeat_expired(1_100, 1_000, 100));
        assert!(heartbeat_expired(1_101, 1_000, 100));
        // The millisecond counter wraps during a session.
        assert!(heartbeat_expired(50, u32::MAX - 200, 100));
        assert!(!heartbeat_expired(5, u32::MAX - 50, 100));
    }
}
