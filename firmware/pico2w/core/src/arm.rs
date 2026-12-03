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
    /// The console is armed by the transmitter, which owns the disarming edge.
    RadioArmed,
    /// `OPERATOR ON` has not been sent.
    NoConsent,
    /// No fresh IMU sample for the tilt guard.
    ImuStale,
    /// No fresh mainboard feedback to trust the motor path.
    MainboardStale,
    /// The chassis is leaning beyond the tilt limit.
    TiltLimit,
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
    pub tilt_deg: f32,
    pub radio_armed: bool,
}

/// Decides a console arm start. A running console session refreshes on its
/// heartbeat path instead of calling this again.
pub fn check_start(
    evidence: &ArmEvidence,
    timeout_ms: u32,
    tilt_limit_deg: f32,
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
    if evidence.state != State::Idle {
        return Err(ArmRejection::NotArmed);
    }
    if !evidence.consent {
        return Err(ArmRejection::NoConsent);
    }
    if evidence.imu_age_ms > timeout_ms {
        return Err(ArmRejection::ImuStale);
    }
    if evidence.mainboard_age_ms > timeout_ms {
        return Err(ArmRejection::MainboardStale);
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
            tilt_deg: 1.0,
            radio_armed: false,
        }
    }

    #[test]
    fn a_healthy_bench_request_is_accepted() {
        assert_eq!(check_start(&evidence(), 100, 30.0), Ok(()));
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
            assert_eq!(check_start(&evidence, 100, 30.0), Err(expected));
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
