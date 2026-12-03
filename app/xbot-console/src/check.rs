//! Active bench check over the USB console protocol.
//!
//! The check drives the documented command set and verifies both the replies and
//! the telemetry that follows. It can never arm or move the robot: every motion
//! command it sends must be refused, and it stops driving as soon as the firmware
//! is not `IDLE`.
//!
//! The state machine is pure so the whole script is host-tested without a port.

use std::time::{Duration, Instant};

use crate::model::{CoreTelemetry, MbTelemetry};
use crate::protocol::Message;

/// Firmware state tag for `Idle` (`xbot_core::state::State`).
const IDLE_TAG: u8 = 2;
/// Diagnostic freshness bound for IMU and mainboard ages. This is a test
/// threshold, not a control setting; control timing lives in `robot.toml`.
const FRESH_AGE_MS: u32 = 100;
/// Setpoint written by the check and expected back from `TELEM CORE`.
const CHECK_THROTTLE: f32 = 0.2;
const CHECK_STEER: f32 = -0.1;
const SETPOINT_TOLERANCE: f32 = 0.01;
const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);
const TELEMETRY_TIMEOUT: Duration = Duration::from_millis(2000);
/// Steps `0..SAFETY_PREFIX_END` are prerequisites: if one fails, the rest of
/// the script is skipped instead of storing authority on an unverified bench.
const SAFETY_PREFIX_END: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Pending,
    Running,
    Pass,
    Fail,
    Skipped,
}

impl Outcome {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Pending => "pending",
            Self::Running => "running",
            Self::Pass => "PASS",
            Self::Fail => "FAIL",
            Self::Skipped => "skip",
        }
    }

    pub const fn is_finished(self) -> bool {
        matches!(self, Self::Pass | Self::Fail | Self::Skipped)
    }
}

#[derive(Clone, Debug)]
pub struct CheckResult {
    pub name: &'static str,
    pub outcome: Outcome,
    pub detail: String,
}

#[derive(Clone, Copy, Debug)]
enum Expect {
    /// `PING` reply.
    Pong,
    /// `STATUS` reply.
    Status,
    /// `TELEM ALL` produced every structured section.
    Telemetry,
    /// Telemetry ages and idle motor command are sane.
    Health,
    /// `SET` without consent.
    RejectedConsent,
    /// `ARM` attempt.
    RejectedArm,
    /// Any accepted command.
    Ok,
    /// Out-of-range `SET` with consent.
    RejectedRange,
    /// The accepted setpoint is visible in `TELEM CORE`.
    SetpointLive,
    /// `OPERATOR OFF` removed the setpoint.
    SetpointCleared,
    /// No new fault counters appeared while the script ran.
    FaultsStable,
}

struct Step {
    name: &'static str,
    command: Option<&'static str>,
    expect: Expect,
    timeout: Duration,
}

static STEPS: [Step; 14] = [
    Step {
        name: "consent starts off",
        command: Some("OPERATOR OFF"),
        expect: Expect::Ok,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "link: PING/PONG",
        command: Some("PING"),
        expect: Expect::Pong,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "status: STATE reply",
        command: Some("STATUS"),
        expect: Expect::Status,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "telemetry: CORE+IMU+MB",
        command: Some("TELEM ALL"),
        expect: Expect::Telemetry,
        timeout: TELEMETRY_TIMEOUT,
    },
    Step {
        name: "health: ages and idle command",
        command: None,
        expect: Expect::Health,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "safety: SET needs consent",
        command: Some("SET 0.5 0"),
        expect: Expect::RejectedConsent,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "safety: ARM gate refuses",
        command: Some("ARM"),
        expect: Expect::RejectedArm,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "consent: OPERATOR ON",
        command: Some("OPERATOR ON"),
        expect: Expect::Ok,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "safety: range rejected",
        command: Some("SET 1.5 0"),
        expect: Expect::RejectedRange,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "setpoint: accepted",
        command: Some("SET 0.2 -0.1"),
        expect: Expect::Ok,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "setpoint: live in CORE",
        command: None,
        expect: Expect::SetpointLive,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "consent: OPERATOR OFF",
        command: Some("OPERATOR OFF"),
        expect: Expect::Ok,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "setpoint: cleared",
        command: None,
        expect: Expect::SetpointCleared,
        timeout: REPLY_TIMEOUT,
    },
    Step {
        name: "faults: stable during check",
        command: None,
        expect: Expect::FaultsStable,
        timeout: REPLY_TIMEOUT,
    },
];

/// Command the caller must send, or the end of the script.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Send(&'static str),
    Finished,
}

pub struct BenchCheck {
    results: Vec<CheckResult>,
    step: usize,
    step_started: Instant,
    sent: bool,
    finished: bool,
    saw_core: bool,
    saw_imu: bool,
    saw_mb: bool,
    baseline_faults: Option<u32>,
    /// A failed step aborted the script; zero the setpoint and drop consent on
    /// the next poll.
    pending_cleanup: bool,
}

impl BenchCheck {
    pub fn new(now: Instant) -> Self {
        let results = STEPS
            .iter()
            .map(|step| CheckResult {
                name: step.name,
                outcome: Outcome::Pending,
                detail: String::new(),
            })
            .collect();
        Self {
            results,
            step: 0,
            step_started: now,
            sent: false,
            finished: false,
            saw_core: false,
            saw_imu: false,
            saw_mb: false,
            baseline_faults: None,
            pending_cleanup: false,
        }
    }

    pub fn is_running(&self) -> bool {
        !self.finished
    }

    pub fn results(&self) -> &[CheckResult] {
        &self.results
    }

    /// Number of passed and failed checks. Pending and skipped are not counted.
    pub fn tally(&self) -> (usize, usize) {
        let passed = self
            .results
            .iter()
            .filter(|result| result.outcome == Outcome::Pass)
            .count();
        let failed = self
            .results
            .iter()
            .filter(|result| result.outcome == Outcome::Fail)
            .count();
        (passed, failed)
    }

    /// Advances timeouts and the steps that read telemetry instead of a reply.
    /// Returns every command the caller must send, in order.
    pub fn poll(
        &mut self,
        now: Instant,
        core: Option<CoreTelemetry>,
        mb: Option<MbTelemetry>,
    ) -> Vec<Action> {
        let mut actions = Vec::new();
        self.flush_cleanup(&mut actions);
        if self.finished {
            if !actions.is_empty() {
                actions.push(Action::Finished);
            }
            return actions;
        }

        // Safety precondition: motion is only ever refused from `IDLE`. If the
        // robot leaves it, stop the script and drop every bit of authority.
        if let Some(core) = core {
            if core.state_tag != IDLE_TAG {
                self.skip_remaining("aborted: firmware is not IDLE");
                actions.push(Action::Send("SET 0 0"));
                actions.push(Action::Send("OPERATOR OFF"));
                actions.push(Action::Finished);
                return actions;
            }
            self.baseline_faults.get_or_insert(core.fault_count);
        }

        // Past the prerequisites, a missing fresh CORE means the firmware can
        // no longer be shown to be idle. Drop authority instead of guessing.
        if self.step >= SAFETY_PREFIX_END && core.is_none() {
            self.skip_remaining("aborted: no fresh IDLE telemetry");
            actions.push(Action::Send("SET 0 0"));
            actions.push(Action::Send("OPERATOR OFF"));
            actions.push(Action::Finished);
            return actions;
        }

        while !self.finished {
            if self.step >= STEPS.len() {
                self.finished = true;
                actions.push(Action::Finished);
                break;
            }
            let step = &STEPS[self.step];
            if !self.sent {
                if let Some(command) = step.command {
                    actions.push(Action::Send(command));
                }
                self.sent = true;
                self.step_started = now;
                self.set_outcome(Outcome::Running, String::new());
            }

            if step.command.is_none() {
                if let Some((outcome, detail)) = judge(step.expect, core, mb, self.baseline_faults)
                {
                    self.complete(outcome, detail);
                    self.flush_cleanup(&mut actions);
                    if self.finished {
                        actions.push(Action::Finished);
                    }
                    continue;
                }
            }

            if now.duration_since(self.step_started) >= step.timeout {
                let detail = format!("timeout after {} ms", step.timeout.as_millis());
                self.complete(Outcome::Fail, detail);
                self.flush_cleanup(&mut actions);
                if self.finished {
                    actions.push(Action::Finished);
                }
                continue;
            }
            break;
        }
        actions
    }

    /// Consumes one protocol line. Reply steps advance here; telemetry steps
    /// collect evidence and are then judged by `poll`.
    pub fn observe(
        &mut self,
        message: &Message,
        core: Option<CoreTelemetry>,
        mb: Option<MbTelemetry>,
    ) {
        if self.finished || self.step >= STEPS.len() {
            return;
        }
        let step = &STEPS[self.step];

        if step.command.is_none() {
            if let Some((outcome, detail)) = judge(step.expect, core, mb, self.baseline_faults) {
                self.complete(outcome, detail);
            }
            return;
        }

        match (step.expect, message) {
            (Expect::Pong, Message::Pong) => self.complete(Outcome::Pass, "PONG".to_owned()),
            (Expect::Pong, Message::Err(text)) => self.fail_now(text.clone()),

            (Expect::Status, Message::Status(status)) => self.complete(
                Outcome::Pass,
                format!(
                    "STATE {} (faults {})",
                    status.state_name,
                    status
                        .faults
                        .map_or_else(|| "--".to_owned(), |count| count.to_string())
                ),
            ),
            (Expect::Status, Message::Err(text)) => self.fail_now(text.clone()),

            (Expect::Telemetry, Message::Core(_)) => {
                self.saw_core = true;
                self.complete_telemetry();
            }
            (Expect::Telemetry, Message::Imu(_)) => {
                self.saw_imu = true;
                self.complete_telemetry();
            }
            (Expect::Telemetry, Message::Mb(_)) => {
                self.saw_mb = true;
                self.complete_telemetry();
            }
            (Expect::Telemetry, Message::Err(text)) => self.fail_now(text.clone()),

            (Expect::Ok, Message::Ok(_)) => self.complete(Outcome::Pass, "OK".to_owned()),
            (Expect::Ok, Message::Rejected(text)) | (Expect::Ok, Message::Err(text)) => {
                self.fail_now(text.clone())
            }

            (Expect::RejectedConsent, Message::Rejected(text)) => {
                if contains(text, "operator consent") {
                    self.complete(Outcome::Pass, text.clone());
                } else {
                    self.fail_now(text.clone());
                }
            }
            // Gains and the recorded equilibrium are checked before consent,
            // so a bare robot names those. Every accepted answer proves the
            // request was not granted.
            (Expect::RejectedArm, Message::Rejected(text)) => {
                if contains(text, "balance gains are absent")
                    || contains(text, "equilibrium pitch")
                    || contains(text, "operator consent")
                {
                    self.complete(Outcome::Pass, text.clone());
                } else {
                    self.fail_now(text.clone());
                }
            }
            (Expect::RejectedRange, Message::Rejected(text)) => {
                if contains(text, "within -1..=1") {
                    self.complete(Outcome::Pass, text.clone());
                } else {
                    self.fail_now(text.clone());
                }
            }
            (Expect::RejectedConsent, Message::Ok(_))
            | (Expect::RejectedArm, Message::Ok(_))
            | (Expect::RejectedRange, Message::Ok(_)) => {
                self.fail_now("command was accepted but had to be refused".to_owned());
            }
            (Expect::RejectedConsent, Message::Err(text))
            | (Expect::RejectedArm, Message::Err(text))
            | (Expect::RejectedRange, Message::Err(text)) => self.fail_now(text.clone()),

            _ => {}
        }
    }

    /// Stops the check and returns the commands that remove authority.
    pub fn abort(&mut self) -> Vec<&'static str> {
        if !self.finished {
            self.skip_remaining("stopped by the operator");
        }
        vec!["SET 0 0", "OPERATOR OFF"]
    }

    fn flush_cleanup(&mut self, actions: &mut Vec<Action>) {
        if self.pending_cleanup {
            self.pending_cleanup = false;
            actions.push(Action::Send("SET 0 0"));
            actions.push(Action::Send("OPERATOR OFF"));
        }
    }

    fn complete_telemetry(&mut self) {
        if self.saw_core && self.saw_imu && self.saw_mb {
            self.complete(Outcome::Pass, "CORE, IMU and MB received".to_owned());
        }
    }

    fn complete(&mut self, outcome: Outcome, detail: String) {
        if self.step < self.results.len() {
            let index = self.step;
            self.results[index].outcome = outcome;
            self.results[index].detail = detail;
            self.step += 1;
            self.sent = false;
            if outcome == Outcome::Fail {
                // A failed step is a bench defect; stop touching authority and
                // let the next poll clear it.
                self.pending_cleanup = true;
                let detail = if index < SAFETY_PREFIX_END {
                    "aborted after a failed prerequisite"
                } else {
                    "aborted after a failed check"
                };
                self.skip_remaining(detail);
            }
            if self.step >= STEPS.len() {
                self.finished = true;
            }
        }
    }

    fn fail_now(&mut self, detail: String) {
        self.complete(Outcome::Fail, detail);
    }

    fn set_outcome(&mut self, outcome: Outcome, detail: String) {
        if self.step < self.results.len() {
            self.results[self.step].outcome = outcome;
            self.results[self.step].detail = detail;
        }
    }

    fn skip_remaining(&mut self, detail: &str) {
        for result in &mut self.results[self.step..] {
            if !result.outcome.is_finished() {
                result.outcome = Outcome::Skipped;
                result.detail = detail.to_owned();
            }
        }
        self.step = STEPS.len();
        self.finished = true;
    }
}

fn contains(text: &str, needle: &str) -> bool {
    text.to_ascii_lowercase().contains(needle)
}

/// Judges a step that reads telemetry instead of a reply. A `None` means the
/// evidence is not in yet; a failing verdict is returned as soon as it is
/// certain, so a broken check does not wait for the timeout.
fn judge(
    expect: Expect,
    core: Option<CoreTelemetry>,
    mb: Option<MbTelemetry>,
    baseline_faults: Option<u32>,
) -> Option<(Outcome, String)> {
    match expect {
        Expect::Health => {
            let core = core?;
            let mb = mb?;
            if core.imu_age_ms > FRESH_AGE_MS {
                return Some((
                    Outcome::Fail,
                    format!("IMU age {} ms exceeds {FRESH_AGE_MS} ms", core.imu_age_ms),
                ));
            }
            if core.link_age_ms > FRESH_AGE_MS {
                return Some((
                    Outcome::Fail,
                    format!(
                        "mainboard link age {} ms exceeds {FRESH_AGE_MS} ms",
                        core.link_age_ms
                    ),
                ));
            }
            if mb.cmd1 != 0 || mb.cmd2 != 0 {
                return Some((
                    Outcome::Fail,
                    format!("motors commanded while idle: {}/{}", mb.cmd1, mb.cmd2),
                ));
            }
            Some((
                Outcome::Pass,
                format!(
                    "imu {} ms, link {} ms, cmd 0/0, pack {:.2} V",
                    core.imu_age_ms, core.link_age_ms, mb.battery_v
                ),
            ))
        }
        Expect::SetpointLive => {
            let core = core?;
            // The setpoint is stored before the next `TELEM CORE` tick; absence
            // is transient until that tick, so only a wrong stored value fails
            // immediately. A setpoint that never appears fails on timeout.
            if !core.has_setpoint {
                return None;
            }
            if (core.throttle - CHECK_THROTTLE).abs() > SETPOINT_TOLERANCE
                || (core.steer - CHECK_STEER).abs() > SETPOINT_TOLERANCE
            {
                return Some((
                    Outcome::Fail,
                    format!("stored {:+.3}/{:.3}", core.throttle, core.steer),
                ));
            }
            Some((
                Outcome::Pass,
                format!(
                    "stored {:+.3}/{:.3}, age {} ms",
                    core.throttle, core.steer, core.setpoint_age_ms
                ),
            ))
        }
        Expect::SetpointCleared => {
            let core = core?;
            // Same one-tick delay after `OPERATOR OFF`; wait for the section.
            if core.has_setpoint {
                return None;
            }
            Some((Outcome::Pass, "setpoint cleared".to_owned()))
        }
        Expect::FaultsStable => {
            let core = core?;
            let baseline = baseline_faults?;
            if core.fault_count > baseline {
                return Some((
                    Outcome::Fail,
                    format!("faults grew {baseline} -> {}", core.fault_count),
                ));
            }
            Some((Outcome::Pass, format!("faults stable at {baseline}")))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn core(state_tag: u8, has_setpoint: bool) -> CoreTelemetry {
        CoreTelemetry {
            state_tag,
            imu_age_ms: 5,
            link_age_ms: 7,
            has_setpoint,
            throttle: if has_setpoint { CHECK_THROTTLE } else { 0.0 },
            steer: if has_setpoint { CHECK_STEER } else { 0.0 },
            setpoint_age_ms: if has_setpoint { 20 } else { 0 },
            ..CoreTelemetry::default()
        }
    }

    fn mb() -> MbTelemetry {
        MbTelemetry {
            battery_v: 40.2,
            ..MbTelemetry::default()
        }
    }

    fn send(actions: &[Action]) -> Option<&'static str> {
        actions.iter().find_map(|action| match action {
            Action::Send(line) => Some(*line),
            Action::Finished => None,
        })
    }

    fn status() -> Message {
        Message::Status(crate::protocol::Status {
            state_name: "IDLE".to_owned(),
            faults: Some(0),
            imu_age_ms: Some(5),
            link_age_ms: Some(7),
            bridge_bytes: Some(0),
        })
    }

    /// Drives the script to completion with the expected replies.
    fn run_happy_path(check: &mut BenchCheck, now: Instant) -> Vec<Outcome> {
        let idle = core(IDLE_TAG, false);
        let live = core(IDLE_TAG, true);
        let mut actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("OPERATOR OFF"));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("PING"));
        check.observe(&Message::Pong, Some(idle), Some(mb()));

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("STATUS"));
        check.observe(&status(), Some(idle), Some(mb()));

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("TELEM ALL"));
        check.observe(&Message::Core(idle), Some(idle), Some(mb()));
        check.observe(
            &Message::Imu(crate::model::ImuTelemetry::default()),
            Some(idle),
            Some(mb()),
        );
        check.observe(&Message::Mb(mb()), Some(idle), Some(mb()));

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("SET 0.5 0"));
        check.observe(
            &Message::Rejected("REJECTED: operator consent required".to_owned()),
            Some(idle),
            Some(mb()),
        );

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("ARM"));
        check.observe(
            &Message::Rejected("REJECTED: balance gains are absent".to_owned()),
            Some(idle),
            Some(mb()),
        );

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("OPERATOR ON"));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("SET 1.5 0"));
        check.observe(
            &Message::Rejected("REJECTED: setpoint must be within -1..=1".to_owned()),
            Some(idle),
            Some(mb()),
        );

        actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(send(&actions), Some("SET 0.2 -0.1"));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));

        actions = check.poll(now, Some(live), Some(mb()));
        assert_eq!(send(&actions), Some("OPERATOR OFF"));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));

        let actions = check.poll(now, Some(idle), Some(mb()));
        assert_eq!(actions, vec![Action::Finished]);
        check.results().iter().map(|r| r.outcome).collect()
    }

    #[test]
    fn happy_path_passes_every_check() {
        let now = Instant::now();
        let mut check = BenchCheck::new(now);
        let outcomes = run_happy_path(&mut check, now);
        assert!(outcomes.iter().all(|outcome| *outcome == Outcome::Pass));
        assert!(!check.is_running());
        assert_eq!(check.tally(), (STEPS.len(), 0));
    }

    #[test]
    fn wrong_refusal_fails_the_step() {
        let now = Instant::now();
        let mut check = BenchCheck::new(now);
        let idle = core(IDLE_TAG, false);
        check.poll(now, Some(idle), Some(mb()));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));
        check.poll(now, Some(idle), Some(mb()));
        check.observe(&Message::Pong, Some(idle), Some(mb()));
        check.poll(now, Some(idle), Some(mb()));
        check.observe(&status(), Some(idle), Some(mb()));
        check.poll(now, Some(idle), Some(mb()));
        for message in [
            Message::Core(idle),
            Message::Imu(crate::model::ImuTelemetry::default()),
            Message::Mb(mb()),
        ] {
            check.observe(&message, Some(idle), Some(mb()));
        }
        check.poll(now, Some(idle), Some(mb()));
        check.observe(
            &Message::Rejected("REJECTED: something else".to_owned()),
            Some(idle),
            Some(mb()),
        );
        assert_eq!(check.results()[5].outcome, Outcome::Fail);
    }

    #[test]
    fn missing_reply_times_out() {
        let now = Instant::now();
        let mut check = BenchCheck::new(now);
        let idle = core(IDLE_TAG, false);
        check.poll(now, Some(idle), Some(mb()));
        check.observe(&Message::Ok("OK".to_owned()), Some(idle), Some(mb()));
        check.poll(now, Some(idle), Some(mb()));
        let actions = check.poll(now + Duration::from_secs(5), Some(idle), Some(mb()));
        assert_eq!(check.results()[1].outcome, Outcome::Fail);
        assert!(check.results()[1].detail.contains("timeout"));
        assert!(actions.contains(&Action::Finished));
        assert!(
            !check.is_running(),
            "a failed prerequisite must not store a setpoint"
        );
        assert!(check.results()[2..]
            .iter()
            .all(|result| result.outcome == Outcome::Skipped));
    }

    #[test]
    fn leaving_idle_aborts_and_drops_authority() {
        let now = Instant::now();
        let mut check = BenchCheck::new(now);
        let balancing = core(3, false);
        let actions = check.poll(now, Some(balancing), Some(mb()));
        assert_eq!(
            send(&actions),
            Some("SET 0 0"),
            "first abort command zeroes the setpoint"
        );
        assert!(actions.contains(&Action::Send("OPERATOR OFF")));
        assert!(actions.contains(&Action::Finished));
        assert!(!check.is_running());
        assert!(check
            .results()
            .iter()
            .all(|result| result.outcome == Outcome::Skipped));
    }

    #[test]
    fn abort_reports_skipped_and_returns_zeroing_commands() {
        let now = Instant::now();
        let mut check = BenchCheck::new(now);
        check.poll(now, Some(core(IDLE_TAG, false)), Some(mb()));
        let commands = check.abort();
        assert_eq!(commands, vec!["SET 0 0", "OPERATOR OFF"]);
        assert!(!check.is_running());
        assert!(check
            .results()
            .iter()
            .any(|result| result.outcome == Outcome::Skipped));
    }
}
