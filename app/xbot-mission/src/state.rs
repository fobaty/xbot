//! Shared mission state: link health, telemetry, the web deadman and events.
//!
//! The service is not an authority on its own. It only keeps the arm flag in
//! its outgoing SETPOINT frames while a logged-in page is ticking; the Pico
//! applies its own arming gate and expires the mission authority without a
//! fresh heartbeat.

use std::collections::hash_map::RandomState;
use std::collections::{HashMap, VecDeque};
use std::hash::{BuildHasher, Hasher};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::Serialize;
use tokio::sync::{Mutex, RwLock};
use xbot_core::state::State;

use crate::control::{apply_deadband, clamp_axis, forward_speed_mps};
use crate::protocol::{Telemetry, AUTHORITY_CONSOLE, AUTHORITY_MISSION, AUTHORITY_RADIO};

include!(concat!(env!("OUT_DIR"), "/mission_config.rs"));

const SESSION_TIMEOUT: Duration = Duration::from_secs(12 * 60 * 60);
const EVENT_CAPACITY: usize = 200;

/// Why a control request was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlError {
    LinkDown,
    TelemetryStale,
    NotIdle,
    Stopped,
    LeaseExpired,
    OutOfRange,
}

impl ControlError {
    pub const fn message(self) -> &'static str {
        match self {
            Self::LinkDown => "mission link is not open",
            Self::TelemetryStale => "robot telemetry is stale",
            Self::NotIdle => "robot is not idle; ARM is refused",
            Self::Stopped => "STOP is latched; press ARM to release",
            Self::LeaseExpired => "web control lease expired",
            Self::OutOfRange => "setpoint must be within -1..=1",
        }
    }
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct EventInfo {
    pub at_ms: u64,
    pub level: &'static str,
    pub text: String,
}

#[derive(Clone, Debug)]
struct EventEntry {
    at: Instant,
    level: &'static str,
    text: String,
}

#[derive(Clone, Debug)]
struct LinkStatus {
    open: bool,
    device: String,
    last_error: Option<String>,
    last_frame_at: Option<Instant>,
    frames: u64,
    crc_errors: u64,
    reconnects: u64,
}

#[derive(Clone, Copy, Debug)]
struct ControlState {
    throttle: f32,
    steer: f32,
    arm_requested: bool,
    arm_requested_at: Option<Instant>,
    last_setpoint_at: Option<Instant>,
    lease_until: Option<Instant>,
}

impl ControlState {
    const fn new() -> Self {
        Self {
            throttle: 0.0,
            steer: 0.0,
            arm_requested: false,
            arm_requested_at: None,
            last_setpoint_at: None,
            lease_until: None,
        }
    }

    fn zero(&mut self) {
        self.throttle = 0.0;
        self.steer = 0.0;
        self.last_setpoint_at = None;
    }
}

#[derive(Clone, Debug)]
struct Inner {
    started: Instant,
    telemetry: Option<Telemetry>,
    telemetry_at: Option<Instant>,
    link: LinkStatus,
    control: ControlState,
    stop_latched: bool,
    mission_was_armed: bool,
    events: VecDeque<EventEntry>,
}

impl Inner {
    fn new(device: String, now: Instant) -> Self {
        let mut inner = Self {
            started: now,
            telemetry: None,
            telemetry_at: None,
            link: LinkStatus {
                open: false,
                device,
                last_error: None,
                last_frame_at: None,
                frames: 0,
                crc_errors: 0,
                reconnects: 0,
            },
            control: ControlState::new(),
            stop_latched: false,
            mission_was_armed: false,
            events: VecDeque::new(),
        };
        inner.record_event(now, "info", "mission service started");
        inner
    }

    fn record_event(&mut self, now: Instant, level: &'static str, text: impl Into<String>) {
        if self.events.len() == EVENT_CAPACITY {
            let _ = self.events.pop_front();
        }
        self.events.push_back(EventEntry {
            at: now,
            level,
            text: text.into(),
        });
    }

    fn telemetry_age(&self, now: Instant) -> Option<Duration> {
        self.telemetry_at
            .map(|at| now.saturating_duration_since(at))
    }

    fn telemetry_fresh(&self, now: Instant) -> bool {
        self.telemetry_age(now)
            .is_some_and(|age| age <= Duration::from_millis(MISSION_TELEMETRY_TIMEOUT_MS))
    }

    fn release_arm(&mut self, now: Instant, reason: &str) {
        if self.control.arm_requested || self.control.lease_until.is_some() {
            self.control.arm_requested = false;
            self.control.arm_requested_at = None;
            self.control.lease_until = None;
            self.control.zero();
            self.record_event(now, "warn", reason);
        }
    }

    fn arm(&mut self, now: Instant) -> Result<(), ControlError> {
        if !self.link.open {
            return Err(ControlError::LinkDown);
        }
        if !self.telemetry_fresh(now) {
            return Err(ControlError::TelemetryStale);
        }
        let already_armed = self
            .telemetry
            .is_some_and(|telemetry| telemetry.mission_armed());
        if !already_armed
            && self
                .telemetry
                .is_some_and(|telemetry| telemetry.state != State::Idle.tag())
        {
            return Err(ControlError::NotIdle);
        }
        if self.stop_latched {
            self.stop_latched = false;
        }
        self.control.arm_requested = true;
        self.control.arm_requested_at = Some(now);
        self.control.lease_until =
            Some(now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS.round() as u64));
        self.control.zero();
        self.record_event(now, "warn", "ARM requested by web operator");
        Ok(())
    }

    fn disarm(&mut self, now: Instant) {
        self.control.arm_requested = false;
        self.control.arm_requested_at = None;
        self.control.lease_until = None;
        self.control.zero();
        self.stop_latched = false;
        self.record_event(now, "warn", "DISARM by web operator");
    }

    fn stop(&mut self, now: Instant) {
        self.control.arm_requested = false;
        self.control.arm_requested_at = None;
        self.control.lease_until = None;
        self.control.zero();
        self.stop_latched = true;
        self.record_event(
            now,
            "error",
            "STOP: mission setpoints zeroed and web ARM latched off",
        );
    }

    fn tick(&mut self, now: Instant, throttle: f32, steer: f32) -> Result<(), ControlError> {
        if self.stop_latched {
            return Err(ControlError::Stopped);
        }
        if !self.control.arm_requested {
            return Err(ControlError::LeaseExpired);
        }
        if self
            .control
            .lease_until
            .is_none_or(|until| now.saturating_duration_since(until) > Duration::ZERO)
        {
            self.control.arm_requested = false;
            self.control.lease_until = None;
            self.control.zero();
            return Err(ControlError::LeaseExpired);
        }
        let throttle = clamp_axis(throttle).map_err(|_| ControlError::OutOfRange)?;
        let steer = clamp_axis(steer).map_err(|_| ControlError::OutOfRange)?;
        self.control.throttle = apply_deadband(throttle, MISSION_DEADBAND_FRACTION);
        self.control.steer = apply_deadband(steer, MISSION_DEADBAND_FRACTION);
        self.control.last_setpoint_at = Some(now);
        self.control.lease_until =
            Some(now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS.round() as u64));
        Ok(())
    }

    /// Produces the next outgoing frame. Expiry is evaluated here, not in the
    /// browser, so a hung page or a stopped task can never keep authority.
    fn next_frame(&mut self, now: Instant) -> (f32, f32, bool) {
        if self.stop_latched || !self.control.arm_requested {
            return (0.0, 0.0, false);
        }
        if !self.telemetry_fresh(now) {
            self.release_arm(now, "telemetry stale: mission arm released");
            return (0.0, 0.0, false);
        }
        if self
            .control
            .lease_until
            .is_none_or(|until| now.saturating_duration_since(until) > Duration::ZERO)
        {
            self.release_arm(now, "web control lease expired: mission arm released");
            return (0.0, 0.0, false);
        }
        let mission_armed = self
            .telemetry
            .is_some_and(|telemetry| telemetry.mission_armed());
        if !mission_armed {
            let waited = self
                .control
                .arm_requested_at
                .map(|at| now.saturating_duration_since(at))
                .unwrap_or_default();
            if waited.as_millis() as u64 >= MISSION_ARM_ACK_MS {
                let reason = self
                    .telemetry
                    .and_then(|telemetry| telemetry.rejection_label())
                    .filter(|label| *label != "none")
                    .unwrap_or("no arm acknowledgement");
                let text = format!("ARM refused: {reason}");
                self.release_arm(now, &text);
                return (0.0, 0.0, false);
            }
            // Keep the heartbeat running while the Pico evaluates the request.
            return (0.0, 0.0, true);
        }
        let setpoint_fresh = self.control.last_setpoint_at.is_some_and(|at| {
            now.saturating_duration_since(at)
                <= Duration::from_millis(COMMAND_TIMEOUT_MS.round() as u64)
        });
        if setpoint_fresh {
            (self.control.throttle, self.control.steer, true)
        } else {
            (0.0, 0.0, true)
        }
    }

    fn update_telemetry(&mut self, now: Instant, telemetry: Telemetry) {
        let previous_state = self.telemetry.map(|old| old.state);
        let previous_authority = self.telemetry.map_or(0, |old| old.authority);
        self.telemetry = Some(telemetry);
        self.telemetry_at = Some(now);
        if previous_state != Some(telemetry.state) {
            self.record_event(
                now,
                "info",
                format!("state {}", crate::protocol::state_name(telemetry.state)),
            );
        }
        let now_armed = telemetry.mission_armed();
        if self.mission_was_armed && !now_armed {
            self.control.arm_requested = false;
            self.control.arm_requested_at = None;
            self.control.lease_until = None;
            self.control.zero();
            self.record_event(now, "warn", "Pico released mission authority");
        }
        self.mission_was_armed = now_armed;
        if previous_authority != telemetry.authority {
            let mut sources = Vec::new();
            if telemetry.authority & AUTHORITY_CONSOLE != 0 {
                sources.push("console");
            }
            if telemetry.authority & AUTHORITY_RADIO != 0 {
                sources.push("radio");
            }
            if telemetry.authority & AUTHORITY_MISSION != 0 {
                sources.push("mission");
            }
            let text = if sources.is_empty() {
                "arm authorities: none".to_owned()
            } else {
                format!("arm authorities: {}", sources.join(", "))
            };
            self.record_event(now, "info", text);
        }
    }

    fn snapshot(&self, now: Instant, name: &str) -> Snapshot {
        let telemetry = self.telemetry.map(|telemetry| TelemetryInfo {
            state: telemetry.state,
            state_name: telemetry.state_name().to_owned(),
            pitch_deg: telemetry.pitch_deg,
            roll_deg: telemetry.roll_deg,
            speed_r_rpm: telemetry.speed_r_rpm,
            speed_l_rpm: telemetry.speed_l_rpm,
            forward_speed_mps: forward_speed_mps(
                telemetry.speed_r_rpm,
                telemetry.speed_l_rpm,
                WHEEL_RADIUS_M,
            ),
            battery_v: telemetry.battery_v,
            faults: telemetry.faults,
            authority: AuthorityInfo {
                console: telemetry.authority & AUTHORITY_CONSOLE != 0,
                radio: telemetry.authority & AUTHORITY_RADIO != 0,
                mission: telemetry.authority & AUTHORITY_MISSION != 0,
            },
            rejection: telemetry.rejection,
            rejection_label: telemetry.rejection_label().map(str::to_owned),
            age_ms: self
                .telemetry_at
                .map(|at| now.saturating_duration_since(at).as_millis() as u64)
                .unwrap_or(0),
        });
        let lease_ms = self
            .control
            .lease_until
            .map(|until| until.saturating_duration_since(now).as_millis() as u64)
            .unwrap_or(0);
        Snapshot {
            now_ms: now.saturating_duration_since(self.started).as_millis() as u64,
            server: ServerInfo {
                name: name.to_owned(),
                version: env!("CARGO_PKG_VERSION").to_owned(),
                uptime_s: now.saturating_duration_since(self.started).as_secs(),
            },
            link: LinkInfo {
                open: self.link.open,
                device: self.link.device.clone(),
                last_error: self.link.last_error.clone(),
                last_frame_ms: self
                    .link
                    .last_frame_at
                    .map(|at| now.saturating_duration_since(at).as_millis() as u64),
                frames: self.link.frames,
                crc_errors: self.link.crc_errors,
                reconnects: self.link.reconnects,
            },
            telemetry,
            control: ControlInfo {
                arm_requested: self.control.arm_requested,
                armed: self
                    .telemetry
                    .is_some_and(|telemetry| telemetry.mission_armed()),
                stop_latched: self.stop_latched,
                lease_ms,
                throttle: self.control.throttle,
                steer: self.control.steer,
            },
            limits: LimitInfo {
                voltage_warn_v: VOLTAGE_WARN_V,
                voltage_derate_v: VOLTAGE_DERATE_V,
                voltage_stop_v: VOLTAGE_STOP_V,
                tilt_limit_deg: TILT_LIMIT_DEG,
                wheel_speed_limit_rpm: WHEEL_SPEED_LIMIT_RPM,
                drive_speed_limit_rpm: DRIVE_SPEED_LIMIT_RPM,
                deadband_fraction: MISSION_DEADBAND_FRACTION,
                telemetry_timeout_ms: MISSION_TELEMETRY_TIMEOUT_MS,
            },
            events: self
                .events
                .iter()
                .rev()
                .take(100)
                .map(|event| EventInfo {
                    at_ms: event.at.saturating_duration_since(self.started).as_millis() as u64,
                    level: event.level,
                    text: event.text.clone(),
                })
                .collect(),
        }
    }
}

/// Axum-facing shared service state.
pub struct MissionState {
    inner: RwLock<Inner>,
    pub sessions: Mutex<HashMap<String, Instant>>,
    password: String,
    name: String,
}

impl MissionState {
    pub fn new(password: String, name: String, device: String) -> Arc<Self> {
        Arc::new(Self {
            inner: RwLock::new(Inner::new(device, Instant::now())),
            sessions: Mutex::new(HashMap::new()),
            password,
            name,
        })
    }

    pub fn check_password(&self, candidate: &str) -> bool {
        constant_time_eq(self.password.as_bytes(), candidate.as_bytes())
    }

    pub async fn create_session(&self) -> String {
        let token = random_token();
        self.sessions
            .lock()
            .await
            .insert(token.clone(), Instant::now());
        token
    }

    pub async fn session_valid(&self, token: &str) -> bool {
        let now = Instant::now();
        let mut sessions = self.sessions.lock().await;
        sessions.retain(|_, created| now.saturating_duration_since(*created) < SESSION_TIMEOUT);
        sessions
            .get_mut(token)
            .map(|created| {
                *created = now;
            })
            .is_some()
    }

    pub async fn remove_session(&self, token: &str) {
        self.sessions.lock().await.remove(token);
    }

    pub async fn snapshot(&self, now: Instant) -> Snapshot {
        self.inner.read().await.snapshot(now, &self.name)
    }

    pub async fn arm(&self, now: Instant) -> Result<(), ControlError> {
        self.inner.write().await.arm(now)
    }

    pub async fn disarm(&self, now: Instant) {
        self.inner.write().await.disarm(now);
    }

    pub async fn stop(&self, now: Instant) {
        self.inner.write().await.stop(now);
    }

    pub async fn tick(&self, now: Instant, throttle: f32, steer: f32) -> Result<(), ControlError> {
        self.inner.write().await.tick(now, throttle, steer)
    }

    pub async fn next_frame(&self, now: Instant) -> (f32, f32, bool) {
        self.inner.write().await.next_frame(now)
    }

    pub async fn update_telemetry(&self, now: Instant, telemetry: Telemetry) {
        self.inner.write().await.update_telemetry(now, telemetry);
    }

    pub async fn link_opened(&self, now: Instant) {
        let mut inner = self.inner.write().await;
        inner.link.open = true;
        inner.link.last_error = None;
        inner.link.reconnects = inner.link.reconnects.saturating_add(1);
        let device = inner.link.device.clone();
        inner.record_event(now, "info", format!("mission link open: {device}"));
    }

    pub async fn link_lost(&self, now: Instant, reason: &str) {
        let mut inner = self.inner.write().await;
        inner.link.open = false;
        inner.link.last_error = Some(reason.to_owned());
        inner.stop_latched = true;
        inner.release_arm(now, "mission link lost: ARM latched off");
        inner.record_event(now, "error", format!("mission link lost: {reason}"));
    }

    pub async fn link_error(&self, now: Instant, reason: String) {
        let mut inner = self.inner.write().await;
        if inner.link.last_error.as_deref() != Some(reason.as_str()) {
            inner.link.last_error = Some(reason.clone());
            inner.record_event(now, "error", format!("mission link: {reason}"));
        }
    }

    pub async fn frame_received(&self, now: Instant) {
        let mut inner = self.inner.write().await;
        inner.link.frames = inner.link.frames.saturating_add(1);
        inner.link.last_frame_at = Some(now);
    }

    pub async fn crc_error(&self) {
        let mut inner = self.inner.write().await;
        inner.link.crc_errors = inner.link.crc_errors.saturating_add(1);
    }
}

/// Best-effort constant-time comparison for the deployment password.
fn constant_time_eq(expected: &[u8], candidate: &[u8]) -> bool {
    if expected.len() != candidate.len() {
        return false;
    }
    let mut difference = 0u8;
    for (left, right) in expected.iter().zip(candidate) {
        difference |= left ^ right;
    }
    difference == 0
}

/// Builds a 256-bit session token from the per-process randomised `RandomState`
/// keys, so the service needs no extra entropy crate.
fn random_token() -> String {
    let source = RandomState::new();
    let mut token = String::with_capacity(64);
    for counter in 0u64..4 {
        let mut hasher = source.build_hasher();
        hasher.write_u64(std::process::id().into());
        hasher.write_u64(counter);
        hasher.write_u128(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0),
        );
        token.push_str(&format!("{:016x}", hasher.finish()));
    }
    token
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Snapshot {
    pub now_ms: u64,
    pub server: ServerInfo,
    pub link: LinkInfo,
    pub telemetry: Option<TelemetryInfo>,
    pub control: ControlInfo,
    pub limits: LimitInfo,
    pub events: Vec<EventInfo>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ServerInfo {
    pub name: String,
    pub version: String,
    pub uptime_s: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LinkInfo {
    pub open: bool,
    pub device: String,
    pub last_error: Option<String>,
    pub last_frame_ms: Option<u64>,
    pub frames: u64,
    pub crc_errors: u64,
    pub reconnects: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TelemetryInfo {
    pub state: u8,
    pub state_name: String,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub forward_speed_mps: f32,
    pub battery_v: f32,
    pub faults: u32,
    pub authority: AuthorityInfo,
    pub rejection: u8,
    pub rejection_label: Option<String>,
    pub age_ms: u64,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AuthorityInfo {
    pub console: bool,
    pub radio: bool,
    pub mission: bool,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ControlInfo {
    pub arm_requested: bool,
    pub armed: bool,
    pub stop_latched: bool,
    pub lease_ms: u64,
    pub throttle: f32,
    pub steer: f32,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LimitInfo {
    pub voltage_warn_v: f32,
    pub voltage_derate_v: f32,
    pub voltage_stop_v: f32,
    pub tilt_limit_deg: f32,
    pub wheel_speed_limit_rpm: f32,
    pub drive_speed_limit_rpm: f32,
    pub deadband_fraction: f32,
    pub telemetry_timeout_ms: u64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{AUTHORITY_CONSOLE, AUTHORITY_MISSION};

    fn telemetry(state: u8, authority: u8, rejection: u8) -> Telemetry {
        Telemetry {
            state,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority,
            rejection,
        }
    }

    fn inner_at(now: Instant) -> Inner {
        let mut inner = Inner::new("/dev/null".to_owned(), now);
        inner.link.open = true;
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        inner
    }

    #[test]
    fn arm_is_refused_unless_telemetry_is_fresh() {
        let now = Instant::now();
        let mut inner = Inner::new("/dev/null".to_owned(), now);
        inner.link.open = true;
        assert_eq!(inner.arm(now), Err(ControlError::TelemetryStale));
    }

    #[test]
    fn arm_starts_request_and_lease_then_expires() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        assert_eq!(inner.arm(now), Ok(()));
        assert!(inner.control.arm_requested);
        let (_, _, arm) = inner.next_frame(now);
        assert!(arm);
        let late = now + Duration::from_millis(MISSION_AUTHORITY_WINDOW_MS as u64 + 1);
        inner.update_telemetry(late, telemetry(2, AUTHORITY_CONSOLE, 0));
        let (throttle, steer, arm) = inner.next_frame(late);
        assert_eq!((throttle, steer, arm), (0.0, 0.0, false));
        assert!(!inner.control.arm_requested);
    }

    #[test]
    fn stop_latches_until_a_new_arm_click() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.tick(now, 0.5, -0.5).unwrap();
        inner.stop(now);
        assert!(inner.stop_latched);
        assert_eq!(inner.tick(now, 0.0, 0.0), Err(ControlError::Stopped));
        inner.update_telemetry(now, telemetry(2, AUTHORITY_CONSOLE, 0));
        assert_eq!(inner.arm(now), Ok(()));
        assert!(!inner.stop_latched);
    }

    #[test]
    fn setpoints_expire_but_the_arm_heartbeat_keeps_running() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.tick(now, 0.5, -0.5).unwrap();
        let (throttle, steer, arm) = inner.next_frame(now);
        assert!(arm);
        assert!((throttle - 0.45).abs() < 1e-6);
        assert!((steer + 0.45).abs() < 1e-6);
        let late = now + Duration::from_millis(COMMAND_TIMEOUT_MS as u64 + 1);
        inner.update_telemetry(late, telemetry(3, AUTHORITY_MISSION, 0));
        let (throttle, steer, arm) = inner.next_frame(late);
        assert_eq!((throttle, steer), (0.0, 0.0));
        assert!(arm);
    }

    #[test]
    fn a_refused_arm_stops_after_the_ack_window() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        let late = now + Duration::from_millis(MISSION_ARM_ACK_MS + 1);
        inner.update_telemetry(late, telemetry(2, AUTHORITY_CONSOLE, 5));
        let (_, _, arm) = inner.next_frame(late);
        assert!(!arm);
        assert!(!inner.control.arm_requested);
    }

    #[test]
    fn a_pico_disarm_clears_the_web_request() {
        let now = Instant::now();
        let mut inner = inner_at(now);
        inner.arm(now).unwrap();
        inner.update_telemetry(now, telemetry(3, AUTHORITY_MISSION, 0));
        inner.update_telemetry(
            now + Duration::from_millis(100),
            telemetry(2, AUTHORITY_CONSOLE, 0),
        );
        assert!(!inner.control.arm_requested);
    }

    #[test]
    fn snapshot_reports_the_documented_fields() {
        let now = Instant::now();
        let inner = inner_at(now);
        let snapshot = inner.snapshot(now, "XBOT");
        assert_eq!(snapshot.server.name, "XBOT");
        assert_eq!(snapshot.telemetry.unwrap().state_name, "IDLE");
        assert!(!snapshot.control.armed);
    }
}
