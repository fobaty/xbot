//! Desktop bench console for the XBOT Pico 2 W.
//!
//! The layout follows the JBOT console: a top link bar, a left control rail,
//! and a central instrument panel with an attitude indicator, compass, gauge
//! cards, status chips, detail grids, the firmware log ring and the operator
//! event log.
//!
//! `ARM` is a heartbeat-gated request: the firmware checks gains, consent,
//! fresh sensors and the tilt guard, and disarms within
//! `console_arm_timeout_ms` once this window stops refreshing it. The RC
//! transmitter remains an alternative authority. `SET` lines are stored only
//! while the firmware holds explicit operator consent, and consent is dropped
//! whenever the link closes.

use std::time::{Duration, Instant};

use eframe::egui::{self, Align, Color32, Key, Layout, Margin, RichText, ScrollArea, Stroke, Vec2};

use crate::attitude::{self, Attitude};
use crate::check::{Action, BenchCheck, Outcome};
use crate::cli::Config;
use crate::console::{self, LineCommand, LogMode, TelemetryMode};
use crate::joystick::{self, Axes};
use crate::link::{self, LinkEvent, LinkHandle};
use crate::model::{ConsoleState, CoreTelemetry, ImuTelemetry, LogEntry, MbTelemetry};
use crate::protocol::{Message, Status};
use crate::record::{self, EventLog, SessionRecorder};
use crate::theme;
use crate::trend::{self, History, Sample as TrendSample};

/// Telemetry older than this is drawn with a stale badge.
const STALE_AFTER: Duration = Duration::from_millis(500);
/// `STATUS` poll period while the link is open.
const STATUS_PERIOD: Duration = Duration::from_secs(1);
/// Port rescan period while no link is open, so a re-enumerated Pico appears
/// in the selector without a manual Refresh.
const PORT_SCAN_PERIOD: Duration = Duration::from_secs(1);
/// Minimum spacing between `SET` lines while a slider is dragged.
const SETPOINT_PERIOD: Duration = Duration::from_millis(50);
/// Minimum spacing between `MOTOR` lines while the hold button is down. The
/// firmware drops the demand after its own hold timeout; this is the refresh.
const MOTOR_PERIOD: Duration = Duration::from_millis(100);
/// Retained operator events. The firmware log ring has its own bound.
const EVENT_CAPACITY: usize = 400;
/// Telemetry recording period.
const RECORD_PERIOD: Duration = Duration::from_millis(100);
/// Trend sampling period. Matches the recorder so the dashboard and the CSV
/// describe the same window.
const TREND_PERIOD: Duration = Duration::from_millis(100);
/// Retained raw commands for Up/Down recall.
const COMMAND_HISTORY_CAPACITY: usize = 50;
/// Joystick diameter in the control rail.
const JOYSTICK_SIZE: f32 = 168.0;
/// Console arm heartbeat. The firmware disarms after `console_arm_timeout_ms`
/// (300 ms), so losing the app or the USB link stops the motors.
const ARM_PERIOD: Duration = Duration::from_millis(100);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Level {
    Error,
    Warn,
    Info,
    Debug,
}

impl Level {
    const fn tag(self) -> &'static str {
        match self {
            Self::Error => "ERR",
            Self::Warn => "WRN",
            Self::Info => "INF",
            Self::Debug => "DBG",
        }
    }

    const fn color(self) -> Color32 {
        match self {
            Self::Error => theme::RED,
            Self::Warn => theme::AMBER,
            Self::Info => theme::TEXT,
            Self::Debug => theme::MUTED,
        }
    }
}

struct Event {
    at: Instant,
    level: Level,
    text: String,
}

/// Root application state.
pub struct ConsoleApp {
    config: Config,
    ports: Vec<String>,
    port: String,
    link: Option<LinkHandle>,
    connected: bool,

    demo: bool,
    demo_started: Instant,

    state: ConsoleState,
    status: Option<Status>,
    last_telemetry: Option<Instant>,
    last_rx: Option<Instant>,
    core_at: Option<Instant>,
    imu_at: Option<Instant>,
    mb_at: Option<Instant>,
    legacy_at: Option<Instant>,

    started: Instant,
    events: Vec<Event>,
    operator: bool,
    /// Local mirror of the console arm session; the firmware owns the decision.
    console_arm: bool,
    last_arm_tx: Instant,
    throttle: f32,
    steer: f32,
    joystick_active: bool,
    last_setpoint_tx: Instant,
    /// Hold-to-run bench motor demand, separate from the balance setpoint.
    motor_throttle: f32,
    motor_steer: f32,
    motor_hold: bool,
    motor_streaming: bool,
    last_motor_tx: Instant,
    last_status_poll: Instant,
    last_port_scan: Instant,
    command: String,
    command_history: Vec<String>,
    command_recall: Option<usize>,

    history: History,
    last_trend: Instant,

    recorder: Option<SessionRecorder>,
    last_record: Instant,
    event_log: Option<EventLog>,
    /// Active protocol and safety self-check, if the operator started one.
    check: Option<BenchCheck>,
    styled: bool,
}

impl ConsoleApp {
    /// Builds the application. Opens the event log but no serial port.
    pub fn new(config: Config) -> Self {
        let ports = link::available_ports();
        let port = config
            .port
            .clone()
            .unwrap_or_else(|| preferred_port(&ports));
        let event_log = match EventLog::open(&record::logs_dir()) {
            Ok(log) => Some(log),
            Err(error) => {
                eprintln!("cannot open event log: {error}");
                None
            }
        };
        let mut app = Self {
            demo: config.mode == crate::cli::Mode::Demo,
            config,
            ports,
            port,
            link: None,
            connected: false,
            demo_started: Instant::now(),
            state: ConsoleState::new(),
            status: None,
            last_telemetry: None,
            last_rx: None,
            core_at: None,
            imu_at: None,
            mb_at: None,
            legacy_at: None,
            started: Instant::now(),
            events: Vec::new(),
            operator: false,
            console_arm: false,
            last_arm_tx: Instant::now() - ARM_PERIOD,
            throttle: 0.0,
            steer: 0.0,
            joystick_active: false,
            last_setpoint_tx: Instant::now() - SETPOINT_PERIOD,
            motor_throttle: 0.0,
            motor_steer: 0.0,
            motor_hold: false,
            motor_streaming: false,
            last_motor_tx: Instant::now() - MOTOR_PERIOD,
            last_status_poll: Instant::now() - STATUS_PERIOD,
            last_port_scan: Instant::now(),
            command: String::new(),
            command_history: Vec::new(),
            command_recall: None,
            history: History::new(),
            last_trend: Instant::now(),
            recorder: None,
            last_record: Instant::now(),
            event_log,
            check: None,
            styled: false,
        };
        app.operator = app.config.operator;
        if app.demo {
            app.note(
                Level::Info,
                "demo mode: synthetic telemetry, no serial port",
            );
        } else if app.config.port.is_some() {
            app.connect();
        } else {
            app.note(Level::Info, "select a Pico CDC-ACM port and press Connect");
        }
        app
    }

    // ---------------------------------------------------------------- link --

    fn refresh_ports(&mut self) {
        self.ports = link::available_ports();
        if !self.ports.iter().any(|name| name == &self.port) {
            self.port = preferred_port(&self.ports);
        }
    }

    fn connect(&mut self) {
        if self.demo {
            self.note(
                Level::Warn,
                "leave demo mode before opening the serial port",
            );
            return;
        }
        if self.port.trim().is_empty() {
            self.note(Level::Warn, "no serial port selected");
            return;
        }
        self.disconnect(false);
        match LinkHandle::connect(self.port.clone()) {
            Ok(link) => {
                self.link = Some(link);
                self.connected = false;
                self.note(Level::Info, format!("opening {}", self.port));
            }
            Err(error) => self.note(Level::Error, format!("cannot start link: {error}")),
        }
    }

    fn disconnect(&mut self, announce: bool) {
        if let Some(mut link) = self.link.take() {
            // The link thread writes `MOTOR OFF`, `SET 0 0` and `OPERATOR OFF`
            // before the port is released; this is the last line of defence on
            // a normal close. An unexpected USB removal cannot be helped here:
            // the firmware drops the bench demand after its hold timeout and
            // expires a stale setpoint after `command_timeout_ms`.
            link.shutdown();
            self.connected = false;
            self.operator = false;
            self.motor_hold = false;
            self.motor_streaming = false;
            self.throttle = 0.0;
            self.steer = 0.0;
            self.joystick_active = false;
            self.check = None;
            self.history.clear();
            if announce {
                self.note(Level::Warn, "link closed by the operator");
            }
        }
    }

    fn set_demo(&mut self, demo: bool) {
        if demo == self.demo {
            return;
        }
        if demo {
            self.disconnect(true);
            self.demo = true;
            self.demo_started = Instant::now();
            self.state = ConsoleState::new();
            self.history.clear();
            self.joystick_active = false;
            self.throttle = 0.0;
            self.steer = 0.0;
            self.status = None;
            self.core_at = None;
            self.imu_at = None;
            self.mb_at = None;
            self.legacy_at = None;
            self.last_telemetry = Some(Instant::now());
            self.note(
                Level::Info,
                "demo mode: synthetic telemetry, no serial port",
            );
        } else {
            self.demo = false;
            self.state = ConsoleState::new();
            self.history.clear();
            self.joystick_active = false;
            self.throttle = 0.0;
            self.steer = 0.0;
            self.status = None;
            self.core_at = None;
            self.imu_at = None;
            self.mb_at = None;
            self.legacy_at = None;
            self.last_telemetry = None;
            self.note(Level::Info, "demo mode off");
        }
    }

    fn poll_link(&mut self) {
        let mut events = Vec::new();
        if let Some(link) = self.link.as_mut() {
            events = link.drain();
        }
        for event in events {
            self.handle_link_event(event);
        }

        self.drive_bench_check();
        self.drive_motor_test();
        let checking = self.check.as_ref().is_some_and(BenchCheck::is_running);

        if self.connected && !checking && self.last_status_poll.elapsed() >= STATUS_PERIOD {
            self.last_status_poll = Instant::now();
            self.send_line("STATUS".to_owned(), Level::Debug);
        }

        // The firmware drops a setpoint after `command_timeout_ms`; while the
        // stick is held, refresh it at the same rate as a slider drag.
        if self.joystick_active && self.operator && self.connected && !checking {
            self.send_setpoint();
        }

        // Console arm is a deadman: the firmware disarms when this heartbeat
        // stops, so a frozen app or a pulled cable cannot leave torque on.
        if self.console_arm {
            if !self.connected || self.demo || !self.operator {
                self.console_arm = false;
            } else if self.last_arm_tx.elapsed() >= ARM_PERIOD {
                self.last_arm_tx = Instant::now();
                self.send_line("ARM".to_owned(), Level::Debug);
            }
        }

        // Keep the selector current while offline so a Pico that re-enumerated
        // after a restart can be connected without a manual Refresh.
        if self.link.is_none() && self.last_port_scan.elapsed() >= PORT_SCAN_PERIOD {
            self.last_port_scan = Instant::now();
            self.refresh_ports();
        }
    }

    fn handle_link_event(&mut self, event: LinkEvent) {
        match event {
            LinkEvent::Connected { port } => {
                self.connected = true;
                self.last_rx = Some(Instant::now());
                // The link thread may have adopted a re-enumerated port.
                if self.port != port {
                    self.port = port.clone();
                    self.ports = link::available_ports();
                }
                self.note(Level::Info, format!("linked to {port}"));
                // The link thread already requested structured telemetry and a
                // status line; only the operator consent intent is host state.
                if self.operator {
                    self.send_line("OPERATOR ON".to_owned(), Level::Info);
                }
            }
            LinkEvent::Disconnected { reason } => {
                self.connected = false;
                // Consent is session state, not host state: a reconnect must
                // be an explicit operator decision.
                self.operator = false;
                self.console_arm = false;
                self.motor_hold = false;
                self.motor_streaming = false;
                self.throttle = 0.0;
                self.steer = 0.0;
                self.joystick_active = false;
                self.check = None;
                self.history.clear();
                self.refresh_ports();
                self.note(Level::Warn, format!("link lost: {reason}"));
            }
            LinkEvent::Notice(text) => self.note(Level::Warn, text),
            LinkEvent::Message { raw, message } => {
                self.last_rx = Some(Instant::now());
                self.apply_message(*message, raw);
            }
        }
    }

    fn apply_message(&mut self, message: Message, raw: String) {
        let observed = message.clone();
        match message {
            Message::Core(value) => {
                self.state
                    .apply_section(crate::model::SectionData::Core(value));
                self.core_at = Some(Instant::now());
                self.last_telemetry = self.core_at;
            }
            Message::Imu(value) => {
                self.state
                    .apply_section(crate::model::SectionData::Imu(value));
                self.imu_at = Some(Instant::now());
                self.last_telemetry = self.imu_at;
            }
            Message::Mb(value) => {
                self.state
                    .apply_section(crate::model::SectionData::Mb(value));
                self.mb_at = Some(Instant::now());
                self.last_telemetry = self.mb_at;
            }
            Message::Compact(sample) => {
                self.state.apply_legacy(sample);
                self.legacy_at = Some(Instant::now());
                self.last_telemetry = self.legacy_at;
            }
            Message::Status(status) => {
                self.status = Some(status);
            }
            Message::Log(entry) => {
                if matches!(entry.level, 'E' | 'W') {
                    self.note(
                        if entry.level == 'E' {
                            Level::Error
                        } else {
                            Level::Warn
                        },
                        format!("firmware {}: {}", entry.seq, entry.message),
                    );
                }
                self.state.push_log(entry);
            }
            Message::Pong => self.note(Level::Info, "PONG"),
            // `OK` is the normal reply to every command; showing one per
            // slider step would bury the events that matter.
            Message::Ok(_) => {}
            Message::Rejected(text) => {
                // A refused beat must stop the heartbeat, otherwise the window
                // keeps hammering ARM with a precondition it cannot meet.
                if self.console_arm && !text.contains("setpoint") && !text.contains("motor") {
                    self.console_arm = false;
                    self.note(Level::Warn, format!("console arm refused: {text}"));
                } else {
                    self.note(Level::Warn, text);
                }
            }
            Message::Err(text) => self.note(Level::Error, text),
            Message::Banner(text) => self.note(Level::Info, text),
            Message::Garbage(_) => self.note(Level::Debug, format!("unparsed: {raw}")),
        }
        if let Some(check) = self.check.as_mut() {
            check.observe(&observed, self.state.core, self.state.mb);
        }
    }

    fn send_line(&mut self, line: String, level: Level) {
        let sent = self
            .link
            .as_mut()
            .is_some_and(|link| link.send(line.clone()));
        if sent {
            self.note(level, format!("tx {line}"));
        } else {
            self.note(Level::Warn, format!("not sent (link offline): {line}"));
        }
    }

    fn send_setpoint(&mut self) {
        if !self.operator {
            self.throttle = 0.0;
            self.steer = 0.0;
            self.note(Level::Warn, "setpoint refused: operator consent is off");
            return;
        }
        if !self.connected {
            self.note(Level::Warn, "setpoint refused: link offline");
            return;
        }
        if self.last_setpoint_tx.elapsed() < SETPOINT_PERIOD {
            return;
        }
        self.last_setpoint_tx = Instant::now();
        let line = format!("SET {:.3} {:.3}", self.throttle, self.steer);
        let sent = self
            .link
            .as_mut()
            .is_some_and(|link| link.send(line.clone()));
        if sent {
            // Keep the action CSV and the event file complete without pushing
            // one panel row per 50 ms while a slider is being dragged.
            self.log_only(Level::Debug, format!("tx {line}"));
        } else {
            self.note(Level::Warn, format!("not sent (link offline): {line}"));
        }
    }

    fn set_operator(&mut self, enabled: bool) {
        self.operator = enabled;
        if enabled {
            self.send_line("OPERATOR ON".to_owned(), Level::Info);
            self.note(
                Level::Warn,
                "debug setpoint consent enabled; console arm still needs a click",
            );
        } else {
            self.stop_motor_test();
            self.console_arm = false;
            self.send_line("OPERATOR OFF".to_owned(), Level::Info);
            self.throttle = 0.0;
            self.steer = 0.0;
            self.joystick_active = false;
            self.note(Level::Info, "operator consent cleared; setpoint zeroed");
        }
    }

    fn zero_setpoint(&mut self) {
        self.throttle = 0.0;
        self.steer = 0.0;
        self.joystick_active = false;
        self.send_line("SET 0 0".to_owned(), Level::Info);
    }

    // ---------------------------------------------------------- motor bench --

    /// Streams the hold-to-run demand while the button is down. The firmware
    /// scales it by the bench limit and refuses it outside `IDLE`, so the app
    /// only has to stop asking when the link, consent or state changes.
    fn drive_motor_test(&mut self) {
        let allowed = self.connected
            && self.operator
            && !self.demo
            && self.state_name() == "IDLE"
            && !self.check.as_ref().is_some_and(BenchCheck::is_running);
        if !allowed || !self.motor_hold {
            self.stop_motor_test();
            return;
        }
        if self.last_motor_tx.elapsed() < MOTOR_PERIOD {
            return;
        }
        self.last_motor_tx = Instant::now();
        let line = format!("MOTOR {:.3} {:.3}", self.motor_throttle, self.motor_steer);
        let sent = self
            .link
            .as_mut()
            .is_some_and(|link| link.send(line.clone()));
        self.motor_streaming = sent;
        if sent {
            self.log_only(Level::Debug, format!("tx {line}"));
        } else {
            self.note(Level::Warn, format!("not sent (link offline): {line}"));
        }
    }

    /// Stops the bench test. `MOTOR OFF` goes out once, from whichever path
    /// ends the run: button release, consent change, STOP or a disconnect.
    fn stop_motor_test(&mut self) {
        self.motor_hold = false;
        let streaming = self.motor_streaming;
        self.motor_streaming = false;
        if streaming && self.connected {
            self.send_line("MOTOR OFF".to_owned(), Level::Info);
        }
    }

    /// Requests console authority. The firmware re-checks every precondition
    /// and answers `REJECTED` with the missing one; this only starts the
    /// heartbeat and asks.
    fn arm(&mut self) {
        if self.demo || !self.connected {
            self.note(Level::Warn, "arm refused: link offline");
            return;
        }
        if !self.operator {
            self.note(Level::Warn, "arm refused: operator consent is off");
            return;
        }
        self.console_arm = true;
        self.last_arm_tx = Instant::now();
        self.send_line("ARM".to_owned(), Level::Warn);
        self.note(
            Level::Warn,
            "console arm requested; heartbeat 10 Hz, release or STOP disarms",
        );
    }

    /// Drops console authority immediately.
    fn disarm(&mut self) {
        let was_armed = self.console_arm;
        self.console_arm = false;
        if self.connected {
            self.send_line("DISARM".to_owned(), Level::Warn);
        }
        if was_armed {
            self.note(Level::Info, "console disarm sent");
        }
    }

    /// Operator stop: zero the stored setpoint, drop consent and release the
    /// stick. This can only reduce authority; it never arms or requests motion.
    fn emergency_stop(&mut self) {
        self.stop_motor_test();
        self.disarm();
        self.throttle = 0.0;
        self.steer = 0.0;
        self.joystick_active = false;
        if self.connected {
            // Zero first, then revoke consent, so a stale non-zero setpoint is
            // never left stored if the second line is lost.
            self.send_line("SET 0 0".to_owned(), Level::Warn);
            self.set_operator(false);
            self.note(
                Level::Warn,
                "STOP pressed: setpoint zeroed, consent cleared",
            );
        } else {
            self.note(
                Level::Warn,
                "STOP pressed: local setpoint zeroed (link offline)",
            );
        }
    }

    // --------------------------------------------------------- bench check --

    /// Starts the protocol and safety self-check. It is refused unless the
    /// firmware is `IDLE`, because the script stores a setpoint on purpose.
    fn start_bench_check(&mut self) {
        if self.demo {
            self.note(Level::Warn, "bench check needs a live link, not demo mode");
            return;
        }
        if !self.connected {
            self.note(Level::Warn, "bench check needs a live link");
            return;
        }
        let state = self.state_name();
        if state != "IDLE" {
            self.note(
                Level::Warn,
                format!("bench check needs IDLE, firmware is {state}"),
            );
            return;
        }
        self.drop_bench_authority();
        self.stop_motor_test();
        self.check = Some(BenchCheck::new(Instant::now()));
        self.note(
            Level::Info,
            "bench check started: protocol, health and safety",
        );
    }

    fn stop_bench_check(&mut self) {
        let commands = self
            .check
            .as_mut()
            .map(BenchCheck::abort)
            .unwrap_or_default();
        for line in commands {
            self.send_line(line.to_owned(), Level::Warn);
        }
        self.drop_bench_authority();
        self.note(Level::Warn, "bench check stopped by the operator");
    }

    fn drive_bench_check(&mut self) {
        // Stale sections cannot prove the firmware is still `IDLE`, and the
        // check aborts rather than storing a setpoint on a guess.
        let core = self
            .state
            .core
            .filter(|_| self.core_at.is_some_and(|at| at.elapsed() <= STALE_AFTER));
        let mb = self
            .state
            .mb
            .filter(|_| self.mb_at.is_some_and(|at| at.elapsed() <= STALE_AFTER));
        let actions = self
            .check
            .as_mut()
            .map(|check| check.poll(Instant::now(), core, mb))
            .unwrap_or_default();
        let mut finished = false;
        for action in actions {
            match action {
                Action::Send(line) => self.send_line(line.to_owned(), Level::Debug),
                Action::Finished => finished = true,
            }
        }
        if finished {
            self.report_bench_check();
        }
    }

    /// Notes the verdict and drops every bit of host authority while keeping
    /// the report on screen until the next run or a disconnect.
    fn report_bench_check(&mut self) {
        if let Some(check) = self.check.as_ref() {
            let (passed, failed) = check.tally();
            let total = check.results().len();
            let level = if failed == 0 {
                Level::Info
            } else {
                Level::Warn
            };
            self.note(
                level,
                format!("bench check finished: {passed}/{total} passed, {failed} failed"),
            );
        }
        self.drop_bench_authority();
    }

    /// Clears consent and any host-side motion request, but keeps the report.
    fn drop_bench_authority(&mut self) {
        self.operator = false;
        self.throttle = 0.0;
        self.steer = 0.0;
        self.joystick_active = false;
    }

    fn recall_command(&mut self, direction: i32) {
        if self.command_history.is_empty() {
            return;
        }
        let last = self.command_history.len() - 1;
        let index = match (self.command_recall, direction.signum()) {
            (None, -1) => last,
            (None, _) => return,
            (Some(current), -1) => current.saturating_sub(1),
            (Some(current), _) => (current + 1).min(last),
        };
        self.command_recall = Some(index);
        self.command = self.command_history[index].clone();
    }

    fn remember_command(&mut self, line: &str) {
        if self.command_history.last().is_none_or(|last| last != line) {
            if self.command_history.len() == COMMAND_HISTORY_CAPACITY {
                self.command_history.remove(0);
            }
            self.command_history.push(line.to_owned());
        }
        self.command_recall = None;
    }

    fn update_trends(&mut self) {
        if self.last_trend.elapsed() < TREND_PERIOD {
            return;
        }
        self.last_trend = Instant::now();
        let attitude = self.attitude();
        let mb = self.state.mb;
        self.history.push(TrendSample {
            pitch_deg: attitude.map(|value| value.pitch_deg),
            roll_deg: attitude.map(|value| value.roll_deg),
            battery_v: mb.map(|value| value.battery_v),
            current_a: mb
                .map(|value| f32::from(value.current_r_centi_a + value.current_l_centi_a) / 100.0),
            wheel_rpm: mb.map(|value| {
                f32::from(value.speed_r_rpm.unsigned_abs() + value.speed_l_rpm.unsigned_abs()) * 0.5
            }),
            board_temp_c: mb.map(|value| value.board_temp_c),
        });
    }

    fn submit_command(&mut self) {
        let text = self.command.trim().to_owned();
        if text.is_empty() {
            return;
        }
        self.command.clear();
        self.remember_command(&text);
        match console::parse_line(&text) {
            Ok(LineCommand::Arm) => self.arm(),
            Ok(LineCommand::Disarm) => self.disarm(),
            Ok(LineCommand::Operator(enabled)) => self.set_operator(enabled),
            Ok(LineCommand::Set { throttle, steer }) => {
                self.throttle = throttle;
                self.steer = steer;
                self.send_setpoint();
            }
            Ok(command) => self.send_line(command.wire(), Level::Info),
            Err(error) => self.note(Level::Error, format!("{text}: {error}")),
        }
    }

    // -------------------------------------------------------------- events --

    fn note(&mut self, level: Level, text: impl Into<String>) {
        let text = text.into();
        self.log_only(level, text.clone());
        if self.events.len() == EVENT_CAPACITY {
            self.events.remove(0);
        }
        self.events.push(Event {
            at: Instant::now(),
            level,
            text,
        });
    }

    /// Writes an action row without adding it to the on-screen event list.
    fn log_only(&mut self, level: Level, text: String) {
        if let Some(log) = self.event_log.as_mut() {
            log.record(level.tag(), &text);
        }
        if let Some(recorder) = self.recorder.as_mut() {
            recorder.record_action(level.tag(), &text);
        }
    }

    // --------------------------------------------------------------- demo ---

    fn update_demo(&mut self) {
        if !self.demo {
            return;
        }
        let t = self.demo_started.elapsed().as_secs_f32();
        let pitch = 0.045 * (t * 0.9).sin();
        let roll = 0.070 * (t * 0.57 + 0.6).sin();
        let heading = (t * 0.2).rem_euclid(std::f32::consts::TAU);
        let speed = 90.0 * (t * 0.5).sin();

        self.state
            .apply_section(crate::model::SectionData::Core(CoreTelemetry {
                state_tag: 3,
                fault_count: 0,
                imu_age_ms: 4,
                link_age_ms: 6,
                bridge_bytes: (t * 180.0) as u32,
                arm_attempts: 0,
                operator: self.operator,
                has_setpoint: self.operator,
                throttle: self.throttle,
                steer: self.steer,
                setpoint_age_ms: 40,
            }));
        self.state
            .apply_section(crate::model::SectionData::Imu(ImuTelemetry {
                roll_rad: roll,
                pitch_rad: pitch,
                heading_rad: heading,
                gyro_x_rad_s: 0.02 * (t * 0.9).cos(),
                gyro_y_rad_s: 0.04 * (t * 0.57).cos(),
                gyro_z_rad_s: 0.01 * (t * 0.3).cos(),
                temp_c: 31.5 + 0.4 * (t * 0.1).sin(),
            }));
        self.state
            .apply_section(crate::model::SectionData::Mb(MbTelemetry {
                cmd1: (speed * 4.0) as i16,
                cmd2: (-speed * 4.0) as i16,
                speed_r_rpm: speed as i16,
                speed_l_rpm: (-speed) as i16,
                pos_r: (speed * 20.0) as i32,
                pos_l: (-speed * 20.0) as i32,
                current_r_centi_a: (speed * 0.6) as i16,
                current_l_centi_a: (-speed * 0.6) as i16,
                battery_v: 39.2 - 0.3 * (t * 0.02).sin(),
                board_temp_c: 32.8,
                status_code: 0,
                charging: false,
            }));
        self.status = Some(Status {
            state_name: "BALANCE".to_owned(),
            faults: Some(0),
            imu_age_ms: Some(4),
            link_age_ms: Some(6),
            bridge_bytes: Some((t * 180.0) as u32),
        });
        let now = Instant::now();
        self.core_at = Some(now);
        self.imu_at = Some(now);
        self.mb_at = Some(now);
        self.last_telemetry = Some(now);
        self.last_rx = Some(now);
    }

    // ------------------------------------------------------------ readouts --

    /// True when the structured CORE section is at least as fresh as the
    /// legacy compact line, so a mode switch never shows an older source.
    fn core_is_current(&self) -> bool {
        self.state.core.is_some() && self.core_at >= self.legacy_at
    }

    fn imu_is_current(&self) -> bool {
        self.state.imu.is_some() && self.imu_at >= self.legacy_at
    }

    fn attitude(&self) -> Option<Attitude> {
        if let Some(imu) = self.state.imu.filter(|_| self.imu_is_current()) {
            return Some(Attitude {
                pitch_deg: imu.pitch_rad.to_degrees(),
                roll_deg: imu.roll_rad.to_degrees(),
                heading_deg: Some(imu.heading_rad.to_degrees().rem_euclid(360.0)),
                gyro_dps: Some((
                    imu.gyro_x_rad_s.to_degrees(),
                    imu.gyro_y_rad_s.to_degrees(),
                    imu.gyro_z_rad_s.to_degrees(),
                )),
            });
        }
        self.state.legacy.map(|sample| Attitude {
            pitch_deg: sample.pitch_rad.to_degrees(),
            roll_deg: sample.roll_rad.to_degrees(),
            heading_deg: None,
            gyro_dps: None,
        })
    }

    fn stale(&self) -> bool {
        self.last_telemetry
            .is_none_or(|last| last.elapsed() > STALE_AFTER)
    }

    fn state_name(&self) -> String {
        if self.core_is_current() {
            if let Some(core) = self.state.core {
                return state_label(core.state_tag).to_owned();
            }
        }
        if let Some(sample) = self.state.legacy {
            return state_label(sample.state_tag).to_owned();
        }
        if let Some(core) = self.state.core {
            return state_label(core.state_tag).to_owned();
        }
        self.status
            .as_ref()
            .map(|status| status.state_name.clone())
            .unwrap_or_else(|| "--".to_owned())
    }

    fn state_color(&self) -> Color32 {
        if self.core_is_current() {
            if let Some(core) = self.state.core {
                return state_colour(core.state_tag);
            }
        }
        if let Some(sample) = self.state.legacy {
            return state_colour(sample.state_tag);
        }
        if let Some(core) = self.state.core {
            return state_colour(core.state_tag);
        }
        if let Some(status) = self.status.as_ref() {
            return match status.state_name.as_str() {
                "BALANCE" => theme::GREEN,
                "FAULT" | "ESTOP" => theme::RED,
                "DAMPING" | "SELFTEST" => theme::AMBER,
                _ => theme::MUTED,
            };
        }
        theme::MUTED
    }

    fn fault_count(&self) -> Option<u32> {
        if let Some(core) = self.state.core {
            return Some(core.fault_count);
        }
        if let Some(sample) = self.state.legacy {
            return Some(sample.fault_count);
        }
        self.status.as_ref().and_then(|status| status.faults)
    }

    fn consent(&self) -> bool {
        self.state.core.map_or(self.operator, |core| core.operator)
    }

    // ------------------------------------------------------------- records --

    fn toggle_recording(&mut self) {
        if self.recorder.is_some() {
            if let Some(mut recorder) = self.recorder.take() {
                recorder.flush();
                self.note(Level::Info, "recording stopped");
            }
            return;
        }
        match record::start(&record::csv_dir()) {
            Ok(recorder) => {
                self.note(
                    Level::Info,
                    format!("recording to {}", recorder.telemetry_path().display()),
                );
                self.recorder = Some(recorder);
                self.last_record = Instant::now();
            }
            Err(error) => self.note(Level::Error, format!("cannot record: {error}")),
        }
    }

    fn update_recording(&mut self) {
        if self.recorder.is_none() || self.last_record.elapsed() < RECORD_PERIOD {
            return;
        }
        self.last_record = Instant::now();
        let result = match self.recorder.as_mut() {
            Some(recorder) => recorder.record_state(&self.state),
            None => return,
        };
        if let Err(error) = result {
            if let Some(mut recorder) = self.recorder.take() {
                recorder.flush();
            }
            self.note(Level::Error, format!("recording failed: {error}"));
        }
    }

    // ------------------------------------------------------------------ ui --

    fn top_bar(&mut self, root: &mut egui::Ui) {
        egui::Panel::top("top_bar")
            .frame(
                egui::Frame::new()
                    .fill(theme::PANEL)
                    .inner_margin(Margin::symmetric(14, 10)),
            )
            .show(root, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("XBOT")
                            .size(22.0)
                            .strong()
                            .color(theme::ACCENT),
                    );
                    ui.label(RichText::new("PICO CONSOLE").size(13.0).color(theme::MUTED));
                    ui.add_space(8.0);
                    ui.separator();

                    let mut selected = self.port.clone();
                    egui::ComboBox::from_id_salt("serial_port")
                        .width(250.0)
                        .selected_text(if selected.is_empty() {
                            "select serial port".to_owned()
                        } else {
                            selected.clone()
                        })
                        .show_ui(ui, |ui| {
                            for name in &self.ports {
                                ui.selectable_value(&mut selected, name.clone(), name.as_str());
                            }
                            if self.ports.is_empty() {
                                ui.label("no serial ports found");
                            }
                        });
                    if selected != self.port {
                        self.port = selected;
                    }

                    if ui.button("Refresh").clicked() {
                        self.refresh_ports();
                    }

                    if self.link.is_some() {
                        if ui.button("Disconnect").clicked() {
                            self.disconnect(true);
                        }
                    } else {
                        let can_connect = !self.demo && !self.port.trim().is_empty();
                        if ui
                            .add_enabled(can_connect, egui::Button::new("Connect"))
                            .clicked()
                        {
                            self.connect();
                        }
                    }

                    let mut demo = self.demo;
                    if ui.checkbox(&mut demo, "Demo").changed() {
                        self.set_demo(demo);
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let (color, text) = if self.demo {
                            (theme::ACCENT, "DEMO DATA")
                        } else if self.connected {
                            (theme::GREEN, "LINKED")
                        } else if self.link.is_some() {
                            (theme::AMBER, "CONNECTING")
                        } else {
                            (theme::MUTED, "OFFLINE")
                        };
                        ui.label(RichText::new(format!("● {text}")).color(color).strong());
                        ui.add_space(12.0);
                        let badge = egui::Frame::new()
                            .fill(self.state_color().gamma_multiply(0.22))
                            .stroke(Stroke::new(1.0, self.state_color()))
                            .corner_radius(egui::CornerRadius::same(6))
                            .inner_margin(Margin::symmetric(10, 4));
                        badge.show(ui, |ui| {
                            ui.label(
                                RichText::new(self.state_name())
                                    .monospace()
                                    .strong()
                                    .color(self.state_color()),
                            );
                        });
                    });
                });
            });
    }

    fn controls_panel(&mut self, root: &mut egui::Ui) {
        egui::Panel::left("controls")
            .resizable(false)
            .exact_size(340.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::PANEL)
                    .inner_margin(Margin::same(10)),
            )
            .show(root, |ui| {
                self.safety_card(ui);
                ui.add_space(8.0);
                ScrollArea::vertical()
                    .id_salt("control_rail")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.link_card(ui);
                        ui.add_space(8.0);
                        self.operator_card(ui);
                        ui.add_space(8.0);
                        self.motor_card(ui);
                        ui.add_space(8.0);
                        self.stream_card(ui);
                        ui.add_space(8.0);
                        self.record_card(ui);
                        ui.add_space(8.0);
                        self.command_card(ui);
                    });
            });
    }

    /// Always-visible safety rail: state, arm control and the stop control.
    ///
    /// Console arm is an additional authority: it needs consent and a healthy
    /// bench, and it is a deadman because the firmware wants the heartbeat.
    fn safety_card(&mut self, ui: &mut egui::Ui) {
        let armed = !self.demo && matches!(self.state_name().as_str(), "BALANCE" | "DAMPING");
        let (arm_text, arm_color) = if armed {
            ("ARMED", theme::GREEN)
        } else {
            ("DISARMED", theme::MUTED)
        };
        egui::Frame::new()
            .fill(theme::CARD)
            .stroke(Stroke::new(
                1.0,
                if armed { theme::GREEN } else { theme::BORDER },
            ))
            .corner_radius(egui::CornerRadius::same(10))
            .inner_margin(Margin::same(10))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("SAFETY")
                            .size(10.0)
                            .strong()
                            .color(theme::ACCENT),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(RichText::new(arm_text).strong().color(arm_color));
                    });
                });
                ui.add_space(2.0);
                let state = self.state_name();
                ui.label(
                    RichText::new(format!(
                        "state {state} · faults {}",
                        self.fault_count()
                            .map_or_else(|| "--".to_owned(), |count| count.to_string())
                    ))
                    .monospace()
                    .size(10.0)
                    .color(self.state_color()),
                );
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    let stop = egui::Button::new(
                        RichText::new("■ STOP")
                            .size(16.0)
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(theme::RED.gamma_multiply(0.75))
                    .min_size(Vec2::new(132.0, 38.0));
                    let response = ui.add(stop).on_hover_text("Esc also stops");
                    if response.clicked() {
                        self.emergency_stop();
                    }
                    let arm_enabled = self.connected && !self.demo && self.operator;
                    let arm_label = if self.console_arm { "DISARM" } else { "ARM" };
                    let arm =
                        egui::Button::new(RichText::new(arm_label).size(14.0).strong().color(
                            if arm_enabled {
                                theme::TEXT
                            } else {
                                theme::MUTED
                            },
                        ))
                        .min_size(Vec2::new(86.0, 38.0));
                    let response = ui.add_enabled(arm_enabled, arm).on_hover_text(
                        "Console arm needs OPERATOR ON and measured gains; it holds only \
                         while this window keeps sending ARM at 10 Hz.",
                    );
                    if response.clicked() {
                        if self.console_arm {
                            self.disarm();
                        } else {
                            self.arm();
                        }
                    }
                });
                ui.label(
                    RichText::new(
                        "ARM holds on a 10 Hz console heartbeat; STOP disarms and zeroes the \
                         setpoint.",
                    )
                    .size(9.5)
                    .color(theme::MUTED),
                );
            });
    }

    fn link_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "LINK", |ui| {
            field(
                ui,
                "port",
                if self.port.is_empty() {
                    "--"
                } else {
                    self.port.as_str()
                },
            );
            let dropped = self.link.as_ref().map_or(0, LinkHandle::dropped_events);
            field(ui, "dropped UI events", &dropped.to_string());
            let age = self.last_rx.map_or_else(
                || "--".to_owned(),
                |last| format!("{:.0} ms", last.elapsed().as_secs_f32() * 1000.0),
            );
            field(ui, "last line", &age);
            if let Some(core) = self.state.core {
                field(ui, "imu age", &format!("{} ms", core.imu_age_ms));
                field(ui, "mb link age", &format!("{} ms", core.link_age_ms));
                field(ui, "bridge bytes", &core.bridge_bytes.to_string());
            } else {
                field(ui, "imu age", "--");
                field(ui, "mb link age", "--");
                field(ui, "bridge bytes", "--");
            }
            if let Some(status) = self.status.as_ref() {
                field(ui, "status state", &status.state_name);
            }
            if self.link.is_some() {
                ui.horizontal(|ui| {
                    if ui.button("Poll status").clicked() {
                        self.send_line("STATUS".to_owned(), Level::Info);
                    }
                    if ui.button("Ping").clicked() {
                        self.send_line("PING".to_owned(), Level::Info);
                    }
                });
            }
        });
    }

    fn operator_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "DEBUG SETPOINT", |ui| {
            ui.label(
                RichText::new("Console arm and radio arm are both gated by measured gains.")
                    .size(11.0)
                    .color(theme::AMBER),
            );
            ui.label(
                RichText::new(
                    "SET is stored only with operator consent and expires after the command timeout.",
                )
                    .size(11.0)
                    .color(theme::MUTED),
            );
            ui.add_space(4.0);
            let mut operator = self.operator;
            if ui
                .checkbox(&mut operator, "Operator consent (OPERATOR ON)")
                .changed()
            {
                self.set_operator(operator);
            }
            let firmware = self.consent();
            field(ui, "firmware consent", if firmware { "ON" } else { "off" });
            if firmware != self.operator {
                ui.label(
                    RichText::new("host and firmware consent disagree; press the checkbox again")
                        .size(10.0)
                        .color(theme::AMBER),
                );
            }
            ui.add_space(6.0);
            let enabled = self.connected && self.operator;
            let mut changed = false;
            let mut released = false;
            let mut dragging = false;
            let mut axes = Axes {
                throttle: self.throttle,
                steer: self.steer,
            };
            ui.add_enabled_ui(enabled, |ui| {
                let output = joystick::joystick(ui, JOYSTICK_SIZE, axes);
                if output.active {
                    axes = output.axes;
                    dragging = true;
                }
                released |= output.response.drag_stopped() || output.response.clicked();
                ui.horizontal(|ui| {
                    ui.label(RichText::new("THROTTLE").size(9.0).color(theme::MUTED));
                    ui.label(
                        RichText::new(format!("{:+.2}", axes.throttle))
                            .monospace()
                            .size(11.0)
                            .color(joystick::magnitude_color(axes)),
                    );
                    ui.add_space(8.0);
                    ui.label(RichText::new("STEER").size(9.0).color(theme::MUTED));
                    ui.label(
                        RichText::new(format!("{:+.2}", axes.steer))
                            .monospace()
                            .size(11.0)
                            .color(theme::TEXT),
                    );
                });
                ui.label(
                    RichText::new("drag the stick; release to return to centre")
                        .size(9.0)
                        .color(theme::MUTED),
                );
                ui.add_space(4.0);
                let throttle = ui.add(
                    egui::Slider::new(&mut self.throttle, -1.0..=1.0)
                        .text("trim throttle")
                        .step_by(0.01),
                );
                changed |= throttle.changed();
                released |= throttle.drag_stopped();
                let steer = ui.add(
                    egui::Slider::new(&mut self.steer, -1.0..=1.0)
                        .text("trim steer")
                        .step_by(0.01),
                );
                changed |= steer.changed();
                released |= steer.drag_stopped();
            });
            if dragging {
                self.throttle = axes.throttle;
                self.steer = axes.steer;
                self.joystick_active = true;
                self.send_setpoint();
            } else if released {
                // Spring return is intentional: the firmware expires the
                // setpoint anyway, and a released stick must never keep moving.
                self.joystick_active = false;
                self.throttle = 0.0;
                self.steer = 0.0;
                self.last_setpoint_tx = Instant::now() - SETPOINT_PERIOD;
                self.send_setpoint();
            } else if changed {
                self.send_setpoint();
            }
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(enabled, egui::Button::new("Send setpoint"))
                    .clicked()
                {
                    self.last_setpoint_tx = Instant::now() - SETPOINT_PERIOD;
                    self.send_setpoint();
                }
                if ui
                    .add_enabled(self.connected, egui::Button::new("Zero"))
                    .clicked()
                {
                    self.zero_setpoint();
                }
            });
            if let Some(core) = self.state.core {
                field(
                    ui,
                    "firmware setpoint",
                    &format!("{:+.2} / {:+.2}", core.throttle, core.steer),
                );
                field(
                    ui,
                    "stored",
                    &format!(
                        "{} ({} ms)",
                        if setpoint_is_fresh(core) { "yes" } else { "no" },
                        core.setpoint_age_ms
                    ),
                );
                field(ui, "arm attempts", &core.arm_attempts.to_string());
            }
        });
    }

    /// Hold-to-run open-loop motor test. This is the only control that
    /// energises the motors while the robot is disarmed; the firmware scales
    /// the demand by the bench limit in `robot.toml` and refuses it outside
    /// `IDLE`.
    fn motor_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "MOTOR BENCH · WHEELS UP", |ui| {
            ui.label(
                RichText::new("Open-loop test, not arming: no balance, no radio authority.")
                    .size(10.0)
                    .color(theme::AMBER),
            );
            ui.label(
                RichText::new(
                    "The demand is scaled by the bench limit and must be refreshed; releasing \
                     the button or losing the link stops the motors.",
                )
                .size(10.0)
                .color(theme::MUTED),
            );
            let idle = self.state_name() == "IDLE";
            let enabled = self.connected && self.operator && !self.demo && idle;
            if !enabled {
                let reason = if !self.connected {
                    "link offline"
                } else if !self.operator {
                    "operator consent is off"
                } else if !idle {
                    "firmware is not IDLE"
                } else {
                    "demo mode"
                };
                ui.label(RichText::new(reason).size(10.0).color(theme::MUTED));
            }
            ui.add_space(4.0);
            ui.add_enabled_ui(enabled, |ui| {
                ui.add(
                    egui::Slider::new(&mut self.motor_throttle, -1.0..=1.0)
                        .text("common torque")
                        .step_by(0.01),
                );
                ui.add(
                    egui::Slider::new(&mut self.motor_steer, -1.0..=1.0)
                        .text("differential")
                        .step_by(0.01),
                );
                let button = egui::Button::new(RichText::new("Hold to run").strong());
                let response = ui.add_sized([ui.available_width(), 28.0], button);
                if response.is_pointer_button_down_on() {
                    self.motor_hold = true;
                    if !self.motor_streaming {
                        self.note(
                            Level::Warn,
                            "bench motor test engaged: hold to keep it running",
                        );
                    }
                } else if self.motor_hold {
                    self.stop_motor_test();
                }
            });
            if self.state.mb.is_some() {
                if let Some(mb) = self.state.mb {
                    field(
                        ui,
                        "mainboard command",
                        &format!("{:+} / {:+}", mb.cmd1, mb.cmd2),
                    );
                    field(
                        ui,
                        "wheel speed",
                        &format!("{:+} / {:+} rpm", mb.speed_r_rpm, mb.speed_l_rpm),
                    );
                }
            }
        });
    }

    fn stream_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "STREAMS", |ui| {
            ui.horizontal_wrapped(|ui| {
                for mode in [
                    TelemetryMode::All,
                    TelemetryMode::Core,
                    TelemetryMode::Imu,
                    TelemetryMode::Mb,
                    TelemetryMode::On,
                    TelemetryMode::Off,
                ] {
                    if ui.button(mode.wire()).clicked() {
                        self.send_line(mode.wire().to_owned(), Level::Info);
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                for mode in [LogMode::On, LogMode::Off, LogMode::Dump] {
                    if ui.button(mode.wire()).clicked() {
                        self.send_line(mode.wire().to_owned(), Level::Info);
                    }
                }
            });
            let stale = self.stale();
            field(
                ui,
                "telemetry",
                if self.state.has_telemetry() {
                    if stale {
                        "stale"
                    } else {
                        "live"
                    }
                } else {
                    "none"
                },
            );
        });
    }

    fn record_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "RECORDING", |ui| {
            let label = if self.recorder.is_some() {
                "STOP RECORDING"
            } else {
                "START RECORDING"
            };
            let button =
                egui::Button::new(RichText::new(label).strong()).fill(if self.recorder.is_some() {
                    theme::RED.gamma_multiply(0.35)
                } else {
                    theme::CARD_HIGH
                });
            if ui.add(button).clicked() {
                self.toggle_recording();
            }
            if let Some(recorder) = self.recorder.as_ref() {
                ui.label(
                    RichText::new("RECORDING ACTIVE")
                        .color(theme::RED)
                        .strong()
                        .size(11.0),
                );
                ui.label(
                    RichText::new(recorder.telemetry_path().display().to_string())
                        .monospace()
                        .size(10.0)
                        .color(theme::MUTED),
                );
                field(ui, "telemetry rows", &recorder.telemetry_rows().to_string());
                field(ui, "action rows", &recorder.action_rows().to_string());
            } else {
                ui.label(
                    RichText::new("one telemetry row per 100 ms, one action row per event")
                        .size(10.0)
                        .color(theme::MUTED),
                );
            }
            if let Some(log) = self.event_log.as_ref() {
                ui.label(
                    RichText::new(log.path().display().to_string())
                        .monospace()
                        .size(10.0)
                        .color(theme::MUTED),
                );
            }
        });
    }

    fn command_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "RAW COMMAND", |ui| {
            ui.horizontal(|ui| {
                // Keep room for the Send button; an unbounded TextEdit would
                // stretch the whole side panel over the instrument view.
                let input_width = (ui.available_width() - 70.0).max(120.0);
                let response = ui.add(
                    egui::TextEdit::singleline(&mut self.command)
                        .hint_text("PING / STATUS / TELEM ALL / LOG DUMP")
                        .desired_width(input_width),
                );
                let enter = response.has_focus() && ui.input(|state| state.key_pressed(Key::Enter));
                let up = response.has_focus()
                    && ui.input_mut(|state| state.consume_key(egui::Modifiers::NONE, Key::ArrowUp));
                let down = response.has_focus()
                    && ui.input_mut(|state| {
                        state.consume_key(egui::Modifiers::NONE, Key::ArrowDown)
                    });
                if up {
                    self.recall_command(-1);
                }
                if down {
                    self.recall_command(1);
                }
                if ui.button("Send").clicked() || enter {
                    self.submit_command();
                }
            });
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        !self.command_history.is_empty(),
                        egui::Button::new("▲").small(),
                    )
                    .on_hover_text("previous command")
                    .clicked()
                {
                    self.recall_command(-1);
                }
                if ui
                    .add_enabled(
                        !self.command_history.is_empty(),
                        egui::Button::new("▼").small(),
                    )
                    .on_hover_text("next command")
                    .clicked()
                {
                    self.recall_command(1);
                }
                ui.label(
                    RichText::new("up/down recalls history")
                        .size(9.5)
                        .color(theme::MUTED),
                );
            });
            ui.label(
                RichText::new(
                    "ARM is granted by the firmware only with fresh sensors, consent and a \
                     live heartbeat.",
                )
                .size(10.0)
                .color(theme::MUTED),
            );
        });
    }

    fn central_panel(&mut self, root: &mut egui::Ui) {
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(Margin::same(12)),
            )
            .show(root, |ui| {
                ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let attitude = self.attitude();
                        let stale = self.stale();
                        let width = ui.available_width();
                        let instrument_size = (width * 0.20).clamp(180.0, 230.0);

                        ui.horizontal(|ui| {
                            ui.allocate_ui_with_layout(
                                Vec2::new(instrument_size, instrument_size),
                                Layout::top_down(Align::Min),
                                |ui| {
                                    attitude::horizon(
                                        ui,
                                        attitude.as_ref(),
                                        instrument_size,
                                        stale,
                                        true,
                                    );
                                },
                            );
                            ui.add_space(10.0);
                            ui.allocate_ui_with_layout(
                                Vec2::new(instrument_size, instrument_size),
                                Layout::top_down(Align::Center),
                                |ui| {
                                    attitude::compass(
                                        ui,
                                        attitude.as_ref().and_then(|value| value.heading_deg),
                                        instrument_size * 0.88,
                                    );
                                },
                            );
                            ui.add_space(14.0);
                            ui.allocate_ui_with_layout(
                                Vec2::new(
                                    (width - 2.0 * instrument_size - 34.0).max(200.0),
                                    instrument_size,
                                ),
                                Layout::top_down(Align::Min),
                                |ui| {
                                    self.attitude_readout(ui, attitude.as_ref());
                                },
                            );
                        });

                        ui.add_space(10.0);
                        self.instrument_row(ui, attitude.as_ref());
                        ui.add_space(10.0);
                        self.status_chips(ui);
                        ui.add_space(10.0);
                        self.trend_card(ui);
                        ui.add_space(10.0);
                        self.detail_grid(ui);
                        ui.add_space(10.0);
                        self.bench_check_card(ui);
                        ui.add_space(10.0);
                        ui.columns(2, |columns| {
                            self.firmware_log(&mut columns[0]);
                            self.event_log(&mut columns[1]);
                        });
                    });
            });
    }

    fn attitude_readout(&self, ui: &mut egui::Ui, attitude: Option<&Attitude>) {
        ui.add_space(8.0);
        let Some(attitude) = attitude else {
            ui.label(
                RichText::new("waiting for telemetry")
                    .monospace()
                    .color(theme::MUTED),
            );
            ui.label(
                RichText::new("Connect to the Pico and enable TELEM ALL.")
                    .size(11.0)
                    .color(theme::MUTED),
            );
            return;
        };
        ui.label(
            RichText::new(format!(
                "PITCH {:+.1}° · ROLL {:+.1}°",
                attitude.pitch_deg, attitude.roll_deg
            ))
            .monospace()
            .size(13.0)
            .color(theme::TEXT),
        );
        ui.add_space(6.0);
        ui.label(
            RichText::new(format!(
                "HDG {} · TILT {:.1}°",
                attitude
                    .heading_deg
                    .map_or_else(|| "--".to_owned(), |heading| format!("{heading:03.0}°")),
                attitude.max_tilt_deg()
            ))
            .monospace()
            .size(13.0)
            .color(theme::TEXT),
        );
        ui.add_space(6.0);
        let gyro = attitude.gyro_dps.map_or_else(
            || "GYRO --".to_owned(),
            |(x, y, z)| format!("GYRO X {x:+.1} Y {y:+.1} Z {z:+.1} °/s"),
        );
        ui.label(
            RichText::new(gyro)
                .monospace()
                .size(11.0)
                .color(theme::MUTED),
        );
        ui.add_space(10.0);
        ui.label(
            RichText::new(format!(
                "STATE {} · FAULTS {}",
                self.state_name(),
                self.fault_count()
                    .map_or_else(|| "--".to_owned(), |count| count.to_string())
            ))
            .monospace()
            .size(12.0)
            .color(self.state_color()),
        );
        ui.add_space(4.0);
        ui.label(
            RichText::new(if self.stale() {
                "telemetry stale"
            } else {
                "telemetry live"
            })
            .size(11.0)
            .color(if self.stale() {
                theme::AMBER
            } else {
                theme::GREEN
            }),
        );
    }

    fn instrument_row(&self, ui: &mut egui::Ui, attitude: Option<&Attitude>) {
        let gap = 10.0;
        let card_width = ((ui.available_width() - 3.0 * gap) / 4.0).max(165.0);
        let card_height = 118.0;

        let max_tilt = attitude.map_or(0.0, Attitude::max_tilt_deg);
        let tilt_color = if attitude.is_none() {
            theme::MUTED
        } else if max_tilt > 25.0 {
            theme::RED
        } else if max_tilt > 15.0 {
            theme::AMBER
        } else {
            theme::ACCENT
        };

        let battery_v = self.state.mb.map(|mb| mb.battery_v).unwrap_or(0.0);
        let battery_color = if self.state.mb.is_none() {
            theme::MUTED
        } else if battery_v < 30.0 {
            theme::RED
        } else if battery_v < 36.0 {
            theme::AMBER
        } else {
            theme::GREEN
        };
        let battery_subtitle = self.state.mb.map_or_else(
            || "pack 30-42 V".to_owned(),
            |mb| {
                let current = f32::from(mb.current_r_centi_a + mb.current_l_centi_a) / 100.0;
                format!("{current:+.2} A · {:.1} °C", mb.board_temp_c)
            },
        );

        let (right, left) = self
            .state
            .mb
            .map(|mb| (mb.speed_r_rpm, mb.speed_l_rpm))
            .unwrap_or((0, 0));
        let wheel_rpm = (right.unsigned_abs() + left.unsigned_abs()) as f32 * 0.5;

        let imu_age = self.state.core.map(|core| core.imu_age_ms);
        let link_age = self.state.core.map(|core| core.link_age_ms);
        let worst_age = imu_age.max(link_age).unwrap_or(u32::MAX);
        let link_color = if self.state.core.is_none() {
            theme::MUTED
        } else if worst_age <= 100 {
            theme::GREEN
        } else if worst_age <= STALE_AFTER.as_millis() as u32 {
            theme::AMBER
        } else {
            theme::RED
        };
        let wheel_color = if self.state.mb.is_some() {
            theme::ACCENT
        } else {
            theme::MUTED
        };

        let tilt_text = attitude.map_or_else(|| "--".to_owned(), |_| format!("{max_tilt:.1}°"));
        let battery_text = if self.state.mb.is_some() {
            format!("{battery_v:.2} V")
        } else {
            "--".to_owned()
        };
        let wheel_text = if self.state.mb.is_some() {
            format!("{wheel_rpm:.0} rpm")
        } else {
            "--".to_owned()
        };
        let link_text = self
            .state
            .core
            .map_or_else(|| "--".to_owned(), |_| format!("{worst_age} ms"));

        ui.horizontal(|ui| {
            let cards: [(&str, &str, String, f32, Color32); 4] = [
                (
                    "ATTITUDE",
                    &tilt_text,
                    "max pitch / roll".to_owned(),
                    (max_tilt / 45.0).clamp(0.0, 1.0),
                    tilt_color,
                ),
                (
                    "BATTERY",
                    &battery_text,
                    battery_subtitle,
                    ((battery_v - 30.0) / 12.0).clamp(0.0, 1.0),
                    battery_color,
                ),
                (
                    "WHEELS",
                    &wheel_text,
                    format!("L {left} / R {right} rpm"),
                    (wheel_rpm / 400.0).clamp(0.0, 1.0),
                    wheel_color,
                ),
                (
                    "LINK",
                    &link_text,
                    format!(
                        "imu {} / mb {}",
                        imu_age.map_or_else(|| "--".to_owned(), |age| age.to_string()),
                        link_age.map_or_else(|| "--".to_owned(), |age| age.to_string())
                    ),
                    (1.0 - worst_age as f32 / STALE_AFTER.as_millis() as f32).clamp(0.0, 1.0),
                    link_color,
                ),
            ];
            for (title, value, subtitle, fraction, color) in cards {
                ui.allocate_ui_with_layout(
                    Vec2::new(card_width, card_height),
                    Layout::top_down(Align::Min),
                    |ui| {
                        attitude::gauge_card(ui, title, value, &subtitle, fraction, color);
                    },
                );
            }
        });
    }

    fn status_chips(&self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if !self.state.has_telemetry() && self.status.is_none() {
                ui.label(
                    RichText::new("waiting for telemetry")
                        .monospace()
                        .color(theme::MUTED),
                );
                return;
            }
            chip(ui, "STATE", self.state_name(), self.state_color());
            chip(
                ui,
                "FAULTS",
                self.fault_count()
                    .map_or_else(|| "--".to_owned(), |count| count.to_string()),
                if self.fault_count().unwrap_or(0) == 0 {
                    theme::GREEN
                } else {
                    theme::RED
                },
            );
            if let Some(core) = self.state.core {
                chip(
                    ui,
                    "IMU",
                    format!("{} ms", core.imu_age_ms),
                    age_color(core.imu_age_ms),
                );
                chip(
                    ui,
                    "MB LINK",
                    format!("{} ms", core.link_age_ms),
                    age_color(core.link_age_ms),
                );
                chip(
                    ui,
                    "BRIDGE",
                    format!("{} B", core.bridge_bytes),
                    theme::TEXT,
                );
                if let Some(mb) = self.state.mb {
                    let current = f32::from(mb.current_r_centi_a + mb.current_l_centi_a) / 100.0;
                    chip(
                        ui,
                        "CURRENT",
                        format!("{current:+.2} A"),
                        if current.abs() > 10.0 {
                            theme::AMBER
                        } else {
                            theme::TEXT
                        },
                    );
                    chip(
                        ui,
                        "BOARD",
                        format!("{:.1} °C", mb.board_temp_c),
                        if mb.board_temp_c >= 70.0 {
                            theme::RED
                        } else if mb.board_temp_c >= 55.0 {
                            theme::AMBER
                        } else {
                            theme::GREEN
                        },
                    );
                }
                chip(
                    ui,
                    "CONSENT",
                    (if core.operator { "ON" } else { "off" }).to_owned(),
                    if core.operator {
                        theme::AMBER
                    } else {
                        theme::MUTED
                    },
                );
                chip(
                    ui,
                    "SETPOINT",
                    if core.has_setpoint {
                        format!("{:+.2} / {:+.2}", core.throttle, core.steer)
                    } else {
                        "none".to_owned()
                    },
                    if setpoint_is_fresh(core) {
                        theme::ACCENT
                    } else {
                        theme::MUTED
                    },
                );
                chip(
                    ui,
                    "ARM TRY",
                    core.arm_attempts.to_string(),
                    if core.arm_attempts == 0 {
                        theme::MUTED
                    } else {
                        theme::AMBER
                    },
                );
            }
            if let Some(legacy) = self.state.legacy {
                chip(ui, "COMPACT", "TELEM ON".to_owned(), theme::MUTED);
                chip(
                    ui,
                    "SPEED",
                    format!("{:.0} rpm", legacy.speed_rpm),
                    theme::TEXT,
                );
                chip(
                    ui,
                    "PACK",
                    format!("{:.1} V", legacy.voltage_v),
                    theme::TEXT,
                );
            }
        });
    }

    fn trend_card(&self, ui: &mut egui::Ui) {
        card(ui, "TRENDS · LAST 60 s", |ui| {
            ui.columns(3, |columns| {
                trend::sparkline(
                    &mut columns[0],
                    "PITCH",
                    "°",
                    &self.history.pitch,
                    theme::ACCENT,
                    54.0,
                    Some((-45.0, 45.0)),
                );
                trend::sparkline(
                    &mut columns[1],
                    "ROLL",
                    "°",
                    &self.history.roll,
                    theme::AMBER,
                    54.0,
                    Some((-45.0, 45.0)),
                );
                trend::sparkline(
                    &mut columns[2],
                    "BATTERY",
                    " V",
                    &self.history.battery,
                    theme::GREEN,
                    54.0,
                    Some((30.0, 42.0)),
                );
            });
            ui.add_space(6.0);
            let temp_color = self.state.mb.map_or(theme::MUTED, |mb| {
                if mb.board_temp_c >= 70.0 {
                    theme::RED
                } else if mb.board_temp_c >= 55.0 {
                    theme::AMBER
                } else {
                    theme::GREEN
                }
            });
            ui.columns(3, |columns| {
                trend::sparkline(
                    &mut columns[0],
                    "CURRENT",
                    " A",
                    &self.history.current,
                    theme::ACCENT,
                    54.0,
                    Some((-10.0, 10.0)),
                );
                trend::sparkline(
                    &mut columns[1],
                    "WHEEL",
                    " rpm",
                    &self.history.wheel,
                    theme::TEXT,
                    54.0,
                    Some((0.0, 400.0)),
                );
                trend::sparkline(
                    &mut columns[2],
                    "BOARD TEMP",
                    " °C",
                    &self.history.board_temp,
                    temp_color,
                    54.0,
                    Some((20.0, 80.0)),
                );
            });
        });
    }

    fn detail_grid(&self, ui: &mut egui::Ui) {
        ui.columns(3, |columns| {
            card(&mut columns[0], "CORE", |ui| {
                if let Some(core) = self.state.core {
                    grid(ui, "core", |ui| {
                        row(ui, "state", state_label(core.state_tag));
                        row(ui, "faults", &core.fault_count.to_string());
                        row(ui, "imu age", &format!("{} ms", core.imu_age_ms));
                        row(ui, "link age", &format!("{} ms", core.link_age_ms));
                        row(ui, "bridge", &format!("{} B", core.bridge_bytes));
                        row(ui, "arm tries", &core.arm_attempts.to_string());
                        row(ui, "operator", if core.operator { "ON" } else { "off" });
                        row(
                            ui,
                            "setpoint",
                            if setpoint_is_fresh(core) {
                                "live"
                            } else if core.has_setpoint {
                                "stale"
                            } else {
                                "none"
                            },
                        );
                        row(ui, "throttle", &format!("{:+.3}", core.throttle));
                        row(ui, "steer", &format!("{:+.3}", core.steer));
                        row(ui, "setpoint age", &format!("{} ms", core.setpoint_age_ms));
                    });
                } else {
                    empty(ui);
                }
            });

            card(&mut columns[1], "IMU", |ui| {
                if let Some(imu) = self.state.imu {
                    grid(ui, "imu", |ui| {
                        row(ui, "roll", &format!("{:+.2}°", imu.roll_rad.to_degrees()));
                        row(ui, "pitch", &format!("{:+.2}°", imu.pitch_rad.to_degrees()));
                        row(
                            ui,
                            "heading",
                            &format!("{:03.1}°", imu.heading_rad.to_degrees().rem_euclid(360.0)),
                        );
                        row(
                            ui,
                            "gyro x",
                            &format!("{:+.2} °/s", imu.gyro_x_rad_s.to_degrees()),
                        );
                        row(
                            ui,
                            "gyro y",
                            &format!("{:+.2} °/s", imu.gyro_y_rad_s.to_degrees()),
                        );
                        row(
                            ui,
                            "gyro z",
                            &format!("{:+.2} °/s", imu.gyro_z_rad_s.to_degrees()),
                        );
                        row(ui, "temp", &format!("{:.1} °C", imu.temp_c));
                    });
                } else {
                    empty(ui);
                }
            });

            card(&mut columns[2], "MAINBOARD", |ui| {
                if let Some(mb) = self.state.mb {
                    grid(ui, "mb", |ui| {
                        row(ui, "cmd", &format!("{} / {}", mb.cmd1, mb.cmd2));
                        row(
                            ui,
                            "speed",
                            &format!("{} / {} rpm", mb.speed_r_rpm, mb.speed_l_rpm),
                        );
                        row(ui, "position", &format!("{} / {}", mb.pos_r, mb.pos_l));
                        row(
                            ui,
                            "current",
                            &format!("{} / {} cA", mb.current_r_centi_a, mb.current_l_centi_a),
                        );
                        row(ui, "battery", &format!("{:.2} V", mb.battery_v));
                        row(ui, "board", &format!("{:.1} °C", mb.board_temp_c));
                        row(ui, "status", &format!("0x{:02x}", mb.status_code));
                        row(ui, "charging", if mb.charging { "yes" } else { "no" });
                    });
                } else {
                    empty(ui);
                }
            });
        });
    }

    /// Drives the self-check from the UI and shows every step's verdict.
    fn bench_check_card(&mut self, ui: &mut egui::Ui) {
        card(ui, "BENCH CHECK · PROTOCOL & SAFETY", |ui| {
            ui.label(
                RichText::new(
                    "Runs PING, STATUS, TELEM ALL, health ages and the safety refusals against \
                     the live Pico. It never arms and never commands motion.",
                )
                .size(10.0)
                .color(theme::MUTED),
            );
            let running = self.check.as_ref().is_some_and(BenchCheck::is_running);
            ui.horizontal(|ui| {
                let run = egui::Button::new(RichText::new("Run checks").strong());
                if ui.add_enabled(self.connected && !running, run).clicked() {
                    self.start_bench_check();
                }
                if ui.add_enabled(running, egui::Button::new("Stop")).clicked() {
                    self.stop_bench_check();
                }
                if let Some(check) = self.check.as_ref() {
                    let (passed, failed) = check.tally();
                    ui.label(
                        RichText::new(format!("{passed} pass · {failed} fail"))
                            .monospace()
                            .size(11.0)
                            .color(if failed == 0 {
                                theme::GREEN
                            } else {
                                theme::RED
                            }),
                    );
                }
            });
            match self.check.as_ref() {
                Some(check) => {
                    ui.add_space(4.0);
                    egui::Grid::new("bench_check_results")
                        .num_columns(3)
                        .spacing([10.0, 3.0])
                        .show(ui, |ui| {
                            for result in check.results() {
                                ui.label(
                                    RichText::new(result.outcome.label())
                                        .monospace()
                                        .size(10.5)
                                        .strong()
                                        .color(outcome_color(result.outcome)),
                                );
                                ui.label(RichText::new(result.name).size(11.0).color(theme::TEXT));
                                ui.label(
                                    RichText::new(&result.detail)
                                        .monospace()
                                        .size(10.0)
                                        .color(theme::MUTED),
                                );
                                ui.end_row();
                            }
                        });
                }
                None => {
                    ui.label(
                        RichText::new("not run")
                            .monospace()
                            .size(10.5)
                            .color(theme::MUTED),
                    );
                }
            }
        });
    }

    fn firmware_log(&self, ui: &mut egui::Ui) {
        card(ui, "FIRMWARE LOG", |ui| {
            let logs = self.state.logs();
            ui.label(
                RichText::new(format!("{} retained", logs.len()))
                    .size(10.0)
                    .color(theme::MUTED),
            );
            ScrollArea::vertical()
                .id_salt("firmware_log_scroll")
                .max_height(220.0)
                .stick_to_bottom(true)
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    if logs.is_empty() {
                        ui.label(
                            RichText::new("no log entries")
                                .monospace()
                                .size(11.0)
                                .color(theme::MUTED),
                        );
                    }
                    for entry in logs {
                        log_row(ui, entry);
                    }
                });
        });
    }

    fn event_log(&mut self, ui: &mut egui::Ui) {
        card(ui, "EVENT LOG", |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("{} entries", self.events.len()))
                        .size(10.0)
                        .color(theme::MUTED),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button("Clear").clicked() {
                        self.events.clear();
                    }
                });
            });
            ScrollArea::vertical()
                .id_salt("event_log_scroll")
                .max_height(220.0)
                .stick_to_bottom(true)
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    if self.events.is_empty() {
                        ui.label(
                            RichText::new("no events yet")
                                .monospace()
                                .size(11.0)
                                .color(theme::MUTED),
                        );
                    }
                    for event in &self.events {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "{:>7.2}s",
                                    event.at.duration_since(self.started).as_secs_f32()
                                ))
                                .monospace()
                                .size(10.0)
                                .color(theme::MUTED),
                            );
                            ui.label(
                                RichText::new(event.level.tag())
                                    .monospace()
                                    .size(10.0)
                                    .color(event.level.color()),
                            );
                            ui.label(
                                RichText::new(&event.text)
                                    .monospace()
                                    .size(11.0)
                                    .color(event.level.color()),
                            );
                        });
                    }
                });
        });
    }
}

impl eframe::App for ConsoleApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if !self.styled {
            self.styled = true;
            let mut visuals = egui::Visuals::dark();
            visuals.panel_fill = theme::BG;
            visuals.window_fill = theme::PANEL;
            visuals.extreme_bg_color = theme::CARD;
            visuals.faint_bg_color = theme::CARD;
            visuals.override_text_color = Some(theme::TEXT);
            visuals.selection.bg_fill = theme::ACCENT.gamma_multiply(0.45);
            visuals.widgets.inactive.bg_fill = theme::CARD_HIGH;
            visuals.widgets.hovered.bg_fill = theme::BORDER;
            ui.ctx().set_visuals(visuals);
        }

        self.poll_link();
        self.update_demo();
        self.update_trends();
        self.update_recording();

        // A global stop shortcut is safe even when a text field has focus: it
        // only ever removes authority.
        if ui.input(|state| state.key_pressed(Key::Escape)) {
            self.emergency_stop();
        }

        self.top_bar(ui);
        self.controls_panel(ui);
        self.central_panel(ui);

        // The link is polled from this thread, so keep repainting while it is
        // open even when the operator is not touching the window.
        if self.link.is_some() || self.demo {
            ui.ctx().request_repaint_after(Duration::from_millis(33));
        }
    }
}

impl Drop for ConsoleApp {
    fn drop(&mut self) {
        self.disconnect(false);
        if let Some(mut recorder) = self.recorder.take() {
            recorder.flush();
        }
    }
}

// ------------------------------------------------------------------ widgets --

fn card(ui: &mut egui::Ui, title: &str, contents: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::new()
        .fill(theme::CARD)
        .stroke(Stroke::new(1.0, theme::BORDER))
        .corner_radius(egui::CornerRadius::same(10))
        .inner_margin(Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(
                RichText::new(title)
                    .size(10.0)
                    .strong()
                    .color(theme::ACCENT),
            );
            ui.add_space(4.0);
            contents(ui);
        });
}

fn field(ui: &mut egui::Ui, label: &str, value: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(10.0).color(theme::MUTED));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(
                RichText::new(value)
                    .monospace()
                    .size(11.0)
                    .color(theme::TEXT),
            );
        });
    });
}

fn chip(ui: &mut egui::Ui, label: &str, value: String, color: Color32) {
    egui::Frame::new()
        .fill(theme::CARD)
        .stroke(Stroke::new(1.0, theme::BORDER))
        .corner_radius(egui::CornerRadius::same(6))
        .inner_margin(Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new(label).size(9.0).color(theme::MUTED));
                ui.label(RichText::new(value).monospace().size(11.0).color(color));
            });
        });
}

fn grid(ui: &mut egui::Ui, id: &str, contents: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(2)
        .spacing([10.0, 3.0])
        .striped(true)
        .show(ui, contents);
}

fn row(ui: &mut egui::Ui, label: &str, value: &str) {
    ui.label(RichText::new(label).size(10.0).color(theme::MUTED));
    ui.label(
        RichText::new(value)
            .monospace()
            .size(11.0)
            .color(theme::TEXT),
    );
    ui.end_row();
}

fn empty(ui: &mut egui::Ui) {
    ui.label(
        RichText::new("not reported")
            .monospace()
            .size(11.0)
            .color(theme::MUTED),
    );
}

fn log_row(ui: &mut egui::Ui, entry: &LogEntry) {
    let color = match entry.level {
        'E' => theme::RED,
        'W' => theme::AMBER,
        'I' => theme::TEXT,
        _ => theme::MUTED,
    };
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("{:>4}", entry.seq))
                .monospace()
                .size(10.0)
                .color(theme::MUTED),
        );
        ui.label(
            RichText::new(entry.level.to_string())
                .monospace()
                .size(10.0)
                .color(color),
        );
        ui.label(
            RichText::new(&entry.message)
                .monospace()
                .size(11.0)
                .color(color),
        );
    });
}

/// First CDC-ACM port that looks like a Pico, or an empty selection so a
/// Bluetooth or debug console port is never opened by accident.
fn preferred_port(ports: &[String]) -> String {
    ports
        .iter()
        .find(|name| link::looks_like_pico(name))
        .cloned()
        .unwrap_or_default()
}

fn outcome_color(outcome: Outcome) -> Color32 {
    match outcome {
        Outcome::Pass => theme::GREEN,
        Outcome::Fail => theme::RED,
        Outcome::Running => theme::ACCENT,
        Outcome::Pending | Outcome::Skipped => theme::MUTED,
    }
}

fn age_color(age_ms: u32) -> Color32 {
    if age_ms <= 100 {
        theme::GREEN
    } else if age_ms <= STALE_AFTER.as_millis() as u32 {
        theme::AMBER
    } else {
        theme::RED
    }
}

/// A stored setpoint is only an active intent while it is younger than the
/// firmware's command timeout; older values stay in telemetry but are ignored
/// by arbitration. `STALE_AFTER` is the display margin that also covers a
/// dropped console link, which keeps the firmware value frozen.
fn setpoint_is_fresh(core: CoreTelemetry) -> bool {
    core.has_setpoint && core.setpoint_age_ms <= STALE_AFTER.as_millis() as u32
}

fn state_label(tag: u8) -> &'static str {
    match tag {
        0 => "BOOT",
        1 => "SELFTEST",
        2 => "IDLE",
        3 => "BALANCE",
        4 => "DAMPING",
        5 => "FAULT",
        6 => "SHUTDOWN",
        7 => "ESTOP",
        _ => "UNKNOWN",
    }
}

fn state_colour(tag: u8) -> Color32 {
    match tag {
        3 => theme::GREEN,
        5 | 7 => theme::RED,
        1 | 4 => theme::AMBER,
        0 | 6 => theme::MUTED,
        _ => theme::TEXT,
    }
}
