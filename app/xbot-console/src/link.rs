//! Serial transport for the Pico 2 W USB console.
//!
//! A dedicated thread owns the blocking serial port, so the UI never performs
//! I/O. Commands are latest-value lines; telemetry is loss-tolerant and the
//! event queue is bounded. Every disconnect, user close, or write failure
//! zeroes the stored debug setpoint and drops operator consent before the port
//! is released.
//!
//! The thread reopens the port after a disconnect. When the Pico re-enumerates
//! under a new device name (common on macOS after a firmware restart), it
//! adopts the only Pico-like port that appeared; an ambiguous set of ports is
//! never guessed.

use std::io::{self, ErrorKind, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TryRecvError};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use serialport::SerialPort;

use crate::protocol::{self, LineBuffer, LineEvent, Message};

/// Pico CDC-ACM link speed. The USB CDC transport ignores the value, but the
/// serial API still requires one.
const BAUD: u32 = 115_200;
/// Blocking read timeout; also the worst-case shutdown latency.
const READ_TIMEOUT: Duration = Duration::from_millis(25);
/// Delay before retrying a failed or closed port.
const RETRY_DELAY: Duration = Duration::from_millis(750);
/// Read chunk size.
const READ_CHUNK: usize = 512;
/// Capacity of the command queue.
const COMMAND_QUEUE: usize = 64;
/// Capacity of the UI event queue.
const EVENT_QUEUE: usize = 2048;

/// Something the serial thread reports to the UI.
#[derive(Clone, Debug)]
pub enum LinkEvent {
    /// The port opened and the initial commands were written.
    Connected {
        /// Port name that opened.
        port: String,
    },
    /// The port closed or failed.
    Disconnected {
        /// Human-readable reason.
        reason: String,
    },
    /// One parsed protocol line, kept together with the raw text so the UI can
    /// show an exact debug log.
    Message {
        /// Raw line, trimmed of the trailing newline.
        raw: String,
        /// Classified line.
        message: Box<Message>,
    },
    /// Transport-level notice.
    Notice(String),
}

/// Handle to the serial thread.
pub struct LinkHandle {
    commands: SyncSender<String>,
    events: Receiver<LinkEvent>,
    stop: Arc<AtomicBool>,
    dropped: Arc<AtomicU32>,
    join: Option<JoinHandle<()>>,
}

impl LinkHandle {
    /// Opens a link to `port`. The thread keeps retrying while the port is
    /// unavailable; the UI decides when to give up by calling
    /// [`LinkHandle::shutdown`].
    pub fn connect(port: impl Into<String>) -> io::Result<Self> {
        let port = port.into();
        let (command_tx, command_rx) = sync_channel(COMMAND_QUEUE);
        let (event_tx, event_rx) = sync_channel(EVENT_QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let dropped = Arc::new(AtomicU32::new(0));

        let thread_stop = Arc::clone(&stop);
        let thread_dropped = Arc::clone(&dropped);
        let join = thread::Builder::new()
            .name("xbot-serial".to_owned())
            .spawn(move || {
                run_serial(port, command_rx, event_tx, thread_stop, thread_dropped);
            })?;

        Ok(Self {
            commands: command_tx,
            events: event_rx,
            stop,
            dropped,
            join: Some(join),
        })
    }

    /// Queues one protocol line. Returns false when the link is closed or the
    /// queue is full.
    pub fn send(&self, line: impl Into<String>) -> bool {
        // The queue is drained on every read timeout, so a full queue only
        // happens when the port is stalled. Dropping the newest command is
        // safer than replaying a stale backlog after a reconnect.
        self.commands.try_send(line.into()).is_ok()
    }

    /// Drains every available event without blocking.
    pub fn drain(&mut self) -> Vec<LinkEvent> {
        let mut events = Vec::new();
        while let Ok(event) = self.events.try_recv() {
            events.push(event);
        }
        events
    }

    /// Number of events dropped because the UI queue was full.
    pub fn dropped_events(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Stops the thread and waits for the safety commands to be written.
    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Drop for LinkHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Lists serial ports with Pico-like names first.
pub fn available_ports() -> Vec<String> {
    let mut ports: Vec<String> = serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .map(|port| port.port_name)
        .collect();
    ports.sort_by_key(|name| (!looks_like_pico(name), name.clone()));
    ports
}

/// True for USB CDC/ACM names used by the Pico and common USB-UART bridges.
pub fn looks_like_pico(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("usbmodem")
        || lower.contains("xbot")
        || lower.contains("ttyacm")
        || lower.contains("ttyusb")
}

/// Chooses the port the serial thread should try next.
///
/// The current name wins while it is still listed, so an ordinary reconnect
/// keeps the operator's choice. When it disappeared and exactly one Pico-like
/// port is present, that port is adopted; zero or several candidates return
/// `None`, and the caller keeps the current name rather than guessing.
fn resolve_port(current: &str, ports: &[String]) -> Option<String> {
    if ports.iter().any(|name| name == current) {
        return Some(current.to_owned());
    }
    let mut candidates = ports.iter().filter(|name| looks_like_pico(name));
    let only = candidates.next()?;
    if candidates.next().is_some() {
        return None;
    }
    Some(only.clone())
}

fn run_serial(
    mut port_name: String,
    commands: Receiver<String>,
    events: SyncSender<LinkEvent>,
    stop: Arc<AtomicBool>,
    dropped: Arc<AtomicU32>,
) {
    let mut last_open_error = String::new();

    while !stop.load(Ordering::Relaxed) {
        if let Some(next) = resolve_port(&port_name, &available_ports()) {
            if next != port_name {
                send_event(
                    &events,
                    &dropped,
                    LinkEvent::Notice(format!("port re-enumerated as {next}")),
                );
                port_name = next;
                last_open_error.clear();
            }
        }
        let opened = serialport::new(&port_name, BAUD)
            .timeout(READ_TIMEOUT)
            .open();
        let mut port = match opened {
            Ok(port) => port,
            Err(error) => {
                let text = error.to_string();
                if text != last_open_error {
                    send_event(
                        &events,
                        &dropped,
                        LinkEvent::Notice(format!("open {port_name}: {text}")),
                    );
                    last_open_error = text;
                }
                sleep_interruptible(&stop, RETRY_DELAY);
                continue;
            }
        };
        last_open_error.clear();

        // Embassy opens the CDC class once the host raises DTR on some boards.
        // The current firmware waits for the class, not for DTR, so this is
        // best-effort and never fatal.
        let _ = port.write_data_terminal_ready(true);

        // Never replay commands queued while the port was gone.
        while commands.try_recv().is_ok() {}

        send_event(
            &events,
            &dropped,
            LinkEvent::Connected {
                port: port_name.clone(),
            },
        );

        // Known-safe initial state: no operator consent, no stored setpoint,
        // structured telemetry requested, identity and counters queried.
        // `OPERATOR OFF` clears any setpoint left by a previous session, so an
        // unconsented `SET 0 0` (which the firmware would reject) is not sent.
        let _ = write_line(port.as_mut(), "OPERATOR OFF");
        let _ = write_line(port.as_mut(), "TELEM ALL");
        let _ = write_line(port.as_mut(), "PING");
        let _ = write_line(port.as_mut(), "STATUS");

        let mut buffer = [0u8; READ_CHUNK];
        let mut line = LineBuffer::new();
        let mut reason = String::new();

        loop {
            if stop.load(Ordering::Relaxed) {
                reason = "closed by the console".to_owned();
                break;
            }

            match port.read(&mut buffer) {
                // EOF, not a timeout: the device was removed. Treat it as a
                // disconnect so the thread reopens the port instead of
                // spinning forever on a dead file descriptor.
                Ok(0) => {
                    reason = "port closed (end of stream)".to_owned();
                    break;
                }
                Ok(len) => {
                    for &byte in &buffer[..len] {
                        match line.push(byte) {
                            LineEvent::None => {}
                            LineEvent::Overflow => send_event(
                                &events,
                                &dropped,
                                LinkEvent::Notice("oversized line discarded".to_owned()),
                            ),
                            LineEvent::Line(text) => {
                                if let Some(message) = protocol::classify(&text) {
                                    send_event(
                                        &events,
                                        &dropped,
                                        LinkEvent::Message {
                                            raw: text,
                                            message: Box::new(message),
                                        },
                                    );
                                }
                            }
                        }
                    }
                }
                Err(error)
                    if matches!(
                        error.kind(),
                        ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
                    ) => {}
                Err(error) => {
                    reason = error.to_string();
                    break;
                }
            }

            loop {
                match commands.try_recv() {
                    Ok(command) => {
                        if let Err(error) = write_line(port.as_mut(), &command) {
                            reason = error.to_string();
                            break;
                        }
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        stop.store(true, Ordering::Relaxed);
                        reason = "console closed".to_owned();
                        break;
                    }
                }
            }

            if !reason.is_empty() {
                break;
            }
        }

        // Safety: stop the bench motor test and drop the stored debug setpoint
        // and operator consent on every link end, including an unexpected USB
        // disconnect. The firmware also expires a stale setpoint after
        // `command_timeout_ms` and a stale bench demand after its hold timeout.
        let _ = write_line(port.as_mut(), "MOTOR OFF");
        let _ = write_line(port.as_mut(), "SET 0 0");
        let _ = write_line(port.as_mut(), "OPERATOR OFF");
        let _ = port.flush();

        send_event(&events, &dropped, LinkEvent::Disconnected { reason });

        if stop.load(Ordering::Relaxed) {
            break;
        }
        sleep_interruptible(&stop, RETRY_DELAY);
    }
}

fn write_line(port: &mut dyn SerialPort, line: &str) -> io::Result<()> {
    port.write_all(line.as_bytes())?;
    port.write_all(b"\n")?;
    port.flush()
}

fn send_event(events: &SyncSender<LinkEvent>, dropped: &AtomicU32, event: LinkEvent) {
    if events.try_send(event).is_err() {
        dropped.fetch_add(1, Ordering::Relaxed);
    }
}

fn sleep_interruptible(stop: &AtomicBool, total: Duration) {
    const STEP: Duration = Duration::from_millis(50);
    let mut left = total;
    while !stop.load(Ordering::Relaxed) && !left.is_zero() {
        let chunk = left.min(STEP);
        thread::sleep(chunk);
        left = left.saturating_sub(chunk);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pico_names_are_recognised() {
        assert!(looks_like_pico("/dev/cu.usbmodemXBOT_011"));
        assert!(looks_like_pico("/dev/cu.usbmodem1101"));
        assert!(looks_like_pico("/dev/ttyACM0"));
        assert!(looks_like_pico("/dev/ttyUSB0"));
        assert!(!looks_like_pico("/dev/tty.Bluetooth-Incoming-Port"));
    }

    #[test]
    fn reconnect_keeps_a_present_port_and_adopts_a_single_new_one() {
        let present = vec!["/dev/cu.usbmodem1101".to_owned()];
        assert_eq!(
            resolve_port("/dev/cu.usbmodem1101", &present).as_deref(),
            Some("/dev/cu.usbmodem1101")
        );

        let renamed = vec![
            "/dev/cu.Bluetooth-Incoming-Port".to_owned(),
            "/dev/cu.usbmodem2101".to_owned(),
        ];
        assert_eq!(
            resolve_port("/dev/cu.usbmodem1101", &renamed).as_deref(),
            Some("/dev/cu.usbmodem2101")
        );

        let ambiguous = vec![
            "/dev/cu.usbmodem2101".to_owned(),
            "/dev/cu.usbmodem2201".to_owned(),
        ];
        assert_eq!(resolve_port("/dev/cu.usbmodem1101", &ambiguous), None);

        let none = vec!["/dev/cu.Bluetooth-Incoming-Port".to_owned()];
        assert_eq!(resolve_port("/dev/cu.usbmodem1101", &none), None);
    }
}
