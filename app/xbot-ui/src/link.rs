//! Serial link to the Pico console. Reads happen on a dedicated thread so the
//! UI never blocks on the port; writes are short and happen on click.

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use jbot_consol::link::{LineBuffer, LineEvent};
use serialport::SerialPort;

pub enum LinkEvent {
    Line(String),
    Error(String),
}

pub struct SerialLink {
    writer: Arc<Mutex<Box<dyn SerialPort>>>,
    stop: Arc<AtomicBool>,
    rx: Receiver<LinkEvent>,
    thread: Option<JoinHandle<()>>,
}

impl SerialLink {
    pub fn connect(port_name: &str) -> Result<Self, String> {
        let mut port = serialport::new(port_name, 115_200)
            .timeout(Duration::from_millis(100))
            .open()
            .map_err(|error| format!("cannot open {port_name}: {error}"))?;
        // The Pico console task starts only after the host asserts DTR.
        port.write_data_terminal_ready(true)
            .map_err(|error| format!("cannot assert DTR: {error}"))?;
        port.write_request_to_send(true)
            .map_err(|error| format!("cannot assert RTS: {error}"))?;

        let mut reader = port
            .try_clone()
            .map_err(|error| format!("cannot clone {port_name}: {error}"))?;
        let writer = Arc::new(Mutex::new(port));
        let stop = Arc::new(AtomicBool::new(false));
        let reader_stop = Arc::clone(&stop);
        let (tx, rx) = mpsc::channel();

        let thread = thread::spawn(move || {
            let mut buffer = LineBuffer::new();
            let mut chunk = [0u8; 256];
            while !reader_stop.load(Ordering::Relaxed) {
                match reader.read(&mut chunk) {
                    Ok(0) => continue,
                    Ok(count) => {
                        for &byte in &chunk[..count] {
                            match buffer.push(byte) {
                                LineEvent::Line(line) => {
                                    if tx.send(LinkEvent::Line(line)).is_err() {
                                        return;
                                    }
                                }
                                LineEvent::Overflow => {
                                    let _ = tx.send(LinkEvent::Error(
                                        "dropped overlong console line".to_owned(),
                                    ));
                                }
                                LineEvent::None => {}
                            }
                        }
                    }
                    Err(error) if error.kind() == std::io::ErrorKind::TimedOut => continue,
                    Err(error) => {
                        let _ = tx.send(LinkEvent::Error(error.to_string()));
                        return;
                    }
                }
            }
        });

        Ok(Self {
            writer,
            stop,
            rx,
            thread: Some(thread),
        })
    }

    pub fn send(&self, command: &str) -> Result<(), String> {
        let mut port = self
            .writer
            .lock()
            .map_err(|_| "serial writer lock poisoned".to_owned())?;
        writeln!(port, "{command}").map_err(|error| error.to_string())?;
        port.flush().map_err(|error| error.to_string())
    }

    pub fn try_recv(&self) -> Option<LinkEvent> {
        self.rx.try_recv().ok()
    }
}

impl Drop for SerialLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
