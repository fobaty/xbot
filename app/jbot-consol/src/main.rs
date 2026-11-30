//! Host USB CDC-ACM console for the Pico 2 W debug link.
//!
//! This tool is not part of the control path. It never arms the robot.

use std::fs::File;
use std::io::{self, BufRead, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use jbot_consol::cli::{self, Config, Mode};
use jbot_consol::console::{parse_line, LineCommand};
use jbot_consol::link::{parse_reply, LineBuffer, LineEvent, Reply};
use jbot_consol::model::ConsoleState;
use jbot_consol::telemetry::TelemetryLog;
use serialport::{available_ports, SerialPort};

const LOG_CAPACITY: usize = 4096;

fn main() {
    let config = match cli::parse_args(std::env::args().skip(1)) {
        Ok(config) => config,
        Err(error) => {
            eprintln!("jbot-consol: {error}");
            eprintln!("{}", cli::usage());
            std::process::exit(2);
        }
    };
    if config.mode == Mode::Help {
        println!("{}", cli::usage());
        return;
    }
    if let Err(error) = run(&config) {
        eprintln!("jbot-consol: {error}");
        std::process::exit(1);
    }
}

fn run(config: &Config) -> io::Result<()> {
    match config.mode {
        Mode::List => list_ports(),
        Mode::Stdin => run_stdin(config),
        Mode::Serial => run_serial(config),
        Mode::Help => Ok(()),
    }
}

fn list_ports() -> io::Result<()> {
    let ports = available_ports().map_err(io::Error::other)?;
    if ports.is_empty() {
        println!("no serial ports found");
        return Ok(());
    }
    for port in ports {
        println!("{}  {:?}", port.port_name, port.port_type);
    }
    Ok(())
}

/// Local parser-only mode. Keeps the tool usable without hardware attached.
fn run_stdin(config: &Config) -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut output = stdout.lock();
    let mut state = ConsoleState::new();
    for line in stdin.lock().lines() {
        let line = match line {
            Ok(line) => line,
            Err(_) => break,
        };
        let trimmed = line.trim();
        if trimmed.eq_ignore_ascii_case("SHOW") {
            write!(output, "{}", state.render_text())?;
            output.flush()?;
            continue;
        }
        if trimmed.eq_ignore_ascii_case("LOGS") {
            print_logs(&state, &mut output)?;
            continue;
        }
        let reply = local_reply(trimmed, config);
        state.apply_line(&reply);
        writeln!(output, "{reply}")?;
    }
    Ok(())
}

fn local_reply(line: &str, config: &Config) -> String {
    match parse_line(line) {
        Ok(LineCommand::Ping) => "PONG".to_owned(),
        Ok(LineCommand::Status) => "OK debug console only".to_owned(),
        Ok(LineCommand::Telemetry(enabled)) => {
            format!("TELEM {}", if enabled { "ON" } else { "OFF" })
        }
        Ok(LineCommand::Operator(enabled)) => {
            format!("OK operator {}", if enabled { "on" } else { "off" })
        }
        Ok(LineCommand::Setpoints { throttle, steer }) => {
            if config.operator {
                format!("SET {throttle} {steer}")
            } else {
                "REJECTED: operator consent required".to_owned()
            }
        }
        Err(error) => format!("ERR {error}"),
    }
}

fn run_serial(config: &Config) -> io::Result<()> {
    let port_name = config
        .port
        .as_deref()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "--port is required"))?;
    let mut port = serialport::new(port_name, config.baud)
        .timeout(Duration::from_millis(config.timeout_ms))
        .open()
        .map_err(|error| io::Error::other(format!("cannot open {port_name}: {error}")))?;
    // Embassy's CDC task waits for DTR before it starts the console loop.
    port.write_data_terminal_ready(true)
        .map_err(|error| io::Error::other(format!("cannot assert DTR on {port_name}: {error}")))?;
    port.write_request_to_send(true)
        .map_err(|error| io::Error::other(format!("cannot assert RTS on {port_name}: {error}")))?;
    let mut reader = port.try_clone().map_err(io::Error::other)?;

    let stop = Arc::new(AtomicBool::new(false));
    let samples = Arc::new(Mutex::new(TelemetryLog::<LOG_CAPACITY>::new()));
    let state = Arc::new(Mutex::new(ConsoleState::new()));
    let reader_stop = Arc::clone(&stop);
    let reader_samples = Arc::clone(&samples);
    let reader_state = Arc::clone(&state);
    let reader_thread = thread::spawn(move || {
        read_loop(reader.as_mut(), reader_stop, reader_samples, reader_state)
    });

    eprintln!("connected to {port_name} at {} baud", config.baud);
    eprintln!("SHOW prints every value, LOGS prints the retained log ring");
    if config.operator {
        writeln!(port, "OPERATOR ON")?;
        port.flush()?;
        eprintln!("operator consent sent: debug setpoints allowed, arming still impossible");
    }
    writeln!(port, "TELEM ALL")?;
    writeln!(port, "LOG ON")?;
    port.flush()?;

    let stdin = io::stdin();
    for line in stdin.lock().lines() {
        let line = match line {
            Ok(line) => line,
            Err(_) => break,
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.eq_ignore_ascii_case("SHOW") {
            let snapshot = state
                .lock()
                .map_err(|_| io::Error::other("console state lock poisoned"))?;
            write!(io::stdout(), "{}", snapshot.render_text())?;
            io::stdout().flush()?;
            continue;
        }
        if trimmed.eq_ignore_ascii_case("LOGS") {
            let snapshot = state
                .lock()
                .map_err(|_| io::Error::other("console state lock poisoned"))?;
            print_logs(&snapshot, &mut io::stdout())?;
            continue;
        }
        match parse_line(trimmed) {
            Ok(LineCommand::Setpoints { .. }) if !config.operator => {
                eprintln!("SET requires --operator; ARM is never accepted over USB");
                continue;
            }
            Ok(_) => {
                writeln!(port, "{trimmed}")?;
                port.flush()?;
            }
            Err(error) => eprintln!("ERR {error}"),
        }
    }

    stop.store(true, Ordering::Relaxed);
    reader_thread
        .join()
        .map_err(|_| io::Error::other("console reader thread panicked"))?;

    if let Some(path) = &config.log {
        let file = File::create(path)?;
        let log = samples
            .lock()
            .map_err(|_| io::Error::other("telemetry log lock poisoned"))?;
        log.write_csv(file)?;
        eprintln!("wrote {} samples to {}", log.len(), path.display());
    }
    if let Some(path) = &config.dump {
        let file = File::create(path)?;
        let snapshot = state
            .lock()
            .map_err(|_| io::Error::other("console state lock poisoned"))?;
        snapshot.write_json(file)?;
        eprintln!("wrote snapshot to {}", path.display());
    }
    Ok(())
}

fn print_logs<W: Write>(state: &ConsoleState, output: &mut W) -> io::Result<()> {
    for entry in state.logs() {
        writeln!(
            output,
            "LOG {} {} {}",
            entry.seq, entry.level, entry.message
        )?;
    }
    Ok(())
}

fn read_loop(
    port: &mut dyn SerialPort,
    stop: Arc<AtomicBool>,
    samples: Arc<Mutex<TelemetryLog<LOG_CAPACITY>>>,
    state: Arc<Mutex<ConsoleState>>,
) {
    let mut buffer = LineBuffer::new();
    let mut chunk = [0u8; 256];
    while !stop.load(Ordering::Relaxed) {
        let count = match port.read(&mut chunk) {
            Ok(0) => continue,
            Ok(count) => count,
            Err(error) if error.kind() == io::ErrorKind::TimedOut => continue,
            Err(error) => {
                eprintln!("serial read error: {error}");
                break;
            }
        };
        for &byte in &chunk[..count] {
            match buffer.push(byte) {
                LineEvent::None => {}
                LineEvent::Overflow => eprintln!("dropped overlong console line"),
                LineEvent::Line(line) => handle_reply(&line, &samples, &state),
            }
        }
    }
}

fn handle_reply(
    line: &str,
    samples: &Mutex<TelemetryLog<LOG_CAPACITY>>,
    state: &Mutex<ConsoleState>,
) {
    let telemetry = match parse_reply(line) {
        Reply::Pong
        | Reply::Ok
        | Reply::Status(_)
        | Reply::Rejected(_)
        | Reply::Error(_)
        | Reply::Unknown(_) => None,
        Reply::Telemetry(sample) => Some(sample),
    };
    if let Ok(mut snapshot) = state.lock() {
        snapshot.apply_line(line);
    } else {
        eprintln!("console state lock poisoned");
    }
    println!("<< {line}");
    if let Some(sample) = telemetry {
        match samples.lock() {
            Ok(mut log) => log.push(sample),
            Err(_) => eprintln!("telemetry log lock poisoned"),
        }
    }
}
