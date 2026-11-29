//! Standard-input debug front end. USB CDC transport is added at build step 4.

use std::io::{self, BufRead, Write};

use jbot_consol::console::{parse_line, LineCommand};

fn main() {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut output = stdout.lock();
    for line in stdin.lock().lines() {
        let line = match line {
            Ok(line) => line,
            Err(_) => break,
        };
        match parse_line(&line) {
            Ok(LineCommand::Ping) => {
                let _ = writeln!(output, "PONG");
            }
            Ok(LineCommand::Status) => {
                let _ = writeln!(output, "OK debug console only");
            }
            Ok(LineCommand::Telemetry(enabled)) => {
                let marker = if enabled { "ON" } else { "OFF" };
                let _ = writeln!(output, "TELEM {marker}");
            }
            Ok(LineCommand::Setpoints { throttle, steer }) => {
                let _ = writeln!(output, "SET {throttle} {steer}");
            }
            Err(error) => {
                let _ = writeln!(output, "ERR {error}");
            }
        }
    }
}
