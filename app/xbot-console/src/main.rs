//! XBOT Pico 2 W desktop bench console.
//!
//! The window talks to the USB CDC-ACM debug console described in
//! `docs/protocol.md`. It can inspect every telemetry section, request the
//! firmware log ring, record a session, and send debug setpoints while the
//! firmware holds explicit operator consent.
//!
//! `ARM` is a heartbeat-gated console authority: the firmware checks gains,
//! consent, fresh sensors and the tilt guard, and disarms once the window stops
//! repeating it. The RC transmitter remains an optional second authority.

use std::process::ExitCode;
use std::time::Duration;

use xbot_console::app::ConsoleApp;
use xbot_console::check_run;
use xbot_console::cli::{self, Mode};
use xbot_console::link;

fn main() -> ExitCode {
    let config = match cli::parse_args(std::env::args().skip(1)) {
        Ok(config) => config,
        Err(error) => {
            eprintln!("xbot-console: {error}\n\n{}", cli::usage());
            return ExitCode::from(2);
        }
    };

    match config.mode {
        Mode::Help => {
            println!("{}", cli::usage());
            return ExitCode::SUCCESS;
        }
        Mode::List => {
            let ports = link::available_ports();
            if ports.is_empty() {
                println!("no serial ports found");
            }
            for port in ports {
                println!("{port}");
            }
            return ExitCode::SUCCESS;
        }
        Mode::Check => {
            let port = config.port.clone().or_else(|| {
                link::available_ports()
                    .into_iter()
                    .find(|name| link::looks_like_pico(name))
            });
            let Some(port) = port else {
                eprintln!("xbot-console: no Pico-like serial port found");
                return ExitCode::from(2);
            };
            return match check_run::run(&port, Duration::from_secs(30)) {
                Ok(report) => {
                    println!();
                    println!(
                        "{} passed, {} failed, {} skipped",
                        report.passed, report.failed, report.skipped
                    );
                    if report.failed == 0 && report.skipped == 0 {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::FAILURE
                    }
                }
                Err(error) => {
                    eprintln!("xbot-console: {error}");
                    ExitCode::FAILURE
                }
            };
        }
        Mode::Serial | Mode::Demo => {}
    }

    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("XBOT Console")
            .with_inner_size([1280.0, 840.0])
            .with_min_inner_size([980.0, 700.0]),
        ..eframe::NativeOptions::default()
    };

    let result = eframe::run_native(
        "XBOT Console",
        options,
        Box::new(move |_context| Ok(Box::new(ConsoleApp::new(config)))),
    );

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("xbot-console: {error}");
            ExitCode::FAILURE
        }
    }
}
