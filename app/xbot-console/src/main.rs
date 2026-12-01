//! XBOT Pico 2 W desktop bench console.
//!
//! The window talks to the USB CDC-ACM debug console described in
//! `docs/protocol.md`. It can inspect every telemetry section, request the
//! firmware log ring, record a session, and send debug setpoints while the
//! firmware holds explicit operator consent.
//!
//! The RC transmitter is the only arming source. This binary has no arming
//! control: an `ARM` line typed into the raw command box is refused locally and
//! would be refused by the firmware anyway.

use std::process::ExitCode;

use xbot_console::app::ConsoleApp;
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
