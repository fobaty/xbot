//! XBOT mission computer service.
//!
//! The Pico remains the safety authority. This process owns the UART transport,
//! the browser deadman and the local web UI; it requests mission arming and the
//! Pico decides whether the request is acceptable.

mod config;
mod control;
mod link;
mod network;
mod protocol;
mod record;
mod server;
mod state;
mod swd;

use std::path::PathBuf;
use std::process::ExitCode;

use config::Config;
use state::MissionState;

const DEFAULT_CONFIG: &str = "/etc/xbot/mission.toml";

fn main() -> ExitCode {
    let config_path = parse_config_path();
    let config = match Config::load(&config_path) {
        Ok(config) => config,
        Err(message) => {
            eprintln!("xbot-mission: {message}");
            return ExitCode::FAILURE;
        }
    };
    let address = match config.bind_address() {
        Ok(address) => address,
        Err(message) => {
            eprintln!("xbot-mission: {message}");
            return ExitCode::FAILURE;
        }
    };

    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(error) => {
            eprintln!("xbot-mission: cannot start runtime: {error}");
            return ExitCode::FAILURE;
        }
    };

    runtime.block_on(async move {
        let state = MissionState::new(
            config.server.password.clone(),
            config.ui.name.clone(),
            config.link.device.clone(),
            &config.logging,
            config.swd.clone(),
        );
        if let Some(directory) = state.logs.directory() {
            log::info!("logging to {}", directory.display());
        }
        let link = tokio::spawn(link::run(state.clone(), config.link.device.clone()));
        log::info!("mission service {} starting", env!("CARGO_PKG_VERSION"));
        let served = server::bind(state.clone(), address).await;
        link.abort();
        match served {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("xbot-mission: http server failed: {error}");
                ExitCode::FAILURE
            }
        }
    })
}

fn parse_config_path() -> PathBuf {
    let mut arguments = std::env::args().skip(1);
    let mut path = PathBuf::from(DEFAULT_CONFIG);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--config" | "-c" => match arguments.next() {
                Some(value) => path = PathBuf::from(value),
                None => {
                    eprintln!("xbot-mission: --config needs a path");
                    std::process::exit(2);
                }
            },
            "--help" | "-h" => {
                println!("usage: xbot-mission [--config PATH]  (default {DEFAULT_CONFIG})");
                std::process::exit(0);
            }
            other => {
                eprintln!("xbot-mission: unknown argument {other}");
                std::process::exit(2);
            }
        }
    }
    path
}
