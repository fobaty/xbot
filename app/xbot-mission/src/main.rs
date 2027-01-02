//! XBOT mission computer service.
//!
//! The Pico remains the safety authority. This process owns the UART transport,
//! the browser deadman and the local web UI; it requests mission arming and the
//! Pico decides whether the request is acceptable.

mod audio;
mod camera;
mod config;
mod control;
mod devices;
mod diagnostics;
mod gauge;
mod lidar;
mod link;
mod mapper;
mod mapview;
mod motion_record;
mod nav;
mod network;
mod odometry;
mod protocol;
mod record;
mod rpi;
mod runlog;
mod server;
mod state;
mod swd;
mod tls;
mod ui_settings;
mod wifi_monitor;

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;

use config::Config;
use state::{
    MissionState, LIDAR_BAUD, LIDAR_BINS, LIDAR_MAX_RANGE_MM, LIDAR_MIN_RANGE_MM, LIDAR_MIRROR,
    LIDAR_MOUNT_YAW_DEG,
};
use xbot_lidar::ScanConfig;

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
    let scan = ScanConfig {
        bins: LIDAR_BINS,
        min_range_mm: LIDAR_MIN_RANGE_MM,
        max_range_mm: LIDAR_MAX_RANGE_MM,
        mirror: LIDAR_MIRROR,
        mount_yaw_deg: LIDAR_MOUNT_YAW_DEG,
    };
    if let Err(error) = scan.validate() {
        eprintln!("xbot-mission: invalid [lidar] geometry in robot.toml: {error:?}");
        return ExitCode::FAILURE;
    }

    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    let tls = match tls::provision(&config.server.tls_dir, &config.server.tls_names) {
        Ok(paths) => paths,
        Err(message) => {
            eprintln!("xbot-mission: {message}");
            return ExitCode::FAILURE;
        }
    };
    log::info!("TLS certificate {}", tls.cert.display());
    log::info!("local CA certificate {}", tls.ca_cert.display());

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
    // The serial link/control path gets its own runtime and OS thread so a
    // navigation or mapping task that burns a worker cannot delay the 50 Hz
    // heartbeat or the telemetry reader.
    let link_runtime = match tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .thread_name("xbot-link")
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(error) => {
            eprintln!("xbot-mission: cannot start link runtime: {error}");
            return ExitCode::FAILURE;
        }
    };
    let link_handle = link_runtime.handle().clone();

    let result = runtime.block_on(async move {
        let state = MissionState::new(state::ServiceOptions {
            password: config.server.password.clone(),
            name: config.ui.name.clone(),
            device: config.link.device.clone(),
            lidar: config.lidar.clone(),
            audio: config.audio.clone(),
            camera: config.camera.clone(),
            navigation: config.navigation.clone(),
            mapping: config.mapping.clone(),
            logging: config.logging.clone(),
            swd: config.swd.clone(),
            gauge: config.gauge.clone(),
            recording: config.recording.clone(),
            motion_recording: config.motion_recording.clone(),
            wifi_monitor: config.wifi_monitor.clone(),
        });
        if config.audio.enabled {
            log::info!(
                "audio capture from {} at {} Hz",
                config.audio.device,
                state::AUDIO_SAMPLE_RATE_HZ
            );
        } else {
            log::info!("audio disabled in [audio]");
        }
        if config.camera.enabled {
            log::info!(
                "camera enabled in [camera] ({}x{} at {} fps, lazy activation)",
                state::CAMERA_WIDTH,
                state::CAMERA_HEIGHT,
                state::CAMERA_FPS
            );
        } else {
            log::info!("camera disabled in [camera]");
        }
        if let Some(directory) = state.logs.directory() {
            log::info!("logging to {}", directory.display());
        }
        state.ui_settings.open(&config.ui.settings_file);
        log::info!(
            "UI display settings persist to {}",
            config.ui.settings_file.display()
        );
        state.gauge.set_polling(state.ui_settings.gauge_polling());
        let mut mapping_config = config.mapping.clone();
        if let Some(mode) = state.ui_settings.mapping_mode() {
            mapping_config.mode = mode;
        }
        if let Some(grid_m) = state.ui_settings.mapping_grid_m() {
            match mapping_config.with_grid_m(grid_m) {
                Ok(next) => mapping_config = next,
                Err(error) => log::warn!("persisted mapping grid ignored: {error}"),
            }
        }
        let navigation_map = state
            .ui_settings
            .navigation_map()
            .filter(|path| PathBuf::from(path).is_file())
            .unwrap_or_else(|| config.navigation.map.clone());
        state
            .apply_runtime_configuration(&mapping_config, &navigation_map)
            .await;
        if state.gauge.enabled() {
            state.gauge.open_history(&config.gauge.history_file);
            log::info!(
                "battery gauge history persists to {}",
                config.gauge.history_file.display()
            );
        }
        let shutdown = Arc::new(tokio::sync::Notify::new());
        let link = link_handle.spawn(link::run(
            state.clone(),
            config.link.device.clone(),
            shutdown.clone(),
        ));
        let lidar = if config.lidar.enabled {
            log::info!(
                "LiDAR {} at {} baud, {} bins",
                config.lidar.device,
                LIDAR_BAUD,
                LIDAR_BINS
            );
            Some(tokio::spawn(lidar::run(
                state.clone(),
                config.lidar.device.clone(),
                scan,
                shutdown.clone(),
            )))
        } else {
            log::info!("LiDAR disabled in [lidar]");
            None
        };
        let gauge_monitor = if state.gauge.enabled() {
            if state.gauge.polling() {
                log::info!("battery gauge history sampling on every 5 s");
            } else {
                log::info!("battery gauge polling paused in UI settings");
            }
            Some(tokio::spawn(gauge::run(
                state.gauge.clone(),
                shutdown.clone(),
            )))
        } else {
            log::info!("battery gauge disabled in [gauge]");
            None
        };
        let journal = tokio::spawn(state::run_journal(state.clone(), shutdown.clone()));
        log::info!("mission service {} starting", env!("CARGO_PKG_VERSION"));
        let navigation = if config.navigation.enabled && !config.navigation.remote {
            log::info!("navigation enabled against {}", navigation_map);
            match state.take_nav_commands().await {
                Some(commands) => Some(tokio::spawn(nav::run(
                    state.clone(),
                    navigation_map,
                    commands,
                    shutdown.clone(),
                ))),
                None => {
                    log::error!("navigation command channel is unavailable");
                    None
                }
            }
        } else if config.navigation.remote {
            log::info!(
                "remote command-post mode enabled: local navigator off, authenticated wheel proposals accepted"
            );
            None
        } else {
            log::info!("navigation disabled in [navigation]");
            None
        };
        let mapping = if mapping_config.enabled {
            match state.take_mapping_commands().await {
                Some(commands) => Some(tokio::spawn(mapper::run(
                    state.clone(),
                    mapping_config,
                    commands,
                    shutdown.clone(),
                ))),
                None => {
                    log::error!("mapping command channel is unavailable");
                    None
                }
            }
        } else {
            log::info!("bench mapping disabled in [mapping]");
            None
        };
        let served = server::bind(state.clone(), address, &tls).await;
        // Park the motor and drop the map before the process exits; the shared
        // notify wakes both tasks, and a timeout keeps a wedged adapter from
        // holding the shutdown.
        shutdown.notify_waiters();
        if tokio::time::timeout(std::time::Duration::from_secs(1), link)
            .await
            .is_err()
        {
            log::warn!("mission link did not stop within 1 s");
        }
        if let Some(lidar) = lidar {
            let _ = tokio::time::timeout(std::time::Duration::from_secs(1), lidar).await;
        }
        if let Some(navigation) = navigation {
            let _ = tokio::time::timeout(std::time::Duration::from_secs(1), navigation).await;
        }
        if let Some(mapping) = mapping {
            let _ = tokio::time::timeout(std::time::Duration::from_secs(1), mapping).await;
        }
        if let Some(gauge) = gauge_monitor {
            let _ = tokio::time::timeout(std::time::Duration::from_secs(1), gauge).await;
        }
        let _ = tokio::time::timeout(std::time::Duration::from_secs(1), journal).await;
        state.runs.close().await;
        match served {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("xbot-mission: https server failed: {error}");
                ExitCode::FAILURE
            }
        }
    });
    link_runtime.shutdown_timeout(std::time::Duration::from_secs(1));
    result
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
