//! HTTPS surface and embedded single-page UI.
//!
//! The page is served from the same origin as the API over TLS, sessions live
//! in an `HttpOnly`, `SameSite=Strict`, `Secure` cookie and every mutating
//! endpoint requires a valid session. Control requests are deliberately small
//! JSON bodies; there is no generic "set motor" endpoint.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Instant;

use axum::body::Body;
use axum::extract::connect_info::ConnectInfo;
use axum::extract::{Path, Query, Request, State};
use axum::http::{header, HeaderMap, HeaderValue, StatusCode};
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use axum_server::tls_rustls::RustlsConfig;
use axum_server::Handle;
use serde::{Deserialize, Serialize};

use crate::audio::AudioError;
use crate::camera::{Camera, CameraError};
use crate::config::MappingMode;
use crate::mapper::{MappingStartError, MappingStopError, MappingUpdateError};
use crate::motion_record::MotionStartError;
use crate::nav::{self, MapFile, NavDeleteError, NavPoseError, NavSelectError};
use crate::network;
use crate::protocol::{BenchGains, HomeMode};
use crate::rpi;
use crate::state::{ControlError, MissionState};
use crate::swd;
use crate::tls::TlsPaths;
use crate::ui_settings::{TofOverlaySettings, UiSettingsError};
use xbot_remote::SetpointRequest;

const SESSION_COOKIE: &str = "xbot_session";

/// Delay applied to every rejected password attempt.
const LOGIN_FAILURE_DELAY: std::time::Duration = std::time::Duration::from_millis(500);

pub fn router(state: Arc<MissionState>) -> Router {
    Router::new()
        .route("/", get(index))
        .route("/app.js", get(app_js))
        .route("/style.css", get(style_css))
        .route("/healthz", get(health))
        .route("/api/login", post(login))
        .route("/api/logout", post(logout))
        .route("/api/state", get(read_state))
        .route("/api/log", get(log_tail))
        .route("/api/log/history", get(log_history))
        .route("/api/audio", get(audio_status))
        .route("/api/audio/record", post(audio_record))
        .route("/api/audio/tuning", post(audio_tuning))
        .route("/api/audio/volume", post(audio_volume))
        .route("/api/audio/speech-volume", post(audio_speech_volume))
        .route("/api/audio/radio/play", post(audio_radio_play))
        .route("/api/audio/radio/stop", post(audio_radio_stop))
        .route("/api/audio/phrases", post(audio_phrase_add))
        .route("/api/audio/phrases/:id/delete", post(audio_phrase_delete))
        .route("/api/audio/phrases/:id/speak", post(audio_phrase_speak))
        .route("/api/audio/clips", get(audio_clips))
        .route("/api/audio/clips/:name", get(audio_clip))
        .route("/api/audio/clips/:name/rename", post(audio_clip_rename))
        .route("/api/audio/clips/:name/delete", post(audio_clip_delete))
        .route("/api/audio/noise", get(noise_status))
        .route("/api/audio/noise/start", post(noise_start))
        .route("/api/audio/noise/stop", post(noise_stop))
        .route("/api/audio/noise/list", get(noise_list))
        .route("/api/audio/noise/:name", get(noise_file))
        .route("/api/audio/noise/:name/points", get(noise_points))
        .route("/api/audio/noise/:name/rename", post(noise_rename))
        .route("/api/audio/noise/:name/delete", post(noise_delete))
        .route("/api/camera", get(camera_status))
        .route("/api/camera/start", post(camera_start))
        .route("/api/camera/stop", post(camera_stop))
        .route("/api/camera/stream.mjpg", get(camera_stream))
        .route("/api/camera/rotation", post(camera_rotation))
        .route("/api/camera/events", post(camera_events))
        .route("/api/camera/snapshot", post(camera_snapshot))
        .route("/api/camera/snapshots", get(camera_snapshots))
        .route("/api/camera/snapshots/:name", get(camera_snapshot_file))
        .route(
            "/api/camera/snapshots/:name/delete",
            post(camera_snapshot_delete),
        )
        .route("/api/motion-recording", get(motion_recording_status))
        .route("/api/motion-recording/start", post(motion_recording_start))
        .route("/api/motion-recording/stop", post(motion_recording_stop))
        .route("/api/diagnostics", get(diagnostics_status))
        .route(
            "/api/ui/tof-overlay",
            get(tof_overlay_get).post(tof_overlay_set),
        )
        .route(
            "/api/ui/motion-auto-activate",
            get(motion_auto_activate_get).post(motion_auto_activate_set),
        )
        .route(
            "/api/ui/gauge-polling",
            get(gauge_polling_get).post(gauge_polling_set),
        )
        .route("/api/arm", post(arm))
        .route("/api/disarm", post(disarm))
        .route("/api/sleep", post(sleep))
        .route("/api/home/calibrate", post(calibrate_home))
        .route("/api/home/restore", post(restore_home))
        .route("/api/stop", post(stop))
        .route("/api/bench/motor", post(bench_motor))
        .route("/api/bench/motor/off", post(bench_motor_off))
        .route("/api/bench/tune", post(bench_tune))
        .route("/api/bench/tune/off", post(bench_tune_off))
        .route("/api/tick", post(tick))
        .route("/api/nav/goal", post(nav_goal))
        .route("/api/nav/stop", post(nav_stop))
        .route("/api/nav/pose", post(nav_pose))
        .route(
            "/api/nav/map",
            get(nav_map).post(nav_select_map).delete(nav_delete_map),
        )
        .route("/api/nav/maps", get(nav_maps))
        .route("/api/remote/observation", get(remote_observation))
        .route("/api/remote/setpoint", post(remote_setpoint))
        .route("/api/mapping/map", get(mapping_map))
        .route("/api/mapping/start", post(mapping_start))
        .route("/api/mapping/stop", post(mapping_stop))
        .route("/api/mapping/config", post(mapping_config))
        .route("/api/network", get(network_snapshot))
        .route("/api/network/diagnostics", get(network_diagnostics))
        .route(
            "/api/network/diagnostics/monitor-scan",
            post(network_monitor_scan),
        )
        .route("/api/swd", get(swd_snapshot))
        .route("/api/gauge", get(gauge_snapshot))
        .route("/api/gauge/history", get(gauge_history))
        .route("/api/devices/scan", post(devices_scan))
        .route(
            "/api/devices/gauge-stability",
            post(devices_gauge_stability),
        )
        .route("/api/rpi", get(rpi_snapshot))
        .route("/api/rpi/shutdown", post(rpi_shutdown))
        .route("/api/client-link", get(client_link))
        .route("/api/network/scan", post(network_scan))
        .route("/api/network/connect", post(network_connect))
        .route(
            "/api/network/profiles/activate",
            post(network_profile_activate),
        )
        .route("/api/network/profiles/delete", post(network_profile_delete))
        .with_state(state)
        .layer(middleware::from_fn(no_store))
}

/// Live API responses describe the current process, so no browser or proxy may
/// reuse an older copy. The live map endpoint returns the same URL on every
/// fetch and changes in place, which heuristic caches on mobile browsers can
/// freeze without this header.
async fn no_store(request: Request, next: Next) -> Response {
    add_no_store(next.run(request).await)
}

fn add_no_store(mut response: Response) -> Response {
    response
        .headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    response
}

async fn shutdown_signal() {
    let _ = tokio::signal::ctrl_c().await;
    log::info!("shutdown signal received");
}

// The assets are compiled into the binary and replaced on every deploy, so a
// cached copy would silently pair an old page with a new API. Revalidate every
// load instead of assigning ETags to content that cannot change in place.
async fn index() -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, "text/html; charset=utf-8"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        include_str!("../web/index.html"),
    )
}

async fn app_js() -> impl IntoResponse {
    (
        [
            (
                header::CONTENT_TYPE,
                "application/javascript; charset=utf-8",
            ),
            (header::CACHE_CONTROL, "no-store"),
        ],
        include_str!("../web/app.js"),
    )
}

async fn style_css() -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, "text/css; charset=utf-8"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        include_str!("../web/style.css"),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{LoggingConfig, MappingConfig, MappingMode, MotionRecordingConfig};
    use crate::mapview::MapView;
    use crate::state::ServiceOptions;

    fn state() -> Arc<MissionState> {
        MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
    }

    fn session() -> HeaderMap {
        let mut headers = HeaderMap::new();
        headers.insert(
            header::COOKIE,
            HeaderValue::from_static("xbot_session=test-token"),
        );
        headers
    }

    #[tokio::test]
    async fn session_cookies_are_secure() {
        let state = state();
        let response = login(
            State(state.clone()),
            Json(LoginRequest {
                password: "test-password".to_owned(),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::OK);
        let cookie = response
            .headers()
            .get(header::SET_COOKIE)
            .unwrap()
            .to_str()
            .unwrap();
        assert!(cookie.contains("; Secure"), "{cookie}");
        assert!(cookie.contains("HttpOnly"), "{cookie}");
        assert!(cookie.contains("SameSite=Strict"), "{cookie}");

        let response = logout(State(state), HeaderMap::new()).await;
        let cookie = response
            .headers()
            .get(header::SET_COOKIE)
            .unwrap()
            .to_str()
            .unwrap();
        assert!(cookie.contains("; Secure"), "{cookie}");
    }

    #[tokio::test]
    async fn the_router_accepts_every_route() {
        // Route syntax and duplicate paths panic at construction, not at
        // compile time, so building the real router is the check.
        let _ = router(state());
    }

    #[tokio::test]
    async fn embedded_assets_disable_caching() {
        for response in [
            index().await.into_response(),
            app_js().await.into_response(),
            style_css().await.into_response(),
        ] {
            assert_eq!(
                response.headers().get(header::CACHE_CONTROL).unwrap(),
                "no-store"
            );
        }
    }

    #[test]
    fn dynamic_responses_disable_caching() {
        let response = add_no_store(StatusCode::OK.into_response());
        assert_eq!(
            response.headers().get(header::CACHE_CONTROL).unwrap(),
            "no-store"
        );
    }

    #[tokio::test]
    async fn the_map_preview_needs_a_session_and_a_loaded_map() {
        let state = state();
        let response = nav_map(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = nav_map(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::NOT_FOUND);

        state
            .set_navigation_view(MapView {
                resolution_m: 0.05,
                origin_x_m: -1.0,
                origin_y_m: -1.0,
                width: 2,
                height: 1,
                scale: 1,
                pixels: "12".to_owned(),
                height_cells: 0,
                height_layers: 0,
                height_min_m: None,
                height_max_m: None,
                voxel_resolution_m: xbot_nav_core::VOXEL_RESOLUTION_M,
                voxel_total: 0,
                voxels: Vec::new(),
            })
            .await;
        let response = nav_map(State(state), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(
            response.headers().get(header::CONTENT_TYPE).unwrap(),
            "application/json"
        );
    }

    #[tokio::test]
    async fn diagnostics_route_needs_a_session_and_returns_a_read_only_snapshot() {
        let state = state();
        let response = diagnostics_status(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = diagnostics_status(State(state), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["status"], "off");
        assert_eq!(json["counters"]["samples"], 0);
        assert!(json["active"].as_array().is_some_and(Vec::is_empty));
        assert!(json["events"].as_array().is_some_and(Vec::is_empty));
        assert!(json["log"]["enabled"].is_boolean());
    }

    #[tokio::test]
    async fn the_gauge_endpoint_needs_a_session() {
        let state = state();
        let response = gauge_snapshot(State(state), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn tof_overlay_settings_need_a_session_validate_and_persist() {
        let state = state();
        let response = tof_overlay_get(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = tof_overlay_set(
            State(state.clone()),
            HeaderMap::new(),
            Json(TofOverlaySettings::default()),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("ui-settings-api-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&path);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        state.ui_settings.open(&path);

        let response = tof_overlay_get(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["enabled"], true);
        assert_eq!(json["floorFilter"], true);
        assert_eq!(json["flip180"], false);
        assert_eq!(json["persisted"], false);

        let next = TofOverlaySettings {
            enabled: false,
            floor_filter: false,
            flip_180: true,
            x: -12.5,
            y: 4.5,
            scale_x: 82.0,
            scale_y: 110.0,
        };
        let response = tof_overlay_set(State(state.clone()), session(), Json(next)).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["flip180"], true);
        assert_eq!(json["scaleX"], 82.0);
        assert_eq!(json["persisted"], true);
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["tofOverlay"]["x"], -12.5);

        let bad = TofOverlaySettings {
            scale_x: 999.0,
            ..TofOverlaySettings::default()
        };
        let response = tof_overlay_set(State(state), session(), Json(bad)).await;
        assert_eq!(response.status(), StatusCode::BAD_REQUEST);
        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn motion_auto_activate_needs_a_session_and_persists_into_the_snapshot() {
        let state = state();
        let request = MotionAutoActivateRequest { enabled: true };
        assert_eq!(
            motion_auto_activate_get(State(state.clone()), HeaderMap::new())
                .await
                .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            motion_auto_activate_set(State(state.clone()), HeaderMap::new(), Json(request))
                .await
                .status(),
            StatusCode::UNAUTHORIZED
        );

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "motion-auto-api-{}-{}.json",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let _ = std::fs::remove_file(&path);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        state.ui_settings.open(&path);

        let response = motion_auto_activate_get(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["enabled"], false);
        assert_eq!(json["persisted"], false);
        assert!(!state.snapshot(Instant::now()).await.motion_auto_activate);

        let response =
            motion_auto_activate_set(State(state.clone()), session(), Json(request)).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["enabled"], true);
        assert_eq!(json["persisted"], true);
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["motionAutoActivate"], true);
        assert!(state.snapshot(Instant::now()).await.motion_auto_activate);
        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn gauge_polling_needs_a_session_and_persists() {
        let state = state();
        let request = GaugePollingRequest { enabled: false };
        assert_eq!(
            gauge_polling_get(State(state.clone()), HeaderMap::new())
                .await
                .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            gauge_polling_set(State(state.clone()), HeaderMap::new(), Json(request))
                .await
                .status(),
            StatusCode::UNAUTHORIZED
        );

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "gauge-polling-api-{}-{}.json",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let _ = std::fs::remove_file(&path);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        state.ui_settings.open(&path);

        let response = gauge_polling_get(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["enabled"], true);
        assert_eq!(json["configured"], true);
        assert_eq!(json["persisted"], false);

        let response = gauge_polling_set(State(state.clone()), session(), Json(request)).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["enabled"], false);
        assert_eq!(json["configured"], true);
        assert_eq!(json["persisted"], true);
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["gaugePolling"], false);
        assert!(!state.gauge.polling());
        let snapshot = state.gauge.snapshot().await;
        assert_eq!(
            snapshot.error.as_deref(),
            Some("battery gauge polling is off")
        );
        assert!(!snapshot.polling);
        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn motion_recording_routes_require_a_session_and_toggle_a_bounded_run() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "motion-server-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            motion_recording: MotionRecordingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });

        for response in [
            motion_recording_status(State(state.clone()), HeaderMap::new()).await,
            motion_recording_start(State(state.clone()), HeaderMap::new()).await,
            motion_recording_stop(State(state.clone()), HeaderMap::new()).await,
        ] {
            assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        }

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = motion_recording_status(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);

        let response = motion_recording_start(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        assert!(state.motion_recording().active);
        let response = motion_recording_start(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let response = motion_recording_stop(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let info = state.motion_recording();
        assert!(!info.active);
        let path = info.path.expect("motion run path");
        let content = std::fs::read_to_string(&path).expect("motion run file");
        let lines: Vec<&str> = content.lines().collect();
        assert!(lines.len() >= 2, "{content}");
        let meta: serde_json::Value = serde_json::from_str(lines[0]).unwrap();
        assert_eq!(meta["kind"], "meta");
        assert_eq!(meta["v"], 1);
        assert_eq!(meta["robotTomlHash"], crate::state::ROBOT_TOML_HASH);
        assert_eq!(meta["imuMount"], crate::state::IMU_MOUNT);
        assert!(
            content.contains("motion recording started")
                && content.contains("motion recording stopped"),
            "{content}"
        );
        let _ = std::fs::remove_dir_all(&directory);
    }

    #[tokio::test]
    async fn navigation_goal_accepts_single_and_waypoint_posts_with_validation() {
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: crate::config::NavigationConfig {
                enabled: true,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let goal = || {
            Json(NavGoalRequest {
                x: Some(1.5),
                y: Some(-0.5),
                waypoints: None,
            })
        };
        let response = nav_goal(State(state.clone()), HeaderMap::new(), goal()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());

        let response = nav_goal(State(state.clone()), session(), goal()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["navigation"]["engaged"], true);
        assert_eq!(
            json["navigation"]["routePoints"],
            serde_json::json!([[1.5, -0.5]])
        );
        assert_eq!(
            state.navigation_route().await,
            Some((1, vec![xbot_nav_core::Point::new(1.5, -0.5)]))
        );

        let response = nav_goal(
            State(state.clone()),
            session(),
            Json(NavGoalRequest {
                x: None,
                y: None,
                waypoints: Some(vec![[0.5, 0.0], [1.0, 0.5]]),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(
            json["navigation"]["routePoints"],
            serde_json::json!([[0.5, 0.0], [1.0, 0.5]])
        );
        assert_eq!(state.navigation_route().await.unwrap().0, 2);

        for request in [
            NavGoalRequest {
                x: None,
                y: None,
                waypoints: None,
            },
            NavGoalRequest {
                x: Some(0.0),
                y: None,
                waypoints: None,
            },
            NavGoalRequest {
                x: Some(f64::NAN),
                y: Some(0.0),
                waypoints: None,
            },
            NavGoalRequest {
                x: None,
                y: None,
                waypoints: Some(Vec::new()),
            },
            NavGoalRequest {
                x: None,
                y: None,
                waypoints: Some(vec![[0.0, f64::INFINITY]]),
            },
        ] {
            let response = nav_goal(State(state.clone()), session(), Json(request)).await;
            assert_eq!(response.status(), StatusCode::BAD_REQUEST);
        }
        assert_eq!(
            state.navigation_route().await,
            Some((
                2,
                vec![
                    xbot_nav_core::Point::new(0.5, 0.0),
                    xbot_nav_core::Point::new(1.0, 0.5)
                ]
            ))
        );

        let response = nav_stop(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(state.navigation_route().await, None);
    }

    #[tokio::test]
    async fn navigation_pose_requires_session_finite_values_and_an_idle_task() {
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: crate::config::NavigationConfig {
                enabled: true,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let pose = || {
            Json(NavPoseRequest {
                x: 1.5,
                y: -0.5,
                yaw_deg: 90.0,
            })
        };
        let response = nav_pose(State(state.clone()), HeaderMap::new(), pose()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());

        for request in [
            NavPoseRequest {
                x: f64::NAN,
                y: 0.0,
                yaw_deg: 0.0,
            },
            NavPoseRequest {
                x: 0.0,
                y: f64::INFINITY,
                yaw_deg: 0.0,
            },
            NavPoseRequest {
                x: 0.0,
                y: 0.0,
                yaw_deg: f64::NAN,
            },
        ] {
            let response = nav_pose(State(state.clone()), session(), Json(request)).await;
            assert_eq!(response.status(), StatusCode::BAD_REQUEST);
        }

        // Enabled but no navigation task was spawned in this test.
        let response = nav_pose(State(state.clone()), session(), pose()).await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);

        state
            .engage_navigation(Instant::now(), xbot_nav_core::Point::new(1.0, 1.0))
            .await
            .unwrap();
        let response = nav_pose(State(state.clone()), session(), pose()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let disabled = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        disabled
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = nav_pose(State(disabled), session(), pose()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);
    }

    #[tokio::test]
    async fn navigation_maps_need_a_session_reject_traversal_and_respect_disabled() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "nav-server-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        std::fs::create_dir_all(&directory).unwrap();
        std::fs::write(directory.join("room.map"), b"map").unwrap();
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            mapping: MappingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let response = nav_maps(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = nav_select_map(
            State(state.clone()),
            HeaderMap::new(),
            Json(NavSelectMapRequest {
                name: "room.map".to_owned(),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = nav_maps(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["maps"][0]["name"], "room.map");

        for name in ["../room.map", "room.txt", "missing.map"] {
            let response = nav_select_map(
                State(state.clone()),
                session(),
                Json(NavSelectMapRequest {
                    name: name.to_owned(),
                }),
            )
            .await;
            assert_eq!(response.status(), StatusCode::BAD_REQUEST, "{name}");
        }
        let response = nav_select_map(
            State(state.clone()),
            session(),
            Json(NavSelectMapRequest {
                name: "room.map".to_owned(),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::CONFLICT);
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn navigation_map_deletion_requires_session_and_protects_active_and_engaged() {
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "nav-delete-server-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        std::fs::create_dir_all(&directory).unwrap();
        let active = directory.join("active.map");
        let trial = directory.join("trial.map");
        std::fs::write(&active, b"active").unwrap();
        std::fs::write(&trial, b"trial").unwrap();
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: crate::config::NavigationConfig {
                enabled: true,
                remote: false,
                map: active.display().to_string(),
            },
            mapping: MappingConfig {
                directory: directory.display().to_string(),
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });

        let request = || {
            Json(NavSelectMapRequest {
                name: "trial.map".to_owned(),
            })
        };
        let response = nav_delete_map(State(state.clone()), HeaderMap::new(), request()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        for (name, expected) in [
            ("active.map", StatusCode::CONFLICT),
            ("../trial.map", StatusCode::BAD_REQUEST),
            ("missing.map", StatusCode::BAD_REQUEST),
        ] {
            let response = nav_delete_map(
                State(state.clone()),
                session(),
                Json(NavSelectMapRequest {
                    name: name.to_owned(),
                }),
            )
            .await;
            assert_eq!(response.status(), expected, "{name}");
        }
        assert!(active.exists() && trial.exists());

        state
            .engage_navigation(Instant::now(), xbot_nav_core::Point::new(0.5, 0.0))
            .await
            .expect("engage navigation");
        let response = nav_delete_map(State(state.clone()), session(), request()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);
        assert!(trial.exists());
        state.disengage_navigation(Instant::now()).await;

        let response = nav_delete_map(State(state.clone()), session(), request()).await;
        assert_eq!(response.status(), StatusCode::NO_CONTENT);
        assert!(!trial.exists());
        assert!(active.exists());
        let response = nav_maps(State(state.clone()), session()).await;
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        let names: Vec<&str> = json["maps"]
            .as_array()
            .unwrap()
            .iter()
            .map(|map| map["name"].as_str().unwrap())
            .collect();
        assert_eq!(names, vec!["active.map"]);
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn mapping_routes_require_a_session_and_save_on_stop() {
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |elapsed| elapsed.as_nanos());
        let directory = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("mapping-server-{}-{stamp}", std::process::id()));
        let config = MappingConfig {
            enabled: true,
            mode: MappingMode::Stationary,
            origin_m: [-4.0, -3.0],
            cells: [160, 120],
            resolution_m: 0.05,
            directory: directory.display().to_string(),
        };
        let state = MissionState::new(ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            mapping: config.clone(),
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let commands = state
            .take_mapping_commands()
            .await
            .expect("mapping commands");
        let shutdown = Arc::new(tokio::sync::Notify::new());
        let task = tokio::spawn(crate::mapper::run(
            state.clone(),
            config,
            commands,
            shutdown.clone(),
        ));

        for response in [
            mapping_start(State(state.clone()), HeaderMap::new()).await,
            mapping_stop(State(state.clone()), HeaderMap::new()).await,
        ] {
            assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        }

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = mapping_stop(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let response = mapping_config(
            State(state.clone()),
            session(),
            Json(MappingConfigRequest {
                mode: MappingMode::Wheel,
                grid_m: 24.0,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["mode"], "wheel");
        assert_eq!(json["cells"], serde_json::json!([480, 480]));
        assert_eq!(json["originM"], serde_json::json!([-12.0, -12.0]));

        let response = mapping_config(
            State(state.clone()),
            session(),
            Json(MappingConfigRequest {
                mode: MappingMode::Handheld,
                grid_m: 0.0,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::BAD_REQUEST);

        let response = mapping_start(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["active"], true);
        assert!(json["sessionPath"].is_string());

        let response = mapping_start(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let response = mapping_config(
            State(state.clone()),
            session(),
            Json(MappingConfigRequest {
                mode: MappingMode::Stationary,
                grid_m: 12.0,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let bins = crate::state::LIDAR_BINS;
        let scan = xbot_lidar::Scan {
            ranges_mm: vec![1200; bins],
            intensities: vec![0; bins],
            stamp_ms: 100,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: bins as u32,
        };
        state.record_scan(&scan, None);
        state
            .lidar_update(
                Instant::now(),
                xbot_lidar::ParserStats::default(),
                xbot_lidar::ScanStats::default(),
                0,
                Some(scan),
                None,
                Vec::new(),
            )
            .await;
        let deadline = tokio::time::Instant::now() + std::time::Duration::from_secs(2);
        loop {
            if state.snapshot(Instant::now()).await.mapping.scans >= 1 {
                break;
            }
            assert!(tokio::time::Instant::now() < deadline, "scan not mapped");
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }

        let response = mapping_stop(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["active"], false);
        assert_eq!(json["busy"], false);
        assert_eq!(json["savedScans"], 1);
        assert_eq!(json["error"], serde_json::Value::Null);
        let saved_path = std::path::PathBuf::from(json["savedPath"].as_str().expect("saved path"));
        assert!(saved_path.exists());
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.mapping.saved_path.as_deref(), saved_path.to_str());

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(std::time::Duration::from_secs(1), task).await;
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn the_microphone_endpoints_need_a_session() {
        let state = state();
        let response = audio_status(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_record(
            State(state.clone()),
            HeaderMap::new(),
            Json(AudioRecordRequest { seconds: Some(3.0) }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_tuning(
            State(state.clone()),
            HeaderMap::new(),
            Json(AudioTuningRequest {
                gain_db: Some(6.0),
                vad_dbfs: Some(-40.0),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_clips(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_clip(
            State(state.clone()),
            HeaderMap::new(),
            Path("clip-0000000000001-0001.wav".to_owned()),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_clip_rename(
            State(state.clone()),
            HeaderMap::new(),
            Path("clip-0000000000001-0001.wav".to_owned()),
            Json(ClipRenameRequest {
                label: "bench".to_owned(),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);

        let response = audio_clip_delete(
            State(state),
            HeaderMap::new(),
            Path("clip-0000000000001-0001.wav".to_owned()),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn the_noise_log_endpoints_need_a_session() {
        let state = state();
        let unauthorized = [
            noise_status(State(state.clone()), HeaderMap::new()).await,
            noise_start(
                State(state.clone()),
                HeaderMap::new(),
                Json(NoiseStartRequest { hours: Some(1.0) }),
            )
            .await,
            noise_stop(State(state.clone()), HeaderMap::new()).await,
            noise_file(
                State(state.clone()),
                HeaderMap::new(),
                Path("noise-0000000000001-0001.csv".to_owned()),
            )
            .await,
            noise_list(State(state.clone()), HeaderMap::new()).await,
            noise_rename(
                State(state.clone()),
                HeaderMap::new(),
                Path("noise-0000000000001-0001.csv".to_owned()),
                Json(ClipRenameRequest {
                    label: "night".to_owned(),
                }),
            )
            .await,
            noise_delete(
                State(state.clone()),
                HeaderMap::new(),
                Path("noise-0000000000001-0001.csv".to_owned()),
            )
            .await,
            gauge_history(
                State(state.clone()),
                Query(GaugeHistoryQuery::default()),
                HeaderMap::new(),
            )
            .await,
            log_history(
                State(state.clone()),
                HeaderMap::new(),
                Query(LogHistoryQuery::default()),
            )
            .await,
        ];
        for response in unauthorized {
            assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        }
    }

    #[tokio::test]
    async fn the_camera_endpoints_need_a_session() {
        let state = state();
        let unauthorized = [
            camera_status(State(state.clone()), HeaderMap::new()).await,
            camera_start(State(state.clone()), HeaderMap::new()).await,
            camera_stop(State(state.clone()), HeaderMap::new()).await,
            camera_stream(State(state.clone()), HeaderMap::new()).await,
            camera_rotation(
                State(state.clone()),
                HeaderMap::new(),
                Json(CameraRotationRequest { rotation: 180 }),
            )
            .await,
            camera_events(
                State(state.clone()),
                HeaderMap::new(),
                Json(CameraEventsRequest { enabled: true }),
            )
            .await,
            camera_snapshot(State(state.clone()), HeaderMap::new()).await,
            camera_snapshots(State(state.clone()), HeaderMap::new()).await,
            camera_snapshot_file(
                State(state.clone()),
                HeaderMap::new(),
                Path("snap-1-1.jpg".to_owned()),
            )
            .await,
            camera_snapshot_delete(
                State(state),
                HeaderMap::new(),
                Path("snap-1-1.jpg".to_owned()),
            )
            .await,
        ];
        for response in unauthorized {
            assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        }
    }

    #[tokio::test]
    async fn a_disabled_camera_refuses_capture_and_stays_idle() {
        let state = state();
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = camera_status(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["state"], "disabled");
        assert_eq!(json["enabled"], false);
        assert_eq!(json["eventSnapshots"], false);
        assert_eq!(json["advisory"]["advisoryOnly"], true);

        for response in [
            camera_start(State(state.clone()), session()).await,
            camera_stop(State(state.clone()), session()).await,
            camera_stream(State(state.clone()), session()).await,
            camera_rotation(
                State(state.clone()),
                session(),
                Json(CameraRotationRequest { rotation: 180 }),
            )
            .await,
            camera_events(
                State(state.clone()),
                session(),
                Json(CameraEventsRequest { enabled: true }),
            )
            .await,
            camera_snapshot(State(state.clone()), session()).await,
            camera_snapshots(State(state.clone()), session()).await,
            camera_snapshot_file(
                State(state.clone()),
                session(),
                Path("../snap-1-1.jpg".to_owned()),
            )
            .await,
            camera_snapshot_delete(State(state), session(), Path("snap-1-1.jpg".to_owned())).await,
        ] {
            assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);
        }
    }

    #[tokio::test]
    async fn log_history_validates_the_period_and_reports_a_disabled_archive() {
        let state = state();
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = log_history(
            State(state.clone()),
            session(),
            Query(LogHistoryQuery {
                from: Some(20),
                to: Some(10),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::BAD_REQUEST);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        assert!(
            String::from_utf8_lossy(&body).contains("from must not be after to"),
            "{body:?}"
        );

        let response = log_history(
            State(state),
            session(),
            Query(LogHistoryQuery {
                from: Some(10),
                to: Some(10),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["archive"], false);
        assert_eq!(json["samples"], 0);
        assert_eq!(json["points"].as_array().unwrap().len(), 0);
    }

    #[tokio::test]
    async fn a_disabled_microphone_refuses_a_noise_log() {
        let state = state();
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = noise_start(
            State(state),
            session(),
            Json(NoiseStartRequest { hours: Some(1.0) }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);
    }

    #[tokio::test]
    async fn playback_endpoints_need_a_session_and_reject_invalid_input() {
        let state = state();
        assert_eq!(
            audio_volume(
                State(state.clone()),
                HeaderMap::new(),
                Json(AudioVolumeRequest { volume: 50 }),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_speech_volume(
                State(state.clone()),
                HeaderMap::new(),
                Json(AudioVolumeRequest { volume: 50 }),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_radio_play(
                State(state.clone()),
                HeaderMap::new(),
                Json(AudioRadioPlayRequest { url: None }),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_radio_stop(State(state.clone()), HeaderMap::new())
                .await
                .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_phrase_add(
                State(state.clone()),
                HeaderMap::new(),
                Json(AudioPhraseRequest {
                    text: "Привет".to_owned(),
                }),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_phrase_delete(
                State(state.clone()),
                HeaderMap::new(),
                Path("phrase-1".to_owned()),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );
        assert_eq!(
            audio_phrase_speak(
                State(state.clone()),
                HeaderMap::new(),
                Path("phrase-1".to_owned()),
            )
            .await
            .status(),
            StatusCode::UNAUTHORIZED
        );

        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        assert_eq!(
            audio_volume(
                State(state.clone()),
                session(),
                Json(AudioVolumeRequest { volume: 50 }),
            )
            .await
            .status(),
            StatusCode::SERVICE_UNAVAILABLE
        );
        assert_eq!(
            audio_speech_volume(
                State(state.clone()),
                session(),
                Json(AudioVolumeRequest { volume: 50 }),
            )
            .await
            .status(),
            StatusCode::SERVICE_UNAVAILABLE
        );
        assert_eq!(
            audio_radio_play(
                State(state.clone()),
                session(),
                Json(AudioRadioPlayRequest { url: None }),
            )
            .await
            .status(),
            StatusCode::SERVICE_UNAVAILABLE
        );
        assert_eq!(
            audio_phrase_add(
                State(state),
                session(),
                Json(AudioPhraseRequest {
                    text: "Привет".to_owned(),
                }),
            )
            .await
            .status(),
            StatusCode::SERVICE_UNAVAILABLE
        );
    }

    #[tokio::test]
    async fn a_disabled_microphone_refuses_recording() {
        let state = state();
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        let response = audio_record(
            State(state.clone()),
            session(),
            Json(AudioRecordRequest { seconds: Some(3.0) }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);

        let response = audio_clip(
            State(state.clone()),
            session(),
            Path("../clip-0000000000001-0001.wav".to_owned()),
        )
        .await;
        assert_eq!(response.status(), StatusCode::BAD_REQUEST);

        let response = audio_tuning(
            State(state.clone()),
            session(),
            Json(AudioTuningRequest {
                gain_db: Some(6.0),
                vad_dbfs: Some(-40.0),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);

        let response = audio_clips(State(state.clone()), session()).await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);

        let response = audio_clip_rename(
            State(state.clone()),
            session(),
            Path("clip-0000000000001-0001.wav".to_owned()),
            Json(ClipRenameRequest {
                label: "bench".to_owned(),
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);

        let response = audio_clip_delete(
            State(state),
            session(),
            Path("clip-0000000000001-0001.wav".to_owned()),
        )
        .await;
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);
    }
}

async fn health(State(state): State<Arc<MissionState>>) -> Response {
    let snapshot = state.snapshot(Instant::now()).await;
    // Health means the Pico link is up and its telemetry is inside the same
    // timeout the arm gate uses; a live process with a dead UART is not healthy.
    let fresh = snapshot
        .telemetry
        .as_ref()
        .is_some_and(|telemetry| telemetry.age_ms <= snapshot.limits.telemetry_timeout_ms);
    Json(Health {
        ok: snapshot.link.open && fresh,
        link_open: snapshot.link.open,
        telemetry_age_ms: snapshot.telemetry.map(|telemetry| telemetry.age_ms),
    })
    .into_response()
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Health {
    ok: bool,
    link_open: bool,
    telemetry_age_ms: Option<u64>,
}

#[derive(Deserialize)]
struct LoginRequest {
    password: String,
}

#[derive(Serialize)]
struct LoginResponse {
    ok: bool,
}

async fn login(
    State(state): State<Arc<MissionState>>,
    Json(request): Json<LoginRequest>,
) -> Response {
    if !state.check_password(&request.password) {
        log::warn!("failed web login");
        // The password is short enough to guess at request speed, so a failed
        // attempt costs the same half second every time. Successful logins are
        // never delayed.
        tokio::time::sleep(LOGIN_FAILURE_DELAY).await;
        return api_error(StatusCode::UNAUTHORIZED, "invalid password");
    }
    let token = state.create_session().await;
    let cookie = format!("{SESSION_COOKIE}={token}; HttpOnly; SameSite=Strict; Path=/; Secure");
    let mut response = Json(LoginResponse { ok: true }).into_response();
    match HeaderValue::from_str(&cookie) {
        Ok(value) => {
            response.headers_mut().append(header::SET_COOKIE, value);
            response
        }
        Err(_) => api_error(StatusCode::INTERNAL_SERVER_ERROR, "cannot create session"),
    }
}

async fn logout(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if let Some(token) = session_token(&headers) {
        state.remove_session(&token).await;
    }
    let cookie = format!("{SESSION_COOKIE}=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0; Secure");
    let mut response = Json(LoginResponse { ok: true }).into_response();
    if let Ok(value) = HeaderValue::from_str(&cookie) {
        response.headers_mut().append(header::SET_COOKIE, value);
    }
    response
}

async fn read_state(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.snapshot(Instant::now()).await).into_response()
}

async fn audio_status(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.audio.status()).into_response()
}

#[derive(Deserialize)]
struct AudioRecordRequest {
    #[serde(default)]
    seconds: Option<f32>,
}

async fn audio_record(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioRecordRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    // The service clamps the upper bound to robot.toml; this only rejects a
    // meaningless body before it reaches the capture task.
    let seconds = request.seconds.unwrap_or(3.0);
    match state.audio.record(seconds).await {
        Ok(clip) => Json(clip).into_response(),
        Err(AudioError::Disabled) => api_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "microphone is disabled in [audio]",
        ),
        Err(AudioError::Busy) => {
            api_error(StatusCode::CONFLICT, "another recording is in progress")
        }
        Err(AudioError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(AudioError::NotFound) => api_error(StatusCode::NOT_FOUND, "clip not found"),
        Err(AudioError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct AudioTuningRequest {
    #[serde(default)]
    gain_db: Option<f32>,
    #[serde(default)]
    vad_dbfs: Option<f32>,
}

async fn audio_tuning(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioTuningRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.set_tuning(request.gain_db, request.vad_dbfs) {
        Ok(status) => Json(status).into_response(),
        Err(error) => audio_failure(error),
    }
}

#[derive(Deserialize)]
struct AudioVolumeRequest {
    volume: u32,
}

async fn audio_volume(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioVolumeRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let volume = match u8::try_from(request.volume) {
        Ok(volume) => volume,
        Err(_) => return api_error(StatusCode::BAD_REQUEST, "volume must be in 0..=100"),
    };
    match state.audio.set_volume(volume) {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

#[derive(Deserialize)]
struct AudioRadioPlayRequest {
    #[serde(default)]
    url: Option<String>,
}

async fn audio_speech_volume(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioVolumeRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let volume = match u8::try_from(request.volume) {
        Ok(volume) => volume,
        Err(_) => return api_error(StatusCode::BAD_REQUEST, "volume must be in 0..=100"),
    };
    match state.audio.set_speech_volume(volume) {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

async fn audio_radio_play(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioRadioPlayRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.play_radio(request.url.as_deref()).await {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

async fn audio_radio_stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.stop_playback().await {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

#[derive(Deserialize)]
struct AudioPhraseRequest {
    text: String,
}

async fn audio_phrase_add(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<AudioPhraseRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.add_phrase(&request.text) {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

async fn audio_phrase_delete(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(id): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.delete_phrase(&id) {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

async fn audio_phrase_speak(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(id): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.speak_phrase(&id).await {
        Ok(status) => Json(status).into_response(),
        Err(error) => playback_failure(error),
    }
}

fn playback_failure(error: AudioError) -> Response {
    match error {
        AudioError::Invalid(message) => api_error(StatusCode::BAD_REQUEST, &message),
        AudioError::NotFound => api_error(StatusCode::NOT_FOUND, "phrase not found"),
        AudioError::Disabled => api_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "audio is disabled in [audio]",
        ),
        AudioError::Busy => api_error(StatusCode::CONFLICT, "audio is busy"),
        AudioError::Unavailable(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

async fn audio_clips(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.list_clips().await {
        Ok(clips) => Json(clips).into_response(),
        Err(error) => clip_failure(error),
    }
}

async fn audio_clip(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.read_clip(&name).await {
        Ok(bytes) => {
            let mut response = bytes.into_response();
            response
                .headers_mut()
                .insert(header::CONTENT_TYPE, HeaderValue::from_static("audio/wav"));
            response
                .headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            if let Ok(value) = HeaderValue::from_str(&format!("inline; filename=\"{name}\"")) {
                response
                    .headers_mut()
                    .insert(header::CONTENT_DISPOSITION, value);
            }
            response
        }
        Err(error) => clip_failure(error),
    }
}

#[derive(Deserialize)]
struct ClipRenameRequest {
    #[serde(default)]
    label: String,
}

async fn audio_clip_rename(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
    Json(request): Json<ClipRenameRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.rename_clip(&name, &request.label).await {
        Ok(clip) => Json(clip).into_response(),
        Err(error) => clip_failure(error),
    }
}

async fn audio_clip_delete(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.delete_clip(&name).await {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => clip_failure(error),
    }
}

fn clip_failure(error: AudioError) -> Response {
    match error {
        AudioError::Invalid(message) => api_error(StatusCode::BAD_REQUEST, &message),
        AudioError::NotFound => api_error(StatusCode::NOT_FOUND, "clip not found"),
        AudioError::Disabled => api_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "microphone is disabled in [audio]",
        ),
        AudioError::Busy => api_error(StatusCode::CONFLICT, "another recording is in progress"),
        AudioError::Unavailable(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

#[derive(Deserialize)]
struct NoiseStartRequest {
    #[serde(default)]
    hours: Option<f32>,
}

async fn noise_status(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.audio.status().noise).into_response()
}

async fn noise_start(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<NoiseStartRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let hours = request.hours.unwrap_or(8.0);
    match state.audio.start_noise(hours).await {
        Ok(status) => Json(status).into_response(),
        Err(error) => audio_failure(error),
    }
}

async fn noise_stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.stop_noise() {
        Ok(status) => Json(status).into_response(),
        Err(error) => audio_failure(error),
    }
}

async fn noise_file(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.read_noise(&name).await {
        Ok(bytes) => {
            // The CSV carries the timeline and the event clips carry the sound,
            // so one route serves both with the type the browser expects.
            let content_type = if name.ends_with(".wav") {
                "audio/wav"
            } else {
                "text/csv; charset=utf-8"
            };
            let mut response = bytes.into_response();
            response
                .headers_mut()
                .insert(header::CONTENT_TYPE, HeaderValue::from_static(content_type));
            response
                .headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            if let Ok(value) = HeaderValue::from_str(&format!("inline; filename=\"{name}\"")) {
                response
                    .headers_mut()
                    .insert(header::CONTENT_DISPOSITION, value);
            }
            response
        }
        Err(error) => audio_failure(error),
    }
}

async fn noise_points(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.read_noise_points(&name).await {
        Ok(points) => {
            let mut response = Json(points).into_response();
            response
                .headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            response
        }
        Err(error) => audio_failure(error),
    }
}

async fn noise_list(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.list_noise().await {
        Ok(logs) => Json(logs).into_response(),
        Err(error) => audio_failure(error),
    }
}

async fn noise_rename(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
    Json(request): Json<ClipRenameRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.rename_noise(&name, &request.label).await {
        Ok(log) => Json(log).into_response(),
        Err(error) => audio_failure(error),
    }
}

async fn noise_delete(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.audio.delete_noise(&name).await {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => audio_failure(error),
    }
}

fn audio_failure(error: AudioError) -> Response {
    match error {
        AudioError::Disabled => api_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "microphone is disabled in [audio]",
        ),
        AudioError::Busy => api_error(
            StatusCode::CONFLICT,
            "another recording or noise log is in progress",
        ),
        AudioError::Invalid(message) => api_error(StatusCode::BAD_REQUEST, &message),
        AudioError::NotFound => api_error(StatusCode::NOT_FOUND, "not found"),
        AudioError::Unavailable(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

async fn camera_status(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.camera.status()).into_response()
}

async fn camera_start(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.activate().await {
        Ok(status) => Json(status).into_response(),
        Err(error) => camera_failure(error),
    }
}

async fn camera_stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.deactivate().await {
        Ok(status) => Json(status).into_response(),
        Err(error) => camera_failure(error),
    }
}

async fn motion_recording_status(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.motion_recording()).into_response()
}

async fn diagnostics_status(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.diagnostics(Instant::now()).await).into_response()
}

async fn motion_recording_start(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.start_motion_recording().await {
        Ok(info) => Json(info).into_response(),
        Err(MotionStartError::Busy) => {
            api_error(StatusCode::CONFLICT, "motion recording is active")
        }
        Err(MotionStartError::Failed(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

async fn motion_recording_stop(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.stop_motion_recording().await;
    Json(state.motion_recording()).into_response()
}

#[derive(Deserialize)]
struct CameraRotationRequest {
    rotation: u16,
}

async fn camera_rotation(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<CameraRotationRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.set_rotation(request.rotation).await {
        Ok(status) => Json(status).into_response(),
        Err(error) => camera_failure(error),
    }
}

#[derive(Deserialize)]
struct CameraEventsRequest {
    enabled: bool,
}

async fn camera_events(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<CameraEventsRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.set_event_snapshots(request.enabled).await {
        Ok(status) => Json(status).into_response(),
        Err(error) => camera_failure(error),
    }
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct TofOverlayResponse {
    #[serde(flatten)]
    settings: TofOverlaySettings,
    persisted: bool,
}

async fn tof_overlay_get(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(TofOverlayResponse {
        settings: state.ui_settings.tof_overlay(),
        persisted: state.ui_settings.persisted(),
    })
    .into_response()
}

async fn tof_overlay_set(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(settings): Json<TofOverlaySettings>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.ui_settings.set_tof_overlay(settings).await {
        Ok(settings) => Json(TofOverlayResponse {
            settings,
            persisted: true,
        })
        .into_response(),
        Err(UiSettingsError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(UiSettingsError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize)]
struct MotionAutoActivateRequest {
    enabled: bool,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct MotionAutoActivateResponse {
    enabled: bool,
    persisted: bool,
}

async fn motion_auto_activate_get(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(MotionAutoActivateResponse {
        enabled: state.ui_settings.motion_auto_activate(),
        persisted: state.ui_settings.persisted(),
    })
    .into_response()
}

async fn motion_auto_activate_set(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<MotionAutoActivateRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state
        .ui_settings
        .set_motion_auto_activate(request.enabled)
        .await
    {
        Ok(enabled) => Json(MotionAutoActivateResponse {
            enabled,
            persisted: true,
        })
        .into_response(),
        Err(UiSettingsError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(UiSettingsError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize)]
struct GaugePollingRequest {
    enabled: bool,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct GaugePollingResponse {
    enabled: bool,
    configured: bool,
    persisted: bool,
}

async fn gauge_polling_get(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(GaugePollingResponse {
        enabled: state.gauge.polling(),
        configured: state.gauge.configured(),
        persisted: state.ui_settings.persisted(),
    })
    .into_response()
}

async fn gauge_polling_set(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<GaugePollingRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    if request.enabled && !state.gauge.configured() {
        return api_error(StatusCode::CONFLICT, "battery gauge is disabled in [gauge]");
    }
    match state.ui_settings.set_gauge_polling(request.enabled).await {
        Ok(polling) => {
            state.gauge.set_polling(polling);
            Json(GaugePollingResponse {
                enabled: state.gauge.polling(),
                configured: state.gauge.configured(),
                persisted: true,
            })
            .into_response()
        }
        Err(UiSettingsError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(UiSettingsError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

async fn camera_stream(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.subscribe().await {
        Ok(session) => {
            let body = Body::from_stream(Camera::stream_body(session));
            let mut response = body.into_response();
            response.headers_mut().insert(
                header::CONTENT_TYPE,
                HeaderValue::from_static("multipart/x-mixed-replace; boundary=frame"),
            );
            response
                .headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            response
        }
        Err(error) => camera_failure(error),
    }
}

async fn camera_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.snapshot().await {
        Ok(snapshot) => Json(snapshot).into_response(),
        Err(error) => camera_failure(error),
    }
}

async fn camera_snapshots(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.list_snapshots().await {
        Ok(snapshots) => Json(snapshots).into_response(),
        Err(error) => camera_failure(error),
    }
}

async fn camera_snapshot_file(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.read_snapshot(&name).await {
        Ok(bytes) => {
            let mut response = bytes.into_response();
            response
                .headers_mut()
                .insert(header::CONTENT_TYPE, HeaderValue::from_static("image/jpeg"));
            response
                .headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            if let Ok(value) = HeaderValue::from_str(&format!("inline; filename=\"{name}\"")) {
                response
                    .headers_mut()
                    .insert(header::CONTENT_DISPOSITION, value);
            }
            response
        }
        Err(error) => camera_failure(error),
    }
}

async fn camera_snapshot_delete(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Path(name): Path<String>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.camera.delete_snapshot(&name).await {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => camera_failure(error),
    }
}

fn camera_failure(error: CameraError) -> Response {
    match error {
        CameraError::Disabled => api_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "camera is disabled in [camera]",
        ),
        CameraError::Invalid(message) => api_error(StatusCode::BAD_REQUEST, &message),
        CameraError::NotFound => api_error(StatusCode::NOT_FOUND, "snapshot not found"),
        CameraError::Unavailable(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

#[derive(Deserialize)]
struct LogQuery {
    #[serde(default)]
    after: u64,
    #[serde(default = "default_log_limit")]
    limit: usize,
    #[serde(default)]
    telemetry: u8,
}

fn default_log_limit() -> usize {
    200
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct LogLine {
    id: u64,
    kind: &'static str,
    record: serde_json::Value,
}

#[derive(Serialize)]
struct LogPage {
    lines: Vec<LogLine>,
    last: u64,
}

async fn log_tail(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Query(query): Query<LogQuery>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let page = state
        .logs
        .tail(query.after, query.limit.clamp(1, 400), query.telemetry != 0);
    let lines = page
        .lines
        .into_iter()
        .filter_map(|line| {
            serde_json::from_str(&line.json).ok().map(|record| LogLine {
                id: line.id,
                kind: line.kind,
                record,
            })
        })
        .collect();
    Json(LogPage {
        lines,
        last: page.last,
    })
    .into_response()
}

#[derive(Deserialize, Default)]
struct LogHistoryQuery {
    from: Option<u64>,
    to: Option<u64>,
}

/// Durable mission log for a period: events, downsampled telemetry/energy
/// points, mode segments and per-mode energy totals. Optional `from`/`to` are
/// inclusive epoch milliseconds; `from > to` is rejected like the gauge range.
async fn log_history(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Query(query): Query<LogHistoryQuery>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    if let (Some(from), Some(to)) = (query.from, query.to) {
        if from > to {
            return api_error(StatusCode::BAD_REQUEST, "from must not be after to");
        }
    }
    Json(state.logs.history(query.from, query.to).await).into_response()
}

async fn arm(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.arm(Instant::now()).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(StatusCode::CONFLICT, error.message()),
    }
}

async fn disarm(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.disarm(Instant::now()).await;
    Json(state.snapshot(Instant::now()).await).into_response()
}

#[derive(Deserialize)]
struct SleepRequest {
    sleeping: bool,
}

async fn sleep(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<SleepRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.request_sleep(Instant::now(), request.sleeping).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

#[derive(Deserialize)]
struct HomeRequest {
    mode: HomeMode,
}

async fn calibrate_home(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<HomeRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.request_home(Instant::now(), request.mode).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

async fn restore_home(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.request_home(Instant::now(), HomeMode::Restore).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

#[derive(Deserialize)]
struct BenchMotorRequest {
    throttle: f32,
    steer: f32,
}

/// Refreshes the open-loop bench demand. The page repeats this at 10 Hz while
/// the hold button is down; the Pico expires the demand after its own timeout,
/// so a dropped connection or tab never leaves the wheels driven.
async fn bench_motor(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<BenchMotorRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state
        .request_bench_motor(Instant::now(), request.throttle, request.steer)
        .await
    {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

async fn bench_motor_off(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.clear_bench_motor(Instant::now()).await;
    Json(state.snapshot(Instant::now()).await).into_response()
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct BenchTuneRequest {
    tilt_kp: f32,
    tilt_ki: f32,
    tilt_kd: f32,
    speed_kp: f32,
    speed_ki: f32,
    speed_kd: f32,
}

async fn bench_tune(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<BenchTuneRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let gains = BenchGains {
        tilt_kp: request.tilt_kp,
        tilt_ki: request.tilt_ki,
        tilt_kd: request.tilt_kd,
        speed_kp: request.speed_kp,
        speed_ki: request.speed_ki,
        speed_kd: request.speed_kd,
    };
    match state.request_bench_tune(Instant::now(), gains).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

async fn bench_tune_off(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.clear_bench_tune(Instant::now()).await;
    Json(state.snapshot(Instant::now()).await).into_response()
}

async fn stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.stop(Instant::now()).await;
    Json(state.snapshot(Instant::now()).await).into_response()
}

#[derive(Deserialize)]
struct TickRequest {
    throttle: f32,
    steer: f32,
    /// The page authorizes navigation instead of driving manually. The axes
    /// are carried for compatibility with the manual body and are ignored.
    #[serde(default)]
    nav: bool,
}

async fn tick(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<TickRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let now = Instant::now();
    let result = if request.nav {
        state.tick_navigation_authority(now).await
    } else {
        state.tick(now, request.throttle, request.steer).await
    };
    match result {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

#[derive(Deserialize)]
struct NavGoalRequest {
    #[serde(default)]
    x: Option<f64>,
    #[serde(default)]
    y: Option<f64>,
    #[serde(default)]
    waypoints: Option<Vec<[f64; 2]>>,
}

async fn nav_goal(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<NavGoalRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let result = match request.waypoints {
        Some(points) => {
            if points.is_empty() {
                return api_error(
                    StatusCode::BAD_REQUEST,
                    "route must contain at least one waypoint",
                );
            }
            let route: Vec<xbot_nav_core::Point> = points
                .iter()
                .map(|[x, y]| xbot_nav_core::Point::new(*x, *y))
                .collect();
            if route.iter().any(|point| !point.is_finite()) {
                return api_error(
                    StatusCode::BAD_REQUEST,
                    "route waypoints must be finite map coordinates",
                );
            }
            state.engage_navigation_route(Instant::now(), route).await
        }
        None => match (request.x, request.y) {
            (Some(x), Some(y)) => {
                let goal = xbot_nav_core::Point::new(x, y);
                if !goal.is_finite() {
                    return api_error(StatusCode::BAD_REQUEST, "goal must be finite");
                }
                state.engage_navigation(Instant::now(), goal).await
            }
            _ => {
                return api_error(
                    StatusCode::BAD_REQUEST,
                    "goal requires x/y or a waypoints list",
                );
            }
        },
    };
    match result {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

async fn nav_stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    state.disengage_navigation(Instant::now()).await;
    Json(state.snapshot(Instant::now()).await).into_response()
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct NavPoseRequest {
    x: f64,
    y: f64,
    yaw_deg: f64,
}

async fn nav_pose(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<NavPoseRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let pose = xbot_nav_core::Pose {
        x_m: request.x,
        y_m: request.y,
        yaw_rad: request.yaw_deg.to_radians(),
    };
    if !pose.is_finite() {
        return api_error(
            StatusCode::BAD_REQUEST,
            "pose requires finite x, y and yawDeg",
        );
    }
    match state.set_navigation_pose(pose).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await).into_response(),
        Err(error @ (NavPoseError::Disabled | NavPoseError::Engaged)) => {
            api_error(StatusCode::CONFLICT, &error.to_string())
        }
        Err(error @ (NavPoseError::NoMap | NavPoseError::Uncalibrated)) => {
            api_error(StatusCode::CONFLICT, &error.to_string())
        }
        Err(NavPoseError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(NavPoseError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

#[derive(Deserialize)]
struct RemoteObservationQuery {
    #[serde(default)]
    after_scan_ms: Option<u64>,
    #[serde(default)]
    after_odom_ms: Option<u64>,
}

async fn remote_observation(
    State(state): State<Arc<MissionState>>,
    Query(query): Query<RemoteObservationQuery>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(
        state
            .remote_observation(query.after_scan_ms, query.after_odom_ms)
            .await,
    )
    .into_response()
}

async fn remote_setpoint(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<SetpointRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state
        .tick_remote(Instant::now(), request.left_mps, request.right_mps)
        .await
    {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

/// The saved map at native resolution (one pixel per cell), fetched once by the
/// Navigation card. A service that never loaded a map answers 404 instead of an
/// empty grid, so the page can say why instead of drawing nothing.
async fn nav_map(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.navigation_view().await {
        Some(view) => Json(view).into_response(),
        None => api_error(StatusCode::NOT_FOUND, "no map loaded"),
    }
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct NavMapsResponse {
    directory: String,
    maps: Vec<MapFile>,
}

async fn nav_maps(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let directory = state.mapping_directory().to_owned();
    match nav::list_map_files(&directory) {
        Ok(maps) => Json(NavMapsResponse { directory, maps }).into_response(),
        Err(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

#[derive(Deserialize)]
struct NavSelectMapRequest {
    name: String,
}

async fn nav_select_map(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<NavSelectMapRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    let path = match nav::resolve_map_file(state.mapping_directory(), &request.name) {
        Ok(path) => path,
        Err(message) => return api_error(StatusCode::BAD_REQUEST, &message),
    };
    match state
        .select_navigation_map(path.display().to_string())
        .await
    {
        Ok(()) => Json(state.snapshot(Instant::now()).await.navigation).into_response(),
        Err(error @ (NavSelectError::Disabled | NavSelectError::Engaged)) => {
            api_error(StatusCode::CONFLICT, &error.to_string())
        }
        Err(NavSelectError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(NavSelectError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

async fn nav_delete_map(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<NavSelectMapRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.delete_navigation_map(&request.name).await {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error @ (NavDeleteError::Engaged | NavDeleteError::Active)) => {
            api_error(StatusCode::CONFLICT, &error.to_string())
        }
        Err(NavDeleteError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(NavDeleteError::Unavailable(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct MappingConfigRequest {
    mode: MappingMode,
    grid_m: f64,
}

async fn mapping_config(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<MappingConfigRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.configure_mapping(request.mode, request.grid_m).await {
        Ok(()) => Json(state.snapshot(Instant::now()).await.mapping).into_response(),
        Err(error @ (MappingUpdateError::Disabled | MappingUpdateError::Busy)) => {
            api_error(StatusCode::CONFLICT, &error.to_string())
        }
        Err(MappingUpdateError::Invalid(message)) => api_error(StatusCode::BAD_REQUEST, &message),
        Err(MappingUpdateError::Failed(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

async fn mapping_start(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.start_mapping().await {
        Ok(()) => Json(state.snapshot(Instant::now()).await.mapping).into_response(),
        Err(MappingStartError::Disabled) => api_error(
            StatusCode::CONFLICT,
            "live mapping is disabled in mission.toml",
        ),
        Err(MappingStartError::Busy) => {
            api_error(StatusCode::CONFLICT, "a mapping session is already active")
        }
        Err(MappingStartError::Failed(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

async fn mapping_stop(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.stop_mapping().await {
        Ok(()) => Json(state.snapshot(Instant::now()).await.mapping).into_response(),
        Err(MappingStopError::Disabled) => api_error(
            StatusCode::CONFLICT,
            "live mapping is disabled in mission.toml",
        ),
        Err(MappingStopError::NotActive) => {
            api_error(StatusCode::CONFLICT, "no mapping session is active")
        }
        Err(MappingStopError::Failed(message)) => {
            api_error(StatusCode::SERVICE_UNAVAILABLE, &message)
        }
    }
}

/// The live bench map as a downsampled bitmap. The page refetches it when the
/// snapshot revision moves, so the response describes a preview, not a file.
async fn mapping_map(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.mapping_view().await {
        Some(view) => Json(view).into_response(),
        None => api_error(StatusCode::NOT_FOUND, "no map yet"),
    }
}

async fn network_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(network::snapshot().await).into_response()
}

async fn network_diagnostics(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.network.diagnostics().await).into_response()
}

async fn network_monitor_scan(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state.network.monitor_scan().await {
        Ok(()) => Json(state.network.diagnostics().await).into_response(),
        Err(message) => api_error(StatusCode::BAD_GATEWAY, &message),
    }
}

/// Read-only Pico debug-port status for the Settings page. Slow by web
/// standards (an OpenOCD attach plus two MEM-AP reads), so the page calls it on
/// demand instead of polling.
async fn swd_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(swd::snapshot(&state.swd).await).into_response()
}

/// Read-only BQ34Z100-G1 readings for the header readout and Settings page.
/// The response always carries the device and address, with `available` false
/// and an error string when the bus or gauge does not answer.
async fn gauge_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.gauge.snapshot().await).into_response()
}

/// Read-only Raspberry Pi bus inventory for the Settings page: I2C, 1-Wire,
/// USB and UART. I2C probes use an SMBus quick address write and never touch a
/// register or open the control path.
async fn devices_scan(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.devices.scan().await).into_response()
}

/// Repeats bounded voltage-register reads against the configured BQ34Z100-G1
/// and reports success rate, latency and error counts. Diagnostics only: this
/// never changes gauge polling, setpoints or the Pico link.
async fn devices_gauge_stability(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.devices.gauge_stability().await).into_response()
}

/// Read-only Raspberry Pi host telemetry for the Settings page. Missing procfs
/// or sysfs files are reported per field with `available` false when the core
/// CPU and memory sources cannot be read.
async fn rpi_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(state.rpi.snapshot().await).into_response()
}

/// Powers off the Pi only when the robot cannot be left balancing without the
/// mission service's telemetry and deadman. systemd runs the stop
/// asynchronously so this request can still answer before the host goes down.
async fn rpi_shutdown(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    if let Some(reason) = state.shutdown_blocker(Instant::now()).await {
        log::warn!("web request refused: Raspberry Pi shutdown: {reason}");
        return api_error(StatusCode::CONFLICT, reason);
    }
    log::warn!("web request accepted: Raspberry Pi shutdown");
    match rpi::poweroff().await {
        Ok(()) => Json(LoginResponse { ok: true }).into_response(),
        Err(message) => api_error(StatusCode::SERVICE_UNAVAILABLE, &message),
    }
}

#[derive(Deserialize, Default)]
struct GaugeHistoryQuery {
    from: Option<u64>,
    to: Option<u64>,
}

/// Downsampled voltage/current history recorded by the background sampler.
/// Optional `from`/`to` epoch milliseconds filter the stored ring before
/// downsampling, so a shorter window keeps its denser samples.
async fn gauge_history(
    State(state): State<Arc<MissionState>>,
    Query(query): Query<GaugeHistoryQuery>,
    headers: HeaderMap,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    if let (Some(from), Some(to)) = (query.from, query.to) {
        if from > to {
            return api_error(StatusCode::BAD_REQUEST, "from must not be after to");
        }
    }
    Json(state.gauge.history_between(query.from, query.to)).into_response()
}

async fn client_link(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    ConnectInfo(address): ConnectInfo<SocketAddr>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    if address.ip().is_loopback() {
        return Json(Option::<network::ClientLink>::None).into_response();
    }
    Json(network::client_link(address.ip()).await).into_response()
}

async fn network_scan(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match network::scan().await {
        Ok(networks) => Json(networks).into_response(),
        Err(message) => api_error(StatusCode::BAD_GATEWAY, &message),
    }
}

#[derive(Deserialize)]
struct ConnectRequest {
    ssid: String,
    #[serde(default)]
    password: String,
}

async fn network_connect(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<ConnectRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match network::connect(&request.ssid, &request.password).await {
        Ok(_) => Json(LoginResponse { ok: true }).into_response(),
        Err(_) => api_error(
            StatusCode::BAD_GATEWAY,
            "connection failed; check the SSID and password",
        ),
    }
}

#[derive(Deserialize)]
struct ProfileRequest {
    uuid: String,
}

async fn network_profile_activate(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<ProfileRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match network::activate_profile(&request.uuid).await {
        Ok(_) => Json(LoginResponse { ok: true }).into_response(),
        Err(message) => api_error(StatusCode::BAD_GATEWAY, &message),
    }
}

async fn network_profile_delete(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<ProfileRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match network::delete_profile(&request.uuid).await {
        Ok(_) => Json(LoginResponse { ok: true }).into_response(),
        Err(message) => api_error(StatusCode::BAD_REQUEST, &message),
    }
}

fn status_for(error: ControlError) -> StatusCode {
    match error {
        ControlError::LinkDown
        | ControlError::TelemetryStale
        | ControlError::NotIdle
        | ControlError::Stopped
        | ControlError::LeaseExpired
        | ControlError::NavigationActive
        | ControlError::NavigationIdle
        | ControlError::RemoteActive
        | ControlError::Sleeping
        | ControlError::NotStill
        | ControlError::BenchNotIdle => StatusCode::CONFLICT,
        ControlError::OutOfRange
        | ControlError::NavigationGoal
        | ControlError::BenchOutOfRange
        | ControlError::BenchInvalidGains => StatusCode::BAD_REQUEST,
        ControlError::NavigationOff | ControlError::RemoteOff => StatusCode::NOT_IMPLEMENTED,
    }
}

async fn authenticated(state: &MissionState, headers: &HeaderMap) -> bool {
    match session_token(headers) {
        Some(token) => state.session_valid(&token).await,
        None => false,
    }
}

fn session_token(headers: &HeaderMap) -> Option<String> {
    let cookies = headers.get(header::COOKIE)?.to_str().ok()?;
    cookies.split(';').find_map(|cookie| {
        let (name, value) = cookie.trim().split_once('=')?;
        (name == SESSION_COOKIE && !value.is_empty()).then(|| value.to_owned())
    })
}

fn api_error(status: StatusCode, message: &str) -> Response {
    (
        status,
        Json(ErrorBody {
            error: message.to_owned(),
        }),
    )
        .into_response()
}

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

/// Binds the configured address. Kept here so `main` stays a wiring file.
pub async fn bind(
    state: Arc<MissionState>,
    address: SocketAddr,
    tls: &TlsPaths,
) -> std::io::Result<()> {
    let config = RustlsConfig::from_pem_file(&tls.cert, &tls.key).await?;
    let handle = Handle::new();
    let signal = handle.clone();
    tokio::spawn(async move {
        shutdown_signal().await;
        // Bound the drain so a wedged client cannot hold shutdown past the
        // supervisor's patience.
        signal.graceful_shutdown(Some(std::time::Duration::from_secs(5)));
    });
    log::info!("web UI on https://{address}");
    axum_server::bind_rustls(address, config)
        .handle(handle)
        .serve(router(state).into_make_service_with_connect_info::<SocketAddr>())
        .await
}

#[cfg(test)]
mod bench_tests {
    use super::*;
    use crate::state::ServiceOptions;

    fn state() -> Arc<MissionState> {
        MissionState::new(ServiceOptions {
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
    }

    #[tokio::test]
    async fn bench_endpoints_need_a_session() {
        let state = state();
        let unauthorized = [
            bench_motor(
                State(state.clone()),
                HeaderMap::new(),
                Json(BenchMotorRequest {
                    throttle: 0.1,
                    steer: 0.0,
                }),
            )
            .await,
            bench_motor_off(State(state.clone()), HeaderMap::new()).await,
            bench_tune(
                State(state.clone()),
                HeaderMap::new(),
                Json(BenchTuneRequest {
                    tilt_kp: 0.012,
                    tilt_ki: 0.06,
                    tilt_kd: 0.001,
                    speed_kp: 0.01,
                    speed_ki: 0.0,
                    speed_kd: 0.0,
                }),
            )
            .await,
            bench_tune_off(State(state.clone()), HeaderMap::new()).await,
        ];
        for response in unauthorized {
            assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        }
    }
}

#[cfg(test)]
mod rpi_tests {
    use super::*;
    use crate::state::ServiceOptions;
    use std::time::Duration;

    fn state() -> Arc<MissionState> {
        MissionState::new(ServiceOptions {
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
    }

    fn session() -> HeaderMap {
        let mut headers = HeaderMap::new();
        headers.insert(
            header::COOKIE,
            HeaderValue::from_static("xbot_session=test-token"),
        );
        headers
    }

    async fn login(state: &MissionState) -> HeaderMap {
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        session()
    }

    #[tokio::test]
    async fn rpi_endpoints_need_a_session() {
        let state = state();
        let response = rpi_snapshot(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = rpi_shutdown(State(state), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn network_diagnostics_needs_a_session() {
        let state = state();
        let response = network_diagnostics(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = network_monitor_scan(State(state), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn device_diagnostics_need_a_session() {
        let state = state();
        let response = devices_scan(State(state.clone()), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = devices_gauge_stability(State(state), HeaderMap::new()).await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn device_scan_returns_each_bus_section() {
        let state = state();
        let headers = login(&state).await;
        let response = devices_scan(State(state), headers).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        for key in ["i2c", "oneWire", "usb", "uart"] {
            assert!(json[key].is_object(), "missing bus report {key}");
        }
        assert!(json["durationMs"].is_number());
        assert!(json["i2c"]["expected"].is_array());
    }

    #[tokio::test]
    async fn disabled_gauge_stability_is_reported_without_i2c_probe() {
        let state = MissionState::new(ServiceOptions {
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            gauge: crate::config::GaugeConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let headers = login(&state).await;
        let response = devices_gauge_stability(State(state), headers).await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(json["verdict"], "disabled");
        assert_eq!(json["enabled"], false);
        assert_eq!(json["attempts"], 0);
        assert!(json["error"].is_null());
    }

    #[tokio::test]
    async fn rpi_shutdown_refuses_while_the_robot_is_not_safe() {
        let state = state();
        let headers = login(&state).await;
        let now = Instant::now();
        // An open Pico link without fresh telemetry is offline and allowed.
        state.link_opened(now).await;
        assert_eq!(state.shutdown_blocker(now).await, None);

        let idle = crate::protocol::Telemetry {
            state: 2,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        state.update_telemetry(now, idle).await;
        assert_eq!(state.shutdown_blocker(now).await, None);

        state
            .update_telemetry(now, crate::protocol::Telemetry { state: 3, ..idle })
            .await;
        let response = rpi_shutdown(State(state.clone()), headers).await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        // A stale sample is offline again because the Pico link is gone.
        let stale = now + Duration::from_millis(6000);
        assert_eq!(state.shutdown_blocker(stale).await, None);
    }

    #[tokio::test]
    async fn rpi_snapshot_reports_missing_procfs_without_failing_the_request() {
        let state = state();
        let headers = login(&state).await;
        let response = rpi_snapshot(State(state), headers).await;
        assert_eq!(response.status(), StatusCode::OK);
    }
}

#[cfg(test)]
mod remote_tests {
    use super::*;
    use crate::protocol::Telemetry;
    use crate::state::ServiceOptions;

    fn state_with_remote(remote: bool) -> Arc<MissionState> {
        MissionState::new(ServiceOptions {
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            navigation: crate::config::NavigationConfig {
                enabled: false,
                remote,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
    }

    fn session() -> HeaderMap {
        let mut headers = HeaderMap::new();
        headers.insert(
            header::COOKIE,
            HeaderValue::from_static("xbot_session=test-token"),
        );
        headers
    }

    async fn login(state: &MissionState) -> HeaderMap {
        state
            .sessions
            .lock()
            .await
            .insert("test-token".to_owned(), Instant::now());
        session()
    }

    fn telemetry(state: u8, authority: u8) -> Telemetry {
        Telemetry {
            state,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_v: 40.0,
            faults: 0,
            authority,
            rejection: 0,
        }
    }

    #[tokio::test]
    async fn remote_endpoints_need_a_session() {
        let state = state_with_remote(true);
        let response = remote_observation(
            State(state.clone()),
            Query(RemoteObservationQuery {
                after_scan_ms: None,
                after_odom_ms: None,
            }),
            HeaderMap::new(),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
        let response = remote_setpoint(
            State(state),
            HeaderMap::new(),
            Json(SetpointRequest {
                left_mps: 0.1,
                right_mps: 0.1,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::UNAUTHORIZED);
    }

    #[tokio::test]
    async fn remote_setpoint_reports_disabled_and_unarmed_and_accepts_armed() {
        let disabled = state_with_remote(false);
        let headers = login(&disabled).await;
        let response = remote_setpoint(
            State(disabled),
            headers,
            Json(SetpointRequest {
                left_mps: 0.1,
                right_mps: 0.1,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::NOT_IMPLEMENTED);

        let state = state_with_remote(true);
        let headers = login(&state).await;
        let response = remote_setpoint(
            State(state.clone()),
            headers.clone(),
            Json(SetpointRequest {
                left_mps: 0.1,
                right_mps: 0.1,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::CONFLICT);

        let now = Instant::now();
        state.link_opened(now).await;
        state.update_telemetry(now, telemetry(2, 0)).await;
        state.arm(now).await.unwrap();
        state
            .update_telemetry(now, telemetry(3, crate::protocol::AUTHORITY_MISSION))
            .await;
        let response = remote_setpoint(
            State(state.clone()),
            headers.clone(),
            Json(SetpointRequest {
                left_mps: 0.2,
                right_mps: 0.2,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::NO_CONTENT);
        let response = remote_setpoint(
            State(state),
            headers,
            Json(SetpointRequest {
                left_mps: f64::NAN,
                right_mps: 0.0,
            }),
        )
        .await;
        assert_eq!(response.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn remote_observation_returns_a_versioned_feed() {
        let state = state_with_remote(true);
        let headers = login(&state).await;
        let response = remote_observation(
            State(state),
            Query(RemoteObservationQuery {
                after_scan_ms: Some(0),
                after_odom_ms: Some(0),
            }),
            headers,
        )
        .await;
        assert_eq!(response.status(), StatusCode::OK);
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        let feed: xbot_remote::ObservationFeed = serde_json::from_slice(&body).unwrap();
        assert_eq!(feed.v, xbot_remote::PROTOCOL_VERSION);
        assert_eq!(feed.check_version(), Ok(()));
        assert!(feed.scan.is_none());
        assert!(feed.odom.is_empty());
        assert_eq!(
            feed.meta.source,
            concat!("xbot-mission ", env!("CARGO_PKG_VERSION"))
        );
    }
}
