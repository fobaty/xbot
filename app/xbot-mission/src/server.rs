//! HTTP surface and embedded single-page UI.
//!
//! The page is served from the same origin as the API, sessions live in an
//! `HttpOnly`, `SameSite=Strict` cookie and every mutating endpoint requires a
//! valid session. Control requests are deliberately small JSON bodies; there
//! is no generic "set motor" endpoint.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Instant;

use axum::extract::connect_info::ConnectInfo;
use axum::extract::{Query, State};
use axum::http::{header, HeaderMap, HeaderValue, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};

use crate::network;
use crate::protocol::HomeMode;
use crate::state::{ControlError, MissionState};
use crate::swd;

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
        .route("/api/arm", post(arm))
        .route("/api/disarm", post(disarm))
        .route("/api/home/calibrate", post(calibrate_home))
        .route("/api/home/restore", post(restore_home))
        .route("/api/stop", post(stop))
        .route("/api/tick", post(tick))
        .route("/api/network", get(network_snapshot))
        .route("/api/swd", get(swd_snapshot))
        .route("/api/client-link", get(client_link))
        .route("/api/network/scan", post(network_scan))
        .route("/api/network/connect", post(network_connect))
        .route(
            "/api/network/profiles/activate",
            post(network_profile_activate),
        )
        .route("/api/network/profiles/delete", post(network_profile_delete))
        .with_state(state)
}

pub async fn serve(
    listener: tokio::net::TcpListener,
    state: Arc<MissionState>,
) -> std::io::Result<()> {
    axum::serve(
        listener,
        router(state).into_make_service_with_connect_info::<SocketAddr>(),
    )
    .with_graceful_shutdown(shutdown_signal())
    .await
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
    let cookie = format!("{SESSION_COOKIE}={token}; HttpOnly; SameSite=Strict; Path=/");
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
    let cookie = format!("{SESSION_COOKIE}=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0");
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
}

async fn tick(
    State(state): State<Arc<MissionState>>,
    headers: HeaderMap,
    Json(request): Json<TickRequest>,
) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    match state
        .tick(Instant::now(), request.throttle, request.steer)
        .await
    {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(error) => api_error(status_for(error), error.message()),
    }
}

async fn network_snapshot(State(state): State<Arc<MissionState>>, headers: HeaderMap) -> Response {
    if !authenticated(&state, &headers).await {
        return api_error(StatusCode::UNAUTHORIZED, "login required");
    }
    Json(network::snapshot().await).into_response()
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
        | ControlError::LeaseExpired => StatusCode::CONFLICT,
        ControlError::OutOfRange => StatusCode::BAD_REQUEST,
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
pub async fn bind(state: Arc<MissionState>, address: SocketAddr) -> std::io::Result<()> {
    let listener = tokio::net::TcpListener::bind(address).await?;
    log::info!("web UI on http://{address}");
    serve(listener, state).await
}
