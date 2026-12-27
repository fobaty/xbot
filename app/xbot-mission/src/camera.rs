//! On-demand CSI camera capture, MJPEG stream and advisory vision.
//!
//! The camera is read-only perception: nothing in this module arms the robot,
//! holds authority, changes a setpoint or touches the Pico link. No child
//! process exists at startup. A stream process starts only when the operator
//! activates streaming (or opens the stream URL) and stops on deactivate or
//! when no viewer remains; a still process runs only for one snapshot request
//! or, when explicitly enabled, a mission warn/error event.

use std::io::ErrorKind;
use std::path::Path;
use std::process::{Output, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex as StdMutex, RwLock as StdRwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use axum::body::Bytes;
use futures_util::stream::{self, Stream};
use serde::{Deserialize, Serialize};
use tokio::io::AsyncReadExt;
use tokio::process::{Child, Command};
use tokio::sync::{broadcast, watch, Mutex};
use zune_jpeg::zune_core::bytestream::ZCursor;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

use crate::config::CameraConfig;
use crate::state::{
    CAMERA_ADVISORY_GRID, CAMERA_ADVISORY_INTERVAL_MS, CAMERA_DARK_LUMA, CAMERA_EVENT_COOLDOWN_MS,
    CAMERA_FPS, CAMERA_HEIGHT, CAMERA_JPEG_QUALITY, CAMERA_MOTION_THRESHOLD,
    CAMERA_SCENE_THRESHOLD, CAMERA_SNAPSHOT_TIMEOUT_MS, CAMERA_STREAM_IDLE_MS, CAMERA_WIDTH,
};

const ERROR_CHARS: usize = 400;
const MAX_FRAME_BYTES: usize = 8 * 1024 * 1024;
const MAX_STILL_BYTES: usize = 16 * 1024 * 1024;
const BROADCAST_FRAMES: usize = 8;
const SIDE_CAR_SUFFIX: &str = ".json";
const SNAPSHOT_PREFIX: &str = "snap-";
const EVENT_PREFIX: &str = "event-";
const SNAPSHOT_SUFFIX: &str = ".jpg";
const ORIENTATION_FILE: &str = ".camera-orientation.json";
const ORIENTATION_TEMP: &str = ".camera-orientation.tmp";

static SNAPSHOT_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Public state of the camera, safe to serialise into the page.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CameraStatus {
    pub enabled: bool,
    pub state: CameraState,
    pub activated: bool,
    pub viewers: usize,
    pub device: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub quality: u8,
    pub rotation: u16,
    /// Whether mission warn/error events may capture snapshots. Default off.
    pub event_snapshots: bool,
    pub directory: Option<String>,
    pub frames: u64,
    pub last_frame_age_ms: Option<u64>,
    pub last_error: Option<String>,
    pub storage_error: Option<String>,
    pub advisory: AdvisoryStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CameraState {
    Disabled,
    Idle,
    Streaming,
    Error,
}

/// Advisory classification of the live stream. It is a frame-difference
/// heuristic for the operator, never an input to any safety or control path.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AdvisoryStatus {
    pub state: VisionState,
    pub advisory_only: bool,
    pub samples: u64,
    pub brightness: Option<f32>,
    pub motion: Option<f32>,
    pub updated_age_ms: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum VisionState {
    Idle,
    Warming,
    Steady,
    Motion,
    SceneChange,
    Dark,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SnapshotInfo {
    pub name: String,
    pub kind: String,
    pub bytes: u64,
    pub created_ms: u64,
    pub event: Option<String>,
}

#[derive(Debug)]
pub enum CameraError {
    Disabled,
    Invalid(String),
    NotFound,
    Unavailable(String),
}

impl std::fmt::Display for CameraError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("camera is disabled in [camera]"),
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
            Self::NotFound => formatter.write_str("snapshot not found"),
        }
    }
}

/// Handle owned by the service. Constructing it never spawns a process or
/// touches the snapshot directory.
pub struct Camera {
    inner: Arc<Inner>,
}

struct Inner {
    /// Runtime that owns capture/advisory work, captured when the camera is
    /// built so events raised on the isolated link runtime never spawn heavy
    /// capture tasks there.
    event_runtime: Option<tokio::runtime::Handle>,
    config: CameraConfig,
    enabled: bool,
    status: StdRwLock<Status>,
    runtime: Mutex<Option<StreamRuntime>>,
    latest: StdRwLock<Option<LatestFrame>>,
    capture_lock: Mutex<()>,
    write_lock: Mutex<()>,
    settings_lock: Mutex<()>,
    frames: AtomicU64,
    last_frame: StdMutex<Option<Instant>>,
    viewers: AtomicUsize,
    last_viewer_at: StdMutex<Option<Instant>>,
    advisory_busy: AtomicBool,
    advisory_last: StdMutex<Option<Instant>>,
    advisory_prev: StdMutex<Option<Vec<f32>>>,
    last_event_at: StdMutex<Option<Instant>>,
}

struct Status {
    state: CameraState,
    activated: bool,
    rotation: u16,
    event_snapshots: bool,
    last_error: Option<String>,
    storage_error: Option<String>,
    advisory_state: VisionState,
    advisory_samples: u64,
    advisory_brightness: Option<f32>,
    advisory_motion: Option<f32>,
    advisory_updated: Option<Instant>,
}

struct LatestFrame {
    bytes: Arc<Vec<u8>>,
    at: Instant,
}

struct StreamRuntime {
    frames: broadcast::Sender<Arc<Vec<u8>>>,
    cancel: watch::Sender<bool>,
    handle: tokio::task::JoinHandle<()>,
}

/// One live stream viewer. Dropping it releases the viewer count so the
/// capture process can stop when nobody is watching.
pub struct StreamSession {
    camera: Arc<Camera>,
    pub receiver: broadcast::Receiver<Arc<Vec<u8>>>,
    pub first: Option<Vec<u8>>,
    released: bool,
}

impl Drop for StreamSession {
    fn drop(&mut self) {
        if self.released {
            return;
        }
        self.released = true;
        self.camera.inner.viewers.fetch_sub(1, Ordering::SeqCst);
        *lock_std(&self.camera.inner.last_viewer_at) = Some(Instant::now());
    }
}

impl Camera {
    /// Builds the handle with no background task. `start` is intentionally
    /// lazy, unlike audio, because a camera process is expensive on the Zero
    /// 2 W and must not run until the operator asks for it.
    pub fn start(config: &CameraConfig) -> Arc<Self> {
        let enabled = config.enabled;
        let state = if enabled {
            CameraState::Idle
        } else {
            CameraState::Disabled
        };
        let (rotation, event_snapshots) = if enabled {
            load_settings(&config.directory, config.rotation)
        } else {
            (config.rotation, false)
        };
        Arc::new(Self {
            inner: Arc::new(Inner {
                event_runtime: tokio::runtime::Handle::try_current().ok(),
                config: config.clone(),
                enabled,
                status: StdRwLock::new(Status {
                    state,
                    activated: false,
                    rotation,
                    event_snapshots,
                    last_error: None,
                    storage_error: None,
                    advisory_state: VisionState::Idle,
                    advisory_samples: 0,
                    advisory_brightness: None,
                    advisory_motion: None,
                    advisory_updated: None,
                }),
                runtime: Mutex::new(None),
                latest: StdRwLock::new(None),
                capture_lock: Mutex::new(()),
                write_lock: Mutex::new(()),
                settings_lock: Mutex::new(()),
                frames: AtomicU64::new(0),
                last_frame: StdMutex::new(None),
                viewers: AtomicUsize::new(0),
                last_viewer_at: StdMutex::new(None),
                advisory_busy: AtomicBool::new(false),
                advisory_last: StdMutex::new(None),
                advisory_prev: StdMutex::new(None),
                last_event_at: StdMutex::new(None),
            }),
        })
    }

    pub fn disabled() -> Arc<Self> {
        Self::start(&CameraConfig::default())
    }

    pub fn status(&self) -> CameraStatus {
        let inner = &self.inner;
        let now = Instant::now();
        let status = read_std(&inner.status);
        let last_frame = *lock_std(&inner.last_frame);
        let advisory = AdvisoryStatus {
            state: status.advisory_state,
            advisory_only: true,
            samples: status.advisory_samples,
            brightness: status.advisory_brightness,
            motion: status.advisory_motion,
            updated_age_ms: status
                .advisory_updated
                .map(|at| now.saturating_duration_since(at).as_millis() as u64),
        };
        CameraStatus {
            enabled: inner.enabled,
            state: status.state,
            activated: status.activated,
            viewers: inner.viewers.load(Ordering::SeqCst),
            device: inner.config.device.clone(),
            width: CAMERA_WIDTH,
            height: CAMERA_HEIGHT,
            fps: CAMERA_FPS,
            quality: CAMERA_JPEG_QUALITY,
            rotation: status.rotation,
            event_snapshots: status.event_snapshots,
            directory: inner
                .enabled
                .then(|| inner.config.directory.display().to_string()),
            frames: inner.frames.load(Ordering::Relaxed),
            last_frame_age_ms: last_frame
                .map(|at| now.saturating_duration_since(at).as_millis() as u64),
            last_error: status.last_error.clone(),
            storage_error: status.storage_error.clone(),
            advisory,
        }
    }

    /// Starts the live MJPEG process for an explicit operator activation.
    pub async fn activate(self: &Arc<Self>) -> Result<CameraStatus, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        write_std(&self.inner.status).activated = true;
        if let Err(error) = self.ensure_runtime().await {
            let mut status = write_std(&self.inner.status);
            status.activated = false;
            return Err(error);
        }
        Ok(self.status())
    }

    /// Stops the live process and clears the explicit activation.
    pub async fn deactivate(self: &Arc<Self>) -> Result<CameraStatus, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        write_std(&self.inner.status).activated = false;
        self.stop_runtime().await;
        Ok(self.status())
    }

    /// Sets the capture rotation to 0 or 180 degrees and persists the choice
    /// next to the snapshots. An active stream is restarted so the new
    /// orientation applies immediately; no capture process runs otherwise.
    pub async fn set_rotation(
        self: &Arc<Self>,
        rotation: u16,
    ) -> Result<CameraStatus, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        if !matches!(rotation, 0 | 180) {
            return Err(CameraError::Invalid(
                "rotation must be 0 or 180 degrees".to_owned(),
            ));
        }
        let _settings = self.inner.settings_lock.lock().await;
        let (current, event_snapshots) = {
            let status = read_std(&self.inner.status);
            (status.rotation, status.event_snapshots)
        };
        if current == rotation {
            return Ok(self.status());
        }
        persist_settings(
            &self.inner.config.directory,
            CameraSettings {
                rotation,
                event_snapshots,
            },
        )
        .await
        .map_err(|error| {
            CameraError::Unavailable(format!("cannot save camera orientation: {error}"))
        })?;
        let was_active = {
            let mut status = write_std(&self.inner.status);
            status.rotation = rotation;
            status.activated
        };
        if self.is_stream_running().await {
            self.stop_runtime().await;
            if was_active {
                write_std(&self.inner.status).activated = true;
                if let Err(error) = self.ensure_runtime().await {
                    let mut status = write_std(&self.inner.status);
                    status.activated = false;
                    return Err(error);
                }
            }
        }
        Ok(self.status())
    }

    /// Enables or disables automatic event snapshots and persists the choice
    /// next to the orientation. Off by default: events never capture until
    /// the operator opts in.
    pub async fn set_event_snapshots(
        self: &Arc<Self>,
        enabled: bool,
    ) -> Result<CameraStatus, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        let _settings = self.inner.settings_lock.lock().await;
        let (rotation, current) = {
            let status = read_std(&self.inner.status);
            (status.rotation, status.event_snapshots)
        };
        if current == enabled {
            return Ok(self.status());
        }
        persist_settings(
            &self.inner.config.directory,
            CameraSettings {
                rotation,
                event_snapshots: enabled,
            },
        )
        .await
        .map_err(|error| {
            CameraError::Unavailable(format!("cannot save camera event setting: {error}"))
        })?;
        write_std(&self.inner.status).event_snapshots = enabled;
        Ok(self.status())
    }

    /// Subscribes one viewer to the live MJPEG stream. This lazily starts the
    /// capture process if needed; the returned session holds the viewer slot
    /// until dropped.
    pub async fn subscribe(self: &Arc<Self>) -> Result<StreamSession, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        let frames = self.ensure_runtime().await?;
        let receiver = frames.subscribe();
        let first = read_std(&self.inner.latest)
            .as_ref()
            .map(|frame| frame.bytes.as_ref().clone());
        self.inner.viewers.fetch_add(1, Ordering::SeqCst);
        *lock_std(&self.inner.last_viewer_at) = Some(Instant::now());
        Ok(StreamSession {
            camera: self.clone(),
            receiver,
            first,
            released: false,
        })
    }

    /// Builds the multipart/x-mixed-replace body for one viewer.
    pub fn stream_body(
        session: StreamSession,
    ) -> impl Stream<Item = Result<Bytes, std::convert::Infallible>> {
        stream::unfold(session, |mut session| async move {
            if let Some(first) = session.first.take() {
                return Some((Ok(part(&first)), session));
            }
            loop {
                match session.receiver.recv().await {
                    Ok(frame) => return Some((Ok(part(&frame)), session)),
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => return None,
                }
            }
        })
    }

    async fn ensure_runtime(
        self: &Arc<Self>,
    ) -> Result<broadcast::Sender<Arc<Vec<u8>>>, CameraError> {
        let mut runtime = self.inner.runtime.lock().await;
        if let Some(active) = runtime.as_ref() {
            if !active.handle.is_finished() {
                return Ok(active.frames.clone());
            }
            *runtime = None;
        }
        match spawn_stream(&self.inner).await {
            Ok((child, frames, cancel)) => {
                let handle = tokio::spawn(supervise_stream(
                    self.inner.clone(),
                    child,
                    cancel.subscribe(),
                    frames.clone(),
                ));
                *runtime = Some(StreamRuntime {
                    frames: frames.clone(),
                    cancel,
                    handle,
                });
                Ok(frames)
            }
            Err(message) => {
                let mut status = write_std(&self.inner.status);
                status.state = CameraState::Error;
                status.last_error = Some(message.clone());
                Err(CameraError::Unavailable(message))
            }
        }
    }

    async fn stop_runtime(&self) {
        let runtime = self.inner.runtime.lock().await.take();
        if let Some(runtime) = runtime {
            let _ = runtime.cancel.send(true);
            let mut handle = runtime.handle;
            if tokio::time::timeout(Duration::from_secs(2), &mut handle)
                .await
                .is_err()
            {
                handle.abort();
            }
        }
        *write_std(&self.inner.latest) = None;
        *lock_std(&self.inner.last_frame) = None;
        let mut status = write_std(&self.inner.status);
        status.activated = false;
        if self.inner.enabled {
            status.state = CameraState::Idle;
        }
    }

    async fn is_stream_running(&self) -> bool {
        let runtime = self.inner.runtime.lock().await;
        runtime
            .as_ref()
            .is_some_and(|active| !active.handle.is_finished())
    }

    /// Captures one still JPEG. With an active stream the newest live frame is
    /// reused, avoiding a second libcamera process competing for the device.
    async fn capture_bytes(&self) -> Result<Vec<u8>, CameraError> {
        if self.is_stream_running().await {
            return self.wait_latest().await;
        }
        let _guard = self.inner.capture_lock.lock().await;
        if self.is_stream_running().await {
            return self.wait_latest().await;
        }
        let rotation = read_std(&self.inner.status).rotation;
        run_still(&self.inner.config, rotation).await
    }

    async fn wait_latest(&self) -> Result<Vec<u8>, CameraError> {
        let limit = Duration::from_millis(CAMERA_SNAPSHOT_TIMEOUT_MS.min(2_000));
        let deadline = Instant::now() + limit;
        loop {
            if let Some(frame) = read_std(&self.inner.latest).as_ref() {
                if frame.at.elapsed() < Duration::from_secs(5) {
                    return Ok(frame.bytes.as_ref().clone());
                }
            }
            if Instant::now() >= deadline {
                return Err(CameraError::Unavailable(
                    "live stream is active but has not delivered a frame yet".to_owned(),
                ));
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    }

    /// Takes a manual snapshot, saves it under the quota and returns its info.
    pub async fn snapshot(self: &Arc<Self>) -> Result<SnapshotInfo, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        let bytes = self.capture_bytes().await?;
        submit_advisory(&self.inner, Arc::new(bytes.clone()));
        self.save_snapshot(&bytes, "snapshot", None).await
    }

    /// Triggered by the mission event path on warn/error events. It never
    /// blocks the state lock; failures are logged and reported in status.
    pub fn on_event(self: &Arc<Self>, level: &str, text: &str) {
        if !self.inner.enabled || !matches!(level, "warn" | "error") {
            return;
        }
        if !read_std(&self.inner.status).event_snapshots {
            return;
        }
        let now = Instant::now();
        {
            let mut last = lock_std(&self.inner.last_event_at);
            if last.is_some_and(|at| {
                now.saturating_duration_since(at) < Duration::from_millis(CAMERA_EVENT_COOLDOWN_MS)
            }) {
                return;
            }
            *last = Some(now);
        }
        let Some(handle) = self
            .inner
            .event_runtime
            .clone()
            .or_else(|| tokio::runtime::Handle::try_current().ok())
        else {
            return;
        };
        let camera = self.clone();
        let event = format!("{level}: {text}");
        handle.spawn(async move {
            match camera.capture_bytes().await {
                Ok(bytes) => {
                    if let Err(error) = camera.save_snapshot(&bytes, "event", Some(&event)).await {
                        log::warn!("camera event snapshot failed: {error}");
                    }
                }
                Err(error) => log::warn!("camera event capture failed: {error}"),
            }
        });
    }

    async fn save_snapshot(
        &self,
        bytes: &[u8],
        kind: &str,
        event: Option<&str>,
    ) -> Result<SnapshotInfo, CameraError> {
        let _guard = self.inner.write_lock.lock().await;
        let directory = &self.inner.config.directory;
        if let Err(error) = tokio::fs::create_dir_all(directory).await {
            let message = format!("cannot create {}: {error}", directory.display());
            write_std(&self.inner.status).storage_error = Some(message.clone());
            return Err(CameraError::Unavailable(message));
        }
        let created_ms = now_millis();
        let seq = SNAPSHOT_COUNTER.fetch_add(1, Ordering::Relaxed) + 1;
        let prefix = if kind == "event" {
            EVENT_PREFIX
        } else {
            SNAPSHOT_PREFIX
        };
        let name = format!("{prefix}{created_ms}-{seq}{SNAPSHOT_SUFFIX}");
        let path = directory.join(&name);
        if let Err(error) = tokio::fs::write(&path, bytes).await {
            let message = format!("cannot save {name}: {error}");
            write_std(&self.inner.status).storage_error = Some(message.clone());
            return Err(CameraError::Unavailable(message));
        }
        if let Some(event) = event {
            let sidecar = SideCar {
                event: event.to_owned(),
            };
            if let Ok(json) = serde_json::to_vec(&sidecar) {
                let sidecar_path = directory.join(format!("{name}{SIDE_CAR_SUFFIX}"));
                if let Err(error) = tokio::fs::write(&sidecar_path, json).await {
                    log::warn!("cannot save snapshot event text for {name}: {error}");
                }
            }
        }
        let max_bytes = self.inner.config.max_total_mb.saturating_mul(1024 * 1024);
        if let Err(error) = prune_snapshots(directory, self.inner.config.max_files, max_bytes).await
        {
            log::warn!("cannot prune camera snapshots: {error}");
        }
        write_std(&self.inner.status).storage_error = None;
        Ok(SnapshotInfo {
            name,
            kind: kind.to_owned(),
            bytes: bytes.len() as u64,
            created_ms,
            event: event.map(str::to_owned),
        })
    }

    pub async fn list_snapshots(&self) -> Result<Vec<SnapshotInfo>, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        let directory = self.inner.config.directory.clone();
        tokio::task::spawn_blocking(move || list_snapshots_in(&directory))
            .await
            .map_err(|error| {
                CameraError::Unavailable(format!("snapshot list task failed: {error}"))
            })?
            .map_err(|error| CameraError::Unavailable(format!("cannot list snapshots: {error}")))
    }

    pub async fn read_snapshot(&self, name: &str) -> Result<Vec<u8>, CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        if !valid_snapshot_name(name) {
            return Err(CameraError::Invalid("invalid snapshot name".to_owned()));
        }
        match tokio::fs::read(self.inner.config.directory.join(name)).await {
            Ok(bytes) => Ok(bytes),
            Err(error) if error.kind() == ErrorKind::NotFound => Err(CameraError::NotFound),
            Err(error) => Err(CameraError::Unavailable(format!(
                "cannot read {name}: {error}"
            ))),
        }
    }

    pub async fn delete_snapshot(&self, name: &str) -> Result<(), CameraError> {
        if !self.inner.enabled {
            return Err(CameraError::Disabled);
        }
        if !valid_snapshot_name(name) {
            return Err(CameraError::Invalid("invalid snapshot name".to_owned()));
        }
        let _guard = self.inner.write_lock.lock().await;
        let directory = &self.inner.config.directory;
        match tokio::fs::remove_file(directory.join(name)).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => return Err(CameraError::NotFound),
            Err(error) => {
                return Err(CameraError::Unavailable(format!(
                    "cannot delete {name}: {error}"
                )))
            }
        }
        match tokio::fs::remove_file(directory.join(format!("{name}{SIDE_CAR_SUFFIX}"))).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => log::warn!("cannot remove snapshot event text for {name}: {error}"),
        }
        Ok(())
    }
}

#[derive(Serialize, Deserialize)]
struct SideCar {
    event: String,
}

fn part(frame: &[u8]) -> Bytes {
    let header = format!(
        "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n",
        frame.len()
    );
    let mut bytes = Vec::with_capacity(header.len() + frame.len() + 2);
    bytes.extend_from_slice(header.as_bytes());
    bytes.extend_from_slice(frame);
    bytes.extend_from_slice(b"\r\n");
    Bytes::from(bytes)
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
struct CameraSettings {
    rotation: u16,
    /// Older files contain only `rotation`; a missing flag keeps events off.
    #[serde(default)]
    event_snapshots: bool,
}

impl CameraSettings {
    fn valid(self) -> bool {
        matches!(self.rotation, 0 | 180)
    }
}

fn load_settings(directory: &Path, fallback: u16) -> (u16, bool) {
    let path = directory.join(ORIENTATION_FILE);
    let bytes = match std::fs::read(&path) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == ErrorKind::NotFound => return (fallback, false),
        Err(error) => {
            log::warn!(
                "cannot read {}: {error}; using rotation {fallback}",
                path.display()
            );
            return (fallback, false);
        }
    };
    match serde_json::from_slice::<CameraSettings>(&bytes) {
        Ok(settings) if settings.valid() => (settings.rotation, settings.event_snapshots),
        Ok(settings) => {
            log::warn!(
                "ignoring invalid camera rotation {} in {}",
                settings.rotation,
                path.display()
            );
            (fallback, false)
        }
        Err(error) => {
            log::warn!("ignoring invalid {}: {error}", path.display());
            (fallback, false)
        }
    }
}

#[cfg(test)]
fn load_rotation(directory: &Path, fallback: u16) -> u16 {
    load_settings(directory, fallback).0
}

async fn persist_settings(directory: &Path, settings: CameraSettings) -> std::io::Result<()> {
    tokio::fs::create_dir_all(directory).await?;
    let body = serde_json::to_vec(&settings).map_err(std::io::Error::other)?;
    let temp = directory.join(ORIENTATION_TEMP);
    tokio::fs::write(&temp, body).await?;
    tokio::fs::rename(&temp, directory.join(ORIENTATION_FILE)).await
}

async fn spawn_stream(
    inner: &Inner,
) -> Result<(Child, broadcast::Sender<Arc<Vec<u8>>>, watch::Sender<bool>), String> {
    let config = &inner.config;
    let rotation = read_std(&inner.status).rotation;
    let mut command = Command::new(&config.video_command);
    command
        .arg("--camera")
        .arg(&config.device)
        .arg("--width")
        .arg(CAMERA_WIDTH.to_string())
        .arg("--height")
        .arg(CAMERA_HEIGHT.to_string())
        .arg("--framerate")
        .arg(CAMERA_FPS.to_string())
        .arg("--codec")
        .arg("mjpeg")
        .arg("--quality")
        .arg(CAMERA_JPEG_QUALITY.to_string())
        .arg("--nopreview");
    if rotation == 180 {
        command.arg("--rotation").arg("180");
    }
    command
        .arg("--timeout")
        .arg("0")
        .arg("--inline")
        .arg("--output")
        .arg("-")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    let child = command
        .spawn()
        .map_err(|error| format!("cannot start {}: {error}", config.video_command))?;
    let (frames, _) = broadcast::channel(BROADCAST_FRAMES);
    let (cancel, _) = watch::channel(false);
    {
        let mut status = write_std(&inner.status);
        status.state = CameraState::Streaming;
        status.last_error = None;
        status.advisory_state = VisionState::Idle;
        status.advisory_samples = 0;
        status.advisory_brightness = None;
        status.advisory_motion = None;
        status.advisory_updated = None;
    }
    *lock_std(&inner.advisory_prev) = None;
    *lock_std(&inner.advisory_last) = None;
    // The idle grace starts when the process starts, not before; activation
    // returns before the browser opens the stream URL.
    *lock_std(&inner.last_viewer_at) = Some(Instant::now());
    Ok((child, frames, cancel))
}

async fn supervise_stream(
    inner: Arc<Inner>,
    mut child: Child,
    mut cancel: watch::Receiver<bool>,
    frames: broadcast::Sender<Arc<Vec<u8>>>,
) {
    let mut stdout = child.stdout.take();
    let stderr_tail = Arc::new(StdMutex::new(String::new()));
    if let Some(stderr) = child.stderr.take() {
        tokio::spawn(drain_stderr(stderr, stderr_tail.clone()));
    }
    let mut framer = JpegFramer::default();
    let mut buffer = vec![0u8; 16 * 1024];
    let mut tick = tokio::time::interval(Duration::from_millis(500));
    let idle = Duration::from_millis(CAMERA_STREAM_IDLE_MS);
    let mut cancelled = false;
    loop {
        tokio::select! {
            changed = cancel.changed() => {
                if changed.is_ok() && *cancel.borrow() {
                    cancelled = true;
                    break;
                }
            }
            _ = tick.tick() => {
                let viewers = inner.viewers.load(Ordering::SeqCst);
                if viewers == 0 {
                    let idle_for = lock_std(&inner.last_viewer_at)
                        .is_none_or(|at| at.elapsed() >= idle);
                    if idle_for {
                        cancelled = true;
                        break;
                    }
                }
            }
            read = async {
                match stdout.as_mut() {
                    Some(out) => out.read(&mut buffer).await,
                    None => Ok(0),
                }
            } => {
                match read {
                    Ok(0) => break,
                    Ok(n) => {
                        for frame in framer.push(&buffer[..n]) {
                            on_stream_frame(&inner, &frames, frame);
                        }
                    }
                    Err(error) => {
                        write_std(&inner.status).last_error = Some(format!("stream read failed: {error}"));
                        break;
                    }
                }
            }
        }
    }
    let _ = child.kill().await;
    let status = child.wait().await;
    let tail = lock_std(&stderr_tail).trim().to_owned();
    *write_std(&inner.latest) = None;
    *lock_std(&inner.last_frame) = None;
    let mut status_guard = write_std(&inner.status);
    if cancelled {
        status_guard.activated = false;
        status_guard.state = CameraState::Idle;
    } else {
        status_guard.state = CameraState::Error;
        let exit = match status {
            Ok(status) => status
                .code()
                .map_or_else(|| "signal".to_owned(), |code| code.to_string()),
            Err(error) => error.to_string(),
        };
        let message = if tail.is_empty() {
            format!("capture process exited with status {exit}")
        } else {
            truncate(format!("capture process exited with status {exit}: {tail}"))
        };
        status_guard.last_error = Some(message);
    }
}

fn on_stream_frame(inner: &Arc<Inner>, frames: &broadcast::Sender<Arc<Vec<u8>>>, bytes: Vec<u8>) {
    let frame = Arc::new(bytes);
    *write_std(&inner.latest) = Some(LatestFrame {
        bytes: frame.clone(),
        at: Instant::now(),
    });
    *lock_std(&inner.last_frame) = Some(Instant::now());
    let count = inner.frames.fetch_add(1, Ordering::Relaxed) + 1;
    if count == 1 {
        let mut status = write_std(&inner.status);
        status.last_error = None;
    }
    let _ = frames.send(frame.clone());
    submit_advisory(inner, frame);
}

async fn drain_stderr(mut stderr: tokio::process::ChildStderr, tail: Arc<StdMutex<String>>) {
    let mut buffer = [0u8; 1024];
    loop {
        match stderr.read(&mut buffer).await {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                let text = String::from_utf8_lossy(&buffer[..n]);
                let mut tail = lock_std(&tail);
                tail.push_str(&text);
                if tail.len() > ERROR_CHARS * 2 {
                    let keep_from = tail.len() - ERROR_CHARS;
                    let _ = tail.drain(..keep_from);
                }
            }
        }
    }
}

async fn run_still(config: &CameraConfig, rotation: u16) -> Result<Vec<u8>, CameraError> {
    let mut command = Command::new(&config.still_command);
    command
        .arg("--camera")
        .arg(&config.device)
        .arg("--width")
        .arg(CAMERA_WIDTH.to_string())
        .arg("--height")
        .arg(CAMERA_HEIGHT.to_string())
        .arg("--quality")
        .arg(CAMERA_JPEG_QUALITY.to_string())
        .arg("--nopreview");
    if rotation == 180 {
        command.arg("--rotation").arg("180");
    }
    command
        .arg("--timeout")
        .arg("100")
        .arg("--output")
        .arg("-")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    let child = command.spawn().map_err(|error| {
        CameraError::Unavailable(format!("cannot start {}: {error}", config.still_command))
    })?;
    let output = tokio::time::timeout(
        Duration::from_millis(CAMERA_SNAPSHOT_TIMEOUT_MS),
        child.wait_with_output(),
    )
    .await
    .map_err(|_| CameraError::Unavailable("snapshot capture timed out".to_owned()))?
    .map_err(|error| CameraError::Unavailable(format!("snapshot capture failed: {error}")))?;
    finish_still(output)
}

fn finish_still(output: Output) -> Result<Vec<u8>, CameraError> {
    if !output.status.success() {
        let tail = String::from_utf8_lossy(&output.stderr);
        let tail = truncate(tail.trim().to_owned());
        return Err(CameraError::Unavailable(if tail.is_empty() {
            format!("snapshot capture exited with status {}", output.status)
        } else {
            format!(
                "snapshot capture exited with status {}: {tail}",
                output.status
            )
        }));
    }
    let bytes = output.stdout;
    if bytes.len() < 4 || bytes[..2] != [0xFF, 0xD8] || bytes[bytes.len() - 2..] != [0xFF, 0xD9] {
        return Err(CameraError::Unavailable(
            "snapshot capture did not return a JPEG".to_owned(),
        ));
    }
    if bytes.len() > MAX_STILL_BYTES {
        return Err(CameraError::Unavailable(format!(
            "snapshot JPEG is too large ({} bytes)",
            bytes.len()
        )));
    }
    Ok(bytes)
}

// ----------------------------------------------------------- advisory vision

struct AdvisorySample {
    cells: Vec<f32>,
    brightness: f32,
}

fn submit_advisory(inner: &Arc<Inner>, bytes: Arc<Vec<u8>>) {
    let interval = Duration::from_millis(CAMERA_ADVISORY_INTERVAL_MS);
    {
        let mut last = lock_std(&inner.advisory_last);
        if last.is_some_and(|at| at.elapsed() < interval) {
            return;
        }
        *last = Some(Instant::now());
    }
    if inner.advisory_busy.swap(true, Ordering::SeqCst) {
        return;
    }
    let Some(handle) = inner
        .event_runtime
        .clone()
        .or_else(|| tokio::runtime::Handle::try_current().ok())
    else {
        inner.advisory_busy.store(false, Ordering::SeqCst);
        return;
    };
    let inner = inner.clone();
    handle.spawn_blocking(move || {
        match analyze_jpeg(&bytes, CAMERA_ADVISORY_GRID) {
            Ok(sample) => apply_advisory(&inner, sample),
            Err(error) => log::debug!("camera advisory decode skipped: {error}"),
        }
        inner.advisory_busy.store(false, Ordering::SeqCst);
    });
}

fn analyze_jpeg(bytes: &[u8], grid: usize) -> Result<AdvisorySample, String> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGBA);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(bytes), options);
    decoder
        .decode_headers()
        .map_err(|error| format!("{error:?}"))?;
    let info = decoder
        .info()
        .ok_or_else(|| "missing JPEG header".to_owned())?;
    let width = usize::from(info.width);
    let height = usize::from(info.height);
    if width == 0 || height == 0 || width * height > 4096 * 4096 {
        return Err(format!("unsupported JPEG geometry {width}x{height}"));
    }
    let pixels = decoder.decode().map_err(|error| format!("{error:?}"))?;
    let needed = width * height * 4;
    if pixels.len() < needed {
        return Err(format!(
            "decoded {} bytes, expected at least {needed}",
            pixels.len()
        ));
    }
    let mut cells = vec![0.0f32; grid * grid];
    for gy in 0..grid {
        let y0 = (gy * height) / grid;
        let y0 = y0.min(height - 1);
        let y1 = (((gy + 1) * height) / grid).max(y0 + 1).min(height);
        for gx in 0..grid {
            let x0 = (gx * width) / grid;
            let x0 = x0.min(width - 1);
            let x1 = (((gx + 1) * width) / grid).max(x0 + 1).min(width);
            let mut sum = 0.0f32;
            let mut count = 0u32;
            for y in y0..y1 {
                for x in x0..x1 {
                    let index = (y * width + x) * 4;
                    let luma = 0.299 * f32::from(pixels[index])
                        + 0.587 * f32::from(pixels[index + 1])
                        + 0.114 * f32::from(pixels[index + 2]);
                    sum += luma;
                    count += 1;
                }
            }
            cells[gy * grid + gx] = if count > 0 { sum / count as f32 } else { 0.0 };
        }
    }
    let brightness = cells.iter().sum::<f32>() / cells.len().max(1) as f32;
    Ok(AdvisorySample { cells, brightness })
}

fn apply_advisory(inner: &Inner, sample: AdvisorySample) {
    let motion = {
        let mut previous = lock_std(&inner.advisory_prev);
        let motion = previous.as_ref().and_then(|prev| {
            if prev.len() != sample.cells.len() || prev.is_empty() {
                return None;
            }
            let diff = prev
                .iter()
                .zip(sample.cells.iter())
                .map(|(a, b)| (a - b).abs())
                .sum::<f32>()
                / prev.len() as f32;
            Some(diff)
        });
        *previous = Some(sample.cells);
        motion
    };
    let state = if sample.brightness < CAMERA_DARK_LUMA {
        VisionState::Dark
    } else {
        match motion {
            None => VisionState::Warming,
            Some(value) if value >= CAMERA_SCENE_THRESHOLD => VisionState::SceneChange,
            Some(value) if value >= CAMERA_MOTION_THRESHOLD => VisionState::Motion,
            Some(_) => VisionState::Steady,
        }
    };
    let mut status = write_std(&inner.status);
    status.advisory_state = state;
    status.advisory_samples += 1;
    status.advisory_brightness = Some(round2(sample.brightness));
    status.advisory_motion = motion.map(round2);
    status.advisory_updated = Some(Instant::now());
}

fn round2(value: f32) -> f32 {
    (value * 100.0).round() / 100.0
}

// --------------------------------------------------------- snapshot storage

fn valid_snapshot_name(name: &str) -> bool {
    (name.starts_with(SNAPSHOT_PREFIX) || name.starts_with(EVENT_PREFIX))
        && name.ends_with(SNAPSHOT_SUFFIX)
        && !name.contains("..")
        && name
            .chars()
            .all(|ch| ch.is_ascii_alphanumeric() || ch == '-' || ch == '.')
}

fn snapshot_created_ms(name: &str) -> u64 {
    name.trim_start_matches(SNAPSHOT_PREFIX)
        .trim_start_matches(EVENT_PREFIX)
        .split('-')
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0)
}

fn list_snapshots_in(directory: &Path) -> std::io::Result<Vec<SnapshotInfo>> {
    let mut entries = Vec::new();
    let read_dir = match std::fs::read_dir(directory) {
        Ok(read_dir) => read_dir,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(Vec::new()),
        Err(error) => return Err(error),
    };
    for entry in read_dir {
        let entry = entry?;
        if !entry.file_type()?.is_file() {
            continue;
        }
        let Some(name) = entry.file_name().to_str().map(str::to_owned) else {
            continue;
        };
        if !valid_snapshot_name(&name) {
            continue;
        }
        let bytes = entry.metadata().map(|meta| meta.len()).unwrap_or(0);
        let created_ms = snapshot_created_ms(&name);
        let kind = if name.starts_with(EVENT_PREFIX) {
            "event"
        } else {
            "snapshot"
        };
        let sidecar = directory.join(format!("{name}{SIDE_CAR_SUFFIX}"));
        let event = std::fs::read(sidecar)
            .ok()
            .and_then(|bytes| serde_json::from_slice::<SideCar>(&bytes).ok())
            .map(|sidecar| sidecar.event);
        entries.push(SnapshotInfo {
            name,
            kind: kind.to_owned(),
            bytes,
            created_ms,
            event,
        });
    }
    entries.sort_by(|a, b| {
        b.created_ms
            .cmp(&a.created_ms)
            .then_with(|| b.name.cmp(&a.name))
    });
    Ok(entries)
}

async fn prune_snapshots(directory: &Path, max_files: u32, max_bytes: u64) -> std::io::Result<()> {
    let mut snapshots = list_snapshots_in(directory)?;
    snapshots.sort_by(|a, b| {
        a.created_ms
            .cmp(&b.created_ms)
            .then_with(|| a.name.cmp(&b.name))
    });
    let mut files = snapshots.len();
    let mut bytes: u64 = snapshots.iter().map(|snapshot| snapshot.bytes).sum();
    for snapshot in snapshots {
        if files <= max_files as usize && bytes <= max_bytes {
            break;
        }
        let path = directory.join(&snapshot.name);
        match tokio::fs::remove_file(&path).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        let _ =
            tokio::fs::remove_file(directory.join(format!("{}{SIDE_CAR_SUFFIX}", snapshot.name)))
                .await;
        files = files.saturating_sub(1);
        bytes = bytes.saturating_sub(snapshot.bytes);
    }
    Ok(())
}

// ----------------------------------------------------------------- framing

#[derive(Default)]
struct JpegFramer {
    buffer: Vec<u8>,
}

impl JpegFramer {
    fn push(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        self.buffer.extend_from_slice(data);
        let mut frames = Vec::new();
        loop {
            let Some(start) = find_marker(&self.buffer, 0, [0xFF, 0xD8]) else {
                let keep_last = self.buffer.last() == Some(&0xFF);
                self.buffer.clear();
                if keep_last {
                    self.buffer.push(0xFF);
                }
                break;
            };
            if start > 0 {
                self.buffer.drain(..start);
            }
            let Some(end) = find_marker(&self.buffer, 2, [0xFF, 0xD9]) else {
                if self.buffer.len() > MAX_FRAME_BYTES {
                    self.buffer.clear();
                }
                break;
            };
            let frame: Vec<u8> = self.buffer.drain(..end + 2).collect();
            frames.push(frame);
        }
        frames
    }
}

fn find_marker(buffer: &[u8], from: usize, marker: [u8; 2]) -> Option<usize> {
    if buffer.len() < 2 || from >= buffer.len() - 1 {
        return None;
    }
    (from..buffer.len() - 1)
        .find(|&index| buffer[index] == marker[0] && buffer[index + 1] == marker[1])
}

// ---------------------------------------------------------------- utilities

fn read_std<T>(lock: &StdRwLock<T>) -> std::sync::RwLockReadGuard<'_, T> {
    lock.read().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn write_std<T>(lock: &StdRwLock<T>) -> std::sync::RwLockWriteGuard<'_, T> {
    lock.write()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn lock_std<T>(lock: &StdMutex<T>) -> std::sync::MutexGuard<'_, T> {
    lock.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn now_millis() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_millis() as u64)
        .unwrap_or(0)
}

fn truncate(text: String) -> String {
    if text.chars().count() <= ERROR_CHARS {
        return text;
    }
    text.chars().take(ERROR_CHARS).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;
    use std::path::PathBuf;

    // 32x24 JPEG generated from a two-tone grey/ochre image.
    const FIXTURE_TEXT: &str = "
/9j/4AAQSkZJRgABAQAASABIAAD/4QCARXhpZgAATU0AKgAAAAgABAEaAAUAAAABAAAAPgEbAAUAAAABAAAARgEoAAMAAAAB\
AAIAAIdpAAQAAAABAAAATgAAAAAAAABIAAAAAQAAAEgAAAABAAOgAQADAAAAAQABAACgAgAEAAAAAQAAACCgAwAEAAAAAQAA\
ABgAAAAA/+0AOFBob3Rvc2hvcCAzLjAAOEJJTQQEAAAAAAAAOEJJTQQlAAAAAAAQ1B2M2Y8AsgTpgAmY7PhCfv/AABEIABgA\
IAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAACAQMDAgQDBQUEBAAAAX0BAgMABBEF\
EiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZGiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdo\
aWpzdHV2d3h5eoOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp\
6vHy8/T19vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAABAncAAQIDEQQF\
ITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZn\
aGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo\
6ery8/T19vf4+fr/2wBDAAICAgICAgMCAgMFAwMDBQYFBQUFBggGBgYGBggKCAgICAgICgoKCgoKCgoMDAwMDAwODg4ODg8P\
Dw8PDw8PDw//2wBDAQICAgQEBAcEBAcQCwkLEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQ\
EBAQEBD/3QAEAAL/2gAMAwEAAhEDEQA/APl+iiivcPHPqyiiiv5DP6kP/9D5fooor3Dxz6sooor+Qz+pD//Z";

    fn fixture_jpeg() -> Vec<u8> {
        // Decode the embedded fixture without adding a base64 crate.
        let mut bytes = Vec::new();
        let table = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let clean: Vec<u8> = FIXTURE_TEXT
            .bytes()
            .filter(|b| !b.is_ascii_whitespace())
            .collect();
        let mut buffer = 0u32;
        let mut bits = 0u32;
        for byte in clean {
            if byte == b'=' {
                break;
            }
            let Some(value) = table.iter().position(|&c| c == byte) else {
                continue;
            };
            buffer = (buffer << 6) | value as u32;
            bits += 6;
            if bits >= 8 {
                bits -= 8;
                bytes.push((buffer >> bits) as u8);
            }
        }
        bytes
    }

    fn scratch(name: &str) -> PathBuf {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("camera-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("scratch directory");
        path
    }

    fn script(directory: &Path, name: &str, body: &str) -> String {
        let path = directory.join(name);
        std::fs::write(&path, format!("#!/bin/sh\n{body}\n")).expect("write script");
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755))
            .expect("chmod script");
        path.display().to_string()
    }

    fn config(directory: &Path, still: &str, video: &str) -> CameraConfig {
        CameraConfig {
            enabled: true,
            device: "0".to_owned(),
            still_command: still.to_owned(),
            video_command: video.to_owned(),
            directory: directory.to_path_buf(),
            rotation: 0,
            max_files: 8,
            max_total_mb: 4,
        }
    }

    #[test]
    fn the_fixture_is_a_real_jpeg_with_expected_geometry() {
        let bytes = fixture_jpeg();
        assert_eq!(&bytes[..2], &[0xFF, 0xD8]);
        assert_eq!(&bytes[bytes.len() - 2..], &[0xFF, 0xD9]);
        let sample = analyze_jpeg(&bytes, 8).expect("decode fixture");
        assert_eq!(sample.cells.len(), 64);
        assert!(sample.brightness > 0.0);
    }

    #[test]
    fn framing_splits_chunked_streams_and_drops_noise() {
        let jpeg = fixture_jpeg();
        let mut framer = JpegFramer::default();
        assert!(framer.push(b"noise-before").is_empty());
        let split = jpeg.len() / 2;
        assert!(framer.push(&jpeg[..split]).is_empty());
        let frames = framer.push(&jpeg[split..]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0], jpeg);
        let two = [jpeg.clone(), jpeg.clone()].concat();
        assert_eq!(framer.push(&two).len(), 2);
    }

    #[tokio::test]
    async fn construction_is_lazy_and_disabled_reports_errors() {
        let directory = scratch("lazy");
        let marker = directory.join("started");
        let still = script(
            &directory,
            "still.sh",
            &format!("touch '{}'", marker.display()),
        );
        let camera = Camera::start(&config(&directory, &still, &still));
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(!marker.exists());
        let status = camera.status();
        assert_eq!(status.state, CameraState::Idle);
        assert_eq!(status.frames, 0);

        let disabled = Camera::disabled();
        assert_eq!(disabled.status().state, CameraState::Disabled);
        assert!(matches!(
            disabled.snapshot().await,
            Err(CameraError::Disabled)
        ));
        assert!(matches!(
            disabled.activate().await,
            Err(CameraError::Disabled)
        ));
    }

    #[tokio::test]
    async fn snapshot_saves_lists_reads_and_deletes_under_quota() {
        let directory = scratch("snapshot");
        let fixture = directory.join("fixture.jpg");
        std::fs::write(&fixture, fixture_jpeg()).unwrap();
        let still = script(
            &directory,
            "still.sh",
            &format!("cat '{}'", fixture.display()),
        );
        let output = scratch("snapshot-out");
        let camera = Arc::new(Camera::start(&CameraConfig {
            max_files: 2,
            ..config(&output, &still, &still)
        }));
        let first = camera.snapshot().await.expect("snapshot");
        assert_eq!(first.kind, "snapshot");
        assert!(first.bytes > 0);
        assert_eq!(first.event, None);
        let read = camera.read_snapshot(&first.name).await.unwrap();
        assert_eq!(read, fixture_jpeg());
        assert!(matches!(
            camera.read_snapshot("../escape.jpg").await,
            Err(CameraError::Invalid(_))
        ));

        let second = camera.snapshot().await.unwrap();
        let third = camera.snapshot().await.unwrap();
        let listed = camera.list_snapshots().await.unwrap();
        assert_eq!(listed.len(), 2);
        assert!(listed.iter().any(|item| item.name == third.name));
        assert!(listed.iter().any(|item| item.name == second.name));
        assert!(!listed.iter().any(|item| item.name == first.name));

        camera.delete_snapshot(&third.name).await.unwrap();
        assert!(matches!(
            camera.delete_snapshot(&third.name).await,
            Err(CameraError::NotFound)
        ));
    }

    #[tokio::test]
    async fn stream_starts_only_on_subscribe_and_stops_on_deactivate() {
        let directory = scratch("stream");
        let fixture = directory.join("fixture.jpg");
        std::fs::write(&fixture, fixture_jpeg()).unwrap();
        let marker = directory.join("stream-started");
        let still = script(&directory, "still.sh", "exit 1");
        let video = script(
            &directory,
            "video.sh",
            &format!(
                "touch '{}'; cat '{}'; sleep 30",
                marker.display(),
                fixture.display()
            ),
        );
        let output = scratch("stream-out");
        let camera = Camera::start(&config(&output, &still, &video));
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(!marker.exists());
        assert_eq!(camera.status().state, CameraState::Idle);

        camera.activate().await.expect("activate");
        for _ in 0..40 {
            if marker.exists() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        assert!(marker.exists());
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert_eq!(camera.status().state, CameraState::Streaming);
        assert_eq!(camera.status().viewers, 0);

        let mut session = camera.subscribe().await.expect("subscribe");
        assert_eq!(camera.status().state, CameraState::Streaming);
        assert_eq!(camera.status().viewers, 1);
        let frame = tokio::time::timeout(Duration::from_secs(2), async {
            if let Some(first) = session.first.take() {
                return first;
            }
            loop {
                match session.receiver.recv().await {
                    Ok(frame) => return frame.as_ref().clone(),
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => panic!("stream closed"),
                }
            }
        })
        .await
        .expect("frame");
        assert_eq!(frame, fixture_jpeg());
        drop(session);
        assert_eq!(camera.status().viewers, 0);

        camera.deactivate().await.unwrap();
        assert_eq!(camera.status().state, CameraState::Idle);
    }

    #[tokio::test]
    async fn snapshot_reuses_live_frame_and_event_snapshots_respect_cooldown() {
        let directory = scratch("event");
        let fixture = directory.join("fixture.jpg");
        std::fs::write(&fixture, fixture_jpeg()).unwrap();
        let still_marker = directory.join("still-ran");
        let still = script(
            &directory,
            "still.sh",
            &format!(
                "touch '{}'; cat '{}'",
                still_marker.display(),
                fixture.display()
            ),
        );
        let video = script(
            &directory,
            "video.sh",
            &format!("cat '{}'; sleep 30", fixture.display()),
        );
        let output = scratch("event-out");
        let camera = Camera::start(&config(&output, &still, &video));
        let session = camera.subscribe().await.unwrap();
        let snapshot = camera.snapshot().await.expect("live snapshot");
        assert_eq!(snapshot.kind, "snapshot");
        assert!(
            !still_marker.exists(),
            "live frame must not spawn rpicam-still"
        );
        drop(session);
        camera.deactivate().await.unwrap();

        assert!(!camera.status().event_snapshots);
        camera.on_event("warn", "obstacle detected");
        camera.on_event("warn", "immediate follow-up");
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(
            !still_marker.exists(),
            "event snapshots must stay off until explicitly enabled"
        );
        assert!(camera
            .list_snapshots()
            .await
            .unwrap()
            .iter()
            .all(|item| item.kind != "event"));

        let status = camera.set_event_snapshots(true).await.expect("enable");
        assert!(status.event_snapshots);
        assert!(load_settings(&output, 0).1);
        let reopened = Camera::start(&config(&output, &still, &video));
        assert!(reopened.status().event_snapshots);
        drop(reopened);

        camera.on_event("warn", "obstacle detected");
        camera.on_event("warn", "immediate follow-up");
        let mut found = None;
        for _ in 0..40 {
            tokio::time::sleep(Duration::from_millis(25)).await;
            let list = camera.list_snapshots().await.unwrap();
            if let Some(item) = list.iter().find(|item| item.kind == "event") {
                found = Some(item.clone());
                break;
            }
        }
        let event = found.expect("event snapshot saved");
        assert_eq!(event.event.as_deref(), Some("warn: obstacle detected"));
        tokio::time::sleep(Duration::from_millis(100)).await;
        let events = camera
            .list_snapshots()
            .await
            .unwrap()
            .into_iter()
            .filter(|item| item.kind == "event")
            .count();
        assert_eq!(events, 1, "cooldown must collapse the burst");

        let status = camera.set_event_snapshots(false).await.expect("disable");
        assert!(!status.event_snapshots);
        assert!(!load_settings(&output, 0).1);
        camera.on_event("warn", "after disabling");
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert_eq!(
            camera
                .list_snapshots()
                .await
                .unwrap()
                .into_iter()
                .filter(|item| item.kind == "event")
                .count(),
            1,
            "disabling stops further event captures"
        );
    }

    #[tokio::test]
    async fn rotation_persists_restarts_stream_and_reaches_capture_commands() {
        let directory = scratch("rotation");
        let fixture = directory.join("fixture.jpg");
        std::fs::write(&fixture, fixture_jpeg()).unwrap();
        let still_args = directory.join("still-args");
        let video_args = directory.join("video-args");
        let still = script(
            &directory,
            "still.sh",
            &format!(
                "printf '%s\\n' \"$@\" > '{}'; cat '{}'",
                still_args.display(),
                fixture.display()
            ),
        );
        let video = script(
            &directory,
            "video.sh",
            &format!(
                "printf '%s\\n' \"$@\" >> '{}'; cat '{}'; sleep 30",
                video_args.display(),
                fixture.display()
            ),
        );
        let output = scratch("rotation-out");
        let camera = Arc::new(Camera::start(&config(&output, &still, &video)));
        assert_eq!(camera.status().rotation, 0);
        assert!(matches!(
            camera.set_rotation(90).await,
            Err(CameraError::Invalid(_))
        ));
        assert_eq!(camera.status().rotation, 0);

        let status = camera.set_rotation(180).await.expect("rotate");
        assert_eq!(status.rotation, 180);
        assert_eq!(load_rotation(&output, 0), 180);
        let saved: CameraSettings =
            serde_json::from_slice(&std::fs::read(output.join(ORIENTATION_FILE)).unwrap()).unwrap();
        assert_eq!(saved.rotation, 180);
        assert!(!saved.event_snapshots);

        let snapshot = camera.snapshot().await.expect("snapshot");
        assert!(snapshot.bytes > 0);
        let args = std::fs::read_to_string(&still_args).unwrap();
        assert!(args.lines().any(|arg| arg == "--rotation"), "{args}");
        assert!(args.lines().any(|arg| arg == "180"), "{args}");

        camera.activate().await.expect("activate");
        let mut first = String::new();
        for _ in 0..40 {
            first = std::fs::read_to_string(&video_args).unwrap_or_default();
            if first.contains("--rotation") {
                break;
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        assert!(first.contains("--rotation"), "{first}");
        assert!(first.contains("180"), "{first}");

        let status = camera.set_rotation(0).await.expect("rotate back");
        assert_eq!(status.rotation, 0);
        assert_eq!(status.state, CameraState::Streaming);
        assert!(status.activated);
        let mut restarted = String::new();
        for _ in 0..60 {
            restarted = std::fs::read_to_string(&video_args).unwrap_or_default();
            if restarted.matches("--camera").count() >= 2 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        let invocations: Vec<&str> = restarted.split("--camera").skip(1).collect();
        assert_eq!(invocations.len(), 2, "{restarted}");
        assert!(invocations[0].contains("--rotation"), "{restarted}");
        assert!(!invocations[1].contains("--rotation"), "{restarted}");
        camera.deactivate().await.unwrap();

        let reopened = Camera::start(&config(&output, &still, &video));
        assert_eq!(reopened.status().rotation, 0);
    }

    #[tokio::test]
    async fn still_failures_are_reported_as_unavailable() {
        let directory = scratch("still-fail");
        let still = script(&directory, "still.sh", "echo 'no camera' >&2; exit 3");
        let output = scratch("still-fail-out");
        let camera = Camera::start(&config(&output, &still, &still));
        let error = camera.snapshot().await.unwrap_err();
        match error {
            CameraError::Unavailable(message) => {
                assert!(message.contains("no camera"), "{message}");
            }
            other => panic!("unexpected error: {other:?}"),
        }
    }

    #[test]
    fn advisory_classifies_warming_motion_scene_and_dark() {
        let inner = Camera::start(&CameraConfig::default()).inner.clone();
        let cells = vec![100.0f32; 16];
        apply_advisory(
            &inner,
            AdvisorySample {
                cells: cells.clone(),
                brightness: 100.0,
            },
        );
        assert_eq!(read_std(&inner.status).advisory_state, VisionState::Warming);

        apply_advisory(
            &inner,
            AdvisorySample {
                cells: cells.clone(),
                brightness: 100.0,
            },
        );
        assert_eq!(read_std(&inner.status).advisory_state, VisionState::Steady);

        let moved: Vec<f32> = cells.iter().map(|value| value + 10.0).collect();
        apply_advisory(
            &inner,
            AdvisorySample {
                cells: moved,
                brightness: 110.0,
            },
        );
        assert_eq!(read_std(&inner.status).advisory_state, VisionState::Motion);

        let changed: Vec<f32> = cells.iter().map(|value| value + 40.0).collect();
        apply_advisory(
            &inner,
            AdvisorySample {
                cells: changed,
                brightness: 140.0,
            },
        );
        assert_eq!(
            read_std(&inner.status).advisory_state,
            VisionState::SceneChange
        );

        apply_advisory(
            &inner,
            AdvisorySample {
                cells: cells.clone(),
                brightness: 5.0,
            },
        );
        assert_eq!(read_std(&inner.status).advisory_state, VisionState::Dark);
    }

    #[test]
    fn snapshot_names_are_restricted_to_generated_files() {
        assert!(valid_snapshot_name("snap-1700000000000-1.jpg"));
        assert!(valid_snapshot_name("event-1700000000000-2.jpg"));
        assert!(!valid_snapshot_name("../snap-1.jpg"));
        assert!(!valid_snapshot_name("snap-1.jpg/../x"));
        assert!(!valid_snapshot_name("clip-1.wav"));
        assert!(!valid_snapshot_name("snap-..jpg"));
    }
}
