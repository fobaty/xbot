//! Capture-only I2S microphone on the mission computer.
//!
//! `arecord` is the device boundary on purpose: the service cross-builds for
//! `aarch64-unknown-linux-musl`, where linking libasound would need a target
//! sysroot. The child streams raw S16_LE mono PCM; framing, the VAD gate,
//! clip storage and the quota live here.
//!
//! Audio is perception, never authority. Nothing in this module can arm, set a
//! setpoint or touch the Pico link; the only output is a status snapshot and a
//! bounded WAV clip for the operator.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::io::{AsyncBufReadExt, AsyncReadExt};
use tokio::process::{Child, ChildStderr, Command};
use tokio::sync::mpsc::{self, error::TrySendError};
use tokio::sync::oneshot;

use crate::config::AudioConfig;
use crate::state::{
    AUDIO_MAX_CLIP_SECONDS, AUDIO_SAMPLE_RATE_HZ, AUDIO_VAD_DBFS, AUDIO_VAD_HANGOVER_MS,
};

/// One frame is short enough for a 20 ms VAD decision and long enough that the
/// bookkeeping costs almost nothing next to the 32 kB/s stream.
const FRAME_MS: u32 = 20;
/// The meter falls 50 dB per second, so a shout decays instead of sticking.
const PEAK_DECAY_DB_PER_FRAME: f32 = 1.0;
const MIN_DBFS: f32 = -120.0;
const ERROR_CHARS: usize = 200;
const CLIP_PREFIX: &str = "clip-";
const CLIP_SUFFIX: &str = ".wav";

static CLIP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Public state of the capture task, safe to serialise into the page.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AudioStatus {
    pub enabled: bool,
    pub state: AudioState,
    pub device: String,
    pub sample_rate_hz: u32,
    pub vad_dbfs: f32,
    pub max_clip_seconds: f32,
    pub level_dbfs: Option<f32>,
    pub peak_dbfs: Option<f32>,
    pub speech: bool,
    pub frames: u64,
    pub restarts: u32,
    pub last_frame_age_ms: Option<u64>,
    pub last_error: Option<String>,
    pub storage_error: Option<String>,
    pub last_clip: Option<ClipInfo>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum AudioState {
    Disabled,
    Starting,
    Listening,
    Recording,
    Error,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ClipInfo {
    pub name: String,
    pub bytes: u64,
    pub seconds: f32,
    pub peak_dbfs: f32,
    pub age_ms: u64,
}

#[derive(Debug)]
pub enum AudioError {
    Disabled,
    Busy,
    Invalid(String),
    NotFound,
    Unavailable(String),
}

impl std::fmt::Display for AudioError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Disabled => formatter.write_str("microphone is disabled"),
            Self::Busy => formatter.write_str("another recording is in progress"),
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
            Self::NotFound => formatter.write_str("clip not found"),
        }
    }
}

/// Handle owned by the service. The capture task holds the other end of the
/// command channel and the same status lock.
pub struct Audio {
    inner: Arc<Inner>,
}

struct Inner {
    status: RwLock<Status>,
    commands: mpsc::Sender<Request>,
    directory: Option<PathBuf>,
    max_files: u32,
    max_total_bytes: u64,
}

struct Status {
    enabled: bool,
    state: AudioState,
    device: String,
    level_dbfs: Option<f32>,
    peak_dbfs: Option<f32>,
    speech: bool,
    frames: u64,
    restarts: u32,
    last_frame: Option<Instant>,
    last_error: Option<String>,
    storage_error: Option<String>,
    last_clip: Option<RecordedClip>,
}

struct RecordedClip {
    name: String,
    bytes: u64,
    seconds: f32,
    peak_dbfs: f32,
    at: Instant,
}

enum Request {
    Record {
        seconds: f32,
        reply: oneshot::Sender<Result<ClipInfo, AudioError>>,
    },
}

struct Record {
    pcm: Vec<u8>,
    target_bytes: usize,
    peak: f32,
    reply: oneshot::Sender<Result<ClipInfo, AudioError>>,
}

impl Audio {
    /// Starts the supervisor and returns immediately. A missing device is not
    /// fatal: the supervisor retries with a capped backoff and the page shows
    /// the reason. Call from inside a Tokio runtime.
    pub fn start(config: &AudioConfig) -> Arc<Self> {
        let storage_error = std::fs::create_dir_all(&config.directory)
            .err()
            .map(|error| {
                truncate(format!(
                    "cannot create {}: {error}",
                    config.directory.display()
                ))
            });
        let status = Status {
            enabled: true,
            state: if storage_error.is_some() {
                AudioState::Error
            } else {
                AudioState::Starting
            },
            device: config.device.clone(),
            level_dbfs: None,
            peak_dbfs: None,
            speech: false,
            frames: 0,
            restarts: 0,
            last_frame: None,
            last_error: None,
            storage_error,
            last_clip: None,
        };
        let (commands, receiver) = mpsc::channel(4);
        let audio = Arc::new(Self {
            inner: Arc::new(Inner {
                status: RwLock::new(status),
                commands,
                directory: Some(config.directory.clone()),
                max_files: config.max_files,
                max_total_bytes: config.max_total_mb.saturating_mul(1024 * 1024),
            }),
        });
        tokio::spawn(supervise(audio.inner.clone(), config.clone(), receiver));
        audio
    }

    /// A handle with no task behind it. Used when `[audio] enabled = false`
    /// and by tests that only exercise the request path.
    pub fn disabled() -> Arc<Self> {
        let (commands, _receiver) = mpsc::channel(1);
        Arc::new(Self {
            inner: Arc::new(Inner {
                status: RwLock::new(Status {
                    enabled: false,
                    state: AudioState::Disabled,
                    device: String::new(),
                    level_dbfs: None,
                    peak_dbfs: None,
                    speech: false,
                    frames: 0,
                    restarts: 0,
                    last_frame: None,
                    last_error: None,
                    storage_error: None,
                    last_clip: None,
                }),
                commands,
                directory: None,
                max_files: 1,
                max_total_bytes: 1,
            }),
        })
    }

    pub fn status(&self) -> AudioStatus {
        let now = Instant::now();
        let status = read_status(&self.inner.status);
        AudioStatus {
            enabled: status.enabled,
            state: status.state,
            device: status.device.clone(),
            sample_rate_hz: AUDIO_SAMPLE_RATE_HZ,
            vad_dbfs: AUDIO_VAD_DBFS,
            max_clip_seconds: AUDIO_MAX_CLIP_SECONDS,
            level_dbfs: status.level_dbfs,
            peak_dbfs: status.peak_dbfs,
            speech: status.speech,
            frames: status.frames,
            restarts: status.restarts,
            last_frame_age_ms: status
                .last_frame
                .map(|at| now.saturating_duration_since(at).as_millis() as u64),
            last_error: status.last_error.clone(),
            storage_error: status.storage_error.clone(),
            last_clip: status.last_clip.as_ref().map(|clip| ClipInfo {
                name: clip.name.clone(),
                bytes: clip.bytes,
                seconds: clip.seconds,
                peak_dbfs: clip.peak_dbfs,
                age_ms: now.saturating_duration_since(clip.at).as_millis() as u64,
            }),
        }
    }

    /// Records at most `robot.toml [audio] max_clip_seconds`. The request waits
    /// for the clip to be on disk, so a full disk is reported here rather than
    /// silently losing the prompt.
    pub async fn record(&self, seconds: f32) -> Result<ClipInfo, AudioError> {
        if !seconds.is_finite() || seconds <= 0.0 {
            return Err(AudioError::Invalid(
                "clip length must be a positive number".to_owned(),
            ));
        }
        let seconds = seconds.clamp(0.5, AUDIO_MAX_CLIP_SECONDS);
        let (state, last_error, storage_error) = {
            let status = read_status(&self.inner.status);
            (
                status.state,
                status.last_error.clone(),
                status.storage_error.clone(),
            )
        };
        if let Some(error) = storage_error {
            return Err(AudioError::Unavailable(error));
        }
        match state {
            AudioState::Disabled => return Err(AudioError::Disabled),
            AudioState::Starting | AudioState::Error => {
                return Err(AudioError::Unavailable(
                    last_error.unwrap_or_else(|| "microphone is not ready".to_owned()),
                ));
            }
            AudioState::Listening | AudioState::Recording => {}
        }
        let (reply, answer) = oneshot::channel();
        match self
            .inner
            .commands
            .try_send(Request::Record { seconds, reply })
        {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => return Err(AudioError::Busy),
            Err(TrySendError::Closed(_)) => {
                return Err(AudioError::Unavailable(
                    "audio capture task stopped".to_owned(),
                ));
            }
        }
        let wait = Duration::from_secs_f32(seconds + 5.0);
        match tokio::time::timeout(wait, answer).await {
            Ok(Ok(result)) => result,
            Ok(Err(_)) => Err(AudioError::Unavailable(
                "audio capture dropped the request".to_owned(),
            )),
            Err(_) => Err(AudioError::Unavailable(
                "audio capture did not answer".to_owned(),
            )),
        }
    }

    /// Reads a clip by the name the service generated. The name is validated
    /// before it touches the filesystem, so the endpoint cannot escape the
    /// recordings directory.
    pub async fn read_clip(&self, name: &str) -> Result<Vec<u8>, AudioError> {
        if !valid_clip_name(name) {
            return Err(AudioError::Invalid("invalid clip name".to_owned()));
        }
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        match tokio::fs::read(directory.join(name)).await {
            Ok(bytes) => Ok(bytes),
            Err(error) if error.kind() == ErrorKind::NotFound => Err(AudioError::NotFound),
            Err(error) => Err(AudioError::Unavailable(format!(
                "cannot read {name}: {error}"
            ))),
        }
    }
}

async fn supervise(
    inner: Arc<Inner>,
    config: AudioConfig,
    mut commands: mpsc::Receiver<Request>,
) -> ! {
    let mut backoff = Duration::from_secs(1);
    // The same failure repeats for as long as the device stays missing, so the
    // journal only gets one line per distinct reason instead of one per retry.
    let mut logged: Option<String> = None;
    loop {
        let (reason, frames) = run_capture(&inner, &config, &mut commands).await;
        let reason = truncate(reason);
        if logged.as_deref() != Some(reason.as_str()) {
            log::warn!("audio capture: {reason}");
            logged = Some(reason.clone());
        }
        {
            let mut status = write_status(&inner.status);
            status.state = AudioState::Error;
            status.level_dbfs = None;
            status.speech = false;
            status.restarts = status.restarts.saturating_add(1);
            status.last_error = Some(reason);
        }
        if frames > 50 {
            // A minute of audio means the device was healthy; a later failure
            // starts its retry budget over instead of inheriting the cap.
            backoff = Duration::from_secs(1);
        }
        tokio::time::sleep(backoff).await;
        backoff = (backoff * 2).min(Duration::from_secs(10));
    }
}

/// Runs one `arecord` child until it exits and returns the reason plus the
/// number of frames it produced.
async fn run_capture(
    inner: &Inner,
    config: &AudioConfig,
    commands: &mut mpsc::Receiver<Request>,
) -> (String, u64) {
    let mut child = match spawn_arecord(config) {
        Ok(child) => child,
        Err(error) => return (format!("cannot start arecord: {error}"), 0),
    };
    let Some(mut stdout) = child.stdout.take() else {
        return ("arecord produced no stdout".to_owned(), 0);
    };
    let stderr_tail = Arc::new(Mutex::new(String::new()));
    let stderr_task = child
        .stderr
        .take()
        .map(|stderr| tokio::spawn(drain_stderr(stderr, stderr_tail.clone())));

    let mut frame = vec![0u8; frame_bytes()];
    let mut vad = Vad::new(AUDIO_VAD_DBFS, AUDIO_VAD_HANGOVER_MS);
    let mut record: Option<Record> = None;
    let mut frames = 0u64;
    let mut first_frame = true;

    loop {
        while let Ok(command) = commands.try_recv() {
            let was_recording = record.is_some();
            accept(command, &mut record);
            if !was_recording && record.is_some() {
                write_status(&inner.status).state = AudioState::Recording;
            }
        }

        if let Err(error) = stdout.read_exact(&mut frame).await {
            let reason = if error.kind() == ErrorKind::UnexpectedEof {
                match child.wait().await {
                    Ok(status) => format!("arecord exited ({status})"),
                    Err(error) => format!("arecord output closed: {error}"),
                }
            } else {
                format!("arecord read failed: {error}")
            };
            if let Some(record) = record.take() {
                let _ = record
                    .reply
                    .send(Err(AudioError::Unavailable(reason.clone())));
            }
            let tail = stderr_tail
                .lock()
                .map(|tail| tail.clone())
                .unwrap_or_default();
            let reason = if tail.is_empty() {
                reason
            } else {
                format!("{reason}: {tail}")
            };
            if let Some(task) = stderr_task {
                task.abort();
            }
            return (reason, frames);
        }

        frames = frames.saturating_add(1);
        let level = frame_dbfs(&frame);
        let speech = vad.update(level);
        {
            let mut status = write_status(&inner.status);
            status.frames = status.frames.saturating_add(1);
            status.level_dbfs = Some(level);
            status.peak_dbfs = Some(match status.peak_dbfs {
                Some(peak) => level.max(peak - PEAK_DECAY_DB_PER_FRAME),
                None => level,
            });
            status.speech = speech;
            status.last_frame = Some(Instant::now());
            if first_frame {
                status.state = AudioState::Listening;
                status.last_error = None;
                first_frame = false;
            }
        }

        if let Some(pending) = &mut record {
            pending.pcm.extend_from_slice(&frame);
            pending.peak = pending.peak.max(level);
        }
        if record
            .as_ref()
            .is_some_and(|pending| pending.pcm.len() >= pending.target_bytes)
        {
            if let Some(pending) = record.take() {
                finish_clip(inner, pending).await;
                write_status(&inner.status).state = AudioState::Listening;
            }
        }
    }
}

fn accept(command: Request, slot: &mut Option<Record>) {
    let Request::Record { seconds, reply } = command;
    if slot.is_some() {
        let _ = reply.send(Err(AudioError::Busy));
        return;
    }
    if !seconds.is_finite() || seconds <= 0.0 {
        let _ = reply.send(Err(AudioError::Invalid(
            "clip length must be a positive number".to_owned(),
        )));
        return;
    }
    let seconds = seconds.clamp(0.5, AUDIO_MAX_CLIP_SECONDS);
    let target_bytes = (seconds * AUDIO_SAMPLE_RATE_HZ as f32 * 2.0).round() as usize;
    *slot = Some(Record {
        pcm: Vec::with_capacity(target_bytes.min(1 << 20)),
        target_bytes,
        peak: MIN_DBFS,
        reply,
    });
}

async fn finish_clip(inner: &Inner, record: Record) {
    let result = write_clip(inner, &record.pcm, record.peak).await;
    if let Err(error) = &result {
        log::warn!("audio clip not saved: {error}");
    }
    let _ = record.reply.send(result);
}

async fn write_clip(inner: &Inner, pcm: &[u8], peak: f32) -> Result<ClipInfo, AudioError> {
    let Some(directory) = &inner.directory else {
        return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
    };
    let bytes = wav_bytes(pcm, AUDIO_SAMPLE_RATE_HZ);
    let name = clip_name(now_millis(), CLIP_COUNTER.fetch_add(1, Ordering::Relaxed));
    let path = directory.join(&name);
    tokio::fs::write(&path, &bytes)
        .await
        .map_err(|error| AudioError::Unavailable(format!("cannot write {name}: {error}")))?;

    let quota_directory = directory.clone();
    let max_files = inner.max_files;
    let max_bytes = inner.max_total_bytes;
    match tokio::task::spawn_blocking(move || enforce_quota(&quota_directory, max_files, max_bytes))
        .await
    {
        Ok(Ok(())) => {}
        Ok(Err(error)) => log::warn!("audio quota failed: {error}"),
        Err(error) => log::warn!("audio quota task failed: {error}"),
    }

    let seconds = pcm.len() as f32 / (AUDIO_SAMPLE_RATE_HZ as f32 * 2.0);
    let info = ClipInfo {
        name: name.clone(),
        bytes: bytes.len() as u64,
        seconds,
        peak_dbfs: peak,
        age_ms: 0,
    };
    {
        let mut status = write_status(&inner.status);
        status.last_clip = Some(RecordedClip {
            name,
            bytes: info.bytes,
            seconds,
            peak_dbfs: peak,
            at: Instant::now(),
        });
    }
    Ok(info)
}

fn spawn_arecord(config: &AudioConfig) -> std::io::Result<Child> {
    Command::new("arecord")
        .arg("-q")
        .arg("-D")
        .arg(&config.device)
        .arg("-t")
        .arg("raw")
        .arg("-f")
        .arg("S16_LE")
        .arg("-r")
        .arg(AUDIO_SAMPLE_RATE_HZ.to_string())
        .arg("-c")
        .arg("1")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()
}

async fn drain_stderr(stderr: ChildStderr, tail: Arc<Mutex<String>>) {
    let mut lines = tokio::io::BufReader::new(stderr).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        if let Ok(mut tail) = tail.lock() {
            *tail = truncate(line.to_owned());
        }
    }
}

fn frame_bytes() -> usize {
    (AUDIO_SAMPLE_RATE_HZ as usize * FRAME_MS as usize / 1_000) * 2
}

/// RMS of one S16_LE mono frame in dBFS. Silence is clamped to the floor so a
/// digital zero never turns into negative infinity in JSON.
fn frame_dbfs(frame: &[u8]) -> f32 {
    let mut sum = 0.0f64;
    let mut samples = 0u32;
    for pair in frame.as_chunks::<2>().0 {
        let sample = i16::from_le_bytes(*pair) as f64;
        sum += sample * sample;
        samples += 1;
    }
    if samples == 0 {
        return MIN_DBFS;
    }
    let rms = (sum / samples as f64).sqrt();
    if rms <= 0.0 {
        return MIN_DBFS;
    }
    (20.0 * (rms / 32_768.0).log10()).clamp(MIN_DBFS as f64, 0.0) as f32
}

struct Vad {
    threshold_dbfs: f32,
    hangover_frames: u32,
    remaining: u32,
}

impl Vad {
    fn new(threshold_dbfs: f32, hangover_ms: u32) -> Self {
        Self {
            threshold_dbfs,
            hangover_frames: (hangover_ms / FRAME_MS).max(1),
            remaining: 0,
        }
    }

    fn update(&mut self, level_dbfs: f32) -> bool {
        if level_dbfs >= self.threshold_dbfs {
            self.remaining = self.hangover_frames;
            true
        } else if self.remaining > 0 {
            self.remaining -= 1;
            true
        } else {
            false
        }
    }
}

fn wav_bytes(pcm: &[u8], sample_rate_hz: u32) -> Vec<u8> {
    let data_len = pcm.len() as u32;
    let mut out = Vec::with_capacity(44 + pcm.len());
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&(36 + data_len).to_le_bytes());
    out.extend_from_slice(b"WAVEfmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&sample_rate_hz.to_le_bytes());
    out.extend_from_slice(&(sample_rate_hz * 2).to_le_bytes());
    out.extend_from_slice(&2u16.to_le_bytes());
    out.extend_from_slice(&16u16.to_le_bytes());
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_len.to_le_bytes());
    out.extend_from_slice(pcm);
    out
}

fn clip_name(now_millis: u128, counter: u64) -> String {
    format!("{CLIP_PREFIX}{now_millis:013}-{counter:04}{CLIP_SUFFIX}")
}

fn valid_clip_name(name: &str) -> bool {
    name.len() <= 64
        && name.starts_with(CLIP_PREFIX)
        && name.ends_with(CLIP_SUFFIX)
        && !name.contains("..")
        && name.bytes().all(|byte| {
            byte.is_ascii_lowercase() || byte.is_ascii_digit() || byte == b'-' || byte == b'.'
        })
}

/// Deletes the oldest clips until both the file count and total size fit.
/// Names carry a millisecond timestamp, so lexical order is write order even
/// when the filesystem has coarse mtimes.
fn enforce_quota(directory: &Path, max_files: u32, max_bytes: u64) -> std::io::Result<()> {
    let mut clips = Vec::new();
    for entry in std::fs::read_dir(directory)? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        if !valid_clip_name(name) {
            continue;
        }
        clips.push((entry.path(), entry.metadata()?.len()));
    }
    clips.sort_by(|left, right| left.0.file_name().cmp(&right.0.file_name()));
    let mut total: u64 = clips.iter().map(|(_, size)| *size).sum();
    while clips.len() > max_files as usize || total > max_bytes {
        let (path, size) = clips.remove(0);
        match std::fs::remove_file(&path) {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        total = total.saturating_sub(size);
    }
    Ok(())
}

fn now_millis() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}

fn truncate(message: String) -> String {
    if message.chars().count() <= ERROR_CHARS {
        return message;
    }
    message.chars().take(ERROR_CHARS).collect()
}

fn read_status(lock: &RwLock<Status>) -> std::sync::RwLockReadGuard<'_, Status> {
    lock.read().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn write_status(lock: &RwLock<Status>) -> std::sync::RwLockWriteGuard<'_, Status> {
    lock.write()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("audio-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("scratch directory");
        path
    }

    #[test]
    fn silence_sits_on_the_floor_and_full_scale_is_zero() {
        assert_eq!(frame_dbfs(&[0u8; 640]), MIN_DBFS);
        let full: Vec<u8> = std::iter::repeat_n([0x00, 0x80], 320).flatten().collect();
        assert!(frame_dbfs(&full).abs() < 0.01);
        let half: Vec<u8> = std::iter::repeat_n([0x00, 0x40], 320).flatten().collect();
        assert!((frame_dbfs(&half) + 6.02).abs() < 0.1);
    }

    #[test]
    fn the_speech_flag_hangs_over_then_releases() {
        let mut vad = Vad::new(-40.0, 40);
        assert!(!vad.update(-60.0));
        assert!(vad.update(-20.0));
        assert!(vad.update(-60.0));
        assert!(vad.update(-60.0));
        assert!(!vad.update(-60.0));
    }

    #[test]
    fn the_wav_header_matches_the_payload() {
        let pcm = [0u8, 0, 1, 0, 2, 0, 3, 0];
        let wav = wav_bytes(&pcm, 16_000);
        assert_eq!(&wav[0..4], b"RIFF");
        assert_eq!(&wav[8..12], b"WAVE");
        assert_eq!(u32::from_le_bytes(wav[4..8].try_into().unwrap()), 36 + 8);
        assert_eq!(u16::from_le_bytes(wav[20..22].try_into().unwrap()), 1);
        assert_eq!(u16::from_le_bytes(wav[22..24].try_into().unwrap()), 1);
        assert_eq!(u32::from_le_bytes(wav[24..28].try_into().unwrap()), 16_000);
        assert_eq!(u32::from_le_bytes(wav[28..32].try_into().unwrap()), 32_000);
        assert_eq!(u16::from_le_bytes(wav[32..34].try_into().unwrap()), 2);
        assert_eq!(u16::from_le_bytes(wav[34..36].try_into().unwrap()), 16);
        assert_eq!(u32::from_le_bytes(wav[40..44].try_into().unwrap()), 8);
        assert_eq!(&wav[44..], &pcm);
    }

    #[test]
    fn download_names_cannot_leave_the_directory() {
        assert!(valid_clip_name("clip-0000000000001-0001.wav"));
        assert!(!valid_clip_name("../clip-1-1.wav"));
        assert!(!valid_clip_name("clip-..-1.wav"));
        assert!(!valid_clip_name("clip-1-1.WAV"));
        assert!(!valid_clip_name("/etc/passwd"));
        assert!(!valid_clip_name("clip-1-1.wav/extra"));
    }

    #[test]
    fn the_quota_drops_the_oldest_clips() {
        let directory = scratch("quota");
        for (name, size) in [
            ("clip-0000000000002-0001.wav", 100usize),
            ("clip-0000000000003-0001.wav", 100),
            ("clip-0000000000004-0001.wav", 100),
        ] {
            std::fs::write(directory.join(name), vec![0u8; size]).expect("clip");
        }
        enforce_quota(&directory, 2, 10_000).expect("quota");
        assert!(!directory.join("clip-0000000000002-0001.wav").exists());
        assert!(directory.join("clip-0000000000004-0001.wav").exists());

        enforce_quota(&directory, 8, 150).expect("size quota");
        assert!(!directory.join("clip-0000000000003-0001.wav").exists());
        assert!(directory.join("clip-0000000000004-0001.wav").exists());
        let _ = std::fs::remove_dir_all(directory);
    }

    #[tokio::test]
    async fn a_clip_is_clamped_to_the_compiled_cap_and_a_second_one_is_busy() {
        let (reply, _answer) = oneshot::channel();
        let mut slot = None;
        accept(
            Request::Record {
                seconds: 999.0,
                reply,
            },
            &mut slot,
        );
        let pending = slot.as_ref().expect("clip accepted");
        let cap = (AUDIO_MAX_CLIP_SECONDS * AUDIO_SAMPLE_RATE_HZ as f32 * 2.0).round() as usize;
        assert_eq!(pending.target_bytes, cap);
        assert_eq!(pending.peak, MIN_DBFS);

        let (reply, mut answer) = oneshot::channel();
        accept(
            Request::Record {
                seconds: 2.0,
                reply,
            },
            &mut slot,
        );
        assert!(matches!(answer.try_recv(), Ok(Err(AudioError::Busy))));
        assert_eq!(slot.as_ref().expect("first clip kept").target_bytes, cap);
    }

    #[test]
    fn one_frame_is_twenty_milliseconds_of_sixteen_bit_mono() {
        assert_eq!(
            frame_bytes(),
            (AUDIO_SAMPLE_RATE_HZ as usize / 50) * 2,
            "frame length must follow the compiled rate"
        );
    }

    #[tokio::test]
    async fn a_disabled_source_rejects_a_record_request() {
        let audio = Audio::disabled();
        assert!(matches!(audio.record(3.0).await, Err(AudioError::Disabled)));
        assert!(matches!(
            audio.read_clip("clip-0000000000001-0001.wav").await,
            Err(AudioError::Unavailable(_))
        ));
    }
}
