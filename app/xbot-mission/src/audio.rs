//! I2S microphone capture and amplifier playback on the mission computer.
//!
//! `arecord`, `aplay` and `mpg123` are the device boundaries on purpose: the
//! service cross-builds for `aarch64-unknown-linux-musl`, where linking
//! libasound would need a target sysroot. Capture streams raw S16_LE mono PCM;
//! playback scales raw PCM in software because the MAX98357A has no ALSA mixer.
//! Radio decoding and speech synthesis are bounded child processes; framing,
//! the VAD gate, clip storage, playback settings and the quota live here.
//!
//! Audio is perception and operator output, never authority. Nothing in this
//! module can arm, set a setpoint or touch the Pico link; the only outputs are
//! status snapshots, a bounded WAV clip for the operator and an explicitly
//! requested radio or speech stream through the amplifier.

use std::collections::VecDeque;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt};
use tokio::process::{Child, ChildStderr, ChildStdin, ChildStdout, Command};
use tokio::sync::mpsc::{self, error::TrySendError};
use tokio::sync::oneshot;

use crate::config::AudioConfig;
use crate::state::{
    AUDIO_GAIN_DB, AUDIO_MAX_CLIP_SECONDS, AUDIO_NOISE_EVENT_CLIP_SECONDS,
    AUDIO_NOISE_EVENT_FLOOR_DBFS, AUDIO_NOISE_EVENT_MARGIN_DB, AUDIO_PLAYBACK_SPEECH_VOLUME,
    AUDIO_PLAYBACK_VOLUME, AUDIO_SAMPLE_RATE_HZ, AUDIO_SPEECH_RATE_WPM, AUDIO_VAD_DBFS,
    AUDIO_VAD_HANGOVER_MS,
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
/// Operator-assigned names live beside each WAV, so the clip quota can drop
/// both files together and a service restart keeps every label.
const CLIP_LABEL_SUFFIX: &str = ".label";
const CLIP_LABEL_MAX_CHARS: usize = 80;
/// Runtime gain and VAD overrides chosen in the web UI. The file sits beside
/// the clips so the setting survives a service restart without rewriting the
/// deployment config, and the quota ignores it because it is not a clip name.
const TUNING_FILE: &str = ".audio-tuning.json";
const TUNING_TEMP: &str = ".audio-tuning.tmp";
const AUDIO_GAIN_MIN_DB: f32 = -24.0;
const AUDIO_GAIN_MAX_DB: f32 = 36.0;
const AUDIO_VAD_MIN_DBFS: f32 = -90.0;
const AUDIO_VAD_MAX_DBFS: f32 = -10.0;
/// Output settings live beside the clips like the capture tuning, so volume,
/// the last radio URL and the phrase list survive a service restart.
const PLAYBACK_FILE: &str = ".audio-playback.json";
const PLAYBACK_TEMP: &str = ".audio-playback.tmp";
const PLAYBACK_VOLUME_DEFAULT: u8 = AUDIO_PLAYBACK_VOLUME;
const PLAYBACK_SPEECH_VOLUME_DEFAULT: u8 = AUDIO_PLAYBACK_SPEECH_VOLUME;
const PLAYBACK_VOLUME_MAX: u8 = 100;
const PLAYBACK_RADIO_URL_DEFAULT: &str = "https://tavr.tvstitch.com/KissFM_Digital";
const PLAYBACK_RADIO_URL_MAX_CHARS: usize = 2_048;
const PLAYBACK_PHRASE_MAX_CHARS: usize = 200;
const PLAYBACK_PHRASE_MAX_COUNT: usize = 32;
const SPEECH_VOICE_EN: &str = "en";
const SPEECH_VOICE_UK: &str = "uk";
const SPEECH_RATE_WPM: u32 = AUDIO_SPEECH_RATE_WPM;
const SPEECH_GENERATE_TIMEOUT: Duration = Duration::from_secs(10);
const PLAYBACK_STOP_TIMEOUT: Duration = Duration::from_secs(2);
const PLAYBACK_CHUNK_BYTES: usize = 8_192;
/// mpg123 decodes to the same stereo 44.1 kHz stream the station broadcasts, so
/// one raw aplay format covers every radio URL and matches the probe on the Pi.
const RADIO_SAMPLE_RATE_HZ: u32 = 44_100;
const RADIO_CHANNELS: u16 = 2;
/// Noise sessions live in their own subdirectory so the clip quota cannot drop
/// a noise log and a CSV download cannot be confused with a WAV clip.
const NOISE_DIR: &str = "noise";
const NOISE_PREFIX: &str = "noise-";
const NOISE_SUFFIX: &str = ".csv";
const NOISE_HEADER: &str = "unix_ms,time,elapsed_s,level_dbfs,peak_dbfs,speech,event\n";
const NOISE_ROW_SECONDS: f32 = 1.0;
const NOISE_MIN_HOURS: f32 = 1.0 / 60.0;
const NOISE_MAX_HOURS: f32 = 12.0;
const NOISE_MAX_FILES: usize = 16;
const NOISE_MAX_BYTES: u64 = 64 * 1024 * 1024;
/// The chart does not need one point per second: a twelve-hour session becomes
/// 900 buckets of 48 s, each keeping the crest of its own seconds.
const NOISE_POINT_MAX: usize = 900;
/// Event clips sit next to the CSV, named so the two quotas never touch each
/// other's files.
const EVENT_PREFIX: &str = "event-";
const EVENT_SUFFIX: &str = ".wav";
const EVENT_MAX_FILES: usize = 128;
const EVENT_MAX_BYTES: u64 = 64 * 1024 * 1024;
/// Audio before the trigger, so a clip starts at the snore and not after it.
const NOISE_EVENT_PREROLL_SECONDS: f32 = 3.0;
/// After a clip closes, no new event can start; this turns one long snoring
/// episode into one file instead of a file per threshold crossing.
const NOISE_EVENT_COOLDOWN_SECONDS: f32 = 20.0;
const NOISE_EVENT_MAX_PER_SESSION: u64 = 96;
/// A constant stream is how a missing or dead I2S microphone looks: the bus
/// clocks frames with no data, so every sample repeats. A working microphone
/// always carries a varying noise floor, even in a silent room.
const NO_SIGNAL_HOLD_MS: u32 = 1_000;
const NO_SIGNAL_REASON: &str = "no microphone signal";
/// A 20 ms frame spikes on every door latch; 400 ms of sustained level is a
/// sound with a body, which a snore has and a click does not.
const NOISE_EVENT_CONFIRM_MS: u32 = 400;
/// The room baseline needs a few seconds before it means anything.
const NOISE_EVENT_SETTLE_SECONDS: f32 = 10.0;
/// A baseline that moves over minutes follows the room, not the snore. A 10 s
/// event moves it by well under a decibel.
const NOISE_BASELINE_SECONDS: f32 = 300.0;

static CLIP_COUNTER: AtomicU64 = AtomicU64::new(0);
static NOISE_COUNTER: AtomicU64 = AtomicU64::new(0);
static EVENT_COUNTER: AtomicU64 = AtomicU64::new(0);
static PHRASE_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Public state of the capture task, safe to serialise into the page.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AudioStatus {
    pub enabled: bool,
    pub state: AudioState,
    pub device: String,
    pub sample_rate_hz: u32,
    pub vad_dbfs: f32,
    pub gain_db: f32,
    pub default_vad_dbfs: f32,
    pub default_gain_db: f32,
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
    pub noise: NoiseStatus,
    pub playback: PlaybackStatus,
}

/// Output state for the Settings card. The service owns one playback channel:
/// starting radio or speech replaces whatever was playing, and the card shows
/// which source is active plus the last runtime failure.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PlaybackStatus {
    pub volume: u8,
    pub speech_volume: u8,
    pub radio_url: String,
    pub active: PlaybackMode,
    pub active_speech: Option<String>,
    pub last_error: Option<String>,
    pub phrases: Vec<SpeechPhrase>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PlaybackMode {
    Idle,
    Radio,
    Speech,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SpeechPhrase {
    pub id: String,
    pub text: String,
}

/// A noise log writes one CSV row per second: wall clock, elapsed time,
/// RMS level, peak level and whether the VAD called it speech. A row also names
/// the event clip that started during that second, if any. The clips hold the
/// sound; the CSV holds the timeline.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NoiseStatus {
    pub active: bool,
    pub name: Option<String>,
    pub started_unix_ms: Option<u64>,
    pub elapsed_seconds: f32,
    pub target_seconds: f32,
    pub rows: u64,
    pub level_dbfs: Option<f32>,
    pub min_dbfs: Option<f32>,
    pub avg_dbfs: Option<f32>,
    pub max_dbfs: Option<f32>,
    pub speech_seconds: u64,
    pub events: u64,
    pub last_event: Option<String>,
    pub last_error: Option<String>,
}

impl NoiseStatus {
    fn inactive() -> Self {
        Self {
            active: false,
            name: None,
            started_unix_ms: None,
            elapsed_seconds: 0.0,
            target_seconds: 0.0,
            rows: 0,
            level_dbfs: None,
            min_dbfs: None,
            avg_dbfs: None,
            max_dbfs: None,
            speech_seconds: 0,
            events: 0,
            last_event: None,
            last_error: None,
        }
    }
}

/// Downsampled timeline for the page chart. A bucket keeps the crest of its
/// seconds apart from the mean, so one short loud snore still shows above a
/// quiet hour.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NoisePoints {
    pub name: String,
    pub rows: u64,
    pub bucket_seconds: f32,
    pub points: Vec<NoisePoint>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NoisePoint {
    pub ms: u64,
    pub level: f32,
    pub peak: f32,
    pub speech: bool,
    pub event: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum AudioState {
    Disabled,
    Starting,
    Listening,
    Recording,
    NoSignal,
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

/// One saved clip in the operator library. `name` is the generated file name
/// used by the API; `label` is the optional human name stored in a sidecar.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ClipSummary {
    pub name: String,
    pub label: Option<String>,
    pub bytes: u64,
    pub seconds: f32,
    pub created_ms: u64,
}

/// One saved noise log. Labels use the same sidecar convention as clips, so a
/// renamed log keeps its generated CSV name for the API and quota.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NoiseSummary {
    pub name: String,
    pub label: Option<String>,
    pub bytes: u64,
    pub created_ms: u64,
    pub active: bool,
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
    aplay_command: String,
    mpg123_command: String,
    speech_command: String,
    /// Serializes start/stop requests so two taps cannot leave two children
    /// competing for the single playback substream.
    playback_control: tokio::sync::Mutex<()>,
    playback_task: Mutex<Option<PlaybackTask>>,
}

struct Status {
    enabled: bool,
    state: AudioState,
    device: String,
    gain_db: f32,
    vad_dbfs: f32,
    level_dbfs: Option<f32>,
    peak_dbfs: Option<f32>,
    speech: bool,
    frames: u64,
    restarts: u32,
    last_frame: Option<Instant>,
    last_error: Option<String>,
    storage_error: Option<String>,
    last_clip: Option<RecordedClip>,
    noise: Option<NoiseSession>,
    playback: PlaybackRuntime,
}

struct PlaybackTask {
    cancel: Option<oneshot::Sender<()>>,
    task: tokio::task::JoinHandle<()>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
struct PlaybackSettings {
    volume: u8,
    #[serde(default = "default_speech_volume")]
    speech_volume: u8,
    radio_url: String,
    phrases: Vec<SpeechPhrase>,
}

fn default_speech_volume() -> u8 {
    PLAYBACK_SPEECH_VOLUME_DEFAULT
}

impl PlaybackSettings {
    fn defaults() -> Self {
        Self {
            volume: PLAYBACK_VOLUME_DEFAULT,
            speech_volume: PLAYBACK_SPEECH_VOLUME_DEFAULT,
            radio_url: PLAYBACK_RADIO_URL_DEFAULT.to_owned(),
            phrases: default_phrases(),
        }
    }

    fn valid(&self) -> bool {
        self.volume <= PLAYBACK_VOLUME_MAX
            && self.speech_volume <= PLAYBACK_VOLUME_MAX
            && normalize_radio_url(&self.radio_url).is_ok_and(|url| url == self.radio_url)
            && self.phrases.len() <= PLAYBACK_PHRASE_MAX_COUNT
            && self.phrases.iter().enumerate().all(|(index, phrase)| {
                valid_phrase_id(&phrase.id)
                    && normalize_phrase_text(&phrase.text).is_ok_and(|text| text == phrase.text)
                    && !self.phrases[..index]
                        .iter()
                        .any(|earlier| earlier.id == phrase.id)
            })
    }
}

struct PlaybackRuntime {
    volume: u8,
    speech_volume: u8,
    radio_url: String,
    phrases: Vec<SpeechPhrase>,
    active: PlaybackMode,
    active_speech: Option<String>,
    last_error: Option<String>,
    generation: u64,
}

impl PlaybackRuntime {
    fn defaults() -> Self {
        Self::from_settings(PlaybackSettings::defaults())
    }

    fn from_settings(settings: PlaybackSettings) -> Self {
        Self {
            volume: settings.volume,
            speech_volume: settings.speech_volume,
            radio_url: settings.radio_url,
            phrases: settings.phrases,
            active: PlaybackMode::Idle,
            active_speech: None,
            last_error: None,
            generation: 0,
        }
    }

    fn settings(&self) -> PlaybackSettings {
        PlaybackSettings {
            volume: self.volume,
            speech_volume: self.speech_volume,
            radio_url: self.radio_url.clone(),
            phrases: self.phrases.clone(),
        }
    }

    fn status(&self) -> PlaybackStatus {
        PlaybackStatus {
            volume: self.volume,
            speech_volume: self.speech_volume,
            radio_url: self.radio_url.clone(),
            active: self.active,
            active_speech: self.active_speech.clone(),
            last_error: self.last_error.clone(),
            phrases: self.phrases.clone(),
        }
    }
}

fn default_phrases() -> Vec<SpeechPhrase> {
    ["Доброе утро", "Пора спать", "Привет"]
        .into_iter()
        .enumerate()
        .map(|(index, text)| SpeechPhrase {
            id: format!("phrase-0000000000000-{:04}", index + 1),
            text: text.to_owned(),
        })
        .collect()
}

fn valid_phrase_id(id: &str) -> bool {
    !id.is_empty() && id.chars().count() <= 64 && !id.chars().any(char::is_control)
}

fn normalize_radio_url(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err("radio URL must not be empty".to_owned());
    }
    if trimmed.chars().count() > PLAYBACK_RADIO_URL_MAX_CHARS {
        return Err(format!(
            "radio URL must be at most {PLAYBACK_RADIO_URL_MAX_CHARS} characters"
        ));
    }
    if trimmed
        .chars()
        .any(|character| character.is_whitespace() || character.is_control())
    {
        return Err("radio URL must not contain whitespace or control characters".to_owned());
    }
    let lower = trimmed.to_ascii_lowercase();
    let Some(rest) = lower
        .strip_prefix("https://")
        .or_else(|| lower.strip_prefix("http://"))
    else {
        return Err("radio URL must start with http:// or https://".to_owned());
    };
    if rest.split('/').next().unwrap_or_default().is_empty() {
        return Err("radio URL must name a host".to_owned());
    }
    Ok(trimmed.to_owned())
}

fn normalize_phrase_text(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err("phrase must not be empty".to_owned());
    }
    if trimmed.chars().count() > PLAYBACK_PHRASE_MAX_CHARS {
        return Err(format!(
            "phrase must be at most {PLAYBACK_PHRASE_MAX_CHARS} characters"
        ));
    }
    if trimmed.chars().any(char::is_control) {
        return Err("phrase must not contain control characters".to_owned());
    }
    Ok(trimmed.to_owned())
}

fn load_playback(directory: Option<&Path>) -> PlaybackSettings {
    let defaults = PlaybackSettings::defaults();
    let Some(directory) = directory else {
        return defaults;
    };
    let path = directory.join(PLAYBACK_FILE);
    let bytes = match std::fs::read(&path) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == ErrorKind::NotFound => return defaults,
        Err(error) => {
            log::warn!(
                "cannot read {}: {error}; using playback defaults",
                path.display()
            );
            return defaults;
        }
    };
    match serde_json::from_slice::<PlaybackSettings>(&bytes) {
        Ok(settings) if settings.valid() => settings,
        Ok(_) => {
            log::warn!(
                "ignoring invalid {}; using playback defaults",
                path.display()
            );
            defaults
        }
        Err(error) => {
            log::warn!(
                "ignoring invalid {}: {error}; using playback defaults",
                path.display()
            );
            defaults
        }
    }
}

fn persist_playback(directory: &Path, settings: &PlaybackSettings) -> std::io::Result<()> {
    let body = serde_json::to_vec(settings).map_err(std::io::Error::other)?;
    let temp = directory.join(PLAYBACK_TEMP);
    std::fs::write(&temp, body)?;
    std::fs::rename(&temp, directory.join(PLAYBACK_FILE))
}

struct NoiseSession {
    name: String,
    started: Instant,
    started_unix_ms: u64,
    target: Duration,
    stopped: Option<Instant>,
    active: bool,
    rows: u64,
    level_sum: f32,
    min: f32,
    max: f32,
    speech_seconds: u64,
    last_level: Option<f32>,
    events: u64,
    last_event: Option<String>,
    last_error: Option<String>,
}

impl NoiseSession {
    fn new(name: String, target: Duration) -> Self {
        Self {
            name,
            started: Instant::now(),
            started_unix_ms: now_millis() as u64,
            target,
            stopped: None,
            active: true,
            rows: 0,
            level_sum: 0.0,
            min: f32::INFINITY,
            max: MIN_DBFS,
            speech_seconds: 0,
            last_level: None,
            events: 0,
            last_event: None,
            last_error: None,
        }
    }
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

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
struct AudioTuning {
    gain_db: f32,
    vad_dbfs: f32,
}

impl AudioTuning {
    fn defaults() -> Self {
        Self {
            gain_db: AUDIO_GAIN_DB,
            vad_dbfs: AUDIO_VAD_DBFS,
        }
    }

    fn valid(self) -> bool {
        (AUDIO_GAIN_MIN_DB..=AUDIO_GAIN_MAX_DB).contains(&self.gain_db)
            && (AUDIO_VAD_MIN_DBFS..=AUDIO_VAD_MAX_DBFS).contains(&self.vad_dbfs)
    }
}

fn load_tuning(directory: Option<&Path>) -> AudioTuning {
    let defaults = AudioTuning::defaults();
    let Some(directory) = directory else {
        return defaults;
    };
    let path = directory.join(TUNING_FILE);
    let bytes = match std::fs::read(&path) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == ErrorKind::NotFound => return defaults,
        Err(error) => {
            log::warn!(
                "cannot read {}: {error}; using audio defaults",
                path.display()
            );
            return defaults;
        }
    };
    match serde_json::from_slice::<AudioTuning>(&bytes) {
        Ok(tuning) if tuning.valid() => tuning,
        Ok(tuning) => {
            log::warn!(
                "ignoring out-of-range audio tuning (gain {} dB, VAD {} dBFS)",
                tuning.gain_db,
                tuning.vad_dbfs
            );
            defaults
        }
        Err(error) => {
            log::warn!("ignoring invalid {}: {error}", path.display());
            defaults
        }
    }
}

fn persist_tuning(directory: &Path, tuning: &AudioTuning) -> std::io::Result<()> {
    let body = serde_json::to_vec(tuning).map_err(std::io::Error::other)?;
    let temp = directory.join(TUNING_TEMP);
    std::fs::write(&temp, body)?;
    std::fs::rename(&temp, directory.join(TUNING_FILE))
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
        let tuning = load_tuning(Some(&config.directory));
        let playback = load_playback(Some(&config.directory));
        let status = Status {
            enabled: true,
            state: if storage_error.is_some() {
                AudioState::Error
            } else {
                AudioState::Starting
            },
            device: config.device.clone(),
            gain_db: tuning.gain_db,
            vad_dbfs: tuning.vad_dbfs,
            level_dbfs: None,
            peak_dbfs: None,
            speech: false,
            frames: 0,
            restarts: 0,
            last_frame: None,
            last_error: None,
            storage_error,
            last_clip: None,
            noise: None,
            playback: PlaybackRuntime::from_settings(playback),
        };
        let (commands, receiver) = mpsc::channel(4);
        let audio = Arc::new(Self {
            inner: Arc::new(Inner {
                status: RwLock::new(status),
                commands,
                directory: Some(config.directory.clone()),
                max_files: config.max_files,
                max_total_bytes: config.max_total_mb.saturating_mul(1024 * 1024),
                aplay_command: config.aplay_command.clone(),
                mpg123_command: config.mpg123_command.clone(),
                speech_command: config.speech_command.clone(),
                playback_control: tokio::sync::Mutex::new(()),
                playback_task: Mutex::new(None),
            }),
        });
        tokio::spawn(supervise(audio.inner.clone(), config.clone(), receiver));
        audio
    }

    /// A handle with no task behind it. Used when `[audio] enabled = false`
    /// and by tests that only exercise the request path.
    pub fn disabled() -> Arc<Self> {
        let defaults = AudioConfig::default();
        let (commands, _receiver) = mpsc::channel(1);
        Arc::new(Self {
            inner: Arc::new(Inner {
                status: RwLock::new(Status {
                    enabled: false,
                    state: AudioState::Disabled,
                    device: String::new(),
                    gain_db: AUDIO_GAIN_DB,
                    vad_dbfs: AUDIO_VAD_DBFS,
                    level_dbfs: None,
                    peak_dbfs: None,
                    speech: false,
                    frames: 0,
                    restarts: 0,
                    last_frame: None,
                    last_error: None,
                    storage_error: None,
                    last_clip: None,
                    noise: None,
                    playback: PlaybackRuntime::defaults(),
                }),
                commands,
                directory: None,
                max_files: 1,
                max_total_bytes: 1,
                aplay_command: defaults.aplay_command,
                mpg123_command: defaults.mpg123_command,
                speech_command: defaults.speech_command,
                playback_control: tokio::sync::Mutex::new(()),
                playback_task: Mutex::new(None),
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
            vad_dbfs: status.vad_dbfs,
            gain_db: status.gain_db,
            default_vad_dbfs: AUDIO_VAD_DBFS,
            default_gain_db: AUDIO_GAIN_DB,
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
            noise: noise_status(status.noise.as_ref(), now),
            playback: status.playback.status(),
        }
    }

    /// Sets the software radio playback volume. The MAX98357A has no ALSA
    /// mixer, so this value scales every decoded PCM chunk on its way to
    /// `aplay`; a change is heard on the next chunk of an active stream.
    pub fn set_volume(&self, volume: u8) -> Result<AudioStatus, AudioError> {
        self.set_playback_volume(volume, false)
    }

    /// Sets the software speech playback volume independently of the radio
    /// level because synthesized speech is much quieter than a radio stream.
    pub fn set_speech_volume(&self, volume: u8) -> Result<AudioStatus, AudioError> {
        self.set_playback_volume(volume, true)
    }

    fn set_playback_volume(&self, volume: u8, speech: bool) -> Result<AudioStatus, AudioError> {
        let mut status = write_status(&self.inner.status);
        if !status.enabled {
            return Err(AudioError::Disabled);
        }
        if volume > PLAYBACK_VOLUME_MAX {
            return Err(AudioError::Invalid(format!(
                "volume must be in 0..={PLAYBACK_VOLUME_MAX}"
            )));
        }
        let mut settings = status.playback.settings();
        if speech {
            settings.speech_volume = volume;
        } else {
            settings.volume = volume;
        }
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("audio is disabled".to_owned()));
        };
        persist_playback(directory, &settings).map_err(|error| {
            AudioError::Unavailable(format!("cannot save playback settings: {error}"))
        })?;
        if speech {
            status.playback.speech_volume = volume;
        } else {
            status.playback.volume = volume;
        }
        drop(status);
        Ok(self.status())
    }

    /// Adds one phrase to the speech list and persists it beside the clips.
    pub fn add_phrase(&self, text: &str) -> Result<AudioStatus, AudioError> {
        let mut status = write_status(&self.inner.status);
        if !status.enabled {
            return Err(AudioError::Disabled);
        }
        let text = normalize_phrase_text(text).map_err(AudioError::Invalid)?;
        if status.playback.phrases.len() >= PLAYBACK_PHRASE_MAX_COUNT {
            return Err(AudioError::Invalid(format!(
                "the phrase list holds at most {PLAYBACK_PHRASE_MAX_COUNT} phrases"
            )));
        }
        let phrase = SpeechPhrase {
            id: next_phrase_id(&status.playback.phrases),
            text,
        };
        let mut settings = status.playback.settings();
        settings.phrases.push(phrase.clone());
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("audio is disabled".to_owned()));
        };
        persist_playback(directory, &settings).map_err(|error| {
            AudioError::Unavailable(format!("cannot save playback settings: {error}"))
        })?;
        status.playback.phrases.push(phrase);
        drop(status);
        Ok(self.status())
    }

    /// Removes one phrase from the persisted list. An active utterance keeps
    /// playing because its text was copied when synthesis started.
    pub fn delete_phrase(&self, id: &str) -> Result<AudioStatus, AudioError> {
        let mut status = write_status(&self.inner.status);
        if !status.enabled {
            return Err(AudioError::Disabled);
        }
        let Some(index) = status.playback.phrases.iter().position(|p| p.id == id) else {
            return Err(AudioError::NotFound);
        };
        let mut settings = status.playback.settings();
        settings.phrases.remove(index);
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("audio is disabled".to_owned()));
        };
        persist_playback(directory, &settings).map_err(|error| {
            AudioError::Unavailable(format!("cannot save playback settings: {error}"))
        })?;
        status.playback.phrases.remove(index);
        drop(status);
        Ok(self.status())
    }

    /// Starts an online radio stream, replacing any active playback. The URL
    /// is validated and remembered before the decoder starts; a later network
    /// or decoder failure is reported in the status while the card stays idle.
    pub async fn play_radio(&self, url: Option<&str>) -> Result<AudioStatus, AudioError> {
        let _control = self.inner.playback_control.lock().await;
        {
            let status = read_status(&self.inner.status);
            if !status.enabled {
                return Err(AudioError::Disabled);
            }
        }
        let url = match url {
            Some(raw) => normalize_radio_url(raw).map_err(AudioError::Invalid)?,
            None => read_status(&self.inner.status).playback.radio_url.clone(),
        };
        let changed = read_status(&self.inner.status).playback.radio_url != url;
        if changed {
            let mut settings = read_status(&self.inner.status).playback.settings();
            settings.radio_url = url.clone();
            let Some(directory) = &self.inner.directory else {
                return Err(AudioError::Unavailable("audio is disabled".to_owned()));
            };
            persist_playback(directory, &settings).map_err(|error| {
                AudioError::Unavailable(format!("cannot save playback settings: {error}"))
            })?;
            write_status(&self.inner.status).playback.radio_url = url.clone();
        }
        stop_playback_task(&self.inner).await;
        let stream = match spawn_radio(&self.inner, &url) {
            Ok(stream) => stream,
            Err(message) => {
                let message = truncate(message);
                let mut status = write_status(&self.inner.status);
                status.playback.active = PlaybackMode::Idle;
                status.playback.active_speech = None;
                status.playback.last_error = Some(message.clone());
                status.playback.generation = status.playback.generation.wrapping_add(1);
                drop(status);
                return Err(AudioError::Unavailable(message));
            }
        };
        let generation = {
            let mut status = write_status(&self.inner.status);
            status.playback.active = PlaybackMode::Radio;
            status.playback.active_speech = None;
            status.playback.last_error = None;
            status.playback.generation = status.playback.generation.wrapping_add(1);
            status.playback.generation
        };
        let inner = self.inner.clone();
        let (cancel, receiver) = oneshot::channel();
        let task = tokio::spawn(async move {
            tokio::select! {
                biased;
                _ = receiver => {}
                result = run_radio(&inner, stream) => {
                    finish_playback(&inner, generation, result.err());
                }
            }
        });
        *lock_playback_task(&self.inner) = Some(PlaybackTask {
            cancel: Some(cancel),
            task,
        });
        Ok(self.status())
    }

    /// Stops whichever playback source is active. Idempotent so the Stop
    /// button can always clear a stream or an error banner.
    pub async fn stop_playback(&self) -> Result<AudioStatus, AudioError> {
        let _control = self.inner.playback_control.lock().await;
        if !read_status(&self.inner.status).enabled {
            return Err(AudioError::Disabled);
        }
        stop_playback_task(&self.inner).await;
        let mut status = write_status(&self.inner.status);
        status.playback.active = PlaybackMode::Idle;
        status.playback.active_speech = None;
        status.playback.last_error = None;
        status.playback.generation = status.playback.generation.wrapping_add(1);
        drop(status);
        Ok(self.status())
    }

    /// Speaks one saved phrase through `espeak-ng` and `aplay`. Synthesis runs
    /// before the current stream is interrupted, so a missing voice or a bad
    /// WAV does not silence a station that was playing.
    pub async fn speak_phrase(&self, id: &str) -> Result<AudioStatus, AudioError> {
        let _control = self.inner.playback_control.lock().await;
        let text = {
            let status = read_status(&self.inner.status);
            if !status.enabled {
                return Err(AudioError::Disabled);
            }
            status
                .playback
                .phrases
                .iter()
                .find(|phrase| phrase.id == id)
                .map(|phrase| phrase.text.clone())
        };
        let Some(text) = text else {
            return Err(AudioError::NotFound);
        };
        let wav = match generate_speech(&self.inner, &text).await {
            Ok(wav) => wav,
            Err(message) => {
                let message = truncate(message);
                write_status(&self.inner.status).playback.last_error = Some(message.clone());
                return Err(AudioError::Unavailable(message));
            }
        };
        stop_playback_task(&self.inner).await;
        let (sink, stdin) = match spawn_aplay(&self.inner, wav.channels, wav.sample_rate_hz) {
            Ok(pair) => pair,
            Err(message) => {
                let message = truncate(message);
                let mut status = write_status(&self.inner.status);
                status.playback.active = PlaybackMode::Idle;
                status.playback.active_speech = None;
                status.playback.last_error = Some(message.clone());
                status.playback.generation = status.playback.generation.wrapping_add(1);
                drop(status);
                return Err(AudioError::Unavailable(message));
            }
        };
        let generation = {
            let mut status = write_status(&self.inner.status);
            status.playback.active = PlaybackMode::Speech;
            status.playback.active_speech = Some(text);
            status.playback.last_error = None;
            status.playback.generation = status.playback.generation.wrapping_add(1);
            status.playback.generation
        };
        let inner = self.inner.clone();
        let (cancel, receiver) = oneshot::channel();
        let task = tokio::spawn(async move {
            tokio::select! {
                biased;
                _ = receiver => {}
                result = run_speech(&inner, sink, stdin, wav.pcm) => {
                    finish_playback(&inner, generation, result.err());
                }
            }
        });
        *lock_playback_task(&self.inner) = Some(PlaybackTask {
            cancel: Some(cancel),
            task,
        });
        Ok(self.status())
    }

    /// Changes the runtime input gain and/or VAD threshold. Both values are
    /// stored next to the clips so a reboot keeps the operator's choice; the
    /// compiled `robot.toml` numbers remain the defaults the UI can restore.
    pub fn set_tuning(
        &self,
        gain_db: Option<f32>,
        vad_dbfs: Option<f32>,
    ) -> Result<AudioStatus, AudioError> {
        let mut status = write_status(&self.inner.status);
        if !status.enabled {
            return Err(AudioError::Disabled);
        }
        let tuning = AudioTuning {
            gain_db: gain_db.unwrap_or(status.gain_db),
            vad_dbfs: vad_dbfs.unwrap_or(status.vad_dbfs),
        };
        if !(AUDIO_GAIN_MIN_DB..=AUDIO_GAIN_MAX_DB).contains(&tuning.gain_db) {
            return Err(AudioError::Invalid(format!(
                "gainDb must be in {AUDIO_GAIN_MIN_DB}..={AUDIO_GAIN_MAX_DB} dB"
            )));
        }
        if !(AUDIO_VAD_MIN_DBFS..=AUDIO_VAD_MAX_DBFS).contains(&tuning.vad_dbfs) {
            return Err(AudioError::Invalid(format!(
                "vadDbfs must be in {AUDIO_VAD_MIN_DBFS}..={AUDIO_VAD_MAX_DBFS} dBFS"
            )));
        }
        if let Some(directory) = &self.inner.directory {
            persist_tuning(directory, &tuning).map_err(|error| {
                AudioError::Unavailable(format!("cannot save audio tuning: {error}"))
            })?;
        }
        status.gain_db = tuning.gain_db;
        status.vad_dbfs = tuning.vad_dbfs;
        drop(status);
        Ok(self.status())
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
            AudioState::NoSignal => {
                return Err(AudioError::Unavailable(NO_SIGNAL_REASON.to_owned()));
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

    /// Starts a CSV noise log. The file is created before the status flips to
    /// active, so the capture loop never appends to a header-less file. The
    /// capture task itself keeps running; this only adds a writer.
    pub async fn start_noise(&self, hours: f32) -> Result<NoiseStatus, AudioError> {
        if !hours.is_finite() || hours <= 0.0 {
            return Err(AudioError::Invalid(
                "log length must be a positive number of hours".to_owned(),
            ));
        }
        let hours = hours.clamp(NOISE_MIN_HOURS, NOISE_MAX_HOURS);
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
            AudioState::NoSignal => {
                return Err(AudioError::Unavailable(NO_SIGNAL_REASON.to_owned()));
            }
            AudioState::Listening | AudioState::Recording => {}
        }
        let already_active = {
            let status = read_status(&self.inner.status);
            status.noise.as_ref().is_some_and(|session| session.active)
        };
        if already_active {
            return Err(AudioError::Busy);
        }
        let Some(directory) = self
            .inner
            .directory
            .as_ref()
            .map(|root| root.join(NOISE_DIR))
        else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        if let Err(error) = tokio::fs::create_dir_all(&directory).await {
            return Err(AudioError::Unavailable(format!(
                "cannot create {}: {error}",
                directory.display()
            )));
        }
        let quota_directory = directory.clone();
        match tokio::task::spawn_blocking(move || {
            enforce_noise_quota(&quota_directory)?;
            enforce_event_quota(&quota_directory)
        })
        .await
        {
            Ok(Ok(())) => {}
            Ok(Err(error)) => {
                return Err(AudioError::Unavailable(format!(
                    "cannot prune noise logs: {error}"
                )));
            }
            Err(error) => {
                return Err(AudioError::Unavailable(format!(
                    "noise log pruning task failed: {error}"
                )));
            }
        }

        let name = noise_name(now_millis(), NOISE_COUNTER.fetch_add(1, Ordering::Relaxed));
        let path = directory.join(&name);
        if let Err(error) = tokio::fs::write(&path, NOISE_HEADER).await {
            return Err(AudioError::Unavailable(format!(
                "cannot write {name}: {error}"
            )));
        }
        let target = Duration::from_secs_f32(hours * 3600.0);
        let session = NoiseSession::new(name, target);
        let status = {
            let mut status = write_status(&self.inner.status);
            if status.noise.as_ref().is_some_and(|session| session.active) {
                None
            } else {
                status.noise = Some(session);
                Some(noise_status(status.noise.as_ref(), Instant::now()))
            }
        };
        match status {
            Some(status) => Ok(status),
            None => {
                let _ = tokio::fs::remove_file(&path).await;
                Err(AudioError::Busy)
            }
        }
    }

    /// Stops the active noise log. The capture loop notices the flag on its next
    /// frame, flushes the partial second and closes the file; the response can
    /// therefore miss at most the last sub-second row.
    pub fn stop_noise(&self) -> Result<NoiseStatus, AudioError> {
        let mut status = write_status(&self.inner.status);
        if !status.enabled {
            return Err(AudioError::Disabled);
        }
        let Some(session) = status.noise.as_mut() else {
            return Err(AudioError::Invalid("noise log is not running".to_owned()));
        };
        if session.active {
            session.active = false;
            session.stopped = Some(Instant::now());
        }
        Ok(noise_status(status.noise.as_ref(), Instant::now()))
    }

    /// Reads a generated CSV log or event clip. Only names created by
    /// `start_noise` and the event tap pass the validation, so the path cannot
    /// escape the noise directory.
    pub async fn read_noise(&self, name: &str) -> Result<Vec<u8>, AudioError> {
        if !valid_noise_name(name) && !valid_event_name(name) {
            return Err(AudioError::Invalid("invalid noise log name".to_owned()));
        }
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let path = directory.join(NOISE_DIR).join(name);
        match tokio::fs::read(&path).await {
            Ok(bytes) => Ok(bytes),
            Err(error) if error.kind() == ErrorKind::NotFound => Err(AudioError::NotFound),
            Err(error) => Err(AudioError::Unavailable(format!(
                "cannot read {name}: {error}"
            ))),
        }
    }

    /// Reads the noise CSV as a downsampled timeline for the chart. Rows are
    /// located by header name, so a file from an older build without the local
    /// timestamp still loads.
    pub async fn read_noise_points(&self, name: &str) -> Result<NoisePoints, AudioError> {
        if !valid_noise_name(name) {
            return Err(AudioError::Invalid("invalid noise log name".to_owned()));
        }
        let bytes = self.read_noise(name).await?;
        let name = name.to_owned();
        tokio::task::spawn_blocking(move || {
            let text = String::from_utf8_lossy(&bytes);
            let rows = parse_noise_rows(&text);
            let (points, bucket_seconds) = downsample_noise(&rows);
            NoisePoints {
                name,
                rows: rows.len() as u64,
                bucket_seconds,
                points,
            }
        })
        .await
        .map_err(|error| AudioError::Unavailable(format!("noise points task failed: {error}")))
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

    /// Lists saved clips, newest first, with their optional operator labels.
    pub async fn list_clips(&self) -> Result<Vec<ClipSummary>, AudioError> {
        let Some(directory) = self.inner.directory.clone() else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        tokio::task::spawn_blocking(move || list_clips_in(&directory))
            .await
            .map_err(|error| AudioError::Unavailable(format!("clip list task failed: {error}")))?
            .map_err(|error| AudioError::Unavailable(format!("cannot list clips: {error}")))
    }

    /// Sets or clears the human-readable label of an existing clip. The label
    /// stays out of the generated WAV name, so the quota and download path keep
    /// using the validated id and arbitrary UTF-8 names never touch a path.
    pub async fn rename_clip(&self, name: &str, label: &str) -> Result<ClipSummary, AudioError> {
        if !valid_clip_name(name) {
            return Err(AudioError::Invalid("invalid clip name".to_owned()));
        }
        let label = normalize_clip_label(label).map_err(AudioError::Invalid)?;
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let path = directory.join(name);
        let metadata = match tokio::fs::metadata(&path).await {
            Ok(metadata) => metadata,
            Err(error) if error.kind() == ErrorKind::NotFound => return Err(AudioError::NotFound),
            Err(error) => {
                return Err(AudioError::Unavailable(format!(
                    "cannot read {name}: {error}"
                )));
            }
        };
        let sidecar = clip_label_path(&path);
        match &label {
            Some(text) => {
                tokio::fs::write(&sidecar, text.as_bytes())
                    .await
                    .map_err(|error| {
                        AudioError::Unavailable(format!("cannot save clip name: {error}"))
                    })?;
            }
            None => match tokio::fs::remove_file(&sidecar).await {
                Ok(()) => {}
                Err(error) if error.kind() == ErrorKind::NotFound => {}
                Err(error) => {
                    return Err(AudioError::Unavailable(format!(
                        "cannot clear clip name: {error}"
                    )));
                }
            },
        }
        let bytes = metadata.len();
        Ok(ClipSummary {
            name: name.to_owned(),
            label,
            bytes,
            seconds: clip_seconds(bytes),
            created_ms: clip_created_ms(name).unwrap_or(0),
        })
    }

    /// Deletes one saved clip and its label sidecar. The in-memory last clip
    /// is cleared when it names the deleted file so the card cannot show a
    /// stale playback link.
    pub async fn delete_clip(&self, name: &str) -> Result<(), AudioError> {
        if !valid_clip_name(name) {
            return Err(AudioError::Invalid("invalid clip name".to_owned()));
        }
        let Some(directory) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let path = directory.join(name);
        match tokio::fs::remove_file(&path).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => return Err(AudioError::NotFound),
            Err(error) => {
                return Err(AudioError::Unavailable(format!(
                    "cannot delete {name}: {error}"
                )));
            }
        }
        match tokio::fs::remove_file(clip_label_path(&path)).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => log::warn!("cannot remove clip name for {name}: {error}"),
        }
        let mut status = write_status(&self.inner.status);
        if status
            .last_clip
            .as_ref()
            .is_some_and(|clip| clip.name == name)
        {
            status.last_clip = None;
        }
        Ok(())
    }

    /// Lists saved noise logs, newest first, with their optional operator
    /// labels and whether the log is still recording.
    pub async fn list_noise(&self) -> Result<Vec<NoiseSummary>, AudioError> {
        let Some(directory) = self.inner.directory.clone() else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let active = read_status(&self.inner.status)
            .noise
            .as_ref()
            .filter(|session| session.active)
            .map(|session| session.name.clone());
        tokio::task::spawn_blocking(move || {
            list_noise_in(&directory.join(NOISE_DIR), active.as_deref())
        })
        .await
        .map_err(|error| AudioError::Unavailable(format!("noise list task failed: {error}")))?
        .map_err(|error| AudioError::Unavailable(format!("cannot list noise logs: {error}")))
    }

    /// Sets or clears the human-readable label of an existing noise log. The
    /// label lives in a sidecar so the CSV name and quota stay untouched.
    pub async fn rename_noise(&self, name: &str, label: &str) -> Result<NoiseSummary, AudioError> {
        if !valid_noise_name(name) {
            return Err(AudioError::Invalid("invalid noise log name".to_owned()));
        }
        let label = normalize_noise_label(label).map_err(AudioError::Invalid)?;
        let Some(root) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let directory = root.join(NOISE_DIR);
        let path = directory.join(name);
        let metadata = match tokio::fs::metadata(&path).await {
            Ok(metadata) => metadata,
            Err(error) if error.kind() == ErrorKind::NotFound => return Err(AudioError::NotFound),
            Err(error) => {
                return Err(AudioError::Unavailable(format!(
                    "cannot read {name}: {error}"
                )));
            }
        };
        let sidecar = clip_label_path(&path);
        match &label {
            Some(text) => {
                tokio::fs::write(&sidecar, text.as_bytes())
                    .await
                    .map_err(|error| {
                        AudioError::Unavailable(format!("cannot save noise log name: {error}"))
                    })?;
            }
            None => match tokio::fs::remove_file(&sidecar).await {
                Ok(()) => {}
                Err(error) if error.kind() == ErrorKind::NotFound => {}
                Err(error) => {
                    return Err(AudioError::Unavailable(format!(
                        "cannot clear noise log name: {error}"
                    )));
                }
            },
        }
        let active = read_status(&self.inner.status)
            .noise
            .as_ref()
            .is_some_and(|session| session.active && session.name == name);
        Ok(NoiseSummary {
            name: name.to_owned(),
            label,
            bytes: metadata.len(),
            created_ms: noise_created_ms(name).unwrap_or(0),
            active,
        })
    }

    /// Deletes one saved noise log and its label sidecar. A log that is still
    /// recording cannot be removed; stop it first so the writer never races a
    /// missing file.
    pub async fn delete_noise(&self, name: &str) -> Result<(), AudioError> {
        if !valid_noise_name(name) {
            return Err(AudioError::Invalid("invalid noise log name".to_owned()));
        }
        {
            let status = read_status(&self.inner.status);
            if status
                .noise
                .as_ref()
                .is_some_and(|session| session.active && session.name == name)
            {
                return Err(AudioError::Invalid(
                    "stop the noise log before deleting it".to_owned(),
                ));
            }
        }
        let Some(root) = &self.inner.directory else {
            return Err(AudioError::Unavailable("microphone is disabled".to_owned()));
        };
        let path = root.join(NOISE_DIR).join(name);
        match tokio::fs::remove_file(&path).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => return Err(AudioError::NotFound),
            Err(error) => {
                return Err(AudioError::Unavailable(format!(
                    "cannot delete {name}: {error}"
                )));
            }
        }
        match tokio::fs::remove_file(clip_label_path(&path)).await {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => log::warn!("cannot remove noise log name for {name}: {error}"),
        }
        let mut status = write_status(&self.inner.status);
        if status
            .noise
            .as_ref()
            .is_some_and(|session| !session.active && session.name == name)
        {
            status.noise = None;
        }
        Ok(())
    }
}

fn list_clips_in(directory: &Path) -> std::io::Result<Vec<ClipSummary>> {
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
        let metadata = entry.metadata()?;
        if !metadata.is_file() {
            continue;
        }
        let bytes = metadata.len();
        let label = read_clip_label(directory, name);
        clips.push(ClipSummary {
            name: name.to_owned(),
            label,
            bytes,
            seconds: clip_seconds(bytes),
            created_ms: clip_created_ms(name).unwrap_or(0),
        });
    }
    // Generated names start with a zero-padded millisecond stamp, so lexical
    // order is write order even when the filesystem has coarse mtimes.
    clips.sort_by(|left, right| right.name.cmp(&left.name));
    Ok(clips)
}

fn list_noise_in(directory: &Path, active: Option<&str>) -> std::io::Result<Vec<NoiseSummary>> {
    let mut logs = Vec::new();
    for entry in std::fs::read_dir(directory)? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        if !valid_noise_name(name) {
            continue;
        }
        let metadata = entry.metadata()?;
        if !metadata.is_file() {
            continue;
        }
        logs.push(NoiseSummary {
            name: name.to_owned(),
            label: read_clip_label(directory, name),
            bytes: metadata.len(),
            created_ms: noise_created_ms(name).unwrap_or(0),
            active: active == Some(name),
        });
    }
    logs.sort_by(|left, right| right.name.cmp(&left.name));
    Ok(logs)
}

fn noise_created_ms(name: &str) -> Option<u64> {
    let rest = name
        .strip_prefix(NOISE_PREFIX)?
        .strip_suffix(NOISE_SUFFIX)?;
    rest.split('-').next()?.parse().ok()
}

fn normalize_noise_label(raw: &str) -> Result<Option<String>, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    if trimmed.chars().count() > CLIP_LABEL_MAX_CHARS {
        return Err(format!(
            "noise log name must be at most {CLIP_LABEL_MAX_CHARS} characters"
        ));
    }
    if trimmed.chars().any(char::is_control) {
        return Err("noise log name must not contain control characters".to_owned());
    }
    Ok(Some(trimmed.to_owned()))
}

fn normalize_clip_label(raw: &str) -> Result<Option<String>, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    if trimmed.chars().count() > CLIP_LABEL_MAX_CHARS {
        return Err(format!(
            "clip name must be at most {CLIP_LABEL_MAX_CHARS} characters"
        ));
    }
    if trimmed.chars().any(char::is_control) {
        return Err("clip name must not contain control characters".to_owned());
    }
    Ok(Some(trimmed.to_owned()))
}

fn clip_label_path(clip: &Path) -> PathBuf {
    let mut name = clip.as_os_str().to_os_string();
    name.push(CLIP_LABEL_SUFFIX);
    PathBuf::from(name)
}

fn read_clip_label(directory: &Path, name: &str) -> Option<String> {
    let text = std::fs::read_to_string(clip_label_path(&directory.join(name))).ok()?;
    normalize_clip_label(&text).ok().flatten()
}

fn clip_seconds(bytes: u64) -> f32 {
    bytes.saturating_sub(44) as f32 / (AUDIO_SAMPLE_RATE_HZ as f32 * 2.0)
}

fn clip_created_ms(name: &str) -> Option<u64> {
    let rest = name.strip_prefix(CLIP_PREFIX)?.strip_suffix(CLIP_SUFFIX)?;
    rest.split('-').next()?.parse().ok()
}

fn next_phrase_id(existing: &[SpeechPhrase]) -> String {
    loop {
        let id = format!(
            "phrase-{:013}-{:04}",
            now_millis(),
            PHRASE_COUNTER.fetch_add(1, Ordering::Relaxed)
        );
        if !existing.iter().any(|phrase| phrase.id == id) {
            return id;
        }
    }
}

fn lock_playback_task(inner: &Inner) -> std::sync::MutexGuard<'_, Option<PlaybackTask>> {
    inner
        .playback_task
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

async fn stop_playback_task(inner: &Inner) {
    let handle = { lock_playback_task(inner).take() };
    let Some(task) = handle else {
        return;
    };
    let PlaybackTask { cancel, mut task } = task;
    if let Some(cancel) = cancel {
        let _ = cancel.send(());
    }
    let joined = tokio::time::timeout(PLAYBACK_STOP_TIMEOUT, &mut task).await;
    if joined.is_err() {
        task.abort();
        let _ = task.await;
    }
}

fn finish_playback(inner: &Inner, generation: u64, error: Option<String>) {
    let mut status = write_status(&inner.status);
    if status.playback.generation != generation {
        return;
    }
    status.playback.active = PlaybackMode::Idle;
    status.playback.active_speech = None;
    if let Some(message) = error {
        log::warn!("audio playback: {message}");
        status.playback.last_error = Some(truncate(message));
    }
}

/// Scales interleaved S16_LE PCM by a quadratic volume curve. The square gives
/// the lower half of the slider finer steps on the fixed-gain MAX98357A.
fn scale_pcm(pcm: &mut [u8], volume: u8) {
    let volume = volume.min(PLAYBACK_VOLUME_MAX);
    if volume == PLAYBACK_VOLUME_MAX {
        return;
    }
    if volume == 0 {
        pcm.fill(0);
        return;
    }
    let factor = (volume as f32 / PLAYBACK_VOLUME_MAX as f32).powi(2);
    for pair in pcm.as_chunks_mut::<2>().0 {
        let sample = i16::from_le_bytes(*pair) as f32 * factor;
        let sample = sample.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
        *pair = sample.to_le_bytes();
    }
}

struct PcmWave {
    sample_rate_hz: u32,
    channels: u16,
    pcm: Vec<u8>,
}

/// Reads the fmt and data chunks of the WAV that `espeak-ng --stdout` emits.
/// Its streaming header may leave the data length at a huge placeholder, so a
/// data chunk that runs past the buffer takes the remaining bytes.
fn parse_pcm_wave(bytes: &[u8]) -> Result<PcmWave, String> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("speech output is not a WAV stream".to_owned());
    }
    let mut offset = 12usize;
    let mut format: Option<(u16, u16, u32, u16)> = None;
    let mut pcm: Option<&[u8]> = None;
    while offset + 8 <= bytes.len() {
        let id = &bytes[offset..offset + 4];
        let size = u32::from_le_bytes(
            bytes[offset + 4..offset + 8]
                .try_into()
                .expect("chunk size"),
        ) as usize;
        offset += 8;
        if id == b"fmt " {
            if size < 16 || offset + 16 > bytes.len() {
                return Err("speech WAV has a truncated fmt chunk".to_owned());
            }
            let chunk = &bytes[offset..offset + size.min(bytes.len() - offset)];
            let tag = u16::from_le_bytes(chunk[0..2].try_into().expect("format tag"));
            let channels = u16::from_le_bytes(chunk[2..4].try_into().expect("channels"));
            let rate = u32::from_le_bytes(chunk[4..8].try_into().expect("sample rate"));
            let bits = u16::from_le_bytes(chunk[14..16].try_into().expect("sample bits"));
            format = Some((tag, channels, rate, bits));
        } else if id == b"data" {
            pcm = Some(if size == 0 || offset + size > bytes.len() {
                &bytes[offset..]
            } else {
                &bytes[offset..offset + size]
            });
            break;
        }
        let advance = size.saturating_add(size & 1);
        let Some(next) = offset.checked_add(advance) else {
            break;
        };
        if next > bytes.len() {
            break;
        }
        offset = next;
    }
    let (tag, channels, sample_rate_hz, bits) =
        format.ok_or_else(|| "speech WAV has no fmt chunk".to_owned())?;
    if tag != 1 || bits != 16 || !(1..=2).contains(&channels) || sample_rate_hz == 0 {
        return Err("speech WAV must be 16-bit PCM mono or stereo".to_owned());
    }
    let pcm = pcm.ok_or_else(|| "speech WAV has no data chunk".to_owned())?;
    let len = pcm.len() & !1;
    if len == 0 {
        return Err("speech WAV has no audio".to_owned());
    }
    Ok(PcmWave {
        sample_rate_hz,
        channels,
        pcm: pcm[..len].to_vec(),
    })
}

/// Picks the espeak-ng voice from the phrase script: Cyrillic phrases are
/// spoken with the Ukrainian voice, everything else with English. The list
/// carries no per-phrase language field, so the text itself is the selector.
fn speech_voice_for(text: &str) -> &'static str {
    if text
        .chars()
        .any(|character| ('\u{0400}'..='\u{04FF}').contains(&character))
    {
        SPEECH_VOICE_UK
    } else {
        SPEECH_VOICE_EN
    }
}

async fn generate_speech(inner: &Inner, text: &str) -> Result<PcmWave, String> {
    let child = Command::new(&inner.speech_command)
        .arg("-v")
        .arg(speech_voice_for(text))
        .arg("-s")
        .arg(SPEECH_RATE_WPM.to_string())
        .arg("--stdout")
        .arg("--")
        .arg(text)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()
        .map_err(|error| format!("cannot start {}: {error}", inner.speech_command))?;
    let output = match tokio::time::timeout(SPEECH_GENERATE_TIMEOUT, child.wait_with_output()).await
    {
        Ok(Ok(output)) => output,
        Ok(Err(error)) => return Err(format!("speech generation failed: {error}")),
        Err(_) => return Err("speech generation timed out".to_owned()),
    };
    if !output.status.success() {
        let tail = String::from_utf8_lossy(&output.stderr).trim().to_owned();
        return Err(if tail.is_empty() {
            format!("{} exited ({})", inner.speech_command, output.status)
        } else {
            format!(
                "{} exited ({}): {}",
                inner.speech_command,
                output.status,
                truncate(tail)
            )
        });
    }
    parse_pcm_wave(&output.stdout)
}

struct AplaySink {
    child: Child,
    stderr: Option<tokio::task::JoinHandle<()>>,
    tail: Arc<Mutex<String>>,
}

fn spawn_aplay(inner: &Inner, channels: u16, rate: u32) -> Result<(AplaySink, ChildStdin), String> {
    let device = read_status(&inner.status).device.clone();
    let mut command = Command::new(&inner.aplay_command);
    command
        .arg("-q")
        .arg("-D")
        .arg(&device)
        .arg("-t")
        .arg("raw")
        .arg("-f")
        .arg("S16_LE")
        .arg("-c")
        .arg(channels.to_string())
        .arg("-r")
        .arg(rate.to_string())
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    let mut child = command
        .spawn()
        .map_err(|error| format!("cannot start {}: {error}", inner.aplay_command))?;
    let Some(stdin) = child.stdin.take() else {
        return Err(format!("{} produced no stdin", inner.aplay_command));
    };
    let tail = Arc::new(Mutex::new(String::new()));
    let stderr = child
        .stderr
        .take()
        .map(|stderr| tokio::spawn(drain_stderr(stderr, tail.clone())));
    Ok((
        AplaySink {
            child,
            stderr,
            tail,
        },
        stdin,
    ))
}

fn tail_text(tail: &Arc<Mutex<String>>) -> String {
    tail.lock().map(|tail| tail.clone()).unwrap_or_default()
}

async fn finish_aplay(mut sink: AplaySink) -> Result<(), String> {
    let status = sink
        .child
        .wait()
        .await
        .map_err(|error| format!("aplay wait failed: {error}"))?;
    if let Some(task) = sink.stderr.take() {
        let _ = task.await;
    }
    if status.success() {
        return Ok(());
    }
    let tail = tail_text(&sink.tail);
    if tail.is_empty() {
        Err(format!("aplay exited ({status})"))
    } else {
        Err(format!("aplay exited ({status}): {tail}"))
    }
}

async fn run_speech(
    inner: &Inner,
    sink: AplaySink,
    mut stdin: ChildStdin,
    pcm: Vec<u8>,
) -> Result<(), String> {
    for chunk in pcm.chunks(PLAYBACK_CHUNK_BYTES) {
        let mut buffer = chunk.to_vec();
        scale_pcm(
            &mut buffer,
            read_status(&inner.status).playback.speech_volume,
        );
        if let Err(error) = stdin.write_all(&buffer).await {
            drop(stdin);
            return Err(match finish_aplay(sink).await {
                Err(detail) => format!("playback write failed: {error} ({detail})"),
                Ok(()) => format!("playback write failed: {error}"),
            });
        }
    }
    drop(stdin);
    finish_aplay(sink).await
}

struct RadioStream {
    source: Child,
    source_stdout: ChildStdout,
    source_stderr: Option<tokio::task::JoinHandle<()>>,
    source_tail: Arc<Mutex<String>>,
    sink: AplaySink,
    sink_stdin: ChildStdin,
}

fn spawn_radio(inner: &Inner, url: &str) -> Result<RadioStream, String> {
    let mut source = Command::new(&inner.mpg123_command)
        .arg("-q")
        .arg("-s")
        .arg("-r")
        .arg(RADIO_SAMPLE_RATE_HZ.to_string())
        .arg(url)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()
        .map_err(|error| format!("cannot start {}: {error}", inner.mpg123_command))?;
    let Some(source_stdout) = source.stdout.take() else {
        return Err(format!("{} produced no stdout", inner.mpg123_command));
    };
    let source_tail = Arc::new(Mutex::new(String::new()));
    let source_stderr = source
        .stderr
        .take()
        .map(|stderr| tokio::spawn(drain_stderr(stderr, source_tail.clone())));
    let (sink, sink_stdin) = spawn_aplay(inner, RADIO_CHANNELS, RADIO_SAMPLE_RATE_HZ)?;
    Ok(RadioStream {
        source,
        source_stdout,
        source_stderr,
        source_tail,
        sink,
        sink_stdin,
    })
}

async fn run_radio(inner: &Inner, stream: RadioStream) -> Result<(), String> {
    let RadioStream {
        mut source,
        mut source_stdout,
        source_stderr,
        source_tail,
        sink,
        mut sink_stdin,
    } = stream;
    let mut buffer = vec![0u8; PLAYBACK_CHUNK_BYTES];
    let mut pending = Vec::with_capacity(PLAYBACK_CHUNK_BYTES + 1);
    let copy_error = loop {
        let count = match source_stdout.read(&mut buffer).await {
            Ok(0) => break None,
            Ok(count) => count,
            Err(error) => break Some(format!("cannot read radio stream: {error}")),
        };
        pending.extend_from_slice(&buffer[..count]);
        let usable = pending.len() & !1;
        if usable == 0 {
            continue;
        }
        scale_pcm(
            &mut pending[..usable],
            read_status(&inner.status).playback.volume,
        );
        if let Err(error) = sink_stdin.write_all(&pending[..usable]).await {
            break Some(format!("cannot write playback: {error}"));
        }
        pending.drain(..usable);
    };
    if let Some(error) = copy_error {
        drop(sink_stdin);
        drop(source_stdout);
        let _ = source.kill().await;
        let _ = source.wait().await;
        let sink_error = finish_aplay(sink).await.err();
        return Err(match sink_error {
            Some(detail) => format!("{error} ({detail})"),
            None => error,
        });
    }
    drop(sink_stdin);
    drop(source_stdout);
    let source_status = source
        .wait()
        .await
        .map_err(|error| format!("{} wait failed: {error}", inner.mpg123_command))?;
    if let Some(task) = source_stderr {
        let _ = task.await;
    }
    if !source_status.success() {
        let _ = finish_aplay(sink).await;
        let tail = tail_text(&source_tail);
        return Err(if tail.is_empty() {
            format!("{} exited ({source_status})", inner.mpg123_command)
        } else {
            format!("{} exited ({source_status}): {tail}", inner.mpg123_command)
        });
    }
    finish_aplay(sink).await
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
    let mut noise = open_noise_writer(inner).await;
    let mut events = EventTap::new(noise_events(inner));
    let mut frames = 0u64;
    let mut constant_frames = 0u32;
    let no_signal_frames = (NO_SIGNAL_HOLD_MS / FRAME_MS).max(1);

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
            if let Some(writer) = noise.as_mut() {
                if let Err(error) = writer.flush(inner).await {
                    stop_noise_with_error(inner, error.to_string());
                }
            }
            if let Some(finished) = events.take_partial() {
                write_event_clip(inner, finished).await;
            }
            if let Some(task) = stderr_task {
                task.abort();
            }
            return (reason, frames);
        }

        frames = frames.saturating_add(1);
        let constant = frame_is_constant(&frame);
        constant_frames = if constant {
            constant_frames.saturating_add(1)
        } else {
            0
        };
        let no_signal = constant_frames >= no_signal_frames;
        let (gain_db, vad_dbfs) = {
            let status = read_status(&inner.status);
            (status.gain_db, status.vad_dbfs)
        };
        apply_gain(&mut frame, gain_db);
        let level = frame_dbfs(&frame);
        vad.threshold_dbfs = vad_dbfs;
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
            let next_state = if no_signal {
                AudioState::NoSignal
            } else if record.is_some() {
                AudioState::Recording
            } else if constant_frames == 0
                && matches!(
                    status.state,
                    AudioState::Starting
                        | AudioState::Error
                        | AudioState::NoSignal
                        | AudioState::Listening
                )
            {
                AudioState::Listening
            } else {
                status.state
            };
            if status.state != next_state {
                status.state = next_state;
                if next_state == AudioState::Listening {
                    status.last_error = None;
                } else if next_state == AudioState::NoSignal {
                    status.last_error = Some(NO_SIGNAL_REASON.to_owned());
                }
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
                write_status(&inner.status).state = if no_signal {
                    AudioState::NoSignal
                } else {
                    AudioState::Listening
                };
            }
        }

        if noise.is_none() && noise_active(inner) {
            noise = open_noise_writer(inner).await;
            events = EventTap::new(noise_events(inner));
        }
        if let Some(writer) = noise.as_mut() {
            writer.add(level, speech);
            if let Some(finished) = events.push(&frame, level) {
                write_event_clip(inner, finished).await;
            }
            if let Some(name) = events.take_row_event() {
                writer.note_event(name);
            }
            if writer.second_ready() {
                if let Err(error) = writer.flush(inner).await {
                    stop_noise_with_error(inner, error.to_string());
                    noise = None;
                }
            }
        }
        if let Some(target_reached) = noise.as_ref().map(|writer| writer.target_reached()) {
            if target_reached || !noise_active(inner) {
                if let Some(finished) = events.take_partial() {
                    write_event_clip(inner, finished).await;
                }
                if let Some(mut writer) = noise.take() {
                    if let Err(error) = writer.flush(inner).await {
                        stop_noise_with_error(inner, error.to_string());
                    }
                }
                if target_reached {
                    stop_noise_complete(inner);
                }
            }
        }
    }
}

struct NoiseWriter {
    file: tokio::fs::File,
    started: Instant,
    target: Duration,
    second_start: Instant,
    energy: f64,
    frames: u64,
    peak: f32,
    speech_frames: u64,
    row_event: Option<String>,
}

impl NoiseWriter {
    fn add(&mut self, level: f32, speech: bool) {
        self.energy += 10f64.powf(level as f64 / 10.0);
        self.frames = self.frames.saturating_add(1);
        self.peak = self.peak.max(level);
        if speech {
            self.speech_frames = self.speech_frames.saturating_add(1);
        }
    }

    /// Names the event clip that started during the second being accumulated.
    /// One clip per second is the most the event tap can start.
    fn note_event(&mut self, name: String) {
        self.row_event = Some(name);
    }

    fn second_ready(&self) -> bool {
        self.second_start.elapsed().as_secs_f32() >= NOISE_ROW_SECONDS
    }

    fn target_reached(&self) -> bool {
        self.started.elapsed() >= self.target
    }

    /// Writes the accumulated second, if any. `rows` and the range cover full
    /// seconds only, so a stopped session does not claim a misleading row from
    /// two frames.
    async fn flush(&mut self, inner: &Inner) -> Result<(), AudioError> {
        if self.frames == 0 {
            self.second_start = Instant::now();
            return Ok(());
        }
        let average = 10.0 * (self.energy / self.frames as f64).log10();
        let level = average as f32;
        let peak = self.peak;
        let speech = self.speech_frames > 0;
        let event = self.row_event.take().unwrap_or_default();
        let now = now_millis();
        let row = format!(
            "{},{},{:.3},{:.1},{:.1},{},{}\n",
            now,
            local_stamp(now),
            self.started.elapsed().as_secs_f32(),
            level,
            peak,
            if speech { 1 } else { 0 },
            event
        );
        self.file
            .write_all(row.as_bytes())
            .await
            .map_err(|error| AudioError::Unavailable(format!("cannot write noise log: {error}")))?;
        self.file
            .flush()
            .await
            .map_err(|error| AudioError::Unavailable(format!("cannot flush noise log: {error}")))?;
        {
            let mut status = write_status(&inner.status);
            if let Some(session) = status.noise.as_mut() {
                session.rows = session.rows.saturating_add(1);
                session.level_sum += level;
                session.min = session.min.min(level);
                session.max = session.max.max(level);
                session.last_level = Some(level);
                if speech {
                    session.speech_seconds = session.speech_seconds.saturating_add(1);
                }
            }
        }
        self.energy = 0.0;
        self.frames = 0;
        self.peak = MIN_DBFS;
        self.speech_frames = 0;
        self.second_start = Instant::now();
        Ok(())
    }
}

async fn open_noise_writer(inner: &Inner) -> Option<NoiseWriter> {
    let (name, started, target) = {
        let status = read_status(&inner.status);
        let session = status.noise.as_ref()?;
        if !session.active {
            return None;
        }
        (session.name.clone(), session.started, session.target)
    };
    let Some(directory) = &inner.directory else {
        stop_noise_with_error(inner, "microphone is disabled".to_owned());
        return None;
    };
    let path = directory.join(NOISE_DIR).join(&name);
    let existing = tokio::fs::metadata(&path)
        .await
        .map(|meta| meta.len())
        .unwrap_or(0);
    let mut file = match tokio::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .await
    {
        Ok(file) => file,
        Err(error) => {
            stop_noise_with_error(inner, format!("cannot open {name}: {error}"));
            return None;
        }
    };
    if existing == 0 {
        if let Err(error) = file.write_all(NOISE_HEADER.as_bytes()).await {
            stop_noise_with_error(inner, format!("cannot write {name}: {error}"));
            return None;
        }
    }
    Some(NoiseWriter {
        file,
        started,
        target,
        second_start: Instant::now(),
        energy: 0.0,
        frames: 0,
        peak: MIN_DBFS,
        speech_frames: 0,
        row_event: None,
    })
}

fn noise_active(inner: &Inner) -> bool {
    read_status(&inner.status)
        .noise
        .as_ref()
        .is_some_and(|session| session.active)
}

fn stop_noise_with_error(inner: &Inner, message: String) {
    log::warn!("audio noise log: {message}");
    let mut status = write_status(&inner.status);
    if let Some(session) = status.noise.as_mut() {
        session.active = false;
        session.stopped = Some(Instant::now());
        session.last_error = Some(truncate(message));
    }
}

fn stop_noise_complete(inner: &Inner) {
    let mut status = write_status(&inner.status);
    if let Some(session) = status.noise.as_mut() {
        session.active = false;
        session.stopped = Some(Instant::now());
    }
}

/// Cuts a clip when the room gets loud. The tap keeps the last seconds of audio
/// in a ring, so the clip starts before the trigger instead of after it. A slow
/// baseline follows the room over minutes, so the same margin works in a quiet
/// bedroom and next to a fan.
struct EventTap {
    ring: VecDeque<Vec<u8>>,
    ring_frames: usize,
    baseline: Option<f32>,
    settled_at: Option<Instant>,
    above: u32,
    capture: Option<EventCapture>,
    cooldown_until: Option<Instant>,
    count: u64,
    row_event: Option<String>,
}

struct EventCapture {
    name: String,
    pcm: Vec<u8>,
    target_bytes: usize,
    trigger_bytes: usize,
}

struct FinishedEvent {
    name: String,
    pcm: Vec<u8>,
}

impl EventTap {
    fn new(count: u64) -> Self {
        let ring_frames = (NOISE_EVENT_PREROLL_SECONDS * 1_000.0 / FRAME_MS as f32).ceil() as usize;
        Self {
            ring: VecDeque::with_capacity(ring_frames),
            ring_frames,
            baseline: None,
            settled_at: None,
            above: 0,
            capture: None,
            cooldown_until: None,
            count,
            row_event: None,
        }
    }

    /// Feeds one frame. Returns a clip when one closes, which the caller writes
    /// to disk; a failed write costs the clip but never the CSV.
    fn push(&mut self, frame: &[u8], level: f32) -> Option<FinishedEvent> {
        let now = Instant::now();
        let baseline = *self.baseline.get_or_insert(level);
        let alpha = FRAME_MS as f32 / (NOISE_BASELINE_SECONDS * 1_000.0);
        self.baseline = Some((baseline + alpha * (level - baseline)).clamp(MIN_DBFS, 0.0));
        let settled_at = *self.settled_at.get_or_insert(now);

        if let Some(capture) = self.capture.as_mut() {
            capture.pcm.extend_from_slice(frame);
            if capture.pcm.len() >= capture.target_bytes {
                return self.close();
            }
            return None;
        }

        self.ring.push_back(frame.to_vec());
        while self.ring.len() > self.ring_frames {
            self.ring.pop_front();
        }
        if self.count >= NOISE_EVENT_MAX_PER_SESSION
            || now.duration_since(settled_at).as_secs_f32() < NOISE_EVENT_SETTLE_SECONDS
            || self.cooldown_until.is_some_and(|until| now < until)
        {
            self.above = 0;
            return None;
        }
        let threshold = (baseline + AUDIO_NOISE_EVENT_MARGIN_DB).max(AUDIO_NOISE_EVENT_FLOOR_DBFS);
        if level >= threshold {
            self.above = self.above.saturating_add(1);
        } else {
            self.above = 0;
        }
        if self.above as f32 * FRAME_MS as f32 >= NOISE_EVENT_CONFIRM_MS as f32 {
            self.start();
        }
        None
    }

    /// Ends the current clip on a stop request, but only if it has at least a
    /// second of audio after the trigger; otherwise it is all pre-roll.
    fn take_partial(&mut self) -> Option<FinishedEvent> {
        let capture = self.capture.as_ref()?;
        let after = capture.pcm.len().saturating_sub(capture.trigger_bytes);
        if after < AUDIO_SAMPLE_RATE_HZ as usize * 2 {
            return None;
        }
        self.close()
    }

    fn take_row_event(&mut self) -> Option<String> {
        self.row_event.take()
    }

    fn start(&mut self) {
        let mut pcm = Vec::with_capacity(self.ring_frames * frame_bytes());
        for frame in &self.ring {
            pcm.extend_from_slice(frame);
        }
        let name = format!(
            "{EVENT_PREFIX}{:013}-{:04}{EVENT_SUFFIX}",
            now_millis(),
            EVENT_COUNTER.fetch_add(1, Ordering::Relaxed)
        );
        let target_bytes =
            (AUDIO_NOISE_EVENT_CLIP_SECONDS * AUDIO_SAMPLE_RATE_HZ as f32 * 2.0).round() as usize;
        self.count = self.count.saturating_add(1);
        self.row_event = Some(name.clone());
        self.capture = Some(EventCapture {
            name,
            trigger_bytes: pcm.len(),
            pcm,
            target_bytes: target_bytes.max(frame_bytes()),
        });
        self.above = 0;
    }

    fn close(&mut self) -> Option<FinishedEvent> {
        let capture = self.capture.take()?;
        self.cooldown_until =
            Some(Instant::now() + Duration::from_secs_f32(NOISE_EVENT_COOLDOWN_SECONDS));
        Some(FinishedEvent {
            name: capture.name,
            pcm: capture.pcm,
        })
    }
}

fn noise_events(inner: &Inner) -> u64 {
    read_status(&inner.status)
        .noise
        .as_ref()
        .map(|session| session.events)
        .unwrap_or(0)
}

async fn write_event_clip(inner: &Inner, event: FinishedEvent) {
    let Some(directory) = &inner.directory else {
        return;
    };
    let path = directory.join(NOISE_DIR).join(&event.name);
    let bytes = wav_bytes(&event.pcm, AUDIO_SAMPLE_RATE_HZ);
    match tokio::fs::write(&path, &bytes).await {
        Ok(()) => {}
        Err(error) => {
            log::warn!("audio event clip {} not saved: {error}", event.name);
            return;
        }
    }
    let quota = directory.join(NOISE_DIR);
    if let Err(error) = tokio::task::spawn_blocking(move || enforce_event_quota(&quota)).await {
        log::warn!("audio event quota task failed: {error}");
    }
    let mut status = write_status(&inner.status);
    if let Some(session) = status.noise.as_mut() {
        session.events = session.events.saturating_add(1);
        session.last_event = Some(event.name);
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

/// Scales one frame by gain in dB and saturates at the 16-bit limits. The
/// INMP441 exposes no ALSA volume, so this is the only way to raise a quiet
/// voice without changing hardware; it raises the noise floor equally.
fn apply_gain(frame: &mut [u8], gain_db: f32) {
    if gain_db == 0.0 || !gain_db.is_finite() {
        return;
    }
    let factor = 10f32.powf(gain_db / 20.0);
    for pair in frame.as_chunks_mut::<2>().0 {
        let sample = i16::from_le_bytes(*pair) as f32 * factor;
        let sample = sample.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
        *pair = sample.to_le_bytes();
    }
}

/// A working microphone always carries a varying noise floor. A constant
/// 16-bit sample stream means the I2S data line is idle or stuck, so the card
/// must not call that a live microphone.
fn frame_is_constant(frame: &[u8]) -> bool {
    let (samples, remainder) = frame.as_chunks::<2>();
    if !remainder.is_empty() {
        return false;
    }
    let Some(first) = samples.first() else {
        return true;
    };
    samples.iter().all(|sample| sample == first)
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

fn noise_name(now_millis: u128, counter: u64) -> String {
    format!("{NOISE_PREFIX}{now_millis:013}-{counter:04}{NOISE_SUFFIX}")
}

fn valid_noise_name(name: &str) -> bool {
    let Some(rest) = name.strip_prefix(NOISE_PREFIX) else {
        return false;
    };
    let Some(rest) = rest.strip_suffix(NOISE_SUFFIX) else {
        return false;
    };
    stamped_name(rest)
}

fn valid_event_name(name: &str) -> bool {
    let Some(rest) = name.strip_prefix(EVENT_PREFIX) else {
        return false;
    };
    let Some(rest) = rest.strip_suffix(EVENT_SUFFIX) else {
        return false;
    };
    stamped_name(rest)
}

/// Both generated prefixes use `<millis>-<counter>`, which is also the order the
/// files are written in.
fn stamped_name(rest: &str) -> bool {
    let mut parts = rest.split('-');
    let (Some(stamp), Some(counter), None) = (parts.next(), parts.next(), parts.next()) else {
        return false;
    };
    !stamp.is_empty()
        && stamp.bytes().all(|byte| byte.is_ascii_digit())
        && !counter.is_empty()
        && counter.bytes().all(|byte| byte.is_ascii_digit())
}

fn noise_status(session: Option<&NoiseSession>, now: Instant) -> NoiseStatus {
    let Some(session) = session else {
        return NoiseStatus::inactive();
    };
    let end = session.stopped.unwrap_or(now);
    NoiseStatus {
        active: session.active,
        name: Some(session.name.clone()),
        started_unix_ms: Some(session.started_unix_ms),
        elapsed_seconds: end.saturating_duration_since(session.started).as_secs_f32(),
        target_seconds: session.target.as_secs_f32(),
        rows: session.rows,
        level_dbfs: session.last_level,
        min_dbfs: (session.rows > 0).then_some(session.min),
        avg_dbfs: (session.rows > 0).then_some(session.level_sum / session.rows as f32),
        max_dbfs: (session.rows > 0).then_some(session.max),
        speech_seconds: session.speech_seconds,
        events: session.events,
        last_event: session.last_event.clone(),
        last_error: session.last_error.clone(),
    }
}

fn enforce_noise_quota(directory: &Path) -> std::io::Result<()> {
    enforce_stamped_quota(
        directory,
        valid_noise_name,
        NOISE_MAX_FILES,
        NOISE_MAX_BYTES,
    )
}

fn enforce_event_quota(directory: &Path) -> std::io::Result<()> {
    enforce_stamped_quota(
        directory,
        valid_event_name,
        EVENT_MAX_FILES,
        EVENT_MAX_BYTES,
    )
}

fn enforce_stamped_quota(
    directory: &Path,
    valid: fn(&str) -> bool,
    max_files: usize,
    max_bytes: u64,
) -> std::io::Result<()> {
    let mut logs = Vec::new();
    for entry in std::fs::read_dir(directory)? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        if !valid(name) {
            continue;
        }
        logs.push((entry.path(), entry.metadata()?.len()));
    }
    logs.sort_by(|left, right| left.0.file_name().cmp(&right.0.file_name()));
    let mut total: u64 = logs.iter().map(|(_, size)| *size).sum();
    while logs.len() > max_files || total > max_bytes {
        let (path, size) = logs.remove(0);
        match std::fs::remove_file(&path) {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        match std::fs::remove_file(clip_label_path(&path)) {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        total = total.saturating_sub(size);
    }
    Ok(())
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
        match std::fs::remove_file(clip_label_path(&path)) {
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

/// The CSV carries UTC milliseconds for machines and a local stamp for the
/// person reading the file. The offset comes from the Pi's own timezone, so a
/// row says when it was loud where the robot stands.
fn local_stamp(now_millis: u128) -> String {
    chrono::DateTime::from_timestamp_millis(now_millis as i64)
        .map(|utc| {
            utc.with_timezone(&chrono::Local)
                .to_rfc3339_opts(chrono::SecondsFormat::Secs, false)
        })
        .unwrap_or_default()
}

struct ParsedRow {
    ms: u64,
    level: f32,
    peak: f32,
    speech: bool,
    event: Option<String>,
}

/// Locates columns by header name. An unknown header yields no rows instead of
/// nonsense, which keeps an old file from drawing the wrong column as level.
fn parse_noise_rows(text: &str) -> Vec<ParsedRow> {
    let mut lines = text.lines();
    let Some(header) = lines.next() else {
        return Vec::new();
    };
    let columns: Vec<&str> = header.split(',').collect();
    let index_of = |name: &str| columns.iter().position(|column| *column == name);
    let (Some(ms_at), Some(level_at), Some(peak_at)) = (
        index_of("unix_ms"),
        index_of("level_dbfs"),
        index_of("peak_dbfs"),
    ) else {
        return Vec::new();
    };
    let speech_at = index_of("speech");
    let event_at = index_of("event");
    let mut rows = Vec::new();
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        let parse_index = |index: Option<usize>| index.and_then(|index| fields.get(index));
        let Some(ms) = fields
            .get(ms_at)
            .and_then(|value| value.parse::<u64>().ok())
        else {
            continue;
        };
        let Some(level) = fields
            .get(level_at)
            .and_then(|value| value.parse::<f32>().ok())
        else {
            continue;
        };
        let Some(peak) = fields
            .get(peak_at)
            .and_then(|value| value.parse::<f32>().ok())
        else {
            continue;
        };
        let speech = parse_index(speech_at).is_some_and(|value| *value == "1");
        let event = parse_index(event_at)
            .map(|value| value.trim())
            .filter(|value| valid_event_name(value))
            .map(str::to_owned);
        rows.push(ParsedRow {
            ms,
            level,
            peak,
            speech,
            event,
        });
    }
    rows
}

fn downsample_noise(rows: &[ParsedRow]) -> (Vec<NoisePoint>, f32) {
    if rows.is_empty() {
        return (Vec::new(), 0.0);
    }
    let step = rows.len().div_ceil(NOISE_POINT_MAX).max(1);
    let points: Vec<NoisePoint> = rows
        .chunks(step)
        .map(|chunk| {
            let level = chunk.iter().map(|row| row.level as f64).sum::<f64>() / chunk.len() as f64;
            let peak = chunk.iter().map(|row| row.peak).fold(MIN_DBFS, f32::max);
            let event = chunk.iter().find_map(|row| row.event.clone());
            NoisePoint {
                ms: chunk[0].ms,
                level: level as f32,
                peak,
                speech: chunk.iter().any(|row| row.speech),
                event,
            }
        })
        .collect();
    let span_seconds = rows
        .last()
        .map(|row| row.ms.saturating_sub(rows[0].ms))
        .unwrap_or(0) as f32
        / 1_000.0;
    let bucket_seconds = span_seconds / points.len() as f32;
    (points, bucket_seconds)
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

    fn test_audio(root: PathBuf) -> Audio {
        let defaults = AudioConfig::default();
        test_audio_with(
            root,
            defaults.speech_command,
            defaults.mpg123_command,
            defaults.aplay_command,
        )
    }

    fn test_audio_with(
        root: PathBuf,
        speech_command: String,
        mpg123_command: String,
        aplay_command: String,
    ) -> Audio {
        let (commands, _receiver) = mpsc::channel(1);
        Audio {
            inner: Arc::new(Inner {
                status: RwLock::new(Status {
                    enabled: true,
                    state: AudioState::Listening,
                    device: "test".to_owned(),
                    gain_db: AUDIO_GAIN_DB,
                    vad_dbfs: AUDIO_VAD_DBFS,
                    level_dbfs: None,
                    peak_dbfs: None,
                    speech: false,
                    frames: 0,
                    restarts: 0,
                    last_frame: None,
                    last_error: None,
                    storage_error: None,
                    last_clip: None,
                    noise: None,
                    playback: PlaybackRuntime::defaults(),
                }),
                commands,
                directory: Some(root),
                max_files: 8,
                max_total_bytes: 1024 * 1024,
                aplay_command,
                mpg123_command,
                speech_command,
                playback_control: tokio::sync::Mutex::new(()),
                playback_task: Mutex::new(None),
            }),
        }
    }

    fn executable_script(root: &Path, name: &str, body: &str) -> String {
        use std::os::unix::fs::PermissionsExt;
        let path = root.join(name);
        std::fs::write(&path, format!("#!/bin/sh\n{body}\n")).expect("script");
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755))
            .expect("script permissions");
        path.display().to_string()
    }

    async fn wait_playback_idle(audio: &Audio) {
        for _ in 0..100 {
            if audio.status().playback.active == PlaybackMode::Idle {
                return;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        panic!("playback did not finish");
    }

    fn sample_wave() -> Vec<u8> {
        let samples: Vec<u8> = [1000i16, -1000, 2000, -2000]
            .into_iter()
            .flat_map(i16::to_le_bytes)
            .collect();
        let data_len = samples.len() as u32;
        let mut wav = Vec::new();
        wav.extend_from_slice(b"RIFF");
        wav.extend_from_slice(&(36 + data_len).to_le_bytes());
        wav.extend_from_slice(b"WAVE");
        wav.extend_from_slice(b"fmt ");
        wav.extend_from_slice(&16u32.to_le_bytes());
        wav.extend_from_slice(&1u16.to_le_bytes());
        wav.extend_from_slice(&1u16.to_le_bytes());
        wav.extend_from_slice(&22050u32.to_le_bytes());
        wav.extend_from_slice(&(22050u32 * 2).to_le_bytes());
        wav.extend_from_slice(&2u16.to_le_bytes());
        wav.extend_from_slice(&16u16.to_le_bytes());
        wav.extend_from_slice(b"data");
        wav.extend_from_slice(&data_len.to_le_bytes());
        wav.extend_from_slice(&samples);
        wav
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
    fn software_gain_scales_and_saturates_samples() {
        let mut frame = [0u8; 8];
        frame[0..2].copy_from_slice(&1000i16.to_le_bytes());
        frame[2..4].copy_from_slice(&(-1000i16).to_le_bytes());
        frame[4..6].copy_from_slice(&30_000i16.to_le_bytes());
        frame[6..8].copy_from_slice(&(-30_000i16).to_le_bytes());
        apply_gain(&mut frame, 6.0206);
        let samples: Vec<i16> = frame
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| i16::from_le_bytes(*pair))
            .collect();
        assert!(samples[0].abs_diff(2000) <= 1);
        assert!(samples[1].abs_diff(-2000) <= 1);
        assert_eq!(samples[2], i16::MAX);
        assert_eq!(samples[3], i16::MIN);

        let mut silent = [0u8; 4];
        apply_gain(&mut silent, 24.0);
        assert_eq!(silent, [0u8; 4]);
        let mut unchanged = [1u8, 2, 3, 4];
        apply_gain(&mut unchanged, 0.0);
        assert_eq!(unchanged, [1u8, 2, 3, 4]);
    }

    #[test]
    fn runtime_tuning_validates_and_survives_a_restart() {
        let directory = scratch("tuning");
        let audio = test_audio(directory.clone());
        let updated = audio.set_tuning(Some(12.0), Some(-35.0)).expect("tuning");
        assert_eq!(updated.gain_db, 12.0);
        assert_eq!(updated.vad_dbfs, -35.0);
        assert_eq!(
            load_tuning(Some(&directory)),
            AudioTuning {
                gain_db: 12.0,
                vad_dbfs: -35.0,
            }
        );
        assert!(matches!(
            audio.set_tuning(Some(100.0), None),
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.set_tuning(None, Some(-5.0)),
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.set_tuning(Some(f32::NAN), None),
            Err(AudioError::Invalid(_))
        ));
        // The failed calls must not disturb the saved tuning.
        assert_eq!(audio.status().gain_db, 12.0);
        assert_eq!(audio.status().vad_dbfs, -35.0);
        assert_eq!(AUDIO_GAIN_DB, AudioTuning::defaults().gain_db);
        assert_eq!(AUDIO_VAD_DBFS, AudioTuning::defaults().vad_dbfs);
        let _ = std::fs::remove_dir_all(directory);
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
        std::fs::write(directory.join("clip-0000000000002-0001.wav.label"), "old")
            .expect("clip name");
        enforce_quota(&directory, 2, 10_000).expect("quota");
        assert!(!directory.join("clip-0000000000002-0001.wav").exists());
        assert!(!directory.join("clip-0000000000002-0001.wav.label").exists());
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

    #[test]
    fn an_unplugged_microphone_sends_a_constant_sample_stream() {
        let zeros = vec![0u8; frame_bytes()];
        assert!(frame_is_constant(&zeros));
        let mut dc = vec![0u8; frame_bytes()];
        for pair in dc.as_chunks_mut::<2>().0 {
            *pair = 1_234i16.to_le_bytes();
        }
        assert!(frame_is_constant(&dc));
        let mut varying = zeros;
        varying[2] = 1;
        assert!(!frame_is_constant(&varying));
        assert!(!frame_is_constant(&[0u8; 1]));
        assert!(frame_is_constant(&[]));
    }

    #[tokio::test]
    async fn a_no_signal_microphone_rejects_capture_requests() {
        let audio = test_audio(scratch("no-signal"));
        write_status(&audio.inner.status).state = AudioState::NoSignal;
        assert!(matches!(
            audio.record(1.0).await,
            Err(AudioError::Unavailable(reason)) if reason == NO_SIGNAL_REASON
        ));
        assert!(matches!(
            audio.start_noise(1.0).await,
            Err(AudioError::Unavailable(reason)) if reason == NO_SIGNAL_REASON
        ));
        assert_eq!(
            serde_json::to_value(AudioState::NoSignal).expect("serialize"),
            "no_signal"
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
        assert!(matches!(
            audio.list_clips().await,
            Err(AudioError::Unavailable(_))
        ));
        assert!(matches!(
            audio
                .rename_clip("clip-0000000000001-0001.wav", "bench")
                .await,
            Err(AudioError::Unavailable(_))
        ));
        assert!(matches!(
            audio.delete_clip("clip-0000000000001-0001.wav").await,
            Err(AudioError::Unavailable(_))
        ));
    }

    #[tokio::test]
    async fn clips_list_newest_first_and_keep_names_and_deletions() {
        let directory = scratch("clip-library");
        let older = "clip-0000000000002-0001.wav";
        let newer = "clip-0000000000003-0001.wav";
        std::fs::write(directory.join(older), vec![0u8; 44 + 32_000]).expect("older clip");
        std::fs::write(directory.join(newer), vec![0u8; 44 + 16_000]).expect("newer clip");
        let audio = test_audio(directory.clone());

        let clips = audio.list_clips().await.expect("clips");
        assert_eq!(clips.len(), 2);
        assert_eq!(clips[0].name, newer);
        assert_eq!(clips[0].created_ms, 3);
        assert!((clips[0].seconds - 0.5).abs() < 0.01);
        assert_eq!(clips[1].name, older);
        assert!((clips[1].seconds - 1.0).abs() < 0.01);

        let renamed = audio
            .rename_clip(older, "  Kitchen - night  ")
            .await
            .expect("rename");
        assert_eq!(renamed.label.as_deref(), Some("Kitchen - night"));
        assert_eq!(
            std::fs::read_to_string(directory.join(format!("{older}.label"))).expect("sidecar"),
            "Kitchen - night"
        );
        let clips = audio.list_clips().await.expect("clips");
        assert_eq!(clips[1].label.as_deref(), Some("Kitchen - night"));

        let cleared = audio.rename_clip(older, "   ").await.expect("clear");
        assert!(cleared.label.is_none());
        assert!(!directory.join(format!("{older}.label")).exists());
        assert!(matches!(
            audio.rename_clip(older, "line\nbreak").await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio
                .rename_clip(older, &"x".repeat(CLIP_LABEL_MAX_CHARS + 1))
                .await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio
                .rename_clip("../clip-0000000000002-0001.wav", "x")
                .await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.rename_clip("clip-0000000000009-0001.wav", "x").await,
            Err(AudioError::NotFound)
        ));

        audio.rename_clip(older, "keep").await.expect("rename");
        audio.delete_clip(older).await.expect("delete");
        assert!(!directory.join(older).exists());
        assert!(!directory.join(format!("{older}.label")).exists());
        assert!(matches!(
            audio.delete_clip(older).await,
            Err(AudioError::NotFound)
        ));
        let clips = audio.list_clips().await.expect("clips");
        assert_eq!(clips.len(), 1);
        assert_eq!(clips[0].name, newer);
        let _ = std::fs::remove_dir_all(directory);
    }

    #[test]
    fn noise_log_names_stay_inside_the_noise_directory() {
        assert!(valid_noise_name("noise-0000000000001-0001.csv"));
        assert!(!valid_noise_name("../noise-1-1.csv"));
        assert!(!valid_noise_name("noise-..-1.csv"));
        assert!(!valid_noise_name("noise-1-1.CSV"));
        assert!(!valid_noise_name("noise-1-1-1.csv"));
        assert!(!valid_noise_name("/etc/passwd"));
        assert!(!valid_noise_name("noise-1-1.csv/extra"));
        assert!(valid_event_name("event-0000000000001-0001.wav"));
        assert!(!valid_event_name("event-0000000000001-0001.csv"));
        assert!(!valid_noise_name("event-0000000000001-0001.wav"));
        assert!(!valid_event_name("../event-1-1.wav"));
    }

    #[test]
    fn an_event_clip_carries_the_pre_roll_and_locks_out_the_cooldown() {
        let mut tap = EventTap::new(0);
        // Pretend the baseline has settled so the settle window does not hide
        // the trigger under test.
        tap.settled_at = Some(Instant::now() - Duration::from_secs(60));
        let frame = vec![0u8; frame_bytes()];
        for _ in 0..(NOISE_EVENT_PREROLL_SECONDS * 1_000.0 / FRAME_MS as f32) as usize {
            assert!(tap.push(&frame, -60.0).is_none());
        }
        let mut finished = None;
        for _ in 0..400 {
            if let Some(event) = tap.push(&frame, -30.0) {
                finished = Some(event);
                break;
            }
        }
        let event = finished.expect("a loud frame must cut a clip");
        assert!(valid_event_name(&event.name), "{}", event.name);
        let preroll = frame_bytes() * tap.ring_frames;
        assert!(
            event.pcm.len() > preroll,
            "clip must extend past the pre-roll"
        );
        assert_eq!(tap.take_row_event().as_deref(), Some(event.name.as_str()));

        // The cooldown starts when the clip closes, so a second spike is ignored.
        for _ in 0..100 {
            assert!(tap.push(&frame, -30.0).is_none());
        }
        assert_eq!(tap.count, 1);
    }

    #[test]
    fn a_quiet_room_never_crosses_the_absolute_floor() {
        let mut tap = EventTap::new(0);
        tap.settled_at = Some(Instant::now() - Duration::from_secs(60));
        let frame = vec![0u8; frame_bytes()];
        for _ in 0..100 {
            assert!(tap.push(&frame, -70.0).is_none());
        }
        assert_eq!(tap.count, 0);
    }

    #[test]
    fn a_stopped_noise_log_freezes_its_elapsed_time() {
        let mut session = NoiseSession::new(
            "noise-0000000000001-0001.csv".to_owned(),
            Duration::from_secs(3600),
        );
        session.rows = 2;
        session.level_sum = -100.0;
        session.min = -60.0;
        session.max = -40.0;
        session.last_level = Some(-50.0);
        session.speech_seconds = 1;
        let started = session.started;

        let running = noise_status(Some(&session), started + Duration::from_secs(10));
        assert!(running.active);
        assert!((running.elapsed_seconds - 10.0).abs() < 0.01);
        assert_eq!(running.rows, 2);
        assert!((running.avg_dbfs.unwrap() + 50.0).abs() < 0.01);
        assert_eq!(running.min_dbfs, Some(-60.0));
        assert_eq!(running.max_dbfs, Some(-40.0));
        assert_eq!(running.speech_seconds, 1);

        session.active = false;
        session.stopped = Some(started + Duration::from_secs(5));
        let stopped = noise_status(Some(&session), started + Duration::from_secs(100));
        assert!(!stopped.active);
        assert!((stopped.elapsed_seconds - 5.0).abs() < 0.01);
    }

    #[test]
    fn the_noise_quota_drops_the_oldest_logs() {
        let directory = scratch("noise-quota");
        for index in 1..=NOISE_MAX_FILES + 1 {
            let name = format!("noise-{index:013}-0001.csv");
            std::fs::write(directory.join(&name), b"unix_ms\n").expect("noise log");
        }
        std::fs::write(directory.join("clip-0000000000001-0001.wav"), b"wav")
            .expect("clip must be ignored");
        enforce_noise_quota(&directory).expect("quota");
        assert!(!directory.join("noise-0000000000001-0001.csv").exists());
        assert!(directory
            .join(format!("noise-{:013}-0001.csv", NOISE_MAX_FILES + 1))
            .exists());
        assert!(directory.join("clip-0000000000001-0001.wav").exists());
        let _ = std::fs::remove_dir_all(directory);
    }

    #[test]
    fn the_event_quota_keeps_the_newest_clips_and_ignores_the_csv() {
        let directory = scratch("event-quota");
        for index in 1..=EVENT_MAX_FILES + 1 {
            let name = format!("event-{index:013}-0001.wav");
            std::fs::write(directory.join(&name), b"wav").expect("event clip");
        }
        std::fs::write(directory.join("noise-0000000000001-0001.csv"), b"csv")
            .expect("csv must be ignored");
        enforce_event_quota(&directory).expect("quota");
        assert!(!directory.join("event-0000000000001-0001.wav").exists());
        assert!(directory
            .join(format!("event-{:013}-0001.wav", EVENT_MAX_FILES + 1))
            .exists());
        assert!(directory.join("noise-0000000000001-0001.csv").exists());
        let _ = std::fs::remove_dir_all(directory);
    }

    fn parsed(ms: u64, level: f32) -> ParsedRow {
        ParsedRow {
            ms,
            level,
            peak: level + 10.0,
            speech: false,
            event: None,
        }
    }

    #[test]
    fn the_points_parser_locates_columns_by_header() {
        let text = "unix_ms,time,elapsed_s,level_dbfs,peak_dbfs,speech,event\n\
1000,2026-12-14T20:00:01-08:00,1.000,-70.0,-50.0,0,\n\
2250,2026-12-14T20:00:02-08:00,2.250,-40.0,-30.0,1,event-0000000000002-0001.wav\n";
        let rows = parse_noise_rows(text);
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].ms, 1000);
        assert!((rows[1].level + 40.0).abs() < 0.01);
        assert!(rows[1].speech);
        assert_eq!(
            rows[1].event.as_deref(),
            Some("event-0000000000002-0001.wav")
        );
        assert!(rows[0].event.is_none());
    }

    #[test]
    fn an_old_file_without_the_local_stamp_still_parses() {
        let text = "unix_ms,elapsed_s,level_dbfs,peak_dbfs,speech\n1000,1.0,-70.0,-50.0,0\n";
        let rows = parse_noise_rows(text);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].ms, 1000);
        assert!(rows[0].event.is_none());
        assert!(parse_noise_rows("not,a,log\n").is_empty());
    }

    #[test]
    fn downsample_caps_the_points_and_keeps_the_span() {
        let long: Vec<ParsedRow> = (0..1800)
            .map(|index| parsed(1_000 + index as u64 * 1_000, -70.0))
            .collect();
        let (points, bucket) = downsample_noise(&long);
        assert!(points.len() <= NOISE_POINT_MAX);
        assert!((bucket - 2.0).abs() < 0.01, "{bucket}");
        assert_eq!(points[0].ms, 1_000);
        assert!((points[0].level + 70.0).abs() < 0.01);

        let short: Vec<ParsedRow> = (0..10)
            .map(|index| parsed(1_000 + index as u64 * 1_000, -60.0))
            .collect();
        let (points, _) = downsample_noise(&short);
        assert_eq!(points.len(), 10);
        assert!((points[0].peak + 50.0).abs() < 0.01);
        assert!(downsample_noise(&[]).0.is_empty());
    }

    #[tokio::test]
    async fn a_noise_writer_appends_one_row_and_updates_the_status() {
        let root = scratch("noise-writer");
        let directory = root.join(NOISE_DIR);
        std::fs::create_dir_all(&directory).expect("noise directory");
        let name = "noise-0000000000001-0001.csv".to_owned();
        std::fs::write(directory.join(&name), NOISE_HEADER).expect("header");
        let (commands, _receiver) = mpsc::channel(1);
        let inner = Inner {
            status: RwLock::new(Status {
                enabled: true,
                state: AudioState::Listening,
                device: "test".to_owned(),
                gain_db: AUDIO_GAIN_DB,
                vad_dbfs: AUDIO_VAD_DBFS,
                level_dbfs: None,
                peak_dbfs: None,
                speech: false,
                frames: 0,
                restarts: 0,
                last_frame: None,
                last_error: None,
                storage_error: None,
                last_clip: None,
                noise: Some(NoiseSession::new(name.clone(), Duration::from_secs(60))),
                playback: PlaybackRuntime::defaults(),
            }),
            commands,
            directory: Some(root.clone()),
            max_files: 1,
            max_total_bytes: 1,
            aplay_command: AudioConfig::default().aplay_command,
            mpg123_command: AudioConfig::default().mpg123_command,
            speech_command: AudioConfig::default().speech_command,
            playback_control: tokio::sync::Mutex::new(()),
            playback_task: Mutex::new(None),
        };
        let mut writer = open_noise_writer(&inner).await.expect("writer");
        writer.add(-60.0, false);
        writer.add(-40.0, true);
        writer.note_event("event-0000000000002-0001.wav".to_owned());
        writer.flush(&inner).await.expect("row");
        writer.flush(&inner).await.expect("empty flush is a no-op");
        drop(writer);

        let csv = std::fs::read_to_string(directory.join(&name)).expect("csv");
        let rows: Vec<&str> = csv.lines().collect();
        assert_eq!(rows.len(), 2, "header plus one row: {csv}");
        assert_eq!(rows[0], NOISE_HEADER.trim_end());
        let columns: Vec<&str> = rows[1].split(',').collect();
        assert_eq!(columns.len(), 7);
        assert!(
            columns[1].contains('T') && columns[1].len() >= 19,
            "local stamp: {}",
            columns[1]
        );
        assert_eq!(columns[5], "1");
        assert_eq!(columns[6], "event-0000000000002-0001.wav");
        let level: f64 = columns[3].parse().expect("level");
        assert!(level > -44.0 && level < -42.0, "{level}");

        let status = {
            let status = read_status(&inner.status);
            noise_status(status.noise.as_ref(), Instant::now())
        };
        assert_eq!(status.rows, 1);
        assert_eq!(status.speech_seconds, 1);
        assert!(status.min_dbfs.is_some());
        let _ = std::fs::remove_dir_all(root);
    }

    #[tokio::test]
    async fn a_disabled_source_rejects_a_noise_log() {
        let audio = Audio::disabled();
        assert!(matches!(
            audio.start_noise(1.0).await,
            Err(AudioError::Disabled)
        ));
        assert!(matches!(audio.stop_noise(), Err(AudioError::Disabled)));
        assert!(matches!(
            audio.read_noise("noise-0000000000001-0001.csv").await,
            Err(AudioError::Unavailable(_))
        ));
    }

    #[tokio::test]
    async fn saved_noise_logs_list_rename_and_delete_with_labels() {
        let root = scratch("noise-library");
        let directory = root.join(NOISE_DIR);
        std::fs::create_dir_all(&directory).expect("noise directory");
        let older = "noise-0000000000002-0001.csv";
        let newer = "noise-0000000000003-0001.csv";
        std::fs::write(directory.join(older), b"csv-old").expect("older log");
        std::fs::write(directory.join(newer), b"csv-newer").expect("newer log");
        let audio = test_audio(root.clone());

        let logs = audio.list_noise().await.expect("logs");
        assert_eq!(logs.len(), 2);
        assert_eq!(logs[0].name, newer);
        assert_eq!(logs[0].created_ms, 3);
        assert_eq!(logs[0].bytes, 9);
        assert!(!logs[0].active);
        assert_eq!(logs[1].name, older);
        assert_eq!(logs[1].created_ms, 2);

        let renamed = audio
            .rename_noise(older, "  Sleep study  ")
            .await
            .expect("rename");
        assert_eq!(renamed.label.as_deref(), Some("Sleep study"));
        assert_eq!(
            std::fs::read_to_string(directory.join(format!("{older}.label"))).expect("sidecar"),
            "Sleep study"
        );
        assert!(matches!(
            audio.rename_noise(older, "line\nbreak").await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio
                .rename_noise(older, &"x".repeat(CLIP_LABEL_MAX_CHARS + 1))
                .await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.rename_noise("../noise-2-1.csv", "x").await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio
                .rename_noise("noise-0000000000009-0001.csv", "x")
                .await,
            Err(AudioError::NotFound)
        ));

        {
            let mut status = write_status(&audio.inner.status);
            status.noise = Some(NoiseSession::new(
                older.to_owned(),
                Duration::from_secs(3600),
            ));
        }
        let logs = audio.list_noise().await.expect("logs");
        let active = logs.iter().find(|log| log.name == older).expect("older");
        assert!(active.active);
        assert_eq!(active.label.as_deref(), Some("Sleep study"));
        assert!(matches!(
            audio.delete_noise(older).await,
            Err(AudioError::Invalid(_))
        ));

        audio.stop_noise().expect("stop noise log");
        audio.delete_noise(older).await.expect("delete");
        assert!(!directory.join(older).exists());
        assert!(!directory.join(format!("{older}.label")).exists());
        assert!(read_status(&audio.inner.status).noise.is_none());
        assert!(matches!(
            audio.delete_noise(older).await,
            Err(AudioError::NotFound)
        ));
        assert!(matches!(
            audio.delete_noise("../noise-2-1.csv").await,
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.delete_noise("noise-0000000000009-0001.csv").await,
            Err(AudioError::NotFound)
        ));
        let logs = audio.list_noise().await.expect("logs");
        assert_eq!(logs.len(), 1);
        assert_eq!(logs[0].name, newer);
        let _ = std::fs::remove_dir_all(root);
    }
    #[test]
    fn playback_settings_validate_and_survive_a_restart() {
        let root = scratch("playback-settings");
        let audio = test_audio(root.clone());
        let defaults = audio.status().playback;
        assert_eq!(defaults.volume, PLAYBACK_VOLUME_DEFAULT);
        assert_eq!(defaults.speech_volume, PLAYBACK_SPEECH_VOLUME_DEFAULT);
        assert_eq!(defaults.radio_url, PLAYBACK_RADIO_URL_DEFAULT);
        assert_eq!(defaults.phrases.len(), 3);
        assert_eq!(defaults.phrases[0].text, "Доброе утро");

        let status = audio.set_volume(75).expect("volume");
        assert_eq!(status.playback.volume, 75);
        assert_eq!(
            status.playback.speech_volume,
            PLAYBACK_SPEECH_VOLUME_DEFAULT
        );
        let status = audio.set_speech_volume(90).expect("speech volume");
        assert_eq!(status.playback.volume, 75);
        assert_eq!(status.playback.speech_volume, 90);
        assert!(matches!(audio.set_volume(101), Err(AudioError::Invalid(_))));
        assert!(matches!(
            audio.set_speech_volume(101),
            Err(AudioError::Invalid(_))
        ));

        let status = audio.add_phrase("  Проверка связи  ").expect("phrase");
        let phrase = status.playback.phrases.last().expect("new phrase").clone();
        assert_eq!(phrase.text, "Проверка связи");
        assert!(matches!(
            audio.add_phrase("   "),
            Err(AudioError::Invalid(_))
        ));
        assert!(matches!(
            audio.add_phrase("line\nbreak"),
            Err(AudioError::Invalid(_))
        ));

        let status = audio.delete_phrase(&phrase.id).expect("delete");
        assert_eq!(status.playback.phrases.len(), 3);
        assert!(matches!(
            audio.delete_phrase(&phrase.id),
            Err(AudioError::NotFound)
        ));

        let loaded = load_playback(Some(&root));
        assert_eq!(loaded.volume, 75);
        assert_eq!(loaded.speech_volume, 90);
        assert_eq!(loaded.radio_url, PLAYBACK_RADIO_URL_DEFAULT);
        assert_eq!(loaded.phrases.len(), 3);

        // Older settings files predate the separate speech volume; they keep
        // their radio level and pick up the speech default.
        std::fs::write(
            root.join(PLAYBACK_FILE),
            format!(
                "{{\"volume\":42,\"radioUrl\":\"{PLAYBACK_RADIO_URL_DEFAULT}\",\"phrases\":[]}}"
            ),
        )
        .expect("legacy settings");
        let legacy = load_playback(Some(&root));
        assert_eq!(legacy.volume, 42);
        assert_eq!(legacy.speech_volume, PLAYBACK_SPEECH_VOLUME_DEFAULT);

        std::fs::write(root.join(PLAYBACK_FILE), b"{\"volume\":200}").expect("corrupt");
        assert_eq!(load_playback(Some(&root)).volume, PLAYBACK_VOLUME_DEFAULT);
        let _ = std::fs::remove_dir_all(root);
    }

    #[test]
    fn radio_urls_must_be_http_and_contain_no_options() {
        assert!(normalize_radio_url("https://example.test/stream").is_ok());
        assert_eq!(
            normalize_radio_url("  http://example.test/a  ").expect("trimmed"),
            "http://example.test/a"
        );
        for bad in [
            "",
            "ftp://example.test/stream",
            "https://",
            "https:///path",
            "https://example.test/a b",
            "https://example.test/\nstream",
            "-ohttps://example.test/stream",
        ] {
            assert!(normalize_radio_url(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn software_volume_scales_pcm_quadratically() {
        let mut pcm: Vec<u8> = [10_000i16, -10_000, 1000, -1000]
            .into_iter()
            .flat_map(i16::to_le_bytes)
            .collect();
        let original = pcm.clone();
        scale_pcm(&mut pcm, 100);
        assert_eq!(pcm, original);

        scale_pcm(&mut pcm, 50);
        let scaled: Vec<i16> = pcm
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| i16::from_le_bytes(*pair))
            .collect();
        assert_eq!(scaled, vec![2500, -2500, 250, -250]);

        scale_pcm(&mut pcm, 0);
        assert!(pcm.iter().all(|byte| *byte == 0));
    }

    #[test]
    fn speech_wav_parser_accepts_placeholder_data_lengths() {
        let mut wav = sample_wave();
        let huge = u32::MAX - 36;
        wav[40..44].copy_from_slice(&huge.to_le_bytes());
        let parsed = parse_pcm_wave(&wav).expect("wave");
        assert_eq!(parsed.channels, 1);
        assert_eq!(parsed.sample_rate_hz, 22050);
        assert_eq!(parsed.pcm.len(), 8);

        assert!(parse_pcm_wave(b"not a wave").is_err());
        let mut wrong = sample_wave();
        wrong[20..22].copy_from_slice(&2u16.to_le_bytes());
        assert!(parse_pcm_wave(&wrong).is_err());
    }

    #[tokio::test]
    async fn radio_play_persists_url_and_stop_cancels_the_stream() {
        let root = scratch("radio-stop");
        let mpg123 = executable_script(&root, "fake-mpg123", "sleep 5");
        let aplay = executable_script(&root, "fake-aplay", "cat >/dev/null");
        let audio = test_audio_with(root.clone(), "unused-speech".to_owned(), mpg123, aplay);

        let status = audio
            .play_radio(Some("https://example.test/live"))
            .await
            .expect("play");
        assert_eq!(status.playback.active, PlaybackMode::Radio);
        assert_eq!(status.playback.radio_url, "https://example.test/live");
        assert_eq!(
            load_playback(Some(&root)).radio_url,
            "https://example.test/live"
        );

        let status = audio.play_radio(None).await.expect("replay saved");
        assert_eq!(status.playback.radio_url, "https://example.test/live");

        let status = audio.stop_playback().await.expect("stop");
        assert_eq!(status.playback.active, PlaybackMode::Idle);
        assert!(status.playback.last_error.is_none());

        assert!(matches!(
            audio.play_radio(Some("file:///etc/passwd")).await,
            Err(AudioError::Invalid(_))
        ));
        let _ = std::fs::remove_dir_all(root);
    }

    #[tokio::test]
    async fn a_failed_radio_decoder_reports_its_stderr_and_clears_the_mode() {
        let root = scratch("radio-fail");
        let mpg123 = executable_script(&root, "fake-mpg123", "echo 'station offline' >&2; exit 1");
        let aplay = executable_script(&root, "fake-aplay", "cat >/dev/null");
        let audio = test_audio_with(root.clone(), "unused-speech".to_owned(), mpg123, aplay);
        let status = audio
            .play_radio(Some("https://example.test/live"))
            .await
            .expect("spawned");
        assert_eq!(status.playback.active, PlaybackMode::Radio);
        wait_playback_idle(&audio).await;
        let playback = audio.status().playback;
        assert_eq!(playback.active, PlaybackMode::Idle);
        let error = playback.last_error.expect("error");
        assert!(error.contains("station offline"), "{error}");
        let _ = std::fs::remove_dir_all(root);
    }

    #[tokio::test]
    async fn speech_synthesis_scales_audio_and_missing_binaries_are_reported() {
        let root = scratch("speech");
        let wav = root.join("speech.wav");
        std::fs::write(&wav, sample_wave()).expect("wave");
        let speech = executable_script(&root, "fake-espeak", &format!("cat '{}'", wav.display()));
        let output = root.join("played.pcm");
        let aplay = executable_script(
            &root,
            "fake-aplay",
            &format!("cat > '{}'", output.display()),
        );
        let audio = test_audio_with(root.clone(), speech, "unused-mpg123".to_owned(), aplay);
        audio.set_volume(100).expect("radio volume");
        audio.set_speech_volume(50).expect("speech volume");
        let id = audio.status().playback.phrases[2].id.clone();
        let status = audio.speak_phrase(&id).await.expect("speak");
        assert_eq!(status.playback.active, PlaybackMode::Speech);
        assert_eq!(status.playback.active_speech.as_deref(), Some("Привет"));
        wait_playback_idle(&audio).await;
        let played = std::fs::read(&output).expect("played");
        let samples: Vec<i16> = played
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| i16::from_le_bytes(*pair))
            .collect();
        assert_eq!(samples, vec![250, -250, 500, -500]);

        assert!(matches!(
            audio.speak_phrase("missing").await,
            Err(AudioError::NotFound)
        ));

        let audio = test_audio_with(
            root.clone(),
            "/nonexistent/espeak".to_owned(),
            "unused-mpg123".to_owned(),
            "unused-aplay".to_owned(),
        );
        let id = audio.status().playback.phrases[0].id.clone();
        assert!(matches!(
            audio.speak_phrase(&id).await,
            Err(AudioError::Unavailable(_))
        ));
        assert!(audio.status().playback.last_error.is_some());
        let _ = std::fs::remove_dir_all(root);
    }

    #[tokio::test]
    async fn speech_voice_follows_phrase_script() {
        assert_eq!(speech_voice_for("Good morning"), SPEECH_VOICE_EN);
        assert_eq!(speech_voice_for("Доброе утро"), SPEECH_VOICE_UK);
        assert_eq!(speech_voice_for("Привіт, how are you"), SPEECH_VOICE_UK);
        assert_eq!(speech_voice_for("12345"), SPEECH_VOICE_EN);

        let root = scratch("speech-voice");
        let wav = root.join("speech.wav");
        std::fs::write(&wav, sample_wave()).expect("wave");
        let args = root.join("espeak.args");
        let speech = executable_script(
            &root,
            "fake-espeak",
            &format!(
                "printf '%s\\n' \"$@\" > '{}'; cat '{}'",
                args.display(),
                wav.display()
            ),
        );
        let aplay = executable_script(&root, "fake-aplay", "cat >/dev/null");
        let audio = test_audio_with(root.clone(), speech, "unused-mpg123".to_owned(), aplay);

        let english_id = audio
            .add_phrase("Good night")
            .expect("english phrase")
            .playback
            .phrases
            .last()
            .expect("added phrase")
            .id
            .clone();
        audio
            .speak_phrase(&english_id)
            .await
            .expect("english speak");
        wait_playback_idle(&audio).await;
        let captured = std::fs::read_to_string(&args).expect("args");
        assert_eq!(captured.lines().nth(1), Some(SPEECH_VOICE_EN));

        let ukrainian_id = audio.status().playback.phrases[0].id.clone();
        audio
            .speak_phrase(&ukrainian_id)
            .await
            .expect("ukrainian speak");
        wait_playback_idle(&audio).await;
        let captured = std::fs::read_to_string(&args).expect("args");
        assert_eq!(captured.lines().nth(1), Some(SPEECH_VOICE_UK));
        let _ = std::fs::remove_dir_all(root);
    }
}
