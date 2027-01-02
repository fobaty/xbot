//! Durable dashboard settings shared by every browser that opens the page.
//!
//! Besides the ToF overlay calibration, the page remembers its last mapping
//! mode/grid, navigation map choice and motion recording Auto-activate
//! preference here. These settings select operator options only; they never
//! bypass the arm gate or any safety check. Keeping them on the mission
//! computer means a phone and a laptop see the same state.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock as StdRwLock};

use serde::{Deserialize, Serialize};
use tokio::sync::Mutex;

use crate::config::{MappingMode, MAPPING_GRID_MAX_M, MAPPING_GRID_MIN_M};

const OFFSET_MIN: f64 = -100.0;
const OFFSET_MAX: f64 = 100.0;
const SCALE_MIN: f64 = 25.0;
const SCALE_MAX: f64 = 250.0;

/// ToF overlay switches and alignment, in percentages of the fitted camera
/// image. The scale is anchored at the image centre, then the offset moves the
/// grid, matching `drawTofGrid` in the page.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(rename_all = "camelCase", default)]
pub struct TofOverlaySettings {
    pub enabled: bool,
    pub floor_filter: bool,
    #[serde(rename = "flip180")]
    pub flip_180: bool,
    pub x: f64,
    pub y: f64,
    pub scale_x: f64,
    pub scale_y: f64,
}

impl Default for TofOverlaySettings {
    fn default() -> Self {
        Self {
            enabled: true,
            floor_filter: true,
            flip_180: false,
            x: 0.0,
            y: 0.0,
            scale_x: 100.0,
            scale_y: 100.0,
        }
    }
}

impl TofOverlaySettings {
    pub fn validate(self) -> Result<(), String> {
        if !self.x.is_finite() || !(OFFSET_MIN..=OFFSET_MAX).contains(&self.x) {
            return Err(format!(
                "ToF overlay x must be in {OFFSET_MIN}..={OFFSET_MAX}"
            ));
        }
        if !self.y.is_finite() || !(OFFSET_MIN..=OFFSET_MAX).contains(&self.y) {
            return Err(format!(
                "ToF overlay y must be in {OFFSET_MIN}..={OFFSET_MAX}"
            ));
        }
        if !self.scale_x.is_finite() || !(SCALE_MIN..=SCALE_MAX).contains(&self.scale_x) {
            return Err(format!(
                "ToF overlay scaleX must be in {SCALE_MIN}..={SCALE_MAX}"
            ));
        }
        if !self.scale_y.is_finite() || !(SCALE_MIN..=SCALE_MAX).contains(&self.scale_y) {
            return Err(format!(
                "ToF overlay scaleY must be in {SCALE_MIN}..={SCALE_MAX}"
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(rename_all = "camelCase", default)]
struct SettingsFile {
    tof_overlay: TofOverlaySettings,
    /// Runtime mapping override selected on the page. `None` keeps the
    /// mission.toml default.
    mapping_mode: Option<MappingMode>,
    mapping_grid_m: Option<f64>,
    /// Saved map selected for navigation on the page; overrides the
    /// mission.toml default on the next start when the file still exists.
    navigation_map: Option<String>,
    /// Start a motion recording when mission ARM is confirmed and stop it
    /// when mission authority is released. Persisted so auto-recording works
    /// without an open browser and across devices.
    motion_auto_activate: bool,
    /// Poll the BQ34Z100-G1 over I2C from the background sampler and the
    /// Settings/header endpoints. Off pauses polling without dropping history.
    gauge_polling: bool,
}

impl Default for SettingsFile {
    fn default() -> Self {
        Self {
            tof_overlay: TofOverlaySettings::default(),
            mapping_mode: None,
            mapping_grid_m: None,
            navigation_map: None,
            motion_auto_activate: false,
            gauge_polling: true,
        }
    }
}

fn validate_grid_m(grid_m: f64) -> Result<(), String> {
    if !grid_m.is_finite() || !(MAPPING_GRID_MIN_M..=MAPPING_GRID_MAX_M).contains(&grid_m) {
        return Err(format!(
            "mapping grid must be in {MAPPING_GRID_MIN_M}..={MAPPING_GRID_MAX_M} m"
        ));
    }
    Ok(())
}

impl SettingsFile {
    fn validate(&self) -> Result<(), String> {
        self.tof_overlay.validate()?;
        if let Some(grid_m) = self.mapping_grid_m {
            validate_grid_m(grid_m)?;
        }
        if self
            .navigation_map
            .as_deref()
            .is_some_and(|path| path.trim().is_empty())
        {
            return Err("navigation map must not be empty".to_owned());
        }
        Ok(())
    }
}

#[derive(Debug)]
pub enum UiSettingsError {
    Invalid(String),
    Unavailable(String),
}

impl std::fmt::Display for UiSettingsError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Invalid(message) | Self::Unavailable(message) => formatter.write_str(message),
        }
    }
}

/// Owns the persisted UI settings. Constructing it touches no file; `open`
/// attaches the deployment path so tests stay in memory unless they opt in.
pub struct Store {
    path: StdRwLock<Option<PathBuf>>,
    settings: StdRwLock<SettingsFile>,
    persisted: AtomicBool,
    write_lock: Mutex<()>,
}

impl Store {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            path: StdRwLock::new(None),
            settings: StdRwLock::new(SettingsFile::default()),
            persisted: AtomicBool::new(false),
            write_lock: Mutex::new(()),
        })
    }

    /// Loads saved settings from `path`, falling back to defaults when the
    /// file is absent, unreadable or invalid. A missing file is not an error.
    pub fn open(&self, path: &Path) {
        let (file, persisted) = load_file(path);
        *self
            .path
            .write()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(path.to_path_buf());
        *self
            .settings
            .write()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = file;
        self.persisted.store(persisted, Ordering::SeqCst);
    }

    fn snapshot(&self) -> SettingsFile {
        self.settings
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone()
    }

    pub fn tof_overlay(&self) -> TofOverlaySettings {
        self.snapshot().tof_overlay
    }

    pub fn mapping_mode(&self) -> Option<MappingMode> {
        self.snapshot().mapping_mode
    }

    pub fn mapping_grid_m(&self) -> Option<f64> {
        self.snapshot().mapping_grid_m
    }

    pub fn navigation_map(&self) -> Option<String> {
        self.snapshot().navigation_map
    }

    pub fn motion_auto_activate(&self) -> bool {
        self.snapshot().motion_auto_activate
    }

    pub fn gauge_polling(&self) -> bool {
        self.snapshot().gauge_polling
    }

    /// True when the settings came from a valid file on disk. The page uses
    /// this to migrate legacy browser-local preferences exactly once.
    pub fn persisted(&self) -> bool {
        self.persisted.load(Ordering::SeqCst)
    }

    async fn commit(&self, next: SettingsFile) -> Result<(), UiSettingsError> {
        next.validate().map_err(UiSettingsError::Invalid)?;
        let _guard = self.write_lock.lock().await;
        let path = self
            .path
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone();
        let has_path = path.is_some();
        if let Some(path) = path {
            persist_file(&path, &next).await.map_err(|error| {
                UiSettingsError::Unavailable(format!(
                    "cannot save UI settings {}: {error}",
                    path.display()
                ))
            })?;
        }
        *self
            .settings
            .write()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = next;
        if has_path {
            self.persisted.store(true, Ordering::SeqCst);
        }
        Ok(())
    }

    pub async fn set_tof_overlay(
        &self,
        next: TofOverlaySettings,
    ) -> Result<TofOverlaySettings, UiSettingsError> {
        next.validate().map_err(UiSettingsError::Invalid)?;
        let mut file = self.snapshot();
        file.tof_overlay = next;
        self.commit(file).await?;
        Ok(next)
    }

    pub async fn set_mapping_choice(
        &self,
        mode: MappingMode,
        grid_m: f64,
    ) -> Result<(), UiSettingsError> {
        validate_grid_m(grid_m).map_err(UiSettingsError::Invalid)?;
        let mut file = self.snapshot();
        file.mapping_mode = Some(mode);
        file.mapping_grid_m = Some(grid_m);
        self.commit(file).await
    }

    pub async fn set_navigation_map(&self, path: &str) -> Result<(), UiSettingsError> {
        let path = path.trim();
        if path.is_empty() {
            return Err(UiSettingsError::Invalid(
                "navigation map must not be empty".to_owned(),
            ));
        }
        let mut file = self.snapshot();
        file.navigation_map = Some(path.to_owned());
        self.commit(file).await
    }

    pub async fn set_motion_auto_activate(&self, enabled: bool) -> Result<bool, UiSettingsError> {
        let mut file = self.snapshot();
        file.motion_auto_activate = enabled;
        self.commit(file).await?;
        Ok(enabled)
    }

    pub async fn set_gauge_polling(&self, enabled: bool) -> Result<bool, UiSettingsError> {
        let mut file = self.snapshot();
        file.gauge_polling = enabled;
        self.commit(file).await?;
        Ok(enabled)
    }
}

fn load_file(path: &Path) -> (SettingsFile, bool) {
    let defaults = SettingsFile::default();
    let bytes = match std::fs::read(path) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == ErrorKind::NotFound => return (defaults, false),
        Err(error) => {
            log::warn!(
                "UI settings: cannot read {}: {error}; using defaults",
                path.display()
            );
            return (defaults, false);
        }
    };
    match serde_json::from_slice::<SettingsFile>(&bytes) {
        Ok(file) => match file.validate() {
            Ok(()) => (file, true),
            Err(message) => {
                log::warn!(
                    "UI settings: ignoring invalid {}: {message}",
                    path.display()
                );
                (defaults, false)
            }
        },
        Err(error) => {
            log::warn!("UI settings: ignoring invalid {}: {error}", path.display());
            (defaults, false)
        }
    }
}

async fn persist_file(path: &Path, file: &SettingsFile) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            tokio::fs::create_dir_all(parent).await?;
        }
    }
    let mut body = serde_json::to_vec_pretty(file).map_err(std::io::Error::other)?;
    body.push(b'\n');
    let mut temp = path.as_os_str().to_os_string();
    temp.push(".tmp");
    let temp = PathBuf::from(temp);
    tokio::fs::write(&temp, body).await?;
    tokio::fs::rename(&temp, path).await
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("ui-settings-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("scratch directory");
        path
    }

    #[test]
    fn defaults_keep_the_overlay_on_and_unflipped() {
        let defaults = TofOverlaySettings::default();
        assert!(defaults.enabled);
        assert!(defaults.floor_filter);
        assert!(!defaults.flip_180);
        assert_eq!(defaults.x, 0.0);
        assert_eq!(defaults.y, 0.0);
        assert_eq!(defaults.scale_x, 100.0);
        assert_eq!(defaults.scale_y, 100.0);
        assert!(defaults.validate().is_ok());
    }

    #[test]
    fn validation_rejects_out_of_range_and_non_finite_values() {
        let base = TofOverlaySettings::default();
        for bad in [
            TofOverlaySettings { x: 101.0, ..base },
            TofOverlaySettings { y: -101.0, ..base },
            TofOverlaySettings {
                scale_x: 24.0,
                ..base
            },
            TofOverlaySettings {
                scale_y: 251.0,
                ..base
            },
            TofOverlaySettings {
                x: f64::NAN,
                ..base
            },
            TofOverlaySettings {
                scale_y: f64::INFINITY,
                ..base
            },
        ] {
            assert!(bad.validate().is_err(), "{bad:?} should be invalid");
        }
    }

    #[tokio::test]
    async fn settings_persist_and_reload() {
        let directory = scratch("roundtrip");
        let path = directory.join("ui-settings.json");
        let store = Store::new();
        store.open(&path);
        assert!(!store.persisted());
        assert_eq!(store.tof_overlay(), TofOverlaySettings::default());

        let next = TofOverlaySettings {
            enabled: false,
            floor_filter: false,
            flip_180: true,
            x: -12.5,
            y: 4.5,
            scale_x: 82.0,
            scale_y: 110.0,
        };
        assert_eq!(store.set_tof_overlay(next).await.unwrap(), next);
        assert!(store.persisted());
        assert_eq!(store.tof_overlay(), next);

        let reopened = Store::new();
        reopened.open(&path);
        assert!(reopened.persisted());
        assert_eq!(reopened.tof_overlay(), next);

        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["tofOverlay"]["flip180"], true);
        assert_eq!(saved["tofOverlay"]["scaleX"], 82.0);
    }

    #[tokio::test]
    async fn gauge_polling_defaults_on_and_persists_off() {
        let directory = scratch("gauge-polling");
        let path = directory.join("ui-settings.json");
        let store = Store::new();
        store.open(&path);
        assert!(store.gauge_polling());

        assert!(!store.set_gauge_polling(false).await.unwrap());
        assert!(!store.gauge_polling());
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["gaugePolling"], false);

        let reopened = Store::new();
        reopened.open(&path);
        assert!(!reopened.gauge_polling());

        let legacy = directory.join("legacy.json");
        std::fs::write(&legacy, r#"{"tofOverlay":{"scaleX":100.0}}"#).unwrap();
        let loaded = Store::new();
        loaded.open(&legacy);
        assert!(loaded.gauge_polling());
    }

    #[tokio::test]
    async fn invalid_settings_are_rejected_without_touching_the_saved_file() {
        let directory = scratch("invalid");
        let path = directory.join("ui-settings.json");
        let store = Store::new();
        store.open(&path);
        let next = TofOverlaySettings {
            scale_x: 90.0,
            ..TofOverlaySettings::default()
        };
        store.set_tof_overlay(next).await.unwrap();
        let bad = TofOverlaySettings {
            scale_x: 500.0,
            ..TofOverlaySettings::default()
        };
        assert!(matches!(
            store.set_tof_overlay(bad).await,
            Err(UiSettingsError::Invalid(_))
        ));
        assert_eq!(store.tof_overlay(), next);
        let reopened = Store::new();
        reopened.open(&path);
        assert_eq!(reopened.tof_overlay(), next);
    }

    #[test]
    fn corrupt_or_out_of_range_files_fall_back_to_defaults() {
        let directory = scratch("corrupt");
        let path = directory.join("ui-settings.json");
        std::fs::write(&path, "{not json").unwrap();
        let store = Store::new();
        store.open(&path);
        assert!(!store.persisted());
        assert_eq!(store.tof_overlay(), TofOverlaySettings::default());

        std::fs::write(&path, r#"{"tofOverlay":{"scaleX":999.0,"x":-20.0}}"#).unwrap();
        store.open(&path);
        assert!(!store.persisted());
        assert_eq!(store.tof_overlay(), TofOverlaySettings::default());
    }

    #[tokio::test]
    async fn mapping_and_navigation_choices_persist_with_the_overlay() {
        let directory = scratch("runtime-choices");
        let path = directory.join("ui-settings.json");
        let store = Store::new();
        store.open(&path);
        store
            .set_mapping_choice(MappingMode::Wheel, 24.0)
            .await
            .unwrap();
        store
            .set_navigation_map("/var/lib/xbot/maps/map-1.map")
            .await
            .unwrap();
        assert_eq!(store.mapping_mode(), Some(MappingMode::Wheel));
        assert_eq!(store.mapping_grid_m(), Some(24.0));
        assert_eq!(
            store.navigation_map().as_deref(),
            Some("/var/lib/xbot/maps/map-1.map")
        );

        let reopened = Store::new();
        reopened.open(&path);
        assert_eq!(reopened.mapping_mode(), Some(MappingMode::Wheel));
        assert_eq!(reopened.mapping_grid_m(), Some(24.0));
        assert_eq!(
            reopened.navigation_map().as_deref(),
            Some("/var/lib/xbot/maps/map-1.map")
        );
        assert_eq!(reopened.tof_overlay(), TofOverlaySettings::default());

        assert!(matches!(
            reopened
                .set_mapping_choice(MappingMode::Handheld, 1000.0)
                .await,
            Err(UiSettingsError::Invalid(_))
        ));
        assert!(matches!(
            reopened.set_navigation_map("  ").await,
            Err(UiSettingsError::Invalid(_))
        ));
        assert_eq!(reopened.mapping_grid_m(), Some(24.0));
    }

    #[tokio::test]
    async fn motion_auto_activate_defaults_off_and_persists() {
        let directory = scratch("motion-auto");
        let path = directory.join("ui-settings.json");
        let store = Store::new();
        store.open(&path);
        assert!(!store.motion_auto_activate());
        assert!(store.set_motion_auto_activate(true).await.unwrap());
        assert!(store.motion_auto_activate());
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["motionAutoActivate"], true);
        let reopened = Store::new();
        reopened.open(&path);
        assert!(reopened.motion_auto_activate());
        assert!(!reopened.set_motion_auto_activate(false).await.unwrap());
        let reopened = Store::new();
        reopened.open(&path);
        assert!(!reopened.motion_auto_activate());
    }
}
