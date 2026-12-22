//! Durable display settings shared by every browser that opens the dashboard.
//!
//! These settings only change how the page draws the ToF overlay over the
//! camera image; they never feed the gate or any control path. Keeping them on
//! the mission computer means a phone and a laptop see the same calibration.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock as StdRwLock};

use serde::{Deserialize, Serialize};
use tokio::sync::Mutex;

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

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "camelCase", default)]
struct SettingsFile {
    tof_overlay: TofOverlaySettings,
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

    pub fn tof_overlay(&self) -> TofOverlaySettings {
        self.settings
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .tof_overlay
    }

    /// True when the settings came from a valid file on disk. The page uses
    /// this to migrate legacy browser-local preferences exactly once.
    pub fn persisted(&self) -> bool {
        self.persisted.load(Ordering::SeqCst)
    }

    pub async fn set_tof_overlay(
        &self,
        next: TofOverlaySettings,
    ) -> Result<TofOverlaySettings, UiSettingsError> {
        next.validate().map_err(UiSettingsError::Invalid)?;
        let _guard = self.write_lock.lock().await;
        let path = self
            .path
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone();
        let has_path = path.is_some();
        if let Some(path) = path {
            let file = SettingsFile { tof_overlay: next };
            persist_file(&path, &file).await.map_err(|error| {
                UiSettingsError::Unavailable(format!(
                    "cannot save UI settings {}: {error}",
                    path.display()
                ))
            })?;
        }
        self.settings
            .write()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .tof_overlay = next;
        if has_path {
            self.persisted.store(true, Ordering::SeqCst);
        }
        Ok(next)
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
        Ok(file) => match file.tof_overlay.validate() {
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
}
