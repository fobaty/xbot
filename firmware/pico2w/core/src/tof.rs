//! Forward multizone ToF filtering and the obstacle gate.
//!
//! The gate is a stop-only assist. It may remove the forward component of an
//! arbitrated setpoint, never authorise motion, raise a limit or arm the robot.
//! The balance task runs it after arbitration and before the controller, so a
//! radio, console and mission request are filtered equally.
//!
//! Sensor loss opens the gate: a missing obstacle sensor is a degraded assist,
//! not a reason to disable a balancing robot. The caller reports the stale
//! snapshot and decides whether motion stays allowed; the pack disconnect
//! remains the emergency path.

use crate::error::CoreError;

/// Largest distance code the ULD can return.
pub const MAX_RANGE_MM: u16 = 8191;

/// Zone count in the 4×4 mode.
pub const ZONES_4X4: usize = 16;

/// Zone count in the 8×8 mode.
pub const ZONES_8X8: usize = 64;

/// Maps a raw sensor zone index to the canonical robot frame.
///
/// The forward sensor is mounted rotated 180 degrees, so raw row 0 is the
/// robot's bottom row and raw column 0 is the robot's right column. Rotating
/// both axes maps index `r * 8 + c` to `(7 - r) * 8 + (7 - c)`, which is
/// `63 - index` for the 8×8 grid.
pub const fn canonical_index_8x8(raw_index: usize) -> usize {
    ZONES_8X8 - 1 - raw_index
}

/// One zone from a ranging frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Zone {
    pub distance_mm: u16,
    pub status: u8,
}

impl Zone {
    /// True when the ULD marks the distance as usable.
    ///
    /// Status 5 is a valid target, 6 is valid with a phase wrap and 9 is valid
    /// with a low signal. Status 255 means no target and every other value is
    /// not trustworthy enough to stop the robot.
    pub const fn is_valid(self) -> bool {
        matches!(self.status, 5 | 6 | 9)
    }
}

/// Thresholds, validity window and forward-zone mask for [`ObstacleGate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GateConfig {
    /// Enter the block at or below this distance.
    pub stop_mm: u16,
    /// Leave the block only at or above this distance.
    pub clear_mm: u16,
    /// Distances outside this inclusive window are treated as no target.
    pub min_valid_mm: u16,
    pub max_valid_mm: u16,
    /// How long the masked zones must stay clear before the gate releases.
    pub release_hold_ms: u32,
    /// A snapshot older than this opens the gate.
    pub stale_ms: u32,
    /// Zone bits counted as forward. Zero is rejected.
    pub zone_mask: u64,
}

impl GateConfig {
    /// Rejects an inconsistent threshold set before it reaches the gate.
    pub fn validate(&self) -> Result<Self, CoreError> {
        if self.stop_mm == 0
            || self.stop_mm >= self.clear_mm
            || self.min_valid_mm >= self.max_valid_mm
            || self.max_valid_mm > MAX_RANGE_MM
            || self.zone_mask == 0
            || self.stale_ms == 0
        {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(*self)
    }
}

/// Result of one gate update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GateDecision {
    /// True when the forward component must be removed.
    pub blocked: bool,
    /// Closest valid masked zone in the newest frame, if any.
    pub distance_mm: Option<u16>,
    /// True when no fresh frame was available.
    pub stale: bool,
}

impl GateDecision {
    /// Applies the stop-only gate to an arbitrated setpoint.
    ///
    /// Positive throttle is forward. While blocked the forward component is
    /// clamped to zero, but steering and reverse survive so the operator can
    /// back out and rotate away from the obstacle. The bridges stay enabled:
    /// cutting them mid-balance would drop the robot.
    pub fn limit_setpoint(self, throttle: f32, steer: f32) -> (f32, f32) {
        if self.blocked {
            (throttle.min(0.0), steer)
        } else {
            (throttle, steer)
        }
    }
}

/// Enter/clear hysteresis over the nearest masked zone.
#[derive(Clone, Copy, Debug, Default)]
pub struct ObstacleGate {
    blocked: bool,
    clear_since_ms: Option<u32>,
}

impl ObstacleGate {
    /// Creates an open gate with no release timer.
    pub const fn new() -> Self {
        Self {
            blocked: false,
            clear_since_ms: None,
        }
    }

    /// Returns whether forward motion is currently removed.
    pub const fn is_blocked(&self) -> bool {
        self.blocked
    }

    /// Consumes one snapshot.
    ///
    /// `age_ms` is the age of the newest frame; `None` means no frame has
    /// arrived since boot. A stale or missing snapshot opens the gate and sets
    /// the decision's `stale` flag.
    pub fn update(
        &mut self,
        frame: Option<&[Zone]>,
        age_ms: Option<u32>,
        now_ms: u32,
        config: &GateConfig,
    ) -> GateDecision {
        let fresh = frame.filter(|_| age_ms.is_some_and(|age| age <= config.stale_ms));
        let Some(zones) = fresh else {
            self.blocked = false;
            self.clear_since_ms = None;
            return GateDecision {
                blocked: false,
                distance_mm: None,
                stale: true,
            };
        };

        let nearest = nearest_zone(zones, config);
        match nearest {
            Some(distance) if distance <= config.stop_mm => {
                self.blocked = true;
                self.clear_since_ms = None;
            }
            Some(distance) if distance >= config.clear_mm => {
                self.start_release(now_ms, config);
            }
            Some(_) => {
                // Inside the hysteresis band the previous decision stands, but
                // a release that had started must not keep counting.
                self.clear_since_ms = None;
            }
            None => self.start_release(now_ms, config),
        }

        GateDecision {
            blocked: self.blocked,
            distance_mm: nearest,
            stale: false,
        }
    }

    fn start_release(&mut self, now_ms: u32, config: &GateConfig) {
        if !self.blocked {
            return;
        }
        let since = *self.clear_since_ms.get_or_insert(now_ms);
        if now_ms.wrapping_sub(since) >= config.release_hold_ms {
            self.blocked = false;
            self.clear_since_ms = None;
        }
    }
}

/// Returns the nearest valid distance among the masked zones.
///
/// Zones beyond the 8×8 count and zones outside the configured validity window
/// are ignored. A frame whose masked zones hold no usable target is clear.
pub fn nearest_zone(zones: &[Zone], config: &GateConfig) -> Option<u16> {
    zones
        .iter()
        .enumerate()
        .filter(|(index, _)| *index < ZONES_8X8 && config.zone_mask & (1u64 << index) != 0)
        .filter(|(_, zone)| zone.is_valid())
        .filter(|(_, zone)| (config.min_valid_mm..=config.max_valid_mm).contains(&zone.distance_mm))
        .map(|(_, zone)| zone.distance_mm)
        .min()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> GateConfig {
        GateConfig {
            stop_mm: 400,
            clear_mm: 600,
            min_valid_mm: 20,
            max_valid_mm: 4000,
            release_hold_ms: 200,
            stale_ms: 100,
            zone_mask: 0xFFFF,
        }
    }

    fn zone(distance_mm: u16, status: u8) -> Zone {
        Zone {
            distance_mm,
            status,
        }
    }

    fn frame(nearest_mm: u16) -> [Zone; ZONES_4X4] {
        let mut zones = [zone(4000, 255); ZONES_4X4];
        zones[5] = zone(nearest_mm, 5);
        zones
    }

    #[test]
    fn blocks_at_the_stop_distance_and_keeps_the_decision() {
        let config = config();
        let mut gate = ObstacleGate::new();
        let decision = gate.update(Some(&frame(400)), Some(0), 1_000, &config);
        assert!(decision.blocked);
        assert_eq!(decision.distance_mm, Some(400));
        assert!(!decision.stale);
        assert_eq!(decision.limit_setpoint(0.5, 0.2), (0.0, 0.2));
        assert_eq!(decision.limit_setpoint(-0.5, -0.2), (-0.5, -0.2));
    }

    #[test]
    fn stays_blocked_inside_the_hysteresis_band_until_the_release_hold_elapses() {
        let config = config();
        let mut gate = ObstacleGate::new();
        gate.update(Some(&frame(300)), Some(0), 1_000, &config);

        // Inside stop..clear the earlier decision stands and no timer runs.
        let decision = gate.update(Some(&frame(500)), Some(0), 1_010, &config);
        assert!(decision.blocked);
        let decision = gate.update(Some(&frame(700)), Some(0), 1_020, &config);
        assert!(decision.blocked);
        let decision = gate.update(Some(&frame(700)), Some(0), 1_219, &config);
        assert!(decision.blocked);
        let decision = gate.update(Some(&frame(700)), Some(0), 1_220, &config);
        assert!(!decision.blocked);
    }

    #[test]
    fn a_zone_back_inside_stop_reblocks_immediately() {
        let config = config();
        let mut gate = ObstacleGate::new();
        gate.update(Some(&frame(300)), Some(0), 1_000, &config);
        gate.update(Some(&frame(700)), Some(0), 1_100, &config);
        let released = gate.update(Some(&frame(700)), Some(0), 1_300, &config);
        assert!(!released.blocked);

        let decision = gate.update(Some(&frame(399)), Some(0), 1_301, &config);
        assert!(decision.blocked);
    }

    #[test]
    fn a_stale_or_missing_snapshot_opens_the_gate() {
        let config = config();
        let mut gate = ObstacleGate::new();
        gate.update(Some(&frame(300)), Some(0), 1_000, &config);

        let stale = gate.update(Some(&frame(300)), Some(101), 1_010, &config);
        assert!(!stale.blocked);
        assert!(stale.stale);
        assert_eq!(stale.distance_mm, None);

        let missing = gate.update(None, None, 1_020, &config);
        assert!(!missing.blocked);
        assert!(missing.stale);
    }

    #[test]
    fn invalid_statuses_and_out_of_window_distances_are_ignored() {
        let config = config();
        let mut zones = frame(4000);
        zones[5] = zone(100, 255);
        zones[6] = zone(100, 0);
        zones[7] = zone(0, 5);
        zones[8] = zone(MAX_RANGE_MM, 5);
        zones[9] = zone(100, 9);
        let mut gate = ObstacleGate::new();
        let decision = gate.update(Some(&zones), Some(0), 1_000, &config);
        assert!(decision.blocked);
        assert_eq!(decision.distance_mm, Some(100));
    }

    #[test]
    fn masked_floor_zones_do_not_block() {
        let config = GateConfig {
            zone_mask: 0b0000_1111_1111_1111,
            ..config()
        };
        let mut zones = frame(4000);
        zones[12] = zone(50, 5);
        let mut gate = ObstacleGate::new();
        let decision = gate.update(Some(&zones), Some(0), 1_000, &config);
        assert!(!decision.blocked);
        assert_eq!(decision.distance_mm, Some(4000));
    }

    #[test]
    fn a_frame_with_no_usable_target_counts_as_clear() {
        let config = config();
        let zones = [zone(100, 255); ZONES_4X4];
        let mut gate = ObstacleGate::new();
        let decision = gate.update(Some(&zones), Some(0), 1_000, &config);
        assert!(!decision.blocked);
        assert_eq!(decision.distance_mm, None);
    }

    #[test]
    fn an_empty_frame_is_clear_and_fresh() {
        let config = config();
        let mut gate = ObstacleGate::new();
        let decision = gate.update(Some(&[]), Some(0), 1_000, &config);
        assert!(!decision.blocked);
        assert_eq!(decision.distance_mm, None);
        assert!(!decision.stale);
    }

    #[test]
    fn eight_by_eight_zones_beyond_the_mask_do_not_count() {
        let config = config();
        let mut zones = [zone(4000, 255); ZONES_8X8];
        zones[0] = zone(4000, 5);
        zones[63] = zone(100, 5);
        assert_eq!(nearest_zone(&zones, &config), Some(4000));

        let mask = GateConfig {
            zone_mask: 0xFFFF_FFFF_FFFF_FFFF,
            ..config
        };
        assert_eq!(nearest_zone(&zones, &mask), Some(100));
    }

    #[test]
    fn canonical_rotation_maps_both_axes() {
        assert_eq!(canonical_index_8x8(0), 63);
        assert_eq!(canonical_index_8x8(7), 56);
        assert_eq!(canonical_index_8x8(8), 55);
        assert_eq!(canonical_index_8x8(27), 36);
        assert_eq!(canonical_index_8x8(63), 0);
        for index in 0..ZONES_8X8 {
            let row = index / 8;
            let column = index % 8;
            let rotated = canonical_index_8x8(index);
            assert_eq!(rotated / 8, 7 - row);
            assert_eq!(rotated % 8, 7 - column);
            assert_eq!(canonical_index_8x8(rotated), index);
        }
    }

    #[test]
    fn validation_rejects_inconsistent_thresholds() {
        assert!(config().validate().is_ok());
        for broken in [
            GateConfig {
                stop_mm: 0,
                ..config()
            },
            GateConfig {
                stop_mm: 600,
                ..config()
            },
            GateConfig {
                min_valid_mm: 4000,
                ..config()
            },
            GateConfig {
                max_valid_mm: MAX_RANGE_MM + 1,
                ..config()
            },
            GateConfig {
                zone_mask: 0,
                ..config()
            },
            GateConfig {
                stale_ms: 0,
                ..config()
            },
        ] {
            assert_eq!(
                broken.validate(),
                Err(CoreError::InvalidConfiguration),
                "accepted {broken:?}"
            );
        }
    }
}
