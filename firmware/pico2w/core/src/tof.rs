//! Forward multizone ToF filtering and the obstacle gate.
//!
//! The gate is a stop-only assist. It may remove the forward component of an
//! arbitrated setpoint, never authorise motion, raise a limit or arm the robot.
//! The balance task runs it after arbitration and before the controller, so a
//! radio, console and mission request are filtered equally.
//!
//! The trigger distance grows with measured forward speed: the gate starts
//! removing the forward setpoint one reaction and braking lookahead early, so
//! the speed controller can lean back and stop before the fixed `stop_mm`
//! margin. It still only removes forward motion and never commands reverse.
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
    /// Enter the block at or below this distance when stationary.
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
    /// Fixed latency budget added to the measured frame age, milliseconds.
    pub reaction_ms: u32,
    /// Planned braking deceleration used to size the lookahead, mm/s².
    pub brake_decel_mm_s2: u32,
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
            || self.reaction_ms == 0
            || self.brake_decel_mm_s2 == 0
        {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(*self)
    }

    /// Closest distance at which forward motion is removed for this speed.
    ///
    /// At standstill this is `stop_mm`. With measured forward speed `v` it adds
    /// the distance covered during the frame age plus `reaction_ms`, and the
    /// braking distance `v² / (2a)`. Reverse and non-finite speeds never widen
    /// the zone, so a bad sign or missing feedback falls back to `stop_mm`.
    pub fn approach_mm(
        &self,
        forward_speed_rpm: f32,
        wheel_radius_m: f32,
        frame_age_ms: u32,
    ) -> u16 {
        let speed_mm_s = forward_speed_mm_s(forward_speed_rpm, wheel_radius_m);
        let latency_ms = self.reaction_ms.saturating_add(frame_age_ms);
        let reaction_mm = speed_mm_s * latency_ms as f32 / 1000.0;
        let brake_mm = speed_mm_s * speed_mm_s / (2.0 * self.brake_decel_mm_s2 as f32);
        let total = f32::from(self.stop_mm) + reaction_mm + brake_mm;
        if !total.is_finite() || total >= f32::from(u16::MAX) {
            return u16::MAX;
        }
        let rounded = total as u16;
        if total > f32::from(rounded) {
            rounded.saturating_add(1)
        } else {
            rounded
        }
    }
}

/// Converts a measured forward wheel speed into non-negative millimetres per
/// second. Invalid or reverse measurements collapse to zero.
pub fn forward_speed_mm_s(forward_speed_rpm: f32, wheel_radius_m: f32) -> f32 {
    if !forward_speed_rpm.is_finite()
        || !wheel_radius_m.is_finite()
        || forward_speed_rpm <= 0.0
        || wheel_radius_m <= 0.0
    {
        return 0.0;
    }
    forward_speed_rpm / 60.0 * core::f32::consts::TAU * wheel_radius_m * 1000.0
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
    /// clamped to zero, which turns the speed controller's target into zero and
    /// lets it lean back and brake; steering and reverse survive so the
    /// operator can back out and rotate away from the obstacle. The bridges
    /// stay enabled: cutting them mid-balance would drop the robot.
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

    /// Consumes one snapshot with the measured forward wheel speed.
    ///
    /// `age_ms` is the age of the newest frame; `None` means no frame has
    /// arrived since boot. A stale or missing snapshot opens the gate and sets
    /// the decision's `stale` flag. A fresh snapshot triggers earlier as the
    /// forward speed grows, using [`GateConfig::approach_mm`].
    pub fn update(
        &mut self,
        frame: Option<&[Zone]>,
        age_ms: Option<u32>,
        now_ms: u32,
        config: &GateConfig,
        forward_speed_rpm: f32,
        wheel_radius_m: f32,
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
        let frame_age_ms = age_ms.unwrap_or(0);
        let approach_mm = config.approach_mm(forward_speed_rpm, wheel_radius_m, frame_age_ms);
        let release_mm = config.clear_mm.max(approach_mm);

        let nearest = nearest_zone(zones, config);
        match nearest {
            Some(distance) if distance <= approach_mm => {
                self.blocked = true;
                self.clear_since_ms = None;
            }
            Some(distance) if distance >= release_mm => {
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
            reaction_ms: 100,
            brake_decel_mm_s2: 600,
            zone_mask: 0xFFFF,
        }
    }

    const WHEEL_RADIUS_M: f32 = 0.0825;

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

    fn update_gate(
        gate: &mut ObstacleGate,
        frame: Option<&[Zone]>,
        age_ms: Option<u32>,
        now_ms: u32,
        config: &GateConfig,
    ) -> GateDecision {
        gate.update(frame, age_ms, now_ms, config, 0.0, WHEEL_RADIUS_M)
    }

    #[test]
    fn blocks_at_the_stop_distance_and_keeps_the_decision() {
        let config = config();
        let mut gate = ObstacleGate::new();
        let decision = update_gate(&mut gate, Some(&frame(400)), Some(0), 1_000, &config);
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
        update_gate(&mut gate, Some(&frame(300)), Some(0), 1_000, &config);

        // Inside stop..clear the earlier decision stands and no timer runs.
        let decision = update_gate(&mut gate, Some(&frame(500)), Some(0), 1_010, &config);
        assert!(decision.blocked);
        let decision = update_gate(&mut gate, Some(&frame(700)), Some(0), 1_020, &config);
        assert!(decision.blocked);
        let decision = update_gate(&mut gate, Some(&frame(700)), Some(0), 1_219, &config);
        assert!(decision.blocked);
        let decision = update_gate(&mut gate, Some(&frame(700)), Some(0), 1_220, &config);
        assert!(!decision.blocked);
    }

    #[test]
    fn a_zone_back_inside_stop_reblocks_immediately() {
        let config = config();
        let mut gate = ObstacleGate::new();
        update_gate(&mut gate, Some(&frame(300)), Some(0), 1_000, &config);
        update_gate(&mut gate, Some(&frame(700)), Some(0), 1_100, &config);
        let released = update_gate(&mut gate, Some(&frame(700)), Some(0), 1_300, &config);
        assert!(!released.blocked);

        let decision = update_gate(&mut gate, Some(&frame(399)), Some(0), 1_301, &config);
        assert!(decision.blocked);
    }

    #[test]
    fn a_stale_or_missing_snapshot_opens_the_gate() {
        let config = config();
        let mut gate = ObstacleGate::new();
        update_gate(&mut gate, Some(&frame(300)), Some(0), 1_000, &config);

        let stale = update_gate(&mut gate, Some(&frame(300)), Some(101), 1_010, &config);
        assert!(!stale.blocked);
        assert!(stale.stale);
        assert_eq!(stale.distance_mm, None);

        let missing = update_gate(&mut gate, None, None, 1_020, &config);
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
        let decision = update_gate(&mut gate, Some(&zones), Some(0), 1_000, &config);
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
        let decision = update_gate(&mut gate, Some(&zones), Some(0), 1_000, &config);
        assert!(!decision.blocked);
        assert_eq!(decision.distance_mm, Some(4000));
    }

    #[test]
    fn a_frame_with_no_usable_target_counts_as_clear() {
        let config = config();
        let zones = [zone(100, 255); ZONES_4X4];
        let mut gate = ObstacleGate::new();
        let decision = update_gate(&mut gate, Some(&zones), Some(0), 1_000, &config);
        assert!(!decision.blocked);
        assert_eq!(decision.distance_mm, None);
    }

    #[test]
    fn an_empty_frame_is_clear_and_fresh() {
        let config = config();
        let mut gate = ObstacleGate::new();
        let decision = update_gate(&mut gate, Some(&[]), Some(0), 1_000, &config);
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
    fn high_speed_starts_braking_before_the_fixed_stop_distance() {
        let config = config();
        let approach = config.approach_mm(60.0, WHEEL_RADIUS_M, 0);
        assert!(approach > 600, "approach {approach} must exceed stop_mm");
        assert!(approach < 800, "approach {approach} is too wide");
        assert_eq!(config.approach_mm(0.0, WHEEL_RADIUS_M, 0), 400);

        let mut gate = ObstacleGate::new();
        let clear = gate.update(
            Some(&frame(approach + 1)),
            Some(0),
            1_000,
            &config,
            60.0,
            WHEEL_RADIUS_M,
        );
        assert!(!clear.blocked);
        let blocked = gate.update(
            Some(&frame(approach)),
            Some(0),
            1_010,
            &config,
            60.0,
            WHEEL_RADIUS_M,
        );
        assert!(blocked.blocked);
        assert_eq!(blocked.limit_setpoint(0.8, 0.3), (0.0, 0.3));
    }

    #[test]
    fn frame_age_and_speed_both_widen_the_approach_zone() {
        let config = config();
        let still = config.approach_mm(0.0, WHEEL_RADIUS_M, 0);
        let fresh = config.approach_mm(60.0, WHEEL_RADIUS_M, 0);
        let aged = config.approach_mm(60.0, WHEEL_RADIUS_M, 100);
        assert_eq!(still, 400);
        assert!(aged > fresh);
    }

    #[test]
    fn reverse_and_invalid_speed_fall_back_to_the_stop_distance() {
        let config = config();
        assert_eq!(config.approach_mm(-60.0, WHEEL_RADIUS_M, 0), 400);
        assert_eq!(config.approach_mm(f32::NAN, WHEEL_RADIUS_M, 0), 400);
        assert_eq!(config.approach_mm(60.0, 0.0, 0), 400);
        assert_eq!(config.approach_mm(60.0, f32::INFINITY, 0), 400);
    }

    #[test]
    fn slowing_shrinks_the_release_distance() {
        let config = config();
        let approach = config.approach_mm(60.0, WHEEL_RADIUS_M, 0);
        let between = approach - 20;
        assert!(between > config.clear_mm && between < approach);

        let mut gate = ObstacleGate::new();
        let blocked = gate.update(
            Some(&frame(300)),
            Some(0),
            1_000,
            &config,
            60.0,
            WHEEL_RADIUS_M,
        );
        assert!(blocked.blocked);

        // Still fast: the dynamic approach zone holds the block even past the
        // release hold.
        let still_fast = gate.update(
            Some(&frame(between)),
            Some(0),
            1_500,
            &config,
            60.0,
            WHEEL_RADIUS_M,
        );
        assert!(still_fast.blocked);

        // Slowed: only clear_mm remains, so the release hold starts and ends.
        let slowed = gate.update(
            Some(&frame(between)),
            Some(0),
            1_600,
            &config,
            0.0,
            WHEEL_RADIUS_M,
        );
        assert!(slowed.blocked);
        let held = gate.update(
            Some(&frame(between)),
            Some(0),
            1_799,
            &config,
            0.0,
            WHEEL_RADIUS_M,
        );
        assert!(held.blocked);
        let released = gate.update(
            Some(&frame(between)),
            Some(0),
            1_800,
            &config,
            0.0,
            WHEEL_RADIUS_M,
        );
        assert!(!released.blocked);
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
            GateConfig {
                reaction_ms: 0,
                ..config()
            },
            GateConfig {
                brake_decel_mm_s2: 0,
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
