//! Motion and status indication policy shared by the firmware and its tests.
//!
//! The LED indication is display-only: nothing here feeds the balance loop or
//! changes a limit. Direction comes from the measured forward wheel speed, so a
//! robot that is commanded forward but physically held still stays dark.
//!
//! Beyond motion the pixel carries fault, low pack, lost mainboard link, the
//! armed-still state and the disarmed state. They are fixed visual codes, not
//! tunables, for the same reason a blink code is fixed: an operator learns one
//! pattern per condition. Only the motion blink period comes from
//! `[indicator]` in `robot.toml`.

use crate::config::IndicatorConfig;
use crate::state::State;

/// Direction shown by the motion indicator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionDirection {
    Forward,
    Reverse,
}

/// Colour at full channel scale. The task applies `[indicator] brightness`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndicatorColor {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl IndicatorColor {
    pub const DARK: Self = Self { r: 0, g: 0, b: 0 };

    /// Scales every channel by `0..=255`, keeping the hue of the code.
    pub const fn scaled(self, brightness: u8) -> Self {
        Self {
            r: scale_channel(self.r, brightness),
            g: scale_channel(self.g, brightness),
            b: scale_channel(self.b, brightness),
        }
    }
}

/// Measured forward motion at or above `motion_rpm`.
pub const FORWARD: IndicatorColor = IndicatorColor { r: 0, g: 0, b: 255 };
/// Measured reverse motion at or below `-motion_rpm`.
pub const REVERSE: IndicatorColor = IndicatorColor { r: 255, g: 0, b: 0 };
/// Full-scale green. The boot sweep lights it, and [`DISARMED`] is the same hue
/// at half channel scale.
pub const GREEN: IndicatorColor = IndicatorColor { r: 0, g: 255, b: 0 };
/// Armed with the bridges energised but no measured motion: a yellow blink, so
/// an armed robot standing still is distinguishable from a dark robot and from a
/// moving one.
pub const ARMED_STILL: IndicatorColor = IndicatorColor {
    r: 255,
    g: 255,
    b: 0,
};
/// Bridges are not energised. Green at half channel scale before `[indicator]
/// brightness` is applied, so a disarmed robot still says "alive and safe"
/// without competing with an active code.
pub const DISARMED: IndicatorColor = IndicatorColor { r: 0, g: 128, b: 0 };
/// Latched `FAULT` or `E_STOP`, shown as a double pulse.
pub const FAULT: IndicatorColor = IndicatorColor {
    r: 255,
    g: 110,
    b: 0,
};
/// No mainboard frame inside the command timeout, shown as a slow pulse.
pub const LINK_LOST: IndicatorColor = IndicatorColor {
    r: 140,
    g: 0,
    b: 255,
};
/// Pack at or below `[voltage] warn_v`, shown as one slow tick.
pub const BATTERY_LOW: IndicatorColor = IndicatorColor {
    r: 255,
    g: 170,
    b: 0,
};

/// One double pulse per second: 80 ms on, 120 ms gap, 80 ms on, 720 ms dark.
/// Long enough to count, short enough that two rapid pulses cannot be read as
/// the 2 Hz motion blink of the same hue.
const FAULT_PERIOD_MS: u32 = 1000;
const FAULT_PULSE_MS: u32 = 80;
const FAULT_GAP_MS: u32 = 120;
/// Lost link: a 200 ms violet pulse per second. Slower than motion so a cable
/// that fell out does not look like the wheels turning.
const LINK_PERIOD_MS: u32 = 1000;
const LINK_PULSE_MS: u32 = 200;
/// Low pack: a single 100 ms tick every two seconds, slow by design because the
/// condition lasts minutes and must not compete with motion for attention.
const BATTERY_PERIOD_MS: u32 = 2000;
const BATTERY_PULSE_MS: u32 = 100;

/// Everything the indicator may look at, sampled once per poll.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IndicatorInput {
    /// Current state machine state.
    pub state: State,
    /// Measured forward wheel speed in rpm; zero when no fresh frame exists.
    pub forward_rpm: f32,
    /// True when the newest mainboard frame is older than the command timeout.
    pub link_stale: bool,
    /// True once any frame has arrived since boot. A bench session with no
    /// mainboard attached must not claim the link is lost.
    pub link_seen: bool,
    /// True when the newest frame reports a pack at or below `[voltage] warn_v`.
    pub battery_low: bool,
}

/// Classifies the measured forward speed against the motion threshold.
///
/// Returns `None` for a non-finite or non-positive threshold so a malformed
/// configuration leaves the indicator dark instead of inventing motion.
pub fn motion_direction(forward_speed_rpm: f32, threshold_rpm: f32) -> Option<MotionDirection> {
    if !forward_speed_rpm.is_finite() || !threshold_rpm.is_finite() || threshold_rpm <= 0.0 {
        return None;
    }
    if forward_speed_rpm >= threshold_rpm {
        Some(MotionDirection::Forward)
    } else if forward_speed_rpm <= -threshold_rpm {
        Some(MotionDirection::Reverse)
    } else {
        None
    }
}

/// True during the lit half of a blink cycle.
///
/// The period is the full on-plus-off cycle. A period shorter than two
/// milliseconds is treated as off so a zero period cannot divide by zero.
pub fn blink_on(now_ms: u32, period_ms: u32) -> bool {
    period_ms >= 2 && (now_ms % period_ms) < period_ms / 2
}

/// True during the first `on_ms` of every `period_ms`.
fn pulse(now_ms: u32, period_ms: u32, on_ms: u32) -> bool {
    period_ms >= 1 && on_ms >= 1 && on_ms < period_ms && (now_ms % period_ms) < on_ms
}

/// True during the fault double pulse.
fn fault_on(now_ms: u32) -> bool {
    pulse(now_ms, FAULT_PERIOD_MS, FAULT_PULSE_MS)
        || pulse(
            now_ms.wrapping_sub(FAULT_PULSE_MS + FAULT_GAP_MS),
            FAULT_PERIOD_MS,
            FAULT_PULSE_MS,
        )
}

/// Selects the colour for one poll.
///
/// The ladder is deliberately strict: a latched fault, a low pack and a lost
/// link outrank everything, because each lower signal assumes the higher ones are
/// nominal. Motion then outranks the armed state, so an armed robot that rolls
/// shows its direction; with no motion the pixel blinks yellow while armed and
/// stays dim green while disarmed. Within a code the pixel blinks, so a code
/// always passes through dark.
pub fn indicator_color(
    input: IndicatorInput,
    now_ms: u32,
    config: IndicatorConfig,
) -> IndicatorColor {
    if matches!(input.state, State::Fault | State::EStop) {
        return if fault_on(now_ms) {
            FAULT
        } else {
            IndicatorColor::DARK
        };
    }
    if input.battery_low {
        return if pulse(now_ms, BATTERY_PERIOD_MS, BATTERY_PULSE_MS) {
            BATTERY_LOW
        } else {
            IndicatorColor::DARK
        };
    }
    if input.link_stale && input.link_seen {
        return if pulse(now_ms, LINK_PERIOD_MS, LINK_PULSE_MS) {
            LINK_LOST
        } else {
            IndicatorColor::DARK
        };
    }
    let lit = blink_on(now_ms, config.blink_period_ms);
    match motion_direction(input.forward_rpm, config.motion_rpm) {
        // Motion outranks the armed state: an armed robot that is rolling shows
        // where it goes, not that it is armed.
        Some(MotionDirection::Forward) => {
            if lit {
                FORWARD
            } else {
                IndicatorColor::DARK
            }
        }
        Some(MotionDirection::Reverse) => {
            if lit {
                REVERSE
            } else {
                IndicatorColor::DARK
            }
        }
        None if matches!(input.state, State::Balance | State::Damping) => {
            if lit {
                ARMED_STILL
            } else {
                IndicatorColor::DARK
            }
        }
        None => DISARMED,
    }
}

/// Scales one 8-bit colour channel by a 0..=255 brightness.
pub const fn scale_channel(value: u8, brightness: u8) -> u8 {
    (value as u16 * brightness as u16 / 255) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> IndicatorConfig {
        IndicatorConfig {
            enabled: true,
            motion_rpm: 4.0,
            blink_period_ms: 500,
            brightness: 48,
        }
    }

    fn idle(rpm: f32) -> IndicatorInput {
        IndicatorInput {
            state: State::Idle,
            forward_rpm: rpm,
            link_stale: false,
            link_seen: true,
            battery_low: false,
        }
    }

    #[test]
    fn motion_needs_the_threshold() {
        assert_eq!(motion_direction(3.9, 4.0), None);
        assert_eq!(motion_direction(4.0, 4.0), Some(MotionDirection::Forward));
        assert_eq!(motion_direction(-4.0, 4.0), Some(MotionDirection::Reverse));
        assert_eq!(motion_direction(-3.9, 4.0), None);
        assert_eq!(motion_direction(0.0, 4.0), None);
    }

    #[test]
    fn invalid_inputs_stay_dark() {
        assert_eq!(motion_direction(f32::NAN, 4.0), None);
        assert_eq!(motion_direction(5.0, f32::NAN), None);
        assert_eq!(motion_direction(5.0, 0.0), None);
        assert_eq!(motion_direction(5.0, -1.0), None);
    }

    #[test]
    fn blink_splits_the_period_in_half() {
        assert!(blink_on(0, 500));
        assert!(blink_on(249, 500));
        assert!(!blink_on(250, 500));
        assert!(!blink_on(499, 500));
        assert!(blink_on(500, 500));
    }

    #[test]
    fn degenerate_period_is_off() {
        assert!(!blink_on(0, 0));
        assert!(!blink_on(1, 1));
    }

    #[test]
    fn brightness_scales_without_overflow() {
        assert_eq!(scale_channel(255, 48), 48);
        assert_eq!(scale_channel(255, 255), 255);
        assert_eq!(scale_channel(255, 0), 0);
        assert_eq!(scale_channel(0, 255), 0);
    }

    #[test]
    fn colour_scaling_keeps_the_hue() {
        assert_eq!(FORWARD.scaled(255), FORWARD);
        assert_eq!(FORWARD.scaled(0), IndicatorColor::DARK);
        assert_eq!(REVERSE.scaled(51), IndicatorColor { r: 51, g: 0, b: 0 });
    }

    #[test]
    fn motion_blinks_in_the_measured_direction() {
        let cfg = config();
        assert_eq!(indicator_color(idle(0.0), 0, cfg), DISARMED);
        assert_eq!(indicator_color(idle(5.0), 0, cfg), FORWARD);
        assert_eq!(indicator_color(idle(5.0), 250, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(idle(-5.0), 0, cfg), REVERSE);
        assert_eq!(indicator_color(idle(3.0), 0, cfg), DISARMED);
    }

    #[test]
    fn armed_still_blinks_yellow() {
        let cfg = config();
        let mut input = idle(0.0);
        input.state = State::Balance;
        assert_eq!(indicator_color(input, 0, cfg), ARMED_STILL);
        assert_eq!(indicator_color(input, 249, cfg), ARMED_STILL);
        assert_eq!(indicator_color(input, 250, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 500, cfg), ARMED_STILL);
        input.state = State::Damping;
        assert_eq!(indicator_color(input, 0, cfg), ARMED_STILL);
    }

    #[test]
    fn armed_motion_outranks_the_yellow_blink() {
        let cfg = config();
        let mut input = idle(5.0);
        input.state = State::Balance;
        assert_eq!(indicator_color(input, 0, cfg), FORWARD);
        input.forward_rpm = -5.0;
        assert_eq!(indicator_color(input, 0, cfg), REVERSE);
    }

    #[test]
    fn disarmed_is_half_scale_green() {
        let cfg = config();
        let mut input = idle(0.0);
        assert_eq!(indicator_color(input, 0, cfg), DISARMED);
        assert_eq!(DISARMED, GREEN.scaled(128));
        assert_eq!(DISARMED, IndicatorColor { r: 0, g: 128, b: 0 });
        input.state = State::SelfTest;
        assert_eq!(indicator_color(input, 250, cfg), DISARMED);
    }

    #[test]
    fn link_loss_pulses_only_after_a_frame() {
        let cfg = config();
        let mut input = idle(0.0);
        input.link_stale = true;
        input.link_seen = false;
        assert_eq!(indicator_color(input, 0, cfg), DISARMED);

        input.link_seen = true;
        assert_eq!(indicator_color(input, 0, cfg), LINK_LOST);
        assert_eq!(indicator_color(input, 199, cfg), LINK_LOST);
        assert_eq!(indicator_color(input, 200, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 1000, cfg), LINK_LOST);
    }

    #[test]
    fn link_loss_outranks_the_armed_state() {
        let cfg = config();
        let mut input = idle(0.0);
        input.state = State::Balance;
        input.link_stale = true;
        assert_eq!(indicator_color(input, 50, cfg), LINK_LOST);
        assert_eq!(indicator_color(input, 400, cfg), IndicatorColor::DARK);
    }

    #[test]
    fn low_pack_ticks_once_per_two_seconds() {
        let cfg = config();
        let mut input = idle(0.0);
        input.state = State::Balance;
        input.battery_low = true;
        assert_eq!(indicator_color(input, 0, cfg), BATTERY_LOW);
        assert_eq!(indicator_color(input, 99, cfg), BATTERY_LOW);
        assert_eq!(indicator_color(input, 100, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 2000, cfg), BATTERY_LOW);
    }

    #[test]
    fn fault_double_pulses_over_motion() {
        let cfg = config();
        let mut input = idle(5.0);
        input.state = State::Fault;
        assert_eq!(indicator_color(input, 0, cfg), FAULT);
        assert_eq!(indicator_color(input, 80, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 200, cfg), FAULT);
        assert_eq!(indicator_color(input, 280, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 500, cfg), IndicatorColor::DARK);
        assert_eq!(indicator_color(input, 1000, cfg), FAULT);

        input.state = State::EStop;
        assert_eq!(indicator_color(input, 0, cfg), FAULT);
    }

    #[test]
    fn fault_outranks_a_low_pack() {
        let cfg = config();
        let mut input = idle(0.0);
        input.state = State::Fault;
        input.battery_low = true;
        assert_eq!(indicator_color(input, 1000, cfg), FAULT);
    }
}
