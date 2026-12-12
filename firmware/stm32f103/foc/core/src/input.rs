//! Input classification, raw-to-command mapping and average speed.
//!
//! Contract: `docs/specs/foc/fixmath-input.md`. The link supplies the raw
//! command; this module applies the configured axis limits, the deadband and
//! the output range, exactly like the shipped C build.

use crate::config::{TYPE_AUTO, TYPE_MID_REST, TYPE_NORMAL, TYPE_THRESHOLD};
use crate::fixmath::{clamp_i32, map};

/// One input axis, including its configured limits and the mapped command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    /// Latest raw value, in axis units.
    pub raw: i16,
    /// Mapped command, in output units.
    pub cmd: i16,
    /// Axis type: 0 disabled, 1 normal, 2 mid-resting, 3 auto.
    pub typ: u8,
    /// Axis minimum.
    pub min: i16,
    /// Axis middle.
    pub mid: i16,
    /// Axis maximum.
    pub max: i16,
    /// Deadband around `mid`.
    pub dband: i16,
}

impl Input {
    /// Create an axis from its configured limits.
    pub const fn new(typ: u8, min: i16, mid: i16, max: i16, dband: i16) -> Self {
        Self {
            raw: 0,
            cmd: 0,
            typ,
            min,
            mid,
            max,
            dband,
        }
    }

    /// Resolve an auto type with [`check_input_type`].
    ///
    /// Types 0, 1 and 2 are left unchanged.
    pub fn resolve_type(&mut self) {
        if self.typ == TYPE_AUTO {
            self.typ = check_input_type(self.min, self.mid, self.max);
        }
    }

    /// Map [`Input::raw`] into [`Input::cmd`] over the given output range.
    pub fn map_command(&mut self, out_min: i16, out_max: i16) {
        let out_min = i32::from(out_min);
        let out_max = i32::from(out_max);
        let raw = i32::from(self.raw);
        let mid = i32::from(self.mid);
        let dband = i32::from(self.dband);
        let min = i32::from(self.min);
        let max = i32::from(self.max);

        self.cmd = match self.typ {
            TYPE_NORMAL => {
                let mapped = map(raw, min, max, 0, out_max);
                clamp_i32(mapped, 0, out_max) as i16
            }
            TYPE_MID_REST => {
                let low_edge = mid - dband;
                let high_edge = mid + dband;
                if raw > low_edge && raw < high_edge {
                    0
                } else if raw > mid {
                    let mapped = map(raw, high_edge, max, 0, out_max);
                    clamp_i32(mapped, 0, out_max) as i16
                } else {
                    let mapped = map(raw, low_edge, min, 0, out_min);
                    clamp_i32(mapped, out_min, 0) as i16
                }
            }
            _ => 0,
        };
    }
}

/// Classify an axis from its configured limits.
///
/// A configured type of 3 asks for this function at boot. The result is 0 when
/// the limits are unusable, 1 for a normal potentiometer and 2 for one that
/// rests in the middle.
#[must_use]
pub const fn check_input_type(min: i16, mid: i16, max: i16) -> u8 {
    let threshold = TYPE_THRESHOLD;
    if min / threshold == max / threshold
        || mid / threshold == max / threshold
        || min > max
        || mid > max
    {
        0
    } else if min / threshold == mid / threshold {
        TYPE_NORMAL
    } else {
        TYPE_MID_REST
    }
}

/// Average measured speed and its absolute value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvgSpeed {
    /// Signed average, rpm.
    pub average: i16,
    /// Absolute value of [`AvgSpeed::average`], rpm.
    pub absolute: i16,
}

/// Combine the two measured wheel speeds.
///
/// Both motors are enabled in the shipped build and neither direction is
/// inverted, so the average is `(left - right) / 2` with truncation toward
/// zero. Bit 16 of `coefficient` flips the sign; the fixdt(0,16,14) range never
/// sets it, but the rule is reproduced.
#[must_use]
pub const fn calc_avg_speed(left_rpm: i16, right_rpm: i16, coefficient: u32) -> AvgSpeed {
    let mut average = left_rpm.wrapping_sub(right_rpm) / 2;
    if coefficient & 0x1_0000 != 0 {
        average = average.wrapping_neg();
    }
    AvgSpeed {
        average,
        absolute: average.wrapping_abs(),
    }
}
