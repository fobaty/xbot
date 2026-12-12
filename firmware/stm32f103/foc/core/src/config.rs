//! Compile-time configuration of the shipped USART variant.
//!
//! The values mirror `robot.toml` and the pinned firmware configuration; the
//! behavioural contract is `docs/specs/foc/fixmath-input.md` and
//! `docs/specs/foc/control.md`.

/// Axis type that asks the boot code to detect the type.
pub const TYPE_AUTO: u8 = 3;
/// Axis type that disables the input.
pub const TYPE_DISABLED: u8 = 0;
/// Normal potentiometer type.
pub const TYPE_NORMAL: u8 = 1;
/// Mid-resting potentiometer type.
pub const TYPE_MID_REST: u8 = 2;

/// Threshold used by input-type detection on a non-ADC input.
pub const TYPE_THRESHOLD: i16 = 200;

/// Configured axis limits for both axes.
pub const AXIS_MIN: i16 = -1000;
/// Configured axis middle.
pub const AXIS_MID: i16 = 0;
/// Configured axis maximum.
pub const AXIS_MAX: i16 = 1000;
/// Configured axis deadband.
pub const AXIS_DEADBAND: i16 = 0;

/// Minimum command the input stage can produce.
pub const INPUT_MIN: i16 = -1000;
/// Maximum command the input stage can produce.
pub const INPUT_MAX: i16 = 1000;

/// Low-pass filter coefficient, `coef / 65536`.
pub const FILTER_COEFFICIENT: u16 = 65535;
/// Rate limiter step limit.
pub const RATE_LIMIT: i16 = 32767;
/// Speed coefficient, fixdt(0,16,14); the sign bit is never set in this range.
pub const SPEED_COEFFICIENT: u16 = 16384;

/// Output range of the input stage after the field-weakening override.
///
/// Field weakening is disabled in the shipped build, so the range is the
/// configured one. The hook exists because the original derives the range from
/// the field-weakening parameters at boot.
#[must_use]
pub const fn input_limits(field_weakening: bool, field_weak_high: i16) -> (i16, i16) {
    if field_weakening {
        let high = if field_weak_high > INPUT_MAX {
            field_weak_high
        } else {
            INPUT_MAX
        };
        let low = if field_weak_high.wrapping_neg() < INPUT_MIN {
            field_weak_high.wrapping_neg()
        } else {
            INPUT_MIN
        };
        (low, high)
    } else {
        (INPUT_MIN, INPUT_MAX)
    }
}
