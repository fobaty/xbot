//! Control-loop logic from `DMA1_Channel1_IRQHandler` in `xbot-fork/Src/bldc.c`.
//!
//! The C handler mixes ADC bookkeeping, chopping, buzzer timing and the two
//! `BLDC_controller_step` calls in one function. This module keeps the pure
//! parts (offset calibration, battery filter, current scaling, output enabling,
//! PWM clamping and odometry) so they can be host-tested; `r-foc-fw` only reads
//! and writes the registers around them.
//!
//! Constants and arithmetic follow the C source exactly: `pwm_res` is
//! `64 MHz / 2 / 16 kHz`, the offset filter is the 16 kHz moving average, and
//! the PWM clamp reproduces the `CLAMP(phase + pwm_res/2, ...)` expression.

use crate::adc::AdcBuffer;
use crate::config;
use crate::foc::model::{Controller, ExtY};
use crate::foc::params::Wheel;
use crate::foc::tables::VEC_HALL_TO_POS_VALUE;

/// `static const uint16_t pwm_res = 64000000 / 2 / PWM_FREQ`.
pub const PWM_RES: i16 = 2000;

/// `pwm_margin` for `FOC_CTRL`; every other control type uses zero.
pub const PWM_MARGIN_FOC: i16 = 110;

/// `offsetcount < 2000`: the first 2000 interrupts only calibrate the offsets.
pub const OFFSET_CAL_TICKS: u16 = 2000;

/// Initial value of every current offset (`2000`).
pub const OFFSET_INIT: i16 = 2000;

/// `curDC_max = I_DC_MAX * A2BIT_CONV`.
pub const DC_CURRENT_MAX: i16 = config::I_DC_MAX * config::A2BIT_CONV;

/// Battery filter initial condition:
/// `(400 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE << 16`.
pub const BATTERY_FIXDT_INIT: i32 =
    (400 * config::BAT_CELLS * config::BAT_CALIB_ADC / config::BAT_CALIB_REAL_VOLTAGE) << 16;

/// The `up_down` table from `up_or_down`, after the C `uint16_t` -> `int16_t`
/// narrowing done by the function's return type.
const UP_DOWN: [i16; 6] = [0, -1, -2, 0, 2, 1];

/// `modulo`.
pub fn modulo(m: i16, rest_classes: i16) -> i16 {
    (m % rest_classes).wrapping_add(rest_classes) % rest_classes
}

/// `up_or_down`.
pub fn up_or_down(previous: u16, next: u16) -> i16 {
    UP_DOWN[usize::from(modulo(previous as i16 - next as i16, 6) as u8)]
}

/// The six offset accumulators and their calibration counter.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Offsets {
    pub count: u16,
    pub l_pha_a: i16,
    pub l_pha_b: i16,
    pub r_pha_b: i16,
    pub r_pha_c: i16,
    pub l_dc: i16,
    pub r_dc: i16,
}

impl Offsets {
    pub const fn new() -> Self {
        Self {
            count: 0,
            l_pha_a: OFFSET_INIT,
            l_pha_b: OFFSET_INIT,
            r_pha_b: OFFSET_INIT,
            r_pha_c: OFFSET_INIT,
            l_dc: OFFSET_INIT,
            r_dc: OFFSET_INIT,
        }
    }

    /// `(offset + adc) / 2` in C `int` arithmetic, narrowed back to `int16_T`.
    fn average(offset: i16, raw: u16) -> i16 {
        ((i32::from(offset) + i32::from(raw)) / 2) as i16
    }

    /// One interrupt of the offset-calibration phase. Returns `true` while the
    /// C handler would still `return` before the rest of the loop.
    pub fn calibrate(&mut self, buffer: &AdcBuffer) -> bool {
        if self.count >= OFFSET_CAL_TICKS {
            return false;
        }
        self.count += 1;
        self.l_pha_a = Self::average(self.l_pha_a, buffer.rl_a);
        self.l_pha_b = Self::average(self.l_pha_b, buffer.rl_b);
        self.r_pha_b = Self::average(self.r_pha_b, buffer.rr_b);
        self.r_pha_c = Self::average(self.r_pha_c, buffer.rr_c);
        self.l_dc = Self::average(self.l_dc, buffer.dc_l);
        self.r_dc = Self::average(self.r_dc, buffer.dc_r);
        true
    }

    /// `curL_*`/`curR_*`: `(int16_T)(offset - adc)`.
    pub fn currents(&self, buffer: &AdcBuffer) -> Currents {
        let sub = |offset: i16, raw: u16| (i32::from(offset) - i32::from(raw)) as i16;
        Currents {
            l_pha_a: sub(self.l_pha_a, buffer.rl_a),
            l_pha_b: sub(self.l_pha_b, buffer.rl_b),
            l_dc: sub(self.l_dc, buffer.dc_l),
            r_pha_b: sub(self.r_pha_b, buffer.rr_b),
            r_pha_c: sub(self.r_pha_c, buffer.rr_c),
            r_dc: sub(self.r_dc, buffer.dc_r),
        }
    }
}

impl Default for Offsets {
    fn default() -> Self {
        Self::new()
    }
}

/// The six current values the C handler computes on every tick.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Currents {
    pub l_pha_a: i16,
    pub l_pha_b: i16,
    pub l_dc: i16,
    pub r_pha_b: i16,
    pub r_pha_c: i16,
    pub r_dc: i16,
}

/// Per-tick state that is not part of a motor controller.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ControlState {
    pub offsets: Offsets,
    pub battery_fixdt: i32,
}

impl ControlState {
    pub const fn new() -> Self {
        Self {
            offsets: Offsets::new(),
            battery_fixdt: BATTERY_FIXDT_INIT,
        }
    }

    /// Offset calibration; `true` means the C handler returns early.
    pub fn calibrate(&mut self, buffer: &AdcBuffer) -> bool {
        self.offsets.calibrate(buffer)
    }

    /// `if (buzzerTimer % 1000 == 0) filtLowPass32(adc_buffer.batt1, ...)`.
    pub fn battery_update(&mut self, raw: u16, tick: u32) {
        if tick.is_multiple_of(1000) {
            crate::fixmath::filt_low_pass32(
                i32::from(raw),
                config::BAT_FILT_COEF,
                &mut self.battery_fixdt,
            );
        }
    }

    /// `(int16_t)(batVoltageFixdt >> 16)`.
    pub fn battery_voltage(&self) -> i16 {
        (self.battery_fixdt >> 16) as i16
    }
}

impl Default for ControlState {
    fn default() -> Self {
        Self::new()
    }
}

/// `ABS` in the chopping test, evaluated in `int` like the C macro.
pub fn dc_over_limit(current: i16, limit: i16) -> bool {
    i32::from(current).abs() > i32::from(limit)
}

/// C `CLAMP(phase + pwm_res/2, pwm_margin, pwm_res - pwm_margin)`.
pub fn clamp_pwm(phase: i16, margin: i16) -> u16 {
    let value = i32::from(phase) + i32::from(PWM_RES / 2);
    value.clamp(i32::from(margin), i32::from(PWM_RES - margin)) as u16
}

/// `pwm_margin` selection based on `rtP_Left.z_ctrlTypSel`.
pub fn pwm_margin(ctrl_typ_sel: u8) -> i16 {
    if ctrl_typ_sel == config::FOC_CTRL {
        PWM_MARGIN_FOC
    } else {
        0
    }
}

/// `uint8_t encoding = (hall_u << 2) + (hall_v << 1) + hall_w`.
pub fn hall_encoding(halls: Halls) -> u8 {
    (u8::from(halls.u) << 2) + (u8::from(halls.v) << 1) + u8::from(halls.w)
}

/// Motor position accumulator: `odom += up_or_down(prev, wheel_pos)`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Odometry {
    odom: i32,
    previous: u16,
}

impl Odometry {
    pub const fn new() -> Self {
        Self {
            odom: 0,
            previous: 0,
        }
    }

    pub fn value(&self) -> i32 {
        self.odom
    }

    pub fn update(&mut self, wheel_pos: u16) {
        self.odom = self
            .odom
            .wrapping_add(i32::from(up_or_down(self.previous, wheel_pos)));
        self.previous = wheel_pos;
    }
}

/// Hall inputs after the active-low inversion done by the C handler.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Halls {
    pub u: bool,
    pub v: bool,
    pub w: bool,
}

/// One motor's controller plus its odometry, mirroring `rtM_*` and `odom_*`.
pub struct WheelRuntime {
    pub controller: Controller,
    pub odometry: Odometry,
}

impl WheelRuntime {
    pub fn new(wheel: Wheel) -> Self {
        Self {
            controller: Controller::new(wheel),
            odometry: Odometry::new(),
        }
    }

    /// One C motor block: fill `rtU`, step, clamp the three duties, update the
    /// odometry. Returns the three `CCR` values.
    pub fn step(
        &mut self,
        enable_fin: bool,
        ctrl_mod_req: u8,
        input_target: i16,
        halls: Halls,
        currents: (i16, i16, i16),
        pwm_margin: i16,
    ) -> [u16; 3] {
        let u = &mut self.controller.u;
        u.b_mot_ena = enable_fin;
        u.z_ctrl_mod_req = ctrl_mod_req;
        u.r_inp_tgt = input_target;
        u.b_hall_a = u8::from(halls.u);
        u.b_hall_b = u8::from(halls.v);
        u.b_hall_c = u8::from(halls.w);
        u.i_pha_ab = currents.0;
        u.i_pha_bc = currents.1;
        u.i_dc_link = currents.2;

        self.controller.step();

        let y = self.controller.y;
        let encoding = hall_encoding(halls);
        let wheel_pos = u16::from(VEC_HALL_TO_POS_VALUE[usize::from(encoding)] as u8);
        self.odometry.update(wheel_pos);

        [
            clamp_pwm(y.dc_pha_a, pwm_margin),
            clamp_pwm(y.dc_pha_b, pwm_margin),
            clamp_pwm(y.dc_pha_c, pwm_margin),
        ]
    }

    pub fn outputs(&self) -> ExtY {
        self.controller.y
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constants_match_bldc_c() {
        assert_eq!(PWM_RES, 2000);
        assert_eq!(PWM_MARGIN_FOC, 110);
        assert_eq!(DC_CURRENT_MAX, 600);
        assert_eq!(BATTERY_FIXDT_INIT, 98_500_608);
        assert_eq!(ControlState::new().battery_voltage(), 1503);
    }

    #[test]
    fn offsets_calibrate_for_the_first_2000_ticks() {
        let buffer = AdcBuffer {
            dc_r: 2100,
            dc_l: 1900,
            rl_a: 2001,
            rl_b: 2002,
            rr_b: 2003,
            rr_c: 2004,
            ..AdcBuffer::ZERO
        };
        let mut state = ControlState::new();
        for _ in 0..OFFSET_CAL_TICKS {
            assert!(state.calibrate(&buffer));
        }
        assert_eq!(state.offsets.count, OFFSET_CAL_TICKS);
        assert!(!state.calibrate(&buffer));
        assert_eq!(state.offsets.l_dc, 1900);
        assert_eq!(state.offsets.r_dc, 2099);
        assert_eq!(state.offsets.l_pha_a, 2000); // 2000.5 truncates to 2000
    }

    #[test]
    fn currents_are_offset_minus_sample() {
        let mut offsets = Offsets::new();
        offsets.l_pha_a = 2000;
        offsets.l_pha_b = 2010;
        offsets.r_pha_b = 1990;
        offsets.r_pha_c = 2005;
        offsets.l_dc = 2000;
        offsets.r_dc = 2000;
        let buffer = AdcBuffer {
            dc_r: 2100,
            dc_l: 1900,
            rl_a: 2020,
            rl_b: 1990,
            rr_b: 2050,
            rr_c: 2000,
            ..AdcBuffer::ZERO
        };
        let c = offsets.currents(&buffer);
        assert_eq!(c.l_pha_a, -20);
        assert_eq!(c.l_pha_b, 20);
        assert_eq!(c.l_dc, 100);
        assert_eq!(c.r_pha_b, -60);
        assert_eq!(c.r_pha_c, 5);
        assert_eq!(c.r_dc, -100);
    }

    #[test]
    fn battery_filter_matches_c_fixed_point() {
        let mut state = ControlState::new();
        for raw in [1000u16, 1000, 1000, 1200, 900] {
            state.battery_update(raw, 0);
        }
        assert_eq!(state.battery_fixdt, 96_950_139);
        assert_eq!(state.battery_voltage(), 1479);
    }

    #[test]
    fn battery_filter_only_runs_on_multiples_of_1000() {
        let mut state = ControlState::new();
        state.battery_update(0, 999);
        assert_eq!(state.battery_fixdt, BATTERY_FIXDT_INIT);
        state.battery_update(0, 1000);
        assert_ne!(state.battery_fixdt, BATTERY_FIXDT_INIT);
    }

    #[test]
    fn chopping_uses_absolute_dc_current() {
        assert!(!dc_over_limit(600, 600));
        assert!(!dc_over_limit(-600, 600));
        assert!(dc_over_limit(601, 600));
        assert!(dc_over_limit(-601, 600));
    }

    #[test]
    fn pwm_clamp_matches_c() {
        assert_eq!(clamp_pwm(0, 110), 1000);
        assert_eq!(clamp_pwm(1000, 110), 1890);
        assert_eq!(clamp_pwm(-1000, 110), 110);
        assert_eq!(clamp_pwm(1000, 0), 2000);
        assert_eq!(clamp_pwm(-1000, 0), 0);
        assert_eq!(pwm_margin(config::FOC_CTRL), 110);
        assert_eq!(pwm_margin(config::SIN_CTRL), 0);
    }

    #[test]
    fn modulo_and_direction_match_c() {
        assert_eq!(modulo(0, 6), 0);
        assert_eq!(modulo(-1, 6), 5);
        assert_eq!(modulo(-5, 6), 1);
        assert_eq!(up_or_down(0, 2), 2);
        assert_eq!(up_or_down(2, 0), -2);
        assert_eq!(up_or_down(1, 2), 1);
        assert_eq!(up_or_down(2, 1), -1);
        assert_eq!(up_or_down(3, 3), 0);
    }

    #[test]
    fn odometry_accumulates_hall_positions() {
        let mut odom = Odometry::new();
        odom.update(2);
        odom.update(4);
        odom.update(5);
        assert_eq!(odom.value(), 2 + 2 + 1);
        odom.update(3);
        assert_eq!(odom.value(), 5 - 2);
    }

    #[test]
    fn hall_encoding_matches_selector() {
        assert_eq!(
            hall_encoding(Halls {
                u: false,
                v: false,
                w: false
            }),
            0
        );
        assert_eq!(
            hall_encoding(Halls {
                u: true,
                v: false,
                w: true
            }),
            5
        );
        assert_eq!(
            hall_encoding(Halls {
                u: true,
                v: true,
                w: true
            }),
            7
        );
    }
}
