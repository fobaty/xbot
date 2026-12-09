//! The 16 kHz FOC control loop: `DMA1_Channel1_IRQHandler`.
//!
//! Source of truth: `xbot-fork/Src/bldc.c`. The handler runs on every ADC
//! transfer-complete, spends its first 2000 interrupts calibrating the current
//! offsets, then filters the battery voltage, scales the phase/DC currents,
//! applies the level-2 current chopping to both bridges, advances the buzzer
//! engine, and steps the left and right controllers.
//!
//! The pure parts live in [`r_foc_core::motor`]; this module owns the statics
//! that the C file had as globals (`enable`, `pwml`, `pwmr`, `ctrlModReq`,
//! `batVoltage`, the odometry counters) and the register accesses. The
//! accessors are ready for the `main.c` control loop and the feedback frame,
//! which land in later increments.
#![allow(dead_code)]

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicI16, AtomicI32, AtomicU8, Ordering};

use cortex_m::interrupt::{free, Mutex};
use r_foc_core::adc::AdcBuffer;
use r_foc_core::config;
use r_foc_core::foc::model::ExtY;
use r_foc_core::foc::params::Wheel;
use r_foc_core::motor::{self, ControlState, Halls, WheelRuntime};
use stm32f1::stm32f103::{interrupt, tim1::RegisterBlock as Tim, DMA1, GPIOB, GPIOC, TIM1, TIM8};

/// `BLDC_controller` instances (`rtM_Left`, `rtM_Right`).
static LEFT: Mutex<RefCell<Option<WheelRuntime>>> = Mutex::new(RefCell::new(None));
static RIGHT: Mutex<RefCell<Option<WheelRuntime>>> = Mutex::new(RefCell::new(None));

/// Offset calibration and the battery filter accumulator.
static STATE: Mutex<RefCell<ControlState>> = Mutex::new(RefCell::new(ControlState::new()));

/// `uint8_t enable`, initially zero for safety.
static ENABLE: AtomicBool = AtomicBool::new(false);

/// `uint8_t ctrlModReq = CTRL_MOD_REQ`.
static CTRL_MOD_REQ: AtomicU8 = AtomicU8::new(config::CTRL_MOD_REQ);

/// `volatile int pwml` / `pwmr`: target values written by the control loop.
static PWM_L: AtomicI32 = AtomicI32::new(0);
static PWM_R: AtomicI32 = AtomicI32::new(0);

/// `int16_t batVoltage` and the odometry counters read by the main loop.
static BATTERY: AtomicI16 = AtomicI16::new((motor::BATTERY_FIXDT_INIT >> 16) as i16);
static ODOM_L: AtomicI32 = AtomicI32::new(0);
static ODOM_R: AtomicI32 = AtomicI32::new(0);

/// `BLDC_Init` for both motors. Runs before the ADC is started.
pub fn init() {
    free(|cs| {
        *LEFT.borrow(cs).borrow_mut() = Some(WheelRuntime::new(Wheel::Left));
        *RIGHT.borrow(cs).borrow_mut() = Some(WheelRuntime::new(Wheel::Right));
    });
}

pub fn set_enable(enable: bool) {
    ENABLE.store(enable, Ordering::Relaxed);
}

pub fn enable() -> bool {
    ENABLE.load(Ordering::Relaxed)
}

pub fn set_control_mode_request(mode: u8) {
    CTRL_MOD_REQ.store(mode, Ordering::Relaxed);
}

pub fn control_mode_request() -> u8 {
    CTRL_MOD_REQ.load(Ordering::Relaxed)
}

/// `pwml = cmdL; pwmr = cmdR;` from the control loop.
pub fn set_pwm(left: i32, right: i32) {
    PWM_L.store(left, Ordering::Relaxed);
    PWM_R.store(right, Ordering::Relaxed);
}

pub fn battery_voltage() -> i16 {
    BATTERY.load(Ordering::Relaxed)
}

pub fn odometry() -> Option<(i32, i32)> {
    free(|cs| {
        let left = LEFT.borrow(cs).borrow();
        let right = RIGHT.borrow(cs).borrow();
        Some((
            left.as_ref()?.odometry.value(),
            right.as_ref()?.odometry.value(),
        ))
    })
}

pub fn left_outputs() -> Option<ExtY> {
    free(|cs| LEFT.borrow(cs).borrow().as_ref().map(WheelRuntime::outputs))
}

pub fn right_outputs() -> Option<ExtY> {
    free(|cs| {
        RIGHT
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(WheelRuntime::outputs)
    })
}

/// `rtU_Left.i_DCLink` / `rtU_Right.i_DCLink`, the measured DC-link currents
/// the control loop turns into the feedback `currentL`/`currentR` fields.
pub fn left_dc_link_current() -> Option<i16> {
    free(|cs| {
        LEFT.borrow(cs)
            .borrow()
            .as_ref()
            .map(|runtime| runtime.controller.u.i_dc_link)
    })
}

pub fn right_dc_link_current() -> Option<i16> {
    free(|cs| {
        RIGHT
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|runtime| runtime.controller.u.i_dc_link)
    })
}

/// `rtP_Left.i_max = rtP_Right.i_max = ...` from `updateCurSpdLim` and the
/// EEPROM branch of `Input_Init`.
pub fn set_motor_limits(i_max: i16, n_max: i16) {
    free(|cs| {
        if let Some(left) = LEFT.borrow(cs).borrow_mut().as_mut() {
            left.controller.p.i_max = i_max;
            left.controller.p.n_max = n_max;
        }
        if let Some(right) = RIGHT.borrow(cs).borrow_mut().as_mut() {
            right.controller.p.i_max = i_max;
            right.controller.p.n_max = n_max;
        }
    });
}

/// `rtP_Left.i_max` / `rtP_Left.n_max`, read for `saveConfig`.
pub fn motor_limits() -> Option<(i16, i16)> {
    free(|cs| {
        LEFT.borrow(cs)
            .borrow()
            .as_ref()
            .map(|runtime| (runtime.controller.p.i_max, runtime.controller.p.n_max))
    })
}

/// `rtP_Left.b_fieldWeakEna || rtP_Right.b_fieldWeakEna` for `Input_Lim_Init`.
pub fn field_weak_enabled() -> bool {
    free(|cs| {
        let left = LEFT
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|runtime| runtime.controller.p.b_field_weak_ena)
            .unwrap_or(false);
        let right = RIGHT
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|runtime| runtime.controller.p.b_field_weak_ena)
            .unwrap_or(false);
        left || right
    })
}

/// `DMA1_Channel1_IRQHandler`.
#[allow(unsafe_code)]
#[interrupt]
fn DMA1_CHANNEL1() {
    let dma = unsafe { &*DMA1::PTR };
    dma.ifcr().write(|w| w.ctcif1().set_bit());

    let buffer: AdcBuffer = crate::adc::snapshot();

    // The first 2000 interrupts only calibrate the current offsets.
    let calibrating = free(|cs| STATE.borrow(cs).borrow_mut().calibrate(&buffer));
    if calibrating {
        return;
    }

    // `if (buzzerTimer % 1000 == 0)`; the C counter is read before its
    // increment, which happens inside the buzzer engine below.
    let tick = crate::buzzer::timer();
    let battery = free(|cs| {
        let mut state = STATE.borrow(cs).borrow_mut();
        state.battery_update(buffer.batt1, tick);
        state.battery_voltage()
    });
    BATTERY.store(battery, Ordering::Relaxed);

    let currents = free(|cs| STATE.borrow(cs).borrow().offsets.currents(&buffer));

    // Level-2 protection: chop the bridge when the DC-link current is over
    // `I_DC_MAX` or the motors are disabled.
    let enable = ENABLE.load(Ordering::Relaxed);
    let left_moe = enable && !motor::dc_over_limit(currents.l_dc, motor::DC_CURRENT_MAX);
    let right_moe = enable && !motor::dc_over_limit(currents.r_dc, motor::DC_CURRENT_MAX);
    set_moe(left_timer(), left_moe);
    set_moe(right_timer(), right_moe);

    crate::buzzer::tick_isr();

    let ctrl_mod_req = CTRL_MOD_REQ.load(Ordering::Relaxed);
    let target_left = PWM_L.load(Ordering::Relaxed) as i16;
    let target_right = PWM_R.load(Ordering::Relaxed) as i16;

    let (left_pwm, right_pwm) = free(|cs| {
        let mut left_slot = LEFT.borrow(cs).borrow_mut();
        let mut right_slot = RIGHT.borrow(cs).borrow_mut();
        let (Some(left), Some(right)) = (left_slot.as_mut(), right_slot.as_mut()) else {
            return ([0; 3], [0; 3]);
        };

        // `enableFin = enable && !rtY_Left.z_errCode && !rtY_Right.z_errCode`
        // uses the outputs of the previous step.
        let enable_fin =
            enable && left.controller.y.z_err_code == 0 && right.controller.y.z_err_code == 0;
        let margin = motor::pwm_margin(left.controller.p.z_ctrl_typ_sel);

        let left_pwm = left.step(
            enable_fin,
            ctrl_mod_req,
            target_left,
            read_left_halls(),
            (currents.l_pha_a, currents.l_pha_b, currents.l_dc),
            margin,
        );
        let right_pwm = right.step(
            enable_fin,
            ctrl_mod_req,
            target_right,
            read_right_halls(),
            (currents.r_pha_b, currents.r_pha_c, currents.r_dc),
            margin,
        );

        ODOM_L.store(left.odometry.value(), Ordering::Relaxed);
        ODOM_R.store(right.odometry.value(), Ordering::Relaxed);
        (left_pwm, right_pwm)
    });

    write_pwm(left_timer(), left_pwm);
    write_pwm(right_timer(), right_pwm);
}

#[allow(unsafe_code)]
fn left_timer() -> &'static Tim {
    unsafe { &*TIM8::PTR }
}

#[allow(unsafe_code)]
fn right_timer() -> &'static Tim {
    unsafe { &*TIM1::PTR }
}

/// `LEFT_TIM->BDTR MOE` / `RIGHT_TIM->BDTR MOE`.
fn set_moe(tim: &Tim, enabled: bool) {
    tim.bdtr().modify(|_, w| {
        if enabled {
            w.moe().set_bit()
        } else {
            w.moe().clear_bit()
        }
    });
}

/// `LEFT_TIM->CCR1..3` / `RIGHT_TIM->CCR1..3`.
#[allow(unsafe_code)]
fn write_pwm(tim: &Tim, values: [u16; 3]) {
    for (index, value) in values.iter().enumerate() {
        tim.ccr(index).write(|w| unsafe { w.ccr().bits(*value) });
    }
}

/// `LEFT_HALL_*` read as `!(IDR & PIN)`.
#[allow(unsafe_code)]
fn read_left_halls() -> Halls {
    let idr = unsafe { &*GPIOB::PTR }.idr().read();
    Halls {
        u: idr.idr5().bit_is_clear(),
        v: idr.idr6().bit_is_clear(),
        w: idr.idr7().bit_is_clear(),
    }
}

/// `RIGHT_HALL_*` read as `!(IDR & PIN)`.
#[allow(unsafe_code)]
fn read_right_halls() -> Halls {
    let idr = unsafe { &*GPIOC::PTR }.idr().read();
    Halls {
        u: idr.idr10().bit_is_clear(),
        v: idr.idr11().bit_is_clear(),
        w: idr.idr12().bit_is_clear(),
    }
}
