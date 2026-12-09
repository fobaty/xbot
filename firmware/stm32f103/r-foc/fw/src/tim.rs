//! Motor PWM timers: TIM1 (right) and TIM8 (left).
//!
//! Source of truth: `MX_TIM_Init` in `xbot-fork/Src/setup.c`. Both timers run
//! centre-aligned at 16 kHz (`ARR = 64 MHz / 2 / 16 kHz = 2000`), with the
//! same three complementary channels and dead time. TIM8 is gated by TIM1 and
//! starts one ADC conversion time late so the phase-current sampling window
//! lands in the low-side ON region of both bridges.
//!
//! The HAL calls are replaced by the register sequences they perform:
//!
//! | HAL call | Registers |
//! |---|---|
//! | `HAL_TIM_PWM_Init` | `CR1` CMS/DIR/CKD/ARPE, `ARR`, `PSC`, `RCR`, `EGR.UG` |
//! | `HAL_TIMEx_MasterConfigSynchronization` | `CR2.MMS`, `SMCR.MSM` |
//! | `HAL_TIM_SlaveConfigSynchronization` | `SMCR.TS`/`SMS` |
//! | `HAL_TIM_PWM_ConfigChannel` | `CCMR1/2` PWM mode, `CR2` idle states, `CCR` |
//! | `HAL_TIMEx_ConfigBreakDeadTime` | whole `BDTR` |
//! | `HAL_TIM_PWM_Start` / `HAL_TIMEx_PWMN_Start` | `CCER`, `BDTR.MOE`, `CR1.CEN` |
//!
//! The timers are started with `CCR = 0`, which leaves the high-side outputs
//! off and the low-side outputs on: the same braked, disabled state the C
//! firmware holds until the control loop decides to enable the motors.

use r_foc_core::clock;
use r_foc_core::config;
use stm32f1::stm32f103::tim1::RegisterBlock as Tim;
use stm32f1::stm32f103::Peripherals;

/// `MX_TIM_Init`.
#[allow(unsafe_code)]
pub fn init(dp: &Peripherals) {
    dp.RCC
        .apb2enr()
        .modify(|_, w| w.tim1en().set_bit().tim8en().set_bit());

    // RIGHT_TIM (TIM1): master, TRGO = CNT_EN, master/slave mode off.
    configure_timebase(&dp.TIM1);
    dp.TIM1.cr2().modify(|_, w| w.mms().enable());
    dp.TIM1.smcr().modify(|_, w| w.msm().no_sync());
    configure_channel(&dp.TIM1, 1);
    configure_channel(&dp.TIM1, 2);
    configure_channel(&dp.TIM1, 3);
    configure_dead_time(&dp.TIM1);

    // LEFT_TIM (TIM8): TRGO = update, master/slave mode on, gated by ITR0
    // (TIM1's TRGO).
    configure_timebase(&dp.TIM8);
    dp.TIM8.cr2().modify(|_, w| w.mms().update());
    dp.TIM8
        .smcr()
        .modify(|_, w| w.msm().sync().ts().itr0().sms().gated_mode());

    // Start counting at one ADC conversion time so the phase-current samples
    // are aligned with the low-side ON region of both bridges.
    dp.TIM8
        .cnt()
        .write(|w| unsafe { w.cnt().bits(config::ADC_TOTAL_CONV_TIME as u16) });

    configure_channel(&dp.TIM8, 1);
    configure_channel(&dp.TIM8, 2);
    configure_channel(&dp.TIM8, 3);
    configure_dead_time(&dp.TIM8);

    // `LEFT_TIM->BDTR &= ~TIM_BDTR_MOE; RIGHT_TIM->BDTR &= ~TIM_BDTR_MOE;`
    // The dead-time config already leaves MOE clear; the explicit clears are
    // kept to mirror the C call order.
    dp.TIM8.bdtr().modify(|_, w| w.moe().clear_bit());
    dp.TIM1.bdtr().modify(|_, w| w.moe().clear_bit());

    pwm_start(&dp.TIM8, 1);
    pwm_start(&dp.TIM8, 2);
    pwm_start(&dp.TIM8, 3);
    pwm_n_start(&dp.TIM8, 1);
    pwm_n_start(&dp.TIM8, 2);
    pwm_n_start(&dp.TIM8, 3);

    pwm_start(&dp.TIM1, 1);
    pwm_start(&dp.TIM1, 2);
    pwm_start(&dp.TIM1, 3);
    pwm_n_start(&dp.TIM1, 1);
    pwm_n_start(&dp.TIM1, 2);
    pwm_n_start(&dp.TIM1, 3);

    // `htim_left.Instance->RCR = 1;` and the final `__HAL_TIM_ENABLE` on the
    // right timer. TIM8 is gated by TIM1, so it only counts once this last
    // enable sets TIM1's CNT_EN trigger high.
    dp.TIM8.rcr().write(|w| unsafe { w.rep().bits(1) });
    dp.TIM1.cr1().modify(|_, w| w.cen().set_bit());
}

/// `TIM_Base_SetConfig` for the centre-aligned PWM time base.
#[allow(unsafe_code)]
fn configure_timebase(tim: &Tim) {
    tim.cr1().modify(|_, w| {
        w.dir()
            .up()
            .cms()
            .center_aligned1()
            .ckd()
            .div1()
            .arpe()
            .disabled()
    });
    tim.arr()
        .write(|w| unsafe { w.arr().bits(clock::PWM_ARR as u16) });
    tim.psc().write(|w| unsafe { w.psc().bits(0) });
    tim.rcr().write(|w| unsafe { w.rep().bits(0) });
    // Reload the prescaler and repetition counter immediately.
    tim.egr().write(|w| w.ug().set_bit());
}

/// `TIM_OCx_SetConfig` + `HAL_TIM_PWM_ConfigChannel`: PWM1 mode, active-high
/// main output, active-low complementary output, idle states as in the C
/// configuration, and the preload enable bit set afterwards.
#[allow(unsafe_code)]
fn configure_channel(tim: &Tim, channel: u8) {
    match channel {
        1 => {
            tim.ccer().modify(|_, w| w.cc1e().clear_bit());
            tim.ccmr1_output()
                .modify(|_, w| w.oc1m().pwm_mode1().cc1s().output());
            tim.cr2().modify(|_, w| w.ois1().reset().ois1n().set_());
            // `TIM_OC1_SetConfig` writes back a CCER whose enable, polarity
            // and complementary bits are all clear.
            tim.ccer().modify(|_, w| {
                w.cc1e()
                    .clear_bit()
                    .cc1p()
                    .clear_bit()
                    .cc1np()
                    .clear_bit()
                    .cc1ne()
                    .clear_bit()
            });
            // `HAL_TIM_PWM_ConfigChannel`: preload enable for the duty value.
            tim.ccmr1_output().modify(|_, w| w.oc1pe().set_bit());
        }
        2 => {
            tim.ccer().modify(|_, w| w.cc2e().clear_bit());
            tim.ccmr1_output()
                .modify(|_, w| w.oc2m().pwm_mode1().cc2s().output());
            tim.cr2().modify(|_, w| w.ois2().reset().ois2n().set_());
            tim.ccer().modify(|_, w| {
                w.cc2e()
                    .clear_bit()
                    .cc2p()
                    .clear_bit()
                    .cc2np()
                    .clear_bit()
                    .cc2ne()
                    .clear_bit()
            });
            tim.ccmr1_output().modify(|_, w| w.oc2pe().set_bit());
        }
        3 => {
            tim.ccer().modify(|_, w| w.cc3e().clear_bit());
            tim.ccmr2_output()
                .modify(|_, w| w.oc3m().pwm_mode1().cc3s().output());
            tim.cr2().modify(|_, w| w.ois3().reset().ois3n().set_());
            tim.ccer().modify(|_, w| {
                w.cc3e()
                    .clear_bit()
                    .cc3p()
                    .clear_bit()
                    .cc3np()
                    .clear_bit()
                    .cc3ne()
                    .clear_bit()
            });
            tim.ccmr2_output().modify(|_, w| w.oc3pe().set_bit());
        }
        _ => return,
    }

    tim.ccr((channel - 1) as usize)
        .write(|w| unsafe { w.ccr().bits(0) });
}

/// `HAL_TIMEx_ConfigBreakDeadTime`, including the whole-register write.
#[allow(unsafe_code)]
fn configure_dead_time(tim: &Tim) {
    tim.bdtr().write(|w| {
        unsafe { w.dtg().bits(config::DEAD_TIME as u8) }
            .lock()
            .off()
            .ossi()
            .set_bit()
            .ossr()
            .set_bit()
            .bke()
            .clear_bit()
            .bkp()
            .clear_bit()
            .aoe()
            .clear_bit()
            .moe()
            .clear_bit()
    });
}

/// `HAL_TIM_PWM_Start`: enable the main output, MOE, then the counter.
fn pwm_start(tim: &Tim, channel: u8) {
    match channel {
        1 => {
            tim.ccer().modify(|_, w| w.cc1e().set_bit());
        }
        2 => {
            tim.ccer().modify(|_, w| w.cc2e().set_bit());
        }
        3 => {
            tim.ccer().modify(|_, w| w.cc3e().set_bit());
        }
        _ => return,
    }
    tim.bdtr().modify(|_, w| w.moe().set_bit());
    tim.cr1().modify(|_, w| w.cen().set_bit());
}

/// `HAL_TIMEx_PWMN_Start`: enable the complementary output, MOE, counter.
fn pwm_n_start(tim: &Tim, channel: u8) {
    match channel {
        1 => {
            tim.ccer().modify(|_, w| w.cc1ne().set_bit());
        }
        2 => {
            tim.ccer().modify(|_, w| w.cc2ne().set_bit());
        }
        3 => {
            tim.ccer().modify(|_, w| w.cc3ne().set_bit());
        }
        _ => return,
    }
    tim.bdtr().modify(|_, w| w.moe().set_bit());
    tim.cr1().modify(|_, w| w.cen().set_bit());
}
