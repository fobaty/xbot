//! Rust bring-up firmware for the XBOT STM32F103 FOC mainboard.
//!
//! Faithful increment of the Rust replacement for `xbot-fork`: the clock tree,
//! power latch, startup melody and status LED reproduce the C firmware. The
//! buzzer state machine is a line-for-line translation and runs from the same
//! 16 kHz cadence. The USART2 control/feedback link is configured with the same
//! DMA setup and interrupt behaviour, so incoming frames are already decoded
//! into the command record. The motor PWM timers, the dual ADC acquisition
//! chain and the 16 kHz `DMA1_Channel1` control loop are configured with the
//! same registers and order as `main.c`; the loop starts with the motors
//! disabled, exactly like the C firmware.
//!
//! Run with `probe-rs run --chip STM32F103RC` to see the defmt log over RTT.
//! Flashing on the robot still follows `docs/flashing.md` and needs approval.

#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod adc;
mod board;
mod buzzer;
mod control;
mod flash;
mod foc;
mod tim;
mod time;
mod usart;

use cortex_m_rt::entry;
use defmt_rtt as _;
use panic_halt as _;

// Every defmt line carries the millisecond timebase, matching `HAL_GetTick`.
defmt::timestamp!("{=u32:us}", crate::time::now_ms().wrapping_mul(1_000));

#[entry]
fn main() -> ! {
    let cp = cortex_m::Peripherals::take().expect("core peripherals already taken");
    let mut board = board::Board::init();

    time::init(cp.SYST);
    // `main.c` order: MX_GPIO_Init, MX_TIM_Init, MX_ADC1_Init, MX_ADC2_Init,
    // BLDC_Init, Input_Init, then HAL_ADC_Start.
    tim::init(board.peripherals());
    adc::init(board.peripherals());
    foc::init();
    // `Input_Init`: the USART2 link first, then the EEPROM configuration load
    // (or the `config.h` fallback) that `main.c` performs in the same call.
    usart::init(board.peripherals());
    control::init();
    // Starting the ADCs enables the 16 kHz FOC control loop. The motors stay
    // disabled (`enable == 0`) until the control loop arms them.
    adc::start(board.peripherals());

    defmt::info!(
        "r-foc bring-up: SYSCLK={} Hz PCLK1={} Hz PWM_ARR={}",
        r_foc_core::clock::SYSCLK_HZ,
        r_foc_core::clock::PCLK1_HZ,
        r_foc_core::clock::PWM_ARR,
    );

    // `main.c`: melody, then LED on, then wait for the button to be released.
    buzzer::poweron_melody();
    board.led_on();
    while board.button_pressed() {
        time::delay_ms(10);
    }

    // `main.c` services the non-blocking beep cue once per 5 ms main-loop tick.
    control::run(&mut board);
}
