//! Hardware glue for the buzzer.
//!
//! The pure state machine is in `r_foc_core::buzzer`; this module owns the
//! buzzer pin (PA4), the blocking beep helpers that mirror `util.c`, and the
//! glue that lets the ADC/DMA control loop advance the engine. The tick rate
//! is the PWM frequency (16 kHz), exactly like the C firmware, which calls the
//! same state machine from `DMA1_Channel1_IRQHandler`.
//!
//! The blocking helpers are complete translations of `util.c`; the control
//! loop calls them at the same points as the C firmware.
#![allow(dead_code)]

use core::cell::RefCell;

use cortex_m::interrupt::{free, Mutex};
use r_foc_core::buzzer::{Buzzer, BuzzerAction};
use r_foc_core::melody::{self, BeepPair, PairAction};

use crate::time;

static BUZZER: Mutex<RefCell<Buzzer>> = Mutex::new(RefCell::new(Buzzer::new()));
static BEEP_PAIR: Mutex<RefCell<BeepPair>> = Mutex::new(RefCell::new(BeepPair::new()));

/// `buzzerTimer` as seen by the control loop; the battery filter samples on
/// multiples of 1000 before the engine increments it.
pub(crate) fn timer() -> u32 {
    free(|cs| BUZZER.borrow(cs).borrow().timer())
}

/// One interrupt of the square-wave engine, called from the ADC/DMA handler.
pub(crate) fn tick_isr() {
    let action = free(|cs| BUZZER.borrow(cs).borrow_mut().tick());
    apply(action);
}

#[allow(unsafe_code)]
fn apply(action: BuzzerAction) {
    let gpioa = unsafe { &*stm32f1::stm32f103::GPIOA::PTR };
    match action {
        BuzzerAction::None => {}
        BuzzerAction::Toggle => {
            // HAL_GPIO_TogglePin reads ODR and drives the opposite level.
            if gpioa.odr().read().odr4().bit_is_set() {
                gpioa.brr().write(|w| w.br4().set_bit());
            } else {
                gpioa.bsrr().write(|w| w.bs4().set_bit());
            }
        }
        BuzzerAction::SetLow => {
            gpioa.brr().write(|w| w.br4().set_bit());
        }
    }
}

fn set(count: u8, freq: u8, pattern: u8) {
    free(|cs| BUZZER.borrow(cs).borrow_mut().set(count, freq, pattern));
}

fn set_freq(freq: u8) {
    free(|cs| BUZZER.borrow(cs).borrow_mut().set_freq(freq));
}

fn set_count(count: u8) {
    free(|cs| BUZZER.borrow(cs).borrow_mut().set_count(count));
}

/// `poweronMelody`: descending tone, 100 ms per step.
pub fn poweron_melody() {
    set_count(0);
    for &freq in melody::POWERON_STEPS.iter() {
        set_freq(freq);
        time::delay_ms(melody::STEP_MS);
    }
    set_freq(0);
}

/// `poweroff`: ascending tone, 100 ms per step, before the power latch drops.
pub fn poweroff_melody() {
    for &freq in melody::POWEROFF_STEPS.iter() {
        set(0, freq, 0);
        time::delay_ms(melody::STEP_MS);
    }
}

/// `beepShort`.
pub fn beep_short(freq: u8) {
    set_count(0);
    set_freq(freq);
    time::delay_ms(melody::BEEP_SHORT_MS);
    set_freq(0);
}

/// `beepLong`.
pub fn beep_long(freq: u8) {
    set_count(0);
    set_freq(freq);
    time::delay_ms(melody::BEEP_LONG_MS);
    set_freq(0);
}

/// `beepShortMany`.
pub fn beep_short_many(count: u8, increasing: bool) {
    for freq in melody::short_many_freqs(count, increasing) {
        beep_short(freq);
    }
}

/// `beepCount`: arm the non-blocking engine (count, frequency, pattern).
pub fn beep_count(count: u8, freq: u8, pattern: u8) {
    set(count, freq, pattern);
}

/// `beepPair`.
pub fn beep_pair() {
    let now = time::now_ms();
    let action = free(|cs| BEEP_PAIR.borrow(cs).borrow_mut().start(now));
    apply_pair(action);
}

/// `beepService`.
pub fn beep_service() {
    let now = time::now_ms();
    let action = free(|cs| BEEP_PAIR.borrow(cs).borrow_mut().service(now));
    apply_pair(action);
}

fn apply_pair(action: PairAction) {
    match action {
        PairAction::None => {}
        PairAction::SetFreq(freq) => set(0, freq, 0),
        PairAction::Stop => set_freq(0),
    }
}
