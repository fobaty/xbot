//! 1 kHz millisecond timebase, matching `HAL_GetTick`/`HAL_Delay` in the C
//! firmware (`HAL_SYSTICK_Config(HCLK / 1000)`).
//!
//! The buzzer pair cue and every blocking beep depend on this clock, so it is
//! kept separate from the 16 kHz control tick.

use core::sync::atomic::{AtomicU32, Ordering};

use cortex_m::peripheral::syst::SystClkSource;
use cortex_m::peripheral::SYST;

static MILLIS: AtomicU32 = AtomicU32::new(0);

pub fn init(mut syst: SYST) {
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload(r_foc_core::clock::SYSCLK_HZ / 1000 - 1);
    syst.clear_current();
    syst.enable_counter();
    syst.enable_interrupt();
}

#[cortex_m_rt::exception]
fn SysTick() {
    MILLIS.fetch_add(1, Ordering::Relaxed);
}

pub fn now_ms() -> u32 {
    MILLIS.load(Ordering::Relaxed)
}

/// Busy wait while SysTick advances. Mirrors `HAL_Delay`, which also spins on
/// the millisecond counter.
pub fn delay_ms(ms: u32) {
    let start = now_ms();
    while now_ms().wrapping_sub(start) < ms {
        cortex_m::asm::nop();
    }
}
