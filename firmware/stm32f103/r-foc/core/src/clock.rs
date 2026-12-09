//! Clock-tree plan for the STM32F103 mainboard.
//!
//! The pinned C firmware (`SystemClock_Config` in `xbot-fork/Src/main.c`) runs
//! from the internal 8 MHz HSI, divided by two and multiplied by sixteen, for a
//! 64 MHz SYSCLK. This is deliberately not the 72 MHz HSE figure from the
//! datasheet summary: the 16 kHz PWM period (`bldc.c` uses
//! `pwm_res = 64000000 / 2 / PWM_FREQ = 2000`) and every APB rate are derived
//! from 64 MHz, so the Rust port reproduces that tree instead of changing it.
//!
//! The ADC divider is kept at the C value (16 MHz) even though the STM32F103
//! datasheet lists 14 MHz as the maximum. It is a documented deviation that
//! already exists in the verified firmware; moving to `/8` (8 MHz) is a future
//! tuning task, not part of a behaviour-preserving port.

/// Internal high-speed oscillator frequency.
pub const HSI_HZ: u32 = 8_000_000;

/// PLL input: HSI divided by two (`RCC_PLLSOURCE_HSI_DIV2`).
pub const PLL_INPUT_HZ: u32 = HSI_HZ / 2;

/// PLL multiplier (`RCC_PLL_MUL16`).
pub const PLL_MULTIPLIER: u32 = 16;

/// System clock after the PLL: 4 MHz * 16 = 64 MHz.
pub const SYSCLK_HZ: u32 = PLL_INPUT_HZ * PLL_MULTIPLIER;

/// AHB prescaler (`RCC_SYSCLK_DIV1`).
pub const AHB_DIVIDER: u32 = 1;

/// APB1 prescaler (`RCC_HCLK_DIV2`).
pub const APB1_DIVIDER: u32 = 2;

/// APB2 prescaler (`RCC_HCLK_DIV1`).
pub const APB2_DIVIDER: u32 = 1;

/// ADC prescaler (`RCC_ADCPCLK2_DIV4`).
pub const ADC_DIVIDER: u32 = 4;

/// Flash wait states for 48 MHz < SYSCLK <= 72 MHz (`FLASH_LATENCY_2`).
pub const FLASH_WAIT_STATES: u32 = 2;

/// Core and AHB clock.
pub const HCLK_HZ: u32 = SYSCLK_HZ / AHB_DIVIDER;

/// APB1 clock (max 36 MHz on this part).
pub const PCLK1_HZ: u32 = HCLK_HZ / APB1_DIVIDER;

/// APB2 clock.
pub const PCLK2_HZ: u32 = HCLK_HZ / APB2_DIVIDER;

/// ADC clock, matching the pinned C build.
pub const ADC_CLK_HZ: u32 = PCLK2_HZ / ADC_DIVIDER;

/// The datasheet maximum for the ADC clock is 14 MHz; the verified C build
/// runs it at 16 MHz. Exposed so a future change can be tracked explicitly.
pub const ADC_CLOCK_ABOVE_DATASHEET: bool = ADC_CLK_HZ > 14_000_000;

/// PWM frequency of the C firmware (`PWM_FREQ` in `config.h`).
pub const PWM_FREQ_HZ: u32 = 16_000;

/// Timer clock for TIM1/TIM8. Both sit on APB2 with a /1 prescaler, so the
/// timer clock equals PCLK2; the generic rule (APBx timer clock doubles when
/// the APB prescaler is not 1) reduces to the same value here.
pub const TIMER_CLOCK_HZ: u32 = PCLK2_HZ;

/// Timer clock for the APB1 timers (TIM2-TIM7). With an APB1 prescaler other
/// than 1 the timer clock is twice PCLK1, so this is 64 MHz here.
pub const APB1_TIMER_CLOCK_HZ: u32 = if APB1_DIVIDER == 1 {
    PCLK1_HZ
} else {
    PCLK1_HZ * 2
};

/// Immutable description of the clock tree, kept together so tests and the
/// firmware agree on one source of truth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockTree {
    pub sysclk_hz: u32,
    pub hclk_hz: u32,
    pub pclk1_hz: u32,
    pub pclk2_hz: u32,
    pub adc_hz: u32,
    pub timer_hz: u32,
    pub flash_wait_states: u32,
}

/// The clock tree the firmware must reproduce.
pub const CLOCK_TREE: ClockTree = ClockTree {
    sysclk_hz: SYSCLK_HZ,
    hclk_hz: HCLK_HZ,
    pclk1_hz: PCLK1_HZ,
    pclk2_hz: PCLK2_HZ,
    adc_hz: ADC_CLK_HZ,
    timer_hz: TIMER_CLOCK_HZ,
    flash_wait_states: FLASH_WAIT_STATES,
};

/// Auto-reload value for a centre-aligned PWM at `freq_hz`.
///
/// In centre-aligned mode the counter runs up and down, so the period is
/// `2 * ARR / timer_clock`. The C firmware stores exactly this as `pwm_res`.
pub const fn center_aligned_arr(timer_clock_hz: u32, freq_hz: u32) -> u32 {
    timer_clock_hz / 2 / freq_hz
}

/// The PWM auto-reload value the FOC stage expects.
pub const PWM_ARR: u32 = center_aligned_arr(TIMER_CLOCK_HZ, PWM_FREQ_HZ);

#[cfg(test)]
mod tests {
    // The port's job is to pin constants to the C firmware, so asserting on
    // compile-time values is the point of these tests.
    #![allow(clippy::assertions_on_constants)]

    use super::*;

    #[test]
    fn sysclk_matches_c_firmware() {
        assert_eq!(SYSCLK_HZ, 64_000_000);
        assert_eq!(PLL_INPUT_HZ, 4_000_000);
        assert_eq!(PLL_MULTIPLIER, 16);
    }

    #[test]
    fn bus_rates_match_c_firmware() {
        assert_eq!(HCLK_HZ, 64_000_000);
        assert_eq!(PCLK1_HZ, 32_000_000);
        assert_eq!(PCLK2_HZ, 64_000_000);
        assert_eq!(ADC_CLK_HZ, 16_000_000);
    }

    #[test]
    fn bus_rates_respect_datasheet_limits() {
        assert!(HCLK_HZ <= 72_000_000);
        assert!(PCLK1_HZ <= 36_000_000);
        assert!(PCLK2_HZ <= 72_000_000);
    }

    #[test]
    fn adc_deviation_is_recorded() {
        // The C build runs the ADC above the 14 MHz datasheet maximum. Keep the
        // behaviour but make the deviation impossible to miss.
        assert!(ADC_CLOCK_ABOVE_DATASHEET);
    }

    #[test]
    fn flash_latency_is_correct_for_64mhz() {
        // 48 MHz < 64 MHz <= 72 MHz requires two wait states.
        assert_eq!(FLASH_WAIT_STATES, 2);
    }

    #[test]
    fn pwm_period_matches_c_pwm_res() {
        // `bldc.c`: pwm_res = 64000000 / 2 / 16000 = 2000.
        assert_eq!(PWM_ARR, 2000);
        assert_eq!(center_aligned_arr(64_000_000, 16_000), 2000);
    }

    #[test]
    fn apb1_timer_clock_matches_system_clock() {
        // APB1 is /2, so the APB1 timer clock doubles back to 64 MHz.
        assert_eq!(APB1_TIMER_CLOCK_HZ, 64_000_000);
    }

    #[test]
    fn clock_tree_is_consistent() {
        assert_eq!(CLOCK_TREE.sysclk_hz, SYSCLK_HZ);
        assert_eq!(CLOCK_TREE.timer_hz, PCLK2_HZ);
        assert_eq!(CLOCK_TREE.flash_wait_states, FLASH_WAIT_STATES);
    }
}
