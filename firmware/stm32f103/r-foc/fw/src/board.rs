//! Board bring-up for the STM32F103RCT6 mainboard.
//!
//! `gpio_init` reproduces the full `MX_GPIO_Init` from `xbot-fork/Src/setup.c`
//! for `BOARD_VARIANT=0`:
//!
//! | Pin | Use | Configuration |
//! |-----|-----|---------------|
//! | PA0 | left U current | analog |
//! | PA1 | power button | floating input |
//! | PA2/PA3 | UART2 TX/RX (ADC2 ranks 4/5) | analog, later re-mapped by `usart::init` |
//! | PA4 | buzzer | push-pull output, 2 MHz |
//! | PA5 | power latch | push-pull output, 2 MHz, driven high |
//! | PA7 | left low-side U | alternate push-pull, 2 MHz |
//! | PA8/PA9/PA10 | right high-side U/V/W | alternate push-pull, 2 MHz |
//! | PA12 | charger detect | input with pull-up |
//! | PB0/PB1 | left low-side V/W | alternate push-pull, 2 MHz |
//! | PB2 | status LED | push-pull output, 2 MHz |
//! | PB5/PB6/PB7 | left hall U/V/W | floating input |
//! | PB13/PB14/PB15 | right low-side U/V/W | alternate push-pull, 2 MHz |
//! | PC0/PC1/PC2 | left/right DC current, DC link | analog |
//! | PC3/PC4/PC5 | left V, right U/V current | analog |
//! | PC6/PC7/PC8 | left high-side U/V/W | alternate push-pull, 2 MHz |
//! | PC10/PC11/PC12 | right hall U/V/W | floating input |
//!
//! The gate-driver pins are configured, but the motor timers start with
//! `CCR = 0`, so the power stage stays in the braked, disabled state until the
//! control loop enables it. Pin facts come from `docs/wiring.md`; the clock
//! tree comes from `r-foc-core::clock` and mirrors the pinned C firmware.

use stm32f1::stm32f103::Peripherals;

pub struct Board {
    dp: Peripherals,
}

impl Board {
    pub fn init() -> Self {
        let dp = Peripherals::take().expect("peripherals already taken");
        clock_init(&dp);
        gpio_init(&dp);
        Self { dp }
    }

    /// Device peripherals for the remaining init modules.
    pub fn peripherals(&self) -> &Peripherals {
        &self.dp
    }

    /// `main.c` only ever turns the status LED on after the startup melody.
    pub fn led_on(&mut self) {
        self.dp.GPIOB.bsrr().write(|w| w.bs2().set_bit());
    }

    /// Power button (PA1), active high as in `setup.c` (`GPIO_NOPULL`).
    pub fn button_pressed(&self) -> bool {
        self.dp.GPIOA.idr().read().idr1().bit_is_set()
    }

    /// `!HAL_GPIO_ReadPin(CHARGER_PORT, CHARGER_PIN)`: PA12 has a pull-up, so
    /// a connected charger pulls it low and the feedback frame reports `1`.
    pub fn charging(&self) -> bool {
        self.dp.GPIOA.idr().read().idr12().bit_is_clear()
    }

    /// `HAL_GPIO_WritePin(OFF_PORT, OFF_PIN, GPIO_PIN_RESET)`: release the
    /// power latch, which lets the board drop out once the button is up.
    pub fn power_latch_off(&mut self) {
        self.dp.GPIOA.brr().write(|w| w.br5().set_bit());
    }
}

/// Reproduce `SystemClock_Config` from `xbot-fork/Src/main.c`: HSI/2 * 16 =
/// 64 MHz, AHB /1, APB1 /2, APB2 /1, ADC /4.
fn clock_init(dp: &Peripherals) {
    // Two wait states plus the prefetch buffer are valid up to 72 MHz. Set them
    // before raising SYSCLK.
    dp.FLASH
        .acr()
        .modify(|_, w| w.latency().ws2().prftbe().set_bit());

    let rcc = &dp.RCC;
    rcc.cr().modify(|_, w| w.hsion().set_bit());
    while rcc.cr().read().hsirdy().bit_is_clear() {}

    rcc.cfgr().modify(|_, w| {
        w.pllsrc()
            .hsi_div2()
            .pllmul()
            .mul16()
            .hpre()
            .div1()
            .ppre1()
            .div2()
            .ppre2()
            .div1()
            .adcpre()
            .div4()
    });

    rcc.cr().modify(|_, w| w.pllon().set_bit());
    while rcc.cr().read().pllrdy().bit_is_clear() {}

    rcc.cfgr().modify(|_, w| w.sw().pll());
    while !rcc.cfgr().read().sws().is_pll() {}
}

fn gpio_init(dp: &Peripherals) {
    dp.RCC.apb2enr().modify(|_, w| {
        w.afioen()
            .set_bit()
            .iopaen()
            .set_bit()
            .iopben()
            .set_bit()
            .iopcen()
            .set_bit()
    });

    // Port A low: analog current/battery inputs, floating button, latch and
    // buzzer outputs, alternate-function low-side gate.
    dp.GPIOA.crl().modify(|_, w| {
        w.mode0()
            .input()
            .cnf0()
            .push_pull()
            .mode1()
            .input()
            .cnf1()
            .open_drain()
            .mode2()
            .input()
            .cnf2()
            .push_pull()
            .mode3()
            .input()
            .cnf3()
            .push_pull()
            .mode4()
            .output2()
            .cnf4()
            .push_pull()
            .mode5()
            .output2()
            .cnf5()
            .push_pull()
            .mode7()
            .output2()
            .cnf7()
            .alt_push_pull()
    });

    // Power latch first: without it the board drops out as soon as the button
    // is released.
    dp.GPIOA.bsrr().write(|w| w.bs5().set_bit());
    // Buzzer off.
    dp.GPIOA.brr().write(|w| w.br4().set_bit());

    // Port A high: right high-side gate outputs and the charger pull-up.
    dp.GPIOA.crh().modify(|_, w| {
        w.mode8()
            .output2()
            .cnf8()
            .alt_push_pull()
            .mode9()
            .output2()
            .cnf9()
            .alt_push_pull()
            .mode10()
            .output2()
            .cnf10()
            .alt_push_pull()
            .mode12()
            .input()
            .cnf12()
            .alt_push_pull()
    });
    dp.GPIOA.bsrr().write(|w| w.bs12().set_bit());

    // Port B low: left low-side gate outputs, LED and left hall inputs.
    dp.GPIOB.crl().modify(|_, w| {
        w.mode0()
            .output2()
            .cnf0()
            .alt_push_pull()
            .mode1()
            .output2()
            .cnf1()
            .alt_push_pull()
            .mode2()
            .output2()
            .cnf2()
            .push_pull()
            .mode5()
            .input()
            .cnf5()
            .open_drain()
            .mode6()
            .input()
            .cnf6()
            .open_drain()
            .mode7()
            .input()
            .cnf7()
            .open_drain()
    });

    // Status LED off until the startup melody finishes.
    dp.GPIOB.brr().write(|w| w.br2().set_bit());

    // Port B high: right low-side gate outputs.
    dp.GPIOB.crh().modify(|_, w| {
        w.mode13()
            .output2()
            .cnf13()
            .alt_push_pull()
            .mode14()
            .output2()
            .cnf14()
            .alt_push_pull()
            .mode15()
            .output2()
            .cnf15()
            .alt_push_pull()
    });

    // Port C low: analog current/DC-link inputs and left high-side gate.
    dp.GPIOC.crl().modify(|_, w| {
        w.mode0()
            .input()
            .cnf0()
            .push_pull()
            .mode1()
            .input()
            .cnf1()
            .push_pull()
            .mode2()
            .input()
            .cnf2()
            .push_pull()
            .mode3()
            .input()
            .cnf3()
            .push_pull()
            .mode4()
            .input()
            .cnf4()
            .push_pull()
            .mode5()
            .input()
            .cnf5()
            .push_pull()
            .mode6()
            .output2()
            .cnf6()
            .alt_push_pull()
            .mode7()
            .output2()
            .cnf7()
            .alt_push_pull()
    });

    // Port C high: remaining left high-side gate and right hall inputs.
    dp.GPIOC.crh().modify(|_, w| {
        w.mode8()
            .output2()
            .cnf8()
            .alt_push_pull()
            .mode10()
            .input()
            .cnf10()
            .open_drain()
            .mode11()
            .input()
            .cnf11()
            .open_drain()
            .mode12()
            .input()
            .cnf12()
            .open_drain()
    });
}
