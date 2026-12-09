//! Dual ADC acquisition: ADC1/ADC2, DMA1 channel 1 and the AFIO remap.
//!
//! Source of truth: `MX_ADC1_Init`, `MX_ADC2_Init` and the `HAL_ADC_Start`
//! pair in `xbot-fork/Src/main.c`.
//!
//! Both ADCs run in regular simultaneous dual mode at the PWM rate. ADC1 is
//! the master, triggered by TIM8's TRGO through the AFIO regular-trigger
//! remap; ADC2 is the slave. Each trigger converts five ranks and
//! `DMA1_Channel1` moves the five packed 32-bit words into [`AdcBuffer`].
//!
//! [`init`] reproduces `MX_ADC1_Init` + `MX_ADC2_Init`, including the DMA
//! channel configuration. [`start`] is the exact `HAL_ADC_Start` pair plus the
//! NVIC enable from `MX_ADC1_Init`; `main` calls it after `BLDC_Init` and
//! `Input_Init`, at the same point as the C firmware. Once started, the
//! transfer-complete interrupt is the FOC control loop in `fw/src/foc.rs`.
#![allow(dead_code)]

use core::cell::RefCell;

use cortex_m::interrupt::{free, Mutex};
use cortex_m::peripheral::NVIC;
use r_foc_core::adc::{
    smpr1_value, smpr2_value, sqr3_value, AdcBuffer, ADC1_SEQUENCE, ADC2_SEQUENCE, DMA_WORDS,
    SQR1_L,
};
use r_foc_core::clock;
use stm32f1::stm32f103::{Interrupt, Peripherals, ADC1};

/// `adc_buffer`: the DMA target. The `Mutex`/`RefCell` wrapper gives a stable,
/// word-aligned address; the DMA writes it asynchronously and the control-loop
/// interrupt will read it.
static ADC_BUFFER: Mutex<RefCell<AdcBuffer>> = Mutex::new(RefCell::new(AdcBuffer::ZERO));

/// `ADC1->DR` offset inside the ADC register block (`JDR[4]` ends at `0x4C`).
const ADC_DR_OFFSET: u32 = 0x4C;

/// `MX_ADC1_Init` + `MX_ADC2_Init`.
pub fn init(dp: &Peripherals) {
    // `MX_ADC1_Init` owns the ADC1 registers and the DMA1 channel; it runs
    // before `MX_ADC2_Init` in `main.c`.
    init_adc1(dp);
    init_dma(dp);
    init_adc2(dp);
}

/// `MX_ADC1_Init`: master ADC.
#[allow(unsafe_code)]
fn init_adc1(dp: &Peripherals) {
    dp.RCC.apb2enr().modify(|_, w| w.adc1en().set_bit());
    let adc = &dp.ADC1;

    // `HAL_ADC_Init`: scan mode, right alignment, TIM8 TRGO trigger, no
    // continuous conversion, five ranks.
    adc.cr1().modify(|_, w| w.scan().set_bit());
    adc.cr2()
        .modify(|_, w| w.align().right().extsel().exti11().cont().single());
    adc.sqr1().write(|w| unsafe { w.l().bits(SQR1_L as u8) });

    // `__HAL_AFIO_REMAP_ADC1_ETRGREG_ENABLE`: ADC1 regular trigger -> TIM8.
    dp.AFIO
        .mapr()
        .modify(|_, w| w.adc1_etrgreg_remap().set_bit());

    // `HAL_ADCEx_MultiModeConfigChannel`: regular simultaneous dual mode.
    adc.cr1().modify(|_, w| w.dualmod().regular());

    // `HAL_ADC_ConfigChannel` for each rank: channel, sampling time, rank.
    adc.sqr3()
        .write(|w| unsafe { w.bits(sqr3_value(&ADC1_SEQUENCE)) });
    adc.smpr1()
        .write(|w| unsafe { w.bits(smpr1_value(&ADC1_SEQUENCE)) });
    adc.smpr2()
        .write(|w| unsafe { w.bits(smpr2_value(&ADC1_SEQUENCE)) });

    // Rank 5 is the internal temperature sensor. `HAL_ADC_ConfigChannel`
    // enables `TSVREFE` and waits the 10 us stabilisation time.
    adc.cr2().modify(|_, w| w.tsvrefe().set_bit());
    cortex_m::asm::delay(10 * (clock::SYSCLK_HZ / 1_000_000));

    // `hadc1.Instance->CR2 |= ADC_CR2_DMA | ADC_CR2_TSVREFE;` then
    // `__HAL_ADC_ENABLE` (ADON only; `HAL_ADC_Start` adds `EXTTRIG`).
    adc.cr2()
        .modify(|_, w| w.dma().set_bit().tsvrefe().set_bit().adon().set_bit());
}

/// `MX_ADC2_Init`: dual-mode slave ADC.
#[allow(unsafe_code)]
fn init_adc2(dp: &Peripherals) {
    dp.RCC.apb2enr().modify(|_, w| w.adc2en().set_bit());
    let adc = &dp.ADC2;

    // `HAL_ADC_Init`: scan mode, right alignment, software trigger selection,
    // no continuous conversion, five ranks.
    adc.cr1().modify(|_, w| w.scan().set_bit());
    adc.cr2()
        .modify(|_, w| w.align().right().extsel().swstart().cont().single());
    adc.sqr1().write(|w| unsafe { w.l().bits(SQR1_L as u8) });

    adc.sqr3()
        .write(|w| unsafe { w.bits(sqr3_value(&ADC2_SEQUENCE)) });
    adc.smpr1()
        .write(|w| unsafe { w.bits(smpr1_value(&ADC2_SEQUENCE)) });
    adc.smpr2()
        .write(|w| unsafe { w.bits(smpr2_value(&ADC2_SEQUENCE)) });

    // `hadc2.Instance->CR2 |= ADC_CR2_DMA;` then `__HAL_ADC_ENABLE`.
    adc.cr2().modify(|_, w| w.dma().set_bit().adon().set_bit());
}

/// `DMA1_Channel1` configuration from `MX_ADC1_Init`.
#[allow(unsafe_code)]
fn init_dma(dp: &Peripherals) {
    dp.RCC.ahbenr().modify(|_, w| w.dma1en().set_bit());

    let ch = dp.DMA1.ch1();
    // `DMA1_Channel1->CCR = 0;`
    ch.cr().write(|w| unsafe { w.bits(0) });
    ch.ndtr()
        .write(|w| unsafe { w.ndt().bits(DMA_WORDS as u16) });
    ch.par()
        .write(|w| unsafe { w.pa().bits(ADC1::PTR as u32 + ADC_DR_OFFSET) });
    ch.mar().write(|w| unsafe { w.ma().bits(buffer_address()) });

    // 32-bit peripheral and memory, memory increment, circular, transfer
    // complete interrupt.
    ch.cr().modify(|_, w| {
        w.msize()
            .bits32()
            .psize()
            .bits32()
            .minc()
            .enabled()
            .circ()
            .enabled()
            .tcie()
            .enabled()
    });
    ch.cr().modify(|_, w| w.en().enabled());
}

/// `HAL_ADC_Start(&hadc1); HAL_ADC_Start(&hadc2);` plus the NVIC enable from
/// `MX_ADC1_Init`.
///
/// Called by `main` after the controller and input layers are ready, which is
/// where `main.c` starts the ADCs.
#[allow(unsafe_code)]
pub fn start(dp: &Peripherals) {
    // `__HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_EOC)`: reading SR then DR clears the
    // end-of-conversion flag and the pending data.
    let _ = dp.ADC1.sr().read();
    let _ = dp.ADC1.dr().read();

    // External-trigger mode: `HAL_ADC_Start` sets only `EXTTRIG` for the
    // master (TIM8 TRGO) and for the dual-mode slave.
    dp.ADC1.cr2().modify(|_, w| w.exttrig().set_bit());
    dp.ADC2.cr2().modify(|_, w| w.exttrig().set_bit());

    // `HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0)` writes the reset
    // priority; only the enable remains.
    unsafe { NVIC::unmask(Interrupt::DMA1_CHANNEL1) };
}

/// Stable address of the DMA target.
fn buffer_address() -> u32 {
    free(|cs| ADC_BUFFER.borrow(cs).as_ptr() as u32)
}

/// Snapshot of the DMA buffer for the control loop.
pub fn snapshot() -> AdcBuffer {
    free(|cs| *ADC_BUFFER.borrow(cs).borrow())
}
