//! STM32F103 flash backend for the EEPROM emulation.
//!
//! Source of truth: `HAL_FLASH_Unlock`, `HAL_FLASH_Lock`,
//! `HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, ...)` and
//! `HAL_FLASHEx_Erase` with `FLASH_TYPEERASE_PAGES` / `NbPages = 1`, all from
//! the pinned `STM32F1xx_HAL_Driver`. The EEPROM state machine in
//! `r_foc_core::eeprom` only sees the abstract [`Flash`] trait, so this module
//! has to reproduce the HAL register sequence and status codes exactly.
//!
//! The callers in `util.c` and `comms.c` bracket every access with
//! `HAL_FLASH_Unlock()` / `HAL_FLASH_Lock()`; [`unlock`] and [`lock`] keep that
//! contract. The HAL `pFlash.Lock` guard is not reproduced because the C code
//! never nests flash operations, and a nested call would block forever on the
//! cooperative HAL anyway.
#![allow(dead_code)]

use core::ptr::{read_volatile, write_volatile};

use r_foc_core::eeprom::{Flash, HAL_ERROR, HAL_OK, HAL_TIMEOUT};
use stm32f1::stm32f103::FLASH;

/// `FLASH_KEY1` / `FLASH_KEY2` programmed into `FLASH->KEYR` to unlock the
/// controller.
const FLASH_KEY1: u32 = 0x4567_0123;
const FLASH_KEY2: u32 = 0xCDEF_89AB;

/// `FLASH_TIMEOUT_VALUE` from `stm32f1xx_hal_flash.h`.
const FLASH_TIMEOUT_MS: u32 = 50_000;

/// `FLASH->SR` flag bits.
const SR_BSY: u32 = 1 << 0;
const SR_PGERR: u32 = 1 << 2;
const SR_WRPRTERR: u32 = 1 << 4;
const SR_EOP: u32 = 1 << 5;

/// `FLASH->OBR` option-byte error bit.
const OBR_OPTERR: u32 = 1 << 0;
/// `FLASH->OBR` offset in the register block.
const OBR_OFFSET: u32 = 0x1C;

#[allow(unsafe_code)]
fn flash() -> &'static stm32f1::stm32f103::flash::RegisterBlock {
    unsafe { &*FLASH::PTR }
}

/// `HAL_FLASH_Unlock`.
///
/// Returns `HAL_ERROR` when the controller is already unlocked, exactly as the
/// HAL does.
#[allow(unsafe_code)]
pub fn unlock() -> u16 {
    let flash = flash();
    if flash.cr().read().lock().bit_is_set() {
        flash.keyr().write(|w| unsafe { w.bits(FLASH_KEY1) });
        flash.keyr().write(|w| unsafe { w.bits(FLASH_KEY2) });
        HAL_OK
    } else {
        HAL_ERROR
    }
}

/// `HAL_FLASH_Lock`.
#[allow(unsafe_code)]
pub fn lock() -> u16 {
    flash().cr().modify(|_, w| w.lock().set_bit());
    HAL_OK
}

/// `FLASH_SetErrorCode` and `FLASH_WaitForLastOperation` combined.
#[allow(unsafe_code)]
fn wait_for_last_operation() -> u16 {
    let flash = flash();
    let start = crate::time::now_ms();
    while flash.sr().read().bits() & SR_BSY != 0 {
        if crate::time::now_ms().wrapping_sub(start) > FLASH_TIMEOUT_MS {
            return HAL_TIMEOUT;
        }
    }

    let status = flash.sr().read().bits();
    if status & SR_EOP != 0 {
        flash.sr().write(|w| unsafe { w.bits(SR_EOP) });
    }

    let option_error = flash.obr().read().bits() & OBR_OPTERR != 0;
    if status & (SR_WRPRTERR | SR_PGERR) != 0 || option_error {
        // `FLASH_SetErrorCode` clears the flags it consumed. The HAL clears
        // `WRPRTERR`/`PGERR` together with the error code and `OPTERR`
        // separately through the option-byte register.
        flash
            .sr()
            .write(|w| unsafe { w.bits(status & (SR_WRPRTERR | SR_PGERR)) });
        if option_error {
            // `CLEAR_BIT(FLASH->OBR, FLASH_OBR_OPTERR)`: OBR is read-only in
            // the PAC, so the HAL read-modify-write is done on the raw address.
            let obr = (FLASH::PTR as u32) + OBR_OFFSET;
            let value = unsafe { read_volatile(obr as *const u32) };
            unsafe { write_volatile(obr as *mut u32, value & !OBR_OPTERR) };
        }
        return HAL_ERROR;
    }

    HAL_OK
}

/// `FLASH_Program_HalfWord` followed by the wait in `HAL_FLASH_Program`.
#[allow(unsafe_code)]
fn program_halfword(address: u32, value: u16) -> u16 {
    let flash = flash();
    let mut status = wait_for_last_operation();
    if status == HAL_OK {
        flash.cr().modify(|_, w| w.pg().set_bit());
        unsafe { write_volatile(address as *mut u16, value) };
        status = wait_for_last_operation();
        flash.cr().modify(|_, w| w.pg().clear_bit());
    }
    status
}

/// One `HAL_FLASHEx_Erase` with `TypeErase = FLASH_TYPEERASE_PAGES` and
/// `NbPages = 1`.
#[allow(unsafe_code)]
fn erase_page(page_address: u32) -> u16 {
    let flash = flash();
    let mut status = HAL_ERROR;
    if wait_for_last_operation() == HAL_OK {
        flash.cr().modify(|_, w| w.per().set_bit());
        flash.ar().write(|w| unsafe { w.bits(page_address) });
        flash.cr().modify(|_, w| w.strt().set_bit());
        status = wait_for_last_operation();
        flash.cr().modify(|_, w| w.per().clear_bit());
    }
    status
}

/// Zero-sized handle bound to the memory-mapped controller.
#[derive(Debug, Clone, Copy, Default)]
pub struct FlashBackend;

impl FlashBackend {
    pub const fn new() -> Self {
        Self
    }
}

impl Flash for FlashBackend {
    fn read_u16(&self, address: u32) -> u16 {
        // Flash is memory mapped; the HAL reads it through a plain pointer too.
        #[allow(unsafe_code)]
        unsafe {
            read_volatile(address as *const u16)
        }
    }

    fn read_u32(&self, address: u32) -> u32 {
        #[allow(unsafe_code)]
        unsafe {
            read_volatile(address as *const u32)
        }
    }

    fn program_halfword(&mut self, address: u32, value: u16) -> u16 {
        program_halfword(address, value)
    }

    fn erase_page(&mut self, page_address: u32) -> u16 {
        erase_page(page_address)
    }
}
