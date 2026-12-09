//! USART2 control/feedback link: DMA1 glue and the interrupt handlers.
//!
//! Source of truth: `UART2_Init` and the USART2 branch of `HAL_UART_MspInit`
//! (`setup.c`), `usart2_rx_check`, `usart2_rx_restart`, `UART_DisableRxErrors`
//! and `HAL_UART_ErrorCallback` (`util.c`), plus the user code in
//! `USART2_IRQHandler` (`stm32f1xx_it.c`).
//!
//! The HAL is not used, so every HAL call is replaced by the register sequence
//! it performs:
//!
//! | HAL call | Registers |
//! |---|---|
//! | `HAL_UART_Init` | `CR1` 8N1 + `TE`/`RE`, `CR2` 1 stop bit, `CR3` no flow control, `BRR` from `uart_brr` |
//! | `HAL_UART_Receive_DMA` | DMA1 ch6 circular byte mode, `DMAR` |
//! | `HAL_UART_Transmit_DMA` | DMA1 ch7 normal byte mode, `DMAT` |
//! | `HAL_UART_AbortTransmit` | stop ch7, clear `DMAT`/`TCIE` |
//! | `HAL_UART_IRQHandler` | error/TC branches below |
//! | `HAL_DMA_IRQHandler` | ch6/ch7 transfer-complete and error branches |
//!
//! The C build clears `PEIE` and `EIE` right after starting reception
//! (`UART_DisableRxErrors`), so the USART error path only becomes reachable
//! after `usart2_rx_restart` turns `EIE` back on. That asymmetry is reproduced
//! rather than smoothed over.
//!
//! The consumers of the received command (`readCommand`) and of [`send`] (the
//! feedback block in `main.c`) arrive with the main-loop port, so those
//! functions are kept complete but unused for now.
#![allow(dead_code)]

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::interrupt::{free, Mutex};
use cortex_m::peripheral::NVIC;
use r_foc_core::comms::{RxRing, SerialCommand};
use r_foc_core::config;
use stm32f1::stm32f103::usart1::RegisterBlock as Usart;
use stm32f1::stm32f103::{interrupt, Interrupt, Peripherals, DMA1, USART2};

/// `SERIAL_BUFFER_SIZE`, the circular DMA buffer length.
const RX_LEN: usize = config::SERIAL_BUFFER_SIZE;

/// `USART_SR_TC`, the only status bit `HAL_UART_Transmit_DMA` clears by hand.
const SR_TC: u16 = 1 << 6;

struct RxState {
    /// `rx_buffer_L`: the DMA target. Its address must stay stable.
    buffer: [u8; RX_LEN],
    ring: RxRing,
    /// `commandL`: the last accepted frame, zeroed like the C `static`.
    command: SerialCommand,
    /// Set by `usart_process_command`, consumed by the timeout logic.
    valid_frame: bool,
}

impl RxState {
    const fn new() -> Self {
        Self {
            buffer: [0; RX_LEN],
            ring: RxRing::new(),
            command: SerialCommand::ZERO,
            valid_frame: false,
        }
    }
}

static RX: Mutex<RefCell<RxState>> = Mutex::new(RefCell::new(RxState::new()));

/// `huart2.gState == HAL_UART_STATE_READY`: true when a new transmit may start.
static TX_READY: AtomicBool = AtomicBool::new(true);

/// `huart2.RxState == HAL_UART_STATE_BUSY_RX`: false after an aborted receive.
static RX_ARMED: AtomicBool = AtomicBool::new(true);

/// `UART2_Init` + the `HAL_UART_Receive_DMA`/`UART_DisableRxErrors` pair from
/// `Input_Init`.
///
/// The C code splits these between `setup.c` and `util.c`; the caller must
/// place the call where `Input_Init` runs, before the startup melody.
#[allow(unsafe_code)]
pub fn init(dp: &Peripherals) {
    let rcc = &dp.RCC;
    rcc.apb1enr().modify(|_, w| w.usart2en().set_bit());
    rcc.ahbenr().modify(|_, w| w.dma1en().set_bit());

    // `HAL_UART_MspInit`: PA2 alternate push-pull at 50 MHz, PA3 input with
    // pull-up. The PAC shares the CNF enum between input and output modes, so
    // `alt_push_pull` (CNF = 0b10) is the "input with pull-up/pull-down" value
    // in input mode; ODR = 1 selects the pull-up.
    dp.GPIOA
        .crl()
        .modify(|_, w| w.mode2().output50().cnf2().alt_push_pull());
    dp.GPIOA
        .crl()
        .modify(|_, w| w.mode3().input().cnf3().alt_push_pull());
    dp.GPIOA.bsrr().write(|w| w.bs3().set_bit());

    // `HAL_UART_Init` / `UART_SetConfig`: 8N1, no parity, no flow control,
    // oversampling by 16.
    let usart = &dp.USART2;
    usart.cr1().modify(|_, w| {
        w.m()
            .m8()
            .pce()
            .disabled()
            .ps()
            .even()
            .te()
            .set_bit()
            .re()
            .set_bit()
    });
    usart.cr2().modify(|_, w| w.stop().stop1());
    usart
        .cr3()
        .modify(|_, w| w.rtse().disabled().ctse().disabled());
    let brr = r_foc_core::comms::uart_brr(r_foc_core::clock::PCLK1_HZ, config::USART2_BAUD);
    usart.brr().write(|w| unsafe {
        w.div_mantissa()
            .bits(brr >> 4)
            .div_fraction()
            .bits((brr & 0x0F) as u8)
    });
    usart.cr1().modify(|_, w| w.ue().set_bit());
    // `HAL_UART_MspInit` enables IDLE line detection.
    usart.cr1().modify(|_, w| w.idleie().set_bit());

    // DMA1 channel 6: USART2 RX, circular, byte transfers, low priority.
    let dma = &dp.DMA1;
    dma.ch6().cr().modify(|_, w| {
        w.dir()
            .from_peripheral()
            .circ()
            .enabled()
            .pinc()
            .disabled()
            .minc()
            .enabled()
            .psize()
            .bits8()
            .msize()
            .bits8()
            .pl()
            .low()
    });
    // DMA1 channel 7: USART2 TX, normal mode, byte transfers, low priority.
    dma.ch7().cr().modify(|_, w| {
        w.dir()
            .from_memory()
            .circ()
            .disabled()
            .pinc()
            .disabled()
            .minc()
            .enabled()
            .psize()
            .bits8()
            .msize()
            .bits8()
            .pl()
            .low()
    });

    start_rx_dma();
    // `UART_DisableRxErrors`: the incorrect bytes are filtered by the start
    // word and checksum, and the HAL must not abort the DMA on noise.
    usart.cr1().modify(|_, w| w.peie().clear_bit());
    usart.cr3().modify(|_, w| w.eie().clear_bit());

    // `HAL_NVIC_SetPriority(..., 0, 0)` writes the reset value, so only the
    // enables are left to do.
    unsafe {
        NVIC::unmask(Interrupt::DMA1_CHANNEL6);
        NVIC::unmask(Interrupt::DMA1_CHANNEL7);
        NVIC::unmask(Interrupt::USART2);
    }
}

/// `USART_DR` is the second register of the block (`SR` sits at `+0x00`).
fn usart2_dr_address() -> u32 {
    USART2::PTR as u32 + 0x04
}

fn rx_buffer_address() -> u32 {
    free(|cs| RX.borrow(cs).borrow().buffer.as_ptr() as u32)
}

/// `HAL_DMA_Start_IT` + the tail of `HAL_UART_Receive_DMA`.
#[allow(unsafe_code)]
fn start_rx_dma() {
    let dma = unsafe { &*DMA1::PTR };
    let usart = unsafe { &*USART2::PTR };
    let ch = dma.ch6();

    ch.cr().modify(|_, w| w.en().clear_bit());
    dma.ifcr().write(|w| w.cgif6().set_bit());
    ch.ndtr().write(|w| unsafe { w.ndt().bits(RX_LEN as u16) });
    ch.par()
        .write(|w| unsafe { w.pa().bits(usart2_dr_address()) });
    ch.mar()
        .write(|w| unsafe { w.ma().bits(rx_buffer_address()) });
    ch.cr().modify(|_, w| {
        w.tcie()
            .set_bit()
            .htie()
            .set_bit()
            .teie()
            .set_bit()
            .en()
            .set_bit()
    });

    // `__HAL_UART_CLEAR_OREFLAG` just before the receive request.
    let _ = usart.sr().read();
    let _ = usart.dr().read();

    usart.cr1().modify(|_, w| w.peie().set_bit());
    usart.cr3().modify(|_, w| w.eie().set_bit());
    usart.cr3().modify(|_, w| w.dmar().set_bit());

    RX_ARMED.store(true, Ordering::Release);
}

/// `UART_EndRxTransfer`.
fn end_rx_transfer(usart: &Usart) {
    usart
        .cr1()
        .modify(|_, w| w.rxneie().clear_bit().peie().clear_bit());
    usart.cr3().modify(|_, w| w.eie().clear_bit());
    RX_ARMED.store(false, Ordering::Release);
}

/// `UART_EndTxTransfer`.
fn end_tx_transfer(usart: &Usart) {
    usart
        .cr1()
        .modify(|_, w| w.txeie().clear_bit().tcie().clear_bit());
    TX_READY.store(true, Ordering::Release);
}

/// `HAL_DMA_Abort` on the receive channel.
#[allow(unsafe_code)]
fn abort_rx_dma() {
    let dma = unsafe { &*DMA1::PTR };
    dma.ch6().cr().modify(|_, w| {
        w.tcie()
            .clear_bit()
            .htie()
            .clear_bit()
            .teie()
            .clear_bit()
            .en()
            .clear_bit()
    });
    dma.ifcr().write(|w| w.cgif6().set_bit());
}

/// `usart2_rx_check`: turn the DMA position into at most one frame.
#[allow(unsafe_code)]
fn rx_check() {
    let dma = unsafe { &*DMA1::PTR };
    let remaining = usize::from(dma.ch6().ndtr().read().ndt().bits());
    debug_assert!(remaining <= RX_LEN);
    let pos = RX_LEN - remaining;

    free(|cs| {
        let mut state = RX.borrow(cs).borrow_mut();
        let rx = &mut *state;
        if let Some(bytes) = rx.ring.frame(&rx.buffer, pos) {
            if let Some(command) = SerialCommand::decode(&bytes) {
                rx.command = command;
                rx.valid_frame = true;
            }
        }
    });
}

/// `usart2_rx_restart` / `HAL_UART_ErrorCallback`.
#[allow(unsafe_code)]
fn restart_rx() {
    free(|cs| RX.borrow(cs).borrow_mut().ring.request_restart());

    let usart = unsafe { &*USART2::PTR };
    // `__HAL_UART_CLEAR_OREFLAG`: read SR and then DR.
    let _ = usart.sr().read();
    let _ = usart.dr().read();

    start_rx_dma();
    // The C function re-enables the error interrupt, so the next line error
    // takes the abort path in the USART2 handler below.
    usart.cr3().modify(|_, w| w.eie().set_bit());
}

/// `UART_DMAError`, shared by both channels.
#[allow(unsafe_code)]
fn dma_error() {
    let usart = unsafe { &*USART2::PTR };
    let cr3 = usart.cr3().read();

    if cr3.dmat().bit_is_set() && !tx_ready() {
        end_tx_transfer(usart);
    }
    if cr3.dmar().bit_is_set() && RX_ARMED.load(Ordering::Acquire) {
        end_rx_transfer(usart);
    }

    // `HAL_UART_ErrorCallback` restarts USART2 for both directions.
    restart_rx();
}

/// `huart2.gState == HAL_UART_STATE_READY`.
pub fn tx_ready() -> bool {
    TX_READY.load(Ordering::Acquire)
}

/// `HAL_UART_Transmit_DMA`.
///
/// `bytes` must outlive the transfer, hence the `'static` bound: the C code
/// always transmits the file-scope `Feedback` record.
#[allow(unsafe_code)]
pub fn send(bytes: &'static [u8]) -> bool {
    if bytes.is_empty() || !tx_ready() {
        return false;
    }
    TX_READY.store(false, Ordering::Release);

    let usart = unsafe { &*USART2::PTR };
    let dma = unsafe { &*DMA1::PTR };
    let ch = dma.ch7();

    ch.cr().modify(|_, w| w.en().clear_bit());
    dma.ifcr().write(|w| w.cgif7().set_bit());
    ch.ndtr()
        .write(|w| unsafe { w.ndt().bits(bytes.len() as u16) });
    ch.par()
        .write(|w| unsafe { w.pa().bits(usart2_dr_address()) });
    ch.mar()
        .write(|w| unsafe { w.ma().bits(bytes.as_ptr() as u32) });
    ch.cr().modify(|_, w| {
        w.tcie()
            .set_bit()
            .htie()
            .set_bit()
            .teie()
            .set_bit()
            .en()
            .set_bit()
    });

    // `__HAL_UART_CLEAR_FLAG(huart, UART_FLAG_TC)` is `SR = ~TC`. Every other
    // status bit is rc_w0, so the 1s leave them unchanged while the 0 clears
    // TC for this transfer.
    usart.sr().write(|w| unsafe { w.bits(!SR_TC) });
    usart.cr3().modify(|_, w| w.dmat().set_bit());

    true
}

/// `HAL_UART_AbortTransmit`, used when a transmit stays busy for too long.
#[allow(unsafe_code)]
pub fn abort_tx() {
    let usart = unsafe { &*USART2::PTR };
    usart
        .cr1()
        .modify(|_, w| w.txeie().clear_bit().tcie().clear_bit());

    if usart.cr3().read().dmat().bit_is_set() {
        usart.cr3().modify(|_, w| w.dmat().clear_bit());

        let dma = unsafe { &*DMA1::PTR };
        dma.ch7().cr().modify(|_, w| {
            w.tcie()
                .clear_bit()
                .htie()
                .clear_bit()
                .teie()
                .clear_bit()
                .en()
                .clear_bit()
        });
        dma.ifcr().write(|w| w.cgif7().set_bit());
    }

    end_tx_transfer(usart);
}

/// `commandL`: the last frame accepted by `usart_process_command`.
pub fn command() -> SerialCommand {
    free(|cs| RX.borrow(cs).borrow().command)
}

/// Take the `timeoutFlgSerial_L`/`timeoutCntSerial_L` reset that
/// `usart_process_command` performs from the interrupt.
///
/// The main loop consumes it at the point where the C interrupt would have
/// reset the counter, i.e. before the next `handleTimeout`.
pub fn take_valid_frame() -> bool {
    free(|cs| {
        let mut state = RX.borrow(cs).borrow_mut();
        let seen = state.valid_frame;
        state.valid_frame = false;
        seen
    })
}

#[allow(unsafe_code)]
#[interrupt]
fn USART2() {
    let usart = unsafe { &*USART2::PTR };
    let sr = usart.sr().read();
    let cr1 = usart.cr1().read();
    let cr3 = usart.cr3().read();

    let error = sr.pe().bit_is_set()
        || sr.fe().bit_is_set()
        || sr.ore().bit_is_set()
        || sr.ne().bit_is_set();
    let error_irq = cr3.eie().bit_is_set() || cr1.rxneie().bit_is_set() || cr1.peie().bit_is_set();

    if error && error_irq {
        // `HAL_UART_IRQHandler`: only the errors whose interrupt is enabled
        // reach `ErrorCode`; with none of them enabled the handler returns
        // without aborting anything.
        let error_code = (sr.pe().bit_is_set() && cr1.peie().bit_is_set())
            || (sr.ne().bit_is_set() && cr3.eie().bit_is_set())
            || (sr.fe().bit_is_set() && cr3.eie().bit_is_set())
            || (sr.ore().bit_is_set() && cr3.eie().bit_is_set());

        if error_code {
            // A receive error in DMA mode is blocking: stop the transfer and
            // abort the channel, then let the error callback re-arm it. The C
            // clears DMAR before the abort and restarts in both branches.
            end_rx_transfer(usart);
            if usart.cr3().read().dmar().bit_is_set() {
                usart.cr3().modify(|_, w| w.dmar().clear_bit());
                abort_rx_dma();
            }
            restart_rx();
        }
    } else if sr.tc().bit_is_set() && cr1.tcie().bit_is_set() {
        // `UART_EndTransmit_IT`: the last stop bit has left the shift register.
        usart.cr1().modify(|_, w| w.tcie().clear_bit());
        TX_READY.store(true, Ordering::Release);
    }

    // User code after `HAL_UART_IRQHandler`. `__HAL_UART_GET_IT_SOURCE` only
    // tests the IDLEIE enable bit, so this runs on every USART2 interrupt once
    // the line is configured, including each transmit-complete interrupt.
    if usart.cr1().read().idleie().bit_is_set() {
        // `__HAL_UART_CLEAR_IDLEFLAG` reads SR and then DR.
        let _ = usart.sr().read();
        let _ = usart.dr().read();
        rx_check();
    }
}

#[allow(unsafe_code)]
#[interrupt]
fn DMA1_CHANNEL6() {
    let dma = unsafe { &*DMA1::PTR };
    let isr = dma.isr().read();
    let cr = dma.ch6().cr().read();

    if isr.htif6().bit_is_set() && cr.htie().bit_is_set() {
        // `HAL_DMA_IRQHandler` half-transfer path. Circular mode keeps HTIE;
        // `UART_DMARxHalfCplt` is empty.
        dma.ifcr().write(|w| w.chtif6().set_bit());
    } else if isr.tcif6().bit_is_set() && cr.tcie().bit_is_set() {
        // Circular mode keeps TCIE; `UART_DMAReceiveCplt` is empty.
        dma.ifcr().write(|w| w.ctcif6().set_bit());
    } else if isr.teif6().bit_is_set() && cr.teie().bit_is_set() {
        dma.ch6()
            .cr()
            .modify(|_, w| w.tcie().clear_bit().htie().clear_bit().teie().clear_bit());
        dma.ifcr().write(|w| w.cgif6().set_bit());
        dma_error();
    }
}

#[allow(unsafe_code)]
#[interrupt]
fn DMA1_CHANNEL7() {
    let dma = unsafe { &*DMA1::PTR };
    let isr = dma.isr().read();
    let cr = dma.ch7().cr().read();

    if isr.htif7().bit_is_set() && cr.htie().bit_is_set() {
        // Non-circular mode disables HTIE after the first half transfer;
        // `UART_DMATxHalfCplt` is empty.
        dma.ch7().cr().modify(|_, w| w.htie().clear_bit());
        dma.ifcr().write(|w| w.chtif7().set_bit());
    } else if isr.tcif7().bit_is_set() && cr.tcie().bit_is_set() {
        // Normal mode: disable TE|TC and mark the channel ready, then
        // `UART_DMATransmitCplt` waits for the USART TC flag.
        dma.ch7()
            .cr()
            .modify(|_, w| w.tcie().clear_bit().teie().clear_bit());
        dma.ifcr().write(|w| w.ctcif7().set_bit());

        let usart = unsafe { &*USART2::PTR };
        usart.cr3().modify(|_, w| w.dmat().clear_bit());
        usart.cr1().modify(|_, w| w.tcie().set_bit());
    } else if isr.teif7().bit_is_set() && cr.teie().bit_is_set() {
        dma.ch7()
            .cr()
            .modify(|_, w| w.tcie().clear_bit().htie().clear_bit().teie().clear_bit());
        dma.ifcr().write(|w| w.cgif7().set_bit());
        dma_error();
    }
}
