//! UART0 link to the STM32F103 on GP16 TX / GP17 RX.
//!
//! TX and RX are independent tasks so command writes never wait on feedback
//! reads. Both use the latest-value command queue; feedback frames may drop.

use embassy_rp::uart::{self, Async, UartRx, UartTx};
use embassy_time::{with_timeout, Duration};
use xbot_core::state::FaultCode;
use xbot_fw_codec::mainboard::{FeedbackDecoder, COMMAND_LEN, FEEDBACK_LEN};

use crate::config::MAINBOARD_UART_BAUD;
use crate::shared::{COMMANDS, FEEDBACK_FRAMES, RUNTIME};

pub fn uart_config() -> uart::Config {
    let mut config = uart::Config::default();
    config.baudrate = MAINBOARD_UART_BAUD;
    config
}

#[embassy_executor::task]
pub async fn command_tx(mut tx: UartTx<'static, Async>) -> ! {
    let mut bytes = [0u8; COMMAND_LEN];
    loop {
        let command = COMMANDS.receive().await;
        command.encode(&mut bytes);
        if tx.write(&bytes).await.is_err() {
            RUNTIME
                .lock()
                .await
                .record_counter(FaultCode::MainboardLinkLost);
        }
    }
}

#[embassy_executor::task]
pub async fn feedback_rx(mut rx: UartRx<'static, Async>, timeout_ms: u32) -> ! {
    let mut decoder = FeedbackDecoder::new();
    let mut block = [0u8; FEEDBACK_LEN];
    loop {
        let received = with_timeout(
            Duration::from_millis(u64::from(timeout_ms)),
            rx.read(&mut block),
        )
        .await;
        match received {
            Ok(Ok(())) => {
                let before = decoder.crc_errors();
                for &byte in &block {
                    if let Some(frame) = decoder.feed(byte) {
                        let _ = FEEDBACK_FRAMES.try_send(frame);
                    }
                }
                let rejected = decoder.crc_errors().saturating_sub(before);
                if rejected > 0 {
                    RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                }
            }
            Ok(Err(_)) => {
                RUNTIME
                    .lock()
                    .await
                    .record_counter(FaultCode::MainboardLinkLost);
            }
            Err(_) => {}
        }
    }
}
