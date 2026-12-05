//! COBS + CRC mission link over the Raspberry Pi UART.
//!
//! The writer emits a SETPOINT every control period even while disarmed, so
//! the Pico keeps producing telemetry. The reader accepts only validated
//! TELEMETRY frames; every other outcome is a counter, not a log flood.

use std::io;
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::time::MissedTickBehavior;
use tokio_serial::{DataBits, FlowControl, Parity, SerialPortBuilderExt, StopBits};
use xbot_core::protocol::{decode_mission, TYPE_TELEMETRY};

use crate::protocol::{decode_telemetry, encode_setpoint};
use crate::state::{MissionState, MISSION_BAUD, MISSION_CONTROL_PERIOD_MS};

const READ_BUFFER: usize = 256;
const FRAME_CAPACITY: usize = 128;
const SCRATCH_CAPACITY: usize = 64;
const ENCODED_CAPACITY: usize = 128;

pub async fn run(state: Arc<MissionState>, device: String) {
    let mut reconnect_delay = Duration::from_millis(250);
    loop {
        match open(&device) {
            Ok(stream) => {
                let now = Instant::now();
                state.link_opened(now).await;
                reconnect_delay = Duration::from_millis(250);
                let (reader, writer) = tokio::io::split(stream);
                let read = read_loop(reader, state.clone());
                let write = write_loop(writer, state.clone());
                tokio::pin!(read);
                tokio::pin!(write);
                let reason = tokio::select! {
                    result = &mut read => result.err().map(|error| format!("read: {error}")),
                    result = &mut write => result.err().map(|error| format!("write: {error}")),
                };
                state
                    .link_lost(
                        Instant::now(),
                        reason.as_deref().unwrap_or("serial stream closed"),
                    )
                    .await;
            }
            Err(error) => {
                state
                    .link_error(Instant::now(), format!("cannot open {device}: {error}"))
                    .await;
            }
        }
        tokio::time::sleep(reconnect_delay).await;
        reconnect_delay = (reconnect_delay * 2).min(Duration::from_secs(2));
    }
}

fn open(device: &str) -> tokio_serial::Result<tokio_serial::SerialStream> {
    tokio_serial::new(device, MISSION_BAUD)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None)
        .open_native_async()
}

async fn read_loop<R>(mut reader: R, state: Arc<MissionState>) -> io::Result<()>
where
    R: AsyncRead + Unpin,
{
    let mut buffer = [0u8; READ_BUFFER];
    let mut frame = Vec::with_capacity(FRAME_CAPACITY);
    loop {
        let count = reader.read(&mut buffer).await?;
        if count == 0 {
            return Ok(());
        }
        for &byte in &buffer[..count] {
            if byte == 0 {
                if !frame.is_empty() {
                    process_frame(&frame, &state).await;
                    frame.clear();
                }
            } else if frame.len() < FRAME_CAPACITY {
                frame.push(byte);
            } else {
                frame.clear();
                state.crc_error().await;
            }
        }
    }
}

async fn process_frame(frame: &[u8], state: &MissionState) {
    let mut encoded = Vec::with_capacity(frame.len() + 1);
    encoded.extend_from_slice(frame);
    encoded.push(0);
    let mut scratch = [0u8; SCRATCH_CAPACITY];
    match decode_mission(&encoded, &mut scratch) {
        Ok(decoded) if decoded.header.kind == TYPE_TELEMETRY => {
            match decode_telemetry(decoded.payload) {
                Ok(telemetry) => {
                    let now = Instant::now();
                    state.frame_received(now).await;
                    state.update_telemetry(now, telemetry).await;
                }
                Err(_) => state.crc_error().await,
            }
        }
        Ok(_) => {}
        Err(_) => state.crc_error().await,
    }
}

async fn write_loop<W>(mut writer: W, state: Arc<MissionState>) -> io::Result<()>
where
    W: AsyncWrite + Unpin,
{
    let mut ticker = tokio::time::interval(Duration::from_millis(MISSION_CONTROL_PERIOD_MS));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let started = Instant::now();
    let mut sequence = 0u16;
    loop {
        ticker.tick().await;
        let now = Instant::now();
        let (throttle, steer, arm) = state.next_frame(now).await;
        let timestamp_us = now.saturating_duration_since(started).as_micros() as u32;
        let mut encoded = [0u8; ENCODED_CAPACITY];
        let length =
            match encode_setpoint(sequence, timestamp_us, throttle, steer, arm, &mut encoded) {
                Ok(length) => length,
                Err(error) => {
                    log::error!("cannot encode mission frame: {error}");
                    continue;
                }
            };
        writer.write_all(&encoded[..length]).await?;
        writer.flush().await?;
        sequence = sequence.wrapping_add(1);
    }
}
