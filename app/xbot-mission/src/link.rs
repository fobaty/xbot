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
use xbot_core::error::CoreError;
use xbot_core::protocol::{decode_mission, TYPE_DETAIL, TYPE_TELEMETRY};

use crate::protocol::{decode_detail, decode_telemetry, encode_setpoint};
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
        Ok(decoded) if decoded.header.kind == TYPE_DETAIL => match decode_detail(decoded.payload) {
            Ok(detail) => {
                // DETAIL is produced by the same task as TELEMETRY but carries
                // the compass and mainboard detail; a bad one must not mark the
                // attitude stream stale.
                let now = Instant::now();
                state.frame_received(now).await;
                state.update_detail(now, detail).await;
            }
            Err(error) => {
                // A length mismatch here is the normal symptom of a host that
                // is newer than the Pico image, and it looks exactly like "the
                // compass is broken" in the page.
                if error == CoreError::InvalidLength {
                    state
                        .link_error(
                            Instant::now(),
                            "DETAIL frame rejected: reflash the Pico with this build".to_owned(),
                        )
                        .await;
                }
                state.crc_error().await;
            }
        },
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
        let (throttle, steer, arm, disarm) = state.next_frame(now).await;
        let timestamp_us = now.saturating_duration_since(started).as_micros() as u32;
        let mut encoded = [0u8; ENCODED_CAPACITY];
        let length = match encode_setpoint(
            sequence,
            timestamp_us,
            throttle,
            steer,
            arm,
            disarm,
            &mut encoded,
        ) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::LoggingConfig;
    use crate::protocol::{DETAIL_PAYLOAD_LEN, TELEMETRY_PAYLOAD_LEN};
    use xbot_core::protocol::{encode_mission, MissionHeader, MISSION_VERSION, TYPE_SETPOINT};

    fn detail_payload() -> [u8; DETAIL_PAYLOAD_LEN] {
        let mut payload = [0u8; DETAIL_PAYLOAD_LEN];
        payload[0..2].copy_from_slice(&12_345u16.to_le_bytes());
        payload[2..4].copy_from_slice(&1200i16.to_le_bytes());
        payload[8..10].copy_from_slice(&2450i16.to_le_bytes());
        payload[10..12].copy_from_slice(&18u16.to_le_bytes());
        payload[12..14].copy_from_slice(&u16::MAX.to_le_bytes());
        payload[14..18].copy_from_slice(&(-123_456i32).to_le_bytes());
        payload[18..22].copy_from_slice(&654_321i32.to_le_bytes());
        payload[22..24].copy_from_slice(&(-120i16).to_le_bytes());
        payload[24..26].copy_from_slice(&340i16.to_le_bytes());
        payload[26..28].copy_from_slice(&412i16.to_le_bytes());
        payload[28] = 3;
        payload[29] = 1;
        payload[30] = 2;
        payload
    }

    fn block(kind: u8, payload: &[u8]) -> Vec<u8> {
        let header = MissionHeader {
            version: MISSION_VERSION,
            kind,
            flags: 0,
            seq: 0,
            timestamp_us: 0,
        };
        let mut encoded = [0u8; 128];
        let length = encode_mission(&header, payload, &mut encoded).unwrap();
        // `process_frame` appends the COBS delimiter itself.
        encoded[..length - 1].to_vec()
    }

    fn state() -> Arc<MissionState> {
        let logging = LoggingConfig {
            enabled: false,
            ..Default::default()
        };
        MissionState::new(
            "test-password".to_owned(),
            "test".to_owned(),
            "/dev/null".to_owned(),
            &logging,
        )
    }

    fn telemetry_payload(state_tag: u8, authority: u8) -> [u8; TELEMETRY_PAYLOAD_LEN] {
        let mut payload = [0u8; TELEMETRY_PAYLOAD_LEN];
        payload[0] = state_tag;
        payload[9..11].copy_from_slice(&4200i16.to_le_bytes());
        payload[15] = authority;
        payload
    }

    async fn feed_telemetry(state: &Arc<MissionState>, state_tag: u8, authority: u8) {
        let payload = telemetry_payload(state_tag, authority);
        process_frame(&block(TYPE_TELEMETRY, &payload), state).await;
    }

    /// Reads whatever the writer produced for `millis` and returns the decoded
    /// `(kind, flags)` of every complete frame.
    async fn collect(reader: &mut tokio::io::DuplexStream, millis: u64) -> Vec<(u8, u8)> {
        let mut raw = Vec::new();
        let mut buffer = [0u8; 1024];
        let _ = tokio::time::timeout(Duration::from_millis(millis), async {
            loop {
                match reader.read(&mut buffer).await {
                    Ok(0) | Err(_) => break,
                    Ok(count) => raw.extend_from_slice(&buffer[..count]),
                }
            }
        })
        .await;
        let mut frames = Vec::new();
        for chunk in raw
            .split(|byte| *byte == 0)
            .filter(|chunk| !chunk.is_empty())
        {
            let mut encoded = chunk.to_vec();
            encoded.push(0);
            let mut scratch = [0u8; SCRATCH_CAPACITY];
            if let Ok(decoded) = decode_mission(&encoded, &mut scratch) {
                frames.push((decoded.header.kind, decoded.header.flags));
            }
        }
        frames
    }

    #[tokio::test]
    async fn disarm_travels_as_a_burst_and_stops_once_idle() {
        let state = state();
        state.link_opened(Instant::now()).await;
        feed_telemetry(&state, 2, 0).await;
        state.arm(Instant::now()).await.unwrap();
        feed_telemetry(&state, 3, 0x04).await;
        state.disarm(Instant::now()).await;

        let (mut reader, writer) = tokio::io::duplex(64 * 1024);
        let writer_state = state.clone();
        let handle = tokio::spawn(async move { write_loop(writer, writer_state).await });

        let burst = collect(&mut reader, 250).await;
        assert!(
            burst
                .iter()
                .any(|(kind, flags)| *kind == TYPE_SETPOINT && flags & 0x02 != 0),
            "the wire must carry MISSION_FLAG_DISARM: {burst:?}"
        );

        // The Pico confirms the stop; the flag must not stay asserted, because
        // it would cancel any console or radio authority on every frame.
        feed_telemetry(&state, 2, 0).await;
        let tail = collect(&mut reader, 250).await;
        let setpoints = tail
            .iter()
            .filter(|(kind, _)| *kind == TYPE_SETPOINT)
            .count();
        assert!(setpoints > 3, "no frames after the stop: {tail:?}");
        assert!(
            tail.iter()
                .all(|(kind, flags)| *kind != TYPE_SETPOINT || flags & 0x02 == 0),
            "DISARM stayed asserted after IDLE: {tail:?}"
        );
        handle.abort();
    }

    #[tokio::test]
    async fn a_detail_frame_reaches_the_snapshot() {
        let state = state();
        let now = Instant::now();
        assert_eq!(TYPE_DETAIL, 0x04);
        process_frame(&block(TYPE_DETAIL, &detail_payload()), &state).await;
        let snapshot = state.snapshot(now).await;
        let detail = snapshot.detail.expect("detail");
        assert_eq!(detail.heading_deg, 123.45);
        assert_eq!(detail.compass_point(), "SE");
        assert_eq!(detail.current_l_a, 3.4);
        assert_eq!(detail.mainboard_age_ms, None);
        assert_eq!(detail.last_fault, Some("tilt_cutoff"));
        assert_eq!(snapshot.detail_age_ms, 0);
        assert_eq!(snapshot.link.frames, 1);
        // DETAIL must not fake a TELEMETRY sample.
        assert!(snapshot.telemetry.is_none());
    }

    #[tokio::test]
    async fn a_corrupt_detail_counts_a_crc_error() {
        let state = state();
        process_frame(&block(TYPE_DETAIL, &[0u8; DETAIL_PAYLOAD_LEN - 1]), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.detail.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        // A stale Pico image must say so instead of looking like a dead compass.
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("reflash the Pico"), "{text}");
    }
}
