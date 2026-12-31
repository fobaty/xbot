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
use xbot_core::protocol::{
    decode_mission, TYPE_DETAIL, TYPE_HOLD_STATUS, TYPE_HOME, TYPE_HOME_BASE, TYPE_IMU_CALIBRATION,
    TYPE_MOTION, TYPE_RADIO, TYPE_RADIO_CHANNELS, TYPE_SLEEP, TYPE_TELEMETRY, TYPE_TOF,
    TYPE_TOF_GRID,
};

use crate::protocol::{
    decode_detail, decode_hold_status, decode_home, decode_home_base, decode_imu_calibration,
    decode_motion, decode_radio, decode_radio_channels, decode_sleep, decode_telemetry, decode_tof,
    decode_tof_grid_chunk, encode_bench_motor_command, encode_bench_tune_command,
    encode_home_command, encode_setpoint, encode_sleep_command,
};
use crate::state::{MissionState, MISSION_BAUD, MISSION_CONTROL_PERIOD_MS};

const READ_BUFFER: usize = 256;
const FRAME_CAPACITY: usize = 128;
const SCRATCH_CAPACITY: usize = 64;
const ENCODED_CAPACITY: usize = 128;

pub async fn run(state: Arc<MissionState>, device: String, shutdown: Arc<tokio::sync::Notify>) {
    let mut reconnect_delay = Duration::from_millis(250);
    loop {
        match open(&device) {
            Ok(stream) => {
                let now = Instant::now();
                state.link_opened(now).await;
                reconnect_delay = Duration::from_millis(250);
                let (reader, writer) = tokio::io::split(stream);
                // Separate tasks let the 50 Hz writer keep its deadline while
                // the reader decodes a burst of telemetry frames.
                let mut read = tokio::spawn(read_loop(reader, state.clone()));
                let mut write = tokio::spawn(write_loop(writer, state.clone()));
                enum Ended {
                    Read(Result<io::Result<()>, tokio::task::JoinError>),
                    Write(Result<io::Result<()>, tokio::task::JoinError>),
                }
                let ended = tokio::select! {
                    _ = shutdown.notified() => {
                        read.abort();
                        write.abort();
                        let _ = read.await;
                        let _ = write.await;
                        return;
                    }
                    result = &mut read => Ended::Read(result),
                    result = &mut write => Ended::Write(result),
                };
                read.abort();
                write.abort();
                let _ = read.await;
                let _ = write.await;
                let reason = match ended {
                    Ended::Read(result) => match result {
                        Ok(Ok(())) => None,
                        Ok(Err(error)) => Some(format!("read: {error}")),
                        Err(error) if error.is_cancelled() => None,
                        Err(error) => Some(format!("read task: {error}")),
                    },
                    Ended::Write(result) => match result {
                        Ok(Ok(())) => None,
                        Ok(Err(error)) => Some(format!("write: {error}")),
                        Err(error) if error.is_cancelled() => None,
                        Err(error) => Some(format!("write task: {error}")),
                    },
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
        tokio::select! {
            _ = shutdown.notified() => return,
            _ = tokio::time::sleep(reconnect_delay) => {}
        }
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
        Ok(decoded) if decoded.header.kind == TYPE_RADIO => match decode_radio(decoded.payload) {
            Ok(radio) => {
                let now = Instant::now();
                state.frame_received(now).await;
                match radio {
                    Some(radio) => state.update_radio(now, radio).await,
                    None => state.clear_radio().await,
                }
            }
            Err(error) => {
                if error == CoreError::InvalidLength {
                    state
                        .link_error(
                            Instant::now(),
                            "RADIO frame rejected: reflash the Pico with this build".to_owned(),
                        )
                        .await;
                }
                state.crc_error().await;
            }
        },
        Ok(decoded) if decoded.header.kind == TYPE_RADIO_CHANNELS => {
            match decode_radio_channels(decoded.payload) {
                Ok(channels) => {
                    let now = Instant::now();
                    state.frame_received(now).await;
                    state.update_radio_channels(now, channels).await;
                }
                Err(error) => {
                    if error == CoreError::InvalidLength {
                        state
                            .link_error(
                                Instant::now(),
                                "RADIO_CHANNELS frame rejected: reflash the Pico with this build"
                                    .to_owned(),
                            )
                            .await;
                    }
                    state.crc_error().await;
                }
            }
        }
        Ok(decoded) if decoded.header.kind == TYPE_TOF_GRID => {
            match decode_tof_grid_chunk(decoded.payload) {
                Ok(chunk) => {
                    if let Some(tof) = state.push_tof_chunk(chunk).await {
                        let now = Instant::now();
                        state.frame_received(now).await;
                        state.update_tof(now, tof).await;
                    }
                }
                Err(error) => {
                    if error == CoreError::InvalidLength {
                        state
                            .link_error(
                                Instant::now(),
                                "TOF_GRID frame rejected: reflash the Pico with this build"
                                    .to_owned(),
                            )
                            .await;
                    }
                    state.crc_error().await;
                }
            }
        }
        Ok(decoded) if decoded.header.kind == TYPE_TOF => match decode_tof(decoded.payload) {
            Ok(tof) => {
                let now = Instant::now();
                state.frame_received(now).await;
                state.update_tof(now, tof).await;
            }
            Err(error) => {
                if error == CoreError::InvalidLength {
                    state
                        .link_error(
                            Instant::now(),
                            "TOF frame rejected: reflash the Pico with this build".to_owned(),
                        )
                        .await;
                }
                state.crc_error().await;
            }
        },
        Ok(decoded) if decoded.header.kind == TYPE_MOTION => match decode_motion(decoded.payload) {
            Ok(motion) => {
                let now = Instant::now();
                state.frame_received(now).await;
                state.update_motion(now, motion).await;
            }
            Err(error) => {
                if error == CoreError::InvalidLength {
                    state
                        .link_error(
                            Instant::now(),
                            "MOTION frame rejected: reflash the Pico with this build".to_owned(),
                        )
                        .await;
                }
                state.crc_error().await;
            }
        },
        Ok(decoded) if decoded.header.kind == TYPE_HOLD_STATUS => {
            match decode_hold_status(decoded.payload) {
                Ok(status) => {
                    let now = Instant::now();
                    state.frame_received(now).await;
                    state.update_hold_status(now, status).await;
                }
                Err(error) => {
                    if error == CoreError::InvalidLength {
                        state
                            .link_error(
                                Instant::now(),
                                "HOLD_STATUS frame rejected: reflash the Pico with this build"
                                    .to_owned(),
                            )
                            .await;
                    }
                    state.crc_error().await;
                }
            }
        }
        Ok(decoded) if decoded.header.kind == TYPE_SLEEP => match decode_sleep(decoded.payload) {
            Ok(sleeping) => {
                let now = Instant::now();
                state.update_sleep(now, sleeping).await;
            }
            Err(_) => state.crc_error().await,
        },
        Ok(decoded) if decoded.header.kind == TYPE_HOME => match decode_home(decoded.payload) {
            Ok(home) => {
                let now = Instant::now();
                state.frame_received(now).await;
                state.update_home(now, home).await;
            }
            Err(error) => {
                if error == CoreError::InvalidLength {
                    state
                        .link_error(
                            Instant::now(),
                            "HOME frame rejected: reflash the Pico with this build".to_owned(),
                        )
                        .await;
                }
                state.crc_error().await;
            }
        },
        Ok(decoded) if decoded.header.kind == TYPE_HOME_BASE => {
            match decode_home_base(decoded.payload) {
                Ok(base) => {
                    let now = Instant::now();
                    state.frame_received(now).await;
                    state.update_home_base(now, base).await;
                }
                Err(error) => {
                    if error == CoreError::InvalidLength {
                        state
                            .link_error(
                                Instant::now(),
                                "HOME_BASE frame rejected: reflash the Pico with this build"
                                    .to_owned(),
                            )
                            .await;
                    }
                    state.crc_error().await;
                }
            }
        }
        Ok(decoded) if decoded.header.kind == TYPE_IMU_CALIBRATION => {
            match decode_imu_calibration(decoded.payload) {
                Ok(calibration) => {
                    let now = Instant::now();
                    state.frame_received(now).await;
                    state.update_imu_calibration(now, calibration).await;
                }
                Err(error) => {
                    if error == CoreError::InvalidLength {
                        state
                            .link_error(
                                Instant::now(),
                                "IMU_CALIBRATION frame rejected: reflash the Pico with this build"
                                    .to_owned(),
                            )
                            .await;
                    }
                    state.crc_error().await;
                }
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
    let mut home_sequence = 0u16;
    let mut sleep_sequence = 0u16;
    let mut bench_motor_sequence = 0u16;
    let mut bench_tune_sequence = 0u16;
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
        sequence = sequence.wrapping_add(1);
        // A home request is not part of the heartbeat; send it beside the
        // setpoint for a few periods so one lost frame cannot swallow it.
        if let Some(mode) = state.take_home_command().await {
            match encode_home_command(home_sequence, timestamp_us, mode, &mut encoded) {
                Ok(length) => {
                    writer.write_all(&encoded[..length]).await?;
                    home_sequence = home_sequence.wrapping_add(1);
                }
                Err(error) => log::error!("cannot encode home command: {error}"),
            }
        }
        // Sleep is repeated for the same reason, and it travels after the
        // setpoint so the frame that releases authority is always sent first.
        if let Some(sleeping) = state.take_sleep_command().await {
            match encode_sleep_command(sleep_sequence, timestamp_us, sleeping, &mut encoded) {
                Ok(length) => {
                    writer.write_all(&encoded[..length]).await?;
                    sleep_sequence = sleep_sequence.wrapping_add(1);
                }
                Err(error) => log::error!("cannot encode sleep command: {error}"),
            }
        }
        // Bench commands follow the setpoint for the same reason: authority
        // release and stop always reach the wire before a bench request.
        if let Some(command) = state.take_bench_tune_command().await {
            match encode_bench_tune_command(
                bench_tune_sequence,
                timestamp_us,
                command,
                &mut encoded,
            ) {
                Ok(length) => {
                    writer.write_all(&encoded[..length]).await?;
                    bench_tune_sequence = bench_tune_sequence.wrapping_add(1);
                }
                Err(error) => log::error!("cannot encode bench tune command: {error}"),
            }
        }
        if let Some(command) = state.take_bench_motor_command(now).await {
            match encode_bench_motor_command(
                bench_motor_sequence,
                timestamp_us,
                command,
                &mut encoded,
            ) {
                Ok(length) => {
                    writer.write_all(&encoded[..length]).await?;
                    bench_motor_sequence = bench_motor_sequence.wrapping_add(1);
                }
                Err(error) => log::error!("cannot encode bench motor command: {error}"),
            }
        }
        writer.flush().await?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::LoggingConfig;
    use crate::protocol::{
        HomeMode, DETAIL_PAYLOAD_LEN, HOME_BASE_PAYLOAD_LEN, HOME_PAYLOAD_LEN,
        IMU_CALIBRATION_PAYLOAD_LEN, RADIO_CHANNELS_PAYLOAD_LEN, RADIO_PAYLOAD_LEN,
        TELEMETRY_PAYLOAD_LEN, TOF_GRID_CHUNKS, TOF_GRID_PAYLOAD_LEN, TOF_GRID_ZONES_PER_CHUNK,
        TOF_GRID_ZONE_LEN, TOF_GRID_ZONE_OFFSET, TOF_PAYLOAD_LEN,
    };
    use xbot_core::protocol::TYPE_HOME_CMD;
    use xbot_core::protocol::{
        encode_mission, MissionHeader, MISSION_VERSION, TYPE_HOLD_STATUS, TYPE_HOME_BASE,
        TYPE_IMU_CALIBRATION, TYPE_MOTION, TYPE_SETPOINT, TYPE_SLEEP, TYPE_SLEEP_CMD,
        TYPE_TOF_GRID,
    };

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
        MissionState::new(crate::state::ServiceOptions {
            logging: LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..crate::state::ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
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
    async fn sleep_is_confirmed_by_the_pico_and_refuses_arming() {
        let state = state();
        state.link_opened(Instant::now()).await;
        feed_telemetry(&state, 2, 0).await;
        state.request_sleep(Instant::now(), true).await.unwrap();

        let (mut reader, writer) = tokio::io::duplex(64 * 1024);
        let writer_state = state.clone();
        let handle = tokio::spawn(async move { write_loop(writer, writer_state).await });
        let frames = collect(&mut reader, 200).await;
        assert!(
            frames.iter().any(|(kind, _)| *kind == TYPE_SLEEP_CMD),
            "the request must reach the wire: {frames:?}"
        );

        // The request alone must not read as asleep: only the Pico confirms it.
        let pending = state.snapshot(Instant::now()).await;
        assert!(!pending.sleep.active);
        assert!(pending.sleep.requested);
        process_frame(&block(TYPE_SLEEP, &[1]), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.sleep.active);
        assert!(!snapshot.sleep.requested);
        assert!(!snapshot.control.arm_requested);
        assert!(state.arm(Instant::now()).await.is_err());

        process_frame(&block(TYPE_SLEEP, &[0]), &state).await;
        assert!(!state.snapshot(Instant::now()).await.sleep.active);
        state.arm(Instant::now()).await.unwrap();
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

    fn radio_payload(present: bool) -> [u8; RADIO_PAYLOAD_LEN] {
        let mut payload = [0u8; RADIO_PAYLOAD_LEN];
        payload[0..2].copy_from_slice(&(-72i16).to_le_bytes());
        payload[2] = 88;
        payload[3] = (-6i8) as u8;
        payload[4] = 1;
        payload[5] = 2;
        payload[6] = 3;
        payload[7..9].copy_from_slice(&250u16.to_le_bytes());
        payload[9] = u8::from(present);
        payload
    }

    #[tokio::test]
    async fn a_radio_frame_reaches_the_snapshot_and_absence_clears_it() {
        let state = state();
        process_frame(&block(TYPE_RADIO, &radio_payload(true)), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        let radio = snapshot.radio.expect("radio link");
        assert_eq!(radio.rssi_dbm, -72);
        assert_eq!(radio.lq, 88);
        assert_eq!(radio.snr_db, -6);
        assert_eq!(radio.age_ms, 250);

        process_frame(&block(TYPE_RADIO, &radio_payload(false)), &state).await;
        assert!(state.snapshot(Instant::now()).await.radio.is_none());
    }

    fn radio_channels_payload() -> [u8; RADIO_CHANNELS_PAYLOAD_LEN] {
        let mut payload = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
        payload[0] = 0x0F; // present | arm high | throttle low | steer centred
        payload[1..3].copy_from_slice(&42u16.to_le_bytes());
        payload[3..5].copy_from_slice(&250i16.to_le_bytes());
        payload[5..7].copy_from_slice(&500i16.to_le_bytes());
        payload[7] = 0;
        payload[8] = 1;
        payload[9] = 2;
        payload[10..12].copy_from_slice(&992u16.to_le_bytes());
        payload[12..14].copy_from_slice(&819u16.to_le_bytes());
        payload[14..16].copy_from_slice(&1500u16.to_le_bytes());
        for (index, value) in [1200u16, 1760, 1811].iter().enumerate() {
            let base = 16 + index * 2;
            payload[base..base + 2].copy_from_slice(&value.to_le_bytes());
        }
        payload[48..50].copy_from_slice(&1234u16.to_le_bytes());
        payload[50..52].copy_from_slice(&7u16.to_le_bytes());
        payload[52] = 2;
        payload
    }

    #[tokio::test]
    async fn a_radio_channel_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(
            &block(TYPE_RADIO_CHANNELS, &radio_channels_payload()),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        let channels = snapshot.radio_channels.expect("channel monitor");
        assert!(channels.present && channels.arm_high);
        assert!(channels.throttle_neutral && channels.steer_centered);
        assert_eq!(channels.steer, 0.25);
        assert_eq!(channels.throttle, 0.5);
        assert_eq!((channels.steer_channel, channels.throttle_channel), (0, 1));
        assert_eq!(channels.arm_channel, 2);
        assert_eq!(channels.center, 992);
        assert_eq!(channels.channels[0], 1200);
        assert_eq!(channels.last_rx_age_ms, Some(1234));
        assert_eq!(channels.crc_errors, 7);
        assert_eq!(channels.uart_errors, 2);
        // A channel sample must not be mistaken for link statistics.
        assert!(snapshot.radio.is_none());
        assert!(snapshot.telemetry.is_none());
    }

    #[tokio::test]
    async fn a_channel_frame_without_a_sample_keeps_the_map() {
        let state = state();
        let mut payload = radio_channels_payload();
        payload[0] = 0;
        payload[1..3].copy_from_slice(&u16::MAX.to_le_bytes());
        payload[3..7].fill(0);
        payload[16..48].fill(0);
        process_frame(&block(TYPE_RADIO_CHANNELS, &payload), &state).await;
        let channels = state
            .snapshot(Instant::now())
            .await
            .radio_channels
            .expect("channel monitor");
        assert!(!channels.present);
        assert_eq!(channels.half_span, 819);
        assert_eq!(channels.arm_threshold, 1500);
        assert_eq!(channels.last_rx_age_ms, Some(1234));
        assert_eq!(channels.crc_errors, 7);
        assert_eq!(channels.uart_errors, 2);
    }

    fn tof_payload() -> [u8; TOF_PAYLOAD_LEN] {
        let mut payload = [0u8; TOF_PAYLOAD_LEN];
        payload[0] = 0x07; // present | blocked | fresh
        payload[1..3].copy_from_slice(&321u16.to_le_bytes());
        payload[3..5].copy_from_slice(&67u16.to_le_bytes());
        for index in 0..xbot_core::tof::ZONES_4X4 {
            let offset = 5 + index * 3;
            payload[offset..offset + 2].copy_from_slice(&4000u16.to_le_bytes());
            payload[offset + 2] = 255;
        }
        payload[5..7].copy_from_slice(&321u16.to_le_bytes());
        payload[7] = 5;
        payload
    }

    #[tokio::test]
    async fn a_tof_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(&block(TYPE_TOF, &tof_payload()), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        let tof = snapshot.tof.expect("tof frame");
        assert!(tof.present && tof.fresh && tof.blocked);
        assert_eq!(tof.nearest_mm, Some(321));
        assert_eq!(tof.age_ms, 67);
        assert_eq!(tof.zones[0].status, 5);
        assert_eq!(snapshot.link.frames, 1);
        // TOF must not fake an attitude sample either.
        assert!(snapshot.telemetry.is_none());
    }

    #[tokio::test]
    async fn a_short_tof_frame_asks_for_a_reflash() {
        let state = state();
        process_frame(&block(TYPE_TOF, &[0u8; TOF_PAYLOAD_LEN - 1]), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.tof.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("reflash the Pico"), "{text}");
    }

    fn tof_grid_chunk_payload(frame_id: u8, chunk: u8) -> [u8; TOF_GRID_PAYLOAD_LEN] {
        let mut payload = [0u8; TOF_GRID_PAYLOAD_LEN];
        payload[0] = 0x07; // present | blocked | fresh
        payload[1..3].copy_from_slice(&321u16.to_le_bytes());
        payload[3..5].copy_from_slice(&67u16.to_le_bytes());
        payload[5] = frame_id;
        payload[6] = chunk;
        payload[7] = TOF_GRID_CHUNKS;
        for slot in 0..TOF_GRID_ZONES_PER_CHUNK {
            let index = usize::from(chunk) * TOF_GRID_ZONES_PER_CHUNK + slot;
            if index >= xbot_core::tof::ZONES_8X8 {
                break;
            }
            let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
            let (distance, status): (u16, u8) = match index {
                0 => (321, 5),
                63 => (1800, 9),
                _ => (4000, 255),
            };
            payload[offset..offset + 2].copy_from_slice(&distance.to_le_bytes());
            payload[offset + 2] = status;
        }
        payload
    }

    #[tokio::test]
    async fn a_chunked_tof_frame_reaches_the_snapshot_only_when_complete() {
        let state = state();
        for chunk in 0..TOF_GRID_CHUNKS - 1 {
            process_frame(
                &block(TYPE_TOF_GRID, &tof_grid_chunk_payload(9, chunk)),
                &state,
            )
            .await;
            assert!(state.snapshot(Instant::now()).await.tof.is_none());
        }
        process_frame(&block(TYPE_TOF_GRID, &tof_grid_chunk_payload(9, 4)), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        let tof = snapshot.tof.expect("reassembled tof frame");
        assert!(tof.present && tof.fresh && tof.blocked);
        assert_eq!(tof.nearest_mm, Some(321));
        assert_eq!(tof.age_ms, 67);
        assert_eq!(tof.zones[0].distance_mm, 321);
        assert_eq!(tof.zones[0].status, 5);
        assert_eq!(tof.zones[63].distance_mm, 1800);
        assert_eq!(tof.zones[63].status, 9);
        assert_eq!(snapshot.link.frames, 1);
        assert_eq!(snapshot.link.crc_errors, 0);
    }

    #[tokio::test]
    async fn a_short_tof_grid_chunk_asks_for_a_reflash() {
        let state = state();
        process_frame(
            &block(TYPE_TOF_GRID, &[0u8; TOF_GRID_PAYLOAD_LEN - 1]),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.tof.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("reflash the Pico"), "{text}");
    }

    fn motion_payload() -> [u8; crate::protocol::MOTION_PAYLOAD_LEN] {
        let mut payload = [0u8; crate::protocol::MOTION_PAYLOAD_LEN];
        payload[0] = crate::protocol::MOTION_IMU_PRESENT
            | crate::protocol::MOTION_FEEDBACK_PRESENT
            | crate::protocol::MOTION_IMU_FRESH
            | crate::protocol::MOTION_FEEDBACK_FRESH
            | crate::protocol::MOTION_HOLD_ACTIVE;
        payload[1] = xbot_core::state::State::Balance.tag();
        payload[2] = crate::protocol::AUTHORITY_MISSION;
        payload[3] = crate::protocol::PROFILE_SPEED_CASCADE;
        payload[4..6].copy_from_slice(&125i16.to_le_bytes());
        payload[14..16].copy_from_slice(&12i16.to_le_bytes());
        payload[24..26].copy_from_slice(&crate::protocol::MOTION_TOF_NONE.to_le_bytes());
        payload
    }

    #[tokio::test]
    async fn a_motion_frame_reaches_the_snapshot() {
        let state = state();
        let payload = motion_payload();
        process_frame(&block(TYPE_MOTION, &payload), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        let info = snapshot.motion.expect("motion frame");
        assert_eq!(info.motion.state_name(), "BALANCE");
        assert_eq!(info.motion.profile_name(), "speed_cascade");
        assert!(info.motion.imu_present && info.motion.imu_fresh);
        assert!(info.motion.hold_active);
        assert_eq!(info.motion.pitch_deg, 1.25);
        assert_eq!(info.motion.speed_r_rpm, 12);
        assert_eq!(info.motion.tof_distance_mm, None);
        assert!(!info.stale);
        assert_eq!(snapshot.link.frames, 1);
        assert!(snapshot.telemetry.is_none());
        assert!(snapshot.detail.is_none());

        let later = Instant::now() + std::time::Duration::from_secs(1);
        let stale = state.snapshot(later).await.motion.expect("motion frame");
        assert!(stale.stale);
    }

    #[tokio::test]
    async fn a_short_motion_frame_asks_for_a_reflash() {
        let state = state();
        let payload = motion_payload();
        process_frame(
            &block(
                TYPE_MOTION,
                &payload[..crate::protocol::MOTION_PAYLOAD_LEN - 1],
            ),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.motion.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("MOTION frame rejected"), "{text}");
        assert!(text.contains("reflash the Pico"), "{text}");
    }

    #[tokio::test]
    async fn a_malformed_motion_frame_is_rejected() {
        let state = state();
        let mut payload = motion_payload();
        payload[0] |= 0x80;
        process_frame(&block(TYPE_MOTION, &payload), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.motion.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        assert!(snapshot.link.last_error.is_none());
    }

    fn hold_status_payload() -> [u8; crate::protocol::HOLD_STATUS_PAYLOAD_LEN] {
        [0x07, 0x03, 0xD4, 0xFE, 0x2C, 0x01, 0x02, 0x00, 0x00, 0x00]
    }

    #[tokio::test]
    async fn a_hold_status_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(&block(TYPE_HOLD_STATUS, &hold_status_payload()), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        let hold = snapshot.hold_status.expect("hold status");
        assert!(hold.hold.active && hold.hold.frozen && hold.hold.at_bound);
        assert_eq!(hold.hold.offset_deg, -3.0);
        assert_eq!(hold.hold.limit_deg, 3.0);
        assert_eq!(hold.hold.rollback_count, 2);
        assert_eq!(hold.state_name, "BALANCE");
        assert!(!hold.stale);
        assert_eq!(snapshot.link.frames, 1);
        assert!(snapshot.motion.is_none());
        assert!(snapshot.telemetry.is_none());
    }

    #[tokio::test]
    async fn a_bad_hold_status_frame_is_rejected_strictly() {
        let state = state();
        let mut payload = hold_status_payload();
        payload[0] = crate::protocol::HOLD_STATUS_AT_BOUND;
        process_frame(&block(TYPE_HOLD_STATUS, &payload), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.hold_status.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);
        assert!(snapshot.link.last_error.is_none());

        process_frame(
            &block(
                TYPE_HOLD_STATUS,
                &payload[..crate::protocol::HOLD_STATUS_PAYLOAD_LEN - 1],
            ),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.link.crc_errors, 2);
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("HOLD_STATUS frame rejected"), "{text}");
        assert!(text.contains("reflash the Pico"), "{text}");
    }

    #[tokio::test]
    async fn an_imu_calibration_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(
            &block(TYPE_IMU_CALIBRATION, &[0x03, 0x7C, 0xFA, 0x00]),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        let calibration = snapshot.imu_calibration.expect("calibration status");
        assert_eq!(calibration.sys, 1);
        assert_eq!(calibration.gyro, 3);
        assert_eq!(calibration.accel, 3);
        assert_eq!(calibration.mag, 0);
        assert!(calibration.ready);
        assert!(calibration.profile_saved);
        assert!(calibration.age_ms >= 250);
        assert!(snapshot.imu_calibration_frame_age_ms.is_some());
        assert_eq!(snapshot.link.frames, 1);
        assert!(snapshot.telemetry.is_none());
    }

    #[tokio::test]
    async fn an_absent_calibration_read_is_distinct_from_level_zero() {
        let state = state();
        process_frame(&block(TYPE_IMU_CALIBRATION, &[0, 0, 0xFF, 0xFF]), &state).await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.imu_calibration.is_none());
        assert!(snapshot.imu_calibration_frame_age_ms.is_some());
        assert_eq!(snapshot.link.frames, 1);

        process_frame(
            &block(TYPE_IMU_CALIBRATION, &[0x01, 0x00, 0x00, 0x00]),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        let pending = snapshot.imu_calibration.expect("level zero read");
        assert!(!pending.ready);
        assert_eq!(
            (pending.sys, pending.gyro, pending.accel, pending.mag),
            (0, 0, 0, 0)
        );
    }

    #[tokio::test]
    async fn invalid_imu_calibration_frames_are_rejected() {
        let state = state();
        process_frame(
            &block(TYPE_IMU_CALIBRATION, &[0x80, 0x3C, 0x00, 0x00]),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.imu_calibration.is_none());
        assert_eq!(snapshot.link.crc_errors, 1);

        process_frame(
            &block(TYPE_IMU_CALIBRATION, &[0; IMU_CALIBRATION_PAYLOAD_LEN - 1]),
            &state,
        )
        .await;
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.link.crc_errors, 2);
        let text = snapshot.link.last_error.unwrap_or_default();
        assert!(text.contains("IMU_CALIBRATION frame rejected"), "{text}");
        assert!(text.contains("reflash the Pico"), "{text}");
    }

    fn home_payload() -> [u8; HOME_PAYLOAD_LEN] {
        let mut payload = [0u8; HOME_PAYLOAD_LEN];
        payload[0] = 0x01;
        payload[1] = 2;
        payload[3] = 100;
        payload[4] = 1;
        payload[5..7].copy_from_slice(&(-140i16).to_le_bytes());
        payload
    }

    #[tokio::test]
    async fn a_home_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(&block(TYPE_HOME, &home_payload()), &state).await;
        let home = state.snapshot(Instant::now()).await.home.expect("home");
        assert_eq!(home.phase_label, "applied");
        assert_eq!(home.reject_label, "none");
        assert_eq!(home.mode_label, "auto");
        assert_eq!(home.trim_deg, Some(-1.4));
    }

    #[tokio::test]
    async fn a_home_base_frame_reaches_the_snapshot() {
        let state = state();
        process_frame(&block(TYPE_HOME, &home_payload()), &state).await;
        let mut payload = [0u8; HOME_BASE_PAYLOAD_LEN];
        payload[0] = 0x01;
        payload[1..3].copy_from_slice(&(-140i16).to_le_bytes());
        process_frame(&block(TYPE_HOME_BASE, &payload), &state).await;
        let home = state.snapshot(Instant::now()).await.home.expect("home");
        assert!(home.baseline_known);
        assert_eq!(home.baseline_trim_deg, Some(-1.4));
    }

    #[tokio::test]
    async fn a_home_request_travels_as_a_bounded_burst() {
        let state = state();
        state.link_opened(Instant::now()).await;
        feed_telemetry(&state, 2, 0).await;
        state
            .request_home(Instant::now(), HomeMode::Manual)
            .await
            .unwrap();

        let (mut reader, writer) = tokio::io::duplex(64 * 1024);
        let writer_state = state.clone();
        let handle = tokio::spawn(async move { write_loop(writer, writer_state).await });

        let mut raw = Vec::new();
        let mut buffer = [0u8; 4096];
        let _ = tokio::time::timeout(Duration::from_millis(250), async {
            loop {
                match reader.read(&mut buffer).await {
                    Ok(0) | Err(_) => break,
                    Ok(count) => raw.extend_from_slice(&buffer[..count]),
                }
            }
        })
        .await;
        let mut commands = Vec::new();
        for chunk in raw
            .split(|byte| *byte == 0)
            .filter(|chunk| !chunk.is_empty())
        {
            let mut encoded = chunk.to_vec();
            encoded.push(0);
            let mut scratch = [0u8; SCRATCH_CAPACITY];
            if let Ok(decoded) = decode_mission(&encoded, &mut scratch) {
                if decoded.header.kind == TYPE_HOME_CMD {
                    commands.push(decoded.payload.to_vec());
                }
            }
        }
        assert_eq!(commands.len(), 3, "home command must repeat: {commands:?}");
        assert!(commands.iter().all(|payload| payload == &[0]));
        assert!(state.take_home_command().await.is_none());
        handle.abort();
    }

    #[tokio::test]
    async fn bench_motor_and_tune_commands_reach_the_wire() {
        let state = state();
        state.link_opened(Instant::now()).await;
        feed_telemetry(&state, 2, 0).await;
        let gains = crate::protocol::BenchGains {
            tilt_kp: 0.012,
            tilt_ki: 0.06,
            tilt_kd: 0.0005,
            speed_kp: 0.01,
            speed_ki: 0.0,
            speed_kd: 0.0,
        };
        state
            .request_bench_tune(Instant::now(), gains)
            .await
            .unwrap();
        state
            .request_bench_motor(Instant::now(), 0.25, 0.0)
            .await
            .unwrap();

        let (mut reader, writer) = tokio::io::duplex(64 * 1024);
        let writer_state = state.clone();
        let handle = tokio::spawn(async move { write_loop(writer, writer_state).await });
        let mut raw = Vec::new();
        let mut buffer = [0u8; 4096];
        let _ = tokio::time::timeout(Duration::from_millis(260), async {
            loop {
                match reader.read(&mut buffer).await {
                    Ok(0) | Err(_) => break,
                    Ok(count) => raw.extend_from_slice(&buffer[..count]),
                }
            }
        })
        .await;
        let mut kinds = Vec::new();
        let mut tune_apply = 0;
        let mut motor_apply = 0;
        for chunk in raw
            .split(|byte| *byte == 0)
            .filter(|chunk| !chunk.is_empty())
        {
            let mut encoded = chunk.to_vec();
            encoded.push(0);
            let mut scratch = [0u8; SCRATCH_CAPACITY];
            if let Ok(decoded) = decode_mission(&encoded, &mut scratch) {
                kinds.push(decoded.header.kind);
                if decoded.header.kind == xbot_core::protocol::TYPE_BENCH_TUNE_CMD
                    && decoded.payload.len() == 25
                    && decoded.payload[0] == 1
                {
                    tune_apply += 1;
                }
                if decoded.header.kind == xbot_core::protocol::TYPE_BENCH_MOTOR_CMD
                    && decoded.payload == [1, 250, 0, 0, 0]
                {
                    motor_apply += 1;
                }
            }
        }
        assert_eq!(tune_apply, 3, "tune must repeat three frames: {kinds:?}");
        assert!(motor_apply >= 2, "held demand must refresh: {kinds:?}");
        handle.abort();
    }
}
