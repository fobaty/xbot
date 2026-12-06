//! Mission link to the Raspberry Pi on PIO0: GP7 RX / GP6 TX.
//!
//! Frames are COBS + CRC-16 from `docs/protocol.md`. Only SETPOINT frames may
//! change the setpoint; TELEMETRY is produced on a deferred timer.

use embassy_rp::peripherals::PIO0;
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartTx};
use embassy_time::{Duration, Instant, Timer};
use xbot_core::config::RobotConfig;
use xbot_core::protocol::{
    decode_mission_block, encode_mission, MissionHeader, MISSION_FLAG_ARM, TYPE_SETPOINT,
    TYPE_TELEMETRY,
};
use xbot_core::state::FaultCode;
use xbot_core::units::radians_to_degrees;
use xbot_fw_codec::mission::{
    decode_setpoint_payload, encode_telemetry_payload, TelemetrySnapshot, TELEMETRY_PAYLOAD_LEN,
};

use crate::shared::{RUNTIME, TELEMETRY_TX};

const ENCODED_CAPACITY: usize = 128;
const SCRATCH_CAPACITY: usize = 64;

/// Driven from `main` with `join3`: the PIO programs borrow `common` and are
/// therefore not `'static`, so these two futures cannot be spawned.
pub async fn mission_rx(
    mut rx: PioUartRx<'static, PIO0, 0>,
    config: RobotConfig,
    gains_present: bool,
) -> ! {
    let mut encoded = [0u8; ENCODED_CAPACITY];
    let mut scratch = [0u8; SCRATCH_CAPACITY];
    let mut filled = 0usize;
    loop {
        let byte = rx.read_u8().await;
        if byte == 0 {
            if filled > 0 {
                match decode_mission_block(&mut encoded, filled, &mut scratch) {
                    Ok(frame) if frame.header.kind == TYPE_SETPOINT => {
                        if frame.header.flags & !MISSION_FLAG_ARM != 0 {
                            RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                        } else {
                            match decode_setpoint_payload(frame.payload) {
                                Ok((throttle, steer)) => {
                                    let arm_request = frame.header.flags & MISSION_FLAG_ARM != 0;
                                    let mut runtime = RUNTIME.lock().await;
                                    if !runtime.note_mission(
                                        throttle,
                                        steer,
                                        frame.header.seq,
                                        arm_request,
                                        &config,
                                        gains_present,
                                    ) {
                                        runtime.record_counter(FaultCode::CrcFailure);
                                    }
                                }
                                Err(_) => {
                                    RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                                }
                            }
                        }
                    }
                    Ok(_) => {}
                    Err(_) => {
                        RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                    }
                }
            }
            filled = 0;
        } else if filled < encoded.len() {
            encoded[filled] = byte;
            filled += 1;
        } else {
            filled = 0;
        }
    }
}

pub async fn mission_tx(mut tx: PioUartTx<'static, PIO0, 1>) -> ! {
    loop {
        let (bytes, length) = TELEMETRY_TX.receive().await;
        for &byte in &bytes[..length] {
            tx.write_u8(byte).await;
        }
    }
}

/// Deferred telemetry producer: never runs in the balance task.
#[embassy_executor::task]
pub async fn telemetry_task(config: RobotConfig) -> ! {
    let period = Duration::from_millis(u64::from(config.timing.console_telemetry_period_ms as u32));
    let mut sequence = 0u16;
    loop {
        Timer::after(period).await;
        // Telemetry is independent of setpoint freshness: the web page must be
        // able to show state and arm rejection before it sends its first frame.
        let snapshot = {
            let runtime = RUNTIME.lock().await;
            let pitch = runtime
                .last_imu
                .and_then(|sample| radians_to_degrees(sample.pitch_rad).ok())
                .unwrap_or(0.0);
            let roll = runtime
                .last_imu
                .and_then(|sample| radians_to_degrees(sample.roll_rad).ok())
                .unwrap_or(0.0);
            let (speed_r, speed_l, voltage) = runtime.last_feedback.map_or((0, 0, 0), |frame| {
                (frame.speed_r_rpm, frame.speed_l_rpm, frame.battery_centi_v)
            });
            TelemetrySnapshot {
                state: runtime.state.tag(),
                pitch_deg: pitch,
                roll_deg: roll,
                speed_r_rpm: speed_r,
                speed_l_rpm: speed_l,
                battery_centi_v: voltage,
                faults: runtime.fault_count(),
                authority: runtime.authority_bits(),
                rejection: runtime
                    .mission_arm_rejection
                    .map_or(0, xbot_core::arm::ArmRejection::code),
            }
        };
        let mut payload = [0u8; TELEMETRY_PAYLOAD_LEN];
        if encode_telemetry_payload(&snapshot, &mut payload).is_err() {
            continue;
        }
        let header = MissionHeader {
            version: xbot_core::protocol::MISSION_VERSION,
            kind: TYPE_TELEMETRY,
            flags: 0,
            seq: sequence,
            timestamp_us: Instant::now().as_micros() as u32,
        };
        let mut encoded = [0u8; ENCODED_CAPACITY];
        if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
            let _ = TELEMETRY_TX.try_send((encoded, length));
            sequence = sequence.wrapping_add(1);
        }
    }
}
