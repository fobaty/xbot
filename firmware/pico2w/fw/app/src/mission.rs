//! Mission link to the Raspberry Pi on PIO0: GP17 RX / GP16 TX.
//!
//! Frames are COBS + CRC-16 from `docs/protocol.md`. Only SETPOINT frames may
//! change the setpoint; TELEMETRY is produced on a deferred timer.

use embassy_rp::peripherals::PIO0;
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartTx};
use embassy_time::{Duration, Instant, Timer};
use xbot_core::config::RobotConfig;
use xbot_core::protocol::{
    decode_mission_block, encode_mission, MissionHeader, CRSF_CHANNEL_COUNT, MISSION_FLAG_ARM,
    MISSION_FLAG_DISARM, TYPE_BENCH_MOTOR_CMD, TYPE_BENCH_TUNE_CMD, TYPE_DETAIL, TYPE_HOLD_STATUS,
    TYPE_HOME, TYPE_HOME_BASE, TYPE_HOME_CMD, TYPE_IMU_CALIBRATION, TYPE_MOTION, TYPE_RADIO,
    TYPE_RADIO_CHANNELS, TYPE_SETPOINT, TYPE_SLEEP, TYPE_SLEEP_CMD, TYPE_TELEMETRY, TYPE_TOF_GRID,
};
use xbot_core::state::FaultCode;
use xbot_core::tof::{Zone, MAX_RANGE_MM, ZONES_8X8};
use xbot_core::units::radians_to_degrees;
use xbot_fw_codec::mission::{
    decode_bench_motor_command, decode_bench_tune_command, decode_home_command,
    decode_setpoint_payload, decode_sleep_command, encode_detail_payload,
    encode_hold_status_payload, encode_home_base_payload, encode_home_payload,
    encode_imu_calibration_payload, encode_motion_payload, encode_radio_channels_payload,
    encode_radio_payload, encode_sleep_payload, encode_telemetry_payload, encode_tof_grid_payload,
    BenchMotorCommand, BenchTuneCommand, DetailSnapshot, HoldStatusSnapshot, HomeBaseSnapshot,
    HomeCommand, HomeSnapshot, ImuCalibrationSnapshot, MotionSnapshot, RadioChannelsSnapshot,
    RadioSnapshot, TelemetrySnapshot, TofSnapshot, DETAIL_NO_FAULT, DETAIL_PAYLOAD_LEN,
    HOLD_STATUS_PAYLOAD_LEN, HOME_BASE_PAYLOAD_LEN, HOME_PAYLOAD_LEN, IMU_CALIBRATION_PAYLOAD_LEN,
    MOTION_PAYLOAD_LEN, RADIO_CHANNELS_PAYLOAD_LEN, RADIO_PAYLOAD_LEN, SLEEP_PAYLOAD_LEN,
    TELEMETRY_PAYLOAD_LEN, TOF_GRID_CHUNKS, TOF_GRID_PAYLOAD_LEN,
};

use crate::shared::{request_tof_standby, HomeRequest, MissionArm, RUNTIME, TELEMETRY_TX};
use crate::{xinfo, xwarn};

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
                        let flags = frame.header.flags;
                        let arm_request = flags & MISSION_FLAG_ARM != 0;
                        let disarm_request = flags & MISSION_FLAG_DISARM != 0;
                        // ARM and DISARM are contradictory in one frame; any
                        // other bit is reserved and must not be guessed.
                        if flags & !(MISSION_FLAG_ARM | MISSION_FLAG_DISARM) != 0
                            || (arm_request && disarm_request)
                        {
                            RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                        } else {
                            match decode_setpoint_payload(frame.payload) {
                                Ok((throttle, steer)) => {
                                    let arm = if arm_request {
                                        MissionArm::Arm
                                    } else if disarm_request {
                                        MissionArm::Stop
                                    } else {
                                        MissionArm::Release
                                    };
                                    let mut runtime = RUNTIME.lock().await;
                                    if !runtime.note_mission(
                                        throttle,
                                        steer,
                                        frame.header.seq,
                                        arm,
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
                    Ok(frame) if frame.header.kind == TYPE_HOME_CMD => {
                        match decode_home_command(frame.payload) {
                            Ok(HomeCommand::Capture(mode)) => {
                                RUNTIME
                                    .lock()
                                    .await
                                    .request_home(HomeRequest::Capture(mode));
                            }
                            Ok(HomeCommand::Restore) => {
                                RUNTIME.lock().await.request_home(HomeRequest::Restore);
                            }
                            Err(_) => {
                                RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                            }
                        }
                    }
                    Ok(frame) if frame.header.kind == TYPE_SLEEP_CMD => {
                        match decode_sleep_command(frame.payload) {
                            Ok(true) => {
                                let changed = {
                                    let mut runtime = RUNTIME.lock().await;
                                    let was_sleeping = runtime.sleeping;
                                    if runtime.enter_sleep() {
                                        !was_sleeping
                                    } else {
                                        runtime.record_counter(FaultCode::CrcFailure);
                                        false
                                    }
                                };
                                if changed {
                                    request_tof_standby(true);
                                }
                            }
                            Ok(false) => {
                                let changed = {
                                    let mut runtime = RUNTIME.lock().await;
                                    let was_sleeping = runtime.sleeping;
                                    runtime.exit_sleep();
                                    was_sleeping
                                };
                                if changed {
                                    request_tof_standby(false);
                                }
                            }
                            Err(_) => {
                                RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                            }
                        }
                    }
                    Ok(frame) if frame.header.kind == TYPE_BENCH_MOTOR_CMD => {
                        match decode_bench_motor_command(frame.payload) {
                            Ok(BenchMotorCommand::Apply { throttle, steer }) => {
                                let outcome = {
                                    let mut runtime = RUNTIME.lock().await;
                                    // The authenticated mission service is the
                                    // same trusted authority path as mission ARM;
                                    // the Pico still enforces IDLE, fresh sensors,
                                    // tilt limit and the hold timeout.
                                    runtime.accept_motor_test(throttle, steer, true, &config)
                                };
                                match outcome {
                                    Ok(()) => xinfo!("mission bench motor {} {}", throttle, steer),
                                    Err(rejection) => {
                                        xwarn!("mission bench motor rejected: {:?}", rejection);
                                    }
                                }
                            }
                            Ok(BenchMotorCommand::Off) => {
                                RUNTIME.lock().await.clear_motor_test();
                                xinfo!("mission bench motor stopped");
                            }
                            Err(_) => {
                                RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                            }
                        }
                    }
                    Ok(frame) if frame.header.kind == TYPE_BENCH_TUNE_CMD => {
                        match decode_bench_tune_command(frame.payload) {
                            Ok(BenchTuneCommand::Apply(gains)) => {
                                let outcome = {
                                    let mut runtime = RUNTIME.lock().await;
                                    runtime.accept_tune(
                                        gains.tilt_kp,
                                        gains.tilt_ki,
                                        gains.tilt_kd,
                                        gains.speed_kp,
                                        gains.speed_ki,
                                        gains.speed_kd,
                                        true,
                                    )
                                };
                                match outcome {
                                    Ok(()) => {
                                        xinfo!(
                                            "mission tune {} {} {} / {} {} {}",
                                            gains.tilt_kp,
                                            gains.tilt_ki,
                                            gains.tilt_kd,
                                            gains.speed_kp,
                                            gains.speed_ki,
                                            gains.speed_kd
                                        );
                                    }
                                    Err(rejection) => {
                                        xwarn!("mission tune rejected: {:?}", rejection);
                                    }
                                }
                            }
                            Ok(BenchTuneCommand::Off) => {
                                RUNTIME.lock().await.clear_tune();
                                xinfo!("mission tune cleared");
                            }
                            Err(_) => {
                                RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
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
    let map = crate::config::channel_map();
    let mut sequence = 0u16;
    let mut detail_sequence = 0u16;
    let mut motion_sequence = 0u16;
    let mut hold_status_sequence = 0u16;
    let mut radio_sequence = 0u16;
    let mut radio_channels_sequence = 0u16;
    let mut home_sequence = 0u16;
    let mut home_base_sequence = 0u16;
    let mut tof_sequence = 0u16;
    let mut tof_frame_id = 0u8;
    let mut tof_chunk = 0u8;
    let mut tof_latched: Option<TofSnapshot> = None;
    let mut sleep_sequence = 0u16;
    let mut imu_calibration_sequence = 0u16;
    let mut tick = 0u32;
    loop {
        Timer::after(period).await;
        // Telemetry is independent of setpoint freshness: the web page must be
        // able to show state and arm rejection before it sends its first frame.
        let command_timeout_ms = config.timing.command_timeout_ms as u32;
        let (
            snapshot,
            detail,
            motion,
            hold_status,
            radio,
            radio_channels,
            home,
            tof,
            sleeping,
            imu_calibration,
        ) = {
            let runtime = RUNTIME.lock().await;
            let imu = runtime.last_imu;
            let feedback = runtime.last_feedback;
            // A stale frame still supplies ages and diagnostic readings, but
            // its status byte must not keep reporting a fault after the STM32
            // has stopped talking.
            let feedback_fresh =
                feedback.is_some() && runtime.mainboard_age_ms() <= command_timeout_ms;
            let pitch = imu
                .and_then(|sample| radians_to_degrees(sample.pitch_rad).ok())
                .unwrap_or(0.0);
            let roll = imu
                .and_then(|sample| radians_to_degrees(sample.roll_rad).ok())
                .unwrap_or(0.0);
            let (speed_r, speed_l, voltage) = feedback.map_or((0, 0, 0), |frame| {
                (frame.speed_r_rpm, frame.speed_l_rpm, frame.battery_centi_v)
            });
            let snapshot = TelemetrySnapshot {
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
            };
            let detail = DetailSnapshot {
                heading_deg: imu
                    .and_then(|sample| radians_to_degrees(sample.heading_rad).ok())
                    .unwrap_or(0.0),
                gyro_x_mrad_s: imu.map_or(0.0, |sample| sample.gyro_x_rad_s * 1000.0),
                gyro_y_mrad_s: imu.map_or(0.0, |sample| sample.gyro_y_rad_s * 1000.0),
                gyro_z_mrad_s: imu.map_or(0.0, |sample| sample.gyro_z_rad_s * 1000.0),
                imu_temp_centi_c: imu.map_or(0.0, |sample| sample.temperature_c * 100.0),
                imu_age_ms: imu.map_or(u32::MAX, |_| runtime.imu_age_ms()),
                mainboard_age_ms: feedback.map_or(u32::MAX, |_| runtime.mainboard_age_ms()),
                pos_r: feedback.map_or(0, |frame| frame.pos_r),
                pos_l: feedback.map_or(0, |frame| frame.pos_l),
                current_r_centi_a: feedback.map_or(0, |frame| frame.current_r_centi_a),
                current_l_centi_a: feedback.map_or(0, |frame| frame.current_l_centi_a),
                board_temp_deci_c: feedback.map_or(0, |frame| frame.board_temp_deci_c),
                status_code: if feedback_fresh {
                    feedback.map_or(0, |frame| frame.status_code)
                } else {
                    0
                },
                charging: if feedback_fresh {
                    feedback.map_or(0, |frame| frame.charging)
                } else {
                    0
                },
                // The host needs the reason behind a `FAULT` state; the total
                // counter alone says something happened but not what.
                last_fault: runtime
                    .faults
                    .latest()
                    .map_or(DETAIL_NO_FAULT, |fault| fault.code.index()),
                // Counter-only faults never enter the fault log, so DETAIL is
                // the only place the host can tell which guard is firing.
                imu_timeout: runtime.faults.counters.imu_timeout,
                mainboard_link_lost: runtime.faults.counters.mainboard_link_lost,
                crc_failure: runtime.faults.counters.crc_failure,
                radio_failsafe: runtime.faults.counters.radio_failsafe,
            };
            let diagnostics = runtime.controller_diagnostics;
            let motion = MotionSnapshot {
                state: runtime.state.tag(),
                authority: runtime.authority_bits(),
                profile: runtime.controller_profile,
                imu_present: imu.is_some(),
                imu_fresh: imu.is_some() && runtime.imu_age_ms() <= command_timeout_ms,
                feedback_present: feedback.is_some(),
                feedback_fresh,
                tof_fresh: runtime.tof_fresh(config.tof.gate.stale_ms),
                tof_blocked: runtime.tof_blocked,
                hold_active: runtime.hold_active,
                pitch_deg: pitch,
                roll_deg: roll,
                pitch_rate_mrad_s: imu.map_or(0.0, |sample| sample.pitch_rate_rad_s() * 1000.0),
                roll_rate_mrad_s: imu.map_or(0.0, |sample| sample.gyro_y_rad_s * 1000.0),
                yaw_rate_mrad_s: imu.map_or(0.0, |sample| sample.gyro_z_rad_s * 1000.0),
                speed_r_rpm: speed_r,
                speed_l_rpm: speed_l,
                current_r_centi_a: feedback.map_or(0, |frame| frame.current_r_centi_a),
                current_l_centi_a: feedback.map_or(0, |frame| frame.current_l_centi_a),
                battery_centi_v: voltage,
                tof_distance_mm: runtime.tof_distance_mm,
                throttle: runtime.applied_throttle,
                steer: runtime.applied_steer,
                reference_tilt_deg: diagnostics.reference_tilt_deg,
                angle_integral: diagnostics.angle_integral,
                common: diagnostics.common,
                differential: diagnostics.differential,
                wheel_left: runtime.applied_left_command,
                wheel_right: runtime.applied_right_command,
                hold_offset_deg: runtime.hold_offset_deg,
                pos_r: feedback.map_or(0, |frame| frame.pos_r),
                pos_l: feedback.map_or(0, |frame| frame.pos_l),
                status_code: if feedback_fresh {
                    feedback.map_or(0, |frame| frame.status_code)
                } else {
                    0
                },
            };
            let hold_status = HoldStatusSnapshot {
                state: runtime.state.tag(),
                active: runtime.hold_active,
                frozen: runtime.hold_frozen,
                at_bound: runtime.hold_at_bound,
                offset_deg: runtime.hold_offset_deg,
                limit_deg: config.control.hold.limit_deg,
                rollback_count: runtime.hold_rollback_count,
            };
            let radio = RadioSnapshot {
                present: runtime.radio_link.is_some(),
                rssi_dbm: runtime.radio_link.map_or(0, |link| link.rssi_dbm),
                lq: runtime.radio_link.map_or(0, |link| link.lq),
                snr_db: runtime.radio_link.map_or(0, |link| link.snr_db),
                active_antenna: runtime.radio_link.map_or(0, |link| link.active_antenna),
                rf_mode: runtime.radio_link.map_or(0, |link| link.rf_mode),
                tx_power: runtime.radio_link.map_or(0, |link| link.tx_power),
                age_ms: if runtime.radio_link.is_some() {
                    runtime.radio_link_age_ms()
                } else {
                    u32::MAX
                },
            };
            // The channel monitor is display-only. The compiled map is repeated
            // so the settings page can show what the decoder is configured to
            // read even before the transmitter is bound.
            let radio_channels = RadioChannelsSnapshot {
                present: runtime.radio_input.is_some(),
                arm_high: runtime.radio_input.is_some_and(|input| input.arm_request),
                throttle_neutral: runtime
                    .radio_input
                    .is_some_and(|input| input.throttle_neutral),
                steer_centered: runtime
                    .radio_input
                    .is_some_and(|input| input.steer_centered),
                age_ms: runtime.radio_input_age_ms().unwrap_or(u32::MAX),
                steer: runtime.radio_input.map_or(0.0, |input| input.steer),
                throttle: runtime.radio_input.map_or(0.0, |input| input.throttle),
                steer_channel: map.steer_channel as u8,
                throttle_channel: map.throttle_channel as u8,
                arm_channel: map.arm_channel as u8,
                center: map.center,
                half_span: map.half_span,
                arm_threshold: map.arm_threshold,
                channels: runtime
                    .radio_input
                    .map_or([0u16; CRSF_CHANNEL_COUNT], |input| input.channels),
                last_rx_age_ms: runtime.radio_rx_age_ms(),
                crc_errors: runtime.radio_crc_errors,
                uart_errors: runtime.radio_uart_errors,
            };
            let home = HomeSnapshot {
                trim_deg: runtime.home_trim_deg,
                phase: runtime.home.phase(),
                reject: runtime.home.reject(),
                progress: runtime.home.progress(),
                mode: runtime.home.mode(),
            };
            let tof = TofSnapshot {
                present: runtime.tof_zones.is_some(),
                fresh: runtime.tof_fresh(config.tof.gate.stale_ms),
                blocked: runtime.tof_blocked,
                age_ms: runtime.tof_age_ms(),
                distance_mm: runtime.tof_distance_mm,
                zones: runtime.tof_zones.unwrap_or(
                    [Zone {
                        distance_mm: MAX_RANGE_MM,
                        status: 255,
                    }; ZONES_8X8],
                ),
            };
            let imu_calibration = match runtime.imu_calibration {
                Some(calibration) => {
                    let ready = runtime.imu_calibrated();
                    ImuCalibrationSnapshot {
                        calibration: Some(calibration),
                        profile_saved: ready && runtime.imu_profile_saved,
                        profile_restored: ready && runtime.imu_profile_restored_active(),
                        age_ms: Some(runtime.imu_calibration_age_ms()),
                    }
                }
                None => ImuCalibrationSnapshot {
                    calibration: None,
                    profile_saved: false,
                    profile_restored: false,
                    age_ms: None,
                },
            };
            (
                snapshot,
                detail,
                motion,
                hold_status,
                radio,
                radio_channels,
                home,
                tof,
                runtime.sleeping,
                imu_calibration,
            )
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

        // Sleep is a single bit but it changes the LED and the arm gate, so it
        // repeats at the telemetry rate. The page must show the confirmed Pico
        // state, never the last request it happened to send.
        let mut sleep_payload = [0u8; SLEEP_PAYLOAD_LEN];
        encode_sleep_payload(sleeping, &mut sleep_payload);
        let sleep_header = MissionHeader {
            version: xbot_core::protocol::MISSION_VERSION,
            kind: TYPE_SLEEP,
            flags: 0,
            seq: sleep_sequence,
            timestamp_us: Instant::now().as_micros() as u32,
        };
        let mut sleep_encoded = [0u8; ENCODED_CAPACITY];
        if let Ok(length) = encode_mission(&sleep_header, &sleep_payload, &mut sleep_encoded) {
            let _ = TELEMETRY_TX.try_send((sleep_encoded, length));
            sleep_sequence = sleep_sequence.wrapping_add(1);
        }

        // HOLD_STATUS shares the 50 Hz motion cadence so bounds, freezes and
        // rollbacks line up with the MOTION trace without changing its layout.
        let mut hold_status_payload = [0u8; HOLD_STATUS_PAYLOAD_LEN];
        if encode_hold_status_payload(&hold_status, &mut hold_status_payload).is_ok() {
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_HOLD_STATUS,
                flags: 0,
                seq: hold_status_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &hold_status_payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                hold_status_sequence = hold_status_sequence.wrapping_add(1);
            }
        }

        // Motion diagnostics repeat at the 50 Hz telemetry rate so the host can
        // record a time-aligned trace of the balance loop, held offset and
        // applied setpoint without changing control behavior.
        let mut motion_payload = [0u8; MOTION_PAYLOAD_LEN];
        if encode_motion_payload(&motion, &mut motion_payload).is_ok() {
            let motion_header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_MOTION,
                flags: 0,
                seq: motion_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut motion_encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&motion_header, &motion_payload, &mut motion_encoded)
            {
                let _ = TELEMETRY_TX.try_send((motion_encoded, length));
                motion_sequence = motion_sequence.wrapping_add(1);
            }
        }

        // The compass and the mainboard detail do not need the full 50 Hz of
        // the attitude stream; 10 Hz keeps the mission link light.
        tick = tick.wrapping_add(1);
        if tick.is_multiple_of(5) {
            let mut payload = [0u8; DETAIL_PAYLOAD_LEN];
            if encode_detail_payload(&detail, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_DETAIL,
                flags: 0,
                seq: detail_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                detail_sequence = detail_sequence.wrapping_add(1);
            }
        }

        // Home status changes only on a capture, but repeating it beside the
        // detail frame keeps a page that reloaded mid-capture in sync.
        if tick.is_multiple_of(5) {
            let mut payload = [0u8; HOME_PAYLOAD_LEN];
            if encode_home_payload(&home, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_HOME,
                flags: 0,
                seq: home_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                home_sequence = home_sequence.wrapping_add(1);
            }
        }

        // The compiled baseline is a constant for this boot, but sending it
        // beside HOME keeps the settings page self-contained after a reload.
        if tick.is_multiple_of(5) {
            let baseline = HomeBaseSnapshot {
                baseline_trim_deg: config.control.pitch_trim_deg,
            };
            let mut payload = [0u8; HOME_BASE_PAYLOAD_LEN];
            if encode_home_base_payload(&baseline, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_HOME_BASE,
                flags: 0,
                seq: home_base_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                home_base_sequence = home_base_sequence.wrapping_add(1);
            }
        }

        // Calibration status changes slowly, but the settings guide polls it
        // beside DETAIL so a ready profile confirmation appears promptly.
        if tick.is_multiple_of(5) {
            let mut payload = [0u8; IMU_CALIBRATION_PAYLOAD_LEN];
            if encode_imu_calibration_payload(&imu_calibration, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_IMU_CALIBRATION,
                flags: 0,
                seq: imu_calibration_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                imu_calibration_sequence = imu_calibration_sequence.wrapping_add(1);
            }
        }

        // One ToF chunk per 20 ms tick carries all five chunks of an 8x8
        // frame in 100 ms (10 Hz) without enlarging the 53-byte payload. The
        // 15 Hz sensor is free to run faster than the dashboard consumes it,
        // so latch one snapshot for all five chunks: every chunk of a frame id
        // must repeat the same header and zones.
        {
            if tof_chunk == 0 {
                tof_latched = Some(tof);
            }
            let tof_snapshot = tof_latched.unwrap_or(tof);
            let mut payload = [0u8; TOF_GRID_PAYLOAD_LEN];
            if encode_tof_grid_payload(&tof_snapshot, tof_frame_id, tof_chunk, &mut payload).is_ok()
            {
                let header = MissionHeader {
                    version: xbot_core::protocol::MISSION_VERSION,
                    kind: TYPE_TOF_GRID,
                    flags: 0,
                    seq: tof_sequence,
                    timestamp_us: Instant::now().as_micros() as u32,
                };
                let mut encoded = [0u8; ENCODED_CAPACITY];
                if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                    let _ = TELEMETRY_TX.try_send((encoded, length));
                    tof_sequence = tof_sequence.wrapping_add(1);
                }
            }
            if tof_chunk + 1 >= TOF_GRID_CHUNKS {
                tof_chunk = 0;
                tof_frame_id = tof_frame_id.wrapping_add(1);
            } else {
                tof_chunk += 1;
            }
        }

        // Link statistics arrive at about 1 Hz, so 5 Hz is enough to keep the
        // header chip live without crowding the detail cadence.
        if tick.is_multiple_of(10) {
            let mut payload = [0u8; RADIO_PAYLOAD_LEN];
            if encode_radio_payload(&radio, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_RADIO,
                flags: 0,
                seq: radio_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                radio_sequence = radio_sequence.wrapping_add(1);
            }
        }

        // The channel monitor shares the radio cadence. It is diagnostic only,
        // but the settings page needs a live sample to show what the sticks do.
        if tick.is_multiple_of(10) {
            let mut payload = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
            if encode_radio_channels_payload(&radio_channels, &mut payload).is_err() {
                continue;
            }
            let header = MissionHeader {
                version: xbot_core::protocol::MISSION_VERSION,
                kind: TYPE_RADIO_CHANNELS,
                flags: 0,
                seq: radio_channels_sequence,
                timestamp_us: Instant::now().as_micros() as u32,
            };
            let mut encoded = [0u8; ENCODED_CAPACITY];
            if let Ok(length) = encode_mission(&header, &payload, &mut encoded) {
                let _ = TELEMETRY_TX.try_send((encoded, length));
                radio_channels_sequence = radio_channels_sequence.wrapping_add(1);
            }
        }
    }
}
