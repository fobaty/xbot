//! USB CDC-ACM debug console. Text commands are frozen in `docs/protocol.md`.
//!
//! The console is an additional arming authority: `ARM` requires measured
//! gains, `OPERATOR ON`, fresh sensors and a healthy tilt, and it must be
//! refreshed as a heartbeat. Losing it disarms. `SET` requires explicit
//! operator consent. Structured sections and the deferred log ring are emitted
//! only while their respective streams are enabled.

use core::fmt::Write as _;

use embassy_rp::peripherals::USB;
use embassy_rp::usb::Driver;
use embassy_time::{with_timeout, Duration};
use embassy_usb::class::cdc_acm::CdcAcmClass;
use embassy_usb::driver::EndpointError;
use heapless::{String, Vec as HeaplessVec};
use xbot_core::config::RobotConfig;
use xbot_core::control::{SpeedBalanceConfig, SpeedBalanceController};
use xbot_core::error::CoreError;
use xbot_core::state::State;
use xbot_fw_codec::console::{
    parse_console, ConsoleCommand, LedOverride, SECTION_CORE, SECTION_IMU, SECTION_MB,
};

use crate::config::{gains_present, BALANCE_CONFIG};
use crate::shared::{
    now_ms, with_logs, LogRing, MotorRejection, SetpointRejection, LOG_CAPACITY, RUNTIME,
};
use crate::{xdebug, xerror, xinfo, xwarn};
use xbot_core::arm::ArmRejection;

pub type UsbDriver = Driver<'static, USB>;
pub type UsbDevice = embassy_usb::UsbDevice<'static, UsbDriver>;

const LINE_CAPACITY: usize = 128;
const MAX_PACKET: usize = 64;
const MAX_EMIT_LINES: usize = 16;
type LineList = HeaplessVec<String<LINE_CAPACITY>, MAX_EMIT_LINES>;

pub struct Disconnected;

impl From<EndpointError> for Disconnected {
    fn from(error: EndpointError) -> Self {
        match error {
            // A buffer overflow is a host-contract violation, not a console
            // framing error; RTT and the deferred ring record it.
            EndpointError::BufferOverflow => {
                xerror!("usb console buffer overflow");
                Disconnected
            }
            EndpointError::Disabled => Disconnected,
        }
    }
}

#[embassy_executor::task]
pub async fn usb_task(mut device: UsbDevice) -> ! {
    device.run().await
}

/// Runs until the host disconnects. `class` stays outside the spawned USB
/// device task because CDC-ACM classes are not `Send`.
pub async fn console_loop(
    class: &mut CdcAcmClass<'static, UsbDriver>,
    telemetry_period_ms: f32,
    config: &RobotConfig,
) -> Result<(), Disconnected> {
    let mut packet = [0u8; MAX_PACKET];
    let mut line = String::<LINE_CAPACITY>::new();
    let mut last_line = String::<LINE_CAPACITY>::new();
    let mut section_cursor: u8 = 0;
    let mut last_log_seq: u32 = 0;
    let period_ms = (telemetry_period_ms as u32).max(1);
    let mut next_emit_ms = now_ms().wrapping_add(period_ms);
    loop {
        // Wake exactly at the telemetry deadline, not one full period after the
        // last packet: with a 10 Hz host stream the naive timeout halves the
        // cadence.
        let remaining = next_emit_ms.wrapping_sub(now_ms());
        let wait_ms = remaining.min(period_ms).max(1);
        let count = match with_timeout(
            Duration::from_millis(u64::from(wait_ms)),
            class.read_packet(&mut packet),
        )
        .await
        {
            Ok(Ok(count)) => count,
            Ok(Err(error)) => return Err(error.into()),
            Err(_) => 0,
        };
        for &byte in &packet[..count] {
            if byte == b'\n' || byte == b'\r' {
                if !line.is_empty() {
                    // Heartbeats repeat the same line every 100 ms; tracing only
                    // changes keeps the deferred log ring useful on the bench.
                    if line.as_str() != last_line.as_str() {
                        xdebug!("console command {}", line.as_str());
                        last_line.clear();
                        let _ = last_line.push_str(line.as_str());
                    }
                    handle_line(class, line.as_str(), config).await?;
                    line.clear();
                }
                continue;
            }
            let character = byte as char;
            if character.is_ascii_graphic() || character == ' ' {
                let _ = line.push(character);
            }
        }
        // The period is a schedule, not a read timeout: a host that streams
        // heartbeats and setpoints must not starve the telemetry it needs to
        // watch the run.
        if now_ms().wrapping_sub(next_emit_ms) < 0x8000_0000 {
            emit_periodic(class, &mut section_cursor, &mut last_log_seq).await?;
            next_emit_ms = now_ms().wrapping_add(period_ms);
        }
    }
}

async fn handle_line(
    class: &mut CdcAcmClass<'static, UsbDriver>,
    line: &str,
    config: &RobotConfig,
) -> Result<(), Disconnected> {
    let mut answer = String::<LINE_CAPACITY>::new();
    let mut dumped: Option<HeaplessVec<String<LINE_CAPACITY>, LOG_CAPACITY>> = None;
    match parse_console(line) {
        Ok(ConsoleCommand::Ping) => {
            let _ = answer.push_str("PONG");
        }
        Ok(ConsoleCommand::Status) => {
            let runtime = RUNTIME.lock().await;
            let _ = write!(
                answer,
                "STATE {} FAULTS {} IMU_MS {} LINK_MS {} BRIDGE_BYTES {} LINK_ERRS {} CRC_ERRS {} ARM {} CONSOLE_ARM {}",
                state_name(runtime.state),
                runtime.fault_count(),
                now_ms().wrapping_sub(runtime.last_imu_ms),
                now_ms().wrapping_sub(runtime.last_feedback_ms),
                runtime.bridge_bytes(),
                runtime.faults.counters.mainboard_link_lost,
                runtime.faults.counters.crc_failure,
                u8::from(runtime.armed()),
                u8::from(runtime.console_armed),
            );
        }
        Ok(ConsoleCommand::Rxb) => match crate::mainboard::last_block().await {
            None => {
                let _ = answer.push_str("RXB none");
            }
            Some(bytes) => {
                let _ = answer.push_str("RXB");
                for byte in bytes {
                    let _ = write!(answer, " {:02X}", byte);
                }
            }
        },
        Ok(ConsoleCommand::Telemetry(enabled)) => {
            let mut runtime = RUNTIME.lock().await;
            runtime.telemetry_enabled = enabled;
            // The compact line and the section mask are mutually exclusive, so
            // selecting either mode clears the other and OFF silences both.
            runtime.telemetry_sections = 0;
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::TelemetrySections(mask)) => {
            let mut runtime = RUNTIME.lock().await;
            runtime.telemetry_sections = mask;
            runtime.telemetry_enabled = false;
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::LogStream(enabled)) => {
            RUNTIME.lock().await.log_stream = enabled;
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::LogDump) => {
            let mut lines = HeaplessVec::new();
            with_logs(|ring| dump_logs(ring, &mut lines));
            dumped = Some(lines);
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::Operator(enabled)) => {
            let mut runtime = RUNTIME.lock().await;
            runtime.operator_enabled = enabled;
            if !enabled {
                runtime.debug_setpoint = None;
                runtime.clear_motor_test();
                runtime.console_disarm();
            }
            drop(runtime);
            xinfo!("console operator consent {}", enabled);
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::Set { throttle, steer }) => {
            let outcome = RUNTIME.lock().await.accept_debug_setpoint(throttle, steer);
            match outcome {
                Ok(()) => {
                    xinfo!("console setpoint applied {} {}", throttle, steer);
                    let _ = answer.push_str("OK");
                }
                Err(SetpointRejection::NoConsent) => {
                    xwarn!("console setpoint rejected: no operator consent");
                    let _ = answer.push_str("REJECTED: operator consent required");
                }
                Err(SetpointRejection::OutOfRange) => {
                    xwarn!("console setpoint rejected: outside -1..=1");
                    let _ = answer.push_str("REJECTED: setpoint must be within -1..=1");
                }
            }
        }
        Ok(ConsoleCommand::Arm) => {
            let was_armed = RUNTIME.lock().await.console_armed;
            let outcome = RUNTIME.lock().await.console_arm(config, gains_present());
            match outcome {
                Ok(()) => {
                    let mut runtime = RUNTIME.lock().await;
                    runtime.last_arm_rejection = None;
                    drop(runtime);
                    // The heartbeat repeats every 100 ms; log the edge only.
                    if !was_armed {
                        xinfo!("console arm accepted");
                    }
                    let _ = answer.push_str("OK");
                }
                Err(rejection) => {
                    let text = arm_rejection(rejection);
                    let mut runtime = RUNTIME.lock().await;
                    runtime.console_arm_attempts = runtime.console_arm_attempts.saturating_add(1);
                    // The heartbeat repeats every 100 ms, so log a reason only
                    // when it changes; otherwise the ring holds nothing else.
                    let repeated = runtime.last_arm_rejection == Some(text);
                    runtime.last_arm_rejection = Some(text);
                    drop(runtime);
                    if !repeated {
                        xwarn!("console arm rejected: {}", text);
                    }
                    let _ = answer.push_str("REJECTED: ");
                    let _ = answer.push_str(text);
                }
            }
        }
        Ok(ConsoleCommand::Disarm) => {
            let mut runtime = RUNTIME.lock().await;
            runtime.console_disarm();
            runtime.last_arm_rejection = None;
            drop(runtime);
            xinfo!("console disarm");
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::Clear) => {
            let mut runtime = RUNTIME.lock().await;
            if runtime.state == State::Fault {
                runtime.apply(xbot_core::state::Event::FaultCleared);
                xinfo!("latched fault cleared");
                let _ = answer.push_str("OK");
            } else {
                let _ = answer.push_str("REJECTED: no fault latched");
            }
        }
        Ok(ConsoleCommand::Faults) => {
            let runtime = RUNTIME.lock().await;
            let counters = runtime.faults.counters;
            let _ = write!(
                answer,
                "FAULTS IMU {} LINK {} TILT {} WDOG {} BATT {} RADIO {} CHG {} CRC {}",
                counters.imu_timeout,
                counters.mainboard_link_lost,
                counters.tilt_cutoff,
                counters.watchdog_bite,
                counters.battery_critical,
                counters.radio_failsafe,
                counters.charger_interlock,
                counters.crc_failure,
            );
        }
        Ok(ConsoleCommand::Radio) => {
            let runtime = RUNTIME.lock().await;
            match runtime.radio_input {
                None => {
                    let _ = answer.push_str("RADIO NONE");
                }
                Some(input) => {
                    // The first eight channels are the transmitter's full
                    // assignment; the decoded axes and the arm gate sit beside
                    // them so `[radio]` can be checked against one sample.
                    let _ = answer.push_str("RADIO CH");
                    for channel in &input.channels[..8] {
                        let _ = write!(answer, " {}", channel);
                    }
                    let _ = write!(
                        answer,
                        " ARM {} THR_C {} STEER_C {} STEER {:.2} THROTTLE {:.2} AGE {}",
                        u8::from(input.arm_request),
                        u8::from(input.throttle_neutral),
                        u8::from(input.steer_centered),
                        input.steer,
                        input.throttle,
                        runtime.radio_input_age_ms().unwrap_or(0),
                    );
                }
            }
        }
        Ok(ConsoleCommand::RadioLink) => {
            let runtime = RUNTIME.lock().await;
            match runtime.radio_link {
                None => {
                    let _ = answer.push_str("RADIO_LINK NONE");
                }
                Some(link) => {
                    let _ = write!(
                        answer,
                        "RADIO_LINK RSSI {} LQ {} SNR {} ANT {} MODE {} PWR {} AGE {}",
                        link.rssi_dbm,
                        link.lq,
                        link.snr_db,
                        link.active_antenna,
                        link.rf_mode,
                        link.tx_power,
                        runtime.radio_link_age_ms(),
                    );
                }
            }
        }
        Ok(ConsoleCommand::Led(override_colour)) => {
            RUNTIME.lock().await.led_override = override_colour;
            // The reply carries the accepted mode so a bare terminal shows
            // which colour the bench is holding.
            let _ = answer.push_str("OK ");
            let _ = answer.push_str(led_override_label(override_colour));
        }
        Ok(ConsoleCommand::Motor { throttle, steer }) => {
            let outcome = RUNTIME
                .lock()
                .await
                .accept_motor_test(throttle, steer, config);
            match outcome {
                Ok(()) => {
                    xinfo!("bench motor demand {} {}", throttle, steer);
                    let _ = answer.push_str("OK");
                }
                Err(rejection) => {
                    xwarn!(
                        "bench motor demand rejected: {}",
                        motor_rejection(rejection)
                    );
                    let _ = answer.push_str("REJECTED: ");
                    let _ = answer.push_str(motor_rejection(rejection));
                }
            }
        }
        Ok(ConsoleCommand::MotorOff) => {
            RUNTIME.lock().await.clear_motor_test();
            xinfo!("bench motor test stopped");
            let _ = answer.push_str("OK");
        }
        Ok(ConsoleCommand::Tune {
            tilt_kp,
            tilt_ki,
            tilt_kd,
            speed_kp,
            speed_ki,
            speed_kd,
        }) => {
            let mut runtime = RUNTIME.lock().await;
            if !runtime.operator_enabled {
                drop(runtime);
                xwarn!("console tune rejected: no operator consent");
                let _ = answer.push_str("REJECTED: operator consent required");
            } else if let Some(base) = runtime.tune.or(BALANCE_CONFIG) {
                let gains = SpeedBalanceConfig {
                    tilt_kp,
                    tilt_ki,
                    tilt_kd,
                    speed_kp,
                    speed_ki,
                    speed_kd,
                    ..base
                };
                match SpeedBalanceController::new(gains) {
                    Ok(_) => {
                        runtime.set_tune(gains);
                        drop(runtime);
                        xinfo!(
                            "console tune {} {} {} / {} {} {}",
                            tilt_kp,
                            tilt_ki,
                            tilt_kd,
                            speed_kp,
                            speed_ki,
                            speed_kd
                        );
                        let _ = answer.push_str("OK");
                    }
                    Err(_) => {
                        drop(runtime);
                        xwarn!("console tune rejected: invalid gains");
                        let _ = answer.push_str("REJECTED: invalid gains");
                    }
                }
            } else {
                drop(runtime);
                let _ = answer.push_str("REJECTED: no compiled gains");
            }
        }
        Ok(ConsoleCommand::TuneOff) => {
            RUNTIME.lock().await.clear_tune();
            xinfo!("console tune cleared");
            let _ = answer.push_str("OK");
        }
        Err(CoreError::OutOfRange) => {
            let _ = answer.push_str("REJECTED");
        }
        Err(_) => {
            // Name the offending line: a truncated or interleaved command is a
            // bench wiring symptom, not something the operator can guess.
            xwarn!("console parse error: {}", line);
            let _ = answer.push_str("ERR");
        }
    }
    let _ = answer.push('\n');
    write_packet(class, answer.as_bytes()).await?;
    if let Some(lines) = dumped {
        for line in lines.iter() {
            let mut packet = String::<LINE_CAPACITY>::new();
            let _ = packet.push_str(line);
            let _ = packet.push('\n');
            write_packet(class, packet.as_bytes()).await?;
        }
    }
    Ok(())
}

/// Deferred telemetry and logs: never runs in the balance task or an ISR.
async fn emit_periodic(
    class: &mut CdcAcmClass<'static, UsbDriver>,
    section_cursor: &mut u8,
    last_log_seq: &mut u32,
) -> Result<(), Disconnected> {
    let mut lines = LineList::new();
    {
        let runtime = RUNTIME.lock().await;
        if runtime.telemetry_enabled {
            let mut line = String::<LINE_CAPACITY>::new();
            let roll = runtime.last_imu.map_or(0.0, |sample| sample.roll_rad);
            let pitch = runtime.last_imu.map_or(0.0, |sample| sample.pitch_rad);
            let (speed, voltage) = runtime.last_feedback.map_or((0.0, 0.0), |frame| {
                let speed = f32::from(frame.speed_r_rpm) + f32::from(frame.speed_l_rpm);
                (speed * 0.5, f32::from(frame.battery_centi_v) / 100.0)
            });
            let _ = write!(
                line,
                "TELEM {} {} {} {} {} {} {}",
                now_ms(),
                runtime.state.tag(),
                roll,
                pitch,
                speed,
                voltage,
                runtime.fault_count(),
            );
            let _ = lines.push(line);
        }

        if runtime.telemetry_sections != 0 {
            for _ in 0..3 {
                let index = (*section_cursor % 3) as usize;
                *section_cursor = (*section_cursor + 1) % 3;
                let bit = [SECTION_CORE, SECTION_IMU, SECTION_MB][index];
                if runtime.telemetry_sections & bit == 0 {
                    continue;
                }
                let mut line = String::<LINE_CAPACITY>::new();
                match bit {
                    SECTION_CORE => {
                        let (throttle, steer) = runtime.debug_setpoint.unwrap_or((0.0, 0.0));
                        let _ = write!(
                            line,
                            "TELEM CORE {} {} {} {} {} {} {} {} {} {} {}",
                            runtime.state.tag(),
                            runtime.fault_count(),
                            now_ms().wrapping_sub(runtime.last_imu_ms),
                            now_ms().wrapping_sub(runtime.last_feedback_ms),
                            runtime.bridge_bytes(),
                            runtime.console_arm_attempts,
                            u8::from(runtime.operator_enabled),
                            u8::from(runtime.debug_setpoint.is_some()),
                            throttle,
                            steer,
                            now_ms().wrapping_sub(runtime.last_setpoint_ms),
                        );
                        let _ = lines.push(line);
                        break;
                    }
                    SECTION_IMU => {
                        if let Some(imu) = runtime.last_imu {
                            let _ = write!(
                                line,
                                "TELEM IMU {} {} {} {} {} {} {}",
                                imu.roll_rad,
                                imu.pitch_rad,
                                imu.heading_rad,
                                imu.gyro_x_rad_s,
                                imu.gyro_y_rad_s,
                                imu.gyro_z_rad_s,
                                imu.temperature_c,
                            );
                            let _ = lines.push(line);
                            break;
                        }
                    }
                    SECTION_MB => {
                        if let Some(frame) = runtime.last_feedback {
                            let _ = write!(
                                line,
                                "TELEM MB {} {} {} {} {} {} {} {} {} {} {} {}",
                                frame.cmd1,
                                frame.cmd2,
                                frame.speed_r_rpm,
                                frame.speed_l_rpm,
                                frame.pos_r,
                                frame.pos_l,
                                frame.current_r_centi_a,
                                frame.current_l_centi_a,
                                f32::from(frame.battery_centi_v) / 100.0,
                                frame.board_temp_deci_c,
                                frame.status_code,
                                frame.charging,
                            );
                            let _ = lines.push(line);
                            break;
                        }
                    }
                    _ => {}
                }
            }
        }

        if runtime.log_stream {
            with_logs(|ring| {
                for entry in ring.iter() {
                    if entry.seq <= *last_log_seq {
                        continue;
                    }
                    let mut line = String::<LINE_CAPACITY>::new();
                    let _ = write!(
                        line,
                        "LOG {} {} {}",
                        entry.seq,
                        entry.level.code(),
                        entry.message.as_str(),
                    );
                    if lines.push(line).is_err() {
                        break;
                    }
                    *last_log_seq = entry.seq;
                }
            });
        }
    }

    for line in lines.iter() {
        let mut packet = String::<LINE_CAPACITY>::new();
        let _ = packet.push_str(line);
        let _ = packet.push('\n');
        write_packet(class, packet.as_bytes()).await?;
    }
    Ok(())
}

fn dump_logs(ring: &LogRing, lines: &mut HeaplessVec<String<LINE_CAPACITY>, LOG_CAPACITY>) {
    for entry in ring.iter() {
        let mut line = String::<LINE_CAPACITY>::new();
        let _ = write!(
            line,
            "LOG {} {} {}",
            entry.seq,
            entry.level.code(),
            entry.message.as_str(),
        );
        let _ = lines.push(line);
    }
}

async fn write_packet(
    class: &mut CdcAcmClass<'static, UsbDriver>,
    bytes: &[u8],
) -> Result<(), Disconnected> {
    for chunk in bytes.chunks(MAX_PACKET) {
        class.write_packet(chunk).await?;
        if chunk.len() == MAX_PACKET {
            class.write_packet(&[]).await?;
        }
    }
    Ok(())
}

fn state_name(state: State) -> &'static str {
    match state {
        State::Boot => "BOOT",
        State::SelfTest => "SELF_TEST",
        State::Idle => "IDLE",
        State::Balance => "BALANCE",
        State::Damping => "DAMPING",
        State::Fault => "FAULT",
        State::Shutdown => "SHUTDOWN",
        State::EStop => "E_STOP",
    }
}

/// Console reply text for an accepted indicator override. The strings are part
/// of the documented protocol, so they stay stable.
fn led_override_label(override_colour: Option<LedOverride>) -> &'static str {
    match override_colour {
        Some(LedOverride::Blue) => "BLUE",
        Some(LedOverride::Red) => "RED",
        Some(LedOverride::Dark) => "OFF",
        None => "AUTO",
    }
}

/// Console reply text for a refused bench demand. The strings are part of the
/// documented protocol, so they stay stable.
fn motor_rejection(rejection: MotorRejection) -> &'static str {
    match rejection {
        MotorRejection::NotIdle => "bench motor test requires IDLE",
        MotorRejection::NoConsent => "operator consent required",
        MotorRejection::ImuStale => "imu data stale",
        MotorRejection::TiltLimit => "tilt outside bench limit",
        MotorRejection::MainboardStale => "mainboard data stale",
        MotorRejection::OutOfRange => "motor demand must be within -1..=1",
    }
}

/// Console reply text for a refused arm start, likewise part of the protocol.
fn arm_rejection(rejection: ArmRejection) -> &'static str {
    match rejection {
        ArmRejection::GainsAbsent => "balance gains are absent",
        ArmRejection::HomeAbsent => "equilibrium pitch is not recorded",
        ArmRejection::NotArmed => "arm requires IDLE",
        ArmRejection::RadioArmed => "armed by the transmitter",
        ArmRejection::MissionArmed => "armed by the mission computer",
        ArmRejection::ConsoleArmed => "armed by the console",
        ArmRejection::NoConsent => "operator consent required",
        ArmRejection::ImuStale => "imu data stale",
        ArmRejection::ImuUncalibrated => "imu calibration incomplete",
        ArmRejection::ChassisMoving => "chassis still moving",
        ArmRejection::MainboardStale => "mainboard data stale",
        ArmRejection::TiltLimit => "tilt outside arm limit",
        ArmRejection::Sleeping => "sleep mode is active",
    }
}
