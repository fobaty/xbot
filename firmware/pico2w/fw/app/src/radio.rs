//! Radio link with the RadioMaster XR1 on UART1 (GP5 RX, GP4 TX).
//!
//! Only the transmitter can arm from the radio path. A CRC failure or a frame
//! gap zeroes setpoints and counts a failsafe fault, while balancing continues.
//! The TX side carries the CRSF telemetry the handset displays.

use embassy_rp::uart::{self, Async, UartRx, UartTx};
use embassy_time::{with_timeout, Duration, Timer};
use xbot_core::arm::{check_start, ArmEvidence};
use xbot_core::config::RobotConfig;
use xbot_core::protocol::{CRSF_LINK_STAT_TYPE, CRSF_RC_TYPE};
use xbot_core::state::{Event, FaultCode, State};
use xbot_core::units::{battery_percent, radians_to_degrees};
use xbot_fw_codec::crsf::{
    battery_frame, flight_mode_frame, CrsfDecoder, CRSF_BATTERY_FRAME_LEN,
    CRSF_FLIGHT_MODE_FRAME_LEN,
};
use xbot_fw_codec::radio::{
    decode_link_statistics, decode_radio, rc_frame_stale, ArmLatch, ChannelMap,
};

use crate::config::{gains_present, RADIO_BAUD};
use crate::shared::{now_ms, RuntimeState, RUNTIME};

pub fn uart_config() -> uart::Config {
    let mut config = uart::Config::default();
    config.baudrate = RADIO_BAUD;
    config
}

#[embassy_executor::task]
pub async fn radio_task(mut rx: UartRx<'static, Async>, map: ChannelMap, config: RobotConfig) -> ! {
    let timeout_ms = u64::from(config.timing.command_timeout_ms as u32);
    let timeout = Duration::from_millis(timeout_ms);
    let mut decoder = CrsfDecoder::new();
    let mut arm = ArmLatch::new();
    let mut last_state = RUNTIME.lock().await.state;
    let mut block = [0u8; 32];
    let mut failsafe = false;
    let mut crc_failing = false;
    let mut last_rc_ms = now_ms();

    loop {
        let received = with_timeout(timeout, rx.read(&mut block)).await;
        let before = decoder.crc_errors();
        match received {
            Ok(Ok(())) => {
                for &byte in &block {
                    let Some((frame, length)) = decoder.feed(byte) else {
                        continue;
                    };
                    match frame[2] {
                        CRSF_RC_TYPE => match decode_radio(&frame[..length], &map) {
                            Ok(input) => {
                                last_rc_ms = now_ms();
                                let mut runtime = RUNTIME.lock().await;
                                if runtime.state != last_state {
                                    // A fault, a console disarm or any other
                                    // drop to IDLE releases the switch latch, so
                                    // a held arm switch cannot re-arm the robot.
                                    if matches!(runtime.state, State::Idle | State::Fault) {
                                        arm.require_release();
                                    }
                                    last_state = runtime.state;
                                }
                                let arm_request = arm.update(
                                    input.arm_request,
                                    input.throttle_neutral && input.steer_centered,
                                );
                                runtime.note_radio(input);
                                if !arm.awaiting_release() {
                                    update_arming(&mut runtime, arm_request, &config);
                                }
                                failsafe = false;
                                crc_failing = false;
                            }
                            Err(_) => {
                                if !crc_failing {
                                    crc_failing = true;
                                    RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                                }
                            }
                        },
                        // Link statistics arrive beside the RC channels on the
                        // same receiver TX line. They only feed the dashboard:
                        // an absent or malformed sample never arms or disarms.
                        CRSF_LINK_STAT_TYPE => match decode_link_statistics(&frame[..length]) {
                            Ok(link) => RUNTIME.lock().await.note_radio_link(link),
                            Err(_) => {
                                if !crc_failing {
                                    crc_failing = true;
                                    RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                                }
                            }
                        },
                        // Other CRSF telemetry frames belong to the flight
                        // controller side and are not part of this protocol.
                        _ => {}
                    }
                }
                let rejected = decoder.crc_errors().saturating_sub(before);
                let mut runtime = RUNTIME.lock().await;
                if rejected > 0 && !crc_failing {
                    // A floating receiver emits endless garbage; count the
                    // corrupted run once until a decodable frame returns.
                    crc_failing = true;
                    runtime.record_counter(FaultCode::CrcFailure);
                }
                // The local totals are independent of that latch, so the
                // settings page can tell a noisy link from a dead one.
                runtime.note_radio_rx(decoder.crc_errors());
            }
            // A UART framing/overrun error means bytes reached the pin but the
            // line is unusable; the idle timeout is not an error.
            Ok(Err(_)) => RUNTIME.lock().await.note_radio_uart_error(),
            Err(_) => {}
        }
        // Authority follows RC frame freshness, not read completion: a receiver
        // that keeps emitting link statistics or telemetry beside a dead RC
        // stream must still expire the last command.
        if !failsafe && rc_frame_stale(now_ms(), last_rc_ms, timeout_ms as u32) {
            enter_failsafe(&mut arm, &mut failsafe).await;
        }
    }
}

/// Drops radio authority once per loss. The state is untouched, so balancing
/// continues on zero; returning frames must pass the latch's release window.
async fn enter_failsafe(arm: &mut ArmLatch, failsafe: &mut bool) {
    if *failsafe {
        return;
    }
    *failsafe = true;
    let mut runtime = RUNTIME.lock().await;
    if runtime.radio_armed {
        arm.require_release();
    }
    runtime.note_radio_loss();
    runtime.record_counter(FaultCode::RadioFailsafe);
}

/// Sends the CRSF telemetry the handset can display: a battery frame and the
/// current state as the flight-mode label.
///
/// Battery data is reported only while mainboard feedback is fresh, because a
/// stale voltage on the transmitter would look like a real reading. Consumed
/// capacity accumulates from the two motor currents and resets on reboot; the
/// percentage is the voltage estimate from `battery_percent`, not a coulomb
/// count. Link statistics are not sent here: the receiver already emits its
/// own `0x14` frame.
#[embassy_executor::task]
pub async fn radio_telemetry_task(
    mut tx: UartTx<'static, Async>,
    period_ms: u32,
    config: RobotConfig,
) -> ! {
    let mut capacity_mah: u32 = 0;
    let mut capacity_remainder: u32 = 0;
    let fresh_ms = config.timing.command_timeout_ms as u32;
    loop {
        let (state, feedback, feedback_age) = {
            let runtime = RUNTIME.lock().await;
            (
                runtime.state,
                runtime.last_feedback,
                runtime.mainboard_age_ms(),
            )
        };
        if let Some(frame) = feedback.filter(|_| feedback_age <= fresh_ms) {
            let voltage_centi_v = u16::try_from(frame.battery_centi_v.max(0)).unwrap_or(u16::MAX);
            let current_centi_a = u16::try_from(
                (i32::from(frame.current_r_centi_a) + i32::from(frame.current_l_centi_a)).max(0),
            )
            .unwrap_or(u16::MAX);
            // mAh = centi-amps * ms / 360000; the remainder keeps low currents
            // from rounding every period to nothing.
            capacity_remainder += u32::from(current_centi_a) * period_ms;
            capacity_mah = capacity_mah.saturating_add(capacity_remainder / 360_000);
            capacity_remainder %= 360_000;
            let percent = battery_percent(
                f32::from(voltage_centi_v) / 100.0,
                config.voltage.full_v,
                config.voltage.stop_v,
            )
            .unwrap_or(0);
            let mut bytes = [0u8; CRSF_BATTERY_FRAME_LEN];
            let length = battery_frame(
                voltage_centi_v,
                current_centi_a,
                capacity_mah,
                percent,
                &mut bytes,
            );
            let _ = tx.write(&bytes[..length]).await;
        }
        let mut bytes = [0u8; CRSF_FLIGHT_MODE_FRAME_LEN];
        let length = flight_mode_frame(mode_label(state), &mut bytes);
        let _ = tx.write(&bytes[..length]).await;
        Timer::after(Duration::from_millis(u64::from(period_ms))).await;
    }
}

/// Short ASCII label for the transmitter screen, kept at five characters or
/// fewer because the handset widget truncates longer text.
fn mode_label(state: State) -> &'static str {
    match state {
        State::Boot => "BOOT",
        State::SelfTest => "TEST",
        State::Idle => "IDLE",
        State::Balance => "BAL",
        State::Damping => "DAMP",
        State::Fault => "FAULT",
        State::Shutdown => "OFF",
        State::EStop => "ESTOP",
    }
}

fn update_arming(runtime: &mut RuntimeState, arm_request: bool, config: &RobotConfig) {
    if runtime.sleeping {
        // Sleep outranks the transmitter: moving the arm switch must not wake
        // a robot the operator put to bed from the web page.
        runtime.radio_armed = false;
        return;
    }
    if !arm_request {
        runtime.radio_armed = false;
        // A disarmed stick only disarms a radio session; console and mission
        // sessions have their own authority and must not be cancelled by an
        // idle transmitter.
        if matches!(runtime.state, State::Balance | State::Damping)
            && !runtime.console_armed
            && !runtime.mission_armed
        {
            runtime.apply(Event::Disarm);
        }
        return;
    }
    let gains_ok = gains_present();
    let home_present = runtime.home_trim_deg.is_some();
    match runtime.state {
        State::Idle => {
            if !gains_ok || !home_present {
                runtime.radio_armed = false;
                return;
            }
            // The transmitter applies the same measured self-check as the
            // console and mission paths: fresh, calibrated IMU, fresh
            // mainboard feedback, a still chassis and a sane tilt.
            let now = now_ms();
            let evidence = ArmEvidence {
                state: runtime.state,
                consent: true,
                gains_present: gains_ok,
                home_present,
                imu_age_ms: runtime.imu_age_ms(),
                mainboard_age_ms: now.wrapping_sub(runtime.last_feedback_ms),
                imu_calibrated: runtime.imu_calibrated(),
                pitch_rate_deg_s: runtime.pitch_rate_deg_s(),
                tilt_deg: runtime
                    .last_imu
                    .and_then(|sample| radians_to_degrees(sample.pitch_rad).ok())
                    .unwrap_or(f32::NAN),
                radio_armed: false,
                mission_armed: runtime.mission_armed,
                console_armed: runtime.console_armed,
            };
            if check_start(
                &evidence,
                config.timing.command_timeout_ms as u32,
                config.control.arm_tilt_limit_deg,
                config.control.arm_still_rate_deg_s,
            )
            .is_ok()
            {
                runtime.radio_armed = true;
                runtime.apply(Event::ArmRequest);
            } else {
                runtime.radio_armed = false;
            }
        }
        // A switch raised while another authority is already balancing adds
        // radio authority; the state is already past the arm gate.
        State::Balance | State::Damping if gains_ok && home_present => {
            runtime.radio_armed = true;
        }
        _ => {
            runtime.radio_armed = false;
        }
    }
}
