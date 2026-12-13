//! Radio receiver task for the RadioMaster XR1 on UART1 (GP5 RX).
//!
//! Only the transmitter can arm from the radio path. A CRC failure or a frame
//! gap zeroes setpoints and counts a failsafe fault, while balancing continues.

use embassy_rp::uart::{self, Async, UartRx};
use embassy_time::{with_timeout, Duration};
use xbot_core::config::RobotConfig;
use xbot_core::protocol::{CRSF_LINK_STAT_TYPE, CRSF_RC_TYPE};
use xbot_core::state::{Event, FaultCode, State};
use xbot_fw_codec::crsf::CrsfDecoder;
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
                                    input.throttle_low && input.steer_centered,
                                );
                                runtime.note_radio(input, arm_request);
                                if !arm.awaiting_release() {
                                    update_arming(&mut runtime, arm_request);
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

fn update_arming(runtime: &mut RuntimeState, arm_request: bool) {
    if !gains_present() || runtime.home_trim_deg.is_none() {
        return;
    }
    match runtime.state {
        State::Idle if arm_request => {
            runtime.apply(Event::ArmRequest);
        }
        // A disarmed stick only disarms a radio session; console and mission
        // sessions have their own authority and must not be cancelled by an
        // idle transmitter.
        State::Balance | State::Damping
            if !arm_request && !runtime.console_armed && !runtime.mission_armed =>
        {
            runtime.apply(Event::Disarm);
        }
        _ => {}
    }
}
