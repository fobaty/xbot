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
use xbot_fw_codec::radio::{decode_link_statistics, decode_radio, ArmLatch, ChannelMap};

use crate::config::{gains_present, RADIO_BAUD};
use crate::shared::{RuntimeState, RUNTIME};

pub fn uart_config() -> uart::Config {
    let mut config = uart::Config::default();
    config.baudrate = RADIO_BAUD;
    config
}

#[embassy_executor::task]
pub async fn radio_task(mut rx: UartRx<'static, Async>, map: ChannelMap, config: RobotConfig) -> ! {
    let timeout = Duration::from_millis(u64::from(config.timing.command_timeout_ms as u32));
    let mut decoder = CrsfDecoder::new();
    let mut arm = ArmLatch::new();
    let mut last_state = RUNTIME.lock().await.state;
    let mut block = [0u8; 32];
    let mut failsafe = false;
    let mut crc_failing = false;

    loop {
        let received = with_timeout(timeout, rx.read(&mut block)).await;
        match received {
            Ok(Ok(())) => {
                let before = decoder.crc_errors();
                for &byte in &block {
                    let Some((frame, length)) = decoder.feed(byte) else {
                        continue;
                    };
                    match frame[2] {
                        CRSF_RC_TYPE => match decode_radio(&frame[..length], &map) {
                            Ok(input) => {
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
                                let arm_request = arm.update(input.arm_request);
                                runtime.note_radio(input.throttle, input.steer, arm_request);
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
                if rejected > 0 && !crc_failing {
                    // A floating receiver emits endless garbage; count the
                    // corrupted run once until a decodable frame returns.
                    crc_failing = true;
                    RUNTIME.lock().await.record_counter(FaultCode::CrcFailure);
                }
            }
            Ok(Err(_)) => {
                // A floating or absent receiver makes the UART error on every
                // read. Count the loss of link once, not once per read, so the
                // fault total stays a signal instead of a rate counter. The
                // last setpoint ages out through `command_timeout_ms`.
                if !failsafe {
                    failsafe = true;
                    let mut runtime = RUNTIME.lock().await;
                    if runtime.radio_armed {
                        arm.require_release();
                    }
                    runtime.record_counter(FaultCode::RadioFailsafe);
                }
            }
            Err(_) => {
                // A frame gap drops radio authority and the last command;
                // balancing keeps running on zero until a valid frame and a
                // fresh arm-switch edge return.
                if !failsafe {
                    failsafe = true;
                    let mut runtime = RUNTIME.lock().await;
                    if runtime.radio_armed {
                        arm.require_release();
                    }
                    runtime.note_radio_loss();
                    runtime.record_counter(FaultCode::RadioFailsafe);
                }
            }
        }
    }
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
