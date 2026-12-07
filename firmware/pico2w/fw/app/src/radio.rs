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
use xbot_fw_codec::radio::{decode_link_statistics, decode_radio, ChannelMap};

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
                                runtime.note_radio(input.throttle, input.steer, input.arm_request);
                                update_arming(&mut runtime, input.arm_request);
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
                // fault total stays a signal instead of a rate counter.
                if !failsafe {
                    failsafe = true;
                    RUNTIME
                        .lock()
                        .await
                        .record_counter(FaultCode::RadioFailsafe);
                }
            }
            Err(_) => {
                // A frame gap also drops the last command; balancing keeps
                // running with zero setpoints until a valid frame returns.
                if !failsafe {
                    failsafe = true;
                    let mut runtime = RUNTIME.lock().await;
                    runtime.record_counter(FaultCode::RadioFailsafe);
                    let armed = runtime.radio_armed;
                    runtime.note_radio(0.0, 0.0, armed);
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
        // A disarmed stick only disarms a radio session; a console session has
        // its own heartbeat and must not be cancelled by an idle transmitter.
        State::Balance | State::Damping if !arm_request && !runtime.console_armed => {
            runtime.apply(Event::Disarm);
        }
        _ => {}
    }
}
