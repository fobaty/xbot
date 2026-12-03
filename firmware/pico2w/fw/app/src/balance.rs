//! Fixed-period balance step and safety overrides.
//!
//! No logging, blocking I/O or allocation happens here. The balance period is
//! generated from `robot.toml`; torque stays zero while disarmed or while the
//! measured gains in `robot.toml` are absent.

use embassy_time::{Duration, Ticker};
use xbot_core::config::RobotConfig;
use xbot_core::control::BalanceController;
use xbot_core::error::CoreError;
use xbot_core::state::{Event, State};
use xbot_core::units::radians_to_degrees;
use xbot_fw_codec::mainboard::{command_from_torque, Command};

use crate::config::BALANCE_CONFIG;
use crate::shared::{RuntimeState, COMMANDS, RUNTIME};
use crate::xwarn;

#[embassy_executor::task]
pub async fn balance_task(config: RobotConfig) -> ! {
    let period_us = (config.timing.balance_period_ms * 1000.0) as u64;
    let dt_s = period_us as f32 / 1_000_000.0;
    let mut ticker = Ticker::every(Duration::from_micros(period_us));
    let mut controller = BALANCE_CONFIG.and_then(|gains| BalanceController::new(gains).ok());

    loop {
        ticker.next().await;
        let (imu, feedback) = {
            let mut runtime = RUNTIME.lock().await;
            runtime.drain_inputs(config.control.pitch_trim_deg)
        };
        let mut command = Command::disabled();

        {
            let mut runtime = RUNTIME.lock().await;
            if runtime.expire_console_arm(config.timing.console_arm_timeout_ms as u32) {
                xwarn!("console arm heartbeat lost: disarmed");
            }
            apply_tilt_override(&mut runtime, imu.map(|sample| sample.pitch_rad), &config);

            if runtime.state == State::Idle {
                // Open-loop bench test: the only path that energises the
                // motors while disarmed. It never reaches the balance
                // controller and expires on its own hold timeout.
                let output = runtime.motor_output();
                if output.enable {
                    command = command_from_torque(output.left, output.right, true)
                        .unwrap_or_else(|_| Command::disabled());
                }
            } else {
                // Leaving IDLE cancels any bench demand, so a fault or an arm
                // request can never inherit it.
                runtime.clear_motor_test();
            }

            if runtime.state == State::Balance {
                if imu.is_none() {
                    runtime.record(xbot_core::state::FaultCode::ImuTimeout);
                }
                if feedback.is_none() {
                    runtime.record(xbot_core::state::FaultCode::MainboardLinkLost);
                }
                if let Some(frame) = feedback {
                    let voltage = f32::from(frame.battery_centi_v) / 100.0;
                    if voltage <= config.voltage.stop_v {
                        runtime.record(xbot_core::state::FaultCode::BatteryCritical);
                    }
                }

                // Latest-value arbitration: fresh mission > stick reassert >
                // console debug > radio > zero. Both axes reach the controller:
                // throttle shifts the pitch reference, steering is differential.
                if let (Some(sample), Some(active)) = (imu, controller.as_mut()) {
                    let (throttle, steering) =
                        runtime.select_setpoint(&config).unwrap_or((0.0, 0.0));
                    let output = active.update(
                        sample.pitch_rad,
                        sample.gyro_y_rad_s,
                        throttle,
                        steering,
                        dt_s,
                        config.control.torque_limit,
                    );
                    match output {
                        Ok(torque) if runtime.state == State::Balance => {
                            command = command_from_torque(torque.left, torque.right, true)
                                .unwrap_or_else(|_| Command::disabled());
                            if command.enable {
                                runtime.note_healthy_cycle();
                            }
                        }
                        Ok(_) => {}
                        Err(CoreError::NonFiniteValue) | Err(CoreError::OutOfRange) => {
                            runtime.record(xbot_core::state::FaultCode::CrcFailure);
                        }
                        Err(_) => {}
                    }
                }
            }
        }

        // Latest value only: a full queue means an older command was superseded.
        let _ = COMMANDS.try_send(command);
    }
}

fn apply_tilt_override(runtime: &mut RuntimeState, pitch_rad: Option<f32>, config: &RobotConfig) {
    let Some(pitch) = pitch_rad else {
        return;
    };
    let Ok(degrees) = radians_to_degrees(pitch) else {
        return;
    };
    match runtime.state {
        State::Balance if degrees.abs() > config.limits.tilt_cutoff_max_deg => {
            runtime.apply(Event::TiltCutoff);
            runtime.record(xbot_core::state::FaultCode::TiltCutoff);
        }
        State::Damping if degrees.abs() < config.limits.tilt_cutoff_min_deg => {
            runtime.apply(Event::TiltRecovered);
        }
        _ => {}
    }
}
