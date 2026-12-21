//! Fixed-period balance step and safety overrides.
//!
//! No logging, blocking I/O or allocation happens here. The balance period is
//! generated from `robot.toml`; the wheel command stays zero while disarmed or
//! while the measured gains in `robot.toml` are absent.

use embassy_time::{Duration, Ticker};
use xbot_core::calibration::HomeMode;
use xbot_core::config::RobotConfig;
use xbot_core::control::{SpeedBalanceController, TiltSample};
use xbot_core::error::CoreError;
use xbot_core::state::{Event, State};
use xbot_core::units::radians_to_degrees;
use xbot_fw_codec::mainboard::{command_from_wheels, Command};

use crate::config::BALANCE_CONFIG;
use crate::shared::{now_ms, HomeRequest, RuntimeState, COMMANDS, RUNTIME};
use crate::xwarn;

#[embassy_executor::task]
pub async fn balance_task(config: RobotConfig) -> ! {
    let period_us = (config.timing.balance_period_ms * 1000.0) as u64;
    let mut ticker = Ticker::every(Duration::from_micros(period_us));
    let mut controller = BALANCE_CONFIG.and_then(|gains| SpeedBalanceController::new(gains).ok());
    // Set on entry to BALANCE, cleared on exit; drives the zero-command settle.
    let mut session_started_ms: Option<u32> = None;
    // One automatic home capture per armed session, started after the settle.
    let mut auto_home_requested = false;
    // Last command actually sent. The IMU reports at `imu_period_ms` while this
    // loop ticks faster, so a tick without a new sample must not blink the
    // bridges off; the staleness guard above ends motion instead.
    let mut held = Command::disabled();
    // The controller advances only on a fresh IMU sample, so the step is the
    // time since the previous update, not `balance_period_ms`: the IMU runs at
    // 10 ms while this loop ticks every 5 ms, and feeding the nominal 5 ms
    // halved every integral gain relative to the reference.
    let mut last_update_ms: Option<u32> = None;

    loop {
        ticker.next().await;
        let (imu, feedback) = {
            let mut runtime = RUNTIME.lock().await;
            runtime.drain_inputs()
        };
        let mut command = held;

        {
            let mut runtime = RUNTIME.lock().await;
            if runtime.expire_console_arm(config.timing.console_arm_timeout_ms as u32) {
                xwarn!("console arm heartbeat lost: thrust released, balance continues");
            }
            if runtime.expire_mission_arm(config.timing.mission_authority_window_ms as u32) {
                xwarn!("mission arm heartbeat lost: thrust released, balance continues");
            }
            apply_tilt_override(&mut runtime, imu.map(|sample| sample.pitch_rad), &config);

            if runtime.state == State::Idle {
                // Open-loop bench test: the only path that energises the
                // motors while disarmed. It never reaches the balance
                // controller and expires on its own hold timeout.
                let output = runtime.motor_output();
                if output.enable {
                    command = command_from_wheels(output.left, output.right, true)
                        .unwrap_or_else(|_| Command::disabled());
                } else {
                    // No live demand: the held balance command must not survive
                    // into IDLE.
                    command = Command::disabled();
                }
            } else {
                // Leaving IDLE cancels any bench demand, so a fault or an arm
                // request can never inherit it.
                runtime.clear_motor_test();
            }

            if runtime.state == State::Balance {
                if session_started_ms.is_none() {
                    session_started_ms = Some(now_ms());
                    auto_home_requested = false;
                    last_update_ms = None;
                    // Rebuild from the active gains so a bench `TUNE` takes
                    // effect and every session starts from a clean state.
                    controller = runtime
                        .tune
                        .or(BALANCE_CONFIG)
                        .and_then(|gains| SpeedBalanceController::new(gains).ok());
                }
                // Freshness is an age question, not "did this tick deliver a
                // frame": the IMU runs at `imu_period_ms` and the mainboard
                // reports about every 20 ms while this loop ticks every 5 ms, so
                // a tick without a frame is normal. Recording a loss per tick
                // tripped FAULT the instant the robot armed.
                let stale_ms = config.timing.command_timeout_ms as u32;
                if runtime.imu_age_ms() > stale_ms {
                    runtime.record(xbot_core::state::FaultCode::ImuTimeout);
                }
                if runtime.mainboard_age_ms() > stale_ms {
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
                // speed error shifts the lean reference, steering is
                // differential.
                let settling = session_started_ms.is_some_and(|started| {
                    now_ms().wrapping_sub(started) < config.control.arm_settle_ms
                });
                if settling {
                    // The mainboard refuses to enable while either command is at
                    // or above 50 units, so hold both wheels at zero until the
                    // bridges are up. This must not wait for an IMU sample, or
                    // the enable gate would flap at the IMU rate. The controller
                    // state stays fresh because it was reset on entry.
                    command = Command::zero_enabled();
                    runtime.note_healthy_cycle();
                } else if let (Some(sample), Some(active)) = (imu, controller.as_mut()) {
                    let now = now_ms();
                    // Advance the angle loop at `angle_period_ms`, i.e. at the
                    // IMU rate. Decimating to the reference's 10 Hz added too
                    // much phase lag and every decimated hold fell.
                    let elapsed_ms = last_update_ms
                        .map_or(config.timing.angle_period_ms, |previous| {
                            now.wrapping_sub(previous) as f32
                        });
                    if elapsed_ms >= config.timing.angle_period_ms {
                        // Clamped so a stalled loop cannot turn one step into a
                        // large integral jump; the ceiling allows the configured
                        // angle period.
                        let step_s = (elapsed_ms / 1000.0).clamp(0.001, 0.2);
                        last_update_ms = Some(now);
                        let (throttle, steering) =
                            runtime.select_setpoint(&config).unwrap_or((0.0, 0.0));
                        let measured_speed_rpm = runtime
                            .last_feedback
                            .map(|frame| frame.forward_speed_rpm())
                            .unwrap_or(0.0);
                        // The forward assist filters every authority equally:
                        // radio, console and mission all pass through here. It
                        // can only remove forward motion, never add any.
                        let (throttle, steering) =
                            runtime.gate_setpoint(&config, throttle, steering, measured_speed_rpm);
                        let output = active.update_with_rate(
                            TiltSample {
                                angle_rad: sample.pitch_rad,
                                rate_rad_s: sample.pitch_rate_rad_s(),
                            },
                            measured_speed_rpm,
                            throttle,
                            steering,
                            step_s,
                            config.control.speed_limit,
                        );
                        match output {
                            Ok(wheels) if runtime.state == State::Balance => {
                                command = command_from_wheels(wheels.left, wheels.right, true)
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
            } else if session_started_ms.take().is_some() {
                last_update_ms = None;
                // The gate is only meaningful while a setpoint can reach the
                // controller; a disarmed robot must not show a stale block.
                runtime.tof_blocked = false;
                if let Some(active) = controller.as_mut() {
                    active.reset();
                }
            }

            // Only BALANCE and a live bench test may keep the bridges on.
            if runtime.state != State::Idle && runtime.state != State::Balance {
                command = Command::disabled();
            }

            // Auto home watches the actual wheel correction: near zero means
            // the chassis is already at the angle the controller wants. The
            // settle window forces zero command, so it must not look like a
            // balanced pass.
            let now = now_ms();
            let settling_now = session_started_ms
                .is_some_and(|started| now.wrapping_sub(started) < config.control.arm_settle_ms);
            let effort = if runtime.state == State::Balance && command.enable && !settling_now {
                f32::from(
                    command
                        .speed
                        .unsigned_abs()
                        .max(command.steer.unsigned_abs()),
                ) / 1000.0
            } else {
                1.0
            };
            // After the zero-command settle, start one automatic home capture
            // per armed session so a stale trim is corrected while balancing.
            // Heartbeat and repeated ARM frames never restart it.
            if runtime.state == State::Balance
                && !auto_home_requested
                && session_started_ms.is_some_and(|started| {
                    now.wrapping_sub(started) >= config.control.arm_settle_ms
                })
            {
                auto_home_requested = true;
                runtime.request_home(HomeRequest::Capture(HomeMode::Auto));
                crate::xinfo!("home trim auto-capture requested after arm");
            }
            runtime.poll_home(now, imu.is_some(), effort, &config);
        }

        // Latest value only: a full queue means an older command was superseded.
        let _ = COMMANDS.try_send(command);
        held = command;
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
            crate::xwarn!("tilt cutoff at {} deg", degrees);
            runtime.apply(Event::TiltCutoff);
            runtime.record(xbot_core::state::FaultCode::TiltCutoff);
        }
        State::Damping if degrees.abs() < config.limits.tilt_cutoff_min_deg => {
            runtime.apply(Event::TiltRecovered);
        }
        _ => {}
    }
}
