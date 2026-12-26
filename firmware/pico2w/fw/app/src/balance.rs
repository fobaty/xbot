//! Fixed-period balance step and safety overrides.
//!
//! No logging, blocking I/O or allocation happens here. The balance period is
//! generated from `robot.toml`; the wheel command stays zero while disarmed or
//! while the measured gains in `robot.toml` are absent.

use embassy_time::{Duration, Ticker};
use xbot_core::calibration::{
    EquilibriumHold, HomeMode, HomePhase, HomeReject, HOME_AUTO_MAX_ATTEMPTS,
    HOME_AUTO_SETTLE_MS, HOME_AUTO_ZERO_COMMAND, HOLD_TRIM_LIMIT_DEG,
};
use xbot_core::config::RobotConfig;
use xbot_core::control::{
    SpeedBalanceController, TiltSample, PROFILE_INACTIVE, PROFILE_SPEED_CASCADE,
};
use xbot_core::error::CoreError;
use xbot_core::state::{Event, State};
use xbot_core::units::{degrees_to_radians, radians_to_degrees};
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
    // Auto-home state for this armed session: bounded attempts, started only
    // after the sticks stay centred long enough, and never re-armed after a
    // capture has been applied.
    let mut auto_home_attempts: u8 = 0;
    let mut auto_home_pending = false;
    let mut auto_home_applied = false;
    let mut auto_home_zero_since_ms: Option<u32> = None;
    // Ephemeral zero-command equilibrium trim offset, kept separate from the
    // home calibration and reset when the balance session ends.
    let mut hold = EquilibriumHold::new();
    let mut hold_logged_deg: f32 = 0.0;
    let mut hold_bound_warned = false;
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
                    auto_home_attempts = 0;
                    auto_home_pending = false;
                    auto_home_applied = false;
                    auto_home_zero_since_ms = None;
                    hold.reset();
                    hold_logged_deg = 0.0;
                    hold_bound_warned = false;
                    last_update_ms = None;
                    // Rebuild from the active gains so a bench `TUNE` takes
                    // effect and every session starts from a clean state.
                    controller = runtime
                        .tune
                        .or(BALANCE_CONFIG)
                        .and_then(|gains| SpeedBalanceController::new(gains).ok());
                    runtime.clear_motion();
                    runtime.controller_profile = if controller.is_some() {
                        PROFILE_SPEED_CASCADE
                    } else {
                        PROFILE_INACTIVE
                    };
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
                        // The forward assist filters every authority equally:
                        // radio, console and mission all pass through here. It
                        // can only remove forward motion, never add any.
                        let (throttle, steering) =
                            runtime.gate_setpoint(&config, throttle, steering);
                        let measured_speed_rpm = runtime
                            .last_feedback
                            .map(|frame| frame.forward_speed_rpm())
                            .unwrap_or(0.0);
                        let angle_rad = match degrees_to_radians(hold.offset_deg()) {
                            Ok(offset) => sample.pitch_rad - offset,
                            Err(_) => sample.pitch_rad,
                        };
                        let output = active.update_with_rate(
                            TiltSample {
                                angle_rad,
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
                                runtime.applied_throttle = throttle;
                                runtime.applied_steer = steering;
                                runtime.controller_diagnostics = active.diagnostics();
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
                auto_home_attempts = 0;
                auto_home_pending = false;
                auto_home_applied = false;
                auto_home_zero_since_ms = None;
                hold.reset();
                hold_logged_deg = 0.0;
                hold_bound_warned = false;
                if let Some(active) = controller.as_mut() {
                    active.reset();
                }
                runtime.clear_motion();
            }

            // Only BALANCE and a live bench test may keep the bridges on.
            if runtime.state != State::Idle && runtime.state != State::Balance {
                command = Command::disabled();
            }

            // Auto-home averages a still stand, so it must not begin while the
            // operator is commanding motion or during the arm settle. A stick
            // deflection during a running capture aborts it and restarts the
            // per-hold attempt budget, so a later centred hold can calibrate
            // home even after earlier stick movements consumed attempts.
            let now = now_ms();
            let settling_now = session_started_ms
                .is_some_and(|started| now.wrapping_sub(started) < config.control.arm_settle_ms);
            let (command_throttle, command_steer) =
                runtime.select_setpoint(&config).unwrap_or((0.0, 0.0));
            let zero_command = command_throttle.abs() <= HOME_AUTO_ZERO_COMMAND
                && command_steer.abs() <= HOME_AUTO_ZERO_COMMAND;
            if runtime.home.is_capturing()
                && runtime.home.mode() == HomeMode::Auto
                && !zero_command
            {
                runtime.home.abort(HomeReject::Unstable);
                auto_home_pending = false;
                crate::xwarn!("home capture rejected: {}", HomeReject::Unstable.label());
            }
            let in_balance = runtime.state == State::Balance && session_started_ms.is_some();
            if in_balance && !zero_command {
                auto_home_attempts = 0;
            }
            if !in_balance
                || settling_now
                || !zero_command
                || runtime.home.is_capturing()
            {
                auto_home_zero_since_ms = None;
            } else {
                if auto_home_zero_since_ms.is_none() {
                    auto_home_zero_since_ms = Some(now);
                }
                let centred_long_enough = auto_home_zero_since_ms
                    .is_some_and(|since| now.wrapping_sub(since) >= HOME_AUTO_SETTLE_MS);
                // The 40 % standstill speed loop turns a residual trim error
                // into a large creep, so capturing while it is still active
                // rejects the window and starves the hold that would remove it.
                // Wait for two consecutive quiet hold windows before capturing;
                // auto-home then records a quiet stand and converts the
                // ephemeral hold offset into the session home trim.
                if !auto_home_applied
                    && !auto_home_pending
                    && auto_home_attempts < HOME_AUTO_MAX_ATTEMPTS
                    && centred_long_enough
                    && hold.is_quiet()
                {
                    auto_home_attempts += 1;
                    auto_home_pending = true;
                    auto_home_zero_since_ms = None;
                    runtime.request_home(HomeRequest::Capture(HomeMode::Auto));
                    crate::xinfo!(
                        "home trim auto-capture requested after centred hold (attempt {})",
                        auto_home_attempts
                    );
                }
            }
            let trim_before_poll = runtime.home_trim_deg;
            runtime.poll_home(now, imu.is_some(), &config);
            if runtime.home_trim_deg != trim_before_poll {
                hold.reset();
                hold_logged_deg = 0.0;
                hold_bound_warned = false;
            }
            if auto_home_pending && !runtime.home.is_capturing() {
                match runtime.home.phase() {
                    HomePhase::Applied if runtime.home.mode() == HomeMode::Auto => {
                        auto_home_applied = true;
                        auto_home_pending = false;
                    }
                    HomePhase::Rejected => {
                        auto_home_pending = false;
                    }
                    _ => {}
                }
            }
            // Zero-command equilibrium hold: average wheel speed over a still
            // window and nudge an ephemeral trim offset until the P-only speed
            // loop settles at zero speed. Any command, capture or stale
            // feedback pauses the window; leaving BALANCE resets the offset.
            let feedback_fresh =
                runtime.mainboard_age_ms() <= config.timing.command_timeout_ms as u32;
            let hold_active = runtime.state == State::Balance
                && !settling_now
                && zero_command
                && !runtime.home.is_capturing()
                && feedback_fresh;
            if !hold_active {
                hold.pause();
            } else if let Some(frame) = runtime.last_feedback {
                if let Some(offset) = hold.update(now, frame.forward_speed_rpm()) {
                    if offset.abs() < HOLD_TRIM_LIMIT_DEG - 0.1 {
                        hold_bound_warned = false;
                    }
                    if offset.abs() >= HOLD_TRIM_LIMIT_DEG - 1e-4 && !hold_bound_warned {
                        hold_bound_warned = true;
                        crate::xwarn!("equilibrium hold trim at limit: {} deg", offset);
                    } else if (offset - hold_logged_deg).abs() >= 0.1 {
                        hold_logged_deg = offset;
                        crate::xinfo!("equilibrium hold trim: {} deg", offset);
                    }
                }
            }
            runtime.hold_active = hold_active;
            runtime.hold_offset_deg = hold.offset_deg();
            runtime.applied_left_command = command.steer;
            runtime.applied_right_command = command.speed;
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
