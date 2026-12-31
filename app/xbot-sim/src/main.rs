//! `xbot-sim`: design `[control]` gains from a measured plant and check them.
//!
//! Run `xbot-sim --help` for the argument contract. The tool prints a paste-ready
//! `[control]` block plus the simulated response; it never touches a serial
//! port or the robot.

use std::fmt::Write as _;
use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::process::ExitCode;

use xbot_core::control::BalanceConfig;
use xbot_sim::cli::{self, Command, OutputFormat, SupervisorArgs, SupervisorProposer};
use xbot_sim::replay::{replay_file, ReplayReport, ReplaySample};
use xbot_sim::residual::trained_residual_policy;
use xbot_sim::simplex::{
    simulate_simplex, FaultProposer, SimplexConfig, SimplexSimulation, SupervisorMode,
};
use xbot_sim::{render_control_block, simulate, Scenario, Tuning};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let command = match cli::parse(&args) {
        Ok(command) => command,
        Err(error) => {
            eprintln!("xbot-sim: {error}\n\n{}", cli::usage());
            return ExitCode::from(2);
        }
    };
    match command {
        Command::Help => {
            print!("{}", cli::usage());
            ExitCode::SUCCESS
        }
        Command::Replay {
            path,
            model,
            speed_tolerance_rpm,
            format,
            out,
        } => run_replay(&path, &model, speed_tolerance_rpm, format, out),
        Command::Run {
            tuning,
            scenario,
            supervisor,
        } => run_simulation(&tuning, scenario, supervisor),
    }
}

fn run_simulation(
    tuning: &Tuning,
    scenario_args: cli::ScenarioArgs,
    supervisor_args: Option<SupervisorArgs>,
) -> ExitCode {
    let config = match tuning.gains() {
        Ok(config) => config,
        Err(error) => {
            eprintln!("xbot-sim: {error}");
            return ExitCode::from(2);
        }
    };
    let scenario = Scenario {
        initial_tilt_deg: scenario_args.initial_tilt_deg,
        dt_s: scenario_args.dt_ms / 1000.0,
        duration_s: scenario_args.duration_s,
        throttle: 0.0,
        steering: 0.0,
    };

    if let Some(supervisor_args) = supervisor_args {
        return run_simplex(tuning, config, &scenario, supervisor_args);
    }

    let run = match simulate(tuning, config, &scenario) {
        Ok(run) => run,
        Err(error) => {
            eprintln!("xbot-sim: simulation failed: {error}");
            return ExitCode::from(2);
        }
    };

    print_plant(tuning);
    print!("{}", render_control_block(&config, tuning.torque_limit));
    print_run(&run, &scenario, tuning);

    if run.settled {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn run_replay(
    path: &std::path::Path,
    model: &xbot_sim::LongitudinalModel,
    tolerance_rpm: f32,
    format: OutputFormat,
    out: Option<PathBuf>,
) -> ExitCode {
    let result = match replay_file(path, model, tolerance_rpm) {
        Ok(result) => result,
        Err(error) => {
            eprintln!("xbot-sim: {error}");
            return ExitCode::from(2);
        }
    };
    let text = match format {
        OutputFormat::Report => render_replay_report(&result.report, &result.samples),
        OutputFormat::Json => {
            let mut text = match serde_json::to_string_pretty(&result.report) {
                Ok(text) => text,
                Err(error) => {
                    eprintln!("xbot-sim: cannot encode replay report: {error}");
                    return ExitCode::from(2);
                }
            };
            text.push('\n');
            text
        }
    };
    if let Err(error) = write_output(&text, out) {
        eprintln!("xbot-sim: {error}");
        return ExitCode::from(2);
    }
    if result.report.trusted {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn write_output(text: &str, out: Option<PathBuf>) -> Result<(), String> {
    if let Some(path) = out {
        fs::write(&path, text).map_err(|error| format!("cannot write {}: {error}", path.display()))
    } else {
        std::io::stdout()
            .write_all(text.as_bytes())
            .map_err(|error| format!("cannot write stdout: {error}"))
    }
}

fn render_replay_report(report: &ReplayReport, samples: &[ReplaySample]) -> String {
    let mut text = String::new();
    let model = &report.model;
    let _ = writeln!(text, "# replay: {}", report.run);
    let _ = writeln!(
        text,
        "# model: tau {:.3} s, delay {:.0} ms, friction {:.2} rpm/s², drag {:.3}/s, slope {:.2} rpm/s², pitch gain {:.3} rpm/s²/deg, traction {:.1} rpm/s², quantization {:.2} rpm",
        model.motor_tau_s,
        model.actuator_delay_ms,
        model.friction_accel_rpm_s2,
        model.drag_per_s,
        model.slope_accel_rpm_s2,
        model.pitch_accel_per_deg_rpm_s2,
        model.traction_accel_rpm_s2,
        model.speed_quantization_rpm
    );
    let _ = writeln!(
        text,
        "# frames: {} total, {} used, {} skipped, {:.2} s",
        report.frames_total, report.frames_used, report.skipped_frames, report.duration_s
    );
    let _ = writeln!(
        text,
        "# RMS error {:.3} rpm, max {:.3} rpm, tolerance {:.3} rpm",
        report.rms_error_rpm, report.max_abs_error_rpm, report.tolerance_rpm
    );
    let _ = writeln!(
        text,
        "#    t(s)   command  pitch(°)  measured  predicted    error"
    );
    let stride = (samples.len() / 12).max(1);
    for sample in samples.iter().step_by(stride) {
        let _ = writeln!(
            text,
            "#  {:5.2}  {:+8.3}  {:+8.3}  {:+8.3}  {:+8.3}  {:+8.3}",
            sample.time_s,
            sample.command_rpm,
            sample.pitch_deg,
            sample.measured_rpm,
            sample.predicted_rpm,
            sample.error_rpm
        );
    }
    if report.trusted {
        let _ = writeln!(
            text,
            "# VERDICT: within tolerance — offline replay evidence only, not robot trust"
        );
    } else {
        let _ = writeln!(
            text,
            "# VERDICT: outside tolerance — model or recording needs review"
        );
    }
    let _ = writeln!(text, "# note: {}", report.note);
    text
}

fn run_simplex(
    tuning: &Tuning,
    config: BalanceConfig,
    scenario: &Scenario,
    supervisor_args: SupervisorArgs,
) -> ExitCode {
    let supervisor = supervisor_args.config;
    if let Err(error) = supervisor.validate() {
        eprintln!("xbot-sim: {error}");
        return ExitCode::from(2);
    }
    let simulation = match supervisor_args.proposer {
        SupervisorProposer::Fault(pattern) => {
            let mut proposer = FaultProposer::new(pattern, supervisor.trust_region_torque, 40);
            simulate_simplex(tuning, config, scenario, &supervisor, &mut proposer)
        }
        SupervisorProposer::Residual => {
            let mut proposer = trained_residual_policy();
            simulate_simplex(tuning, config, scenario, &supervisor, &mut proposer)
        }
    };
    let run = match simulation {
        Ok(run) => run,
        Err(error) => {
            eprintln!("xbot-sim: simulation failed: {error}");
            return ExitCode::from(2);
        }
    };

    print_plant(tuning);
    print!("{}", render_control_block(&config, tuning.torque_limit));
    print_simplex_run(
        &run,
        scenario,
        tuning,
        supervisor_args.proposer.as_str(),
        &supervisor,
    );

    let bounded = !run.diverged && run.late_peak_deg <= supervisor.recovery_tilt_deg;
    if bounded {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn print_simplex_run(
    run: &SimplexSimulation,
    scenario: &Scenario,
    tuning: &Tuning,
    proposer: &str,
    supervisor: &SimplexConfig,
) {
    println!(
        "# Simplex: proposer {}, start {:.1}°, {:.0} ms steps, {:.1} s, trust {:.3}",
        proposer,
        scenario.initial_tilt_deg,
        scenario.dt_s * 1000.0,
        scenario.duration_s,
        supervisor.trust_region_torque
    );
    println!(
        "# recovery envelope: {:.1}° / {:.0}°/s, release: {:.1}° / {:.0}°/s, max age {} step(s)",
        supervisor.recovery_tilt_deg,
        supervisor.recovery_tilt_rate_deg_s,
        supervisor.release_tilt_deg,
        supervisor.release_tilt_rate_deg_s,
        supervisor.max_proposal_age_steps
    );
    println!("#     t(s)     tilt(°)  baseline   residual   applied  mode      rejection");
    let stride = (run.samples.len() / 12).max(1);
    for sample in run.samples.iter().step_by(stride) {
        let mode = match sample.mode {
            SupervisorMode::Baseline => "baseline",
            SupervisorMode::Assisted => "assisted",
        };
        let rejection = sample
            .rejection
            .map(|reason| reason.as_str())
            .unwrap_or("-");
        println!(
            "#   {:5.2}   {:+9.3}   {:+8.3}   {:+8.3}  {:+8.3}  {mode:<9} {rejection}",
            sample.time_s,
            sample.tilt_deg,
            sample.baseline_torque,
            sample.residual_torque,
            sample.applied_torque
        );
    }
    let share = if run.samples.is_empty() {
        0.0
    } else {
        run.assisted_steps as f32 * 100.0 / run.samples.len() as f32
    };
    println!(
        "# peak {:.3}°, late peak {:.3}°, peak rate {:.1}°/s, peak torque {:.3} of {:.2} cap",
        run.peak_deg,
        run.late_peak_deg,
        run.peak_tilt_rate_deg_s,
        run.peak_torque,
        tuning.torque_limit
    );
    println!(
        "# assisted {:.0}% of steps, rejected {} of {} steps, fallback episodes {}, clamped {}, max residual {:.3}, max residual step {:.4}, max return {} step(s), saturated {}",
        share,
        run.rejected_steps,
        run.samples.len(),
        run.fallback_episodes,
        run.clamped_steps,
        run.max_residual_torque,
        run.max_residual_step,
        run.max_fallback_return_steps,
        run.saturated_steps
    );
    if run.diverged {
        println!("# VERDICT: diverged — supervisor did not keep the loop inside the plant limit");
    } else if run.settled {
        println!(
            "# VERDICT: settles inside the envelope; simulator evidence only, not safety proof"
        );
    } else if run.late_peak_deg <= supervisor.recovery_tilt_deg {
        println!(
            "# VERDICT: bounded inside the recovery envelope; steady offset or oscillation, not \
             a safety proof"
        );
    } else {
        println!("# VERDICT: late tilt leaves the recovery envelope — not accepted");
    }
}

fn print_plant(tuning: &Tuning) {
    println!("# measured plant and requested shape");
    println!("# K = {:.3} 1/s² per torque unit", tuning.accel_per_torque);
    println!(
        "# h = {:.3} m  (unstable pole {:.2} 1/s²)",
        tuning.com_height_m,
        tuning.unstable_pole()
    );
    println!(
        "# omega_n = {:.2} rad/s ({:.2} Hz), zeta = {:.2}",
        tuning.omega_n,
        tuning.omega_n / (2.0 * std::f32::consts::PI),
        tuning.zeta
    );
}

fn print_run(run: &xbot_sim::Simulation, scenario: &Scenario, tuning: &Tuning) {
    println!(
        "# simulated ideal pendulum: start {:.1}°, {:.0} ms steps, {:.1} s",
        scenario.initial_tilt_deg,
        scenario.dt_s * 1000.0,
        scenario.duration_s
    );
    println!("#     t(s)     tilt(°)     torque");
    let stride = (run.samples.len() / 12).max(1);
    for sample in run.samples.iter().step_by(stride) {
        println!(
            "#   {:5.2}   {:+9.3}   {:+9.3}",
            sample.time_s, sample.tilt_deg, sample.torque
        );
    }
    let share = if run.samples.is_empty() {
        0.0
    } else {
        run.saturated_steps as f32 * 100.0 / run.samples.len() as f32
    };
    println!(
        "# peak {:.3}°, late peak {:.3}°, peak torque {:.3} of {:.2} cap, saturated {:.0}% of steps",
        run.peak_deg, run.late_peak_deg, run.peak_torque, tuning.torque_limit, share
    );
    if run.diverged {
        println!("# VERDICT: diverged — do not flash this loop");
        if run.saturated_steps > 0 {
            println!("#   the cap was reached; this is authority, not only tuning");
        }
    } else if run.settled {
        println!("# VERDICT: settles inside the cap; bench it on the suspension next");
    } else if run.saturated_steps > 0 {
        println!("# VERDICT: starved by torque_limit — lower omega_n or raise the cap");
    } else {
        println!("# VERDICT: oscillates — lower omega_n or raise zeta");
    }
}
