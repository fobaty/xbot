//! `xbot-sim`: design `[control]` gains from a measured plant and check them.
//!
//! Run `xbot-sim --help` for the argument contract. The tool prints a paste-ready
//! `[control]` block plus the simulated response; it never touches a serial
//! port or the robot.

use std::process::ExitCode;

use xbot_sim::cli::{self, Command};
use xbot_sim::{render_control_block, simulate, Scenario, Tuning};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (tuning, scenario_args) = match cli::parse(&args) {
        Ok(Command::Help) => {
            print!("{}", cli::usage());
            return ExitCode::SUCCESS;
        }
        Ok(Command::Run { tuning, scenario }) => (tuning, scenario),
        Err(error) => {
            eprintln!("xbot-sim: {error}\n\n{}", cli::usage());
            return ExitCode::from(2);
        }
    };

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
    let run = match simulate(&tuning, config, &scenario) {
        Ok(run) => run,
        Err(error) => {
            eprintln!("xbot-sim: simulation failed: {error}");
            return ExitCode::from(2);
        }
    };

    print_plant(&tuning);
    print!("{}", render_control_block(&config, tuning.torque_limit));
    print_run(&run, &scenario, &tuning);

    if run.settled {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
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
