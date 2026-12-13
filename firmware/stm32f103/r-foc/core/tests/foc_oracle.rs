//! Differential test of `foc::model` against the original Simulink C model.
//!
//! `foc_golden.txt` is produced by `tools/foc_oracle.c`, which links the
//! unmodified `BLDC_controller.c` / `BLDC_controller_data.c` compiled with
//! `-O0 -fwrapv` and replays a deterministic input stream. Each `S` line is a
//! rolling FNV-1a hash of every `DW` field and every output after one step, so
//! a single wrong bit is reported at the step where it first appears.
//!
//! Fetch the C tree first with `make -C firmware/stm32f103 fetch`, then
//! regenerate the golden file from the r-foc workspace with:
//!
//! ```text
//! cc -O0 -fwrapv -std=c99 -I../xbot-fork/Inc -I../xbot-fork/Src \
//!    -o target/opencode-tmp/foc_oracle tools/foc_oracle.c tools/foc_model_wrap.c
//! target/opencode-tmp/foc_oracle > core/tests/foc_golden.txt
//! ```

use r_foc_core::foc::model::{Controller, Dw, ExtU, ExtY};
use r_foc_core::foc::params::{Wheel, P};

const GOLDEN: &str = include_str!("foc_golden.txt");

/// One controller configuration from the oracle scenario table.
struct Scenario {
    name: String,
    steps: usize,
    seed: u32,
    ctrl: u8,
    field_weak: bool,
    angle_meas: bool,
    diag: bool,
    cruise: bool,
    sel_abc: u8,
    expected: Vec<u64>,
    initial: u64,
}

fn parse_golden() -> Vec<Scenario> {
    let mut scenarios = Vec::new();
    let mut current: Option<Scenario> = None;

    for line in GOLDEN.lines() {
        if let Some(rest) = line.strip_prefix("# ") {
            let mut words = rest.split_whitespace();
            let name = words.next().expect("scenario name").to_string();
            let mut steps = 0;
            let mut seed = 0;
            let mut ctrl = 0;
            let mut field_weak = false;
            let mut angle_meas = false;
            let mut diag = false;
            let mut cruise = false;
            let mut sel_abc = 0;
            for word in words {
                let (key, value) = word.split_once('=').expect("key=value");
                match key {
                    "steps" => steps = value.parse().expect("steps"),
                    "seed" => seed = u32::from_str_radix(value, 16).expect("seed"),
                    "ctrl" => ctrl = value.parse().expect("ctrl"),
                    "fw" => field_weak = value == "1",
                    "angle" => angle_meas = value == "1",
                    "diag" => diag = value == "1",
                    "cruise" => cruise = value == "1",
                    "abc" => sel_abc = value.parse().expect("abc"),
                    other => panic!("unknown scenario key {other}"),
                }
            }
            assert!(current.is_none(), "nested scenario header");
            current = Some(Scenario {
                name,
                steps,
                seed,
                ctrl,
                field_weak,
                angle_meas,
                diag,
                cruise,
                sel_abc,
                expected: Vec::new(),
                initial: 0,
            });
        } else if line == "E" {
            let scenario = current.take().expect("scenario end without start");
            assert_eq!(
                scenario.expected.len(),
                scenario.steps,
                "{}: golden step count",
                scenario.name
            );
            scenarios.push(scenario);
        } else if let Some(hash) = line.strip_prefix("I ") {
            current
                .as_mut()
                .expect("initial hash outside scenario")
                .initial = u64::from_str_radix(hash, 16).expect("initial hash");
        } else if let Some(hash) = line.strip_prefix("S ") {
            current
                .as_mut()
                .expect("step hash outside scenario")
                .expected
                .push(u64::from_str_radix(hash, 16).expect("step hash"));
        } else if line.is_empty() {
            continue;
        } else {
            panic!("unexpected golden line: {line}");
        }
    }

    assert!(current.is_none(), "unterminated scenario");
    scenarios
}

/// xorshift32, identical to the oracle.
fn next_u32(state: &mut u32) -> u32 {
    let mut x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    x
}

fn centered(r: u32, span: u32) -> i16 {
    (r % span) as i32 as i16 - (span / 2) as i16
}

struct Fnv(u64);

impl Fnv {
    fn new() -> Self {
        Fnv(1_469_598_103_934_665_603)
    }

    fn bytes(mut self, bytes: &[u8]) -> Self {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(1_099_511_628_211);
        }
        self
    }

    fn u8(self, v: u8) -> Self {
        self.bytes(&[v])
    }

    fn i16(self, v: i16) -> Self {
        self.bytes(&v.to_le_bytes())
    }

    fn i32(self, v: i32) -> Self {
        self.bytes(&v.to_le_bytes())
    }
}

/// Field order and widths must match `hash_dw` in `tools/foc_oracle.c`.
fn hash_dw(dw: &Dw) -> Fnv {
    let mut h = Fnv::new();
    h = h.i16(dw.pi_clamp_fixdt_kh.resettable_delay_dstate);
    h = h.u8(dw.pi_clamp_fixdt_kh.ic_load);
    h = h.u8(dw.pi_clamp_fixdt_kh.unit_delay1_dstate as u8);
    h = h.i32(dw.pi_clamp_fixdt_l4.resettable_delay_dstate);
    h = h.u8(dw.pi_clamp_fixdt_l4.ic_load);
    h = h.u8(dw.pi_clamp_fixdt_l4.unit_delay1_dstate as u8);
    h = h.i32(dw.pi_clamp_fixdt_i.resettable_delay_dstate);
    h = h.u8(dw.pi_clamp_fixdt_i.ic_load);
    h = h.u8(dw.pi_clamp_fixdt_i.unit_delay1_dstate as u8);
    h = h.i32(dw.i_back_calc_fixdt_j.unit_delay_dstate);
    h = h.i32(dw.i_back_calc_fixdt_j.unit_delay_dstate_m);
    h = h.i32(dw.i_back_calc_fixdt1.unit_delay_dstate);
    h = h.i32(dw.i_back_calc_fixdt1.unit_delay_dstate_m);
    h = h.i32(dw.i_back_calc_fixdt_i.unit_delay_dstate);
    h = h.i32(dw.i_back_calc_fixdt_i.unit_delay_dstate_m);
    h = h.u8(dw.either_edge_i.unit_delay_dstate as u8);
    h = h.u8(dw.debounce_filter_k.either_edge_p.unit_delay_dstate as u8);
    h = h.i16(dw.debounce_filter_k.counter_e.unit_delay_dstate as i16);
    h = h.i16(dw.debounce_filter_k.counter_n1.unit_delay_dstate as i16);
    h = h.u8(dw.debounce_filter_k.unit_delay_dstate as u8);
    h = h.i32(dw.low_pass_filter_m.unit_delay1_dstate[0]);
    h = h.i32(dw.low_pass_filter_m.unit_delay1_dstate[1]);
    h = h.i16(dw.counter_e.unit_delay_dstate);
    h = h.i32(dw.divide1);
    h = h.i32(dw.unit_delay_dstate);
    h = h.i16(dw.gain4_e[0]);
    h = h.i16(dw.gain4_e[1]);
    h = h.i16(dw.gain4_e[2]);
    h = h.i16(dw.data_type_conversion[0]);
    h = h.i16(dw.data_type_conversion[1]);
    h = h.i16(dw.z_counter_raw_prev);
    h = h.i16(dw.merge);
    h = h.i16(dw.switch1);
    h = h.i16(dw.vd_max1);
    h = h.i16(dw.gain3);
    h = h.i16(dw.vq_max_m1);
    h = h.i16(dw.gain5);
    h = h.i16(dw.i_max);
    h = h.i16(dw.divide1_n);
    h = h.i16(dw.gain1);
    h = h.i16(dw.gain4);
    h = h.i16(dw.switch2_i);
    h = h.i16(dw.switch2_o);
    h = h.i16(dw.switch2_a);
    h = h.i16(dw.divide3);
    h = h.i16(dw.merge1);
    h = h.i16(dw.abs1);
    h = h.i16(dw.abs5_h);
    h = h.i16(dw.divide11);
    h = h.i16(dw.r_sin_m1);
    h = h.i16(dw.r_cos_m1);
    h = h.i16(dw.unit_delay3_dstate);
    h = h.i16(dw.unit_delay4_dstate);
    h = h.i16(dw.unit_delay2_dstate);
    h = h.i16(dw.unit_delay3_dstate_o);
    h = h.i16(dw.unit_delay5_dstate);
    h = h.i16(dw.unit_delay4_dstate_e);
    h = h.i16(dw.unit_delay4_dstate_eu);
    h = h.u8(dw.switch2_e as u8);
    h = h.u8(dw.unit_delay2_dstate_b as u8);
    h = h.u8(dw.if1_active_subsystem as u8);
    h = h.u8(dw.if2_active_subsystem as u8);
    h = h.u8(dw.if1_active_subsystem_j as u8);
    h = h.u8(dw.switch_case_active_subsystem as u8);
    h = h.u8(dw.if1_active_subsystem_a as u8);
    h = h.u8(dw.if1_active_subsystem_o as u8);
    h = h.u8(dw.switch_case_active_subsystem_d as u8);
    h = h.u8(dw.if2_active_subsystem_f as u8);
    h = h.u8(dw.if2_active_subsystem_a as u8);
    h = h.u8(dw.z_ctrl_mod);
    h = h.u8(dw.unit_delay3_dstate_fy);
    h = h.u8(dw.unit_delay1_dstate);
    h = h.u8(dw.unit_delay2_dstate_f);
    h = h.u8(dw.unit_delay_dstate_e);
    h = h.u8(dw.is_active_c1_bldc_controller);
    h = h.u8(dw.is_c1_bldc_controller);
    h = h.u8(dw.is_active);
    h = h.u8(dw.merge_p as u8);
    h = h.u8(dw.dz_cnt_trns_det as u8);
    h = h.u8(dw.unit_delay2_dstate_c as u8);
    h = h.u8(dw.unit_delay5_dstate_m as u8);
    h = h.u8(dw.unit_delay6_dstate as u8);
    h = h.u8(dw.unit_delay_dstate_b as u8);
    h = h.u8(dw.unit_delay1_dstate_n as u8);
    h = h.u8(dw.n_comm_deacv_mode as u8);
    h = h.u8(dw.dz_cnt_trns_det_mode as u8);
    h
}

fn hash_y(mut h: Fnv, y: &ExtY) -> Fnv {
    h = h.i16(y.dc_pha_a);
    h = h.i16(y.dc_pha_b);
    h = h.i16(y.dc_pha_c);
    h = h.u8(y.z_err_code);
    h = h.i16(y.n_mot);
    h = h.i16(y.a_elec_angle);
    h = h.i16(y.iq);
    h = h.i16(y.id);
    h
}

fn build_controller(scenario: &Scenario) -> Controller {
    let mut p = P::firmware(Wheel::Left);
    p.z_ctrl_typ_sel = scenario.ctrl;
    p.b_field_weak_ena = scenario.field_weak;
    p.b_angle_meas_ena = scenario.angle_meas;
    p.b_diag_ena = scenario.diag;
    p.b_cruise_ctrl_ena = scenario.cruise;
    p.n_cruise_mot_tgt = if scenario.cruise { 1600 } else { 0 };
    p.z_sel_pha_cur_meas_abc = scenario.sel_abc;

    let mut controller = Controller {
        p,
        dw: Dw::default(),
        u: ExtU::default(),
        y: Default::default(),
    };
    controller.initialize();
    controller
}

/// Inputs for one step, mirroring the oracle's derivation.
fn inputs(scenario: &Scenario, name: &str, step: usize, rng: &mut u32) -> ExtU {
    let mut u = ExtU::default();
    let r0 = next_u32(rng);
    let r1 = next_u32(rng);
    let r2 = next_u32(rng);

    if name == "idle" {
        return u;
    }

    if scenario.expected.is_empty() {
        unreachable!();
    }

    u.b_hall_a = 0;
    let structured = name.starts_with("baseline") || name == "angle-measured" || name == "cruise";
    if structured {
        let period = 1 + (scenario.seed % 9) as usize;
        let code = 1 + (step / period) % 6;
        u.b_hall_a = (code >> 2) as u8;
        u.b_hall_b = ((code >> 1) & 1) as u8;
        u.b_hall_c = (code & 1) as u8;
    } else {
        u.b_hall_a = (r0 & 1) as u8;
        u.b_hall_b = ((r0 >> 1) & 1) as u8;
        u.b_hall_c = ((r0 >> 2) & 1) as u8;
    }

    u.b_mot_ena = r1 % 100 < 85;
    u.z_ctrl_mod_req = ((r1 >> 8) % 4) as u8;
    u.r_inp_tgt = centered(r1 >> 12, 32001);
    u.i_pha_ab = centered(r2, 4001);
    u.i_pha_bc = centered(r2 >> 12, 4001);
    u.i_dc_link = centered(r0 >> 8, 3001);
    u.a_mech_angle = (r2 % 5760) as i16;
    u
}

#[test]
fn step_matches_c_model() {
    let scenarios = parse_golden();
    assert!(!scenarios.is_empty());

    for scenario in &scenarios {
        let mut controller = build_controller(scenario);
        let initial = hash_dw(&controller.dw).0;
        assert_eq!(
            initial, scenario.initial,
            "{}: state after initialize",
            scenario.name
        );

        let mut rng = scenario.seed;
        for (step, expected) in scenario.expected.iter().enumerate() {
            controller.u = inputs(scenario, &scenario.name, step, &mut rng);
            controller.step();

            let h = hash_y(hash_dw(&controller.dw), &controller.y);
            assert_eq!(
                h.0, *expected,
                "{}: step {step}\nstate {:#?}\noutput {:#?}",
                scenario.name, controller.dw, controller.y
            );
        }
    }
}

fn dump_state(step: isize, dw: &Dw, y: &ExtY) {
    print!("D {step}");
    macro_rules! d {
        ($name:literal, $value:expr) => {
            print!(" {}={}", $name, $value);
        };
    }
    d!(
        "pi_clamp_kh_reset",
        dw.pi_clamp_fixdt_kh.resettable_delay_dstate
    );
    d!("pi_clamp_kh_ic_load", dw.pi_clamp_fixdt_kh.ic_load);
    d!(
        "pi_clamp_kh_unit_delay1",
        dw.pi_clamp_fixdt_kh.unit_delay1_dstate as u8
    );
    d!(
        "pi_clamp_l4_reset",
        dw.pi_clamp_fixdt_l4.resettable_delay_dstate
    );
    d!("pi_clamp_l4_ic_load", dw.pi_clamp_fixdt_l4.ic_load);
    d!(
        "pi_clamp_l4_unit_delay1",
        dw.pi_clamp_fixdt_l4.unit_delay1_dstate as u8
    );
    d!(
        "pi_clamp_i_reset",
        dw.pi_clamp_fixdt_i.resettable_delay_dstate
    );
    d!("pi_clamp_i_ic_load", dw.pi_clamp_fixdt_i.ic_load);
    d!(
        "pi_clamp_i_unit_delay1",
        dw.pi_clamp_fixdt_i.unit_delay1_dstate as u8
    );
    d!("backcalc_j_delay", dw.i_back_calc_fixdt_j.unit_delay_dstate);
    d!(
        "backcalc_j_delay_m",
        dw.i_back_calc_fixdt_j.unit_delay_dstate_m
    );
    d!("backcalc1_delay", dw.i_back_calc_fixdt1.unit_delay_dstate);
    d!(
        "backcalc1_delay_m",
        dw.i_back_calc_fixdt1.unit_delay_dstate_m
    );
    d!("backcalc_i_delay", dw.i_back_calc_fixdt_i.unit_delay_dstate);
    d!(
        "backcalc_i_delay_m",
        dw.i_back_calc_fixdt_i.unit_delay_dstate_m
    );
    d!("either_edge_i", dw.either_edge_i.unit_delay_dstate as u8);
    d!(
        "debounce_edge",
        dw.debounce_filter_k.either_edge_p.unit_delay_dstate as u8
    );
    d!(
        "debounce_counter_e",
        dw.debounce_filter_k.counter_e.unit_delay_dstate as i16
    );
    d!(
        "debounce_counter_n1",
        dw.debounce_filter_k.counter_n1.unit_delay_dstate as i16
    );
    d!(
        "debounce_delay",
        dw.debounce_filter_k.unit_delay_dstate as u8
    );
    d!("low_pass_0", dw.low_pass_filter_m.unit_delay1_dstate[0]);
    d!("low_pass_1", dw.low_pass_filter_m.unit_delay1_dstate[1]);
    d!("counter_e_delay", dw.counter_e.unit_delay_dstate);
    d!("divide1", dw.divide1);
    d!("unit_delay_dstate", dw.unit_delay_dstate);
    d!("gain4_e0", dw.gain4_e[0]);
    d!("gain4_e1", dw.gain4_e[1]);
    d!("gain4_e2", dw.gain4_e[2]);
    d!("data_type_conversion0", dw.data_type_conversion[0]);
    d!("data_type_conversion1", dw.data_type_conversion[1]);
    d!("z_counter_raw_prev", dw.z_counter_raw_prev);
    d!("merge", dw.merge);
    d!("switch1", dw.switch1);
    d!("vd_max1", dw.vd_max1);
    d!("gain3", dw.gain3);
    d!("vq_max_m1", dw.vq_max_m1);
    d!("gain5", dw.gain5);
    d!("i_max", dw.i_max);
    d!("divide1_n", dw.divide1_n);
    d!("gain1", dw.gain1);
    d!("gain4", dw.gain4);
    d!("switch2_i", dw.switch2_i);
    d!("switch2_o", dw.switch2_o);
    d!("switch2_a", dw.switch2_a);
    d!("divide3", dw.divide3);
    d!("merge1", dw.merge1);
    d!("abs1", dw.abs1);
    d!("abs5_h", dw.abs5_h);
    d!("divide11", dw.divide11);
    d!("r_sin_m1", dw.r_sin_m1);
    d!("r_cos_m1", dw.r_cos_m1);
    d!("unit_delay3_dstate", dw.unit_delay3_dstate);
    d!("unit_delay4_dstate", dw.unit_delay4_dstate);
    d!("unit_delay2_dstate", dw.unit_delay2_dstate);
    d!("unit_delay3_dstate_o", dw.unit_delay3_dstate_o);
    d!("unit_delay5_dstate", dw.unit_delay5_dstate);
    d!("unit_delay4_dstate_e", dw.unit_delay4_dstate_e);
    d!("unit_delay4_dstate_eu", dw.unit_delay4_dstate_eu);
    d!("switch2_e", dw.switch2_e as u8);
    d!("unit_delay2_dstate_b", dw.unit_delay2_dstate_b as u8);
    d!("if1_active_subsystem", dw.if1_active_subsystem as u8);
    d!("if2_active_subsystem", dw.if2_active_subsystem as u8);
    d!("if1_active_subsystem_j", dw.if1_active_subsystem_j as u8);
    d!(
        "switch_case_active_subsystem",
        dw.switch_case_active_subsystem as u8
    );
    d!("if1_active_subsystem_a", dw.if1_active_subsystem_a as u8);
    d!("if1_active_subsystem_o", dw.if1_active_subsystem_o as u8);
    d!(
        "switch_case_active_subsystem_d",
        dw.switch_case_active_subsystem_d as u8
    );
    d!("if2_active_subsystem_f", dw.if2_active_subsystem_f as u8);
    d!("if2_active_subsystem_a", dw.if2_active_subsystem_a as u8);
    d!("z_ctrl_mod", dw.z_ctrl_mod);
    d!("unit_delay3_dstate_fy", dw.unit_delay3_dstate_fy);
    d!("unit_delay1_dstate", dw.unit_delay1_dstate);
    d!("unit_delay2_dstate_f", dw.unit_delay2_dstate_f);
    d!("unit_delay_dstate_e", dw.unit_delay_dstate_e);
    d!("is_active_c1", dw.is_active_c1_bldc_controller);
    d!("is_c1", dw.is_c1_bldc_controller);
    d!("is_active", dw.is_active);
    d!("merge_p", dw.merge_p as u8);
    d!("dz_cnt_trns_det", dw.dz_cnt_trns_det as u8);
    d!("unit_delay2_dstate_c", dw.unit_delay2_dstate_c as u8);
    d!("unit_delay5_dstate_m", dw.unit_delay5_dstate_m as u8);
    d!("unit_delay6_dstate", dw.unit_delay6_dstate as u8);
    d!("unit_delay_dstate_b", dw.unit_delay_dstate_b as u8);
    d!("unit_delay1_dstate_n", dw.unit_delay1_dstate_n as u8);
    d!("n_comm_deacv_mode", dw.n_comm_deacv_mode as u8);
    d!("dz_cnt_trns_det_mode", dw.dz_cnt_trns_det_mode as u8);
    d!("y_dc_pha_a", y.dc_pha_a);
    d!("y_dc_pha_b", y.dc_pha_b);
    d!("y_dc_pha_c", y.dc_pha_c);
    d!("y_z_err_code", y.z_err_code);
    d!("y_n_mot", y.n_mot);
    d!("y_a_elec_angle", y.a_elec_angle);
    d!("y_iq", y.iq);
    d!("y_id", y.id);
    println!();
}

#[test]
fn dump_scenario() {
    let Ok(spec) = std::env::var("FOC_DUMP") else {
        return;
    };
    let (name, steps) = spec.split_once(':').expect("name:steps");
    let steps: usize = steps.parse().expect("steps");
    let scenarios = parse_golden();
    let scenario = scenarios.iter().find(|s| s.name == name).expect("scenario");
    let mut controller = build_controller(scenario);
    dump_state(-1, &controller.dw, &controller.y);
    let mut rng = scenario.seed;
    for step in 0..steps.min(scenario.expected.len()) {
        controller.u = inputs(scenario, &scenario.name, step, &mut rng);
        controller.step();
        dump_state(step as isize, &controller.dw, &controller.y);
    }
}
