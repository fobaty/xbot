//! Reusable Simulink blocks from `xbot-fork/Src/BLDC_controller.c`.
//!
//! Every function is a line-for-line translation of the generated C helper of
//! the same name. The C code promotes `int16_T` operands to 32-bit `int`, so
//! the Rust port widens before arithmetic and truncates exactly where the C
//! assignment casts back. Signed temporaries wrap like the Cortex-M3 build.

/// `DW_Counter` (`<S13>/Counter`).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwCounter {
    pub unit_delay_dstate: i16,
}

/// `DW_Low_Pass_Filter` (`<S50>/Low_Pass_Filter`).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwLowPassFilter {
    pub unit_delay1_dstate: [i32; 2],
}

/// `DW_Counter_b` (`<S25>/Counter`, `<S24>/Counter`).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwCounterB {
    pub unit_delay_dstate: u16,
}

/// `DW_either_edge`.
#[derive(Clone, Copy, Default, Debug)]
pub struct DwEitherEdge {
    pub unit_delay_dstate: bool,
}

/// `DW_Debounce_Filter`.
#[derive(Clone, Copy, Default, Debug)]
pub struct DwDebounceFilter {
    pub either_edge_p: DwEitherEdge,
    pub counter_e: DwCounterB,
    pub counter_n1: DwCounterB,
    pub unit_delay_dstate: bool,
}

/// `DW_I_backCalc_fixdt`.
#[derive(Clone, Copy, Default, Debug)]
pub struct DwIBackCalc {
    pub unit_delay_dstate: i32,
    pub unit_delay_dstate_m: i32,
}

/// `DW_PI_clamp_fixdt` (32-bit integrator).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwPiClamp {
    pub resettable_delay_dstate: i32,
    pub ic_load: u8,
    pub unit_delay1_dstate: bool,
}

/// `DW_PI_clamp_fixdt_m` (speed loop, 32-bit integrator).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwPiClampM {
    pub resettable_delay_dstate: i32,
    pub ic_load: u8,
    pub unit_delay1_dstate: bool,
}

/// `DW_PI_clamp_fixdt_g` (torque loop, 16-bit integrator).
#[derive(Clone, Copy, Default, Debug)]
pub struct DwPiClampG {
    pub resettable_delay_dstate: i16,
    pub ic_load: u8,
    pub unit_delay1_dstate: bool,
}

/// `Counter_Init`.
pub fn counter_init(dw: &mut DwCounter, z_cnt_init: i16) {
    dw.unit_delay_dstate = z_cnt_init;
}

/// `Counter`.
pub fn counter(inc: i16, max: i16, rst: bool, dw: &mut DwCounter) -> i16 {
    let rst_0 = if rst { 0 } else { dw.unit_delay_dstate };
    let cnt = (i32::from(inc) + i32::from(rst_0)) as i16;
    dw.unit_delay_dstate = if cnt < max { cnt } else { max };
    cnt
}

/// `Low_Pass_Filter_Reset`.
pub fn low_pass_filter_reset(dw: &mut DwLowPassFilter) {
    dw.unit_delay1_dstate = [0, 0];
}

/// `Low_Pass_Filter`.
pub fn low_pass_filter(u: [i16; 2], coef: u16, y: &mut [i16; 2], dw: &mut DwLowPassFilter) {
    for k in 0..2 {
        let mut sum3 = i32::from(u[k])
            .wrapping_sub(dw.unit_delay1_dstate[k] >> 16)
            .clamp(-32768, 32767);

        sum3 = i32::from(coef)
            .wrapping_mul(sum3)
            .wrapping_add(dw.unit_delay1_dstate[k]);
        y[k] = (sum3 >> 16) as i16;
        dw.unit_delay1_dstate[k] = sum3;
    }
}

/// `Counter_b_Init`.
pub fn counter_b_init(dw: &mut DwCounterB, z_cnt_init: u16) {
    dw.unit_delay_dstate = z_cnt_init;
}

/// `Counter_n`.
pub fn counter_n(inc: u16, max: u16, rst: bool, dw: &mut DwCounterB) -> u16 {
    let rst_0 = if rst { 0 } else { dw.unit_delay_dstate };
    let cnt = u32::from(inc).wrapping_add(u32::from(rst_0)) as u16;
    dw.unit_delay_dstate = if cnt < max { cnt } else { max };
    cnt
}

/// `either_edge`.
pub fn either_edge(u: bool, dw: &mut DwEitherEdge) -> bool {
    let y = u != dw.unit_delay_dstate;
    dw.unit_delay_dstate = u;
    y
}

/// `Debounce_Filter_Init`.
pub fn debounce_filter_init(dw: &mut DwDebounceFilter) {
    counter_b_init(&mut dw.counter_n1, 0);
    counter_b_init(&mut dw.counter_e, 0);
}

/// `Debounce_Filter`.
pub fn debounce_filter(u: bool, t_acv: u16, t_deacv: u16, dw: &mut DwDebounceFilter) -> bool {
    let edge = either_edge(u, &mut dw.either_edge_p);
    let prev = dw.unit_delay_dstate;

    let y = if u && !prev {
        let sum1 = counter_n(1, t_acv, edge, &mut dw.counter_n1);
        (sum1 > t_acv) || prev
    } else if !u && prev {
        let sum1 = counter_n(1, t_deacv, edge, &mut dw.counter_e);
        (!(sum1 > t_deacv)) && prev
    } else {
        prev
    };

    dw.unit_delay_dstate = y;
    y
}

/// `I_backCalc_fixdt_Init`.
pub fn i_back_calc_init(dw: &mut DwIBackCalc, y_init: i32) {
    dw.unit_delay_dstate_m = y_init;
}

/// `I_backCalc_fixdt_Reset`.
pub fn i_back_calc_reset(dw: &mut DwIBackCalc, y_init: i32) {
    dw.unit_delay_dstate = 0;
    dw.unit_delay_dstate_m = y_init;
}

/// `I_backCalc_fixdt`.
pub fn i_back_calc(
    err: i16,
    i: u16,
    kb: u16,
    sat_max: i16,
    sat_min: i16,
    dw: &mut DwIBackCalc,
) -> i16 {
    let mut sum1 = i32::from(err).wrapping_mul(i32::from(i)) >> 4;
    if sum1 < 0 && dw.unit_delay_dstate < i32::MIN.wrapping_sub(sum1) {
        sum1 = i32::MIN;
    } else if sum1 > 0 && dw.unit_delay_dstate > i32::MAX.wrapping_sub(sum1) {
        sum1 = i32::MAX;
    } else {
        sum1 = sum1.wrapping_add(dw.unit_delay_dstate);
    }

    sum1 = sum1.wrapping_add(dw.unit_delay_dstate_m);
    let conv = (sum1 >> 12) as i16;

    let out = if conv > sat_max {
        sat_max
    } else if conv < sat_min {
        sat_min
    } else {
        conv
    };

    dw.unit_delay_dstate = i32::from(out.wrapping_sub(conv)).wrapping_mul(i32::from(kb));
    dw.unit_delay_dstate_m = sum1;
    out
}

/// `PI_clamp_fixdt_Init`.
pub fn pi_clamp_init(dw: &mut DwPiClamp) {
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt_Reset`.
pub fn pi_clamp_reset(dw: &mut DwPiClamp) {
    dw.unit_delay1_dstate = false;
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt` (32-bit integrator, 32-bit initial condition).
#[allow(clippy::too_many_arguments)]
pub fn pi_clamp(
    err: i16,
    p: u16,
    i: u16,
    init: i32,
    sat_max: i16,
    sat_min: i16,
    ext_lim_prot: i32,
    dw: &mut DwPiClamp,
) -> i16 {
    let mut q0 = i32::from(err).wrapping_mul(i32::from(i));
    if q0 < 0 && ext_lim_prot < i32::MIN.wrapping_sub(q0) {
        q0 = i32::MIN;
    } else if q0 > 0 && ext_lim_prot > i32::MAX.wrapping_sub(q0) {
        q0 = i32::MAX;
    } else {
        q0 = q0.wrapping_add(ext_lim_prot);
    }

    if dw.ic_load != 0 {
        dw.resettable_delay_dstate = init;
    }

    let tmp_switch = if dw.unit_delay1_dstate { 0 } else { q0 };
    let sum1 = tmp_switch.wrapping_add(dw.resettable_delay_dstate);

    let mut tmp = ((i32::from(err).wrapping_mul(i32::from(p))) >> 11).clamp(-32768, 32767);

    tmp = ((((sum1 >> 16) << 1).wrapping_add(tmp)) >> 1).clamp(-32768, 32767);

    let tmp16 = tmp as i16;
    let lower = tmp16 > sat_max;
    let upper = tmp16 < sat_min;

    let out = if lower {
        sat_max
    } else if upper {
        sat_min
    } else {
        tmp16
    };

    let sign_delta_u2 = if q0 < 0 { -1 } else { i32::from(q0 > 0) };
    let sign_delta_u3 = if tmp16 < 0 { -1 } else { i16::from(tmp16 > 0) };

    dw.unit_delay1_dstate = (sign_delta_u2 == i32::from(sign_delta_u3)) && (lower || upper);
    dw.ic_load = 0;
    dw.resettable_delay_dstate = sum1;
    out
}

/// `PI_clamp_fixdt_d_Init`.
pub fn pi_clamp_m_init(dw: &mut DwPiClampM) {
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt_b_Reset`.
pub fn pi_clamp_m_reset(dw: &mut DwPiClampM) {
    dw.unit_delay1_dstate = false;
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt_l` (speed loop, `int16_T` initial condition shifted to 32
/// bits).
#[allow(clippy::too_many_arguments)]
pub fn pi_clamp_m(
    err: i16,
    p: u16,
    i: u16,
    init: i16,
    sat_max: i16,
    sat_min: i16,
    ext_lim_prot: i32,
    dw: &mut DwPiClampM,
) -> i16 {
    let mut q0 = i32::from(err).wrapping_mul(i32::from(i));
    if q0 < 0 && ext_lim_prot < i32::MIN.wrapping_sub(q0) {
        q0 = i32::MIN;
    } else if q0 > 0 && ext_lim_prot > i32::MAX.wrapping_sub(q0) {
        q0 = i32::MAX;
    } else {
        q0 = q0.wrapping_add(ext_lim_prot);
    }

    if dw.ic_load != 0 {
        dw.resettable_delay_dstate = i32::from(init).wrapping_shl(16);
    }

    let tmp_switch = if dw.unit_delay1_dstate { 0 } else { q0 };
    let sum1 = tmp_switch.wrapping_add(dw.resettable_delay_dstate);

    let mut tmp = ((i32::from(err).wrapping_mul(i32::from(p))) >> 11).clamp(-32768, 32767);

    tmp = ((((sum1 >> 16) << 1).wrapping_add(tmp)) >> 1).clamp(-32768, 32767);

    let tmp16 = tmp as i16;
    let lower = tmp16 > sat_max;
    let upper = tmp16 < sat_min;

    let out = if lower {
        sat_max
    } else if upper {
        sat_min
    } else {
        tmp16
    };

    let sign_delta_u2 = if q0 < 0 { -1 } else { i32::from(q0 > 0) };
    let sign_delta_u3 = if tmp16 < 0 { -1 } else { i16::from(tmp16 > 0) };

    dw.unit_delay1_dstate = (sign_delta_u2 == i32::from(sign_delta_u3)) && (lower || upper);
    dw.ic_load = 0;
    dw.resettable_delay_dstate = sum1;
    out
}

/// `PI_clamp_fixdt_f_Init`.
pub fn pi_clamp_g_init(dw: &mut DwPiClampG) {
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt_g_Reset`.
pub fn pi_clamp_g_reset(dw: &mut DwPiClampG) {
    dw.unit_delay1_dstate = false;
    dw.ic_load = 1;
}

/// `PI_clamp_fixdt_k` (torque loop, 16-bit integrator).
#[allow(clippy::too_many_arguments)]
pub fn pi_clamp_g(
    err: i16,
    p: u16,
    i: u16,
    init: i16,
    sat_max: i16,
    sat_min: i16,
    ext_lim_prot: i32,
    dw: &mut DwPiClampG,
) -> i16 {
    let mut q0 = i32::from(err).wrapping_mul(i32::from(i));
    if q0 < 0 && ext_lim_prot < i32::MIN.wrapping_sub(q0) {
        q0 = i32::MIN;
    } else if q0 > 0 && ext_lim_prot > i32::MAX.wrapping_sub(q0) {
        q0 = i32::MAX;
    } else {
        q0 = q0.wrapping_add(ext_lim_prot);
    }

    if dw.ic_load != 0 {
        dw.resettable_delay_dstate = init;
    }

    let tmp_switch = if dw.unit_delay1_dstate {
        0
    } else {
        let bias: i32 = if q0 < 0 { 65535 } else { 0 };
        (bias.wrapping_add(q0) >> 16) as i16
    };

    let sum1 = (i32::from(tmp_switch) + i32::from(dw.resettable_delay_dstate)) as i16;

    let mut tmp = ((i32::from(err).wrapping_mul(i32::from(p))) >> 11).clamp(-32768, 32767);

    tmp = (((i32::from(sum1) << 1).wrapping_add(tmp)) >> 1).clamp(-32768, 32767);

    let tmp16 = tmp as i16;
    let lower = tmp16 > sat_max;
    let upper = tmp16 < sat_min;

    let out = if lower {
        sat_max
    } else if upper {
        sat_min
    } else {
        tmp16
    };

    let sign_delta_u2 = if q0 < 0 { -1 } else { i32::from(q0 > 0) };
    let sign_delta_u3 = if tmp16 < 0 { -1 } else { i16::from(tmp16 > 0) };

    dw.unit_delay1_dstate = (sign_delta_u2 == i32::from(sign_delta_u3)) && (lower || upper);
    dw.ic_load = 0;
    dw.resettable_delay_dstate = sum1;
    out
}
