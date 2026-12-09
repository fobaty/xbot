//! `BLDC_controller_step` and `BLDC_controller_initialize`, 1:1.
//!
//! Source of truth: `xbot-fork/Src/BLDC_controller.c` (Simulink Coder 8.13,
//! model `BLDC_controller` 1.1297). The translation keeps the generated
//! control flow exactly: the same sequential scratch variables, the same
//! entry/exit actions of the state charts, the same saturation order. The C
//! code promotes `int16_T` operands to 32-bit `int` before arithmetic and
//! truncates at explicit casts; this port widens and truncates at the same
//! points, so it is bit-exact rather than numerically similar.
//!
//! Golden vectors in `core/tests/foc_vectors.txt` are produced by compiling the
//! original C with `cc -O0 -fwrapv` and replaying the same inputs.

use crate::foc::blocks::{
    counter, counter_init, debounce_filter, debounce_filter_init, either_edge, i_back_calc,
    i_back_calc_init, i_back_calc_reset, low_pass_filter, low_pass_filter_reset, pi_clamp,
    pi_clamp_g, pi_clamp_g_init, pi_clamp_g_reset, pi_clamp_init, pi_clamp_m, pi_clamp_m_init,
    pi_clamp_m_reset, pi_clamp_reset, DwCounter, DwDebounceFilter, DwEitherEdge, DwIBackCalc,
    DwLowPassFilter, DwPiClamp, DwPiClampG, DwPiClampM,
};
use crate::foc::lut::{div_nde_s32_floor, plook_u8s16_evencka, plook_u8u16_evencka};
use crate::foc::params::{Wheel, P};
use crate::foc::tables::{
    IQ_MAX_SCA_M1_TABLE, R_COS_M1_TABLE, R_SIN3_PHA_A_M1_TABLE, R_SIN3_PHA_B_M1_TABLE,
    R_SIN3_PHA_C_M1_TABLE, R_SIN_M1_TABLE, VEC_HALL_TO_POS_VALUE, Z_COMMUT_MAP_M1_TABLE,
};

// Named constants for Chart '<S5>/F03_02_Control_Mode_Manager'.
const IN_ACTIVE: u8 = 1;
const IN_NO_ACTIVE_CHILD: u8 = 0;
const IN_OPEN: u8 = 2;
const IN_SPEED_MODE: u8 = 1;
const IN_TORQUE_MODE: u8 = 2;
const IN_VOLTAGE_MODE: u8 = 3;
const OPEN_MODE: u8 = 0;
const SPD_MODE: u8 = 2;
const TRQ_MODE: u8 = 3;
const VLT_MODE: u8 = 1;

/// Root inputs (`ExtU`).
#[derive(Clone, Copy, Default, Debug)]
pub struct ExtU {
    pub b_mot_ena: bool,
    pub z_ctrl_mod_req: u8,
    pub r_inp_tgt: i16,
    pub b_hall_a: u8,
    pub b_hall_b: u8,
    pub b_hall_c: u8,
    pub i_pha_ab: i16,
    pub i_pha_bc: i16,
    pub i_dc_link: i16,
    pub a_mech_angle: i16,
}

/// Root outputs (`ExtY`).
#[derive(Clone, Copy, Default, Debug)]
pub struct ExtY {
    pub dc_pha_a: i16,
    pub dc_pha_b: i16,
    pub dc_pha_c: i16,
    pub z_err_code: u8,
    pub n_mot: i16,
    pub a_elec_angle: i16,
    pub iq: i16,
    pub id: i16,
}

/// Observable states (`DW`), field order and names from the generated header.
#[derive(Clone, Copy, Default, Debug)]
pub struct Dw {
    pub pi_clamp_fixdt_kh: DwPiClampG,
    pub pi_clamp_fixdt_l4: DwPiClampM,
    pub pi_clamp_fixdt_i: DwPiClamp,
    pub i_back_calc_fixdt_j: DwIBackCalc,
    pub i_back_calc_fixdt1: DwIBackCalc,
    pub i_back_calc_fixdt_i: DwIBackCalc,
    pub either_edge_i: DwEitherEdge,
    pub debounce_filter_k: DwDebounceFilter,
    pub low_pass_filter_m: DwLowPassFilter,
    pub counter_e: DwCounter,
    pub divide1: i32,
    pub unit_delay_dstate: i32,
    pub gain4_e: [i16; 3],
    pub data_type_conversion: [i16; 2],
    pub z_counter_raw_prev: i16,
    pub merge: i16,
    pub switch1: i16,
    pub vd_max1: i16,
    pub gain3: i16,
    pub vq_max_m1: i16,
    pub gain5: i16,
    pub i_max: i16,
    pub divide1_n: i16,
    pub gain1: i16,
    pub gain4: i16,
    pub switch2_i: i16,
    pub switch2_o: i16,
    pub switch2_a: i16,
    pub divide3: i16,
    pub merge1: i16,
    pub abs1: i16,
    pub abs5_h: i16,
    pub divide11: i16,
    pub r_sin_m1: i16,
    pub r_cos_m1: i16,
    pub unit_delay3_dstate: i16,
    pub unit_delay4_dstate: i16,
    pub unit_delay2_dstate: i16,
    pub unit_delay3_dstate_o: i16,
    pub unit_delay5_dstate: i16,
    pub unit_delay4_dstate_e: i16,
    pub unit_delay4_dstate_eu: i16,
    pub switch2_e: i8,
    pub unit_delay2_dstate_b: i8,
    pub if1_active_subsystem: i8,
    pub if2_active_subsystem: i8,
    pub if1_active_subsystem_j: i8,
    pub switch_case_active_subsystem: i8,
    pub if1_active_subsystem_a: i8,
    pub if1_active_subsystem_o: i8,
    pub switch_case_active_subsystem_d: i8,
    pub if2_active_subsystem_f: i8,
    pub if2_active_subsystem_a: i8,
    pub z_ctrl_mod: u8,
    pub unit_delay3_dstate_fy: u8,
    pub unit_delay1_dstate: u8,
    pub unit_delay2_dstate_f: u8,
    pub unit_delay_dstate_e: u8,
    pub is_active_c1_bldc_controller: u8,
    pub is_c1_bldc_controller: u8,
    pub is_active: u8,
    pub merge_p: bool,
    pub dz_cnt_trns_det: bool,
    pub unit_delay2_dstate_c: bool,
    pub unit_delay5_dstate_m: bool,
    pub unit_delay6_dstate: bool,
    pub unit_delay_dstate_b: bool,
    pub unit_delay1_dstate_n: bool,
    pub n_comm_deacv_mode: bool,
    pub dz_cnt_trns_det_mode: bool,
}

/// One motor controller instance (`RT_MODEL` + `P` + `DW` + `ExtU` + `ExtY`).
pub struct Controller {
    pub p: P,
    pub dw: Dw,
    pub u: ExtU,
    pub y: ExtY,
}

/// `(int16_T)((x & 134217728) != 0 ? x | -134217728 : x & 134217727)`: sign
/// extension of the fixdt(1,28,12) rate-limiter accumulator.
#[inline]
fn fix28(x: i32) -> i32 {
    if x & 134_217_728 != 0 {
        x | -134_217_728
    } else {
        x & 134_217_727
    }
}

#[inline]
fn abs_i16(x: i16) -> i16 {
    if x < 0 {
        x.wrapping_neg()
    } else {
        x
    }
}

impl Controller {
    pub fn new(wheel: Wheel) -> Self {
        let mut controller = Controller {
            p: P::firmware(wheel),
            dw: Dw::default(),
            u: ExtU::default(),
            y: ExtY::default(),
        };
        controller.initialize();
        controller
    }

    /// `BLDC_controller_initialize`.
    pub fn initialize(&mut self) {
        let p = &self.p;
        let dw = &mut self.dw;

        // Start for If / SwitchCase subsystems.
        dw.if1_active_subsystem = -1;
        dw.if2_active_subsystem_a = -1;
        dw.if2_active_subsystem_f = -1;
        dw.if1_active_subsystem_o = -1;
        dw.switch_case_active_subsystem_d = -1;
        dw.if1_active_subsystem_j = -1;
        dw.switch_case_active_subsystem = -1;
        dw.if1_active_subsystem_a = -1;
        dw.if2_active_subsystem = -1;

        // SystemInitialize.
        dw.unit_delay3_dstate = p.z_max_cnt_rst;
        dw.unit_delay2_dstate_c = true;
        dw.z_counter_raw_prev = p.z_max_cnt_rst;
        counter_init(&mut dw.counter_e, p.z_max_cnt_rst);
        debounce_filter_init(&mut dw.debounce_filter_k);
        dw.unit_delay_dstate_b = true;
        i_back_calc_init(&mut dw.i_back_calc_fixdt_i, 65_536_000);
        i_back_calc_init(&mut dw.i_back_calc_fixdt1, 65_536_000);
        i_back_calc_init(&mut dw.i_back_calc_fixdt_j, 58_982_400);
        dw.vd_max1 = 14400;
        dw.gain3 = -14400;
        dw.vq_max_m1 = 14400;
        dw.gain5 = -14400;
        dw.i_max = 12000;
        dw.gain4 = -12000;
        dw.divide1_n = 12000;
        dw.gain1 = -12000;
        pi_clamp_m_init(&mut dw.pi_clamp_fixdt_l4);
        pi_clamp_g_init(&mut dw.pi_clamp_fixdt_kh);
        pi_clamp_init(&mut dw.pi_clamp_fixdt_i);
    }

    /// `BLDC_controller_step`.
    pub fn step(&mut self) {
        let p = &self.p;
        let dw = &mut self.dw;
        let u = &self.u;
        let y = &mut self.y;

        // Scratch variables, same types and names as the generated function.
        let mut rtb_logical_operator: bool;
        let mut rtb_sum2_h: i8;
        let mut rtb_relational_operator4_d: bool;

        let mut rtb_a_elec_angle_xa_g: u8;
        let rtb_logical_operator1_j: bool;
        let rtb_logical_operator2_p: bool;
        let mut rtb_relational_operator1_mv: bool;
        let mut rtb_switch1_l: i16;
        let mut rtb_saturation: i16;
        let mut rtb_saturation1: i16;
        let mut rtb_sum1_jt: i32;
        let mut rtb_merge_m: i16;
        let mut rtb_merge1: i16;
        let mut rtb_divide14_e: u16;
        let rtb_divide1_f: u16;
        let mut rtb_tmp_signal_conversion_at_low_pa: [i16; 2] = [0; 2];
        let mut rtb_switch1: i32;
        let mut rtb_sum1: i32;
        let mut rtb_gain3: i32;
        let mut sum: u8;
        let mut switch2: i16;

        let mut data_type_conversion2: i16;
        let mut tmp: [i16; 4] = [0; 4];
        let mut unit_delay3: i8;

        // Sum: '<S11>/Sum'
        sum = (u.b_hall_a << 2)
            .wrapping_add(u.b_hall_b << 1)
            .wrapping_add(u.b_hall_c);

        // Logic: '<S10>/Logical Operator'
        rtb_logical_operator = ((u.b_hall_a != 0)
            ^ (u.b_hall_b != 0)
            ^ (u.b_hall_c != 0)
            ^ (dw.unit_delay3_dstate_fy != 0)
            ^ (dw.unit_delay1_dstate != 0))
            ^ (dw.unit_delay2_dstate_f != 0);

        // If: '<S13>/If2'
        if rtb_logical_operator {
            // UnitDelay: '<S12>/UnitDelay3'
            unit_delay3 = dw.switch2_e;

            // Sum: '<S12>/Sum2'
            rtb_sum2_h = i8::wrapping_sub(
                VEC_HALL_TO_POS_VALUE[usize::from(sum)],
                dw.unit_delay2_dstate_b,
            );

            // Switch: '<S12>/Switch2'
            dw.switch2_e = if rtb_sum2_h == 1 || rtb_sum2_h == -5 {
                1
            } else {
                -1
            };

            // Update for UnitDelay: '<S12>/UnitDelay2'
            dw.unit_delay2_dstate_b = VEC_HALL_TO_POS_VALUE[usize::from(sum)];

            // Raw_Motor_Speed_Estimation
            dw.z_counter_raw_prev = dw.unit_delay3_dstate;
            switch2 = i16::wrapping_sub(dw.z_counter_raw_prev, dw.unit_delay4_dstate);
            rtb_switch1_l = abs_i16(switch2);

            // Relay: '<S17>/dz_cntTrnsDet'
            if rtb_switch1_l >= p.dz_cnt_trns_det_hi {
                dw.dz_cnt_trns_det_mode = true;
            } else if rtb_switch1_l <= p.dz_cnt_trns_det_lo {
                dw.dz_cnt_trns_det_mode = false;
            }
            dw.dz_cnt_trns_det = dw.dz_cnt_trns_det_mode;

            rtb_relational_operator4_d = dw.switch2_e != unit_delay3;

            // Switch: '<S17>/Switch3'
            if rtb_relational_operator4_d && dw.unit_delay1_dstate_n {
                rtb_switch1_l = 0;
            } else if rtb_relational_operator4_d {
                rtb_switch1_l = dw.unit_delay4_dstate_e;
            } else if dw.dz_cnt_trns_det {
                rtb_switch1_l = crate::foc::lut::arm_div_i32(
                    i32::from(p.cf_speed_coef) << 4,
                    i32::from(dw.z_counter_raw_prev),
                ) as i16;
            } else {
                let numerator = ((i32::from(p.cf_speed_coef) << 2) as u16 as i32) << 4;
                let denominator = (i32::from(dw.unit_delay2_dstate)
                    .wrapping_add(i32::from(dw.unit_delay3_dstate_o))
                    .wrapping_add(i32::from(dw.unit_delay5_dstate))
                    .wrapping_add(i32::from(dw.z_counter_raw_prev)))
                    as i16;
                rtb_switch1_l =
                    crate::foc::lut::arm_div_i32(numerator, i32::from(denominator)) as i16;
            }

            // Product: '<S17>/Divide11'
            dw.divide11 = i16::wrapping_mul(rtb_switch1_l, i16::from(dw.switch2_e));

            // UnitDelay updates.
            dw.unit_delay4_dstate = dw.z_counter_raw_prev;
            dw.unit_delay2_dstate = dw.unit_delay3_dstate_o;
            dw.unit_delay3_dstate_o = dw.unit_delay5_dstate;
            dw.unit_delay5_dstate = dw.z_counter_raw_prev;
            dw.unit_delay1_dstate_n = rtb_relational_operator4_d;
        }

        // Outputs for '<S13>/Counter'
        rtb_switch1_l = counter(1, p.z_max_cnt_rst, rtb_logical_operator, &mut dw.counter_e);

        // Switch: '<S13>/Switch2'
        switch2 = if rtb_switch1_l > p.z_max_cnt_rst {
            0
        } else {
            dw.divide11
        };

        let abs5: i16 = abs_i16(switch2);

        // Relay: '<S13>/n_commDeacv'
        if abs5 >= p.n_comm_deacv_hi {
            dw.n_comm_deacv_mode = true;
        } else if abs5 <= p.n_comm_acv_lo {
            dw.n_comm_deacv_mode = false;
        }

        // Logic: '<S13>/Logical Operator3'
        rtb_logical_operator = p.b_angle_meas_ena || (dw.n_comm_deacv_mode && !dw.dz_cnt_trns_det);

        // UnitDelay: '<S2>/UnitDelay2', '<S2>/UnitDelay5'
        rtb_relational_operator4_d = dw.unit_delay2_dstate_c;
        let rtb_unit_delay5_e: bool = dw.unit_delay5_dstate_m;

        // DataTypeConversion: '<S1>/Data Type Conversion2'
        data_type_conversion2 = (i32::from(u.r_inp_tgt) << 4) as i16;

        // Saturate: '<S1>/Saturation'
        rtb_gain3 = i32::from(u.i_pha_ab) << 4;
        rtb_saturation = rtb_gain3.clamp(-27200, 27200) as i16;

        // Saturate: '<S1>/Saturation1'
        rtb_gain3 = i32::from(u.i_pha_bc) << 4;
        rtb_saturation1 = rtb_gain3.clamp(-27200, 27200) as i16;

        // If: '<S3>/If1'
        if !p.b_angle_meas_ena {
            // F01_05_Electrical_Angle_Estimation
            if rtb_logical_operator {
                rtb_merge_m = rtb_switch1_l;
                if !(rtb_merge_m < dw.z_counter_raw_prev) {
                    rtb_merge_m = dw.z_counter_raw_prev;
                }

                rtb_sum2_h = if dw.switch2_e == 1 {
                    VEC_HALL_TO_POS_VALUE[usize::from(sum)]
                } else {
                    VEC_HALL_TO_POS_VALUE[usize::from(sum)].wrapping_add(1)
                };

                let scaled = crate::foc::lut::arm_div_i32(
                    i32::from(rtb_merge_m) << 14,
                    i32::from(dw.z_counter_raw_prev),
                ) as i16;
                let product = i32::from(scaled).wrapping_mul(i32::from(dw.switch2_e));
                rtb_merge_m = (product.wrapping_add(i32::from(rtb_sum2_h) << 14) >> 2) as i16;
            } else {
                rtb_sum2_h = if dw.switch2_e == 1 {
                    VEC_HALL_TO_POS_VALUE[usize::from(sum)]
                } else {
                    VEC_HALL_TO_POS_VALUE[usize::from(sum)].wrapping_add(1)
                };
                rtb_merge_m = (i32::from(rtb_sum2_h) << 12) as i16;
            }

            if !(rtb_merge_m > 0) {
                rtb_merge_m = 0;
            }
            rtb_merge_m = ((15 * i32::from(rtb_merge_m)) >> 4) as i16;
        } else {
            // F01_06_Electrical_Angle_Measurement
            rtb_sum1_jt = i32::from(u.a_mech_angle)
                .wrapping_mul(i32::from(p.n_pole_pairs))
                .wrapping_sub(480);
            let quotient = div_nde_s32_floor(rtb_sum1_jt, 5760) as i16;
            let scaled = (i32::from(quotient).wrapping_mul(360)) as i16;
            let inner = i32::from(scaled) << 4;
            let wrapped = rtb_sum1_jt.wrapping_sub(inner) as i16;
            rtb_merge_m = (i32::from(wrapped) << 2) as i16;
        }

        // If: '<S7>/If1'
        rtb_sum2_h = dw.if1_active_subsystem;
        unit_delay3 = -1;
        if p.z_ctrl_typ_sel == 2 {
            unit_delay3 = 0;
        }
        dw.if1_active_subsystem = unit_delay3;
        if rtb_sum2_h != unit_delay3 && rtb_sum2_h == 0 {
            if dw.if2_active_subsystem_a == 0 {
                dw.data_type_conversion[0] = 0;
                dw.abs5_h = 0;
                dw.data_type_conversion[1] = 0;
            }
            dw.if2_active_subsystem_a = -1;
            dw.r_sin_m1 = 0;
            dw.r_cos_m1 = 0;
            dw.data_type_conversion[0] = 0;
            dw.data_type_conversion[1] = 0;
            dw.abs5_h = 0;
        }

        if unit_delay3 == 0 {
            // Clarke_Park_Transform_Forward
            if p.z_sel_pha_cur_meas_abc == 0 {
                rtb_gain3 = 18919 * i32::from(rtb_saturation);
                rtb_sum1_jt = 18919 * i32::from(rtb_saturation1);
                rtb_gain3 = (((if rtb_gain3 < 0 { 32767 } else { 0 }) + rtb_gain3) >> 15)
                    + (((if rtb_sum1_jt < 0 { 16383 } else { 0 }) + rtb_sum1_jt) >> 14);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_merge1 = rtb_gain3 as i16;
            } else if p.z_sel_pha_cur_meas_abc == 1 {
                rtb_gain3 = i32::from(rtb_saturation) - i32::from(rtb_saturation1);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_gain3 = rtb_gain3.wrapping_mul(18919);
                rtb_merge1 = (((if rtb_gain3 < 0 { 32767 } else { 0 }) + rtb_gain3) >> 15) as i16;

                rtb_gain3 = -i32::from(rtb_saturation) - i32::from(rtb_saturation1);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_saturation = rtb_gain3 as i16;
            } else {
                rtb_gain3 = 18919 * i32::from(rtb_saturation);
                rtb_sum1_jt = 18919 * i32::from(rtb_saturation1);
                rtb_gain3 = -(((if rtb_gain3 < 0 { 32767 } else { 0 }) + rtb_gain3) >> 15)
                    - (((if rtb_sum1_jt < 0 { 16383 } else { 0 }) + rtb_sum1_jt) >> 14);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_merge1 = rtb_gain3 as i16;
            }

            rtb_a_elec_angle_xa_g = plook_u8s16_evencka(rtb_merge_m, 0, 128, 180);
            dw.r_sin_m1 = R_SIN_M1_TABLE[usize::from(rtb_a_elec_angle_xa_g)];
            dw.r_cos_m1 = R_COS_M1_TABLE[usize::from(rtb_a_elec_angle_xa_g)];

            // If: '<S45>/If2'
            rtb_sum2_h = dw.if2_active_subsystem_a;
            unit_delay3 = -1;
            if u.b_mot_ena {
                unit_delay3 = 0;
            }
            dw.if2_active_subsystem_a = unit_delay3;
            if rtb_sum2_h != unit_delay3 && rtb_sum2_h == 0 {
                dw.data_type_conversion[0] = 0;
                dw.abs5_h = 0;
                dw.data_type_conversion[1] = 0;
            }

            if unit_delay3 == 0 {
                if 0 != rtb_sum2_h {
                    low_pass_filter_reset(&mut dw.low_pass_filter_m);
                }

                rtb_gain3 = ((i32::from(rtb_merge1).wrapping_mul(i32::from(dw.r_cos_m1)) >> 14)
                    as i16 as i32)
                    - ((i32::from(rtb_saturation).wrapping_mul(i32::from(dw.r_sin_m1)) >> 14) as i16
                        as i32);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_tmp_signal_conversion_at_low_pa[0] = rtb_gain3 as i16;

                rtb_gain3 = ((i32::from(rtb_saturation).wrapping_mul(i32::from(dw.r_cos_m1)) >> 14)
                    as i16 as i32)
                    + ((i32::from(rtb_merge1).wrapping_mul(i32::from(dw.r_sin_m1)) >> 14) as i16
                        as i32);
                rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
                rtb_tmp_signal_conversion_at_low_pa[1] = rtb_gain3 as i16;

                low_pass_filter(
                    rtb_tmp_signal_conversion_at_low_pa,
                    p.cf_curr_filt,
                    &mut dw.data_type_conversion,
                    &mut dw.low_pass_filter_m,
                );

                dw.abs5_h = if dw.data_type_conversion[0] < 0 {
                    dw.data_type_conversion[0].wrapping_neg()
                } else {
                    dw.data_type_conversion[0]
                };
            }
        }

        // Chart: '<S1>/Task_Scheduler'
        if dw.unit_delay2_dstate_c {
            // F02_Diagnostics
            if p.b_diag_ena {
                if (dw.unit_delay_dstate_e & 4) != 0 {
                    rtb_relational_operator1_mv = true;
                } else {
                    rtb_saturation1 = if dw.unit_delay4_dstate_eu < 0 {
                        dw.unit_delay4_dstate_eu.wrapping_neg()
                    } else {
                        dw.unit_delay4_dstate_eu
                    };
                    rtb_relational_operator1_mv = u.b_mot_ena
                        && (abs5 < p.n_std_still_det)
                        && (rtb_saturation1 > p.r_err_inp_tgt_thres);
                }

                rtb_a_elec_angle_xa_g = (((sum == 7) as u32) << 1)
                    .wrapping_add((sum == 0) as u32)
                    .wrapping_add((rtb_relational_operator1_mv as u32) << 2)
                    as u8;

                dw.merge_p = debounce_filter(
                    rtb_a_elec_angle_xa_g != 0,
                    p.t_err_qual,
                    p.t_err_dequal,
                    &mut dw.debounce_filter_k,
                );
                rtb_relational_operator1_mv = either_edge(dw.merge_p, &mut dw.either_edge_i);

                if rtb_relational_operator1_mv {
                    y.z_err_code = rtb_a_elec_angle_xa_g;
                } else {
                    y.z_err_code = dw.unit_delay_dstate_e;
                }
                dw.unit_delay_dstate_e = y.z_err_code;
            }

            // F03_Control_Mode_Manager
            rtb_relational_operator1_mv = dw.merge_p || !u.b_mot_ena || u.z_ctrl_mod_req == 0;
            rtb_logical_operator1_j = u.z_ctrl_mod_req == 2 || p.b_cruise_ctrl_ena;
            rtb_logical_operator2_p = u.z_ctrl_mod_req == 3 && !p.b_cruise_ctrl_ena;

            // Chart: '<S5>/F03_02_Control_Mode_Manager'
            if dw.is_active_c1_bldc_controller == 0 {
                dw.is_active_c1_bldc_controller = 1;
                dw.is_c1_bldc_controller = IN_OPEN;
                dw.z_ctrl_mod = OPEN_MODE;
            } else if dw.is_c1_bldc_controller == IN_ACTIVE {
                if rtb_relational_operator1_mv {
                    dw.is_active = IN_NO_ACTIVE_CHILD;
                    dw.is_c1_bldc_controller = IN_OPEN;
                    dw.z_ctrl_mod = OPEN_MODE;
                } else {
                    match dw.is_active {
                        IN_SPEED_MODE => {
                            dw.z_ctrl_mod = SPD_MODE;
                            if !rtb_logical_operator1_j {
                                dw.is_active = IN_NO_ACTIVE_CHILD;
                                if rtb_logical_operator2_p {
                                    dw.is_active = IN_TORQUE_MODE;
                                    dw.z_ctrl_mod = TRQ_MODE;
                                } else {
                                    dw.is_active = IN_VOLTAGE_MODE;
                                    dw.z_ctrl_mod = VLT_MODE;
                                }
                            }
                        }
                        IN_TORQUE_MODE => {
                            dw.z_ctrl_mod = TRQ_MODE;
                            if !rtb_logical_operator2_p {
                                dw.is_active = IN_NO_ACTIVE_CHILD;
                                if rtb_logical_operator1_j {
                                    dw.is_active = IN_SPEED_MODE;
                                    dw.z_ctrl_mod = SPD_MODE;
                                } else {
                                    dw.is_active = IN_VOLTAGE_MODE;
                                    dw.z_ctrl_mod = VLT_MODE;
                                }
                            }
                        }
                        _ => {
                            dw.z_ctrl_mod = VLT_MODE;
                            if rtb_logical_operator2_p || rtb_logical_operator1_j {
                                dw.is_active = IN_NO_ACTIVE_CHILD;
                                if rtb_logical_operator2_p {
                                    dw.is_active = IN_TORQUE_MODE;
                                    dw.z_ctrl_mod = TRQ_MODE;
                                } else if rtb_logical_operator1_j {
                                    dw.is_active = IN_SPEED_MODE;
                                    dw.z_ctrl_mod = SPD_MODE;
                                } else {
                                    dw.is_active = IN_VOLTAGE_MODE;
                                    dw.z_ctrl_mod = VLT_MODE;
                                }
                            }
                        }
                    }
                }
            } else {
                dw.z_ctrl_mod = OPEN_MODE;
                if !rtb_relational_operator1_mv
                    && (u.z_ctrl_mod_req == 1 || rtb_logical_operator1_j || rtb_logical_operator2_p)
                {
                    dw.is_c1_bldc_controller = IN_ACTIVE;
                    if rtb_logical_operator2_p {
                        dw.is_active = IN_TORQUE_MODE;
                        dw.z_ctrl_mod = TRQ_MODE;
                    } else if rtb_logical_operator1_j {
                        dw.is_active = IN_SPEED_MODE;
                        dw.z_ctrl_mod = SPD_MODE;
                    } else {
                        dw.is_active = IN_VOLTAGE_MODE;
                        dw.z_ctrl_mod = VLT_MODE;
                    }
                }
            }

            // If: '<S33>/If1'
            if p.z_ctrl_typ_sel == 2 {
                tmp[0] = 0;
                tmp[1] = p.vd_max;
                tmp[2] = p.n_max;
                tmp[3] = p.i_max;

                data_type_conversion2 = data_type_conversion2.clamp(-16000, 16000);

                rtb_saturation = (((u32::from(tmp[usize::from(u.z_ctrl_mod_req)] as u16) << 5)
                    / 125)
                    .wrapping_mul(data_type_conversion2 as u32)
                    >> 12) as i16;
            } else {
                rtb_saturation = data_type_conversion2.clamp(-16000, 16000);
            }

            // If: '<S33>/If2'
            rtb_sum2_h = dw.if2_active_subsystem_f;
            unit_delay3 = if dw.z_ctrl_mod == 0 { 0 } else { 1 };
            dw.if2_active_subsystem_f = unit_delay3;
            match unit_delay3 {
                0 => {
                    if unit_delay3 != rtb_sum2_h {
                        dw.unit_delay_dstate_b = true;
                        dw.unit_delay_dstate = 0;
                    }

                    rtb_gain3 = i32::from(dw.unit_delay4_dstate_eu) << 12;
                    rtb_sum1_jt = fix28(rtb_gain3);

                    rtb_relational_operator1_mv = dw.unit_delay_dstate_b;
                    dw.unit_delay_dstate_b = false;

                    rtb_switch1 = if rtb_relational_operator1_mv {
                        rtb_sum1_jt
                    } else {
                        dw.unit_delay_dstate
                    };

                    rtb_gain3 = -rtb_switch1;
                    rtb_sum1 = fix28(rtb_gain3);

                    if rtb_sum1 > p.d_v_open_rate {
                        rtb_sum1 = p.d_v_open_rate;
                    } else {
                        rtb_gain3 = -p.d_v_open_rate;
                        rtb_gain3 = fix28(rtb_gain3);
                        if rtb_sum1 < rtb_gain3 {
                            rtb_sum1 = rtb_gain3;
                        }
                    }

                    rtb_gain3 = rtb_sum1.wrapping_add(rtb_switch1);
                    rtb_switch1 = fix28(rtb_gain3);

                    dw.unit_delay_dstate = if rtb_relational_operator1_mv {
                        rtb_sum1_jt
                    } else {
                        rtb_switch1
                    };

                    dw.merge1 = (rtb_switch1 >> 12) as i16;
                }
                1 => {
                    dw.merge1 = rtb_saturation;
                }
                _ => {}
            }

            dw.abs1 = abs_i16(dw.merge1);
        } else if dw.unit_delay5_dstate_m {
            // F04_Field_Weakening
            if p.b_field_weak_ena {
                if data_type_conversion2 < 0 {
                    data_type_conversion2 = data_type_conversion2.wrapping_neg();
                }

                if data_type_conversion2 > p.r_field_weak_hi {
                    data_type_conversion2 = p.r_field_weak_hi;
                } else if data_type_conversion2 < p.r_field_weak_lo {
                    data_type_conversion2 = p.r_field_weak_lo;
                }

                rtb_divide14_e =
                    ((((i16::wrapping_sub(data_type_conversion2, p.r_field_weak_lo)) as i32) << 15)
                        / i32::from(p.r_field_weak_hi.wrapping_sub(p.r_field_weak_lo)))
                        as u16;

                rtb_saturation = if abs5 > p.n_field_weak_auth_hi {
                    p.n_field_weak_auth_hi
                } else if abs5 < p.n_field_weak_auth_lo {
                    p.n_field_weak_auth_lo
                } else {
                    abs5
                };

                rtb_divide1_f =
                    ((((i16::wrapping_sub(rtb_saturation, p.n_field_weak_auth_lo)) as i32) << 15)
                        / i32::from(p.n_field_weak_auth_hi.wrapping_sub(p.n_field_weak_auth_lo)))
                        as u16;

                if rtb_divide14_e < rtb_divide1_f {
                    if !(rtb_divide14_e > rtb_divide1_f) {
                        rtb_divide14_e = rtb_divide1_f;
                    }
                } else if rtb_divide1_f < rtb_divide14_e {
                    rtb_divide14_e = rtb_divide1_f;
                }

                rtb_saturation1 = if p.z_ctrl_typ_sel == 2 {
                    p.id_field_weak_max
                } else {
                    p.a_pha_adv_max
                };

                dw.divide3 = ((i32::from(rtb_saturation1).wrapping_mul(i32::from(rtb_divide14_e)))
                    >> 15) as i16;
            }

            // F05/Motor_Limitations
            rtb_sum2_h = dw.if1_active_subsystem_o;
            unit_delay3 = -1;
            if p.z_ctrl_typ_sel == 2 {
                unit_delay3 = 0;
            }
            dw.if1_active_subsystem_o = unit_delay3;
            if rtb_sum2_h != unit_delay3 && rtb_sum2_h == 0 {
                dw.switch_case_active_subsystem_d = -1;
            }

            if unit_delay3 == 0 {
                dw.vd_max1 = p.vd_max;
                dw.gain3 = dw.vd_max1.wrapping_neg();

                rtb_saturation1 = abs_i16(dw.switch1);
                dw.vq_max_m1 = p.vq_max_m1[usize::from(plook_u8s16_evencka(
                    rtb_saturation1,
                    p.vq_max_xa[0],
                    p.vq_max_xa[1].wrapping_sub(p.vq_max_xa[0]) as u16,
                    45,
                ))];

                dw.gain5 = dw.vq_max_m1.wrapping_neg();
                dw.i_max = p.i_max;

                rtb_gain3 = i32::from(dw.divide3) << 16;
                rtb_gain3 = if rtb_gain3 == i32::MIN && dw.i_max == -1 {
                    i32::MAX
                } else {
                    crate::foc::lut::arm_div_i32(rtb_gain3, i32::from(dw.i_max))
                };
                rtb_gain3 = rtb_gain3.clamp(0, 65535);

                dw.divide1_n = ((i32::from(
                    IQ_MAX_SCA_M1_TABLE
                        [usize::from(plook_u8u16_evencka(rtb_gain3 as u16, 0, 1311, 49))],
                )
                .wrapping_mul(i32::from(dw.i_max)))
                    >> 16) as i16;

                dw.gain1 = dw.divide1_n.wrapping_neg();

                rtb_sum2_h = dw.switch_case_active_subsystem_d;
                unit_delay3 = -1;
                match dw.z_ctrl_mod {
                    1 => unit_delay3 = 0,
                    2 => unit_delay3 = 1,
                    3 => unit_delay3 = 2,
                    _ => {}
                }
                dw.switch_case_active_subsystem_d = unit_delay3;

                match unit_delay3 {
                    0 => {
                        if unit_delay3 != rtb_sum2_h {
                            i_back_calc_reset(&mut dw.i_back_calc_fixdt_i, 65_536_000);
                            i_back_calc_reset(&mut dw.i_back_calc_fixdt1, 65_536_000);
                        }
                        dw.switch2_a = i_back_calc(
                            dw.divide1_n.wrapping_sub(dw.abs5_h),
                            p.cf_iq_ki_lim_prot,
                            p.cf_kb_lim_prot,
                            dw.abs1,
                            0,
                            &mut dw.i_back_calc_fixdt_i,
                        );
                        dw.switch2_o = i_back_calc(
                            p.n_max.wrapping_sub(abs5),
                            p.cf_n_ki_lim_prot,
                            p.cf_kb_lim_prot,
                            dw.abs1,
                            0,
                            &mut dw.i_back_calc_fixdt1,
                        );
                    }
                    1 => {
                        rtb_saturation1 = if dw.data_type_conversion[0] > dw.divide1_n {
                            dw.divide1_n
                        } else if dw.data_type_conversion[0] < dw.gain1 {
                            dw.gain1
                        } else {
                            dw.data_type_conversion[0]
                        };

                        dw.divide1 =
                            i32::from(rtb_saturation1.wrapping_sub(dw.data_type_conversion[0]))
                                .wrapping_mul(i32::from(p.cf_iq_ki_lim_prot));
                    }
                    2 => {
                        if unit_delay3 != rtb_sum2_h {
                            i_back_calc_reset(&mut dw.i_back_calc_fixdt_j, 58_982_400);
                        }
                        dw.switch2_i = i_back_calc(
                            p.n_max.wrapping_sub(abs5),
                            p.cf_n_ki_lim_prot,
                            p.cf_kb_lim_prot,
                            dw.vq_max_m1,
                            0,
                            &mut dw.i_back_calc_fixdt_j,
                        );
                    }
                    _ => {}
                }

                dw.gain4 = dw.i_max.wrapping_neg();
            }
        } else if dw.unit_delay6_dstate {
            // F05/FOC
            rtb_sum2_h = dw.if1_active_subsystem_j;
            unit_delay3 = -1;
            if p.z_ctrl_typ_sel == 2 {
                unit_delay3 = 0;
            }
            dw.if1_active_subsystem_j = unit_delay3;
            if rtb_sum2_h != unit_delay3 && rtb_sum2_h == 0 {
                dw.switch_case_active_subsystem = -1;
                dw.if1_active_subsystem_a = -1;
            }

            if unit_delay3 == 0 {
                rtb_sum2_h = dw.switch_case_active_subsystem;
                match dw.z_ctrl_mod {
                    1 => {}
                    2 => unit_delay3 = 1,
                    3 => unit_delay3 = 2,
                    _ => unit_delay3 = 3,
                }
                dw.switch_case_active_subsystem = unit_delay3;

                match unit_delay3 {
                    0 => {
                        data_type_conversion2 = if dw.abs1 < dw.switch2_a {
                            dw.abs1
                        } else {
                            dw.switch2_a
                        };
                        if !(data_type_conversion2 < dw.switch2_o) {
                            data_type_conversion2 = dw.switch2_o;
                        }

                        rtb_saturation1 = if dw.merge1 < 0 {
                            -1
                        } else {
                            (dw.merge1 > 0) as i16
                        };

                        rtb_saturation = data_type_conversion2.wrapping_mul(rtb_saturation1);

                        if rtb_saturation > dw.vq_max_m1 {
                            dw.merge = dw.vq_max_m1;
                        } else if rtb_saturation < dw.gain5 {
                            dw.merge = dw.gain5;
                        } else {
                            dw.merge = rtb_saturation;
                        }
                    }
                    1 => {
                        if unit_delay3 != rtb_sum2_h {
                            pi_clamp_m_reset(&mut dw.pi_clamp_fixdt_l4);
                        }

                        rtb_saturation = (i32::from(p.n_cruise_mot_tgt) << 4) as i16;

                        if p.b_cruise_ctrl_ena && rtb_saturation != 0 {
                            if rtb_saturation > 0 {
                                rtb_tmp_signal_conversion_at_low_pa[0] = dw.vq_max_m1;
                                rtb_tmp_signal_conversion_at_low_pa[1] = if dw.merge1 > dw.gain5 {
                                    dw.merge1
                                } else {
                                    dw.gain5
                                };
                            } else {
                                rtb_tmp_signal_conversion_at_low_pa[0] = if dw.vq_max_m1 < dw.merge1
                                {
                                    dw.vq_max_m1
                                } else {
                                    dw.merge1
                                };
                                rtb_tmp_signal_conversion_at_low_pa[1] = dw.gain5;
                            }
                        } else {
                            rtb_tmp_signal_conversion_at_low_pa[0] = dw.vq_max_m1;
                            rtb_tmp_signal_conversion_at_low_pa[1] = dw.gain5;
                        }

                        if !p.b_cruise_ctrl_ena {
                            rtb_saturation = dw.merge1;
                        }

                        rtb_gain3 = i32::from(rtb_saturation) - i32::from(switch2);
                        rtb_gain3 = rtb_gain3.clamp(-32768, 32767);

                        dw.merge = pi_clamp_m(
                            rtb_gain3 as i16,
                            p.cf_n_kp,
                            p.cf_n_ki,
                            dw.unit_delay4_dstate_eu,
                            rtb_tmp_signal_conversion_at_low_pa[0],
                            rtb_tmp_signal_conversion_at_low_pa[1],
                            dw.divide1,
                            &mut dw.pi_clamp_fixdt_l4,
                        );
                    }
                    2 => {
                        if unit_delay3 != rtb_sum2_h {
                            pi_clamp_g_reset(&mut dw.pi_clamp_fixdt_kh);
                        }

                        rtb_saturation = dw.switch2_i.wrapping_neg();

                        rtb_saturation1 = if dw.merge1 > dw.divide1_n {
                            dw.divide1_n
                        } else if dw.merge1 < dw.gain1 {
                            dw.gain1
                        } else {
                            dw.merge1
                        };

                        rtb_gain3 =
                            i32::from(rtb_saturation1) - i32::from(dw.data_type_conversion[0]);
                        rtb_gain3 = rtb_gain3.clamp(-32768, 32767);

                        rtb_saturation1 = if dw.vq_max_m1 < dw.switch2_i {
                            dw.vq_max_m1
                        } else {
                            dw.switch2_i
                        };

                        if !(rtb_saturation > dw.gain5) {
                            rtb_saturation = dw.gain5;
                        }

                        dw.merge = pi_clamp_g(
                            rtb_gain3 as i16,
                            p.cf_iq_kp,
                            p.cf_iq_ki,
                            dw.unit_delay4_dstate_eu,
                            rtb_saturation1,
                            rtb_saturation,
                            0,
                            &mut dw.pi_clamp_fixdt_kh,
                        );
                    }
                    _ => {
                        dw.merge = dw.merge1;
                    }
                }

                // If: '<S59>/If1'
                rtb_sum2_h = dw.if1_active_subsystem_a;
                unit_delay3 = -1;
                if rtb_logical_operator {
                    unit_delay3 = 0;
                }
                dw.if1_active_subsystem_a = unit_delay3;
                if unit_delay3 == 0 {
                    if 0 != rtb_sum2_h {
                        pi_clamp_reset(&mut dw.pi_clamp_fixdt_i);
                    }

                    rtb_saturation = dw.divide3.wrapping_neg();

                    if rtb_saturation > dw.i_max {
                        rtb_saturation = dw.i_max;
                    } else if rtb_saturation < dw.gain4 {
                        rtb_saturation = dw.gain4;
                    }

                    rtb_gain3 = i32::from(rtb_saturation) - i32::from(dw.data_type_conversion[1]);
                    rtb_gain3 = rtb_gain3.clamp(-32768, 32767);

                    dw.switch1 = pi_clamp(
                        rtb_gain3 as i16,
                        p.cf_id_kp,
                        p.cf_id_ki,
                        0,
                        dw.vd_max1,
                        dw.gain3,
                        0,
                        &mut dw.pi_clamp_fixdt_i,
                    );
                }
            }
        }

        // If: '<S7>/If2'
        rtb_sum2_h = dw.if2_active_subsystem;
        unit_delay3 = -1;
        if p.z_ctrl_typ_sel == 2 {
            rtb_saturation = dw.merge;
            unit_delay3 = 0;
        } else {
            rtb_saturation = dw.merge1;
        }

        dw.if2_active_subsystem = unit_delay3;
        if rtb_sum2_h != unit_delay3 && rtb_sum2_h == 0 {
            dw.gain4_e = [0, 0, 0];
        }

        if unit_delay3 == 0 {
            // Clarke_Park_Transform_Inverse
            rtb_gain3 = ((i32::from(dw.switch1).wrapping_mul(i32::from(dw.r_cos_m1)) >> 14) as i16
                as i32)
                - ((i32::from(dw.merge).wrapping_mul(i32::from(dw.r_sin_m1)) >> 14) as i16 as i32);
            rtb_gain3 = rtb_gain3.clamp(-32768, 32767);

            rtb_sum1_jt = ((i32::from(dw.switch1).wrapping_mul(i32::from(dw.r_sin_m1)) >> 14) as i16
                as i32)
                + ((i32::from(dw.merge).wrapping_mul(i32::from(dw.r_cos_m1)) >> 14) as i16 as i32);
            rtb_sum1_jt = rtb_sum1_jt.clamp(-32768, 32767);

            rtb_sum1_jt = rtb_sum1_jt.wrapping_mul(14189);

            let half = (if (rtb_gain3 as i16) < 0 { 1 } else { 0 }) + (rtb_gain3 as i16);
            rtb_sum1_jt = (((if rtb_sum1_jt < 0 { 16383 } else { 0 }) + rtb_sum1_jt) >> 14)
                - (i32::from(half) >> 1);
            rtb_sum1_jt = rtb_sum1_jt.clamp(-32768, 32767);

            rtb_switch1 = i32::from((rtb_gain3 as i16).wrapping_neg())
                .wrapping_sub(i32::from(rtb_sum1_jt as i16));
            rtb_switch1 = rtb_switch1.clamp(-32768, 32767);

            data_type_conversion2 = rtb_gain3 as i16;
            if !((rtb_gain3 as i16) < (rtb_sum1_jt as i16)) {
                data_type_conversion2 = rtb_sum1_jt as i16;
            }
            if !(data_type_conversion2 < (rtb_switch1 as i16)) {
                data_type_conversion2 = rtb_switch1 as i16;
            }

            rtb_saturation1 = rtb_gain3 as i16;
            if !((rtb_gain3 as i16) > (rtb_sum1_jt as i16)) {
                rtb_saturation1 = rtb_sum1_jt as i16;
            }
            if !(rtb_saturation1 > (rtb_switch1 as i16)) {
                rtb_saturation1 = rtb_switch1 as i16;
            }

            rtb_sum1 = i32::from(data_type_conversion2).wrapping_add(i32::from(rtb_saturation1));
            rtb_sum1 = rtb_sum1.clamp(-32768, 32767);

            rtb_merge1 = (rtb_sum1 >> 1) as i16;

            rtb_gain3 = i32::from(rtb_gain3 as i16).wrapping_sub(i32::from(rtb_merge1));
            rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
            dw.gain4_e[0] = ((18919 * rtb_gain3) >> 14) as i16;

            rtb_gain3 = i32::from(rtb_sum1_jt as i16).wrapping_sub(i32::from(rtb_merge1));
            rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
            dw.gain4_e[1] = ((18919 * rtb_gain3) >> 14) as i16;

            rtb_gain3 = i32::from(rtb_switch1 as i16).wrapping_sub(i32::from(rtb_merge1));
            rtb_gain3 = rtb_gain3.clamp(-32768, 32767);
            dw.gain4_e[2] = ((18919 * rtb_gain3) >> 14) as i16;
        }

        // If: '<S8>/If'
        if rtb_logical_operator && p.z_ctrl_typ_sel == 2 {
            // FOC_Method
            data_type_conversion2 = dw.gain4_e[0];
            rtb_saturation1 = dw.gain4_e[1];
            rtb_merge1 = dw.gain4_e[2];
        } else if rtb_logical_operator && p.z_ctrl_typ_sel == 1 {
            // SIN_Method
            if p.b_field_weak_ena {
                let product = (i32::from(dw.divide3) * i32::from(dw.switch2_e)) as i16;
                let shifted = (i32::from(product) << 2) as i16;
                data_type_conversion2 = (i32::from(shifted) + i32::from(rtb_merge_m)) as i16;
                let quotient = div_nde_s32_floor(i32::from(data_type_conversion2), 23040) as i16;
                let scaled = (i32::from(quotient) * 360) as i16;
                let correction = (i32::from(scaled) << 6) as i16;
                data_type_conversion2 =
                    (i32::from(data_type_conversion2) - i32::from(correction)) as i16;
            } else {
                data_type_conversion2 = rtb_merge_m;
            }

            sum = plook_u8s16_evencka(data_type_conversion2, 0, 128, 180);

            data_type_conversion2 = ((i32::from(rtb_saturation)
                .wrapping_mul(i32::from(R_SIN3_PHA_A_M1_TABLE[usize::from(sum)])))
                >> 14) as i16;
            rtb_saturation1 = ((i32::from(rtb_saturation)
                .wrapping_mul(i32::from(R_SIN3_PHA_B_M1_TABLE[usize::from(sum)])))
                >> 14) as i16;
            rtb_merge1 = ((i32::from(rtb_saturation)
                .wrapping_mul(i32::from(R_SIN3_PHA_C_M1_TABLE[usize::from(sum)])))
                >> 14) as i16;
        } else {
            // COM_Method
            rtb_sum2_h = if VEC_HALL_TO_POS_VALUE[usize::from(sum)] > 5 {
                5
            } else if VEC_HALL_TO_POS_VALUE[usize::from(sum)] < 0 {
                0
            } else {
                VEC_HALL_TO_POS_VALUE[usize::from(sum)]
            };

            rtb_sum1_jt = i32::from(rtb_sum2_h) * 3;

            data_type_conversion2 = (i32::from(Z_COMMUT_MAP_M1_TABLE[rtb_sum1_jt as usize])
                * i32::from(rtb_saturation)) as i16;
            rtb_saturation1 = (i32::from(Z_COMMUT_MAP_M1_TABLE[rtb_sum1_jt as usize + 1])
                * i32::from(rtb_saturation)) as i16;
            rtb_merge1 = (i32::from(Z_COMMUT_MAP_M1_TABLE[rtb_sum1_jt as usize + 2])
                * i32::from(rtb_saturation)) as i16;
        }

        // Outports and unit-delay updates.
        y.dc_pha_a = data_type_conversion2 >> 4;
        y.dc_pha_b = rtb_saturation1 >> 4;

        dw.unit_delay3_dstate_fy = u.b_hall_a;
        dw.unit_delay1_dstate = u.b_hall_b;
        dw.unit_delay2_dstate_f = u.b_hall_c;
        dw.unit_delay3_dstate = rtb_switch1_l;
        dw.unit_delay4_dstate_e = abs5;
        dw.unit_delay2_dstate_c = dw.unit_delay6_dstate;
        dw.unit_delay5_dstate_m = rtb_relational_operator4_d;
        dw.unit_delay6_dstate = rtb_unit_delay5_e;
        dw.unit_delay4_dstate_eu = rtb_saturation;

        y.dc_pha_c = rtb_merge1 >> 4;
        y.n_mot = switch2 >> 4;
        y.a_elec_angle = rtb_merge_m >> 6;
        y.iq = dw.data_type_conversion[0];
        y.id = dw.data_type_conversion[1];
    }
}
