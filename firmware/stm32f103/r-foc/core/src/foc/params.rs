//! Controller parameters (`P`) for the active build.
//!
//! Source of truth: `P rtP_Left` in `xbot-fork/Src/BLDC_controller_data.c` plus
//! the overrides in `BLDC_Init` (`Src/util.c`). `rtP_Right` is a copy with
//! `z_selPhaCurMeasABC = 1`, exactly as the C init does.

use crate::config;
use crate::foc::tables::{VQ_MAX_M1, VQ_MAX_XA};

/// Which motor instance the parameter set belongs to.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Wheel {
    Left,
    Right,
}

/// `struct P_` with the C field names.
#[derive(Clone)]
pub struct P {
    pub d_v_open_rate: i32,
    pub dz_cnt_trns_det_hi: i16,
    pub dz_cnt_trns_det_lo: i16,
    pub n_cruise_mot_tgt: i16,
    pub z_max_cnt_rst: i16,
    pub cf_speed_coef: u16,
    pub t_err_dequal: u16,
    pub t_err_qual: u16,
    pub vd_max: i16,
    pub vq_max_m1: [i16; 46],
    pub vq_max_xa: [i16; 46],
    pub a_pha_adv_max: i16,
    pub i_max: i16,
    pub id_field_weak_max: i16,
    pub n_comm_acv_lo: i16,
    pub n_comm_deacv_hi: i16,
    pub n_field_weak_auth_hi: i16,
    pub n_field_weak_auth_lo: i16,
    pub n_max: i16,
    pub n_std_still_det: i16,
    pub r_err_inp_tgt_thres: i16,
    pub r_field_weak_hi: i16,
    pub r_field_weak_lo: i16,
    pub cf_kb_lim_prot: u16,
    pub cf_id_kp: u16,
    pub cf_iq_kp: u16,
    pub cf_n_kp: u16,
    pub cf_curr_filt: u16,
    pub cf_id_ki: u16,
    pub cf_iq_ki: u16,
    pub cf_iq_ki_lim_prot: u16,
    pub cf_n_ki: u16,
    pub cf_n_ki_lim_prot: u16,
    pub n_pole_pairs: u8,
    pub z_ctrl_typ_sel: u8,
    pub z_sel_pha_cur_meas_abc: u8,
    pub b_angle_meas_ena: bool,
    pub b_cruise_ctrl_ena: bool,
    pub b_diag_ena: bool,
    pub b_field_weak_ena: bool,
}

impl P {
    /// The `BLDC_controller_data.c` defaults before `BLDC_Init`.
    pub fn defaults() -> Self {
        P {
            d_v_open_rate: 12288,
            dz_cnt_trns_det_hi: 40,
            dz_cnt_trns_det_lo: 20,
            n_cruise_mot_tgt: 0,
            z_max_cnt_rst: 2000,
            cf_speed_coef: 10667,
            t_err_dequal: 9600,
            t_err_qual: 1280,
            vd_max: 14400,
            vq_max_m1: VQ_MAX_M1,
            vq_max_xa: VQ_MAX_XA,
            a_pha_adv_max: 400,
            i_max: 12000,
            id_field_weak_max: 4000,
            n_comm_acv_lo: 240,
            n_comm_deacv_hi: 480,
            n_field_weak_auth_hi: 6400,
            n_field_weak_auth_lo: 4800,
            n_max: 16000,
            n_std_still_det: 48,
            r_err_inp_tgt_thres: 9600,
            r_field_weak_hi: 16000,
            r_field_weak_lo: 12000,
            cf_kb_lim_prot: 768,
            cf_id_kp: 819,
            cf_iq_kp: 1229,
            cf_n_kp: 4833,
            cf_curr_filt: 7864,
            cf_id_ki: 737,
            cf_iq_ki: 1229,
            cf_iq_ki_lim_prot: 737,
            cf_n_ki: 251,
            cf_n_ki_lim_prot: 246,
            n_pole_pairs: 15,
            z_ctrl_typ_sel: 2,
            z_sel_pha_cur_meas_abc: 0,
            b_angle_meas_ena: false,
            b_cruise_ctrl_ena: false,
            b_diag_ena: true,
            b_field_weak_ena: false,
        }
    }

    /// `BLDC_Init` for one wheel: defaults, then the `config.h` overrides.
    pub fn firmware(wheel: Wheel) -> Self {
        let mut p = Self::defaults();

        // `BLDC_Init` writes these before copying the struct to the right wheel.
        p.b_angle_meas_ena = false;
        p.z_sel_pha_cur_meas_abc = 0;
        p.z_ctrl_typ_sel = config::CTRL_TYP_SEL;
        p.b_diag_ena = config::DIAG_ENA;
        p.i_max = i32::from(config::I_MOT_MAX)
            .wrapping_mul(i32::from(config::A2BIT_CONV))
            .wrapping_shl(4) as i16;
        p.n_max = i32::from(config::N_MOT_MAX).wrapping_shl(4) as i16;
        p.b_field_weak_ena = config::FIELD_WEAK_ENA;
        p.id_field_weak_max = i32::from(config::FIELD_WEAK_MAX)
            .wrapping_mul(i32::from(config::A2BIT_CONV))
            .wrapping_shl(4) as i16;
        p.a_pha_adv_max = i32::from(config::PHASE_ADV_MAX).wrapping_shl(4) as i16;
        p.r_field_weak_hi = i32::from(config::FIELD_WEAK_HI).wrapping_shl(4) as i16;
        p.r_field_weak_lo = i32::from(config::FIELD_WEAK_LO).wrapping_shl(4) as i16;

        // `rtP_Right = rtP_Left; rtP_Right.z_selPhaCurMeasABC = 1;`
        if wheel == Wheel::Right {
            p.z_sel_pha_cur_meas_abc = 1;
        }

        p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overrides_match_bldc_init() {
        let p = P::firmware(Wheel::Left);
        assert_eq!(p.z_ctrl_typ_sel, config::FOC_CTRL);
        assert_eq!(p.i_max, 8000); // (10 A * 50) << 4
        assert_eq!(p.n_max, 6400); // 400 << 4
        assert_eq!(p.id_field_weak_max, 4000); // (5 A * 50) << 4
        assert_eq!(p.a_pha_adv_max, 400); // 25 << 4
        assert_eq!(p.r_field_weak_hi, 16000);
        assert_eq!(p.r_field_weak_lo, 12000);
        assert!(!p.b_field_weak_ena);
        assert_eq!(p.z_sel_pha_cur_meas_abc, 0);
    }

    #[test]
    fn right_wheel_uses_phase_bc() {
        let left = P::firmware(Wheel::Left);
        let right = P::firmware(Wheel::Right);
        assert_eq!(right.z_sel_pha_cur_meas_abc, 1);
        // Everything else is the struct copy.
        assert_eq!(left.i_max, right.i_max);
        assert_eq!(left.vq_max_m1, right.vq_max_m1);
    }

    #[test]
    fn generated_defaults_are_preserved() {
        let p = P::defaults();
        assert_eq!(p.cf_iq_kp, 1229);
        assert_eq!(p.cf_iq_ki, 1229);
        assert_eq!(p.cf_n_kp, 4833);
        assert_eq!(p.cf_curr_filt, 7864);
        assert_eq!(p.z_max_cnt_rst, 2000);
        assert_eq!(p.n_pole_pairs, 15);
        assert_eq!(p.vq_max_xa[0], 0);
        assert_eq!(p.vq_max_xa[45], 14400);
        assert_eq!(p.vq_max_m1[45], 0);
    }
}
