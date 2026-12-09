/*
 * Host oracle for the FOC port.
 *
 * Links the original Simulink Coder model and replays a deterministic input
 * stream, printing a rolling FNV-1a hash of every observable state field and
 * output after each step. `core/tests/foc_golden.txt` is the committed result;
 * the Rust test replays the same stream and compares the hashes.
 *
 * Build from the r-foc workspace:
 *
 *   cc -O0 -fwrapv -std=c99 -I../xbot-fork/Inc \
 *      -o target/opencode-tmp/foc_oracle \
 *      tools/foc_oracle.c \
 *      ../xbot-fork/Src/BLDC_controller.c \
 *      ../xbot-fork/Src/BLDC_controller_data.c
 *
 * Run:
 *
 *   target/opencode-tmp/foc_oracle > core/tests/foc_golden.txt
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "BLDC_controller.h"

/* Defined by `BLDC_controller_data.c` (via `tools/foc_model_wrap.c`). */
extern P rtP_Left;

/* The active build: VARIANT_USART, FOC_CTRL, SPD_MODE. */
#define CFG_CTRL_TYP_SEL 2
#define CFG_DIAG_ENA 1
#define CFG_I_MOT_MAX 10
#define CFG_N_MOT_MAX 400
#define CFG_A2BIT_CONV 50
#define CFG_FIELD_WEAK_ENA 0
#define CFG_FIELD_WEAK_MAX 5
#define CFG_PHASE_ADV_MAX 25
#define CFG_FIELD_WEAK_HI 1000
#define CFG_FIELD_WEAK_LO 750

static P p;
static DW dw;
static ExtU u;
static ExtY y;
static RT_MODEL model;

static uint32_t rng_state;

static uint32_t next_u32(void) {
  uint32_t x = rng_state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  rng_state = x;
  return x;
}

static int16_t centered(uint32_t r, uint32_t span) {
  return (int16_t)((int32_t)(r % span) - (int32_t)(span / 2));
}

static uint64_t fnv_init(void) {
  return 1469598103934665603ULL;
}

static uint64_t fnv_bytes(uint64_t h, const void *data, size_t len) {
  const uint8_t *bytes = (const uint8_t *)data;
  for (size_t i = 0; i < len; i++) {
    h ^= bytes[i];
    h *= 1099511628211ULL;
  }
  return h;
}

static uint64_t fnv_i32(uint64_t h, int32_t v) {
  uint8_t b[4];
  uint32_t w = (uint32_t)v;
  b[0] = (uint8_t)w;
  b[1] = (uint8_t)(w >> 8);
  b[2] = (uint8_t)(w >> 16);
  b[3] = (uint8_t)(w >> 24);
  return fnv_bytes(h, b, 4);
}

static uint64_t fnv_i16(uint64_t h, int16_t v) {
  uint8_t b[2];
  uint16_t w = (uint16_t)v;
  b[0] = (uint8_t)w;
  b[1] = (uint8_t)(w >> 8);
  return fnv_bytes(h, b, 2);
}

static uint64_t fnv_u8(uint64_t h, uint8_t v) {
  return fnv_bytes(h, &v, 1);
}

static uint64_t hash_dw(uint64_t h) {
  h = fnv_i16(h, dw.PI_clamp_fixdt_kh.ResettableDelay_DSTATE);
  h = fnv_u8(h, dw.PI_clamp_fixdt_kh.icLoad);
  h = fnv_u8(h, dw.PI_clamp_fixdt_kh.UnitDelay1_DSTATE);
  h = fnv_i32(h, dw.PI_clamp_fixdt_l4.ResettableDelay_DSTATE);
  h = fnv_u8(h, dw.PI_clamp_fixdt_l4.icLoad);
  h = fnv_u8(h, dw.PI_clamp_fixdt_l4.UnitDelay1_DSTATE);
  h = fnv_i32(h, dw.PI_clamp_fixdt_i.ResettableDelay_DSTATE);
  h = fnv_u8(h, dw.PI_clamp_fixdt_i.icLoad);
  h = fnv_u8(h, dw.PI_clamp_fixdt_i.UnitDelay1_DSTATE);
  h = fnv_i32(h, dw.I_backCalc_fixdt_j.UnitDelay_DSTATE);
  h = fnv_i32(h, dw.I_backCalc_fixdt_j.UnitDelay_DSTATE_m);
  h = fnv_i32(h, dw.I_backCalc_fixdt1.UnitDelay_DSTATE);
  h = fnv_i32(h, dw.I_backCalc_fixdt1.UnitDelay_DSTATE_m);
  h = fnv_i32(h, dw.I_backCalc_fixdt_i.UnitDelay_DSTATE);
  h = fnv_i32(h, dw.I_backCalc_fixdt_i.UnitDelay_DSTATE_m);
  h = fnv_u8(h, dw.either_edge_i.UnitDelay_DSTATE);
  h = fnv_u8(h, dw.Debounce_Filter_k.either_edge_p.UnitDelay_DSTATE);
  h = fnv_i16(h, (int16_t)dw.Debounce_Filter_k.Counter_e.UnitDelay_DSTATE);
  h = fnv_i16(h, (int16_t)dw.Debounce_Filter_k.Counter_n1.UnitDelay_DSTATE);
  h = fnv_u8(h, dw.Debounce_Filter_k.UnitDelay_DSTATE);
  h = fnv_i32(h, dw.Low_Pass_Filter_m.UnitDelay1_DSTATE[0]);
  h = fnv_i32(h, dw.Low_Pass_Filter_m.UnitDelay1_DSTATE[1]);
  h = fnv_i16(h, dw.Counter_e.UnitDelay_DSTATE);
  h = fnv_i32(h, dw.Divide1);
  h = fnv_i32(h, dw.UnitDelay_DSTATE);
  h = fnv_i16(h, dw.Gain4_e[0]);
  h = fnv_i16(h, dw.Gain4_e[1]);
  h = fnv_i16(h, dw.Gain4_e[2]);
  h = fnv_i16(h, dw.DataTypeConversion[0]);
  h = fnv_i16(h, dw.DataTypeConversion[1]);
  h = fnv_i16(h, dw.z_counterRawPrev);
  h = fnv_i16(h, dw.Merge);
  h = fnv_i16(h, dw.Switch1);
  h = fnv_i16(h, dw.Vd_max1);
  h = fnv_i16(h, dw.Gain3);
  h = fnv_i16(h, dw.Vq_max_M1);
  h = fnv_i16(h, dw.Gain5);
  h = fnv_i16(h, dw.i_max);
  h = fnv_i16(h, dw.Divide1_n);
  h = fnv_i16(h, dw.Gain1);
  h = fnv_i16(h, dw.Gain4);
  h = fnv_i16(h, dw.Switch2_i);
  h = fnv_i16(h, dw.Switch2_o);
  h = fnv_i16(h, dw.Switch2_a);
  h = fnv_i16(h, dw.Divide3);
  h = fnv_i16(h, dw.Merge1);
  h = fnv_i16(h, dw.Abs1);
  h = fnv_i16(h, dw.Abs5_h);
  h = fnv_i16(h, dw.Divide11);
  h = fnv_i16(h, dw.r_sin_M1);
  h = fnv_i16(h, dw.r_cos_M1);
  h = fnv_i16(h, dw.UnitDelay3_DSTATE);
  h = fnv_i16(h, dw.UnitDelay4_DSTATE);
  h = fnv_i16(h, dw.UnitDelay2_DSTATE);
  h = fnv_i16(h, dw.UnitDelay3_DSTATE_o);
  h = fnv_i16(h, dw.UnitDelay5_DSTATE);
  h = fnv_i16(h, dw.UnitDelay4_DSTATE_e);
  h = fnv_i16(h, dw.UnitDelay4_DSTATE_eu);
  h = fnv_u8(h, (uint8_t)dw.Switch2_e);
  h = fnv_u8(h, (uint8_t)dw.UnitDelay2_DSTATE_b);
  h = fnv_u8(h, (uint8_t)dw.If1_ActiveSubsystem);
  h = fnv_u8(h, (uint8_t)dw.If2_ActiveSubsystem);
  h = fnv_u8(h, (uint8_t)dw.If1_ActiveSubsystem_j);
  h = fnv_u8(h, (uint8_t)dw.SwitchCase_ActiveSubsystem);
  h = fnv_u8(h, (uint8_t)dw.If1_ActiveSubsystem_a);
  h = fnv_u8(h, (uint8_t)dw.If1_ActiveSubsystem_o);
  h = fnv_u8(h, (uint8_t)dw.SwitchCase_ActiveSubsystem_d);
  h = fnv_u8(h, (uint8_t)dw.If2_ActiveSubsystem_f);
  h = fnv_u8(h, (uint8_t)dw.If2_ActiveSubsystem_a);
  h = fnv_u8(h, dw.z_ctrlMod);
  h = fnv_u8(h, dw.UnitDelay3_DSTATE_fy);
  h = fnv_u8(h, dw.UnitDelay1_DSTATE);
  h = fnv_u8(h, dw.UnitDelay2_DSTATE_f);
  h = fnv_u8(h, dw.UnitDelay_DSTATE_e);
  h = fnv_u8(h, dw.is_active_c1_BLDC_controller);
  h = fnv_u8(h, dw.is_c1_BLDC_controller);
  h = fnv_u8(h, dw.is_ACTIVE);
  h = fnv_u8(h, dw.Merge_p);
  h = fnv_u8(h, dw.dz_cntTrnsDet);
  h = fnv_u8(h, dw.UnitDelay2_DSTATE_c);
  h = fnv_u8(h, dw.UnitDelay5_DSTATE_m);
  h = fnv_u8(h, dw.UnitDelay6_DSTATE);
  h = fnv_u8(h, dw.UnitDelay_DSTATE_b);
  h = fnv_u8(h, dw.UnitDelay1_DSTATE_n);
  h = fnv_u8(h, dw.n_commDeacv_Mode);
  h = fnv_u8(h, dw.dz_cntTrnsDet_Mode);
  return h;
}

static uint64_t hash_y(uint64_t h) {
  h = fnv_i16(h, y.DC_phaA);
  h = fnv_i16(h, y.DC_phaB);
  h = fnv_i16(h, y.DC_phaC);
  h = fnv_u8(h, y.z_errCode);
  h = fnv_i16(h, y.n_mot);
  h = fnv_i16(h, y.a_elecAngle);
  h = fnv_i16(h, y.iq);
  h = fnv_i16(h, y.id);
  return h;
}


/* Debug dump: prints every observable field with the Rust port's field names
 * so `diff` isolates the first wrong value. Enabled with FOC_DUMP=name:steps. */
static void dump_state(int step) {
  printf("D %d", step);
#define DI16(name, expr) printf(" %s=%d", name, (int)(expr))
#define DI32(name, expr) printf(" %s=%ld", name, (long)(expr))
#define DU8(name, expr) printf(" %s=%u", name, (unsigned)(expr))
  DI16("pi_clamp_kh_reset", dw.PI_clamp_fixdt_kh.ResettableDelay_DSTATE);
  DU8("pi_clamp_kh_ic_load", dw.PI_clamp_fixdt_kh.icLoad);
  DU8("pi_clamp_kh_unit_delay1", dw.PI_clamp_fixdt_kh.UnitDelay1_DSTATE);
  DI32("pi_clamp_l4_reset", dw.PI_clamp_fixdt_l4.ResettableDelay_DSTATE);
  DU8("pi_clamp_l4_ic_load", dw.PI_clamp_fixdt_l4.icLoad);
  DU8("pi_clamp_l4_unit_delay1", dw.PI_clamp_fixdt_l4.UnitDelay1_DSTATE);
  DI32("pi_clamp_i_reset", dw.PI_clamp_fixdt_i.ResettableDelay_DSTATE);
  DU8("pi_clamp_i_ic_load", dw.PI_clamp_fixdt_i.icLoad);
  DU8("pi_clamp_i_unit_delay1", dw.PI_clamp_fixdt_i.UnitDelay1_DSTATE);
  DI32("backcalc_j_delay", dw.I_backCalc_fixdt_j.UnitDelay_DSTATE);
  DI32("backcalc_j_delay_m", dw.I_backCalc_fixdt_j.UnitDelay_DSTATE_m);
  DI32("backcalc1_delay", dw.I_backCalc_fixdt1.UnitDelay_DSTATE);
  DI32("backcalc1_delay_m", dw.I_backCalc_fixdt1.UnitDelay_DSTATE_m);
  DI32("backcalc_i_delay", dw.I_backCalc_fixdt_i.UnitDelay_DSTATE);
  DI32("backcalc_i_delay_m", dw.I_backCalc_fixdt_i.UnitDelay_DSTATE_m);
  DU8("either_edge_i", dw.either_edge_i.UnitDelay_DSTATE);
  DU8("debounce_edge", dw.Debounce_Filter_k.either_edge_p.UnitDelay_DSTATE);
  DI16("debounce_counter_e", dw.Debounce_Filter_k.Counter_e.UnitDelay_DSTATE);
  DI16("debounce_counter_n1", dw.Debounce_Filter_k.Counter_n1.UnitDelay_DSTATE);
  DU8("debounce_delay", dw.Debounce_Filter_k.UnitDelay_DSTATE);
  DI32("low_pass_0", dw.Low_Pass_Filter_m.UnitDelay1_DSTATE[0]);
  DI32("low_pass_1", dw.Low_Pass_Filter_m.UnitDelay1_DSTATE[1]);
  DI16("counter_e_delay", dw.Counter_e.UnitDelay_DSTATE);
  DI32("divide1", dw.Divide1);
  DI32("unit_delay_dstate", dw.UnitDelay_DSTATE);
  DI16("gain4_e0", dw.Gain4_e[0]);
  DI16("gain4_e1", dw.Gain4_e[1]);
  DI16("gain4_e2", dw.Gain4_e[2]);
  DI16("data_type_conversion0", dw.DataTypeConversion[0]);
  DI16("data_type_conversion1", dw.DataTypeConversion[1]);
  DI16("z_counter_raw_prev", dw.z_counterRawPrev);
  DI16("merge", dw.Merge);
  DI16("switch1", dw.Switch1);
  DI16("vd_max1", dw.Vd_max1);
  DI16("gain3", dw.Gain3);
  DI16("vq_max_m1", dw.Vq_max_M1);
  DI16("gain5", dw.Gain5);
  DI16("i_max", dw.i_max);
  DI16("divide1_n", dw.Divide1_n);
  DI16("gain1", dw.Gain1);
  DI16("gain4", dw.Gain4);
  DI16("switch2_i", dw.Switch2_i);
  DI16("switch2_o", dw.Switch2_o);
  DI16("switch2_a", dw.Switch2_a);
  DI16("divide3", dw.Divide3);
  DI16("merge1", dw.Merge1);
  DI16("abs1", dw.Abs1);
  DI16("abs5_h", dw.Abs5_h);
  DI16("divide11", dw.Divide11);
  DI16("r_sin_m1", dw.r_sin_M1);
  DI16("r_cos_m1", dw.r_cos_M1);
  DI16("unit_delay3_dstate", dw.UnitDelay3_DSTATE);
  DI16("unit_delay4_dstate", dw.UnitDelay4_DSTATE);
  DI16("unit_delay2_dstate", dw.UnitDelay2_DSTATE);
  DI16("unit_delay3_dstate_o", dw.UnitDelay3_DSTATE_o);
  DI16("unit_delay5_dstate", dw.UnitDelay5_DSTATE);
  DI16("unit_delay4_dstate_e", dw.UnitDelay4_DSTATE_e);
  DI16("unit_delay4_dstate_eu", dw.UnitDelay4_DSTATE_eu);
  DU8("switch2_e", (uint8_t)dw.Switch2_e);
  DU8("unit_delay2_dstate_b", (uint8_t)dw.UnitDelay2_DSTATE_b);
  DU8("if1_active_subsystem", (uint8_t)dw.If1_ActiveSubsystem);
  DU8("if2_active_subsystem", (uint8_t)dw.If2_ActiveSubsystem);
  DU8("if1_active_subsystem_j", (uint8_t)dw.If1_ActiveSubsystem_j);
  DU8("switch_case_active_subsystem", (uint8_t)dw.SwitchCase_ActiveSubsystem);
  DU8("if1_active_subsystem_a", (uint8_t)dw.If1_ActiveSubsystem_a);
  DU8("if1_active_subsystem_o", (uint8_t)dw.If1_ActiveSubsystem_o);
  DU8("switch_case_active_subsystem_d", (uint8_t)dw.SwitchCase_ActiveSubsystem_d);
  DU8("if2_active_subsystem_f", (uint8_t)dw.If2_ActiveSubsystem_f);
  DU8("if2_active_subsystem_a", (uint8_t)dw.If2_ActiveSubsystem_a);
  DU8("z_ctrl_mod", dw.z_ctrlMod);
  DU8("unit_delay3_dstate_fy", dw.UnitDelay3_DSTATE_fy);
  DU8("unit_delay1_dstate", dw.UnitDelay1_DSTATE);
  DU8("unit_delay2_dstate_f", dw.UnitDelay2_DSTATE_f);
  DU8("unit_delay_dstate_e", dw.UnitDelay_DSTATE_e);
  DU8("is_active_c1", dw.is_active_c1_BLDC_controller);
  DU8("is_c1", dw.is_c1_BLDC_controller);
  DU8("is_active", dw.is_ACTIVE);
  DU8("merge_p", dw.Merge_p);
  DU8("dz_cnt_trns_det", dw.dz_cntTrnsDet);
  DU8("unit_delay2_dstate_c", dw.UnitDelay2_DSTATE_c);
  DU8("unit_delay5_dstate_m", dw.UnitDelay5_DSTATE_m);
  DU8("unit_delay6_dstate", dw.UnitDelay6_DSTATE);
  DU8("unit_delay_dstate_b", dw.UnitDelay_DSTATE_b);
  DU8("unit_delay1_dstate_n", dw.UnitDelay1_DSTATE_n);
  DU8("n_comm_deacv_mode", dw.n_commDeacv_Mode);
  DU8("dz_cnt_trns_det_mode", dw.dz_cntTrnsDet_Mode);
  DI16("y_dc_pha_a", y.DC_phaA);
  DI16("y_dc_pha_b", y.DC_phaB);
  DI16("y_dc_pha_c", y.DC_phaC);
  DU8("y_z_err_code", y.z_errCode);
  DI16("y_n_mot", y.n_mot);
  DI16("y_a_elec_angle", y.a_elecAngle);
  DI16("y_iq", y.iq);
  DI16("y_id", y.id);
  printf("\n");
#undef DI16
#undef DI32
#undef DU8
}

typedef struct {
  const char *name;
  uint32_t seed;
  int steps;
  int structured_halls;
  int ctrl_typ;
  int field_weak;
  int angle_meas;
  int diag;
  int cruise;
  int sel_abc;
} Scenario;

static const Scenario scenarios[] = {
    {"baseline-left", 0x12345678u, 4000, 1, 2, 0, 0, 1, 0, 0},
    {"baseline-right", 0x9abcdef1u, 4000, 1, 2, 0, 0, 1, 0, 1},
    {"com", 0x0badc0deu, 3000, 0, 0, 0, 0, 1, 0, 0},
    {"sin", 0xfeedfaceu, 3000, 0, 1, 0, 0, 1, 0, 0},
    {"foc-fieldweak", 0x13579bdfu, 3000, 0, 2, 1, 0, 1, 0, 0},
    {"sin-fieldweak", 0x2468ace0u, 3000, 0, 1, 1, 0, 1, 0, 0},
    {"angle-measured", 0xdeadbeefu, 3000, 1, 2, 0, 1, 1, 0, 0},
    {"cruise", 0x0ddba11u, 3000, 1, 2, 0, 0, 1, 1, 0},
    {"diag-off", 0x5eed1234u, 2000, 0, 2, 0, 0, 0, 0, 0},
    {"idle", 0x00000001u, 2500, 0, 2, 0, 0, 1, 0, 0},
};

static void apply_active_overrides(P *p) {
  p->b_angleMeasEna = 0;
  p->z_selPhaCurMeasABC = 0;
  p->z_ctrlTypSel = CFG_CTRL_TYP_SEL;
  p->b_diagEna = CFG_DIAG_ENA;
  p->i_max = (int16_t)((CFG_I_MOT_MAX * CFG_A2BIT_CONV) << 4);
  p->n_max = (int16_t)(CFG_N_MOT_MAX << 4);
  p->b_fieldWeakEna = CFG_FIELD_WEAK_ENA;
  p->id_fieldWeakMax = (int16_t)((CFG_FIELD_WEAK_MAX * CFG_A2BIT_CONV) << 4);
  p->a_phaAdvMax = (int16_t)(CFG_PHASE_ADV_MAX << 4);
  p->r_fieldWeakHi = (int16_t)(CFG_FIELD_WEAK_HI << 4);
  p->r_fieldWeakLo = (int16_t)(CFG_FIELD_WEAK_LO << 4);
}

int main(void) {
  const char *dump_spec = getenv("FOC_DUMP");
  const char *dump_name = NULL;
  int dump_steps = 0;

  if (dump_spec != NULL) {
    static char dump_buf[128];
    strncpy(dump_buf, dump_spec, sizeof(dump_buf) - 1);
    char *colon = strchr(dump_buf, ':');
    if (colon != NULL) {
      *colon = '\0';
      dump_name = dump_buf;
      dump_steps = atoi(colon + 1);
    }
  }


  for (size_t s = 0; s < sizeof(scenarios) / sizeof(scenarios[0]); s++) {
    const Scenario *sc = &scenarios[s];

    p = rtP_Left;
    apply_active_overrides(&p);
    if (sc->ctrl_typ == 0) {
      p.z_ctrlTypSel = 0;
    } else if (sc->ctrl_typ == 1) {
      p.z_ctrlTypSel = 1;
    } else {
      p.z_ctrlTypSel = 2;
    }
    p.b_fieldWeakEna = (boolean_T)sc->field_weak;
    p.b_angleMeasEna = (boolean_T)sc->angle_meas;
    p.b_diagEna = (boolean_T)sc->diag;
    p.b_cruiseCtrlEna = (boolean_T)sc->cruise;
    p.n_cruiseMotTgt = (int16_t)(sc->cruise ? 1600 : 0);
    p.z_selPhaCurMeasABC = (uint8_T)sc->sel_abc;

    memset(&dw, 0, sizeof(dw));
    memset(&u, 0, sizeof(u));
    memset(&y, 0, sizeof(y));
    model.defaultParam = &p;
    model.dwork = &dw;
    model.inputs = &u;
    model.outputs = &y;

    BLDC_controller_initialize(&model);

    rng_state = sc->seed;

    printf("# %s steps=%d seed=%08x ctrl=%d fw=%d angle=%d diag=%d cruise=%d abc=%d\n",
           sc->name, sc->steps, sc->seed, sc->ctrl_typ, sc->field_weak,
           sc->angle_meas, sc->diag, sc->cruise, sc->sel_abc);

    printf("I %016llx\n", (unsigned long long)hash_dw(fnv_init()));
    if (dump_name != NULL && strcmp(dump_name, sc->name) == 0) {
      dump_state(-1);
    }

    for (int step = 0; step < sc->steps; step++) {
      uint32_t r0 = next_u32();
      uint32_t r1 = next_u32();
      uint32_t r2 = next_u32();

      if (sc->structured_halls) {
        int period = 1 + (int)(sc->seed % 9);
        int code = 1 + (step / period) % 6;
        u.b_hallA = (uint8_T)(code >> 2);
        u.b_hallB = (uint8_T)((code >> 1) & 1u);
        u.b_hallC = (uint8_T)(code & 1u);
      } else if (s == 9) {
        u.b_hallA = 0;
        u.b_hallB = 0;
        u.b_hallC = 0;
      } else {
        u.b_hallA = (uint8_T)(r0 & 1u);
        u.b_hallB = (uint8_T)((r0 >> 1) & 1u);
        u.b_hallC = (uint8_T)((r0 >> 2) & 1u);
      }

      if (s == 9) {
        u.b_motEna = 0;
        u.z_ctrlModReq = 0;
        u.r_inpTgt = 0;
        u.i_phaAB = 0;
        u.i_phaBC = 0;
        u.i_DCLink = 0;
        u.a_mechAngle = 0;
      } else {
        u.b_motEna = (boolean_T)((r1 % 100u) < 85u);
        u.z_ctrlModReq = (uint8_T)((r1 >> 8) % 4u);
        u.r_inpTgt = centered(r1 >> 12, 32001);
        u.i_phaAB = centered(r2, 4001);
        u.i_phaBC = centered(r2 >> 12, 4001);
        u.i_DCLink = centered(r0 >> 8, 3001);
        u.a_mechAngle = (int16_t)(r2 % 5760u);
      }

      BLDC_controller_step(&model);

      if (dump_name != NULL && strcmp(dump_name, sc->name) == 0 &&
          step < dump_steps) {
        dump_state(step);
        uint64_t hd = hash_dw(fnv_init());
        printf("T %016llx %016llx\n", (unsigned long long)hd,
               (unsigned long long)hash_y(hd));
      }

      uint64_t h = fnv_init();
      h = hash_dw(h);
      h = hash_y(h);
      printf("S %016llx\n", (unsigned long long)h);
    }
    printf("E\n");
  }
  return 0;
}
