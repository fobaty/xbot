/*
 * Host oracle for the pure control-loop arithmetic translated in
 * `core/src/control.rs`. Compile with `cc -O0 -fwrapv`, run it, and copy the
 * printed vectors into the Rust tests.
 *
 * The snippets are copied verbatim from `xbot-fork/Src/main.c` and
 * `Src/util.c`, with the active `VARIANT_USART` constants inlined.
 */

#include <stdint.h>
#include <stdio.h>

#define TEMP_CAL_LOW_ADC 1655
#define TEMP_CAL_LOW_DEG_C 358
#define TEMP_CAL_HIGH_ADC 1588
#define TEMP_CAL_HIGH_DEG_C 489
#define BAT_CALIB_REAL_VOLTAGE 3970
#define BAT_CALIB_ADC 1492
#define A2BIT_CONV 50
#define I_MOT_MAX 10
#define N_MOT_MAX 400
#define FILTER 65535
#define RATE 32767
#define INACTIVITY_TIMEOUT 8
#define DELAY_IN_MAIN_LOOP 5

static int32_t filtLowPass32_state;

static void filtLowPass32(int32_t u, uint16_t coef, int32_t *y) {
  int64_t tmp;
  tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
  if (tmp > 2147483647LL) tmp = 2147483647LL;
  if (tmp < -2147483648LL) tmp = -2147483648LL;
  *y = (int32_t)tmp + (*y);
}

static void rateLimiter16(int16_t u, int16_t rate, int16_t *y) {
  int16_t q0;
  q0 = (int16_t)((u << 4) - *y);
  if (q0 > rate) {
    q0 = rate;
  } else {
    int16_t q1 = -rate;
    if (q0 < q1) {
      q0 = q1;
    }
  }
  *y = q0 + *y;
}

static int16_t board_temperature(int16_t board_temp_adcFilt) {
  return (int16_t)((TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) *
                       (board_temp_adcFilt - TEMP_CAL_LOW_ADC) /
                       (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) +
                   TEMP_CAL_LOW_DEG_C);
}

static int16_t battery_calib(int16_t batVoltage) {
  return (int16_t)(batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC);
}

static void dc_currents(int16_t left, int16_t right, int16_t *l, int16_t *r) {
  *l = -(left * 100) / A2BIT_CONV;
  *r = -(right * 100) / A2BIT_CONV;
}

static uint16_t limit_factor(int32_t value_fixdt, int16_t min, int16_t max, int low) {
  int32_t value = (value_fixdt - (min << 16)) / (max - min);
  if (value > 65535) value = 65535;
  if (value < low) value = low;
  return (uint16_t)value;
}

static int16_t current_limit(uint16_t cur_factor) {
  return (int16_t)((I_MOT_MAX * A2BIT_CONV * cur_factor) >> 12);
}

static int16_t speed_limit(uint16_t spd_factor) {
  return (int16_t)((N_MOT_MAX * spd_factor) >> 12);
}

static uint16_t electric_brake_blend(int16_t speedAvgAbs) {
  int32_t clamped = speedAvgAbs;
  if (clamped > 60) clamped = 60;
  if (clamped < 10) clamped = 10;
  return (uint16_t)(((clamped - 10) << 15) / 50);
}

int main(void) {
  int16_t temps[] = {1655, 1588, 1620, 1700, 0};
  int16_t bats[] = {1503, 1492, 0, 1000};
  int16_t dcs[][2] = {{0, 0}, {50, -50}, {600, 600}, {-100, 25}};
  int16_t speeds[] = {0, 10, 35, 60, 200};

  for (unsigned i = 0; i < sizeof(temps) / sizeof(temps[0]); i++) {
    printf("temp %d %d\n", temps[i], board_temperature(temps[i]));
  }
  for (unsigned i = 0; i < sizeof(bats) / sizeof(bats[0]); i++) {
    printf("bat %d %d\n", bats[i], battery_calib(bats[i]));
  }
  for (unsigned i = 0; i < sizeof(dcs) / sizeof(dcs[0]); i++) {
    int16_t l, r;
    dc_currents(dcs[i][0], dcs[i][1], &l, &r);
    printf("dc %d %d %d %d %d\n", dcs[i][0], dcs[i][1], l, r, (int16_t)(l + r));
  }

  int16_t steer_rate = 0, speed_rate = 0;
  int32_t steer = 0, speed = 0;
  for (int step = 0; step < 4; step++) {
    rateLimiter16(1000, RATE, &steer_rate);
    rateLimiter16(1000, RATE, &speed_rate);
    filtLowPass32(steer_rate >> 4, FILTER, &steer);
    filtLowPass32(speed_rate >> 4, FILTER, &speed);
    printf("drive %d %d %d\n", step, (int16_t)(steer >> 16), (int16_t)(speed >> 16));
  }

  steer_rate = speed_rate = 0;
  steer = speed = 0;
  for (int step = 0; step < 4; step++) {
    rateLimiter16(1000, RATE, &steer_rate);
    rateLimiter16(-1000, RATE, &speed_rate);
    filtLowPass32(steer_rate >> 4, 655, &steer);
    filtLowPass32(speed_rate >> 4, 655, &speed);
    printf("drive_lp %d %d %d\n", step, (int16_t)(steer >> 16), (int16_t)(speed >> 16));
  }

  steer_rate = speed_rate = 0;
  steer = speed = 0;
  for (int step = 0; step < 2; step++) {
    rateLimiter16(500, RATE, &steer_rate);
    rateLimiter16(-400, RATE, &speed_rate);
    filtLowPass32(steer_rate >> 4, FILTER, &steer);
    filtLowPass32(speed_rate >> 4, FILTER, &speed);
    printf("drive_full %d %d %d\n", step, (int16_t)(steer >> 16), (int16_t)(speed >> 16));
  }

  printf("factor %d %d %d %d\n", limit_factor(1000 << 16, -1000, 1000, 6553),
         limit_factor(-1000 << 16, -1000, 1000, 6553),
         limit_factor(0, -1000, 1000, 6553), limit_factor(0, 500, 500, 3276));
  printf("limits %d %d %d %d\n", current_limit(65535), current_limit(6553),
         speed_limit(65535), speed_limit(3276));
  printf("inactivity %u\n", (INACTIVITY_TIMEOUT * 60 * 1000) / (DELAY_IN_MAIN_LOOP + 1));
  for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
    printf("brake %d %u\n", speeds[i], electric_brake_blend(speeds[i]));
  }
  return 0;
}
