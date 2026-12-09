// Golden-vector generator for `core/src/fixmath.rs` and `core/src/input.rs`.
//
// The helper bodies are copied verbatim from `xbot-fork/Src/util.c` (and the
// macros from `Inc/defines.h`) so the Rust tests are pinned to the reference
// implementation rather than to hand-computed expectations.
//
// Regenerate and compare with:
//   mkdir -p target/opencode-tmp
//   cc -O0 -fwrapv -o target/opencode-tmp/util_oracle tools/util_oracle.c
//   target/opencode-tmp/util_oracle
#include <stdint.h>
#include <stdio.h>

#define CLAMP(x, low, high) (((x) > (high)) ? (high) : (((x) < (low)) ? (low) : (x)))
#define MAP(x, in_min, in_max, out_min, out_max) (((((x) - (in_min)) * ((out_max) - (out_min))) / ((in_max) - (in_min))) + (out_min))
#define SPEED_COEFFICIENT 16384
#define STEER_COEFFICIENT 8192

typedef struct {
  int16_t raw;
  int16_t cmd;
  uint8_t typ;
  uint8_t typDef;
  int16_t min;
  int16_t mid;
  int16_t max;
  int16_t dband;
} InputStruct;

void filtLowPass32(int32_t u, uint16_t coef, int32_t *y) {
  int64_t tmp;
  tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
  tmp = CLAMP(tmp, -2147483648LL, 2147483647LL);
  *y = (int32_t)tmp + (*y);
}

void rateLimiter16(int16_t u, int16_t rate, int16_t *y) {
  int16_t q0;
  int16_t q1;
  q0 = (u << 4) - *y;
  if (q0 > rate) {
    q0 = rate;
  } else {
    q1 = -rate;
    if (q0 < q1) {
      q0 = q1;
    }
  }
  *y = q0 + *y;
}

void mixerFcn(int16_t rtu_speed, int16_t rtu_steer, int16_t *rty_speedR, int16_t *rty_speedL) {
  int16_t prodSpeed;
  int16_t prodSteer;
  int32_t tmp;
  prodSpeed = (int16_t)((rtu_speed * (int16_t)SPEED_COEFFICIENT) >> 14);
  prodSteer = (int16_t)((rtu_steer * (int16_t)STEER_COEFFICIENT) >> 14);
  tmp = prodSpeed - prodSteer;
  tmp = CLAMP(tmp, -32768, 32767);
  *rty_speedR = (int16_t)(tmp >> 4);
  *rty_speedR = CLAMP(*rty_speedR, -1000, 1000);
  tmp = prodSpeed + prodSteer;
  tmp = CLAMP(tmp, -32768, 32767);
  *rty_speedL = (int16_t)(tmp >> 4);
  *rty_speedL = CLAMP(*rty_speedL, -1000, 1000);
}

int checkInputType(int16_t min, int16_t mid, int16_t max) {
  int type = 0;
  int16_t threshold = 200;
  if ((min / threshold) == (max / threshold) || (mid / threshold) == (max / threshold) || min > max || mid > max) {
    type = 0;
  } else {
    if ((min / threshold) == (mid / threshold)) {
      type = 1;
    } else {
      type = 2;
    }
  }
  return type;
}

void calcInputCmd(InputStruct *in, int16_t out_min, int16_t out_max) {
  switch (in->typ) {
    case 1:
      in->cmd = CLAMP(MAP(in->raw, in->min, in->max, 0, out_max), 0, out_max);
      break;
    case 2:
      if (in->raw > in->mid - in->dband && in->raw < in->mid + in->dband) {
        in->cmd = 0;
      } else if (in->raw > in->mid) {
        in->cmd = CLAMP(MAP(in->raw, in->mid + in->dband, in->max, 0, out_max), 0, out_max);
      } else {
        in->cmd = CLAMP(MAP(in->raw, in->mid - in->dband, in->min, 0, out_min), out_min, 0);
      }
      break;
    default:
      in->cmd = 0;
      break;
  }
}

int main(void) {
  int32_t filt_cases[][3] = {
      {0, 0, 65535}, {1000, 0, 6553}, {-1000, 0, 6553}, {4095, 100000, 6553},
      {1000, -100000, 6553}, {32767, 2147483647, 65535}, {-32768, -2147483647, 1},
      {134217727, 0, 65535},
  };
  for (unsigned i = 0; i < sizeof(filt_cases) / sizeof(filt_cases[0]); i++) {
    int32_t y = filt_cases[i][1];
    filtLowPass32(filt_cases[i][0], (uint16_t)filt_cases[i][2], &y);
    printf("filt %d %d %u -> %d\n", filt_cases[i][0], filt_cases[i][1], filt_cases[i][2], y);
  }

  int16_t rate_cases[][3] = {
      {100, 0, 480}, {-100, 0, 480}, {100, 0, 32767}, {0, 1000, 32767},
      {0, -1000, 32767}, {2000, 1000, 0}, {-2000, 32767, 0}, {5, 0, 32767},
  };
  for (unsigned i = 0; i < sizeof(rate_cases) / sizeof(rate_cases[0]); i++) {
    int16_t y = rate_cases[i][1];
    rateLimiter16(rate_cases[i][0], rate_cases[i][2], &y);
    printf("rate %d %d %d -> %d\n", rate_cases[i][0], rate_cases[i][1], rate_cases[i][2], y);
  }

  int16_t mix_cases[][2] = {{0, 0}, {1000, 0}, {0, 1000}, {500, 500}, {-1000, 1000},
                            {2047, -2047}, {-2048, 2048}, {1234, -567}, {32767, -32768}, {-32768, 32767}};
  for (unsigned i = 0; i < sizeof(mix_cases) / sizeof(mix_cases[0]); i++) {
    int16_t r, l;
    mixerFcn(mix_cases[i][0], mix_cases[i][1], &r, &l);
    printf("mix %d %d -> %d %d\n", mix_cases[i][0], mix_cases[i][1], r, l);
  }

  int16_t type_cases[][3] = {
      {0, 0, 4095}, {0, 2048, 4095}, {200, 200, 4095}, {-1000, 0, 1000},
      {-1000, 1000, 1000}, {1000, 0, 500}, {0, 0, 100}, {-150, 0, 150},
  };
  for (unsigned i = 0; i < sizeof(type_cases) / sizeof(type_cases[0]); i++) {
    printf("type %d %d %d -> %d\n", type_cases[i][0], type_cases[i][1], type_cases[i][2],
           checkInputType(type_cases[i][0], type_cases[i][1], type_cases[i][2]));
  }

  InputStruct cmd_cases[] = {
      {500, 0, 1, 0, 0, 0, 1000, 0},      {1500, 0, 1, 0, 0, 0, 1000, 0},
      {-500, 0, 1, 0, 0, 0, 1000, 0},     {1000, 0, 1, 0, 0, 0, 1000, 0},
      {0, 0, 2, 0, -1000, 0, 1000, 100},  {50, 0, 2, 0, -1000, 0, 1000, 100},
      {500, 0, 2, 0, -1000, 0, 1000, 100}, {-500, 0, 2, 0, -1000, 0, 1000, 100},
      {-1000, 0, 2, 0, -1000, 0, 1000, 100}, {1234, 0, 0, 0, -1000, 0, 1000, 0},
      {3000, 0, 1, 0, 0, 0, 1000, 0},     {-3000, 0, 1, 0, 0, 0, 1000, 0},
  };
  for (unsigned i = 0; i < sizeof(cmd_cases) / sizeof(cmd_cases[0]); i++) {
    calcInputCmd(&cmd_cases[i], -1000, 1000);
    printf("cmd %d %u %d %d %d %d -> %d\n", cmd_cases[i].raw, cmd_cases[i].typ, cmd_cases[i].min,
           cmd_cases[i].mid, cmd_cases[i].max, cmd_cases[i].dband, cmd_cases[i].cmd);
  }
  return 0;
}
