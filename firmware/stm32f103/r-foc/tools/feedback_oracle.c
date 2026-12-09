/*
 * Host oracle for the packed `SerialFeedback` frame and its checksum.
 * The struct is copied verbatim from `xbot-fork/Inc/util.h`; the checksum
 * expression from `xbot-fork/Src/main.c`. Compile with `cc -O0 -fwrapv` and
 * compare the printed bytes with `core/src/feedback.rs`.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t cmd1;
  int16_t cmd2;
  int16_t speedR_meas;
  int16_t speedL_meas;
  int32_t posR;
  int32_t posL;
  int16_t currentR;
  int16_t currentL;
  int16_t batVoltage;
  int16_t boardTemp;
  uint8_t statusCode;
  uint8_t isCharging;
  uint16_t checksum;
} SerialFeedback;

int main(void) {
  SerialFeedback f;
  memset(&f, 0, sizeof(f));
  f.start = 0xABCD;
  f.cmd1 = 123;
  f.cmd2 = -456;
  f.speedR_meas = 78;
  f.speedL_meas = -90;
  f.posR = 1234567;
  f.posL = -7654321;
  f.currentR = 250;
  f.currentL = -125;
  f.batVoltage = 1503;
  f.boardTemp = 25;
  f.statusCode = 3;
  f.isCharging = 1;

  f.checksum = (uint16_t)(f.start ^ f.cmd1 ^ f.cmd2 ^ f.speedR_meas ^ f.speedL_meas ^
                          f.posR ^ f.posL ^ f.batVoltage ^ f.boardTemp ^ f.statusCode ^
                          f.isCharging ^ f.currentR ^ f.currentL);

  const uint8_t *p = (const uint8_t *)&f;
  printf("sizeof %zu\n", sizeof(f));
  for (size_t i = 0; i < sizeof(f); i++) {
    printf("%02X%s", p[i], (i + 1 == sizeof(f)) ? "\n" : " ");
  }
  printf("checksum %04X\n", f.checksum);
  return 0;
}
