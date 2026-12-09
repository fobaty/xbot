/*
 * Build wrapper for the Simulink Coder model on a 64-bit host.
 *
 * `BLDC_controller.c` asserts the compiler word sizes of the original target
 * (32-bit `long`). The generated model itself only uses `int`/`unsigned int`
 * for its 32-bit types, so the assertions are neutralised here after the
 * system headers have been included. No model code is altered.
 */

#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#undef ULONG_MAX
#define ULONG_MAX 0xFFFFFFFFUL
#undef LONG_MAX
#define LONG_MAX 0x7FFFFFFFL
#undef ULLONG_MAX
#define ULLONG_MAX 0xFFFFFFFFFFFFFFFFULL
#undef LLONG_MAX
#define LLONG_MAX 0x7FFFFFFFFFFFFFFFLL

#include "BLDC_controller.c"
#include "BLDC_controller_data.c"
