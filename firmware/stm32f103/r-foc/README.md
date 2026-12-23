# r-foc — Rust port of the STM32F103 FOC firmware

Behaviour-preserving Rust replacement for the pinned C tree in
`../xbot-fork/`. The C tree stays the reference oracle: every module and every
function is translated 1:1, including the buzzer melodies and the status LED.
Nothing here is a simplified re-implementation.

License: GPL-3.0-only, inherited from the upstream EFeru tree.

## Layout

| Crate | Path | Role | Verification |
|---|---|---|---|
| `r-foc-core` | `core/` | Pure, `no_std`, `forbid(unsafe_code)` logic: clock plan, buzzer state machine, beep sequences, input/comms, FOC controller, control-loop maths, feedback frame, EEPROM | host tests |
| `r-foc-fw` | `fw/` | `no_std` binary: clock, GPIO, SysTick, 16 kHz tick, buzzer pin, USART2 DMA link, flash backend, main control loop | cross-build + target clippy |

The C source of truth is `../xbot-fork/Src/*.c` and `../xbot-fork/Inc/*.h`.
The tree is fetched on demand with `make -C firmware/stm32f103 fetch`; it is
not committed. Each Rust module names the C function it mirrors.

## Implemented in this increment

| C | Rust | Notes |
|---|---|---|
| `SystemClock_Config` (`main.c`) | `fw/src/board.rs` | HSI/2 × 16 = 64 MHz, AHB /1, APB1 /2, APB2 /1, ADC /4, flash 2 WS |
| `MX_GPIO_Init` (`setup.c`) | `fw/src/board.rs` | full `BOARD_VARIANT=0` pin map: rotor sensor inputs, button, latch/buzzer/LED, analog current/DC-link inputs, TIM1/TIM8 gate outputs |
| `MX_TIM_Init` (`setup.c`) | `fw/src/tim.rs` | TIM1/TIM8 centre-aligned 16 kHz, dead time 48, TIM8 gated by TIM1 and offset by one ADC conversion |
| `MX_ADC1_Init` / `MX_ADC2_Init` (`setup.c`) | `fw/src/adc.rs` + `core/src/adc.rs` | dual regular-simultaneous ADC, 5-rank sequences, DMA1 channel 1 (32-bit, circular) into `adc_buf_t` |
| `HAL_SYSTICK_Config` / `HAL_GetTick` | `fw/src/time.rs` | 1 kHz millisecond timebase |
| buzzer block in `DMA1_Channel1_IRQHandler` (`bldc.c`) | `core/src/buzzer.rs` | exact state machine, tick for tick |
| `poweronMelody`, `beepCount`, `beepLong`, `beepShort`, `beepShortMany`, `beepPair`, `beepService`, `poweroff` melody (`util.c`) | `core/src/melody.rs` + `fw/src/buzzer.rs` | same frequencies, durations and ordering |
| `filtLowPass32`, `rateLimiter16`, `mixerFcn`, `MAP`/`CLAMP` (`util.c`, `defines.h`) | `core/src/fixmath.rs` | same integer semantics, checked against a C oracle |
| `checkInputType`, `calcInputCmd`, `InputStruct` (`util.c`, `util.h`) | `core/src/input.rs` | same deadband, mapping and truncation, checked against a C oracle |
| `Input_Lim_Init`, `calcAvgSpeed` (`util.c`) | `core/src/input.rs` | same limits and `(left - right) / 2` average |
| `config.h` / `defines.h` numbers for `VARIANT_USART` | `core/src/config.rs` | pinned by tests, including the computed battery levels |
| `SerialCommand`, `usart_process_command`, `usart2_rx_check`, `readInputRaw`, `handleTimeout`, `readCommand` (`util.c`) | `core/src/comms.rs` | same 9-byte frame, XOR checksum, DMA ring parsing and timeout state |
| `EE_Init`, `EE_ReadVariable`, `EE_WriteVariable`, `EE_Format`, `EE_FindValidPage`, `EE_VerifyPageFullWriteVariable`, `EE_PageTransfer`, `EE_VerifyPageFullyErased` (`eeprom.c`) | `core/src/eeprom.rs` | same page addresses, halfword layout and state machine, tested on a RAM flash model |
| `saveConfig` (`util.c`) and the EEPROM branch of `Input_Init` | `core/src/persist.rs` | same 11 virtual addresses and key, `load_into` restores `typ/min/mid/max` and the motor limits |
| `UART2_Init`, USART2 branch of `HAL_UART_MspInit`, `UART_DisableRxErrors` (`setup.c`, `util.c`) | `fw/src/usart.rs` | same GPIO, DMA1 ch6/ch7 setup, BRR from the HAL macro and IDLE interrupt |
| `usart2_rx_check`, `usart2_rx_restart`, `HAL_UART_ErrorCallback`, `USART2_IRQHandler`, `DMA1_Channel6/7_IRQHandler` | `fw/src/usart.rs` + `core/src/comms.rs` (`RxRing`) | same DMA position tracking, restart-on-error and interrupt branches |
| `main.c` startup and control loop | `fw/src/main.rs` + `fw/src/control.rs` | melody → LED on → wait for button release → 5 ms gate; arming, filters, tank steering, feedback, beeps, inactivity and poweroff |
| control-loop arithmetic (`main.c`, `util.c`) | `core/src/control.rs` | board temperature, calibrated battery, DC-link currents, enable gate, drive filter, limit factors; golden vectors from `tools/control_oracle.c` |
| `SerialFeedback` checksum and wire image (`main.c`, `util.h`) | `core/src/feedback.rs` | packed 30-byte frame, C integer promotion in the XOR, golden bytes from `tools/feedback_oracle.c` |
| `adcCalibLim`, `updateCurSpdLim`, `poweroff`, `poweroffPressCheck`, `saveConfig` call site (`util.c`) | `fw/src/control.rs` | same blocking flows, timeouts, beep order and latch release |
| `HAL_FLASH_Unlock/Lock/Program`, `HAL_FLASHEx_Erase`, `FLASH_WaitForLastOperation` | `fw/src/flash.rs` | same halfword programming, page erase, error and timeout handling |

The buzzer and the FOC loop share the 16 kHz ADC/DMA interrupt, exactly like
the C firmware. The first 2000 interrupts only calibrate the current offsets;
the buzzer engine starts on the same tick as in the C code.

The motor timers, the dual ADC chain, the Simulink controller and the
`DMA1_Channel1_IRQHandler` control loop are ported. `main` starts the ADCs with
the same `HAL_ADC_Start` pair after `BLDC_Init`, so the loop runs from the same
point in the boot sequence. The PWM timers start with `CCR = 0` and the control
loop keeps `MOE` cleared while `enable == 0`, so the power stage stays in the
braked, low-side-ON state until the control loop arms it.

The main loop is gated by `buzzerTimer - buzzerTimer_prev > 16 * DELAY_IN_MAIN_LOOP`
and runs the same order as `main.c`: `readCommand`, `calcAvgSpeed`,
`beepService`, arming, filtering, output write, temperature/battery/current
maths, the 10 ms feedback transmit, `poweroffPressCheck`, the beep/emergency
chain, the inactivity counter and the end-of-iteration state update.

## Fidelity notes

- The C firmware runs the ADC at 16 MHz (`RCC_ADCPCLK2_DIV4`), above the
  14 MHz datasheet maximum. The port keeps 16 MHz for equivalence;
  `clock::ADC_CLOCK_ABOVE_DATASHEET` records the deviation.
- The C clock is 64 MHz from HSI, not the 72 MHz HSE figure in the datasheet
  summary. The 16 kHz PWM period depends on 64 MHz, so the port matches it.
- The C handler's `OverrunFlag` is not reproduced: the Cortex-M NVIC cannot
  re-enter `DMA1_Channel1_IRQHandler` at the same priority, so the guard is
  unreachable in both builds.
- `USART2_IRQHandler` tests the IDLE interrupt *enable* bit, not the IDLE
  status flag, so `usart2_rx_check` runs on every USART2 interrupt once the
  link is configured, including each transmit-complete interrupt. The port
  keeps that behaviour.
- `UART_DisableRxErrors` clears `PEIE`/`EIE` only in the initialisation path.
  `usart2_rx_restart` calls `HAL_UART_Receive_DMA`, which sets both again, so
  after the first restart the USART error path is live. The port reproduces
  the asymmetry instead of leaving the error path permanently disabled.
- `usart_process_command` resets `timeoutCntSerial_L`/`timeoutFlgSerial_L`
  inside the USART interrupt. The port cannot reach the main-loop timeout
  state from the ISR, so `rx_check` sets a flag and the main loop consumes it
  with `usart::take_valid_frame()` before `handleTimeout`. The reset is
  idempotent, so the observable behaviour is the same.
- The ADC temperature-sensor stabilisation delay is a one-shot `cortex_m` busy
  delay of `10 µs` worth of cycles instead of the HAL's decrement loop. It runs
  once during init, outside the control loop, so it cannot affect PWM or ADC
  timing.
- The EEPROM port reproduces the upstream 2 KiB-page layout quirks exactly:
  the Page 1 header (`0x0802_0000`), data (`0x0803_0000`) and erase address
  (`0x0801_8000`) disagree, `EE_VerifyPageFullyErased` always bounds its scan
  by Page 0, and the first entry of the Page 1 data page is never read. These
  are the C firmware's behaviour, pinned by tests in `core/src/eeprom.rs`.
  Decision: keep them 1:1; tracked in `PORT_PLAN.md` under "Known upstream
  defects kept 1:1" and revisited before `saveConfig` is relied on.
- The feedback frame is encoded into a static snapshot buffer and only sent
  when the DMA link is idle. C rewrites the file-scope `Feedback` in place even
  while a transfer may be reading it; the transmitted bytes are otherwise
  identical (`core/src/feedback.rs` pins them against `tools/feedback_oracle.c`).
- `ABS()` and the other comparison helpers use C integer promotion, so
  `ABS(-32768)` is `32768`. The arming and inactivity checks keep that
  behaviour, which matters at the `int16_t` extremes.

## Not ported yet

- `comms.c`: entirely inside `#if defined(DEBUG_SERIAL_PROTOCOL)`, which this
  build does not define. Recorded as inactive in `PORT_PLAN.md`.
- `standstillHold`, `electricBrake`: bodies compile only with
  `STANDSTILL_HOLD_ENABLE` / `ELECTRIC_BRAKE_ENABLE`, both off in this build.
- `sideboardLeds`, `sideboardSensors`, `usart3_rx_check`: require
  `SIDEBOARD_SERIAL_USART2/3` or a USART3 variant, none of which this build
  defines.
- Hardware validation on the mainboard (step 9 in `PORT_PLAN.md`): wheels
  lifted, pack disconnect within reach, explicit approval required.

## Build and verify

From this directory:

```sh
make test      # host tests
make clippy    # target clippy, -D warnings
make fmt       # rustfmt check
make bin       # cross-build + objcopy
make size      # bin + size + SHA-256
```

`make bin` writes `target/thumbv7m-none-eabi/release/r-foc-fw.bin` next to the
ELF. The current image is `text 31345 / data 1056 / bss 1232`, a 32425-byte BIN;
the frozen C image is 32868 bytes, so both fit the same flash region.

## Flash

The procedure, power rules and read-back verification are the STM32 sections of
[`docs/flashing.md`](../../../docs/flashing.md). Use the Rust BIN in place of
`hover.bin` and read back its own length, not the C image's:

From the repository root:

```sh
make -C firmware/stm32f103/r-foc bin
st-flash --reset write firmware/stm32f103/r-foc/target/thumbv7m-none-eabi/release/r-foc-fw.bin 0x8000000
# or over the Pi SWD fallback
deploy/swd/flash-stm32.sh firmware/stm32f103/r-foc/target/thumbv7m-none-eabi/release/r-foc-fw.bin
```

Flashing the robot needs explicit approval, and bench work starts with the
wheels lifted and the pack disconnect within reach.
