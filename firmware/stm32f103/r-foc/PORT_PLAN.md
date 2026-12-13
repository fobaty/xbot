# Port plan — C `xbot-fork` → Rust `r-foc`

The C tree in `../xbot-fork/` (fetched with `make -C firmware/stm32f103 fetch`,
not committed) is the reference oracle. This file lists every C
source file and every function, so nothing is silently dropped. A function is
only marked **ported** when the Rust translation exists, is wired where the C
code calls it, and is covered by a host test or a documented equivalence check.

Active build configuration (the only one this port targets):

| Setting | Value | Source |
|---|---|---|
| Variant | `VARIANT_USART` | `Inc/config.h` line 13, `platformio.ini` |
| Board | `BOARD_VARIANT 0` | `Inc/config.h` |
| Control | `CONTROL_SERIAL_USART2 0`, `FEEDBACK_SERIAL_USART2` | `Inc/config.h` |
| Inputs | `PRI_INPUT1/2 = 3, -1000, 0, 1000, 0`, `TANK_STEERING` | `Inc/config.h` |
| Control type | `FOC_CTRL`, `SPD_MODE`, `DIAG_ENA 1` | `Inc/config.h` |
| Limits | `I_MOT_MAX 10`, `I_DC_MAX 12`, `N_MOT_MAX 400` | `Inc/config.h`, `robot.toml` |

## Status

### `Src/main.c`

| Function | Status | Rust |
|---|---|---|
| `SystemClock_Config` | ported | `fw/src/board.rs` |
| `main` | ported (startup, 5 ms gate, full control loop, feedback, poweroff) | `fw/src/main.rs`, `fw/src/control.rs` |

### `Src/setup.c`

| Function | Status | Rust |
|---|---|---|
| `MX_GPIO_Init` | ported | `fw/src/board.rs` (full `BOARD_VARIANT=0` pin map) |
| `MX_TIM_Init` | ported | `fw/src/tim.rs` (PWM, dead time, TIM8 gate/offset, start order) |
| `MX_ADC1_Init` | ported (ADC start deferred to the FOC ISR) | `fw/src/adc.rs` + `core/src/adc.rs` |
| `MX_ADC2_Init` | ported (ADC start deferred to the FOC ISR) | `fw/src/adc.rs` + `core/src/adc.rs` |
| `UART3_Init` | pending | only when a variant uses USART3; unused in `VARIANT_USART` |
| `HAL_UART_MspInit` / `HAL_UART_MspDeInit` | USART2 branch ported; `MspDeInit` not needed | `fw/src/usart.rs` (GPIO, DMA1 ch6/ch7, NVIC, IDLEIE) |
| `UART2_Init` | ported | `fw/src/usart.rs` (`init`) |

### `Src/stm32f1xx_it.c`

| Function | Status | Rust |
|---|---|---|
| `SysTick_Handler` | ported | `fw/src/time.rs` |
| `DMA1_Channel1_IRQHandler` (declared here, defined in `bldc.c`) | ported | `fw/src/foc.rs` (`DMA1_CHANNEL1`) |
| `USART2_IRQHandler`, `USART3_IRQHandler` | USART2 ported; USART3 unused in `VARIANT_USART` | `fw/src/usart.rs` |
| `DMA1_Channel2/3/6/7_IRQHandler` | ch6/ch7 ported; ch2/ch3 (USART3) unused; ch1 is the ADC DMA | `fw/src/usart.rs` |
| `EXTI2/3/15_10_IRQHandler` | pending | PWM input capture variants; unused in `VARIANT_USART` |
| `NMI_Handler`, `HardFault_Handler`, `MemManage/BusFault/UsageFault/SVC/DebugMon/PendSV` | replaced | `cortex-m-rt` vector table + `panic_halt`; no C bodies to translate |

### `Src/system_stm32f1xx.c`

| Function | Status | Rust |
|---|---|---|
| `SystemInit` | replaced | `cortex-m-rt` startup; clock tree in `fw/src/board.rs` |
| `SystemCoreClockUpdate` | replaced | compile-time constants in `core/src/clock.rs` |
| `SystemInit_ExtMemCtl` | not applicable | only compiled with `DATA_IN_ExtSRAM`, which this build does not define |

### `Src/bldc.c`

| Function | Status | Rust |
|---|---|---|
| `modulo` | ported | `core/src/motor.rs` |
| `up_or_down` | ported | `core/src/motor.rs` |
| `DMA1_Channel1_IRQHandler` | ported | `core/src/motor.rs`, `core/src/buzzer.rs`, `fw/src/foc.rs` (`DMA1_CHANNEL1`) |

### `Src/BLDC_controller.c` (Simulink-generated, fixed point)

| Function | Status |
|---|---|
| `plook_u8s16_evencka`, `plook_u8u16_evencka` | ported: `core/src/foc/lut.rs` |
| `div_nde_s32_floor` | ported: `core/src/foc/lut.rs` |
| `Counter_Init`, `Counter`, `Counter_b_Init`, `Counter_n` | ported: `core/src/foc/blocks.rs` |
| `Low_Pass_Filter_Reset`, `Low_Pass_Filter` | ported: `core/src/foc/blocks.rs` |
| `either_edge` | ported: `core/src/foc/blocks.rs` |
| `Debounce_Filter_Init`, `Debounce_Filter` | ported: `core/src/foc/blocks.rs` |
| `I_backCalc_fixdt_Init`, `I_backCalc_fixdt_Reset`, `I_backCalc_fixdt` | ported: `core/src/foc/blocks.rs` |
| `PI_clamp_fixdt_Init/Reset`, `PI_clamp_fixdt` | ported: `core/src/foc/blocks.rs` |
| `PI_clamp_fixdt_d_Init`, `PI_clamp_fixdt_b_Reset`, `PI_clamp_fixdt_l` | ported: `core/src/foc/blocks.rs` |
| `PI_clamp_fixdt_f_Init`, `PI_clamp_fixdt_g_Reset`, `PI_clamp_fixdt_k` | ported: `core/src/foc/blocks.rs` |
| `BLDC_controller_step` | ported: `core/src/foc/model.rs` (`Controller::step`) |
| `BLDC_controller_initialize` | ported: `core/src/foc/model.rs` (`Controller::initialize`) |

`Src/BLDC_controller_data.c` is the parameter/initial-state table for the same
controller and is translated to `core/src/foc/tables.rs` / `params.rs`. The
differential test `core/tests/foc_oracle.rs` replays 10 scenarios (30,500
steps) against a host build of the C model and compares every state and output
bit-for-bit.

### `Src/util.c`

| Function | Status | Rust |
|---|---|---|
| `BLDC_Init` | ported | `core/src/foc/params.rs` (`P::firmware`), `fw/src/foc.rs` (`init`) |
| `Input_Lim_Init` | ported | `core/src/input.rs` (`input_limits`) |
| `Input_Init` | ported | `fw/src/control.rs` (`init`), `core/src/persist.rs` (`load_into`), `core/src/input.rs` (`detect_types`) |
| `UART_DisableRxErrors` | ported | `fw/src/usart.rs` (`init`) |
| `poweronMelody` | ported | `core/src/melody.rs`, `fw/src/buzzer.rs` |
| `beepCount` | ported | `core/src/buzzer.rs` (`Buzzer::set`) |
| `beepLong` | ported | `fw/src/buzzer.rs` |
| `beepShort` | ported | `fw/src/buzzer.rs` |
| `beepShortMany` | ported | `core/src/melody.rs`, `fw/src/buzzer.rs` |
| `beepPair` | ported | `core/src/melody.rs`, `fw/src/buzzer.rs` |
| `beepService` | ported | `core/src/melody.rs`, `fw/src/buzzer.rs` |
| `calcAvgSpeed` | ported | `core/src/input.rs` (`calc_avg_speed`) |
| `adcCalibLim` | ported | `core/src/control.rs` (`CalibrationTracker`), `fw/src/control.rs` (`adc_calib_lim`) |
| `updateCurSpdLim` | ported | `core/src/control.rs` (`limit_factor`, `current_limit`, `speed_limit`), `fw/src/control.rs` |
| `standstillHold` | not compiled | body is behind `STANDSTILL_HOLD_ENABLE`, which this build does not define |
| `electricBrake` | not compiled | body is behind `ELECTRIC_BRAKE_ENABLE`, which this build does not define; the `speedBlend` expression is pinned in `core/src/control.rs` |
| `checkInputType` | ported | `core/src/input.rs` |
| `calcInputCmd` | ported | `core/src/input.rs` |
| `readInputRaw` | ported | `core/src/comms.rs` |
| `handleTimeout` | ported | `core/src/comms.rs` (`TimeoutState`) |
| `readCommand` | ported | `core/src/comms.rs` |
| `usart2_rx_check` | ported | `core/src/comms.rs` (`RxRing`), `fw/src/usart.rs` (`rx_check`) |
| `usart2_rx_restart` | ported | `fw/src/usart.rs` (`restart_rx`) |
| `HAL_UART_ErrorCallback` | ported | `fw/src/usart.rs` (`dma_error` / `restart_rx`) |
| `usart3_rx_check` | not compiled | `CONTROL/FEEDBACK/DEBUG/SIDEBOARD_SERIAL_USART3` undefined |
| `usart_process_debug` | not compiled | `DEBUG_SERIAL_USART2/3` undefined |
| `usart_process_command` | ported | `core/src/comms.rs` (`SerialCommand::decode`, `TimeoutState::on_valid_frame`) |
| `sideboardLeds` | not compiled | `SIDEBOARD_SERIAL_USART2/3` undefined |
| `sideboardSensors` | not compiled | `SIDEBOARD_SERIAL_USART2/3` undefined |
| `saveConfig` | ported | `core/src/persist.rs` (`save`), `fw/src/control.rs` (`save_config`) |
| `poweroff` | ported | `core/src/melody.rs` (`POWEROFF_STEPS`), `fw/src/control.rs` (`poweroff`) |
| `poweroffPressCheck` | ported | `fw/src/control.rs` (`poweroff_press_check`) |
| `filtLowPass32` | ported | `core/src/fixmath.rs` |
| `rateLimiter16` | ported | `core/src/fixmath.rs` |
| `mixerFcn` | ported | `core/src/fixmath.rs` |

### `Src/comms.c`

The whole file is inside `#if defined(DEBUG_SERIAL_PROTOCOL)`, which the active
`VARIANT_USART` build does not define, so none of its 23 functions is compiled
into the reference binary: `setParamValExt`, `setParamValInt`, `getParamValExt`,
`getParamValInt`, `watchParamVal`, `printParamVal`, `printCommandHelp`,
`printParamHelp`, `printAllParamHelp`, `printParamDef`, `printAllParamDef`,
`printError`, `incrParamVal`, `saveAllParamVal`, `intToExt`, `extToInt`,
`getParamInitExt`, `getParamInitInt`, `initParamVal`, `findCommand`,
`findParam`, `handle_input`, `process_debug`. Recorded as inactive rather than
ported; a variant that enables the console needs a separate decision.

### `Src/eeprom.c`

All 8 functions are ported to `core/src/eeprom.rs`: `EE_Init`,
`EE_VerifyPageFullyErased`, `EE_ReadVariable`, `EE_WriteVariable`,
`EE_Format`, `EE_FindValidPage`, `EE_VerifyPageFullWriteVariable`,
`EE_PageTransfer`. The port keeps the C flash layout and state machine,
including the 2 KiB-page address quirks documented in that module; the RAM
backend in `test_support` exercises format, write, page transfer and the
`EE_Init` recovery branches.

### `Src/control.c`

All 4 functions are pending: `PWM_ISR_CH1_Callback`, `PWM_ISR_CH2_Callback`,
`PWM_SysTick_Callback`, `PWM_Init`. They belong to the `CONTROL_PWM_*`
variants and are unreachable in `VARIANT_USART`; they are still translated so
the module is complete.

### Third-party code

`Drivers/**` (STM32 HAL and CMSIS) is not translated. The port uses the
`stm32f1` PAC directly, so each HAL call is replaced by the register sequence
it performs; the register sequences are documented at the call site.

## Documented deviations

These are the only places where the Rust port intentionally does not reproduce
the C binary bit for bit. Everything else is 1:1.

- `Input_Init` configuration load: when an EEPROM variable is missing, C keeps
  the previous, uninitialised value of `readVal` and stores it. The port rejects
  the whole record and falls back to `config.h` instead. Documented in
  `core/src/persist.rs`.
- Feedback transmit: C rewrites the file-scope `Feedback` struct in place even
  while a DMA transfer may still be reading it, so the host can observe torn
  fields. The port encodes a snapshot into a static buffer and only starts a
  transfer when the link is idle. While the link is idle, the bytes are
  identical to the C image.
- `DMA1_Channel1_IRQHandler` overrun guard: the C `OverrunFlag` is unreachable
  on the Cortex-M3 NVIC (same-priority handlers cannot re-enter), so the port
  does not carry the flag.

## Known upstream defects kept 1:1

These are real defects in the pinned C firmware. The Rust port reproduces them
on purpose so both trees produce the same flash image and the same runtime
behaviour. They are tracked here for a later, separate fix; changing any of
them changes the EEPROM layout or the recovery path and needs explicit
approval.

### EEPROM page-1 addressing (revisit)

`Inc/eeprom.h` assumes 1 KiB pages, but the build defines `STM32F103xE`, so
`FLASH_PAGE_SIZE` is 2 KiB. The three Page 1 addresses therefore disagree:

| Role | Address |
|---|---|
| Page 1 header (`PAGE1_BASE_ADDRESS`) | `0x0802_0000` |
| Page 1 data (`EEPROM_START + PAGE1 * PAGE_SIZE`) | `0x0803_0000` |
| Page 1 erase (`PAGE1_ID`) | `0x0801_8000` |

Consequences, all pinned by tests in `core/src/eeprom.rs`:

- `EE_VerifyPageFullyErased` always bounds the scan with `PAGE0_END_ADDRESS`,
  so a Page 1 check never reads flash and Page 1 is never erased by
  `EE_Format` or `EE_Init`.
- `EE_ReadVariable` stops at `PageStartAddress + 2`, so the first entry of the
  Page 1 data page, written by the transfer that triggered it, is unreadable.
- After a Page 1 → Page 0 transfer, `EE_PageTransfer` erases `PAGE1_ID`
  instead of the Page 1 header, leaving both pages marked `VALID`. The next
  `EE_Init` reformats and the stored configuration is lost.

Decision (2026-12-08): keep the C behaviour exactly. Revisit before relying on
`saveConfig` for calibration or current/speed limits on the robot.

- [ ] Revisit: decide whether to fix the header to 2 KiB page numbering and
      regenerate the EEPROM layout, or to keep the C layout for compatibility.

## Port order

1. **Done** — clock, GPIO subset, SysTick, buzzer/LED, startup, fixed-point
   helpers, input mapping.
2. **Done** — config module (`core/src/config.rs`): `config.h` constants for
   the active build.
3. **Done** — input plumbing (`core/src/input.rs`, `core/src/comms.rs`):
   `Input_Lim_Init`, `checkInputType`, `calcInputCmd`, `calcAvgSpeed`,
   `SerialCommand`, `RxRing`, `readInputRaw`, `handleTimeout`, `readCommand`.
4. **Done** — EEPROM + config persistence (`core/src/eeprom.rs`,
   `core/src/persist.rs`): `EE_*`, `saveConfig`, the `Input_Init` EEPROM
   branch, host-tested against a RAM-backed emulated flash page; the STM32
   flash backend is `fw/src/flash.rs`.
5. **Done (link layer + feedback)** — USART2 init, DMA1 ch6/ch7, the USART2
   and DMA interrupts, `usart2_rx_check`, `usart2_rx_restart`,
   `HAL_UART_ErrorCallback` (`fw/src/usart.rs`), the packed `Feedback` record
   (`core/src/feedback.rs`) and its 10 ms schedule with the C stuck-transmit
   recovery (`fw/src/control.rs`). The debug console is compiled out of this
   variant.
6. **Done (configuration)** — `MX_TIM_Init`, `MX_ADC1_Init`, `MX_ADC2_Init`,
   the TIM8 offset and the DMA channel (`fw/src/tim.rs`, `fw/src/adc.rs`). The
   PWM timers run with `CCR = 0` (braked) until the control loop arms them, and
   `fw/src/main.rs` starts the ADCs with the same `HAL_ADC_Start` pair as
   `main.c`.
7. **Done** — FOC: `bldc.c` helpers, `BLDC_controller_data.c`, then
   `BLDC_controller.c` 1:1, validated with golden vectors recorded from the C
   build.
8. **Done** — main loop and power: arming, timeout/poweroff, inactivity,
   feedback, `poweroffPressCheck`, `adcCalibLim`, `updateCurSpdLim`, the STM32
   flash backend (`fw/src/flash.rs`) and the buffer/current calculations
   (`core/src/control.rs`, `fw/src/control.rs`).
9. **Hardware validation** — wheels lifted, pack disconnect within reach,
   explicit approval to flash. Flash the Rust BIN, then compare against `v0.03`
   with the same bench script:
   - [ ] Boot melody, LED and the button-release gate match.
   - [ ] Power-button latch, inactivity poweroff and `poweroffPressCheck`.
   - [ ] 230400 baud command decode and the 30-byte feedback frame at 10 ms.
   - [ ] Arming, drive filter, tank steering and the beep/emergency chain.
   - [ ] Current calibration, battery and board-temperature telemetry.
   - [ ] FOC response at a low `motor_speed_limit`; no overcurrent, no heating.
   - [ ] `saveConfig` survives a power cycle, or the EEPROM quirk below is
         resolved first.

Steps 2–8 are fully host-testable for the pure parts; the register glue is
checked against the C source and compile-tested for the target, and needs the
board to confirm. Step 9 needs the board and explicit approval to flash or
power the motors.

The STM32F103C8T6 dev board is intentionally not used. It has no TIM8, a
different pin map and 1 KiB flash pages, so supporting it would create a second
divergent variant for little gain. All hardware validation happens on the
hoverboard mainboard.

## Verification rules

- Pure logic lives in `r-foc-core` with host tests; hardware glue lives in
  `r-foc-fw` and is cross-built and clippy-checked for `thumbv7m-none-eabi`.
- Integer helpers are checked against the C functions compiled with
  `cc -fwrapv`; the golden vectors are embedded in the Rust tests. The
  generators are `tools/util_oracle.c`, `tools/control_oracle.c` and
  `tools/feedback_oracle.c`.
- The generated controller is only accepted when its step output matches the C
  build bit for bit on recorded golden vectors.
- No module is added as a stub: a layer is either fully translated with its
  call sites and tests, or it is not created yet.
