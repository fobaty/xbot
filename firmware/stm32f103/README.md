# STM32F103 firmware (pinned C tree)

The STM32F103 keeps the power stage and FOC/current loop. During bring-up it
runs a patched third-party C firmware in speed/`SPD_MODE` configuration.

## Status

Both trees are committed. `eferu-foc/` is the pristine upstream snapshot at
`efb438b`; `xbot-fork/` is that tree plus the recorded patches under `patches/`.
Provenance and regeneration steps are in `SOURCES.md`.
`xbot-fork/` is the only tree that XBOT builds. It was flashed on 2026-11-30
and verified by read-back, but has not been powered-tested on the bench.

## Build and flash procedure

1. Build from the repository root:

   ```sh
   make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
   ```

   Recorded on 2026-11-29: zero warnings, `build/hover.bin` (32 KB),
   `build/hover.elf`, `text 32024 / data 460 / bss 3152`. Build output is ignored
   by git.
2. Flash with ST-Link, holding the power button during write because no NRST
   wire is connected:

   ```sh
   make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART flash
   ```

   This runs `st-flash --reset write build/hover.bin 0x8000000`. Executed on
   2026-11-30 with the power button held during the write; st-link verification
   and a separate read-back both matched `build/hover.bin`.
3. Speed/`SPD_MODE`, the 230400 baud rate, the 100 ms command timeout and the
   XBOT current/speed limits are already set in the build tree from
   `robot.toml`. Do not change pins or the byte layout without updating their owners: `docs/wiring.md` and `docs/protocol.md`.
4. Exercise speed commands and hall feedback with wheels lifted and the kill
   switch reachable.

## UART recovery (patch 0003)

The vendor HAL aborts the USART2 receive DMA on any noise, framing or overrun
error and never re-arms it, and `HAL_UART_Transmit_DMA` leaves `gState` busy
when the DMA start races the previous completion. Either wedges the feedback
link until a power cycle while the motor loop keeps running. `patches/0003`
re-arms RX from `HAL_UART_ErrorCallback` and aborts a transmit that has not
completed within 10 ms.

## Reference only

`https://github.com/patoGarces/Proyecto-Final-HoverRobot-ESP32` documents a
proven control/telemetry approach. Its relevant control changes are captured in
`patches/0001`; the ESP32 pin map is not used.
