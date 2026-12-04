# XBOT STM32F103 build tree

This is the only STM32 firmware tree that XBOT builds and flashes. It is
generated from `../eferu-foc/` by applying `../patches/0001` through
`../patches/0004`; see `../SOURCES.md` for hashes and regeneration steps.

Configuration relevant to XBOT, all in `Inc/config.h`:

- `VARIANT_USART`: USART2 on the left cable, `CONTROL_SERIAL_USART2` plus
  `FEEDBACK_SERIAL_USART2`, sideboards disabled.
- `CTRL_TYP_SEL = FOC_CTRL`, `CTRL_MOD_REQ = SPD_MODE`, `TANK_STEERING`:
  independent wheel speed commands from the Pico, with no upstream mixer.
- `USART2_BAUD = 230400`, `SERIAL_START_FRAME = 0xABCD`.
- `SERIAL_TIMEOUT = 20` main-loop ticks of 5 ms = 100 ms, matching
  `robot.toml` `command_timeout_ms`.
- `I_MOT_MAX = 10`, `I_DC_MAX = 12`, `N_MOT_MAX = 400`, mirroring
  `robot.toml` `motor_current_limit_a` and `wheel_speed_limit_rpm`.
- `FLASH_WRITE_KEY = 0x1002`: stored donor calibration is ignored in favour of
  the values in this tree, so a bench run is deterministic.
- Motors enable only when the command carries `enable = 1` and both inputs are
  near centre, which keeps the first powered test inert until the Pico sends an
  explicit enable.

The wire format is owned by `docs/protocol.md` at the repository root. This
tree is read-only apart from a reviewed patch under `firmware/stm32f103/patches/`.
Only build inputs are tracked; upstream documentation and prebuilt CMSIS
binaries are excluded as described in `../SOURCES.md`. Never edit this tree in
place for a one-off bench change.
