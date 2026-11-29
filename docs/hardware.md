# Hardware inventory and specifications

This file owns hardware identity and part specifications. Pin and cable facts
are owned by `docs/wiring.md`; tunable numbers by `robot.toml`; wire layouts by
`docs/protocol.md`.

Every statement in this document is **UNVERIFIED — bench check required** until
a physical measurement is logged here with date and method. The parts are
physically owned; no duplicates are to be ordered and no unlisted hardware is
assumed.

## Reused from the donor hoverboard

| Item | Specification | Role |
|---|---|---|
| Mainboard | STM32F103RCT6, Cortex-M3 72 MHz, 256 KB flash, 48 KB RAM, 12 MOSFETs in two 3-phase bridges | FOC, current limits, power latch, telemetry |
| Hub motor (×2) | Direct drive, ~350 W each, 3 hall sensors each, 6.5 in wheel | Drive and speed feedback |
| Battery | 10s2p Li-ion, 36 V nominal, 42.0 V full, ~30 V cutoff, 4.4 Ah, ~158 Wh, integrated BMS | Energy |
| Power button | Momentary, firmware-held latch on PA5 | Power on/off; not an emergency stop |
| Charge port | BMS input plus charge-detect line to PA12 | Charging and interlock |
| Motor/hall harness (×2) | Original 3-phase + 5-wire hall | Inspect for chafing |

Wheel radius and voltage/current/tilt limits are configuration values in
`robot.toml`, not restated here.

Discarded: both sideboards, deck and plastic covers. The sideboards are UART
slaves with their own MCU/IMU/LEDs and transmit on the same two signal wires now
used by the mainboard link; they remain disconnected.

## Added parts

| Item | Specification | Role |
|---|---|---|
| Pico 2 W | RP2350, dual Cortex-M33 150 MHz, FPU, 520 KB SRAM, 4 MB flash, 2 UART + PIO, CYW43439 | Balance, arbitration, IMU, radio, links |
| Radio TX | BetaFPV LiteRadio 3 Pro, ExpressLRS 2.4 GHz, 8 ch | Operator input; only arming source |
| Radio RX | RadioMaster XR1, ExpressLRS 2.4 GHz, CRSF | CRSF into Pico UART1 |
| IMU | Bosch BNO055, 9-DOF with onboard fusion | Tilt and tilt rate; period in `robot.toml` |
| DC-DC | ≥60 V input, 5 V / 1.5 A output, 2 A branch fuse | Pico, XR1, BNO055 |
| Protection | ~30–40 A main fuse, latching kill switch in battery line | Real emergency stop |

## Electrical facts

- The BNO055 runs in `IMUPLUS` mode (accelerometer + gyro). Magnetometer heading
  is corrupted by motor current, so it is not used.
- Regeneration occurs when leaning back. Start runs at ~90 % charge and keep
  regen current limited.
- The power button is not an emergency stop; the kill switch is.
- All signal wiring is 3.3 V except the STM32 right-cable pair, which is 5 V
  tolerant. The 12/15 V conductor in each hoverboard cable stays live and must
  be insulated and identified by multimeter before use.
- Pico, mainboard and mission computer share one ground at the battery star
  point. Never add a second return through USB while powered.

## Mechanical facts

- Two direct-drive hub motors, 6.5 in wheels, radius in `robot.toml`.
- Kill switch must be reachable during all bench work; wheels lifted first.

## Measurement log

| Date | Fact measured | Instrument | Result | Status |
|---|---|---|---|---|
| — | none yet | — | — | all facts pending |
