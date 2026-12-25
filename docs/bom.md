# Bill of materials

Ownership: part specifications live in `docs/hardware.md`; pins and cables in
`docs/wiring.md`; part counts here. Everything in the table is physically owned.

| # | Part | Qty | Source | Notes |
|---|---|---|---|---|
| 1 | Hoverboard mainboard (STM32F103RCT6) | 1 | Donor hoverboard | Only board that drives the hub motors |
| 2 | Hub motor with 3 hall sensors | 2 | Donor hoverboard | Inspect harness for chafing |
| 3 | 10s2p Li-ion battery with BMS | 1 | Donor hoverboard | Handle as high-energy source |
| 4 | Power button harness | 1 | Donor hoverboard | Momentary, firmware-held latch |
| 5 | Charge port harness | 1 | Donor hoverboard | BMS charge input harness |
| 6 | 4-pin hoverboard cable | 2 | Donor hoverboard | Left and right; 12/15 V stays live |
| 7 | Raspberry Pi Pico 2 W | 1 | Owned | Main real-time bridge and safety authority |
| 8 | BetaFPV LiteRadio 3 Pro TX | 1 | Owned | Radio arming source |
| 9 | RadioMaster XR1 RX | 1 | Owned | Verify TX/RX pads on bench |
| 10 | Bosch BNO055 module | 1 | Owned | Verify I2C address on bench |
| 11 | LM2596HVS buck, ≥60 V in to 5.0 V out | 1 | Owned | 2 A branch fuse; feeds everything except the mainboard |
| 12 | ST-Link compatible probe | 1 | Owned | SWD, no NRST wire |
| 13 | Logic analyser | 1 | Owned | Jitter and timing measurement on a spare GPIO |
| 14 | Multimeter | 1 | Owned | Required for `docs/wiring.md` verification |
| 15 | Raspberry Pi Zero 2 W mission computer | 1 | Owned | Web UI and arm-flagged setpoint heartbeat; on the 5.0 V buck rail; the Pico decides |
| 16 | VL53L5CX-class 8×8 ToF module | 1 | Owned | Forward assist on I2C0; 3.3 V I/O, onboard 5-pin LDO |
| 17 | LDROBOT STL-27L (D800) 360° LiDAR with CP2102 USB adapter | 1 | Owned | Pi USB OTG, `/dev/xbot-lidar`; 5 V through adapter VBUS; no motor control over USB; [`lidar.md`](lidar.md) |
| 18 | Silicon diode (1N4007) | 1 | Owned | Drops the WS2812B `VDD` rail so 3.3 V GP6 data meets the pixel input threshold |
| 19 | INMP441-class I2S MEMS microphone | 1 | Owned | Mono, 3.3 V, Pi GPIO18/19/20, card `xbotmic`; capture-only, noise log |
| 20 | TI BQ34Z100-G1 battery gauge | 1 | Owned | I²C `0x55` on Raspberry Pi I2C1; 10s2p configuration, voltage/current calibrated and sealed; [`bq34z100.md`](bq34z100.md) |
| 21 | Gauge divider and decoupling set | 1 | Owned | 1 MΩ top, 22 kΩ bottom, 0.1 µF `BAT`–`VSS`; 0.1 µF `REGIN`–`VSS`, 1 µF `REG25`–`VSS` |
| 22 | Salvaged vacuum-cleaner battery board with `R005` 5 mΩ shunt | 1 | Salvaged | Low-side gauge shunt fitted; verify resistance, full-range current calibration and thermal margin at ≤20 A |
| 23 | MAX98357A-class I2S amplifier module | 1 | Owned | Mono BTL, 5.0 V, Pi GPIO18/19/21/16, card `xbotmic` playback; [`voice.md`](voice.md) |
| 24 | Speaker set for MAX98357A output | 1 set | Owned | 4 Ω or higher combined load across `OUT+`/`OUT-` |

Gauge installation uses the salvaged 5 mΩ `R005` shunt with 2 × 100 Ω filter
resistors and a differential 0.1 µF capacitor; current sensing is calibrated
at 1.002 A, while full-range and thermal checks are pending.

Excluded: both donor sideboards, deck and plastic covers.
