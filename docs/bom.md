# Bill of materials

Ownership: part specifications live in `docs/hardware.md`; pins and cables in
`docs/wiring.md`; part counts here. Everything in the table is physically owned.
The short list under **Not yet owned** is required by the design but must not be
ordered without explicit user approval.

| # | Part | Qty | Source | Notes |
|---|---|---|---|---|
| 1 | Hoverboard mainboard (STM32F103RCT6) | 1 | Donor hoverboard | Only board that drives the hub motors |
| 2 | Hub motor with 3 hall sensors | 2 | Donor hoverboard | Inspect harness for chafing |
| 3 | 10s2p Li-ion battery with BMS | 1 | Donor hoverboard | Handle as high-energy source |
| 4 | Power button harness | 1 | Donor hoverboard | Momentary, firmware-held latch |
| 5 | Charge port harness | 1 | Donor hoverboard | Includes charge-detect line |
| 6 | 4-pin hoverboard cable | 2 | Donor hoverboard | Left and right; 12/15 V stays live |
| 7 | Raspberry Pi Pico 2 W | 1 | Owned | Main real-time bridge and safety authority |
| 8 | BetaFPV LiteRadio 3 Pro TX | 1 | Owned | Only arming source |
| 9 | RadioMaster XR1 RX | 1 | Owned | Verify TX/RX pads on bench |
| 10 | Bosch BNO055 module | 1 | Owned | Verify I2C address on bench |
| 11 | LM2596HVS buck, ≥60 V in to 5.0 V out | 1 | Owned | 2 A branch fuse; feeds everything except the mainboard |
| 12 | Main fuse ~30–40 A | 1 | Owned | In battery line |
| 13 | Latching kill switch | 1 | Owned | Hardware emergency stop |
| 14 | ST-Link compatible probe | 1 | Owned | SWD, no NRST wire |
| 15 | Logic analyser | 1 | Owned | Jitter and timing measurement on a spare GPIO |
| 16 | Multimeter | 1 | Owned | Required for `docs/wiring.md` verification |
| 17 | Raspberry Pi Zero 2 W mission computer | 1 | Owned | Web UI and arm-flagged setpoint heartbeat; on the 5.0 V buck rail; the Pico decides |
| 18 | VL53L5CX-class 8×8 ToF module | 1 | Owned | Forward assist on I2C0; 3.3 V I/O, onboard 5-pin LDO |
| 19 | LDROBOT STL-27L (D800) 360° LiDAR with CP2102/ESP8266 adapter | 1 | Owned | Pi USB OTG, `/dev/xbot-lidar`; 5 V through adapter VBUS; [`lidar.md`](lidar.md) |

## Not yet owned

| Part | Qty | Purpose | Note |
|---|---:|---|---|
| 74AHCT125 or 74AHCT1G125, TTL input thresholds, 5.0 V supply | 1 | 3.3 V GP6 data to the 5.0 V WS2812B `DIN` | Required by [`wiring.md`](wiring.md); do not order without explicit user approval |

Excluded: both donor sideboards, deck and plastic covers.
