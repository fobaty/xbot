# Wiring — single source of truth

This file owns every pin, cable, pad assignment and voltage statement in XBOT.
No other document may introduce a different pin or cable fact. Numbers that are
configuration values (limits, periods, rates) live in `robot.toml`; wire byte
layouts live in `docs/protocol.md`.

## Donor sideboards

Both donor sideboards are discarded and must stay disconnected. They contain
their own MCU/IMU/LEDs and transmit on the same two signal wires now used by the
mainboard link.

## Cables

Two original 4-pin hoverboard cables are reused.

| Conductor | Left cable | Right cable |
|---|---|---|
| GND | Shared star point | Shared star point |
| 12/15 V | Stays live; insulate and identify by multimeter | Stays live; insulate and identify by multimeter |
| Signal A | STM32 PA2 TX → Pico GP13 RX | STM32 PB10 / PB11 (I2C2 or USART3) |
| Signal B | STM32 PA3 RX ← Pico GP12 TX | STM32 PB10 / PB11 (I2C2 or USART3) |

The 12/15 V conductor is never connected to the Pico or the mission computer.
All signal wiring is 3.3 V except the right cable's PB10/PB11 pair, which is
5 V tolerant on the STM32 side.

Grounding rule: Pico, mainboard and mission computer share exactly one ground
at the battery star point. Never add a second return path through USB while the
system is powered.

## Power distribution

The STM32F103 mainboard runs from the pack directly, as in the donor. A single
LM2596HVS buck steps the pack down to 5.0 V and feeds every added electronic
load:

| Load | Supply |
|---|---|
| Pico 2 W | 5.0 V buck rail |
| Raspberry Pi Zero 2 W | 5.0 V buck rail |
| RadioMaster XR1 | 5.0 V buck rail |
| Bosch BNO055 | 5.0 V buck rail (module regulator) |
| Forward ToF (VL53L5CX) | 5.0 V buck rail (`VIN`, module LDO) |
| Smart LED strip (WS2812B) | 5.0 V buck rail (`VDD`); data through a 5 V level shifter |
| LiDAR STL-27L | 5.0 V buck rail through the Pi USB port (adapter VBUS) |

The buck branch is fused at 2 A. The 12/15 V conductor in each 4-pin hoverboard
cable stays insulated and is never used as a module or logic supply. The Pico
and the mission computer share the same 5.0 V output, so a Raspberry Pi load
spike is also a Pico supply disturbance; the planned rail split is W2 in
[`plan.md`](plan.md).

## STM32F103 pin map

Package: STM32F103RCT6.

| Pin | Function | Use |
|---|---|---|
| PA2 | USART2 TX | Left cable: feedback out to Pico GP13 |
| PA3 | USART2 RX | Left cable: command in from Pico GP12; 3.3 V only, not 5 V tolerant |
| PB10 | USART3 TX / I2C2 SCL | Right cable: reserved for a future hip link; 5 V tolerant |
| PB11 | USART3 RX / I2C2 SDA | Right cable: reserved for a future hip link; 5 V tolerant |
| PA13 | SWDIO | ST-Link, or the Pi SWD fallback |
| PA14 | SWCLK | ST-Link, or the Pi SWD fallback |
| PA1 | GPIO input | Power button, active high |
| PA4 | GPIO output | Buzzer, active high |
| PB2 | GPIO output | Status LED, lit after startup melody |
| PA5 | GPIO output | Power latch, held high by firmware |
| PA12 | GPIO input | Charge detect, interlock line |
| PB5 | Hall U input | Left hall, active low |
| PB6 | Hall V input | Left hall, active low |
| PB7 | Hall W input | Left hall, active low |
| PC10 | Hall U input | Right hall, active low |
| PC11 | Hall V input | Right hall, active low |
| PC12 | Hall W input | Right hall, active low |
| PC6 | TIM8 CH1 | Left phase U PWM |
| PC7 | TIM8 CH2 | Left phase V PWM |
| PC8 | TIM8 CH3 | Left phase W PWM |
| PA7 | TIM8 CH1N | Left phase U complement |
| PB0 | TIM8 CH2N | Left phase V complement |
| PB1 | TIM8 CH3N | Left phase W complement |
| PA8 | TIM1 CH1 | Right phase U PWM |
| PA9 | TIM1 CH2 | Right phase V PWM |
| PA10 | TIM1 CH3 | Right phase W PWM |
| PB13 | TIM1 CH1N | Right phase U complement |
| PB14 | TIM1 CH2N | Right phase V complement |
| PB15 | TIM1 CH3N | Right phase W complement |
| PC2 | ADC12_IN10 | Battery voltage divider |
| PC0 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PC1 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PC3 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PC4 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PC5 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PA0 | ADC | Phase/DC current, dual ADC1/ADC2 sampling |
| PB8 | I2C1 SCL | Not routed; unused |
| PB9 | I2C1 SDA | Not routed; unused |
| CAN | Controller | Not routed; unused |

No NRST wire is connected. Hold the power button during firmware write.

## Pico 2 W pin map

Board: Raspberry Pi Pico 2 W (RP2350). Link rates are owned by `robot.toml`;
CRSF channel map by `docs/protocol.md`. Pins not present in the assembled
harness are recorded as reserved below and carry no active signal.

Rows follow the physical 40-pin order: pin 1 is the top-left pad next to the USB
connector, pins 1–20 run down the left edge, and pins 21–40 run back up the right
edge. All 40 header pins are listed: power, GND, analog and every GPIO. A pin
with no wire is marked `unused`, and GP29 is not on the header at all.

| Pin | Name | Function | Peer | Notes |
|---|---|---|---|---|
| 1 | GP0 | unused | — | Not wired |
| 2 | GP1 | unused | — | Not wired |
| 3 | GND | GND | GND | Ground |
| 4 | GP2 | I2C1 SDA | BNO055 SDA | Rate in `robot.toml`; module pull-ups |
| 5 | GP3 | I2C1 SCL | BNO055 SCL | Rate in `robot.toml` |
| 6 | GP4 | UART1 TX | XR1 RX | CRSF rate in `robot.toml`; XR1 pads as documented |
| 7 | GP5 | UART1 RX | XR1 TX | CRSF rate in `robot.toml`; XR1 pads as documented |
| 8 | GND | GND | GND | Ground |
| 9 | GP6 | PIO0 WS2812 data | Smart LED strip `DIN` | Through a 74AHCT125 level shifter; strip `VDD` is 5.0 V |
| 10 | GP7 | unused | — | Not wired |
| 11 | GP8 | unused | — | Not wired |
| 12 | GP9 | unused | — | Not wired |
| 13 | GND | GND | GND | Ground |
| 14 | GP10 | unused | — | Not wired; also the retired timing-marker pin |
| 15 | GP11 | GPIO input | STM32 PA12 | Charge detect; reserved, unimplemented in step 4 |
| 16 | GND | GND | GND | Ground |
| 17 | GP12 | UART0 TX | STM32 PA3 (USART2 RX) | Command frames, left cable |
| 18 | GP13 | UART0 RX | STM32 PA2 (USART2 TX) | Feedback frames, left cable |
| 19 | GP14 | unused | — | Not wired |
| 20 | GP15 | unused | — | Not wired |
| 21 | GP16 | PIO UART TX | RPi GPIO15 RX | Mission link; rate in `robot.toml` |
| 22 | GP17 | PIO UART RX | RPi GPIO14 TX | Mission link; rate in `robot.toml` |
| 23 | GND | GND | GND | Ground |
| 24 | GP18 | GPIO output | VL53L5CX `LPn` | High enables the sensor's I2C interface |
| 25 | GP19 | reserved input | VL53L5CX `INT` | Optional; the firmware polls data-ready instead |
| 26 | GP20 | I2C0 SDA | VL53L5CX SDA | Dedicated ToF bus; 3.3 V only |
| 27 | GP21 | I2C0 SCL | VL53L5CX SCL | Dedicated ToF bus; rate in `robot.toml` |
| 28 | GND | GND | GND | Ground |
| 29 | GP22 | unused | — | Not wired |
| 30 | RUN | Reset | — | Pulled up on the board; not wired |
| 31 | GP26 | unused | — | Not wired; analog channel ADC0 |
| 32 | GP27 | unused | — | Not wired; analog channel ADC1 |
| 33 | GND | GND | GND | Ground |
| 34 | GP28 | unused | — | Not wired; analog channel ADC2 |
| 35 | ADC_VREF | ADC reference | — | 3V3 through the board filter; not wired |
| 36 | 3V3(OUT) | 3.3 V regulator output | — | Output only; no load connected |
| 37 | 3V3_EN | Regulator enable | — | Pulled up on the board; not wired |
| 38 | GND | GND | GND | Ground |
| 39 | VSYS | DC supply input | — | Not wired; the board is fed through VBUS |
| 40 | VBUS | 5.0 V supply input | 5.0 V buck rail | Robot supply, also the USB 5 V node when the console cable is attached |
| USB | USB | CDC-ACM | Host PC | `xbot-console`, debug only |
| USB | USB (BOOTSEL) | Mass storage | Host PC | UF2 flashing; fallback method |
| SWD | DEBUG SWDIO / SWCLK | SWD | Mission Raspberry Pi | Primary flashing path and debug |

The ToF group GP18–GP21 is contiguous on the header, with GND on both sides, so
one four-way pigtail reaches the module without crossing other signals.

No timing-marker pin is assigned: the balance-step toggle is not wired, and any
jitter measurement uses a spare GPIO when it happens.

Unused GPIOs stay free for future wiring. Keep GP23–GP25 and the regulator pins
free; GP29 is not exposed on the header.

## Smart LED strip

The indicator is a WS2812B-compatible strip, currently cut to one pixel and
driven by PIO0 state machine 2 with one DMA channel. Three conductors reach it:

| Strip pad | Connection | Note |
|---|---|---|
| `VDD` | Fused 5.0 V buck rail | One pixel draws at most about 60 mA at full white; at the configured brightness the average is a few mA, and full white appears only during the boot sweep |
| `GND` | Battery star point | Same return as the Pico and the buck |
| `DIN` | GP6 through a 74AHCT125 level shifter | The shifter runs from 5.0 V; its output drives `DIN`, `OE` tied low |

Gate wiring for the quad 74AHCT125: `1A` ← GP6, `1Y` → `DIN`, `1OE` → `GND`,
`VCC` → 5.0 V with a 100 nF decoupling capacitor at the package, `GND` → star
point, and the unused gates disabled with `nOE` at 5.0 V and inputs at `GND`. A
single-gate 74AHCT1G125 is the
same circuit and is enough for one pixel; either part is acceptable. The shifter
is required: with `VDD` at 5.0 V a WS2812B input high is about
0.7 × `VDD` = 3.5 V, above the Pico's 3.3 V logic. A 3.3 V data line is outside
the pixel's input specification even though many pixels happen to work. Never
power the strip from the Pico 3V3 rail: the strip is a 5 V part and its current
belongs on the fused buck branch. The strip chain may grow; the GPIO, the
shifter and the PIO program are unchanged, only the pixel count in the driver
does.

The shifter is not in the parts bin yet; it is the single **Not yet owned** item
in [`bom.md`](bom.md).

### Signal codes

One pixel carries seven codes. The order below is the priority: the first match
wins, because every later code assumes the earlier ones are nominal.

| Code | Colour | Pattern | Condition |
|---|---|---|---|
| Fault | orange | two 80 ms pulses 120 ms apart, repeated every second | `FAULT` or `E_STOP` latched |
| Low pack | amber | one 100 ms tick every two seconds | newest frame reports a pack at or below `[voltage] warn_v` |
| Link lost | violet | one 200 ms pulse every second | no mainboard frame inside `[timing] command_timeout_ms`, after at least one frame since boot |
| Forward | blue | blink at `[indicator] blink_period_ms` | measured forward speed at or above `motion_rpm`, armed or not |
| Reverse | red | blink at `[indicator] blink_period_ms` | measured forward speed at or below `-motion_rpm`, armed or not |
| Armed, still | yellow | blink at `[indicator] blink_period_ms` | `BALANCE` or `DAMPING` and no measured motion: the bridges are energised |
| Disarmed | green, half scale | steady | any other state, including `IDLE` and self-test |

The link code needs one frame first: on a bench with no mainboard the pixel stays
dim green instead of reporting a link that was never established. Fault, low pack
and link outrank everything; motion outranks the armed state, so a rolling armed
robot shows its direction rather than the yellow blink; with no motion the armed
state outranks the disarmed colour. A blinking blue pixel therefore always means
"the wheels are turning and nothing more urgent is wrong".

### Bench check without a mainboard

The pixel shows measured motion, so with the STM32 absent it stays dim green and
the console is the only way to light it. Over the USB console:

```text
LED BLUE     -> steady blue, reply OK BLUE
LED RED      -> steady red, reply OK RED
LED OFF      -> dark, reply OK OFF
LED AUTO     -> the status policy again, reply OK AUTO
```

A dark pixel after `LED BLUE` means the wiring, not the motion policy: check the
5.0 V rail at `VDD`, the shared ground, and the high level on `DIN`. With the
diode bench trick the high level must still reach about 3.0 V at the pixel. The
override is RAM only and a reboot returns to `LED AUTO`.

Boot runs a full-brightness red-green-blue sweep, 120 ms per colour, before the
motion policy takes over. A pixel that never lights during that sweep has no
firmware path left to blame: the strip is powered, driven by PIO0 SM2 through
DMA, and the data line is the only remaining suspect. Every policy or override
colour change also logs one line, `indicator RRGGBB`, so `LOG ON` or `LOG DUMP`
shows whether the firmware asked for a colour at all. The boot sweep runs before
the console can attach, so it is not in the ring.

A temporary setup that skips the shifter and feeds `DIN` straight from GP6, with
the strip supplied through a silicon diode, is outside the pixel's input
specification. It is good enough to prove the driver, the PIO timing and the
wiring on a desk, but it is not the build configuration; see the alternatives
below before the robot leaves the bench.

### Level-shifter alternatives

The 74AHCT125/1G125 is the preferred part. Other options:

- 74LVC1T45 or 74LVC2T45: dual-supply, non-inverting, 3.3 V on the A side and
  5.0 V on the B side.
- Emergency bench trick: feed the strip `VDD` through a silicon diode from the
  5.0 V rail. At 4.3 V the input high threshold falls to 0.7 × 4.3 = 3.0 V, so a
  3.3 V GPIO usually drives it. The diode must carry the pixel current and the
  margin is thin; measure it before trusting it.
- Do not use a 74HC125 powered at 5.0 V: its input high threshold is 3.5 V. The
  part needs TTL thresholds (HCT/AHCT) or dual supplies (LVC).
- The PC917X high-speed optocoupler is not suitable: its output is an inverting
  open-collector stage and its typical propagation delay is 0.3 µs, close to the
  0.4 µs WS2812 `T0H`, so both the polarity and the timing margin are wrong for
  this link. Isolation buys nothing on a common-ground robot, and the LED needs
  more drive current than a GPIO should source continuously.
- Powering the WS2812B from 3.3 V is outside its 3.5 V minimum; do not.
- A series resistor does not shift a level: the pixel input is high-impedance, so
  no current flows and `DIN` still sees 3.3 V. A 33–100 Ω resistor belongs in
  series with a real shifter as edge damping, never instead of it; 330 Ω only
  slows the edges further.

## Raspberry Pi pin map

Board: Raspberry Pi Zero 2 W, 40-pin header. On the robot the mission-link pins
below and the SWD link in the next section are assigned; every other header pin
stays free. Header numbering and GPIO names follow the reference diagram in
[`hardware.md`](hardware.md).

| Header pin | GPIO | Function | Peer | Notes |
|---|---|---|---|---|
| 8 | GPIO14 | UART0 TX | Pico GP17 RX | Mission link, RPi transmit direction |
| 10 | GPIO15 | UART0 RX | Pico GP16 TX | Mission link, RPi receive direction |
| 6 | GND | Ground | Battery star point | Shared return; no second path through USB |

Signal conductors are 3.3 V logic. The Pi UART is enabled with the serial
console removed, as [`deploy/mission/install.sh`](../deploy/mission/install.sh)
configures; the link rate lives in `robot.toml`.

### Raspberry Pi USB — LiDAR

The 360° LiDAR hangs on the Pi micro-USB **OTG data port**, not the `PWR IN`
port, through the kit adapter (CP2102 + ESP8266, USB ID `10c4:ea60`). The adapter
is the only connection; no Pi GPIO, UART or PWM is used, so the GPIO14/15 mission
link stays untouched.

| Connection | Peer | Note |
|---|---|---|
| Pi micro-USB OTG | adapter USB plug | Stable name `/dev/xbot-lidar` from a udev rule |
| adapter USB VBUS | LiDAR P5V, pin 4 | 5.0 V buck rail through the 2 A branch fuse |
| adapter UART RX | LiDAR TX, pin 1 | 3.3 V, one-way, 921 600 8N1, no flow control |
| adapter GND | LiDAR GND, pin 3 | Same supply domain through the Pi USB port |
| adapter ESP8266 | LiDAR PWM, pin 2 | Motor speed; rotation commands `"0"`/`"1"` over USB |

Sensor-side pinout, protocol and driver: [`lidar.md`](lidar.md). The adapter's
ground arrives through the same Pi USB port, so it does not add a second return
path. Plugging the adapter into a laptop while the robot is powered does.

## Pico SWD link (Raspberry Pi)

The mission Raspberry Pi drives the Pico's SWDIO and SWCLK, so the Pico is flashed
from the Pi as the primary path; USB BOOTSEL is the fallback. On the bench a
separate Pi and Pico 2 W are wired the same way. The Pico runs from its own
supply, the Pi from its own supply, and the SWD link is only ground and the two
SWD signals.

| RPi header pin | GPIO | Pico DEBUG pad | Note |
|---|---|---|---|
| 19 | GPIO10 (SPI0 MOSI) | SWDIO | Through a 1 kOhm resistor |
| 21 | GPIO9 (SPI0 MISO) | SWDIO | Direct; the resistor ties both SPI data lines into the bidirectional SWDIO |
| 23 | GPIO11 (SPI0 SCLK) | SWCLK | Direct |
| 25 | GND | GND | Single return; no USB data cable between the boards |

The resistor is what lets one SPI data line drive SWDIO while the other reads it.
Do not connect the Pi 3.3 V rail to the Pico. SPI0 is bit-banged into an SWD
transport by OpenOCD's `linuxspidev` driver, so header pin 24 (CE0) stays free.

The same conductors serve the mainboard when no ST-Link is available: PA13 is
SWDIO and PA14 is SWCLK, and OpenOCD writes the BIN at `0x08000000`.

## Connection facts

- The 12/15 V conductor in each 4-pin cable is identified and insulated.
- PA2/PA3 ↔ GP13/GP12 carry the left cable signals at 3.3 V.
- PB10/PB11 are 5 V tolerant on the STM32 side and reserved for a future hip
  link; the optional debug bridge is not used.
- The mainboard UART rate is 230400, from the pinned firmware source.
- XR1 TX/RX pads are assigned as documented; receiver label order is not used
  as evidence.
- The BNO055 is at 0x28 or 0x29; the firmware probes both at boot.
- The ToF is fixed at 0x29 and never shares I2C1 with the BNO055.
- The ToF module input is `VIN` from the fused 5.0 V LM2596HVS branch, not the
  Pico 3V3 rail; its 5-pin LDO output and the idle SDA/SCL levels must read
  3.3 V before the Pico is connected. Pico GPIO are not 5 V tolerant.
- PA12 charge detect reaches GP11; GP11 is reserved and unimplemented in step 4.
- Hall sensors are active low on both motors.
- Pico, mainboard and mission computer share one star-point ground, with no USB
  ground loop.
- The LiDAR uses the Pi USB OTG data port only; its 5 V comes from the fused buck
  rail through the adapter's VBUS, never from the Pi 3V3 rail.
- The adapter enumerates as `10c4:ea60` and is bound to `/dev/xbot-lidar`; the
  mission link keeps GPIO14/GPIO15.
- The WS2812B strip takes `VDD` from the fused 5.0 V branch, `GND` from the star
  point and `DIN` from GP6 through the 74AHCT125; its 3.3 V side never sees 5 V.
- The Pico is flashed over SWD from the mission Raspberry Pi by default; USB
  BOOTSEL is the fallback. SWD needs no NRST wire: the link in this file flashes
  through OpenOCD.
