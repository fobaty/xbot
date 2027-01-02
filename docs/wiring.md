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
| Smart LED strip (WS2812B) | 5.0 V buck rail (`VDD`) through a silicon diode; data direct from GP6 |
| MAX98357A amplifier | 5.0 V buck rail (`VIN`); 3.3 V I2S and `SD_MODE` logic |
| LiDAR STL-27L | 5.0 V buck rail through the Pi USB port (adapter VBUS) |
| BQ34Z100-G1 battery gauge | Raspberry Pi 3V3 rail (temporary); 3.3 V LDO directly from the battery planned |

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
| 9 | GP6 | PIO0 WS2812 data | Smart LED strip `DIN` | Direct; strip `VDD` is 5.0 V through a silicon diode |
| 10 | GP7 | unused | — | Not wired |
| 11 | GP8 | unused | — | Not wired |
| 12 | GP9 | unused | — | Not wired |
| 13 | GND | GND | GND | Ground |
| 14 | GP10 | unused | — | Not wired; also the retired timing-marker pin |
| 15 | GP11 | unused | — | Not wired |
| 16 | GND | GND | GND | Ground |
| 17 | GP12 | UART0 TX | STM32 PA3 (USART2 RX) | Command frames, left cable |
| 18 | GP13 | UART0 RX | STM32 PA2 (USART2 TX) | Feedback frames, left cable |
| 19 | GP14 | unused | — | Not wired |
| 20 | GP15 | unused | — | Not wired |
| 21 | GP16 | PIO UART TX | RPi GPIO15 RX | Mission link; rate in `robot.toml` |
| 22 | GP17 | PIO UART RX | RPi GPIO14 TX | Mission link; rate in `robot.toml` |
| 23 | GND | GND | GND | Ground |
| 24 | GP18 | GPIO output | VL53L5CX `LPn` | High enables the sensor's I2C interface; sleep drives it low after `stop_ranging()` |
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
| `VDD` | Fused 5.0 V buck rail through a silicon diode (1N4007) | The diode drops about 0.7 V, so `VDD` sits near 4.3 V and the input high threshold near 3.0 V; one pixel draws at most about 60 mA at full white, and full white appears only during the boot sweep |
| `GND` | Battery star point | Same return as the Pico and the buck |
| `DIN` | GP6 direct | 3.3 V logic against the diode-reduced `VDD` |

GP6 drives `DIN` directly. With `VDD` at a full 5.0 V the pixel input high is
about 0.7 × `VDD` = 3.5 V, above the Pico's 3.3 V logic, so the diode in the
`VDD` line is what makes the direct data connection valid. The diode must carry
the pixel current and the margin is thin; the level margins here are a design
estimate, not a measurement. Never power the strip from the Pico 3V3 rail, and
never power it at a full 5.0 V with GP6 data direct. A series resistor does not
shift a level: the pixel input is high-impedance, so `DIN` still sees 3.3 V. The
strip chain may grow; the GPIO and the PIO program stay the same, only the pixel
count in the driver changes.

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
5.0 V rail before the diode, the diode itself, the shared ground, and the high
level on `DIN`. With the diode in the `VDD` line the high level must still reach
about 3.0 V at the pixel. The override is RAM only and a reboot returns to
`LED AUTO`.

Boot runs a full-brightness red-green-blue sweep, 120 ms per colour, before the
motion policy takes over. A pixel that never lights during that sweep has no
firmware path left to blame: the strip is powered, driven by PIO0 SM2 through
DMA, and the data line is the only remaining suspect. Every policy or override
colour change also logs one line, `indicator RRGGBB`, so `LOG ON` or `LOG DUMP`
shows whether the firmware asked for a colour at all. The boot sweep runs before
the console can attach, so it is not in the ring.

## Raspberry Pi pin map

Board: Raspberry Pi Zero 2 W, 40-pin header. On the robot the mission-link pins
below, the battery-gauge I2C group, the I2S microphone and amplifier group and
the SWD link are assigned; every other header pin stays free. Header numbering
and GPIO names follow the reference diagram in [`hardware.md`](hardware.md).

| Header pin | GPIO | Function | Peer | Notes |
|---|---|---|---|---|
| 8 | GPIO14 | UART0 TX | Pico GP17 RX | Mission link, RPi transmit direction |
| 10 | GPIO15 | UART0 RX | Pico GP16 TX | Mission link, RPi receive direction |
| 6 | GND | Ground | Battery star point | Shared return; no second path through USB |

Signal conductors are 3.3 V logic. The Pi UART is enabled with the serial
console removed, as [`deploy/mission/install.sh`](../deploy/mission/install.sh)
configures; the link rate lives in `robot.toml`.

### Raspberry Pi I2C — BQ34Z100-G1

The pack battery gauge is a TI BQ34Z100-G1 on I2C1 at address `0x55`.
`dtparam=i2c_arm=on` is enabled in `/boot/firmware/config.txt` and the bus is
`/dev/i2c-1`; the Pi's onboard 1.8 kOhm pull-ups are sufficient. The mission
service reads it for the header and Settings page (`GET /api/gauge`) and keeps
its configurable multi-day history and journal energy totals; it is still
outside the Pico telemetry and control path. The Settings **Raspberry Pi
devices** card scans I2C1 with SMBus quick probes and can repeat voltage
register reads via `POST /api/devices/gauge-stability` to check link stability
without changing polling or writing the gauge.

| RPi header pin | GPIO | Function | Gauge pin | Notes |
|---|---|---|---|---|
| 3 | GPIO2 | I2C1 SDA | P3/SDA (14) | 3.3 V logic |
| 5 | GPIO3 | I2C1 SCL | P4/SCL (13) | 3.3 V logic |
| 6 | GND | Ground | VSS (8) | Battery star point after the shunt |
| Pi 3V3 | — | 3.3 V supply | REGIN (6), CE (5) | Temporary branch from the Pi 3V3 rail; final 3.3 V LDO directly from the battery planned |

Gauge support connections:

| Gauge pin | Signal | Connection | Component | Note |
|---|---|---|---|---|
| 2 | VEN | VSS | — | Voltage-translation enable unused |
| 7 | REG25 | VSS | 1 µF | Internal 2.5 V LDO decoupling; do not load |
| 6 | REGIN | 3.3 V | 0.1 µF to VSS | Supply input decoupling |
| 11 | TS | VSS | — | External thermistor not fitted; `TEMPS=0` selects internal sensor |
| 12 | HDQ | — | — | Unused; leave open |
| 1, 3 | P2, P1 | VSS | — | LED outputs unused; tie to VSS per datasheet |

Voltage divider on `BAT` (pin 4):

| Part | Value | Connection | Notes |
|---|---|---|---|
| R_top | 1 MΩ | `P+`/`B+` → `BAT` (pin 4) | 0805/1206 or axial; 0.1 % / 25 ppm preferred; ~1.7 mW at 42 V |
| R_bot | 22 kΩ | `BAT` (pin 4) → `VSS` | Within the 15–25 kΩ bottom-leg range; 0.1 % / 25 ppm preferred |
| C_BAT | 0.1 µF | `BAT` (pin 4) → `VSS` | Place at the IC |

`BAT` absolute maximum is 5.5 V and the ADC input range is 0.05–1 V; never
connect the pack directly to `BAT`. With 1 MΩ / 22 kΩ the voltage at `BAT` is
about 0.744 V at 42 V because the ADC input loads the bottom leg with 100 kΩ
during conversion; divider current is about 41 µA. The current gauge is
calibrated to `Voltage Divider = 46470` (42.000 V on the bench supply reads
42.000 V at no load; earlier divider re-solder calibration used 46581). At 1 A
the divider sits about 0.12 V below the lab supply terminals.

Current shunt (fitted):

| Part | Value | Connection | Notes |
|---|---|---|---|
| R_shunt | 5 mΩ (salvaged `R005`) | BMS `P−` → system star point | Low-side; 2-terminal SMD, tap sense at the pads; ±25 A ADC limit, target ≤20 A (about 2 W) |
| R_SRP | 100 Ω | BMS side of shunt → `SRP` (pin 9) | Symmetrical twisted pair |
| R_SRN | 100 Ω | Star side of shunt → `SRN` (pin 10) | Symmetrical twisted pair |
| C_SR | 0.1 µF | `SRP` (pin 9) ↔ `SRN` (pin 10) | Differential, at the IC |

The shunt must be the only path between BMS `P−` and the system star point;
`VSS` and the Pi ground stay on the star side after the shunt. Connect `SRP` to
the BMS `P−` side and `SRN` to the star side; in TI convention discharge reads
negative in `Current()`. Verify whether the BMS has a separate charge port: if
charge current does not pass `P−`, it bypasses the shunt. At 20 A the 5 mΩ
shunt drops 100 mV and dissipates about 2 W (about 2.1 W at the calibrated
effective resistance), so check its package rating and temperature rise; if a
replacement is bought later for 50 A headroom, use a 1.5 mΩ FL-2 50A/75mV or a
2 mΩ 4-terminal shunt and enable `SCALED` ×2.

### Raspberry Pi USB — LiDAR

The 360° LiDAR hangs on the Pi micro-USB **OTG data port**, not the `PWR IN`
port, through the kit adapter (CP2102 only, USB ID `10c4:ea60`). The adapter
carries USB↔UART and VBUS only; no Pi GPIO, UART or PWM is used, so the GPIO14/15
mission link stays untouched. The adapter does not drive the LiDAR PWM pin 2;
the motor runs from internal speed control at 10 Hz while pin 2 is low. The
Settings **Raspberry Pi devices** scan expects this USB ID (`10c4:ea60`) and
the `/dev/xbot-lidar` endpoint when `[lidar] enabled = true`.

| Connection | Peer | Note |
|---|---|---|
| Pi micro-USB OTG | adapter USB plug | Stable name `/dev/xbot-lidar` from a udev rule |
| adapter USB VBUS | LiDAR P5V, pin 4 | 5.0 V buck rail through the 2 A branch fuse |
| adapter UART RX | LiDAR TX, pin 1 | 3.3 V, one-way, 921 600 8N1, no flow control |
| adapter GND | LiDAR GND, pin 3 | Same supply domain through the Pi USB port |
| — | LiDAR PWM, pin 2 | Not driven by the adapter; external 3.3 V PWM needed for speed/stop control |

Sensor-side pinout, protocol and driver: [`lidar.md`](lidar.md). The adapter's
ground arrives through the same Pi USB port, so it does not add a second return
path. Plugging the adapter into a laptop while the robot is powered does.

### Raspberry Pi I2S microphone and amplifier

The INMP441 and MAX98357A are I2S slaves on one shared clock pair: the Pi's PCM
block drives BCLK on GPIO18 and LRCLK on GPIO19, the microphone drives PCM_DIN
on GPIO20 and the amplifier takes PCM_DOUT from GPIO21. The INMP441 is mono, so
`L/R` is tied low and the sample sits in the left slot. The MAX98357A is a mono
BTL amplifier: wire the speaker across `OUT+` and `OUT-` and leave `GAIN` open
for the default gain.

`install.sh` compiles `deploy/mission/xbot-audio.dts` into
`/boot/firmware/overlays/xbot-audio.dtbo` and selects `dtoverlay=xbot-audio` in
place of the earlier capture-only `adau7002-simple` line. The overlay pairs the
`googlevoicehat` codec with `simple-audio-card`, keeps `xbotmic` as the ALSA
card name, exposes both playback and capture, and switches onboard audio off.
The codec DAI runs 48 kHz stereo S32_LE; `plughw:CARD=xbotmic,DEV=0` converts
the service's 16 kHz mono S16_LE capture. `SD_MODE` on GPIO16 is driven low at
boot and high while playback is active, so the amplifier stays in shutdown
otherwise. If `dtc` or the source is missing, `install.sh` leaves the existing
audio configuration untouched.

| Pi header pin | GPIO | Function | INMP441 pin | Notes |
|---|---|---|---|---|
| 1 | 3V3 | 3.3 V supply | VDD | ~1.4 mA; add 100 nF at the module |
| 6 | GND | Ground | GND | Short return to the header, not the motor star |
| 12 | GPIO18 | PCM_CLK / BCLK | SCK | Pi is the clock master; shared with MAX98357A `BCLK` |
| 35 | GPIO19 | PCM_FS / LRCLK | WS | 50 % duty, one frame per sample period; shared with MAX98357A `LRC` |
| 38 | GPIO20 | PCM_DIN | SD | Mic output; 3.3 V logic |
| 9 | GND | Ground | L/R | Low selects the left slot; floating is undefined |

| Pi header pin | GPIO | Function | MAX98357A pin | Notes |
|---|---|---|---|---|
| 12 | GPIO18 | PCM_CLK / BCLK | BCLK | Shared with INMP441 `SCK` |
| 35 | GPIO19 | PCM_FS / LRCLK | LRC | Shared with INMP441 `WS` |
| 40 | GPIO21 | PCM_DOUT | DIN | Playback data; 3.3 V logic |
| 36 | GPIO16 | GPIO output | SD / SD_MODE | Low shutdown, high `(L+R)/2` mix; 3.3 V logic |
| 2 | 5V | 5.0 V supply | VIN | Fused 5.0 V buck rail; never 3V3 |
| 39 | GND | Ground | GND | Short return to the header; keep separate from `OUT-` |
| — | — | speaker + | OUT+ | 4 Ω or higher BTL load |
| — | — | speaker - | OUT- | Never connect either output to GND |
| — | — | — | GAIN | Leave open for the default gain |

Keep the clock and data conductors short and away from the motor phase cables
and the buck inductor; a 33 Ohm series resistor at the Pi end of `SCK` and `WS`
tames ringing on the 1-3 MHz clocks. Add 100 µF or more across `VIN`/`GND` at
the amplifier if the supply pair is longer than a few centimetres. The 2 A buck
branch fuse covers the Pi, amplifier and other loads; keep playback volume
moderate until the rail is split under W2 in [`plan.md`](plan.md).

The microphone is powered from the Pi's 3V3 rail, so it stops with the mission
computer. That is deliberate for this slice: the always-on wake path belongs to
the Pico, which will own its own microphone on the 5.0 V/3V3 rail that survives
an RPi shutdown.

Verify after the reboot:

```sh
arecord -l                      # card xbotmic must list capture
aplay -l                        # card xbotmic must list playback
arecord -D plughw:CARD=xbotmic,DEV=0 -f S16_LE -r 16000 -c 1 -d 3 ./mic.wav
aplay -D plughw:CARD=xbotmic,DEV=0 ./tone.wav
dmesg | grep voicehat           # Enabling/Disabling audio amp around playback
```

Use a low-level WAV for the first speaker test; `speaker-test -D
plughw:CARD=xbotmic,DEV=0 -c 2 -r 48000 -t sine -f 440 -l 1` works too but is
loud by default. Capture and playback can run together on the same card, so the
mission service keeps its Settings-page capture path while a tone plays. The
ALSA device is `mission.toml [audio] device`, the rate and VAD gate are
`robot.toml [audio]`. The mission service does not spawn a playback process
yet; playback is currently an ALSA-level path.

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
- The BQ34Z100-G1 battery gauge is at `0x55` on Raspberry Pi I2C1
  (`/dev/i2c-1`), enabled by `dtparam=i2c_arm=on`, with SDA on header pin 3
  (GPIO2) and SCL on header pin 5 (GPIO3).
- The gauge voltage divider is 1 MΩ from `P+`/`B+` to `BAT` (pin 4), 22 kΩ from
  `BAT` to `VSS`, and 0.1 µF from `BAT` to `VSS`; the current gauge is
  calibrated to `Voltage Divider = 46470` (42.000 V checked).
- The gauge is temporarily powered from the Pi 3V3 rail (final 3.3 V LDO
  directly from the battery pending); the salvaged 5 mΩ `R005` low-side shunt,
  2 × 100 Ω and differential 0.1 µF are fitted. Current was calibrated at 1.002 A
  on the current gauge (`Current() = -1003 mA` at 41.91 V); full-range and
  thermal checks are still pending.
- The ToF is fixed at 0x29 and never shares I2C1 with the BNO055.
- The ToF module input is `VIN` from the fused 5.0 V LM2596HVS branch, not the
  Pico 3V3 rail; its 5-pin LDO output and the idle SDA/SCL levels must read
  3.3 V before the Pico is connected. Pico GPIO are not 5 V tolerant. LPn low in
  Pico sleep stops ranging and disables I2C but does not cut `VIN`; a wake
  drives LPn high and reloads the firmware through `init()`.
- Hall sensors are active low on both motors.
- Pico, mainboard and mission computer share one star-point ground, with no USB
  ground loop.
- The LiDAR uses the Pi USB OTG data port only; its 5 V comes from the fused buck
  rail through the adapter's VBUS, never from the Pi 3V3 rail. The CP2102-only
  adapter does not drive the PWM pin 2; the motor runs at internal 10 Hz unless
  an external 3.3 V PWM source is wired to it.
- The adapter enumerates as `10c4:ea60` and is bound to `/dev/xbot-lidar`; the
  mission link keeps GPIO14/GPIO15.
- The WS2812B strip takes `VDD` from the fused 5.0 V branch through a silicon
  diode, `GND` from the star point and `DIN` from GP6 directly; with the diode
  drop the 3.3 V data level meets the pixel input threshold.
- The MAX98357A shares Pi I2S `BCLK`/`LRCLK` on GPIO18/19 with the INMP441,
  takes `PCM_DOUT` on GPIO21 and `SD_MODE` on GPIO16, is powered from the
  fused 5.0 V rail, and drives its speaker load across `OUT+`/`OUT-` only; the
  `xbot-audio` overlay exposes it with the microphone as card `xbotmic`.
- The Pico is flashed over SWD from the mission Raspberry Pi by default; USB
  BOOTSEL is the fallback. SWD needs no NRST wire: the link in this file flashes
  through OpenOCD.
