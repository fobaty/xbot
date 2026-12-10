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
| Signal A | STM32 PA2 TX → Pico GP17 RX | STM32 PB10 / PB11 (I2C2 or USART3) |
| Signal B | STM32 PA3 RX ← Pico GP16 TX | STM32 PB10 / PB11 (I2C2 or USART3) |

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
| PA2 | USART2 TX | Left cable: feedback out to Pico GP17 |
| PA3 | USART2 RX | Left cable: command in from Pico GP16; 3.3 V only, not 5 V tolerant |
| PB10 | USART3 TX / I2C2 SCL | Right cable: debug bridge / future hip link; 5 V tolerant |
| PB11 | USART3 RX / I2C2 SDA | Right cable: debug bridge / future hip link; 5 V tolerant |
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

| GPIO | Function | Peer | Notes |
|---|---|---|---|
| GP16 | UART0 TX | STM32 PA3 (USART2 RX) | Command frames, left cable |
| GP17 | UART0 RX | STM32 PA2 (USART2 TX) | Feedback frames, left cable |
| GP0 | I2C0 SDA | VL53L5CX SDA | Dedicated ToF bus; 3.3 V only |
| GP1 | I2C0 SCL | VL53L5CX SCL | Dedicated ToF bus; rate in `robot.toml` |
| GP8 | GPIO output | VL53L5CX `LPn` | High enables the sensor's I2C interface |
| GP9 | reserved input | VL53L5CX `INT` | Optional; the firmware polls data-ready instead |
| GP2 | I2C1 SDA | BNO055 SDA | Rate in `robot.toml`; module pull-ups |
| GP3 | I2C1 SCL | BNO055 SCL | Rate in `robot.toml` |
| GP4 | UART1 TX | XR1 RX | CRSF rate in `robot.toml`; XR1 pads as documented |
| GP5 | UART1 RX | XR1 TX | CRSF rate in `robot.toml`; XR1 pads as documented |
| GP6 | PIO UART TX | RPi GPIO15 RX | Mission link; rate in `robot.toml` |
| GP7 | PIO UART RX | RPi GPIO14 TX | Mission link; rate in `robot.toml` |
| GP10 | GPIO output | Logic analyser | Toggle at each balance step (period in `robot.toml`) |
| GP11 | GPIO input | STM32 PA12 | Charge detect; reserved, unimplemented in step 4 |
| GP12 | PIO UART RX | STM32 PB10 | Optional debug bridge, right cable |
| GP13 | PIO UART TX | STM32 PB11 | Optional debug bridge, right cable |
| USB | CDC-ACM | Host PC | `xbot-console`, debug only |
| USB (BOOTSEL) | Mass storage | Host PC | UF2 flashing; fallback method |
| DEBUG SWDIO / SWCLK | SWD | Mission Raspberry Pi | Primary flashing path and debug |

Spare GPIOs: GP18–GP22, GP26–GP29. Keep GP23–GP25 and regulator pins free.
The old jbot torque-link mapping must not reuse GP0/GP1: they are the dedicated
ToF bus now.

## Raspberry Pi pin map

Board: Raspberry Pi Zero 2 W, 40-pin header. On the robot the mission-link pins
below and the SWD link in the next section are assigned; every other header pin
stays free. Header numbering and GPIO names follow the reference diagram in
[`hardware.md`](hardware.md).

| Header pin | GPIO | Function | Peer | Notes |
|---|---|---|---|---|
| 8 | GPIO14 | UART0 TX | Pico GP7 RX | Mission link, RPi transmit direction |
| 10 | GPIO15 | UART0 RX | Pico GP6 TX | Mission link, RPi receive direction |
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
- PA2/PA3 ↔ GP17/GP16 carry the left cable signals at 3.3 V.
- PB10/PB11 are 5 V tolerant and used for the right cable debug bridge.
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
- The Pico is flashed over SWD from the mission Raspberry Pi by default; USB
  BOOTSEL is the fallback. SWD needs no NRST wire: the link in this file flashes
  through OpenOCD.
