# Wiring — single source of truth

This file owns every pin, cable, pad assignment and voltage statement in XBOT.
No other document may introduce a different pin or cable fact. Numbers that are
configuration values (limits, periods, rates) live in `robot.toml`; wire byte
layouts live in `docs/protocol.md`.

## Verification status

Every row below is **UNVERIFIED — bench check required**. The facts were
carried over from the hardware brief and are frozen here as the only candidate
truth, but no multimeter or powered measurement has been performed in this
repository. Mark a row `VERIFIED` only after a physical measurement is recorded
in `docs/hardware.md` with date and instrument.

| Status | Meaning |
|---|---|
| `UNVERIFIED — bench check required` | From the brief; must be measured before powered use. |
| `VERIFIED` | Physically measured; date and method recorded. |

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

## STM32F103 pin map

Package: STM32F103RCT6. All rows UNVERIFIED — bench check required.

| Pin | Function | Use |
|---|---|---|
| PA2 | USART2 TX | Left cable: feedback out to Pico GP17 |
| PA3 | USART2 RX | Left cable: command in from Pico GP16; 3.3 V only, not 5 V tolerant |
| PB10 | USART3 TX / I2C2 SCL | Right cable: debug bridge / future hip link; 5 V tolerant |
| PB11 | USART3 RX / I2C2 SDA | Right cable: debug bridge / future hip link; 5 V tolerant |
| PA13 | SWDIO | ST-Link |
| PA14 | SWCLK | ST-Link |
| PA1 | GPIO input | Power button, active high |
| PA4 | GPIO output | Buzzer, active high |
| PB2 | GPIO output | Status LED, lit after startup melody |
| PA5 | GPIO output | Power latch, held high by firmware |
| PA12 | GPIO input | Charge detect, candidate interlock line |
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

Board: Raspberry Pi Pico 2 W (RP2350). All rows UNVERIFIED — bench check
required. Link rates are owned by `robot.toml`; CRSF channel map by
`docs/protocol.md`.

| GPIO | Function | Peer | Notes |
|---|---|---|---|
| GP16 | UART0 TX | STM32 PA3 (USART2 RX) | Command frames, left cable |
| GP17 | UART0 RX | STM32 PA2 (USART2 TX) | Feedback frames, left cable |
| GP2 | I2C1 SDA | BNO055 SDA | Rate in `robot.toml`; module pull-ups |
| GP3 | I2C1 SCL | BNO055 SCL | Rate in `robot.toml` |
| GP4 | UART1 TX | XR1 RX | CRSF rate in `robot.toml`; verify pad physically |
| GP5 | UART1 RX | XR1 TX | CRSF rate in `robot.toml`; verify pad physically |
| GP6 | PIO UART TX | RPi GPIO15 RX | Mission link; rate in `robot.toml` |
| GP7 | PIO UART RX | RPi GPIO14 TX | Mission link; rate in `robot.toml` |
| GP10 | GPIO output | Logic analyser | Toggle at each balance step (period in `robot.toml`) |
| GP11 | GPIO input | STM32 PA12 | Charge detect, only after verification |
| GP12 | PIO UART RX | STM32 PB10 | Optional debug bridge, right cable |
| GP13 | PIO UART TX | STM32 PB11 | Optional debug bridge, right cable |
| USB | CDC-ACM | Host PC | `jbot-consol`, flashing; debug only |
| SWD | SWDIO / SWCLK | Probe | `probe-rs`, `defmt` RTT |

Spare GPIOs: GP0/GP1 (do not reuse the old jbot torque-link mapping), GP8/GP9,
GP18–GP22, GP26–GP29. Keep GP23–GP25 and regulator pins free.

## Bench verification checklist

No item may be skipped before a powered run.

1. Identify the 12/15 V conductor in each 4-pin cable by multimeter; insulate it.
2. Confirm PA2/PA3 ↔ GP17/GP16 direction and that the left cable signals are 3.3 V.
3. Confirm PB10/PB11 5 V tolerance on the right cable and its actual function.
4. Read the mainboard UART baud rate from the pinned C firmware source and
   record it in `robot.toml` — done (230400). Still confirm the rate on the
   wire with a logic analyser before a powered run.
5. Identify XR1 TX/RX pads on the receiver; do not assume the label order.
6. Read the BNO055 I2C address on the bus; do not assume 0x28 or 0x29.
7. Trace PA12 charge-detect routing to GP11 presence and polarity.
8. Confirm hall sensors are active low on both motors.
9. Confirm the single star-point ground and the absence of a USB ground loop.
10. Confirm SWD works without NRST using the power-button hold procedure.
