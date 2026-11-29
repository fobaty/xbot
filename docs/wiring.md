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

| Conductor | Left cable | Right cable | Status |
|---|---|---|---|
| GND | Shared star point | Shared star point | UNVERIFIED — bench check required |
| 12/15 V | Stays live; insulate and identify by multimeter | Stays live; insulate and identify by multimeter | UNVERIFIED — bench check required |
| Signal A | STM32 PA2 TX → Pico GP17 RX | STM32 PB10 / PB11 (I2C2 or USART3) | UNVERIFIED — bench check required |
| Signal B | STM32 PA3 RX ← Pico GP16 TX | STM32 PB10 / PB11 (I2C2 or USART3) | UNVERIFIED — bench check required |

The 12/15 V conductor is never connected to the Pico or the mission computer.
All signal wiring is 3.3 V except the right cable's PB10/PB11 pair, which is
5 V tolerant on the STM32 side.

Grounding rule: Pico, mainboard and mission computer share exactly one ground
at the battery star point. Never add a second return path through USB while the
system is powered.

## STM32F103 pin map

Package: STM32F103RCT6. All rows UNVERIFIED — bench check required.

| Pin | Function | Use | Status |
|---|---|---|---|
| PA2 | USART2 TX | Left cable: feedback out to Pico GP17 | UNVERIFIED — bench check required |
| PA3 | USART2 RX | Left cable: command in from Pico GP16; 3.3 V only, not 5 V tolerant | UNVERIFIED — bench check required |
| PB10 | USART3 TX / I2C2 SCL | Right cable: debug bridge / future hip link; 5 V tolerant | UNVERIFIED — bench check required |
| PB11 | USART3 RX / I2C2 SDA | Right cable: debug bridge / future hip link; 5 V tolerant | UNVERIFIED — bench check required |
| PA13 | SWDIO | ST-Link | UNVERIFIED — bench check required |
| PA14 | SWCLK | ST-Link | UNVERIFIED — bench check required |
| PA1 | GPIO input | Power button, active high | UNVERIFIED — bench check required |
| PA4 | GPIO output | Buzzer, active high | UNVERIFIED — bench check required |
| PB2 | GPIO output | Status LED, lit after startup melody | UNVERIFIED — bench check required |
| PA5 | GPIO output | Power latch, held high by firmware | UNVERIFIED — bench check required |
| PA12 | GPIO input | Charge detect, candidate interlock line | UNVERIFIED — bench check required |
| PB5 | Hall U input | Left hall, active low | UNVERIFIED — bench check required |
| PB6 | Hall V input | Left hall, active low | UNVERIFIED — bench check required |
| PB7 | Hall W input | Left hall, active low | UNVERIFIED — bench check required |
| PC10 | Hall U input | Right hall, active low | UNVERIFIED — bench check required |
| PC11 | Hall V input | Right hall, active low | UNVERIFIED — bench check required |
| PC12 | Hall W input | Right hall, active low | UNVERIFIED — bench check required |
| PC6 | TIM8 CH1 | Left phase U PWM | UNVERIFIED — bench check required |
| PC7 | TIM8 CH2 | Left phase V PWM | UNVERIFIED — bench check required |
| PC8 | TIM8 CH3 | Left phase W PWM | UNVERIFIED — bench check required |
| PA7 | TIM8 CH1N | Left phase U complement | UNVERIFIED — bench check required |
| PB0 | TIM8 CH2N | Left phase V complement | UNVERIFIED — bench check required |
| PB1 | TIM8 CH3N | Left phase W complement | UNVERIFIED — bench check required |
| PA8 | TIM1 CH1 | Right phase U PWM | UNVERIFIED — bench check required |
| PA9 | TIM1 CH2 | Right phase V PWM | UNVERIFIED — bench check required |
| PA10 | TIM1 CH3 | Right phase W PWM | UNVERIFIED — bench check required |
| PB13 | TIM1 CH1N | Right phase U complement | UNVERIFIED — bench check required |
| PB14 | TIM1 CH2N | Right phase V complement | UNVERIFIED — bench check required |
| PB15 | TIM1 CH3N | Right phase W complement | UNVERIFIED — bench check required |
| PC2 | ADC12_IN10 | Battery voltage divider | UNVERIFIED — bench check required |
| PC0 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PC1 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PC3 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PC4 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PC5 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PA0 | ADC | Phase/DC current, dual ADC1/ADC2 sampling | UNVERIFIED — bench check required |
| PB8 | I2C1 SCL | Not routed; unused | UNVERIFIED — bench check required |
| PB9 | I2C1 SDA | Not routed; unused | UNVERIFIED — bench check required |
| CAN | Controller | Not routed; unused | UNVERIFIED — bench check required |

No NRST wire is connected. Hold the power button during firmware write.

## Pico 2 W pin map

Board: Raspberry Pi Pico 2 W (RP2350). All rows UNVERIFIED — bench check
required. Link rates are owned by `robot.toml`; CRSF channel map by
`docs/protocol.md`.

| GPIO | Function | Peer | Notes | Status |
|---|---|---|---|---|
| GP16 | UART0 TX | STM32 PA3 (USART2 RX) | Command frames, left cable | UNVERIFIED — bench check required |
| GP17 | UART0 RX | STM32 PA2 (USART2 TX) | Feedback frames, left cable | UNVERIFIED — bench check required |
| GP2 | I2C1 SDA | BNO055 SDA | Rate in `robot.toml`; module pull-ups | UNVERIFIED — bench check required |
| GP3 | I2C1 SCL | BNO055 SCL | Rate in `robot.toml` | UNVERIFIED — bench check required |
| GP4 | UART1 TX | XR1 RX | CRSF rate in `robot.toml`; verify pad physically | UNVERIFIED — bench check required |
| GP5 | UART1 RX | XR1 TX | CRSF rate in `robot.toml`; verify pad physically | UNVERIFIED — bench check required |
| GP6 | PIO UART TX | RPi GPIO15 RX | Mission link; rate in `robot.toml` | UNVERIFIED — bench check required |
| GP7 | PIO UART RX | RPi GPIO14 TX | Mission link; rate in `robot.toml` | UNVERIFIED — bench check required |
| GP10 | GPIO output | Logic analyser | Toggle at each balance step (period in `robot.toml`) | UNVERIFIED — bench check required |
| GP11 | GPIO input | STM32 PA12 | Charge detect, only after verification | UNVERIFIED — bench check required |
| GP12 | PIO UART RX | STM32 PB10 | Optional debug bridge, right cable | UNVERIFIED — bench check required |
| GP13 | PIO UART TX | STM32 PB11 | Optional debug bridge, right cable | UNVERIFIED — bench check required |
| USB | CDC-ACM | Host PC | `jbot-consol`, flashing; debug only | UNVERIFIED — bench check required |
| SWD | SWDIO / SWCLK | Probe | `probe-rs`, `defmt` RTT | UNVERIFIED — bench check required |

Spare GPIOs: GP0/GP1 (do not reuse the old jbot torque-link mapping), GP8/GP9,
GP18–GP22, GP26–GP29. Keep GP23–GP25 and regulator pins free.

## Bench verification checklist

No item may be skipped before a powered run.

1. Identify the 12/15 V conductor in each 4-pin cable by multimeter; insulate it.
2. Confirm PA2/PA3 ↔ GP17/GP16 direction and that the left cable signals are 3.3 V.
3. Confirm PB10/PB11 5 V tolerance on the right cable and its actual function.
4. Read the mainboard UART baud rate from the pinned C firmware source; record it in `robot.toml`.
5. Identify XR1 TX/RX pads on the receiver; do not assume the label order.
6. Read the BNO055 I2C address on the bus; do not assume 0x28 or 0x29.
7. Trace PA12 charge-detect routing to GP11 presence and polarity.
8. Confirm hall sensors are active low on both motors.
9. Confirm the single star-point ground and the absence of a USB ground loop.
10. Confirm SWD works without NRST using the power-button hold procedure.
