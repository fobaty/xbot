#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod balance;
mod config;
mod console;
mod imu;
mod led;
mod mainboard;
mod mission;
mod radio;
mod shared;
mod tof;
mod watchdog;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_rp::gpio::{Flex, Level, Output, Pull};
use embassy_rp::peripherals::{
    DMA_CH0, DMA_CH1, DMA_CH2, DMA_CH3, DMA_CH4, I2C0, I2C1, PIO0, UART0, UART1, USB,
};
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_rp::pio_programs::ws2812::{PioWs2812, PioWs2812Program};
use embassy_rp::watchdog::Watchdog as RpWatchdog;
use embassy_rp::{bind_interrupts, dma, i2c, pio, uart, usb};
use embassy_time::{Duration, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

use crate::shared::RUNTIME;

macro_rules! spawn_task {
    ($spawner:expr, $task:expr) => {
        match $task {
            Ok(token) => $spawner.spawn(token),
            Err(_) => {
                xerror!("task spawn failed");
                self_test_failed();
            }
        }
    };
}

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    UART0_IRQ => uart::InterruptHandler<UART0>;
    UART1_IRQ => uart::InterruptHandler<UART1>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>, dma::InterruptHandler<DMA_CH1>, dma::InterruptHandler<DMA_CH2>, dma::InterruptHandler<DMA_CH3>, dma::InterruptHandler<DMA_CH4>;
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
});

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let config = match config::robot_config() {
        Ok(config) => config,
        Err(failure) => {
            let _ = failure;
            xerror!("invalid robot.toml");
            loop {
                Timer::after(Duration::from_secs(1)).await;
            }
        }
    };
    let mut p = embassy_rp::init(Default::default());
    xinfo!("xbot pico2w boot");

    // Boot only starts the run; the self-test itself is the hardware bring-up.
    // Entering SELF_TEST here makes the IMU ready edge below the single
    // "self-test passed" edge the state machine expects (Boot -> SelfTest ->
    // Idle), instead of relying on an IMU re-probe to advance by accident.
    {
        let mut runtime = RUNTIME.lock().await;
        runtime.set_home_trim(config.control.pitch_trim_deg);
        runtime.apply(xbot_core::state::Event::SelfTestPassed);
    }

    // The self-test is completed by the IMU task once it successfully
    // initialises. This ensures the state machine never advances to Idle
    // while the sensor is missing or unresponsive.

    // USB is brought up before the IMU so a missing or slow sensor can never
    // hide the console. The host enumerates immediately on every boot.
    let driver = usb::Driver::new(p.USB, Irqs);
    let mut usb_config = Config::new(0xC0DE, 0xCAFE);
    usb_config.manufacturer = Some("XBOT");
    usb_config.product = Some("Pico 2 W console");
    usb_config.serial_number = Some("0001");
    usb_config.max_power = 100;
    usb_config.max_packet_size_0 = 64;

    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUFFER: StaticCell<[u8; 64]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        usb_config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        &mut [],
        CONTROL_BUFFER.init([0; 64]),
    );
    static CDC_STATE: StaticCell<State> = StaticCell::new();
    let state = CDC_STATE.init(State::new());
    let mut class = CdcAcmClass::new(&mut builder, state, 64);
    let device = builder.build();
    spawn_task!(spawner, console::usb_task(device));

    // Mainboard link on UART0. Commands stay disabled until the balance task
    // runs; feedback is decoded from the first byte after boot.
    let uart = uart::Uart::new(
        p.UART0,
        p.PIN_12,
        p.PIN_13,
        Irqs,
        p.DMA_CH0,
        p.DMA_CH1,
        mainboard::uart_config(),
    );
    let (tx, rx) = uart.split();
    spawn_task!(spawner, mainboard::command_tx(tx));
    spawn_task!(
        spawner,
        mainboard::feedback_rx(rx, config.timing.command_timeout_ms as u32)
    );

    let radio_uart = uart::Uart::new(
        p.UART1,
        p.PIN_4,
        p.PIN_5,
        Irqs,
        p.DMA_CH2,
        p.DMA_CH3,
        radio::uart_config(),
    );
    let (radio_tx, radio_rx) = radio_uart.split();
    spawn_task!(
        spawner,
        radio::radio_telemetry_task(radio_tx, config::radio_telemetry_period_ms(), config)
    );
    spawn_task!(
        spawner,
        radio::radio_task(radio_rx, config::channel_map(), config)
    );

    let pio::Pio {
        mut common,
        sm0,
        sm1,
        sm2,
        ..
    } = pio::Pio::new(p.PIO0, Irqs);
    let mission_tx_program = PioUartTxProgram::new(&mut common);
    let mission_rx_program = PioUartRxProgram::new(&mut common);
    let mission_tx = PioUartTx::new(
        config.links.mission_baud,
        &mut common,
        sm1,
        p.PIN_16,
        &mission_tx_program,
    );
    let mission_rx = PioUartRx::new(
        config.links.mission_baud,
        &mut common,
        sm0,
        p.PIN_17,
        &mission_rx_program,
    );
    spawn_task!(spawner, mission::telemetry_task(config));

    // The indicator owns PIO0 SM2 and DMA_CH4; the mission UARTs keep SM0/SM1.
    // The program must outlive the driver because the loaded instructions are
    // freed with it, so it lives in a static cell rather than the stack.
    static WS2812_PROGRAM: StaticCell<PioWs2812Program<'static, PIO0>> = StaticCell::new();
    let ws2812_program = WS2812_PROGRAM.init(PioWs2812Program::new(&mut common));
    let ws2812 = PioWs2812::new(&mut common, sm2, p.DMA_CH4, Irqs, p.PIN_6, ws2812_program);
    spawn_task!(spawner, led::led_task(ws2812, config));

    // A reset during an I2C transfer can leave the BNO055 driving SDA low
    // while it waits for clocks. Release the bus before handing GP2/GP3 to
    // the I2C controller; the temporary pin borrows end with this block.
    {
        let mut sda = Flex::new(p.PIN_2.reborrow());
        let mut scl = Flex::new(p.PIN_3.reborrow());
        sda.set_pull(Pull::Up);
        scl.set_pull(Pull::Up);
        sda.set_as_input();
        scl.set_as_output();
        scl.set_high();
        Timer::after_micros(5).await;
        for _ in 0..9 {
            scl.set_low();
            Timer::after_micros(5).await;
            scl.set_high();
            Timer::after_micros(5).await;
        }
        sda.set_as_output();
        sda.set_low();
        Timer::after_micros(5).await;
        sda.set_as_input();
        Timer::after_micros(5).await;
    }

    // The IMU owns its I2C bus and retries discovery and initialisation on its
    // own; boot never waits for the sensor.
    let mut i2c_config = i2c::Config::default();
    i2c_config.frequency = config.links.imu_i2c_hz;
    let i2c = i2c::I2c::new_async(p.I2C1, p.PIN_3, p.PIN_2, Irqs, i2c_config);
    let flash: imu::BoardFlash = embassy_rp::flash::Flash::new_blocking(p.FLASH);
    spawn_task!(spawner, imu::imu_task(i2c, flash, config));

    // The ToF owns I2C0 (GP21 SCL / GP20 SDA) so its microcode upload can never
    // stall the IMU. The pair sits next to LPn on GP18 and the optional INT on
    // GP19, so the module needs one four-way pigtail. LPn is driven high
    // explicitly: the module's I2C interface is only enabled while that line is
    // high. Boot never waits for the sensor; the task retries and the gate
    // stays open meanwhile.
    let mut tof_i2c_config = i2c::Config::default();
    tof_i2c_config.frequency = config.links.tof_i2c_hz;
    let tof_i2c = i2c::I2c::new_async(p.I2C0, p.PIN_21, p.PIN_20, Irqs, tof_i2c_config);
    spawn_task!(
        spawner,
        tof::tof_task(tof_i2c, Output::new(p.PIN_18, Level::High), config)
    );

    spawn_task!(spawner, balance::balance_task(config));
    spawn_task!(
        spawner,
        watchdog::watchdog_task(RpWatchdog::new(p.WATCHDOG), config)
    );

    if !config::gains_present() {
        xinfo!("balance gains absent: arming disabled");
    } else if !config::home_trim_configured() {
        xinfo!("equilibrium pitch absent: calibrate home before arming");
    }
    let console = async {
        loop {
            class.wait_connection().await;
            xinfo!("console connected");
            if console::console_loop(
                &mut class,
                config.timing.console_telemetry_period_ms,
                &config,
            )
            .await
            .is_err()
            {
                xwarn!("console disconnected");
            }
            // A closed window must not leave an arm session or bench demand
            // behind; the heartbeat timeout would stop it anyway, but the stop
            // is immediate here.
            RUNTIME.lock().await.console_link_lost();
        }
    };
    join3(
        mission::mission_rx(mission_rx, config, config::gains_present()),
        mission::mission_tx(mission_tx),
        console,
    )
    .await;
}

fn self_test_failed() {
    RUNTIME
        .try_lock()
        .map(|mut runtime| {
            runtime.apply(xbot_core::state::Event::SelfTestFailed);
        })
        .ok();
}
