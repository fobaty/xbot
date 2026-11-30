#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod balance;
mod config;
mod console;
mod imu;
mod mainboard;
mod mission;
mod radio;
mod shared;
mod watchdog;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, DMA_CH2, DMA_CH3, I2C1, PIO0, UART0, UART1, USB};
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_rp::watchdog::Watchdog as RpWatchdog;
use embassy_rp::{bind_interrupts, dma, i2c, pio, uart, usb};
use embassy_time::{Duration, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use static_cell::StaticCell;
use xbot_core::state::Event;
use xbot_fw_codec::imu::OperationMode;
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
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>, dma::InterruptHandler<DMA_CH1>, dma::InterruptHandler<DMA_CH2>, dma::InterruptHandler<DMA_CH3>;
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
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
    let p = embassy_rp::init(Default::default());
    xinfo!("xbot pico2w step-4 boot");

    RUNTIME.lock().await.apply(Event::SelfTestPassed);

    let mut delay = embassy_time::Delay;
    let mut i2c_config = i2c::Config::default();
    i2c_config.frequency = config.links.imu_i2c_hz;
    let mut i2c = i2c::I2c::new_async(p.I2C1, p.PIN_3, p.PIN_2, Irqs, i2c_config);
    let address = match imu::probe_address(&mut i2c).await {
        Ok(address) => address,
        Err(failure) => {
            let _ = failure;
            xerror!("imu address probe failed");
            self_test_failed();
            return;
        }
    };
    let mut sensor = imu::Bno055::new(i2c, address, OperationMode::ImuPlus);
    if sensor.init(&mut delay, None).await.is_err() {
        xerror!("imu self-test failed");
        self_test_failed();
        return;
    }
    if !sensor.fusion_ok().await.unwrap_or(false) {
        xwarn!("imu fusion not settled yet");
    }
    match sensor.calibration().await {
        Ok(calibration) if calibration.is_ready_for(OperationMode::ImuPlus) => {
            xinfo!("imu accel+gyro calibrated");
        }
        Ok(_) => xwarn!("imu calibration incomplete"),
        Err(_) => xwarn!("imu calibration read failed"),
    }
    RUNTIME.lock().await.apply(Event::SelfTestPassed);

    let uart = uart::Uart::new(
        p.UART0,
        p.PIN_16,
        p.PIN_17,
        Irqs,
        p.DMA_CH0,
        p.DMA_CH1,
        mainboard::uart_config(),
    );
    let (tx, rx) = uart.split();

    let radio_uart = uart::Uart::new(
        p.UART1,
        p.PIN_4,
        p.PIN_5,
        Irqs,
        p.DMA_CH2,
        p.DMA_CH3,
        radio::uart_config(),
    );
    let (_, radio_rx) = radio_uart.split();

    let pio::Pio {
        mut common,
        sm0,
        sm1,
        ..
    } = pio::Pio::new(p.PIO0, Irqs);
    let mission_tx_program = PioUartTxProgram::new(&mut common);
    let mission_rx_program = PioUartRxProgram::new(&mut common);
    let mission_tx = PioUartTx::new(
        config.links.mission_baud,
        &mut common,
        sm1,
        p.PIN_6,
        &mission_tx_program,
    );
    let mission_rx = PioUartRx::new(
        config.links.mission_baud,
        &mut common,
        sm0,
        p.PIN_7,
        &mission_rx_program,
    );

    spawn_task!(spawner, balance::balance_task(config));
    spawn_task!(spawner, mainboard::command_tx(tx));
    spawn_task!(
        spawner,
        mainboard::feedback_rx(rx, config.timing.command_timeout_ms as u32)
    );
    spawn_task!(spawner, imu::imu_task(sensor, config));
    spawn_task!(
        spawner,
        radio::radio_task(radio_rx, config::channel_map(), config)
    );
    spawn_task!(spawner, mission::telemetry_task(config));
    spawn_task!(
        spawner,
        watchdog::watchdog_task(RpWatchdog::new(p.WATCHDOG), config)
    );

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

    if !config::arming_permitted() {
        xinfo!("gains absent: arming disabled");
    }
    let console = async {
        loop {
            class.wait_connection().await;
            xinfo!("console connected");
            if console::console_loop(&mut class, config.timing.console_telemetry_period_ms)
                .await
                .is_err()
            {
                xwarn!("console disconnected");
            }
        }
    };
    join3(
        mission::mission_rx(mission_rx),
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
