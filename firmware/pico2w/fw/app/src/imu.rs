//! Minimal async BNO055 driver.
//!
//! Datasheet constants live in `xbot-fw-codec::imu`. The I2C address is
//! discovered at boot because `docs/hardware.md` marks 0x28/0x29 UNVERIFIED;
//! an ambiguous result is treated as a wiring fault, never guessed.

use embassy_rp::i2c::{Async, I2c as EmbassyI2c};
use embassy_rp::peripherals::I2C1;
use embassy_time::{Duration, Ticker};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use xbot_core::config::RobotConfig;
use xbot_core::state::FaultCode;

use crate::shared::{IMU_SAMPLES, RUNTIME};

pub type BoardI2c = EmbassyI2c<'static, I2C1, Async>;
use xbot_core::error::CoreError;
use xbot_fw_codec::imu::{
    decode_calibration, decode_sample, Calibration, ImuSample, OperationMode, CHIP_ID,
    FUSION_RUNNING, MODE_CONFIG, MOTION_BURST_LEN, NO_ERROR, PAGE_0, POWER_NORMAL, REG_CALIB_STAT,
    REG_CHIP_ID, REG_GYRO_X_LSB, REG_OPR_MODE, REG_PAGE_ID, REG_PWR_MODE, REG_SYS_ERR,
    REG_SYS_STAT, REG_SYS_TRIGGER, REG_TEMP, REG_UNIT_SEL, SOFT_RESET, UNIT_SEL_DEFAULT,
};

const FIRST_ADDRESS: u8 = 0x28;
const SECOND_ADDRESS: u8 = 0x29;
const RESET_DELAY_MS: u32 = 650;
const MODE_SETTLE_MS: u32 = 30;
const ID_RETRIES: usize = 10;
const ID_RETRY_MS: u32 = 50;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    AddressUnknown,
    AmbiguousAddress,
    InvalidChipId(u8),
    ModeSwitchFailed,
    Decode(CoreError),
    I2c(E),
}

/// Probes both candidate addresses by reading CHIP_ID without writing.
pub async fn probe_address<I2C>(i2c: &mut I2C) -> Result<u8, Error<I2C::Error>>
where
    I2C: I2c,
{
    let mut found = None;
    for address in [FIRST_ADDRESS, SECOND_ADDRESS] {
        let mut id = [0u8; 1];
        if i2c
            .write_read(address, &[REG_CHIP_ID], &mut id)
            .await
            .is_ok()
            && id[0] == CHIP_ID
        {
            if found.is_some() {
                return Err(Error::AmbiguousAddress);
            }
            found = Some(address);
        }
    }
    found.ok_or(Error::AddressUnknown)
}

pub struct Bno055<I2C> {
    i2c: I2C,
    address: u8,
    mode: OperationMode,
}

impl<I2C> Bno055<I2C>
where
    I2C: I2c,
{
    pub const fn new(i2c: I2C, address: u8, mode: OperationMode) -> Self {
        Self { i2c, address, mode }
    }

    async fn write(&mut self, register: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, &[register, value])
            .await
            .map_err(Error::I2c)
    }

    async fn read(&mut self, register: u8, output: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write_read(self.address, &[register], output)
            .await
            .map_err(Error::I2c)
    }

    async fn select_page_zero(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write(REG_PAGE_ID, PAGE_0).await
    }

    async fn wait_for_chip_id<D>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>>
    where
        D: DelayNs,
    {
        let mut last = 0u8;
        for _ in 0..ID_RETRIES {
            let mut id = [0u8; 1];
            self.read(REG_CHIP_ID, &mut id).await?;
            if id[0] == CHIP_ID {
                return Ok(());
            }
            last = id[0];
            delay.delay_ms(ID_RETRY_MS).await;
        }
        Err(Error::InvalidChipId(last))
    }

    /// Initialises the sensor. `profile` is the optional saved 22-byte
    /// calibration blob; `None` means no profile storage exists yet.
    pub async fn init<D>(
        &mut self,
        delay: &mut D,
        profile: Option<&[u8; 22]>,
    ) -> Result<(), Error<I2C::Error>>
    where
        D: DelayNs,
    {
        self.select_page_zero().await?;
        self.wait_for_chip_id(delay).await?;
        self.write(REG_OPR_MODE, MODE_CONFIG).await?;
        self.write(REG_SYS_TRIGGER, SOFT_RESET).await?;
        delay.delay_ms(RESET_DELAY_MS).await;
        self.select_page_zero().await?;
        self.wait_for_chip_id(delay).await?;
        self.write(REG_SYS_TRIGGER, 0x00).await?;
        self.write(REG_PWR_MODE, POWER_NORMAL).await?;
        self.write(REG_UNIT_SEL, UNIT_SEL_DEFAULT).await?;

        if let Some(bytes) = profile {
            for (offset, &byte) in bytes.iter().enumerate() {
                let register =
                    xbot_fw_codec::imu::REG_CALIBRATION_PROFILE.wrapping_add(offset as u8);
                self.write(register, byte).await?;
            }
        }

        self.write(REG_OPR_MODE, self.mode.register_value()).await?;
        delay.delay_ms(MODE_SETTLE_MS).await;
        let mut mode = [0u8; 1];
        self.read(REG_OPR_MODE, &mut mode).await?;
        if mode[0] != self.mode.register_value() {
            return Err(Error::ModeSwitchFailed);
        }
        Ok(())
    }

    /// Reads one fused sample. Both bursts are page-0 registers.
    pub async fn sample(&mut self) -> Result<ImuSample, Error<I2C::Error>> {
        self.select_page_zero().await?;
        let mut motion = [0u8; MOTION_BURST_LEN];
        self.read(REG_GYRO_X_LSB, &mut motion).await?;
        let mut temperature = [0u8; 1];
        self.read(REG_TEMP, &mut temperature).await?;
        decode_sample(&motion, temperature[0] as i8).map_err(Error::Decode)
    }

    pub async fn calibration(&mut self) -> Result<Calibration, Error<I2C::Error>> {
        let mut raw = [0u8; 1];
        self.read(REG_CALIB_STAT, &mut raw).await?;
        Ok(decode_calibration(raw[0]))
    }

    /// Fusion is healthy only after self-test and with no system error.
    pub async fn fusion_ok(&mut self) -> Result<bool, Error<I2C::Error>> {
        let mut status = [0u8; 1];
        let mut error = [0u8; 1];
        self.read(REG_SYS_STAT, &mut status).await?;
        self.read(REG_SYS_ERR, &mut error).await?;
        Ok(status[0] == FUSION_RUNNING && error[0] == NO_ERROR)
    }
}

#[embassy_executor::task]
pub async fn imu_task(mut sensor: Bno055<BoardI2c>, config: RobotConfig) -> ! {
    let period_us = (config.timing.imu_period_ms * 1000.0) as u64;
    let mut ticker = Ticker::every(Duration::from_micros(period_us));
    loop {
        ticker.next().await;
        match sensor.sample().await {
            Ok(sample) => {
                let _ = IMU_SAMPLES.try_send(sample);
            }
            Err(_) => {
                RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
            }
        }
    }
}
