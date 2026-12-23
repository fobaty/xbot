//! Minimal async BNO055 driver.
//!
//! Datasheet constants live in `xbot-fw-codec::imu`. The I2C address is
//! discovered at boot because `docs/hardware.md` marks 0x28/0x29 UNVERIFIED;
//! an ambiguous result is treated as a wiring fault, never guessed.

use embassy_rp::flash::{Blocking, Flash, ERASE_SIZE};
use embassy_rp::i2c::{Async, I2c as EmbassyI2c};
use embassy_rp::peripherals::{FLASH, I2C1};
use embassy_time::{with_timeout, Duration, Ticker, Timer};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use xbot_core::config::RobotConfig;
use xbot_core::state::{Event, FaultCode, State};

use crate::shared::{IMU_SAMPLES, RUNTIME};
use crate::{xinfo, xwarn};

pub type BoardI2c = EmbassyI2c<'static, I2C1, Async>;
use xbot_core::error::CoreError;
use xbot_fw_codec::imu::{
    decode_calibration, decode_profile_record, decode_sample, encode_profile_record,
    profile_matches_saved, Calibration, ImuSample, OperationMode, CALIBRATION_PROFILE_LEN, CHIP_ID,
    FUSION_RUNNING, MODE_CONFIG, MOTION_BURST_LEN, NO_ERROR, PAGE_0, POWER_NORMAL,
    PROFILE_RECORD_LEN, REG_CALIBRATION_PROFILE, REG_CALIB_STAT, REG_CHIP_ID, REG_GYRO_X_LSB,
    REG_OPR_MODE, REG_PAGE_ID, REG_PWR_MODE, REG_SYS_ERR, REG_SYS_STAT, REG_SYS_TRIGGER, REG_TEMP,
    REG_UNIT_SEL, SOFT_RESET, UNIT_SEL_DEFAULT,
};

pub const BOARD_FLASH_SIZE: usize = 4 * 1024 * 1024;
pub type BoardFlash = Flash<'static, FLASH, Blocking, BOARD_FLASH_SIZE>;

/// Poll the BNO055 calibration status every this many sample periods so the
/// arm gate sees a recalibration without adding an I2C read to every sample.
const CALIBRATION_POLL_TICKS: u32 = 25;

const FIRST_ADDRESS: u8 = 0x28;
const SECOND_ADDRESS: u8 = 0x29;
const RESET_DELAY_MS: u32 = 650;
const MODE_SETTLE_MS: u32 = 30;
const ID_RETRIES: usize = 10;
const ID_RETRY_MS: u32 = 50;

/// Datasheet power-on-reset time. The sensor shares the 3.3 V rail with the
/// Pico, so a cold start must not probe before it can answer.
const POWER_ON_MS: u64 = 650;
/// Gap between discovery attempts while the sensor is absent.
const PROBE_RETRY_MS: u64 = 250;
/// Gap between full initialisation attempts after a failed mode switch.
const INIT_RETRY_MS: u64 = 500;
/// Initialisation attempts before the task releases the bus and re-probes.
const INIT_RETRIES: u32 = 3;
/// Consecutive read failures before the driver re-probes and re-initialises.
const SAMPLE_ERROR_LIMIT: u32 = 20;
/// Upper bound for a single register access on the IMU bus.
///
/// A 12-byte burst at the configured rate finishes far below a millisecond, so
/// a transfer that runs longer means the bus is stuck: the BNO055 can hold SDA
/// low, and the `embassy-rp` async driver then waits on an interrupt that never
/// arrives. Bounding every access turns that hang into an ordinary error, and
/// the driver's next transfer disables and re-enables the controller, which
/// aborts the stuck one.
const I2C_TIMEOUT_MS: u64 = 20;

/// Non-blocking `DelayNs`: the 650 ms sensor reset must never stall the USB
/// and mainboard tasks that share the executor thread.
pub struct AsyncDelay;

impl DelayNs for AsyncDelay {
    async fn delay_ns(&mut self, ns: u32) {
        Timer::after(Duration::from_nanos(u64::from(ns))).await;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    AddressUnknown,
    AmbiguousAddress,
    InvalidChipId(u8),
    ModeSwitchFailed,
    Decode(CoreError),
    I2c(E),
    /// The transfer did not complete inside [`I2C_TIMEOUT_MS`]: a stuck bus,
    /// not a slow sensor.
    Timeout,
}

/// Probes both candidate addresses by reading CHIP_ID without writing.
pub async fn probe_address<I2C>(i2c: &mut I2C) -> Result<u8, Error<I2C::Error>>
where
    I2C: I2c,
{
    let mut found = None;
    for address in [FIRST_ADDRESS, SECOND_ADDRESS] {
        let mut id = [0u8; 1];
        let probe = with_timeout(
            Duration::from_millis(I2C_TIMEOUT_MS),
            i2c.write_read(address, &[REG_CHIP_ID], &mut id),
        )
        .await;
        if probe.is_ok_and(|result| result.is_ok()) && id[0] == CHIP_ID {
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
        with_timeout(
            Duration::from_millis(I2C_TIMEOUT_MS),
            self.i2c.write(self.address, &[register, value]),
        )
        .await
        .map_err(|_| Error::Timeout)?
        .map_err(Error::I2c)
    }

    async fn read(&mut self, register: u8, output: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        with_timeout(
            Duration::from_millis(I2C_TIMEOUT_MS),
            self.i2c.write_read(self.address, &[register], output),
        )
        .await
        .map_err(|_| Error::Timeout)?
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
    ///
    /// Returns whether a supplied profile was written and read back unchanged.
    /// A failed readback is reported to the caller so the sensor can fall back
    /// to fresh calibration instead of trusting unknown offsets.
    pub async fn init<D>(
        &mut self,
        delay: &mut D,
        profile: Option<&[u8; CALIBRATION_PROFILE_LEN]>,
    ) -> Result<bool, Error<I2C::Error>>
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

        let mut profile_applied = false;
        if let Some(bytes) = profile {
            // The profile spans a contiguous block starting at 0x55, so write
            // it as one auto-increment burst like the Bosch profile tooling.
            // Per-register writes can ACK while the block silently drops bytes
            // on a sensor whose profile must be restored as a unit.
            let mut frame = [0u8; 1 + CALIBRATION_PROFILE_LEN];
            frame[0] = REG_CALIBRATION_PROFILE;
            frame[1..].copy_from_slice(bytes);
            with_timeout(
                Duration::from_millis(I2C_TIMEOUT_MS),
                self.i2c.write(self.address, &frame),
            )
            .await
            .map_err(|_| Error::Timeout)?
            .map_err(Error::I2c)?;
            delay.delay_ms(MODE_SETTLE_MS).await;
            let mut readback = [0u8; CALIBRATION_PROFILE_LEN];
            self.read(REG_CALIBRATION_PROFILE, &mut readback).await?;
            profile_applied = readback == *bytes;
            if !profile_applied {
                xwarn!("imu calibration profile readback mismatch");
            }
        }

        self.write(REG_OPR_MODE, self.mode.register_value()).await?;
        delay.delay_ms(MODE_SETTLE_MS).await;
        let mut mode = [0u8; 1];
        self.read(REG_OPR_MODE, &mut mode).await?;
        if mode[0] != self.mode.register_value() {
            return Err(Error::ModeSwitchFailed);
        }
        Ok(profile_applied)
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

    /// Reads the 22-byte calibration profile. The profile registers are only
    /// valid in CONFIG mode, so the sensor briefly leaves its run mode and is
    /// restored before returning.
    pub async fn calibration_profile<D>(
        &mut self,
        delay: &mut D,
    ) -> Result<[u8; CALIBRATION_PROFILE_LEN], Error<I2C::Error>>
    where
        D: DelayNs,
    {
        self.select_page_zero().await?;
        self.write(REG_OPR_MODE, MODE_CONFIG).await?;
        delay.delay_ms(MODE_SETTLE_MS).await;
        let mut profile = [0u8; CALIBRATION_PROFILE_LEN];
        let read = self.read(REG_CALIBRATION_PROFILE, &mut profile).await;
        let restore = self.write(REG_OPR_MODE, self.mode.register_value()).await;
        delay.delay_ms(MODE_SETTLE_MS).await;
        read?;
        restore?;
        let mut mode = [0u8; 1];
        self.read(REG_OPR_MODE, &mut mode).await?;
        if mode[0] != self.mode.register_value() {
            return Err(Error::ModeSwitchFailed);
        }
        Ok(profile)
    }

    /// Fusion is healthy only after self-test and with no system error.
    pub async fn fusion_ok(&mut self) -> Result<bool, Error<I2C::Error>> {
        let mut status = [0u8; 1];
        let mut error = [0u8; 1];
        self.read(REG_SYS_STAT, &mut status).await?;
        self.read(REG_SYS_ERR, &mut error).await?;
        Ok(status[0] == FUSION_RUNNING && error[0] == NO_ERROR)
    }

    /// Returns the I2C peripheral so the task can re-probe after a failure.
    pub fn release(self) -> I2C {
        self.i2c
    }
}

/// Owns the BNO055 for the lifetime of the firmware.
///
/// A missing or slow sensor must never stop the USB console or the mainboard
/// link: discovery and initialisation retry here while every other task keeps
/// running. The state machine stays in self-test until the first good
/// initialisation, so no arming decision is made on an unverified IMU.
#[embassy_executor::task]
pub async fn imu_task(mut i2c: BoardI2c, mut flash: BoardFlash, config: RobotConfig) -> ! {
    let mut delay = AsyncDelay;
    let period_us = (config.timing.imu_period_ms * 1000.0) as u64;
    let mut ticker = Ticker::every(Duration::from_micros(period_us));

    // Give the sensor its power-on time before the first probe.
    Timer::after(Duration::from_millis(POWER_ON_MS)).await;
    let mut saved_profile = load_profile(&mut flash);

    loop {
        let address = probe_until_found(&mut i2c).await;
        let mut sensor = Bno055::new(i2c, address, OperationMode::ImuPlus);
        let Some(profile_verified) =
            init_until_ready(&mut sensor, &mut delay, saved_profile.as_ref()).await
        else {
            // The sensor answered its address but never accepted the mode
            // switch: release the bus and start discovery again.
            i2c = sensor.release();
            Timer::after(Duration::from_millis(PROBE_RETRY_MS)).await;
            continue;
        };
        if !profile_verified {
            // A saved record that could not be verified is not trusted; a
            // fresh calibration replaces it once live levels are ready.
            saved_profile = None;
        }
        let mut profile_restored = profile_verified;
        let mut profile_saved = profile_verified;
        let mut profile_checked = false;

        let calibration = announce_ready(&mut sensor, profile_restored).await;
        if let Some(calibration) = calibration {
            refresh_profile_state(
                &mut sensor,
                &mut delay,
                &mut flash,
                calibration,
                &mut saved_profile,
                &mut profile_restored,
                &mut profile_saved,
                &mut profile_checked,
            )
            .await;
            RUNTIME
                .lock()
                .await
                .set_imu_calibration(calibration, profile_saved, profile_restored);
        }
        note_self_test_passed().await;

        let mut consecutive_errors = 0u32;
        let mut calibration_ticks = 0u32;
        loop {
            ticker.next().await;
            match sensor.sample().await {
                Ok(sample) => {
                    consecutive_errors = 0;
                    let _ = IMU_SAMPLES.try_send(sample);
                }
                Err(_) => {
                    consecutive_errors = consecutive_errors.saturating_add(1);
                    RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
                    if consecutive_errors >= SAMPLE_ERROR_LIMIT {
                        break;
                    }
                }
            }
            calibration_ticks = calibration_ticks.saturating_add(1);
            if calibration_ticks >= CALIBRATION_POLL_TICKS {
                calibration_ticks = 0;
                match sensor.calibration().await {
                    Ok(calibration) => {
                        refresh_profile_state(
                            &mut sensor,
                            &mut delay,
                            &mut flash,
                            calibration,
                            &mut saved_profile,
                            &mut profile_restored,
                            &mut profile_saved,
                            &mut profile_checked,
                        )
                        .await;
                        RUNTIME.lock().await.set_imu_calibration(
                            calibration,
                            profile_saved,
                            profile_restored,
                        );
                    }
                    Err(_) => {
                        consecutive_errors = consecutive_errors.saturating_add(1);
                        RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
                        if consecutive_errors >= SAMPLE_ERROR_LIMIT {
                            break;
                        }
                    }
                }
            }
        }

        // The sensor stopped answering: release the bus and start over. The
        // balance loop keeps running on stale data and raises its own fault.
        i2c = sensor.release();
        Timer::after(Duration::from_millis(PROBE_RETRY_MS)).await;
    }
}

async fn probe_until_found(i2c: &mut BoardI2c) -> u8 {
    loop {
        if let Ok(address) = probe_address(i2c).await {
            return address;
        }
        RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
        Timer::after(Duration::from_millis(PROBE_RETRY_MS)).await;
    }
}

/// Initialises the sensor with bounded retries.
///
/// Returns `None` when the sensor keeps accepting writes but never completes
/// the mode switch, so the caller can re-probe instead of waiting forever.
async fn init_until_ready(
    sensor: &mut Bno055<BoardI2c>,
    delay: &mut AsyncDelay,
    profile: Option<&[u8; CALIBRATION_PROFILE_LEN]>,
) -> Option<bool> {
    for _ in 0..INIT_RETRIES {
        if let Ok(profile_verified) = sensor.init(delay, profile).await {
            return Some(profile_verified);
        }
        RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
        Timer::after(Duration::from_millis(INIT_RETRY_MS)).await;
    }
    None
}

/// Reconciles tracked profile state with one live `CALIB_STAT` read.
///
/// `CALIB_STAT` reports the live calibration routine rather than the loaded
/// offset registers, so its accelerometer level can move between 0 and 3
/// while a verified restored profile stays loaded. Keep that restored profile
/// as the saved backing while live levels are below 3. Once live gyro and
/// accelerometer calibration both reach level 3, read the active profile once;
/// keep the restored fallback when it still matches the saved record, and only
/// replace the saved profile and drop the fallback when the offsets changed.
/// When no verified profile was restored, persist the current profile as soon
/// as live accelerometer and gyro calibration reach level 3.
#[allow(clippy::too_many_arguments)]
async fn refresh_profile_state(
    sensor: &mut Bno055<BoardI2c>,
    delay: &mut AsyncDelay,
    flash: &mut BoardFlash,
    calibration: Calibration,
    saved_profile: &mut Option<[u8; CALIBRATION_PROFILE_LEN]>,
    profile_restored: &mut bool,
    profile_saved: &mut bool,
    profile_checked: &mut bool,
) {
    if !calibration.is_ready_for(OperationMode::ImuPlus) {
        *profile_checked = false;
        if *profile_restored {
            *profile_saved = true;
        }
        return;
    }
    if (*profile_saved && !*profile_restored) || *profile_checked {
        return;
    }
    if let Some(profile) = persist_profile(sensor, delay, flash).await {
        let unchanged = profile_matches_saved(saved_profile.as_ref(), &profile);
        *saved_profile = Some(profile);
        *profile_saved = true;
        if !unchanged {
            *profile_restored = false;
        }
        *profile_checked = true;
    }
}

async fn announce_ready(
    sensor: &mut Bno055<BoardI2c>,
    profile_restored: bool,
) -> Option<Calibration> {
    if !sensor.fusion_ok().await.unwrap_or(false) {
        xwarn!("imu fusion not settled yet");
    }
    match sensor.calibration().await {
        Ok(calibration) => {
            if calibration.is_ready_with_restored_profile(OperationMode::ImuPlus, profile_restored)
            {
                if profile_restored && calibration.accel < 3 {
                    xinfo!("imu calibration profile restored");
                } else {
                    xinfo!("imu accel+gyro calibrated");
                }
            } else {
                xwarn!("imu calibration incomplete");
            }
            Some(calibration)
        }
        Err(_) => {
            xwarn!("imu calibration read failed");
            None
        }
    }
}

fn profile_offset(flash: &BoardFlash) -> u32 {
    (flash.capacity() - ERASE_SIZE) as u32
}

fn load_profile(flash: &mut BoardFlash) -> Option<[u8; CALIBRATION_PROFILE_LEN]> {
    let offset = profile_offset(flash);
    let mut record = [0u8; PROFILE_RECORD_LEN];
    if flash.blocking_read(offset, &mut record).is_err() {
        xwarn!("imu calibration profile flash read failed");
        return None;
    }
    let profile = decode_profile_record(&record);
    if profile.is_some() {
        xinfo!("imu calibration profile loaded");
    }
    profile
}

fn save_profile(flash: &mut BoardFlash, profile: &[u8; CALIBRATION_PROFILE_LEN]) -> bool {
    let offset = profile_offset(flash);
    let mut record = [0u8; PROFILE_RECORD_LEN];
    encode_profile_record(profile, &mut record);
    let mut current = [0u8; PROFILE_RECORD_LEN];
    if flash.blocking_read(offset, &mut current).is_ok() && current == record {
        return true;
    }
    if flash
        .blocking_erase(offset, offset + ERASE_SIZE as u32)
        .is_err()
    {
        xwarn!("imu calibration profile flash erase failed");
        return false;
    }
    if flash.blocking_write(offset, &record).is_err() {
        xwarn!("imu calibration profile flash write failed");
        return false;
    }
    let mut verify = [0u8; PROFILE_RECORD_LEN];
    if flash.blocking_read(offset, &mut verify).is_err() || verify != record {
        xwarn!("imu calibration profile flash verify failed");
        return false;
    }
    xinfo!("imu calibration profile saved");
    true
}

async fn persist_profile(
    sensor: &mut Bno055<BoardI2c>,
    delay: &mut AsyncDelay,
    flash: &mut BoardFlash,
) -> Option<[u8; CALIBRATION_PROFILE_LEN]> {
    match sensor.calibration_profile(delay).await {
        Ok(profile) => {
            if save_profile(flash, &profile) {
                Some(profile)
            } else {
                None
            }
        }
        Err(_) => {
            RUNTIME.lock().await.record_counter(FaultCode::ImuTimeout);
            xwarn!("imu calibration profile read failed");
            None
        }
    }
}

async fn note_self_test_passed() {
    let mut runtime = RUNTIME.lock().await;
    // Only the boot path is completed here. A latched fault (watchdog, charger
    // interlock) must be cleared by an explicit operator action, never by a
    // sensor that happens to answer again.
    match runtime.state {
        State::Boot | State::SelfTest => {
            runtime.apply(Event::SelfTestPassed);
        }
        _ => {}
    }
}
