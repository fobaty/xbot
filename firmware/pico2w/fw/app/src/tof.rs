//! Forward multizone ToF on its own I2C0 bus.
//!
//! The sensor is an assist, so its absence must never block boot or arming:
//! the task retries in the background and the balance task sees no fresh
//! frame, which opens the gate. The 84 KB microcode upload stays on I2C0 so it
//! can never stall the 100 Hz BNO055 on I2C1.
//!
//! Ranging runs in 8x8 at the rate in `robot.toml`; the mission link sends
//! the 64-zone snapshot in five 53-byte chunks so the full grid reaches the
//! dashboard without enlarging the frozen mission payload. Pico sleep parks
//! the sensor by stopping ranging before driving LPn low; wake raises LPn and
//! runs the full initialisation again before frames resume.

use embassy_futures::select::{select, Either};
use embassy_rp::gpio::Output;
use embassy_rp::i2c::{Async, I2c as EmbassyI2c};
use embassy_rp::peripherals::I2C0;
use embassy_time::{Duration, Timer};
use vl53_8x8::sensor::Variant;
use vl53_8x8::{RangingMode, Resolution, Sensor, TargetOrder};
use xbot_core::config::RobotConfig;
use xbot_core::tof::{canonical_index_8x8, Zone, MAX_RANGE_MM, ZONES_8X8};

use crate::imu::AsyncDelay;
use crate::shared::{now_ms, TofSample, TOF_SAMPLES, TOF_STANDBY};
use crate::{xinfo, xwarn};

pub type TofI2c = EmbassyI2c<'static, I2C0, Async>;
pub type TofSensor = Sensor<TofI2c, AsyncDelay, Output<'static>>;

/// Gap between full initialisation attempts while the sensor is absent or a
/// read path keeps failing. Boot and the balance loop never wait for it.
const RETRY_MS: u64 = 2_000;

#[embassy_executor::task]
pub async fn tof_task(i2c: TofI2c, lpn: Output<'static>, config: RobotConfig) -> ! {
    let mut sensor = Sensor::new(i2c, AsyncDelay).with_lpn_pin(lpn);
    let mut standby = false;

    loop {
        if standby {
            // LPn low silences I2C; only the next wake request may touch the
            // sensor, and repeated sleep heartbeats must not wake it.
            if TOF_STANDBY.wait().await {
                continue;
            }
            wake_sensor(&mut sensor);
            standby = false;
            xinfo!("tof: awake; re-initialising");
        } else if TOF_STANDBY.try_take() == Some(true) {
            enter_standby(&mut sensor).await;
            standby = true;
            continue;
        }

        let mut ranging = false;
        match configure(&mut sensor, &config).await {
            Ok(variant) => {
                ranging = true;
                xinfo!(
                    "tof: {} ready at {} Hz",
                    variant_name(variant),
                    config.tof.range_hz as u32
                );
            }
            Err(()) => {
                if TOF_STANDBY.try_take() == Some(true) {
                    enter_standby(&mut sensor).await;
                    standby = true;
                    continue;
                }
                xwarn!("tof: init failed; forward assist stays open");
            }
        }

        if ranging {
            loop {
                if TOF_STANDBY.try_take() == Some(true) {
                    enter_standby(&mut sensor).await;
                    standby = true;
                    break;
                }
                if stream_frame(&mut sensor, config.tof.flip_180)
                    .await
                    .is_err()
                {
                    // Stop before init so the next call cannot inherit a ranging
                    // session; the gate already opened because no frame arrives.
                    xwarn!("tof: frame read failed; re-initialising");
                    let _ = sensor.stop_ranging().await;
                    break;
                }
            }
            if standby {
                continue;
            }
        }

        // Retry after a failed init or frame read, but honour a standby request
        // immediately instead of leaving the sensor ranging through the wait.
        match select(
            Timer::after(Duration::from_millis(RETRY_MS)),
            TOF_STANDBY.wait(),
        )
        .await
        {
            Either::First(()) => {}
            Either::Second(true) => {
                enter_standby(&mut sensor).await;
                standby = true;
            }
            Either::Second(false) => {}
        }
    }
}

/// Parks the sensor in Pico sleep. Stop ranging before driving LPn low so the
/// VCSEL is off before the interface is disabled; a missing sensor fails this
/// call harmlessly because LPn low is still the safe resting state.
async fn enter_standby(sensor: &mut TofSensor) {
    let _ = sensor.stop_ranging().await;
    if sensor.lpn_disable().is_err() {
        xwarn!("tof: LPn low failed");
    }
    xinfo!("tof: standby");
}

/// Raises LPn so the next configure can detect and upload the microcode.
fn wake_sensor(sensor: &mut TofSensor) {
    if sensor.lpn_enable().is_err() {
        xwarn!("tof: LPn high failed");
    }
}

/// Detects the variant, uploads the microcode and starts an 8x8 session.
///
/// Continuous mode keeps the VCSEL on for the whole frame: it has the best
/// ambient immunity, and the sensor sits on a dedicated bus so the extra bus
/// traffic only costs this task.
async fn configure(sensor: &mut TofSensor, config: &RobotConfig) -> Result<Variant, ()> {
    sensor.init().await.map_err(|_| ())?;
    let variant = sensor.variant();
    sensor
        .set_resolution(Resolution::Res8x8)
        .await
        .map_err(|_| ())?;
    // The nearest target is the one the stop gate must see; strongest would
    // prefer a reflective far wall over a dark object right in front.
    sensor
        .set_target_order(TargetOrder::Closest)
        .await
        .map_err(|_| ())?;
    sensor
        .set_ranging_mode(RangingMode::Continuous)
        .await
        .map_err(|_| ())?;
    sensor
        .set_ranging_frequency_hz(config.tof.range_hz)
        .await
        .map_err(|_| ())?;
    sensor.start_ranging().await.map_err(|_| ())?;
    Ok(variant)
}

/// Reads one frame and publishes it as the latest-value snapshot.
async fn stream_frame(sensor: &mut TofSensor, flip_180: bool) -> Result<(), ()> {
    sensor.poll_data_ready().await.map_err(|_| ())?;
    let data = sensor.get_ranging_data().await.map_err(|_| ())?;
    let mut zones = [Zone {
        distance_mm: MAX_RANGE_MM,
        status: 255,
    }; ZONES_8X8];
    for (canonical, zone) in zones.iter_mut().enumerate() {
        // The driver reports negative distances for saturated zones and can
        // exceed the ULD code limit on a very strong return. The wire field is
        // an unsigned millimetre code, so clamp both ends: the status byte, not
        // an invented distance, carries the "no target" meaning.
        let raw_index = if flip_180 {
            canonical_index_8x8(canonical)
        } else {
            canonical
        };
        let distance = data.distance_mm[raw_index].clamp(0, MAX_RANGE_MM as i16);
        zone.distance_mm = distance as u16;
        zone.status = data.target_status[raw_index];
    }
    let _ = TOF_SAMPLES.try_send(TofSample {
        zones,
        at_ms: now_ms(),
    });
    Ok(())
}

fn variant_name(variant: Variant) -> &'static str {
    match variant {
        Variant::L5 => "VL53L5CX",
        Variant::L7 => "VL53L7CX",
        Variant::L8 => "VL53L8CX",
    }
}
