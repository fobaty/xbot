//! BNO055 register facts and pure sample decoding.
//!
//! Register addresses, scale factors and mode codes are datasheet constants,
//! not tunable numbers. Bus rate and sample period live in `robot.toml`.
//! The I2C address is UNVERIFIED in `docs/hardware.md` and is always supplied
//! by the caller; the default mode is `IMUPLUS` as required there.
//!
//! The chip frame and the chassis frame differ: the module is soldered with its
//! printed X axis to the rear and its Y axis to the right. [`decode_sample`]
//! maps every sample into the chassis frame, so no consumer of [`ImuSample`]
//! knows how the module is mounted.

use xbot_core::error::CoreError;
use xbot_core::protocol::crc8_dvb_s2;

pub const CHIP_ID: u8 = 0xA0;
pub const REG_CHIP_ID: u8 = 0x00;
pub const REG_PAGE_ID: u8 = 0x07;
pub const REG_GYRO_X_LSB: u8 = 0x14;
pub const REG_EUL_H_LSB: u8 = 0x1A;
pub const REG_TEMP: u8 = 0x34;
pub const REG_CALIB_STAT: u8 = 0x35;
pub const REG_ST_RESULT: u8 = 0x36;
pub const REG_SYS_STAT: u8 = 0x39;
pub const REG_SYS_ERR: u8 = 0x3A;
pub const REG_UNIT_SEL: u8 = 0x3B;
pub const REG_OPR_MODE: u8 = 0x3D;
pub const REG_PWR_MODE: u8 = 0x3E;
pub const REG_SYS_TRIGGER: u8 = 0x3F;
pub const REG_TEMP_SOURCE: u8 = 0x40;
pub const REG_CALIBRATION_PROFILE: u8 = 0x55;
pub const CALIBRATION_PROFILE_LEN: usize = 22;
/// Flash storage record: magic, version, the 22-byte profile and a CRC.
pub const PROFILE_RECORD_MAGIC: [u8; 4] = *b"XBCP";
pub const PROFILE_RECORD_VERSION: u8 = 1;
pub const PROFILE_RECORD_LEN: usize = 28;

pub const PAGE_0: u8 = 0x00;
pub const MODE_CONFIG: u8 = 0x00;
pub const MODE_IMUPLUS: u8 = 0x08;
pub const MODE_NDOF: u8 = 0x0C;
pub const UNIT_SEL_DEFAULT: u8 = 0x00;
pub const SOFT_RESET: u8 = 0x20;
pub const POWER_NORMAL: u8 = 0x00;
pub const SELF_TEST_OK: u8 = 0x0F;
pub const FUSION_RUNNING: u8 = 0x05;
pub const NO_ERROR: u8 = 0x00;

pub const MOTION_BURST_LEN: usize = 12;
pub const LSB_PER_DEG: f32 = 16.0;
pub const LSB_PER_DEG_PER_S: f32 = 16.0;
pub const LSB_PER_CELSIUS: f32 = 1.0;

/// Sensor fusion mode. Motor current corrupts the magnetometer, so `IMUPLUS`
/// is the project mode from `docs/hardware.md`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationMode {
    ImuPlus,
    Ndof,
}

impl OperationMode {
    pub const fn register_value(self) -> u8 {
        match self {
            Self::ImuPlus => MODE_IMUPLUS,
            Self::Ndof => MODE_NDOF,
        }
    }
}

/// One decoded BNO055 sample, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub heading_rad: f32,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub gyro_x_rad_s: f32,
    pub gyro_y_rad_s: f32,
    pub gyro_z_rad_s: f32,
    pub temperature_c: f32,
}

impl ImuSample {
    /// Angular rate that pairs with `pitch_rad`, in rad/s.
    ///
    /// The mount map in `decode_sample` puts the chassis pitch rate into
    /// `gyro_x_rad_s`, including the sign flip that the BNO055's inverted
    /// Euler roll requires, so this field is always the one to use. Feeding
    /// `gyro_y_rad_s` here would damp the wrong motion.
    pub const fn pitch_rate_rad_s(&self) -> f32 {
        self.gyro_x_rad_s
    }
}

/// Two-bit calibration levels from `CALIB_STAT`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration {
    pub sys: u8,
    pub gyro: u8,
    pub accel: u8,
    pub mag: u8,
}

impl Calibration {
    /// IMUPLUS needs only accelerometer and gyro calibration; the
    /// magnetometer is not used for balance.
    pub const fn is_ready_for(self, mode: OperationMode) -> bool {
        self.accel == 3
            && self.gyro == 3
            && match mode {
                OperationMode::ImuPlus => true,
                OperationMode::Ndof => self.mag == 3 && self.sys == 3,
            }
    }

    /// IMUPLUS readiness when a verified flash profile supplies the
    /// accelerometer calibration. `CALIB_STAT` reports the live calibration
    /// routine, not the offset registers the BNO055 was loaded with, so the
    /// live accelerometer level can sit anywhere below 3 while the restored
    /// offsets remain active. Only the gyro level must still reach 3 live.
    pub const fn is_ready_with_restored_profile(
        self,
        mode: OperationMode,
        restored_accel: bool,
    ) -> bool {
        match mode {
            OperationMode::ImuPlus => self.gyro == 3 && (self.accel == 3 || restored_accel),
            OperationMode::Ndof => self.is_ready_for(mode),
        }
    }
}

/// One sample in the chip's own frame, exactly as the registers report it.
///
/// Only `decode_sample` sees this type: everything else works in the chassis
/// frame and must never learn the chip orientation.
struct ChipSample {
    heading_rad: f32,
    roll_rad: f32,
    pitch_rad: f32,
    gyro_x_rad_s: f32,
    gyro_y_rad_s: f32,
    gyro_z_rad_s: f32,
    temperature_c: f32,
}

/// Decodes a 12-byte burst starting at `0x14`: gyro XYZ then Euler H/R/P,
/// all little-endian i16. `UNIT_SEL` must have been forced to `0x00`.
fn decode_chip(motion: &[u8], temp_raw: i8) -> Result<ChipSample, CoreError> {
    if motion.len() < MOTION_BURST_LEN {
        return Err(CoreError::InvalidLength);
    }
    let read = |offset: usize| -> i16 { i16::from_le_bytes([motion[offset], motion[offset + 1]]) };
    let to_radians =
        |raw: i16| -> f32 { f32::from(raw) / LSB_PER_DEG * core::f32::consts::PI / 180.0 };
    let to_radians_per_second =
        |raw: i16| -> f32 { f32::from(raw) / LSB_PER_DEG_PER_S * core::f32::consts::PI / 180.0 };
    Ok(ChipSample {
        gyro_x_rad_s: to_radians_per_second(read(0)),
        gyro_y_rad_s: to_radians_per_second(read(2)),
        gyro_z_rad_s: to_radians_per_second(read(4)),
        heading_rad: to_radians(read(6)),
        roll_rad: to_radians(read(8)),
        pitch_rad: to_radians(read(10)),
        temperature_c: f32::from(temp_raw) / LSB_PER_CELSIUS,
    })
}

/// Decodes one sample and maps the chip frame into the chassis frame.
///
/// The module is soldered with its printed X axis pointing to the rear, its Y
/// axis to the right and Z up, so the chip frame is a quarter turn away from
/// the chassis frame. Bench measurement on the assembled robot fixes the signs:
/// a nose-down lean raises the chip's Euler roll, and a lean to the right raises
/// its Euler pitch. Chassis pitch is therefore the Euler roll unchanged and
/// chassis roll is the negated Euler pitch.
///
/// The BNO055 reports Euler roll inverted against its own Y gyro, while Euler
/// pitch and the X gyro do share a sign. The chassis pitch rate is therefore
/// `-gyro_y`; remapping it into `gyro_x_rad_s` keeps
/// [`ImuSample::pitch_rate_rad_s`] on the same side as `pitch_rad`, which is
/// what the balance loop damps against.
pub fn decode_sample(motion: &[u8], temp_raw: i8) -> Result<ImuSample, CoreError> {
    let chip = decode_chip(motion, temp_raw)?;
    Ok(ImuSample {
        heading_rad: chip.heading_rad,
        roll_rad: -chip.pitch_rad,
        pitch_rad: chip.roll_rad,
        gyro_x_rad_s: -chip.gyro_y_rad_s,
        gyro_y_rad_s: -chip.gyro_x_rad_s,
        gyro_z_rad_s: chip.gyro_z_rad_s,
        temperature_c: chip.temperature_c,
    })
}

pub fn decode_calibration(raw: u8) -> Calibration {
    Calibration {
        mag: raw & 0x03,
        accel: (raw >> 2) & 0x03,
        gyro: (raw >> 4) & 0x03,
        sys: (raw >> 6) & 0x03,
    }
}

/// Encodes the BNO055 calibration profile for the reserved flash sector.
pub fn encode_profile_record(
    profile: &[u8; CALIBRATION_PROFILE_LEN],
    out: &mut [u8; PROFILE_RECORD_LEN],
) {
    out[..4].copy_from_slice(&PROFILE_RECORD_MAGIC);
    out[4] = PROFILE_RECORD_VERSION;
    out[5..5 + CALIBRATION_PROFILE_LEN].copy_from_slice(profile);
    let checksum = crc8_dvb_s2(&out[..PROFILE_RECORD_LEN - 1]);
    out[PROFILE_RECORD_LEN - 1] = checksum;
}

/// Decodes a saved profile; a blank sector, old layout or bad CRC is `None`.
pub fn decode_profile_record(record: &[u8]) -> Option<[u8; CALIBRATION_PROFILE_LEN]> {
    if record.len() != PROFILE_RECORD_LEN {
        return None;
    }
    if record[..4] != PROFILE_RECORD_MAGIC {
        return None;
    }
    if record[4] != PROFILE_RECORD_VERSION {
        return None;
    }
    if crc8_dvb_s2(&record[..PROFILE_RECORD_LEN - 1]) != record[PROFILE_RECORD_LEN - 1] {
        return None;
    }
    let mut profile = [0u8; CALIBRATION_PROFILE_LEN];
    profile.copy_from_slice(&record[5..5 + CALIBRATION_PROFILE_LEN]);
    Some(profile)
}

/// Returns whether `active` is already the saved calibration profile.
pub fn profile_matches_saved(
    saved: Option<&[u8; CALIBRATION_PROFILE_LEN]>,
    active: &[u8; CALIBRATION_PROFILE_LEN],
) -> bool {
    saved.is_some_and(|saved| saved == active)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f32, expected: f32) {
        assert!((actual - expected).abs() < 1.0e-6, "{actual} != {expected}");
    }

    #[test]
    fn zero_burst_decodes_to_zero_sample() {
        let sample = decode_sample(&[0u8; MOTION_BURST_LEN], 0).unwrap();
        near(sample.roll_rad, 0.0);
        near(sample.pitch_rad, 0.0);
        near(sample.gyro_z_rad_s, 0.0);
        near(sample.temperature_c, 0.0);
    }

    #[test]
    fn chip_scales_match_bosch_datasheet_vectors() {
        let mut motion = [0u8; MOTION_BURST_LEN];
        motion[0..2].copy_from_slice(&256i16.to_le_bytes());
        motion[8..10].copy_from_slice(&(-256i16).to_le_bytes());
        motion[10..12].copy_from_slice(&16i16.to_le_bytes());
        let chip = decode_chip(&motion, 23).unwrap();
        near(chip.gyro_x_rad_s, 0.279_252_68);
        near(chip.roll_rad, -0.279_252_68);
        near(chip.pitch_rad, 0.017_453_292);
        near(chip.temperature_c, 23.0);
    }

    /// The module is soldered X-to-rear, Y-to-right, so the chassis pitch axis
    /// is the chip's Y and the two Euler angles swap. The BNO055 reports Euler
    /// roll inverted against its Y gyro, so a nose-down sample carries a
    /// positive Euler roll and a negative Y rate; the mapped pitch and its rate
    /// must still share a sign, or the balance loop would run as positive
    /// feedback.
    #[test]
    fn quarter_turn_mount_moves_pitch_onto_the_lateral_axis() {
        let angle = (20.0 * LSB_PER_DEG) as i16;
        let rate = (-20.0 * LSB_PER_DEG_PER_S) as i16;
        let mut motion = [0u8; MOTION_BURST_LEN];
        motion[2..4].copy_from_slice(&rate.to_le_bytes());
        motion[8..10].copy_from_slice(&angle.to_le_bytes());
        let sample = decode_sample(&motion, 0).unwrap();
        near(sample.pitch_rad, 0.349_065_85);
        near(sample.gyro_x_rad_s, 0.349_065_85);
        near(sample.roll_rad, 0.0);
        near(sample.gyro_y_rad_s, 0.0);
        assert_eq!(
            sample.pitch_rad.signum(),
            sample.pitch_rate_rad_s().signum()
        );
    }

    /// The roll axis comes from the chip's Euler pitch, which does share a sign
    /// with the X gyro. A right-side-down sample carries a negative Euler pitch
    /// and a negative X rate, so the mapped roll and its rate are both positive.
    #[test]
    fn roll_maps_to_the_negated_chip_pitch() {
        let angle = (-20.0 * LSB_PER_DEG) as i16;
        let rate = (-20.0 * LSB_PER_DEG_PER_S) as i16;
        let mut motion = [0u8; MOTION_BURST_LEN];
        motion[0..2].copy_from_slice(&rate.to_le_bytes());
        motion[10..12].copy_from_slice(&angle.to_le_bytes());
        let sample = decode_sample(&motion, 0).unwrap();
        near(sample.roll_rad, 0.349_065_85);
        near(sample.gyro_y_rad_s, 0.349_065_85);
        near(sample.pitch_rad, 0.0);
        near(sample.gyro_x_rad_s, 0.0);
        assert_eq!(sample.roll_rad.signum(), sample.gyro_y_rad_s.signum());
    }

    #[test]
    fn truncated_burst_is_rejected() {
        assert_eq!(
            decode_sample(&[0u8; MOTION_BURST_LEN - 1], 0),
            Err(CoreError::InvalidLength)
        );
    }

    #[test]
    fn calibration_levels_and_mode_gate() {
        assert_eq!(
            decode_calibration(0xFF),
            Calibration {
                sys: 3,
                gyro: 3,
                accel: 3,
                mag: 3
            }
        );
        assert_eq!(
            decode_calibration(0xE4),
            Calibration {
                sys: 3,
                gyro: 2,
                accel: 1,
                mag: 0
            }
        );
        let imu_ready = Calibration {
            sys: 0,
            gyro: 3,
            accel: 3,
            mag: 0,
        };
        assert!(imu_ready.is_ready_for(OperationMode::ImuPlus));
        assert!(imu_ready.is_ready_with_restored_profile(OperationMode::ImuPlus, false));
        assert!(!imu_ready.is_ready_for(OperationMode::Ndof));
        assert_eq!(OperationMode::ImuPlus.register_value(), MODE_IMUPLUS);

        let restored = Calibration {
            sys: 0,
            gyro: 3,
            accel: 0,
            mag: 0,
        };
        assert!(!restored.is_ready_for(OperationMode::ImuPlus));
        assert!(restored.is_ready_with_restored_profile(OperationMode::ImuPlus, true));
        assert!(!restored.is_ready_with_restored_profile(OperationMode::ImuPlus, false));
        let partway = Calibration {
            accel: 1,
            ..restored
        };
        assert!(!partway.is_ready_for(OperationMode::ImuPlus));
        assert!(partway.is_ready_with_restored_profile(OperationMode::ImuPlus, true));
        assert!(!partway.is_ready_with_restored_profile(OperationMode::ImuPlus, false));
        let gyro_waiting = Calibration {
            gyro: 2,
            ..restored
        };
        assert!(!gyro_waiting.is_ready_with_restored_profile(OperationMode::ImuPlus, true));
        assert!(!imu_ready.is_ready_with_restored_profile(OperationMode::Ndof, false));
    }

    #[test]
    fn calibration_profile_record_round_trips_and_detects_corruption() {
        let mut profile = [0u8; CALIBRATION_PROFILE_LEN];
        for (index, byte) in profile.iter_mut().enumerate() {
            *byte = index as u8 * 7 + 3;
        }
        let mut record = [0u8; PROFILE_RECORD_LEN];
        encode_profile_record(&profile, &mut record);
        assert_eq!(record[..4], PROFILE_RECORD_MAGIC);
        assert_eq!(record[4], PROFILE_RECORD_VERSION);
        assert_eq!(decode_profile_record(&record), Some(profile));

        let mut corrupted = record;
        corrupted[10] ^= 0x01;
        assert_eq!(decode_profile_record(&corrupted), None);
        let mut wrong_version = record;
        wrong_version[4] = PROFILE_RECORD_VERSION + 1;
        assert_eq!(decode_profile_record(&wrong_version), None);
        assert_eq!(decode_profile_record(&[0xFF; PROFILE_RECORD_LEN]), None);
        assert_eq!(
            decode_profile_record(&record[..PROFILE_RECORD_LEN - 1]),
            None
        );
        assert!(profile_matches_saved(Some(&profile), &profile));
        assert!(!profile_matches_saved(None, &profile));
        let mut changed = profile;
        changed[0] ^= 0x01;
        assert!(!profile_matches_saved(Some(&profile), &changed));
    }
}
