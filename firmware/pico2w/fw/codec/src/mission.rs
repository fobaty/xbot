//! Payload codecs for the RPi mission link. Header, CRC and COBS live in
//! `xbot-core`; only the frozen payload layouts live here.
//!
//! `docs/protocol.md` owns every byte. Values are normalised to `[-1, 1]`.

use xbot_core::calibration::{HomeMode, HomePhase, HomeReject};
use xbot_core::control::PROFILE_MAX;
use xbot_core::error::CoreError;
use xbot_core::protocol::CRSF_CHANNEL_COUNT;
use xbot_core::state::State;
use xbot_core::tof::{Zone, MAX_RANGE_MM, ZONES_8X8};
use xbot_core::units::{checked, clamp, setpoint_axis};

use crate::imu::{Calibration, OperationMode};

pub const SETPOINT_PAYLOAD_LEN: usize = 4;
pub const TELEMETRY_PAYLOAD_LEN: usize = 17;
pub const DETAIL_PAYLOAD_LEN: usize = 47;
pub const RADIO_PAYLOAD_LEN: usize = 10;
/// RADIO_CHANNELS: arm/age/axes, the compiled map, 16 raw channels and the
/// receiver-side UART diagnostics. 53 bytes fills the frozen payload ceiling.
pub const RADIO_CHANNELS_PAYLOAD_LEN: usize = 53;
pub const HOME_CMD_PAYLOAD_LEN: usize = 1;
pub const SLEEP_CMD_PAYLOAD_LEN: usize = 1;
/// BENCH_MOTOR_CMD: op byte plus little-endian `i16` throttle and steer.
pub const BENCH_MOTOR_CMD_PAYLOAD_LEN: usize = 5;
/// BENCH_TUNE_CMD: op byte plus six little-endian `f32` gains.
pub const BENCH_TUNE_CMD_PAYLOAD_LEN: usize = 25;
pub const SLEEP_PAYLOAD_LEN: usize = 1;
pub const HOME_PAYLOAD_LEN: usize = 7;
pub const HOME_BASE_PAYLOAD_LEN: usize = 3;
/// IMU_CALIBRATION: flags, the packed CALIB_STAT levels and the status age.
pub const IMU_CALIBRATION_PAYLOAD_LEN: usize = 4;
/// TOF_GRID: flags, gate distance, age, frame id, chunk index/count and 15
/// zones of (distance, status). Five chunks carry all 64 zones in 53 bytes.
pub const TOF_GRID_PAYLOAD_LEN: usize = 53;
pub const TOF_GRID_HEADER_LEN: usize = 8;
pub const TOF_GRID_ZONE_OFFSET: usize = 8;
pub const TOF_GRID_ZONE_LEN: usize = 3;
pub const TOF_GRID_ZONES_PER_CHUNK: usize = 15;
pub const TOF_GRID_CHUNKS: u8 = 5;
/// TOF flag bit 0: a fresh snapshot is present.
pub const TOF_PRESENT: u8 = 0x01;
/// TOF flag bit 1: the gate removed forward motion for this snapshot.
pub const TOF_BLOCKED: u8 = 0x02;
/// TOF flag bit 2: the snapshot is inside `[tof] stale_ms`.
pub const TOF_FRESH: u8 = 0x04;
pub const COMMAND_SCALE: f32 = 1000.0;
/// MOTION: state, IMU, feedback, ToF gate, applied setpoint, controller terms,
/// hold offset and encoder/motor state in the frozen 53-byte payload ceiling.
pub const MOTION_PAYLOAD_LEN: usize = 53;
/// MOTION flag bit 0: the latest IMU sample is present.
pub const MOTION_IMU_PRESENT: u8 = 0x01;
/// MOTION flag bit 1: the latest mainboard feedback frame is present.
pub const MOTION_FEEDBACK_PRESENT: u8 = 0x02;
/// MOTION flag bit 2: the IMU sample is inside `command_timeout_ms`.
pub const MOTION_IMU_FRESH: u8 = 0x04;
/// MOTION flag bit 3: the mainboard feedback is inside `command_timeout_ms`.
pub const MOTION_FEEDBACK_FRESH: u8 = 0x08;
/// MOTION flag bit 4: the ToF frame is inside `[tof] stale_ms`.
pub const MOTION_TOF_FRESH: u8 = 0x10;
/// MOTION flag bit 5: the ToF gate removed forward motion.
pub const MOTION_TOF_BLOCKED: u8 = 0x20;
/// MOTION flag bit 6: zero-command equilibrium hold is active.
pub const MOTION_HOLD_ACTIVE: u8 = 0x40;

/// HOLD_STATUS: flags, state, bounded offset, configured limit and cumulative
/// rollback count. Kept separate from the frozen 53-byte MOTION layout.
pub const HOLD_STATUS_PAYLOAD_LEN: usize = 10;
/// HOLD_STATUS flag bit 0: the explicit HOLD condition is active.
pub const HOLD_STATUS_ACTIVE: u8 = 0x01;
/// HOLD_STATUS flag bit 1: compensation is frozen (command/capture/stale or bound).
pub const HOLD_STATUS_FROZEN: u8 = 0x02;
/// HOLD_STATUS flag bit 2: the offset reached its configured bound.
pub const HOLD_STATUS_AT_BOUND: u8 = 0x04;

/// `last_fault` sentinel: no fault has been recorded since boot.
pub const DETAIL_NO_FAULT: u8 = 0xFF;
/// RADIO flag bit 0: a link statistics sample is present in this frame.
pub const RADIO_LINK_PRESENT: u8 = 0x01;
/// RADIO_CHANNELS flag bit 0: a raw RC frame sample is present.
pub const RADIO_CHANNELS_PRESENT: u8 = 0x01;
/// RADIO_CHANNELS flag bit 1: the decoded arm switch is high.
pub const RADIO_CHANNELS_ARM_HIGH: u8 = 0x02;
/// RADIO_CHANNELS flag bit 2: the throttle stick is inside the neutral window.
pub const RADIO_CHANNELS_THROTTLE_NEUTRAL: u8 = 0x04;
/// RADIO_CHANNELS flag bit 3: the steering stick is inside the deadband.
pub const RADIO_CHANNELS_STEER_CENTERED: u8 = 0x08;
/// HOME flag bit 0: a trim is recorded, so the value is meaningful.
pub const HOME_TRIM_PRESENT: u8 = 0x01;
/// HOME_BASE flag bit 0: `robot.toml` carries a compiled baseline trim.
pub const HOME_BASE_TRIM_PRESENT: u8 = 0x01;
/// HOME_CMD mode code that restores the compiled baseline instead of capturing.
pub const HOME_CMD_RESTORE: u8 = 2;
/// SLEEP flag bit 0: the Pico is holding sleep mode.
pub const SLEEP_STATE_ACTIVE: u8 = 0x01;
/// BENCH_MOTOR_CMD op byte: stop the open-loop bench demand.
pub const BENCH_MOTOR_OFF: u8 = 0;
/// BENCH_MOTOR_CMD op byte: apply or refresh the open-loop bench demand.
pub const BENCH_MOTOR_APPLY: u8 = 1;
/// BENCH_TUNE_CMD op byte: clear the bench gain override.
pub const BENCH_TUNE_OFF: u8 = 0;
/// BENCH_TUNE_CMD op byte: install the bench gain override.
pub const BENCH_TUNE_APPLY: u8 = 1;
/// IMU_CALIBRATION flag bit 0: a BNO055 calibration status read exists.
pub const IMU_CALIBRATION_PRESENT: u8 = 0x01;
/// IMU_CALIBRATION flag bit 1: the active ready calibration is saved in flash.
pub const IMU_CALIBRATION_PROFILE_SAVED: u8 = 0x02;
/// IMU_CALIBRATION flag bit 2: the saved flash profile is supplying the
/// accelerometer calibration while live `CALIB_STAT` accelerometer is below 3.
pub const IMU_CALIBRATION_PROFILE_RESTORED: u8 = 0x04;

/// TELEMETRY authority bits. The mission service reports each source
/// independently so the page can show which heartbeat keeps the robot armed.
pub const AUTHORITY_CONSOLE: u8 = 0x01;
pub const AUTHORITY_RADIO: u8 = 0x02;
pub const AUTHORITY_MISSION: u8 = 0x04;

/// SETPOINT payload: little-endian `i16` throttle and steer in -1000..1000.
pub fn decode_setpoint_payload(payload: &[u8]) -> Result<(f32, f32), CoreError> {
    if payload.len() != SETPOINT_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let normalise = |bytes: [u8; 2]| -> Result<f32, CoreError> {
        let raw = i16::from_le_bytes(bytes);
        clamp(f32::from(raw) / COMMAND_SCALE, -1.0, 1.0)
    };
    Ok((
        normalise([payload[0], payload[1]])?,
        normalise([payload[2], payload[3]])?,
    ))
}

/// HOME command: a capture mode or a restore of the compiled baseline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HomeCommand {
    Capture(HomeMode),
    Restore,
}

/// HOME command payload: one `HomeMode` code, or the restore code.
pub fn decode_home_command(payload: &[u8]) -> Result<HomeCommand, CoreError> {
    if payload.len() != HOME_CMD_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[0] == HOME_CMD_RESTORE {
        return Ok(HomeCommand::Restore);
    }
    HomeMode::from_code(payload[0])
        .map(HomeCommand::Capture)
        .ok_or(CoreError::OutOfRange)
}

/// SLEEP_CMD payload: `0` leaves sleep mode, `1` enters it, any other value is
/// rejected so a corrupt frame cannot toggle the state by accident.
pub fn decode_sleep_command(payload: &[u8]) -> Result<bool, CoreError> {
    if payload.len() != SLEEP_CMD_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    match payload[0] {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(CoreError::OutOfRange),
    }
}

/// BENCH_MOTOR_CMD: an explicit off request or a normalised bench demand.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BenchMotorCommand {
    Off,
    Apply { throttle: f32, steer: f32 },
}

fn bench_axis(bytes: [u8; 2]) -> Result<f32, CoreError> {
    let raw = i16::from_le_bytes(bytes);
    if !(-1000..=1000).contains(&raw) {
        return Err(CoreError::OutOfRange);
    }
    xbot_core::units::setpoint_axis(f32::from(raw) / COMMAND_SCALE)
}

/// BENCH_MOTOR_CMD payload per `docs/protocol.md`. The off request must carry
/// zero axes so a truncation or bit flip cannot look like a valid stop.
pub fn decode_bench_motor_command(payload: &[u8]) -> Result<BenchMotorCommand, CoreError> {
    if payload.len() != BENCH_MOTOR_CMD_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[1..].iter().any(|&byte| byte != 0) && payload[0] == BENCH_MOTOR_OFF {
        return Err(CoreError::OutOfRange);
    }
    match payload[0] {
        BENCH_MOTOR_OFF => Ok(BenchMotorCommand::Off),
        BENCH_MOTOR_APPLY => Ok(BenchMotorCommand::Apply {
            throttle: bench_axis([payload[1], payload[2]])?,
            steer: bench_axis([payload[3], payload[4]])?,
        }),
        _ => Err(CoreError::OutOfRange),
    }
}

/// Six bench-tunable balance gains carried by BENCH_TUNE_CMD.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BenchTuneGains {
    pub tilt_kp: f32,
    pub tilt_ki: f32,
    pub tilt_kd: f32,
    pub speed_kp: f32,
    pub speed_ki: f32,
    pub speed_kd: f32,
}

/// BENCH_TUNE_CMD: clear the override or install a validated six-gain set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BenchTuneCommand {
    Off,
    Apply(BenchTuneGains),
}

fn bench_gain(bytes: [u8; 4]) -> Result<f32, CoreError> {
    let value = checked(f32::from_le_bytes(bytes))?;
    if !(0.0..=1.0).contains(&value) {
        return Err(CoreError::OutOfRange);
    }
    Ok(value)
}

/// BENCH_TUNE_CMD payload per `docs/protocol.md`. The clear request carries
/// zeroes in the gain slots so a corrupt op byte cannot leave stale values.
pub fn decode_bench_tune_command(payload: &[u8]) -> Result<BenchTuneCommand, CoreError> {
    if payload.len() != BENCH_TUNE_CMD_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    match payload[0] {
        BENCH_TUNE_OFF => {
            if payload[1..].iter().any(|&byte| byte != 0) {
                return Err(CoreError::OutOfRange);
            }
            Ok(BenchTuneCommand::Off)
        }
        BENCH_TUNE_APPLY => {
            let mut gains = [0u8; 24];
            gains.copy_from_slice(&payload[1..]);
            let mut chunks = gains.as_chunks::<4>().0.iter();
            let mut next = || -> Result<f32, CoreError> {
                bench_gain(*chunks.next().ok_or(CoreError::InvalidLength)?)
            };
            Ok(BenchTuneCommand::Apply(BenchTuneGains {
                tilt_kp: next()?,
                tilt_ki: next()?,
                tilt_kd: next()?,
                speed_kp: next()?,
                speed_ki: next()?,
                speed_kd: next()?,
            }))
        }
        _ => Err(CoreError::OutOfRange),
    }
}

/// SLEEP payload: bit 0 is the confirmed sleep state; reserved bits must be
/// zero. The host treats an unknown or stale frame as "sleep state unknown".
pub fn encode_sleep_payload(sleeping: bool, output: &mut [u8; SLEEP_PAYLOAD_LEN]) {
    output[0] = if sleeping { SLEEP_STATE_ACTIVE } else { 0 };
}

/// Values encoded into an IMU_CALIBRATION payload. `calibration` is `None`
/// until the IMU task has read `CALIB_STAT`; `profile_saved` means the active
/// ready calibration is backed by the record in Pico flash, and
/// `profile_restored` means that record supplies the accelerometer
/// calibration while live `CALIB_STAT` accelerometer is below 3.
pub struct ImuCalibrationSnapshot {
    pub calibration: Option<Calibration>,
    pub profile_saved: bool,
    pub profile_restored: bool,
    pub age_ms: Option<u32>,
}

/// IMU_CALIBRATION payload per `docs/protocol.md`: flags, the BNO055
/// `CALIB_STAT` layout and the age of the latest calibration read.
pub fn encode_imu_calibration_payload(
    snapshot: &ImuCalibrationSnapshot,
    output: &mut [u8; IMU_CALIBRATION_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    output.fill(0);
    output[2..4].copy_from_slice(&u16::MAX.to_le_bytes());
    let Some(calibration) = snapshot.calibration else {
        if snapshot.profile_saved || snapshot.profile_restored || snapshot.age_ms.is_some() {
            return Err(CoreError::OutOfRange);
        }
        return Ok(());
    };
    if calibration.sys > 3 || calibration.gyro > 3 || calibration.accel > 3 || calibration.mag > 3 {
        return Err(CoreError::OutOfRange);
    }
    if snapshot.profile_restored && (!snapshot.profile_saved || calibration.accel == 3) {
        return Err(CoreError::OutOfRange);
    }
    let ready = calibration
        .is_ready_with_restored_profile(OperationMode::ImuPlus, snapshot.profile_restored);
    if snapshot.profile_saved && !ready {
        return Err(CoreError::OutOfRange);
    }
    let age = snapshot.age_ms.ok_or(CoreError::OutOfRange)?;
    output[0] = IMU_CALIBRATION_PRESENT
        | if snapshot.profile_saved {
            IMU_CALIBRATION_PROFILE_SAVED
        } else {
            0
        }
        | if snapshot.profile_restored {
            IMU_CALIBRATION_PROFILE_RESTORED
        } else {
            0
        };
    output[1] = (calibration.sys << 6)
        | (calibration.gyro << 4)
        | (calibration.accel << 2)
        | calibration.mag;
    let age = age_u16(age).min(u16::MAX - 1);
    output[2..4].copy_from_slice(&age.to_le_bytes());
    Ok(())
}

fn to_centidegrees(value: f32) -> Result<i16, CoreError> {
    let scaled = checked(value)? * 100.0;
    if scaled > f32::from(i16::MAX) || scaled < f32::from(i16::MIN) {
        return Err(CoreError::OutOfRange);
    }
    Ok(scaled as i16)
}

/// Values encoded into a TELEMETRY payload.
pub struct TelemetrySnapshot {
    pub state: u8,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub battery_centi_v: i16,
    pub faults: u32,
    pub authority: u8,
    pub rejection: u8,
}

/// TELEMETRY payload per `docs/protocol.md`. All inputs come from the latest
/// validated samples; no value is invented here.
pub fn encode_telemetry_payload(
    snapshot: &TelemetrySnapshot,
    output: &mut [u8; TELEMETRY_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    output[0] = snapshot.state;
    output[1..3].copy_from_slice(&to_centidegrees(snapshot.pitch_deg)?.to_le_bytes());
    output[3..5].copy_from_slice(&to_centidegrees(snapshot.roll_deg)?.to_le_bytes());
    output[5..7].copy_from_slice(&snapshot.speed_r_rpm.to_le_bytes());
    output[7..9].copy_from_slice(&snapshot.speed_l_rpm.to_le_bytes());
    output[9..11].copy_from_slice(&snapshot.battery_centi_v.to_le_bytes());
    output[11..15].copy_from_slice(&snapshot.faults.to_le_bytes());
    output[15] = snapshot.authority;
    output[16] = snapshot.rejection;
    Ok(())
}

/// Values encoded into a DETAIL payload. Every field is optional upstream: a
/// missing sensor is reported as age `u16::MAX` and zeroed raw values, so the
/// host can distinguish "no sample" from a real zero.
pub struct DetailSnapshot {
    pub heading_deg: f32,
    pub gyro_x_mrad_s: f32,
    pub gyro_y_mrad_s: f32,
    pub gyro_z_mrad_s: f32,
    pub imu_temp_centi_c: f32,
    pub imu_age_ms: u32,
    pub mainboard_age_ms: u32,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r_centi_a: i16,
    pub current_l_centi_a: i16,
    pub board_temp_deci_c: i16,
    pub status_code: u8,
    pub charging: u8,
    /// `FaultCode::index` of the most recent fault, or `DETAIL_NO_FAULT`.
    pub last_fault: u8,
    /// Cumulative counters for the faults that only bump a counter instead of
    /// entering the fault log. Without them the host sees the total climb but
    /// cannot tell which guard is firing.
    pub imu_timeout: u32,
    pub mainboard_link_lost: u32,
    pub crc_failure: u32,
    pub radio_failsafe: u32,
}

/// Values encoded into a HOME payload. `trim_deg` is the trim currently in use
/// (compiled or captured in RAM); `None` means arming still refuses because no
/// equilibrium has ever been recorded.
pub struct HomeSnapshot {
    pub trim_deg: Option<f32>,
    pub phase: HomePhase,
    pub reject: HomeReject,
    pub progress: u8,
    pub mode: HomeMode,
}

/// HOME payload per `docs/protocol.md`: capture status and the live trim.
pub fn encode_home_payload(
    snapshot: &HomeSnapshot,
    output: &mut [u8; HOME_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    if snapshot.progress > 100 {
        return Err(CoreError::OutOfRange);
    }
    let (flags, trim) = match snapshot.trim_deg {
        Some(trim) => (HOME_TRIM_PRESENT, to_centidegrees(trim)?),
        None => (0, 0),
    };
    output[0] = flags;
    output[1] = snapshot.phase.code();
    output[2] = snapshot.reject.code();
    output[3] = snapshot.progress;
    output[4] = snapshot.mode.code();
    output[5..7].copy_from_slice(&trim.to_le_bytes());
    Ok(())
}

/// Values encoded into a HOME_BASE payload: the compiled `robot.toml` trim that
/// a restore returns to. `None` means the compiled configuration has no trim.
pub struct HomeBaseSnapshot {
    pub baseline_trim_deg: Option<f32>,
}

/// HOME_BASE payload per `docs/protocol.md`: presence flag and the baseline trim.
pub fn encode_home_base_payload(
    snapshot: &HomeBaseSnapshot,
    output: &mut [u8; HOME_BASE_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    let (flags, trim) = match snapshot.baseline_trim_deg {
        Some(trim) => (HOME_BASE_TRIM_PRESENT, to_centidegrees(trim)?),
        None => (0, 0),
    };
    output[0] = flags;
    output[1..3].copy_from_slice(&trim.to_le_bytes());
    Ok(())
}

/// Values encoded into a RADIO payload. `present` is false before the receiver
/// has emitted its first link statistics frame; the remaining fields are then
/// zero and must not be shown as a live link.
pub struct RadioSnapshot {
    pub present: bool,
    pub rssi_dbm: i16,
    pub lq: u8,
    pub snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub tx_power: u8,
    pub age_ms: u32,
}

/// RADIO payload per `docs/protocol.md`.
pub fn encode_radio_payload(
    snapshot: &RadioSnapshot,
    output: &mut [u8; RADIO_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    if snapshot.present {
        if !(0..=100).contains(&snapshot.lq) || snapshot.active_antenna > 1 {
            return Err(CoreError::OutOfRange);
        }
        output[0..2].copy_from_slice(&snapshot.rssi_dbm.to_le_bytes());
        output[2] = snapshot.lq;
        output[3] = snapshot.snr_db as u8;
        output[4] = snapshot.active_antenna;
        output[5] = snapshot.rf_mode;
        output[6] = snapshot.tx_power;
        // Age shares its `u16` field with the "no sample" sentinel, so a very
        // old sample caps one millisecond below it instead of claiming absence.
        let age = age_u16(snapshot.age_ms).min(u16::MAX - 1);
        output[7..9].copy_from_slice(&age.to_le_bytes());
        output[9] = RADIO_LINK_PRESENT;
    } else {
        output.fill(0);
        output[7..9].copy_from_slice(&u16::MAX.to_le_bytes());
        output[9] = 0;
    }
    Ok(())
}

/// Values encoded into a RADIO_CHANNELS payload. The compiled map is sent even
/// before the first RC frame, so the settings page can show what `robot.toml`
/// currently asks the decoder to read. `channels` is zero until `present`.
/// `last_rx_age_ms` and the error totals describe the UART itself, so a silent
/// or mis-bauded receiver is distinguishable from an idle one.
pub struct RadioChannelsSnapshot {
    pub present: bool,
    pub arm_high: bool,
    /// Throttle stick inside the neutral window: the arm interlock half.
    pub throttle_neutral: bool,
    /// Steering stick centred: the other half of the arm interlock.
    pub steer_centered: bool,
    pub age_ms: u32,
    pub steer: f32,
    pub throttle: f32,
    pub steer_channel: u8,
    pub throttle_channel: u8,
    pub arm_channel: u8,
    pub center: u16,
    pub half_span: u16,
    pub arm_threshold: u16,
    pub channels: [u16; CRSF_CHANNEL_COUNT],
    pub last_rx_age_ms: Option<u32>,
    pub crc_errors: u16,
    pub uart_errors: u8,
}

/// RADIO_CHANNELS payload per `docs/protocol.md`.
pub fn encode_radio_channels_payload(
    snapshot: &RadioChannelsSnapshot,
    output: &mut [u8; RADIO_CHANNELS_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    let limit = CRSF_CHANNEL_COUNT as u8;
    let indices = [
        snapshot.steer_channel,
        snapshot.throttle_channel,
        snapshot.arm_channel,
    ];
    if indices.iter().any(|&index| index >= limit)
        || snapshot.steer_channel == snapshot.throttle_channel
        || snapshot.steer_channel == snapshot.arm_channel
        || snapshot.throttle_channel == snapshot.arm_channel
        || snapshot.half_span == 0
        || snapshot.center >= snapshot.arm_threshold
    {
        return Err(CoreError::InvalidConfiguration);
    }

    output.fill(0);
    let mut flags = if snapshot.present {
        RADIO_CHANNELS_PRESENT
    } else {
        0
    };
    if snapshot.present && snapshot.arm_high {
        flags |= RADIO_CHANNELS_ARM_HIGH;
    }
    if snapshot.present && snapshot.throttle_neutral {
        flags |= RADIO_CHANNELS_THROTTLE_NEUTRAL;
    }
    if snapshot.present && snapshot.steer_centered {
        flags |= RADIO_CHANNELS_STEER_CENTERED;
    }
    output[0] = flags;
    if snapshot.present {
        if !(-1.0..=1.0).contains(&snapshot.steer) || !(-1.0..=1.0).contains(&snapshot.throttle) {
            return Err(CoreError::OutOfRange);
        }
        // Age shares its `u16` field with the "no sample" sentinel, so a very
        // old sample caps one millisecond below it instead of claiming absence.
        let age = age_u16(snapshot.age_ms).min(u16::MAX - 1);
        output[1..3].copy_from_slice(&age.to_le_bytes());
        output[3..5].copy_from_slice(&scaled_i16(snapshot.steer, COMMAND_SCALE)?.to_le_bytes());
        output[5..7].copy_from_slice(&scaled_i16(snapshot.throttle, COMMAND_SCALE)?.to_le_bytes());
    } else {
        output[1..3].copy_from_slice(&u16::MAX.to_le_bytes());
    }
    output[7] = snapshot.steer_channel;
    output[8] = snapshot.throttle_channel;
    output[9] = snapshot.arm_channel;
    output[10..12].copy_from_slice(&snapshot.center.to_le_bytes());
    output[12..14].copy_from_slice(&snapshot.half_span.to_le_bytes());
    output[14..16].copy_from_slice(&snapshot.arm_threshold.to_le_bytes());
    // Without a sample the raw block stays zero: the map above is still
    // authoritative, but a zero channel must not read as a stick at the bottom.
    if snapshot.present {
        for (index, channel) in snapshot.channels.iter().enumerate() {
            let base = 16 + index * 2;
            output[base..base + 2].copy_from_slice(&channel.to_le_bytes());
        }
    }
    // Diagnostics say whether the receiver UART is alive even when no frame
    // decodes, which is the only way to tell silence from a mis-bauded link.
    let last_rx = snapshot
        .last_rx_age_ms
        .map_or(u16::MAX, |age| age_u16(age).min(u16::MAX - 1));
    output[48..50].copy_from_slice(&last_rx.to_le_bytes());
    output[50..52].copy_from_slice(&snapshot.crc_errors.to_le_bytes());
    output[52] = snapshot.uart_errors;
    Ok(())
}

/// Values encoded into a TOF_GRID payload. `present` means a fresh snapshot
/// exists; `blocked` is the gate decision that was actually applied to the
/// setpoint.
#[derive(Clone, Copy)]
pub struct TofSnapshot {
    pub present: bool,
    pub fresh: bool,
    pub blocked: bool,
    pub age_ms: Option<u32>,
    /// Closest valid masked zone the gate used; `None` means nothing in range.
    pub distance_mm: Option<u16>,
    pub zones: [Zone; ZONES_8X8],
}

/// Encodes one chunk of an 8×8 TOF snapshot per `docs/protocol.md`. The
/// 64 zones are split into five chunks of 15 zones (the last chunk carries
/// four); each chunk repeats the snapshot header so a lost chunk is visible
/// in the frame id and chunk index rather than silently corrupting the grid.
pub fn encode_tof_grid_payload(
    snapshot: &TofSnapshot,
    frame_id: u8,
    chunk_index: u8,
    output: &mut [u8; TOF_GRID_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    if usize::from(chunk_index) >= usize::from(TOF_GRID_CHUNKS) {
        return Err(CoreError::OutOfRange);
    }
    output.fill(0);
    output[5] = frame_id;
    output[6] = chunk_index;
    output[7] = TOF_GRID_CHUNKS;
    if !snapshot.present {
        output[1..3].copy_from_slice(&u16::MAX.to_le_bytes());
        output[3..5].copy_from_slice(&u16::MAX.to_le_bytes());
        return Ok(());
    }
    let Some(age_ms) = snapshot.age_ms else {
        return Err(CoreError::OutOfRange);
    };
    output[0] = TOF_PRESENT
        | if snapshot.fresh { TOF_FRESH } else { 0 }
        | if snapshot.blocked { TOF_BLOCKED } else { 0 };
    output[1..3].copy_from_slice(&snapshot.distance_mm.unwrap_or(u16::MAX).to_le_bytes());
    output[3..5].copy_from_slice(&age_u16(age_ms).to_le_bytes());
    let start = usize::from(chunk_index) * TOF_GRID_ZONES_PER_CHUNK;
    for slot in 0..TOF_GRID_ZONES_PER_CHUNK {
        let index = start + slot;
        if index >= ZONES_8X8 {
            break;
        }
        let zone = &snapshot.zones[index];
        if zone.distance_mm > MAX_RANGE_MM {
            return Err(CoreError::OutOfRange);
        }
        let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
        output[offset..offset + 2].copy_from_slice(&zone.distance_mm.to_le_bytes());
        output[offset + 2] = zone.status;
    }
    Ok(())
}

fn scaled_i16(value: f32, scale: f32) -> Result<i16, CoreError> {
    let scaled = checked(value)? * scale;
    if scaled > f32::from(i16::MAX) || scaled < f32::from(i16::MIN) {
        return Err(CoreError::OutOfRange);
    }
    Ok(scaled as i16)
}

fn heading_centideg(value: f32) -> Result<u16, CoreError> {
    let scaled = checked(value)? * 100.0;
    if scaled > i32::MAX as f32 || scaled < i32::MIN as f32 {
        return Err(CoreError::OutOfRange);
    }
    // Integer `rem_euclid` keeps this in `core`: the firmware target does not
    // link libm, so `f32::rem_euclid`/`round` are unavailable.
    Ok((scaled as i32).rem_euclid(36_000) as u16)
}

fn age_u16(age_ms: u32) -> u16 {
    u16::try_from(age_ms).unwrap_or(u16::MAX)
}

/// DETAIL payload per `docs/protocol.md`: heading, gyro, sensor ages and the
/// raw mainboard feedback that TELEMETRY has no room for.
pub fn encode_detail_payload(
    snapshot: &DetailSnapshot,
    output: &mut [u8; DETAIL_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    output[0..2].copy_from_slice(&heading_centideg(snapshot.heading_deg)?.to_le_bytes());
    output[2..4].copy_from_slice(&scaled_i16(snapshot.gyro_x_mrad_s, 1.0)?.to_le_bytes());
    output[4..6].copy_from_slice(&scaled_i16(snapshot.gyro_y_mrad_s, 1.0)?.to_le_bytes());
    output[6..8].copy_from_slice(&scaled_i16(snapshot.gyro_z_mrad_s, 1.0)?.to_le_bytes());
    output[8..10].copy_from_slice(&scaled_i16(snapshot.imu_temp_centi_c, 1.0)?.to_le_bytes());
    output[10..12].copy_from_slice(&age_u16(snapshot.imu_age_ms).to_le_bytes());
    output[12..14].copy_from_slice(&age_u16(snapshot.mainboard_age_ms).to_le_bytes());
    output[14..18].copy_from_slice(&snapshot.pos_r.to_le_bytes());
    output[18..22].copy_from_slice(&snapshot.pos_l.to_le_bytes());
    output[22..24].copy_from_slice(&snapshot.current_r_centi_a.to_le_bytes());
    output[24..26].copy_from_slice(&snapshot.current_l_centi_a.to_le_bytes());
    output[26..28].copy_from_slice(&snapshot.board_temp_deci_c.to_le_bytes());
    output[28] = snapshot.status_code;
    output[29] = snapshot.charging;
    output[30] = snapshot.last_fault;
    output[31..35].copy_from_slice(&snapshot.imu_timeout.to_le_bytes());
    output[35..39].copy_from_slice(&snapshot.mainboard_link_lost.to_le_bytes());
    output[39..43].copy_from_slice(&snapshot.crc_failure.to_le_bytes());
    output[43..47].copy_from_slice(&snapshot.radio_failsafe.to_le_bytes());
    Ok(())
}

/// Values encoded into a MOTION payload. Absent IMU or feedback samples force
/// their fields and flags to zero/clear; `tof_distance_mm = None` is the
/// `0xFFFF` "no masked zone" sentinel.
#[derive(Clone, Copy, Debug)]
pub struct MotionSnapshot {
    pub state: u8,
    pub authority: u8,
    pub profile: u8,
    pub imu_present: bool,
    pub imu_fresh: bool,
    pub feedback_present: bool,
    pub feedback_fresh: bool,
    pub tof_fresh: bool,
    pub tof_blocked: bool,
    pub hold_active: bool,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub pitch_rate_mrad_s: f32,
    pub roll_rate_mrad_s: f32,
    pub yaw_rate_mrad_s: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub current_r_centi_a: i16,
    pub current_l_centi_a: i16,
    pub battery_centi_v: i16,
    pub tof_distance_mm: Option<u16>,
    pub throttle: f32,
    pub steer: f32,
    pub reference_tilt_deg: f32,
    pub angle_integral: f32,
    pub common: f32,
    pub differential: f32,
    pub wheel_left: i16,
    pub wheel_right: i16,
    pub hold_offset_deg: f32,
    pub pos_r: i32,
    pub pos_l: i32,
    pub status_code: u8,
}

/// MOTION payload per `docs/protocol.md`. Contradictory flags, unknown state,
/// authority or profile identifiers and out-of-range commands are rejected so
/// a malformed snapshot never reaches the host as plausible motion data.
pub fn encode_motion_payload(
    snapshot: &MotionSnapshot,
    output: &mut [u8; MOTION_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    if State::from_tag(snapshot.state).is_none()
        || snapshot.authority & !(0x01 | 0x02 | 0x04) != 0
        || snapshot.profile > PROFILE_MAX
        || (snapshot.imu_fresh && !snapshot.imu_present)
        || (snapshot.feedback_fresh && !snapshot.feedback_present)
        || (snapshot.tof_blocked && !snapshot.tof_fresh)
        || (snapshot.hold_active && snapshot.state != State::Balance.tag())
        || !(-1000..=1000).contains(&snapshot.wheel_left)
        || !(-1000..=1000).contains(&snapshot.wheel_right)
    {
        return Err(CoreError::OutOfRange);
    }

    output.fill(0);
    let mut flags = 0u8;
    if snapshot.imu_present {
        flags |= MOTION_IMU_PRESENT;
    }
    if snapshot.feedback_present {
        flags |= MOTION_FEEDBACK_PRESENT;
    }
    if snapshot.imu_fresh {
        flags |= MOTION_IMU_FRESH;
    }
    if snapshot.feedback_fresh {
        flags |= MOTION_FEEDBACK_FRESH;
    }
    if snapshot.tof_fresh {
        flags |= MOTION_TOF_FRESH;
    }
    if snapshot.tof_blocked {
        flags |= MOTION_TOF_BLOCKED;
    }
    if snapshot.hold_active {
        flags |= MOTION_HOLD_ACTIVE;
    }
    output[0] = flags;
    output[1] = snapshot.state;
    output[2] = snapshot.authority;
    output[3] = snapshot.profile;

    if snapshot.imu_present {
        output[4..6].copy_from_slice(&to_centidegrees(snapshot.pitch_deg)?.to_le_bytes());
        output[6..8].copy_from_slice(&to_centidegrees(snapshot.roll_deg)?.to_le_bytes());
        output[8..10].copy_from_slice(&scaled_i16(snapshot.pitch_rate_mrad_s, 1.0)?.to_le_bytes());
        output[10..12].copy_from_slice(&scaled_i16(snapshot.roll_rate_mrad_s, 1.0)?.to_le_bytes());
        output[12..14].copy_from_slice(&scaled_i16(snapshot.yaw_rate_mrad_s, 1.0)?.to_le_bytes());
    }
    if snapshot.feedback_present {
        output[14..16].copy_from_slice(&snapshot.speed_r_rpm.to_le_bytes());
        output[16..18].copy_from_slice(&snapshot.speed_l_rpm.to_le_bytes());
        output[18..20].copy_from_slice(&snapshot.current_r_centi_a.to_le_bytes());
        output[20..22].copy_from_slice(&snapshot.current_l_centi_a.to_le_bytes());
        output[22..24].copy_from_slice(&snapshot.battery_centi_v.to_le_bytes());
    }
    output[24..26].copy_from_slice(&snapshot.tof_distance_mm.unwrap_or(u16::MAX).to_le_bytes());
    output[26..28].copy_from_slice(&command_axis(snapshot.throttle)?.to_le_bytes());
    output[28..30].copy_from_slice(&command_axis(snapshot.steer)?.to_le_bytes());
    output[30..32].copy_from_slice(&to_centidegrees(snapshot.reference_tilt_deg)?.to_le_bytes());
    output[32..34].copy_from_slice(&milli_command(snapshot.angle_integral)?.to_le_bytes());
    output[34..36].copy_from_slice(&milli_command(snapshot.common)?.to_le_bytes());
    output[36..38].copy_from_slice(&milli_command(snapshot.differential)?.to_le_bytes());
    output[38..40].copy_from_slice(&snapshot.wheel_left.to_le_bytes());
    output[40..42].copy_from_slice(&snapshot.wheel_right.to_le_bytes());
    output[42..44].copy_from_slice(&to_centidegrees(snapshot.hold_offset_deg)?.to_le_bytes());
    if snapshot.feedback_present {
        output[44..48].copy_from_slice(&snapshot.pos_r.to_le_bytes());
        output[48..52].copy_from_slice(&snapshot.pos_l.to_le_bytes());
        output[52] = snapshot.status_code;
    }
    Ok(())
}

/// Values encoded into a HOLD_STATUS payload.
#[derive(Clone, Copy, Debug)]
pub struct HoldStatusSnapshot {
    pub state: u8,
    pub active: bool,
    pub frozen: bool,
    pub at_bound: bool,
    pub offset_deg: f32,
    pub limit_deg: f32,
    pub rollback_count: u32,
}

/// HOLD_STATUS payload per `docs/protocol.md`. Contradictory flags, an
/// out-of-range offset/limit and active flags outside `BALANCE` are rejected.
pub fn encode_hold_status_payload(
    snapshot: &HoldStatusSnapshot,
    output: &mut [u8; HOLD_STATUS_PAYLOAD_LEN],
) -> Result<(), CoreError> {
    if State::from_tag(snapshot.state).is_none()
        || snapshot.at_bound && !snapshot.frozen
        || snapshot.active && snapshot.frozen && !snapshot.at_bound
    {
        return Err(CoreError::OutOfRange);
    }
    let any_hold = snapshot.active || snapshot.frozen || snapshot.at_bound;
    if snapshot.state != State::Balance.tag() && (any_hold || snapshot.offset_deg != 0.0) {
        return Err(CoreError::OutOfRange);
    }
    let offset = checked(snapshot.offset_deg)?;
    let limit = checked(snapshot.limit_deg)?;
    if limit <= 0.0 {
        return Err(CoreError::OutOfRange);
    }
    if offset.abs() > limit + 1e-4 {
        return Err(CoreError::OutOfRange);
    }
    let limit_scaled = limit * 100.0;
    if limit_scaled > f32::from(u16::MAX) {
        return Err(CoreError::OutOfRange);
    }
    let offset_centi = to_centidegrees(offset)?;
    output.fill(0);
    output[0] = (if snapshot.active {
        HOLD_STATUS_ACTIVE
    } else {
        0
    }) | (if snapshot.frozen {
        HOLD_STATUS_FROZEN
    } else {
        0
    }) | (if snapshot.at_bound {
        HOLD_STATUS_AT_BOUND
    } else {
        0
    });
    output[1] = snapshot.state;
    output[2..4].copy_from_slice(&offset_centi.to_le_bytes());
    output[4..6].copy_from_slice(&(limit_scaled as u16).to_le_bytes());
    output[6..10].copy_from_slice(&snapshot.rollback_count.to_le_bytes());
    Ok(())
}

/// Wire command axis: finite, inside `-1..=1`, encoded in milli-command.
fn command_axis(value: f32) -> Result<i16, CoreError> {
    let value = setpoint_axis(value)?;
    scaled_i16(value, COMMAND_SCALE)
}

/// Controller milli-command field: finite and inside `i16` range.
fn milli_command(value: f32) -> Result<i16, CoreError> {
    scaled_i16(value, COMMAND_SCALE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setpoint_payload_decodes_both_axes() {
        let payload = [0xE8, 0x03, 0x06, 0xFF];
        assert_eq!(decode_setpoint_payload(&payload).unwrap(), (1.0, -0.25));
    }

    #[test]
    fn bad_setpoint_length_is_rejected() {
        assert_eq!(
            decode_setpoint_payload(&[0u8; 3]),
            Err(CoreError::InvalidLength)
        );
    }

    #[test]
    fn sleep_command_accepts_only_the_two_defined_modes() {
        assert_eq!(decode_sleep_command(&[0]), Ok(false));
        assert_eq!(decode_sleep_command(&[1]), Ok(true));
        assert_eq!(decode_sleep_command(&[2]), Err(CoreError::OutOfRange));
        assert_eq!(decode_sleep_command(&[]), Err(CoreError::InvalidLength));
    }

    #[test]
    fn sleep_status_uses_bit_zero() {
        let mut output = [0xFFu8; SLEEP_PAYLOAD_LEN];
        encode_sleep_payload(true, &mut output);
        assert_eq!(output, [SLEEP_STATE_ACTIVE]);
        encode_sleep_payload(false, &mut output);
        assert_eq!(output, [0]);
    }

    #[test]
    fn telemetry_payload_matches_the_documented_layout() {
        let mut output = [0u8; TELEMETRY_PAYLOAD_LEN];
        let snapshot = TelemetrySnapshot {
            state: 3,
            pitch_deg: 1.25,
            roll_deg: -0.5,
            speed_r_rpm: 12,
            speed_l_rpm: -7,
            battery_centi_v: 4200,
            faults: 9,
            authority: AUTHORITY_MISSION,
            rejection: 0,
        };
        encode_telemetry_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[0], 3);
        assert_eq!(i16::from_le_bytes([output[1], output[2]]), 125);
        assert_eq!(i16::from_le_bytes([output[3], output[4]]), -50);
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), 12);
        assert_eq!(i16::from_le_bytes([output[7], output[8]]), -7);
        assert_eq!(i16::from_le_bytes([output[9], output[10]]), 4200);
        assert_eq!(
            u32::from_le_bytes([output[11], output[12], output[13], output[14]]),
            9
        );
        assert_eq!(output[15], AUTHORITY_MISSION);
        assert_eq!(output[16], 0);
    }

    #[test]
    fn non_finite_telemetry_is_rejected() {
        let mut output = [0u8; TELEMETRY_PAYLOAD_LEN];
        let snapshot = TelemetrySnapshot {
            state: 3,
            pitch_deg: f32::NAN,
            roll_deg: 0.0,
            speed_r_rpm: 0,
            speed_l_rpm: 0,
            battery_centi_v: 0,
            faults: 0,
            authority: 0,
            rejection: 0,
        };
        assert!(encode_telemetry_payload(&snapshot, &mut output).is_err());
    }

    fn detail() -> DetailSnapshot {
        DetailSnapshot {
            heading_deg: 359.5,
            gyro_x_mrad_s: 1200.0,
            gyro_y_mrad_s: -340.0,
            gyro_z_mrad_s: 0.0,
            imu_temp_centi_c: 2450.0,
            imu_age_ms: 18,
            mainboard_age_ms: 700,
            pos_r: -123_456,
            pos_l: 654_321,
            current_r_centi_a: -120,
            current_l_centi_a: 340,
            board_temp_deci_c: 412,
            status_code: 3,
            charging: 1,
            last_fault: 2,
            imu_timeout: 17,
            mainboard_link_lost: 2,
            crc_failure: 340,
            radio_failsafe: 0,
        }
    }

    #[test]
    fn detail_payload_matches_the_documented_layout() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        encode_detail_payload(&detail(), &mut output).unwrap();
        assert_eq!(u16::from_le_bytes([output[0], output[1]]), 35_950);
        assert_eq!(i16::from_le_bytes([output[2], output[3]]), 1200);
        assert_eq!(i16::from_le_bytes([output[4], output[5]]), -340);
        assert_eq!(i16::from_le_bytes([output[6], output[7]]), 0);
        assert_eq!(i16::from_le_bytes([output[8], output[9]]), 2450);
        assert_eq!(u16::from_le_bytes([output[10], output[11]]), 18);
        assert_eq!(u16::from_le_bytes([output[12], output[13]]), 700);
        assert_eq!(
            i32::from_le_bytes([output[14], output[15], output[16], output[17]]),
            -123_456
        );
        assert_eq!(
            i32::from_le_bytes([output[18], output[19], output[20], output[21]]),
            654_321
        );
        assert_eq!(i16::from_le_bytes([output[22], output[23]]), -120);
        assert_eq!(i16::from_le_bytes([output[24], output[25]]), 340);
        assert_eq!(i16::from_le_bytes([output[26], output[27]]), 412);
        assert_eq!(output[28], 3);
        assert_eq!(output[29], 1);
        assert_eq!(output[30], 2);
        assert_eq!(
            u32::from_le_bytes([output[31], output[32], output[33], output[34]]),
            17
        );
        assert_eq!(
            u32::from_le_bytes([output[35], output[36], output[37], output[38]]),
            2
        );
        assert_eq!(
            u32::from_le_bytes([output[39], output[40], output[41], output[42]]),
            340
        );
        assert_eq!(
            u32::from_le_bytes([output[43], output[44], output[45], output[46]]),
            0
        );
    }

    #[test]
    fn heading_is_normalised_into_one_turn() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        for (heading, expected) in [(-90.0, 27_000), (360.0, 0), (0.0, 0), (45.25, 4_525)] {
            let mut snapshot = detail();
            snapshot.heading_deg = heading;
            encode_detail_payload(&snapshot, &mut output).unwrap();
            assert_eq!(u16::from_le_bytes([output[0], output[1]]), expected);
        }
    }

    #[test]
    fn non_finite_detail_is_rejected() {
        let mut output = [0u8; DETAIL_PAYLOAD_LEN];
        let mut snapshot = detail();
        snapshot.heading_deg = f32::NAN;
        assert!(encode_detail_payload(&snapshot, &mut output).is_err());
        snapshot = detail();
        snapshot.gyro_x_mrad_s = f32::INFINITY;
        assert!(encode_detail_payload(&snapshot, &mut output).is_err());
    }

    fn radio() -> RadioSnapshot {
        RadioSnapshot {
            present: true,
            rssi_dbm: -72,
            lq: 88,
            snr_db: -6,
            active_antenna: 1,
            rf_mode: 2,
            tx_power: 3,
            age_ms: 250,
        }
    }

    #[test]
    fn radio_payload_matches_the_documented_layout() {
        let mut output = [0u8; RADIO_PAYLOAD_LEN];
        encode_radio_payload(&radio(), &mut output).unwrap();
        assert_eq!(i16::from_le_bytes([output[0], output[1]]), -72);
        assert_eq!(output[2], 88);
        assert_eq!(output[3] as i8, -6);
        assert_eq!(output[4], 1);
        assert_eq!(output[5], 2);
        assert_eq!(output[6], 3);
        assert_eq!(u16::from_le_bytes([output[7], output[8]]), 250);
        assert_eq!(output[9], RADIO_LINK_PRESENT);
    }

    #[test]
    fn absent_radio_is_marked_instead_of_reported_as_zero_signal() {
        let mut output = [0u8; RADIO_PAYLOAD_LEN];
        let snapshot = RadioSnapshot {
            present: false,
            ..radio()
        };
        encode_radio_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[9], 0);
        assert_eq!(u16::from_le_bytes([output[7], output[8]]), u16::MAX);
    }

    #[test]
    fn a_very_old_radio_sample_never_claims_absence() {
        let mut output = [0u8; RADIO_PAYLOAD_LEN];
        let snapshot = RadioSnapshot {
            age_ms: u32::MAX,
            ..radio()
        };
        encode_radio_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[9], RADIO_LINK_PRESENT);
        assert_eq!(u16::from_le_bytes([output[7], output[8]]), u16::MAX - 1);
    }

    #[test]
    fn out_of_range_radio_quality_is_rejected() {
        let mut output = [0u8; RADIO_PAYLOAD_LEN];
        let mut snapshot = radio();
        snapshot.lq = 101;
        assert_eq!(
            encode_radio_payload(&snapshot, &mut output),
            Err(CoreError::OutOfRange)
        );
        snapshot = radio();
        snapshot.active_antenna = 2;
        assert_eq!(
            encode_radio_payload(&snapshot, &mut output),
            Err(CoreError::OutOfRange)
        );
    }

    fn radio_channels() -> RadioChannelsSnapshot {
        let mut channels = [992u16; CRSF_CHANNEL_COUNT];
        channels[0] = 1200;
        channels[1] = 1760;
        channels[2] = 1811;
        RadioChannelsSnapshot {
            present: true,
            arm_high: true,
            throttle_neutral: true,
            steer_centered: false,
            age_ms: 42,
            steer: 0.25,
            throttle: 0.76,
            steer_channel: 0,
            throttle_channel: 1,
            arm_channel: 2,
            center: 992,
            half_span: 819,
            arm_threshold: 1500,
            channels,
            last_rx_age_ms: Some(1234),
            crc_errors: 7,
            uart_errors: 2,
        }
    }

    #[test]
    fn radio_channels_payload_matches_the_documented_layout() {
        let mut output = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
        encode_radio_channels_payload(&radio_channels(), &mut output).unwrap();
        assert_eq!(
            output[0],
            RADIO_CHANNELS_PRESENT | RADIO_CHANNELS_ARM_HIGH | RADIO_CHANNELS_THROTTLE_NEUTRAL
        );
        assert_eq!(u16::from_le_bytes([output[1], output[2]]), 42);
        assert_eq!(i16::from_le_bytes([output[3], output[4]]), 250);
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), 760);
        assert_eq!(&output[7..10], &[0, 1, 2]);
        assert_eq!(u16::from_le_bytes([output[10], output[11]]), 992);
        assert_eq!(u16::from_le_bytes([output[12], output[13]]), 819);
        assert_eq!(u16::from_le_bytes([output[14], output[15]]), 1500);
        assert_eq!(
            u16::from_le_bytes([output[16], output[17]]),
            1200,
            "CH1 starts at offset 16"
        );
        assert_eq!(
            u16::from_le_bytes([output[18], output[19]]),
            1760,
            "CH2 follows little-endian"
        );
        assert_eq!(u16::from_le_bytes([output[48], output[49]]), 1234);
        assert_eq!(u16::from_le_bytes([output[50], output[51]]), 7);
        assert_eq!(output[52], 2, "UART error total");
        assert_eq!(output.len(), 53, "the frozen payload ceiling");

        let ready = RadioChannelsSnapshot {
            steer_centered: true,
            ..radio_channels()
        };
        encode_radio_channels_payload(&ready, &mut output).unwrap();
        assert_eq!(
            output[0],
            RADIO_CHANNELS_PRESENT
                | RADIO_CHANNELS_ARM_HIGH
                | RADIO_CHANNELS_THROTTLE_NEUTRAL
                | RADIO_CHANNELS_STEER_CENTERED
        );
    }

    #[test]
    fn absent_radio_channels_still_carry_the_compiled_map() {
        let mut output = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
        let snapshot = RadioChannelsSnapshot {
            present: false,
            ..radio_channels()
        };
        encode_radio_channels_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[0], 0, "no sample and no gate bits");
        assert_eq!(u16::from_le_bytes([output[1], output[2]]), u16::MAX);
        assert_eq!(&output[7..10], &[0, 1, 2]);
        assert_eq!(u16::from_le_bytes([output[10], output[11]]), 992);
        assert_eq!(&output[16..48], &[0u8; 32]);
        // Diagnostics survive the absent sample: they describe the UART, not
        // the RC frame.
        assert_eq!(u16::from_le_bytes([output[48], output[49]]), 1234);
        assert_eq!(u16::from_le_bytes([output[50], output[51]]), 7);
        assert_eq!(output[52], 2);
    }

    #[test]
    fn invalid_radio_channels_are_rejected() {
        let mut output = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
        let duplicate = RadioChannelsSnapshot {
            throttle_channel: 0,
            ..radio_channels()
        };
        assert_eq!(
            encode_radio_channels_payload(&duplicate, &mut output),
            Err(CoreError::InvalidConfiguration)
        );
        let unreachable = RadioChannelsSnapshot {
            center: 1600,
            ..radio_channels()
        };
        assert_eq!(
            encode_radio_channels_payload(&unreachable, &mut output),
            Err(CoreError::InvalidConfiguration)
        );
        let axis = RadioChannelsSnapshot {
            steer: 1.5,
            ..radio_channels()
        };
        assert_eq!(
            encode_radio_channels_payload(&axis, &mut output),
            Err(CoreError::OutOfRange)
        );
        let reverse = RadioChannelsSnapshot {
            throttle: -0.1,
            ..radio_channels()
        };
        encode_radio_channels_payload(&reverse, &mut output).unwrap();
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), -100);
    }

    #[test]
    fn home_command_decodes_captures_and_the_restore() {
        assert_eq!(
            decode_home_command(&[0]),
            Ok(HomeCommand::Capture(HomeMode::Manual))
        );
        assert_eq!(
            decode_home_command(&[1]),
            Ok(HomeCommand::Capture(HomeMode::Auto))
        );
        assert_eq!(decode_home_command(&[2]), Ok(HomeCommand::Restore));
        assert_eq!(decode_home_command(&[3]), Err(CoreError::OutOfRange));
        assert_eq!(decode_home_command(&[]), Err(CoreError::InvalidLength));
        assert_eq!(decode_home_command(&[0, 0]), Err(CoreError::InvalidLength));
    }

    fn home() -> HomeSnapshot {
        HomeSnapshot {
            trim_deg: Some(-1.4),
            phase: HomePhase::Applied,
            reject: HomeReject::None,
            progress: 100,
            mode: HomeMode::Auto,
        }
    }

    #[test]
    fn home_payload_matches_the_documented_layout() {
        let mut output = [0u8; HOME_PAYLOAD_LEN];
        encode_home_payload(&home(), &mut output).unwrap();
        assert_eq!(output[0], HOME_TRIM_PRESENT);
        assert_eq!(output[1], HomePhase::Applied.code());
        assert_eq!(output[2], HomeReject::None.code());
        assert_eq!(output[3], 100);
        assert_eq!(output[4], HomeMode::Auto.code());
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), -140);
    }

    #[test]
    fn absent_home_trim_is_marked_instead_of_reported_as_zero() {
        let mut output = [0u8; HOME_PAYLOAD_LEN];
        let snapshot = HomeSnapshot {
            trim_deg: None,
            ..home()
        };
        encode_home_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[0], 0);
        assert_eq!(i16::from_le_bytes([output[5], output[6]]), 0);
    }

    #[test]
    fn invalid_home_progress_and_trim_are_rejected() {
        let mut output = [0u8; HOME_PAYLOAD_LEN];
        let snapshot = HomeSnapshot {
            progress: 101,
            ..home()
        };
        assert_eq!(
            encode_home_payload(&snapshot, &mut output),
            Err(CoreError::OutOfRange)
        );
        let snapshot = HomeSnapshot {
            trim_deg: Some(f32::NAN),
            ..home()
        };
        assert!(encode_home_payload(&snapshot, &mut output).is_err());
    }

    #[test]
    fn home_base_payload_marks_an_absent_baseline() {
        let mut output = [0u8; HOME_BASE_PAYLOAD_LEN];
        encode_home_base_payload(
            &HomeBaseSnapshot {
                baseline_trim_deg: Some(-1.4),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output[0], HOME_BASE_TRIM_PRESENT);
        assert_eq!(i16::from_le_bytes([output[1], output[2]]), -140);

        encode_home_base_payload(
            &HomeBaseSnapshot {
                baseline_trim_deg: None,
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output[0], 0);
        assert_eq!(i16::from_le_bytes([output[1], output[2]]), 0);
    }

    fn tof_zone(distance_mm: u16, status: u8) -> Zone {
        Zone {
            distance_mm,
            status,
        }
    }

    #[test]
    fn tof_grid_chunks_cover_every_zone_without_gaps() {
        let mut zones = [tof_zone(4000, 255); ZONES_8X8];
        zones[0] = tof_zone(321, 5);
        zones[14] = tof_zone(1500, 9);
        zones[15] = tof_zone(2500, 5);
        zones[63] = tof_zone(1800, 9);
        let snapshot = TofSnapshot {
            present: true,
            fresh: true,
            blocked: true,
            age_ms: Some(67),
            distance_mm: Some(321),
            zones,
        };
        let mut seen = [false; ZONES_8X8];
        for chunk in 0..TOF_GRID_CHUNKS {
            let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
            encode_tof_grid_payload(&snapshot, 42, chunk, &mut output).unwrap();
            assert_eq!(output[0], TOF_PRESENT | TOF_FRESH | TOF_BLOCKED);
            assert_eq!(u16::from_le_bytes([output[1], output[2]]), 321);
            assert_eq!(u16::from_le_bytes([output[3], output[4]]), 67);
            assert_eq!(output[5], 42);
            assert_eq!(output[6], chunk);
            assert_eq!(output[7], TOF_GRID_CHUNKS);
            for slot in 0..TOF_GRID_ZONES_PER_CHUNK {
                let index = usize::from(chunk) * TOF_GRID_ZONES_PER_CHUNK + slot;
                if index >= ZONES_8X8 {
                    let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
                    assert!(output[offset..].iter().all(|byte| *byte == 0));
                    break;
                }
                let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
                let distance = u16::from_le_bytes([output[offset], output[offset + 1]]);
                let status = output[offset + 2];
                assert_eq!(distance, snapshot.zones[index].distance_mm);
                assert_eq!(status, snapshot.zones[index].status);
                assert!(!seen[index], "zone {index} encoded twice");
                seen[index] = true;
            }
        }
        assert!(seen.iter().all(|flag| *flag), "every 8x8 zone is encoded");
    }

    #[test]
    fn tof_grid_payload_matches_the_documented_golden_vector() {
        let mut zones = [tof_zone(4000, 255); ZONES_8X8];
        zones[0] = tof_zone(1234, 5);
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        encode_tof_grid_payload(
            &TofSnapshot {
                present: true,
                fresh: true,
                blocked: false,
                age_ms: Some(67),
                distance_mm: Some(1234),
                zones,
            },
            42,
            0,
            &mut output,
        )
        .unwrap();
        let expected: [u8; TOF_GRID_PAYLOAD_LEN] = [
            0x05, 0xD2, 0x04, 0x43, 0x00, 0x2A, 0x00, 0x05, 0xD2, 0x04, 0x05, 0xA0, 0x0F, 0xFF,
            0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F,
            0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0,
            0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF, 0xA0, 0x0F, 0xFF,
        ];
        assert_eq!(
            output, expected,
            "the golden vector in docs/protocol.md must not drift"
        );
    }

    #[test]
    fn an_absent_tof_snapshot_is_flagged_and_dated() {
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        encode_tof_grid_payload(
            &TofSnapshot {
                present: false,
                fresh: false,
                blocked: false,
                age_ms: None,
                distance_mm: None,
                zones: [tof_zone(0, 0); ZONES_8X8],
            },
            7,
            4,
            &mut output,
        )
        .unwrap();
        assert_eq!(output[0], 0);
        assert_eq!(u16::from_le_bytes([output[1], output[2]]), u16::MAX);
        assert_eq!(u16::from_le_bytes([output[3], output[4]]), u16::MAX);
        assert_eq!(output[5], 7);
        assert_eq!(output[6], 4);
        assert_eq!(output[7], TOF_GRID_CHUNKS);
        assert!(output[TOF_GRID_ZONE_OFFSET..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn tof_grid_rejects_out_of_range_chunks_and_distances() {
        let snapshot = TofSnapshot {
            present: true,
            fresh: true,
            blocked: false,
            age_ms: Some(0),
            distance_mm: Some(0),
            zones: [tof_zone(0, 255); ZONES_8X8],
        };
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        assert_eq!(
            encode_tof_grid_payload(&snapshot, 0, TOF_GRID_CHUNKS, &mut output),
            Err(CoreError::OutOfRange)
        );

        let mut zones = [tof_zone(0, 255); ZONES_8X8];
        zones[7].distance_mm = MAX_RANGE_MM + 1;
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        assert_eq!(
            encode_tof_grid_payload(&TofSnapshot { zones, ..snapshot }, 0, 0, &mut output,),
            Err(CoreError::OutOfRange)
        );

        let mut zones = [tof_zone(0, 255); ZONES_8X8];
        zones[63].distance_mm = MAX_RANGE_MM + 1;
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        assert_eq!(
            encode_tof_grid_payload(&TofSnapshot { zones, ..snapshot }, 0, 4, &mut output,),
            Err(CoreError::OutOfRange)
        );
    }

    #[test]
    fn a_present_snapshot_without_an_age_is_rejected() {
        let mut output = [0u8; TOF_GRID_PAYLOAD_LEN];
        assert_eq!(
            encode_tof_grid_payload(
                &TofSnapshot {
                    present: true,
                    fresh: true,
                    blocked: false,
                    age_ms: None,
                    distance_mm: None,
                    zones: [tof_zone(0, 255); ZONES_8X8],
                },
                0,
                0,
                &mut output,
            ),
            Err(CoreError::OutOfRange)
        );
    }

    fn calibration(sys: u8, gyro: u8, accel: u8, mag: u8) -> Calibration {
        Calibration {
            sys,
            gyro,
            accel,
            mag,
        }
    }

    #[test]
    fn imu_calibration_payload_matches_the_documented_golden_vector() {
        let mut output = [0u8; IMU_CALIBRATION_PAYLOAD_LEN];
        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: Some(calibration(1, 3, 3, 0)),
                profile_saved: true,
                profile_restored: false,
                age_ms: Some(250),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(
            output,
            [0x03, 0x7C, 0xFA, 0x00],
            "the golden vector in docs/protocol.md must not drift"
        );

        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 0, 0)),
                profile_saved: true,
                profile_restored: true,
                age_ms: Some(250),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output, [0x07, 0x30, 0xFA, 0x00]);

        // The live accelerometer routine can progress while the restored
        // offsets remain active.
        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 1, 0)),
                profile_saved: true,
                profile_restored: true,
                age_ms: Some(250),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output, [0x07, 0x34, 0xFA, 0x00]);
    }

    #[test]
    fn imu_calibration_flags_and_levels_are_bounded() {
        let mut output = [0u8; IMU_CALIBRATION_PAYLOAD_LEN];
        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: None,
                profile_saved: false,
                profile_restored: false,
                age_ms: None,
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output, [0x00, 0x00, 0xFF, 0xFF]);

        // Ready levels without the profile flag are a valid in-progress state.
        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 3, 0)),
                profile_saved: false,
                profile_restored: false,
                age_ms: Some(0),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(output, [IMU_CALIBRATION_PRESENT, 0x3C, 0x00, 0x00]);

        // Age shares the field with the "no read" sentinel, so it caps below it.
        encode_imu_calibration_payload(
            &ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 3, 0)),
                profile_saved: false,
                profile_restored: false,
                age_ms: Some(100_000),
            },
            &mut output,
        )
        .unwrap();
        assert_eq!(u16::from_le_bytes([output[2], output[3]]), u16::MAX - 1);
    }

    #[test]
    fn invalid_imu_calibration_snapshots_are_rejected() {
        let mut output = [0u8; IMU_CALIBRATION_PAYLOAD_LEN];
        for snapshot in [
            ImuCalibrationSnapshot {
                calibration: None,
                profile_saved: true,
                profile_restored: false,
                age_ms: None,
            },
            ImuCalibrationSnapshot {
                calibration: None,
                profile_saved: false,
                profile_restored: true,
                age_ms: None,
            },
            ImuCalibrationSnapshot {
                calibration: None,
                profile_saved: false,
                profile_restored: false,
                age_ms: Some(0),
            },
            ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 3, 0)),
                profile_saved: true,
                profile_restored: false,
                age_ms: None,
            },
            // A saved profile cannot be claimed before both required levels reach 3.
            ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 2, 0)),
                profile_saved: true,
                profile_restored: false,
                age_ms: Some(0),
            },
            // A restored profile requires saved + accel below 3 and a ready gyro.
            ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 0, 0)),
                profile_saved: false,
                profile_restored: true,
                age_ms: Some(0),
            },
            ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 3, 3, 0)),
                profile_saved: true,
                profile_restored: true,
                age_ms: Some(0),
            },
            ImuCalibrationSnapshot {
                calibration: Some(calibration(0, 2, 1, 0)),
                profile_saved: true,
                profile_restored: true,
                age_ms: Some(0),
            },
            ImuCalibrationSnapshot {
                calibration: Some(calibration(4, 3, 3, 0)),
                profile_saved: false,
                profile_restored: false,
                age_ms: Some(0),
            },
        ] {
            assert_eq!(
                encode_imu_calibration_payload(&snapshot, &mut output),
                Err(CoreError::OutOfRange)
            );
        }
    }

    #[test]
    fn bench_motor_command_decodes_apply_and_off() {
        let mut payload = [0u8; BENCH_MOTOR_CMD_PAYLOAD_LEN];
        payload[0] = BENCH_MOTOR_APPLY;
        payload[1..3].copy_from_slice(&500i16.to_le_bytes());
        payload[3..5].copy_from_slice(&(-250i16).to_le_bytes());
        assert_eq!(
            decode_bench_motor_command(&payload),
            Ok(BenchMotorCommand::Apply {
                throttle: 0.5,
                steer: -0.25
            })
        );

        let off = [BENCH_MOTOR_OFF, 0, 0, 0, 0];
        assert_eq!(decode_bench_motor_command(&off), Ok(BenchMotorCommand::Off));
        assert_eq!(
            decode_bench_motor_command(&off[..4]),
            Err(CoreError::InvalidLength)
        );
        let mut bad_off = off;
        bad_off[1] = 1;
        assert_eq!(
            decode_bench_motor_command(&bad_off),
            Err(CoreError::OutOfRange)
        );
        let mut bad_op = off;
        bad_op[0] = 2;
        assert_eq!(
            decode_bench_motor_command(&bad_op),
            Err(CoreError::OutOfRange)
        );
        let mut beyond = off;
        beyond[0] = BENCH_MOTOR_APPLY;
        beyond[1..3].copy_from_slice(&1001i16.to_le_bytes());
        assert_eq!(
            decode_bench_motor_command(&beyond),
            Err(CoreError::OutOfRange)
        );
    }

    fn golden_motion_snapshot() -> MotionSnapshot {
        MotionSnapshot {
            state: State::Balance.tag(),
            authority: 0x04,
            profile: xbot_core::control::PROFILE_SPEED_CASCADE,
            imu_present: true,
            imu_fresh: true,
            feedback_present: true,
            feedback_fresh: true,
            tof_fresh: true,
            tof_blocked: false,
            hold_active: true,
            pitch_deg: 1.25,
            roll_deg: -0.5,
            pitch_rate_mrad_s: 120.0,
            roll_rate_mrad_s: -34.0,
            yaw_rate_mrad_s: 0.0,
            speed_r_rpm: 12,
            speed_l_rpm: -7,
            current_r_centi_a: -250,
            current_l_centi_a: 400,
            battery_centi_v: 4200,
            tof_distance_mm: Some(1234),
            throttle: 1.0,
            steer: -0.25,
            reference_tilt_deg: 2.5,
            angle_integral: 0.125,
            common: -0.25,
            differential: 0.1,
            wheel_left: -150,
            wheel_right: -350,
            hold_offset_deg: -0.75,
            pos_r: -123_456,
            pos_l: 654_321,
            status_code: 3,
        }
    }

    #[test]
    fn motion_payload_matches_the_documented_layout() {
        let mut output = [0u8; MOTION_PAYLOAD_LEN];
        encode_motion_payload(&golden_motion_snapshot(), &mut output).unwrap();
        assert_eq!(
            output,
            [
                0x5F, 0x03, 0x04, 0x01, 0x7D, 0x00, 0xCE, 0xFF, 0x78, 0x00, 0xDE, 0xFF, 0x00, 0x00,
                0x0C, 0x00, 0xF9, 0xFF, 0x06, 0xFF, 0x90, 0x01, 0x68, 0x10, 0xD2, 0x04, 0xE8, 0x03,
                0x06, 0xFF, 0xFA, 0x00, 0x7D, 0x00, 0x06, 0xFF, 0x64, 0x00, 0x6A, 0xFF, 0xA2, 0xFE,
                0xB5, 0xFF, 0xC0, 0x1D, 0xFE, 0xFF, 0xF1, 0xFB, 0x09, 0x00, 0x03,
            ]
        );
    }

    #[test]
    fn motion_zeroes_absent_sensor_fields_and_uses_no_mask_sentinel() {
        let snapshot = MotionSnapshot {
            state: State::Idle.tag(),
            authority: 0,
            profile: 0,
            imu_present: false,
            imu_fresh: false,
            feedback_present: false,
            feedback_fresh: false,
            tof_fresh: false,
            tof_blocked: false,
            hold_active: false,
            pitch_deg: 6.0,
            roll_deg: 6.0,
            pitch_rate_mrad_s: 500.0,
            roll_rate_mrad_s: 500.0,
            yaw_rate_mrad_s: 500.0,
            speed_r_rpm: 99,
            speed_l_rpm: 99,
            current_r_centi_a: 99,
            current_l_centi_a: 99,
            battery_centi_v: 99,
            tof_distance_mm: None,
            throttle: 0.0,
            steer: 0.0,
            reference_tilt_deg: 0.0,
            angle_integral: 0.0,
            common: 0.0,
            differential: 0.0,
            wheel_left: 0,
            wheel_right: 0,
            hold_offset_deg: 0.0,
            pos_r: 123,
            pos_l: 123,
            status_code: 5,
        };
        let mut output = [0u8; MOTION_PAYLOAD_LEN];
        encode_motion_payload(&snapshot, &mut output).unwrap();
        assert_eq!(output[0], 0);
        assert!(output[4..24].iter().all(|&byte| byte == 0));
        assert_eq!(&output[24..26], &u16::MAX.to_le_bytes());
        assert!(output[44..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn motion_rejects_contradictory_flags_and_out_of_range_fields() {
        let mut output = [0u8; MOTION_PAYLOAD_LEN];
        let cases = [
            (
                MotionSnapshot {
                    imu_present: false,
                    imu_fresh: true,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    feedback_present: false,
                    feedback_fresh: true,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    tof_fresh: false,
                    tof_blocked: true,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    state: State::Idle.tag(),
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    authority: 0x08,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    state: 99,
                    hold_active: false,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    profile: 2,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    throttle: 1.1,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    steer: f32::NAN,
                    ..golden_motion_snapshot()
                },
                CoreError::NonFiniteValue,
            ),
            (
                MotionSnapshot {
                    wheel_left: 1001,
                    ..golden_motion_snapshot()
                },
                CoreError::OutOfRange,
            ),
            (
                MotionSnapshot {
                    hold_offset_deg: f32::INFINITY,
                    ..golden_motion_snapshot()
                },
                CoreError::NonFiniteValue,
            ),
        ];
        for (snapshot, expected) in cases {
            assert_eq!(
                encode_motion_payload(&snapshot, &mut output),
                Err(expected),
                "invalid motion snapshot must be refused"
            );
        }
    }

    #[test]
    fn hold_status_payload_matches_the_documented_layout() {
        let snapshot = HoldStatusSnapshot {
            state: State::Balance.tag(),
            active: true,
            frozen: true,
            at_bound: true,
            offset_deg: -3.0,
            limit_deg: 3.0,
            rollback_count: 2,
        };
        let mut output = [0u8; HOLD_STATUS_PAYLOAD_LEN];
        encode_hold_status_payload(&snapshot, &mut output).unwrap();
        assert_eq!(
            output,
            [0x07, 0x03, 0xD4, 0xFE, 0x2C, 0x01, 0x02, 0x00, 0x00, 0x00]
        );

        let idle = HoldStatusSnapshot {
            state: State::Idle.tag(),
            active: false,
            frozen: false,
            at_bound: false,
            offset_deg: 0.0,
            limit_deg: 3.0,
            rollback_count: 5,
        };
        encode_hold_status_payload(&idle, &mut output).unwrap();
        assert_eq!(output[0], 0);
        assert_eq!(output[1], State::Idle.tag());
        assert_eq!(output[6..10], 5u32.to_le_bytes());
    }

    #[test]
    fn hold_status_rejects_contradictions_and_bad_ranges() {
        let base = HoldStatusSnapshot {
            state: State::Balance.tag(),
            active: true,
            frozen: false,
            at_bound: false,
            offset_deg: 0.5,
            limit_deg: 3.0,
            rollback_count: 0,
        };
        let mut output = [0u8; HOLD_STATUS_PAYLOAD_LEN];
        let cases = [
            (
                HoldStatusSnapshot {
                    state: State::Idle.tag(),
                    active: true,
                    ..base
                },
                CoreError::OutOfRange,
            ),
            (
                HoldStatusSnapshot {
                    at_bound: true,
                    frozen: false,
                    ..base
                },
                CoreError::OutOfRange,
            ),
            (
                HoldStatusSnapshot {
                    frozen: true,
                    ..base
                },
                CoreError::OutOfRange,
            ),
            (
                HoldStatusSnapshot {
                    offset_deg: 3.5,
                    ..base
                },
                CoreError::OutOfRange,
            ),
            (
                HoldStatusSnapshot {
                    limit_deg: 0.0,
                    offset_deg: 0.0,
                    ..base
                },
                CoreError::OutOfRange,
            ),
            (
                HoldStatusSnapshot {
                    offset_deg: f32::NAN,
                    ..base
                },
                CoreError::NonFiniteValue,
            ),
        ];
        for (snapshot, expected) in cases {
            assert_eq!(
                encode_hold_status_payload(&snapshot, &mut output),
                Err(expected)
            );
        }
    }

    #[test]
    fn bench_tune_command_decodes_apply_and_off() {
        let gains = BenchTuneGains {
            tilt_kp: 0.012,
            tilt_ki: 0.06,
            tilt_kd: 0.0005,
            speed_kp: 0.01,
            speed_ki: 0.0,
            speed_kd: 0.0,
        };
        let values = [
            gains.tilt_kp,
            gains.tilt_ki,
            gains.tilt_kd,
            gains.speed_kp,
            gains.speed_ki,
            gains.speed_kd,
        ];
        let mut payload = [0u8; BENCH_TUNE_CMD_PAYLOAD_LEN];
        payload[0] = BENCH_TUNE_APPLY;
        for (index, value) in values.iter().enumerate() {
            let offset = 1 + index * 4;
            payload[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        assert_eq!(
            decode_bench_tune_command(&payload),
            Ok(BenchTuneCommand::Apply(gains))
        );

        let off = [0u8; BENCH_TUNE_CMD_PAYLOAD_LEN];
        assert_eq!(decode_bench_tune_command(&off), Ok(BenchTuneCommand::Off));
        assert_eq!(
            decode_bench_tune_command(&off[..24]),
            Err(CoreError::InvalidLength)
        );
        let mut bad_off = off;
        bad_off[24] = 1;
        assert_eq!(
            decode_bench_tune_command(&bad_off),
            Err(CoreError::OutOfRange)
        );
        let mut bad_op = off;
        bad_op[0] = 2;
        assert_eq!(
            decode_bench_tune_command(&bad_op),
            Err(CoreError::OutOfRange)
        );
        for (bad, expected) in [
            (f32::NAN, CoreError::NonFiniteValue),
            (f32::INFINITY, CoreError::NonFiniteValue),
            (-0.1, CoreError::OutOfRange),
            (1.1, CoreError::OutOfRange),
        ] {
            let mut invalid = payload;
            invalid[5..9].copy_from_slice(&bad.to_le_bytes());
            assert_eq!(
                decode_bench_tune_command(&invalid),
                Err(expected),
                "gain {bad} must be refused"
            );
        }
    }
}
