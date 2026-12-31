//! Mission-link payloads from `docs/protocol.md`.
//!
//! Framing, COBS and CRC live in `xbot-core`; this module owns the mission
//! payload layouts used by the Raspberry Pi service.

use serde::{Deserialize, Serialize, Serializer};
use xbot_core::error::CoreError;
use xbot_core::protocol::{
    encode_mission, MissionHeader, CRSF_CHANNEL_COUNT, MISSION_FLAG_ARM, MISSION_FLAG_DISARM,
    MISSION_VERSION, TYPE_BENCH_MOTOR_CMD, TYPE_BENCH_TUNE_CMD, TYPE_HOME_CMD, TYPE_SETPOINT,
    TYPE_SLEEP_CMD,
};
use xbot_core::state::State;
use xbot_core::tof::{MAX_RANGE_MM, ZONES_4X4, ZONES_8X8};

pub const TELEMETRY_PAYLOAD_LEN: usize = 17;
pub const DETAIL_PAYLOAD_LEN: usize = 47;
pub const RADIO_PAYLOAD_LEN: usize = 10;
pub const RADIO_CHANNELS_PAYLOAD_LEN: usize = 53;
pub const BENCH_MOTOR_CMD_PAYLOAD_LEN: usize = 5;
pub const BENCH_TUNE_CMD_PAYLOAD_LEN: usize = 25;
pub const BENCH_MOTOR_OFF: u8 = 0;
pub const BENCH_MOTOR_APPLY: u8 = 1;
pub const BENCH_TUNE_OFF: u8 = 0;
pub const BENCH_TUNE_APPLY: u8 = 1;
pub const SLEEP_PAYLOAD_LEN: usize = 1;
pub const HOME_PAYLOAD_LEN: usize = 7;
pub const HOME_BASE_PAYLOAD_LEN: usize = 3;
pub const IMU_CALIBRATION_PAYLOAD_LEN: usize = 4;
/// Legacy 4x4 TOF payload, kept decodable for an older Pico image.
pub const TOF_PAYLOAD_LEN: usize = 53;
/// Chunked 8x8 TOF payload: eight-byte header and 15 zones per chunk.
pub const TOF_GRID_PAYLOAD_LEN: usize = 53;
pub const TOF_GRID_ZONE_OFFSET: usize = 8;
pub const TOF_GRID_ZONE_LEN: usize = 3;
pub const TOF_GRID_ZONES_PER_CHUNK: usize = 15;
pub const TOF_GRID_CHUNKS: u8 = 5;
/// RADIO flag bit 0: a CRSF link statistics sample is present.
const RADIO_LINK_PRESENT: u8 = 0x01;
/// RADIO_CHANNELS flag bit 0: a raw RC frame sample is present.
const RADIO_CHANNELS_PRESENT: u8 = 0x01;
/// RADIO_CHANNELS flag bit 1: the decoded arm switch is high.
const RADIO_CHANNELS_ARM_HIGH: u8 = 0x02;
/// RADIO_CHANNELS flag bit 2: the throttle stick is inside the neutral window.
const RADIO_CHANNELS_THROTTLE_NEUTRAL: u8 = 0x04;
/// RADIO_CHANNELS flag bit 3: the steering stick is inside the deadband.
const RADIO_CHANNELS_STEER_CENTERED: u8 = 0x08;
/// TOF flag bit 0: the Pico has at least one frame since boot.
const TOF_PRESENT: u8 = 0x01;
/// TOF flag bit 1: the gate removed forward motion.
const TOF_BLOCKED: u8 = 0x02;
/// TOF flag bit 2: the frame is inside `[tof] stale_ms`.
const TOF_FRESH: u8 = 0x04;
const TOF_ZONE_OFFSET: usize = 5;
const TOF_ZONE_LEN: usize = 3;
/// HOME flag bit 0: the trim is recorded and the value is meaningful.
const HOME_TRIM_PRESENT: u8 = 0x01;
/// HOME_BASE flag bit 0: `robot.toml` carries a compiled baseline trim.
const HOME_BASE_TRIM_PRESENT: u8 = 0x01;
/// SLEEP flag bit 0: the Pico is holding sleep mode.
const SLEEP_STATE_ACTIVE: u8 = 0x01;
/// IMU_CALIBRATION flag bit 0: a BNO055 calibration status read exists.
const IMU_CALIBRATION_PRESENT: u8 = 0x01;
/// IMU_CALIBRATION flag bit 1: the active ready calibration is saved in flash.
const IMU_CALIBRATION_PROFILE_SAVED: u8 = 0x02;
/// IMU_CALIBRATION flag bit 2: the saved flash profile satisfies the
/// accelerometer requirement while live `CALIB_STAT` accelerometer is below 3.
const IMU_CALIBRATION_PROFILE_RESTORED: u8 = 0x04;
pub const COMMAND_SCALE: f32 = 1000.0;
/// `u16::MAX` in the age fields means "no sample", not "49 days old".
const AGE_NONE: u16 = u16::MAX;

pub const AUTHORITY_CONSOLE: u8 = 0x01;
pub const AUTHORITY_RADIO: u8 = 0x02;
pub const AUTHORITY_MISSION: u8 = 0x04;

/// MOTION payload length per `docs/protocol.md`.
pub const MOTION_PAYLOAD_LEN: usize = 53;
pub const MOTION_IMU_PRESENT: u8 = 0x01;
pub const MOTION_FEEDBACK_PRESENT: u8 = 0x02;
pub const MOTION_IMU_FRESH: u8 = 0x04;
pub const MOTION_FEEDBACK_FRESH: u8 = 0x08;
pub const MOTION_TOF_FRESH: u8 = 0x10;
pub const MOTION_TOF_BLOCKED: u8 = 0x20;
pub const MOTION_HOLD_ACTIVE: u8 = 0x40;
pub const PROFILE_INACTIVE: u8 = 0;
pub const PROFILE_SPEED_CASCADE: u8 = 1;
pub const PROFILE_MAX: u8 = PROFILE_SPEED_CASCADE;
/// Wire sentinel for "no masked ToF zone has a valid distance".
pub const MOTION_TOF_NONE: u16 = u16::MAX;
/// HOLD_STATUS payload length per `docs/protocol.md`.
pub const HOLD_STATUS_PAYLOAD_LEN: usize = 10;
pub const HOLD_STATUS_ACTIVE: u8 = 0x01;
pub const HOLD_STATUS_FROZEN: u8 = 0x02;
pub const HOLD_STATUS_AT_BOUND: u8 = 0x04;
pub const HOLD_STATUS_FLAGS_MAX: u8 =
    HOLD_STATUS_ACTIVE | HOLD_STATUS_FROZEN | HOLD_STATUS_AT_BOUND;

/// Decoded TELEMETRY payload.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Telemetry {
    pub state: u8,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub battery_v: f32,
    pub faults: u32,
    pub authority: u8,
    pub rejection: u8,
}

impl Telemetry {
    pub fn state_name(&self) -> &'static str {
        state_name(self.state)
    }

    pub fn mission_armed(&self) -> bool {
        self.authority & AUTHORITY_MISSION != 0
    }

    pub fn rejection_label(&self) -> Option<&'static str> {
        rejection_label(self.rejection)
    }
}

/// Decoded DETAIL payload: the parts of the Pico state that do not fit into
/// the 17-byte TELEMETRY frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Detail {
    pub heading_deg: f32,
    pub gyro_x_deg_s: f32,
    pub gyro_y_deg_s: f32,
    pub gyro_z_deg_s: f32,
    pub imu_temp_c: f32,
    pub imu_age_ms: Option<u32>,
    pub mainboard_age_ms: Option<u32>,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r_a: f32,
    pub current_l_a: f32,
    pub board_temp_c: f32,
    pub status_code: u8,
    /// `status_code` decoded through the pinned mainboard enum. `None` means
    /// `NO_ERROR_MCB` or an index this host does not know.
    pub mainboard_status: Option<&'static str>,
    /// Compass point carried with the heading so the page does not re-derive it.
    pub compass_point: &'static str,
    pub charging: bool,
    /// Most recent Pico fault label; `None` when the Pico recorded none or sent
    /// an index this host does not know yet.
    pub last_fault: Option<&'static str>,
    /// Cumulative totals for the guards that only bump a counter. The plain
    /// `Telemetry::faults` total cannot say which guard is firing.
    pub imu_timeout_count: u32,
    pub mainboard_link_lost_count: u32,
    pub crc_failure_count: u32,
    pub radio_failsafe_count: u32,
}

impl Detail {
    /// Named counter totals in the order the UI shows them.
    pub fn fault_counters(&self) -> [(&'static str, u32); 4] {
        [
            ("imu_timeout", self.imu_timeout_count),
            ("mainboard_link_lost", self.mainboard_link_lost_count),
            ("crc_failure", self.crc_failure_count),
            ("radio_failsafe", self.radio_failsafe_count),
        ]
    }

    pub fn compass_point(&self) -> &'static str {
        compass_point_of(self.heading_deg)
    }
}

/// Decoded MOTION payload: the 50 Hz control-path trace used by offline
/// analysis. Absent sensor blocks are decoded as zero, matching the wire, and
/// `tof_distance_mm` is `None` for the documented `0xFFFF` sentinel.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Motion {
    pub imu_present: bool,
    pub imu_fresh: bool,
    pub feedback_present: bool,
    pub feedback_fresh: bool,
    pub tof_fresh: bool,
    pub tof_blocked: bool,
    pub hold_active: bool,
    pub state: u8,
    pub authority: u8,
    pub profile: u8,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub pitch_rate_mrad_s: i16,
    pub roll_rate_mrad_s: i16,
    pub yaw_rate_mrad_s: i16,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub current_r_a: f32,
    pub current_l_a: f32,
    pub battery_v: f32,
    pub tof_distance_mm: Option<u16>,
    pub throttle: f32,
    pub steer: f32,
    pub reference_tilt_deg: f32,
    /// Angle-loop integral term in wire milli-command units.
    pub angle_integral: i16,
    /// Common angle-loop output in wire milli-command units.
    pub common: i16,
    /// Differential output in wire milli-command units.
    pub differential: i16,
    /// Applied left wheel command in wire milli-command units.
    pub wheel_left: i16,
    /// Applied right wheel command in wire milli-command units.
    pub wheel_right: i16,
    pub hold_offset_deg: f32,
    pub pos_r: i32,
    pub pos_l: i32,
    pub status_code: u8,
}

impl Motion {
    pub fn state_name(&self) -> &'static str {
        state_name(self.state)
    }

    pub fn profile_name(&self) -> &'static str {
        profile_name(self.profile)
    }
}

/// Decoded HOLD_STATUS payload: explicit HOLD flags, bounded offset, configured
/// limit and cumulative rollback count. Kept separate from MOTION.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HoldStatus {
    pub active: bool,
    pub frozen: bool,
    pub at_bound: bool,
    pub state: u8,
    pub offset_deg: f32,
    pub limit_deg: f32,
    pub rollback_count: u32,
}

impl HoldStatus {
    pub fn state_name(&self) -> &'static str {
        state_name(self.state)
    }
}

/// Compiled profile names used by recordings and reports. Unknown identifiers
/// are named as such instead of being presented as a profile.
pub fn profile_name(id: u8) -> &'static str {
    match id {
        PROFILE_INACTIVE => "inactive",
        PROFILE_SPEED_CASCADE => "speed_cascade",
        _ => "unknown",
    }
}

/// Uplink quality reported by the CRSF receiver. `age_ms` is the receiver-side
/// age of the sample, so a stopped statistics stream is visible even while the
/// RADIO frame itself keeps arriving.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RadioLink {
    pub rssi_dbm: i16,
    pub lq: u8,
    pub snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub tx_power: u8,
    pub age_ms: u32,
}

/// Raw channel monitor and the compiled `[radio]` map. The map is always
/// meaningful; `present` says whether `channels` and the axes are a live frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RadioChannels {
    pub present: bool,
    pub arm_high: bool,
    /// Throttle stick inside the neutral window: half of the arm interlock.
    pub throttle_neutral: bool,
    /// Right stick inside the deadband: the other half.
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
    /// Receiver UART activity, independent of whether a frame decoded. `None`
    /// means no block has arrived since boot; `Some` is the age of the last one.
    pub last_rx_age_ms: Option<u32>,
    /// The radio decoder's cumulative rejected-frame total, capped at `u16`.
    pub crc_errors: u16,
    /// UART framing/overrun/break errors seen by the radio task.
    pub uart_errors: u8,
}

/// Capture mode requested by the operator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum HomeMode {
    Manual,
    Auto,
    /// Drop the RAM capture and return to `[control] pitch_trim_deg`.
    Restore,
}

impl HomeMode {
    pub const fn code(self) -> u8 {
        match self {
            Self::Manual => 0,
            Self::Auto => 1,
            Self::Restore => 2,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Manual => "manual",
            Self::Auto => "auto",
            Self::Restore => "restore",
        }
    }
}

/// Decoded HOME status: capture phase, progress and the trim currently in use.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HomeStatus {
    pub phase: u8,
    pub reject: u8,
    pub progress: u8,
    pub mode: u8,
    pub trim_deg: Option<f32>,
}

impl HomeStatus {
    pub fn phase_label(&self) -> &'static str {
        home_phase_label(self.phase).unwrap_or("unknown")
    }

    pub fn reject_label(&self) -> &'static str {
        home_reject_label(self.reject).unwrap_or("unknown")
    }

    pub fn mode_label(&self) -> &'static str {
        home_mode_label(self.mode).unwrap_or("unknown")
    }
}

fn home_phase_label(code: u8) -> Option<&'static str> {
    match code {
        0 => Some("idle"),
        1 => Some("capturing"),
        2 => Some("applied"),
        3 => Some("rejected"),
        _ => None,
    }
}

fn home_reject_label(code: u8) -> Option<&'static str> {
    match code {
        0 => Some("none"),
        1 => Some("DISARM before manual home"),
        2 => Some("auto home needs BALANCE"),
        3 => Some("calibration already running"),
        4 => Some("IMU data is stale"),
        5 => Some("angle outside the tilt limit"),
        6 => Some("standstill was not quiet enough"),
        7 => Some("angle is not finite"),
        8 => Some("calibration cancelled by a state change"),
        _ => None,
    }
}

fn home_mode_label(code: u8) -> Option<&'static str> {
    match code {
        0 => Some("manual"),
        1 => Some("auto"),
        2 => Some("restore"),
        _ => None,
    }
}

/// Encodes a HOME command. The Pico validates the state and IMU freshness; this
/// only carries the requested mode.
pub fn encode_home_command(
    sequence: u16,
    timestamp_us: u32,
    mode: HomeMode,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_HOME_CMD,
        flags: 0,
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &[mode.code()], output)
}

/// Encodes a sleep request. The Pico refuses entry while armed or balancing;
/// this only carries the requested mode.
pub fn encode_sleep_command(
    sequence: u16,
    timestamp_us: u32,
    sleeping: bool,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_SLEEP_CMD,
        flags: 0,
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &[u8::from(sleeping)], output)
}

/// Six bench-tunable balance gains carried by BENCH_TUNE_CMD and the web UI.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct BenchGains {
    pub tilt_kp: f32,
    pub tilt_ki: f32,
    pub tilt_kd: f32,
    pub speed_kp: f32,
    pub speed_ki: f32,
    pub speed_kd: f32,
}

impl BenchGains {
    /// Checks every axis against the same range the USB console accepts.
    pub fn validate(&self) -> Result<(), CoreError> {
        for value in [
            self.tilt_kp,
            self.tilt_ki,
            self.tilt_kd,
            self.speed_kp,
            self.speed_ki,
            self.speed_kd,
        ] {
            if !value.is_finite() {
                return Err(CoreError::NonFiniteValue);
            }
            if !(0.0..=1.0).contains(&value) {
                return Err(CoreError::OutOfRange);
            }
        }
        Ok(())
    }

    pub fn values(&self) -> [f32; 6] {
        [
            self.tilt_kp,
            self.tilt_ki,
            self.tilt_kd,
            self.speed_kp,
            self.speed_ki,
            self.speed_kd,
        ]
    }
}

/// Request carried by BENCH_MOTOR_CMD.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BenchMotorCommand {
    Off,
    Apply { throttle: f32, steer: f32 },
}

/// Request carried by BENCH_TUNE_CMD.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BenchTuneCommand {
    Off,
    Apply(BenchGains),
}

/// Encodes an open-loop bench motor request. The Pico re-validates IDLE,
/// sensor freshness, tilt and the hold timeout before energising anything.
pub fn encode_bench_motor_command(
    sequence: u16,
    timestamp_us: u32,
    command: BenchMotorCommand,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let mut payload = [0u8; BENCH_MOTOR_CMD_PAYLOAD_LEN];
    match command {
        BenchMotorCommand::Off => payload[0] = BENCH_MOTOR_OFF,
        BenchMotorCommand::Apply { throttle, steer } => {
            payload[0] = BENCH_MOTOR_APPLY;
            payload[1..3].copy_from_slice(&quantise(throttle)?.to_le_bytes());
            payload[3..5].copy_from_slice(&quantise(steer)?.to_le_bytes());
        }
    }
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_BENCH_MOTOR_CMD,
        flags: 0,
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &payload, output)
}

/// Encodes a bench gain override or its clear request.
pub fn encode_bench_tune_command(
    sequence: u16,
    timestamp_us: u32,
    command: BenchTuneCommand,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    let mut payload = [0u8; BENCH_TUNE_CMD_PAYLOAD_LEN];
    match command {
        BenchTuneCommand::Off => payload[0] = BENCH_TUNE_OFF,
        BenchTuneCommand::Apply(gains) => {
            gains.validate()?;
            payload[0] = BENCH_TUNE_APPLY;
            for (index, value) in gains.values().iter().enumerate() {
                let offset = 1 + index * 4;
                payload[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
            }
        }
    }
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_BENCH_TUNE_CMD,
        flags: 0,
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &payload, output)
}

/// Decodes the confirmed Pico sleep state. Reserved bits are rejected so a
/// future flag cannot silently mean "asleep" on this host.
pub fn decode_sleep(payload: &[u8]) -> Result<bool, CoreError> {
    if payload.len() != SLEEP_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[0] & !SLEEP_STATE_ACTIVE != 0 {
        return Err(CoreError::OutOfRange);
    }
    Ok(payload[0] & SLEEP_STATE_ACTIVE != 0)
}

/// Decodes a HOME payload. Unknown phase, reject or mode codes are rejected
/// instead of being shown as a plausible status.
pub fn decode_home(payload: &[u8]) -> Result<HomeStatus, CoreError> {
    if payload.len() != HOME_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[0] & !HOME_TRIM_PRESENT != 0 {
        return Err(CoreError::OutOfRange);
    }
    if home_phase_label(payload[1]).is_none()
        || home_reject_label(payload[2]).is_none()
        || home_mode_label(payload[4]).is_none()
        || payload[3] > 100
    {
        return Err(CoreError::OutOfRange);
    }
    let trim_deg = (payload[0] & HOME_TRIM_PRESENT != 0)
        .then(|| f32::from(i16::from_le_bytes([payload[5], payload[6]])) / 100.0);
    Ok(HomeStatus {
        phase: payload[1],
        reject: payload[2],
        progress: payload[3],
        mode: payload[4],
        trim_deg,
    })
}

/// Decoded IMU_CALIBRATION payload: latest BNO055 calibration levels and
/// whether the active ready profile matched the Pico flash record.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ImuCalibration {
    pub sys: u8,
    pub gyro: u8,
    pub accel: u8,
    pub mag: u8,
    pub profile_saved: bool,
    /// The saved flash profile supplies the accelerometer calibration while
    /// the live `CALIB_STAT` accelerometer level is below 3.
    pub profile_restored: bool,
    /// Age of the `CALIB_STAT` read inside the Pico, milliseconds.
    pub age_ms: u32,
}

/// Decodes an IMU_CALIBRATION payload. `Ok(None)` is the explicit "no
/// calibration status read yet" state; reserved bits and contradictory flags
/// are rejected instead of showing stale levels as live.
pub fn decode_imu_calibration(payload: &[u8]) -> Result<Option<ImuCalibration>, CoreError> {
    if payload.len() != IMU_CALIBRATION_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let flags = payload[0];
    if flags
        & !(IMU_CALIBRATION_PRESENT
            | IMU_CALIBRATION_PROFILE_SAVED
            | IMU_CALIBRATION_PROFILE_RESTORED)
        != 0
    {
        return Err(CoreError::OutOfRange);
    }
    let age = u16::from_le_bytes([payload[2], payload[3]]);
    if flags & IMU_CALIBRATION_PRESENT == 0 {
        if flags != 0 || payload[1] != 0 || age != AGE_NONE {
            return Err(CoreError::OutOfRange);
        }
        return Ok(None);
    }
    if age == AGE_NONE {
        return Err(CoreError::OutOfRange);
    }
    let levels = payload[1];
    let mag = levels & 0x03;
    let accel = (levels >> 2) & 0x03;
    let gyro = (levels >> 4) & 0x03;
    let sys = (levels >> 6) & 0x03;
    let profile_saved = flags & IMU_CALIBRATION_PROFILE_SAVED != 0;
    let profile_restored = flags & IMU_CALIBRATION_PROFILE_RESTORED != 0;
    if profile_restored && (!profile_saved || accel == 3) {
        return Err(CoreError::OutOfRange);
    }
    // IMUPLUS readiness needs gyro at level 3 and accelerometer either live at
    // level 3 or supplied by the restored profile while its live level is below 3.
    let ready = gyro == 3 && (accel == 3 || profile_restored);
    if profile_saved && !ready {
        return Err(CoreError::OutOfRange);
    }
    Ok(Some(ImuCalibration {
        sys,
        gyro,
        accel,
        mag,
        profile_saved,
        profile_restored,
        age_ms: u32::from(age),
    }))
}

/// Decoded HOME_BASE payload: the compiled `robot.toml` trim.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HomeBaseStatus {
    pub baseline_trim_deg: Option<f32>,
}

/// Decodes a HOME_BASE payload. An absent flag is a legitimate "the compiled
/// configuration has no trim", not an error.
pub fn decode_home_base(payload: &[u8]) -> Result<HomeBaseStatus, CoreError> {
    if payload.len() != HOME_BASE_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[0] & !HOME_BASE_TRIM_PRESENT != 0 {
        return Err(CoreError::OutOfRange);
    }
    let baseline_trim_deg = (payload[0] & HOME_BASE_TRIM_PRESENT != 0)
        .then(|| f32::from(i16::from_le_bytes([payload[1], payload[2]])) / 100.0);
    Ok(HomeBaseStatus { baseline_trim_deg })
}

/// Decodes a RADIO payload. `Ok(None)` is an explicit "receiver has not
/// produced a link sample yet", so the dashboard can distinguish it from a
/// genuine 0 % link.
pub fn decode_radio(payload: &[u8]) -> Result<Option<RadioLink>, CoreError> {
    if payload.len() != RADIO_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    if payload[9] & RADIO_LINK_PRESENT == 0 {
        return Ok(None);
    }
    let age = u16::from_le_bytes([payload[7], payload[8]]);
    let lq = payload[2];
    if lq > 100 || age == AGE_NONE || payload[4] > 1 {
        return Err(CoreError::OutOfRange);
    }
    Ok(Some(RadioLink {
        rssi_dbm: i16::from_le_bytes([payload[0], payload[1]]),
        lq,
        snr_db: payload[3] as i8,
        active_antenna: payload[4],
        rf_mode: payload[5],
        tx_power: payload[6],
        age_ms: u32::from(age),
    }))
}

/// Decodes a RADIO_CHANNELS payload. Unlike RADIO, the frame always carries the
/// compiled map; `present` distinguishes a live channel sample from the
/// configuration alone.
pub fn decode_radio_channels(payload: &[u8]) -> Result<RadioChannels, CoreError> {
    if payload.len() != RADIO_CHANNELS_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let flags = payload[0];
    if flags
        & !(RADIO_CHANNELS_PRESENT
            | RADIO_CHANNELS_ARM_HIGH
            | RADIO_CHANNELS_THROTTLE_NEUTRAL
            | RADIO_CHANNELS_STEER_CENTERED)
        != 0
    {
        return Err(CoreError::OutOfRange);
    }
    let steer_channel = payload[7];
    let throttle_channel = payload[8];
    let arm_channel = payload[9];
    let indices = [steer_channel, throttle_channel, arm_channel];
    if indices
        .iter()
        .any(|&index| usize::from(index) >= CRSF_CHANNEL_COUNT)
        || steer_channel == throttle_channel
        || steer_channel == arm_channel
        || throttle_channel == arm_channel
    {
        return Err(CoreError::OutOfRange);
    }
    let center = u16::from_le_bytes([payload[10], payload[11]]);
    let half_span = u16::from_le_bytes([payload[12], payload[13]]);
    let arm_threshold = u16::from_le_bytes([payload[14], payload[15]]);
    if half_span == 0 || center >= arm_threshold {
        return Err(CoreError::OutOfRange);
    }
    let mut channels = [0u16; CRSF_CHANNEL_COUNT];
    for (index, channel) in channels.iter_mut().enumerate() {
        let base = 16 + index * 2;
        *channel = u16::from_le_bytes([payload[base], payload[base + 1]]);
    }

    let last_rx = u16::from_le_bytes([payload[48], payload[49]]);
    let last_rx_age_ms = (last_rx != AGE_NONE).then_some(u32::from(last_rx));
    let crc_errors = u16::from_le_bytes([payload[50], payload[51]]);
    let uart_errors = payload[52];

    let present = flags & RADIO_CHANNELS_PRESENT != 0;
    let arm_high = flags & RADIO_CHANNELS_ARM_HIGH != 0;
    let throttle_neutral = flags & RADIO_CHANNELS_THROTTLE_NEUTRAL != 0;
    let steer_centered = flags & RADIO_CHANNELS_STEER_CENTERED != 0;
    if !present {
        // The map stays valid, but a gate bit, an axis or a raw channel without
        // a sample would be a receiver state the Pico cannot produce.
        let age = u16::from_le_bytes([payload[1], payload[2]]);
        if flags != 0
            || age != AGE_NONE
            || payload[3..7].iter().any(|&byte| byte != 0)
            || payload[16..48].iter().any(|&byte| byte != 0)
        {
            return Err(CoreError::OutOfRange);
        }
        return Ok(RadioChannels {
            present: false,
            arm_high: false,
            throttle_neutral: false,
            steer_centered: false,
            age_ms: u32::from(AGE_NONE),
            steer: 0.0,
            throttle: 0.0,
            steer_channel,
            throttle_channel,
            arm_channel,
            center,
            half_span,
            arm_threshold,
            channels: [0u16; CRSF_CHANNEL_COUNT],
            last_rx_age_ms,
            crc_errors,
            uart_errors,
        });
    }

    let age = u16::from_le_bytes([payload[1], payload[2]]);
    if age == AGE_NONE {
        return Err(CoreError::OutOfRange);
    }
    let steer = i16::from_le_bytes([payload[3], payload[4]]);
    let throttle = i16::from_le_bytes([payload[5], payload[6]]);
    let limit = COMMAND_SCALE as i16;
    let axis = |raw: i16| -> Result<f32, CoreError> {
        if !(-limit..=limit).contains(&raw) {
            return Err(CoreError::OutOfRange);
        }
        Ok(f32::from(raw) / COMMAND_SCALE)
    };
    // Both axes are signed commands: the throttle centre is zero, so a
    // negative value is reverse, not an old firmware.
    Ok(RadioChannels {
        present: true,
        arm_high,
        throttle_neutral,
        steer_centered,
        age_ms: u32::from(age),
        steer: axis(steer)?,
        throttle: axis(throttle)?,
        steer_channel,
        throttle_channel,
        arm_channel,
        center,
        half_span,
        arm_threshold,
        channels,
        last_rx_age_ms,
        crc_errors,
        uart_errors,
    })
}

/// One zone in the forward ToF grid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TofZone {
    pub distance_mm: u16,
    pub status: u8,
}

/// Serializes the 64-zone array; serde's built-in array impls stop at 32.
pub fn serialize_tof_zones<S>(
    zones: &[TofZone; ZONES_8X8],
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: Serializer,
{
    serializer.collect_seq(zones.iter())
}

/// Decoded TOF payload: one 8×8 forward snapshot and the gate state the Pico
/// actually applied. `present` means a frame exists; `fresh` says whether it
/// is still inside the sensor timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TofFrame {
    pub present: bool,
    pub fresh: bool,
    pub blocked: bool,
    pub age_ms: Option<u16>,
    /// Closest valid masked zone; the gate ignores the floor rows.
    pub nearest_mm: Option<u16>,
    #[serde(serialize_with = "serialize_tof_zones")]
    pub zones: [TofZone; ZONES_8X8],
}

/// One chunk of a chunked 8×8 TOF frame. The header repeats on every chunk so
/// a lost or reordered chunk is detected by frame id and chunk index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TofGridChunk {
    pub frame_id: u8,
    pub chunk_index: u8,
    pub chunk_count: u8,
    pub present: bool,
    pub fresh: bool,
    pub blocked: bool,
    pub age_ms: Option<u16>,
    pub nearest_mm: Option<u16>,
    /// Zones carried by this chunk, in row-major order starting at
    /// `chunk_index * TOF_GRID_ZONES_PER_CHUNK`.
    pub zones: [TofZone; TOF_GRID_ZONES_PER_CHUNK],
}

struct TofHeader {
    present: bool,
    fresh: bool,
    blocked: bool,
    age_ms: Option<u16>,
    nearest_mm: Option<u16>,
}

fn parse_tof_header(payload: &[u8]) -> Result<TofHeader, CoreError> {
    if payload[0] & !(TOF_PRESENT | TOF_BLOCKED | TOF_FRESH) != 0 {
        return Err(CoreError::OutOfRange);
    }
    let present = payload[0] & TOF_PRESENT != 0;
    let fresh = payload[0] & TOF_FRESH != 0;
    let blocked = payload[0] & TOF_BLOCKED != 0;
    if !present && (fresh || blocked) {
        return Err(CoreError::OutOfRange);
    }
    let nearest = u16::from_le_bytes([payload[1], payload[2]]);
    let age = u16::from_le_bytes([payload[3], payload[4]]);
    Ok(TofHeader {
        present,
        fresh,
        blocked,
        age_ms: if present && age != AGE_NONE {
            Some(age)
        } else {
            None
        },
        nearest_mm: if present && nearest != AGE_NONE && nearest <= MAX_RANGE_MM {
            Some(nearest)
        } else {
            None
        },
    })
}

/// Decodes a legacy 4×4 TOF payload. Each 4×4 zone expands into its 2×2 block
/// of the 8×8 display grid so an older Pico image still renders sensibly.
pub fn decode_tof(payload: &[u8]) -> Result<TofFrame, CoreError> {
    if payload.len() != TOF_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let header = parse_tof_header(payload)?;
    let mut zones = [TofZone {
        distance_mm: 0,
        status: 0,
    }; ZONES_8X8];
    for index in 0..ZONES_4X4 {
        let offset = TOF_ZONE_OFFSET + index * TOF_ZONE_LEN;
        let zone = TofZone {
            distance_mm: u16::from_le_bytes([payload[offset], payload[offset + 1]]),
            status: payload[offset + 2],
        };
        if zone.distance_mm > MAX_RANGE_MM {
            return Err(CoreError::OutOfRange);
        }
        let row = index / 4;
        let column = index % 4;
        for (row_offset, column_offset) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            zones[(row * 2 + row_offset) * 8 + column * 2 + column_offset] = zone;
        }
    }
    Ok(TofFrame {
        present: header.present,
        fresh: header.fresh,
        blocked: header.blocked,
        age_ms: header.age_ms,
        nearest_mm: header.nearest_mm,
        zones,
    })
}

/// Decodes one chunk of the chunked 8×8 TOF frame. Reserved flag bits,
/// unknown chunk counts or indices and out-of-range distances are refused.
pub fn decode_tof_grid_chunk(payload: &[u8]) -> Result<TofGridChunk, CoreError> {
    if payload.len() != TOF_GRID_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let header = parse_tof_header(payload)?;
    let frame_id = payload[5];
    let chunk_index = payload[6];
    let chunk_count = payload[7];
    if chunk_count != TOF_GRID_CHUNKS || usize::from(chunk_index) >= usize::from(TOF_GRID_CHUNKS) {
        return Err(CoreError::OutOfRange);
    }
    let mut zones = [TofZone {
        distance_mm: 0,
        status: 0,
    }; TOF_GRID_ZONES_PER_CHUNK];
    let start = usize::from(chunk_index) * TOF_GRID_ZONES_PER_CHUNK;
    for (slot, zone) in zones.iter_mut().enumerate() {
        if start + slot >= ZONES_8X8 {
            break;
        }
        let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
        zone.distance_mm = u16::from_le_bytes([payload[offset], payload[offset + 1]]);
        zone.status = payload[offset + 2];
        if zone.distance_mm > MAX_RANGE_MM {
            return Err(CoreError::OutOfRange);
        }
    }
    Ok(TofGridChunk {
        frame_id,
        chunk_index,
        chunk_count,
        present: header.present,
        fresh: header.fresh,
        blocked: header.blocked,
        age_ms: header.age_ms,
        nearest_mm: header.nearest_mm,
        zones,
    })
}

/// Reassembles the five chunks of an 8×8 TOF frame. A new frame id discards
/// any incomplete previous frame, so one lost chunk only costs that frame.
#[derive(Clone, Debug)]
pub struct TofGridReassembler {
    frame_id: Option<u8>,
    mask: u8,
    present: bool,
    fresh: bool,
    blocked: bool,
    age_ms: Option<u16>,
    nearest_mm: Option<u16>,
    zones: [TofZone; ZONES_8X8],
}

impl Default for TofGridReassembler {
    fn default() -> Self {
        Self {
            frame_id: None,
            mask: 0,
            present: false,
            fresh: false,
            blocked: false,
            age_ms: None,
            nearest_mm: None,
            zones: [TofZone {
                distance_mm: 0,
                status: 0,
            }; ZONES_8X8],
        }
    }
}

impl TofGridReassembler {
    /// Adds one chunk. Returns the complete frame when every chunk of the
    /// current frame id has arrived.
    pub fn push(&mut self, chunk: TofGridChunk) -> Option<TofFrame> {
        let header_matches = self.frame_id == Some(chunk.frame_id)
            && self.present == chunk.present
            && self.fresh == chunk.fresh
            && self.blocked == chunk.blocked
            && self.age_ms == chunk.age_ms
            && self.nearest_mm == chunk.nearest_mm;
        if !header_matches {
            self.frame_id = Some(chunk.frame_id);
            self.mask = 0;
            self.present = chunk.present;
            self.fresh = chunk.fresh;
            self.blocked = chunk.blocked;
            self.age_ms = chunk.age_ms;
            self.nearest_mm = chunk.nearest_mm;
            self.zones.fill(TofZone {
                distance_mm: 0,
                status: 0,
            });
        }
        let bit = 1u8 << chunk.chunk_index;
        if self.mask & bit != 0 {
            return None;
        }
        let start = usize::from(chunk.chunk_index) * TOF_GRID_ZONES_PER_CHUNK;
        for (slot, zone) in chunk.zones.iter().enumerate() {
            let index = start + slot;
            if index >= ZONES_8X8 {
                break;
            }
            self.zones[index] = *zone;
        }
        self.mask |= bit;
        if self.mask != (1u8 << TOF_GRID_CHUNKS) - 1 {
            return None;
        }
        let frame = TofFrame {
            present: self.present,
            fresh: self.fresh,
            blocked: self.blocked,
            age_ms: self.age_ms,
            nearest_mm: self.nearest_mm,
            zones: self.zones,
        };
        self.frame_id = None;
        self.mask = 0;
        Some(frame)
    }
}

/// Maps a wire fault index to its stable label. The order is `FaultCode` in
/// `xbot_core::state`; unknown values stay `None` instead of inventing a name.
pub fn fault_name(index: u8) -> Option<&'static str> {
    match index {
        0 => Some("imu_timeout"),
        1 => Some("mainboard_link_lost"),
        2 => Some("tilt_cutoff"),
        3 => Some("watchdog_bite"),
        4 => Some("battery_critical"),
        5 => Some("radio_failsafe"),
        // Index 6 stays reserved so `crc_failure` keeps wire index 7.
        7 => Some("crc_failure"),
        _ => None,
    }
}

/// Maps the mainboard `statusCode` byte from `status_code_mcb_t` to a label.
/// The enum is part of the pinned STM32 tree, not a XBOT invention; zero is
/// "no error" and unknown values stay `None` so an unexpected code is visible.
pub fn mainboard_status_label(index: u8) -> Option<&'static str> {
    match index {
        1 => Some("battery low"),
        2 => Some("over temperature"),
        3 => Some("hall L"),
        4 => Some("hall R"),
        5 => Some("inactivity"),
        _ => None,
    }
}

fn compass_point_of(heading_deg: f32) -> &'static str {
    const POINTS: [&str; 8] = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    let index = ((heading_deg + 22.5) / 45.0) as usize % POINTS.len();
    POINTS[index]
}

/// Decodes the two wheel position counters into forward-positive ticks.
///
/// The right controller is mounted mirrored, so its raw counter decreases
/// while rolling forward. Normalize it here, at the protocol boundary, so
/// odometry, recordings and the dashboard all see the same sign convention.
fn decode_wheel_positions(right: [u8; 4], left: [u8; 4]) -> (i32, i32) {
    (
        i32::from_le_bytes(right).wrapping_neg(),
        i32::from_le_bytes(left),
    )
}

/// Decodes a DETAIL payload. The age sentinel becomes `None` so a missing
/// sensor cannot be mistaken for a healthy zero.
pub fn decode_detail(payload: &[u8]) -> Result<Detail, CoreError> {
    if payload.len() != DETAIL_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let heading_deg = f32::from(u16::from_le_bytes([payload[0], payload[1]])) / 100.0;
    if heading_deg >= 360.0 {
        return Err(CoreError::OutOfRange);
    }
    let gyro = |bytes: [u8; 2]| f32::from(i16::from_le_bytes(bytes)) / 1000.0;
    let age = |bytes: [u8; 2]| {
        let raw = u16::from_le_bytes(bytes);
        (raw != AGE_NONE).then_some(u32::from(raw))
    };
    let (pos_r, pos_l) = decode_wheel_positions(
        [payload[14], payload[15], payload[16], payload[17]],
        [payload[18], payload[19], payload[20], payload[21]],
    );
    Ok(Detail {
        heading_deg,
        gyro_x_deg_s: gyro([payload[2], payload[3]]).to_degrees(),
        gyro_y_deg_s: gyro([payload[4], payload[5]]).to_degrees(),
        gyro_z_deg_s: gyro([payload[6], payload[7]]).to_degrees(),
        imu_temp_c: f32::from(i16::from_le_bytes([payload[8], payload[9]])) / 100.0,
        imu_age_ms: age([payload[10], payload[11]]),
        mainboard_age_ms: age([payload[12], payload[13]]),
        pos_r,
        pos_l,
        current_r_a: f32::from(i16::from_le_bytes([payload[22], payload[23]])) / 100.0,
        current_l_a: f32::from(i16::from_le_bytes([payload[24], payload[25]])) / 100.0,
        board_temp_c: f32::from(i16::from_le_bytes([payload[26], payload[27]])) / 10.0,
        status_code: payload[28],
        mainboard_status: mainboard_status_label(payload[28]),
        compass_point: compass_point_of(heading_deg),
        charging: payload[29] != 0,
        last_fault: fault_name(payload[30]),
        imu_timeout_count: u32::from_le_bytes([payload[31], payload[32], payload[33], payload[34]]),
        mainboard_link_lost_count: u32::from_le_bytes([
            payload[35],
            payload[36],
            payload[37],
            payload[38],
        ]),
        crc_failure_count: u32::from_le_bytes([payload[39], payload[40], payload[41], payload[42]]),
        radio_failsafe_count: u32::from_le_bytes([
            payload[43],
            payload[44],
            payload[45],
            payload[46],
        ]),
    })
}

/// Decodes a MOTION payload. Contradictory flags, unknown state, authority or
/// profile identifiers, out-of-range commands, hold outside `BALANCE` and
/// non-zero absent-sensor fields are rejected rather than read as live data.
pub fn decode_motion(payload: &[u8]) -> Result<Motion, CoreError> {
    if payload.len() != MOTION_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let flags = payload[0];
    if flags
        & !(MOTION_IMU_PRESENT
            | MOTION_FEEDBACK_PRESENT
            | MOTION_IMU_FRESH
            | MOTION_FEEDBACK_FRESH
            | MOTION_TOF_FRESH
            | MOTION_TOF_BLOCKED
            | MOTION_HOLD_ACTIVE)
        != 0
    {
        return Err(CoreError::OutOfRange);
    }
    let imu_present = flags & MOTION_IMU_PRESENT != 0;
    let feedback_present = flags & MOTION_FEEDBACK_PRESENT != 0;
    let imu_fresh = flags & MOTION_IMU_FRESH != 0;
    let feedback_fresh = flags & MOTION_FEEDBACK_FRESH != 0;
    let tof_fresh = flags & MOTION_TOF_FRESH != 0;
    let tof_blocked = flags & MOTION_TOF_BLOCKED != 0;
    let hold_active = flags & MOTION_HOLD_ACTIVE != 0;
    if (imu_fresh && !imu_present)
        || (feedback_fresh && !feedback_present)
        || (tof_blocked && !tof_fresh)
    {
        return Err(CoreError::OutOfRange);
    }
    let state = payload[1];
    if State::from_tag(state).is_none() {
        return Err(CoreError::OutOfRange);
    }
    if hold_active && state != State::Balance.tag() {
        return Err(CoreError::OutOfRange);
    }
    let authority = payload[2];
    if authority & !(AUTHORITY_CONSOLE | AUTHORITY_RADIO | AUTHORITY_MISSION) != 0 {
        return Err(CoreError::OutOfRange);
    }
    let profile = payload[3];
    if profile > PROFILE_MAX {
        return Err(CoreError::OutOfRange);
    }
    if !imu_present && payload[4..14].iter().any(|&byte| byte != 0) {
        return Err(CoreError::OutOfRange);
    }
    if !feedback_present
        && (payload[14..24].iter().any(|&byte| byte != 0)
            || payload[44..53].iter().any(|&byte| byte != 0))
    {
        return Err(CoreError::OutOfRange);
    }
    let throttle_raw = i16::from_le_bytes([payload[26], payload[27]]);
    let steer_raw = i16::from_le_bytes([payload[28], payload[29]]);
    let limit = COMMAND_SCALE as i16;
    if !(-limit..=limit).contains(&throttle_raw) || !(-limit..=limit).contains(&steer_raw) {
        return Err(CoreError::OutOfRange);
    }
    let tof_raw = u16::from_le_bytes([payload[24], payload[25]]);
    let (pos_r, pos_l) = decode_wheel_positions(
        [payload[44], payload[45], payload[46], payload[47]],
        [payload[48], payload[49], payload[50], payload[51]],
    );
    Ok(Motion {
        imu_present,
        imu_fresh,
        feedback_present,
        feedback_fresh,
        tof_fresh,
        tof_blocked,
        hold_active,
        state,
        authority,
        profile,
        pitch_deg: f32::from(i16::from_le_bytes([payload[4], payload[5]])) / 100.0,
        roll_deg: f32::from(i16::from_le_bytes([payload[6], payload[7]])) / 100.0,
        pitch_rate_mrad_s: i16::from_le_bytes([payload[8], payload[9]]),
        roll_rate_mrad_s: i16::from_le_bytes([payload[10], payload[11]]),
        yaw_rate_mrad_s: i16::from_le_bytes([payload[12], payload[13]]),
        speed_r_rpm: i16::from_le_bytes([payload[14], payload[15]]),
        speed_l_rpm: i16::from_le_bytes([payload[16], payload[17]]),
        current_r_a: f32::from(i16::from_le_bytes([payload[18], payload[19]])) / 100.0,
        current_l_a: f32::from(i16::from_le_bytes([payload[20], payload[21]])) / 100.0,
        battery_v: f32::from(i16::from_le_bytes([payload[22], payload[23]])) / 100.0,
        tof_distance_mm: (tof_raw != MOTION_TOF_NONE).then_some(tof_raw),
        throttle: f32::from(throttle_raw) / COMMAND_SCALE,
        steer: f32::from(steer_raw) / COMMAND_SCALE,
        reference_tilt_deg: f32::from(i16::from_le_bytes([payload[30], payload[31]])) / 100.0,
        angle_integral: i16::from_le_bytes([payload[32], payload[33]]),
        common: i16::from_le_bytes([payload[34], payload[35]]),
        differential: i16::from_le_bytes([payload[36], payload[37]]),
        wheel_left: i16::from_le_bytes([payload[38], payload[39]]),
        wheel_right: i16::from_le_bytes([payload[40], payload[41]]),
        hold_offset_deg: f32::from(i16::from_le_bytes([payload[42], payload[43]])) / 100.0,
        pos_r,
        pos_l,
        status_code: payload[52],
    })
}

/// Decodes a HOLD_STATUS payload strictly: unknown flags, contradictory
/// active/frozen/at-bound combinations, active flags outside `BALANCE` and an
/// offset larger than the configured limit are rejected.
pub fn decode_hold_status(payload: &[u8]) -> Result<HoldStatus, CoreError> {
    if payload.len() != HOLD_STATUS_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let flags = payload[0];
    if flags & !HOLD_STATUS_FLAGS_MAX != 0 {
        return Err(CoreError::OutOfRange);
    }
    let active = flags & HOLD_STATUS_ACTIVE != 0;
    let frozen = flags & HOLD_STATUS_FROZEN != 0;
    let at_bound = flags & HOLD_STATUS_AT_BOUND != 0;
    if (at_bound && !frozen) || (active && frozen && !at_bound) {
        return Err(CoreError::OutOfRange);
    }
    let state = payload[1];
    if State::from_tag(state).is_none() {
        return Err(CoreError::OutOfRange);
    }
    let offset_deg = f32::from(i16::from_le_bytes([payload[2], payload[3]])) / 100.0;
    let limit_raw = u16::from_le_bytes([payload[4], payload[5]]);
    if limit_raw == 0 {
        return Err(CoreError::OutOfRange);
    }
    let limit_deg = f32::from(limit_raw) / 100.0;
    if offset_deg.abs() > limit_deg + 1e-4 {
        return Err(CoreError::OutOfRange);
    }
    if state != State::Balance.tag() && (active || frozen || at_bound || offset_deg != 0.0) {
        return Err(CoreError::OutOfRange);
    }
    Ok(HoldStatus {
        active,
        frozen,
        at_bound,
        state,
        offset_deg,
        limit_deg,
        rollback_count: u32::from_le_bytes([payload[6], payload[7], payload[8], payload[9]]),
    })
}

/// Encodes a SETPOINT frame. `arm` sets the level-triggered arm heartbeat flag;
/// `disarm` is the explicit stop edge and must never be combined with `arm`.
pub fn encode_setpoint(
    sequence: u16,
    timestamp_us: u32,
    throttle: f32,
    steer: f32,
    arm: bool,
    disarm: bool,
    output: &mut [u8],
) -> Result<usize, CoreError> {
    if arm && disarm {
        return Err(CoreError::OutOfRange);
    }
    let throttle = quantise(throttle)?;
    let steer = quantise(steer)?;
    let payload = [throttle.to_le_bytes(), steer.to_le_bytes()].concat();
    let flags = if arm {
        MISSION_FLAG_ARM
    } else if disarm {
        MISSION_FLAG_DISARM
    } else {
        0
    };
    let header = MissionHeader {
        version: MISSION_VERSION,
        kind: TYPE_SETPOINT,
        flags,
        seq: sequence,
        timestamp_us,
    };
    encode_mission(&header, &payload, output)
}

/// Decodes a TELEMETRY payload. Unknown state or rejection values are rejected
/// instead of being displayed as a plausible but wrong state.
pub fn decode_telemetry(payload: &[u8]) -> Result<Telemetry, CoreError> {
    if payload.len() != TELEMETRY_PAYLOAD_LEN {
        return Err(CoreError::InvalidLength);
    }
    let state = payload[0];
    if State::from_tag(state).is_none() {
        return Err(CoreError::OutOfRange);
    }
    let pitch_deg = f32::from(i16::from_le_bytes([payload[1], payload[2]])) / 100.0;
    let roll_deg = f32::from(i16::from_le_bytes([payload[3], payload[4]])) / 100.0;
    let speed_r_rpm = i16::from_le_bytes([payload[5], payload[6]]);
    let speed_l_rpm = i16::from_le_bytes([payload[7], payload[8]]);
    let battery_v = f32::from(i16::from_le_bytes([payload[9], payload[10]])) / 100.0;
    let faults = u32::from_le_bytes([payload[11], payload[12], payload[13], payload[14]]);
    let authority = payload[15];
    if authority & !(AUTHORITY_CONSOLE | AUTHORITY_RADIO | AUTHORITY_MISSION) != 0 {
        return Err(CoreError::OutOfRange);
    }
    let rejection = payload[16];
    if rejection != 0 && rejection_label(rejection).is_none() {
        return Err(CoreError::OutOfRange);
    }
    Ok(Telemetry {
        state,
        pitch_deg,
        roll_deg,
        speed_r_rpm,
        speed_l_rpm,
        battery_v,
        faults,
        authority,
        rejection,
    })
}

pub fn state_name(tag: u8) -> &'static str {
    match State::from_tag(tag) {
        Some(State::Boot) => "BOOT",
        Some(State::SelfTest) => "SELF_TEST",
        Some(State::Idle) => "IDLE",
        Some(State::Balance) => "BALANCE",
        Some(State::Damping) => "DAMPING",
        Some(State::Fault) => "FAULT",
        Some(State::Shutdown) => "SHUTDOWN",
        Some(State::EStop) => "E_STOP",
        None => "UNKNOWN",
    }
}

pub fn rejection_label(code: u8) -> Option<&'static str> {
    match code {
        0 => Some("none"),
        1 => Some("balance gains are absent"),
        2 => Some("equilibrium pitch is not recorded"),
        3 => Some("robot is not idle (press DISARM first)"),
        4 => Some("radio already armed"),
        5 => Some("operator consent required"),
        6 => Some("IMU data is stale"),
        7 => Some("mainboard data is stale"),
        8 => Some("tilt limit exceeded"),
        9 => Some("mission computer already armed"),
        10 => Some("console already armed"),
        11 => Some("sleep mode is active"),
        12 => Some("IMU calibration is incomplete"),
        13 => Some("chassis is still moving"),
        _ => None,
    }
}

fn quantise(value: f32) -> Result<i16, CoreError> {
    if !value.is_finite() {
        return Err(CoreError::NonFiniteValue);
    }
    if !(-1.0..=1.0).contains(&value) {
        return Err(CoreError::OutOfRange);
    }
    Ok((value * COMMAND_SCALE).round() as i16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setpoint_frame_matches_the_documented_golden_vector() {
        let mut output = [0u8; 128];
        let length = encode_setpoint(1, 0, 1.0, -0.25, false, false, &mut output).unwrap();
        assert_eq!(
            &output[..length],
            &[
                0x03, 0x02, 0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x07, 0xE8, 0x03, 0x06, 0xFF,
                0xD5, 0x22, 0x00
            ]
        );
    }

    #[test]
    fn arm_flag_is_the_only_bit_in_the_header() {
        let mut output = [0u8; 128];
        let length = encode_setpoint(2, 3, 0.0, 0.0, true, false, &mut output).unwrap();
        let mut decoded = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut decoded).unwrap();
        assert_eq!(frame.header.flags, MISSION_FLAG_ARM);
        assert_eq!(frame.header.version, MISSION_VERSION);
    }

    #[test]
    fn explicit_disarm_is_a_separate_flag() {
        let mut output = [0u8; 128];
        let length = encode_setpoint(4, 5, 0.0, 0.0, false, true, &mut output).unwrap();
        let mut decoded = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut decoded).unwrap();
        assert_eq!(frame.header.flags, MISSION_FLAG_DISARM);
        let length = encode_setpoint(6, 7, 0.0, 0.0, false, false, &mut output).unwrap();
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut decoded).unwrap();
        assert_eq!(frame.header.flags, 0);
    }

    #[test]
    fn arm_and_disarm_together_are_rejected() {
        let mut output = [0u8; 128];
        assert_eq!(
            encode_setpoint(1, 0, 0.0, 0.0, true, true, &mut output),
            Err(CoreError::OutOfRange)
        );
    }

    fn motion_golden() -> [u8; MOTION_PAYLOAD_LEN] {
        [
            0x5F, 0x03, 0x04, 0x01, 0x7D, 0x00, 0xCE, 0xFF, 0x78, 0x00, 0xDE, 0xFF, 0x00, 0x00,
            0x0C, 0x00, 0xF9, 0xFF, 0x06, 0xFF, 0x90, 0x01, 0x68, 0x10, 0xD2, 0x04, 0xE8, 0x03,
            0x06, 0xFF, 0xFA, 0x00, 0x7D, 0x00, 0x06, 0xFF, 0x64, 0x00, 0x6A, 0xFF, 0xA2, 0xFE,
            0xB5, 0xFF, 0xC0, 0x1D, 0xFE, 0xFF, 0xF1, 0xFB, 0x09, 0x00, 0x03,
        ]
    }

    #[test]
    fn motion_decodes_the_documented_golden_vector() {
        let motion = decode_motion(&motion_golden()).unwrap();
        assert!(motion.imu_present && motion.imu_fresh);
        assert!(motion.feedback_present && motion.feedback_fresh);
        assert!(motion.tof_fresh && !motion.tof_blocked && motion.hold_active);
        assert_eq!(motion.state_name(), "BALANCE");
        assert_eq!(motion.authority, AUTHORITY_MISSION);
        assert_eq!(motion.profile, PROFILE_SPEED_CASCADE);
        assert_eq!(motion.pitch_deg, 1.25);
        assert_eq!(motion.roll_deg, -0.5);
        assert_eq!(motion.pitch_rate_mrad_s, 120);
        assert_eq!(motion.roll_rate_mrad_s, -34);
        assert_eq!(motion.yaw_rate_mrad_s, 0);
        assert_eq!(motion.speed_r_rpm, 12);
        assert_eq!(motion.speed_l_rpm, -7);
        assert_eq!(motion.current_r_a, -2.5);
        assert_eq!(motion.current_l_a, 4.0);
        assert_eq!(motion.battery_v, 42.0);
        assert_eq!(motion.tof_distance_mm, Some(1234));
        assert_eq!(motion.throttle, 1.0);
        assert_eq!(motion.steer, -0.25);
        assert_eq!(motion.reference_tilt_deg, 2.5);
        assert_eq!(motion.angle_integral, 125);
        assert_eq!(motion.common, -250);
        assert_eq!(motion.differential, 100);
        assert_eq!(motion.wheel_left, -150);
        assert_eq!(motion.wheel_right, -350);
        assert_eq!(motion.hold_offset_deg, -0.75);
        assert_eq!(motion.pos_r, 123_456);
        assert_eq!(motion.pos_l, 654_321);
        assert_eq!(motion.status_code, 3);
    }

    #[test]
    fn motion_sentinel_and_absent_sensors_decode_as_zero() {
        let mut payload = [0u8; MOTION_PAYLOAD_LEN];
        payload[0] = MOTION_HOLD_ACTIVE;
        payload[1] = State::Balance.tag();
        payload[3] = PROFILE_SPEED_CASCADE;
        payload[24..26].copy_from_slice(&MOTION_TOF_NONE.to_le_bytes());
        let motion = decode_motion(&payload).unwrap();
        assert!(!motion.imu_present && !motion.feedback_present);
        assert_eq!(motion.tof_distance_mm, None);
        assert!(motion.hold_active);
        assert_eq!(motion.pos_r, 0);
        assert_eq!(motion.status_code, 0);
    }

    #[test]
    fn motion_rejects_malformed_payloads() {
        assert_eq!(
            decode_motion(&motion_golden()[..MOTION_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = motion_golden();
        payload[0] |= 0x80;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        // Fresh without present, blocked without fresh.
        let mut payload = motion_golden();
        payload[0] &= !MOTION_IMU_PRESENT;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
        let mut payload = motion_golden();
        payload[0] = MOTION_TOF_BLOCKED;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        // Unknown state, authority and profile.
        let mut payload = motion_golden();
        payload[1] = 8;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
        let mut payload = motion_golden();
        payload[2] = 0x08;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
        let mut payload = motion_golden();
        payload[3] = PROFILE_MAX + 1;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        // Hold outside BALANCE.
        let mut payload = motion_golden();
        payload[1] = State::Idle.tag();
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        // Commands beyond +/-1000.
        let mut payload = motion_golden();
        payload[26..28].copy_from_slice(&1001i16.to_le_bytes());
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
        let mut payload = motion_golden();
        payload[28..30].copy_from_slice(&(-1001i16).to_le_bytes());
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        // Non-zero absent IMU or feedback blocks.
        let mut payload = motion_golden();
        payload[0] &= !(MOTION_IMU_PRESENT | MOTION_IMU_FRESH);
        payload[4..14].fill(0);
        assert!(decode_motion(&payload).is_ok());
        payload[8] = 1;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));

        let mut payload = motion_golden();
        payload[0] &= !(MOTION_FEEDBACK_PRESENT | MOTION_FEEDBACK_FRESH);
        payload[14..24].fill(0);
        payload[44..53].fill(0);
        assert!(decode_motion(&payload).is_ok());
        payload[52] = 1;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
        payload[52] = 0;
        payload[14] = 1;
        assert_eq!(decode_motion(&payload), Err(CoreError::OutOfRange));
    }

    fn hold_status_golden() -> [u8; HOLD_STATUS_PAYLOAD_LEN] {
        [0x07, 0x03, 0xD4, 0xFE, 0x2C, 0x01, 0x02, 0x00, 0x00, 0x00]
    }

    #[test]
    fn hold_status_decodes_the_documented_golden_vector() {
        let status = decode_hold_status(&hold_status_golden()).unwrap();
        assert!(status.active && status.frozen && status.at_bound);
        assert_eq!(status.state_name(), "BALANCE");
        assert_eq!(status.offset_deg, -3.0);
        assert_eq!(status.limit_deg, 3.0);
        assert_eq!(status.rollback_count, 2);
    }

    #[test]
    fn hold_status_rejects_malformed_payloads() {
        assert_eq!(
            decode_hold_status(&hold_status_golden()[..HOLD_STATUS_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = hold_status_golden();
        payload[0] |= 0x80;
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));

        // Bound requires frozen, and active+frozen is only valid at the bound.
        let mut payload = hold_status_golden();
        payload[0] = HOLD_STATUS_AT_BOUND;
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));
        let mut payload = hold_status_golden();
        payload[0] = HOLD_STATUS_ACTIVE | HOLD_STATUS_FROZEN;
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));

        // Unknown state, zero limit, offset beyond limit and flags outside BALANCE.
        let mut payload = hold_status_golden();
        payload[1] = 8;
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));
        let mut payload = hold_status_golden();
        payload[4..6].fill(0);
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));
        let mut payload = hold_status_golden();
        payload[2..4].copy_from_slice(&(-301i16).to_le_bytes());
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));
        let mut payload = hold_status_golden();
        payload[1] = State::Idle.tag();
        assert_eq!(decode_hold_status(&payload), Err(CoreError::OutOfRange));
    }

    #[test]
    fn telemetry_decodes_every_field() {
        let payload = [
            3, 0x7D, 0x00, 0xCE, 0xFF, 0x0C, 0x00, 0xF9, 0xFF, 0x68, 0x10, 0x09, 0x00, 0x00, 0x00,
            0x04, 0x00,
        ];
        let telemetry = decode_telemetry(&payload).unwrap();
        assert_eq!(telemetry.state_name(), "BALANCE");
        assert_eq!(telemetry.pitch_deg, 1.25);
        assert_eq!(telemetry.roll_deg, -0.5);
        assert_eq!(telemetry.speed_r_rpm, 12);
        assert_eq!(telemetry.speed_l_rpm, -7);
        assert_eq!(telemetry.battery_v, 42.0);
        assert_eq!(telemetry.faults, 9);
        assert!(telemetry.mission_armed());
        assert_eq!(telemetry.rejection_label(), Some("none"));
    }

    #[test]
    fn arm_rejections_name_calibration_and_motion() {
        assert_eq!(rejection_label(12), Some("IMU calibration is incomplete"));
        assert_eq!(rejection_label(13), Some("chassis is still moving"));
        assert_eq!(rejection_label(14), None);
    }

    #[test]
    fn bad_telemetry_is_rejected_instead_of_guessed() {
        assert_eq!(decode_telemetry(&[0u8; 16]), Err(CoreError::InvalidLength));
        let mut payload = [0u8; TELEMETRY_PAYLOAD_LEN];
        payload[0] = 99;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
        payload[0] = 2;
        payload[15] = 0x80;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
        payload[15] = 0;
        payload[16] = 200;
        assert_eq!(decode_telemetry(&payload), Err(CoreError::OutOfRange));
    }

    #[test]
    fn out_of_range_setpoints_are_rejected() {
        let mut output = [0u8; 128];
        assert_eq!(
            encode_setpoint(0, 0, 1.1, 0.0, false, false, &mut output),
            Err(CoreError::OutOfRange)
        );
        assert_eq!(
            encode_setpoint(0, 0, 0.0, f32::NAN, false, false, &mut output),
            Err(CoreError::NonFiniteValue)
        );
    }

    fn detail_payload() -> [u8; DETAIL_PAYLOAD_LEN] {
        let mut payload = [0u8; DETAIL_PAYLOAD_LEN];
        payload[0..2].copy_from_slice(&35_950u16.to_le_bytes());
        payload[2..4].copy_from_slice(&1200i16.to_le_bytes());
        payload[4..6].copy_from_slice(&(-340i16).to_le_bytes());
        payload[6..8].copy_from_slice(&0i16.to_le_bytes());
        payload[8..10].copy_from_slice(&2450i16.to_le_bytes());
        payload[10..12].copy_from_slice(&18u16.to_le_bytes());
        payload[12..14].copy_from_slice(&AGE_NONE.to_le_bytes());
        payload[14..18].copy_from_slice(&(-123_456i32).to_le_bytes());
        payload[18..22].copy_from_slice(&654_321i32.to_le_bytes());
        payload[22..24].copy_from_slice(&(-120i16).to_le_bytes());
        payload[24..26].copy_from_slice(&340i16.to_le_bytes());
        payload[26..28].copy_from_slice(&412i16.to_le_bytes());
        payload[28] = 3;
        payload[29] = 1;
        payload[30] = 4;
        payload[31..35].copy_from_slice(&17u32.to_le_bytes());
        payload[35..39].copy_from_slice(&2u32.to_le_bytes());
        payload[39..43].copy_from_slice(&340u32.to_le_bytes());
        payload[43..47].copy_from_slice(&0u32.to_le_bytes());
        payload
    }

    #[test]
    fn detail_decodes_every_field_and_the_age_sentinel() {
        let detail = decode_detail(&detail_payload()).unwrap();
        assert_eq!(detail.heading_deg, 359.5);
        assert!((detail.gyro_x_deg_s - 68.7549).abs() < 0.001);
        assert_eq!(detail.imu_temp_c, 24.5);
        assert_eq!(detail.imu_age_ms, Some(18));
        assert_eq!(detail.mainboard_age_ms, None);
        // The golden wire bytes carry raw posR = -123456 and posL = 654321;
        // the mirrored right controller is normalized at decode.
        assert_eq!(detail.pos_r, 123_456);
        assert_eq!(detail.pos_l, 654_321);
        assert_eq!(detail.current_r_a, -1.2);
        assert_eq!(detail.current_l_a, 3.4);
        assert_eq!(detail.board_temp_c, 41.2);
        assert_eq!(detail.status_code, 3);
        assert_eq!(detail.mainboard_status, Some("hall L"));
        assert_eq!(detail.compass_point, "N");
        assert!(detail.charging);
        assert_eq!(detail.last_fault, Some("battery_critical"));
        assert_eq!(
            detail.fault_counters(),
            [
                ("imu_timeout", 17),
                ("mainboard_link_lost", 2),
                ("crc_failure", 340),
                ("radio_failsafe", 0),
            ]
        );
        assert_eq!(detail.compass_point(), "N");
    }

    #[test]
    fn compass_points_round_to_the_nearest_eighth() {
        let mut payload = detail_payload();
        for (centi_deg, point) in [
            (0u16, "N"),
            (2_300, "NE"),
            (6_750, "E"),
            (18_000, "S"),
            (22_500, "SW"),
            (31_500, "NW"),
        ] {
            payload[0..2].copy_from_slice(&centi_deg.to_le_bytes());
            assert_eq!(decode_detail(&payload).unwrap().compass_point(), point);
        }
    }

    #[test]
    fn mainboard_status_codes_are_named_and_unknowns_stay_none() {
        let mut payload = detail_payload();
        payload[28] = 0;
        assert_eq!(decode_detail(&payload).unwrap().mainboard_status, None);
        for (index, label) in [
            (1, "battery low"),
            (2, "over temperature"),
            (3, "hall L"),
            (4, "hall R"),
            (5, "inactivity"),
        ] {
            payload[28] = index;
            assert_eq!(
                decode_detail(&payload).unwrap().mainboard_status,
                Some(label)
            );
        }
        payload[28] = 0xFF;
        assert_eq!(decode_detail(&payload).unwrap().mainboard_status, None);
    }

    #[test]
    fn unknown_and_absent_faults_stay_none() {
        let mut payload = detail_payload();
        payload[30] = 0xFF;
        assert_eq!(decode_detail(&payload).unwrap().last_fault, None);
        payload[30] = 42;
        assert_eq!(decode_detail(&payload).unwrap().last_fault, None);
        payload[30] = 6;
        assert_eq!(decode_detail(&payload).unwrap().last_fault, None);
        for (index, label) in fault_name_all() {
            payload[30] = index;
            assert_eq!(decode_detail(&payload).unwrap().last_fault, Some(label));
        }
    }

    fn fault_name_all() -> [(u8, &'static str); 7] {
        [
            (0, "imu_timeout"),
            (1, "mainboard_link_lost"),
            (2, "tilt_cutoff"),
            (3, "watchdog_bite"),
            (4, "battery_critical"),
            (5, "radio_failsafe"),
            (7, "crc_failure"),
        ]
    }

    #[test]
    fn bad_detail_is_rejected_instead_of_guessed() {
        assert_eq!(
            decode_detail(&[0u8; DETAIL_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = detail_payload();
        payload[0..2].copy_from_slice(&36_000u16.to_le_bytes());
        assert_eq!(decode_detail(&payload), Err(CoreError::OutOfRange));
    }

    fn radio_payload() -> [u8; RADIO_PAYLOAD_LEN] {
        let mut payload = [0u8; RADIO_PAYLOAD_LEN];
        payload[0..2].copy_from_slice(&(-72i16).to_le_bytes());
        payload[2] = 88;
        payload[3] = (-6i8) as u8;
        payload[4] = 1;
        payload[5] = 2;
        payload[6] = 3;
        payload[7..9].copy_from_slice(&250u16.to_le_bytes());
        payload[9] = RADIO_LINK_PRESENT;
        payload
    }

    #[test]
    fn radio_decodes_the_uplink_and_the_receiver_age() {
        let link = decode_radio(&radio_payload()).unwrap().unwrap();
        assert_eq!(link.rssi_dbm, -72);
        assert_eq!(link.lq, 88);
        assert_eq!(link.snr_db, -6);
        assert_eq!(link.active_antenna, 1);
        assert_eq!(link.rf_mode, 2);
        assert_eq!(link.tx_power, 3);
        assert_eq!(link.age_ms, 250);
    }

    #[test]
    fn absent_radio_is_not_decoded_as_zero_quality() {
        let mut payload = radio_payload();
        payload[9] = 0;
        assert_eq!(decode_radio(&payload), Ok(None));
    }

    #[test]
    fn bad_radio_samples_are_rejected() {
        assert_eq!(
            decode_radio(&[0u8; RADIO_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = radio_payload();
        payload[2] = 101;
        assert_eq!(decode_radio(&payload), Err(CoreError::OutOfRange));
        payload = radio_payload();
        payload[7..9].copy_from_slice(&AGE_NONE.to_le_bytes());
        assert_eq!(decode_radio(&payload), Err(CoreError::OutOfRange));
        payload = radio_payload();
        payload[4] = 2;
        assert_eq!(decode_radio(&payload), Err(CoreError::OutOfRange));
    }

    fn radio_channels_payload() -> [u8; RADIO_CHANNELS_PAYLOAD_LEN] {
        let mut payload = [0u8; RADIO_CHANNELS_PAYLOAD_LEN];
        payload[0] = RADIO_CHANNELS_PRESENT
            | RADIO_CHANNELS_ARM_HIGH
            | RADIO_CHANNELS_THROTTLE_NEUTRAL
            | RADIO_CHANNELS_STEER_CENTERED;
        payload[1..3].copy_from_slice(&42u16.to_le_bytes());
        payload[3..5].copy_from_slice(&250i16.to_le_bytes());
        payload[5..7].copy_from_slice(&500i16.to_le_bytes());
        payload[7] = 0;
        payload[8] = 1;
        payload[9] = 2;
        payload[10..12].copy_from_slice(&992u16.to_le_bytes());
        payload[12..14].copy_from_slice(&819u16.to_le_bytes());
        payload[14..16].copy_from_slice(&1500u16.to_le_bytes());
        for (index, value) in [1200u16, 1760, 1811].iter().enumerate() {
            let base = 16 + index * 2;
            payload[base..base + 2].copy_from_slice(&value.to_le_bytes());
        }
        payload[48..50].copy_from_slice(&1234u16.to_le_bytes());
        payload[50..52].copy_from_slice(&7u16.to_le_bytes());
        payload[52] = 2;
        payload
    }

    #[test]
    fn radio_channels_decode_the_monitor_and_the_map() {
        let channels = decode_radio_channels(&radio_channels_payload()).unwrap();
        assert!(channels.present);
        assert!(channels.arm_high);
        assert!(channels.throttle_neutral);
        assert!(channels.steer_centered);
        assert_eq!(channels.age_ms, 42);
        assert_eq!(channels.steer, 0.25);
        assert_eq!(channels.throttle, 0.5);
        assert_eq!(channels.steer_channel, 0);
        assert_eq!(channels.throttle_channel, 1);
        assert_eq!(channels.arm_channel, 2);
        assert_eq!(channels.center, 992);
        assert_eq!(channels.half_span, 819);
        assert_eq!(channels.arm_threshold, 1500);
        assert_eq!(&channels.channels[..3], &[1200, 1760, 1811]);
        assert_eq!(channels.last_rx_age_ms, Some(1234));
        assert_eq!(channels.crc_errors, 7);
        assert_eq!(channels.uart_errors, 2);
    }

    #[test]
    fn an_absent_channel_sample_keeps_the_compiled_map() {
        let mut payload = radio_channels_payload();
        payload[0] = 0;
        payload[1..3].copy_from_slice(&AGE_NONE.to_le_bytes());
        payload[3..7].fill(0);
        payload[16..48].fill(0);
        let channels = decode_radio_channels(&payload).unwrap();
        assert!(!channels.present);
        assert!(!channels.arm_high);
        assert!(!channels.throttle_neutral);
        assert!(!channels.steer_centered);
        assert_eq!((channels.steer_channel, channels.throttle_channel), (0, 1));
        assert_eq!(channels.arm_channel, 2);
        assert_eq!(channels.half_span, 819);
        // Diagnostics describe the UART, not the RC frame, so they survive.
        assert_eq!(channels.last_rx_age_ms, Some(1234));
        assert_eq!(channels.crc_errors, 7);
        assert_eq!(channels.uart_errors, 2);
    }

    #[test]
    fn bad_radio_channel_frames_are_rejected() {
        assert_eq!(
            decode_radio_channels(&[0u8; RADIO_CHANNELS_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = radio_channels_payload();
        payload[0] = 0x80;
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "reserved flag bits are rejected"
        );
        payload = radio_channels_payload();
        payload[8] = 0;
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "duplicate channel map"
        );
        payload = radio_channels_payload();
        payload[3..5].copy_from_slice(&1500i16.to_le_bytes());
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "axis beyond full scale"
        );
        payload = radio_channels_payload();
        payload[5..7].copy_from_slice(&(-1000i16).to_le_bytes());
        let reverse = decode_radio_channels(&payload).unwrap();
        assert_eq!(reverse.throttle, -1.0, "negative throttle is reverse");
        payload = radio_channels_payload();
        payload[1..3].copy_from_slice(&AGE_NONE.to_le_bytes());
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "present flag cannot coexist with no age"
        );
        payload = radio_channels_payload();
        payload[0] = RADIO_CHANNELS_ARM_HIGH | RADIO_CHANNELS_THROTTLE_NEUTRAL;
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "gate bits without a sample"
        );
        payload = radio_channels_payload();
        payload[0] = 0;
        payload[1..3].copy_from_slice(&AGE_NONE.to_le_bytes());
        payload[3..7].fill(0);
        payload[16..48].fill(0);
        payload[16] = 1;
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "raw channel without a sample"
        );
        payload[16] = 0;
        payload[1..3].fill(0);
        assert_eq!(
            decode_radio_channels(&payload),
            Err(CoreError::OutOfRange),
            "absent sample must carry the age sentinel"
        );
    }

    #[test]
    fn home_command_frame_carries_only_the_mode() {
        let mut output = [0u8; 128];
        let length = encode_home_command(9, 10, HomeMode::Auto, &mut output).unwrap();
        let mut decoded = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut decoded).unwrap();
        assert_eq!(frame.header.kind, TYPE_HOME_CMD);
        assert_eq!(frame.header.seq, 9);
        assert_eq!(frame.payload, &[HomeMode::Auto.code()]);
    }

    fn home_payload() -> [u8; HOME_PAYLOAD_LEN] {
        let mut payload = [0u8; HOME_PAYLOAD_LEN];
        payload[0] = HOME_TRIM_PRESENT;
        payload[1] = 2;
        payload[2] = 0;
        payload[3] = 100;
        payload[4] = HomeMode::Auto.code();
        payload[5..7].copy_from_slice(&(-140i16).to_le_bytes());
        payload
    }

    #[test]
    fn home_status_decodes_the_trim_and_labels() {
        let home = decode_home(&home_payload()).unwrap();
        assert_eq!(home.phase_label(), "applied");
        assert_eq!(home.reject_label(), "none");
        assert_eq!(home.mode_label(), "auto");
        assert_eq!(home.progress, 100);
        assert_eq!(home.trim_deg, Some(-1.4));
    }

    #[test]
    fn absent_home_trim_is_not_reported_as_zero() {
        let mut payload = home_payload();
        payload[0] = 0;
        payload[5..7].copy_from_slice(&0i16.to_le_bytes());
        assert_eq!(decode_home(&payload).unwrap().trim_deg, None);
    }

    #[test]
    fn bad_home_status_is_rejected_instead_of_guessed() {
        assert_eq!(
            decode_home(&[0u8; HOME_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = home_payload();
        payload[1] = 9;
        assert_eq!(decode_home(&payload), Err(CoreError::OutOfRange));
        payload = home_payload();
        payload[2] = 9;
        assert_eq!(decode_home(&payload), Err(CoreError::OutOfRange));
        payload = home_payload();
        payload[3] = 101;
        assert_eq!(decode_home(&payload), Err(CoreError::OutOfRange));
        payload = home_payload();
        payload[4] = 9;
        assert_eq!(decode_home(&payload), Err(CoreError::OutOfRange));
        payload = home_payload();
        payload[0] = 0x80;
        assert_eq!(decode_home(&payload), Err(CoreError::OutOfRange));
    }

    #[test]
    fn home_base_decodes_the_compiled_trim_and_absence() {
        let mut payload = [0u8; HOME_BASE_PAYLOAD_LEN];
        payload[0] = HOME_BASE_TRIM_PRESENT;
        payload[1..3].copy_from_slice(&(-140i16).to_le_bytes());
        assert_eq!(
            decode_home_base(&payload).unwrap().baseline_trim_deg,
            Some(-1.4)
        );

        payload = [0u8; HOME_BASE_PAYLOAD_LEN];
        assert_eq!(decode_home_base(&payload).unwrap().baseline_trim_deg, None);

        assert_eq!(
            decode_home_base(&[0u8; HOME_BASE_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        payload = [0u8; HOME_BASE_PAYLOAD_LEN];
        payload[0] = 0x80;
        assert_eq!(decode_home_base(&payload), Err(CoreError::OutOfRange));
    }

    fn tof_payload() -> [u8; TOF_PAYLOAD_LEN] {
        let mut payload = [0u8; TOF_PAYLOAD_LEN];
        payload[0] = TOF_PRESENT | TOF_FRESH | TOF_BLOCKED;
        payload[1..3].copy_from_slice(&321u16.to_le_bytes());
        payload[3..5].copy_from_slice(&67u16.to_le_bytes());
        for index in 0..ZONES_4X4 {
            let offset = TOF_ZONE_OFFSET + index * TOF_ZONE_LEN;
            payload[offset..offset + 2].copy_from_slice(&4000u16.to_le_bytes());
            payload[offset + 2] = 255;
        }
        payload[TOF_ZONE_OFFSET..TOF_ZONE_OFFSET + 2].copy_from_slice(&321u16.to_le_bytes());
        payload[TOF_ZONE_OFFSET + 2] = 5;
        payload
    }

    #[test]
    fn tof_decodes_the_grid_and_the_gate_decision() {
        let tof = decode_tof(&tof_payload()).unwrap();
        assert!(tof.present && tof.fresh && tof.blocked);
        assert_eq!(tof.age_ms, Some(67));
        assert_eq!(tof.nearest_mm, Some(321));
        assert_eq!(tof.zones[0].distance_mm, 321);
        assert_eq!(tof.zones[0].status, 5);
        assert!(matches!(tof.zones[0].status, 5 | 6 | 9));
        assert_eq!(tof.zones[63].distance_mm, 4000);
        assert!(!matches!(tof.zones[63].status, 5 | 6 | 9));
    }

    #[test]
    fn absent_tof_has_no_age_or_distance() {
        let mut payload = [0u8; TOF_PAYLOAD_LEN];
        payload[1..3].copy_from_slice(&u16::MAX.to_le_bytes());
        payload[3..5].copy_from_slice(&u16::MAX.to_le_bytes());
        let tof = decode_tof(&payload).unwrap();
        assert!(!tof.present && !tof.fresh && !tof.blocked);
        assert_eq!(tof.age_ms, None);
        assert_eq!(tof.nearest_mm, None);
    }

    #[test]
    fn tof_rejects_bad_lengths_flags_and_distances() {
        assert_eq!(
            decode_tof(&[0u8; TOF_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = tof_payload();
        payload[0] = 0x80;
        assert_eq!(decode_tof(&payload), Err(CoreError::OutOfRange));
        // Fresh or blocked without a present frame is contradictory.
        payload[0] = TOF_FRESH;
        assert_eq!(decode_tof(&payload), Err(CoreError::OutOfRange));
        let mut payload = tof_payload();
        payload[TOF_ZONE_OFFSET..TOF_ZONE_OFFSET + 2]
            .copy_from_slice(&(MAX_RANGE_MM + 1).to_le_bytes());
        assert_eq!(decode_tof(&payload), Err(CoreError::OutOfRange));
    }

    fn tof_grid_chunk_payload(frame_id: u8, chunk: u8) -> [u8; TOF_GRID_PAYLOAD_LEN] {
        let mut payload = [0u8; TOF_GRID_PAYLOAD_LEN];
        payload[0] = TOF_PRESENT | TOF_FRESH | TOF_BLOCKED;
        payload[1..3].copy_from_slice(&321u16.to_le_bytes());
        payload[3..5].copy_from_slice(&67u16.to_le_bytes());
        payload[5] = frame_id;
        payload[6] = chunk;
        payload[7] = TOF_GRID_CHUNKS;
        for slot in 0..TOF_GRID_ZONES_PER_CHUNK {
            let index = usize::from(chunk) * TOF_GRID_ZONES_PER_CHUNK + slot;
            if index >= ZONES_8X8 {
                break;
            }
            let offset = TOF_GRID_ZONE_OFFSET + slot * TOF_GRID_ZONE_LEN;
            let (distance, status): (u16, u8) = if index == 0 {
                (321, 5)
            } else if index == 63 {
                (1800, 9)
            } else {
                (4000, 255)
            };
            payload[offset..offset + 2].copy_from_slice(&distance.to_le_bytes());
            payload[offset + 2] = status;
        }
        payload
    }

    #[test]
    fn tof_grid_chunks_decode_and_reassemble_all_64_zones() {
        let first = decode_tof_grid_chunk(&tof_grid_chunk_payload(42, 0)).unwrap();
        assert_eq!(
            (first.frame_id, first.chunk_index, first.chunk_count),
            (42, 0, 5)
        );
        assert!(first.present && first.fresh && first.blocked);
        assert_eq!(first.age_ms, Some(67));
        assert_eq!(first.nearest_mm, Some(321));
        assert_eq!(first.zones[0].distance_mm, 321);
        assert_eq!(first.zones[0].status, 5);

        let last = decode_tof_grid_chunk(&tof_grid_chunk_payload(42, 4)).unwrap();
        assert_eq!(last.zones[3].distance_mm, 1800);
        assert_eq!(last.zones[3].status, 9);
        assert_eq!(last.zones[4].distance_mm, 0);

        let mut reassembler = TofGridReassembler::default();
        for chunk in 0..TOF_GRID_CHUNKS {
            let decoded = decode_tof_grid_chunk(&tof_grid_chunk_payload(42, chunk)).unwrap();
            let frame = reassembler.push(decoded);
            if chunk + 1 == TOF_GRID_CHUNKS {
                let frame = frame.expect("all five chunks complete the frame");
                assert!(frame.present && frame.fresh && frame.blocked);
                assert_eq!(frame.nearest_mm, Some(321));
                assert_eq!(frame.age_ms, Some(67));
                assert_eq!(frame.zones[0].distance_mm, 321);
                assert_eq!(frame.zones[0].status, 5);
                assert_eq!(frame.zones[63].distance_mm, 1800);
                assert_eq!(frame.zones[63].status, 9);
                assert_eq!(frame.zones[15].distance_mm, 4000);
                assert_eq!(frame.zones[15].status, 255);
            } else {
                assert!(frame.is_none(), "frame is incomplete after chunk {chunk}");
            }
        }
    }

    #[test]
    fn a_lost_tof_chunk_drops_only_that_frame() {
        let mut reassembler = TofGridReassembler::default();
        for chunk in [0u8, 1, 3, 4] {
            let decoded = decode_tof_grid_chunk(&tof_grid_chunk_payload(7, chunk)).unwrap();
            assert!(reassembler.push(decoded).is_none());
        }
        // The next frame id starts a fresh assembly instead of mixing grids.
        for chunk in 0..TOF_GRID_CHUNKS {
            let decoded = decode_tof_grid_chunk(&tof_grid_chunk_payload(8, chunk)).unwrap();
            let frame = reassembler.push(decoded);
            if chunk + 1 == TOF_GRID_CHUNKS {
                assert!(frame.is_some());
            } else {
                assert!(frame.is_none());
            }
        }
    }

    #[test]
    fn a_changed_header_restarts_the_partial_tof_frame() {
        let mut reassembler = TofGridReassembler::default();
        for chunk in [0u8, 1] {
            let decoded = decode_tof_grid_chunk(&tof_grid_chunk_payload(3, chunk)).unwrap();
            assert!(reassembler.push(decoded).is_none());
        }
        // A chunk with the same frame id but a different gate decision cannot
        // belong to the partial frame; start over rather than mixing headers.
        let changed_chunk = |chunk: u8| {
            let mut payload = tof_grid_chunk_payload(3, chunk);
            payload[0] = TOF_PRESENT | TOF_FRESH;
            decode_tof_grid_chunk(&payload).unwrap()
        };
        assert!(reassembler.push(changed_chunk(2)).is_none());
        for chunk in [3u8, 4, 0] {
            assert!(reassembler.push(changed_chunk(chunk)).is_none());
        }
        let frame = reassembler
            .push(changed_chunk(1))
            .expect("fresh assembly completes");
        assert!(!frame.blocked);
    }

    #[test]
    fn tof_grid_rejects_bad_chunks() {
        assert_eq!(
            decode_tof_grid_chunk(&[0u8; TOF_GRID_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        let mut payload = tof_grid_chunk_payload(1, 0);
        payload[0] = 0x80;
        assert_eq!(decode_tof_grid_chunk(&payload), Err(CoreError::OutOfRange));
        let mut payload = tof_grid_chunk_payload(1, 0);
        payload[0] = TOF_FRESH;
        assert_eq!(decode_tof_grid_chunk(&payload), Err(CoreError::OutOfRange));
        let mut payload = tof_grid_chunk_payload(1, 0);
        payload[7] = 4;
        assert_eq!(decode_tof_grid_chunk(&payload), Err(CoreError::OutOfRange));
        let mut payload = tof_grid_chunk_payload(1, 0);
        payload[6] = TOF_GRID_CHUNKS;
        assert_eq!(decode_tof_grid_chunk(&payload), Err(CoreError::OutOfRange));
        let mut payload = tof_grid_chunk_payload(1, 0);
        payload[TOF_GRID_ZONE_OFFSET..TOF_GRID_ZONE_OFFSET + 2]
            .copy_from_slice(&(MAX_RANGE_MM + 1).to_le_bytes());
        assert_eq!(decode_tof_grid_chunk(&payload), Err(CoreError::OutOfRange));
    }

    #[test]
    fn sleep_command_carries_one_mode_byte() {
        let mut output = [0u8; 128];
        let length = encode_sleep_command(7, 9, true, &mut output).unwrap();
        let encoded = &output[..length];
        let mut scratch = [0u8; 64];
        let decoded = xbot_core::protocol::decode_mission(encoded, &mut scratch).unwrap();
        assert_eq!(decoded.header.kind, TYPE_SLEEP_CMD);
        assert_eq!(decoded.header.seq, 7);
        assert_eq!(decoded.payload, &[1]);
    }

    #[test]
    fn sleep_status_is_one_flag_bit() {
        assert_eq!(decode_sleep(&[0]), Ok(false));
        assert_eq!(decode_sleep(&[SLEEP_STATE_ACTIVE]), Ok(true));
        assert_eq!(decode_sleep(&[0x80]), Err(CoreError::OutOfRange));
        assert_eq!(decode_sleep(&[]), Err(CoreError::InvalidLength));
    }

    #[test]
    fn imu_calibration_decodes_the_documented_golden_vector() {
        let calibration = decode_imu_calibration(&[0x03, 0x7C, 0xFA, 0x00])
            .unwrap()
            .expect("calibration status");
        assert_eq!(
            calibration,
            ImuCalibration {
                sys: 1,
                gyro: 3,
                accel: 3,
                mag: 0,
                profile_saved: true,
                profile_restored: false,
                age_ms: 250,
            }
        );

        let restored = decode_imu_calibration(&[0x07, 0x30, 0xFA, 0x00])
            .unwrap()
            .expect("restored profile status");
        assert_eq!(
            restored,
            ImuCalibration {
                sys: 0,
                gyro: 3,
                accel: 0,
                mag: 0,
                profile_saved: true,
                profile_restored: true,
                age_ms: 250,
            }
        );

        let partway = decode_imu_calibration(&[0x07, 0x34, 0xFA, 0x00])
            .unwrap()
            .expect("restored profile with live accel progress");
        assert_eq!(
            partway,
            ImuCalibration {
                sys: 0,
                gyro: 3,
                accel: 1,
                mag: 0,
                profile_saved: true,
                profile_restored: true,
                age_ms: 250,
            }
        );
    }

    #[test]
    fn imu_calibration_distinguishes_an_absent_read_from_level_zero() {
        assert_eq!(decode_imu_calibration(&[0x00, 0x00, 0xFF, 0xFF]), Ok(None));
        let pending = decode_imu_calibration(&[0x01, 0x00, 0x00, 0x00])
            .unwrap()
            .expect("a read exists even at level zero");
        assert_eq!(
            pending,
            ImuCalibration {
                sys: 0,
                gyro: 0,
                accel: 0,
                mag: 0,
                profile_saved: false,
                profile_restored: false,
                age_ms: 0,
            }
        );
    }

    #[test]
    fn imu_calibration_rejects_reserved_bits_and_contradictions() {
        assert_eq!(
            decode_imu_calibration(&[0u8; IMU_CALIBRATION_PAYLOAD_LEN - 1]),
            Err(CoreError::InvalidLength)
        );
        for payload in [
            [0x80, 0x3C, 0x00, 0x00], // reserved flag bit
            [0x00, 0x3C, 0xFF, 0xFF], // levels without a present read
            [0x00, 0x00, 0x00, 0x00], // absent without the age sentinel
            [0x01, 0x3C, 0xFF, 0xFF], // present without an age
            [0x03, 0x38, 0x00, 0x00], // saved profile before accel reaches 3
            [0x03, 0x30, 0x00, 0x00], // saved profile before gyro reaches 3 or restored
            [0x02, 0x00, 0x00, 0x00], // saved flag without present flag
            [0x05, 0x30, 0x00, 0x00], // restored flag without saved flag
            [0x07, 0x3C, 0x00, 0x00], // restored flag with live accel at 3
            [0x07, 0x20, 0x00, 0x00], // restored profile before gyro reaches 3
        ] {
            assert_eq!(
                decode_imu_calibration(&payload),
                Err(CoreError::OutOfRange),
                "{payload:02x?}"
            );
        }
    }

    #[test]
    fn bench_motor_frame_carries_quantised_axes() {
        let mut output = [0u8; 128];
        let length = encode_bench_motor_command(
            3,
            100,
            BenchMotorCommand::Apply {
                throttle: 0.5,
                steer: -0.25,
            },
            &mut output,
        )
        .unwrap();
        let mut scratch = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut scratch).unwrap();
        assert_eq!(frame.header.kind, TYPE_BENCH_MOTOR_CMD);
        assert_eq!(frame.header.version, MISSION_VERSION);
        assert_eq!(frame.payload, &[1, 0xF4, 0x01, 0x06, 0xFF]);
        assert_eq!(frame.payload.len(), BENCH_MOTOR_CMD_PAYLOAD_LEN);
        let off = encode_bench_motor_command(4, 100, BenchMotorCommand::Off, &mut output).unwrap();
        let frame = xbot_core::protocol::decode_mission(&output[..off], &mut scratch).unwrap();
        assert_eq!(frame.payload, &[0, 0, 0, 0, 0]);
        assert_eq!(
            encode_bench_motor_command(
                0,
                0,
                BenchMotorCommand::Apply {
                    throttle: 1.1,
                    steer: 0.0
                },
                &mut output
            ),
            Err(CoreError::OutOfRange)
        );
    }

    #[test]
    fn bench_tune_frame_carries_six_validated_gains() {
        let gains = BenchGains {
            tilt_kp: 0.012,
            tilt_ki: 0.06,
            tilt_kd: 0.0005,
            speed_kp: 0.01,
            speed_ki: 0.0,
            speed_kd: 0.0,
        };
        let mut output = [0u8; 128];
        let length =
            encode_bench_tune_command(7, 200, BenchTuneCommand::Apply(gains), &mut output).unwrap();
        let mut scratch = [0u8; 64];
        let frame = xbot_core::protocol::decode_mission(&output[..length], &mut scratch).unwrap();
        assert_eq!(frame.header.kind, TYPE_BENCH_TUNE_CMD);
        assert_eq!(frame.payload.len(), BENCH_TUNE_CMD_PAYLOAD_LEN);
        assert_eq!(frame.payload[0], BENCH_TUNE_APPLY);
        let values = gains.values();
        for (index, value) in values.iter().enumerate() {
            let offset = 1 + index * 4;
            assert_eq!(
                f32::from_le_bytes(frame.payload[offset..offset + 4].try_into().unwrap()),
                *value
            );
        }
        let off = encode_bench_tune_command(8, 200, BenchTuneCommand::Off, &mut output).unwrap();
        let frame = xbot_core::protocol::decode_mission(&output[..off], &mut scratch).unwrap();
        assert_eq!(frame.payload, &[0u8; BENCH_TUNE_CMD_PAYLOAD_LEN]);
        let bad = BenchGains {
            tilt_kp: 1.5,
            ..gains
        };
        assert_eq!(
            encode_bench_tune_command(9, 200, BenchTuneCommand::Apply(bad), &mut output),
            Err(CoreError::OutOfRange)
        );
        let nan = BenchGains {
            speed_kp: f32::NAN,
            ..gains
        };
        assert_eq!(
            encode_bench_tune_command(10, 200, BenchTuneCommand::Apply(nan), &mut output),
            Err(CoreError::NonFiniteValue)
        );
    }
}
