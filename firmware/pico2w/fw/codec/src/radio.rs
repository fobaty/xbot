//! CRSF channel decoding and the RC transmitter authority gate.
//!
//! Channel assignment is owned by `docs/protocol.md`. The three decoded indices
//! come from `[radio]` in `robot.toml` and are validated here, so re-assigning a
//! function needs no source edit.

use xbot_core::error::CoreError;
use xbot_core::protocol::{
    crsf_frame_valid, normalise_channel, unpack_crsf_channels, CRSF_CHANNEL_COUNT,
    CRSF_LINK_STAT_PAYLOAD_LEN, CRSF_LINK_STAT_TYPE,
};
use xbot_core::units::checked;

/// CRSF endpoints and channel assignment, all measured after binding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelMap {
    /// Zero-based CRSF slot carrying steering (0 = CH1).
    pub steer_channel: usize,
    /// Zero-based CRSF slot carrying throttle.
    pub throttle_channel: usize,
    /// Zero-based CRSF slot carrying the arm switch.
    pub arm_channel: usize,
    pub center: u16,
    pub half_span: u16,
    pub arm_threshold: u16,
    /// Raw units either side of centre that still count as neutral for the arm
    /// interlock.
    pub arm_stick_window: u16,
    pub deadband: f32,
}

impl ChannelMap {
    pub fn validate(&self) -> Result<(), CoreError> {
        if self.half_span == 0
            || self.center >= self.arm_threshold
            || self.center < self.half_span
            || u32::from(self.center) + u32::from(self.half_span) > 2047
        {
            return Err(CoreError::InvalidConfiguration);
        }
        if self.arm_stick_window == 0
            || u32::from(self.arm_stick_window) >= 2 * u32::from(self.half_span)
        {
            return Err(CoreError::InvalidConfiguration);
        }
        if !self.deadband.is_finite() || !(0.0..=1.0).contains(&self.deadband) {
            return Err(CoreError::InvalidConfiguration);
        }
        let indices = [self.steer_channel, self.throttle_channel, self.arm_channel];
        if indices.iter().any(|&index| index >= CRSF_CHANNEL_COUNT) {
            return Err(CoreError::InvalidConfiguration);
        }
        if self.steer_channel == self.throttle_channel
            || self.steer_channel == self.arm_channel
            || self.throttle_channel == self.arm_channel
        {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(())
    }
}

/// Latest radio intent. Only the transmitter can raise `arm_request`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadioInput {
    pub steer: f32,
    /// Signed speed axis on the same stick: the centre is zero, up is forward
    /// and down is reverse, so releasing the sprung stick always stops.
    pub throttle: f32,
    /// Raw arm switch level, not the gated request.
    pub arm_request: bool,
    /// Throttle raw value inside the neutral window from `arm_stick_window`.
    pub throttle_neutral: bool,
    /// Steering stick inside the deadband, so arming does not add a turn.
    pub steer_centered: bool,
    /// Raw 11-bit channel values. Retained so the console monitor can show the
    /// values that `[radio]` endpoints and the arm threshold are measured from.
    pub channels: [u16; CRSF_CHANNEL_COUNT],
}

/// Edge-gated arm switch.
///
/// A held switch must not re-arm after a fault, a console disarm or a link
/// loss. The latch starts with the switch assumed high, so the first arm needs
/// an observed low sample; `require_release` forces the same release window
/// after an event that dropped radio authority.
///
/// Arming also needs the sticks in the launch position: throttle neutral and
/// steering centred, i.e. the right stick released. A refused edge consumes the
/// edge, so the operator must release and raise the switch again instead of
/// arming as soon as the sticks come back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArmLatch {
    switch_high: bool,
    armed: bool,
    awaiting_release: bool,
}

impl ArmLatch {
    pub const fn new() -> Self {
        Self {
            switch_high: true,
            armed: false,
            awaiting_release: false,
        }
    }

    pub const fn armed(&self) -> bool {
        self.armed
    }

    /// True while a release is required; the caller must not interpret the
    /// suppressed arm bit as an intentional disarm.
    pub const fn awaiting_release(&self) -> bool {
        self.awaiting_release
    }

    /// Feeds one valid frame's raw switch level and the stick interlock state,
    /// and returns the arm request. Only a low-to-high edge with the sticks safe
    /// arms; once armed, stick movement does not disarm.
    pub fn update(&mut self, switch_high: bool, sticks_ready: bool) -> bool {
        let rising = switch_high && !self.switch_high;
        self.switch_high = switch_high;
        if !switch_high {
            self.armed = false;
        }
        if rising && sticks_ready {
            self.armed = true;
            self.awaiting_release = false;
        }
        self.armed
    }

    /// Drops authority and requires an observed low sample before the next
    /// arm. The switch level is forced high, so a high sample on return is not
    /// a fresh rising edge; the operator must release and raise the switch.
    pub fn require_release(&mut self) {
        self.switch_high = true;
        self.armed = false;
        self.awaiting_release = true;
    }
}

impl Default for ArmLatch {
    fn default() -> Self {
        Self::new()
    }
}

/// Continuous deadband that removes the inner fraction and rescales the rest,
/// so a stick at full deflection still commands ±1 with no jump at the edge.
pub fn apply_deadband(value: f32, deadband: f32) -> Result<f32, CoreError> {
    let value = checked(value)?;
    if !deadband.is_finite() || !(0.0..=1.0).contains(&deadband) {
        return Err(CoreError::InvalidConfiguration);
    }
    if deadband >= 1.0 || value.abs() <= deadband {
        return Ok(0.0);
    }
    let magnitude = (value.abs() - deadband) / (1.0 - deadband);
    Ok(magnitude.copysign(value))
}

/// Link quality reported in a CRSF `0x14` frame. RSSI values arrive on the wire
/// as positive magnitudes and are stored as negative dBm.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkStatistics {
    pub rssi_dbm: i16,
    pub lq: u8,
    pub snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub tx_power: u8,
}

/// Decodes the uplink half of a CRSF link statistics frame. The downlink
/// fields describe the optional telemetry back-channel and are not used.
pub fn decode_link_statistics(frame: &[u8]) -> Result<LinkStatistics, CoreError> {
    let payload_len = crsf_frame_valid(frame)?;
    if payload_len != CRSF_LINK_STAT_PAYLOAD_LEN || frame[2] != CRSF_LINK_STAT_TYPE {
        return Err(CoreError::InvalidLength);
    }
    let payload = &frame[3..3 + payload_len];
    Ok(LinkStatistics {
        rssi_dbm: -i16::from(payload[0]),
        lq: payload[2],
        snr_db: payload[3] as i8,
        active_antenna: payload[4],
        rf_mode: payload[5],
        tx_power: payload[6],
    })
}

/// Validates a CRSF frame and maps the five active channels.
///
/// Both driving axes live on the right stick: the vertical axis is a signed
/// speed command with the centre at zero, the horizontal axis steers. The
/// deadband keeps a released stick at exactly zero on both axes.
pub fn decode_radio(frame: &[u8], map: &ChannelMap) -> Result<RadioInput, CoreError> {
    map.validate()?;
    let payload_len = crsf_frame_valid(frame)?;
    let payload = &frame[3..3 + payload_len];
    let mut channels = [0u16; CRSF_CHANNEL_COUNT];
    unpack_crsf_channels(payload, &mut channels)?;

    let steer = normalise_channel(channels[map.steer_channel], map.center, map.half_span)?;
    let throttle = normalise_channel(channels[map.throttle_channel], map.center, map.half_span)?;
    let throttle_neutral = (i32::from(channels[map.throttle_channel]) - i32::from(map.center))
        .abs()
        <= i32::from(map.arm_stick_window);
    Ok(RadioInput {
        steer: apply_deadband(steer, map.deadband)?,
        throttle: apply_deadband(throttle, map.deadband)?,
        arm_request: channels[map.arm_channel] >= map.arm_threshold,
        throttle_neutral,
        steer_centered: steer.abs() <= map.deadband,
        channels,
    })
}

/// True when no decodable RC frame arrived within `timeout_ms`.
///
/// Authority follows RC frame freshness, not UART activity: link statistics or
/// other telemetry frames arriving beside a dead RC stream must still expire
/// the last setpoint. Wrapping arithmetic keeps a millisecond counter rollover
/// from looking like a stall.
pub const fn rc_frame_stale(now_ms: u32, last_rc_ms: u32, timeout_ms: u32) -> bool {
    now_ms.wrapping_sub(last_rc_ms) >= timeout_ms
}

#[cfg(test)]
mod tests {
    use super::*;
    use xbot_core::protocol::{
        crc8_dvb_s2, CRSF_LINK_STAT_PAYLOAD_LEN, CRSF_LINK_STAT_TYPE, CRSF_RC_PAYLOAD_LEN,
        CRSF_RC_TYPE, CRSF_SYNC,
    };

    fn map() -> ChannelMap {
        ChannelMap {
            steer_channel: 0,
            throttle_channel: 1,
            arm_channel: 2,
            center: 992,
            half_span: 819,
            arm_threshold: 1500,
            arm_stick_window: 120,
            deadband: 0.15,
        }
    }

    fn frame_with(channels: &[(usize, u16)]) -> [u8; 26] {
        let mut frame = [0u8; 26];
        frame[0] = CRSF_SYNC;
        frame[1] = 2 + CRSF_RC_PAYLOAD_LEN as u8;
        frame[2] = CRSF_RC_TYPE;
        for &(channel, value) in channels {
            for bit in 0..11 {
                if value & (1 << bit) != 0 {
                    let index = channel * 11 + bit;
                    frame[3 + index / 8] |= 1 << (index % 8);
                }
            }
        }
        frame[25] = crc8_dvb_s2(&frame[2..25]);
        frame
    }

    fn frame(steer: u16, throttle: u16, arm: u16) -> [u8; 26] {
        frame_with(&[(0, steer), (1, throttle), (2, arm)])
    }

    #[test]
    fn deadband_rescales_the_remaining_travel() {
        assert_eq!(apply_deadband(0.1, 0.15).unwrap(), 0.0);
        assert_eq!(apply_deadband(-0.1, 0.15).unwrap(), 0.0);
        assert_eq!(apply_deadband(1.0, 0.15).unwrap(), 1.0);
        assert_eq!(apply_deadband(-1.0, 0.15).unwrap(), -1.0);
        let half = apply_deadband(0.575, 0.15).unwrap();
        assert!((half - 0.5).abs() < 1e-6);
    }

    #[test]
    fn throttle_is_centred_zero_with_forward_and_reverse() {
        let centre = decode_radio(&frame(992, 992, 992), &map()).unwrap();
        assert_eq!(centre.throttle, 0.0);
        assert!(centre.throttle_neutral);
        let top = decode_radio(&frame(992, 1811, 992), &map()).unwrap();
        assert_eq!(top.throttle, 1.0);
        assert!(!top.throttle_neutral);
        let bottom = decode_radio(&frame(992, 173, 992), &map()).unwrap();
        assert_eq!(bottom.throttle, -1.0);
        assert!(!bottom.throttle_neutral);
        // A few raw units off centre are slop, not a command.
        let slop = decode_radio(&frame(992, 1050, 992), &map()).unwrap();
        assert_eq!(slop.throttle, 0.0);
        assert!(slop.throttle_neutral);
    }

    #[test]
    fn both_axes_come_from_the_same_stick() {
        let diagonal = decode_radio(&frame(1400, 1400, 992), &map()).unwrap();
        assert!(diagonal.steer > 0.0);
        assert!(diagonal.throttle > 0.0);
        assert!(!diagonal.throttle_neutral);
        assert!(!diagonal.steer_centered);
    }

    #[test]
    fn arm_channel_above_threshold_and_deadband_on_sticks() {
        let decoded = decode_radio(&frame(1200, 173, 1811), &map()).unwrap();
        assert!(decoded.arm_request);
        assert!(decoded.steer > 0.0);
        assert!(!decoded.steer_centered);
        assert_eq!(decoded.throttle, -1.0);
        assert!(!decoded.throttle_neutral);
        let inside = decode_radio(&frame(1000, 173, 1811), &map()).unwrap();
        assert!(inside.steer_centered);
    }

    #[test]
    fn custom_channel_assignment_selects_its_slots() {
        let custom = ChannelMap {
            steer_channel: 4,
            throttle_channel: 5,
            arm_channel: 7,
            ..map()
        };
        let decoded =
            decode_radio(&frame_with(&[(4, 1200), (5, 1760), (7, 1811)]), &custom).unwrap();
        assert!(decoded.steer > 0.0);
        assert!(decoded.throttle > 0.0);
        assert!(decoded.arm_request);
        assert_eq!(decoded.channels[4], 1200);
        assert_eq!(decoded.channels[5], 1760);
        assert_eq!(decoded.channels[7], 1811);
    }

    #[test]
    fn channel_monitor_retains_the_raw_frame() {
        let decoded = decode_radio(&frame(1200, 1760, 1811), &map()).unwrap();
        assert_eq!(&decoded.channels[..3], &[1200, 1760, 1811]);
    }

    #[test]
    fn rc_staleness_is_measured_from_the_last_frame() {
        assert!(!rc_frame_stale(99, 0, 100));
        assert!(rc_frame_stale(100, 0, 100));
        assert!(rc_frame_stale(250, 100, 100));
        // A millisecond counter rollover is not a link loss.
        assert!(!rc_frame_stale(5, u32::MAX - 4, 100));
    }

    #[test]
    fn duplicate_or_out_of_range_channels_are_rejected() {
        let duplicate = ChannelMap {
            throttle_channel: 0,
            ..map()
        };
        assert_eq!(duplicate.validate(), Err(CoreError::InvalidConfiguration));
        let out_of_range = ChannelMap {
            arm_channel: CRSF_CHANNEL_COUNT,
            ..map()
        };
        assert_eq!(
            out_of_range.validate(),
            Err(CoreError::InvalidConfiguration)
        );
    }

    #[test]
    fn corrupt_frame_and_bad_map_are_rejected() {
        let mut damaged = frame(992, 992, 992);
        damaged[25] ^= 1;
        assert!(decode_radio(&damaged, &map()).is_err());
        let bad = ChannelMap {
            half_span: 0,
            ..map()
        };
        assert_eq!(bad.validate(), Err(CoreError::InvalidConfiguration));
        let unreachable_arm = ChannelMap {
            center: 1500,
            arm_threshold: 1500,
            ..map()
        };
        assert_eq!(
            unreachable_arm.validate(),
            Err(CoreError::InvalidConfiguration)
        );
        let no_window = ChannelMap {
            arm_stick_window: 0,
            ..map()
        };
        assert_eq!(no_window.validate(), Err(CoreError::InvalidConfiguration));
        let window_too_wide = ChannelMap {
            arm_stick_window: 1638,
            ..map()
        };
        assert_eq!(
            window_too_wide.validate(),
            Err(CoreError::InvalidConfiguration)
        );
        let centre_below_span = ChannelMap {
            center: 800,
            ..map()
        };
        assert_eq!(
            centre_below_span.validate(),
            Err(CoreError::InvalidConfiguration)
        );
        let past_full_scale = ChannelMap {
            half_span: 1100,
            ..map()
        };
        assert_eq!(
            past_full_scale.validate(),
            Err(CoreError::InvalidConfiguration)
        );
    }

    fn link_statistics(rssi: u8, lq: u8, snr: i8, antenna: u8) -> [u8; 14] {
        let mut frame = [0u8; 14];
        frame[0] = CRSF_SYNC;
        frame[1] = 2 + CRSF_LINK_STAT_PAYLOAD_LEN as u8;
        frame[2] = CRSF_LINK_STAT_TYPE;
        frame[3] = rssi;
        frame[4] = rssi.saturating_sub(3);
        frame[5] = lq;
        frame[6] = snr as u8;
        frame[7] = antenna;
        frame[8] = 2;
        frame[9] = 3;
        frame[13] = crc8_dvb_s2(&frame[2..13]);
        frame
    }

    #[test]
    fn link_statistics_decode_the_uplink_fields() {
        let decoded = decode_link_statistics(&link_statistics(72, 88, -6, 1)).unwrap();
        assert_eq!(
            decoded,
            LinkStatistics {
                rssi_dbm: -72,
                lq: 88,
                snr_db: -6,
                active_antenna: 1,
                rf_mode: 2,
                tx_power: 3,
            }
        );
    }

    #[test]
    fn arm_latch_requires_a_low_to_high_edge() {
        let mut latch = ArmLatch::new();
        assert!(!latch.update(true, true), "high at boot is not an edge");
        assert!(!latch.update(true, true));
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
        assert!(latch.update(true, true));
        assert!(!latch.update(false, true));
        assert!(!latch.armed());
    }

    #[test]
    fn link_loss_requires_a_release_before_rearm() {
        let mut latch = ArmLatch::new();
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
        latch.require_release();
        assert!(!latch.update(true, true), "held high must not re-arm");
        assert!(latch.awaiting_release());
        assert!(!latch.update(false, true));
        assert!(latch.awaiting_release());
        assert!(latch.update(true, true));
        assert!(!latch.awaiting_release());
    }

    #[test]
    fn returning_high_after_loss_is_not_an_edge_even_from_low() {
        let mut latch = ArmLatch::new();
        assert!(!latch.update(false, true));
        latch.require_release();
        assert!(
            !latch.update(true, true),
            "raise during the gap does not count"
        );
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
    }

    #[test]
    fn fault_release_does_not_arm_on_a_held_switch() {
        let mut latch = ArmLatch::new();
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
        latch.require_release();
        assert!(!latch.update(true, true));
        latch.require_release();
        assert!(!latch.update(true, true));
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
    }

    #[test]
    fn a_refused_arm_edge_needs_a_fresh_switch_cycle() {
        let mut latch = ArmLatch::new();
        assert!(!latch.update(false, true));
        assert!(
            !latch.update(true, false),
            "switch raised with the throttle up must not arm"
        );
        assert!(
            !latch.update(true, true),
            "centring the sticks with the switch held high is not an edge"
        );
        assert!(!latch.update(false, true));
        assert!(latch.update(true, true));
        assert!(
            latch.update(true, false),
            "movement after arming must not disarm"
        );
    }

    #[test]
    fn wrong_type_or_length_is_not_a_link_sample() {
        let mut wrong_type = link_statistics(72, 88, 0, 0);
        wrong_type[2] = CRSF_RC_TYPE;
        assert!(decode_link_statistics(&wrong_type).is_err());
        assert!(decode_link_statistics(&[0u8; 12]).is_err());
    }
}
