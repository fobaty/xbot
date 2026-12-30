//! Pose integration inside the mission service.
//!
//! `xbot-nav-core` owns the model; this module owns the policy around it: when
//! a DETAIL frame is fresh enough to integrate, when a gap must re-baseline
//! instead of producing a jump, and what the page sees.
//!
//! Calibration comes from `robot.toml [geometry]` at build time. Until both
//! bench numbers exist the service reports an uncalibrated pose: raw wheel
//! positions still reach a recording, but no metric pose is invented.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use serde::Serialize;
use xbot_nav_core::{
    pose_between, yaw_rate_between, Odometry, OdometrySample, Pose, WheelGeometry,
};

use crate::protocol::Detail;
use crate::state::{WHEELBASE_M, WHEEL_RADIUS_M, WHEEL_TICKS_PER_REV};

/// A DETAIL frame older than this means the Pico is repeating its last numbers.
/// The gyro would still report rotation, so integrating such a frame would spin
/// the pose in place while the robot stands still.
const STALE_INPUT_MS: u32 = 250;

/// A longer gap is a lost link, not a sample interval: re-baseline rather than
/// pretend one step covered it.
const MAX_STEP: Duration = Duration::from_millis(500);

/// The furthest one step may claim. No wheel covers a metre between two DETAIL
/// frames; a larger delta is a counter reset or a reboot.
const MAX_STEP_M: f64 = 1.0;

/// Recent samples kept so a scan timestamp can be placed between them.
const SAMPLE_HISTORY: usize = 32;

/// How far past the newest sample a scan may be extrapolated. A DETAIL frame
/// older than this is a lost link, so holding the last pose is safer than
/// guessing motion from a stale velocity.
const MAX_EXTRAPOLATION_MS: u64 = 250;

/// Odometry state as the snapshot publishes it.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct OdometryInfo {
    /// False until `[geometry] ticks_per_rev` and `wheelbase_m` are measured.
    pub calibrated: bool,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_deg: f64,
    pub path_m: f64,
    /// Host monotonic time of the last integrated sample.
    pub stamp_ms: Option<u64>,
    pub steps: u64,
    /// Samples skipped because the inputs were stale, the gap was too long or
    /// the tick delta was impossible.
    pub rejected: u64,
}

/// Integrates DETAIL into a pose and remembers the previous sample.
#[derive(Clone, Debug, Default)]
pub struct OdomStatus {
    odometry: Option<Odometry>,
    last: Option<(Instant, i32, i32)>,
    samples: VecDeque<OdometrySample>,
    stamp_ms: Option<u64>,
    steps: u64,
    rejected: u64,
}

impl OdomStatus {
    /// Builds from the compiled `robot.toml` geometry. `build.rs` refuses half a
    /// geometry, and a value that cannot integrate leaves the pose uncalibrated
    /// instead of failing the service.
    pub fn from_robot() -> Self {
        let geometry = match (WHEEL_TICKS_PER_REV, WHEELBASE_M) {
            (Some(ticks), Some(wheelbase_m)) => {
                WheelGeometry::new(f64::from(WHEEL_RADIUS_M), wheelbase_m, ticks).ok()
            }
            _ => None,
        };
        Self::with_geometry(geometry)
    }

    /// Explicit geometry, for tests and for a bench build that passes values
    /// without editing the constants.
    pub fn with_geometry(geometry: Option<WheelGeometry>) -> Self {
        Self {
            odometry: geometry.map(Odometry::new),
            ..Self::default()
        }
    }

    pub fn calibrated(&self) -> bool {
        self.odometry.is_some()
    }

    pub fn pose(&self) -> Pose {
        self.odometry.as_ref().map_or(Pose::ZERO, Odometry::pose)
    }

    /// Recent samples newer than `after_ms`, oldest first. A command post
    /// polling the observation feed uses this to build the same pose timeline
    /// the live service uses for scan deskew.
    pub fn samples_after(&self, after_ms: Option<u64>) -> Vec<OdometrySample> {
        self.samples
            .iter()
            .filter(|sample| after_ms.is_none_or(|after| sample.stamp_ms > after))
            .copied()
            .collect()
    }

    pub fn info(&self) -> OdometryInfo {
        let pose = self.pose();
        OdometryInfo {
            calibrated: self.calibrated(),
            x_m: pose.x_m,
            y_m: pose.y_m,
            yaw_deg: pose.yaw_rad.to_degrees(),
            path_m: self.odometry.as_ref().map_or(0.0, Odometry::path_m),
            stamp_ms: self.stamp_ms,
            steps: self.steps,
            rejected: self.rejected,
        }
    }

    /// Calibrated pose at `stamp_ms`, using the recent sample history.
    ///
    /// A scan can arrive after the newest DETAIL frame; the last two samples
    /// then extrapolate across the short gap at their constant velocity. Past
    /// [`MAX_EXTRAPOLATION_MS`] the newest pose is held instead.
    pub fn pose_at(&self, stamp_ms: u64) -> Option<Pose> {
        let geometry = self.odometry.as_ref()?.geometry();
        let samples = &self.samples;
        let first = samples.front()?;
        if samples.len() == 1 || stamp_ms <= first.stamp_ms {
            return Some(first.pose);
        }
        for (a, b) in samples.iter().zip(samples.iter().skip(1)) {
            if stamp_ms <= b.stamp_ms {
                return pose_between(&geometry, a, b, stamp_ms).or(Some(b.pose));
            }
        }
        let last = samples.back().expect("nonempty");
        let previous = samples
            .iter()
            .rev()
            .nth(1)
            .expect("history has at least two samples");
        if stamp_ms.saturating_sub(last.stamp_ms) > MAX_EXTRAPOLATION_MS {
            return Some(last.pose);
        }
        pose_between(&geometry, previous, last, stamp_ms).or(Some(last.pose))
    }

    /// True when the sample history brackets the revolution ending at
    /// `stamp_ms` (or extrapolates no further than the normal limit), so per-bin
    /// pose projection can use real odometry instead of a yaw-rate fallback.
    pub fn motion_timeline_usable(&self, stamp_ms: u64) -> bool {
        if !self.calibrated() || self.samples.len() < 2 {
            return false;
        }
        let Some(first) = self.samples.front() else {
            return false;
        };
        let Some(last) = self.samples.back() else {
            return false;
        };
        stamp_ms >= first.stamp_ms && stamp_ms <= last.stamp_ms.saturating_add(MAX_EXTRAPOLATION_MS)
    }

    /// Gyro yaw rate at `stamp_ms`, interpolated between recent samples and
    /// clamped outside their timestamps.
    pub fn yaw_rate_at(&self, stamp_ms: u64) -> Option<f64> {
        let samples = &self.samples;
        let first = samples.front()?;
        if samples.len() == 1 || stamp_ms <= first.stamp_ms {
            return Some(first.yaw_rate_rad_s);
        }
        for (a, b) in samples.iter().zip(samples.iter().skip(1)) {
            if stamp_ms <= b.stamp_ms {
                return yaw_rate_between(a, b, stamp_ms).or(Some(b.yaw_rate_rad_s));
            }
        }
        Some(samples.back().expect("nonempty").yaw_rate_rad_s)
    }

    fn push_sample(&mut self, stamp_ms: u64, detail: &Detail, pose: Pose) {
        let yaw_rate = if detail.gyro_z_deg_s.is_finite() {
            f64::from(detail.gyro_z_deg_s).to_radians()
        } else {
            self.samples
                .back()
                .map_or(0.0, |sample| sample.yaw_rate_rad_s)
        };
        self.samples.push_back(OdometrySample {
            stamp_ms,
            left_ticks: detail.pos_l,
            right_ticks: detail.pos_r,
            yaw_rate_rad_s: yaw_rate,
            pose,
        });
        if self.samples.len() > SAMPLE_HISTORY {
            self.samples.pop_front();
        }
    }

    /// Feeds one DETAIL frame. Wheel positions are absolute, so a skipped stale
    /// frame loses no distance: the next fresh frame's delta covers the whole
    /// interval. Only the gyro angle of the skipped interval is dropped.
    pub fn observe(&mut self, now: Instant, detail: &Detail, stamp_ms: u64) {
        if self.odometry.is_none() {
            return;
        }
        if detail
            .mainboard_age_ms
            .is_some_and(|age| age > STALE_INPUT_MS)
            || detail.imu_age_ms.is_some_and(|age| age > STALE_INPUT_MS)
        {
            self.rejected += 1;
            return;
        }

        let current = (detail.pos_l, detail.pos_r);
        let hold_pose = self.pose();
        let Some((at, left, right)) = self.last else {
            // First sample only sets the baseline; no motion is claimed for the
            // interval that ended before the service started.
            self.last = Some((now, current.0, current.1));
            self.push_sample(stamp_ms, detail, hold_pose);
            return;
        };

        let dt = now.saturating_duration_since(at);
        let mut rejected = dt.is_zero() || dt > MAX_STEP;
        let mut left_ticks = 0i64;
        let mut right_ticks = 0i64;
        if !rejected {
            left_ticks = i64::from(current.0.wrapping_sub(left));
            right_ticks = i64::from(current.1.wrapping_sub(right));
            let travel = left_ticks.unsigned_abs().max(right_ticks.unsigned_abs()) as f64
                * self
                    .odometry
                    .as_ref()
                    .expect("checked calibrated")
                    .geometry()
                    .meters_per_tick();
            rejected = travel > MAX_STEP_M;
        }
        if rejected {
            self.last = Some((now, current.0, current.1));
            self.rejected += 1;
            // An impossible step is a re-baseline: older samples describe a
            // different counter or link session and must not be interpolated
            // across the jump.
            self.samples.clear();
            self.push_sample(stamp_ms, detail, hold_pose);
            return;
        }

        let yaw_delta = f64::from(detail.gyro_z_deg_s).to_radians() * dt.as_secs_f64();
        let pose = {
            let odometry = self.odometry.as_mut().expect("checked calibrated");
            odometry.drive_with_yaw(left_ticks, right_ticks, yaw_delta)
        };
        self.last = Some((now, current.0, current.1));
        self.stamp_ms = Some(stamp_ms);
        self.steps += 1;
        self.push_sample(stamp_ms, detail, pose);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn geometry() -> WheelGeometry {
        WheelGeometry::new(0.0825, 0.4, 1024).expect("test geometry")
    }

    fn detail(pos_l: i32, pos_r: i32, gyro_z: f32) -> Detail {
        Detail {
            heading_deg: 0.0,
            gyro_x_deg_s: 0.0,
            gyro_y_deg_s: 0.0,
            gyro_z_deg_s: gyro_z,
            imu_temp_c: 24.0,
            imu_age_ms: Some(8),
            mainboard_age_ms: Some(8),
            pos_r,
            pos_l,
            current_r_a: 0.0,
            current_l_a: 0.0,
            board_temp_c: 30.0,
            status_code: 0,
            mainboard_status: None,
            compass_point: "N",
            charging: false,
            last_fault: None,
            imu_timeout_count: 0,
            mainboard_link_lost_count: 0,
            crc_failure_count: 0,
            radio_failsafe_count: 0,
        }
    }

    #[test]
    fn two_samples_integrate_wheel_travel() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        status.observe(
            start + Duration::from_millis(50),
            &detail(100, 100, 0.0),
            50,
        );

        let info = status.info();
        let expected = 100.0 * geometry().meters_per_tick();
        assert!(info.calibrated);
        assert!((info.x_m - expected).abs() < 1e-9);
        assert!(info.y_m.abs() < 1e-12);
        assert!((info.yaw_deg).abs() < 1e-9);
        assert_eq!(info.stamp_ms, Some(50));
        assert_eq!(info.steps, 1);
        assert_eq!(info.rejected, 0);
        assert!((info.path_m - expected).abs() < 1e-9);
    }

    #[test]
    fn the_first_sample_only_sets_the_baseline() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        status.observe(Instant::now(), &detail(5000, 5000, 0.0), 0);

        let info = status.info();
        assert_eq!(info.steps, 0);
        assert_eq!(info.stamp_ms, None);
        assert_eq!(info.x_m, 0.0);
    }

    #[test]
    fn a_stale_frame_is_not_integrated() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        let mut old = detail(100, 100, 90.0);
        old.mainboard_age_ms = Some(900);
        status.observe(start + Duration::from_millis(50), &old, 50);

        let info = status.info();
        assert_eq!(info.steps, 0);
        assert_eq!(info.rejected, 1);
        assert_eq!(info.x_m, 0.0);
        assert_eq!(info.yaw_deg, 0.0);
    }

    #[test]
    fn a_counter_jump_rebaselines_instead_of_moving_the_robot() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        // 100 000 ticks is 50 m in one 50 ms step: a reset, not travel.
        status.observe(
            start + Duration::from_millis(50),
            &detail(100_000, 100_000, 0.0),
            50,
        );

        let info = status.info();
        assert_eq!(info.steps, 0);
        assert_eq!(info.rejected, 1);
        assert_eq!(info.x_m, 0.0);

        // The baseline moved with the jump, so the next real step is clean.
        status.observe(
            start + Duration::from_millis(100),
            &detail(100_100, 100_100, 0.0),
            100,
        );
        let info = status.info();
        assert_eq!(info.steps, 1);
        assert!((info.x_m - 100.0 * geometry().meters_per_tick()).abs() < 1e-9);
    }

    #[test]
    fn a_long_gap_rebaselines() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        status.observe(start + Duration::from_secs(2), &detail(500, 500, 0.0), 2000);

        let info = status.info();
        assert_eq!(info.steps, 0);
        assert_eq!(info.rejected, 1);
        assert_eq!(info.x_m, 0.0);
    }

    #[test]
    fn a_gyro_only_step_rotates_without_translating() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        // 90 deg/s over 100 ms is a quarter of a radian.
        status.observe(start + Duration::from_millis(100), &detail(0, 0, 90.0), 100);

        // 90 deg/s for 100 ms is 9 degrees.
        let info = status.info();
        assert_eq!(info.steps, 1);
        assert_eq!(info.x_m, 0.0);
        assert_eq!(info.y_m, 0.0);
        assert!((info.yaw_deg - 9.0).abs() < 1e-9);
    }

    #[test]
    fn an_uncalibrated_service_reports_no_pose() {
        let mut status = OdomStatus::with_geometry(None);
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 45.0), 0);
        status.observe(
            start + Duration::from_millis(50),
            &detail(200, 200, 45.0),
            50,
        );

        let info = status.info();
        assert!(!info.calibrated);
        assert_eq!(info.steps, 0);
        assert_eq!(info.x_m, 0.0);
        assert_eq!(info.stamp_ms, None);
        assert_eq!(status.pose_at(50), None);
        assert_eq!(status.yaw_rate_at(50), None);
    }

    #[test]
    fn a_scan_between_samples_interpolates_pose_and_yaw_rate() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        let per_tick = geometry().meters_per_tick();
        let ticks = (1.0 / per_tick).round() as i32;
        let distance = f64::from(ticks) * per_tick;
        status.observe(start, &detail(0, 0, 0.0), 0);
        status.observe(
            start + Duration::from_millis(100),
            &detail(ticks, ticks, 90.0),
            100,
        );

        let mid = status.pose_at(50).expect("interpolated pose");
        let yaw_mid = 9.0_f64.to_radians() * 0.5;
        let heading_mid = yaw_mid * 0.5;
        assert!((mid.yaw_rad - yaw_mid).abs() < 1e-12);
        assert!((mid.x_m - 0.5 * distance * heading_mid.cos()).abs() < 1e-12);
        assert!((mid.y_m - 0.5 * distance * heading_mid.sin()).abs() < 1e-12);

        let ahead = status.pose_at(150).expect("extrapolated pose");
        let yaw_ahead = 9.0_f64.to_radians() * 1.5;
        let heading_ahead = yaw_ahead * 0.5;
        assert!((ahead.yaw_rad - yaw_ahead).abs() < 1e-12);
        assert!((ahead.x_m - 1.5 * distance * heading_ahead.cos()).abs() < 1e-12);
        assert!((ahead.y_m - 1.5 * distance * heading_ahead.sin()).abs() < 1e-12);

        let rate = status.yaw_rate_at(25).expect("midpoint rate");
        assert!((rate - 22.5_f64.to_radians()).abs() < 1e-12);
        assert!(
            (status.yaw_rate_at(150).expect("late rate") - 90.0_f64.to_radians()).abs() < 1e-12
        );
    }

    #[test]
    fn a_stale_extrapolation_holds_the_last_pose() {
        let mut status = OdomStatus::with_geometry(Some(geometry()));
        let start = Instant::now();
        status.observe(start, &detail(0, 0, 0.0), 0);
        status.observe(
            start + Duration::from_millis(100),
            &detail(100, 100, 0.0),
            100,
        );
        let last = status.pose();
        let held = status.pose_at(400).expect("held pose");
        assert_eq!(held, last);
        assert_eq!(status.pose_at(0), Some(Pose::ZERO));
    }
}
