//! Observation-feed consumers: mapping replay and remote navigation.
//!
//! Both run entirely on the command post. They share the feed's odometry
//! timeline for scan deskew and use the same `xbot-map` and `xbot-nav-core`
//! types as the robot service, so a map or trajectory computed here matches
//! one computed on the robot from the same inputs.

use std::collections::VecDeque;
use std::fs;
use std::path::Path;

use xbot_map::{Replay, ReplayConfig, ReplayError, ReplayStats};
use xbot_nav_core::{
    attitude_at_before, pose_between, project_scan_timed, scan_period_s, Attitude, AttitudePoint,
    GuardOutput, GuardState, NavConfig, NavError, Navigator, OccupancyMap, OdometrySample, Point,
    Pose, ProjectedScan, WheelGeometry,
};
use xbot_record::{OdomInfo, ScanInfo};
use xbot_remote::{FeedMeta, FeedOdom, FeedScan, ObservationFeed};

/// How far past the newest odometry sample a scan may still use extrapolated
/// motion, matching the mission service and replay policy.
const MAX_EXTRAPOLATION_MS: u64 = 250;

/// Recent odometry samples carried by the feed, kept as the same pose timeline
/// the service uses for per-bin scan placement.
#[derive(Clone, Debug, Default)]
pub struct FeedTimeline {
    geometry: Option<WheelGeometry>,
    samples: VecDeque<OdometrySample>,
}

impl FeedTimeline {
    pub fn new(odom: &OdomInfo) -> Self {
        let geometry = match (odom.wheel_radius_m, odom.wheelbase_m, odom.ticks_per_rev) {
            (Some(radius), Some(wheelbase), Some(ticks)) => {
                WheelGeometry::new(radius, wheelbase, ticks).ok()
            }
            _ => None,
        };
        Self {
            geometry,
            samples: VecDeque::new(),
        }
    }

    pub fn geometry(&self) -> Option<&WheelGeometry> {
        self.geometry.as_ref()
    }

    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    pub fn newest_stamp_ms(&self) -> Option<u64> {
        self.samples.back().map(|sample| sample.stamp_ms)
    }

    /// Appends new samples in timestamp order, ignoring duplicates and stale
    /// samples from before the retained window.
    pub fn push_feed(&mut self, samples: &[FeedOdom]) {
        for sample in samples {
            let converted = OdometrySample {
                stamp_ms: sample.stamp_ms,
                left_ticks: sample.pos_l,
                right_ticks: sample.pos_r,
                yaw_rate_rad_s: f64::from(sample.gyro_z_dps).to_radians(),
                pose: Pose {
                    x_m: sample.x_m,
                    y_m: sample.y_m,
                    yaw_rad: sample.yaw_rad,
                },
            };
            if !converted.pose.is_finite() {
                continue;
            }
            if self
                .samples
                .back()
                .is_some_and(|last| sample.stamp_ms <= last.stamp_ms)
            {
                continue;
            }
            self.samples.push_back(converted);
            while self.samples.len() > 64 {
                self.samples.pop_front();
            }
        }
    }

    /// Service odometry pose at `stamp_ms`, interpolated between the
    /// bracketing samples and extrapolated at most 250 ms past the newest.
    pub fn pose_at(&self, stamp_ms: u64) -> Option<Pose> {
        let first = self.samples.front()?;
        if self.samples.len() == 1 || stamp_ms <= first.stamp_ms {
            return Some(first.pose);
        }
        for (a, b) in self.samples.iter().zip(self.samples.iter().skip(1)) {
            if stamp_ms <= b.stamp_ms {
                return self.between(a, b, stamp_ms).or(Some(b.pose));
            }
        }
        let last = self.samples.back()?;
        let previous = self.samples.iter().rev().nth(1)?;
        if stamp_ms.saturating_sub(last.stamp_ms) > MAX_EXTRAPOLATION_MS {
            return Some(last.pose);
        }
        self.between(previous, last, stamp_ms).or(Some(last.pose))
    }

    fn between(
        &self,
        first: &OdometrySample,
        second: &OdometrySample,
        stamp_ms: u64,
    ) -> Option<Pose> {
        if let Some(geometry) = self.geometry.as_ref() {
            if let Some(pose) = pose_between(geometry, first, second, stamp_ms) {
                return Some(pose);
            }
        }
        let span_ms = second
            .stamp_ms
            .checked_sub(first.stamp_ms)
            .filter(|span| *span > 0)?;
        let fraction = (stamp_ms as f64 - first.stamp_ms as f64) / span_ms as f64;
        if !fraction.is_finite() {
            return None;
        }
        let relative = first.pose.relative_to(second.pose);
        let scaled = Pose {
            x_m: relative.x_m * fraction,
            y_m: relative.y_m * fraction,
            yaw_rad: wrap_angle(relative.yaw_rad * fraction),
        };
        let pose = first.pose.compose(scaled);
        pose.is_finite().then_some(pose)
    }
}

fn wrap_angle(yaw: f64) -> f64 {
    let mut wrapped = yaw % (2.0 * core::f64::consts::PI);
    if wrapped > core::f64::consts::PI {
        wrapped -= 2.0 * core::f64::consts::PI;
    } else if wrapped <= -core::f64::consts::PI {
        wrapped += 2.0 * core::f64::consts::PI;
    }
    wrapped
}

/// Projects one feed revolution with the same per-bin motion and attitude
/// compensation the robot uses.
pub fn project_feed_scan(
    scan: &FeedScan,
    meta: &FeedMeta,
    timeline: &FeedTimeline,
    previous_stamp_ms: Option<u64>,
) -> (ProjectedScan, Pose) {
    let period_s = scan_period_s(previous_stamp_ms, scan.stamp_ms);
    let end_stamp = scan.stamp_ms;
    let pose_at = |seconds_before: f64| -> Pose {
        let elapsed_ms = if seconds_before.is_finite() && seconds_before > 0.0 {
            (seconds_before * 1000.0).round() as u64
        } else {
            0
        };
        timeline
            .pose_at(end_stamp.saturating_sub(elapsed_ms))
            .unwrap_or(Pose::ZERO)
    };
    let raw_timeline: Vec<AttitudePoint> = scan
        .attitude_timeline
        .iter()
        .map(|sample| AttitudePoint {
            offset_ms: sample.offset_ms,
            attitude: Attitude {
                pitch_rad: sample.pitch_rad,
                roll_rad: sample.roll_rad,
            },
        })
        .collect();
    let average = scan.attitude.map(|attitude| Attitude {
        pitch_rad: attitude.pitch_rad,
        roll_rad: attitude.roll_rad,
    });
    let attitude_at =
        |seconds_before: f64| attitude_at_before(&raw_timeline, seconds_before).or(average);
    let projected = project_scan_timed(
        &scan.ranges_mm,
        period_s,
        meta.scan.mount_yaw_deg,
        meta.scan.mirror,
        meta.scan.mount_z_m,
        &pose_at,
        &attitude_at,
    );
    let prior = timeline.pose_at(end_stamp).unwrap_or(Pose::ZERO);
    (projected, prior)
}

/// Why an observation could not be applied on the command post.
#[derive(Clone, Debug, PartialEq)]
pub enum FeedApplyError {
    Replay(ReplayError),
    Uncalibrated,
    ScanBins { expected: usize, found: usize },
    Timeline,
    Nav(NavError),
}

impl core::fmt::Display for FeedApplyError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Replay(error) => write!(formatter, "{error}"),
            Self::Uncalibrated => formatter
                .write_str("robot odometry is uncalibrated: measure [geometry] on the robot first"),
            Self::ScanBins { expected, found } => {
                write!(
                    formatter,
                    "scan has {found} bins but the feed declares {expected}"
                )
            }
            Self::Timeline => formatter.write_str("observation has no usable odometry timeline"),
            Self::Nav(error) => write!(formatter, "navigator: {error}"),
        }
    }
}

impl std::error::Error for FeedApplyError {}

/// Progress cursors for one feed connection, so successive polls never replay
/// the same scan or odometry sample twice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FeedCursor {
    pub after_scan_ms: Option<u64>,
    pub after_odom_ms: Option<u64>,
}

impl FeedCursor {
    pub fn advance(&mut self, feed: &ObservationFeed) {
        if let Some(scan) = feed.scan.as_ref() {
            self.after_scan_ms = Some(
                self.after_scan_ms
                    .map_or(scan.stamp_ms, |last| last.max(scan.stamp_ms)),
            );
        }
        if let Some(last) = feed.odom.iter().map(|sample| sample.stamp_ms).max() {
            self.after_odom_ms = Some(
                self.after_odom_ms
                    .map_or(last, |previous| previous.max(last)),
            );
        }
    }
}

/// Incrementally replays the live feed into the same occupancy map `xbot-map`
/// produces from a recording.
pub struct MapSession {
    replay: Replay,
    scans: u64,
    odom_samples: u64,
    last_scan_ms: Option<u64>,
    last_odom_ms: Option<u64>,
}

impl MapSession {
    pub fn new(
        scan: ScanInfo,
        odom: OdomInfo,
        config: ReplayConfig,
    ) -> Result<Self, FeedApplyError> {
        let replay = Replay::new(scan, odom, config).map_err(FeedApplyError::Replay)?;
        Ok(Self {
            replay,
            scans: 0,
            odom_samples: 0,
            last_scan_ms: None,
            last_odom_ms: None,
        })
    }

    pub fn from_feed(feed: &ObservationFeed, config: ReplayConfig) -> Result<Self, FeedApplyError> {
        feed.check_version().map_err(|_| FeedApplyError::Timeline)?;
        Self::new(feed.meta.scan, feed.meta.odom, config)
    }

    pub fn scans(&self) -> u64 {
        self.scans
    }

    pub fn odom_samples(&self) -> u64 {
        self.odom_samples
    }

    /// Applies only new samples from one observation snapshot.
    pub fn apply(&mut self, feed: &ObservationFeed) -> Result<(), FeedApplyError> {
        for sample in &feed.odom {
            if self
                .last_odom_ms
                .is_some_and(|last| sample.stamp_ms <= last)
            {
                continue;
            }
            let record = sample.to_record();
            self.replay.push(&record).map_err(FeedApplyError::Replay)?;
            self.last_odom_ms = Some(sample.stamp_ms);
            self.odom_samples += 1;
        }
        if let Some(scan) = feed.scan.as_ref() {
            if !self.last_scan_ms.is_some_and(|last| scan.stamp_ms <= last) {
                let record = scan.to_record();
                self.replay.push(&record).map_err(FeedApplyError::Replay)?;
                self.last_scan_ms = Some(scan.stamp_ms);
                self.scans += 1;
            }
        }
        Ok(())
    }

    /// Finishes the replay, optimises any loop closures and writes the map.
    pub fn finish(self, out: &Path) -> Result<(OccupancyMap, ReplayStats), String> {
        let (map, stats) = self
            .replay
            .finish()
            .map_err(|error| format!("replay: {error}"))?;
        let bytes = map.encode();
        fs::write(out, bytes)
            .map_err(|error| format!("cannot write {}: {error}", out.display()))?;
        Ok((map, stats))
    }
}

/// Remote navigator fed by the observation stream.
///
/// The command post owns the map, localiser, planner and follower. The robot
/// sees only the resulting wheel-speed proposals through its own arm, STOP,
/// sleep and timeout gate.
pub struct NavSession {
    navigator: Navigator,
    timeline: FeedTimeline,
    goal: Vec<Point>,
    last_scan_ms: Option<u64>,
    session: u64,
    finished: bool,
}

impl NavSession {
    pub fn new(
        mut map: OccupancyMap,
        meta: &FeedMeta,
        session: u64,
        route: &[Point],
        config: NavConfig,
    ) -> Result<Self, FeedApplyError> {
        let wheelbase = meta
            .odom
            .wheelbase_m
            .filter(|base| base.is_finite() && *base > 0.0)
            .ok_or(FeedApplyError::Uncalibrated)?;
        if meta.odom.wheel_radius_m.is_none() || meta.odom.ticks_per_rev.is_none() {
            return Err(FeedApplyError::Uncalibrated);
        }
        // The map may have been built by an earlier robot service session; the
        // session tag makes the navigator recover with global relocalization
        // instead of trusting a stale odometry anchor.
        if map.anchor_session().is_some_and(|saved| saved != session) {
            map.clear_anchor();
        }
        let mut navigator = Navigator::new_for_session(map, wheelbase, config, session)
            .map_err(FeedApplyError::Nav)?;
        navigator.set_route(route).map_err(FeedApplyError::Nav)?;
        Ok(Self {
            navigator,
            timeline: FeedTimeline::new(&meta.odom),
            goal: route.to_vec(),
            last_scan_ms: None,
            session,
            finished: false,
        })
    }

    pub fn navigator(&self) -> &Navigator {
        &self.navigator
    }

    pub fn navigator_mut(&mut self) -> &mut Navigator {
        &mut self.navigator
    }

    pub fn pose(&self) -> Option<Pose> {
        self.navigator.pose()
    }

    /// True once the route's final waypoint has been reached. Intermediate
    /// legs report arrival for one tick but keep the session running.
    pub fn route_complete(&self) -> bool {
        self.finished
    }

    pub fn session(&self) -> u64 {
        self.session
    }

    /// Consumes new odometry and the newest scan, updating the navigator.
    pub fn apply(&mut self, feed: &ObservationFeed) -> Result<bool, FeedApplyError> {
        self.timeline.push_feed(&feed.odom);
        let Some(scan) = feed.scan.as_ref() else {
            return Ok(false);
        };
        if self.last_scan_ms == Some(scan.stamp_ms) {
            return Ok(false);
        }
        if scan.ranges_mm.len() != feed.meta.scan.bins {
            return Err(FeedApplyError::ScanBins {
                expected: feed.meta.scan.bins,
                found: scan.ranges_mm.len(),
            });
        }
        if self.timeline.is_empty() {
            return Err(FeedApplyError::Timeline);
        }
        let previous_stamp = self.last_scan_ms;
        let (projected, prior) =
            project_feed_scan(scan, &feed.meta, &self.timeline, previous_stamp);
        self.last_scan_ms = Some(scan.stamp_ms);
        let observation = self
            .navigator
            .observe_odometry(scan.stamp_ms, &projected.points, prior);
        if let Some(job) = observation.relocalize {
            // Global relocalization is CPU-heavy. Running it inline can delay
            // setpoints enough that the robot times out to zero, which is the
            // safe failure mode; the next fresh scan keeps navigating.
            let outcome = job.run();
            self.navigator.apply_relocalize(outcome);
        }
        Ok(true)
    }

    /// One supervisor tick at the robot's observation clock.
    pub fn step(&mut self, now_ms: u64) -> GuardOutput {
        let previous = self.navigator.waypoint_index();
        let output = self.navigator.step(now_ms);
        self.finished = output.state == GuardState::Arrived
            && self.navigator.waypoint_index() == previous
            && previous + 1 >= self.goal.len();
        output
    }

    pub fn is_driving(output: &GuardOutput) -> bool {
        output.state == GuardState::Driving
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use xbot_map::{ReplayConfig, ReplayMode};
    use xbot_nav_core::{GridSpec, MapConfig, PlanConfig};
    use xbot_record::{OdomInfo, ScanInfo};
    use xbot_remote::{FeedMeta, FeedScan, PROTOCOL_VERSION};

    fn meta() -> FeedMeta {
        FeedMeta {
            source: "test".to_owned(),
            scan: ScanInfo {
                bins: 360,
                min_range_mm: 30,
                max_range_mm: 8000,
                mirror: false,
                mount_yaw_deg: 0.0,
                mount_z_m: 0.0,
            },
            odom: OdomInfo {
                wheel_radius_m: Some(0.0825),
                wheelbase_m: Some(0.23),
                ticks_per_rev: Some(90),
            },
        }
    }

    fn feed_with(scan: Option<FeedScan>, odom: Vec<FeedOdom>) -> ObservationFeed {
        ObservationFeed {
            v: PROTOCOL_VERSION,
            now_ms: 1000,
            session: 7,
            calibrated: true,
            meta: meta(),
            scan,
            odom,
        }
    }

    fn scan_at(stamp_ms: u64, ranges_mm: Vec<u16>) -> FeedScan {
        FeedScan {
            stamp_ms,
            lidar_ms: 0,
            frames: 1,
            points: 1,
            ranges_mm,
            intensities: Vec::new(),
            attitude: None,
            attitude_timeline: Vec::new(),
        }
    }

    fn room_scan() -> Vec<u16> {
        // A 4 m x 4 m square centred on the robot in 1-degree bins.
        let mut ranges = vec![0u16; 360];
        for (index, range) in ranges.iter_mut().enumerate() {
            let angle = index as f64 * core::f64::consts::TAU / 360.0;
            let (sin, cos) = angle.sin_cos();
            let distance = if sin.abs() < 1e-9 {
                2.0 / cos.abs()
            } else if cos.abs() < 1e-9 {
                2.0 / sin.abs()
            } else {
                (2.0 / cos.abs()).min(2.0 / sin.abs())
            };
            *range = (distance * 1000.0).round() as u16;
        }
        ranges
    }

    fn odom_sample(stamp_ms: u64, x_m: f64, ticks: i32) -> FeedOdom {
        FeedOdom {
            stamp_ms,
            pos_l: ticks,
            pos_r: ticks,
            gyro_z_dps: 0.0,
            x_m,
            y_m: 0.0,
            yaw_rad: 0.0,
        }
    }

    #[test]
    fn timeline_interpolates_poses_between_samples_and_holds_beyond_the_window() {
        let odom = meta().odom;
        let mut timeline = FeedTimeline::new(&odom);
        let per_tick = timeline.geometry().unwrap().meters_per_tick();
        let ticks = (0.1 / per_tick).round() as i32;
        let distance = f64::from(ticks) * per_tick;
        timeline.push_feed(&[
            odom_sample(1000, 0.0, 0),
            odom_sample(1100, distance, ticks),
            odom_sample(1200, distance * 2.0, ticks * 2),
        ]);
        let midpoint = timeline.pose_at(1050).unwrap();
        assert!((midpoint.x_m - distance / 2.0).abs() < 1e-9, "{midpoint:?}");
        let extrapolated = timeline.pose_at(1300).unwrap();
        assert!(
            (extrapolated.x_m - distance * 3.0).abs() < 1e-9,
            "{extrapolated:?}"
        );
        let held = timeline.pose_at(2000).unwrap();
        assert!((held.x_m - distance * 2.0).abs() < 1e-9, "{held:?}");
    }

    #[test]
    fn map_session_replays_feed_into_a_usable_map() {
        let config = ReplayConfig {
            grid: GridSpec::new(Point::new(-3.0, -3.0), 0.05, 120, 120).unwrap(),
            map: MapConfig::default(),
            start: Pose::ZERO,
            mode: ReplayMode::Wheel,
        };
        let mut session = MapSession::from_feed(&feed_with(None, Vec::new()), config).unwrap();
        let ranges = room_scan();
        for step in 0..4u64 {
            let stamp = 1000 + step * 100;
            let feed = feed_with(
                Some(scan_at(stamp, ranges.clone())),
                vec![odom_sample(stamp - 50, 0.0, 0), odom_sample(stamp, 0.0, 0)],
            );
            session.apply(&feed).unwrap();
        }
        assert_eq!(session.scans(), 4);
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "xbot-command-map-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let out = dir.join("room.map");
        let (map, stats) = session.finish(&out).unwrap();
        assert_eq!(stats.scans, 4);
        assert!(!map.occupied_points().is_empty());
        assert!(out.exists());
        let loaded = OccupancyMap::decode(&fs::read(&out).unwrap()).unwrap();
        assert_eq!(loaded, map);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn nav_session_plans_and_steps_from_feed_scans() {
        let ranges = room_scan();
        let config = ReplayConfig {
            grid: GridSpec::new(Point::new(-3.0, -3.0), 0.05, 120, 120).unwrap(),
            map: MapConfig::default(),
            start: Pose::ZERO,
            mode: ReplayMode::Wheel,
        };
        let mut mapper = MapSession::from_feed(&feed_with(None, Vec::new()), config).unwrap();
        for step in 0..5u64 {
            let stamp = 1000 + step * 100;
            mapper
                .apply(&feed_with(
                    Some(scan_at(stamp, ranges.clone())),
                    vec![odom_sample(stamp - 50, 0.0, 0), odom_sample(stamp, 0.0, 0)],
                ))
                .unwrap();
        }
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!(
                "xbot-command-nav-{}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.as_nanos())
            ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let (map, _) = mapper.finish(&dir.join("room.map")).unwrap();
        let goal = Point::new(1.0, 0.0);
        let mut nav =
            NavSession::new(map.clone(), &meta(), 7, &[goal], NavConfig::default()).unwrap();
        let feed = feed_with(
            Some(scan_at(1000, ranges)),
            vec![odom_sample(950, 0.0, 0), odom_sample(1000, 0.0, 0)],
        );
        assert!(nav.apply(&feed).unwrap());
        let output = nav.step(1000);
        assert!(output.left_mps.is_finite() && output.right_mps.is_finite());
        assert!(nav.pose().is_some() || output.state == GuardState::NoPose);
        // The same map is directly usable by the shared planner.
        assert!(xbot_nav_core::plan_path(&map, Pose::ZERO, goal, PlanConfig::default()).is_ok());
        let _ = fs::remove_dir_all(&dir);
    }
}
