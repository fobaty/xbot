//! Replaying a recording into an occupancy map.
//!
//! The mission service and this replay must agree on the odometry policy, or a
//! map is drawn at poses the robot never held. The policy is therefore the same
//! one `xbot-mission/src/odometry.rs` applies: the first wheel sample only sets
//! the baseline, a gap over 500 ms or a step over 1 m is a lost link or a
//! counter reset, and translation comes from the wheels while heading comes
//! from the gyro.
//!
//! Scans and wheel samples are recorded by different tasks, so a scan may be
//! written before the wheel sample that ends its interval. The replay keeps
//! each scan pending until the next wheel sample brackets its stamp, then
//! interpolates the pose to the scan time. Without that, a robot turning at
//! 100 degrees per second would place the scan up to half a sample late and
//! smear its walls across the map.

use std::collections::VecDeque;

use xbot_nav_core::{
    attitude_at_before, pose_between, project_scan_timed, scan_period_s, yaw_rate_between,
    Attitude, AttitudePoint, GeometryError, GridSpec, HandheldTracker, KeyframeError,
    LoopClosureConfig, LoopClosureEngine, LoopClosureError, MapConfig, MapError, MapTracker,
    OccupancyMap, Odometry, OdometrySample, OptimizeConfig, Pose, ProjectedScan, WheelGeometry,
};
use xbot_record::{OdomInfo, Record, ScanAttitudeSample, ScanInfo};

/// A wheel sample older than this is a lost link, not one interval.
const MAX_STEP_MS: u64 = 500;

/// The furthest one step may claim. No wheel covers a metre between two DETAIL
/// frames; a larger delta is a counter reset or a reboot.
const MAX_STEP_M: f64 = 1.0;

/// Recent wheel samples kept for interpolation. A scan waits at most one
/// sample for its bracket, so a few samples are plenty while still covering a
/// revolution whose midpoint falls slightly before its start stamp.
const SAMPLE_HISTORY: usize = 32;

/// How far past the newest sample the per-bin pose timeline is trusted. Past
/// this, replay deskews with the midpoint gyro rate like a legacy recording,
/// matching the mission service's projection fallback.
const MAX_TIMELINE_EXTRAPOLATION_MS: u64 = 250;

/// How the recording's poses are obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayMode {
    /// Recompute the pose from wheel ticks and the gyro, as the robot does,
    /// corrected by scan matching against the growing occupancy map. Falls
    /// back to the odometry pose on a weak match or before the map has walls.
    Wheel,
    /// Wheel + gyro odometry corrected by scan matching against the last
    /// keyframe. Falls back to the odometry pose when a match is weak, so tilt
    /// or clutter skips correction instead of dropping the revolution.
    WheelMatched,
    /// Match consecutive revolutions when no wheel odometry is available.
    Handheld,
    /// Integrate every revolution at the start pose for a single-point scan.
    Stationary,
}

/// Where the map lives and where the robot started.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayConfig {
    /// Grid the map is accumulated on.
    pub grid: GridSpec,
    /// Hit and pass weights.
    pub map: MapConfig,
    /// Pose at the start of the recording. A run that began at a known
    /// reference point keeps that point as the map origin.
    pub start: Pose,
    /// How poses are recovered from the recording.
    pub mode: ReplayMode,
}

/// What the replay did, for the operator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayStats {
    /// Scan records integrated into the map.
    pub scans: u64,
    /// Scans ignored because a hand-carried match had too little support.
    pub skipped_scans: u64,
    /// Wheel samples integrated as motion.
    pub odom_samples: u64,
    /// Wheel samples refused because the gap or the step was impossible.
    pub rejected_steps: u64,
    /// Wheel-mode scan matches accepted against the growing map.
    pub matched_scans: u64,
    /// Wheel-mode scan matches rejected after warmup; those revolutions fell
    /// back to the odometry prediction.
    pub rejected_matches: u64,
    pub rays: u64,
    pub free_updates: u64,
    pub occupied_updates: u64,
    /// Beams whose endpoint fell outside the grid; the visible part of the
    /// path was still marked free.
    pub outside: u64,
    /// Cells carrying at least one tilt-derived height observation.
    pub height_cells: usize,
    /// Number of 0.25 m height bands observed anywhere in the map.
    pub height_layers: usize,
    pub height_min_m: Option<f64>,
    pub height_max_m: Option<f64>,
    /// Pose after the last integrated sample.
    pub pose: Pose,
    /// Keyframe nodes added to the pose graph (wheel modes only).
    pub keyframes: u64,
    /// Trusted loop-closure edges added between visited keyframes.
    pub loop_closures: u64,
    /// Pose-graph optimisation iterations applied at finish, zero when no loop
    /// edge required optimisation.
    pub graph_iterations: u32,
    /// Whether the last optimisation converged.
    pub graph_converged: bool,
    /// Largest translation correction applied by pose-graph optimisation.
    pub graph_correction_m: f64,
    /// Largest heading correction applied by pose-graph optimisation, radians.
    pub graph_correction_rad: f64,
}

/// Why a run cannot be replayed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReplayError {
    /// The meta line lacks a complete wheel geometry, so no metric pose can be
    /// recomputed. A run recorded before the bench measurements is readable but
    /// not mappable in wheel mode.
    Uncalibrated,
    /// The start pose is not finite.
    Start,
    /// The geometry in the meta line cannot be used.
    Geometry(GeometryError),
    /// A keyframe could not be built for a hand-carried scan.
    Keyframe(KeyframeError),
    /// A scan's bin count differs from the meta line.
    Bins { expected: usize, found: usize },
    /// The grid or the map configuration is unusable.
    Map(MapError),
    /// Loop-closure detection or pose-graph optimisation failed.
    Loop(LoopClosureError),
}

impl core::fmt::Display for ReplayError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ReplayError::Uncalibrated => formatter.write_str(
                "the run has no complete wheel geometry; record it after the bench calibration \
                 or replay with --handheld/--stationary",
            ),
            ReplayError::Start => formatter.write_str("the start pose must be finite"),
            ReplayError::Geometry(error) => write!(formatter, "odometry geometry: {error:?}"),
            ReplayError::Keyframe(error) => write!(formatter, "keyframe: {error}"),
            ReplayError::Bins { expected, found } => write!(
                formatter,
                "scan has {found} bins but the run declares {expected}"
            ),
            ReplayError::Map(error) => write!(formatter, "occupancy map: {error}"),
            ReplayError::Loop(error) => write!(formatter, "loop closure: {error}"),
        }
    }
}

impl std::error::Error for ReplayError {}

/// A recording replayed into a map.
#[derive(Clone, Debug)]
pub struct Replay {
    mode: ReplayMode,
    odometry: Option<Odometry>,
    map: OccupancyMap,
    bins: usize,
    mirror: bool,
    mount_yaw_deg: f64,
    mount_z_m: f64,
    tracker: Option<HandheldTracker>,
    map_tracker: Option<MapTracker>,
    pose: Pose,
    last: Option<(u64, i32, i32)>,
    samples: Vec<OdometrySample>,
    pending: VecDeque<PendingScan>,
    last_scan_stamp_ms: Option<u64>,
    loop_engine: Option<LoopClosureEngine>,
    stored_scans: Vec<StoredScan>,
    stats: ReplayStats,
}

/// One integrated scan kept for map reconstruction after a loop closes.
#[derive(Clone, Debug)]
struct StoredScan {
    /// Keyframe node whose pose corrects this scan, when a keyframe exists.
    keyframe: Option<usize>,
    /// Scan pose relative to that keyframe's recorded pose.
    relative: Pose,
    /// Uncorrected pose, used for scans that predate the first keyframe.
    original_pose: Pose,
    projected: ProjectedScan,
}

/// A revolution waiting for the odometry sample that brackets its timestamp.
#[derive(Clone, Debug)]
struct PendingScan {
    stamp_ms: u64,
    period_s: f64,
    ranges_mm: Vec<u16>,
    attitude: Option<Attitude>,
    attitude_timeline: Vec<AttitudePoint>,
}

impl Replay {
    /// Builds a replay from the meta line. Wheel mode uses the geometry the
    /// run was recorded with, not the one this build has today. Handheld and
    /// stationary mode do not require calibrated geometry.
    pub fn new(scan: ScanInfo, odom: OdomInfo, config: ReplayConfig) -> Result<Self, ReplayError> {
        if !config.start.is_finite() {
            return Err(ReplayError::Start);
        }
        let map = OccupancyMap::new(config.grid, config.map).map_err(ReplayError::Map)?;
        let odometry = match config.mode {
            ReplayMode::Wheel | ReplayMode::WheelMatched => {
                let (Some(radius), Some(wheelbase), Some(ticks)) =
                    (odom.wheel_radius_m, odom.wheelbase_m, odom.ticks_per_rev)
                else {
                    return Err(ReplayError::Uncalibrated);
                };
                let geometry =
                    WheelGeometry::new(radius, wheelbase, ticks).map_err(ReplayError::Geometry)?;
                let mut odometry = Odometry::new(geometry);
                odometry.reset(config.start);
                Some(odometry)
            }
            ReplayMode::Handheld | ReplayMode::Stationary => None,
        };
        let tracker = matches!(config.mode, ReplayMode::Handheld | ReplayMode::WheelMatched)
            .then(|| HandheldTracker::new(config.start, scan.bins, config.grid.resolution_m()));
        let map_tracker = (config.mode == ReplayMode::Wheel).then(MapTracker::new);
        let loop_engine = if matches!(config.mode, ReplayMode::Wheel | ReplayMode::WheelMatched) {
            Some(
                LoopClosureEngine::new(config.start, LoopClosureConfig::default())
                    .map_err(ReplayError::Loop)?,
            )
        } else {
            None
        };
        Ok(Self {
            mode: config.mode,
            odometry,
            map,
            bins: scan.bins,
            mirror: scan.mirror,
            mount_yaw_deg: scan.mount_yaw_deg,
            mount_z_m: scan.mount_z_m,
            tracker,
            map_tracker,
            pose: config.start,
            last: None,
            samples: Vec::new(),
            pending: VecDeque::new(),
            last_scan_stamp_ms: None,
            loop_engine,
            stored_scans: Vec::new(),
            stats: ReplayStats {
                scans: 0,
                skipped_scans: 0,
                odom_samples: 0,
                rejected_steps: 0,
                matched_scans: 0,
                rejected_matches: 0,
                rays: 0,
                free_updates: 0,
                occupied_updates: 0,
                outside: 0,
                height_cells: 0,
                height_layers: 0,
                height_min_m: None,
                height_max_m: None,
                pose: config.start,
                keyframes: 0,
                loop_closures: 0,
                graph_iterations: 0,
                graph_converged: false,
                graph_correction_m: 0.0,
                graph_correction_rad: 0.0,
            },
        })
    }

    /// Feeds one record. Health and event lines carry no map information.
    pub fn push(&mut self, record: &Record) -> Result<(), ReplayError> {
        match record {
            Record::Scan {
                stamp_ms,
                ranges_mm,
                attitude,
                attitude_timeline,
                ..
            } => {
                if ranges_mm.len() != self.bins {
                    return Err(ReplayError::Bins {
                        expected: self.bins,
                        found: ranges_mm.len(),
                    });
                }
                let period_s = scan_period_s(self.last_scan_stamp_ms, *stamp_ms);
                self.last_scan_stamp_ms = Some(*stamp_ms);
                let attitude = attitude.map(to_attitude);
                let attitude_timeline = to_timeline(attitude_timeline);
                match self.mode {
                    ReplayMode::Wheel | ReplayMode::WheelMatched => {
                        // A scan stamped at or before the newest sample (a
                        // legacy recording or a repeated stamp) cannot wait for
                        // a bracket that already exists; keep the old
                        // newest-sample placement for it.
                        if let Some(pose) = self.pose_at(*stamp_ms) {
                            if self
                                .samples
                                .last()
                                .is_some_and(|last| *stamp_ms <= last.stamp_ms)
                            {
                                let scan = PendingScan {
                                    stamp_ms: *stamp_ms,
                                    period_s,
                                    ranges_mm: ranges_mm.clone(),
                                    attitude,
                                    attitude_timeline,
                                };
                                self.resolve_wheel_scan(&scan, pose)?;
                                return Ok(());
                            }
                        }
                        self.pending.push_back(PendingScan {
                            stamp_ms: *stamp_ms,
                            period_s,
                            ranges_mm: ranges_mm.clone(),
                            attitude,
                            attitude_timeline,
                        });
                    }
                    ReplayMode::Handheld | ReplayMode::Stationary => {
                        let projected = stationary_points(
                            ranges_mm,
                            period_s,
                            self.mount_yaw_deg,
                            self.mirror,
                            self.mount_z_m,
                            attitude,
                            &attitude_timeline,
                        );
                        if self.mode == ReplayMode::Handheld {
                            self.push_handheld(&projected)?;
                        } else {
                            let pose = self.pose;
                            self.integrate(pose, &projected)?;
                        }
                    }
                }
            }
            Record::Odom {
                stamp_ms,
                pos_l,
                pos_r,
                gyro_z_dps,
                ..
            } if matches!(self.mode, ReplayMode::Wheel | ReplayMode::WheelMatched) => {
                self.observe_odom(*stamp_ms, *pos_l, *pos_r, *gyro_z_dps);
                self.resolve_pending(*stamp_ms)?;
            }
            Record::Meta { .. }
            | Record::Odom { .. }
            | Record::Health { .. }
            | Record::Event { .. } => {}
        }
        Ok(())
    }

    fn integrate(&mut self, pose: Pose, projected: &ProjectedScan) -> Result<(), ReplayError> {
        let report = self
            .map
            .integrate_with_heights(pose, &projected.points, &projected.heights_m)
            .map_err(ReplayError::Map)?;
        self.stats.scans += 1;
        self.stats.rays += report.rays as u64;
        self.stats.free_updates += report.free_updates as u64;
        self.stats.occupied_updates += report.occupied_updates as u64;
        self.stats.outside += report.outside as u64;
        Ok(())
    }

    fn push_handheld(&mut self, projected: &ProjectedScan) -> Result<(), ReplayError> {
        let tracker = self
            .tracker
            .as_mut()
            .expect("handheld replay has a tracker");
        let Some(pose) = tracker
            .update(&projected.points)
            .map_err(ReplayError::Keyframe)?
        else {
            self.stats.skipped_scans += 1;
            return Ok(());
        };
        self.pose = pose;
        self.integrate(pose, projected)?;
        self.stats.pose = pose;
        Ok(())
    }

    fn resolve_wheel_scan(&mut self, scan: &PendingScan, pose: Pose) -> Result<(), ReplayError> {
        let projected = self.wheel_points(scan, pose);
        match self.mode {
            ReplayMode::Wheel => {
                let tracker = self
                    .map_tracker
                    .as_mut()
                    .expect("wheel replay has a map tracker");
                let pose = tracker.track(&self.map, &projected.points, pose);
                self.stats.matched_scans = tracker.matched_scans();
                self.stats.rejected_matches = tracker.rejected_matches();
                self.pose = pose;
                self.integrate(pose, &projected)?;
                self.record_loop_scan(pose, projected)?;
                self.stats.pose = pose;
            }
            ReplayMode::WheelMatched => {
                let tracker = self
                    .tracker
                    .as_mut()
                    .expect("matched wheel replay has a tracker");
                let Some(pose) = tracker
                    .update_with_prior(&projected.points, pose)
                    .map_err(ReplayError::Keyframe)?
                else {
                    self.stats.skipped_scans += 1;
                    return Ok(());
                };
                self.pose = pose;
                self.integrate(pose, &projected)?;
                self.record_loop_scan(pose, projected)?;
                self.stats.pose = pose;
            }
            ReplayMode::Handheld | ReplayMode::Stationary => unreachable!("wheel scan mode"),
        }
        Ok(())
    }

    /// Keeps the scan for pose-graph reconstruction and advances the loop
    /// detector when the tracked pose has moved far enough for a keyframe.
    fn record_loop_scan(
        &mut self,
        pose: Pose,
        projected: ProjectedScan,
    ) -> Result<(), ReplayError> {
        let Some(engine) = self.loop_engine.as_mut() else {
            return Ok(());
        };
        let mut added: Option<(usize, Pose)> = None;
        if engine.should_add_keyframe(&pose) {
            if let Some(keyframe) = engine
                .add_keyframe(&projected.points, pose)
                .map_err(ReplayError::Loop)?
            {
                if keyframe.closure.is_some() {
                    self.stats.loop_closures += 1;
                }
                added = Some((keyframe.node, pose));
            }
        }
        let (keyframe, relative) = if let Some((node, keyframe_pose)) = added {
            (Some(node), keyframe_pose.relative_to(pose))
        } else if let Some(node) = engine.last_node() {
            let keyframe_pose = engine.last_keyframe_pose().unwrap_or(pose);
            (Some(node), keyframe_pose.relative_to(pose))
        } else {
            (None, Pose::ZERO)
        };
        self.stored_scans.push(StoredScan {
            keyframe,
            relative,
            original_pose: pose,
            projected,
        });
        Ok(())
    }

    /// Projects one wheel-mode revolution in the robot frame at its stamp.
    ///
    /// Each bin is placed at the pose and chassis attitude of its own
    /// measurement time, matching `MissionState::project_wheel_scan_timed`.
    /// Recordings without a per-bin attitude timeline fall back to the single
    /// averaged attitude for every bin.
    fn wheel_points(&self, scan: &PendingScan, end_pose: Pose) -> ProjectedScan {
        let stamp_ms = scan.stamp_ms;
        let timeline_usable = self.motion_timeline_usable(stamp_ms);
        let fallback_rate = if timeline_usable {
            0.0
        } else {
            self.gyro_rate_at(midpoint_ms(stamp_ms, scan.period_s))
        };
        let pose_at_before = |seconds_before: f64| -> Pose {
            if timeline_usable {
                if seconds_before.is_finite() && seconds_before > 0.0 {
                    let elapsed_ms = (seconds_before * 1000.0).round() as u64;
                    self.pose_at(stamp_ms.saturating_sub(elapsed_ms))
                        .unwrap_or(end_pose)
                } else {
                    self.pose_at(stamp_ms).unwrap_or(end_pose)
                }
            } else {
                let seconds = if seconds_before.is_finite() {
                    seconds_before
                } else {
                    0.0
                };
                Pose {
                    x_m: 0.0,
                    y_m: 0.0,
                    yaw_rad: -fallback_rate * seconds,
                }
            }
        };
        let attitude_at_before = |seconds_before: f64| -> Option<Attitude> {
            attitude_at_before(&scan.attitude_timeline, seconds_before).or(scan.attitude)
        };
        project_scan_timed(
            &scan.ranges_mm,
            scan.period_s,
            self.mount_yaw_deg,
            self.mirror,
            self.mount_z_m,
            &pose_at_before,
            &attitude_at_before,
        )
    }

    /// True when the recent sample history can place the revolution ending at
    /// `stamp_ms` bin by bin instead of falling back to a midpoint gyro rate.
    fn motion_timeline_usable(&self, stamp_ms: u64) -> bool {
        if self.odometry.is_none() || self.samples.len() < 2 {
            return false;
        }
        let Some(first) = self.samples.first() else {
            return false;
        };
        let Some(last) = self.samples.last() else {
            return false;
        };
        stamp_ms >= first.stamp_ms
            && stamp_ms <= last.stamp_ms.saturating_add(MAX_TIMELINE_EXTRAPOLATION_MS)
    }

    fn resolve_pending(&mut self, up_to_ms: u64) -> Result<(), ReplayError> {
        while self
            .pending
            .front()
            .is_some_and(|scan| scan.stamp_ms <= up_to_ms)
        {
            let Some(scan) = self.pending.pop_front() else {
                break;
            };
            let pose = self.pose_at(scan.stamp_ms).unwrap_or(self.pose);
            self.resolve_wheel_scan(&scan, pose)?;
        }
        Ok(())
    }

    /// Pose at `stamp_ms` along the buffered sample history. A stamp between
    /// two samples interpolates; past the newest sample the newest pose is
    /// held, because an unbracketed revolution has no evidence of motion.
    fn pose_at(&self, stamp_ms: u64) -> Option<Pose> {
        let geometry = self.odometry.as_ref()?.geometry();
        let samples = &self.samples;
        let first = samples.first()?;
        if samples.len() == 1 || stamp_ms <= first.stamp_ms {
            return Some(first.pose);
        }
        for pair in samples.windows(2) {
            let (first, second) = (&pair[0], &pair[1]);
            if stamp_ms <= second.stamp_ms {
                return pose_between(&geometry, first, second, stamp_ms).or(Some(second.pose));
            }
        }
        Some(samples.last().expect("nonempty").pose)
    }

    fn gyro_rate_at(&self, stamp_ms: u64) -> f64 {
        let samples = &self.samples;
        let Some(first) = samples.first() else {
            return 0.0;
        };
        if samples.len() == 1 || stamp_ms <= first.stamp_ms {
            return first.yaw_rate_rad_s;
        }
        for pair in samples.windows(2) {
            if stamp_ms <= pair[1].stamp_ms {
                if let Some(rate) = yaw_rate_between(&pair[0], &pair[1], stamp_ms) {
                    return rate;
                }
                break;
            }
        }
        samples.last().expect("nonempty").yaw_rate_rad_s
    }

    fn push_sample(&mut self, sample: OdometrySample) {
        self.samples.push(sample);
        if self.samples.len() > SAMPLE_HISTORY {
            self.samples.remove(0);
        }
    }

    fn observe_odom(&mut self, stamp_ms: u64, pos_l: i32, pos_r: i32, gyro_z_dps: f32) {
        let Some(geometry) = self.odometry.as_ref().map(Odometry::geometry) else {
            return;
        };
        let yaw_rate = if gyro_z_dps.is_finite() {
            f64::from(gyro_z_dps).to_radians()
        } else {
            self.samples
                .last()
                .map_or(0.0, |sample| sample.yaw_rate_rad_s)
        };
        let current_pose = self.odometry.as_ref().expect("checked geometry").pose();
        let Some((at, left, right)) = self.last else {
            // The first sample only sets the baseline; no motion is claimed for
            // the interval that ended before the recording started.
            self.last = Some((stamp_ms, pos_l, pos_r));
            self.push_sample(OdometrySample {
                stamp_ms,
                left_ticks: pos_l,
                right_ticks: pos_r,
                yaw_rate_rad_s: yaw_rate,
                pose: current_pose,
            });
            return;
        };

        let dt_ms = stamp_ms.saturating_sub(at);
        let left_ticks = i64::from(pos_l.wrapping_sub(left));
        let right_ticks = i64::from(pos_r.wrapping_sub(right));
        let travel = left_ticks.unsigned_abs().max(right_ticks.unsigned_abs()) as f64
            * geometry.meters_per_tick();
        let rejected = dt_ms == 0 || dt_ms > MAX_STEP_MS || travel > MAX_STEP_M;
        if rejected {
            self.last = Some((stamp_ms, pos_l, pos_r));
            self.samples.clear();
            self.push_sample(OdometrySample {
                stamp_ms,
                left_ticks: pos_l,
                right_ticks: pos_r,
                yaw_rate_rad_s: yaw_rate,
                pose: current_pose,
            });
            self.stats.rejected_steps += 1;
            return;
        }

        let yaw_delta = yaw_rate * dt_ms as f64 / 1000.0;
        let pose = {
            let odometry = self.odometry.as_mut().expect("checked geometry");
            odometry.drive_with_yaw(left_ticks, right_ticks, yaw_delta)
        };
        self.last = Some((stamp_ms, pos_l, pos_r));
        self.stats.odom_samples += 1;
        if self.mode == ReplayMode::Wheel {
            self.stats.pose = pose;
        }
        self.push_sample(OdometrySample {
            stamp_ms,
            left_ticks: pos_l,
            right_ticks: pos_r,
            yaw_rate_rad_s: yaw_rate,
            pose,
        });
    }

    /// Redraws the map from every stored scan at its globally corrected pose
    /// and refreshes the integration counters.
    fn rebuild_optimized_map(
        &mut self,
        engine: &LoopClosureEngine,
        report: &xbot_nav_core::OptimizationReport,
    ) -> Result<(), ReplayError> {
        let spec = self.map.spec();
        let map_config = self.map.config();
        let mut map = OccupancyMap::new(spec, map_config).map_err(ReplayError::Map)?;
        self.stats.scans = 0;
        self.stats.rays = 0;
        self.stats.free_updates = 0;
        self.stats.occupied_updates = 0;
        self.stats.outside = 0;
        let mut last_pose = self.stats.pose;
        for stored in &self.stored_scans {
            let pose = match stored.keyframe {
                Some(node) => engine
                    .pose(node)
                    .unwrap_or(stored.original_pose)
                    .compose(stored.relative),
                None => stored.original_pose,
            };
            let integrated = map
                .integrate_with_heights(pose, &stored.projected.points, &stored.projected.heights_m)
                .map_err(ReplayError::Map)?;
            self.stats.scans += 1;
            self.stats.rays += integrated.rays as u64;
            self.stats.free_updates += integrated.free_updates as u64;
            self.stats.occupied_updates += integrated.occupied_updates as u64;
            self.stats.outside += integrated.outside as u64;
            last_pose = pose;
        }
        self.map = map;
        self.stats.pose = last_pose;
        self.stats.graph_iterations = report.iterations;
        self.stats.graph_converged = report.converged;
        self.stats.graph_correction_m = report.max_correction_m;
        self.stats.graph_correction_rad = report.max_correction_rad;
        Ok(())
    }

    /// Ends the replay and yields the map with its counters.
    ///
    /// Scans still waiting for a following wheel sample are placed at the last
    /// integrated sample pose: the recording ended before the robot's next
    /// sample, and inventing motion past the last observation would misplace
    /// the final revolution.
    pub fn finish(mut self) -> Result<(OccupancyMap, ReplayStats), ReplayError> {
        while let Some(scan) = self.pending.pop_front() {
            let pose = self
                .samples
                .last()
                .map(|sample| sample.pose)
                .unwrap_or(self.pose);
            self.resolve_wheel_scan(&scan, pose)?;
        }
        if let Some(mut engine) = self.loop_engine.take() {
            self.stats.keyframes = engine.keyframe_count() as u64;
            if engine.loop_edges() > 0 {
                let report = engine
                    .optimize(&OptimizeConfig::default())
                    .map_err(ReplayError::Loop)?;
                self.rebuild_optimized_map(&engine, &report)?;
            }
        }
        let heights = self.map.height_stats();
        self.stats.height_cells = heights.cells;
        self.stats.height_layers = heights.used_layers();
        self.stats.height_min_m = heights.min_m;
        self.stats.height_max_m = heights.max_m;
        Ok((self.map, self.stats))
    }
}

fn to_attitude(attitude: xbot_record::ScanAttitude) -> Attitude {
    Attitude {
        pitch_rad: attitude.pitch_rad,
        roll_rad: attitude.roll_rad,
    }
}

fn to_timeline(samples: &[ScanAttitudeSample]) -> Vec<AttitudePoint> {
    samples
        .iter()
        .map(|sample| AttitudePoint {
            offset_ms: sample.offset_ms,
            attitude: Attitude {
                pitch_rad: sample.pitch_rad,
                roll_rad: sample.roll_rad,
            },
        })
        .collect()
}

/// Projects a bench/handheld revolution at one pose, using the per-bin
/// attitude when the recording has one and the legacy single attitude when it
/// does not.
#[allow(clippy::too_many_arguments)]
fn stationary_points(
    ranges_mm: &[u16],
    period_s: f64,
    mount_yaw_deg: f64,
    mirror: bool,
    mount_z_m: f64,
    attitude: Option<Attitude>,
    attitude_timeline: &[AttitudePoint],
) -> ProjectedScan {
    let attitude_at = |seconds_before: f64| -> Option<Attitude> {
        attitude_at_before(attitude_timeline, seconds_before).or(attitude)
    };
    project_scan_timed(
        ranges_mm,
        period_s,
        mount_yaw_deg,
        mirror,
        mount_z_m,
        &|_| Pose::ZERO,
        &attitude_at,
    )
}

fn midpoint_ms(stamp_ms: u64, period_s: f64) -> u64 {
    let period_ms = if period_s.is_finite() && period_s > 0.0 {
        (period_s * 1000.0).round() as u64
    } else {
        0
    };
    stamp_ms.saturating_sub(period_ms / 2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::TAU;
    use xbot_nav_core::Point;
    use xbot_record::{ScanAttitude, ScanAttitudeSample, ScanInfo};

    const BINS: usize = 720;

    fn scan_info() -> ScanInfo {
        ScanInfo {
            bins: BINS,
            min_range_mm: 30,
            max_range_mm: 8000,
            mirror: true,
            mount_yaw_deg: 0.0,
            mount_z_m: 0.0,
        }
    }

    fn odom_info() -> OdomInfo {
        OdomInfo {
            wheel_radius_m: Some(0.0825),
            wheelbase_m: Some(0.4),
            ticks_per_rev: Some(1024),
        }
    }

    fn config() -> ReplayConfig {
        ReplayConfig {
            grid: GridSpec::new(Point::new(-4.0, -3.0), 0.05, 160, 120).expect("grid"),
            map: MapConfig::default(),
            start: Pose::ZERO,
            mode: ReplayMode::Wheel,
        }
    }

    fn config_with_mode(mode: ReplayMode) -> ReplayConfig {
        ReplayConfig { mode, ..config() }
    }

    fn uncalibrated_odom_info() -> OdomInfo {
        OdomInfo {
            wheel_radius_m: Some(0.0825),
            wheelbase_m: None,
            ticks_per_rev: None,
        }
    }

    fn room_scan(pose: Pose) -> Record {
        room_scan_at(pose, 0)
    }

    fn room_scan_at(pose: Pose, stamp_ms: u64) -> Record {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        let ranges: Vec<u16> = (0..BINS)
            .map(|beam| {
                let angle = pose.yaw_rad + beam as f64 * TAU / BINS as f64;
                (room.range(origin, angle) * 1000.0).round() as u16
            })
            .collect();
        Record::scan(stamp_ms, 0, 1, BINS as u32, ranges, vec![0; BINS])
    }

    fn replay() -> Replay {
        Replay::new(scan_info(), odom_info(), config()).expect("replay")
    }

    fn ticks_for(meters: f64) -> i32 {
        let geometry = WheelGeometry::new(0.0825, 0.4, 1024).expect("geometry");
        (meters / geometry.meters_per_tick()).round() as i32
    }

    /// One revolution with a single return straight ahead, so the endpoint
    /// tells exactly where the replay thinks the robot is.
    fn forward_scan(range_mm: u16) -> Record {
        let mut ranges = vec![0u16; BINS];
        ranges[0] = range_mm;
        Record::scan(200, 0, 1, 1, ranges, vec![0])
    }

    #[test]
    fn a_straight_step_moves_the_pose_without_a_gyro() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.2);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("step");

        let (_, stats) = replay.finish().expect("finish");
        assert_eq!(stats.odom_samples, 1);
        assert!((stats.pose.x_m - 0.2).abs() < 1e-4);
        assert!(stats.pose.y_m.abs() < 1e-9);
        assert!(stats.pose.yaw_rad.abs() < 1e-9);
    }

    #[test]
    fn heading_comes_from_the_gyro() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        // 90 degrees per second for 100 ms is 9 degrees.
        replay.push(&Record::odom(100, 0, 0, 90.0)).expect("turn");

        let (_, stats) = replay.finish().expect("finish");
        let expected = core::f64::consts::PI / 20.0;
        assert!((stats.pose.yaw_rad - expected).abs() < 1e-9);
    }

    #[test]
    fn wheel_replay_deskews_returns_by_the_gyro_rate() {
        let mut scan = scan_info();
        scan.mount_yaw_deg = 0.0;
        let mut replay = Replay::new(scan, odom_info(), config()).expect("replay");
        replay.push(&Record::odom(0, 0, 0, 90.0)).expect("baseline");
        // Side return at bin 360 (half a turn before the stamped end under
        // mirrored bins): 9 degrees of CCW yaw over 100 ms moves it 4.5
        // degrees clockwise in the end-of-revolution frame.
        let mut ranges = vec![0u16; BINS];
        ranges[360] = 1000;
        for index in 1..=5 {
            replay
                .push(&Record::scan(
                    index * 100,
                    0,
                    1,
                    1,
                    ranges.clone(),
                    vec![0; BINS],
                ))
                .expect("scan");
        }
        let (map, _) = replay.finish().expect("finish");
        let occupied = map.occupied_points();
        assert!(
            occupied
                .iter()
                .any(|point| (point.x_m + 0.975).abs() < 0.04 && (point.y_m - 0.075).abs() < 0.04),
            "{occupied:?}"
        );
        assert!(
            !occupied.iter().any(|point| point.y_m.abs() < 0.02),
            "undeskewed endpoint: {occupied:?}"
        );
    }

    #[test]
    fn replay_projects_recorded_tilt_and_drops_floor_returns() {
        let mut tilted_scan_info = scan_info();
        tilted_scan_info.mount_z_m = 0.375;
        let mut ranges = vec![0u16; BINS];
        ranges[0] = 3000;
        let attitude = ScanAttitude {
            pitch_rad: 10.0_f64.to_radians(),
            roll_rad: 0.0,
        };
        let tilted =
            Record::scan_with_attitude(200, 0, 1, 1, ranges.clone(), vec![0; BINS], Some(attitude));

        let mut tilted_replay =
            Replay::new(tilted_scan_info, odom_info(), config()).expect("tilted replay");
        tilted_replay
            .push(&Record::odom(0, 0, 0, 0.0))
            .expect("baseline");
        for _ in 0..3 {
            tilted_replay.push(&tilted).expect("tilted scan");
        }
        let (tilted_map, _) = tilted_replay.finish().expect("finish");
        assert!(
            tilted_map.occupied_points().is_empty(),
            "floor hit survived: {:?}",
            tilted_map.occupied_points()
        );

        let level = Record::scan(200, 0, 1, 1, ranges, vec![0; BINS]);
        let mut level_replay =
            Replay::new(tilted_scan_info, odom_info(), config()).expect("level replay");
        level_replay
            .push(&Record::odom(0, 0, 0, 0.0))
            .expect("baseline");
        for _ in 0..3 {
            level_replay.push(&level).expect("level scan");
        }
        let (level_map, _) = level_replay.finish().expect("finish");
        assert!(
            !level_map.occupied_points().is_empty(),
            "level scan should mark the wall"
        );
    }

    #[test]
    fn replay_applies_per_bin_attitude_from_the_timeline() {
        let mut tilted_scan_info = scan_info();
        tilted_scan_info.mount_z_m = 0.375;
        let mut ranges = vec![0u16; BINS];
        ranges[0] = 3000;
        ranges[360] = 3000;
        let timeline = vec![
            ScanAttitudeSample {
                offset_ms: -100,
                pitch_rad: 0.0,
                roll_rad: 0.0,
            },
            ScanAttitudeSample {
                offset_ms: 0,
                pitch_rad: 10.0_f64.to_radians(),
                roll_rad: 0.0,
            },
        ];
        let scan = Record::scan_with_attitude_timeline(
            200,
            0,
            1,
            2,
            ranges,
            vec![0; BINS],
            None,
            timeline,
        );
        let mut replay =
            Replay::new(tilted_scan_info, odom_info(), config()).expect("tilted replay");
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        for _ in 0..3 {
            replay.push(&scan).expect("scan");
        }
        let (map, stats) = replay.finish().expect("finish");
        let occupied = map.occupied_points();
        // Bin 0 is measured at the stamp with 10 deg pitch and hits the floor;
        // bin 360 is 50 ms earlier when the chassis was level and survives.
        assert_eq!(occupied.len(), 1, "{occupied:?}");
        assert!(occupied[0].x_m < -2.9 && occupied[0].x_m > -3.1);
        assert!(occupied[0].y_m.abs() < 0.05);
        assert_eq!(stats.height_cells, 1);
        assert_eq!(stats.height_layers, 1);
        assert!(stats.height_min_m.is_some_and(|z| (z - 0.375).abs() < 0.01));
        assert!(stats.height_max_m.is_some_and(|z| (z - 0.375).abs() < 0.01));
    }

    #[test]
    fn wheel_replay_deskews_translation_across_the_revolution() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.1);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("step");
        let mut ranges = vec![0u16; BINS];
        ranges[360] = 1000;
        for _ in 0..3 {
            replay
                .push(&Record::scan(100, 0, 1, 1, ranges.clone(), vec![0; BINS]))
                .expect("scan");
        }
        let (map, stats) = replay.finish().expect("finish");
        assert!((stats.pose.x_m - 0.1).abs() < 1e-3);
        let occupied = map.occupied_points();
        assert!(
            occupied
                .iter()
                .any(|point| (point.x_m + 0.95).abs() < 0.03 && point.y_m.abs() < 0.03),
            "{occupied:?}"
        );
        assert!(
            !occupied.iter().any(|point| (point.x_m + 0.9).abs() < 0.01),
            "undeskewed translation: {occupied:?}"
        );
    }

    #[test]
    fn an_impossible_gap_is_rejected_and_rebaselined() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        replay
            .push(&Record::odom(600, 1000, 1000, 0.0))
            .expect("gap");
        replay
            .push(&Record::odom(700, 1000, 1000, 0.0))
            .expect("still");

        let (_, stats) = replay.finish().expect("finish");
        assert_eq!(stats.rejected_steps, 1);
        // The zero-distance sample after the gap is a valid step: it claims no
        // motion, so it must not be counted as a rejection.
        assert_eq!(stats.odom_samples, 1);
        assert!(stats.pose.x_m.abs() < 1e-9);
    }

    #[test]
    fn a_scan_lands_at_the_replayed_pose() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.5);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("step");
        // Three revolutions: the default map needs 0.9 of evidence to call a
        // cell occupied, and one hit is 0.4.
        for _ in 0..3 {
            replay.push(&forward_scan(2000)).expect("scan");
        }

        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 3);
        assert!(stats.rays >= 1);
        // The return is two metres ahead of the replayed pose, not of the
        // origin: a map drawn at the wrong pose would fail here.
        let expected = Point::new(0.5 + 2.0, 0.0);
        assert_eq!(
            map.state(expected),
            Some(xbot_nav_core::CellState::Occupied)
        );
        assert_ne!(
            map.state(Point::new(2.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_scan_between_wheel_samples_uses_the_interpolated_pose() {
        // The step from 0 to 100 ms covers 0.5 m; the revolution stamps at
        // 50 ms and arrives before the wheel sample that brackets it. It must
        // be drawn 0.25 m ahead, not at the previous sample's origin.
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.5);
        let mut scan = forward_scan(2000);
        if let Record::Scan { stamp_ms, .. } = &mut scan {
            *stamp_ms = 50;
        }
        for _ in 0..3 {
            replay.push(&scan).expect("pending scan");
        }
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("bracket");

        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 3);
        let expected = Point::new(0.25 + 2.0, 0.0);
        assert_eq!(
            map.state(expected),
            Some(xbot_nav_core::CellState::Occupied)
        );
        assert_ne!(
            map.state(Point::new(2.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_scan_arriving_after_its_bracket_still_interpolates() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.5);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("bracket");
        let mut scan = forward_scan(2000);
        if let Record::Scan { stamp_ms, .. } = &mut scan {
            *stamp_ms = 50;
        }
        for _ in 0..3 {
            replay.push(&scan).expect("late scan");
        }
        let (map, _) = replay.finish().expect("finish");
        assert_eq!(
            map.state(Point::new(0.25 + 2.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_scan_with_the_wrong_bin_count_is_refused() {
        let mut replay = replay();
        let record = Record::scan(0, 0, 1, 1, vec![1000; BINS / 2], vec![0; BINS / 2]);
        assert_eq!(
            replay.push(&record),
            Err(ReplayError::Bins {
                expected: BINS,
                found: BINS / 2,
            })
        );
    }

    #[test]
    fn health_and_events_change_nothing() {
        let mut replay = replay();
        replay
            .push(&Record::health(0, 1, 2, 3, 10, 1, 0.5))
            .expect("health");
        replay
            .push(&Record::event(0, "armed".to_owned()))
            .expect("event");
        let (_, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 0);
        assert_eq!(stats.odom_samples, 0);
    }

    #[test]
    fn wheel_matching_corrects_a_small_odometry_error() {
        let mut replay = Replay::new(
            scan_info(),
            odom_info(),
            config_with_mode(ReplayMode::WheelMatched),
        )
        .expect("matched replay");
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        // The wheels over-report the step: scan matching should pull the pose
        // back from 0.2 m to the true 0.12 m.
        let ticks = ticks_for(0.08);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("odometry");
        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        replay.push(&room_scan(truth)).expect("second scan");

        let (_, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 2);
        assert!(stats.pose.x_m > 0.10, "{:?}", stats.pose);
        assert!(stats.pose.distance_to(&truth) < 0.03, "{:?}", stats.pose);
    }

    #[test]
    fn wheel_replay_corrects_accumulated_odometry_drift_against_the_map() {
        // The first eight revolutions track truth, then the wheels start
        // over-reporting every step by 0.04 m. Raw odometry accumulates 0.32 m
        // of error; the mapped walls must keep the pose on the true path.
        let mut replay = replay();
        let steps = 16u64;
        let step = 0.08;
        let biased_steps = 8u64;
        let odom_bias = 0.04;
        let per_tick = WheelGeometry::new(0.0825, 0.4, 1024)
            .expect("geometry")
            .meters_per_tick();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        for index in 0..steps {
            let stamp = index * 100;
            if index > 0 {
                let odom_x =
                    step * index as f64 + odom_bias * index.saturating_sub(biased_steps) as f64;
                let ticks = (odom_x / per_tick).round() as i32;
                replay
                    .push(&Record::odom(stamp, ticks, ticks, 0.0))
                    .expect("odometry");
            }
            let truth = Pose {
                x_m: step * index as f64,
                y_m: 0.0,
                yaw_rad: 0.0,
            };
            replay.push(&room_scan_at(truth, stamp)).expect("scan");
        }
        let truth = Pose {
            x_m: step * (steps - 1) as f64,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let odom_end = Pose {
            x_m: truth.x_m + odom_bias * (steps - 1 - biased_steps) as f64,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, steps);
        assert!(
            stats.pose.distance_to(&truth) < 0.05,
            "pose {:?} truth {truth:?}",
            stats.pose
        );
        assert!(stats.matched_scans > 0, "no scan match was accepted");
        assert!(
            stats.matched_scans + stats.rejected_matches <= stats.scans,
            "tracker counters exceed integrated scans"
        );
        assert!(
            stats.pose.distance_to(&truth) < stats.pose.distance_to(&odom_end),
            "pose {:?}",
            stats.pose
        );
        // East wall near x = 3 at the end of the run must still be a clean
        // wall, not a smeared band.
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn wheel_replay_closes_a_twenty_metre_loop_and_rebuilds_the_map() {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-4.0, -4.0), Point::new(4.0, 4.0))
                .expect("room");
        let radius = 20.0 / TAU;
        let steps = 40usize;
        let true_step = TAU / steps as f64;
        let gyro_dps = (true_step * 1.02 / 0.1).to_degrees() as f32;
        let start = Pose {
            x_m: radius,
            y_m: 0.0,
            yaw_rad: core::f64::consts::FRAC_PI_2,
        };
        let grid = GridSpec::new(Point::new(-4.5, -4.5), 0.05, 180, 180).expect("grid");
        let config = ReplayConfig {
            grid,
            map: MapConfig::default(),
            start,
            mode: ReplayMode::Wheel,
        };
        let mut replay = Replay::new(scan_info(), odom_info(), config).expect("replay");
        replay
            .push(&Record::odom(0, 0, 0, gyro_dps))
            .expect("baseline");
        let per_tick = WheelGeometry::new(0.0825, 0.4, 1024)
            .expect("geometry")
            .meters_per_tick();
        let step_ticks = (0.5 / per_tick).round() as i32;
        let scan_at = |angle: f64, stamp_ms: u64| -> Record {
            let pose = Pose {
                x_m: radius * angle.cos(),
                y_m: radius * angle.sin(),
                yaw_rad: angle + core::f64::consts::FRAC_PI_2,
            };
            let origin = Point::new(pose.x_m, pose.y_m);
            let ranges: Vec<u16> = (0..BINS)
                .map(|beam| {
                    let theta = pose.yaw_rad + beam as f64 * TAU / BINS as f64;
                    (room.range(origin, theta) * 1000.0).round() as u16
                })
                .collect();
            Record::scan(stamp_ms, 0, 1, BINS as u32, ranges, vec![0; BINS])
        };
        replay.push(&scan_at(0.0, 0)).expect("start scan");
        let mut ticks = 0i32;
        for step in 1..=steps {
            ticks += step_ticks;
            replay
                .push(&Record::odom(step as u64 * 100, ticks, ticks, gyro_dps))
                .expect("odom");
            replay
                .push(&scan_at(step as f64 * true_step, step as u64 * 100))
                .expect("scan");
        }
        let (_map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, steps as u64 + 1);
        assert!(
            stats.loop_closures > 0,
            "no loop closure detected: {stats:?}"
        );
        assert!(stats.graph_iterations > 0, "{stats:?}");
        assert!(stats.graph_correction_m > 0.01, "{stats:?}");
        assert!(
            stats.pose.distance_to(&start) < 0.2,
            "corrected pose {:?} start {start:?}",
            stats.pose
        );
    }

    #[test]
    fn handheld_matching_needs_no_wheel_geometry_and_ignores_odometry() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        // A wild odometry sample must not move a hand-carried replay.
        replay
            .push(&Record::odom(100, 10_000, 10_000, 90.0))
            .expect("odom ignored");

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.03,
        };
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        replay.push(&room_scan(truth)).expect("second scan");
        replay.push(&room_scan(truth)).expect("third scan");

        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.odom_samples, 0);
        assert_eq!(stats.skipped_scans, 0);
        assert_eq!(stats.scans, 3);
        assert!(stats.pose.distance_to(&truth) < 0.02, "{:?}", stats.pose);
        assert!(
            stats.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            stats.pose
        );
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn handheld_mode_skips_a_partial_first_revolution() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        let mut partial = room_scan(Pose::ZERO);
        if let Record::Scan { ranges_mm, .. } = &mut partial {
            for range in &mut ranges_mm[BINS / 2..] {
                *range = 0;
            }
        }
        replay.push(&partial).expect("partial first scan");
        for _ in 0..3 {
            replay.push(&room_scan(Pose::ZERO)).expect("full scan");
        }
        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.skipped_scans, 1);
        assert_eq!(stats.scans, 3);
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
        assert_eq!(
            map.state(Point::new(-3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn handheld_mode_skips_scans_with_too_few_returns() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        let empty = Record::scan(100, 0, 1, 0, vec![0; BINS], vec![0; BINS]);
        replay.push(&empty).expect("empty scan");
        let (_, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 1);
        assert_eq!(stats.skipped_scans, 1);
    }

    #[test]
    fn stationary_mode_integrates_every_revolution_at_the_start_pose() {
        let start = Pose {
            x_m: 0.5,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let config = ReplayConfig {
            start,
            mode: ReplayMode::Stationary,
            ..config()
        };
        let mut replay =
            Replay::new(scan_info(), uncalibrated_odom_info(), config).expect("stationary replay");
        replay
            .push(&Record::odom(0, 0, 0, 90.0))
            .expect("odom ignored");
        // In stationary mode the pose never moves: every revolution belongs to
        // the point where the operator set the sensor down.
        for _ in 0..3 {
            replay.push(&room_scan(start)).expect("scan");
        }
        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.odom_samples, 0);
        assert_eq!(stats.scans, 3);
        assert_eq!(stats.pose, start);
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn an_uncalibrated_or_unusable_run_is_refused() {
        let mut odom = odom_info();
        odom.wheelbase_m = None;
        assert_eq!(
            Replay::new(scan_info(), odom, config()).unwrap_err(),
            ReplayError::Uncalibrated
        );

        let mut odom = odom_info();
        odom.ticks_per_rev = Some(0);
        assert_eq!(
            Replay::new(scan_info(), odom, config()).unwrap_err(),
            ReplayError::Geometry(GeometryError::Ticks)
        );

        let config = ReplayConfig {
            start: Pose {
                x_m: f64::NAN,
                ..Pose::ZERO
            },
            ..config()
        };
        assert_eq!(
            Replay::new(scan_info(), odom_info(), config).unwrap_err(),
            ReplayError::Start
        );
    }

    #[test]
    fn a_full_revolution_marks_the_walls_of_a_room() {
        // A hand-built corridor: every beam sees a wall 1 m away. A full
        // revolution must fill the ring at radius 1 and leave the centre free.
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ranges: Vec<u16> = (0..BINS).map(|_| 1000).collect();
        let record = Record::scan(100, 0, 1, BINS as u32, ranges, vec![0; BINS]);
        for _ in 0..3 {
            replay.push(&record).expect("scan");
        }

        let (map, stats) = replay.finish().expect("finish");
        assert_eq!(stats.scans, 3);
        for step in 0..8 {
            let angle = step as f64 * TAU / 8.0;
            let wall = Point::new(angle.cos(), angle.sin());
            assert_eq!(
                map.state(wall),
                Some(xbot_nav_core::CellState::Occupied),
                "beam {step}"
            );
            let inside = Point::new(0.5 * angle.cos(), 0.5 * angle.sin());
            assert_eq!(
                map.state(inside),
                Some(xbot_nav_core::CellState::Free),
                "inside {step}"
            );
        }
    }
}
