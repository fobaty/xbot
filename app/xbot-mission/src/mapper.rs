//! Live bench mapping of the newest LiDAR revolutions.
//!
//! This is a temporary test-rig aid for a bare LiDAR on the test Pi, not the
//! robot mapping path: without calibrated wheel odometry it either integrates
//! every revolution at the start pose or tracks the sensor with the same
//! hand-carried matcher `xbot-map --handheld` uses. The robot path stays a
//! recorded run replayed with wheel odometry. The task never touches control
//! and only publishes a preview and counters for the page.

use std::collections::{HashSet, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::sync::Notify;
use tokio::time::MissedTickBehavior;
use xbot_nav_core::{
    points_from_ranges, GridSpec, HandheldTracker, MapConfig, OccupancyMap, Point, Pose,
};

use crate::config::{MappingConfig, MappingMode};
use crate::mapview::{LiveMapView, MotionArrow};
use crate::state::{MappingReport, MissionState, LIDAR_BINS};

/// How often the bitmap is rebuilt while scans keep arriving. The page polls
/// at 4 Hz and only needs a preview, while building the view walks every cell.
const VIEW_PERIOD: Duration = Duration::from_millis(250);

/// Fallback wake-up for the loop when a scan notification is missed.
const POLL_PERIOD: Duration = Duration::from_millis(100);

/// Occupancy thresholds for the bench preview. The production map needs three
/// hits before a cell turns occupied, which hides a hand or a person crossing
/// a beam for a scan or two; one return marks the cell here and a clean pass
/// clears it after a short trail. The robot map keeps the default policy.
const BENCH_MAP_CONFIG: MapConfig = MapConfig {
    occupied_log_odds: 1.0,
    free_log_odds: -0.1,
    min_log_odds: -2.0,
    max_log_odds: 2.0,
    occupied_threshold: 0.5,
    free_threshold: -0.8,
};

/// Hits after which an endpoint cell is treated as a static surface rather
/// than part of a moving cluster. A walking body crosses a 5 cm cell in one
/// or two scans; a wall is hit every scan.
const PERSISTENT_HITS: u16 = 12;

/// Scans skipped before motion detection starts, so every wall has reached
/// `PERSISTENT_HITS` and is not reported as a fresh cluster.
const WARMUP_SCANS: u64 = 15;

/// Clusters smaller than this are noise specks; larger ones are map-wide
/// artefacts rather than one body.
const MIN_CLUSTER_CELLS: usize = 4;
const MAX_CLUSTER_CELLS: usize = 240;

/// Nearest-centroid gate for associating a cluster with an existing track.
const TRACK_GATE_M: f64 = 0.8;

/// Scans a track may go unmatched before it is dropped.
const TRACK_MISSED_SCANS: u32 = 8;

/// Window over which a track's velocity is measured. Averaging over half a
/// second suppresses the one-cell jitter of a 5 cm grid.
const MOTION_WINDOW_MS: u64 = 500;

/// Fewest milliseconds between the oldest and newest sample for a velocity.
const MOTION_MIN_SPAN_MS: u64 = 150;

/// Speed above which a track is drawn as moving with a direction arrow.
const MOTION_MIN_SPEED_MPS: f64 = 0.12;

/// A connected group of transient return cells in the latest scan.
struct MotionCluster {
    cells: Vec<(usize, usize)>,
    x_m: f64,
    y_m: f64,
}

/// One moving body followed across scans.
#[derive(Clone, Debug)]
struct MotionTrack {
    x_m: f64,
    y_m: f64,
    samples: Vec<(u64, f64, f64)>,
    cells: Vec<(usize, usize)>,
    vx_mps: f64,
    vy_mps: f64,
    missed: u32,
}

/// Owns the map, the pose policy and the moving-return detector for one live
/// mapping session.
struct LiveMapper {
    mode: MappingMode,
    map: OccupancyMap,
    tracker: Option<HandheldTracker>,
    pose: Pose,
    scans: u64,
    skipped_scans: u64,
    rays: u64,
    occupied_updates: u64,
    free_updates: u64,
    outside: u64,
    revision: u64,
    /// Per-cell endpoint hits, saturated at `PERSISTENT_HITS`.
    hit_counts: Vec<u16>,
    /// Cells currently belonging to a moving track.
    motion_cells: Vec<(usize, usize)>,
    tracks: Vec<MotionTrack>,
    arrows: Vec<MotionArrow>,
}

impl LiveMapper {
    fn new(config: &MappingConfig, bins: usize) -> Result<Self, String> {
        let spec = GridSpec::new(
            Point::new(config.origin_m[0], config.origin_m[1]),
            config.resolution_m,
            config.cells[0],
            config.cells[1],
        )
        .map_err(|error| format!("grid: {error}"))?;
        let cells = spec.width() * spec.height();
        let map =
            OccupancyMap::new(spec, BENCH_MAP_CONFIG).map_err(|error| format!("map: {error}"))?;
        let tracker = (config.mode == MappingMode::Handheld)
            .then(|| HandheldTracker::new(Pose::ZERO, bins, spec.resolution_m()));
        Ok(Self {
            mode: config.mode,
            map,
            tracker,
            pose: Pose::ZERO,
            scans: 0,
            skipped_scans: 0,
            rays: 0,
            occupied_updates: 0,
            free_updates: 0,
            outside: 0,
            revision: 0,
            hit_counts: vec![0; cells],
            motion_cells: Vec::new(),
            tracks: Vec::new(),
            arrows: Vec::new(),
        })
    }

    /// Feeds one revolution and reports whether the map changed.
    fn push(&mut self, points: &[Point], stamp_ms: u64) -> Result<bool, String> {
        match self.mode {
            MappingMode::Stationary => {
                self.integrate(self.pose, points)?;
                self.detect_motion(self.pose, points, stamp_ms);
                Ok(true)
            }
            MappingMode::Handheld => {
                let tracker = self
                    .tracker
                    .as_mut()
                    .expect("handheld mapper has a tracker");
                let pose = tracker
                    .update(points)
                    .map_err(|error| format!("keyframe: {error}"))?;
                let Some(pose) = pose else {
                    self.skipped_scans += 1;
                    return Ok(false);
                };
                self.pose = pose;
                self.integrate(pose, points)?;
                self.detect_motion(pose, points, stamp_ms);
                Ok(true)
            }
        }
    }

    fn integrate(&mut self, pose: Pose, points: &[Point]) -> Result<(), String> {
        let report = self
            .map
            .integrate(pose, points)
            .map_err(|error| format!("map: {error}"))?;
        self.scans += 1;
        self.rays += report.rays as u64;
        self.free_updates += report.free_updates as u64;
        self.occupied_updates += report.occupied_updates as u64;
        self.outside += report.outside as u64;
        self.revision += 1;
        Ok(())
    }

    /// Finds transient endpoint clusters, follows them and refreshes the
    /// moving-cell mask and arrows. Static surfaces are those hit on
    /// `PERSISTENT_HITS` scans; a body that stays still long enough becomes
    /// part of the static map instead of a moving target.
    fn detect_motion(&mut self, pose: Pose, points: &[Point], stamp_ms: u64) {
        self.motion_cells.clear();
        self.arrows.clear();

        let spec = self.map.spec();
        let width = spec.width();
        let height = spec.height();
        let mut hit_cells: Vec<u32> = Vec::with_capacity(points.len());
        for point in points {
            if !point.is_finite() {
                continue;
            }
            let world = pose.transform(*point);
            if let Some((x, y)) = spec.cell_of(world) {
                hit_cells.push((y * width + x) as u32);
            }
        }
        hit_cells.sort_unstable();
        hit_cells.dedup();

        for &index in &hit_cells {
            let slot = &mut self.hit_counts[index as usize];
            *slot = (*slot + 1).min(PERSISTENT_HITS);
        }
        if self.scans <= WARMUP_SCANS {
            self.tracks.clear();
            return;
        }
        let mut candidates = Vec::new();
        for &index in &hit_cells {
            if self.hit_counts[index as usize] < PERSISTENT_HITS {
                let index = index as usize;
                candidates.push((index % width, index / width));
            }
        }

        let origin = spec.origin();
        let resolution = spec.resolution_m();
        let mut remaining: HashSet<(usize, usize)> = candidates.into_iter().collect();
        let mut clusters = Vec::new();
        while let Some(&start) = remaining.iter().next() {
            remaining.remove(&start);
            let mut queue = VecDeque::new();
            queue.push_back(start);
            let mut cells = Vec::new();
            while let Some((cx, cy)) = queue.pop_front() {
                cells.push((cx, cy));
                for dy in -1isize..=1 {
                    for dx in -1isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = cx as isize + dx;
                        let ny = cy as isize + dy;
                        if nx < 0 || ny < 0 || nx as usize >= width || ny as usize >= height {
                            continue;
                        }
                        let neighbor = (nx as usize, ny as usize);
                        if remaining.remove(&neighbor) {
                            queue.push_back(neighbor);
                        }
                    }
                }
            }
            if cells.len() < MIN_CLUSTER_CELLS || cells.len() > MAX_CLUSTER_CELLS {
                continue;
            }
            let count = cells.len() as f64;
            let x_m = cells
                .iter()
                .map(|&(cx, _)| origin.x_m + (cx as f64 + 0.5) * resolution)
                .sum::<f64>()
                / count;
            let y_m = cells
                .iter()
                .map(|&(_, cy)| origin.y_m + (cy as f64 + 0.5) * resolution)
                .sum::<f64>()
                / count;
            clusters.push(MotionCluster { cells, x_m, y_m });
        }
        clusters.sort_by_key(|cluster| std::cmp::Reverse(cluster.cells.len()));

        let existing_tracks = self.tracks.len();
        let mut matched = vec![false; existing_tracks];
        for cluster in clusters {
            let mut best = None;
            for (index, track) in self.tracks.iter().enumerate().take(existing_tracks) {
                if matched[index] {
                    continue;
                }
                let distance = (track.x_m - cluster.x_m).hypot(track.y_m - cluster.y_m);
                if distance <= TRACK_GATE_M && best.is_none_or(|(_, d): (usize, f64)| distance < d)
                {
                    best = Some((index, distance));
                }
            }
            if let Some((index, _)) = best {
                matched[index] = true;
                let track = &mut self.tracks[index];
                track.x_m = cluster.x_m;
                track.y_m = cluster.y_m;
                track.cells = cluster.cells;
                track.missed = 0;
                update_track(track, stamp_ms);
            } else {
                let mut track = MotionTrack {
                    x_m: cluster.x_m,
                    y_m: cluster.y_m,
                    samples: Vec::new(),
                    cells: cluster.cells,
                    vx_mps: 0.0,
                    vy_mps: 0.0,
                    missed: 0,
                };
                update_track(&mut track, stamp_ms);
                self.tracks.push(track);
            }
        }
        for (index, track) in self.tracks.iter_mut().enumerate().take(existing_tracks) {
            if !matched[index] {
                track.missed = track.missed.saturating_add(1);
            }
        }
        self.tracks
            .retain(|track| track.missed <= TRACK_MISSED_SCANS);

        for track in &self.tracks {
            if track.missed > 0 {
                continue;
            }
            let speed = track.vx_mps.hypot(track.vy_mps);
            if speed < MOTION_MIN_SPEED_MPS {
                continue;
            }
            self.motion_cells.extend_from_slice(&track.cells);
            self.arrows.push(MotionArrow {
                x_m: track.x_m,
                y_m: track.y_m,
                vx_mps: track.vx_mps,
                vy_mps: track.vy_mps,
            });
        }
    }

    /// The map with the moving-return overlay, as served to the page.
    fn view(&self) -> LiveMapView {
        LiveMapView::build(&self.map, &self.motion_cells, self.arrows.clone())
    }

    fn report(
        &self,
        state: String,
        occupied_cells: usize,
        free_cells: usize,
        view_revision: u64,
    ) -> MappingReport {
        MappingReport {
            pose: Some(self.pose),
            state,
            scans: self.scans,
            skipped_scans: self.skipped_scans,
            rays: self.rays,
            occupied_updates: self.occupied_updates,
            free_updates: self.free_updates,
            outside: self.outside,
            occupied_cells,
            free_cells,
            moving_cells: self.motion_cells.len(),
            moving_tracks: self.arrows.len(),
            revision: self.revision,
            view_revision,
        }
    }
}

/// Appends the newest centroid to a track's window and recomputes velocity
/// from the oldest remaining sample to the newest.
fn update_track(track: &mut MotionTrack, stamp_ms: u64) {
    track.samples.push((stamp_ms, track.x_m, track.y_m));
    let cutoff = stamp_ms.saturating_sub(MOTION_WINDOW_MS);
    while track.samples.len() > 1 && track.samples[0].0 < cutoff {
        track.samples.remove(0);
    }
    let first = track.samples[0];
    let last = *track.samples.last().expect("track has a sample");
    let span_ms = last.0.saturating_sub(first.0);
    if span_ms >= MOTION_MIN_SPAN_MS {
        let dt = span_ms as f64 / 1000.0;
        track.vx_mps = (last.1 - first.1) / dt;
        track.vy_mps = (last.2 - first.2) / dt;
    } else {
        track.vx_mps = 0.0;
        track.vy_mps = 0.0;
    }
}

/// Runs until shutdown, folding the newest revolution into the live map.
pub async fn run(state: Arc<MissionState>, config: MappingConfig, shutdown: Arc<Notify>) {
    let mut mapper = match LiveMapper::new(&config, LIDAR_BINS) {
        Ok(mapper) => mapper,
        Err(message) => {
            log::error!("bench mapping unavailable: {message}");
            state
                .update_mapping(MappingReport {
                    state: format!("map error: {message}"),
                    ..MappingReport::default()
                })
                .await;
            return;
        }
    };
    log::info!("bench mapping enabled in {} mode", config.mode.label());

    let mut occupied_cells = 0;
    let mut free_cells = 0;
    let mut view_revision = 0;
    state
        .update_mapping(mapper.report("waiting for scan".to_owned(), 0, 0, 0))
        .await;

    let mut ticker = tokio::time::interval(POLL_PERIOD);
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut last_stamp = None;
    let mut last_view: Option<Instant> = None;
    let mut last_error: Option<String> = None;
    let mut label: String;

    loop {
        tokio::select! {
            _ = shutdown.notified() => return,
            _ = state.scan_ready() => {}
            _ = ticker.tick() => {}
        }
        let Some(scan) = state.latest_scan().await else {
            continue;
        };
        if last_stamp == Some(scan.stamp_ms) {
            continue;
        }
        last_stamp = Some(scan.stamp_ms);
        let points = points_from_ranges(&scan.ranges_mm);
        match mapper.push(&points, scan.stamp_ms) {
            Ok(changed) => {
                last_error = None;
                label = "mapping".to_owned();
                if changed {
                    let now = Instant::now();
                    let due =
                        last_view.is_none_or(|at| now.saturating_duration_since(at) >= VIEW_PERIOD);
                    if due {
                        let counts = mapper.map.counts();
                        occupied_cells = counts.occupied;
                        free_cells = counts.free;
                        state.set_mapping_view(mapper.view()).await;
                        view_revision = mapper.revision;
                        last_view = Some(now);
                    }
                }
            }
            Err(message) => {
                let text = format!("map error: {message}");
                if last_error.as_deref() != Some(message.as_str()) {
                    log::error!("bench mapping: {message}");
                    last_error = Some(message);
                }
                label = text;
            }
        }
        state
            .update_mapping(mapper.report(label.clone(), occupied_cells, free_cells, view_revision))
            .await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::TAU;
    use std::time::Duration as StdDuration;
    use xbot_lidar::{ParserStats, Scan, ScanStats};

    const BINS: usize = 720;

    fn mapping_config(mode: MappingMode) -> MappingConfig {
        MappingConfig {
            enabled: true,
            mode,
            origin_m: [-4.0, -3.0],
            cells: [160, 120],
            resolution_m: 0.05,
        }
    }

    fn room_points(pose: Pose) -> Vec<Point> {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        (0..BINS)
            .filter_map(|beam| {
                let angle = beam as f64 * TAU / BINS as f64;
                let range = room.range(origin, pose.yaw_rad + angle);
                (range > 0.0).then(|| Point::new(range * angle.cos(), range * angle.sin()))
            })
            .collect()
    }

    fn scan_record(pose: Pose, stamp_ms: u64) -> Scan {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        let mut ranges_mm = Vec::with_capacity(BINS);
        for beam in 0..BINS {
            let angle = beam as f64 * TAU / BINS as f64;
            let range = room.range(origin, pose.yaw_rad + angle);
            ranges_mm.push((range * 1000.0).round() as u16);
        }
        Scan {
            ranges_mm,
            intensities: vec![0; BINS],
            stamp_ms,
            lidar_timestamp_ms: 0,
            frames: 1,
            points: BINS as u32,
        }
    }

    #[test]
    fn stationary_mode_integrates_every_scan_at_the_start_pose() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let points = room_points(Pose::ZERO);
        for index in 1..=3u64 {
            assert!(mapper.push(&points, index * 100).expect("integrate"));
        }
        assert_eq!(mapper.scans, 3);
        assert_eq!(mapper.skipped_scans, 0);
        assert_eq!(mapper.pose, Pose::ZERO);
        assert_eq!(mapper.revision, 3);
        assert_eq!(
            mapper.map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_single_return_is_visible_and_fades_after_clean_scans() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        // Replace the beams that would reach the far wall around +x with a
        // surface one metre from the sensor: the near wall occludes the far
        // one, as a real object in the scan plane does.
        let mut points = Vec::new();
        for (beam, point) in room_points(Pose::ZERO).into_iter().enumerate() {
            let angle = beam as f64 * TAU / BINS as f64;
            let near = Point::new(angle.cos(), angle.sin());
            let close_to_x_axis = (angle.sin().abs()) < 0.08 && angle.cos() > 0.0;
            points.push(if close_to_x_axis { near } else { point });
        }
        assert!(mapper.push(&points, 100).expect("object scan"));
        let target = Point::new(1.0, 0.0);
        assert_eq!(
            mapper.map.state(target),
            Some(xbot_nav_core::CellState::Occupied)
        );

        let clean = room_points(Pose::ZERO);
        for index in 2..=21u64 {
            assert!(mapper.push(&clean, index * 100).expect("clean scan"));
        }
        assert_ne!(
            mapper.map.state(target),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_moving_cluster_is_marked_with_a_direction_arrow() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Stationary), BINS).expect("mapper");
        let clean = room_points(Pose::ZERO);
        let mut stamp = 0u64;
        for _ in 0..20 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("warmup");
        }
        assert!(mapper.motion_cells.is_empty());
        assert!(mapper.arrows.is_empty());

        // Walk a vertical segment across the room at 0.6 m/s.
        let mut x = 0.8;
        for _ in 0..10 {
            stamp += 100;
            let mut points = clean.clone();
            for step in 0..16 {
                let y = -0.15 + 0.02 * step as f64;
                points.push(Point::new(x, y));
            }
            // A second body far enough away to form its own cluster in the
            // same scan, guarding simultaneous track creation.
            for step in 0..16 {
                let y = 1.55 + 0.02 * step as f64;
                points.push(Point::new(-x, y));
            }
            mapper.push(&points, stamp).expect("object scan");
            x += 0.06;
        }
        assert!(!mapper.motion_cells.is_empty());
        assert_eq!(mapper.arrows.len(), 2);
        let forward = mapper
            .arrows
            .iter()
            .find(|arrow| arrow.vx_mps > 0.0)
            .expect("forward arrow");
        assert!(forward.x_m > 1.0, "{forward:?}");
        assert!(forward.vx_mps > 0.3, "{forward:?}");
        assert!(forward.vy_mps.abs() < 0.2, "{forward:?}");
        let backward = mapper
            .arrows
            .iter()
            .find(|arrow| arrow.vx_mps < 0.0)
            .expect("backward arrow");
        assert!(backward.x_m < -1.0, "{backward:?}");
        assert!(backward.vx_mps < -0.3, "{backward:?}");

        // The moving cell mask reaches the published view as moving pixels.
        let view = mapper.view();
        assert!(view.motion.contains('1'));
        assert_eq!(view.arrows.len(), mapper.arrows.len());

        for _ in 0..20 {
            stamp += 100;
            mapper.push(&clean, stamp).expect("clean");
        }
        assert!(mapper.arrows.is_empty());
        assert!(mapper.motion_cells.is_empty());
    }

    #[test]
    fn handheld_mode_skips_weak_scans_and_advances_on_a_match() {
        let mut mapper =
            LiveMapper::new(&mapping_config(MappingMode::Handheld), BINS).expect("mapper");
        assert!(mapper.push(&room_points(Pose::ZERO), 100).expect("first"));
        assert!(!mapper
            .push(&Vec::new(), 200)
            .expect("empty scan is skipped"));
        assert_eq!(mapper.skipped_scans, 1);

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.03,
        };
        assert!(mapper.push(&room_points(truth), 300).expect("match"));
        assert_eq!(mapper.scans, 2);
        assert!(mapper.pose.distance_to(&truth) < 0.02, "{:?}", mapper.pose);
        assert!(
            mapper.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            mapper.pose
        );
    }

    #[tokio::test]
    async fn the_task_publishes_a_live_map_and_report() {
        use crate::state::ServiceOptions;

        let config = mapping_config(MappingMode::Stationary);
        let state = MissionState::new(ServiceOptions {
            mapping: config.clone(),
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let shutdown = Arc::new(Notify::new());
        let task = tokio::spawn(run(state.clone(), config, shutdown.clone()));

        for stamp in 1..=3u64 {
            let scan = scan_record(Pose::ZERO, stamp * 100);
            state
                .lidar_update(
                    Instant::now(),
                    ParserStats::default(),
                    ScanStats::default(),
                    0,
                    Some(scan),
                )
                .await;
            let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
            loop {
                let snapshot = state.snapshot(Instant::now()).await;
                if snapshot.mapping.scans >= stamp {
                    assert!(snapshot.mapping.enabled);
                    assert_eq!(snapshot.mapping.mode, "stationary");
                    assert_eq!(snapshot.mapping.state, "mapping");
                    assert!(snapshot.mapping.view_revision >= 1);
                    break;
                }
                assert!(
                    tokio::time::Instant::now() < deadline,
                    "mapper did not integrate scan {stamp}"
                );
                tokio::time::sleep(StdDuration::from_millis(10)).await;
            }
        }

        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.mapping.scans, 3);
        assert!(snapshot.mapping.occupied_cells > 0);
        let view = state.mapping_view().await.expect("live map view");
        assert_eq!((view.map.width, view.map.height), (160, 120));
        assert!(view.map.pixels.contains('2'));
        assert_eq!(view.motion.len(), view.map.width * view.map.height);

        shutdown.notify_waiters();
        let _ = tokio::time::timeout(Duration::from_secs(1), task).await;
    }
}
