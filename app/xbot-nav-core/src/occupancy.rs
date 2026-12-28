//! Log-odds occupancy grid built from scans and poses.
//!
//! One beam makes two statements: the endpoint means something occupies that
//! cell, and the cells crossed on the way there returned nothing, so they are
//! free. Both are evidence, not facts, so the map accumulates them in log odds
//! and clamps the total: a transient hit cannot erase a wall, and a chair that
//! moved decays back to unknown instead of sticking for the rest of the run.
//!
//! The grid is fixed size, like the distance field. The caller chooses the spec
//! (the navigation binary grows it as the robot explores) and owns the file;
//! [`OccupancyMap::encode`] and [`OccupancyMap::decode`] are the only format.
//!
//! Cells are stored as `i16` hundredths of a log-odds unit. That is half the
//! memory of `f32` on the Zero 2 W, and one hundredth is far below the noise of
//! a single update.

use std::collections::HashMap;

use crate::geometry::{Point, Pose};
use crate::grid::{GridError, GridSpec, SegmentWalk};

const MAGIC: [u8; 8] = *b"XBOTMAP\0";
/// Format version 1 stores geometry and cells. Version 2 appends an optional
/// odometry anchor: the service odometry pose that was the map origin when the
/// map was recorded. Version 3 adds the service session that produced the
/// anchor, so a restarted service can tell a live anchor from a stale one.
/// Version 4 appends coarse per-cell height evidence derived from tilted
/// returns: a layer bitmask plus the observed minimum and maximum in
/// millimetres. Version 5 replaces the dense height array with sparse height,
/// sub-cell surface and 3D voxel evidence. Legacy v1-v4 files still decode
/// with empty sub-cell and 3D evidence where those versions lack it.
const FORMAT_VERSION: u16 = 5;
const LEGACY_VERSION: u16 = 1;
const LEGACY_V2_VERSION: u16 = 2;
const LEGACY_V3_VERSION: u16 = 3;
const LEGACY_V4_VERSION: u16 = 4;
const CONFIG_FIELDS: usize = 6;
const TRAILER_LEN: usize = 8;

/// Vertical resolution of the diagnostic height layers, in metres. The LiDAR
/// mount is at 0.375 m and chassis tilt moves a return by a metre or less on a
/// room wall, so 0.25 m bands keep the map compact while showing which heights
/// each cell was observed at.
pub const HEIGHT_LAYER_METERS: f64 = 0.25;
/// Number of height bands in a `u16` bitmask. Heights at or above 4 m clamp
/// into the top band; the exact minimum and maximum remain in millimetres.
pub const HEIGHT_LAYER_COUNT: usize = 16;
const HEIGHT_FIELDS_LEN: usize = 6;
const SPARSE_HEIGHT_ENTRY_LEN: usize = 10;
const SURFACE_ENTRY_LEN: usize = 8;
const VOXEL_ENTRY_LEN: usize = 14;

/// Edge length of a 3D evidence voxel in metres. Two centimetres keeps
/// furniture and jamb detail visible without storing the empty volume.
pub const VOXEL_RESOLUTION_M: f64 = 0.02;
/// Minimum repeated observations before a 3D voxel is kept in the map and
/// exposed in a view. A moving body or a stray return produces fewer hits.
pub const VOXEL_MIN_HITS: u32 = 3;
const VOXEL_MILLIMETRES: i32 = 20;

const CONFIG_AT: usize = 10;
const RESOLUTION_AT: usize = CONFIG_AT + 4 * CONFIG_FIELDS;
const ORIGIN_AT: usize = RESOLUTION_AT + 8;
const SIZE_AT: usize = ORIGIN_AT + 16;
const HEADER_LEN: usize = SIZE_AT + 8;
const ANCHOR_FLAG_AT: usize = HEADER_LEN;
const ANCHOR_POSE_AT: usize = ANCHOR_FLAG_AT + 1;
const HEADER_V2_LEN: usize = ANCHOR_POSE_AT + 24;
const ANCHOR_SESSION_AT: usize = ANCHOR_POSE_AT + 24;
const HEADER_V3_LEN: usize = ANCHOR_SESSION_AT + 8;

/// Log-odds units per stored cell value.
const LOG_ODDS_SCALE: f32 = 100.0;

/// A cell already classified occupied keeps most of its evidence against a
/// single beam that crosses it. Pose noise or a tilted scan can put free rays
/// through a wall cell; without this hysteresis one bad revolution erases it.
/// Four such passes still outweigh one hit, so a removed obstacle still fades.
const PROTECTED_FREE_SCALE: f32 = 0.25;

/// How much one update moves a cell, and where the evidence is clamped.
///
/// The defaults are algorithm defaults, not robot numbers: a hit is worth
/// slightly more than a miss so a wall survives a grazing pass, and the clamp
/// at ±4 (about 98%) keeps one bad scan from becoming irreversible.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapConfig {
    /// Added to the endpoint cell of a beam.
    pub occupied_log_odds: f32,
    /// Added to each cell crossed by a beam before its endpoint.
    pub free_log_odds: f32,
    /// Lowest stored log-odds value.
    pub min_log_odds: f32,
    /// Highest stored log-odds value.
    pub max_log_odds: f32,
    /// A cell at or above this is reported occupied.
    pub occupied_threshold: f32,
    /// A cell at or below this is reported free.
    pub free_threshold: f32,
}

impl Default for MapConfig {
    fn default() -> Self {
        Self {
            occupied_log_odds: 0.4,
            free_log_odds: -0.4,
            min_log_odds: -4.0,
            max_log_odds: 4.0,
            occupied_threshold: 0.9,
            free_threshold: -0.9,
        }
    }
}

impl MapConfig {
    fn validate(&self) -> Result<(), MapError> {
        let values = [
            self.occupied_log_odds,
            self.free_log_odds,
            self.min_log_odds,
            self.max_log_odds,
            self.occupied_threshold,
            self.free_threshold,
        ];
        let finite = values.iter().all(|value| value.is_finite());
        let signed = self.occupied_log_odds > 0.0 && self.free_log_odds < 0.0;
        let thresholds = self.min_log_odds < self.free_threshold
            && self.free_threshold < self.occupied_threshold
            && self.occupied_threshold < self.max_log_odds;
        let representable = self.min_log_odds >= i16::MIN as f32 / LOG_ODDS_SCALE
            && self.max_log_odds <= i16::MAX as f32 / LOG_ODDS_SCALE;
        if !(finite && signed && thresholds && representable) {
            return Err(MapError::Config);
        }
        Ok(())
    }
}

/// A map operation that cannot be carried out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapError {
    /// The grid geometry is unusable.
    Grid(GridError),
    /// The update or threshold configuration is inconsistent.
    Config,
    /// The pose is not finite.
    Pose,
    /// The pose is outside the grid, so its rays have no origin cell.
    Outside,
    /// The bytes are not an occupancy map.
    Magic,
    /// The bytes are a map format this build does not know.
    Version(u16),
    /// The byte length does not match the header.
    Length,
    /// The stored odometry anchor flag or pose is unusable.
    Anchor,
    /// The per-return height slice does not match the point slice.
    Heights,
    /// A sparse evidence section is not canonical or lies outside the grid.
    Section,
    /// The bytes were altered after they were written.
    Checksum,
}

impl core::fmt::Display for MapError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            MapError::Grid(error) => write!(formatter, "occupancy grid: {error}"),
            MapError::Config => formatter.write_str("occupancy configuration is inconsistent"),
            MapError::Pose => formatter.write_str("pose must be finite"),
            MapError::Outside => formatter.write_str("pose is outside the occupancy grid"),
            MapError::Magic => formatter.write_str("not an occupancy map"),
            MapError::Version(version) => write!(formatter, "unsupported map version {version}"),
            MapError::Length => formatter.write_str("map length does not match its header"),
            MapError::Anchor => formatter.write_str("map odometry anchor is not usable"),
            MapError::Heights => formatter.write_str("height count does not match point count"),
            MapError::Section => formatter.write_str("map evidence section is invalid"),
            MapError::Checksum => formatter.write_str("map checksum does not match"),
        }
    }
}

impl std::error::Error for MapError {}

impl From<GridError> for MapError {
    fn from(error: GridError) -> Self {
        MapError::Grid(error)
    }
}

/// What one scan contributed to the map.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IntegrateReport {
    /// Beams whose path was traced.
    pub rays: usize,
    /// Endpoint and free-space cell updates that landed inside the grid.
    pub free_updates: usize,
    /// Endpoint cells marked occupied.
    pub occupied_updates: usize,
    /// Beams whose endpoint fell outside the grid; the visible part of the
    /// path was still marked free.
    pub outside: usize,
    /// Non-finite points, dropped without touching the map.
    pub skipped: usize,
}

impl IntegrateReport {
    fn merge(&mut self, other: Self) {
        self.rays += other.rays;
        self.free_updates += other.free_updates;
        self.occupied_updates += other.occupied_updates;
        self.outside += other.outside;
        self.skipped += other.skipped;
    }
}

/// What a cell currently says about the environment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellState {
    /// No evidence, or evidence too weak to decide.
    Unknown,
    /// Crossed by beams often enough to trust.
    Free,
    /// Hit often enough to trust.
    Occupied,
}

/// Cell counts at the configured thresholds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MapCounts {
    pub unknown: usize,
    pub free: usize,
    pub occupied: usize,
}

/// Coarse height evidence for one cell. `layers` is a bitmask of
/// [`HEIGHT_LAYER_COUNT`] bands, bit `i` covering
/// `[i * HEIGHT_LAYER_METERS, (i + 1) * HEIGHT_LAYER_METERS)`. `min_mm` and
/// `max_mm` record the observed range in millimetres; both are zero when
/// `layers` is zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CellHeight {
    pub layers: u16,
    pub min_mm: u16,
    pub max_mm: u16,
}

impl CellHeight {
    pub fn has_evidence(&self) -> bool {
        self.layers != 0
    }

    pub fn min_m(&self) -> Option<f64> {
        self.has_evidence().then(|| f64::from(self.min_mm) / 1000.0)
    }

    pub fn max_m(&self) -> Option<f64> {
        self.has_evidence().then(|| f64::from(self.max_mm) / 1000.0)
    }

    pub fn layer_count(&self) -> u32 {
        self.layers.count_ones()
    }
}

/// Summary of the map's height evidence for reports and replay checks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HeightStats {
    /// Cells with at least one tilted endpoint observation.
    pub cells: usize,
    /// Cells observing each height layer.
    pub layers: [usize; HEIGHT_LAYER_COUNT],
    pub min_m: Option<f64>,
    pub max_m: Option<f64>,
}

impl HeightStats {
    pub fn used_layers(&self) -> usize {
        self.layers.iter().filter(|&&count| count > 0).count()
    }
}

/// Sub-cell surface estimate for one occupied cell. `fx` and `fy` are
/// quantised fractions of the cell in `0..=255`; the occupied point used by
/// matching sits at `(fx + 0.5, fy + 0.5) / 256` inside the cell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct SurfaceCell {
    fx: u8,
    fy: u8,
    hits: u16,
}

/// A repeated 3D return kept in the map and rendered in the dashboard.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapPoint3 {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub hits: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct VoxelAccum {
    x_mm: i32,
    y_mm: i32,
    z_mm: i32,
    hits: u16,
}

/// A fixed-size occupancy grid over the floor frame.
#[derive(Clone, Debug)]
pub struct OccupancyMap {
    spec: GridSpec,
    config: MapConfig,
    /// Row-major log odds, in hundredths, clamped to the config.
    cells: Vec<i16>,
    min_scaled: i32,
    max_scaled: i32,
    /// Row-major coarse height evidence, aligned with `cells`.
    heights: Vec<CellHeight>,
    /// Sparse sub-cell endpoint centroid per cell with at least one hit.
    surfaces: HashMap<usize, SurfaceCell>,
    /// Sparse 3D endpoint voxels keyed by `(x, y, z)` cell at 2 cm.
    voxels: HashMap<(i32, i32, i32), VoxelAccum>,
    /// Service odometry pose at map origin, when the map was recorded from
    /// wheel odometry. `None` means the map frame has no stored odometry link
    /// (legacy v1 files and bench modes).
    anchor: Option<Pose>,
    /// Service session that recorded `anchor`; `None` in legacy v2 maps.
    anchor_session: Option<u64>,
}

impl PartialEq for OccupancyMap {
    fn eq(&self, other: &Self) -> bool {
        self.spec == other.spec
            && self.config == other.config
            && self.cells == other.cells
            && self.heights == other.heights
            && self.surfaces == other.surfaces
            && self.visible_voxels() == other.visible_voxels()
            && self.anchor == other.anchor
            && self.anchor_session == other.anchor_session
    }
}

impl OccupancyMap {
    /// Allocates an unknown grid.
    pub fn new(spec: GridSpec, config: MapConfig) -> Result<Self, MapError> {
        config.validate()?;
        Ok(Self {
            spec,
            config,
            cells: vec![0; spec.width() * spec.height()],
            heights: vec![CellHeight::default(); spec.width() * spec.height()],
            surfaces: HashMap::new(),
            voxels: HashMap::new(),
            min_scaled: (config.min_log_odds * LOG_ODDS_SCALE).round() as i32,
            max_scaled: (config.max_log_odds * LOG_ODDS_SCALE).round() as i32,
            anchor: None,
            anchor_session: None,
        })
    }

    pub fn spec(&self) -> GridSpec {
        self.spec
    }

    pub fn config(&self) -> MapConfig {
        self.config
    }

    /// Odometry pose that was the map origin, when the map carries one.
    pub fn anchor(&self) -> Option<Pose> {
        self.anchor
    }

    /// Service session that recorded the map anchor, when the file carries it.
    pub fn anchor_session(&self) -> Option<u64> {
        self.anchor_session
    }

    /// Records the odometry anchor without a session tag.
    pub fn set_anchor(&mut self, anchor: Pose) -> Result<(), MapError> {
        self.set_anchor_with_session(anchor, None)
    }

    /// Records the odometry anchor and the service session that produced it.
    pub fn set_anchor_with_session(
        &mut self,
        anchor: Pose,
        session: Option<u64>,
    ) -> Result<(), MapError> {
        if !anchor.is_finite() {
            return Err(MapError::Pose);
        }
        self.anchor = Some(anchor);
        self.anchor_session = session;
        Ok(())
    }

    pub fn clear_anchor(&mut self) {
        self.anchor = None;
        self.anchor_session = None;
    }

    /// Log odds of the cell that contains `point`, or `None` outside the grid.
    pub fn log_odds(&self, point: Point) -> Option<f32> {
        let index = self.spec.index(point)?;
        Some(f32::from(self.cells[index]) / LOG_ODDS_SCALE)
    }

    /// Occupancy probability of the cell that contains `point`.
    pub fn probability(&self, point: Point) -> Option<f32> {
        self.log_odds(point).map(|odds| {
            // The logistic of a clamped log-odds value cannot overflow.
            1.0 / (1.0 + (-odds).exp())
        })
    }

    /// Cell classification at the configured thresholds, or `None` outside the
    /// grid.
    pub fn state(&self, point: Point) -> Option<CellState> {
        let odds = self.log_odds(point)?;
        Some(self.classify(odds))
    }

    /// Coarse height evidence for the cell containing `point`, or `None`
    /// outside the grid. A cell with `layers == 0` has no tilted evidence.
    pub fn height_at(&self, point: Point) -> Option<CellHeight> {
        let index = self.spec.index(point)?;
        Some(self.heights[index])
    }

    /// Summary of all cells with height evidence.
    pub fn height_stats(&self) -> HeightStats {
        let mut stats = HeightStats::default();
        let mut min_mm = u16::MAX;
        let mut max_mm = 0u16;
        for cell in &self.heights {
            if !cell.has_evidence() {
                continue;
            }
            stats.cells += 1;
            for (layer, count) in stats.layers.iter_mut().enumerate() {
                if cell.layers & (1u16 << layer) != 0 {
                    *count += 1;
                }
            }
            min_mm = min_mm.min(cell.min_mm);
            max_mm = max_mm.max(cell.max_mm);
        }
        if stats.cells > 0 {
            stats.min_m = Some(f64::from(min_mm) / 1000.0);
            stats.max_m = Some(f64::from(max_mm) / 1000.0);
        }
        stats
    }

    /// Surface points of the cells classified occupied, for building a map
    /// distance field. Cells with endpoint evidence use their sub-cell hit
    /// centroid; legacy and synthetic cells without it fall back to the cell
    /// centre.
    pub fn occupied_points(&self) -> Vec<Point> {
        let width = self.spec.width();
        let resolution = self.spec.resolution_m();
        let origin = self.spec.origin();
        let mut points = Vec::new();
        for (index, value) in self.cells.iter().enumerate() {
            let odds = f32::from(*value) / LOG_ODDS_SCALE;
            if odds < self.config.occupied_threshold {
                continue;
            }
            let cell_x = index % width;
            let cell_y = index / width;
            let Some(centre) = self.spec.cell_centre(cell_x, cell_y) else {
                continue;
            };
            let point = match self.surfaces.get(&index) {
                Some(surface) => {
                    let fx = (f64::from(surface.fx) + 0.5) / 256.0;
                    let fy = (f64::from(surface.fy) + 0.5) / 256.0;
                    Point::new(
                        origin.x_m + (cell_x as f64 + fx) * resolution,
                        origin.y_m + (cell_y as f64 + fy) * resolution,
                    )
                }
                None => centre,
            };
            points.push(point);
        }
        points
    }

    /// Repeated 3D returns above occupied 2D cells, capped at `limit` points.
    /// Ordering is deterministic: most observed voxels come first when a cap
    /// applies, then points are sorted spatially for stable view payloads.
    pub fn voxel_points(&self, limit: usize) -> Vec<MapPoint3> {
        let mut points: Vec<((i32, i32, i32), VoxelAccum)> = self
            .voxels
            .iter()
            .filter(|(_, voxel)| self.voxel_is_visible(voxel))
            .map(|(key, voxel)| (*key, *voxel))
            .collect();
        if points.len() > limit {
            points.sort_by(|left, right| {
                right
                    .1
                    .hits
                    .cmp(&left.1.hits)
                    .then_with(|| left.0.cmp(&right.0))
            });
            points.truncate(limit);
        }
        points.sort_by_key(|(key, _)| *key);
        points
            .into_iter()
            .map(|(_, voxel)| MapPoint3 {
                x_m: f64::from(voxel.x_mm) / 1000.0,
                y_m: f64::from(voxel.y_mm) / 1000.0,
                z_m: f64::from(voxel.z_mm) / 1000.0,
                hits: u32::from(voxel.hits),
            })
            .collect()
    }

    /// Number of repeated 3D returns stored for occupied cells.
    pub fn voxel_count(&self) -> usize {
        self.voxels
            .values()
            .filter(|voxel| self.voxel_is_visible(voxel))
            .count()
    }

    fn voxel_is_visible(&self, voxel: &VoxelAccum) -> bool {
        if u32::from(voxel.hits) < VOXEL_MIN_HITS {
            return false;
        }
        let point = Point::new(
            f64::from(voxel.x_mm) / 1000.0,
            f64::from(voxel.y_mm) / 1000.0,
        );
        let Some(index) = self.spec.index(point) else {
            return false;
        };
        f32::from(self.cells[index]) / LOG_ODDS_SCALE >= self.config.occupied_threshold
    }

    fn visible_voxels(&self) -> Vec<((i32, i32, i32), VoxelAccum)> {
        let mut visible: Vec<_> = self
            .voxels
            .iter()
            .filter(|(_, voxel)| self.voxel_is_visible(voxel))
            .map(|(key, voxel)| (*key, *voxel))
            .collect();
        visible.sort_by_key(|(key, _)| *key);
        visible
    }

    /// Counts at the configured thresholds.
    pub fn counts(&self) -> MapCounts {
        let mut counts = MapCounts::default();
        for value in &self.cells {
            let odds = f32::from(*value) / LOG_ODDS_SCALE;
            match self.classify(odds) {
                CellState::Unknown => counts.unknown += 1,
                CellState::Free => counts.free += 1,
                CellState::Occupied => counts.occupied += 1,
            }
        }
        counts
    }

    /// Folds one robot-frame scan taken at `pose` into the map.
    ///
    /// A cell crossed by a beam is free evidence and the endpoint cell is
    /// occupied evidence. The cell containing the sensor is left untouched: the
    /// robot body sits there, and its own footprint is not sensor evidence.
    /// A non-finite pose is an error; a non-finite point is counted and
    /// dropped, because one broken beam must not lose a whole revolution.
    pub fn integrate(&mut self, pose: Pose, points: &[Point]) -> Result<IntegrateReport, MapError> {
        self.integrate_internal(pose, points, None)
    }

    /// Folds one robot-frame scan with optional per-return heights above the
    /// floor plane. `heights_m[i]` is aligned with `points[i]`; `None` leaves
    /// that return's 2D evidence unchanged and records no height. Endpoint
    /// heights mark the cell's height layer bitmask and observed range; height
    /// evidence is cleared when a cell stops classifying as occupied.
    pub fn integrate_with_heights(
        &mut self,
        pose: Pose,
        points: &[Point],
        heights_m: &[Option<f64>],
    ) -> Result<IntegrateReport, MapError> {
        if heights_m.len() != points.len() {
            return Err(MapError::Heights);
        }
        self.integrate_internal(pose, points, Some(heights_m))
    }

    fn integrate_internal(
        &mut self,
        pose: Pose,
        points: &[Point],
        heights_m: Option<&[Option<f64>]>,
    ) -> Result<IntegrateReport, MapError> {
        if !pose.is_finite() {
            return Err(MapError::Pose);
        }
        let origin = Point::new(pose.x_m, pose.y_m);
        if self.spec.index(origin).is_none() {
            return Err(MapError::Outside);
        }

        let mut report = IntegrateReport::default();
        for (index, point) in points.iter().enumerate() {
            if !point.is_finite() {
                report.skipped += 1;
                continue;
            }
            let endpoint = pose.transform(*point);
            if !endpoint.is_finite() {
                report.skipped += 1;
                continue;
            }
            let height_m = heights_m.and_then(|values| values[index]);
            if self.spec.index(endpoint).is_some() {
                if let Some(height_m) =
                    height_m.filter(|height| height.is_finite() && *height >= 0.0)
                {
                    self.record_voxel(endpoint, height_m);
                }
            }
            report.merge(self.integrate_ray(origin, endpoint, height_m));
        }
        Ok(report)
    }

    /// Marks the endpoint cell occupied and the cells strictly between the
    /// sensor and the endpoint free, stopping when the ray leaves the grid.
    fn integrate_ray(
        &mut self,
        origin: Point,
        endpoint: Point,
        height_m: Option<f64>,
    ) -> IntegrateReport {
        let spec = self.spec;
        let mut report = IntegrateReport {
            rays: 1,
            ..IntegrateReport::default()
        };

        let mut walk =
            SegmentWalk::new(spec, origin, endpoint).expect("integrate checked both points");
        let end = walk.end();
        // The start cell is the sensor cell and carries no evidence, so the
        // first cell is taken without being written. A ray that never leaves
        // its start cell is still a return at the sensor and marks it.
        let start_cell = walk.next().expect("the walk yields its start cell");
        if start_cell == end {
            self.bump(end, self.config.occupied_log_odds);
            self.record_surface(end, endpoint);
            self.record_height(end, height_m);
            report.occupied_updates = 1;
            return report;
        }

        for cell in walk {
            if !inside(cell, &spec) {
                report.outside = 1;
                return report;
            }
            if cell == end {
                self.bump(cell, self.config.occupied_log_odds);
                self.record_surface(cell, endpoint);
                self.record_height(cell, height_m);
                report.occupied_updates = 1;
                return report;
            }
            self.bump(cell, self.config.free_log_odds);
            self.clear_height_if_not_occupied(cell);
            self.clear_surface_if_not_occupied(cell);
            report.free_updates += 1;
        }

        // The walk stops only at the end cell, so this arm is a safety net,
        // not a case the geometry produces.
        report.outside = 1;
        report
    }

    fn cell_index(&self, cell: (isize, isize)) -> usize {
        cell.1 as usize * self.spec.width() + cell.0 as usize
    }

    fn record_surface(&mut self, cell: (isize, isize), endpoint: Point) {
        let resolution = self.spec.resolution_m();
        let origin = self.spec.origin();
        let local_x = (endpoint.x_m - origin.x_m) / resolution - cell.0 as f64;
        let local_y = (endpoint.y_m - origin.y_m) / resolution - cell.1 as f64;
        let qx = (local_x * 256.0).floor().clamp(0.0, 255.0) as u8;
        let qy = (local_y * 256.0).floor().clamp(0.0, 255.0) as u8;
        let index = self.cell_index(cell);
        let odds = f32::from(self.cells[index]) / LOG_ODDS_SCALE;
        if self.classify(odds) != CellState::Occupied {
            // Partial evidence on an unknown cell is not a stable surface; it
            // is recorded once the cell commits as occupied.
            self.surfaces.remove(&index);
            return;
        }
        let entry = self.surfaces.entry(index).or_insert(SurfaceCell {
            fx: qx,
            fy: qy,
            hits: 0,
        });
        let weight = f64::from(entry.hits);
        if entry.hits > 0 {
            entry.fx = ((f64::from(entry.fx) * weight + f64::from(qx)) / (weight + 1.0))
                .round()
                .clamp(0.0, 255.0) as u8;
            entry.fy = ((f64::from(entry.fy) * weight + f64::from(qy)) / (weight + 1.0))
                .round()
                .clamp(0.0, 255.0) as u8;
        }
        entry.hits = entry.hits.saturating_add(1);
    }

    fn clear_surface_if_not_occupied(&mut self, cell: (isize, isize)) {
        let index = self.cell_index(cell);
        let odds = f32::from(self.cells[index]) / LOG_ODDS_SCALE;
        if self.classify(odds) != CellState::Occupied {
            self.surfaces.remove(&index);
        }
    }

    fn record_voxel(&mut self, endpoint: Point, height_m: f64) {
        let x_mm = (endpoint.x_m * 1000.0).round();
        let y_mm = (endpoint.y_m * 1000.0).round();
        let z_mm = (height_m * 1000.0).round();
        if !(x_mm.is_finite() && y_mm.is_finite() && z_mm.is_finite()) {
            return;
        }
        let (x_mm, y_mm, z_mm) = (
            x_mm.clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32,
            y_mm.clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32,
            z_mm.clamp(0.0, f64::from(i32::MAX)) as i32,
        );
        let key = (
            x_mm.div_euclid(VOXEL_MILLIMETRES),
            y_mm.div_euclid(VOXEL_MILLIMETRES),
            z_mm.div_euclid(VOXEL_MILLIMETRES),
        );
        let entry = self.voxels.entry(key).or_insert(VoxelAccum {
            x_mm,
            y_mm,
            z_mm,
            hits: 0,
        });
        let weight = f64::from(entry.hits);
        if entry.hits > 0 {
            let min_x = key.0 * VOXEL_MILLIMETRES;
            let max_x = min_x + VOXEL_MILLIMETRES - 1;
            let min_y = key.1 * VOXEL_MILLIMETRES;
            let max_y = min_y + VOXEL_MILLIMETRES - 1;
            let min_z = key.2 * VOXEL_MILLIMETRES;
            let max_z = min_z + VOXEL_MILLIMETRES - 1;
            entry.x_mm = ((f64::from(entry.x_mm) * weight + f64::from(x_mm)) / (weight + 1.0))
                .round()
                .clamp(f64::from(min_x), f64::from(max_x)) as i32;
            entry.y_mm = ((f64::from(entry.y_mm) * weight + f64::from(y_mm)) / (weight + 1.0))
                .round()
                .clamp(f64::from(min_y), f64::from(max_y)) as i32;
            entry.z_mm = ((f64::from(entry.z_mm) * weight + f64::from(z_mm)) / (weight + 1.0))
                .round()
                .clamp(f64::from(min_z), f64::from(max_z)) as i32;
        }
        entry.hits = entry.hits.saturating_add(1);
    }

    fn record_height(&mut self, cell: (isize, isize), height_m: Option<f64>) {
        let Some(height_m) = height_m.filter(|height| height.is_finite() && *height >= 0.0) else {
            return;
        };
        let index = self.cell_index(cell);
        let layer = ((height_m / HEIGHT_LAYER_METERS).floor() as isize)
            .clamp(0, HEIGHT_LAYER_COUNT as isize - 1) as usize;
        let mm = (height_m * 1000.0).round().clamp(0.0, f64::from(u16::MAX)) as u16;
        let cell_height = &mut self.heights[index];
        if !cell_height.has_evidence() {
            cell_height.min_mm = mm;
            cell_height.max_mm = mm;
        } else {
            cell_height.min_mm = cell_height.min_mm.min(mm);
            cell_height.max_mm = cell_height.max_mm.max(mm);
        }
        cell_height.layers |= 1u16 << layer;
    }

    fn clear_height_if_not_occupied(&mut self, cell: (isize, isize)) {
        let index = self.cell_index(cell);
        let odds = f32::from(self.cells[index]) / LOG_ODDS_SCALE;
        if self.classify(odds) != CellState::Occupied {
            self.heights[index] = CellHeight::default();
        }
    }

    fn bump(&mut self, cell: (isize, isize), delta: f32) {
        let index = self.cell_index(cell);
        let current = i32::from(self.cells[index]);
        let effective = if delta < 0.0
            && f32::from(self.cells[index]) / LOG_ODDS_SCALE >= self.config.occupied_threshold
        {
            delta * PROTECTED_FREE_SCALE
        } else {
            delta
        };
        let scaled = (effective * LOG_ODDS_SCALE).round() as i32;
        let next = (current + scaled).clamp(self.min_scaled, self.max_scaled);
        self.cells[index] = next as i16;
    }

    fn classify(&self, odds: f32) -> CellState {
        if odds >= self.config.occupied_threshold {
            CellState::Occupied
        } else if odds <= self.config.free_threshold {
            CellState::Free
        } else {
            CellState::Unknown
        }
    }

    /// Serialises the map, including its thresholds, to the on-disk format.
    ///
    /// Layout, little-endian: 8-byte magic, `u16` version, six `f32` config
    /// values, `f64` resolution, two `f64` origin coordinates, `u32` width,
    /// `u32` height, then for version 2 an odometry anchor flag byte and three
    /// `f64` pose values, then for version 3 the `u64` session tag, then
    /// `width * height` `i16` cells. Version 4 appends one dense height entry
    /// (`u16` layer mask, `u16` minimum millimetres, `u16` maximum
    /// millimetres) per cell. Version 5 replaces the dense height array with
    /// three sparse sections, each prefixed by a `u32` entry count:
    /// height entries (`u32` cell index, `u16` layers, `u16` minimum
    /// millimetres, `u16` maximum millimetres), sub-cell surface entries
    /// (`u32` cell index, `u8` `fx`, `u8` `fy`, `u16` hits for occupied
    /// cells) and visible 3D voxels (`i32` `x_mm`, `i32` `y_mm`, `i32`
    /// `z_mm`, `u16` hits). Entries in every section are strictly ordered so
    /// one map has one byte representation. An FNV-1a `u64` checksum of
    /// everything before it closes every version.
    pub fn encode(&self) -> Vec<u8> {
        let heights: Vec<(usize, &CellHeight)> = self
            .heights
            .iter()
            .enumerate()
            .filter(|(_, cell)| cell.has_evidence())
            .collect();
        let mut surfaces: Vec<(usize, &SurfaceCell)> =
            self.surfaces.iter().map(|(k, v)| (*k, v)).collect();
        surfaces.sort_by_key(|(index, _)| *index);
        let voxels = self.visible_voxels();
        let capacity = HEADER_V3_LEN
            + self.cells.len() * 2
            + 3 * 4
            + heights.len() * SPARSE_HEIGHT_ENTRY_LEN
            + surfaces.len() * SURFACE_ENTRY_LEN
            + voxels.len() * VOXEL_ENTRY_LEN
            + TRAILER_LEN;
        let mut bytes = Vec::with_capacity(capacity);
        bytes.extend_from_slice(&MAGIC);
        bytes.extend_from_slice(&FORMAT_VERSION.to_le_bytes());
        for value in [
            self.config.occupied_log_odds,
            self.config.free_log_odds,
            self.config.min_log_odds,
            self.config.max_log_odds,
            self.config.occupied_threshold,
            self.config.free_threshold,
        ] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes.extend_from_slice(&self.spec.resolution_m().to_le_bytes());
        bytes.extend_from_slice(&self.spec.origin().x_m.to_le_bytes());
        bytes.extend_from_slice(&self.spec.origin().y_m.to_le_bytes());
        bytes.extend_from_slice(&(self.spec.width() as u32).to_le_bytes());
        bytes.extend_from_slice(&(self.spec.height() as u32).to_le_bytes());
        match self.anchor {
            Some(anchor) => {
                bytes.push(1);
                bytes.extend_from_slice(&anchor.x_m.to_le_bytes());
                bytes.extend_from_slice(&anchor.y_m.to_le_bytes());
                bytes.extend_from_slice(&anchor.yaw_rad.to_le_bytes());
                bytes.extend_from_slice(&self.anchor_session.unwrap_or(0).to_le_bytes());
            }
            None => {
                bytes.push(0);
                bytes.extend_from_slice(&[0_u8; 24 + 8]);
            }
        }
        debug_assert_eq!(bytes.len(), HEADER_V3_LEN);
        for cell in &self.cells {
            bytes.extend_from_slice(&cell.to_le_bytes());
        }
        bytes.extend_from_slice(&(heights.len() as u32).to_le_bytes());
        for (index, cell) in heights {
            bytes.extend_from_slice(&(index as u32).to_le_bytes());
            bytes.extend_from_slice(&cell.layers.to_le_bytes());
            bytes.extend_from_slice(&cell.min_mm.to_le_bytes());
            bytes.extend_from_slice(&cell.max_mm.to_le_bytes());
        }
        bytes.extend_from_slice(&(surfaces.len() as u32).to_le_bytes());
        for (index, surface) in surfaces {
            bytes.extend_from_slice(&(index as u32).to_le_bytes());
            bytes.push(surface.fx);
            bytes.push(surface.fy);
            bytes.extend_from_slice(&surface.hits.to_le_bytes());
        }
        bytes.extend_from_slice(&(voxels.len() as u32).to_le_bytes());
        for (_, voxel) in voxels {
            bytes.extend_from_slice(&voxel.x_mm.to_le_bytes());
            bytes.extend_from_slice(&voxel.y_mm.to_le_bytes());
            bytes.extend_from_slice(&voxel.z_mm.to_le_bytes());
            bytes.extend_from_slice(&voxel.hits.to_le_bytes());
        }
        let sum = checksum(&bytes);
        bytes.extend_from_slice(&sum.to_le_bytes());
        bytes
    }

    /// Parses bytes written by [`OccupancyMap::encode`]. Legacy v1-v4 files
    /// still decode: v1 has no anchor, v2 adds an anchor, v3 adds its session
    /// tag and v4 adds dense height evidence. Sub-cell surfaces and 3D voxels
    /// are present only in v5.
    ///
    /// Truncation, a foreign file, an unknown version, a length that disagrees
    /// with the header or section counts, a non-canonical evidence entry and a
    /// checksum mismatch are all errors: a damaged map must not become a
    /// plausible-looking one.
    pub fn decode(bytes: &[u8]) -> Result<Self, MapError> {
        if bytes.len() < HEADER_LEN + TRAILER_LEN {
            return Err(MapError::Length);
        }
        if bytes[..8] != MAGIC {
            return Err(MapError::Magic);
        }
        let version = u16::from_le_bytes(bytes[8..10].try_into().expect("two bytes"));
        if version != FORMAT_VERSION
            && version != LEGACY_V4_VERSION
            && version != LEGACY_V3_VERSION
            && version != LEGACY_V2_VERSION
            && version != LEGACY_VERSION
        {
            return Err(MapError::Version(version));
        }
        let header_len = match version {
            LEGACY_VERSION => HEADER_LEN,
            LEGACY_V2_VERSION => {
                if bytes.len() < HEADER_V2_LEN + TRAILER_LEN {
                    return Err(MapError::Length);
                }
                HEADER_V2_LEN
            }
            _ => {
                if bytes.len() < HEADER_V3_LEN + TRAILER_LEN {
                    return Err(MapError::Length);
                }
                HEADER_V3_LEN
            }
        };

        let mut config_values = [0.0_f32; CONFIG_FIELDS];
        for (slot, value) in config_values.iter_mut().enumerate() {
            let at = CONFIG_AT + 4 * slot;
            *value = f32::from_le_bytes(bytes[at..at + 4].try_into().expect("four bytes"));
        }
        let config = MapConfig {
            occupied_log_odds: config_values[0],
            free_log_odds: config_values[1],
            min_log_odds: config_values[2],
            max_log_odds: config_values[3],
            occupied_threshold: config_values[4],
            free_threshold: config_values[5],
        };
        let resolution = f64::from_le_bytes(
            bytes[RESOLUTION_AT..RESOLUTION_AT + 8]
                .try_into()
                .expect("eight bytes"),
        );
        let origin_x = f64::from_le_bytes(
            bytes[ORIGIN_AT..ORIGIN_AT + 8]
                .try_into()
                .expect("eight bytes"),
        );
        let origin_y = f64::from_le_bytes(
            bytes[ORIGIN_AT + 8..ORIGIN_AT + 16]
                .try_into()
                .expect("eight bytes"),
        );
        let width = u32::from_le_bytes(bytes[SIZE_AT..SIZE_AT + 4].try_into().expect("four bytes"))
            as usize;
        let height = u32::from_le_bytes(
            bytes[SIZE_AT + 4..SIZE_AT + 8]
                .try_into()
                .expect("four bytes"),
        ) as usize;

        let spec = GridSpec::new(Point::new(origin_x, origin_y), resolution, width, height)?;
        let cells = spec.width() * spec.height();
        let cells_end = header_len + cells * 2;
        if bytes.len() < cells_end + TRAILER_LEN {
            return Err(MapError::Length);
        }
        let body_len = match version {
            FORMAT_VERSION => {
                let mut cursor = cells_end;
                let read_count = |cursor: &mut usize| -> Result<usize, MapError> {
                    let end = cursor.checked_add(4).ok_or(MapError::Length)?;
                    if end > bytes.len().saturating_sub(TRAILER_LEN) {
                        return Err(MapError::Length);
                    }
                    let count =
                        u32::from_le_bytes(bytes[*cursor..end].try_into().expect("four bytes"))
                            as usize;
                    *cursor = end;
                    Ok(count)
                };
                for entry_len in [SPARSE_HEIGHT_ENTRY_LEN, SURFACE_ENTRY_LEN, VOXEL_ENTRY_LEN] {
                    let count = read_count(&mut cursor)?;
                    let section = count.checked_mul(entry_len).ok_or(MapError::Length)?;
                    cursor = cursor.checked_add(section).ok_or(MapError::Length)?;
                    if cursor > bytes.len().saturating_sub(TRAILER_LEN) {
                        return Err(MapError::Length);
                    }
                }
                cursor
            }
            LEGACY_V4_VERSION => cells_end + cells * HEIGHT_FIELDS_LEN,
            _ => cells_end,
        };
        if body_len + TRAILER_LEN != bytes.len() {
            return Err(MapError::Length);
        }
        let (body, trailer) = bytes.split_at(body_len);
        let sum = u64::from_le_bytes(trailer.try_into().expect("eight bytes"));
        if checksum(body) != sum {
            return Err(MapError::Checksum);
        }

        let mut anchor_session = None;
        let anchor = if version == LEGACY_VERSION {
            None
        } else {
            match body[ANCHOR_FLAG_AT] {
                0 => None,
                1 => {
                    let read = |at: usize| {
                        f64::from_le_bytes(body[at..at + 8].try_into().expect("eight bytes"))
                    };
                    let pose = Pose {
                        x_m: read(ANCHOR_POSE_AT),
                        y_m: read(ANCHOR_POSE_AT + 8),
                        yaw_rad: read(ANCHOR_POSE_AT + 16),
                    };
                    if !pose.is_finite() {
                        return Err(MapError::Anchor);
                    }
                    if version >= LEGACY_V3_VERSION {
                        let session = u64::from_le_bytes(
                            body[ANCHOR_SESSION_AT..ANCHOR_SESSION_AT + 8]
                                .try_into()
                                .expect("eight bytes"),
                        );
                        anchor_session = (session != 0).then_some(session);
                    }
                    Some(pose)
                }
                _ => return Err(MapError::Anchor),
            }
        };

        let stored: Vec<i16> = body[header_len..cells_end]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|chunk| i16::from_le_bytes(*chunk))
            .collect();
        let mut map = Self::new(spec, config)?;
        map.cells = stored;
        map.anchor = anchor;
        map.anchor_session = anchor_session;
        if version == LEGACY_V4_VERSION {
            let height_end = cells_end + cells * HEIGHT_FIELDS_LEN;
            map.heights = body[cells_end..height_end]
                .as_chunks::<HEIGHT_FIELDS_LEN>()
                .0
                .iter()
                .map(|chunk| CellHeight {
                    layers: u16::from_le_bytes(chunk[0..2].try_into().expect("two bytes")),
                    min_mm: u16::from_le_bytes(chunk[2..4].try_into().expect("two bytes")),
                    max_mm: u16::from_le_bytes(chunk[4..6].try_into().expect("two bytes")),
                })
                .collect();
        } else if version == FORMAT_VERSION {
            let mut cursor = cells_end;
            // Height section.
            let count = u32::from_le_bytes(body[cursor..cursor + 4].try_into().expect("four bytes"))
                as usize;
            cursor += 4;
            let mut previous: Option<usize> = None;
            for _ in 0..count {
                let chunk = &body[cursor..cursor + SPARSE_HEIGHT_ENTRY_LEN];
                cursor += SPARSE_HEIGHT_ENTRY_LEN;
                let index =
                    u32::from_le_bytes(chunk[0..4].try_into().expect("four bytes")) as usize;
                let layers = u16::from_le_bytes(chunk[4..6].try_into().expect("two bytes"));
                let min_mm = u16::from_le_bytes(chunk[6..8].try_into().expect("two bytes"));
                let max_mm = u16::from_le_bytes(chunk[8..10].try_into().expect("two bytes"));
                if index >= cells
                    || previous.is_some_and(|prev| index <= prev)
                    || layers == 0
                    || min_mm > max_mm
                {
                    return Err(MapError::Section);
                }
                previous = Some(index);
                map.heights[index] = CellHeight {
                    layers,
                    min_mm,
                    max_mm,
                };
            }
            // Surface section.
            let count = u32::from_le_bytes(body[cursor..cursor + 4].try_into().expect("four bytes"))
                as usize;
            cursor += 4;
            let mut previous: Option<usize> = None;
            for _ in 0..count {
                let chunk = &body[cursor..cursor + SURFACE_ENTRY_LEN];
                cursor += SURFACE_ENTRY_LEN;
                let index =
                    u32::from_le_bytes(chunk[0..4].try_into().expect("four bytes")) as usize;
                let fx = chunk[4];
                let fy = chunk[5];
                let hits = u16::from_le_bytes(chunk[6..8].try_into().expect("two bytes"));
                let occupied = index < cells
                    && f32::from(map.cells[index]) / LOG_ODDS_SCALE
                        >= map.config.occupied_threshold;
                if index >= cells
                    || previous.is_some_and(|prev| index <= prev)
                    || hits == 0
                    || !occupied
                {
                    return Err(MapError::Section);
                }
                previous = Some(index);
                map.surfaces.insert(index, SurfaceCell { fx, fy, hits });
            }
            // Voxel section.
            let count = u32::from_le_bytes(body[cursor..cursor + 4].try_into().expect("four bytes"))
                as usize;
            cursor += 4;
            let mut previous: Option<(i32, i32, i32)> = None;
            for _ in 0..count {
                let chunk = &body[cursor..cursor + VOXEL_ENTRY_LEN];
                cursor += VOXEL_ENTRY_LEN;
                let x_mm = i32::from_le_bytes(chunk[0..4].try_into().expect("four bytes"));
                let y_mm = i32::from_le_bytes(chunk[4..8].try_into().expect("four bytes"));
                let z_mm = i32::from_le_bytes(chunk[8..12].try_into().expect("four bytes"));
                let hits = u16::from_le_bytes(chunk[12..14].try_into().expect("two bytes"));
                let key = (
                    x_mm.div_euclid(VOXEL_MILLIMETRES),
                    y_mm.div_euclid(VOXEL_MILLIMETRES),
                    z_mm.div_euclid(VOXEL_MILLIMETRES),
                );
                let point = Point::new(f64::from(x_mm) / 1000.0, f64::from(y_mm) / 1000.0);
                let occupied = map.spec.index(point).is_some_and(|index| {
                    f32::from(map.cells[index]) / LOG_ODDS_SCALE >= map.config.occupied_threshold
                });
                if z_mm < 0
                    || u32::from(hits) < VOXEL_MIN_HITS
                    || previous.is_some_and(|prev| key <= prev)
                    || !occupied
                {
                    return Err(MapError::Section);
                }
                previous = Some(key);
                map.voxels.insert(
                    key,
                    VoxelAccum {
                        x_mm,
                        y_mm,
                        z_mm,
                        hits,
                    },
                );
            }
            debug_assert_eq!(cursor, body.len());
        }
        Ok(map)
    }
}

fn inside(cell: (isize, isize), spec: &GridSpec) -> bool {
    cell.0 >= 0
        && cell.1 >= 0
        && (cell.0 as usize) < spec.width()
        && (cell.1 as usize) < spec.height()
}

/// FNV-1a over the body, so a truncated or corrupted file is detected rather
/// than decoded into a wrong map.
fn checksum(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

#[cfg(test)]
impl OccupancyMap {
    /// Writes one cell directly, so a test can lay out a floor plan without
    /// tracing beams through it.
    pub(crate) fn set_cell_state(&mut self, x: usize, y: usize, state: CellState) {
        let odds = match state {
            CellState::Occupied => self.config.occupied_threshold,
            CellState::Free => self.config.free_threshold,
            CellState::Unknown => 0.0,
        };
        let index = y * self.spec.width() + x;
        self.cells[index] = (odds * LOG_ODDS_SCALE).round() as i16;
        if !matches!(state, CellState::Occupied) {
            self.heights[index] = CellHeight::default();
            self.surfaces.remove(&index);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::Room;

    fn spec() -> GridSpec {
        // Covers the 6 m x 4 m room plus half a metre of margin.
        GridSpec::new(Point::new(-3.5, -2.5), 0.05, 140, 100).expect("test grid")
    }

    fn test_config() -> MapConfig {
        // One update is enough to decide, so a single ray can be reasoned about.
        MapConfig {
            occupied_threshold: 0.2,
            free_threshold: -0.2,
            ..MapConfig::default()
        }
    }

    #[test]
    fn a_scan_marks_the_walls_and_clears_the_room() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let points = room.scan(Pose::ZERO, 720, 0.0, 1);
        let mut map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");

        map.integrate(Pose::ZERO, &points).expect("integrate");
        // Range quantisation splits a wall between the two cells that straddle
        // it, so one revolution leaves about one hit per cell; the default 0.9
        // threshold needs three before a cell commits.
        map.integrate(Pose::ZERO, &points).expect("integrate");
        map.integrate(Pose::ZERO, &points).expect("integrate");
        let counts = map.counts();
        assert!(counts.occupied > 0, "{counts:?}");
        assert!(counts.free > 0, "{counts:?}");
        assert!(counts.unknown > 0, "{counts:?}");

        // East wall at x = 3.0; the endpoint lands in the cell just past it.
        assert_eq!(map.state(Point::new(3.02, 0.02)), Some(CellState::Occupied));
        // Open floor is crossed by many beams.
        assert_eq!(map.state(Point::new(1.0, 0.5)), Some(CellState::Free));
        // Behind the wall, inside the grid: never observed.
        assert_eq!(map.state(Point::new(3.3, 0.0)), Some(CellState::Unknown));
    }

    #[test]
    fn a_beam_does_not_clear_the_cells_behind_its_endpoint() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        let report = map
            .integrate(Pose::ZERO, &[Point::new(1.0, 0.0)])
            .expect("integrate");

        assert_eq!(report.rays, 1);
        assert_eq!(report.occupied_updates, 1);
        assert!(report.free_updates > 0);
        assert_eq!(map.state(Point::new(0.5, 0.02)), Some(CellState::Free));
        assert_eq!(map.state(Point::new(1.02, 0.02)), Some(CellState::Occupied));
        // Three metres out is behind the return and stays unobserved.
        assert_eq!(map.state(Point::new(3.0, 0.02)), Some(CellState::Unknown));
    }

    #[test]
    fn tilted_heights_accumulate_per_cell_and_clear_with_free_space() {
        let config = MapConfig {
            free_log_odds: -1.0,
            ..test_config()
        };
        let mut map = OccupancyMap::new(spec(), config).expect("map");
        let points = [Point::new(1.0, 0.0)];
        let cell = Point::new(1.02, 0.02);

        map.integrate_with_heights(Pose::ZERO, &points, &[Some(0.30)])
            .expect("first height");
        let first = map.height_at(cell).expect("inside grid");
        assert_eq!(first.layers, 1 << 1);
        assert_eq!(first.min_mm, 300);
        assert_eq!(first.max_mm, 300);

        map.integrate_with_heights(Pose::ZERO, &points, &[Some(0.80)])
            .expect("second height");
        let second = map.height_at(cell).expect("inside grid");
        assert_eq!(second.layers, (1 << 1) | (1 << 3));
        assert_eq!(second.min_mm, 300);
        assert_eq!(second.max_mm, 800);
        assert_eq!(second.layer_count(), 2);
        assert_eq!(second.min_m(), Some(0.30));
        assert_eq!(second.max_m(), Some(0.80));

        let stats = map.height_stats();
        assert_eq!(stats.cells, 1);
        assert_eq!(stats.used_layers(), 2);
        assert_eq!(stats.min_m, Some(0.30));
        assert_eq!(stats.max_m, Some(0.80));

        let decoded = OccupancyMap::decode(&map.encode()).expect("decode heights");
        assert_eq!(decoded, map);
        assert_eq!(decoded.height_at(cell), Some(second));

        // Missing heights keep the 2D evidence but never invent a layer.
        map.integrate_with_heights(Pose::ZERO, &[Point::new(2.0, 0.0)], &[None])
            .expect("unknown height");
        let unknown = map.height_at(Point::new(2.02, 0.02)).expect("inside grid");
        assert!(!unknown.has_evidence());

        // Free passes eventually clear the cell, and its stale height range
        // must not outlive it.
        for _ in 0..4 {
            map.integrate(Pose::ZERO, &[Point::new(1.5, 0.0)])
                .expect("free pass");
        }
        assert_eq!(map.state(cell), Some(CellState::Free));
        assert!(!map.height_at(cell).expect("inside grid").has_evidence());
        assert_eq!(map.height_stats().cells, 0);
    }

    #[test]
    fn height_slice_length_must_match_points() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        assert_eq!(
            map.integrate_with_heights(
                Pose::ZERO,
                &[Point::new(1.0, 0.0)],
                &[Some(0.3), Some(0.4)],
            ),
            Err(MapError::Heights)
        );
    }

    #[test]
    fn a_crossing_beam_does_not_erase_a_confirmed_wall_in_one_pass() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        let wall = Point::new(1.0, 0.0);
        map.integrate(Pose::ZERO, &[wall]).expect("hit");
        assert_eq!(map.state(Point::new(1.02, 0.02)), Some(CellState::Occupied));

        // A noisy pose can make a beam pass through the wall cell. One pass
        // costs only a fraction of the wall's evidence instead of flipping it.
        for _ in 0..2 {
            map.integrate(Pose::ZERO, &[Point::new(1.5, 0.0)])
                .expect("crossing beam");
            assert_eq!(map.state(Point::new(1.02, 0.02)), Some(CellState::Occupied));
        }

        // Enough genuinely clear passes still remove a moved obstacle.
        for _ in 0..12 {
            map.integrate(Pose::ZERO, &[Point::new(1.5, 0.0)])
                .expect("crossing beam");
        }
        assert_ne!(map.state(Point::new(1.02, 0.02)), Some(CellState::Occupied));
    }

    #[test]
    fn the_sensor_cell_is_left_untouched() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.integrate(Pose::ZERO, &[Point::new(1.0, 0.0)])
            .expect("integrate");

        assert_eq!(map.state(Point::ORIGIN), Some(CellState::Unknown));
        assert_eq!(map.log_odds(Point::ORIGIN), Some(0.0));
    }

    #[test]
    fn an_endpoint_outside_the_grid_still_clears_the_visible_path() {
        let spec = GridSpec::new(Point::ORIGIN, 0.1, 20, 20).expect("grid");
        let mut map = OccupancyMap::new(spec, test_config()).expect("map");
        let report = map
            .integrate(Pose::ZERO, &[Point::new(10.0, 0.0)])
            .expect("integrate");

        assert_eq!(report.outside, 1);
        assert_eq!(report.occupied_updates, 0);
        assert_eq!(map.state(Point::new(1.95, 0.05)), Some(CellState::Free));
        assert_eq!(map.state(Point::new(0.0, 0.0)), Some(CellState::Unknown));
    }

    #[test]
    fn non_finite_points_are_counted_and_dropped() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        let report = map
            .integrate(
                Pose::ZERO,
                &[Point::new(1.0, 0.0), Point::new(f64::NAN, 0.0)],
            )
            .expect("integrate");

        assert_eq!(report.rays, 1);
        assert_eq!(report.skipped, 1);
        assert_eq!(map.state(Point::new(1.02, 0.02)), Some(CellState::Occupied));
    }

    #[test]
    fn a_pose_outside_the_grid_or_not_finite_is_refused() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        let far = Pose {
            x_m: 50.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        assert_eq!(
            map.integrate(far, &[Point::new(1.0, 0.0)]),
            Err(MapError::Outside)
        );

        let broken = Pose {
            x_m: 0.0,
            y_m: f64::INFINITY,
            yaw_rad: 0.0,
        };
        assert_eq!(
            map.integrate(broken, &[Point::new(1.0, 0.0)]),
            Err(MapError::Pose)
        );
    }

    #[test]
    fn evidence_is_clamped_at_the_config_limits() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let points = room.scan(Pose::ZERO, 720, 0.0, 1);
        let config = MapConfig {
            max_log_odds: 1.0,
            occupied_threshold: 0.9,
            ..MapConfig::default()
        };
        let mut map = OccupancyMap::new(spec(), config).expect("map");
        for _ in 0..20 {
            map.integrate(Pose::ZERO, &points).expect("integrate");
        }

        let wall = Point::new(3.02, 0.02);
        assert_eq!(map.log_odds(wall), Some(1.0));
        assert!(map
            .cells
            .iter()
            .all(|cell| f32::from(*cell) <= 1.0 * LOG_ODDS_SCALE + 1e-6));
    }

    #[test]
    fn inconsistent_configs_are_refused() {
        assert_eq!(
            OccupancyMap::new(
                spec(),
                MapConfig {
                    occupied_log_odds: -0.4,
                    ..MapConfig::default()
                }
            ),
            Err(MapError::Config)
        );
        assert_eq!(
            OccupancyMap::new(
                spec(),
                MapConfig {
                    free_threshold: 5.0,
                    ..MapConfig::default()
                }
            ),
            Err(MapError::Config)
        );
        assert_eq!(
            OccupancyMap::new(
                spec(),
                MapConfig {
                    min_log_odds: -1000.0,
                    ..MapConfig::default()
                }
            ),
            Err(MapError::Config)
        );
    }

    #[test]
    fn an_encoded_map_round_trips() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let points = room.scan(Pose::ZERO, 720, 0.01, 3);
        let mut map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");
        map.integrate(Pose::ZERO, &points).expect("integrate");

        let bytes = map.encode();
        assert_eq!(&bytes[..8], &MAGIC);
        assert_eq!(u16::from_le_bytes([bytes[8], bytes[9]]), FORMAT_VERSION);
        let decoded = OccupancyMap::decode(&bytes).expect("decode");
        assert_eq!(decoded, map);
        assert_eq!(decoded.encode(), bytes);
        assert_eq!(decoded.anchor(), None);
    }

    #[test]
    fn an_odometry_anchor_round_trips() {
        let anchor = Pose {
            x_m: 1.2,
            y_m: -0.4,
            yaw_rad: 0.7,
        };
        let mut map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");
        map.set_anchor(anchor).expect("anchor");

        let bytes = map.encode();
        let decoded = OccupancyMap::decode(&bytes).expect("decode");
        assert_eq!(decoded.anchor(), Some(anchor));
        assert_eq!(decoded.anchor_session(), None);
        assert_eq!(decoded, map);
        assert_eq!(decoded.encode(), bytes);

        map.set_anchor_with_session(anchor, Some(42))
            .expect("anchor");
        let decoded = OccupancyMap::decode(&map.encode()).expect("decode");
        assert_eq!(decoded.anchor(), Some(anchor));
        assert_eq!(decoded.anchor_session(), Some(42));
        assert_eq!(decoded, map);

        map.clear_anchor();
        let decoded = OccupancyMap::decode(&map.encode()).expect("decode");
        assert_eq!(decoded.anchor(), None);
        assert_eq!(decoded.anchor_session(), None);
        assert_eq!(
            map.set_anchor(Pose {
                x_m: f64::NAN,
                y_m: 0.0,
                yaw_rad: 0.0,
            }),
            Err(MapError::Pose)
        );
    }

    #[test]
    fn a_version_two_anchor_decodes_without_a_session_tag() {
        let anchor = Pose {
            x_m: 0.8,
            y_m: -0.6,
            yaw_rad: 1.1,
        };
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.integrate(Pose::ZERO, &[Point::new(1.0, 0.0)])
            .expect("integrate");
        let mut body = Vec::new();
        body.extend_from_slice(&MAGIC);
        body.extend_from_slice(&LEGACY_V2_VERSION.to_le_bytes());
        for value in [
            map.config.occupied_log_odds,
            map.config.free_log_odds,
            map.config.min_log_odds,
            map.config.max_log_odds,
            map.config.occupied_threshold,
            map.config.free_threshold,
        ] {
            body.extend_from_slice(&value.to_le_bytes());
        }
        body.extend_from_slice(&map.spec.resolution_m().to_le_bytes());
        body.extend_from_slice(&map.spec.origin().x_m.to_le_bytes());
        body.extend_from_slice(&map.spec.origin().y_m.to_le_bytes());
        body.extend_from_slice(&(map.spec.width() as u32).to_le_bytes());
        body.extend_from_slice(&(map.spec.height() as u32).to_le_bytes());
        body.push(1);
        body.extend_from_slice(&anchor.x_m.to_le_bytes());
        body.extend_from_slice(&anchor.y_m.to_le_bytes());
        body.extend_from_slice(&anchor.yaw_rad.to_le_bytes());
        for cell in &map.cells {
            body.extend_from_slice(&cell.to_le_bytes());
        }
        let sum = checksum(&body);
        body.extend_from_slice(&sum.to_le_bytes());

        let decoded = OccupancyMap::decode(&body).expect("decode v2");
        assert_eq!(decoded.anchor(), Some(anchor));
        assert_eq!(decoded.anchor_session(), None);
        assert_eq!(decoded.cells, map.cells);
    }

    fn v1_bytes(map: &OccupancyMap) -> Vec<u8> {
        let mut body = Vec::new();
        body.extend_from_slice(&MAGIC);
        body.extend_from_slice(&LEGACY_VERSION.to_le_bytes());
        for value in [
            map.config.occupied_log_odds,
            map.config.free_log_odds,
            map.config.min_log_odds,
            map.config.max_log_odds,
            map.config.occupied_threshold,
            map.config.free_threshold,
        ] {
            body.extend_from_slice(&value.to_le_bytes());
        }
        body.extend_from_slice(&map.spec.resolution_m().to_le_bytes());
        body.extend_from_slice(&map.spec.origin().x_m.to_le_bytes());
        body.extend_from_slice(&map.spec.origin().y_m.to_le_bytes());
        body.extend_from_slice(&(map.spec.width() as u32).to_le_bytes());
        body.extend_from_slice(&(map.spec.height() as u32).to_le_bytes());
        for cell in &map.cells {
            body.extend_from_slice(&cell.to_le_bytes());
        }
        let sum = checksum(&body);
        body.extend_from_slice(&sum.to_le_bytes());
        body
    }

    #[test]
    fn a_version_three_map_decodes_without_height_evidence() {
        let anchor = Pose {
            x_m: 0.4,
            y_m: -0.3,
            yaw_rad: 0.2,
        };
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.set_anchor_with_session(anchor, Some(77))
            .expect("anchor");
        map.integrate_with_heights(Pose::ZERO, &[Point::new(1.0, 0.0)], &[Some(0.45)])
            .expect("integrate");
        let mut body = Vec::new();
        body.extend_from_slice(&MAGIC);
        body.extend_from_slice(&LEGACY_V3_VERSION.to_le_bytes());
        for value in [
            map.config.occupied_log_odds,
            map.config.free_log_odds,
            map.config.min_log_odds,
            map.config.max_log_odds,
            map.config.occupied_threshold,
            map.config.free_threshold,
        ] {
            body.extend_from_slice(&value.to_le_bytes());
        }
        body.extend_from_slice(&map.spec.resolution_m().to_le_bytes());
        body.extend_from_slice(&map.spec.origin().x_m.to_le_bytes());
        body.extend_from_slice(&map.spec.origin().y_m.to_le_bytes());
        body.extend_from_slice(&(map.spec.width() as u32).to_le_bytes());
        body.extend_from_slice(&(map.spec.height() as u32).to_le_bytes());
        body.push(1);
        body.extend_from_slice(&anchor.x_m.to_le_bytes());
        body.extend_from_slice(&anchor.y_m.to_le_bytes());
        body.extend_from_slice(&anchor.yaw_rad.to_le_bytes());
        body.extend_from_slice(&77u64.to_le_bytes());
        for cell in &map.cells {
            body.extend_from_slice(&cell.to_le_bytes());
        }
        let sum = checksum(&body);
        body.extend_from_slice(&sum.to_le_bytes());

        let decoded = OccupancyMap::decode(&body).expect("decode v3");
        assert_eq!(decoded.anchor(), Some(anchor));
        assert_eq!(decoded.anchor_session(), Some(77));
        assert_eq!(decoded.cells, map.cells);
        assert_eq!(decoded.height_stats().cells, 0);
        assert_eq!(
            decoded.heights,
            vec![CellHeight::default(); decoded.cells.len()]
        );
    }

    #[test]
    fn a_version_one_map_still_decodes_without_an_anchor() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.integrate(Pose::ZERO, &[Point::new(1.0, 0.0)])
            .expect("integrate");
        let legacy = v1_bytes(&map);

        let decoded = OccupancyMap::decode(&legacy).expect("decode v1");
        assert_eq!(decoded.anchor(), None);
        assert_eq!(decoded.cells, map.cells);
        assert_eq!(decoded.config(), map.config());
        assert_eq!(decoded.spec(), map.spec());
    }

    #[test]
    fn sub_cell_surfaces_and_voxels_round_trip() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        let points = [Point::new(1.012, 0.018)];
        for _ in 0..3 {
            map.integrate_with_heights(Pose::ZERO, &points, &[Some(0.42)])
                .expect("integrate");
        }
        // The endpoint sits off the cell centre, so the quantised sub-cell
        // centroid must follow it instead of falling back to the centre.
        let cell = Point::new(1.02, 0.02);
        assert_eq!(map.state(cell), Some(CellState::Occupied));
        let surface = map.surfaces.get(&map.spec.index(cell).unwrap()).copied();
        let surface = surface.expect("occupied hit recorded a surface");
        assert_eq!(surface.fx, 61);
        assert_eq!(surface.fy, 92);
        let point = map.occupied_points()[0];
        assert!((point.x_m - 1.012).abs() < 0.001, "{point:?}");
        assert!((point.y_m - 0.018).abs() < 0.001, "{point:?}");

        assert_eq!(map.voxel_count(), 1);
        let voxels = map.voxel_points(10);
        assert_eq!(voxels.len(), 1);
        assert!((voxels[0].x_m - 1.012).abs() < 0.002);
        assert!((voxels[0].y_m - 0.018).abs() < 0.002);
        assert!((voxels[0].z_m - 0.42).abs() < 0.002);
        assert_eq!(voxels[0].hits, 3);

        let bytes = map.encode();
        let decoded = OccupancyMap::decode(&bytes).expect("decode v5");
        assert_eq!(decoded, map);
        assert_eq!(decoded.encode(), bytes);
        assert_eq!(decoded.voxel_points(10), voxels);

        // One or two observations stay hidden in the view and on disk.
        let mut sparse = OccupancyMap::new(spec(), test_config()).expect("map");
        for _ in 0..2 {
            sparse
                .integrate_with_heights(Pose::ZERO, &points, &[Some(0.42)])
                .expect("integrate");
        }
        assert_eq!(sparse.voxel_count(), 0);
        assert!(sparse.voxel_points(10).is_empty());
        let bytes = sparse.encode();
        let decoded = OccupancyMap::decode(&bytes).expect("decode sparse");
        assert_eq!(decoded, sparse);
    }

    #[test]
    fn a_version_four_map_still_decodes_height_evidence() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.integrate_with_heights(Pose::ZERO, &[Point::new(1.0, 0.0)], &[Some(0.45)])
            .expect("integrate");
        let mut body = Vec::new();
        body.extend_from_slice(&MAGIC);
        body.extend_from_slice(&LEGACY_V4_VERSION.to_le_bytes());
        for value in [
            map.config.occupied_log_odds,
            map.config.free_log_odds,
            map.config.min_log_odds,
            map.config.max_log_odds,
            map.config.occupied_threshold,
            map.config.free_threshold,
        ] {
            body.extend_from_slice(&value.to_le_bytes());
        }
        body.extend_from_slice(&map.spec.resolution_m().to_le_bytes());
        body.extend_from_slice(&map.spec.origin().x_m.to_le_bytes());
        body.extend_from_slice(&map.spec.origin().y_m.to_le_bytes());
        body.extend_from_slice(&(map.spec.width() as u32).to_le_bytes());
        body.extend_from_slice(&(map.spec.height() as u32).to_le_bytes());
        body.push(0);
        body.extend_from_slice(&[0_u8; 32]);
        for cell in &map.cells {
            body.extend_from_slice(&cell.to_le_bytes());
        }
        for height in &map.heights {
            body.extend_from_slice(&height.layers.to_le_bytes());
            body.extend_from_slice(&height.min_mm.to_le_bytes());
            body.extend_from_slice(&height.max_mm.to_le_bytes());
        }
        let sum = checksum(&body);
        body.extend_from_slice(&sum.to_le_bytes());

        let decoded = OccupancyMap::decode(&body).expect("decode v4");
        assert_eq!(decoded.cells, map.cells);
        assert_eq!(decoded.heights, map.heights);
        assert!(decoded.surfaces.is_empty());
        assert!(decoded.voxels.is_empty());
    }

    #[test]
    fn non_canonical_v5_sections_are_refused() {
        let mut map = OccupancyMap::new(spec(), test_config()).expect("map");
        map.integrate_with_heights(Pose::ZERO, &[Point::new(1.0, 0.0)], &[Some(0.45)])
            .expect("integrate");
        let bytes = map.encode();
        let section_at = HEADER_V3_LEN + map.cells.len() * 2;

        // An out-of-range height cell index with a matching checksum.
        let mut bad = bytes.clone();
        bad[section_at + 4..section_at + 8].copy_from_slice(&u32::MAX.to_le_bytes());
        let sum = checksum(&bad[..bad.len() - TRAILER_LEN]);
        let len = bad.len();
        bad[len - TRAILER_LEN..].copy_from_slice(&sum.to_le_bytes());
        assert_eq!(OccupancyMap::decode(&bad), Err(MapError::Section));

        // A surface entry whose cells are not occupied.
        let mut bad = bytes.clone();
        let surface_count_at = section_at + 4 + SPARSE_HEIGHT_ENTRY_LEN;
        let surface_at = surface_count_at + 4;
        bad[surface_at..surface_at + 4].copy_from_slice(&0u32.to_le_bytes());
        let sum = checksum(&bad[..bad.len() - TRAILER_LEN]);
        let len = bad.len();
        bad[len - TRAILER_LEN..].copy_from_slice(&sum.to_le_bytes());
        assert_eq!(OccupancyMap::decode(&bad), Err(MapError::Section));

        // A truncated section is a length mismatch, not a partial map.
        assert_eq!(
            OccupancyMap::decode(&bytes[..bytes.len() - 1]),
            Err(MapError::Length)
        );
    }

    #[test]
    fn occupied_points_are_the_cells_above_the_threshold() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let points = room.scan(Pose::ZERO, 720, 0.0, 1);
        let mut map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");
        for _ in 0..3 {
            map.integrate(Pose::ZERO, &points).expect("integrate");
        }

        let occupied = map.occupied_points();
        assert_eq!(occupied.len(), map.counts().occupied);
        assert!(occupied
            .iter()
            .all(|point| map.state(*point) == Some(CellState::Occupied)));
    }

    #[test]
    fn damaged_maps_are_refused() {
        let map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");
        let bytes = map.encode();

        assert_eq!(OccupancyMap::decode(&[]), Err(MapError::Length));
        assert_eq!(
            OccupancyMap::decode(&bytes[..bytes.len() - 1]),
            Err(MapError::Length)
        );

        let mut foreign = bytes.clone();
        foreign[0] = b'X';
        foreign[1] = b'X';
        assert_eq!(OccupancyMap::decode(&foreign), Err(MapError::Magic));

        let mut future = bytes.clone();
        future[8] = 6;
        assert_eq!(OccupancyMap::decode(&future), Err(MapError::Version(6)));

        // A v3 anchor with an invalid flag or non-finite pose is refused.
        let mut map = OccupancyMap::new(spec(), MapConfig::default()).expect("map");
        map.set_anchor(Pose {
            x_m: 1.0,
            y_m: 2.0,
            yaw_rad: 0.5,
        })
        .expect("anchor");
        let mut bad = map.encode();
        bad[ANCHOR_FLAG_AT] = 2;
        let sum = checksum(&bad[..bad.len() - TRAILER_LEN]);
        let len = bad.len();
        bad[len - TRAILER_LEN..].copy_from_slice(&sum.to_le_bytes());
        assert_eq!(OccupancyMap::decode(&bad), Err(MapError::Anchor));

        let mut bad = map.encode();
        let nan = f64::NAN.to_le_bytes();
        bad[ANCHOR_POSE_AT..ANCHOR_POSE_AT + 8].copy_from_slice(&nan);
        let sum = checksum(&bad[..bad.len() - TRAILER_LEN]);
        let len = bad.len();
        bad[len - TRAILER_LEN..].copy_from_slice(&sum.to_le_bytes());
        assert_eq!(OccupancyMap::decode(&bad), Err(MapError::Anchor));

        let mut flipped = bytes.clone();
        flipped[HEADER_LEN] ^= 0xFF;
        assert_eq!(OccupancyMap::decode(&flipped), Err(MapError::Checksum));
    }
}
