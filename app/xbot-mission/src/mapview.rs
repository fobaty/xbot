//! Rasterised map for the dashboard.
//!
//! The page has to see where the walls are to post a goal worth driving to, so
//! the navigation map is rendered at the native occupancy cell resolution. The
//! live bench preview is fetched repeatedly while mapping, so it keeps a cap
//! on the long side. Both are built once per revision on demand; the pose and
//! the goal keep coming from the ordinary snapshot, so the canvas can never
//! disagree with the numbers beside it.

use serde::Serialize;
use xbot_nav_core::{CellState, OccupancyMap, Point, VOXEL_RESOLUTION_M};

/// Longest side of the live preview, in pixels. A 12 m grid at 2.5 cm cells is
/// 480 x 480 and stays 1:1; the default 24 m grid is downsampled by two.
const MAX_PIXELS: usize = 480;

/// Voxels carried by the live preview. The payload is refreshed repeatedly
/// while mapping, so it keeps the strongest repeated returns and reports how
/// many exist in total.
const PREVIEW_VOXEL_LIMIT: usize = 4_000;

/// Voxels carried by a saved map view. The page fetches it once per map.
const FULL_VOXEL_LIMIT: usize = 20_000;

/// One repeated 3D return for the interactive map view, in millimetres.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MapVoxel {
    pub x_mm: i32,
    pub y_mm: i32,
    pub z_mm: i32,
    pub hits: u32,
}

/// A saved map rendered at one character per pixel, with 3D evidence for the
/// interactive view.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MapView {
    pub resolution_m: f64,
    pub origin_x_m: f64,
    pub origin_y_m: f64,
    /// Pixel columns.
    pub width: usize,
    /// Pixel rows.
    pub height: usize,
    /// Map cells covered by one pixel on each side.
    pub scale: usize,
    /// Row-major, one character per pixel, first row is the lowest y. `0` is
    /// unknown, `1` free, `2` occupied.
    pub pixels: String,
    pub height_cells: usize,
    pub height_layers: usize,
    pub height_min_m: Option<f64>,
    pub height_max_m: Option<f64>,
    /// Side of one 3D evidence voxel, in metres.
    pub voxel_resolution_m: f64,
    /// Repeated voxels stored by the map before the payload cap.
    pub voxel_total: usize,
    /// Repeated voxels for the 3D view, sorted spatially; when capped, the
    /// most observed voxels are kept.
    pub voxels: Vec<MapVoxel>,
}

impl MapView {
    pub fn build(map: &OccupancyMap) -> Self {
        let spec = map.spec();
        let longest = spec.width().max(spec.height());
        Self::scaled(
            map,
            longest.div_ceil(MAX_PIXELS).max(1),
            PREVIEW_VOXEL_LIMIT,
        )
    }

    /// Native resolution, one pixel per occupancy cell. Used for saved
    /// navigation maps where a 1:1 view preserves every LiDAR return.
    pub fn build_full(map: &OccupancyMap) -> Self {
        Self::scaled(map, 1, FULL_VOXEL_LIMIT)
    }

    /// A pixel takes the strongest evidence under it: one occupied cell makes
    /// the whole pixel occupied, so a thin wall survives downsampling instead of
    /// averaging away into the floor.
    fn scaled(map: &OccupancyMap, scale: usize, voxel_limit: usize) -> Self {
        let spec = map.spec();
        let width = spec.width().div_ceil(scale);
        let height = spec.height().div_ceil(scale);
        let resolution = spec.resolution_m();
        let origin = spec.origin();
        let mut pixels = String::with_capacity(width * height);

        for row in 0..height {
            for column in 0..width {
                let mut state = CellState::Unknown;
                for dy in 0..scale {
                    let y = row * scale + dy;
                    if y >= spec.height() {
                        break;
                    }
                    for dx in 0..scale {
                        let x = column * scale + dx;
                        if x >= spec.width() {
                            break;
                        }
                        let centre = Point::new(
                            origin.x_m + (x as f64 + 0.5) * resolution,
                            origin.y_m + (y as f64 + 0.5) * resolution,
                        );
                        match map.state(centre) {
                            Some(CellState::Occupied) => state = CellState::Occupied,
                            Some(CellState::Free) if state != CellState::Occupied => {
                                state = CellState::Free;
                            }
                            Some(CellState::Free) | Some(CellState::Unknown) | None => {}
                        }
                    }
                }
                pixels.push(match state {
                    CellState::Unknown => '0',
                    CellState::Free => '1',
                    CellState::Occupied => '2',
                });
            }
        }
        let heights = map.height_stats();
        let voxel_total = map.voxel_count();
        let voxels = map
            .voxel_points(voxel_limit)
            .into_iter()
            .map(|point| MapVoxel {
                x_mm: (point.x_m * 1000.0).round() as i32,
                y_mm: (point.y_m * 1000.0).round() as i32,
                z_mm: (point.z_m * 1000.0).round() as i32,
                hits: point.hits,
            })
            .collect();

        Self {
            resolution_m: resolution,
            origin_x_m: origin.x_m,
            origin_y_m: origin.y_m,
            width,
            height,
            scale,
            pixels,
            height_cells: heights.cells,
            height_layers: heights.used_layers(),
            height_min_m: heights.min_m,
            height_max_m: heights.max_m,
            voxel_resolution_m: VOXEL_RESOLUTION_M,
            voxel_total,
            voxels,
        }
    }
}

/// Arrow for a moving cluster, in floor metres and metres per second.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionArrow {
    pub x_m: f64,
    pub y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
}

/// Live bench preview: the map plus the moving-return overlay. The overlay is
/// one character per map pixel (`1` moving, `0` static) and is aligned with
/// `map.pixels`, so the page can paint both from one response.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LiveMapView {
    #[serde(flatten)]
    pub map: MapView,
    pub motion: String,
    pub arrows: Vec<MotionArrow>,
}

impl LiveMapView {
    pub fn build(
        map: &OccupancyMap,
        motion_cells: &[(usize, usize)],
        arrows: Vec<MotionArrow>,
    ) -> Self {
        let map_view = MapView::build(map);
        let spec = map.spec();
        let width = map_view.width;
        let height = map_view.height;
        let scale = map_view.scale;
        let mut motion = vec![b'0'; width * height];
        for &(cell_x, cell_y) in motion_cells {
            if cell_x >= spec.width() || cell_y >= spec.height() {
                continue;
            }
            let px = cell_x / scale;
            let py = cell_y / scale;
            motion[py * width + px] = b'1';
        }
        Self {
            map: map_view,
            motion: String::from_utf8(motion).expect("ASCII motion mask"),
            arrows,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use xbot_nav_core::{GridSpec, MapConfig, Pose};

    fn map(width: usize, height: usize, resolution: f64) -> OccupancyMap {
        let spec = GridSpec::new(Point::new(0.0, 0.0), resolution, width, height).expect("grid");
        OccupancyMap::new(spec, MapConfig::default()).expect("map")
    }

    /// Three hits on one point: the default thresholds need more than one.
    fn hit(map: &mut OccupancyMap, x: f64, y: f64) {
        for _ in 0..3 {
            map.integrate(Pose::ZERO, &[Point::new(x, y)])
                .expect("integrate");
        }
    }

    fn pixel(view: &MapView, column: usize, row: usize) -> char {
        view.pixels
            .chars()
            .nth(row * view.width + column)
            .expect("pixel")
    }

    #[test]
    fn height_evidence_reaches_the_stats_and_voxel_payload() {
        let mut occupancy = map(10, 10, 0.1);
        let point = Point::new(0.95, 0.05);
        let heights = [Some(0.55)];
        for _ in 0..3 {
            occupancy
                .integrate_with_heights(Pose::ZERO, &[point], &heights)
                .expect("height hit");
        }
        let view = MapView::build(&occupancy);
        assert_eq!(view.height_cells, 1);
        assert_eq!(view.height_layers, 1);
        assert!(view.height_min_m.is_some_and(|z| (z - 0.55).abs() < 1e-9));
        assert!(view.height_max_m.is_some_and(|z| (z - 0.55).abs() < 1e-9));
        assert_eq!(view.voxel_resolution_m, 0.02);
        assert_eq!(view.voxel_total, 1);
        assert_eq!(
            view.voxels,
            vec![MapVoxel {
                x_mm: 950,
                y_mm: 50,
                z_mm: 550,
                hits: 3,
            }]
        );

        let mut legacy = map(10, 10, 0.1);
        hit(&mut legacy, 0.95, 0.05);
        let legacy_view = MapView::build(&legacy);
        assert_eq!(legacy_view.height_cells, 0);
        assert!(legacy_view.voxels.is_empty());
        assert_eq!(legacy_view.voxel_total, 0);
    }

    #[test]
    fn a_capped_voxel_payload_keeps_the_most_observed_returns() {
        let mut occupancy = map(10, 10, 0.1);
        let point = Point::new(0.95, 0.05);
        for _ in 0..3 {
            occupancy
                .integrate_with_heights(Pose::ZERO, &[point], &[Some(0.55)])
                .expect("height hit");
        }
        for _ in 0..4 {
            occupancy
                .integrate_with_heights(Pose::ZERO, &[point], &[Some(0.75)])
                .expect("height hit");
        }
        let view = MapView::scaled(&occupancy, 1, 1);
        assert_eq!(view.voxel_total, 2);
        assert_eq!(view.voxels.len(), 1);
        assert_eq!(view.voxels[0].z_mm, 750);
        assert_eq!(view.voxels[0].hits, 4);
    }

    #[test]
    fn a_small_map_stays_one_pixel_per_cell() {
        let mut map = map(10, 10, 0.1);
        hit(&mut map, 0.95, 0.05);

        let view = MapView::build(&map);
        assert_eq!((view.width, view.height, view.scale), (10, 10, 1));
        assert_eq!(view.resolution_m, 0.1);
        assert_eq!(view.origin_x_m, 0.0);
        // Row 0 is the lowest y, so the hit at y = 0.05 is in the first row and
        // the unvisited rows after it are still unknown.
        assert_eq!(pixel(&view, 9, 0), '2');
        assert_eq!(pixel(&view, 0, 1), '0');
        assert_eq!(pixel(&view, 0, 9), '0');
    }

    #[test]
    fn a_long_map_is_downsampled_and_thin_walls_survive() {
        let mut map = map(600, 2, 0.05);
        hit(&mut map, 29.95, 0.05);

        let view = MapView::build(&map);
        assert_eq!((view.width, view.height, view.scale), (300, 1, 2));
        assert_eq!(pixel(&view, 299, 0), '2');
        // The beam crossed the left end of the grid on its way there.
        assert_eq!(pixel(&view, 0, 0), '1');
    }

    #[test]
    fn occupied_evidence_wins_inside_one_pixel() {
        let mut map = map(20, 20, 0.1);
        hit(&mut map, 1.95, 0.05);

        let view = MapView::scaled(&map, 2, PREVIEW_VOXEL_LIMIT);
        assert_eq!((view.width, view.height), (10, 10));
        // Pixel 9 covers cells 18 and 19: one is crossed free, one is hit.
        assert_eq!(pixel(&view, 9, 0), '2');
        assert_eq!(pixel(&view, 8, 0), '1');
    }

    #[test]
    fn a_saved_navigation_map_keeps_native_cells_past_the_preview_cap() {
        let map = map(600, 480, 0.05);
        let view = MapView::build_full(&map);
        assert_eq!((view.width, view.height, view.scale), (600, 480, 1));
    }

    #[test]
    fn an_empty_map_is_all_unknown() {
        let view = MapView::build(&map(8, 4, 0.05));
        assert_eq!(view.width, 8);
        assert_eq!(view.height, 4);
        assert_eq!(view.pixels, "0".repeat(32));
    }
}
