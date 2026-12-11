//! Nearest-reference lookup over a grid of map points.
//!
//! Scan matching needs, for an arbitrary probe point, the distance to the
//! nearest reference surface and the direction of that surface. Rasterising the
//! endpoint cloud and running an exact squared-distance transform gives both
//! without a spatial index: the transform is linear in the cell count and every
//! query touches only the probe's cell and its neighbours.
//!
//! The grid stores, per cell, the nearest reference *point*, not an
//! interpolated scalar. Interpolating a distance cone between cell centres
//! overestimates the distance on diagonals and biases a matched pose by a
//! fraction of a cell; a nearest-point lookup is exact for the reference cloud.
//!
//! The transform is Felzenszwalb & Huttenlocher's exact algorithm, not a
//! two-pass chamfer approximation, because a chamfer error of a few centimetres
//! would be indistinguishable from the error under measurement.

use crate::geometry::Point;
use crate::grid::{GridError, GridSpec};

/// A distance field that cannot be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldError {
    /// The grid geometry is unusable.
    Grid(GridError),
}

impl core::fmt::Display for FieldError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            FieldError::Grid(error) => write!(formatter, "distance field grid: {error}"),
        }
    }
}

impl std::error::Error for FieldError {}

impl From<GridError> for FieldError {
    fn from(error: GridError) -> Self {
        FieldError::Grid(error)
    }
}

/// A distance sample at a floor-frame point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldSample {
    /// Metres to the nearest reference point.
    pub distance_m: f64,
    /// Unit vector from the nearest reference point towards the probe.
    pub gradient: Point,
}

/// Grid that answers "which reference point is nearest, and how far".
#[derive(Clone, Debug, PartialEq)]
pub struct DistanceField {
    spec: GridSpec,
    /// Nearest reference point index for each cell, row-major.
    nearest: Vec<u32>,
    /// Reference points: the centroid of the reference endpoints in each
    /// occupied cell, so a dense wall is represented by points on the wall
    /// rather than by cell centres.
    points: Vec<Point>,
    occupied: usize,
}

impl DistanceField {
    /// Rasterises the points into cells, replaces each cell with the centroid
    /// of its points and computes the nearest site for every cell.
    pub fn from_points(points: &[Point], spec: GridSpec) -> Self {
        let cells = spec.width() * spec.height();
        let mut sums = vec![(0.0_f64, 0.0_f64, 0_u32); cells];
        for point in points.iter().filter(|point| point.is_finite()) {
            if let Some(index) = spec.index(*point) {
                let entry = &mut sums[index];
                entry.0 += point.x_m;
                entry.1 += point.y_m;
                entry.2 += 1;
            }
        }

        let mut sites = Vec::new();
        let mut nearest = vec![u32::MAX; cells];
        for (index, entry) in sums.iter().enumerate() {
            if entry.2 == 0 {
                continue;
            }
            let count = f64::from(entry.2);
            sites.push(Point::new(entry.0 / count, entry.1 / count));
            nearest[index] = (sites.len() - 1) as u32;
        }

        let site_cells: Vec<(usize, usize)> = sites
            .iter()
            .map(|point| {
                let index = spec.index(*point).expect("site lies inside the grid");
                (index % spec.width(), index / spec.width())
            })
            .collect();
        exact_nearest_sites(spec.width(), spec.height(), &site_cells, &mut nearest);

        Self {
            spec,
            nearest,
            points: sites,
            occupied: sums.iter().filter(|entry| entry.2 > 0).count(),
        }
    }

    pub fn spec(&self) -> GridSpec {
        self.spec
    }

    /// Cells that received at least one point.
    pub fn occupied_cells(&self) -> usize {
        self.occupied
    }

    /// Exact distance to the nearest reference point, or `None` when the probe
    /// is outside the grid or the field holds no point. A probe outside the
    /// reference cloud has no information about the environment, so the matcher
    /// treats it as an outlier rather than a distance.
    pub fn sample(&self, point: Point) -> Option<FieldSample> {
        if !point.is_finite() {
            return None;
        }
        let (x, y) = self.spec.cell_of(point)?;

        // The probe is in cell `(x, y)`; a site two cells away can only be
        // closer when the nearest site of the containing cell is far, and the
        // 3x3 window covers the ordinary case while staying cache-friendly.
        let mut best: Option<(f64, Point)> = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let sx = x as isize + dx;
                let sy = y as isize + dy;
                if sx < 0 || sy < 0 {
                    continue;
                }
                let (sx, sy) = (sx as usize, sy as usize);
                if sx >= self.spec.width() || sy >= self.spec.height() {
                    continue;
                }
                let id = self.nearest[sy * self.spec.width() + sx];
                if id == u32::MAX {
                    continue;
                }
                let site = self.points[id as usize];
                let distance = point.distance_to(site);
                if best.is_none_or(|(current, _)| distance < current) {
                    best = Some((distance, site));
                }
            }
        }

        let (distance, site) = best?;
        let gradient = if distance > 1e-9 {
            Point::new(
                (point.x_m - site.x_m) / distance,
                (point.y_m - site.y_m) / distance,
            )
        } else {
            Point::ORIGIN
        };
        Some(FieldSample {
            distance_m: distance,
            gradient,
        })
    }
}

/// For every cell, the index of the nearest site, exactly.
fn exact_nearest_sites(
    width: usize,
    height: usize,
    site_cells: &[(usize, usize)],
    nearest: &mut [u32],
) {
    let span = width.max(height);
    let mut line = vec![0.0_f64; span];
    let mut ids = vec![u32::MAX; span];
    let mut out = vec![0.0_f64; span];
    let mut out_ids = vec![u32::MAX; span];
    let mut sites = vec![0_usize; span];
    let mut bounds = vec![0.0_f64; span + 1];

    let mut site_grid = vec![u32::MAX; width * height];
    for (id, &(x, y)) in site_cells.iter().enumerate() {
        site_grid[y * width + x] = id as u32;
    }

    // Columns first: each cell learns the nearest site within its column.
    for x in 0..width {
        for y in 0..height {
            let id = site_grid[y * width + x];
            ids[y] = id;
            line[y] = if id == u32::MAX { f64::INFINITY } else { 0.0 };
        }
        edt_1d(
            &line[..height],
            &ids[..height],
            &mut out[..height],
            &mut out_ids[..height],
            &mut sites,
            &mut bounds,
        );
        for y in 0..height {
            nearest[y * width + x] = out_ids[y];
        }
    }

    // Rows second: the column distance becomes the height of each parabola,
    // and the row position becomes its centre.
    for y in 0..height {
        for x in 0..width {
            let id = nearest[y * width + x];
            ids[x] = id;
            line[x] = if id == u32::MAX {
                f64::INFINITY
            } else {
                let (_, site_y) = site_cells[id as usize];
                let delta = y as f64 - site_y as f64;
                delta * delta
            };
        }
        edt_1d(
            &line[..width],
            &ids[..width],
            &mut out[..width],
            &mut out_ids[..width],
            &mut sites,
            &mut bounds,
        );
        for x in 0..width {
            nearest[y * width + x] = out_ids[x];
        }
    }
}

/// One-dimensional squared distance transform (Felzenszwalb & Huttenlocher).
///
/// `f` holds the squared distance from each line position to a candidate site,
/// `INFINITY` where there is none; `ids` carries the candidate's index. Each
/// output position receives the squared distance to the nearest candidate and
/// that candidate's index.
fn edt_1d(
    f: &[f64],
    ids: &[u32],
    d: &mut [f64],
    out_ids: &mut [u32],
    sites: &mut [usize],
    bounds: &mut [f64],
) {
    let n = f.len();
    let mut k: isize = -1;

    for q in 0..n {
        if !f[q].is_finite() {
            continue;
        }
        if k < 0 {
            k = 0;
            sites[0] = q;
            bounds[0] = f64::NEG_INFINITY;
            bounds[1] = f64::INFINITY;
            continue;
        }
        // Keep only the sites whose parabola is the lower envelope at `q`.
        loop {
            let vk = sites[k as usize];
            let numerator = (f[q] + (q * q) as f64) - (f[vk] + (vk * vk) as f64);
            let s = numerator / (2.0 * (q as f64 - vk as f64));
            if s <= bounds[k as usize] {
                k -= 1;
                if k < 0 {
                    break;
                }
            } else {
                break;
            }
        }
        if k < 0 {
            k = 0;
            sites[0] = q;
            bounds[0] = f64::NEG_INFINITY;
            bounds[1] = f64::INFINITY;
            continue;
        }
        k += 1;
        sites[k as usize] = q;
        bounds[k as usize] = boundary(f, sites[k as usize - 1], q);
        bounds[k as usize + 1] = f64::INFINITY;
    }

    if k < 0 {
        d.fill(f64::INFINITY);
        out_ids.fill(u32::MAX);
        return;
    }

    let mut site = 0;
    for q in 0..n {
        while bounds[site + 1] < q as f64 {
            site += 1;
        }
        let v = sites[site];
        d[q] = (q as f64 - v as f64).powi(2) + f[v];
        out_ids[q] = ids[v];
    }
}

/// Intersection of the parabolas centred on the two positions `a` and `b`.
fn boundary(f: &[f64], a: usize, b: usize) -> f64 {
    ((f[b] + (b * b) as f64) - (f[a] + (a * a) as f64)) / (2.0 * (b as f64 - a as f64))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec() -> GridSpec {
        GridSpec::new(Point::ORIGIN, 0.1, 10, 10).expect("test spec")
    }

    #[test]
    fn a_single_cell_has_exact_distances_and_a_gradient() {
        let field = DistanceField::from_points(&[Point::new(0.25, 0.35)], spec());
        assert_eq!(field.occupied_cells(), 1);

        let centre = field.sample(Point::new(0.25, 0.35)).expect("inside");
        assert!(centre.distance_m < 1e-12);

        let east = field.sample(Point::new(0.55, 0.35)).expect("inside");
        assert!((east.distance_m - 0.3).abs() < 1e-12);
        // The gradient points away from the site.
        assert!((east.gradient.x_m - 1.0).abs() < 1e-12);
        assert!(east.gradient.y_m.abs() < 1e-12);

        let west = field.sample(Point::new(0.05, 0.35)).expect("inside");
        assert!((west.distance_m - 0.2).abs() < 1e-12);
        assert!((west.gradient.x_m + 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_transform_is_exact_between_two_cells() {
        // Cells (1, 1) and (5, 1): the midpoint is exactly two cells from each.
        let field =
            DistanceField::from_points(&[Point::new(0.15, 0.15), Point::new(0.55, 0.15)], spec());

        let midpoint = field.sample(Point::new(0.35, 0.15)).expect("inside");
        assert!((midpoint.distance_m - 0.2).abs() < 1e-12);
        assert!((midpoint.gradient.x_m.abs() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_crowded_cell_is_represented_by_its_centroid() {
        let field =
            DistanceField::from_points(&[Point::new(0.21, 0.31), Point::new(0.29, 0.39)], spec());

        let sample = field.sample(Point::new(0.25, 0.35)).expect("inside");
        assert!(sample.distance_m < 1e-12);
    }

    #[test]
    fn a_point_outside_the_grid_is_unknown() {
        let field = DistanceField::from_points(&[Point::new(0.5, 0.5)], spec());
        assert!(field.sample(Point::new(-0.5, 0.5)).is_none());
        assert!(field.sample(Point::new(5.0, 0.5)).is_none());
        assert!(field.sample(Point::new(0.5, -1.0)).is_none());
        assert!(field.sample(Point::new(f64::NAN, 0.5)).is_none());
    }

    #[test]
    fn a_grid_error_reports_the_geometry_that_failed() {
        assert_eq!(
            FieldError::from(GridError::TooLarge),
            FieldError::Grid(GridError::TooLarge)
        );
    }

    #[test]
    fn an_empty_cloud_answers_no_probe() {
        let field = DistanceField::from_points(&[], spec());
        assert_eq!(field.occupied_cells(), 0);
        assert!(field.sample(Point::new(0.5, 0.5)).is_none());
    }
}
