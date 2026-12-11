//! Grid geometry shared by the distance field and the occupancy map.
//!
//! Both consumers store one value per cell, row-major, over a rectangle whose
//! lower-left corner sits in the floor frame. They must agree on the
//! point-to-cell rule or a matched pose and a mapped cell would mean different
//! places, so the rule lives here once: a point belongs to the cell that
//! contains it, boundaries included in the upper cell.
//!
//! The grid is geometry only. It owns no cells and allocates nothing beyond
//! itself; the field and the map decide what a cell holds.

use crate::geometry::Point;

/// Largest grid this crate will allocate, in cells. At 4 M cells a 5 cm grid
/// covers 100 m x 100 m, far beyond one room, and keeps the occupancy map
/// within a few megabytes on the Zero 2 W.
pub const MAX_GRID_CELLS: usize = 4_000_000;

/// A grid geometry that cannot be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GridError {
    /// Resolution is not a positive, finite number.
    Resolution,
    /// Margin is not a non-negative, finite number.
    Margin,
    /// No finite point was supplied.
    Empty,
    /// Origin is not a finite point.
    Origin,
    /// The requested grid exceeds [`MAX_GRID_CELLS`] or has a zero dimension.
    TooLarge,
}

impl core::fmt::Display for GridError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            GridError::Resolution => "resolution must be a positive, finite number",
            GridError::Margin => "margin must be a non-negative, finite number",
            GridError::Empty => "no finite points to cover",
            GridError::Origin => "grid origin must be finite",
            GridError::TooLarge => "grid is empty or too large",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for GridError {}

/// Cell size, dimensions and the floor-frame position of the lower-left
/// corner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridSpec {
    resolution_m: f64,
    width: usize,
    height: usize,
    origin: Point,
}

impl GridSpec {
    /// Builds a grid whose lower-left corner sits at `origin`.
    pub fn new(
        origin: Point,
        resolution_m: f64,
        width: usize,
        height: usize,
    ) -> Result<Self, GridError> {
        if !(resolution_m.is_finite() && resolution_m > 0.0) {
            return Err(GridError::Resolution);
        }
        if !origin.is_finite() {
            return Err(GridError::Origin);
        }
        let cells = width
            .checked_mul(height)
            .filter(|cells| *cells > 0 && *cells <= MAX_GRID_CELLS);
        if cells.is_none() {
            return Err(GridError::TooLarge);
        }
        Ok(Self {
            resolution_m,
            width,
            height,
            origin,
        })
    }

    /// Smallest grid at `resolution_m` that covers every finite point plus
    /// `margin_m` around the bounding box.
    pub fn around_points(
        points: &[Point],
        resolution_m: f64,
        margin_m: f64,
    ) -> Result<Self, GridError> {
        if !(resolution_m.is_finite() && resolution_m > 0.0) {
            return Err(GridError::Resolution);
        }
        if !(margin_m.is_finite() && margin_m >= 0.0) {
            return Err(GridError::Margin);
        }

        let mut min = Point {
            x_m: f64::INFINITY,
            y_m: f64::INFINITY,
        };
        let mut max = Point {
            x_m: f64::NEG_INFINITY,
            y_m: f64::NEG_INFINITY,
        };
        let mut found = false;
        for point in points.iter().filter(|point| point.is_finite()) {
            found = true;
            min.x_m = min.x_m.min(point.x_m);
            min.y_m = min.y_m.min(point.y_m);
            max.x_m = max.x_m.max(point.x_m);
            max.y_m = max.y_m.max(point.y_m);
        }
        if !found {
            return Err(GridError::Empty);
        }

        let width = cell_count(max.x_m - min.x_m + 2.0 * margin_m, resolution_m)?;
        let height = cell_count(max.y_m - min.y_m + 2.0 * margin_m, resolution_m)?;
        Self::new(
            Point {
                x_m: min.x_m - margin_m,
                y_m: min.y_m - margin_m,
            },
            resolution_m,
            width,
            height,
        )
    }

    pub fn resolution_m(&self) -> f64 {
        self.resolution_m
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn origin(&self) -> Point {
        self.origin
    }

    /// Row-major index of the cell that contains `point`, or `None` when the
    /// point is non-finite or outside the grid.
    pub fn index(&self, point: Point) -> Option<usize> {
        let (x, y) = self.cell_of(point)?;
        Some(y * self.width + x)
    }

    /// Cell coordinates of the cell that contains `point`.
    pub fn cell_of(&self, point: Point) -> Option<(usize, usize)> {
        if !point.is_finite() {
            return None;
        }
        let fx = (point.x_m - self.origin.x_m) / self.resolution_m;
        let fy = (point.y_m - self.origin.y_m) / self.resolution_m;
        if !(fx >= 0.0 && fy >= 0.0) {
            return None;
        }
        let x = fx.floor() as usize;
        let y = fy.floor() as usize;
        if x >= self.width || y >= self.height {
            return None;
        }
        Some((x, y))
    }

    /// Centre of cell `(x, y)` in the floor frame, or `None` when the cell is
    /// outside the grid.
    pub fn cell_centre(&self, x: usize, y: usize) -> Option<Point> {
        if x >= self.width || y >= self.height {
            return None;
        }
        Some(Point {
            x_m: self.origin.x_m + (x as f64 + 0.5) * self.resolution_m,
            y_m: self.origin.y_m + (y as f64 + 0.5) * self.resolution_m,
        })
    }
}

/// Walks the cells a straight segment passes through, from the cell containing
/// `from` to the cell containing `to`, both included.
///
/// The occupancy map traces its rays with this walk and the planner checks its
/// path segments with it, so "the cells a beam crossed" and "the cells a path
/// crosses" are the same set by construction. Coordinates are signed: a segment
/// that leaves the grid keeps stepping, and the caller decides what an outside
/// cell means.
#[derive(Clone, Debug)]
pub(crate) struct SegmentWalk {
    current: (isize, isize),
    end: (isize, isize),
    step: (isize, isize),
    /// Distance along the segment, in cells, at which the next x or y boundary
    /// is crossed.
    t_max: (f64, f64),
    /// Distance between two x or y boundaries.
    t_delta: (f64, f64),
    done: bool,
}

impl SegmentWalk {
    /// `None` when either endpoint is not finite.
    pub(crate) fn new(spec: GridSpec, from: Point, to: Point) -> Option<Self> {
        if !from.is_finite() || !to.is_finite() {
            return None;
        }

        // Work in fractional cell coordinates so a step to the next cell
        // boundary is one unit in `t`.
        let resolution = spec.resolution_m();
        let origin = spec.origin();
        let ox = (from.x_m - origin.x_m) / resolution;
        let oy = (from.y_m - origin.y_m) / resolution;
        let ex = (to.x_m - origin.x_m) / resolution;
        let ey = (to.y_m - origin.y_m) / resolution;

        let current = (ox.floor() as isize, oy.floor() as isize);
        let end = (ex.floor() as isize, ey.floor() as isize);
        let step = (
            isize::from(end.0 > current.0) - isize::from(end.0 < current.0),
            isize::from(end.1 > current.1) - isize::from(end.1 < current.1),
        );

        let mut t_max = (f64::INFINITY, f64::INFINITY);
        let mut t_delta = (f64::INFINITY, f64::INFINITY);
        if step.0 != 0 {
            let boundary = if step.0 > 0 {
                (current.0 + 1) as f64
            } else {
                current.0 as f64
            };
            t_max.0 = (boundary - ox) / (ex - ox);
            t_delta.0 = (1.0 / (ex - ox)).abs();
        }
        if step.1 != 0 {
            let boundary = if step.1 > 0 {
                (current.1 + 1) as f64
            } else {
                current.1 as f64
            };
            t_max.1 = (boundary - oy) / (ey - oy);
            t_delta.1 = (1.0 / (ey - oy)).abs();
        }

        Some(Self {
            current,
            end,
            step,
            t_max,
            t_delta,
            done: false,
        })
    }

    /// The cell containing the far endpoint.
    pub(crate) fn end(&self) -> (isize, isize) {
        self.end
    }
}

impl Iterator for SegmentWalk {
    type Item = (isize, isize);

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let cell = self.current;
        if cell == self.end {
            self.done = true;
            return Some(cell);
        }
        // Ties step in x; the skipped diagonal cell is not on the ray's
        // interior, so its evidence belongs to its neighbours.
        if self.t_max.0 <= self.t_max.1 {
            self.current.0 += self.step.0;
            self.t_max.0 += self.t_delta.0;
        } else {
            self.current.1 += self.step.1;
            self.t_max.1 += self.t_delta.1;
        }
        Some(cell)
    }
}

fn cell_count(span_m: f64, resolution_m: f64) -> Result<usize, GridError> {
    let cells = (span_m / resolution_m).ceil() + 1.0;
    if !cells.is_finite() || cells < 1.0 || cells > MAX_GRID_CELLS as f64 {
        return Err(GridError::TooLarge);
    }
    Ok(cells as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_belongs_to_the_cell_that_contains_it() {
        let spec = GridSpec::new(Point::new(-1.0, -1.0), 0.5, 4, 4).expect("grid");

        assert_eq!(spec.cell_of(Point::new(-1.0, -1.0)), Some((0, 0)));
        assert_eq!(spec.cell_of(Point::new(-0.51, -0.49)), Some((0, 1)));
        assert_eq!(spec.cell_of(Point::new(0.99, -0.01)), Some((3, 1)));
        assert_eq!(spec.index(Point::new(0.0, 0.0)), Some(2 * 4 + 2));
    }

    #[test]
    fn points_outside_the_grid_have_no_cell() {
        let spec = GridSpec::new(Point::ORIGIN, 0.5, 2, 2).expect("grid");

        assert_eq!(spec.cell_of(Point::new(-0.01, 0.0)), None);
        assert_eq!(spec.cell_of(Point::new(1.0, 0.5)), None);
        assert_eq!(spec.cell_of(Point::new(f64::NAN, 0.0)), None);
        assert_eq!(spec.cell_centre(2, 0), None);
    }

    #[test]
    fn the_centre_is_half_a_cell_from_the_corner() {
        let spec = GridSpec::new(Point::new(-1.0, 2.0), 0.5, 4, 4).expect("grid");
        assert_eq!(spec.cell_centre(0, 0), Some(Point::new(-0.75, 2.25)));
        assert_eq!(spec.cell_centre(3, 3), Some(Point::new(0.75, 3.75)));
    }

    #[test]
    fn the_grid_covers_the_bounding_box_with_the_margin() {
        let spec =
            GridSpec::around_points(&[Point::new(-1.0, 2.0), Point::new(1.0, 3.0)], 0.1, 0.2)
                .expect("grid");

        assert!((spec.origin().x_m + 1.2).abs() < 1e-12);
        assert!((spec.origin().y_m - 1.8).abs() < 1e-12);
        assert_eq!(spec.width(), 25);
        assert_eq!(spec.height(), 15);
    }

    #[test]
    fn invalid_grids_are_refused() {
        assert_eq!(
            GridSpec::new(Point::ORIGIN, 0.0, 4, 4),
            Err(GridError::Resolution)
        );
        assert_eq!(
            GridSpec::new(Point::new(f64::NAN, 0.0), 0.1, 4, 4),
            Err(GridError::Origin)
        );
        assert_eq!(
            GridSpec::new(Point::ORIGIN, 0.1, 0, 4),
            Err(GridError::TooLarge)
        );
        assert_eq!(
            GridSpec::new(Point::ORIGIN, 0.01, 100_000, 100_000),
            Err(GridError::TooLarge)
        );
        assert_eq!(
            GridSpec::around_points(&[], 0.1, 0.0),
            Err(GridError::Empty)
        );
        assert_eq!(
            GridSpec::around_points(&[Point::new(f64::INFINITY, 0.0)], 0.1, 0.0),
            Err(GridError::Empty)
        );
        assert_eq!(
            GridSpec::around_points(&[Point::ORIGIN], 0.1, -0.1),
            Err(GridError::Margin)
        );
    }
}
