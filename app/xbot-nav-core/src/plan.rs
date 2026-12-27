//! Path planning over the occupancy map.
//!
//! The planner answers two questions: which cells connect the robot's pose to a
//! goal, and where can the robot drive in a straight line between them. A*
//! runs on the map grid; the resulting cell chain is then shortened by line of
//! sight, so the follower gets a handful of corners instead of one waypoint per
//! 5 cm cell.
//!
//! Passability is the safety half of the planner. An occupied cell is never
//! passable, an unknown cell is not passable unless the caller explicitly
//! allows it, and an optional clearance margin keeps the path away from the
//! walls by the robot's own radius. The start cell is the one exception: the
//! robot is in it, so an unknown start is accepted and the clearance margin is
//! not applied there. A start cell the map calls occupied is refused, because
//! that is a localisation or map disagreement and not something to plan
//! through. When clearance blocks every neighbour of the start cell, the
//! planner may cross free cells close to the start just long enough to reach
//! normally passable space; clearance applies to the rest of the path.
//!
//! The planner owns no map and no clock. It is a pure function of the map, the
//! pose, the goal and the config, so the same call runs on the robot or on the
//! command post.

use core::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::field::DistanceField;
use crate::geometry::{Point, Pose};
use crate::grid::{GridSpec, SegmentWalk};
use crate::occupancy::{CellState, OccupancyMap};

const SQRT_2: f64 = core::f64::consts::SQRT_2;

/// Eight-connected neighbours, cardinals first so a straight move is preferred
/// when both options have the same cost.
const STEPS: [(isize, isize); 8] = [
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
];

/// Planner safety rules.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanConfig {
    /// Whether a cell with no evidence may be crossed. Off by default: driving
    /// into an unobserved area is what the map exists to prevent.
    pub allow_unknown: bool,
    /// Minimum distance from an occupied cell that the path must keep. Zero
    /// disables the check. The caller sets this to the robot's radius plus a
    /// margin; the planner subtracts the half-diagonal of an occupied cell
    /// because a map knows the cell and not where inside it the surface was.
    pub min_clearance_m: f64,
}

impl Default for PlanConfig {
    fn default() -> Self {
        Self {
            allow_unknown: false,
            min_clearance_m: 0.0,
        }
    }
}

/// A path the planner cannot produce.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanError {
    /// The start pose is not finite.
    Pose,
    /// The goal is not finite.
    Goal,
    /// The start is outside the map grid.
    StartOutside,
    /// The goal is outside the map grid.
    GoalOutside,
    /// The map calls the start cell occupied.
    StartOccupied,
    /// The goal cell is occupied, or inside the clearance margin.
    GoalBlocked,
    /// The goal cell has no evidence and unknown cells are not allowed.
    GoalUnknown,
    /// No sequence of passable cells connects the start to the goal.
    NoPath,
    /// The config or the map resolution cannot be planned on.
    Config,
}

impl core::fmt::Display for PlanError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let text = match self {
            PlanError::Pose => "start pose must be finite",
            PlanError::Goal => "goal must be finite",
            PlanError::StartOutside => "start is outside the map",
            PlanError::GoalOutside => "goal is outside the map",
            PlanError::StartOccupied => "start cell is occupied",
            PlanError::GoalBlocked => "goal cell is blocked or too close to a wall",
            PlanError::GoalUnknown => "goal cell is unknown",
            PlanError::NoPath => "no path through the map",
            PlanError::Config => "planner configuration or map resolution is unusable",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for PlanError {}

/// Waypoints from the robot's current position to the goal.
///
/// The points are in the floor frame. The first is the robot position the
/// planner was given, the last is the requested goal exactly, and the
/// intermediate ones are cell centres chosen by line of sight. A path around a
/// corner therefore has three points, not one per cell.
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    points: Vec<Point>,
}

impl Path {
    fn new(points: Vec<Point>) -> Self {
        Self { points }
    }

    pub fn points(&self) -> &[Point] {
        &self.points
    }

    /// Last waypoint; `None` never happens for a planned path, but the type
    /// does not carry that fact.
    pub fn goal(&self) -> Option<Point> {
        self.points.last().copied()
    }

    /// Sum of the straight segments.
    pub fn length_m(&self) -> f64 {
        self.points
            .windows(2)
            .map(|pair| pair[0].distance_to(pair[1]))
            .sum()
    }
}

/// Plans a path from `start` to `goal` through the map.
///
/// Every returned segment is checked cell by cell with the same traversal the
/// map uses for its rays: a shortcut that would cross an occupied, unknown or
/// too-close cell is rejected and the greedy simplifier keeps the corner.
pub fn plan_path(
    map: &OccupancyMap,
    start: Pose,
    goal: Point,
    config: PlanConfig,
) -> Result<Path, PlanError> {
    if !start.is_finite() {
        return Err(PlanError::Pose);
    }
    if !goal.is_finite() {
        return Err(PlanError::Goal);
    }
    if !(config.min_clearance_m.is_finite() && config.min_clearance_m >= 0.0) {
        return Err(PlanError::Config);
    }

    let spec = map.spec();
    let start_point = Point::new(start.x_m, start.y_m);
    let start_cell = spec.cell_of(start_point).ok_or(PlanError::StartOutside)?;
    let goal_cell = spec.cell_of(goal).ok_or(PlanError::GoalOutside)?;

    if map.state(start_point) == Some(CellState::Occupied) {
        return Err(PlanError::StartOccupied);
    }
    if start_cell == goal_cell {
        // The robot is already in the goal cell, so the cell is known free by
        // the fact that it stands there. This also covers an unknown sensor
        // cell, which the map never clears.
        return Ok(Path::new(direct(start_point, goal)));
    }

    match map.state(goal) {
        Some(CellState::Occupied) => return Err(PlanError::GoalBlocked),
        Some(CellState::Unknown) if !config.allow_unknown => return Err(PlanError::GoalUnknown),
        _ => {}
    }

    let passable = Passable::new(map, &config)?;
    if !passable.cell(goal_cell) {
        return Err(PlanError::GoalBlocked);
    }

    // A single obstacle next to the robot can put every neighbour inside its
    // clearance halo. Allow a bounded prefix through free cells near the start
    // so the robot can leave that halo, without relaxing clearance elsewhere.
    let margin = config.min_clearance_m + spec.resolution_m() * SQRT_2 / 2.0;
    let escape_radius_m = if config.min_clearance_m > 0.0 {
        2.0 * margin + spec.resolution_m() * SQRT_2
    } else {
        0.0
    };
    let escape = start_escape_mask(map, spec, start_cell, escape_radius_m);

    let cells = search(&passable, &escape, start_cell, goal_cell)?;
    Ok(Path::new(simplify(
        &passable,
        &escape,
        start_point,
        goal,
        &cells,
    )))
}

fn start_escape_mask(
    map: &OccupancyMap,
    spec: GridSpec,
    start: (usize, usize),
    radius_m: f64,
) -> Vec<bool> {
    let width = spec.width();
    let height = spec.height();
    let mut mask = vec![false; width * height];
    if !(radius_m.is_finite() && radius_m > 0.0) {
        return mask;
    }
    let resolution = spec.resolution_m();
    let radius_cells = (radius_m / resolution).ceil() as isize;
    let min_x = (start.0 as isize).saturating_sub(radius_cells).max(0) as usize;
    let max_x = (start.0 as isize)
        .saturating_add(radius_cells)
        .min(width as isize - 1) as usize;
    let min_y = (start.1 as isize).saturating_sub(radius_cells).max(0) as usize;
    let max_y = (start.1 as isize)
        .saturating_add(radius_cells)
        .min(height as isize - 1) as usize;
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let dx = (x as isize - start.0 as isize) as f64 * resolution;
            let dy = (y as isize - start.1 as isize) as f64 * resolution;
            if dx * dx + dy * dy > radius_m * radius_m {
                continue;
            }
            let Some(centre) = spec.cell_centre(x, y) else {
                continue;
            };
            if map.state(centre) == Some(CellState::Free) {
                mask[y * width + x] = true;
            }
        }
    }
    mask
}

fn direct(start: Point, goal: Point) -> Vec<Point> {
    if start.distance_to(goal) < 1e-9 {
        vec![goal]
    } else {
        vec![start, goal]
    }
}

/// Passability mask plus the grid it belongs to.
struct Passable {
    spec: GridSpec,
    cells: Vec<bool>,
}

impl Passable {
    fn new(map: &OccupancyMap, config: &PlanConfig) -> Result<Self, PlanError> {
        let spec = map.spec();
        // A cell centre is up to half a cell diagonal from the surface inside
        // the occupied cell, so the map cannot promise the caller's margin
        // closer than that.
        let margin = config.min_clearance_m + spec.resolution_m() * SQRT_2 / 2.0;
        let clearance = (config.min_clearance_m > 0.0).then(|| {
            (
                DistanceField::from_points(&map.occupied_points(), spec),
                margin,
            )
        });

        let width = spec.width();
        let mut cells = vec![false; width * spec.height()];
        for y in 0..spec.height() {
            for x in 0..width {
                let Some(centre) = spec.cell_centre(x, y) else {
                    continue;
                };
                let known = match map.state(centre) {
                    Some(CellState::Free) => true,
                    Some(CellState::Occupied) | None => false,
                    Some(CellState::Unknown) => config.allow_unknown,
                };
                if !known {
                    continue;
                }
                if let Some((field, margin)) = &clearance {
                    // `None` means the field has no site at all: no obstacle
                    // was ever observed, so there is nothing to keep clear of.
                    if let Some(sample) = field.sample(centre) {
                        if sample.distance_m < *margin {
                            continue;
                        }
                    }
                }
                cells[y * width + x] = true;
            }
        }
        Ok(Self { spec, cells })
    }

    fn cell(&self, cell: (usize, usize)) -> bool {
        self.cells[cell.1 * self.spec.width() + cell.0]
    }
}

/// A* over the passable mask; returns the cell chain from start to goal.
///
/// The state has two layers: escaping (free cells near the start may be used
/// without clearance) and cleared (normal passability only). The cleared layer
/// is terminal, so the relaxed prefix cannot be re-entered later in the path.
fn search(
    passable: &Passable,
    escape: &[bool],
    start: (usize, usize),
    goal: (usize, usize),
) -> Result<Vec<(usize, usize)>, PlanError> {
    let spec = passable.spec;
    let width = spec.width();
    let height = spec.height();
    let cells = width * height;
    let (unit, diagonal) = step_costs(spec)?;

    let start_index = start.1 * width + start.0;
    let goal_index = goal.1 * width + goal.0;
    let start_cleared = passable.cells[start_index];
    let start_state = if start_cleared {
        start_index + cells
    } else {
        start_index
    };
    let goal_state = goal_index + cells;
    let state_count = cells * 2;

    let mut best = vec![u32::MAX; state_count];
    let mut came = vec![u32::MAX; state_count];
    let mut closed = vec![false; state_count];
    let mut open = BinaryHeap::new();

    best[start_state] = 0;
    open.push(Reverse((heuristic(start, goal, unit), 0, start_state)));

    while let Some(Reverse((_, g, state))) = open.pop() {
        if closed[state] || g != best[state] {
            continue;
        }
        if state == goal_state {
            return reconstruct(&came, start_state, goal_state, cells, width);
        }
        closed[state] = true;

        let cleared = state >= cells;
        let cell_index = if cleared { state - cells } else { state };
        let cell = (cell_index % width, cell_index / width);
        for (dx, dy) in STEPS {
            let nx = cell.0 as isize + dx;
            let ny = cell.1 as isize + dy;
            if nx < 0 || ny < 0 || nx as usize >= width || ny as usize >= height {
                continue;
            }
            let (nx, ny) = (nx as usize, ny as usize);
            let neighbour = ny * width + nx;
            let normal = passable.cells[neighbour];
            let next_state = if cleared {
                if !normal {
                    continue;
                }
                neighbour + cells
            } else if normal {
                neighbour + cells
            } else if escape_allowed(escape, neighbour) {
                neighbour
            } else {
                continue;
            };
            if closed[next_state] {
                continue;
            }
            let is_diagonal = dx != 0 && dy != 0;
            if is_diagonal {
                // A diagonal step squeezes through a corner; the robot body
                // cannot, so both cardinal neighbours must be passable in the
                // layer the step starts from.
                let beside_x = cell.1 * width + (cell.0 as isize + dx) as usize;
                let beside_y = (cell.1 as isize + dy) as usize * width + cell.0;
                let (allowed_x, allowed_y) = if cleared {
                    (passable.cells[beside_x], passable.cells[beside_y])
                } else {
                    (
                        passable.cells[beside_x] || escape_allowed(escape, beside_x),
                        passable.cells[beside_y] || escape_allowed(escape, beside_y),
                    )
                };
                if !allowed_x || !allowed_y {
                    continue;
                }
            }
            let step = if is_diagonal { diagonal } else { unit };
            // A path whose cost leaves `u32` is beyond any grid this crate
            // accepts; treating it as unreachable is better than wrapping.
            let Some(next_g) = g.checked_add(step) else {
                continue;
            };
            if next_g < best[next_state] {
                best[next_state] = next_g;
                came[next_state] = state as u32;
                open.push(Reverse((
                    next_g.saturating_add(heuristic((nx, ny), goal, unit)),
                    next_g,
                    next_state,
                )));
            }
        }
    }

    Err(PlanError::NoPath)
}

fn escape_allowed(escape: &[bool], index: usize) -> bool {
    escape.get(index).copied().unwrap_or(false)
}

/// Step costs in whole millimetres. The resolution must be at least 1 mm, or
/// `u32` costs would round a cell to zero and A* would loop for free.
fn step_costs(spec: GridSpec) -> Result<(u32, u32), PlanError> {
    let millimetres = spec.resolution_m() * 1000.0;
    let unit = millimetres.round();
    if unit < 1.0 || unit > f64::from(u32::MAX) {
        return Err(PlanError::Config);
    }
    Ok((
        unit as u32,
        (millimetres * SQRT_2).ceil().min(f64::from(u32::MAX)) as u32,
    ))
}

/// Octile distance in millimetres, floored so it can never overestimate the
/// remaining cost.
fn heuristic(from: (usize, usize), goal: (usize, usize), unit: u32) -> u32 {
    let dx = from.0.abs_diff(goal.0) as f64;
    let dy = from.1.abs_diff(goal.1) as f64;
    let octile = dx.max(dy) + (SQRT_2 - 1.0) * dx.min(dy);
    (unit as f64 * octile).floor() as u32
}

fn reconstruct(
    came: &[u32],
    start: usize,
    goal: usize,
    cells_per_layer: usize,
    width: usize,
) -> Result<Vec<(usize, usize)>, PlanError> {
    let mut path = Vec::new();
    let mut current = goal;
    loop {
        let cell = current % cells_per_layer;
        path.push((cell % width, cell / width));
        if current == start {
            break;
        }
        let parent = came[current];
        if parent == u32::MAX {
            return Err(PlanError::NoPath);
        }
        current = parent as usize;
    }
    path.reverse();
    Ok(path)
}

/// Greedy line-of-sight shortening: from the current point, jump to the
/// furthest later waypoint that a straight segment reaches without crossing a
/// blocked cell.
fn simplify(
    passable: &Passable,
    escape: &[bool],
    start: Point,
    goal: Point,
    cells: &[(usize, usize)],
) -> Vec<Point> {
    let mut raw: Vec<Point> = cells
        .iter()
        .filter_map(|cell| passable.spec.cell_centre(cell.0, cell.1))
        .collect();
    // The last cell holds the goal somewhere; the path must end there, not at
    // the cell centre.
    raw.push(goal);

    let mut route = vec![start];
    let mut accepted = 0;
    while accepted + 1 < raw.len() {
        let from = *route.last().expect("the route starts with the robot");
        // The immediate successor is always visible: both cells are passable
        // on the A* chain and the chain never cuts a corner, so the segment
        // stays inside two passable cells. The fallback therefore keeps the
        // corner rather than accepting an unchecked shortcut.
        let mut next = accepted + 1;
        for index in (accepted + 1..raw.len()).rev() {
            if visible(passable, escape, from, raw[index]) {
                next = index;
                break;
            }
        }
        route.push(raw[next]);
        accepted = next;
    }
    route
}

/// True when a straight segment stays on passable cells.
///
/// The cell holding `from` is skipped: it is the robot's own cell, which may be
/// unknown because the map never clears the sensor cell.
fn visible(passable: &Passable, escape: &[bool], from: Point, to: Point) -> bool {
    let Some(mut walk) = SegmentWalk::new(passable.spec, from, to) else {
        return false;
    };
    walk.next();
    for cell in walk {
        if cell.0 < 0 || cell.1 < 0 {
            return false;
        }
        let (x, y) = (cell.0 as usize, cell.1 as usize);
        if x >= passable.spec.width() || y >= passable.spec.height() {
            return false;
        }
        let index = y * passable.spec.width() + x;
        if !passable.cells[index] && !escape_allowed(escape, index) {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::MapConfig;

    const RESOLUTION_M: f64 = 0.1;

    fn room(width: usize, height: usize) -> OccupancyMap {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, width, height).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        for x in 0..width {
            map.set_cell_state(x, 0, CellState::Occupied);
            map.set_cell_state(x, height - 1, CellState::Occupied);
        }
        for y in 0..height {
            map.set_cell_state(0, y, CellState::Occupied);
            map.set_cell_state(width - 1, y, CellState::Occupied);
        }
        for y in 1..height - 1 {
            for x in 1..width - 1 {
                map.set_cell_state(x, y, CellState::Free);
            }
        }
        map
    }

    fn start(x_m: f64, y_m: f64) -> Pose {
        Pose {
            x_m,
            y_m,
            yaw_rad: 0.0,
        }
    }

    #[test]
    fn a_straight_room_gives_a_straight_path() {
        let map = room(60, 30);
        let path = plan_path(
            &map,
            start(0.5, 1.5),
            Point::new(5.5, 1.5),
            PlanConfig::default(),
        )
        .expect("plan");

        assert_eq!(path.points().len(), 2, "{:?}", path.points());
        assert_eq!(path.points()[0], Point::new(0.5, 1.5));
        assert_eq!(path.goal(), Some(Point::new(5.5, 1.5)));
        assert!((path.length_m() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn an_obstacle_bends_the_path_around_it() {
        let mut map = room(60, 40);
        // A wall from the bottom edge up to y = 2.5 m, leaving a gap at the top.
        for y in 1..=25 {
            for x in 28..=32 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }

        let path = plan_path(
            &map,
            start(0.5, 1.5),
            Point::new(5.5, 1.5),
            PlanConfig::default(),
        )
        .expect("plan");

        assert!(path.points().len() > 2, "{:?}", path.points());
        assert!(path.length_m() > 5.0);
        assert!(
            path.points().iter().any(|point| point.y_m > 2.5),
            "{:?}",
            path.points()
        );
        for point in path.points() {
            let cell = map.spec().cell_of(*point).expect("inside");
            assert_ne!(map.state(*point), Some(CellState::Occupied), "{cell:?}");
        }
    }

    #[test]
    fn an_unknown_band_blocks_until_it_is_allowed() {
        let mut map = room(60, 30);
        for x in 29..=31 {
            for y in 1..29 {
                map.set_cell_state(x, y, CellState::Unknown);
            }
        }
        let pose = start(0.5, 1.5);
        let goal = Point::new(5.5, 1.5);

        assert_eq!(
            plan_path(&map, pose, goal, PlanConfig::default()),
            Err(PlanError::NoPath)
        );

        let path = plan_path(
            &map,
            pose,
            goal,
            PlanConfig {
                allow_unknown: true,
                min_clearance_m: 0.0,
            },
        )
        .expect("plan");
        assert_eq!(path.goal(), Some(goal));
        assert!(
            path.points().iter().any(|point| point.x_m > 3.2),
            "{:?}",
            path.points()
        );
    }

    #[test]
    fn a_blocked_start_or_goal_is_refused() {
        let mut map = room(40, 30);
        map.set_cell_state(5, 5, CellState::Occupied);
        map.set_cell_state(25, 10, CellState::Occupied);
        map.set_cell_state(20, 20, CellState::Unknown);

        assert_eq!(
            plan_path(
                &map,
                start(0.55, 0.55),
                Point::new(3.0, 1.5),
                PlanConfig::default()
            ),
            Err(PlanError::StartOccupied)
        );
        assert_eq!(
            plan_path(
                &map,
                start(1.5, 1.5),
                Point::new(2.55, 1.05),
                PlanConfig::default()
            ),
            Err(PlanError::GoalBlocked)
        );
        assert_eq!(
            plan_path(
                &map,
                start(1.5, 1.5),
                Point::new(2.05, 2.05),
                PlanConfig::default()
            ),
            Err(PlanError::GoalUnknown)
        );
    }

    #[test]
    fn bad_inputs_are_named_errors() {
        let map = room(20, 20);

        assert_eq!(
            plan_path(
                &map,
                start(f64::NAN, 0.5),
                Point::new(1.0, 1.0),
                PlanConfig::default()
            ),
            Err(PlanError::Pose)
        );
        assert_eq!(
            plan_path(
                &map,
                start(0.5, 0.5),
                Point::new(f64::INFINITY, 1.0),
                PlanConfig::default()
            ),
            Err(PlanError::Goal)
        );
        assert_eq!(
            plan_path(
                &map,
                start(-1.0, 0.5),
                Point::new(1.0, 1.0),
                PlanConfig::default()
            ),
            Err(PlanError::StartOutside)
        );
        assert_eq!(
            plan_path(
                &map,
                start(0.5, 0.5),
                Point::new(9.0, 1.0),
                PlanConfig::default()
            ),
            Err(PlanError::GoalOutside)
        );
        assert_eq!(
            plan_path(
                &map,
                start(0.5, 0.5),
                Point::new(1.0, 1.0),
                PlanConfig {
                    allow_unknown: false,
                    min_clearance_m: -0.1,
                }
            ),
            Err(PlanError::Config)
        );
    }

    #[test]
    fn a_wall_without_a_gap_has_no_path() {
        let mut map = room(40, 30);
        for x in 15..=17 {
            for y in 1..29 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        assert_eq!(
            plan_path(
                &map,
                start(0.5, 1.5),
                Point::new(3.5, 1.5),
                PlanConfig::default()
            ),
            Err(PlanError::NoPath)
        );
    }

    #[test]
    fn a_diagonal_squeeze_is_refused_but_an_open_corner_is_allowed() {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, 20, 20).expect("grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        for y in 0..20 {
            for x in 0..20 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        map.set_cell_state(10, 10, CellState::Free);
        map.set_cell_state(11, 11, CellState::Free);
        let pose = start(1.05, 1.05);
        let goal = Point::new(1.15, 1.15);

        assert_eq!(
            plan_path(&map, pose, goal, PlanConfig::default()),
            Err(PlanError::NoPath)
        );

        map.set_cell_state(11, 10, CellState::Free);
        map.set_cell_state(10, 11, CellState::Free);
        let path = plan_path(&map, pose, goal, PlanConfig::default()).expect("plan");
        assert_eq!(path.goal(), Some(goal));
    }

    #[test]
    fn clearance_keeps_a_narrow_gap_closed() {
        let mut map = room(60, 40);
        // A wall across the room with a corridor three cells (0.3 m) high.
        for y in (1..=18).chain(22..=38) {
            for x in 25..=34 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        let pose = start(0.5, 0.9);
        let goal = Point::new(5.5, 0.9);

        plan_path(&map, pose, goal, PlanConfig::default()).expect("without clearance");

        assert_eq!(
            plan_path(
                &map,
                pose,
                goal,
                PlanConfig {
                    allow_unknown: false,
                    min_clearance_m: 0.25,
                }
            ),
            Err(PlanError::NoPath)
        );
    }

    #[test]
    fn start_escapes_a_neighbour_clearance_halo() {
        let mut map = room(60, 40);
        // An occupied cell one grid step to the right puts every neighbour of
        // the start inside the 0.2 m clearance halo.
        map.set_cell_state(26, 20, CellState::Occupied);
        let pose = start(2.55, 2.05);
        let goal = Point::new(5.55, 2.05);
        let config = PlanConfig {
            allow_unknown: false,
            min_clearance_m: 0.2,
        };

        let path = plan_path(&map, pose, goal, config).expect("escape from start halo");
        assert_eq!(path.goal(), Some(goal));
        assert!(path.length_m() >= 3.0);
        for point in path.points() {
            assert_ne!(map.state(*point), Some(CellState::Occupied), "{point:?}");
        }
    }

    #[test]
    fn a_sealed_start_still_has_no_path() {
        let mut map = room(40, 40);
        for y in 9..=11 {
            for x in 9..=11 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        map.set_cell_state(10, 10, CellState::Free);
        assert_eq!(
            plan_path(
                &map,
                start(1.05, 1.05),
                Point::new(3.05, 3.05),
                PlanConfig {
                    allow_unknown: false,
                    min_clearance_m: 0.2,
                }
            ),
            Err(PlanError::NoPath)
        );
    }

    #[test]
    fn a_goal_in_the_start_cell_is_a_direct_step() {
        let map = room(30, 30);
        let pose = start(0.5, 0.5);
        let goal = Point::new(0.55, 0.55);
        let path = plan_path(&map, pose, goal, PlanConfig::default()).expect("plan");

        assert_eq!(path.points(), [pose_point(pose), goal].as_slice());
        assert!((path.length_m() - 0.05_f64.hypot(0.05)).abs() < 1e-12);

        let same = plan_path(&map, pose, pose_point(pose), PlanConfig::default()).expect("plan");
        assert_eq!(same.points(), [pose_point(pose)].as_slice());
    }

    #[test]
    fn the_same_request_gives_the_same_path() {
        let mut map = room(60, 40);
        for y in 10..=22 {
            for x in 20..=24 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
            for x in 36..=40 {
                map.set_cell_state(x, y, CellState::Occupied);
            }
        }
        let pose = start(0.5, 1.5);
        let goal = Point::new(5.5, 1.5);

        let first = plan_path(&map, pose, goal, PlanConfig::default()).expect("plan");
        let second = plan_path(&map, pose, goal, PlanConfig::default()).expect("plan");
        assert_eq!(first, second);
    }

    fn pose_point(pose: Pose) -> Point {
        Point::new(pose.x_m, pose.y_m)
    }
}
