//! Localisation against a saved occupancy map.
//!
//! The map is the reference: its occupied cells become a distance field and
//! every live revolution is aligned to that field from the odometry prior with
//! the same matcher the keyframes use. The field is built once, when the
//! localiser is created; rasterising the whole map per scan is not something
//! the Zero 2 W can afford.
//!
//! Occupied cells become reference points: v5 maps use the recorded sub-cell
//! endpoint centroid, while legacy maps and synthetic cells fall back to the
//! cell centre. The reference cloud is still quantised to the map grid when no
//! surface is present, so map resolution remains a deliberate trade against
//! memory; the field is built once and each match costs the same at any
//! resolution.

use core::f64::consts::{PI, TAU};
use std::sync::Arc;

use crate::field::DistanceField;
use crate::geometry::{Point, Pose};
use crate::occupancy::OccupancyMap;
use crate::scan_match::{match_scan, validate_config, MatchConfig, MatchError, MatchResult};

/// Search parameters for a localiser with no usable pose prior.
///
/// The coarse sweep is a deterministic grid over the whole map and all
/// headings. It exists only as a recovery path: a v1 map has no odometry
/// anchor, and a service restart resets odometry to zero, so the first pose
/// after either event can be metres and radians away from the nearest basin of
/// the local matcher. The caller must rate-limit attempts because a sweep
/// costs orders of magnitude more than one local match.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RelocalizeConfig {
    /// Spacing between coarse position candidates, in metres.
    pub position_step_m: f64,
    /// Spacing between coarse heading candidates, in radians.
    pub yaw_step_rad: f64,
    /// Points sampled from the scan for the coarse sweep.
    pub samples: usize,
    /// Coarse winners refined with the full scan.
    pub candidates: usize,
    /// Fewest in-field coarse samples for a candidate to be scored at all.
    pub coarse_min_inliers: usize,
    /// Matcher settings for refinement.
    pub match_config: MatchConfig,
    /// Largest accepted refined RMS distance, in metres.
    pub accept_rms_m: f64,
    /// Fewest accepted refined inlier points.
    pub min_inliers: usize,
}

impl Default for RelocalizeConfig {
    fn default() -> Self {
        Self {
            position_step_m: 0.5,
            yaw_step_rad: 15.0_f64.to_radians(),
            samples: 48,
            candidates: 8,
            coarse_min_inliers: 12,
            match_config: MatchConfig::default(),
            accept_rms_m: 0.05,
            min_inliers: 60,
        }
    }
}

impl RelocalizeConfig {
    fn validate(&self) -> Result<(), MatchError> {
        let finite = self.position_step_m.is_finite()
            && self.position_step_m > 0.0
            && self.yaw_step_rad.is_finite()
            && self.yaw_step_rad > 0.0
            && self.accept_rms_m.is_finite()
            && self.accept_rms_m > 0.0;
        if !finite
            || self.samples == 0
            || self.candidates == 0
            || self.coarse_min_inliers == 0
            || self.min_inliers == 0
        {
            return Err(MatchError::Config);
        }
        Ok(())
    }
}

/// A map that cannot serve as a matching reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocalizeError {
    /// No cell is above the occupied threshold, so there is nothing to match.
    EmptyMap,
}

impl core::fmt::Display for LocalizeError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            LocalizeError::EmptyMap => formatter.write_str("map has no occupied cells"),
        }
    }
}

impl std::error::Error for LocalizeError {}

/// A stored map prepared for scan matching.
#[derive(Clone, Debug, PartialEq)]
pub struct MapLocalizer {
    field: Arc<DistanceField>,
}

impl MapLocalizer {
    /// Rasterises the occupied cells on the map's own grid.
    pub fn new(map: &OccupancyMap) -> Result<Self, LocalizeError> {
        let points = map.occupied_points();
        if points.is_empty() {
            return Err(LocalizeError::EmptyMap);
        }
        Ok(Self {
            field: Arc::new(DistanceField::from_points(&points, map.spec())),
        })
    }

    pub fn field(&self) -> &DistanceField {
        &self.field
    }

    /// Aligns a robot-frame scan to the map from the odometry prior.
    ///
    /// A scan with too few points inside the map is a matcher error, not a
    /// guess: the caller keeps the prior and treats the pose as unconfirmed.
    pub fn localize(
        &self,
        points: &[Point],
        prior: Pose,
        config: &MatchConfig,
    ) -> Result<MatchResult, MatchError> {
        match_scan(&self.field, points, prior, config)
    }

    /// Searches the whole map and every heading for a trustworthy match.
    ///
    /// The coarse sweep scores a subsampled scan against the distance field on
    /// a position/yaw grid, then the best few candidates are refined with the
    /// full scan. Only converged refinements that meet the RMS and inlier
    /// limits are returned, so a bad map or a foreign room yields no pose
    /// instead of a confident wrong one.
    pub fn relocalize(
        &self,
        points: &[Point],
        config: &RelocalizeConfig,
    ) -> Result<MatchResult, MatchError> {
        config.validate()?;
        validate_config(&config.match_config)?;
        let finite_points: Vec<Point> = points
            .iter()
            .copied()
            .filter(|point| point.is_finite())
            .collect();
        if finite_points.len() < config.match_config.min_inliers {
            return Err(MatchError::TooFewInliers {
                inliers: finite_points.len(),
                usable: finite_points.len(),
            });
        }
        let stride = (finite_points.len() / config.samples).max(1);
        let coarse: Vec<Point> = finite_points.iter().step_by(stride).copied().collect();
        let coarse_count = coarse.len();
        let inlier_floor = config.coarse_min_inliers.min(coarse_count);

        let spec = self.field.spec();
        let resolution = spec.resolution_m();
        let position_cells = ((config.position_step_m / resolution).round() as usize).max(1);
        let yaw_count = ((TAU / config.yaw_step_rad).ceil() as usize).max(1);
        let yaw_step = TAU / yaw_count as f64;
        let mut candidates: Vec<(f64, Pose)> = Vec::with_capacity(config.candidates + 1);

        // Half a position step keeps the sweep centred inside the map rather
        // than starting on its boundary.
        let xs: Vec<usize> = (position_cells / 2..spec.width())
            .step_by(position_cells)
            .collect();
        let ys: Vec<usize> = (position_cells / 2..spec.height())
            .step_by(position_cells)
            .collect();
        let max_distance = config.accept_rms_m * 6.0;
        for &cy in &ys {
            for &cx in &xs {
                let Some(centre) = spec.cell_centre(cx, cy) else {
                    continue;
                };
                for yaw_index in 0..yaw_count {
                    let pose = Pose {
                        x_m: centre.x_m,
                        y_m: centre.y_m,
                        yaw_rad: -PI + yaw_index as f64 * yaw_step,
                    };
                    let mut total = 0.0;
                    let mut inside = 0usize;
                    for point in &coarse {
                        let world = pose.transform(*point);
                        match self.field.sample(world) {
                            Some(sample) => {
                                total += sample.distance_m.min(max_distance);
                                inside += 1;
                            }
                            None => total += max_distance,
                        }
                    }
                    if inside < inlier_floor {
                        continue;
                    }
                    let score = total / coarse_count as f64;
                    candidates.push((score, pose));
                    if candidates.len() > config.candidates * 4 {
                        candidates.sort_by(|left, right| left.0.total_cmp(&right.0));
                        candidates.truncate(config.candidates);
                    }
                }
            }
        }
        candidates.sort_by(|left, right| left.0.total_cmp(&right.0));
        candidates.truncate(config.candidates);

        let mut best: Option<(MatchResult, f64)> = None;
        for (_, candidate) in candidates {
            let Ok(matched) =
                match_scan(&self.field, &finite_points, candidate, &config.match_config)
            else {
                continue;
            };
            if !matched.converged
                || !matched.rms_m.is_finite()
                || matched.rms_m > config.accept_rms_m
                || matched.inliers < config.min_inliers
            {
                continue;
            }
            let better = best.as_ref().is_none_or(|(current, _)| {
                matched.rms_m < current.rms_m
                    || (matched.rms_m == current.rms_m && matched.inliers > current.inliers)
            });
            if better {
                best = Some((matched, matched.rms_m));
            }
        }
        match best {
            Some((matched, _)) => Ok(matched),
            None => Err(MatchError::TooFewInliers {
                inliers: 0,
                usable: finite_points.len(),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::GridSpec;
    use crate::occupancy::MapConfig;
    use crate::synthetic::Room;

    const RESOLUTION_M: f64 = 0.05;
    const BEAMS: usize = 720;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room")
    }

    /// A partial wall inside the rectangle breaks the 180-degree symmetry
    /// that makes a global pose search ambiguous.
    const WALL: (Point, Point) = (Point::new(1.0, -0.5), Point::new(1.0, 0.8));

    /// A map built the way the robot builds it: three revolutions from one pose.
    fn map_from(scan_pose: Pose) -> OccupancyMap {
        let spec =
            GridSpec::new(Point::new(-3.5, -2.5), RESOLUTION_M, 140, 100).expect("test grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let scan = room().scan(scan_pose, BEAMS, 0.01, 5);
        for _ in 0..3 {
            map.integrate(scan_pose, &scan).expect("integrate");
        }
        map
    }

    /// Same, with a partial interior wall so global search has one answer.
    fn asymmetric_map_from(scan_pose: Pose) -> OccupancyMap {
        let spec =
            GridSpec::new(Point::new(-3.5, -2.5), RESOLUTION_M, 140, 100).expect("test grid");
        let mut map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        let scan = room().scan_with_wall(scan_pose, BEAMS, 0.01, 5, WALL);
        for _ in 0..3 {
            map.integrate(scan_pose, &scan).expect("integrate");
        }
        map
    }

    #[test]
    fn a_map_places_a_scan_from_a_neighbouring_pose() {
        let map_pose = Pose {
            x_m: 0.4,
            y_m: -0.3,
            yaw_rad: 0.2,
        };
        let localizer = MapLocalizer::new(&map_from(map_pose)).expect("localizer");

        let truth = Pose {
            x_m: 1.1,
            y_m: 0.35,
            yaw_rad: 0.55,
        };
        let prior = Pose {
            x_m: truth.x_m + 0.10,
            y_m: truth.y_m - 0.06,
            yaw_rad: truth.yaw_rad + 0.05,
        };
        let scan = room().scan(truth, BEAMS, 0.01, 9);
        let result = localizer
            .localize(&scan, prior, &MatchConfig::default())
            .expect("localize");

        assert!(
            result.pose.distance_to(&truth) < 0.01,
            "{:?} vs {truth:?}",
            result.pose
        );
        assert!(
            result.pose.turn_to(&truth).abs() < 0.5_f64.to_radians(),
            "{:?} vs {truth:?}",
            result.pose
        );
    }

    #[test]
    fn a_scan_far_from_any_prior_is_found_by_relocalization() {
        let map_pose = Pose {
            x_m: 0.4,
            y_m: -0.3,
            yaw_rad: 0.2,
        };
        let localizer = MapLocalizer::new(&asymmetric_map_from(map_pose)).expect("localizer");
        let truth = Pose {
            x_m: 1.1,
            y_m: 0.35,
            yaw_rad: 0.55,
        };
        let scan = room().scan_with_wall(truth, BEAMS, 0.01, 9, WALL);
        let result = localizer
            .relocalize(&scan, &RelocalizeConfig::default())
            .expect("relocalize");

        assert!(
            result.pose.distance_to(&truth) < 0.05,
            "{:?} vs {truth:?}",
            result.pose
        );
        assert!(
            result.pose.turn_to(&truth).abs() < 2.0_f64.to_radians(),
            "{:?} vs {truth:?}",
            result.pose
        );
        assert!(result.converged);
        assert!(result.rms_m <= 0.05);
        assert!(result.inliers >= 60);
    }

    #[test]
    fn relocalization_refuses_a_scan_that_is_not_in_the_map() {
        let localizer = MapLocalizer::new(&asymmetric_map_from(Pose::ZERO)).expect("localizer");
        let other = Room::new(Point::new(-0.3, -0.2), Point::new(0.3, 0.2)).expect("room");
        let scan = other.scan(Pose::ZERO, BEAMS, 0.01, 3);
        assert!(localizer
            .relocalize(&scan, &RelocalizeConfig::default())
            .is_err());
    }

    #[test]
    fn an_empty_map_is_refused() {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, 10, 10).expect("grid");
        let map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        assert_eq!(MapLocalizer::new(&map), Err(LocalizeError::EmptyMap));
    }
}
