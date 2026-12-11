//! Localisation against a saved occupancy map.
//!
//! The map is the reference: its occupied cells become a distance field and
//! every live revolution is aligned to that field from the odometry prior with
//! the same matcher the keyframes use. The field is built once, when the
//! localiser is created; rasterising the whole map per scan is not something
//! the Zero 2 W can afford.
//!
//! A map cell stands for its centre, not for the surface that hit it, so the
//! reference cloud is quantised to half a cell. That bounds the localisation
//! accuracy by the map resolution, and it is why the map resolution is a
//! deliberate trade against memory rather than a free parameter.

use crate::field::DistanceField;
use crate::geometry::{Point, Pose};
use crate::occupancy::OccupancyMap;
use crate::scan_match::{match_scan, MatchConfig, MatchError, MatchResult};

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
    field: DistanceField,
}

impl MapLocalizer {
    /// Rasterises the occupied cells on the map's own grid.
    pub fn new(map: &OccupancyMap) -> Result<Self, LocalizeError> {
        let points = map.occupied_points();
        if points.is_empty() {
            return Err(LocalizeError::EmptyMap);
        }
        Ok(Self {
            field: DistanceField::from_points(&points, map.spec()),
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
    fn an_empty_map_is_refused() {
        let spec = GridSpec::new(Point::ORIGIN, RESOLUTION_M, 10, 10).expect("grid");
        let map = OccupancyMap::new(spec, MapConfig::default()).expect("map");
        assert_eq!(MapLocalizer::new(&map), Err(LocalizeError::EmptyMap));
    }
}
