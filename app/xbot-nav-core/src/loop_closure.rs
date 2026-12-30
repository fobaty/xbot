//! Loop-closure detection and pose-graph keyframes.
//!
//! A loop is a new keyframe whose pose is near an older keyframe, far enough
//! back along the trajectory that the two cannot be consecutive. The new
//! robot-frame points are aligned against the old keyframe's distance field
//! from the current odometry pose; when the match is trusted, the aligned pose
//! gives a relative measurement between the old and new graph nodes. The
//! measurement is added as a loop edge so the optimiser can distribute the
//! accumulated drift around the loop instead of leaving the map smeared.
//!
//! The detector gates candidates by pose separation, heading and keyframe gap
//! before matching, and accepts a match only when residual, inlier count,
//! inlier fraction and correction stay inside the tuning below. A room that
//! never revisits an old keyframe never adds a loop edge, so single-room maps
//! keep their existing replay behaviour.

use core::f64::consts::FRAC_PI_4;

use crate::geometry::{Point, Pose};
use crate::keyframe::{Keyframe, KeyframeError, KeyframePolicy};
use crate::pose_graph::{
    EdgeWeight, OptimizationReport, OptimizeConfig, PoseGraph, PoseGraphError,
};
use crate::scan_match::{MatchConfig, MatchResult};

/// Tuning for loop detection, trust gates and graph edge weights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopClosureConfig {
    /// Spacing at which a tracked scan becomes a new graph keyframe.
    pub keyframe_policy: KeyframePolicy,
    /// Distance-field resolution for keyframe fields.
    pub resolution_m: f64,
    /// Distance-field margin around keyframe endpoints, wide enough for the
    /// pre-closure odometry correction to fall inside the field.
    pub margin_m: f64,
    /// Fewer finite points than this cannot form a graph keyframe.
    pub min_points: usize,
    /// An older keyframe must be at least this many graph nodes away.
    pub min_gap_nodes: usize,
    /// Maximum pose distance between candidate and new keyframe.
    pub max_distance_m: f64,
    /// Maximum heading difference between candidate and new keyframe.
    pub max_heading_rad: f64,
    /// Matcher tuning for the loop alignment.
    pub match_config: MatchConfig,
    /// Accepted loop match RMS limit, metres.
    pub max_rms_m: f64,
    /// Accepted loop match minimum inlier count.
    pub min_inliers: usize,
    /// Accepted loop match minimum inlier fraction of usable points.
    pub min_inlier_fraction: f64,
    /// Largest correction from the odometry prior accepted as a loop, metres.
    pub max_correction_m: f64,
    /// Largest heading correction from the odometry prior accepted, radians.
    pub max_correction_rad: f64,
    /// Information weight of a sequential keyframe edge.
    pub sequential_weight: EdgeWeight,
    /// Information weight of a loop-closure edge.
    pub loop_weight: EdgeWeight,
}

impl Default for LoopClosureConfig {
    fn default() -> Self {
        Self {
            keyframe_policy: KeyframePolicy::default(),
            resolution_m: 0.05,
            margin_m: 1.0,
            min_points: 50,
            min_gap_nodes: 6,
            max_distance_m: 1.5,
            max_heading_rad: FRAC_PI_4,
            match_config: MatchConfig {
                max_iterations: 50,
                max_step_m: 0.4,
                max_turn_rad: 0.3,
                huber_m: 0.06,
                max_residual_m: 0.6,
                min_inliers: 60,
                translation_tolerance_m: 1e-3,
                rotation_tolerance_rad: 1e-4,
                damping: 1e-4,
            },
            max_rms_m: 0.08,
            min_inliers: 60,
            min_inlier_fraction: 0.4,
            max_correction_m: 1.0,
            max_correction_rad: 25.0_f64.to_radians(),
            sequential_weight: EdgeWeight::new(100.0, 100.0),
            loop_weight: EdgeWeight::new(1000.0, 1000.0),
        }
    }
}

/// A trusted loop closure accepted between two keyframe nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopClosure {
    /// Older keyframe node that supplied the reference field.
    pub from_node: usize,
    /// New keyframe node being closed onto the older one.
    pub to_node: usize,
    /// Measured pose of `to_node` in `from_node`'s frame.
    pub measurement: Pose,
    pub rms_m: f64,
    pub inliers: usize,
    pub used: usize,
    /// Translation correction from the new keyframe's odometry pose, metres.
    pub correction_m: f64,
    /// Heading correction magnitude from the odometry pose, radians.
    pub correction_rad: f64,
}

/// What adding a keyframe produced.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AddedKeyframe {
    pub node: usize,
    pub closure: Option<LoopClosure>,
}

/// A loop detector or graph error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoopClosureError {
    /// A pose was not finite.
    Pose,
    /// The configuration contains a non-finite or unusable value.
    Config,
    /// The keyframe field could not be built.
    Keyframe(KeyframeError),
    /// The pose graph refused an operation.
    Graph(PoseGraphError),
    /// The engine was optimised and its keyframe fields are now stale.
    Optimized,
}

impl core::fmt::Display for LoopClosureError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            LoopClosureError::Pose => formatter.write_str("loop-closure pose must be finite"),
            LoopClosureError::Config => {
                formatter.write_str("loop-closure configuration is invalid")
            }
            LoopClosureError::Keyframe(error) => write!(formatter, "loop keyframe: {error}"),
            LoopClosureError::Graph(error) => write!(formatter, "pose graph: {error}"),
            LoopClosureError::Optimized => {
                formatter.write_str("loop-closure engine was already optimised")
            }
        }
    }
}

impl std::error::Error for LoopClosureError {}

impl From<KeyframeError> for LoopClosureError {
    fn from(error: KeyframeError) -> Self {
        LoopClosureError::Keyframe(error)
    }
}

impl From<PoseGraphError> for LoopClosureError {
    fn from(error: PoseGraphError) -> Self {
        LoopClosureError::Graph(error)
    }
}

#[derive(Clone, Debug)]
struct LoopKeyframe {
    node: usize,
    pose: Pose,
    reference: Keyframe,
}

/// Builds a keyframe pose graph and detects revisits as keyframes arrive.
#[derive(Clone, Debug)]
pub struct LoopClosureEngine {
    config: LoopClosureConfig,
    graph: PoseGraph,
    keyframes: Vec<LoopKeyframe>,
    loop_edges: u64,
    last_closure: Option<LoopClosure>,
    optimized: bool,
}

impl LoopClosureEngine {
    /// Creates an engine with the fixed anchor at `start`.
    pub fn new(start: Pose, config: LoopClosureConfig) -> Result<Self, LoopClosureError> {
        if !start.is_finite() {
            return Err(LoopClosureError::Pose);
        }
        validate_config(&config)?;
        Ok(Self {
            config,
            graph: PoseGraph::new(start)?,
            keyframes: Vec::new(),
            loop_edges: 0,
            last_closure: None,
            optimized: false,
        })
    }

    pub fn config(&self) -> &LoopClosureConfig {
        &self.config
    }

    pub fn graph(&self) -> &PoseGraph {
        &self.graph
    }

    pub fn keyframe_count(&self) -> usize {
        self.keyframes.len()
    }

    pub fn loop_edges(&self) -> u64 {
        self.loop_edges
    }

    pub fn last_closure(&self) -> Option<LoopClosure> {
        self.last_closure
    }

    pub fn pose(&self, node: usize) -> Option<Pose> {
        self.graph.pose(node)
    }

    pub fn last_keyframe_pose(&self) -> Option<Pose> {
        self.keyframes.last().map(|keyframe| keyframe.pose)
    }

    pub fn last_node(&self) -> Option<usize> {
        self.keyframes.last().map(|keyframe| keyframe.node)
    }

    /// Whether `pose` is far enough from the latest keyframe to start a new
    /// one. True before the first keyframe.
    pub fn should_add_keyframe(&self, pose: &Pose) -> bool {
        match self.keyframes.last() {
            Some(last) => self.config.keyframe_policy.is_distinct(&last.pose, pose),
            None => true,
        }
    }

    /// Adds a keyframe for one accepted scan and closes a loop when possible.
    ///
    /// `points` are the robot-frame endpoints of the scan at `pose`. Returns
    /// `Ok(None)` when the scan has fewer than [`LoopClosureConfig::min_points`]
    /// finite points. The first keyframe becomes node 1 and is tied to the fixed
    /// anchor node 0 at `start`; subsequent keyframes add a sequential edge from
    /// the previous keyframe. One trusted loop edge may also be added from the
    /// best older candidate.
    pub fn add_keyframe(
        &mut self,
        points: &[Point],
        pose: Pose,
    ) -> Result<Option<AddedKeyframe>, LoopClosureError> {
        if self.optimized {
            return Err(LoopClosureError::Optimized);
        }
        if !pose.is_finite() {
            return Err(LoopClosureError::Pose);
        }
        let finite_points: Vec<Point> = points
            .iter()
            .copied()
            .filter(|point| point.is_finite())
            .collect();
        if finite_points.len() < self.config.min_points {
            return Ok(None);
        }
        let reference = Keyframe::new(
            pose,
            &finite_points,
            self.config.resolution_m,
            self.config.margin_m,
        )?;
        let node = self.graph.add_node(pose)?;
        if let Some(previous) = self.keyframes.last() {
            let measurement = previous.pose.relative_to(pose);
            self.graph.add_edge(
                previous.node,
                node,
                measurement,
                self.config.sequential_weight,
            )?;
        } else {
            let anchor = self.graph.pose(0).ok_or(LoopClosureError::Optimized)?;
            self.graph.add_edge(
                0,
                node,
                anchor.relative_to(pose),
                self.config.sequential_weight,
            )?;
        }

        let mut best: Option<(LoopClosure, MatchResult)> = None;
        for candidate in &self.keyframes {
            if node.saturating_sub(candidate.node) < self.config.min_gap_nodes {
                continue;
            }
            if candidate.pose.distance_to(&pose) > self.config.max_distance_m {
                continue;
            }
            if candidate.pose.turn_to(&pose).abs() > self.config.max_heading_rad {
                continue;
            }
            let Ok(result) =
                candidate
                    .reference
                    .align(&finite_points, pose, &self.config.match_config)
            else {
                continue;
            };
            let Some(closure) = self.trusted_closure(candidate, node, pose, &result) else {
                continue;
            };
            let better = match &best {
                Some((current, _)) => {
                    closure.correction_m < current.correction_m
                        || (closure.correction_m == current.correction_m
                            && closure.rms_m < current.rms_m)
                }
                None => true,
            };
            if better {
                best = Some((closure, result));
            }
        }

        let closure = if let Some((closure, _)) = best {
            self.graph.add_edge(
                closure.from_node,
                closure.to_node,
                closure.measurement,
                self.config.loop_weight,
            )?;
            self.loop_edges += 1;
            self.last_closure = Some(closure);
            Some(closure)
        } else {
            None
        };
        self.keyframes.push(LoopKeyframe {
            node,
            pose,
            reference,
        });
        Ok(Some(AddedKeyframe { node, closure }))
    }

    fn trusted_closure(
        &self,
        candidate: &LoopKeyframe,
        to_node: usize,
        prior: Pose,
        result: &MatchResult,
    ) -> Option<LoopClosure> {
        let config = &self.config;
        if !result.converged || !result.pose.is_finite() || !result.rms_m.is_finite() {
            return None;
        }
        if result.rms_m > config.max_rms_m
            || result.inliers < config.min_inliers
            || result.used == 0
            || (result.inliers as f64) < result.used as f64 * config.min_inlier_fraction
        {
            return None;
        }
        let correction_m = result.pose.distance_to(&prior);
        let correction_rad = result.pose.turn_to(&prior).abs();
        if correction_m > config.max_correction_m || correction_rad > config.max_correction_rad {
            return None;
        }
        Some(LoopClosure {
            from_node: candidate.node,
            to_node,
            measurement: candidate.pose.relative_to(result.pose),
            rms_m: result.rms_m,
            inliers: result.inliers,
            used: result.used,
            correction_m,
            correction_rad,
        })
    }

    /// Optimises the pose graph. Call once at the end of a mapping pass; no
    /// further keyframes may be added afterwards because the keyframe fields
    /// still describe the pre-optimisation poses.
    pub fn optimize(
        &mut self,
        config: &OptimizeConfig,
    ) -> Result<OptimizationReport, LoopClosureError> {
        if self.optimized {
            return Err(LoopClosureError::Optimized);
        }
        let report = self.graph.optimize(config)?;
        self.optimized = true;
        for keyframe in &mut self.keyframes {
            if let Some(pose) = self.graph.pose(keyframe.node) {
                keyframe.pose = pose;
            }
        }
        Ok(report)
    }
}

fn validate_config(config: &LoopClosureConfig) -> Result<(), LoopClosureError> {
    let positive = |value: f64| value.is_finite() && value > 0.0;
    let valid = positive(config.resolution_m)
        && config.margin_m.is_finite()
        && config.margin_m >= 0.0
        && config.min_points >= 3
        && config.min_gap_nodes >= 1
        && positive(config.max_distance_m)
        && positive(config.max_heading_rad)
        && positive(config.max_rms_m)
        && config.min_inliers >= config.match_config.min_inliers
        && config.min_inlier_fraction.is_finite()
        && config.min_inlier_fraction > 0.0
        && config.min_inlier_fraction <= 1.0
        && positive(config.max_correction_m)
        && positive(config.max_correction_rad)
        && positive(config.sequential_weight.translation)
        && positive(config.sequential_weight.rotation)
        && positive(config.loop_weight.translation)
        && positive(config.loop_weight.rotation)
        && positive(config.match_config.max_iterations as f64)
        && positive(config.match_config.max_step_m)
        && positive(config.match_config.max_turn_rad)
        && positive(config.match_config.huber_m)
        && positive(config.match_config.max_residual_m)
        && positive(config.match_config.translation_tolerance_m)
        && positive(config.match_config.rotation_tolerance_rad)
        && positive(config.match_config.damping);
    valid.then_some(()).ok_or(LoopClosureError::Config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::Room;
    use core::f64::consts::TAU;

    const BINS: usize = 720;

    fn circle_pose(radius: f64, angle: f64) -> Pose {
        Pose {
            x_m: radius * angle.cos(),
            y_m: radius * angle.sin(),
            yaw_rad: angle + core::f64::consts::FRAC_PI_2,
        }
    }

    fn wrap_pose(mut pose: Pose) -> Pose {
        while pose.yaw_rad > core::f64::consts::PI {
            pose.yaw_rad -= TAU;
        }
        while pose.yaw_rad <= -core::f64::consts::PI {
            pose.yaw_rad += TAU;
        }
        pose
    }

    #[test]
    fn a_twenty_metre_loop_closes_within_twenty_centimetres() {
        let room = Room::new(Point::new(-4.0, -4.0), Point::new(4.0, 4.0)).expect("room");
        let radius = 20.0 / TAU;
        let steps = 40usize;
        let true_step = TAU / steps as f64;
        // Two percent over-reported gyro yaw leaves the odometry chain about
        // 0.4 m short of the start after one full 20 m circuit.
        let measured_step = true_step * 1.02;
        let mut engine =
            LoopClosureEngine::new(circle_pose(radius, 0.0), LoopClosureConfig::default())
                .expect("engine");
        let mut last_pose = engine.pose(0).expect("anchor");
        // Keyframe node 1 is the starting scan; node 0 stays the fixed anchor
        // at the same start pose.
        for step in 0..=steps {
            let true_pose = circle_pose(radius, step as f64 * true_step);
            let measured = wrap_pose(circle_pose(radius, step as f64 * measured_step));
            let points = room.scan(true_pose, BINS, 0.01, step as u64 + 1);
            let added = engine
                .add_keyframe(&points, measured)
                .expect("keyframe")
                .expect("dense keyframe");
            if step > 0 {
                assert!(
                    measured.distance_to(&last_pose) > 0.05
                        || measured.turn_to(&last_pose).abs() > 0.05
                );
            }
            last_pose = measured;
            if step == steps {
                assert!(added.closure.is_some(), "no loop closure detected");
            }
        }
        assert!(engine.loop_edges() >= 1, "no loop edge was added");
        let final_node = engine.last_node().expect("node");
        let before = engine.pose(final_node).expect("pose");
        let start = engine.pose(0).expect("anchor");
        assert!(
            before.distance_to(&start) > 0.25,
            "fixture should start drifted: {before:?}"
        );
        let report = engine
            .optimize(&OptimizeConfig::default())
            .expect("optimize");
        let after = engine.pose(final_node).expect("pose");
        assert!(report.final_cost < report.initial_cost);
        assert!(
            after.distance_to(&start) < 0.2,
            "before {before:?}, after {after:?}, report {report:?}"
        );
    }

    #[test]
    fn a_single_room_walk_without_a_revisit_adds_no_loop_edge() {
        let room = Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("room");
        let mut engine =
            LoopClosureEngine::new(Pose::ZERO, LoopClosureConfig::default()).expect("engine");
        for step in 0..8u64 {
            let pose = Pose {
                x_m: 0.4 * step as f64,
                y_m: 0.0,
                yaw_rad: 0.0,
            };
            if !engine.should_add_keyframe(&pose) {
                continue;
            }
            let points = room.scan(pose, BINS, 0.01, step + 1);
            engine.add_keyframe(&points, pose).expect("keyframe");
        }
        assert_eq!(engine.loop_edges(), 0);
        assert!(engine.last_closure().is_none());
        let report = engine
            .optimize(&OptimizeConfig::default())
            .expect("optimize");
        assert!(report.final_cost < 1e-12);
    }

    #[test]
    fn bad_config_and_post_optimise_keyframes_are_refused() {
        let config = LoopClosureConfig {
            max_rms_m: 0.0,
            ..LoopClosureConfig::default()
        };
        assert!(matches!(
            LoopClosureEngine::new(Pose::ZERO, config),
            Err(LoopClosureError::Config)
        ));
        let mut engine =
            LoopClosureEngine::new(Pose::ZERO, LoopClosureConfig::default()).expect("engine");
        engine
            .optimize(&OptimizeConfig::default())
            .expect("empty optimize");
        assert_eq!(
            engine.add_keyframe(&[Point::new(1.0, 0.0); 50], Pose::ZERO),
            Err(LoopClosureError::Optimized)
        );
        assert_eq!(
            LoopClosureEngine::new(
                Pose {
                    x_m: f64::NAN,
                    ..Pose::ZERO
                },
                LoopClosureConfig::default()
            )
            .unwrap_err(),
            LoopClosureError::Pose
        );
    }
}
