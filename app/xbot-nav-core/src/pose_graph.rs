//! SE(2) pose graph and Levenberg-Marquardt optimisation.
//!
//! Nodes are poses in one floor frame; an edge is a measured relative pose
//! between two nodes. Node 0 is the fixed anchor, so the graph has no gauge
//! freedom. The solver is dense and deterministic: loops are bounded by
//! keyframes, not by revolutions, so a walk produces tens to a few hundred
//! nodes and no external linear-algebra dependency is justified.

use crate::geometry::{wrap, Pose};

/// A relative-pose constraint in the pose graph.
///
/// `measurement` is the pose of `to` expressed in the frame of `from`. The two
/// positive weights scale the translation components and the heading component
/// in the squared residual: a loop constraint from a trusted scan match gets a
/// larger weight than a sequential odometry edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseGraphEdge {
    pub from: usize,
    pub to: usize,
    pub measurement: Pose,
    pub translation_weight: f64,
    pub rotation_weight: f64,
}

/// How much a relative-pose measurement is trusted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeWeight {
    pub translation: f64,
    pub rotation: f64,
}

impl EdgeWeight {
    pub const fn new(translation: f64, rotation: f64) -> Self {
        Self {
            translation,
            rotation,
        }
    }
}

impl Default for EdgeWeight {
    fn default() -> Self {
        Self::new(1.0, 1.0)
    }
}

/// Optimisation tuning. Defaults converge a few-centimetre loop error in a
/// handful of iterations without allowing a single step to jump a node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OptimizeConfig {
    pub max_iterations: u32,
    pub translation_tolerance_m: f64,
    pub rotation_tolerance_rad: f64,
    pub initial_damping: f64,
    pub min_damping: f64,
    pub max_damping: f64,
}

impl Default for OptimizeConfig {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            translation_tolerance_m: 1e-5,
            rotation_tolerance_rad: 1e-6,
            initial_damping: 1e-4,
            min_damping: 1e-9,
            max_damping: 1e6,
        }
    }
}

/// What one optimisation pass changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OptimizationReport {
    pub iterations: u32,
    pub converged: bool,
    pub initial_cost: f64,
    pub final_cost: f64,
    /// Largest translation a node moved from its pre-optimisation pose.
    pub max_correction_m: f64,
    /// Largest heading a node turned from its pre-optimisation pose.
    pub max_correction_rad: f64,
}

/// Why a pose-graph operation was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PoseGraphError {
    /// A node pose or edge measurement was not finite.
    Pose,
    /// An edge or node reference was outside the graph.
    Node,
    /// An edge connected a node to itself.
    SelfEdge,
    /// A weight was not positive and finite.
    Weight,
    /// The optimiser configuration was unusable.
    Config,
    /// The damped normal equations could not be solved.
    Singular,
}

impl core::fmt::Display for PoseGraphError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            PoseGraphError::Pose => formatter.write_str("pose graph pose must be finite"),
            PoseGraphError::Node => formatter.write_str("pose graph node is out of range"),
            PoseGraphError::SelfEdge => {
                formatter.write_str("pose graph edge joins a node to itself")
            }
            PoseGraphError::Weight => {
                formatter.write_str("pose graph weights must be positive and finite")
            }
            PoseGraphError::Config => formatter.write_str("pose graph optimiser config is invalid"),
            PoseGraphError::Singular => {
                formatter.write_str("pose graph normal equations are singular")
            }
        }
    }
}

impl std::error::Error for PoseGraphError {}

/// A graph of planar poses linked by relative measurements.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseGraph {
    nodes: Vec<Pose>,
    edges: Vec<PoseGraphEdge>,
}

impl PoseGraph {
    /// Starts a graph with the fixed anchor node 0 at `start`.
    pub fn new(start: Pose) -> Result<Self, PoseGraphError> {
        if !start.is_finite() {
            return Err(PoseGraphError::Pose);
        }
        Ok(Self {
            nodes: vec![start],
            edges: Vec::new(),
        })
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    pub fn edges(&self) -> &[PoseGraphEdge] {
        &self.edges
    }

    pub fn pose(&self, node: usize) -> Option<Pose> {
        self.nodes.get(node).copied()
    }

    pub fn poses(&self) -> &[Pose] {
        &self.nodes
    }

    /// Appends a node and returns its index.
    pub fn add_node(&mut self, pose: Pose) -> Result<usize, PoseGraphError> {
        if !pose.is_finite() {
            return Err(PoseGraphError::Pose);
        }
        let index = self.nodes.len();
        self.nodes.push(pose);
        Ok(index)
    }

    /// Adds a relative-pose edge between two existing nodes.
    pub fn add_edge(
        &mut self,
        from: usize,
        to: usize,
        measurement: Pose,
        weight: EdgeWeight,
    ) -> Result<(), PoseGraphError> {
        if from >= self.nodes.len() || to >= self.nodes.len() {
            return Err(PoseGraphError::Node);
        }
        if from == to {
            return Err(PoseGraphError::SelfEdge);
        }
        if !measurement.is_finite() {
            return Err(PoseGraphError::Pose);
        }
        if !positive_finite(weight.translation) || !positive_finite(weight.rotation) {
            return Err(PoseGraphError::Weight);
        }
        self.edges.push(PoseGraphEdge {
            from,
            to,
            measurement,
            translation_weight: weight.translation,
            rotation_weight: weight.rotation,
        });
        Ok(())
    }

    /// Runs Levenberg-Marquardt with node 0 fixed.
    ///
    /// Each node is perturbed on the right (`pose ∘ delta`), so translation
    /// residuals stay in the node frame and the finite-difference Jacobian is
    /// independent of the absolute position. The final poses are kept only when
    /// the step lowers the total weighted cost.
    pub fn optimize(
        &mut self,
        config: &OptimizeConfig,
    ) -> Result<OptimizationReport, PoseGraphError> {
        validate_config(config)?;
        let initial = self.nodes.clone();
        let initial_cost = self.total_cost();
        if self.nodes.len() <= 1 || self.edges.is_empty() {
            return Ok(OptimizationReport {
                iterations: 0,
                converged: true,
                initial_cost,
                final_cost: initial_cost,
                max_correction_m: 0.0,
                max_correction_rad: 0.0,
            });
        }

        let variable_nodes = self.nodes.len() - 1;
        let mut lambda = config.initial_damping;
        let mut iterations = 0;
        let mut converged = false;
        let mut cost = initial_cost;

        while iterations < config.max_iterations {
            let (hessian, gradient) = self.normal_equations();
            let mut accepted = false;
            for _ in 0..10 {
                let mut damped = hessian.clone();
                for (index, row) in damped.iter_mut().enumerate() {
                    let diagonal = row[index].abs().max(1e-9);
                    row[index] += lambda * diagonal;
                }
                let Some(step) = solve_linear(damped, gradient.clone()) else {
                    lambda = (lambda * 10.0).min(config.max_damping);
                    if lambda >= config.max_damping {
                        break;
                    }
                    continue;
                };
                let mut max_translation = 0.0_f64;
                let mut max_rotation = 0.0_f64;
                for chunk in 0..variable_nodes {
                    let dx = step[chunk * 3];
                    let dy = step[chunk * 3 + 1];
                    let dyaw = step[chunk * 3 + 2];
                    max_translation = max_translation.max(dx.hypot(dy));
                    max_rotation = max_rotation.max(dyaw.abs());
                }
                if max_translation < config.translation_tolerance_m
                    && max_rotation < config.rotation_tolerance_rad
                {
                    converged = true;
                    accepted = true;
                    break;
                }
                let mut candidate = self.nodes.clone();
                for (chunk, pose) in candidate.iter_mut().enumerate().skip(1) {
                    let delta = Pose {
                        x_m: step[(chunk - 1) * 3],
                        y_m: step[(chunk - 1) * 3 + 1],
                        yaw_rad: step[(chunk - 1) * 3 + 2],
                    };
                    *pose = pose.compose(delta);
                }
                let candidate_cost = total_cost_of(&candidate, &self.edges);
                if candidate_cost.is_finite() && candidate_cost < cost {
                    self.nodes = candidate;
                    cost = candidate_cost;
                    iterations += 1;
                    lambda = (lambda / 3.0).max(config.min_damping);
                    accepted = true;
                    break;
                }
                lambda = (lambda * 10.0).min(config.max_damping);
                if lambda >= config.max_damping {
                    break;
                }
            }
            if !accepted {
                // No damped step can lower the cost at this linearisation: the
                // graph is at a local minimum within numeric precision.
                converged = true;
                break;
            }
            if converged {
                break;
            }
        }

        let max_correction_m = initial
            .iter()
            .zip(self.nodes.iter())
            .map(|(before, after)| before.distance_to(after))
            .fold(0.0_f64, f64::max);
        let max_correction_rad = initial
            .iter()
            .zip(self.nodes.iter())
            .map(|(before, after)| before.turn_to(after).abs())
            .fold(0.0_f64, f64::max);
        Ok(OptimizationReport {
            iterations,
            converged,
            initial_cost,
            final_cost: cost,
            max_correction_m,
            max_correction_rad,
        })
    }

    fn total_cost(&self) -> f64 {
        total_cost_of(&self.nodes, &self.edges)
    }

    /// Builds the Gauss-Newton normal equations for the free nodes.
    fn normal_equations(&self) -> (Vec<Vec<f64>>, Vec<f64>) {
        let variable_nodes = self.nodes.len() - 1;
        let dimensions = variable_nodes * 3;
        let mut hessian = vec![vec![0.0_f64; dimensions]; dimensions];
        let mut gradient = vec![0.0_f64; dimensions];

        for edge in &self.edges {
            let residual = edge_residual(edge, &self.nodes);
            let j_from = edge_jacobian(edge, &self.nodes, true);
            let j_to = edge_jacobian(edge, &self.nodes, false);
            let weights = [
                edge.translation_weight,
                edge.translation_weight,
                edge.rotation_weight,
            ];
            let endpoints = [(edge.from, j_from), (edge.to, j_to)];
            for (node, jacobian) in endpoints {
                if node == 0 {
                    continue;
                }
                let row = (node - 1) * 3;
                for component in 0..3 {
                    let mut weighted = 0.0;
                    for k in 0..3 {
                        weighted += jacobian[k][component] * weights[k] * residual[k];
                    }
                    gradient[row + component] -= weighted;
                }
                for (other_node, other_jacobian) in endpoints {
                    if other_node == 0 {
                        continue;
                    }
                    let column = (other_node - 1) * 3;
                    for r in 0..3 {
                        let weight = weights[r];
                        for a in 0..3 {
                            let left = jacobian[r][a] * weight;
                            for b in 0..3 {
                                hessian[row + a][column + b] += left * other_jacobian[r][b];
                            }
                        }
                    }
                }
            }
        }
        (hessian, gradient)
    }
}

fn positive_finite(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn validate_config(config: &OptimizeConfig) -> Result<(), PoseGraphError> {
    let valid = config.max_iterations > 0
        && positive_finite(config.translation_tolerance_m)
        && positive_finite(config.rotation_tolerance_rad)
        && positive_finite(config.initial_damping)
        && positive_finite(config.min_damping)
        && positive_finite(config.max_damping)
        && config.min_damping <= config.max_damping;
    valid.then_some(()).ok_or(PoseGraphError::Config)
}

fn total_cost_of(nodes: &[Pose], edges: &[PoseGraphEdge]) -> f64 {
    edges
        .iter()
        .map(|edge| {
            let residual = edge_residual(edge, nodes);
            let translation = residual[0] * residual[0] + residual[1] * residual[1];
            let rotation = residual[2] * residual[2];
            0.5 * (edge.translation_weight * translation + edge.rotation_weight * rotation)
        })
        .sum()
}

fn edge_residual(edge: &PoseGraphEdge, nodes: &[Pose]) -> [f64; 3] {
    let predicted = nodes[edge.from].inverse().compose(nodes[edge.to]);
    let error = edge.measurement.inverse().compose(predicted);
    [error.x_m, error.y_m, error.yaw_rad]
}

fn residual_with(edge: &PoseGraphEdge, from: Pose, to: Pose) -> [f64; 3] {
    let predicted = from.inverse().compose(to);
    let error = edge.measurement.inverse().compose(predicted);
    [error.x_m, error.y_m, error.yaw_rad]
}

/// Numeric Jacobian of the edge residual with respect to the right
/// perturbation of one endpoint. Central differences on a 1e-6 rad/metre
/// perturbation are well inside the matcher's tolerances and avoid duplicating
/// the SE(2) adjoint in a second derivation.
fn edge_jacobian(edge: &PoseGraphEdge, nodes: &[Pose], from_side: bool) -> [[f64; 3]; 3] {
    const STEP: f64 = 1e-6;
    let mut jacobian = [[0.0_f64; 3]; 3];
    let perturbations = [
        Pose {
            x_m: STEP,
            y_m: 0.0,
            yaw_rad: 0.0,
        },
        Pose {
            x_m: 0.0,
            y_m: STEP,
            yaw_rad: 0.0,
        },
        Pose {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: STEP,
        },
    ];
    for (column, delta) in perturbations.into_iter().enumerate() {
        let (from_plus, to_plus) = if from_side {
            (nodes[edge.from].compose(delta), nodes[edge.to])
        } else {
            (nodes[edge.from], nodes[edge.to].compose(delta))
        };
        let inverse = Pose {
            x_m: -delta.x_m,
            y_m: -delta.y_m,
            yaw_rad: wrap(-delta.yaw_rad),
        };
        let (from_minus, to_minus) = if from_side {
            (nodes[edge.from].compose(inverse), nodes[edge.to])
        } else {
            (nodes[edge.from], nodes[edge.to].compose(inverse))
        };
        let plus = residual_with(edge, from_plus, to_plus);
        let minus = residual_with(edge, from_minus, to_minus);
        for row in 0..3 {
            let mut difference = plus[row] - minus[row];
            if row == 2 {
                difference = wrap(difference);
            }
            jacobian[row][column] = difference / (2.0 * STEP);
        }
    }
    jacobian
}

/// Solves a dense linear system by Gaussian elimination with partial pivoting.
fn solve_linear(mut matrix: Vec<Vec<f64>>, mut rhs: Vec<f64>) -> Option<Vec<f64>> {
    let size = rhs.len();
    for column in 0..size {
        let mut pivot = column;
        let mut best = matrix[column][column].abs();
        for (row, row_values) in matrix.iter().enumerate().skip(column + 1) {
            let value = row_values[column].abs();
            if value > best {
                best = value;
                pivot = row;
            }
        }
        if !(best.is_finite() && best > 1e-14) {
            return None;
        }
        if pivot != column {
            matrix.swap(column, pivot);
            rhs.swap(column, pivot);
        }
        let diagonal = matrix[column][column];
        for row in (column + 1)..size {
            let factor = matrix[row][column] / diagonal;
            if factor == 0.0 {
                continue;
            }
            matrix[row][column] = 0.0;
            for k in (column + 1)..size {
                matrix[row][k] -= factor * matrix[column][k];
            }
            rhs[row] -= factor * rhs[column];
        }
    }
    let mut solution = vec![0.0_f64; size];
    for row in (0..size).rev() {
        let mut sum = rhs[row];
        for k in (row + 1)..size {
            sum -= matrix[row][k] * solution[k];
        }
        let diagonal = matrix[row][row];
        if !(diagonal.is_finite() && diagonal.abs() > 1e-14) {
            return None;
        }
        solution[row] = sum / diagonal;
    }
    solution
        .iter()
        .all(|value| value.is_finite())
        .then_some(solution)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;

    fn measurement(from: Pose, to: Pose) -> Pose {
        from.inverse().compose(to)
    }

    #[test]
    fn an_exact_chain_is_left_unchanged() {
        let a = Pose::ZERO;
        let b = Pose {
            x_m: 1.0,
            y_m: 0.2,
            yaw_rad: 0.3,
        };
        let c = Pose {
            x_m: 1.8,
            y_m: 1.0,
            yaw_rad: -0.4,
        };
        let mut graph = PoseGraph::new(a).expect("graph");
        graph.add_node(b).expect("b");
        graph.add_node(c).expect("c");
        graph
            .add_edge(0, 1, measurement(a, b), EdgeWeight::default())
            .expect("edge");
        graph
            .add_edge(1, 2, measurement(b, c), EdgeWeight::default())
            .expect("edge");
        let report = graph
            .optimize(&OptimizeConfig::default())
            .expect("optimize");
        assert!(report.initial_cost < 1e-18, "{report:?}");
        assert_eq!(graph.pose(0), Some(a));
        assert!(graph.pose(1).expect("b").distance_to(&b) < 1e-6);
        assert!(graph.pose(2).expect("c").distance_to(&c) < 1e-6);
    }

    #[test]
    fn a_loop_closes_a_drifted_square_and_keeps_the_anchor_fixed() {
        let truth = [
            Pose::ZERO,
            Pose {
                x_m: 2.0,
                y_m: 0.0,
                yaw_rad: 0.0,
            },
            Pose {
                x_m: 2.0,
                y_m: 2.0,
                yaw_rad: PI / 2.0,
            },
            Pose {
                x_m: 0.0,
                y_m: 2.0,
                yaw_rad: PI,
            },
            Pose::ZERO,
        ];
        let mut graph = PoseGraph::new(truth[0]).expect("graph");
        let mut drifted = truth[0];
        for index in 1..truth.len() {
            let step = measurement(truth[index - 1], truth[index]);
            let measured = if index == truth.len() - 1 {
                // Odometry closes the square with a visible error.
                Pose {
                    x_m: step.x_m + 0.3,
                    y_m: step.y_m - 0.2,
                    yaw_rad: step.yaw_rad + 0.1,
                }
            } else {
                step
            };
            drifted = drifted.compose(measured);
            graph.add_node(drifted).expect("node");
            graph
                .add_edge(index - 1, index, measured, EdgeWeight::new(10.0, 10.0))
                .expect("edge");
        }
        graph
            .add_edge(0, 4, Pose::ZERO, EdgeWeight::new(100.0, 100.0))
            .expect("loop");
        let before = graph.pose(4).expect("node");
        let report = graph
            .optimize(&OptimizeConfig::default())
            .expect("optimize");
        let after = graph.pose(4).expect("node");
        assert_eq!(graph.pose(0), Some(truth[0]));
        assert!(report.final_cost < report.initial_cost);
        assert!(
            before.distance_to(&truth[0]) > 0.2,
            "fixture should start drifted: {before:?}"
        );
        assert!(
            after.distance_to(&truth[0]) < 0.05,
            "before {before:?}, after {after:?}, report {report:?}"
        );
        assert!(report.max_correction_m > 0.01);
    }

    #[test]
    fn invalid_graph_inputs_are_named_errors() {
        assert_eq!(
            PoseGraph::new(Pose {
                x_m: f64::NAN,
                ..Pose::ZERO
            })
            .unwrap_err(),
            PoseGraphError::Pose
        );
        let mut graph = PoseGraph::new(Pose::ZERO).expect("graph");
        graph.add_node(Pose::ZERO).expect("node");
        assert_eq!(
            graph.add_edge(0, 2, Pose::ZERO, EdgeWeight::default()),
            Err(PoseGraphError::Node)
        );
        assert_eq!(
            graph.add_edge(0, 1, Pose::ZERO, EdgeWeight::new(0.0, 1.0)),
            Err(PoseGraphError::Weight)
        );
        assert_eq!(
            graph.add_edge(0, 0, Pose::ZERO, EdgeWeight::default()),
            Err(PoseGraphError::SelfEdge)
        );
        assert_eq!(
            graph.optimize(&OptimizeConfig {
                max_iterations: 0,
                ..OptimizeConfig::default()
            }),
            Err(PoseGraphError::Config)
        );
    }
}
