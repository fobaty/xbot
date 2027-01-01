//! Scan matching: an observed scan in, a corrected pose out.
//!
//! The matcher aligns the endpoint cloud of a new revolution against a
//! [`DistanceField`] built from a reference scan. Each endpoint contributes the
//! distance from its transformed position to the nearest reference surface;
//! the pose is the one that minimises the weighted sum of those distances. A
//! Gauss-Newton step on the bilinear field gradient converges in a handful of
//! iterations from an odometry prior that is already within a few centimetres.
//!
//! There is no search over a pose grid and no random sampling: the result is
//! deterministic for the same inputs, which is what a recorded run needs to
//! replay identically on a laptop.

use crate::field::DistanceField;
use crate::geometry::{wrap, Point, Pose};

/// Tuning for [`match_scan`]. The defaults match a 720-bin revolution at
/// 5 cm field resolution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MatchConfig {
    /// Gauss-Newton iterations before the result is accepted as-is.
    pub max_iterations: u32,
    /// Largest translation applied in one iteration.
    pub max_step_m: f64,
    /// Largest rotation applied in one iteration.
    pub max_turn_rad: f64,
    /// Residual below which a point is weighted fully. A line whose distance
    /// is larger is down-weighted linearly, so a moved chair cannot drag the
    /// pose.
    pub huber_m: f64,
    /// Points farther than this from the reference surface are outliers: they
    /// may belong to a person, a door or a wall the reference scan never saw.
    /// They add a constant capped cost so the line search still sees the value
    /// of pulling them inside the gate, but contribute no gradient or normal
    /// equations.
    pub max_residual_m: f64,
    /// Fewer inlier points than this and the match is refused.
    pub min_inliers: usize,
    /// Step size below which the matcher declares convergence.
    pub translation_tolerance_m: f64,
    /// Turn below which the matcher declares convergence.
    pub rotation_tolerance_rad: f64,
    /// Levenberg-Marquardt damping, relative to the Hessian diagonal.
    pub damping: f64,
}

impl Default for MatchConfig {
    fn default() -> Self {
        Self {
            max_iterations: 30,
            max_step_m: 0.5,
            max_turn_rad: 0.5,
            huber_m: 0.05,
            max_residual_m: 0.3,
            min_inliers: 30,
            translation_tolerance_m: 1e-3,
            rotation_tolerance_rad: 1e-4,
            damping: 1e-4,
        }
    }
}

/// A matched pose and the evidence behind it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MatchResult {
    /// Corrected pose in the reference frame.
    pub pose: Pose,
    /// Root-mean-square field distance of the inlier points, in metres.
    pub rms_m: f64,
    /// Points that contributed to the final step.
    pub inliers: usize,
    /// Finite points handed to the matcher.
    pub used: usize,
    /// Gauss-Newton iterations applied.
    pub iterations: u32,
    /// True when the last step fell under both tolerances.
    pub converged: bool,
}

/// Why a scan could not be matched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MatchError {
    /// A configuration value is negative, zero or not finite.
    Config,
    /// The prior pose is not finite.
    Prior,
    /// The map has no odometry anchor yet, so a local match would only confirm
    /// an unverified prior. Global relocalization or a manual pose supplies it.
    Unanchored,
    /// Too few finite points, or too few of them landed inside the field.
    TooFewInliers { inliers: usize, usable: usize },
    /// The normal equations were singular; the field constrains no direction.
    Singular,
}

impl core::fmt::Display for MatchError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            MatchError::Config => formatter.write_str("scan-match configuration is invalid"),
            MatchError::Prior => formatter.write_str("scan-match prior pose is not finite"),
            MatchError::Unanchored => formatter.write_str(
                "map has no odometry anchor; waiting for global relocalization or a manual pose",
            ),
            MatchError::TooFewInliers { inliers, usable } => {
                write!(
                    formatter,
                    "scan match has {inliers} inliers out of {usable} usable points"
                )
            }
            MatchError::Singular => formatter.write_str("scan match normal equations are singular"),
        }
    }
}

impl std::error::Error for MatchError {}

/// Aligns `points` (robot frame) against `field`, starting from `prior`.
///
/// `field` is the reference scan's distance field in the same frame as `prior`;
/// a [`Keyframe`](crate::Keyframe) builds both. On success the returned pose is
/// the estimate, not the prior, so the caller should only publish it when the
/// inlier count and RMS are acceptable for its own policy.
pub fn match_scan(
    field: &DistanceField,
    points: &[Point],
    prior: Pose,
    config: &MatchConfig,
) -> Result<MatchResult, MatchError> {
    validate_config(config)?;
    if !prior.is_finite() {
        return Err(MatchError::Prior);
    }
    let usable = points.iter().filter(|point| point.is_finite()).count();
    if usable < config.min_inliers {
        return Err(MatchError::TooFewInliers {
            inliers: usable,
            usable,
        });
    }

    let mut pose = prior;
    let mut iterations = 0;
    let mut converged = false;

    while iterations < config.max_iterations {
        let evaluation = evaluate(field, points, pose, config);
        if evaluation.inliers < config.min_inliers {
            return Err(MatchError::TooFewInliers {
                inliers: evaluation.inliers,
                usable,
            });
        }
        let step = solve_step(&evaluation, config).ok_or(MatchError::Singular)?;
        let step = clamp_step(step, config);
        if step[0].abs() < config.translation_tolerance_m
            && step[1].abs() < config.translation_tolerance_m
            && step[2].abs() < config.rotation_tolerance_rad
        {
            converged = true;
            break;
        }
        let mut scale = 1.0;
        let mut accepted = None;
        for _ in 0..8 {
            let candidate = Pose {
                x_m: pose.x_m + scale * step[0],
                y_m: pose.y_m + scale * step[1],
                yaw_rad: wrap(pose.yaw_rad + scale * step[2]),
            };
            let next = evaluate(field, points, candidate, config);
            if next.inliers >= config.min_inliers && next.cost < evaluation.cost {
                accepted = Some((candidate, scale));
                break;
            }
            scale *= 0.5;
        }
        let Some((candidate, scale)) = accepted else {
            // No smaller step lowers the robust cost: the matcher is wrapped
            // around assignment changes at map resolution.
            converged = true;
            break;
        };
        pose = candidate;
        iterations += 1;
        if scale * step[0].abs() < config.translation_tolerance_m
            && scale * step[1].abs() < config.translation_tolerance_m
            && scale * step[2].abs() < config.rotation_tolerance_rad
        {
            converged = true;
            break;
        }
    }

    let evaluation = evaluate(field, points, pose, config);
    if evaluation.inliers < config.min_inliers {
        return Err(MatchError::TooFewInliers {
            inliers: evaluation.inliers,
            usable,
        });
    }
    Ok(MatchResult {
        pose,
        rms_m: evaluation.rms_m,
        inliers: evaluation.inliers,
        used: usable,
        iterations,
        converged,
    })
}

struct Evaluation {
    hessian: [[f64; 3]; 3],
    gradient: [f64; 3],
    rms_m: f64,
    cost: f64,
    inliers: usize,
}

fn robust_cost(residual: f64, config: &MatchConfig) -> f64 {
    if residual <= config.huber_m {
        0.5 * residual * residual
    } else {
        config.huber_m * (residual - 0.5 * config.huber_m)
    }
}

/// Accumulates the normal equations at `pose`.
fn evaluate(
    field: &DistanceField,
    points: &[Point],
    pose: Pose,
    config: &MatchConfig,
) -> Evaluation {
    let (sin_yaw, cos_yaw) = pose.yaw_rad.sin_cos();
    let mut hessian = [[0.0; 3]; 3];
    let mut gradient = [0.0; 3];
    let mut squared = 0.0;
    let mut cost = 0.0;
    let mut inliers = 0;

    let capped_cost = robust_cost(config.max_residual_m, config);
    for point in points.iter().filter(|point| point.is_finite()) {
        // Point in the floor frame, and the same point rotated but not
        // translated, which is the derivative of the transform with respect to
        // yaw.
        let rx = cos_yaw * point.x_m - sin_yaw * point.y_m;
        let ry = sin_yaw * point.x_m + cos_yaw * point.y_m;
        let Some(sample) = field.sample(Point::new(pose.x_m + rx, pose.y_m + ry)) else {
            cost += capped_cost;
            continue;
        };
        let residual = sample.distance_m;
        if !residual.is_finite() || residual > config.max_residual_m {
            // Give outliers a constant capped cost so a line search sees the
            // benefit of pulling them inside the gate instead of treating
            // them as free points.
            cost += capped_cost;
            continue;
        }
        let weight = if residual <= config.huber_m {
            1.0
        } else {
            config.huber_m / residual
        };
        cost += robust_cost(residual, config);
        let jacobian = [
            sample.gradient.x_m,
            sample.gradient.y_m,
            -sample.gradient.x_m * ry + sample.gradient.y_m * rx,
        ];
        for row in 0..3 {
            for column in 0..3 {
                hessian[row][column] += weight * jacobian[row] * jacobian[column];
            }
            gradient[row] += weight * jacobian[row] * residual;
        }
        squared += residual * residual;
        inliers += 1;
    }

    Evaluation {
        hessian,
        gradient,
        rms_m: if inliers > 0 {
            (squared / inliers as f64).sqrt()
        } else {
            f64::INFINITY
        },
        cost,
        inliers,
    }
}

/// Solves `(H + λ·diag H) Δ = −g` for the next step.
fn solve_step(evaluation: &Evaluation, config: &MatchConfig) -> Option<[f64; 3]> {
    let mut matrix = evaluation.hessian;
    for (index, row) in matrix.iter_mut().enumerate() {
        row[index] += config.damping * (evaluation.hessian[index][index].abs() + 1e-9);
    }
    let mut rhs = [
        -evaluation.gradient[0],
        -evaluation.gradient[1],
        -evaluation.gradient[2],
    ];
    solve_3x3(&mut matrix, &mut rhs)
}

/// Gaussian elimination with partial pivoting on a 3x3 system.
fn solve_3x3(matrix: &mut [[f64; 3]; 3], rhs: &mut [f64; 3]) -> Option<[f64; 3]> {
    for column in 0..3 {
        let mut pivot = column;
        for row in (column + 1)..3 {
            if matrix[row][column].abs() > matrix[pivot][column].abs() {
                pivot = row;
            }
        }
        let pivot_value = matrix[pivot][column];
        if !pivot_value.is_finite() || pivot_value.abs() <= 1e-12 {
            return None;
        }
        matrix.swap(column, pivot);
        rhs.swap(column, pivot);

        let scale = matrix[column][column];
        let pivot_row = matrix[column];
        for row in (column + 1)..3 {
            let factor = matrix[row][column] / scale;
            for (entry, value) in pivot_row.iter().enumerate().skip(column) {
                matrix[row][entry] -= factor * value;
            }
            rhs[row] -= factor * rhs[column];
        }
    }

    let mut result = [0.0; 3];
    for row in (0..3).rev() {
        let mut sum = rhs[row];
        for column in (row + 1)..3 {
            sum -= matrix[row][column] * result[column];
        }
        result[row] = sum / matrix[row][row];
    }
    result
        .iter()
        .all(|value| value.is_finite())
        .then_some(result)
}

fn clamp_step(mut step: [f64; 3], config: &MatchConfig) -> [f64; 3] {
    let length = step[0].hypot(step[1]);
    if length > config.max_step_m {
        let scale = config.max_step_m / length;
        step[0] *= scale;
        step[1] *= scale;
    }
    step[2] = step[2].clamp(-config.max_turn_rad, config.max_turn_rad);
    step
}

pub(crate) fn validate_config(config: &MatchConfig) -> Result<(), MatchError> {
    let positive = |value: f64| value.is_finite() && value > 0.0;
    let valid = config.max_iterations > 0
        && positive(config.max_step_m)
        && positive(config.max_turn_rad)
        && positive(config.huber_m)
        && positive(config.max_residual_m)
        && config.max_residual_m >= config.huber_m
        && config.min_inliers > 0
        && positive(config.translation_tolerance_m)
        && positive(config.rotation_tolerance_rad)
        && config.damping.is_finite()
        && config.damping >= 0.0;
    if valid {
        Ok(())
    } else {
        Err(MatchError::Config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::GridSpec;
    use crate::synthetic::Room;

    const RESOLUTION_M: f64 = 0.05;
    const BEAMS: usize = 720;
    const NOISE_M: f64 = 0.01;

    fn room() -> Room {
        Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0)).expect("test room")
    }

    /// A reference scan taken at `pose`, as the field an observation is matched
    /// against.
    fn field_at(pose: Pose, seed: u64) -> DistanceField {
        let world: Vec<Point> = room()
            .scan(pose, BEAMS, NOISE_M, seed)
            .iter()
            .map(|point| pose.transform(*point))
            .collect();
        let spec = GridSpec::around_points(&world, RESOLUTION_M, 0.3).expect("spec");
        DistanceField::from_points(&world, spec)
    }

    fn assert_close(result: &MatchResult, truth: Pose) {
        let position_error = result.pose.distance_to(&truth);
        let heading_error = result.pose.turn_to(&truth).abs();
        assert!(
            position_error < 0.02,
            "position error {position_error:.4} m for {:?}",
            result.pose
        );
        assert!(
            heading_error < 1.0_f64.to_radians(),
            "heading error {:.4} rad for {:?}",
            heading_error,
            result.pose
        );
        assert!(result.converged, "matcher did not converge: {result:?}");
    }

    #[test]
    fn a_small_prior_error_converges_to_the_true_pose() {
        let truth = Pose {
            x_m: 0.6,
            y_m: -0.3,
            yaw_rad: 0.25,
        };
        let field = field_at(truth, 7);
        let observation = room().scan(truth, BEAMS, NOISE_M, 7);
        let prior = Pose {
            x_m: truth.x_m + 0.12,
            y_m: truth.y_m - 0.09,
            yaw_rad: truth.yaw_rad + 0.06,
        };

        let result =
            match_scan(&field, &observation, prior, &MatchConfig::default()).expect("match");

        assert_close(&result, truth);
        assert!(result.iterations > 0);
    }

    #[test]
    fn a_second_scan_from_another_pose_aligns() {
        let reference = Pose {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let truth = Pose {
            x_m: 1.2,
            y_m: 0.4,
            yaw_rad: -0.15,
        };
        let field = field_at(reference, 11);
        let observation = room().scan(truth, BEAMS, NOISE_M, 99);
        let prior = Pose {
            x_m: truth.x_m - 0.15,
            y_m: truth.y_m + 0.10,
            yaw_rad: truth.yaw_rad + 0.08,
        };

        let result =
            match_scan(&field, &observation, prior, &MatchConfig::default()).expect("match");

        assert_close(&result, truth);
        assert!(result.rms_m < 0.03, "rms {} m", result.rms_m);
    }

    #[test]
    fn a_turn_prior_error_is_corrected() {
        let truth = Pose {
            x_m: -0.8,
            y_m: 0.5,
            yaw_rad: -1.1,
        };
        let field = field_at(truth, 23);
        let observation = room().scan(truth, BEAMS, NOISE_M, 23);
        let prior = Pose {
            x_m: truth.x_m,
            y_m: truth.y_m,
            yaw_rad: truth.yaw_rad + 0.15,
        };

        let result =
            match_scan(&field, &observation, prior, &MatchConfig::default()).expect("match");

        assert_close(&result, truth);
    }

    #[test]
    fn capped_outlier_cost_keeps_out_of_field_points_from_moving_the_pose() {
        let truth = Pose {
            x_m: 0.4,
            y_m: -0.2,
            yaw_rad: 0.35,
        };
        let field = field_at(truth, 31);
        let mut observation = room().scan(truth, BEAMS, NOISE_M, 31);
        let prior = Pose {
            x_m: truth.x_m + 0.10,
            y_m: truth.y_m + 0.07,
            yaw_rad: truth.yaw_rad - 0.05,
        };
        let config = MatchConfig::default();
        let clean = match_scan(&field, &observation, prior, &config).expect("clean match");
        let clean_eval = evaluate(&field, &observation, prior, &config);

        observation.push(Point::new(30.0, 30.0));
        let with_outlier =
            match_scan(&field, &observation, prior, &config).expect("match with outlier");
        let outlier_eval = evaluate(&field, &observation, prior, &config);

        assert_close(&with_outlier, truth);
        assert_eq!(with_outlier.inliers, clean.inliers);
        assert_eq!(with_outlier.used, clean.used + 1);
        assert!((with_outlier.rms_m - clean.rms_m).abs() < 1e-12);
        assert_eq!(with_outlier.pose, clean.pose);
        let capped = robust_cost(config.max_residual_m, &config);
        assert!((outlier_eval.cost - clean_eval.cost - capped).abs() < 1e-12);
        assert_eq!(outlier_eval.hessian, clean_eval.hessian);
    }

    #[test]
    fn an_empty_scan_is_refused() {
        let field = field_at(Pose::ZERO, 1);
        let error = match_scan(&field, &[], Pose::ZERO, &MatchConfig::default()).unwrap_err();
        assert_eq!(
            error,
            MatchError::TooFewInliers {
                inliers: 0,
                usable: 0
            }
        );
    }

    #[test]
    fn a_scan_entirely_outside_the_field_is_refused() {
        let field = field_at(Pose::ZERO, 1);
        let far = Pose {
            x_m: 40.0,
            y_m: 40.0,
            yaw_rad: 0.0,
        };
        let observation = room().scan(far, BEAMS, 0.0, 1);
        let error = match_scan(&field, &observation, far, &MatchConfig::default()).unwrap_err();
        assert!(matches!(error, MatchError::TooFewInliers { .. }));
    }

    #[test]
    fn unusable_inputs_are_refused() {
        let field = field_at(Pose::ZERO, 1);
        let observation = room().scan(Pose::ZERO, BEAMS, 0.0, 1);

        let config = MatchConfig {
            huber_m: 0.0,
            ..MatchConfig::default()
        };
        assert_eq!(
            match_scan(&field, &observation, Pose::ZERO, &config),
            Err(MatchError::Config)
        );

        let prior = Pose {
            x_m: f64::NAN,
            ..Pose::ZERO
        };
        assert_eq!(
            match_scan(&field, &observation, prior, &MatchConfig::default()),
            Err(MatchError::Prior)
        );
    }
}
