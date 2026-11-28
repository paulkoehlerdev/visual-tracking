//! Refine all camera poses and stereo landmarks against their observed pixels.
use std::{collections::HashMap, ops::AddAssign};

use anyhow::{Context, Result};
use faer::{
    Col, Side,
    linalg::solvers::Solve,
    sparse::{SparseColMat, Triplet},
};
use nalgebra::{Matrix3, Point3, SMatrix, SVector, Translation3, UnitQuaternion, Vector3};
use rayon::prelude::*;

use super::{Calibration, Landmark, Observation, Pose, gyro::GyroEdge};

type PoseVector = SVector<f64, 6>;
type PoseMatrix = SMatrix<f64, 6, 6>;
type CrossMatrix = SMatrix<f64, 6, 3>;
type PixelVector = SVector<f64, 4>;
type PixelJacobian = SMatrix<f64, 4, 3>;
type BundleStep = (Vec<PoseVector>, Vec<Vector3<f64>>);

const REGISTRATION_PIXEL_SCALE: f64 = 1.7;
const HUBER_DELTA: f64 = 1.7;
const BUNDLE_FTOL: f64 = 1e-10;
const MAX_OUTLIER_PASS_ITERATIONS: usize = 60;
const MAX_BUNDLE_ITERATIONS: usize = 200;
// The 99.9% and 99% chi-square quantiles for a two-coordinate image measurement.
const OUTLIER_THRESHOLDS: [f64; 2] = [13.8155, 9.2103];
const GYRO_WEIGHT: f64 = 825.0;
const GYRO_REFERENCE_MS: f64 = 1000.0 / 30.0;
const STEREO_OFFSET_UNIT_PX: f64 = 0.75;
// Shared focal lengths and centers, followed by the right camera's x/y offsets.
// Give the horizontal offset a weaker prior so the images can resolve a subpixel bias.
const CALIBRATION_PRIORS: [f64; 6] = [30.0, 30.0, 30.0, 30.0, 2.0, 30.0];

struct Projection {
    intrinsics: [[f64; 4]; 2],
    baseline: f64,
}

impl Projection {
    fn new(calibration: &Calibration, correction: PoseVector) -> Self {
        let [sx, sy, cx, cy, dx, dy]: [f64; 6] = correction.into();
        let intrinsics = [&calibration.left, &calibration.right].map(|c| {
            [
                c.fx * (0.01 * sx).exp(),
                c.fy * (0.01 * sy).exp(),
                c.cx + 2.0 * cx,
                c.cy + 2.0 * cy,
            ]
        });
        let mut model = Self {
            intrinsics,
            baseline: calibration.baseline().unwrap(),
        };
        model.intrinsics[1][2] += STEREO_OFFSET_UNIT_PX * dx;
        model.intrinsics[1][3] += STEREO_OFFSET_UNIT_PX * dy;
        model
    }

    fn reprojection(
        &self,
        point: Point3<f64>,
        observation: &Observation,
    ) -> (PixelVector, PixelJacobian, SMatrix<f64, 4, 6>) {
        let right = point - Vector3::x() * self.baseline;
        let mut error = PixelVector::zeros();
        let mut point_jacobian = PixelJacobian::zeros();
        let mut calibration_jacobian = SMatrix::<f64, 4, 6>::zeros();

        for (side, (p, [fx, fy, cx, cy])) in
            [point, right].into_iter().zip(self.intrinsics).enumerate()
        {
            let Some(pixel) = observation.pixels[side] else {
                continue;
            };
            let row = 2 * side;
            let inverse_depth = 1.0 / p.z;
            let u = fx * p.x * inverse_depth;
            let v = fy * p.y * inverse_depth;
            error[row] = u + cx - f64::from(pixel.x);
            error[row + 1] = v + cy - f64::from(pixel.y);
            point_jacobian[(row, 0)] = fx * inverse_depth;
            point_jacobian[(row + 1, 1)] = fy * inverse_depth;
            point_jacobian[(row, 2)] = -u * inverse_depth;
            point_jacobian[(row + 1, 2)] = -v * inverse_depth;
            calibration_jacobian[(row, 0)] = 0.01 * u;
            calibration_jacobian[(row + 1, 1)] = 0.01 * v;
            calibration_jacobian[(row, 2)] = 2.0;
            calibration_jacobian[(row + 1, 3)] = 2.0;
        }
        if observation.pixels[1].is_some() {
            calibration_jacobian[(2, 4)] = STEREO_OFFSET_UNIT_PX;
            calibration_jacobian[(3, 5)] = STEREO_OFFSET_UNIT_PX;
        }
        (error, point_jacobian, calibration_jacobian)
    }
}

/// Use both calibrated views to refine the pose seeded by monocular PnP.
pub(super) fn refine_pose(
    calibration: &Calibration,
    mut pose: Pose,
    observations: &[(Point3<f64>, Observation)],
) -> Pose {
    let projection = Projection::new(calibration, PoseVector::zeros());
    for _ in 0..4 {
        let mut hessian = PoseMatrix::identity() * 1e-4;
        let mut gradient = PoseVector::zeros();
        for (point, observation) in observations {
            let local = pose * point;
            if local.z < 0.02 {
                continue;
            }
            let (error, derivative, _) = projection.reprojection(local, observation);
            let weight = soft_l1_weight(error.norm_squared(), REGISTRATION_PIXEL_SCALE);
            let jacobian = camera_jacobian(local, derivative * weight);
            hessian += jacobian.transpose() * jacobian;
            gradient += jacobian.transpose() * (error * weight);
        }
        let Some(factor) = hessian.cholesky() else {
            break;
        };
        let step = -factor.solve(&gradient);
        if step.norm() < 1e-7 || step.norm() > 0.04 {
            break;
        }
        pose = update_pose(pose, step);
    }
    pose
}

fn update_pose(pose: Pose, step: PoseVector) -> Pose {
    let turn = UnitQuaternion::from_scaled_axis(step.fixed_rows::<3>(0).into_owned());
    let translation = turn * pose.translation.vector + step.fixed_rows::<3>(3);
    Pose::from_parts(Translation3::from(translation), turn * pose.rotation)
}

// A small camera rotation about the optical center moves the point by omega × local.
fn camera_jacobian(local: Point3<f64>, pixel_jacobian: PixelJacobian) -> SMatrix<f64, 4, 6> {
    let mut jacobian = SMatrix::<f64, 4, 6>::zeros();
    jacobian
        .fixed_columns_mut::<3>(0)
        .copy_from(&(pixel_jacobian * -local.coords.cross_matrix()));
    jacobian
        .fixed_columns_mut::<3>(3)
        .copy_from(&pixel_jacobian);
    jacobian
}

struct Geometry<'a> {
    // Each index is in video frame order. The first observed camera fixes the world frame.
    pose_ids: Vec<Option<usize>>,
    observations: Vec<Vec<Observation>>,
    gyro: &'a [GyroEdge],
    pose_count: usize,
}

struct Estimate {
    camera_from_world: Vec<Option<Pose>>,
    points: Vec<Point3<f64>>,
    correction: PoseVector,
}

struct PointNormal {
    hessian: Matrix3<f64>,
    gradient: Vector3<f64>,
    cameras: Vec<CameraNormal>,
}

struct CameraNormal {
    id: usize,
    hessian: PoseMatrix,
    gradient: PoseVector,
    point_cross: CrossMatrix,
    calibration_cross: PoseMatrix,
}

impl CameraNormal {
    fn new(id: usize) -> Self {
        Self {
            id,
            hessian: PoseMatrix::zeros(),
            gradient: PoseVector::zeros(),
            point_cross: CrossMatrix::zeros(),
            calibration_cross: PoseMatrix::zeros(),
        }
    }
}

pub(super) fn adjust(
    calibration: &Calibration,
    poses: &mut [Option<Pose>],
    landmarks: &mut Vec<Landmark>,
    gyro: &[GyroEdge],
) -> Result<f64> {
    let movable: Vec<_> = poses
        .iter()
        .enumerate()
        .filter_map(|(i, pose)| pose.map(|_| i))
        .skip(1)
        .collect();
    if movable.is_empty() {
        return Ok(0.0);
    }
    let mut pose_ids = vec![None; poses.len()];
    for (id, &index) in movable.iter().enumerate() {
        pose_ids[index] = Some(id);
    }

    let mut estimate = Estimate {
        camera_from_world: poses.iter().map(|pose| pose.map(|p| p.inverse())).collect(),
        points: landmarks.iter().map(|landmark| landmark.world).collect(),
        correction: PoseVector::zeros(),
    };
    let mut geometry = Geometry {
        pose_ids,
        observations: sample_observations(landmarks),
        gyro,
        pose_count: movable.len(),
    };
    let mut needs_fit = true;
    for threshold in OUTLIER_THRESHOLDS {
        if needs_fit {
            needs_fit = geometry
                .optimize(
                    calibration,
                    &movable,
                    &mut estimate,
                    MAX_OUTLIER_PASS_ITERATIONS,
                )?
                .is_some();
        }
        let projection = Projection::new(calibration, estimate.correction);
        if reject_outliers(landmarks, &estimate, &projection, threshold) {
            geometry.observations = sample_observations(landmarks);
            needs_fit = true;
        }
    }
    if needs_fit
        && let Some(change) =
            geometry.optimize(calibration, &movable, &mut estimate, MAX_BUNDLE_ITERATIONS)?
    {
        eprintln!(
            "Bundle reached {MAX_BUNDLE_ITERATIONS} iterations with relative cost decrease {change:.2e}"
        );
    }
    for (out, pose) in poses.iter_mut().zip(estimate.camera_from_world) {
        *out = pose.map(|p| p.inverse());
    }
    for (landmark, point) in landmarks.iter_mut().zip(estimate.points) {
        landmark.world = point;
    }
    landmarks.retain(|landmark| !landmark.observations.is_empty());
    // With d = left_x - right_x, increasing the fitted right cx increases corrected d.
    Ok(STEREO_OFFSET_UNIT_PX * estimate.correction[4])
}

fn sample_observations(landmarks: &[Landmark]) -> Vec<Vec<Observation>> {
    // Bound the size of the sparse pose blocks for tracks visible in many frames.
    landmarks
        .iter()
        .enumerate()
        .map(|(id, landmark)| {
            let last = landmark.observations.len().saturating_sub(1);
            let stride = last.div_ceil(24).max(1);
            landmark
                .observations
                .iter()
                .enumerate()
                .filter_map(|(i, &observation)| {
                    (i == 0 || i == last || (i + id).is_multiple_of(stride)).then_some(observation)
                })
                .collect()
        })
        .collect()
}

fn reject_outliers(
    landmarks: &mut [Landmark],
    estimate: &Estimate,
    projection: &Projection,
    threshold: f64,
) -> bool {
    let filtered: Vec<Vec<_>> = landmarks
        .par_iter()
        .zip(&estimate.points)
        .map(|(landmark, &point)| {
            let mut observations: Vec<_> = landmark
                .observations
                .iter()
                .filter_map(|&observation| {
                    let local = estimate.camera_from_world[observation.frame].unwrap() * point;
                    if local.z < 0.01 {
                        return None;
                    }
                    let (error, _, _) = projection.reprojection(local, &observation);
                    let pixels = std::array::from_fn(|side| {
                        let pixel = observation.pixels[side]?;
                        let squared = error.fixed_rows::<2>(2 * side).norm_squared();
                        (squared <= threshold * observation.pixel_sigma[side].powi(2))
                            .then_some(pixel)
                    });
                    pixels.iter().any(Option::is_some).then_some(Observation {
                        pixels,
                        ..observation
                    })
                })
                .collect();
            if observations.len() < 2 {
                observations.clear();
            }
            observations
        })
        .collect();

    let mut supported = vec![false; estimate.camera_from_world.len()];
    for observation in filtered.iter().flatten() {
        supported[observation.frame] = true;
    }
    let mut removed = 0;
    for (landmark, kept) in landmarks.iter().zip(&filtered) {
        for observation in &landmark.observations {
            // Keep Huber weights on the full round if pruning would strand a camera.
            if !supported[observation.frame] {
                return false;
            }
            removed += observation.pixels.iter().flatten().count();
        }
        removed -= kept
            .iter()
            .flat_map(|obs| obs.pixels.iter().flatten())
            .count();
    }
    if removed == 0 {
        return false;
    }
    for (landmark, observations) in landmarks.iter_mut().zip(filtered) {
        landmark.observations = observations;
    }
    eprintln!("Bundle rejected {removed} image observations");
    true
}

impl Geometry<'_> {
    fn optimize(
        &self,
        calibration: &Calibration,
        movable: &[usize],
        estimate: &mut Estimate,
        max_iterations: usize,
    ) -> Result<Option<f64>> {
        let mut projection = Projection::new(calibration, estimate.correction);
        let mut cost = self.cost(estimate, &projection);
        let mut damping = 1e-4;
        let mut relative_decrease = 0.0;
        for _ in 0..max_iterations {
            let normals: Vec<_> = estimate
                .points
                .par_iter()
                .zip(&self.observations)
                .map(|(&point, observations)| {
                    self.landmark_normal(
                        &estimate.camera_from_world,
                        point,
                        observations,
                        &projection,
                    )
                })
                .collect();
            let mut accepted = false;
            for _ in 0..12 {
                let Some((pose_steps, point_steps)) = self.step(
                    &estimate.camera_from_world,
                    &normals,
                    estimate.correction,
                    damping,
                )?
                else {
                    damping *= 8.0;
                    continue;
                };
                let correction = estimate.correction + pose_steps[self.pose_count];
                if correction.iter().any(|value| !(-4.0..=4.0).contains(value)) {
                    damping *= 8.0;
                    continue;
                }
                let mut camera_from_world = estimate.camera_from_world.clone();
                for (&index, step) in movable.iter().zip(&pose_steps) {
                    camera_from_world[index] =
                        Some(update_pose(camera_from_world[index].unwrap(), *step));
                }
                let trial = Estimate {
                    camera_from_world,
                    points: estimate
                        .points
                        .iter()
                        .zip(point_steps)
                        .map(|(p, step)| p + step)
                        .collect(),
                    correction,
                };
                let trial_projection = Projection::new(calibration, correction);
                let trial_cost = self.cost(&trial, &trial_projection);
                if trial_cost < cost {
                    relative_decrease = (cost - trial_cost) / cost.max(1e-12);
                    *estimate = trial;
                    if relative_decrease <= BUNDLE_FTOL {
                        return Ok(None);
                    }
                    projection = trial_projection;
                    cost = trial_cost;
                    damping = (damping / 3.0).max(1e-12);
                    accepted = true;
                    break;
                }
                damping *= 8.0;
            }
            if !accepted {
                return Ok(None);
            }
        }
        Ok(Some(relative_decrease))
    }

    fn cost(&self, estimate: &Estimate, projection: &Projection) -> f64 {
        let visual: f64 = estimate
            .points
            .par_iter()
            .zip(&self.observations)
            .map(|(&point, observations)| {
                observations
                    .iter()
                    .map(|observation| {
                        let local = estimate.camera_from_world[observation.frame].unwrap() * point;
                        if local.z < 0.01 || !local.coords.iter().all(|x| x.is_finite()) {
                            return f64::INFINITY;
                        }
                        let (residual, _, _) = projection.reprojection(local, observation);
                        observation
                            .pixel_sigma
                            .iter()
                            .enumerate()
                            .map(|(side, sigma)| {
                                huber_cost(residual.fixed_rows::<2>(2 * side).norm() / sigma)
                            })
                            .sum::<f64>()
                    })
                    .sum::<f64>()
            })
            .sum();
        let gyro: f64 = self
            .gyro
            .iter()
            .filter_map(|edge| {
                let (_, error, _) = gyro_error(&estimate.camera_from_world, edge)?;
                Some(soft_l1_cost(error.norm_squared(), 1.0))
            })
            .sum();
        let prior: f64 = estimate
            .correction
            .iter()
            .zip(CALIBRATION_PRIORS)
            .map(|(value, weight)| 0.5 * weight * value.powi(2))
            .sum();
        visual + gyro + prior
    }

    fn landmark_normal(
        &self,
        poses: &[Option<Pose>],
        world: Point3<f64>,
        observations: &[Observation],
        projection: &Projection,
    ) -> PointNormal {
        let mut normal = PointNormal {
            hessian: Matrix3::zeros(),
            gradient: Vector3::zeros(),
            cameras: Vec::with_capacity(observations.len() + 1),
        };
        let mut calibration = CameraNormal::new(self.pose_count);
        for observation in observations {
            let pose = poses[observation.frame].unwrap();
            let local = pose * world;
            let (mut error, mut pixel_jacobian, mut calibration_jacobian) =
                projection.reprojection(local, observation);
            for (side, &sigma) in observation.pixel_sigma.iter().enumerate() {
                let row = 2 * side;
                let norm = error.fixed_rows::<2>(row).norm() / sigma;
                let weight = huber_weight(norm) / sigma;
                error.fixed_rows_mut::<2>(row).scale_mut(weight);
                pixel_jacobian.fixed_rows_mut::<2>(row).scale_mut(weight);
                calibration_jacobian
                    .fixed_rows_mut::<2>(row)
                    .scale_mut(weight);
            }

            let point_jacobian = pixel_jacobian * pose.rotation.to_rotation_matrix().matrix();
            normal.hessian += point_jacobian.transpose() * point_jacobian;
            normal.gradient += point_jacobian.transpose() * error;
            let cal_transpose = calibration_jacobian.transpose();
            calibration.hessian += cal_transpose * calibration_jacobian;
            calibration.gradient += cal_transpose * error;
            calibration.point_cross += cal_transpose * point_jacobian;
            if let Some(id) = self.pose_ids[observation.frame] {
                let camera_jacobian = camera_jacobian(local, pixel_jacobian);
                let transpose = camera_jacobian.transpose();
                normal.cameras.push(CameraNormal {
                    id,
                    hessian: transpose * camera_jacobian,
                    gradient: transpose * error,
                    point_cross: transpose * point_jacobian,
                    calibration_cross: cal_transpose * camera_jacobian,
                });
            }
        }
        if !observations.is_empty() {
            normal.cameras.push(calibration);
        }
        normal
    }

    fn step(
        &self,
        poses: &[Option<Pose>],
        normals: &[PointNormal],
        correction: PoseVector,
        damping: f64,
    ) -> Result<Option<BundleStep>> {
        let calibration_id = self.pose_count;
        let variable_count = self.pose_count + 1;
        let mut diagonal = vec![PoseMatrix::zeros(); variable_count];
        let mut rhs = vec![PoseVector::zeros(); variable_count];
        let mut blocks: HashMap<(usize, usize), PoseMatrix> = HashMap::new();
        let mut inverses = Vec::with_capacity(normals.len());
        let mut diagonal_before_elimination = vec![PoseVector::zeros(); variable_count];

        // Eliminate the landmark variables. Each landmark contributes only to the camera
        // blocks for its own observations, keeping the reduced system sparse.
        for normal in normals {
            let mut c = normal.hessian;
            for i in 0..3 {
                c[(i, i)] += damping * c[(i, i)].max(1.0);
            }
            let Some(inverse) = c.try_inverse() else {
                return Ok(None);
            };
            inverses.push(inverse);
            let point_rhs = inverse * normal.gradient;
            for (i, camera) in normal.cameras.iter().enumerate() {
                let id = camera.id;
                let cross = camera.point_cross;
                let eliminated = cross * inverse;
                diagonal_before_elimination[id] += camera.hessian.diagonal();
                diagonal[id] += camera.hessian - eliminated * cross.transpose();
                rhs[id] += cross * point_rhs - camera.gradient;
                if id != calibration_id {
                    *blocks
                        .entry((calibration_id, id))
                        .or_insert_with(PoseMatrix::zeros) += camera.calibration_cross;
                }
                for other in &normal.cameras[..i] {
                    *blocks
                        .entry((id, other.id))
                        .or_insert_with(PoseMatrix::zeros) -=
                        eliminated * other.point_cross.transpose();
                }
            }
        }
        for (i, weight) in CALIBRATION_PRIORS.into_iter().enumerate() {
            diagonal[calibration_id][(i, i)] += weight;
            diagonal_before_elimination[calibration_id][i] += weight;
            rhs[calibration_id][i] -= weight * correction[i];
        }
        self.add_gyro(
            poses,
            &mut diagonal,
            &mut rhs,
            &mut blocks,
            &mut diagonal_before_elimination,
        );
        for (block, original) in diagonal.iter_mut().zip(diagonal_before_elimination) {
            for i in 0..6 {
                block[(i, i)] += damping * original[i].max(1.0);
            }
        }

        let mut triplets = Vec::with_capacity(self.pose_count * 21 + blocks.len() * 36);
        for (i, block) in diagonal.iter().enumerate() {
            for column in 0..6 {
                for row in column..6 {
                    triplets.push(Triplet::new(
                        6 * i + row,
                        6 * i + column,
                        block[(row, column)],
                    ));
                }
            }
        }
        for ((i, j), block) in blocks {
            for column in 0..6 {
                for row in 0..6 {
                    triplets.push(Triplet::new(
                        6 * i + row,
                        6 * j + column,
                        block[(row, column)],
                    ));
                }
            }
        }
        let size = variable_count * 6;
        let matrix = SparseColMat::<usize, f64>::try_new_from_triplets(size, size, &triplets)
            .context("assembling the sparse bundle system")?;
        let Ok(cholesky) = matrix.sp_cholesky(Side::Lower) else {
            return Ok(None);
        };
        let pose_step = cholesky.solve(Col::from_fn(size, |row| rhs[row / 6][row % 6]));
        let camera_steps: Vec<_> = (0..variable_count)
            .map(|i| PoseVector::from_fn(|row, _| pose_step[6 * i + row]))
            .collect();
        let point_steps = normals
            .iter()
            .zip(inverses)
            .map(|(normal, inverse)| {
                let correction = normal
                    .cameras
                    .iter()
                    .map(|camera| camera.point_cross.transpose() * camera_steps[camera.id])
                    .sum::<Vector3<_>>();
                -inverse * (normal.gradient + correction)
            })
            .collect();
        Ok(Some((camera_steps, point_steps)))
    }

    fn add_gyro(
        &self,
        poses: &[Option<Pose>],
        diagonal: &mut [PoseMatrix],
        rhs: &mut [PoseVector],
        blocks: &mut HashMap<(usize, usize), PoseMatrix>,
        original: &mut [PoseVector],
    ) {
        for edge in self.gyro {
            let Some((relative, error, scale)) = gyro_error(poses, edge) else {
                continue;
            };
            let weight = soft_l1_weight(error.norm_squared(), 1.0);
            let first_jac = relative.to_rotation_matrix().into_inner() * (-scale * weight);
            let second_jac = Matrix3::identity() * (scale * weight);
            let [first, second] = [self.pose_ids[edge.first], self.pose_ids[edge.second]];
            for (id, jac) in [(first, first_jac), (second, second_jac)] {
                if let Some(id) = id {
                    let hessian = jac.transpose() * jac;
                    diagonal[id]
                        .fixed_view_mut::<3, 3>(0, 0)
                        .add_assign(hessian);
                    original[id]
                        .fixed_rows_mut::<3>(0)
                        .add_assign(hessian.diagonal());
                    rhs[id]
                        .fixed_rows_mut::<3>(0)
                        .add_assign(-jac.transpose() * (error * weight));
                }
            }
            if let (Some(first), Some(second)) = (first, second) {
                blocks
                    .entry((second, first))
                    .or_insert_with(PoseMatrix::zeros)
                    .fixed_view_mut::<3, 3>(0, 0)
                    .add_assign(second_jac.transpose() * first_jac);
            }
        }
    }
}

fn huber_cost(norm: f64) -> f64 {
    if norm <= HUBER_DELTA {
        0.5 * norm * norm
    } else {
        HUBER_DELTA * (norm - 0.5 * HUBER_DELTA)
    }
}

fn huber_weight(norm: f64) -> f64 {
    (HUBER_DELTA / norm.max(HUBER_DELTA)).sqrt()
}

fn soft_l1_cost(squared: f64, scale: f64) -> f64 {
    scale * scale * ((1.0 + squared / (scale * scale)).sqrt() - 1.0)
}

fn soft_l1_weight(squared: f64, scale: f64) -> f64 {
    (1.0 + squared / (scale * scale)).sqrt().sqrt().recip()
}

fn gyro_error(
    poses: &[Option<Pose>],
    edge: &GyroEdge,
) -> Option<(UnitQuaternion<f64>, Vector3<f64>, f64)> {
    let relative = poses[edge.second]?.rotation * poses[edge.first]?.rotation.inverse();
    // Integrated white rate noise grows with the square root of the elapsed time.
    let scale = GYRO_WEIGHT * (GYRO_REFERENCE_MS / edge.duration_ms).sqrt();
    Some((
        relative,
        (relative * edge.turn).scaled_axis() * scale,
        scale,
    ))
}

#[cfg(test)]
mod tests {
    use opencv::core::Point2f;

    use super::*;

    #[test]
    fn fits_disparity_bias_and_rejects_an_outlier_from_one_camera() -> Result<()> {
        let camera = serde_json::json!({
            "fx": 400.0, "fy": 400.0, "cx": 320.0, "cy": 240.0,
            "width": 640, "height": 480,
        });
        let calibration = serde_json::from_value(serde_json::json!({
            "left": camera, "right": camera, "baseline_m": 0.05,
        }))?;
        let bias_px = 0.26;
        let true_poses: Vec<_> = (0..8)
            .map(|i| {
                let t = f64::from(i) / 7.0;
                Pose::from_parts(
                    Translation3::new(0.32 * t, 0.11 * t * t, 0.22 * t),
                    UnitQuaternion::from_euler_angles(0.21 * t * t, -0.28 * t, 0.13 * t),
                )
            })
            .collect();
        let mut poses = true_poses.iter().copied().map(Some).collect::<Vec<_>>();
        let mut landmarks: Vec<_> = (0..320)
            .map(|id| {
                let world = Point3::new(
                    f64::from(id % 17) * 0.06 - 0.35,
                    f64::from(id % 13) * 0.05 - 0.30,
                    0.85 + f64::from(id % 19) * 0.10,
                );
                let observations = true_poses
                    .iter()
                    .enumerate()
                    .map(|(frame, pose)| {
                        let local = pose.inverse() * world;
                        let mut pixels = std::array::from_fn(|side| {
                            let side = side as f64;
                            let x = local.x - side * 0.05;
                            Some(Point2f::new(
                                (400.0 * x / local.z + 320.0 + side * bias_px) as f32,
                                (400.0 * local.y / local.z + 240.0) as f32,
                            ))
                        });
                        if id == 0 && frame == 3 {
                            pixels[1].as_mut().unwrap().y += 12.0;
                        }
                        Observation {
                            frame,
                            pixels,
                            pixel_sigma: [1.0; 2],
                        }
                    })
                    .collect();
                Landmark {
                    world,
                    gray: 0,
                    observations,
                }
            })
            .collect();

        let fitted = adjust(&calibration, &mut poses, &mut landmarks, &[])?;
        assert!((fitted - bias_px).abs() < 0.04, "estimated {fitted} px");
        assert_eq!(landmarks.len(), 320);
        let observation = landmarks[0].observations[3];
        assert_eq!(observation.frame, 3);
        assert!(observation.pixels[0].is_some());
        assert!(observation.pixels[1].is_none());
        assert!(landmarks[1..].iter().all(|point| {
            point
                .observations
                .iter()
                .all(|obs| obs.pixels.iter().all(Option::is_some))
        }));
        Ok(())
    }
}
