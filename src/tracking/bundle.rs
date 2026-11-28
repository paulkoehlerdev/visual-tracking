//! Refine all camera poses and stereo landmarks against their observed pixels.
use std::{collections::HashMap, ops::AddAssign};

use anyhow::{Context, Result};
use faer::{
    Col, Side,
    linalg::solvers::Solve,
    sparse::{
        SparseColMat, Triplet,
        linalg::solvers::{Llt, SymbolicLlt},
    },
};
use nalgebra::{Matrix3, Point3, SMatrix, SVector, Translation3, UnitQuaternion, Vector3};
use rayon::prelude::*;

use super::{Calibration, Landmark, Observation, Pose, gyro::GyroEdge};

type PoseVector = SVector<f64, 6>;
type PoseMatrix = SMatrix<f64, 6, 6>;
type CalibrationVector = SVector<f64, 8>;
type CalibrationMatrix = SMatrix<f64, 8, 8>;
type CalibrationPoseCross = SMatrix<f64, 8, 6>;
type PixelVector = SVector<f64, 4>;
type PixelJacobian = SMatrix<f64, 4, 3>;
type CalibrationJacobian = SMatrix<f64, 4, 8>;

const REGISTRATION_PIXEL_SCALE: f64 = 1.7;
const HUBER_DELTA: f64 = 1.7;
// Stop each fit when an accepted step reduces the objective by at most 0.01%.
const BUNDLE_FTOL: f64 = 10e-5;
const MAX_OUTLIER_PASS_ITERATIONS: usize = 30;
const MAX_BUNDLE_ITERATIONS: usize = 80;
// The 99.9% and 99% chi-square quantiles for a two-coordinate image measurement.
const OUTLIER_THRESHOLDS: [f64; 2] = [13.8155, 9.2103];
const GYRO_WEIGHT: f64 = 825.0;
// Up to this many movable poses, solve the reduced camera system as a dense matrix.
const DENSE_POSE_LIMIT: usize = 1000;
const GYRO_REFERENCE_MS: f64 = 1000.0 / 30.0;
const STEREO_OFFSET_UNIT_PX: f64 = 0.75;
const RADIAL_K1_UNIT: f64 = 0.001;
// Shared focal lengths and centers, right camera x/y offsets, left and right k1.
// Give the horizontal offset a weaker prior so the images can resolve a subpixel bias.
const CALIBRATION_PRIORS_DEFAULT: [f64; 8] = [30.0, 30.0, 30.0, 30.0, 2.0, 30.0, 30.0, 30.0];
fn calibration_priors() -> [f64; 8] {
    static PRIORS: std::sync::OnceLock<[f64; 8]> = std::sync::OnceLock::new();
    *PRIORS.get_or_init(|| {
        let mut priors = CALIBRATION_PRIORS_DEFAULT;
        if let Ok(v) = std::env::var("VT_PRIORS") {
            for (p, x) in priors.iter_mut().zip(v.split(',')) {
                if let Ok(x) = x.parse() { *p = x; }
            }
        }
        priors
    })
}

#[derive(Default)]
pub(super) struct BundleCalibration {
    pub disparity_offset_px: f64,
    pub radial_k1: [f64; 2],
}

struct Projection {
    intrinsics: [[f64; 4]; 2],
    baseline: f64,
    radial_k1: [f64; 2],
    radial_unit: f64,
}

impl Projection {
    fn new(
        calibration: &Calibration,
        correction: CalibrationVector,
        refine_radial_distortion: bool,
    ) -> Self {
        let [sx, sy, cx, cy, dx, dy, left_k1, right_k1]: [f64; 8] = correction.into();
        let radial_unit = if refine_radial_distortion {
            RADIAL_K1_UNIT
        } else {
            0.0
        };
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
            radial_k1: [left_k1 * radial_unit, right_k1 * radial_unit],
            radial_unit,
        };
        model.intrinsics[1][2] += STEREO_OFFSET_UNIT_PX * dx;
        model.intrinsics[1][3] += STEREO_OFFSET_UNIT_PX * dy;
        model
    }

    #[inline]
    fn reprojection<const JACOBIANS: bool>(
        &self,
        point: Point3<f64>,
        observation: &Observation,
    ) -> (PixelVector, PixelJacobian, CalibrationJacobian) {
        let right = point - Vector3::x() * self.baseline;
        let mut error = PixelVector::zeros();
        let mut point_jacobian = PixelJacobian::zeros();
        let mut calibration_jacobian = CalibrationJacobian::zeros();

        for (side, (p, [fx, fy, cx, cy])) in
            [point, right].into_iter().zip(self.intrinsics).enumerate()
        {
            let Some(pixel) = observation.pixels[side] else {
                continue;
            };
            let row = 2 * side;
            let inverse_depth = 1.0 / p.z;
            let x = p.x * inverse_depth;
            let y = p.y * inverse_depth;
            let k1 = self.radial_k1[side];
            let (r2, radial) = if self.radial_unit != 0.0 {
                let r2 = x * x + y * y;
                (r2, 1.0 + k1 * r2)
            } else {
                (0.0, 1.0)
            };
            let u = fx * x * radial;
            let v = fy * y * radial;
            error[row] = u + cx - f64::from(pixel.x);
            error[row + 1] = v + cy - f64::from(pixel.y);
            if !JACOBIANS {
                continue;
            }

            if self.radial_unit == 0.0 {
                point_jacobian[(row, 0)] = fx * inverse_depth;
                point_jacobian[(row + 1, 1)] = fy * inverse_depth;
                point_jacobian[(row, 2)] = -u * inverse_depth;
                point_jacobian[(row + 1, 2)] = -v * inverse_depth;
            } else {
                let d_uv_dx = [fx * (radial + 2.0 * k1 * x * x), fy * (2.0 * k1 * x * y)];
                let d_uv_dy = [fx * (2.0 * k1 * x * y), fy * (radial + 2.0 * k1 * y * y)];
                for axis in 0..2 {
                    point_jacobian[(row + axis, 0)] = d_uv_dx[axis] * inverse_depth;
                    point_jacobian[(row + axis, 1)] = d_uv_dy[axis] * inverse_depth;
                    point_jacobian[(row + axis, 2)] =
                        -(x * d_uv_dx[axis] + y * d_uv_dy[axis]) * inverse_depth;
                }
                calibration_jacobian[(row, 6 + side)] = self.radial_unit * fx * x * r2;
                calibration_jacobian[(row + 1, 6 + side)] = self.radial_unit * fy * y * r2;
            }
            calibration_jacobian[(row, 0)] = 0.01 * u;
            calibration_jacobian[(row + 1, 1)] = 0.01 * v;
            calibration_jacobian[(row, 2)] = 2.0;
            calibration_jacobian[(row + 1, 3)] = 2.0;
        }
        if JACOBIANS && observation.pixels[1].is_some() {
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
    let projection = Projection::new(calibration, CalibrationVector::zeros(), false);
    for _ in 0..4 {
        let mut hessian = PoseMatrix::identity() * 1e-4;
        let mut gradient = PoseVector::zeros();
        for (point, observation) in observations {
            let local = pose * point;
            if local.z < 0.02 {
                continue;
            }
            let (error, derivative, _) = projection.reprojection::<true>(local, observation);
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
    refine_radial_distortion: bool,
}

struct Estimate {
    camera_from_world: Vec<Option<Pose>>,
    points: Vec<Point3<f64>>,
    correction: CalibrationVector,
}

struct BundleStep {
    poses: Vec<PoseVector>,
    points: Vec<Vector3<f64>>,
    correction: CalibrationVector,
}

struct PointNormal {
    hessian: Matrix3<f64>,
    gradient: Vector3<f64>,
    cameras: Vec<CameraNormal>,
    calibration: VariableNormal<8>,
}

struct CameraNormal {
    id: usize,
    normal: VariableNormal<6>,
    calibration_cross: CalibrationPoseCross,
}

struct VariableNormal<const N: usize> {
    hessian: SMatrix<f64, N, N>,
    gradient: SVector<f64, N>,
    point_cross: SMatrix<f64, N, 3>,
}

impl<const N: usize> Default for VariableNormal<N> {
    fn default() -> Self {
        Self {
            hessian: SMatrix::zeros(),
            gradient: SVector::zeros(),
            point_cross: SMatrix::zeros(),
        }
    }
}

pub(super) fn adjust(
    calibration: &Calibration,
    poses: &mut [Option<Pose>],
    landmarks: &mut Vec<Landmark>,
    gyro: &[GyroEdge],
    refine_radial_distortion: bool,
) -> Result<BundleCalibration> {
    // Let the sparse Cholesky use every core; its dense supernodes dominate each solve.
    faer::set_global_parallelism(faer::Par::rayon(0));
    let Some(estimate) = fit(
        calibration,
        poses,
        landmarks,
        gyro,
        refine_radial_distortion,
    )?
    else {
        return Ok(BundleCalibration::default());
    };
    for (out, pose) in poses.iter_mut().zip(estimate.camera_from_world) {
        *out = pose.map(|p| p.inverse());
    }
    for (landmark, point) in landmarks.iter_mut().zip(estimate.points) {
        landmark.world = point;
    }
    landmarks.retain(|landmark| !landmark.observations.is_empty());
    Ok(BundleCalibration {
        // With d = left_x - right_x, increasing the fitted right cx increases corrected d.
        disparity_offset_px: STEREO_OFFSET_UNIT_PX * estimate.correction[4],
        radial_k1: std::array::from_fn(|side| RADIAL_K1_UNIT * estimate.correction[6 + side]),
    })
}

fn fit(
    calibration: &Calibration,
    poses: &[Option<Pose>],
    landmarks: &mut [Landmark],
    gyro: &[GyroEdge],
    refine_radial_distortion: bool,
) -> Result<Option<Estimate>> {
    let movable: Vec<_> = poses
        .iter()
        .enumerate()
        .filter_map(|(i, pose)| pose.map(|_| i))
        .skip(1)
        .collect();
    if movable.is_empty() {
        return Ok(None);
    }
    let mut pose_ids = vec![None; poses.len()];
    for (id, &index) in movable.iter().enumerate() {
        pose_ids[index] = Some(id);
    }

    let mut estimate = Estimate {
        camera_from_world: poses.iter().map(|pose| pose.map(|p| p.inverse())).collect(),
        points: landmarks.iter().map(|landmark| landmark.world).collect(),
        correction: CalibrationVector::zeros(),
    };
    let mut geometry = Geometry {
        pose_ids,
        observations: sample_observations(landmarks),
        gyro,
        pose_count: movable.len(),
        refine_radial_distortion,
    };
    let mut needs_fit = true;
    let mut thresholds = OUTLIER_THRESHOLDS.to_vec();
    if let Some(extra) = std::env::var("VT_OUT3").ok().and_then(|v| v.parse().ok()) {
        thresholds.push(extra);
    }
    for threshold in thresholds {
        if needs_fit {
            needs_fit = geometry
                .optimize(
                    calibration,
                    &movable,
                    &mut estimate,
                    if std::env::var("VT_BA_TIGHT").is_ok() { 60 } else { MAX_OUTLIER_PASS_ITERATIONS },
                )?
                .is_some();
        }
        let projection =
            Projection::new(calibration, estimate.correction, refine_radial_distortion);
        if reject_outliers(landmarks, &estimate, &projection, threshold) {
            geometry.observations = sample_observations(landmarks);
            needs_fit = true;
        }
    }
    if std::env::var("VT_BA_FINAL_ALL").is_ok() {
        geometry.observations = landmarks.iter().map(|l| l.observations.clone()).collect();
        needs_fit = true;
    }
    if needs_fit
        && let Some(change) =
            geometry.optimize(calibration, &movable, &mut estimate, if std::env::var("VT_BA_TIGHT").is_ok() { 200 } else { MAX_BUNDLE_ITERATIONS })?
    {
        eprintln!(
            "Bundle reached {MAX_BUNDLE_ITERATIONS} iterations with relative cost decrease {change:.2e}"
        );
    }
    if std::env::var("VT_BA_STATS").is_ok() {
        let projection = Projection::new(calibration, estimate.correction, refine_radial_distortion);
        let mut sums = [[0.0f64; 2]; 2];
        let mut buckets = [[0usize; 4]; 2];
        for (landmark, &point) in landmarks.iter().zip(&estimate.points) {
            for observation in &landmark.observations {
                let local = estimate.camera_from_world[observation.frame].unwrap() * point;
                if local.z < 0.01 { continue; }
                let (error, _, _) = projection.reprojection::<false>(local, observation);
                for side in 0..2 {
                    if observation.pixels[side].is_none() { continue; }
                    let e2 = error.fixed_rows::<2>(2 * side).norm_squared();
                    sums[side][0] += e2; sums[side][1] += 1.0;
                    let b = if e2.sqrt() < 0.25 { 0 } else if e2.sqrt() < 0.5 { 1 } else if e2.sqrt() < 1.0 { 2 } else { 3 };
                    buckets[side][b] += 1;
                }
            }
        }
        for side in 0..2 {
            eprintln!("BA residual side {side}: rms {:.3} px over {} obs, <0.25/<0.5/<1/>=1: {:?}", (sums[side][0] / sums[side][1]).sqrt(), sums[side][1], buckets[side]);
        }
    }
    Ok(Some(estimate))
}

fn sample_observations(landmarks: &[Landmark]) -> Vec<Vec<Observation>> {
    // Bound the size of the sparse pose blocks for tracks visible in many frames.
    landmarks
        .iter()
        .enumerate()
        .map(|(id, landmark)| {
            let last = landmark.observations.len().saturating_sub(1);
            let stride = std::env::var("VT_BA_CAP").ok().and_then(|v| v.parse::<usize>().ok()).map_or(1, |cap| last.div_ceil(cap).max(1));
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
                    let (error, _, _) = projection.reprojection::<false>(local, &observation);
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

#[derive(Default)]
struct BundleFactorization {
    col_ptr: Vec<usize>,
    row_idx: Vec<usize>,
    symbolic: Option<SymbolicLlt<usize>>,
}

impl BundleFactorization {
    fn factor(&mut self, matrix: &SparseColMat<usize, f64>) -> Option<Llt<usize, f64>> {
        let pattern = matrix.symbolic();
        let symbolic = if let Some(symbolic) = &self.symbolic
            && self.col_ptr == pattern.col_ptr()
            && self.row_idx == pattern.row_idx()
        {
            symbolic.clone()
        } else {
            // Reanalyze if cleaning observations or dropping invalid projections changes the pattern.
            let symbolic = SymbolicLlt::try_new(pattern, Side::Lower).ok()?;
            self.col_ptr.clear();
            self.col_ptr.extend_from_slice(pattern.col_ptr());
            self.row_idx.clear();
            self.row_idx.extend_from_slice(pattern.row_idx());
            self.symbolic = Some(symbolic.clone());
            symbolic
        };
        Llt::try_new_with_symbolic(symbolic, matrix.as_ref(), Side::Lower).ok()
    }
}

impl Geometry<'_> {
    fn optimize(
        &self,
        calibration: &Calibration,
        movable: &[usize],
        estimate: &mut Estimate,
        max_iterations: usize,
    ) -> Result<Option<f64>> {
        let mut projection = Projection::new(
            calibration,
            estimate.correction,
            self.refine_radial_distortion,
        );
        let mut cost = self.cost(estimate, &projection);
        let mut damping = 1e-4;
        let mut relative_decrease = 0.0;
        let mut factorization = BundleFactorization::default();
        for _ in 0..max_iterations {
            let rotations: Vec<_> = estimate
                .camera_from_world
                .iter()
                .map(|pose| pose.map(|p| p.rotation.to_rotation_matrix().into_inner()))
                .collect();
            let normals: Vec<_> = estimate
                .points
                .par_iter()
                .zip(&self.observations)
                .map(|(&point, observations)| {
                    self.landmark_normal(
                        &estimate.camera_from_world,
                        &rotations,
                        point,
                        observations,
                        &projection,
                    )
                })
                .collect();
            let mut accepted = false;
            for _ in 0..12 {
                let Some(step) = self.step(
                    &estimate.camera_from_world,
                    &normals,
                    estimate.correction,
                    damping,
                    &mut factorization,
                )?
                else {
                    damping *= 8.0;
                    continue;
                };
                let correction = estimate.correction + step.correction;
                if correction.iter().any(|value| !(-4.0..=4.0).contains(value)) {
                    damping *= 8.0;
                    continue;
                }
                let mut camera_from_world = estimate.camera_from_world.clone();
                for (&index, step) in movable.iter().zip(step.poses) {
                    camera_from_world[index] =
                        Some(update_pose(camera_from_world[index].unwrap(), step));
                }
                let trial = Estimate {
                    camera_from_world,
                    points: estimate
                        .points
                        .iter()
                        .zip(step.points)
                        .map(|(p, step)| p + step)
                        .collect(),
                    correction,
                };
                let trial_projection =
                    Projection::new(calibration, correction, self.refine_radial_distortion);
                let trial_cost = self.cost(&trial, &trial_projection);
                if trial_cost < cost {
                    relative_decrease = (cost - trial_cost) / cost.max(1e-12);
                    *estimate = trial;
                    if relative_decrease <= if std::env::var("VT_BA_TIGHT").is_ok() { 1e-10 } else { BUNDLE_FTOL } {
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
                        let (residual, _, _) = projection.reprojection::<false>(local, observation);
                        observation
                            .pixel_sigma
                            .iter()
                            .enumerate()
                            .map(|(side, sigma)| {
                                huber_cost(
                                    residual.fixed_rows::<2>(2 * side).norm_squared()
                                        / sigma.powi(2),
                                )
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
            .zip(calibration_priors())
            .map(|(value, weight)| 0.5 * weight * value.powi(2))
            .sum();
        visual + gyro + prior
    }

    fn landmark_normal(
        &self,
        poses: &[Option<Pose>],
        rotations: &[Option<Matrix3<f64>>],
        world: Point3<f64>,
        observations: &[Observation],
        projection: &Projection,
    ) -> PointNormal {
        let mut normal = PointNormal {
            hessian: Matrix3::zeros(),
            gradient: Vector3::zeros(),
            cameras: Vec::with_capacity(observations.len()),
            calibration: VariableNormal::default(),
        };
        for observation in observations {
            let pose = poses[observation.frame].unwrap();
            let local = pose * world;
            let (mut error, mut pixel_jacobian, mut calibration_jacobian) =
                projection.reprojection::<true>(local, observation);
            for (side, &sigma) in observation.pixel_sigma.iter().enumerate() {
                let row = 2 * side;
                let squared = error.fixed_rows::<2>(row).norm_squared() / sigma.powi(2);
                let weight = huber_weight(squared) / sigma;
                error.fixed_rows_mut::<2>(row).scale_mut(weight);
                pixel_jacobian.fixed_rows_mut::<2>(row).scale_mut(weight);
                calibration_jacobian
                    .fixed_rows_mut::<2>(row)
                    .scale_mut(weight);
            }

            let point_jacobian = pixel_jacobian * rotations[observation.frame].as_ref().unwrap();
            normal.hessian += point_jacobian.transpose() * point_jacobian;
            normal.gradient += point_jacobian.transpose() * error;
            let cal_transpose = calibration_jacobian.transpose();
            normal.calibration.hessian += cal_transpose * calibration_jacobian;
            normal.calibration.gradient += cal_transpose * error;
            normal.calibration.point_cross += cal_transpose * point_jacobian;
            if let Some(id) = self.pose_ids[observation.frame] {
                let camera_jacobian = camera_jacobian(local, pixel_jacobian);
                let transpose = camera_jacobian.transpose();
                normal.cameras.push(CameraNormal {
                    id,
                    normal: VariableNormal {
                        hessian: transpose * camera_jacobian,
                        gradient: transpose * error,
                        point_cross: transpose * point_jacobian,
                    },
                    calibration_cross: cal_transpose * camera_jacobian,
                });
            }
        }
        normal
    }

    fn step(
        &self,
        poses: &[Option<Pose>],
        normals: &[PointNormal],
        correction: CalibrationVector,
        damping: f64,
        factorization: &mut BundleFactorization,
    ) -> Result<Option<BundleStep>> {
        // Recordings of a few hundred frames give a small, nearly full reduced camera system.
        // Assembling it densely in parallel avoids hashing every camera pair of long tracks.
        let dense = self.pose_count <= DENSE_POSE_LIMIT
            && normals
                .iter()
                .all(|normal| normal.cameras.windows(2).all(|pair| pair[0].id < pair[1].id));
        let mut eliminated_by_landmark = Vec::with_capacity(if dense { normals.len() } else { 0 });
        let mut diagonal = vec![PoseMatrix::zeros(); self.pose_count];
        let mut rhs = vec![PoseVector::zeros(); self.pose_count];
        let mut blocks: HashMap<(usize, usize), PoseMatrix> = HashMap::new();
        let mut inverses = Vec::with_capacity(normals.len());
        let mut diagonal_before_elimination = vec![PoseVector::zeros(); self.pose_count];
        let mut calibration_diagonal = CalibrationMatrix::zeros();
        let mut calibration_rhs = CalibrationVector::zeros();
        let mut calibration_before_elimination = CalibrationVector::zeros();
        let mut calibration_blocks = vec![CalibrationPoseCross::zeros(); self.pose_count];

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
            let calibration = &normal.calibration;
            let calibration_eliminated = calibration.point_cross * inverse;
            calibration_before_elimination += calibration.hessian.diagonal();
            calibration_diagonal +=
                calibration.hessian - calibration_eliminated * calibration.point_cross.transpose();
            calibration_rhs += calibration.point_cross * point_rhs - calibration.gradient;
            let mut eliminated_cameras = Vec::with_capacity(if dense { normal.cameras.len() } else { 0 });
            for (i, camera) in normal.cameras.iter().enumerate() {
                let id = camera.id;
                let cross = camera.normal.point_cross;
                let eliminated = cross * inverse;
                diagonal_before_elimination[id] += camera.normal.hessian.diagonal();
                diagonal[id] += camera.normal.hessian - eliminated * cross.transpose();
                rhs[id] += cross * point_rhs - camera.normal.gradient;
                calibration_blocks[id] +=
                    camera.calibration_cross - calibration_eliminated * cross.transpose();
                if dense {
                    eliminated_cameras.push(eliminated);
                    continue;
                }
                for other in &normal.cameras[..i] {
                    *blocks
                        .entry((id, other.id))
                        .or_insert_with(PoseMatrix::zeros) -=
                        eliminated * other.normal.point_cross.transpose();
                }
            }
            if dense {
                eliminated_by_landmark.push(eliminated_cameras);
            }
        }
        for (i, weight) in calibration_priors().into_iter().enumerate() {
            calibration_diagonal[(i, i)] +=
                weight + damping * (calibration_before_elimination[i] + weight).max(1.0);
            calibration_rhs[i] -= weight * correction[i];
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

        let calibration_offset = self.pose_count * 6;
        let size = calibration_offset + 8;
        let rhs = Col::from_fn(size, |row| {
            if row < calibration_offset {
                rhs[row / 6][row % 6]
            } else {
                calibration_rhs[row - calibration_offset]
            }
        });
        let step = if dense {
            let mut matrix = vec![0.0; size * size];
            add_landmark_blocks(&mut matrix, size, calibration_offset, normals, &eliminated_by_landmark);
            let mut add = |row: usize, column: usize, value: f64| {
                // Only the lower triangle is read by the factorization.
                let (row, column) = if row >= column { (row, column) } else { (column, row) };
                matrix[column * size + row] += value;
            };
            for (i, block) in diagonal.iter().enumerate() {
                for column in 0..6 {
                    for row in column..6 {
                        add(6 * i + row, 6 * i + column, block[(row, column)]);
                    }
                }
            }
            for (&(i, j), block) in &blocks {
                for column in 0..6 {
                    for row in 0..6 {
                        add(6 * i + row, 6 * j + column, block[(row, column)]);
                    }
                }
            }
            for column in 0..8 {
                for row in column..8 {
                    add(
                        calibration_offset + row,
                        calibration_offset + column,
                        calibration_diagonal[(row, column)],
                    );
                }
            }
            for (id, block) in calibration_blocks.iter().enumerate() {
                for column in 0..6 {
                    for row in 0..8 {
                        add(calibration_offset + row, 6 * id + column, block[(row, column)]);
                    }
                }
            }
            let Ok(cholesky) = faer::MatRef::from_column_major_slice(&matrix, size, size).llt(Side::Lower)
            else {
                return Ok(None);
            };
            cholesky.solve(rhs)
        } else {
            self.sparse_solve(
                size,
                calibration_offset,
                &diagonal,
                blocks,
                &calibration_diagonal,
                &calibration_blocks,
                factorization,
                rhs,
            )?
            .map_or_else(|| Col::zeros(0), |step| step)
        };
        if step.nrows() != size {
            return Ok(None);
        }
        let correction = CalibrationVector::from_fn(|row, _| step[calibration_offset + row]);
        let pose_steps: Vec<_> = (0..self.pose_count)
            .map(|i| PoseVector::from_fn(|row, _| step[6 * i + row]))
            .collect();
        let point_steps = normals
            .iter()
            .zip(inverses)
            .map(|(normal, inverse)| {
                let pose_contribution = normal
                    .cameras
                    .iter()
                    .map(|camera| camera.normal.point_cross.transpose() * pose_steps[camera.id])
                    .sum::<Vector3<_>>();
                let calibration_contribution =
                    normal.calibration.point_cross.transpose() * correction;
                -inverse * (normal.gradient + pose_contribution + calibration_contribution)
            })
            .collect();
        Ok(Some(BundleStep {
            poses: pose_steps,
            points: point_steps,
            correction,
        }))
    }

    #[allow(clippy::too_many_arguments)]
    fn sparse_solve(
        &self,
        size: usize,
        calibration_offset: usize,
        diagonal: &[PoseMatrix],
        blocks: HashMap<(usize, usize), PoseMatrix>,
        calibration_diagonal: &CalibrationMatrix,
        calibration_blocks: &[CalibrationPoseCross],
        factorization: &mut BundleFactorization,
        rhs: Col<f64>,
    ) -> Result<Option<Col<f64>>> {
        let mut triplets = Vec::with_capacity(self.pose_count * (21 + 48) + blocks.len() * 36 + 36);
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
        for column in 0..8 {
            for row in column..8 {
                triplets.push(Triplet::new(
                    calibration_offset + row,
                    calibration_offset + column,
                    calibration_diagonal[(row, column)],
                ));
            }
        }
        for (id, block) in calibration_blocks.iter().enumerate() {
            for column in 0..6 {
                for row in 0..8 {
                    triplets.push(Triplet::new(
                        calibration_offset + row,
                        6 * id + column,
                        block[(row, column)],
                    ));
                }
            }
        }
        let matrix = SparseColMat::<usize, f64>::try_new_from_triplets(size, size, &triplets)
            .context("assembling the sparse bundle system")?;
        let Some(cholesky) = factorization.factor(&matrix) else {
            return Ok(None);
        };
        Ok(Some(cholesky.solve(rhs)))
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

/// Subtract every landmark's camera-pair coupling from the dense reduced system.
/// Column bands own disjoint storage, so they are filled in parallel without locks.
fn add_landmark_blocks(
    matrix: &mut [f64],
    size: usize,
    calibration_offset: usize,
    normals: &[PointNormal],
    eliminated_by_landmark: &[Vec<SMatrix<f64, 6, 3>>],
) {
    const BAND_POSES: usize = 4;
    matrix[..calibration_offset * size]
        .par_chunks_mut(6 * BAND_POSES * size)
        .enumerate()
        .for_each(|(band, columns)| {
            let first = band * BAND_POSES;
            let end = first + columns.len() / (6 * size);
            for (normal, eliminated) in normals.iter().zip(eliminated_by_landmark) {
                let cameras = &normal.cameras;
                let start = cameras.partition_point(|camera| camera.id < first);
                let stop = cameras.partition_point(|camera| camera.id < end);
                for j in start..stop {
                    let cross = cameras[j].normal.point_cross.transpose();
                    let column = 6 * (cameras[j].id - first);
                    for i in j + 1..cameras.len() {
                        let block = eliminated[i] * cross;
                        let row = 6 * cameras[i].id;
                        for c in 0..6 {
                            let target = &mut columns[(column + c) * size + row..][..6];
                            for (r, value) in target.iter_mut().enumerate() {
                                *value -= block[(r, c)];
                            }
                        }
                    }
                }
            }
        });
}

fn huber_delta() -> f64 {
    static DELTA: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *DELTA.get_or_init(|| std::env::var("VT_HUBER").ok().and_then(|v| v.parse().ok()).unwrap_or(HUBER_DELTA))
}

fn huber_cost(squared: f64) -> f64 {
    let delta = huber_delta();
    if squared <= delta * delta {
        0.5 * squared
    } else {
        delta * (squared.sqrt() - 0.5 * delta)
    }
}

fn huber_weight(squared: f64) -> f64 {
    let delta = huber_delta();
    if squared <= delta * delta {
        1.0
    } else {
        (delta / squared.sqrt()).sqrt()
    }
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
    let scale = std::env::var("VT_GYRO_W").ok().and_then(|v| v.parse().ok()).unwrap_or(GYRO_WEIGHT) * (GYRO_REFERENCE_MS / edge.duration_ms).sqrt();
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

    fn test_calibration() -> Result<Calibration> {
        let camera = serde_json::json!({
            "fx": 400.0, "fy": 400.0, "cx": 320.0, "cy": 240.0,
            "width": 640, "height": 480,
        });
        Ok(serde_json::from_value(serde_json::json!({
            "left": camera, "right": camera, "baseline_m": 0.05,
        }))?)
    }

    #[test]
    fn fits_disparity_bias_and_rejects_an_outlier_from_one_camera() -> Result<()> {
        let calibration = test_calibration()?;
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
                            gray: [128; 2],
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

        let fitted = adjust(&calibration, &mut poses, &mut landmarks, &[], false)?;
        assert_eq!(fitted.radial_k1, [0.0; 2]);
        let disparity = fitted.disparity_offset_px;
        assert!(
            (disparity - bias_px).abs() < 0.04,
            "estimated {disparity} px"
        );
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

    #[test]
    fn radial_projection_jacobians_match_finite_differences() -> Result<()> {
        let calibration = test_calibration()?;
        let correction =
            CalibrationVector::from_row_slice(&[0.6, -0.4, 0.2, -0.3, 0.4, -0.5, -1.0, 2.0]);
        let point = Point3::new(0.8, -0.5, 1.3);
        let observation = Observation {
            frame: 0,
            pixels: [
                Some(Point2f::new(565.0, 86.0)),
                Some(Point2f::new(553.0, 87.0)),
            ],
            pixel_sigma: [1.0; 2],
            gray: [128; 2],
        };
        let projection = Projection::new(&calibration, correction, true);
        let (_, point_jacobian, calibration_jacobian) =
            projection.reprojection::<true>(point, &observation);
        let epsilon = 1e-6;
        for axis in 0..3 {
            let mut delta = Vector3::zeros();
            delta[axis] = epsilon;
            let plus = projection
                .reprojection::<false>(point + delta, &observation)
                .0;
            let minus = projection
                .reprojection::<false>(point - delta, &observation)
                .0;
            let derivative = (plus - minus) / (2.0 * epsilon);
            assert!((derivative - point_jacobian.column(axis)).norm() < 1e-6);
        }
        for parameter in 0..8 {
            let mut delta = CalibrationVector::zeros();
            delta[parameter] = epsilon;
            let error = |correction| {
                Projection::new(&calibration, correction, true)
                    .reprojection::<false>(point, &observation)
                    .0
            };
            let derivative =
                (error(correction + delta) - error(correction - delta)) / (2.0 * epsilon);
            assert!((derivative - calibration_jacobian.column(parameter)).norm() < 1e-6);
        }
        Ok(())
    }

    #[test]
    fn recovers_distinct_radial_coefficients() -> Result<()> {
        let mut calibration = test_calibration()?;
        for camera in [&mut calibration.left, &mut calibration.right] {
            camera.fx = 270.0;
            camera.fy = 270.0;
        }
        let expected = [-0.0018, 0.0024];
        let true_poses: Vec<_> = (0..12)
            .map(|frame| {
                let angle = f64::from(frame) * 0.6;
                Pose::from_parts(
                    Translation3::new(0.13 * angle.sin(), 0.09 * angle.cos(), 0.03 * angle),
                    UnitQuaternion::from_euler_angles(
                        0.13 * angle.cos(),
                        -0.26 * angle.sin(),
                        0.17 * angle.sin(),
                    ),
                )
            })
            .collect();
        let mut poses = true_poses.iter().copied().map(Some).collect::<Vec<_>>();
        let mut landmarks = (0..1100)
            .map(|id| {
                let depth = 0.85 + f64::from(id % 19) * 0.06;
                let world = Point3::new(
                    depth * (f64::from(id % 37) * 0.06 - 1.08),
                    depth * (f64::from(id % 29) * 0.06 - 0.84),
                    depth,
                );
                let observations = true_poses
                    .iter()
                    .enumerate()
                    .filter_map(|(frame, pose)| {
                        let local = pose.inverse() * world;
                        let pixels = std::array::from_fn(|side| {
                            let x = (local.x - side as f64 * 0.05) / local.z;
                            let y = local.y / local.z;
                            let radial = 1.0 + expected[side] * (x * x + y * y);
                            let u = 320.0 + 270.0 * x * radial;
                            let v = 240.0 + 270.0 * y * radial;
                            ((0.0..640.0).contains(&u) && (0.0..480.0).contains(&v))
                                .then_some(Point2f::new(u as f32, v as f32))
                        });
                        pixels.iter().any(Option::is_some).then_some(Observation {
                            frame,
                            pixels,
                            pixel_sigma: [0.4; 2],
                            gray: [128; 2],
                        })
                    })
                    .collect();
                Landmark {
                    world,
                    gray: 0,
                    observations,
                }
            })
            .collect();

        let fitted = adjust(&calibration, &mut poses, &mut landmarks, &[], true)?;
        for (side, (fitted, expected)) in fitted.radial_k1.into_iter().zip(expected).enumerate() {
            assert!(
                (fitted - expected).abs() < 3.5e-4,
                "camera {side}: estimated {fitted:.6}, expected {expected:.6}"
            );
        }
        Ok(())
    }
}
