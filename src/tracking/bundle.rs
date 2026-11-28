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

use super::{ActiveTrack, Calibration, Landmark, Observation, Pose, TRACK_AGE};

type PoseVector = SVector<f64, 6>;
type PoseMatrix = SMatrix<f64, 6, 6>;
type CrossMatrix = SMatrix<f64, 6, 3>;
type PixelVector = SVector<f64, 4>;
type PixelJacobian = SMatrix<f64, 4, 3>;
type BundleStep = (Vec<PoseVector>, Vec<Vector3<f64>>);
type GyroEdge = (usize, UnitQuaternion<f64>);

const PIXEL_SCALE: f64 = 0.55;
const GYRO_WEIGHT: f64 = 825.0;
const CALIBRATION_PRIOR: f64 = 30.0;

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
        model.intrinsics[1][2] += 0.75 * dx;
        model.intrinsics[1][3] += 0.75 * dy;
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
            let row = 2 * side;
            let inverse_depth = 1.0 / p.z;
            let u = fx * p.x * inverse_depth;
            let v = fy * p.y * inverse_depth;
            error[row] = u + cx - f64::from(observation.pixels[side].x);
            error[row + 1] = v + cy - f64::from(observation.pixels[side].y);
            point_jacobian[(row, 0)] = fx * inverse_depth;
            point_jacobian[(row + 1, 1)] = fy * inverse_depth;
            point_jacobian[(row, 2)] = -u * inverse_depth;
            point_jacobian[(row + 1, 2)] = -v * inverse_depth;
            calibration_jacobian[(row, 0)] = 0.01 * u;
            calibration_jacobian[(row + 1, 1)] = 0.01 * v;
            calibration_jacobian[(row, 2)] = 2.0;
            calibration_jacobian[(row + 1, 3)] = 2.0;
        }
        calibration_jacobian[(2, 4)] = 0.75;
        calibration_jacobian[(3, 5)] = 0.75;
        (error, point_jacobian, calibration_jacobian)
    }
}

/// Use both calibrated views to refine the pose seeded by monocular PnP.
pub(super) fn refine_pose(
    calibration: &Calibration,
    mut pose: Pose,
    tracks: &[ActiveTrack],
    landmarks: &[Landmark],
) -> Pose {
    let projection = Projection::new(calibration, PoseVector::zeros());
    for _ in 0..4 {
        let mut hessian = PoseMatrix::identity() * 1e-4;
        let mut gradient = PoseVector::zeros();
        for track in tracks {
            let local = pose * landmarks[track.id].world;
            if local.z < 0.02 {
                continue;
            }
            let observation = Observation {
                frame: 0,
                pixels: track.pixels,
                weight: 1.0,
            };
            let (error, derivative, _) = projection.reprojection(local, &observation);
            let weight = robust_weight(error.norm_squared(), 1.1);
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
    landmarks: &mut [Landmark],
    gyro: &[GyroEdge],
) -> Result<()> {
    let mut camera_from_world: Vec<_> =
        poses.iter().map(|pose| pose.map(|p| p.inverse())).collect();
    let mut tracked = camera_from_world
        .iter()
        .enumerate()
        .filter_map(|(i, p)| p.map(|_| i));
    tracked.next();
    let movable: Vec<_> = tracked.collect();
    if movable.is_empty() {
        return Ok(());
    }
    let mut pose_ids = vec![None; poses.len()];
    for (id, &index) in movable.iter().enumerate() {
        pose_ids[index] = Some(id);
    }

    // A match between just two frames has no third frame to confirm it. Give such
    // tracks less influence when there are few revisits to constrain the path.
    let revisit_tracks = landmarks
        .iter()
        .filter(|landmark| {
            landmark.observations.last().unwrap().frame - landmark.observations[0].frame
                >= 2 * TRACK_AGE
        })
        .count();
    let weak_revisits = movable.len() >= 4 * TRACK_AGE && revisit_tracks < movable.len() / 10;

    // Sample long tracks for speed. Stagger sampling so every frame keeps observations.
    let observations = landmarks
        .iter()
        .enumerate()
        .map(|(id, landmark)| {
            let first = landmark.observations[0].frame;
            let last = landmark.observations.len() - 1;
            let weight_scale = if weak_revisits && last == 1 { 0.1 } else { 1.0 };
            landmark
                .observations
                .iter()
                .enumerate()
                .filter_map(|(i, &observation)| {
                    (last > 0
                        && (i == 0
                            || i == last
                            || (i + id) % 2 == 0
                            || observation.frame - first >= TRACK_AGE))
                        .then_some(Observation {
                            weight: observation.weight * weight_scale,
                            ..observation
                        })
                })
                .collect()
        })
        .collect();
    let geometry = Geometry {
        pose_ids,
        observations,
        gyro,
        pose_count: movable.len(),
    };

    let mut points: Vec<_> = landmarks.iter().map(|landmark| landmark.world).collect();
    let mut correction = PoseVector::zeros();
    let mut projection = Projection::new(calibration, correction);
    let mut cost = geometry.cost(&camera_from_world, &points, &projection, correction);
    let mut damping = 1e-4;
    for _ in 0..14 {
        let normals: Vec<_> = points
            .par_iter()
            .zip(&geometry.observations)
            .map(|(&point, observations)| {
                geometry.landmark_normal(&camera_from_world, point, observations, &projection)
            })
            .collect();
        let mut accepted = false;
        for _ in 0..5 {
            let Some((pose_steps, point_steps)) =
                geometry.step(&camera_from_world, &normals, correction, damping)?
            else {
                damping *= 8.0;
                continue;
            };
            let mut trial_poses = camera_from_world.clone();
            for (&index, step) in movable.iter().zip(&pose_steps) {
                trial_poses[index] = Some(update_pose(camera_from_world[index].unwrap(), *step));
            }
            let trial_points: Vec<_> = points
                .iter()
                .zip(point_steps)
                .map(|(p, step)| p + step)
                .collect();
            let trial_correction = correction + pose_steps[geometry.pose_count];
            if trial_correction.iter().any(|value| value.abs() > 4.0) {
                damping *= 8.0;
                continue;
            }
            let trial_projection = Projection::new(calibration, trial_correction);
            let trial_cost = geometry.cost(
                &trial_poses,
                &trial_points,
                &trial_projection,
                trial_correction,
            );
            if trial_cost < cost {
                let change = (cost - trial_cost) / cost.max(1e-12);
                camera_from_world = trial_poses;
                points = trial_points;
                correction = trial_correction;
                projection = trial_projection;
                cost = trial_cost;
                damping = (damping / 3.0).max(1e-8);
                accepted = change > 1e-5;
                break;
            }
            damping *= 8.0;
        }
        if !accepted {
            break;
        }
    }
    for (out, pose) in poses.iter_mut().zip(camera_from_world) {
        *out = pose.map(|p| p.inverse());
    }
    for (landmark, point) in landmarks.iter_mut().zip(points) {
        landmark.world = point;
    }
    Ok(())
}

impl Geometry<'_> {
    fn cost(
        &self,
        poses: &[Option<Pose>],
        points: &[Point3<f64>],
        projection: &Projection,
        correction: PoseVector,
    ) -> f64 {
        let visual: f64 = points
            .par_iter()
            .zip(&self.observations)
            .map(|(&point, observations)| {
                observations
                    .iter()
                    .map(|observation| {
                        let local = poses[observation.frame].unwrap() * point;
                        if local.z < 0.01 || !local.coords.iter().all(|x| x.is_finite()) {
                            return f64::INFINITY;
                        }
                        let (residual, _, _) = projection.reprojection(local, observation);
                        observation.weight * robust_cost(residual.norm_squared(), PIXEL_SCALE)
                    })
                    .sum::<f64>()
            })
            .sum();
        let gyro: f64 = self
            .gyro
            .iter()
            .filter_map(|&(index, expected)| {
                let (_, error) = gyro_error(poses, index, expected)?;
                Some(robust_cost(error.norm_squared(), 1.0))
            })
            .sum();
        visual + gyro + 0.5 * CALIBRATION_PRIOR * correction.norm_squared()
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
            let weight =
                observation.weight.sqrt() * robust_weight(error.norm_squared(), PIXEL_SCALE);
            error *= weight;
            pixel_jacobian *= weight;
            calibration_jacobian *= weight;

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
        diagonal[calibration_id] += CALIBRATION_PRIOR * PoseMatrix::identity();
        diagonal_before_elimination[calibration_id].add_scalar_mut(CALIBRATION_PRIOR);
        rhs[calibration_id] -= CALIBRATION_PRIOR * correction;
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
        for &(index, expected) in self.gyro {
            let Some((relative, error)) = gyro_error(poses, index, expected) else {
                continue;
            };
            let weight = robust_weight(error.norm_squared(), 1.0);
            let first_jac = relative.to_rotation_matrix().into_inner() * (-GYRO_WEIGHT * weight);
            let second_jac = Matrix3::identity() * (GYRO_WEIGHT * weight);
            let [first, second] = [self.pose_ids[index], self.pose_ids[index + 1]];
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

fn robust_cost(squared: f64, scale: f64) -> f64 {
    scale * scale * ((1.0 + squared / (scale * scale)).sqrt() - 1.0)
}

fn robust_weight(squared: f64, scale: f64) -> f64 {
    (1.0 + squared / (scale * scale)).sqrt().sqrt().recip()
}

fn gyro_error(
    poses: &[Option<Pose>],
    index: usize,
    expected: UnitQuaternion<f64>,
) -> Option<(UnitQuaternion<f64>, Vector3<f64>)> {
    let relative = poses[index + 1]?.rotation * poses[index]?.rotation.inverse();
    Some((relative, (relative * expected).scaled_axis() * GYRO_WEIGHT))
}
