use anyhow::Result;
use nalgebra::{Point3 as Point3d, Translation3, UnitQuaternion, Vector3};
use opencv::{
    core::{self, Mat, Point2f, Point3d as CvPoint3d, TermCriteria, Vector, no_array},
    prelude::*,
};

use super::Pose;

opencv::opencv_branch_5! {
    use opencv::geometry;
}
opencv::not_opencv_branch_5! {
    use opencv::calib3d as geometry;
}

pub(super) const MIN_POSE_INLIERS: usize = 8;

/// Estimate camera-from-world and report the indices of its visual inliers.
pub(super) fn pnp(
    points: &[(Point3d<f64>, Point2f)],
    camera: &Mat,
) -> Result<Option<(Pose, Vec<usize>)>> {
    if points.len() < MIN_POSE_INLIERS {
        return Ok(None);
    }
    let objects: Vector<CvPoint3d> = points
        .iter()
        .map(|(p, _)| CvPoint3d::new(p.x, p.y, p.z))
        .collect();
    let pixels: Vector<Point2f> = points.iter().map(|(_, p)| *p).collect();
    let mut rotation = Mat::default();
    let mut translation = Mat::default();
    let mut inliers = Vector::<i32>::new();
    let valid = geometry::solve_pnp_ransac(
        &objects,
        &pixels,
        camera,
        &no_array(),
        &mut rotation,
        &mut translation,
        false,
        160,
        5.0,
        0.995,
        &mut inliers,
        geometry::SOLVEPNP_EPNP,
    )?;
    if !valid || inliers.len() < MIN_POSE_INLIERS || inliers.len() * 3 < points.len() {
        return Ok(None);
    }

    let object_inliers: Vector<CvPoint3d> = inliers
        .iter()
        .map(|i| objects.get(i as usize))
        .collect::<opencv::Result<_>>()?;
    let pixel_inliers: Vector<Point2f> = inliers
        .iter()
        .map(|i| pixels.get(i as usize))
        .collect::<opencv::Result<_>>()?;
    geometry::solve_pnp_refine_lm(
        &object_inliers,
        &pixel_inliers,
        camera,
        &no_array(),
        &mut rotation,
        &mut translation,
        TermCriteria::new(core::TermCriteria_COUNT | core::TermCriteria_EPS, 10, 1e-7)?,
    )?;

    let r = rotation.data_typed::<f64>()?;
    let t = translation.data_typed::<f64>()?;
    if r.iter().chain(t).any(|x| !x.is_finite()) {
        return Ok(None);
    }
    let pose = Pose::from_parts(
        Translation3::new(t[0], t[1], t[2]),
        UnitQuaternion::from_scaled_axis(Vector3::new(r[0], r[1], r[2])),
    );
    Ok(Some((pose, inliers.iter().map(|i| i as usize).collect())))
}
