use anyhow::Result;
use nalgebra::{Point3 as Point3d, Translation3, UnitQuaternion, Vector3};
use opencv::{
    calib3d,
    core::{
        self, Mat, Point2f, Point3d as CvPoint3d, Scalar, Size, TermCriteria, Vector, no_array,
    },
    imgproc,
    prelude::*,
    video,
};

use super::Pose;

const WINDOW: Size = Size::new(15, 15);

pub(super) struct Image {
    pub gray: Mat,
    pyramid: Vector<Mat>,
}

impl Image {
    pub fn new(gray: Mat) -> Result<Self> {
        // Both tracking directions and the anchor patches reuse the same pyramid and gradients.
        let mut pyramid = Vector::new();
        video::build_optical_flow_pyramid_def(&gray, &mut pyramid, WINDOW, 2)?;
        Ok(Self { gray, pyramid })
    }
}

fn criteria() -> Result<TermCriteria> {
    Ok(TermCriteria::new(
        core::TermCriteria_COUNT | core::TermCriteria_EPS,
        20,
        0.008,
    )?)
}

pub(super) fn corners(
    image: &Mat,
    occupied: impl Iterator<Item = Point2f>,
    limit: usize,
) -> Result<Vec<Point2f>> {
    let mut mask = Mat::new_rows_cols_with_default(
        image.rows(),
        image.cols(),
        core::CV_8UC1,
        Scalar::all(255.0),
    )?;
    imgproc::rectangle(
        &mut mask,
        core::Rect::new(0, 0, image.cols(), image.rows()),
        Scalar::all(0.0),
        24,
        imgproc::LINE_8,
        0,
    )?;
    for p in occupied {
        imgproc::circle(
            &mut mask,
            core::Point::new(p.x.round() as i32, p.y.round() as i32),
            13,
            Scalar::all(0.0),
            -1,
            imgproc::LINE_8,
            0,
        )?;
    }
    let mut points = Vector::<Point2f>::new();
    imgproc::good_features_to_track(
        image,
        &mut points,
        limit as i32,
        0.004,
        12.0,
        &mask,
        5,
        false,
        0.04,
    )?;
    if !points.is_empty() {
        imgproc::corner_sub_pix(
            image,
            &mut points,
            Size::new(3, 3),
            Size::new(-1, -1),
            criteria()?,
        )?;
    }
    Ok(points.to_vec())
}

pub(super) fn flow(
    source: &Image,
    target: &Image,
    points: &[Point2f],
    guesses: Option<&[Point2f]>,
    levels: i32,
    max_error: f32,
    round_trip: f32,
) -> Result<Vec<Option<Point2f>>> {
    if points.is_empty() {
        return Ok(Vec::new());
    }
    let mut found = guesses.map(Vector::from_slice).unwrap_or_default();
    let mut status = Vector::<u8>::new();
    let mut error = Vector::<f32>::new();
    let flags = if guesses.is_some() {
        video::OPTFLOW_USE_INITIAL_FLOW
    } else {
        0
    };
    video::calc_optical_flow_pyr_lk(
        &source.pyramid,
        &target.pyramid,
        &Vector::from_slice(points),
        &mut found,
        &mut status,
        &mut error,
        WINDOW,
        levels,
        criteria()?,
        flags,
        1e-4,
    )?;

    let mut ids = Vec::new();
    let mut forward = Vector::<Point2f>::new();
    let mut reverse = Vector::<Point2f>::new();
    for (i, p) in found.iter().enumerate() {
        if status.get(i)? != 0 && error.get(i)? <= max_error && inside(&target.gray, p, 5.0) {
            ids.push(i);
            forward.push(p);
            reverse.push(points[i]);
        }
    }
    let mut matches = vec![None; points.len()];
    if !ids.is_empty() {
        video::calc_optical_flow_pyr_lk(
            &target.pyramid,
            &source.pyramid,
            &forward,
            &mut reverse,
            &mut status,
            &mut error,
            WINDOW,
            0,
            criteria()?,
            video::OPTFLOW_USE_INITIAL_FLOW,
            1e-4,
        )?;
        for (j, i) in ids.into_iter().enumerate() {
            if status.get(j)? != 0
                && distance_squared(reverse.get(j)?, points[i]) < round_trip * round_trip
            {
                matches[i] = Some(forward.get(j)?);
            }
        }
    }
    Ok(matches)
}

pub(super) fn inside(image: &Mat, p: Point2f, margin: f32) -> bool {
    p.x >= margin
        && p.y >= margin
        && p.x < image.cols() as f32 - margin
        && p.y < image.rows() as f32 - margin
}

pub(super) fn distance_squared(a: Point2f, b: Point2f) -> f32 {
    (a.x - b.x).powi(2) + (a.y - b.y).powi(2)
}

/// Estimate camera-from-world from world points and left image observations.
pub(super) fn pnp(points: &[(Point3d<f64>, Point2f)], camera: &Mat) -> Result<Option<Pose>> {
    if points.len() < 8 {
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
    let valid = calib3d::solve_pnp_ransac(
        &objects,
        &pixels,
        camera,
        &no_array(),
        &mut rotation,
        &mut translation,
        false,
        65,
        2.0,
        0.995,
        &mut inliers,
        calib3d::SOLVEPNP_EPNP,
    )?;
    if !valid || inliers.len() < 8 || inliers.len() * 3 < points.len() {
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
    calib3d::solve_pnp_refine_lm(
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
    Ok(Some(Pose::from_parts(
        Translation3::new(t[0], t[1], t[2]),
        UnitQuaternion::from_scaled_axis(Vector3::new(r[0], r[1], r[2])),
    )))
}
