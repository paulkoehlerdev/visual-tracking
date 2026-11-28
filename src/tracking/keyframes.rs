//! Match independent descriptors on occasional frames to tie separate parts of the path together.

use anyhow::Result;
use nalgebra::Point3;
use opencv::{
    core::{self, DMatch, KeyPoint, Mat, Point2f, Vector},
    features2d::{BFMatcher, SIFT},
    prelude::*,
};
use rayon::prelude::*;

use super::{
    Calibration, Frame, Landmark, Matcher, Observation, Pose, StereoObservation, match_stereo,
    valid_reprojection, vision,
};

type Link = (usize, usize, Point3<f64>, [Point2f; 2]);

struct Features {
    descriptors: Mat,
    stereo: Vec<Option<StereoObservation>>,
    landmark_ids: Vec<Option<usize>>,
}

pub(super) fn add_tracks(
    frames: &[Frame],
    poses: &[Option<Pose>],
    landmarks: &mut Vec<Landmark>,
    calibration: &Calibration,
    stereo_matcher: &Matcher,
    camera_matrix: &Mat,
) -> Result<()> {
    if frames.len() < 3 {
        return Ok(());
    }
    let descriptors = frames
        .par_iter()
        .map(|frame| {
            let gray = &frame.images[0].gray;
            let mut sift = SIFT::create_def()?;
            let mut detected = Vector::<KeyPoint>::new();
            sift.detect_def(gray, &mut detected)?;
            let mut detected = detected.to_vec();
            detected.sort_unstable_by(|a, b| b.response().total_cmp(&a.response()));
            detected.truncate(700);
            let mut keypoints: Vector<KeyPoint> = detected.into_iter().collect();
            let mut descriptors = Mat::default();
            sift.compute(gray, &mut keypoints, &mut descriptors)?;
            normalize_root_sift(&mut descriptors)?;
            Ok::<_, anyhow::Error>((keypoints, descriptors))
        })
        .collect::<Result<Vec<_>>>()?;

    let mut features = Vec::with_capacity(frames.len());
    for (frame, (keypoints, descriptors)) in frames.iter().zip(descriptors) {
        let points: Vec<_> = keypoints.iter().map(|point| point.pt()).collect();
        let mut stereo = vec![None; points.len()];
        for (i, pixels, point) in match_stereo(calibration, stereo_matcher, &frame.images, &points)?
        {
            stereo[i] = Some((pixels, point));
        }
        features.push(Features {
            descriptors,
            stereo,
            landmark_ids: vec![None; points.len()],
        });
    }

    let descriptor_matcher = BFMatcher::create(core::NORM_L2, false)?;
    for (target, frame) in frames.iter().enumerate().skip(1) {
        let target_pose = poses[frame.index].unwrap();
        let mut nearby: Vec<_> = frames[..target]
            .iter()
            .enumerate()
            .filter_map(|(i, earlier)| {
                let pose = poses[earlier.index].unwrap();
                let distance = (pose.translation.vector - target_pose.translation.vector).norm();
                let angle = pose.rotation.angle_to(&target_pose.rotation);
                (target - i >= 4 && distance < 0.32 && angle < 0.55)
                    .then_some((i, distance + 0.4 * angle))
            })
            .collect();
        nearby.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
        let mut sources: Vec<usize> = Vec::new();
        for (i, _) in nearby {
            if sources.iter().all(|&j| i.abs_diff(j) >= 4) {
                sources.push(i);
                if sources.len() == 4 {
                    break;
                }
            }
        }

        sources.push(target - 1);
        for source in sources {
            let (past, current) = features.split_at_mut(target);
            let a = &mut past[source];
            let b = &mut current[0];
            if a.descriptors.rows() < 2 || b.descriptors.rows() < 2 {
                continue;
            }
            let source_pose = poses[frames[source].index].unwrap();
            let predicted = target_pose.inverse();
            let mut matches = Vector::<Vector<DMatch>>::new();
            descriptor_matcher.knn_train_match_def(
                &a.descriptors,
                &b.descriptors,
                &mut matches,
                2,
            )?;
            let matches: Vec<_> = matches
                .iter()
                .filter_map(|row| {
                    let best = row.get(0).ok()?;
                    let second = row.get(1).ok()?;
                    if best.distance >= 0.76 * second.distance {
                        return None;
                    }
                    let (i, j) = (best.query_idx as usize, best.train_idx as usize);
                    let (_, local) = a.stereo[i]?;
                    let (target_pixels, _) = b.stereo[j]?;
                    let point = source_pose * local;
                    valid_reprojection(calibration, &predicted, point, target_pixels, 60.0)
                        .then_some((i, j, point, target_pixels))
                })
                .collect();
            let pnp: Vec<_> = matches
                .iter()
                .map(|&(_, _, point, pixels)| (point, pixels[0]))
                .collect();
            let Some(pose) = vision::pnp(&pnp, camera_matrix)? else {
                continue;
            };
            let loop_pose = pose.inverse();
            if (loop_pose.translation.vector - target_pose.translation.vector).norm() > 0.13
                || loop_pose.rotation.angle_to(&target_pose.rotation) > 0.18
            {
                continue;
            }
            let inliers: Vec<_> = matches
                .into_iter()
                .filter(|&(_, _, point, pixels)| {
                    valid_reprojection(calibration, &pose, point, pixels, 2.8)
                })
                .collect();
            if inliers.len() < 14 {
                continue;
            }
            let inliers = refine_links(&frames[source], frame, &a.stereo, inliers, calibration)?;
            for (i, j, point, pixels) in inliers {
                if b.landmark_ids[j].is_some() {
                    continue;
                }
                let from = a.stereo[i].unwrap().0;
                let id = *a.landmark_ids[i].get_or_insert_with(|| {
                    let id = landmarks.len();
                    let gray = frames[source].images[0]
                        .gray
                        .at_2d::<u8>(from[0].y as i32, from[0].x as i32)
                        .copied()
                        .unwrap_or(128);
                    landmarks.push(Landmark {
                        world: point,
                        gray,
                        observations: vec![Observation {
                            frame: frames[source].index,
                            pixels: from,
                            weight: 1.0,
                        }],
                    });
                    id
                });
                let point = &mut landmarks[id];
                if point.observations.last().unwrap().frame < frame.index {
                    point.observations.push(Observation {
                        frame: frame.index,
                        pixels,
                        weight: if frame.index - frames[source].index >= 40 {
                            2.0
                        } else {
                            1.0
                        },
                    });
                    b.landmark_ids[j] = Some(id);
                }
            }
        }
    }
    Ok(())
}

/// Convert SIFT histograms to RootSIFT for the L2 matcher.
fn normalize_root_sift(descriptors: &mut Mat) -> opencv::Result<()> {
    for row in 0..descriptors.rows() {
        let descriptor = descriptors.at_row_mut::<f32>(row)?;
        let sum: f32 = descriptor.iter().sum();
        if sum > 0.0 {
            for bin in descriptor {
                *bin = (*bin / sum).sqrt();
            }
        }
    }
    Ok(())
}

/// Refine the descriptor positions using the original image patches in both cameras.
fn refine_links(
    source: &Frame,
    target: &Frame,
    stereo: &[Option<StereoObservation>],
    mut links: Vec<Link>,
    calibration: &Calibration,
) -> Result<Vec<Link>> {
    let flow = |side: usize| {
        let from: Vec<_> = links
            .iter()
            .map(|&(i, _, _, _)| stereo[i].unwrap().0[side])
            .collect();
        let guesses: Vec<_> = links.iter().map(|&(_, _, _, p)| p[side]).collect();
        vision::flow(
            &source.images[side],
            &target.images[side],
            &from,
            Some(&guesses),
            1,
            16.0,
            0.3,
        )
    };
    let (left, right) = rayon::join(|| flow(0), || flow(1));
    for ((link, left), right) in links.iter_mut().zip(left?).zip(right?) {
        if let (Some(l), Some(r)) = (left, right)
            && vision::distance_squared(l, link.3[0]) <= 1.5 * 1.5
            && vision::distance_squared(r, link.3[1]) <= 1.5 * 1.5
            && calibration.triangulate(l, r).is_some()
        {
            link.3 = [l, r];
        }
    }
    Ok(links)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn root_sift_normalizes_each_descriptor_independently() -> opencv::Result<()> {
        let mut descriptors =
            Mat::from_slice_2d(&[[9.0_f32, 16.0, 0.0], [4.0, 0.0, 0.0], [0.0; 3]])?;
        normalize_root_sift(&mut descriptors)?;
        assert_eq!(descriptors.at_row::<f32>(0)?, &[0.6, 0.8, 0.0]);
        assert_eq!(descriptors.at_row::<f32>(1)?, &[1.0, 0.0, 0.0]);
        assert_eq!(descriptors.at_row::<f32>(2)?, &[0.0; 3]);
        normalize_root_sift(&mut Mat::default())?;
        Ok(())
    }
}
