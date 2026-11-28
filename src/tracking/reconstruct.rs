//! Register a calibrated stereo rig through shared points in the match graph.
use anyhow::{Result, ensure};
use nalgebra::{Matrix3, Point3, Vector3};
use opencv::core::{Mat, Point2f};
use rayon::prelude::*;

use super::{Calibration, Landmark, Observation, Pose, bundle, matching, vision};

const POSE_ERROR: f64 = 6.0;
const LANDMARK_ERROR: f64 = 5.0;
const LOCAL_STEREO_OFFSET: usize = 10;

pub(super) struct Reconstruction {
    pub poses: Vec<Option<Pose>>,
    pub landmarks: Vec<Landmark>,
}

struct InitialMap {
    poses: Vec<Option<Pose>>,
    points: Vec<Option<Point3<f64>>>,
    registered: usize,
}

#[derive(Clone, Copy)]
enum PoseLandmarks {
    Initial,
    NearbyStereo,
    NearbyStereoOrInitial,
}

pub(super) fn run(
    calibration: &Calibration,
    frame_count: usize,
    tracks: Vec<Vec<Observation>>,
) -> Result<Reconstruction> {
    let mut frames = vec![Vec::new(); frame_count];
    let mut stereo_count = vec![0; frame_count];
    for (id, track) in tracks.iter().enumerate() {
        for (index, observation) in track.iter().enumerate() {
            frames[observation.frame].push((id, index));
            stereo_count[observation.frame] +=
                usize::from(stereo(calibration, observation).is_some());
        }
    }
    let seed = (0..frame_count)
        .max_by_key(|&frame| (stereo_count[frame], std::cmp::Reverse(frame)))
        .unwrap();
    ensure!(
        stereo_count[seed] >= vision::MIN_POSE_INLIERS,
        "too few verified stereo tracks to initialize a reconstruction"
    );
    let matrices = [calibration.left.matrix()?, calibration.right.matrix()?];
    let mut map = register_poses(
        calibration,
        &matrices,
        &tracks,
        &frames,
        seed,
        PoseLandmarks::Initial,
    )?;
    // Run the nearby-only pass from the seed so weak global landmarks cannot establish poses
    // that later act as stereo anchors. A separate mixed pass can help where stereo is sparse.
    for (mode, description) in [
        (PoseLandmarks::NearbyStereo, "nearby stereo landmarks"),
        (
            PoseLandmarks::NearbyStereoOrInitial,
            "nearby stereo landmarks and the initial map",
        ),
    ] {
        if !map.poses.iter().zip(&frames).any(|(pose, observations)| {
            pose.is_none() && observations.len() >= vision::MIN_POSE_INLIERS
        }) {
            break;
        }
        eprintln!("Retrying pose registration with {description}");
        match register_poses(calibration, &matrices, &tracks, &frames, seed, mode) {
            Ok(retry) if retry.registered > map.registered => map = retry,
            Ok(_) => {}
            Err(error) => eprintln!("Nearby stereo registration failed: {error:#}"),
        }
    }
    let InitialMap {
        mut poses,
        points,
        registered,
    } = map;
    ensure!(
        registered >= 2,
        "the match graph could not register a second stereo timestamp"
    );
    eprintln!("Registered {registered}/{frame_count} stereo timestamps");

    // Export in the first registered camera's frame even when a later stereo pair seeded the map.
    let origin = poses.iter().flatten().next().unwrap().inverse();
    poses
        .iter_mut()
        .flatten()
        .for_each(|pose| *pose = origin * *pose);
    let landmarks = tracks
        .into_par_iter()
        .zip(points)
        .filter_map(|(track, point)| {
            let initial = origin * point?;
            let consistent = |p| {
                track
                    .iter()
                    .filter_map(|&observation| {
                        let local = poses[observation.frame]?.inverse() * p;
                        let pixels = supported_pixels(
                            calibration,
                            local,
                            observation.pixels,
                            LANDMARK_ERROR,
                        );
                        pixels.iter().any(Option::is_some).then_some(Observation {
                            pixels,
                            ..observation
                        })
                    })
                    .collect::<Vec<_>>()
            };
            let observations = consistent(initial);
            let fitted = fit_point(calibration, &poses, &observations);
            let (world, observations) = if let Some(point) = fitted {
                let refined = consistent(point);
                if refined.len() >= observations.len() {
                    (point, refined)
                } else {
                    (initial, observations)
                }
            } else {
                (initial, observations)
            };
            if observations.len() < 2 {
                return None;
            }
            let first = observations[0];
            let side = usize::from(first.pixels[0].is_none());
            Some(Landmark {
                world,
                gray: first.gray[side],
                observations,
            })
        })
        .collect();
    Ok(Reconstruction { poses, landmarks })
}

fn register_poses(
    calibration: &Calibration,
    matrices: &[Mat; 2],
    tracks: &[Vec<Observation>],
    frames: &[Vec<(usize, usize)>],
    seed: usize,
    landmark_source: PoseLandmarks,
) -> Result<InitialMap> {
    let frame_count = frames.len();
    let stereo_offset = match landmark_source {
        PoseLandmarks::Initial => None,
        PoseLandmarks::NearbyStereo => Some(LOCAL_STEREO_OFFSET),
        PoseLandmarks::NearbyStereoOrInitial => Some(matching::MAX_NEARBY_OFFSET),
    };
    let mut poses = vec![None; frame_count];
    let mut points = vec![None; tracks.len()];
    let mut support = vec![[0; 2]; frame_count];
    let mut attempted = vec![[0; 2]; frame_count];
    let mut new_stereo_support = vec![false; frame_count];
    poses[seed] = Some(Pose::identity());
    let mut last = seed;
    let mut registered = 1;

    loop {
        for &(id, index) in &frames[last] {
            let track = &tracks[id];
            if points[id].is_some() {
                if let Some(offset) = stereo_offset
                    && stereo(calibration, &track[index]).is_some()
                {
                    // A new stereo anchor can improve correspondences without adding any.
                    for observation in nearby_observations(track, last, offset) {
                        new_stereo_support[observation.frame] = true;
                    }
                }
                continue;
            }
            let point = stereo(calibration, &track[index])
                .map(|local| poses[last].unwrap() * local)
                .or_else(|| fit_point(calibration, &poses, track));
            if let Some(point) = point {
                points[id] = Some(point);
                for observation in track {
                    for (side, pixel) in observation.pixels.iter().enumerate() {
                        support[observation.frame][side] += usize::from(pixel.is_some());
                    }
                }
            }
        }

        let mut next = None;
        while let Some(frame) = (0..frame_count)
            .filter(|&frame| {
                poses[frame].is_none()
                    && (support[frame] != attempted[frame] || new_stereo_support[frame])
                    && strongest(support[frame]) >= vision::MIN_POSE_INLIERS
            })
            .max_by_key(|&frame| {
                (
                    support[frame] != attempted[frame],
                    strongest(support[frame]),
                    std::cmp::Reverse(frame),
                )
            })
        {
            attempted[frame] = support[frame];
            new_stereo_support[frame] = false;
            let observations: Vec<_> = frames[frame]
                .iter()
                .filter_map(|&(id, index)| {
                    let initial = points[id]?;
                    let track = &tracks[id];
                    let nearby = stereo_offset.and_then(|offset| {
                        nearby_stereo_point(calibration, &poses, track, frame, offset)
                    });
                    let point = match landmark_source {
                        PoseLandmarks::Initial => initial,
                        PoseLandmarks::NearbyStereo => nearby?,
                        PoseLandmarks::NearbyStereoOrInitial => nearby.unwrap_or(initial),
                    };
                    Some((point, track[index]))
                })
                .collect();
            if let Some(pose) = register(calibration, matrices, &observations)? {
                poses[frame] = Some(pose);
                next = Some(frame);
                break;
            }
        }

        let Some(frame) = next else { break };
        last = frame;
        registered += 1;
    }
    Ok(InitialMap {
        poses,
        points,
        registered,
    })
}

fn strongest(counts: [usize; 2]) -> usize {
    counts[0].max(counts[1])
}

fn stereo(calibration: &Calibration, observation: &Observation) -> Option<Point3<f64>> {
    calibration.triangulate(observation.pixels[0]?, observation.pixels[1]?)
}

fn nearby_observations(
    track: &[Observation],
    frame: usize,
    offset: usize,
) -> impl Iterator<Item = &Observation> {
    let start = frame.saturating_sub(offset);
    let end = frame.saturating_add(offset);
    let first = track.partition_point(|observation| observation.frame < start);
    track[first..]
        .iter()
        .take_while(move |observation| observation.frame <= end)
}

fn nearby_stereo_point(
    calibration: &Calibration,
    poses: &[Option<Pose>],
    track: &[Observation],
    frame: usize,
    offset: usize,
) -> Option<Point3<f64>> {
    // Local stereo limits the effect of pose and depth error accumulated across the map.
    let (_, pose, local) = nearby_observations(track, frame, offset)
        .filter_map(|observation| {
            Some((
                observation.frame.abs_diff(frame),
                poses[observation.frame]?,
                stereo(calibration, observation)?,
            ))
        })
        .min_by_key(|&(distance, _, _)| distance)?;
    Some(pose * local)
}

fn register(
    calibration: &Calibration,
    matrices: &[Mat; 2],
    observations: &[(Point3<f64>, Observation)],
) -> Result<Option<Pose>> {
    let baseline = calibration.baseline().unwrap();
    let mut best = None;
    let mut best_count = vision::MIN_POSE_INLIERS - 1;
    for (side, matrix) in matrices.iter().enumerate() {
        let correspondences: Vec<_> = observations
            .iter()
            .filter_map(|(point, obs)| Some((*point, obs.pixels[side]?)))
            .collect();
        let Some((pose, _)) = vision::pnp(&correspondences, matrix)? else {
            continue;
        };
        let left_from_world = Pose::translation(baseline * side as f64, 0.0, 0.0) * pose;
        let filter = |pose: Pose| {
            observations
                .iter()
                .filter_map(|&(world, observation)| {
                    let pixels =
                        supported_pixels(calibration, pose * world, observation.pixels, POSE_ERROR);
                    pixels.iter().any(Option::is_some).then_some((
                        world,
                        Observation {
                            pixels,
                            ..observation
                        },
                    ))
                })
                .collect::<Vec<_>>()
        };
        let inliers = filter(left_from_world);
        let pose = bundle::refine_pose(calibration, left_from_world, &inliers);
        let count = filter(pose).len();
        if count > best_count {
            best_count = count;
            best = Some(pose.inverse());
        }
    }
    Ok(best)
}

fn supported_pixels(
    calibration: &Calibration,
    left: Point3<f64>,
    pixels: [Option<Point2f>; 2],
    limit: f64,
) -> [Option<Point2f>; 2] {
    if !(0.04..).contains(&left.z) {
        return [None; 2];
    }
    let baseline = calibration.baseline().unwrap();
    let cameras = [&calibration.left, &calibration.right];
    std::array::from_fn(|side| {
        let p = pixels[side]?;
        let predicted = cameras[side].project(left - Vector3::x() * (side as f64 * baseline));
        let error = (predicted.x - f64::from(p.x)).powi(2) + (predicted.y - f64::from(p.y)).powi(2);
        (error <= limit.powi(2)).then_some(p)
    })
}

fn fit_point(
    calibration: &Calibration,
    poses: &[Option<Pose>],
    observations: &[Observation],
) -> Option<Point3<f64>> {
    let cameras = [&calibration.left, &calibration.right];
    let baseline = calibration.baseline().unwrap();
    let mut normal = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    let mut first: Option<Vector3<f64>> = None;
    let mut parallax = false;
    for observation in observations {
        let Some(world_from_left) = poses[observation.frame] else {
            continue;
        };
        for (side, camera) in cameras.iter().enumerate() {
            let Some(pixel) = observation.pixels[side] else {
                continue;
            };
            let ray = Vector3::new(
                (f64::from(pixel.x) - camera.cx) / camera.fx,
                (f64::from(pixel.y) - camera.cy) / camera.fy,
                1.0,
            )
            .normalize();
            let ray = world_from_left.rotation * ray;
            parallax |= first.is_some_and(|v| v.dot(&ray) < 0.999_95);
            first.get_or_insert(ray);
            let center = world_from_left * Point3::new(baseline * side as f64, 0.0, 0.0);
            let perpendicular = Matrix3::identity() - ray * ray.transpose();
            normal += perpendicular;
            rhs += perpendicular * center.coords;
        }
    }
    if !parallax {
        return None;
    }
    let point = Point3::from(normal.cholesky()?.solve(&rhs));
    let mut views = 0;
    for observation in observations {
        let Some(pose) = poses[observation.frame] else {
            continue;
        };
        let local = pose.inverse() * point;
        let inliers = supported_pixels(calibration, local, observation.pixels, LANDMARK_ERROR);
        views += inliers.iter().flatten().count();
    }
    (views >= 2).then_some(point)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn pose_correspondence_uses_nearest_registered_stereo_observation() {
        let camera = json!({
            "fx": 100.0, "fy": 100.0, "cx": 50.0, "cy": 50.0,
            "width": 100, "height": 100
        });
        let calibration = serde_json::from_value(json!({
            "left": camera, "right": camera, "baseline_m": 0.1
        }))
        .unwrap();
        let mut poses = vec![None; 40];
        poses[12] = Some(Pose::translation(1.0, 0.0, 0.0));
        poses[19] = Some(Pose::translation(2.0, 0.0, 0.0));
        poses[23] = Some(Pose::translation(3.0, 0.0, 0.0));
        let observe = |frame, right_x| Observation {
            frame,
            pixels: [
                Some(Point2f::new(50.0, 50.0)),
                Some(Point2f::new(right_x, 50.0)),
            ],
            pixel_sigma: [1.0; 2],
            gray: [128; 2],
        };
        let track = [
            observe(12, 40.0),
            observe(18, 40.0), // Its pose is still unknown.
            observe(19, 60.0), // Negative disparity.
            observe(23, 40.0),
        ];

        let point =
            nearby_stereo_point(&calibration, &poses, &track, 20, LOCAL_STEREO_OFFSET).unwrap();
        assert!((point - Point3::new(3.0, 0.0, 1.0)).norm() < 1e-10);
        assert!(
            nearby_stereo_point(&calibration, &poses, &track, 33, LOCAL_STEREO_OFFSET).is_some()
        );
        assert!(
            nearby_stereo_point(&calibration, &poses, &track, 34, LOCAL_STEREO_OFFSET).is_none()
        );
    }
}
