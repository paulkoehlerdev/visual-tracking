mod bundle;
mod dataset;
mod gyro;
mod keyframes;
mod stereo;
mod vision;

use std::{
    fs,
    io::{BufWriter, Write},
    path::Path,
    sync::Arc,
    time::Instant,
};

use anyhow::{Context, Result, ensure};
use nalgebra::{Point3, Translation3, Vector3};
use opencv::{
    core::{self, Mat, Point2f},
    prelude::*,
};

use crate::score::Pose;
use dataset::{Calibration, Video};
use gyro::Gyro;
pub use stereo::Backend;
use stereo::Matcher;

const TRACK_TARGET: usize = 475;
const TRACK_AGE: usize = 42;
const ANCHOR_INTERVAL: usize = 6;
const KEYFRAME_INTERVAL: usize = 10;

#[derive(Clone, Copy)]
struct ActiveTrack {
    id: usize,
    pixels: [Point2f; 2],
}

struct Frame {
    index: usize,
    images: Arc<[vision::Image; 2]>,
    tracks: Vec<ActiveTrack>,
}

#[derive(Clone, Copy)]
struct Observation {
    frame: usize,
    pixels: [Point2f; 2],
    weight: f64,
}

struct Landmark {
    world: Point3<f64>,
    gray: u8,
    observations: Vec<Observation>,
}

pub struct Run {
    pub frames: usize,
    pub interpolated: usize,
    pub points: usize,
    pub tracking_s: f64,
    pub bundle_s: f64,
    pub backend: &'static str,
}

pub fn run(recording: &Path, output: &Path, backend: Backend) -> Result<Run> {
    let start = Instant::now();
    let calibration = Calibration::read(recording)?;
    let times = dataset::timestamps(recording)?;
    let gyro = Gyro::read(recording, &calibration)?;
    let matcher = Matcher::new(backend, calibration.left.width, calibration.left.height)?;

    // Optical flow is already run across both views in parallel.
    core::set_num_threads(2)?;
    let (mut estimates, mut landmarks) =
        track(recording, &calibration, &times, gyro.as_ref(), &matcher)?;
    let tracked = Instant::now();
    let gyro_edges = gyro
        .as_ref()
        .map(|gyro| gyro.fit(&times, &estimates))
        .unwrap_or_default();
    bundle::adjust(&calibration, &mut estimates, &mut landmarks, &gyro_edges)?;
    let bundle_s = tracked.elapsed().as_secs_f64();
    let interpolated = interpolate(&times, &mut estimates);
    let cloud: Vec<_> = landmarks
        .iter()
        .filter(|point| point.observations.len() >= 2)
        .collect();
    write_outputs(recording, output, &times, &estimates, &cloud)?;
    Ok(Run {
        frames: times.len(),
        interpolated,
        points: cloud.len(),
        tracking_s: (tracked - start).as_secs_f64(),
        bundle_s,
        backend: matcher.name(),
    })
}

fn track(
    recording: &Path,
    calibration: &Calibration,
    times: &[f64],
    gyro: Option<&Gyro>,
    matcher: &Matcher,
) -> Result<(Vec<Option<Pose>>, Vec<Landmark>)> {
    let mut left = Video::open(&recording.join("left.mp4"), &calibration.left)?;
    let mut right = Video::open(&recording.join("right.mp4"), &calibration.right)?;
    let camera_matrix = calibration.left.matrix()?;
    let mut estimates = vec![None; times.len()];
    let mut landmarks = Vec::new();
    let mut previous: Option<Frame> = None;
    let mut anchor: Option<Frame> = None;
    let mut keyframes = Vec::new();
    for index in 0..times.len() {
        let left_gray = left
            .frame()?
            .with_context(|| format!("left video ended at frame {index}"))?;
        let right_gray = right
            .frame()?
            .with_context(|| format!("right video ended at frame {index}"))?;
        let (left_image, right_image) = rayon::join(
            || vision::Image::new(left_gray),
            || vision::Image::new(right_gray),
        );
        let images = Arc::new([left_image?, right_image?]);

        let (pose, mut tracks) = if let Some(last) = &previous {
            let (guess, pose_delta) = predict_pose(times, &estimates, gyro, last.index, index);
            let mut observations = follow(
                last,
                &images,
                &guess,
                &estimates[last.index].unwrap(),
                calibration,
                &landmarks,
            )?;
            if let Some(anchor) = &anchor
                && (2..ANCHOR_INTERVAL).contains(&(index - anchor.index))
            {
                refine_from_anchor(anchor, &images, &mut observations, calibration)?;
            }
            let correspondences = |tracks: &[ActiveTrack]| -> Vec<_> {
                tracks
                    .iter()
                    .map(|t| (landmarks[t.id].world, t.pixels[0]))
                    .collect()
            };
            let mut pose = vision::pnp(&correspondences(&observations), &camera_matrix)?;
            if pose.is_none() {
                // Retry without the predicted displacement if the IMU or motion prior was wrong.
                observations = follow(
                    last,
                    &images,
                    &estimates[last.index].unwrap(),
                    &estimates[last.index].unwrap(),
                    calibration,
                    &landmarks,
                )?;
                pose = vision::pnp(&correspondences(&observations), &camera_matrix)?;
            }
            let Some(camera_from_world) = pose else {
                continue;
            };
            let camera_from_world =
                bundle::refine_pose(calibration, camera_from_world, &observations, &landmarks);
            let world_from_camera = camera_from_world.inverse();
            if (world_from_camera.translation.vector - guess.translation.vector).norm()
                > 0.2 + pose_delta
                || guess.rotation.angle_to(&world_from_camera.rotation) > 0.35 + pose_delta
            {
                continue;
            }
            observations.retain(|t| {
                let point = &landmarks[t.id];
                index - point.observations[0].frame < TRACK_AGE
                    && valid_reprojection(
                        calibration,
                        &camera_from_world,
                        point.world,
                        t.pixels,
                        3.5,
                    )
            });
            (world_from_camera, observations)
        } else {
            (Pose::identity(), Vec::new())
        };

        let needed = TRACK_TARGET.saturating_sub(tracks.len());
        if needed >= 55 {
            seed(
                calibration,
                matcher,
                &images,
                index,
                &pose,
                &mut tracks,
                &mut landmarks,
            )?;
        }
        if previous.is_none() && tracks.len() < 8 {
            // Start at the first textured stereo pair. Leading poses are held during export.
            tracks.clear();
            landmarks.clear();
            continue;
        }
        // Keep a viable source frame for the next stereo pair.
        if tracks.len() < 8 {
            continue;
        }
        estimates[index] = Some(pose);
        for t in tracks.iter() {
            let point = &mut landmarks[t.id];
            if point.observations.last().map(|o| o.frame) != Some(index) {
                point.observations.push(Observation {
                    frame: index,
                    pixels: t.pixels,
                    weight: 1.0,
                });
            }
        }
        if anchor.is_none() || index % ANCHOR_INTERVAL == 0 {
            anchor = Some(Frame {
                index,
                images: images.clone(),
                tracks: tracks.clone(),
            });
        }
        if index % KEYFRAME_INTERVAL == 0 {
            keyframes.push(Frame {
                index,
                images: images.clone(),
                tracks: tracks.clone(),
            });
        }
        previous = Some(Frame {
            index,
            images,
            tracks,
        });
    }
    ensure!(
        left.frame()?.is_none() && right.frame()?.is_none(),
        "video has more frames than timestamps.csv"
    );
    ensure!(
        previous.is_some(),
        "could not initialize stereo tracking from any frame"
    );
    keyframes::add_tracks(
        &keyframes,
        &estimates,
        &mut landmarks,
        calibration,
        matcher,
        &camera_matrix,
    )?;
    add_revisits(
        &keyframes,
        &estimates,
        &mut landmarks,
        calibration,
        &camera_matrix,
    )?;
    Ok((estimates, landmarks))
}

fn predict_pose(
    times: &[f64],
    poses: &[Option<Pose>],
    gyro: Option<&Gyro>,
    last: usize,
    index: usize,
) -> (Pose, f64) {
    let mut predicted = poses[last].unwrap();
    let mut movement = 0.0;
    if let Some((i, older)) = poses[..last]
        .iter()
        .enumerate()
        .rev()
        .find_map(|(i, p)| p.map(|p| (i, p)))
    {
        let rate = ((times[index] - times[last]) / (times[last] - times[i])).min(3.0);
        let shift = (predicted.translation.vector - older.translation.vector) * rate;
        predicted.translation.vector += shift;
        movement = shift.norm();
    }
    if let Some(turn) = gyro.and_then(|g| g.relative(times[last], times[index])) {
        predicted.rotation *= turn;
    }
    (predicted, movement)
}

fn project(calibration: &Calibration, point: Point3<f64>) -> Option<[Point2f; 2]> {
    if point.z <= 0.01 {
        return None;
    }
    let left = calibration.left.project(point);
    let right = calibration
        .right
        .project(point - Vector3::x() * calibration.baseline().unwrap());
    Some([
        Point2f::new(left.x as f32, left.y as f32),
        Point2f::new(right.x as f32, right.y as f32),
    ])
}

fn follow(
    source: &Frame,
    images: &[vision::Image; 2],
    predicted: &Pose,
    last_pose: &Pose,
    calibration: &Calibration,
    landmarks: &[Landmark],
) -> Result<Vec<ActiveTrack>> {
    let a = last_pose.inverse();
    let b = predicted.inverse();
    let pixels: [Vec<_>; 2] =
        std::array::from_fn(|side| source.tracks.iter().map(|t| t.pixels[side]).collect());
    let mut guesses = pixels.clone();
    for (i, track) in source.tracks.iter().enumerate() {
        let world = &landmarks[track.id].world;
        if let (Some(from), Some(to)) = (
            project(calibration, a * world),
            project(calibration, b * world),
        ) {
            for side in 0..2 {
                guesses[side][i].x += to[side].x - from[side].x;
                guesses[side][i].y += to[side].y - from[side].y;
            }
        }
    }
    let flow = |side: usize| {
        vision::flow(
            &source.images[side],
            &images[side],
            &pixels[side],
            Some(&guesses[side]),
            2,
            24.0,
            0.5,
        )
    };
    let (left, right) = rayon::join(|| flow(0), || flow(1));
    Ok(source
        .tracks
        .iter()
        .zip(left?)
        .zip(right?)
        .filter_map(|((t, l), r)| {
            let pixels = [l?, r?];
            calibration.triangulate(pixels[0], pixels[1])?;
            Some(ActiveTrack { id: t.id, pixels })
        })
        .collect())
}

/// Re-find stable patches from a fixed frame so repeated resampling cannot accumulate drift.
fn refine_from_anchor(
    anchor: &Frame,
    images: &[vision::Image; 2],
    tracks: &mut [ActiveTrack],
    calibration: &Calibration,
) -> Result<()> {
    let shared: Vec<_> = tracks
        .iter()
        .enumerate()
        .filter_map(|(index, track)| {
            let source = anchor
                .tracks
                .binary_search_by_key(&track.id, |t| t.id)
                .ok()?;
            Some((index, anchor.tracks[source].pixels, track.pixels))
        })
        .collect();
    let flow = |side: usize| {
        let source: Vec<_> = shared.iter().map(|(_, s, _)| s[side]).collect();
        let guesses: Vec<_> = shared.iter().map(|(_, _, g)| g[side]).collect();
        vision::flow(
            &anchor.images[side],
            &images[side],
            &source,
            Some(&guesses),
            1,
            14.0,
            0.27,
        )
    };
    let (left, right) = rayon::join(|| flow(0), || flow(1));
    for (((index, _, before), l), r) in shared.into_iter().zip(left?).zip(right?) {
        let after = [l, r];
        let pixels = std::array::from_fn(|side| {
            after[side]
                .filter(|&p| vision::distance_squared(p, before[side]) < 0.8 * 0.8)
                .unwrap_or(before[side])
        });
        if calibration.triangulate(pixels[0], pixels[1]).is_some() {
            tracks[index].pixels = pixels;
        }
    }
    Ok(())
}

fn seed(
    calibration: &Calibration,
    matcher: &Matcher,
    images: &[vision::Image; 2],
    index: usize,
    pose: &Pose,
    tracks: &mut Vec<ActiveTrack>,
    landmarks: &mut Vec<Landmark>,
) -> Result<()> {
    let needed = TRACK_TARGET - tracks.len();
    let corners = vision::corners(
        &images[0].gray,
        tracks.iter().map(|t| t.pixels[0]),
        2 * needed,
    )?;
    for (_, pixels, local) in match_stereo(calibration, matcher, images, &corners)? {
        let l = pixels[0];
        let gray = *images[0]
            .gray
            .at_2d::<u8>(l.y.round() as i32, l.x.round() as i32)?;
        tracks.push(ActiveTrack {
            id: landmarks.len(),
            pixels,
        });
        landmarks.push(Landmark {
            world: pose * local,
            gray,
            observations: vec![Observation {
                frame: index,
                pixels,
                weight: 1.0,
            }],
        });
        if tracks.len() >= TRACK_TARGET {
            break;
        }
    }
    Ok(())
}

type StereoObservation = ([Point2f; 2], Point3<f64>);
type StereoMatch = (usize, [Point2f; 2], Point3<f64>);

fn match_stereo(
    calibration: &Calibration,
    matcher: &Matcher,
    images: &[vision::Image; 2],
    corners: &[Point2f],
) -> Result<Vec<StereoMatch>> {
    let l = &calibration.left;
    let r = &calibration.right;
    let max_disparity = ((l.fx * calibration.baseline().unwrap() / 0.14) as i32).min(l.width / 3);
    let offset = Point2f::new((r.cx - l.cx) as f32, (r.cy - l.cy) as f32);
    let guesses = matcher.guesses(
        [&images[0].gray, &images[1].gray],
        corners,
        offset,
        max_disparity,
    )?;
    let left: Vec<_> = guesses.iter().map(|&(i, _)| corners[i]).collect();
    let right: Vec<_> = guesses.iter().map(|&(_, r)| r).collect();
    let found = vision::flow(&images[0], &images[1], &left, Some(&right), 0, 22.0, 0.35)?;
    Ok(guesses
        .into_iter()
        .zip(left)
        .zip(found)
        .filter_map(|(((i, _), l), r)| {
            let r = r?;
            Some((i, [l, r], calibration.triangulate(l, r)?))
        })
        .collect())
}

fn valid_reprojection(
    calibration: &Calibration,
    camera_from_world: &Pose,
    point: Point3<f64>,
    pixels: [Point2f; 2],
    limit: f32,
) -> bool {
    project(calibration, camera_from_world * point).is_some_and(|predicted| {
        predicted
            .into_iter()
            .zip(pixels)
            .all(|(a, b)| vision::distance_squared(a, b) < limit * limit)
    })
}

fn add_revisits(
    keyframes: &[Frame],
    poses: &[Option<Pose>],
    landmarks: &mut [Landmark],
    calibration: &Calibration,
    camera_matrix: &Mat,
) -> Result<()> {
    for (i, target) in keyframes.iter().enumerate() {
        let pose = poses[target.index].unwrap();
        let camera_from_world = pose.inverse();
        let mut candidates: Vec<_> = keyframes[..i]
            .iter()
            .filter_map(|source| {
                let source_pose = poses[source.index].unwrap();
                let distance = (source_pose.translation.vector - pose.translation.vector).norm();
                let angle = source_pose.rotation.angle_to(&pose.rotation);
                (target.index - source.index > TRACK_AGE && distance < 0.20 && angle < 0.30)
                    .then_some((source, distance + 0.4 * angle))
            })
            .collect();
        candidates.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut used = Vec::new();
        for (source, _) in candidates {
            if used
                .iter()
                .any(|&index: &usize| index.abs_diff(source.index) < 3 * KEYFRAME_INTERVAL)
            {
                continue;
            }
            used.push(source.index);
            let correspondences: Vec<_> = source
                .tracks
                .iter()
                .filter_map(|t| {
                    let landmark = &landmarks[t.id];
                    if landmark.observations.last()?.frame == target.index
                        || landmark.observations.len() < 3
                    {
                        return None;
                    }
                    let predicted = project(calibration, camera_from_world * landmark.world)?;
                    (0..2)
                        .all(|side| {
                            vision::inside(&target.images[side].gray, predicted[side], 10.0)
                        })
                        .then_some((t, predicted))
                })
                .collect();
            let flow = |side: usize| {
                let from: Vec<_> = correspondences
                    .iter()
                    .map(|(t, _)| t.pixels[side])
                    .collect();
                let guess: Vec<_> = correspondences.iter().map(|(_, p)| p[side]).collect();
                vision::flow(
                    &source.images[side],
                    &target.images[side],
                    &from,
                    Some(&guess),
                    2,
                    14.0,
                    0.28,
                )
            };
            let (left, right) = rayon::join(|| flow(0), || flow(1));
            let found: Vec<_> = correspondences
                .iter()
                .zip(left?)
                .zip(right?)
                .filter_map(|(((t, guess), l), r)| {
                    let pixels = [l?, r?];
                    calibration.triangulate(pixels[0], pixels[1])?;
                    (pixels
                        .into_iter()
                        .zip(*guess)
                        .all(|(a, b)| vision::distance_squared(a, b) < 20.0f32.powi(2)))
                    .then_some((t.id, pixels))
                })
                .collect();
            if found.len() >= 18 {
                let input: Vec<_> = found
                    .iter()
                    .map(|&(id, pixels)| (landmarks[id].world, pixels[0]))
                    .collect();
                if let Some(loop_pose) = vision::pnp(&input, camera_matrix)? {
                    let loop_world = loop_pose.inverse();
                    if (pose.translation.vector - loop_world.translation.vector).norm() < 0.08
                        && pose.rotation.angle_to(&loop_world.rotation) < 0.10
                    {
                        let inliers: Vec<_> = found
                            .into_iter()
                            .filter(|&(id, pixels)| {
                                valid_reprojection(
                                    calibration,
                                    &loop_pose,
                                    landmarks[id].world,
                                    pixels,
                                    2.5,
                                )
                            })
                            .collect();
                        if inliers.len() >= 16 {
                            for (id, pixels) in inliers {
                                landmarks[id].observations.push(Observation {
                                    frame: target.index,
                                    pixels,
                                    weight: 2.0,
                                });
                            }
                        }
                    }
                }
            }
            if used.len() >= 3 {
                break;
            }
        }
    }
    Ok(())
}

fn interpolate(times: &[f64], poses: &mut [Option<Pose>]) -> usize {
    let missing = poses.iter().filter(|p| p.is_none()).count();
    let mut last: Option<(usize, Pose)> = None;
    for next in 0..poses.len() {
        if let Some(to) = poses[next] {
            if let Some((i, from)) = last {
                for j in (i + 1)..next {
                    let fraction = (times[j] - times[i]) / (times[next] - times[i]);
                    poses[j] = Some(Pose::from_parts(
                        Translation3::from(
                            from.translation
                                .vector
                                .lerp(&to.translation.vector, fraction),
                        ),
                        from.rotation.slerp(&to.rotation, fraction),
                    ));
                }
            } else {
                poses[..next].fill(Some(to));
            }
            last = Some((next, to));
        }
    }
    if let Some((i, pose)) = last {
        poses[i + 1..].fill(Some(pose));
    }
    missing
}

fn write_outputs(
    recording: &Path,
    output: &Path,
    times: &[f64],
    poses: &[Option<Pose>],
    cloud: &[&Landmark],
) -> Result<()> {
    ensure!(
        !cloud.is_empty(),
        "no stereo landmarks survived in multiple frames"
    );
    fs::create_dir_all(output)?;
    let output = output.canonicalize()?;
    ensure!(
        output != recording.canonicalize()?,
        "choose an output directory separate from the input recording"
    );
    let mut trajectory = tempfile::NamedTempFile::new_in(&output)?;
    let mut pointcloud = tempfile::NamedTempFile::new_in(&output)?;
    {
        let mut file = BufWriter::new(trajectory.as_file_mut());
        for (&time, pose) in times.iter().zip(poses) {
            let pose = pose.context("missing pose after interpolation")?;
            let p = pose.translation.vector;
            let q = pose.rotation.quaternion();
            writeln!(
                file,
                "{time} {:.10} {:.10} {:.10} {:.10} {:.10} {:.10} {:.10}",
                p.x, p.y, p.z, q.i, q.j, q.k, q.w
            )?;
        }
        file.flush()?;
    }
    {
        let mut file = BufWriter::new(pointcloud.as_file_mut());
        writeln!(
            file,
            "ply\nformat ascii 1.0\nelement vertex {}",
            cloud.len()
        )?;
        writeln!(
            file,
            "property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header"
        )?;
        for p in cloud {
            writeln!(
                file,
                "{:.7} {:.7} {:.7} {} {} {}",
                p.world.x, p.world.y, p.world.z, p.gray, p.gray, p.gray
            )?;
        }
        file.flush()?;
    }
    trajectory.persist(output.join("trajectory.txt"))?;
    pointcloud.persist(output.join("pointcloud.ply"))?;
    Ok(())
}
