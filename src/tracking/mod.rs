mod bundle;
mod dataset;
mod gyro;
mod matching;
mod reconstruct;
mod refine;
mod rootsift;
#[cfg(target_os = "macos")]
mod rootsift_metal;
mod vision;

use std::{
    fs,
    io::{BufWriter, Write},
    path::Path,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use nalgebra::{Point3, Translation3, UnitQuaternion};
use opencv::core::{self, Mat, Point2f};
use opencv::prelude::{MatTraitConst, MatTraitConstManual};
use rayon::prelude::*;

opencv::opencv_branch_5! {
    use opencv::geometry::{self, find_homography_1 as find_homography};
}
opencv::not_opencv_branch_5! {
    use opencv::calib3d::{self as geometry, find_homography};
}

use crate::{
    calibration::Calibration,
    observations::{self, LandmarkObservation},
    score::Pose,
};

use dataset::Video;
use gyro::{Gyro, SynchronizedGyro};
use reconstruct::Reconstruction;

#[derive(Clone, Copy)]
struct Observation {
    frame: usize,
    pixels: [Option<Point2f>; 2],
    pixel_sigma: [f64; 2],
    gray: [u8; 2],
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
    pub image_pairs: usize,
    pub matching_backend: &'static str,
    pub matching_s: f64,
    pub registration_s: f64,
    pub bundle_s: f64,
    pub disparity_offset_px: f64,
    /// Residual radial coefficients in left, right camera order.
    pub radial_k1: [f64; 2],
    pub stereo_capture_timestamps: bool,
    pub gyro_offset_ms: Option<f64>,
    pub gyro_constraints: usize,
}

struct Registration {
    reconstruction: Reconstruction,
    backend: &'static str,
    image_pairs: usize,
    duration: Duration,
}

pub fn run(recording: &Path, output: &Path) -> Result<Run> {
    reconstruct_recording(recording, output, false)
}

pub fn run_with_radial_distortion(recording: &Path, output: &Path) -> Result<Run> {
    reconstruct_recording(recording, output, true)
}

fn reconstruct_recording(
    recording: &Path,
    output: &Path,
    refine_radial_distortion: bool,
) -> Result<Run> {
    let calibration = Calibration::read(recording)?;
    let (times, stereo_capture_timestamps) = dataset::timestamps(recording)?;
    let gyro = Gyro::read(recording, &calibration)?;
    let videos = [
        Video::open(&recording.join("left.mp4"), &calibration.left)?,
        Video::open(&recording.join("right.mp4"), &calibration.right)?,
    ];

    core::set_num_threads(1)?;
    let start = Instant::now();
    let pairs = matching::image_pairs(times.len());
    eprintln!(
        "Extracting RootSIFT descriptors from {} images",
        2 * times.len()
    );
    let keep_images = std::env::var("VT_REFINE").is_ok();
    let (mut features, images) = load_features(videos, times.len(), keep_images)?;
    let Registration {
        reconstruction: Reconstruction {
            mut poses,
            mut landmarks,
        },
        backend: matching_backend,
        image_pairs,
        duration: registration,
    } = register(&calibration, times.len(), &pairs, &mut features)?;
    drop(features);

    let registered = Instant::now();
    if let Some(images) = &images {
        let sigma = std::env::var("VT_REFINE_SIGMA").ok().and_then(|v| v.parse().ok());
        let stats = refine::refine(&calibration, images, &poses, &mut landmarks, sigma);
        eprintln!(
            "Refined {} observations (mean shift {:.3} px), kept {} SIFT positions, {:.2} s",
            stats.refined,
            stats.shift_sum / stats.refined.max(1) as f64,
            stats.kept,
            registered.elapsed().as_secs_f64()
        );
    }
    drop(images);
    let gyro = gyro.and_then(|gyro| gyro.fit(&times, &poses));
    let gyro_edges = gyro
        .as_ref()
        .map(|gyro| gyro.edges(&times, &poses))
        .unwrap_or_default();
    let bundle_calibration = bundle::adjust(
        &calibration,
        &mut poses,
        &mut landmarks,
        &gyro_edges,
        refine_radial_distortion,
    )?;
    let bundle_s = registered.elapsed().as_secs_f64();
    let sources = fill_poses(&times, &mut poses, gyro.as_ref());
    let interpolated = sources
        .iter()
        .filter(|&&source| source != PoseSource::Tracked)
        .count();
    let cloud: Vec<_> = landmarks.iter().collect();
    write_outputs(recording, output, &times, &poses, &sources, &cloud)?;
    Ok(Run {
        frames: times.len(),
        interpolated,
        points: cloud.len(),
        image_pairs,
        matching_backend,
        matching_s: ((registered - start) - registration).as_secs_f64(),
        registration_s: registration.as_secs_f64(),
        bundle_s,
        disparity_offset_px: bundle_calibration.disparity_offset_px,
        radial_k1: bundle_calibration.radial_k1,
        stereo_capture_timestamps,
        gyro_offset_ms: gyro.as_ref().map(|sync| sync.offset_ms),
        gyro_constraints: gyro_edges.len(),
    })
}

fn load_features(
    mut videos: [Video; 2],
    frames: usize,
    keep_images: bool,
) -> Result<(Vec<rootsift::Features>, Option<refine::Images>)> {
    const BATCH_FRAMES: usize = 16;
    let mut features = Vec::with_capacity(2 * frames);
    let mut images = Vec::<Mat>::with_capacity(2 * BATCH_FRAMES);
    let mut kept = keep_images.then(|| refine::Images { width: 0, height: 0, planes: Vec::with_capacity(2 * frames) });
    for start in (0..frames).step_by(BATCH_FRAMES) {
        for index in start..(start + BATCH_FRAMES).min(frames) {
            for (video, camera) in videos.iter_mut().zip(["left", "right"]) {
                let image = video
                    .frame()?
                    .with_context(|| format!("{camera} video ended at frame {index}"))?;
                images.push(image);
            }
        }
        features.extend(
            images
                .par_iter()
                .map(rootsift::Features::detect)
                .collect::<Result<Vec<_>>>()?,
        );
        if let Some(kept) = &mut kept {
            for image in &images {
                kept.width = image.cols() as usize;
                kept.height = image.rows() as usize;
                kept.planes.push(image.data_bytes()?.to_vec());
            }
        }
        images.clear();
    }
    ensure!(
        videos[0].frame()?.is_none() && videos[1].frame()?.is_none(),
        "video has more frames than timestamps.csv"
    );
    Ok((features, kept))
}

fn register(
    calibration: &Calibration,
    frames: usize,
    pairs: &[[usize; 2]],
    features: &mut [rootsift::Features],
) -> Result<Registration> {
    #[cfg(target_os = "macos")]
    match rootsift_metal::Matcher::new(features).and_then(|mut matcher| {
        match_and_register(
            calibration,
            frames,
            pairs,
            rootsift_metal::BATCH_SIZE,
            "Metal",
            |batch| matcher.match_pairs(batch, features),
        )
    }) {
        Ok(registration) => return Ok(registration),
        Err(error) => eprintln!("Metal RootSIFT registration failed ({error:#}). Using CPU."),
    }

    features
        .par_iter_mut()
        .try_for_each(rootsift::Features::build_index)?;
    match_and_register(calibration, frames, pairs, 512, "CPU", |batch| {
        batch
            .par_iter()
            .map(|&[a, b]| features[a].match_to(&features[b]))
            .collect()
    })
}

fn match_and_register(
    calibration: &Calibration,
    frames: usize,
    pairs: &[[usize; 2]],
    batch_size: usize,
    backend: &'static str,
    mut match_pairs: impl FnMut(&[[usize; 2]]) -> Result<Vec<Vec<matching::Match>>>,
) -> Result<Registration> {
    let mut graph = matching::Graph::new(frames);
    let mut append_pairs = |graph: &mut matching::Graph, pairs: &[[usize; 2]]| -> Result<()> {
        eprintln!(
            "Matching {} image pairs with RootSIFT on {backend}",
            pairs.len()
        );
        let mut completed = 0;
        let mut next_report = 64;
        for batch in pairs.chunks(batch_size) {
            graph.add_pairs(calibration, batch, match_pairs(batch)?)?;
            completed += batch.len();
            if completed >= next_report {
                eprintln!("Matched {completed}/{} image pairs", pairs.len());
                next_report += 1024;
            }
        }
        Ok(())
    };
    append_pairs(&mut graph, pairs)?;
    let mut image_pairs = pairs.len();
    if std::env::var("VT_DENSE").is_ok() {
        let extra = matching::recovery_pairs(frames, pairs);
        append_pairs(&mut graph, &extra)?;
        image_pairs += extra.len();
    }
    let tracks = graph.tracks();
    let start = Instant::now();
    let mut reconstruction = reconstruct::run(calibration, frames, tracks);
    let mut duration = start.elapsed();
    if reconstruction.is_err() {
        let extra_pairs = matching::recovery_pairs(frames, pairs);
        if !extra_pairs.is_empty() {
            eprintln!("Initial registration failed. Trying more temporal pairs.");
            append_pairs(&mut graph, &extra_pairs)?;
            image_pairs += extra_pairs.len();
            let tracks = graph.tracks();
            let start = Instant::now();
            reconstruction = reconstruct::run(calibration, frames, tracks);
            duration += start.elapsed();
        }
    }
    Ok(Registration {
        reconstruction: reconstruction?,
        backend,
        image_pairs,
        duration,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PoseSource {
    Tracked,
    Interpolated,
    InterpolatedGyro,
    Held,
    HeldGyro,
}

impl PoseSource {
    fn as_str(self) -> &'static str {
        match self {
            Self::Tracked => "tracked",
            Self::Interpolated => "interpolated",
            Self::InterpolatedGyro => "interpolated_gyro",
            Self::Held => "held",
            Self::HeldGyro => "held_gyro",
        }
    }
}

fn fill_poses(
    times: &[f64],
    poses: &mut [Option<Pose>],
    gyro: Option<&SynchronizedGyro>,
) -> Vec<PoseSource> {
    let mut sources = vec![PoseSource::Tracked; poses.len()];
    let Some(first) = poses.iter().position(Option::is_some) else {
        return sources;
    };
    let mut last = first;
    let hold = |i: usize, anchor: usize, pose: Pose| {
        let turn = gyro.and_then(|g| {
            if i < anchor {
                g.relative(times[i], times[anchor]).map(|q| q.inverse())
            } else {
                g.relative(times[anchor], times[i])
            }
        });
        if let Some(turn) = turn {
            (
                Pose::from_parts(pose.translation, pose.rotation * turn),
                PoseSource::HeldGyro,
            )
        } else {
            (pose, PoseSource::Held)
        }
    };
    let first_pose = poses[first].unwrap();
    for j in 0..first {
        let (pose, source) = hold(j, first, first_pose);
        poses[j] = Some(pose);
        sources[j] = source;
    }
    for next in (first + 1)..poses.len() {
        let Some(to) = poses[next] else {
            continue;
        };
        if next > last + 1 {
            let from = poses[last].unwrap();
            let correction = gyro.and_then(|g| {
                let measured = g.relative(times[last], times[next])?;
                Some((from.rotation.inverse() * to.rotation * measured.inverse()).scaled_axis())
            });
            for j in (last + 1)..next {
                let fraction = (times[j] - times[last]) / (times[next] - times[last]);
                let turn = correction.zip(gyro.and_then(|g| g.relative(times[last], times[j])));
                let rotation = if let Some((correction, measured)) = turn {
                    sources[j] = PoseSource::InterpolatedGyro;
                    from.rotation
                        * UnitQuaternion::from_scaled_axis(correction * fraction)
                        * measured
                } else {
                    sources[j] = PoseSource::Interpolated;
                    from.rotation.slerp(&to.rotation, fraction)
                };
                let position = from
                    .translation
                    .vector
                    .lerp(&to.translation.vector, fraction);
                poses[j] = Some(Pose::from_parts(Translation3::from(position), rotation));
            }
        }
        last = next;
    }
    let last_pose = poses[last].unwrap();
    for j in (last + 1)..poses.len() {
        let (pose, source) = hold(j, last, last_pose);
        poses[j] = Some(pose);
        sources[j] = source;
    }
    sources
}

fn write_outputs(
    recording: &Path,
    output: &Path,
    times: &[f64],
    poses: &[Option<Pose>],
    sources: &[PoseSource],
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
    let mut pose_status = tempfile::NamedTempFile::new_in(&output)?;
    {
        let mut file = BufWriter::new(pose_status.as_file_mut());
        writeln!(file, "timestamp_ms,source")?;
        for (&time, source) in times.iter().zip(sources) {
            writeln!(file, "{time},{}", source.as_str())?;
        }
        file.flush()?;
    }
    let pointcloud = write_cloud(&output, cloud)?;
    let sift_pointcloud = write_cloud(&output, cloud)?;
    let observations = write_observations(&output, cloud)?;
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
    trajectory.persist(output.join("trajectory.txt"))?;
    pose_status.persist(output.join("pose_status.csv"))?;
    pointcloud.persist(output.join("pointcloud.ply"))?;
    sift_pointcloud.persist(output.join("sift_pointcloud.ply"))?;
    observations.persist(output.join(observations::FILE_NAME))?;
    Ok(())
}

fn write_observations(output: &Path, cloud: &[&Landmark]) -> Result<tempfile::NamedTempFile> {
    let mut file = tempfile::NamedTempFile::new_in(output)?;
    {
        let mut csv = csv::Writer::from_writer(file.as_file_mut());
        for (landmark_index, point) in cloud.iter().enumerate() {
            for observation in &point.observations {
                let [left, right] = observation.pixels;
                csv.serialize(LandmarkObservation {
                    frame_index: observation.frame,
                    landmark_index,
                    left_x_px: left.map(|p| p.x),
                    left_y_px: left.map(|p| p.y),
                    right_x_px: right.map(|p| p.x),
                    right_y_px: right.map(|p| p.y),
                    sift: true,
                })?;
            }
        }
        csv.flush()?;
    }
    Ok(file)
}

fn write_cloud(output: &Path, cloud: &[&Landmark]) -> Result<tempfile::NamedTempFile> {
    let mut pointcloud = tempfile::NamedTempFile::new_in(output)?;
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
    drop(file);
    Ok(pointcloud)
}
