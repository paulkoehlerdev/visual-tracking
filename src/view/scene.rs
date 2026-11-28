use std::{fs::File, io, path::Path};

use anyhow::{Context, Result, ensure};
use macroquad::prelude::*;
use nalgebra::{Point3, Vector3};

use crate::{
    calibration::{Calibration, Camera},
    observations::{self, LandmarkObservation},
    score::{self, Pose},
};

use super::{
    Layers,
    cloud::{self, Point},
    highlight::{self, Observation},
    reference::{self, Reference},
};

pub(super) const PATH: Color = color_u8!(170, 190, 255, 255);
pub(super) const LEFT: Color = color_u8!(103, 214, 181, 255);
pub(super) const RIGHT: Color = color_u8!(244, 158, 128, 255);
const CAMERA_STROKE: f32 = 2.0;

pub(super) struct Frame {
    pub seconds: f64,
    left: Frustum,
    right: Frustum,
}

pub(super) struct Scene {
    pub frames: Vec<Frame>,
    pub points: Vec<Point>,
    pub observations: Option<Vec<Vec<Observation>>>,
    pub reference: Option<Reference>,
    pub image_size: Vec2,
    pub name: String,
    pub view_basis: Mat3,
    pub center: Vec3,
    pub radius: f32,
    pub rig_center: Vec3,
    pub rig_radius: f32,
}

struct Frustum {
    origin: Vec3,
    corners: [Vec3; 4],
}

impl Scene {
    pub fn load(output: &Path, recording: &Path) -> Result<Self> {
        let samples = score::read(&output.join("trajectory.txt"))?;
        let cloud_path = output.join("pointcloud.ply");
        let points = cloud::read(&cloud_path)?
            .with_context(|| format!("missing {}", cloud_path.display()))?;
        let calibration = Calibration::read(recording)?;
        let image_size = vec2(
            calibration.left.width as f32,
            calibration.left.height as f32,
        );
        let observations = read_observations(output, samples.len(), points.len())?;
        let baseline = calibration.baseline().context("missing stereo baseline")?;
        let depth = baseline * 1.15;
        let start = samples[0].timestamp_ms;
        let view_basis = view_basis(&samples[0].pose);
        let frames: Vec<_> = samples
            .iter()
            .map(|sample| Frame {
                seconds: (sample.timestamp_ms - start) / 1000.0,
                left: Frustum::new(&sample.pose, &calibration.left, depth),
                right: Frustum::new(
                    &(sample.pose * Pose::translation(baseline, 0.0, 0.0)),
                    &calibration.right,
                    depth,
                ),
            })
            .collect();
        ensure!(
            frames.iter().all(|frame| frame.seconds.is_finite()
                && frame.left.is_finite()
                && frame.right.is_finite()),
            "trajectory is outside the viewer's numeric range"
        );
        let reference = match Reference::load(recording, &samples) {
            Ok(reference) => reference,
            Err(error) => {
                eprintln!("Cannot load reference trajectory: {error:#}");
                None
            }
        };
        let observations = observations.map(|rows| highlight::prepare(rows, &frames, points.len()));
        let (center, radius) = bounds(&frames, &points);
        let (rig_center, rig_radius) = bounds(&frames, &[]);
        ensure!(
            center.is_finite() && radius.is_finite(),
            "scene is outside the viewer's numeric range"
        );
        let name = recording
            .file_name()
            .or_else(|| output.file_name())
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| recording.display().to_string());
        Ok(Self {
            frames,
            points,
            observations,
            reference,
            image_size,
            name,
            view_basis,
            center,
            radius,
            rig_center,
            rig_radius,
        })
    }

    pub fn duration(&self) -> f64 {
        self.frames.last().unwrap().seconds
    }

    pub fn frame_at(&self, seconds: f64) -> usize {
        let next = self.frames.partition_point(|frame| frame.seconds < seconds);
        let previous = next.saturating_sub(1);
        let next = next.min(self.frames.len() - 1);
        if seconds - self.frames[previous].seconds < self.frames[next].seconds - seconds {
            previous
        } else {
            next
        }
    }

    pub fn draw(
        &self,
        camera: &Camera3D,
        height: f32,
        current: usize,
        layers: &Layers,
        strokes: &mut Strokes,
    ) {
        strokes.begin(camera, height);
        if layers.reference
            && let Some(reference) = &self.reference
        {
            for segment in reference.path.windows(2) {
                strokes.line(segment[0], segment[1], reference::COLOR, 2.0);
            }
        }
        let elapsed = self.frames[..=current].windows(2);
        let remaining = self.frames[current..].windows(2);
        for (segments, color) in [(elapsed, PATH), (remaining, tint(PATH, 0.71))] {
            for segment in segments {
                strokes.line(segment[0].left.origin, segment[1].left.origin, color, 2.5);
            }
        }
        if layers.cameras {
            self.frames[current].draw(strokes);
        }
        strokes.flush();
    }
}

fn read_observations(
    output: &Path,
    frame_count: usize,
    landmark_count: usize,
) -> Result<Option<Vec<Vec<LandmarkObservation>>>> {
    let path = output.join(observations::FILE_NAME);
    let file = match File::open(&path) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error).with_context(|| format!("opening {}", path.display())),
    };
    let mut frames: Vec<_> = (0..frame_count).map(|_| Vec::new()).collect();
    for row in csv::Reader::from_reader(file).deserialize::<LandmarkObservation>() {
        let row = row.with_context(|| format!("reading {}", path.display()))?;
        ensure!(
            row.frame_index < frame_count && row.landmark_index < landmark_count,
            "{} references an unknown frame or landmark",
            path.display()
        );
        ensure!(
            [row.left_x_px, row.left_y_px, row.right_x_px, row.right_y_px]
                .into_iter()
                .flatten()
                .all(f32::is_finite)
                && row.left_x_px.is_some() == row.left_y_px.is_some()
                && row.right_x_px.is_some() == row.right_y_px.is_some()
                && (row.pixel(0).is_some() || row.pixel(1).is_some()),
            "{} contains invalid pixel coordinates",
            path.display()
        );
        frames[row.frame_index].push(row);
    }
    Ok(Some(frames))
}

impl Frame {
    fn draw(&self, strokes: &mut Strokes) {
        self.left.draw(strokes, LEFT);
        self.right.draw(strokes, RIGHT);
        strokes.line(self.left.origin, self.right.origin, LEFT, CAMERA_STROKE);
    }
}

impl Frustum {
    fn new(pose: &Pose, camera: &Camera, depth: f64) -> Self {
        let point = |x, y, z| {
            let p = pose * Point3::new(x, y, z);
            world(p.x as f32, p.y as f32, p.z as f32)
        };
        let width = f64::from(camera.width);
        let height = f64::from(camera.height);
        Self {
            origin: point(0.0, 0.0, 0.0),
            corners: [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)].map(|(u, v)| {
                point(
                    (u - camera.cx) * depth / camera.fx,
                    (v - camera.cy) * depth / camera.fy,
                    depth,
                )
            }),
        }
    }

    fn is_finite(&self) -> bool {
        self.origin.is_finite() && self.corners.iter().all(|point| point.is_finite())
    }

    fn draw(&self, strokes: &mut Strokes, color: Color) {
        for (i, &corner) in self.corners.iter().enumerate() {
            strokes.line(self.origin, corner, color, CAMERA_STROKE);
            strokes.line(corner, self.corners[(i + 1) % 4], color, CAMERA_STROKE);
        }
    }
}

pub(super) struct Strokes {
    mesh: Mesh,
    eye: Vec3,
    forward: Vec3,
    scale: f32,
}

impl Strokes {
    pub fn new() -> Self {
        Self {
            mesh: Mesh {
                vertices: Vec::new(),
                indices: Vec::new(),
                texture: None,
            },
            eye: Vec3::ZERO,
            forward: Vec3::ZERO,
            scale: 0.0,
        }
    }

    fn begin(&mut self, camera: &Camera3D, height: f32) {
        self.eye = camera.position;
        self.forward = (camera.target - camera.position).normalize();
        self.scale = (camera.fovy * 0.5).tan() / height;
    }

    fn line(&mut self, a: Vec3, b: Vec3, color: Color, width: f32) {
        // Face the stroke toward the eye and keep its width stable when zooming.
        let normal = (b - a).cross((a + b) * 0.5 - self.eye).normalize_or_zero();
        let offset =
            |p: Vec3| normal * (p - self.eye).dot(self.forward).max(0.0) * (width * self.scale);
        let (da, db) = (offset(a), offset(b));
        if self.mesh.indices.len() >= 4_800 {
            self.flush();
        }
        let start = self.mesh.vertices.len() as u16;
        self.mesh
            .vertices
            .extend([a - da, a + da, b + db, b - db].map(|p| Vertex::new2(p, Vec2::ZERO, color)));
        self.mesh
            .indices
            .extend([start, start + 1, start + 2, start, start + 2, start + 3]);
    }

    fn flush(&mut self) {
        if !self.mesh.indices.is_empty() {
            draw_mesh(&self.mesh);
            self.mesh.vertices.clear();
            self.mesh.indices.clear();
        }
    }
}

fn tint(color: Color, factor: f32) -> Color {
    Color::new(color.r * factor, color.g * factor, color.b * factor, 1.0)
}

pub(super) fn world(x: f32, y: f32, z: f32) -> Vec3 {
    // OpenCV uses +Y down and +Z forward. Rotate about +X for a Y-up scene.
    vec3(x, -y, -z)
}

fn view_basis(pose: &Pose) -> Mat3 {
    let axis = |direction: Vector3<f64>| {
        let v = pose.rotation * direction;
        world(v.x as f32, v.y as f32, v.z as f32)
    };
    // Use the first camera's image axes and look along its optical axis.
    Mat3::from_cols(axis(Vector3::x()), axis(-Vector3::y()), axis(-Vector3::z()))
}

fn bounds(frames: &[Frame], cloud: &[Point]) -> (Vec3, f32) {
    let mut min = Vec3::splat(f32::MAX);
    let mut max = Vec3::splat(f32::MIN);
    for frame in frames {
        for frustum in [&frame.left, &frame.right] {
            for p in frustum.corners.iter().chain([&frustum.origin]) {
                min = min.min(*p);
                max = max.max(*p);
            }
        }
    }
    // Keep isolated, distant points from dominating the initial framing.
    if !cloud.is_empty() {
        let mut coords = Vec::with_capacity(cloud.len());
        for axis in 0..3 {
            coords.clear();
            coords.extend(cloud.iter().map(|p| p.position[axis]));
            coords.sort_unstable_by(f32::total_cmp);
            let trim = coords.len() / 50;
            min[axis] = min[axis].min(coords[trim]);
            max[axis] = max[axis].max(coords[coords.len() - 1 - trim]);
        }
    }
    let center = (min + max) * 0.5;
    let radius = (max - min).length() * 0.5;
    (center, radius.max(0.1))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fit_view_uses_the_camera_forward_and_image_up_axes() {
        let mut pose = Pose::translation(4.0, 2.0, -1.0);
        pose.rotation = nalgebra::UnitQuaternion::from_euler_angles(0.6, -0.4, 1.3);
        let basis = view_basis(&pose);
        let look = pose * Point3::new(0.0, 0.0, 1.0) - pose.translation.vector;
        let up = pose * Point3::new(0.0, -1.0, 0.0) - pose.translation.vector;
        assert!(
            (-basis.z_axis).abs_diff_eq(world(look.x as f32, look.y as f32, look.z as f32), 1e-6)
        );
        assert!(
            basis
                .y_axis
                .abs_diff_eq(world(up.x as f32, up.y as f32, up.z as f32), 1e-6)
        );
    }

    #[cfg(feature = "tracking")]
    #[test]
    fn loads_observations_from_one_or_both_cameras() -> Result<()> {
        let directory = tempfile::tempdir()?;
        std::fs::write(
            directory.path().join(observations::FILE_NAME),
            "frame_index,landmark_index,left_x_px,left_y_px,right_x_px,right_y_px,sift\n\
             0,0,21,14,16,14,true\n\
             1,0,,,17,15,false\n",
        )?;
        let frames = read_observations(directory.path(), 2, 1)?.unwrap();
        assert_eq!(frames[0][0].pixel(0), Some([21.0, 14.0]));
        assert_eq!(frames[0][0].pixel(1), Some([16.0, 14.0]));
        assert_eq!(frames[1][0].pixel(0), None);
        assert_eq!(frames[1][0].pixel(1), Some([17.0, 15.0]));
        Ok(())
    }
}
