use std::{
    fs::File,
    io::{BufRead, BufReader, Read},
    path::Path,
    process::{Child, ChildStdout, Command, Stdio},
};

use anyhow::{Context, Result, ensure};
use nalgebra::{Matrix3, Point3, Vector2};
use opencv::{
    core::{self, Mat},
    prelude::*,
};
use serde::Deserialize;

#[derive(Deserialize)]
pub(super) struct Camera {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub width: i32,
    pub height: i32,
    #[serde(default)]
    distortion: Vec<f64>,
}

impl Camera {
    pub fn project(&self, p: Point3<f64>) -> Vector2<f64> {
        Vector2::new(self.fx * p.x / p.z + self.cx, self.fy * p.y / p.z + self.cy)
    }

    pub fn matrix(&self) -> Result<Mat> {
        Ok(Mat::from_slice_2d(&[
            [self.fx, 0.0, self.cx],
            [0.0, self.fy, self.cy],
            [0.0, 0.0, 1.0],
        ])?)
    }
}

#[derive(Deserialize)]
struct StereoTransform {
    translation_m: [f64; 3],
    rotation_matrix_3x3_rowmajor: [f64; 9],
}

#[derive(Deserialize)]
pub(super) struct ImuTransform {
    pub matrix_4x4_rowmajor: [f64; 16],
}

#[derive(Deserialize)]
pub(super) struct Calibration {
    pub left: Camera,
    pub right: Camera,
    baseline_m: Option<f64>,
    stereo_transform: Option<StereoTransform>,
    pub imu_to_left_camera: Option<ImuTransform>,
}

impl Calibration {
    pub fn read(path: &Path) -> Result<Self> {
        let path = path.join("calibration.json");
        let calibration: Self = serde_json::from_reader(BufReader::new(File::open(&path)?))
            .with_context(|| format!("reading {}", path.display()))?;
        let (l, r) = (&calibration.left, &calibration.right);
        ensure!(
            l.width == r.width && l.height == r.height && l.width >= 32 && l.height >= 32,
            "stereo calibration must specify matching image sizes of at least 32 pixels"
        );
        for camera in [l, r] {
            ensure!(
                camera.fx > 0.0
                    && camera.fy > 0.0
                    && [camera.fx, camera.fy, camera.cx, camera.cy]
                        .iter()
                        .all(|v| v.is_finite()),
                "invalid camera intrinsics"
            );
            ensure!(
                camera.distortion.iter().all(|v| v.abs() < 1e-6),
                "the stereo tracker requires rectified images"
            );
        }
        ensure!(
            (l.fx - r.fx).abs() < 1e-3 && (l.fy - r.fy).abs() < 1e-3,
            "rectified cameras must share focal lengths"
        );
        if let Some(stereo) = &calibration.stereo_transform {
            let rotation = Matrix3::from_row_slice(&stereo.rotation_matrix_3x3_rowmajor);
            ensure!(
                (rotation - Matrix3::identity()).norm() < 1e-3
                    && stereo.translation_m[1].abs() < 1e-4
                    && stereo.translation_m[2].abs() < 1e-4,
                "the stereo tracker requires a horizontal baseline and rectified cameras"
            );
        }
        let baseline = calibration.baseline().context("missing stereo baseline")?;
        ensure!(
            baseline.is_finite() && baseline > 0.0,
            "expected a positive stereo baseline"
        );
        Ok(calibration)
    }

    pub fn baseline(&self) -> Option<f64> {
        self.stereo_transform
            .as_ref()
            .map(|t| t.translation_m[0])
            .or(self.baseline_m)
    }

    pub fn triangulate(&self, left: core::Point2f, right: core::Point2f) -> Option<Point3<f64>> {
        let lx = (f64::from(left.x) - self.left.cx) / self.left.fx;
        let rx = (f64::from(right.x) - self.right.cx) / self.right.fx;
        let ly = (f64::from(left.y) - self.left.cy) / self.left.fy;
        let ry = (f64::from(right.y) - self.right.cy) / self.right.fy;
        let disparity = lx - rx;
        if disparity <= 0.0 || (ly - ry).abs() * self.left.fy > 0.9 {
            return None;
        }
        let z = self.baseline()? / disparity;
        (0.14..8.0)
            .contains(&z)
            .then(|| Point3::new(lx * z, (ly + ry) * 0.5 * z, z))
    }
}

pub(super) fn timestamps(folder: &Path) -> Result<Vec<f64>> {
    let mut reader = csv::Reader::from_path(folder.join("timestamps.csv"))?;
    ensure!(
        reader.headers()?.iter().eq(["timestamp_ms"]),
        "expected a timestamp_ms CSV column"
    );
    let values = reader
        .deserialize::<(f64,)>()
        .map(|row| row.map(|v| v.0))
        .collect::<std::result::Result<Vec<_>, _>>()?;
    ensure!(
        !values.is_empty()
            && values.iter().all(|t| t.is_finite())
            && values.windows(2).all(|t| t[0] < t[1]),
        "frame timestamps must be finite and strictly increasing"
    );
    Ok(values)
}

pub(super) struct Video {
    child: Child,
    reader: BufReader<ChildStdout>,
    width: i32,
    height: i32,
    path: String,
}

impl Video {
    pub fn open(path: &Path, camera: &Camera) -> Result<Self> {
        // Y4M gives us the dimensions and frame boundaries. Only the luma plane is written to the pipe.
        let mut child = Command::new("ffmpeg")
            .args([
                "-nostdin",
                "-v",
                "error",
                "-xerror",
                "-threads",
                "2",
                "-filter_threads",
                "1",
                "-i",
            ])
            .arg(path)
            .args([
                "-map",
                "0:v:0",
                "-an",
                "-vf",
                "extractplanes=y",
                "-pix_fmt",
                "gray",
                "-fps_mode",
                "passthrough",
                "-f",
                "yuv4mpegpipe",
                "pipe:1",
            ])
            .stdout(Stdio::piped())
            .spawn()
            .context("starting ffmpeg. Install it and put it on PATH")?;
        let reader = BufReader::new(child.stdout.take().unwrap());
        let mut video = Self {
            child,
            reader,
            width: camera.width,
            height: camera.height,
            path: path.display().to_string(),
        };
        let mut header = String::new();
        video.reader.read_line(&mut header)?;
        let fields: Vec<_> = header.split_whitespace().collect();
        ensure!(
            fields.first() == Some(&"YUV4MPEG2")
                && fields.contains(&"Cmono")
                && fields.contains(&format!("W{}", camera.width).as_str())
                && fields.contains(&format!("H{}", camera.height).as_str()),
            "{}: cannot decode grayscale frames at the calibrated image size",
            video.path
        );
        Ok(video)
    }

    pub fn frame(&mut self) -> Result<Option<Mat>> {
        let mut header = String::new();
        if self.reader.read_line(&mut header)? == 0 {
            ensure!(
                self.child.wait()?.success(),
                "ffmpeg failed for {}",
                self.path
            );
            return Ok(None);
        }
        ensure!(
            header.trim_end() == "FRAME" || header.starts_with("FRAME "),
            "{}: invalid video frame header",
            self.path
        );
        let mut image = Mat::new_rows_cols_with_default(
            self.height,
            self.width,
            core::CV_8UC1,
            core::Scalar::all(0.0),
        )?;
        self.reader
            .read_exact(image.data_bytes_mut()?)
            .with_context(|| format!("reading a frame from {}", self.path))?;
        Ok(Some(image))
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
