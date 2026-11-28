use std::{fs::File, io::BufReader, path::Path};

use anyhow::{Context, Result, ensure};
use nalgebra::Matrix3;
use serde::Deserialize;

#[derive(Deserialize)]
pub(crate) struct Camera {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub width: i32,
    pub height: i32,
    #[serde(default)]
    distortion: Vec<f64>,
}

#[derive(Deserialize)]
struct StereoTransform {
    translation_m: [f64; 3],
    rotation_matrix_3x3_rowmajor: [f64; 9],
}

#[cfg(feature = "tracking")]
#[derive(Deserialize)]
pub(crate) struct ImuTransform {
    pub matrix_4x4_rowmajor: [f64; 16],
}

#[derive(Deserialize)]
pub(crate) struct Calibration {
    pub left: Camera,
    pub right: Camera,
    baseline_m: Option<f64>,
    stereo_transform: Option<StereoTransform>,
    #[cfg(feature = "tracking")]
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
}
