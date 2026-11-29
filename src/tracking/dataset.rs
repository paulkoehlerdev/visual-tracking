use std::{
    io::{BufRead, BufReader, Read},
    path::Path,
    process::{Child, ChildStdout, Command, Stdio},
};

use crate::calibration::{Calibration, Camera};
use anyhow::{Context, Result, ensure};
use nalgebra::{Point3, Vector2};
use opencv::{
    core::{self, Mat},
    prelude::*,
};
use serde::Deserialize;

const MAX_STEREO_SKEW_MS: f64 = 1.0;
pub(super) const MIN_STEREO_DEPTH_M: f64 = 0.14;
pub(super) const MAX_STEREO_DEPTH_M: f64 = 8.0;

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

impl Calibration {
    pub fn triangulate(&self, left: core::Point2f, right: core::Point2f) -> Option<Point3<f64>> {
        let lx = (f64::from(left.x) - self.left.cx) / self.left.fx;
        let rx = (f64::from(right.x) - self.right.cx) / self.right.fx;
        let ly = (f64::from(left.y) - self.left.cy) / self.left.fy;
        let ry = (f64::from(right.y) - self.right.cy) / self.right.fy;
        let disparity = lx - rx;
        if disparity <= 0.0 || (ly - ry).abs() * self.left.fy > 2.5 {
            return None;
        }
        let z = self.baseline()? / disparity;
        (MIN_STEREO_DEPTH_M..MAX_STEREO_DEPTH_M)
            .contains(&z)
            .then(|| Point3::new(lx * z, (ly + ry) * 0.5 * z, z))
    }
}

pub(super) fn timestamps(folder: &Path) -> Result<(Vec<f64>, bool)> {
    let mut reader = csv::Reader::from_path(folder.join("timestamps.csv"))?;
    let headers = reader.headers()?;
    let paired = headers.iter().eq(["timestamp_ms", "right_timestamp_ms"]);
    ensure!(
        paired || headers.iter().eq(["timestamp_ms"]),
        "expected timestamp_ms with optional right_timestamp_ms"
    );
    if paired {
        let pairs = reader
            .deserialize::<(f64, f64)>()
            .collect::<csv::Result<Vec<_>>>()?;
        let (left, right): (Vec<_>, Vec<_>) = pairs.into_iter().unzip();
        validate_timestamps(&left)?;
        validate_timestamps(&right)?;
        validate_stereo_times(&left, &right, "capture")?;
        Ok((left, true))
    } else {
        let left = reader
            .deserialize::<(f64,)>()
            .map(|row| row.map(|v| v.0))
            .collect::<csv::Result<Vec<_>>>()?;
        validate_timestamps(&left)?;
        let left_pts = presentation_times(&folder.join("left.mp4"))?;
        let right_pts = presentation_times(&folder.join("right.mp4"))?;
        validate_stereo_times(&left_pts, &right_pts, "video presentation")?;
        ensure!(
            left.len() == left_pts.len(),
            "videos have {} frames but timestamps.csv has {} rows",
            left_pts.len(),
            left.len()
        );
        Ok((left, false))
    }
}

fn validate_timestamps(times: &[f64]) -> Result<()> {
    ensure!(
        !times.is_empty()
            && times.iter().all(|t| t.is_finite())
            && times.windows(2).all(|t| {
                let difference = t[1] - t[0];
                difference.is_finite() && difference > 0.0
            }),
        "frame timestamps must be finite and strictly increasing"
    );
    Ok(())
}

fn validate_stereo_times(left: &[f64], right: &[f64], kind: &str) -> Result<()> {
    ensure!(
        left.len() == right.len(),
        "left and right {kind} timelines differ in length ({} and {})",
        left.len(),
        right.len()
    );
    for (i, (&left, &right)) in left.iter().zip(right).enumerate() {
        let skew = (left - right).abs();
        ensure!(
            skew <= MAX_STEREO_SKEW_MS,
            "stereo {kind} timestamp skew at row {} is {skew:.3} ms (maximum {MAX_STEREO_SKEW_MS} ms)",
            i + 1
        );
    }
    Ok(())
}

#[derive(Deserialize)]
struct VideoTiming {
    streams: Vec<StreamTiming>,
    packets: Vec<PacketTiming>,
}

#[derive(Deserialize)]
struct StreamTiming {
    time_base: String,
}

#[derive(Deserialize)]
struct PacketTiming {
    pts: i64,
}

fn presentation_times(path: &Path) -> Result<Vec<f64>> {
    let timing = || -> Result<_> {
        let output = Command::new("ffprobe")
            .args([
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=time_base:packet=pts",
                "-of",
                "json",
                "-i",
            ])
            .arg(path)
            .output()
            .context("starting ffprobe. Install it with FFmpeg and put it on PATH")?;
        ensure!(
            output.status.success(),
            "ffprobe failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
        let timing: VideoTiming = serde_json::from_slice(&output.stdout)?;
        let stream = timing.streams.first().context("missing video stream")?;
        let (numerator, denominator) = stream
            .time_base
            .split_once('/')
            .context("invalid video time base")?;
        let milliseconds = numerator.parse::<f64>()? / denominator.parse::<f64>()? * 1000.0;
        ensure!(
            milliseconds.is_finite() && milliseconds > 0.0,
            "invalid video time base"
        );
        let mut times: Vec<_> = timing
            .packets
            .into_iter()
            .map(|p| p.pts as f64 * milliseconds)
            .collect();
        // Packets for B-frames may be listed in decode order.
        times.sort_unstable_by(f64::total_cmp);
        validate_timestamps(&times)?;
        Ok(times)
    };
    timing().with_context(|| format!("reading presentation timestamps from {}", path.display()))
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
        // Extract the luma plane and retain frame boundaries with Y4M.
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
