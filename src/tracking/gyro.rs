use std::path::Path;

use anyhow::{Result, ensure};
use nalgebra::{Matrix4, UnitQuaternion, Vector3};
use serde::Deserialize;

use super::{Pose, dataset::Calibration};

#[derive(Deserialize)]
struct Row {
    timestamp_ms: f64,
    gx: f64,
    gy: f64,
    gz: f64,
}

pub(super) struct Gyro {
    times: Vec<f64>,
    rotations: Vec<UnitQuaternion<f64>>,
}

impl Gyro {
    pub fn read(folder: &Path, calibration: &Calibration) -> Result<Option<Self>> {
        let Some(transform) = &calibration.imu_to_left_camera else {
            return Ok(None);
        };
        let path = folder.join("imu.csv");
        if !path.try_exists()? {
            return Ok(None);
        }

        let camera_from_imu = Matrix4::from_row_slice(&transform.matrix_4x4_rowmajor);
        let rotation = camera_from_imu.fixed_view::<3, 3>(0, 0);
        let mut reader = csv::Reader::from_path(path)?;
        let mut rows = reader
            .deserialize::<Row>()
            .collect::<std::result::Result<Vec<_>, _>>()?;
        ensure!(
            rows.iter().all(|r| [r.timestamp_ms, r.gx, r.gy, r.gz]
                .iter()
                .all(|v| v.is_finite())),
            "IMU samples must be finite"
        );
        rows.sort_by(|a, b| a.timestamp_ms.total_cmp(&b.timestamp_ms));
        rows.dedup_by(|a, b| a.timestamp_ms == b.timestamp_ms);
        if rows.len() < 2 {
            return Ok(None);
        }
        let rate = |r: &Row| {
            rotation * Vector3::new(r.gx.to_radians(), r.gy.to_radians(), r.gz.to_radians())
        };
        let mut rotations = vec![UnitQuaternion::identity()];
        for pair in rows.windows(2) {
            let dt = (pair[1].timestamp_ms - pair[0].timestamp_ms) * 0.001;
            let increment =
                UnitQuaternion::from_scaled_axis((rate(&pair[0]) + rate(&pair[1])) * (0.5 * dt));
            rotations.push(*rotations.last().unwrap() * increment);
        }
        Ok(Some(Self {
            times: rows.iter().map(|r| r.timestamp_ms).collect(),
            rotations,
        }))
    }

    fn orientation(&self, time: f64) -> Option<UnitQuaternion<f64>> {
        let next = self.times.partition_point(|&value| value < time);
        if self.times.get(next) == Some(&time) {
            return Some(self.rotations[next]);
        }
        if next == 0 || next == self.times.len() {
            return None;
        }
        let before = self.times[next - 1];
        let dt = self.times[next] - before;
        Some(self.rotations[next - 1].slerp(&self.rotations[next], (time - before) / dt))
    }

    pub fn relative(&self, start: f64, end: f64) -> Option<UnitQuaternion<f64>> {
        Some(self.orientation(start)?.inverse() * self.orientation(end)?)
    }

    /// Estimate the time shift and constant rate bias from visual rotation, then form adjacent constraints.
    pub fn fit(
        &self,
        times: &[f64],
        world_from_camera: &[Option<Pose>],
    ) -> Vec<(usize, UnitQuaternion<f64>)> {
        let intervals: Vec<_> = times
            .windows(2)
            .enumerate()
            .filter_map(|(i, time)| {
                let a = world_from_camera[i]?;
                let b = world_from_camera[i + 1]?;
                let dt = (time[1] - time[0]) * 0.001;
                (dt < 0.060
                    && time[0] - 35.0 >= self.times[0]
                    && time[1] + 35.0 <= *self.times.last().unwrap())
                .then_some((i, dt, (a.rotation.inverse() * b.rotation).scaled_axis()))
            })
            .collect();
        if intervals.len() < 30 {
            return Vec::new();
        }

        let mut best = (f64::INFINITY, Vec::new());
        for offset in (-35..=35).step_by(2) {
            let offset = f64::from(offset);
            let measured: Vec<_> = intervals
                .iter()
                .map(|&(i, _, _)| {
                    self.relative(times[i] + offset, times[i + 1] + offset)
                        .unwrap()
                        .scaled_axis()
                })
                .collect();
            let bias = Vector3::from_fn(|axis, _| {
                median(
                    intervals
                        .iter()
                        .zip(&measured)
                        .map(|(&(_, dt, visual), m)| (visual[axis] - m[axis]) / dt)
                        .collect(),
                )
            });
            let residuals = intervals
                .iter()
                .zip(&measured)
                .map(|(&(_, dt, visual), m)| (visual - m - bias * dt).norm())
                .collect();
            let error = median(residuals);
            if error < best.0 {
                best = (
                    error,
                    intervals
                        .iter()
                        .zip(measured)
                        .map(|(&(i, dt, _), m)| {
                            (i, UnitQuaternion::from_scaled_axis(m + bias * dt))
                        })
                        .collect(),
                );
            }
        }
        best.1
    }
}

fn median(mut values: Vec<f64>) -> f64 {
    let middle = values.len() / 2;
    *values.select_nth_unstable_by(middle, f64::total_cmp).1
}
