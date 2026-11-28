use std::path::Path;

use anyhow::{Result, ensure};
use macroquad::prelude::*;
use nalgebra::Point3;

use crate::score::{self, Sample};

use super::scene::world;

pub(super) const COLOR: Color = color_u8!(88, 223, 221, 255);

pub(super) struct Reference {
    pub path: Vec<Vec3>,
    pub errors: Vec<TimedError>,
    pub peak_m: f64,
}

pub(super) struct TimedError {
    pub seconds: f64,
    pub position_m: f64,
    pub orientation_deg: f64,
}

impl Reference {
    pub fn load(recording: &Path, estimate: &[Sample]) -> Result<Option<Self>> {
        let path = recording.join("trajectory.txt");
        if !path.try_exists()? {
            return Ok(None);
        }
        let reference = score::read(&path)?;
        let comparison = score::compare(&reference, estimate)?;
        let start_ms = estimate[0].timestamp_ms;
        let end_ms = estimate.last().unwrap().timestamp_ms;
        let duration = (end_ms - start_ms) / 1000.0;
        let errors: Vec<_> = comparison
            .frames
            .into_iter()
            .filter(|error| {
                error.timestamp_ms >= start_ms - 1.0 && error.timestamp_ms <= end_ms + 1.0
            })
            .map(|error| TimedError {
                seconds: ((error.timestamp_ms - start_ms) / 1000.0).clamp(0.0, duration),
                position_m: error.position_m,
                orientation_deg: error.orientation_deg,
            })
            .collect();
        let path: Vec<_> = reference
            .iter()
            .map(|sample| {
                let position =
                    comparison.reference_to_estimate * Point3::from(sample.pose.translation.vector);
                world(position.x as f32, position.y as f32, position.z as f32)
            })
            .collect();
        ensure!(
            path.iter().all(|point| point.is_finite())
                && errors.iter().all(|error| {
                    error.position_m.is_finite() && error.orientation_deg.is_finite()
                }),
            "reference trajectory is outside the viewer's numeric range"
        );
        let peak_m = errors
            .iter()
            .map(|error| error.position_m)
            .fold(0.0, f64::max);
        Ok(Some(Self {
            path,
            errors,
            peak_m,
        }))
    }

    pub fn error_at(&self, seconds: f64) -> Option<&TimedError> {
        let next = self.errors.partition_point(|entry| entry.seconds < seconds);
        let previous = next.checked_sub(1).and_then(|i| self.errors.get(i));
        [previous, self.errors.get(next)]
            .into_iter()
            .flatten()
            .min_by(|a, b| {
                (a.seconds - seconds)
                    .abs()
                    .total_cmp(&(b.seconds - seconds).abs())
            })
            .filter(|error| (error.seconds - seconds).abs() <= 0.001 + 1e-9)
    }
}
