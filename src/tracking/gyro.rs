use std::path::Path;

use anyhow::{Context, Result, ensure};
use nalgebra::{Matrix4, UnitQuaternion, Vector3};
use serde::Deserialize;

use super::{Calibration, Pose};

const MAX_OFFSET_MS: i32 = 60;
const MIN_FIT_INTERVALS: usize = 30;
const MAX_FIT_INTERVAL_MS: f64 = 100.0;
const MAX_FIT_FRAMES: usize = 900;
const DROPOUT_INTERVALS: f64 = 2.5;

#[derive(Deserialize)]
struct Row {
    timestamp_ms: f64,
    gx: f64,
    gy: f64,
    gz: f64,
}

pub(super) struct Gyro {
    times: Vec<f64>,
    rates: Vec<Vector3<f64>>,
    segments: Vec<usize>,
    rotations: Vec<UnitQuaternion<f64>>,
}

pub(super) struct SynchronizedGyro {
    gyro: Gyro,
    /// IMU timestamp = camera timestamp + offset_ms.
    pub offset_ms: f64,
}

pub(super) struct GyroEdge {
    pub first: usize,
    pub second: usize,
    pub turn: UnitQuaternion<f64>,
    pub duration_ms: f64,
}

struct FitInterval {
    start: f64,
    end: f64,
    seconds: f64,
    visual: Vector3<f64>,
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
        let rotation = camera_from_imu.fixed_view::<3, 3>(0, 0).into_owned();
        let rotation = if std::env::var("VT_GYRO_INV").is_ok() { rotation.transpose() } else { rotation };
        let mut reader = csv::Reader::from_path(&path)?;
        let (times, rates) = reader
            .deserialize::<Row>()
            .map(|row| {
                let r = row?;
                let rate = rotation
                    * Vector3::new(r.gx.to_radians(), r.gy.to_radians(), r.gz.to_radians());
                Ok((r.timestamp_ms, rate))
            })
            .collect::<csv::Result<Vec<_>>>()?
            .into_iter()
            .unzip();
        Self::new(times, rates).with_context(|| format!("reading {}", path.display()))
    }

    fn new(times: Vec<f64>, rates: Vec<Vector3<f64>>) -> Result<Option<Self>> {
        ensure!(
            times.iter().all(|t| t.is_finite())
                && rates.iter().all(|v| v.iter().all(|x| x.is_finite())),
            "IMU samples must be finite"
        );
        if times.len() < 2 {
            return Ok(None);
        }
        let intervals: Vec<_> = times.windows(2).map(|t| t[1] - t[0]).collect();
        ensure!(
            intervals.iter().all(|dt| dt.is_finite() && *dt > 0.0),
            "IMU timestamps must be strictly increasing"
        );
        let max_gap = DROPOUT_INTERVALS * median(intervals.clone());
        let segments = std::iter::once(0)
            .chain(intervals.into_iter().scan(0, |segment, dt| {
                *segment += usize::from(dt > max_gap);
                Some(*segment)
            }))
            .collect();
        Ok(Some(Self::integrate(times, rates, segments)))
    }

    fn integrate(times: Vec<f64>, rates: Vec<Vector3<f64>>, segments: Vec<usize>) -> Self {
        let mut rotations = Vec::with_capacity(times.len());
        rotations.push(UnitQuaternion::identity());
        for i in 1..times.len() {
            let rotation = if segments[i - 1] == segments[i] {
                let seconds = (times[i] - times[i - 1]) * 0.001;
                rotations[i - 1]
                    * UnitQuaternion::from_scaled_axis((rates[i - 1] + rates[i]) * (0.5 * seconds))
            } else {
                UnitQuaternion::identity()
            };
            rotations.push(rotation);
        }
        Self {
            times,
            rates,
            segments,
            rotations,
        }
    }

    fn sample_at_or_before(&self, time: f64) -> Option<usize> {
        let i = self.times.partition_point(|&t| t <= time).checked_sub(1)?;
        if self.times[i] == time || self.segments.get(i + 1) == Some(&self.segments[i]) {
            Some(i)
        } else {
            None
        }
    }

    fn covered(&self, start: f64, end: f64) -> Option<(usize, usize)> {
        let first = self.sample_at_or_before(start)?;
        let last = self.sample_at_or_before(end)?;
        (start <= end && self.segments[first] == self.segments[last]).then_some((first, last))
    }

    // Integrate the fractional part of a sample interval using interpolated endpoint rates.
    fn increment(&self, i: usize, start: f64, end: f64) -> UnitQuaternion<f64> {
        if start == end {
            return UnitQuaternion::identity();
        }
        let duration = self.times[i + 1] - self.times[i];
        let midpoint = ((start - self.times[i]) + (end - self.times[i])) * 0.5 / duration;
        let rate = self.rates[i].lerp(&self.rates[i + 1], midpoint);
        UnitQuaternion::from_scaled_axis(rate * ((end - start) * 0.001))
    }

    fn relative(&self, start: f64, end: f64) -> Option<UnitQuaternion<f64>> {
        let (first, last) = self.covered(start, end)?;
        if first == last {
            return Some(self.increment(first, start, end));
        }
        let (prefix, full_start) = if start == self.times[first] {
            (UnitQuaternion::identity(), first)
        } else {
            (
                self.increment(first, start, self.times[first + 1]),
                first + 1,
            )
        };
        Some(
            prefix
                * self.rotations[full_start].inverse()
                * self.rotations[last]
                * self.increment(last, self.times[last], end),
        )
    }

    pub fn fit(&self, times: &[f64], poses: &[Option<Pose>]) -> Option<SynchronizedGyro> {
        // Bound the work per retry for long recordings with little angular motion.
        let start_frame = times.len().saturating_sub(MAX_FIT_FRAMES);
        let times = &times[start_frame..];
        let poses = &poses[start_frame..];
        let max_offset = f64::from(MAX_OFFSET_MS);
        let intervals: Vec<_> = tracked_pairs(poses)
            .filter_map(|(first, second)| {
                let (start, end) = (times[first], times[second]);
                if end - start > MAX_FIT_INTERVAL_MS {
                    return None;
                }
                // Score every candidate on the same windows, clear of the ends and dropouts.
                self.covered(start - max_offset, end + max_offset)?;
                let a = poses[first]?.rotation;
                let b = poses[second]?.rotation;
                Some(FitInterval {
                    start,
                    end,
                    seconds: (end - start) * 0.001,
                    visual: (a.inverse() * b).scaled_axis(),
                })
            })
            .collect();
        if intervals.len() < MIN_FIT_INTERVALS {
            return None;
        }

        let candidates: Vec<_> = (-MAX_OFFSET_MS..=MAX_OFFSET_MS)
            .step_by(2)
            .map(|offset| {
                let offset = f64::from(offset);
                let (error, bias) = self.fit_candidate(&intervals, offset);
                (offset, error, bias)
            })
            .collect();
        let (coarse_offset, coarse_error, coarse_bias) =
            candidates.iter().copied().min_by(|a, b| {
                a.1.total_cmp(&b.1)
                    .then_with(|| a.0.abs().total_cmp(&b.0.abs()))
            })?;
        if coarse_offset.abs() == max_offset {
            return None;
        }

        let (offset_ms, error, bias) = (-7..=7)
            .filter(|&step| step != 0)
            .map(|step| {
                let offset = coarse_offset + f64::from(step) * 0.25;
                let (error, bias) = self.fit_candidate(&intervals, offset);
                (offset, error, bias)
            })
            .fold((coarse_offset, coarse_error, coarse_bias), |best, test| {
                if test.1 < best.1 { test } else { best }
            });
        // A shift far from the minimum must measurably worsen the fit.
        let margin = (0.1 * error).max(1e-5);
        if candidates
            .iter()
            .any(|&(shift, loss, _)| (shift - offset_ms).abs() >= 10.0 && loss <= error + margin)
        {
            return None;
        }

        let gyro = Self::integrate(
            self.times.clone(),
            self.rates.iter().map(|rate| rate + bias).collect(),
            self.segments.clone(),
        );
        Some(SynchronizedGyro { gyro, offset_ms })
    }

    fn fit_candidate(&self, intervals: &[FitInterval], offset: f64) -> (f64, Vector3<f64>) {
        let residuals: Vec<_> = intervals
            .iter()
            .map(|interval| {
                let meas = self
                    .relative(interval.start + offset, interval.end + offset)
                    .expect("fit window covers the search range");
                interval.visual - meas.scaled_axis()
            })
            .collect();
        let bias = Vector3::from_fn(|axis, _| {
            median(
                residuals
                    .iter()
                    .zip(intervals)
                    .map(|(d, i)| d[axis] / i.seconds)
                    .collect(),
            )
        });
        let error = median(
            residuals
                .iter()
                .zip(intervals)
                .map(|(d, i)| (d - bias * i.seconds).norm())
                .collect(),
        );
        (error, bias)
    }
}

impl SynchronizedGyro {
    pub fn relative(&self, start: f64, end: f64) -> Option<UnitQuaternion<f64>> {
        self.gyro
            .relative(start + self.offset_ms, end + self.offset_ms)
    }

    pub fn edges(&self, times: &[f64], poses: &[Option<Pose>]) -> Vec<GyroEdge> {
        tracked_pairs(poses)
            .filter_map(|(first, second)| {
                let turn = self.relative(times[first], times[second])?;
                Some(GyroEdge {
                    first,
                    second,
                    turn,
                    duration_ms: times[second] - times[first],
                })
            })
            .collect()
    }
}

fn tracked_pairs(poses: &[Option<Pose>]) -> impl Iterator<Item = (usize, usize)> {
    let tracked = poses
        .iter()
        .enumerate()
        .filter_map(|(index, pose)| pose.as_ref().map(|_| index));
    tracked.clone().zip(tracked.skip(1))
}

fn median(mut values: Vec<f64>) -> f64 {
    let middle = values.len() / 2;
    *values.select_nth_unstable_by(middle, f64::total_cmp).1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tracking::{PoseSource, fill_poses};

    fn sampled(rate: impl Fn(f64) -> Vector3<f64>) -> Gyro {
        let times: Vec<_> = (0..=3400).step_by(5).map(f64::from).collect();
        let rates = times.iter().copied().map(rate).collect();
        Gyro::new(times, rates).unwrap().unwrap()
    }

    fn pose(rotation: UnitQuaternion<f64>) -> Option<Pose> {
        Some(Pose::from_parts(
            nalgebra::Translation3::identity(),
            rotation,
        ))
    }

    #[test]
    fn fits_zero_and_fractional_offsets_and_reuses_them_for_bundle_edges() {
        let rate = |time: f64| Vector3::x() * ((time * 0.011).sin() + 0.3 * (time * 0.023).cos());
        let gyro = sampled(rate);
        let corrected = sampled(|time| rate(time) + Vector3::x() * 0.035);
        for offset in [0.0, -12.5] {
            let last = if offset < 0.0 { 3407.0 } else { 3397.0 };
            let times: Vec<_> = (0..100)
                .map(|i| 100.0 + 33.0 * f64::from(i) + 0.4 * f64::from(i % 3))
                .chain(std::iter::once(last))
                .collect();
            let mut poses: Vec<_> = times
                .iter()
                .map(|&time| {
                    pose(
                        corrected
                            .relative(times[0] + offset, time + offset)
                            .unwrap(),
                    )
                })
                .collect();
            for missing in poses.iter_mut().skip(1).step_by(2) {
                *missing = None;
            }
            let sync = gyro.fit(&times, &poses).unwrap();
            assert_eq!(sync.offset_ms, offset);
            let edges = sync.edges(&times, &poses);
            assert_eq!(edges.len(), (poses.len() - 1) / 2);
            assert_eq!(edges.last().unwrap().second, times.len() - 1);
            let across_gap = edges.iter().find(|edge| edge.first == 78).unwrap();
            assert_eq!(across_gap.second, 80);
            let reference = poses[80].unwrap();
            let measured = poses[78].unwrap().rotation * across_gap.turn;
            assert!(measured.angle_to(&reference.rotation) < 1e-10);
        }
    }

    #[test]
    fn rejects_an_unobservable_offset() {
        let gyro = sampled(|_| Vector3::x() * 0.2);
        let times: Vec<_> = (0..80).map(|i| 80.0 + 32.0 * f64::from(i)).collect();
        let poses: Vec<_> = times
            .iter()
            .map(|&time| pose(gyro.relative(times[0], time).unwrap()))
            .collect();
        assert!(gyro.fit(&times, &poses).is_none());
    }

    #[test]
    fn integrates_a_fractional_interval_at_the_interpolated_rate() {
        let times = vec![0.0, 5.0, 10.0];
        let rates = [0.0_f64, 400.0, 400.0]
            .map(|v| Vector3::x() * v.to_radians())
            .to_vec();
        let gyro = Gyro::new(times, rates).unwrap().unwrap();
        let turn_deg = |start, end| gyro.relative(start, end).unwrap().angle().to_degrees();
        assert!((turn_deg(0.0, 2.5) - 0.25).abs() < 1e-10);
        assert!((turn_deg(2.5, 5.0) - 0.75).abs() < 1e-10);
        assert!((turn_deg(2.5, 7.5) - 1.75).abs() < 1e-10);
        assert_eq!(turn_deg(10.0, 10.0), 0.0);
    }

    #[test]
    fn rejects_queries_that_touch_or_cross_an_imu_dropout() {
        let times = vec![0.0, 5.0, 10.0, 110.0, 115.0, 120.0];
        let rates = vec![Vector3::x(); times.len()];
        let gyro = Gyro::new(times, rates).unwrap().unwrap();
        for (start, end) in [(4.0, 115.0), (10.0, 110.0), (30.0, 80.0), (111.0, 121.0)] {
            assert!(gyro.relative(start, end).is_none());
        }
        assert!(gyro.relative(0.0, 10.0).is_some());
        assert!(gyro.relative(110.0, 120.0).is_some());
        let sync = SynchronizedGyro {
            gyro,
            offset_ms: 0.0,
        };
        let poses = [Some(Pose::identity()); 4];
        let edges = sync.edges(&[0.0, 5.0, 110.0, 120.0], &poses);
        assert_eq!(edges.len(), 2);
        assert_eq!((edges[0].first, edges[0].second), (0, 1));
        assert_eq!((edges[1].first, edges[1].second), (2, 3));
    }

    #[test]
    fn rejects_repeated_and_backwards_imu_times() {
        for times in [vec![0.0, 5.0, 5.0], vec![0.0, 5.0, 2.0]] {
            let rates = vec![Vector3::x(); times.len()];
            assert!(Gyro::new(times, rates).is_err());
        }
    }

    #[test]
    fn fills_camera_gaps_with_gyro_rotation_and_preserves_visual_anchors() {
        let gyro = sampled(|t| Vector3::x() * t * 0.0008);
        let sync = SynchronizedGyro {
            gyro,
            offset_ms: -10.0,
        };
        let times = [5.0, 30.0, 70.0, 130.0, 160.0];
        let left = Pose::translation(1.0, 0.0, 0.0);
        let full = sync.relative(times[1], times[3]).unwrap();
        let extra = Vector3::x() * 0.025;
        let mut right = Pose::translation(4.0, 0.0, 0.0);
        right.rotation = UnitQuaternion::from_scaled_axis(extra) * full;
        let mut poses = [None, Some(left), None, Some(right), None];
        let sources = fill_poses(&times, &mut poses, Some(&sync));
        assert_eq!(
            sources,
            [
                PoseSource::Held,
                PoseSource::Tracked,
                PoseSource::InterpolatedGyro,
                PoseSource::Tracked,
                PoseSource::HeldGyro,
            ]
        );
        assert_eq!(poses[1], Some(left));
        assert_eq!(poses[3], Some(right));
        let middle = poses[2].unwrap();
        let fraction = (times[2] - times[1]) / (times[3] - times[1]);
        let expected_turn = UnitQuaternion::from_scaled_axis(extra * fraction)
            * sync.relative(times[1], times[2]).unwrap();
        assert!(middle.rotation.angle_to(&expected_turn) < 1e-10);
        assert!((middle.translation.x - 2.2).abs() < 1e-10);
        assert_eq!(poses[4].unwrap().translation, right.translation);
    }
}
