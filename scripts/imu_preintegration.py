"""Integrate raw IMU readings over individual camera frame intervals."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

type FloatArray = NDArray[np.float64]


@dataclass(frozen=True, slots=True)
class ImuIntervals:
    """Rotation, velocity and position increments in each starting IMU frame."""

    start_frames: NDArray[np.intp]
    duration_s: FloatArray
    rotation: FloatArray
    velocity: FloatArray
    position: FloatArray
    step_duration_s: FloatArray
    angular_rate_rad_s: FloatArray
    specific_force_mps2: FloatArray

    def integrate_with_bias(
        self, gyro_bias_rad_s: FloatArray, accel_bias_mps2: FloatArray,
    ) -> tuple[FloatArray, FloatArray, FloatArray]:
        """Subtract sensor-frame biases before integrating each interval."""
        return _integrate_steps(
            self.step_duration_s,
            self.angular_rate_rad_s - gyro_bias_rad_s,
            self.specific_force_mps2 - accel_bias_mps2,
        )


def _integrate_steps(
    dt: FloatArray, angular_rate: FloatArray, force: FloatArray,
) -> tuple[FloatArray, FloatArray, FloatArray]:
    """Integrate all intervals in parallel, one IMU substep at a time."""
    rotvecs = angular_rate * dt[..., None]
    steps = Rotation.from_rotvec(rotvecs.reshape(-1, 3)).as_matrix().reshape(*dt.shape, 3, 3)
    rotation = np.broadcast_to(np.eye(3), (dt.shape[1], 3, 3))
    velocity = np.zeros((dt.shape[1], 3))
    position = np.zeros_like(velocity)
    for step, seconds, force_start, force_end in zip(steps, dt[..., None], force[:-1], force[1:], strict=True):
        next_rotation = rotation @ step
        midpoint_force = 0.5 * (
            (rotation @ force_start[..., None])[..., 0] + (next_rotation @ force_end[..., None])[..., 0]
        )
        position += (velocity + 0.5 * midpoint_force * seconds) * seconds
        velocity += midpoint_force * seconds
        rotation = next_rotation
    return rotation, velocity, position


def preintegrate_imu(
    timestamps_ms: FloatArray,
    samples: FloatArray,
    start_frames: NDArray[np.intp],
    *,
    frame_period_ms: float,
) -> ImuIntervals | None:
    """Integrate timestamp, accelerometer and gyro rows between frames i and i+1."""
    samples = samples[np.isfinite(samples).all(axis=1)]
    imu_time, unique_rows = np.unique(samples[:, 0], return_index=True)
    if len(imu_time) < 2:
        return None
    accel = samples[unique_rows, 1:4]
    gyro = np.deg2rad(samples[unique_rows, 4:7])
    max_sample_gap_ms = min(4 * np.median(np.diff(imu_time)), frame_period_ms)
    starts = timestamps_ms[start_frames]
    ends = timestamps_ms[start_frames + 1]
    left = np.searchsorted(imu_time, starts, side="right") - 1
    right = np.searchsorted(imu_time, ends, side="left")
    valid = (
        (left >= 0) & (right < len(imu_time))
        & (ends > starts) & (ends - starts <= 1.5 * frame_period_ms)
    )

    frames, durations, intervals = [], [], []
    for index in np.flatnonzero(valid):
        sl = slice(left[index], right[index] + 1)
        sample_time = imu_time[sl]
        if np.any(np.diff(sample_time) > max_sample_gap_ms):
            continue
        start, end = starts[index], ends[index]
        time = np.r_[start, sample_time[(start < sample_time) & (sample_time < end)], end]
        force = np.column_stack([np.interp(time, sample_time, axis) for axis in accel[sl].T])
        angular_rate = np.column_stack([np.interp(time, sample_time, axis) for axis in gyro[sl].T])
        frames.append(start_frames[index])
        durations.append((end - start) / 1000)
        intervals.append((np.diff(time) / 1000, 0.5 * (angular_rate[:-1] + angular_rate[1:]), force))

    if not frames:
        return None

    # Zero-duration padding lets intervals with different sample counts use the same batch.
    step_count = max(len(dt) for dt, _, _ in intervals)
    step_durations = np.zeros((step_count, len(frames)))
    midpoint_rates = np.zeros((*step_durations.shape, 3))
    knot_forces = np.zeros((step_count + 1, len(frames), 3))
    for column, (dt, rates, force) in enumerate(intervals):
        step_durations[:len(dt), column] = dt
        midpoint_rates[:len(rates), column] = rates
        knot_forces[:len(force), column] = force

    return ImuIntervals(
        np.asarray(frames, dtype=np.intp), np.asarray(durations),
        *_integrate_steps(step_durations, midpoint_rates, knot_forces),
        step_durations, midpoint_rates, knot_forces,
    )
