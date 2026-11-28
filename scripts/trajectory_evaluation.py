"""Evaluate and rank left-camera trajectories using the Task 1 rubric."""

import argparse
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation, Slerp

if __package__:
    from scripts.dataset import DatasetLoader
    from scripts.sift_pose import RigTrajectory
else:
    from dataset import DatasetLoader
    from sift_pose import RigTrajectory


type FloatArray = NDArray[np.float64]

_TASK1_SEQUENCES = tuple(f"seq{number:02d}" for number in range(11, 21))
_MATCH_TOLERANCE_MS = 1.0
_POSITION_FLOOR_M = 0.0001
_ORIENTATION_FLOOR_DEG = 0.01


@dataclass(frozen=True, slots=True)
class TrajectoryEvaluation:
    """Reference frames, independently aligned estimates, and their errors."""

    timestamp_ms: FloatArray
    estimate_world_from_rig: FloatArray
    reference_world_from_rig: FloatArray
    matched: NDArray[np.bool_]
    position_residual_m: FloatArray
    rotation_error_deg: FloatArray

    @property
    def position_error_m(self) -> FloatArray:
        return np.linalg.norm(self.position_residual_m, axis=1)

    @property
    def position_mean_m(self) -> float:
        return float(self.position_error_m.mean())

    @property
    def orientation_mean_deg(self) -> float:
        return float(self.rotation_error_deg.mean())

    @property
    def reference_speed_mps(self) -> FloatArray:
        if len(self.timestamp_ms) < 2:
            return np.full(len(self.timestamp_ms), np.nan)
        time_s = (self.timestamp_ms - self.timestamp_ms[0]) / 1000
        velocity = np.gradient(self.reference_world_from_rig[:, :3, 3], time_s, axis=0)
        return np.linalg.norm(velocity, axis=1)


@dataclass(frozen=True, slots=True)
class TimeOffsetEvaluation:
    """Pose RMSE for reference time offsets on one shared frame window."""

    offset_ms: FloatArray
    position_rmse_m: FloatArray
    rotation_rmse_deg: FloatArray
    pose_count: int


@dataclass(frozen=True, slots=True)
class TeamScore:
    team: str
    valid_recordings: int
    position_mean_m: float | None
    orientation_mean_deg: float | None
    score: float


def _timestamp_order(times: FloatArray) -> NDArray[np.intp]:
    if times.ndim != 1 or not np.isfinite(times).all():
        raise ValueError("Expected finite trajectory timestamps.")
    order = np.argsort(times)
    ordered = times[order]
    if np.any(ordered[1:] == ordered[:-1]):
        raise ValueError("Trajectory timestamps must be unique.")
    return order


def _poses_from_rows(rows: FloatArray) -> tuple[FloatArray, FloatArray]:
    if rows.ndim != 2 or rows.shape[1] != 8 or not len(rows):
        raise ValueError("Expected at least one trajectory row with eight values.")
    if not np.isfinite(rows).all():
        raise ValueError("Trajectory rows must contain only finite values.")
    rows = rows[_timestamp_order(rows[:, 0])]
    quaternions = rows[:, 4:8]
    scale = np.max(np.abs(quaternions), axis=1, keepdims=True)
    if np.any(scale == 0):
        raise ValueError("A zero quaternion cannot be normalized.")

    matrices = np.broadcast_to(np.eye(4), (len(rows), 4, 4)).copy()
    matrices[:, :3, :3] = Rotation.from_quat(quaternions / scale).as_matrix()
    matrices[:, :3, 3] = rows[:, 1:4]
    return rows[:, 0], matrices


def _is_numeric(field: str) -> bool:
    try:
        float(field)
    except ValueError:
        return False
    return True


def _read_trajectory(path: Path) -> tuple[FloatArray, FloatArray]:
    rows = []
    with path.open(encoding="utf-8-sig") as file:
        for line_number, line in enumerate(file, start=1):
            fields = line.split()
            if line_number == 1 and fields and not any(map(_is_numeric, fields)):
                continue
            if len(fields) != 8:
                raise ValueError(f"Line {line_number} must contain exactly eight values.")
            try:
                rows.append([float(field) for field in fields])
            except ValueError as error:
                raise ValueError(f"Line {line_number} contains a nonnumeric value.") from error
    return _poses_from_rows(np.asarray(rows, dtype=np.float64))


def _evaluate_poses(
    reference_time: FloatArray, reference: FloatArray,
    times: FloatArray, estimates: FloatArray,
) -> TrajectoryEvaluation | None:
    if not len(times):
        return None

    right = np.minimum(np.searchsorted(times, reference_time), len(times) - 1)
    left = np.maximum(right - 1, 0)
    left_distance = np.abs(reference_time - times[left])
    right_distance = np.abs(reference_time - times[right])
    nearest = np.where(left_distance <= right_distance, left, right)
    matched = np.minimum(left_distance, right_distance) <= _MATCH_TOLERANCE_MS
    matches = np.flatnonzero(matched)
    if not len(matches):
        return None

    # Hold the first matched pose before the first match and the last one after each match.
    filled = np.maximum.accumulate(np.where(matched, np.arange(len(reference)), matches[0]))
    aligned = estimates[nearest[filled]]

    estimate_xyz = aligned[:, :3, 3]
    reference_xyz = reference[:, :3, 3]
    reference_center = reference_xyz.mean(axis=0)
    estimate_centered = estimate_xyz - estimate_xyz.mean(axis=0)
    reference_centered = reference_xyz - reference_center
    u, _, vh = np.linalg.svd(estimate_centered.T @ reference_centered)
    if np.linalg.det(u @ vh) < 0:
        u[:, -1] *= -1
    aligned_xyz = estimate_centered @ (u @ vh) + reference_center
    aligned[:, :3, 3] = aligned_xyz
    position_residual = aligned_xyz - reference_xyz

    reference_rotation = Rotation.from_matrix(reference[:, :3, :3])
    estimate_rotation = Rotation.from_matrix(aligned[:, :3, :3])
    # The chordal L2 mean minimizes squared differences between rotation matrices.
    orientation_alignment = (reference_rotation * estimate_rotation.inv()).mean()
    aligned_rotation = orientation_alignment * estimate_rotation
    aligned[:, :3, :3] = aligned_rotation.as_matrix()
    rotation_error = np.rad2deg((reference_rotation.inv() * aligned_rotation).magnitude())
    return TrajectoryEvaluation(reference_time, aligned, reference, matched, position_residual, rotation_error)


def evaluate_trajectory(
    dataset: DatasetLoader, trajectory: RigTrajectory | FloatArray,
) -> TrajectoryEvaluation | None:
    """Score one sequence on every reference frame using the Task 1 alignments.

    Accepts left-camera poses as a timestamped RigTrajectory, pose matrices in
    dataset frame order, or submission-format rows. An all-NaN pose matrix
    represents an untracked frame in the in-memory estimates.
    """
    reference_rows = dataset.get_trajectory()
    if reference_rows is None:
        return None
    reference_time, reference = _poses_from_rows(reference_rows)

    if isinstance(trajectory, RigTrajectory):
        times, estimates = trajectory.timestamp_ms, trajectory.world_from_rig
    else:
        matrices = np.asarray(trajectory, dtype=np.float64)
        if matrices.ndim == 2 and matrices.shape[1] == 8:
            times, estimates = _poses_from_rows(matrices)
            return _evaluate_poses(reference_time, reference, times, estimates)
        times, estimates = dataset.get_timestamps(), matrices

    order = _timestamp_order(times)
    if estimates.shape != (len(times), 4, 4):
        raise ValueError("Expected one 4×4 pose matrix per timestamp.")
    tracked = order[~np.isnan(estimates[order]).all(axis=(1, 2))]
    if not np.isfinite(estimates[tracked]).all():
        raise ValueError("Tracked pose matrices must contain only finite values.")
    return _evaluate_poses(reference_time, reference, times[tracked], estimates[tracked])


def evaluate_task1(reference_dir: Path, teams: Mapping[str, Path]) -> list[TeamScore]:
    """Rank teams with seq11/trajectory.txt through seq20/trajectory.txt in each directory."""
    errors = np.full((len(teams), len(_TASK1_SEQUENCES), 2), np.nan)
    for sequence_index, sequence in enumerate(_TASK1_SEQUENCES):
        reference_file = reference_dir / sequence / "trajectory.txt"
        try:
            reference_time, reference = _read_trajectory(reference_file)
        except (ValueError, OSError) as error:
            raise ValueError(f"Could not read reference {reference_file}: {error}") from error

        for team_index, team_dir in enumerate(teams.values()):
            try:
                times, poses = _read_trajectory(team_dir / sequence / "trajectory.txt")
            except (ValueError, OSError):
                continue
            result = _evaluate_poses(reference_time, reference, times, poses)
            if result is not None:
                errors[team_index, sequence_index] = result.position_mean_m, result.orientation_mean_deg

    valid = ~np.isnan(errors[:, :, 0])
    counts = valid.sum(axis=1)
    if not valid.any():
        return [TeamScore(team, 0, None, None, 0.0) for team in teams]

    missing = [sequence for sequence, covered in zip(_TASK1_SEQUENCES, valid.any(axis=0), strict=True) if not covered]
    if missing:
        raise ValueError(f"No team has a valid recording for {', '.join(missing)}. The rubric gives no penalty for this case.")

    worst = np.nanmax(errors, axis=0)
    overall = np.where(valid[:, :, None], errors, worst).mean(axis=1)
    eligible = counts > 0
    floored = np.maximum(overall[eligible], [_POSITION_FLOOR_M, _ORIENTATION_FLOOR_DEG])
    best = floored.min(axis=0)
    scores = np.zeros(len(teams))
    scores[eligible] = np.minimum(1.0, best / floored).mean(axis=1)
    results = [
        TeamScore(team, int(count), float(position), float(orientation), float(score))
        if count else TeamScore(team, 0, None, None, 0.0)
        for team, count, (position, orientation), score in zip(teams, counts, overall, scores, strict=True)
    ]
    return sorted(results, key=lambda result: (-result.score, result.team))


def scan_time_offsets(
    evaluation: TrajectoryEvaluation, offsets_ms: FloatArray,
) -> TimeOffsetEvaluation | None:
    """Compare matched estimates to interpolated reference poses at t + offset.

    A negative offset tests for a lagging estimate. The alignments and frame
    window stay fixed throughout the sweep.
    """
    offsets_ms = np.asarray(offsets_ms, dtype=np.float64)
    if offsets_ms.ndim != 1 or not offsets_ms.size or not np.isfinite(offsets_ms).all():
        raise ValueError("Expected a nonempty array of finite timestamp offsets.")
    if len(evaluation.timestamp_ms) < 2:
        return None

    reference_time = evaluation.timestamp_ms - evaluation.timestamp_ms[0]
    common = evaluation.matched & (reference_time + offsets_ms.min() >= 0) & (
        reference_time + offsets_ms.max() <= reference_time[-1]
    )
    if not common.any():
        return None
    queries = reference_time[None, common] + offsets_ms[:, None]
    estimate = evaluation.estimate_world_from_rig[common]
    reference = evaluation.reference_world_from_rig
    reference_xyz = np.stack([np.interp(queries, reference_time, axis) for axis in reference[:, :3, 3].T], axis=-1)
    position_residual = estimate[None, :, :3, 3] - reference_xyz
    position_rmse = np.sqrt(np.mean(np.sum(position_residual**2, axis=-1), axis=1))

    interpolate_rotation = Slerp(reference_time, Rotation.from_matrix(reference[:, :3, :3]))
    reference_rotations = interpolate_rotation(queries.ravel())
    estimate_rotations = Rotation.from_matrix(np.tile(estimate[:, :3, :3], (len(offsets_ms), 1, 1)))
    rotation_error = np.rad2deg((reference_rotations.inv() * estimate_rotations).magnitude()).reshape(queries.shape)
    rotation_rmse = np.sqrt(np.mean(rotation_error**2, axis=1))
    return TimeOffsetEvaluation(offsets_ms, position_rmse, rotation_rmse, int(common.sum()))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference_dir", type=Path, help="Directory with the seq11–seq20 reference trajectories")
    parser.add_argument("team_dirs", type=Path, nargs="+", help="One submission directory per team")
    args = parser.parse_args()
    teams = {path.name: path for path in args.team_dirs}
    if len(teams) != len(args.team_dirs):
        parser.error("Team directory names must be unique.")
    try:
        ranking = evaluate_task1(args.reference_dir, teams)
    except ValueError as error:
        parser.error(str(error))

    print("team\tvalid_recordings\tmean_position_m\tmean_orientation_deg\tscore")
    for result in ranking:
        position = "" if result.position_mean_m is None else f"{result.position_mean_m:.8g}"
        orientation = "" if result.orientation_mean_deg is None else f"{result.orientation_mean_deg:.8g}"
        print(f"{result.team}\t{result.valid_recordings}\t{position}\t{orientation}\t{result.score:.8f}")


if __name__ == "__main__":
    main()
