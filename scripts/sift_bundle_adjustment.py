"""Refine a stereo trajectory and landmarks with pixel observations and optional IMU data."""

from collections.abc import Mapping
from dataclasses import dataclass, replace
from functools import lru_cache

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy import sparse
from scipy.linalg import null_space
from scipy.optimize import least_squares
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

if __package__:
    from scripts.dataset import CameraSides, DatasetLoader, StereoCalibration
    from scripts.imu_preintegration import ImuIntervals, preintegrate_imu
    from scripts.sift_features import GrayFrameOverrides, tracking_gray_frame
    from scripts.sift_matching import MatchArchive
    from scripts.sift_pose import RigTrajectory, _triangulate_stereo
else:
    from dataset import CameraSides, DatasetLoader, StereoCalibration
    from imu_preintegration import ImuIntervals, preintegrate_imu
    from sift_features import GrayFrameOverrides, tracking_gray_frame
    from sift_matching import MatchArchive
    from sift_pose import RigTrajectory, _triangulate_stereo


type FloatArray = NDArray[np.float64]
type IndexArray = NDArray[np.int32 | np.intp]

_LINK_ERROR_PX = 4.0
_TRACK_ERROR_PX = 6.0
_PATCH_WIDTH_PX = 15
_PATCH_MAX_FRAME_GAP = 3
_PATCH_MAX_SHIFT_PX = 2.0
_PATCH_MAX_ROUND_TRIP_PX = 0.5
_PATCH_MAX_STEREO_ROW_ERROR_PX = 1.5

# Scales for small corrections to the supplied rectified camera model.
_FOCAL_LOG_SCALE = 0.01
_PRINCIPAL_POINT_SCALE_PX = 2.0
_STEREO_ROTATION_SCALE_RAD = np.deg2rad(0.1)
_BASELINE_DIRECTION_SCALE_RAD = np.deg2rad(0.2)
_CALIBRATION_LIMIT = 3.0
_CALIBRATION_PARAMETER_COUNT = 13
_REPROJECTION_SCALE_PX = 2.0

# Residual scales for a roughly 33 ms interval in the supplied recordings.
_IMU_ROTATION_SCALE_RAD = np.deg2rad(0.05)
_IMU_POSITION_SCALE_M = 0.0001
_IMU_VELOCITY_SCALE_MPS = 0.004
_GRAVITY_MPS2 = 9.80665
_GRAVITY_SCALE_MPS2 = 0.05
# Zero-centered prior scales for the already-calibrated IMU readings.
_GYRO_BIAS_SCALE_RAD_S = np.deg2rad(0.5)
_ACCEL_BIAS_SCALE_MPS2 = 0.10


@dataclass(frozen=True, slots=True)
class BundleTracks:
    """A common set of observations and initial landmarks for both solves."""

    initial_world_from_left: FloatArray
    points: FloatArray
    point_ids: IndexArray
    frames: IndexArray
    sides: IndexArray
    pixels: FloatArray


@dataclass(frozen=True, slots=True)
class ImuEstimate:
    """World-frame gravity and recording-wide offsets along the IMU sensor axes."""

    gravity_mps2: FloatArray
    gyro_bias_rad_s: FloatArray
    accel_bias_mps2: FloatArray


@dataclass(frozen=True, slots=True)
class BundleAdjustment:
    """Fitted left-camera poses, calibration, landmarks and optional IMU estimate."""

    world_from_rig: FloatArray
    intrinsics: FloatArray
    left_from_right: FloatArray
    refined_frames: IndexArray
    reprojection_rmse_px: float
    converged: bool
    landmarks: FloatArray | None = None
    imu_estimate: ImuEstimate | None = None


@dataclass(frozen=True, slots=True)
class _BundleImu:
    intervals: ImuIntervals
    left_from_imu: FloatArray
    frames: IndexArray
    first: IndexArray
    second: IndexArray
    weight: float

    @staticmethod
    def estimate(state: FloatArray) -> ImuEstimate:
        return ImuEstimate(*state[-9:].reshape(3, 3))

    def _world_from_imu(self, left_from_world: FloatArray) -> tuple[FloatArray, FloatArray]:
        left = left_from_world[self.frames]
        world_from_left = left[:, :3, :3].transpose(0, 2, 1)
        return (
            world_from_left @ self.left_from_imu[:3, :3],
            (world_from_left @ (self.left_from_imu[:3, 3] - left[:, :3, 3])[..., None])[..., 0],
        )

    def initial_state(self, left_from_world: FloatArray) -> FloatArray:
        rotation, position = self._world_from_imu(left_from_world)
        dt = self.intervals.duration_s[:, None]
        start_rotation = rotation[self.first]
        delta_velocity = (start_rotation @ self.intervals.velocity[..., None])[..., 0]
        delta_position = (start_rotation @ self.intervals.position[..., None])[..., 0]
        down = -np.median(delta_velocity / dt, axis=0)
        down_norm = np.linalg.norm(down)
        gravity = _GRAVITY_MPS2 * (down / down_norm if down_norm > 1e-6 else np.array([0, 1, 0]))
        initial_velocity = (position[self.second] - position[self.first] - delta_position) / dt - 0.5 * gravity * dt
        final_velocity = initial_velocity + delta_velocity + gravity * dt
        velocities = np.zeros((len(self.frames), 3))
        np.add.at(velocities, self.first, initial_velocity)
        np.add.at(velocities, self.second, final_velocity)
        counts = np.bincount(np.r_[self.first, self.second], minlength=len(self.frames))
        return np.r_[(velocities / counts[:, None]).ravel(), gravity, np.zeros(6)]

    def residuals(self, left_from_world: FloatArray, state: FloatArray) -> FloatArray:
        rotation, position = self._world_from_imu(left_from_world)
        first, second = self.first, self.second
        imu_from_world = rotation[first].transpose(0, 2, 1)
        velocity = state[:-9].reshape(-1, 3)
        estimate = self.estimate(state)
        gravity = estimate.gravity_mps2
        measured_rotation, measured_velocity, measured_position = self.intervals.integrate_with_bias(
            estimate.gyro_bias_rad_s, estimate.accel_bias_mps2,
        )
        dt = self.intervals.duration_s[:, None]
        # Express motion between the endpoint states in the starting IMU frame.
        relative_rotation = imu_from_world @ rotation[second]
        rotation_error = Rotation.from_matrix(measured_rotation.transpose(0, 2, 1) @ relative_rotation).as_rotvec()
        delta_position = position[second] - position[first] - (velocity[first] + 0.5 * gravity * dt) * dt
        delta_velocity = velocity[second] - velocity[first] - gravity * dt
        position_error = (imu_from_world @ delta_position[..., None])[..., 0] - measured_position
        velocity_error = (imu_from_world @ delta_velocity[..., None])[..., 0] - measured_velocity
        errors = np.column_stack((
            rotation_error / _IMU_ROTATION_SCALE_RAD,
            position_error / _IMU_POSITION_SCALE_M,
            velocity_error / _IMU_VELOCITY_SCALE_MPS,
        ))
        gravity_error = (np.linalg.norm(gravity) - _GRAVITY_MPS2) / _GRAVITY_SCALE_MPS2
        return np.r_[
            self.weight * errors.ravel(),
            gravity_error,
            estimate.gyro_bias_rad_s / _GYRO_BIAS_SCALE_RAD_S,
            estimate.accel_bias_mps2 / _ACCEL_BIAS_SCALE_MPS2,
        ]

    def dependencies(self, pose_indices: IndexArray, state_offset: int) -> sparse.csr_matrix:
        """Map each factor to its two poses and velocities plus shared gravity and biases."""
        factor_rows = np.arange(9 * len(self.first)).reshape(-1, 9)
        rows, columns = [], []
        for endpoint in (self.first, self.second):
            indices = pose_indices[self.frames[endpoint]]
            movable = indices >= 0
            rows.append(np.repeat(factor_rows[movable].ravel(), 6))
            pose_columns = 6 * indices[movable, None] + np.arange(6)
            columns.append(np.repeat(pose_columns, factor_rows.shape[1], axis=0).ravel())
        for endpoint, dependent_rows in ((self.first, factor_rows[:, 3:]), (self.second, factor_rows[:, 6:])):
            rows.append(np.repeat(dependent_rows.ravel(), 3))
            velocity_columns = state_offset + 3 * endpoint[:, None] + np.arange(3)
            columns.append(np.repeat(velocity_columns, dependent_rows.shape[1], axis=0).ravel())
        gravity_columns, gyro_columns, accel_columns = (
            state_offset + 3 * len(self.frames) + np.arange(9)
        ).reshape(3, 3)
        for dependent_rows, shared_columns in (
            (factor_rows.ravel(), gyro_columns),
            (factor_rows[:, 3:].ravel(), np.r_[gravity_columns, accel_columns]),
        ):
            rows.append(np.repeat(dependent_rows, len(shared_columns)))
            columns.append(np.tile(shared_columns, len(dependent_rows)))
        rows.extend((np.full(3, factor_rows.size), factor_rows.size + np.arange(1, 7)))
        columns.extend((gravity_columns, np.r_[gyro_columns, accel_columns]))
        row_indices = np.concatenate(rows)
        return sparse.coo_matrix(
            (np.ones(len(row_indices), dtype=bool), (row_indices, np.concatenate(columns))),
            shape=(factor_rows.size + 7, accel_columns[-1] + 1),
        ).tocsr()


def _project_points(points, projections):
    """Project with one 3 × 4 camera matrix per point or one shared matrix."""
    projected = np.einsum("...ij,...j->...i", projections[..., :3], points)
    projected += projections[..., 3]
    depth = projected[:, 2]
    return projected[:, :2] / np.maximum(depth[:, None], 1e-6), depth


def _match_errors(
    ids, seed_xyz, pixels, homogeneous_pixels, projections, world_to_camera, inverse_intrinsics, pair,
):
    """Check the 3D reprojection when stereo gives depth, or the epipolar lines otherwise."""
    first, second = pair
    errors = np.full(len(ids), np.inf)
    has_depth = np.isfinite(seed_xyz[ids, 2])
    has_stereo_seed = has_depth.any(axis=1)
    for source, target in ((0, 1), (1, 0)):
        rows = np.flatnonzero(has_depth[:, source])
        target_image = pair[target]
        predicted, depth = _project_points(seed_xyz[ids[rows, source]], projections[target_image])
        error = np.linalg.norm(predicted - pixels[ids[rows, target]], axis=1)
        errors[rows] = np.minimum(errors[rows], np.where(depth > 0, error, np.inf))

    rows = np.flatnonzero(~has_stereo_seed)
    if len(rows):
        second_from_first = world_to_camera[second] @ np.linalg.inv(world_to_camera[first])
        translation = second_from_first[:3, 3]
        if np.linalg.norm(translation) > 1e-6:
            essential = np.cross(translation, second_from_first[:3, :3].T).T
            fundamental = inverse_intrinsics[second].T @ essential @ inverse_intrinsics[first]
            first_xy = homogeneous_pixels[ids[rows, 0]]
            second_xy = homogeneous_pixels[ids[rows, 1]]
            lines_in_second = first_xy @ fundamental.T
            lines_in_first = second_xy @ fundamental
            numerator = np.abs(np.einsum("ij,ij->i", second_xy, lines_in_second))
            denominator = np.minimum(
                np.linalg.norm(lines_in_first[:, :2], axis=1),
                np.linalg.norm(lines_in_second[:, :2], axis=1),
            )
            np.divide(numerator, denominator, out=numerator, where=denominator > 0)
            errors[rows] = np.where(denominator > 0, numerator, np.inf)
    return errors, has_stereo_seed


def _merge_track_edges(image_by_keypoint, stereo_edges, temporal_edges, errors, has_depth):
    """Merge strong links first, keeping at most one keypoint from each image per track."""
    parents = list(range(len(image_by_keypoint)))
    image_bits = [1 << image for image in range(int(image_by_keypoint.max(initial=-1)) + 1)]
    image_masks = [image_bits[image] for image in image_by_keypoint]
    sizes = [1] * len(parents)

    def root_of(node):
        while node != parents[node]:
            parents[node] = parents[parents[node]]
            node = parents[node]
        return node

    def merge(first, second):
        first_root, second_root = root_of(int(first)), root_of(int(second))
        if first_root == second_root or image_masks[first_root] & image_masks[second_root]:
            return
        if sizes[first_root] < sizes[second_root]:
            first_root, second_root = second_root, first_root
        parents[second_root] = first_root
        sizes[first_root] += sizes[second_root]
        image_masks[first_root] |= image_masks[second_root]
        image_masks[second_root] = 0

    for first, second in stereo_edges:
        merge(first, second)
    # Put metric reprojection checks ahead of epipolar-only checks.
    order = np.lexsort((errors, ~has_depth))
    for first, second in temporal_edges[order]:
        merge(first, second)

    roots = np.fromiter(map(root_of, range(len(parents))), dtype=np.int32, count=len(parents))
    return roots


def build_bundle_tracks(
    features: Mapping[str, NDArray], matches: MatchArchive,
    calibration: StereoCalibration, poses: RigTrajectory,
) -> BundleTracks | None:
    """Use the complete match archive to build a connected set of stereo landmark tracks."""
    if (
        not np.array_equal(poses.timestamp_ms, features["timestamp_ms"])
        or not np.array_equal(poses.timestamp_ms, matches["timestamp_ms"])
    ):
        raise ValueError("Bundle adjustment needs matching timestamps in the feature archive, matches, and poses.")
    left_from_right = _stereo_transform(calibration)
    initial_world_from_left = poses.world_from_rig
    tracked = poses.tracked
    image_frames = matches["image_frame_index"]
    image_sides = matches["image_camera"]
    image_is_right = image_sides == "right"
    image_pixels = []
    for side, frame in zip(image_sides, image_frames, strict=True):
        start, stop = features[f"{side}_offsets"][frame:frame + 2]
        image_pixels.append(features[f"{side}_keypoints"][start:stop, :2])
    starts = np.r_[0, np.cumsum([len(xy) for xy in image_pixels], dtype=np.int32)]
    pixels = np.concatenate(image_pixels).astype(np.float64)
    homogeneous_pixels = np.column_stack((pixels, np.ones(len(pixels))))
    image_by_keypoint = np.repeat(np.arange(len(image_pixels), dtype=np.int32), np.diff(starts))

    camera_from_left = np.stack((np.eye(4), np.linalg.inv(left_from_right)))
    intrinsics = np.stack((calibration.left.camera_matrix, calibration.right.camera_matrix))
    stereo_projections = intrinsics @ camera_from_left[:, :3]
    side_indices = image_is_right.astype(np.intp)
    left_from_world = np.full_like(initial_world_from_left, np.nan)
    left_from_world[tracked] = np.linalg.inv(initial_world_from_left[tracked])
    world_to_camera = camera_from_left[side_indices] @ left_from_world[image_frames]
    projections = intrinsics[side_indices] @ world_to_camera[:, :3]
    inverse_intrinsics = np.linalg.inv(intrinsics)[side_indices]

    pairs = matches["image_pairs"]
    offsets = matches["pair_offsets"]
    keypoints = matches["keypoint_indices"]
    same_time = image_frames[pairs[:, 0]] == image_frames[pairs[:, 1]]
    usable = tracked[image_frames[pairs]].all(axis=1) & (np.diff(offsets) > 0)
    seed_xyz = np.full((len(pixels), 3), np.nan)
    seed_depth = np.full(len(pixels), np.inf)
    stereo_batches = []
    for row in np.flatnonzero(usable & same_time):
        images = pairs[row]
        ordered = images[np.argsort(side_indices[images])]
        left, right = ordered
        local_ids = keypoints[offsets[row]:offsets[row + 1]]
        if left != images[0]:
            local_ids = local_ids[:, ::-1]
        left_xyz, _ = _triangulate_stereo(
            image_pixels[left], image_pixels[right], local_ids, *stereo_projections, left_from_right[:3, 3]
        )
        xyz = left_xyz[local_ids[:, 0]]
        valid = np.isfinite(xyz).all(axis=1)
        ids = local_ids[valid] + starts[ordered]
        world_from_left = initial_world_from_left[image_frames[left]]
        world_xyz = xyz[valid] @ world_from_left[:3, :3].T + world_from_left[:3, 3]
        seed_xyz[ids] = world_xyz[:, None, :]
        seed_depth[ids] = xyz[valid, 2, None]
        stereo_batches.append(ids)

    temporal_batches = []
    error_batches = []
    depth_batches = []
    for row in np.flatnonzero(usable & ~same_time):
        pair = pairs[row]
        ids = keypoints[offsets[row]:offsets[row + 1]] + starts[pair]
        errors, has_depth = _match_errors(
            ids, seed_xyz, pixels, homogeneous_pixels, projections, world_to_camera, inverse_intrinsics, pair
        )
        keep = errors <= _LINK_ERROR_PX
        if keep.any():
            temporal_batches.append(ids[keep])
            error_batches.append(errors[keep])
            depth_batches.append(has_depth[keep])

    if not stereo_batches or not temporal_batches:
        return None

    stereo_edges = np.concatenate(stereo_batches)
    temporal_edges = np.concatenate(temporal_batches)
    print(f"Checked {len(keypoints):,} candidate matches across {len(pairs):,} image pairs.")
    print(f"Geometry accepted {len(stereo_edges):,} stereo and {len(temporal_edges):,} temporal links.")
    roots = _merge_track_edges(
        image_by_keypoint, stereo_edges, temporal_edges, np.concatenate(error_batches), np.concatenate(depth_batches)
    )

    # Initialize each track from its closest stereo observation for reliable depth.
    seeded = np.flatnonzero(np.isfinite(seed_depth))
    ordered = seeded[np.lexsort((seed_depth[seeded], roots[seeded]))]
    track_roots, chosen = np.unique(roots[ordered], return_index=True)
    initial_xyz = seed_xyz[ordered[chosen]]
    root_to_track = np.full(len(roots), -1, dtype=np.int32)
    root_to_track[track_roots] = np.arange(len(track_roots), dtype=np.int32)
    track_by_keypoint = root_to_track[roots]
    ids = np.flatnonzero(track_by_keypoint >= 0)
    track_ids = track_by_keypoint[ids]
    observation_images = image_by_keypoint[ids]
    projected, depth = _project_points(initial_xyz[track_ids], projections[observation_images])
    keep = (depth > 0) & (np.linalg.norm(projected - pixels[ids], axis=1) <= _TRACK_ERROR_PX)
    ids, track_ids, observation_images = ids[keep], track_ids[keep], observation_images[keep]
    observation_frames = image_frames[observation_images]

    first_frame = np.full(len(initial_xyz), len(tracked))
    last_frame = np.full(len(initial_xyz), -1)
    np.minimum.at(first_frame, track_ids, observation_frames)
    np.maximum.at(last_frame, track_ids, observation_frames)
    keep = first_frame[track_ids] < last_frame[track_ids]
    ids, track_ids, observation_images = ids[keep], track_ids[keep], observation_images[keep]
    observation_frames = image_frames[observation_images]

    # Keep the component connected to the origin so the solve has a fixed reference frame.
    frame_count = len(tracked)
    graph_size = frame_count + len(initial_xyz)
    graph = sparse.coo_matrix(
        (np.ones(len(ids), dtype=bool), (observation_frames, frame_count + track_ids)),
        shape=(graph_size, graph_size),
    ).tocsr()
    _, labels = connected_components(graph, directed=False)
    keep = labels[observation_frames] == labels[0]
    used_tracks, track_ids = np.unique(track_ids[keep], return_inverse=True)
    if not len(used_tracks):
        return None
    return BundleTracks(
        initial_world_from_left, initial_xyz[used_tracks], track_ids, observation_frames[keep],
        side_indices[observation_images[keep]], pixels[ids[keep]],
    )


def refine_bundle_track_pixels(
    dataset: DatasetLoader, tracks: BundleTracks | None, *, gray_overrides: GrayFrameOverrides | None = None,
) -> BundleTracks | None:
    """Refine verified observations in short temporal spans and rectified stereo pairs.

    Each temporal span uses one fixed same-camera anchor. Stereo alignment uses
    the left observation after temporal refinement. Unreliable patch matches
    keep their original coordinates so both bundle solves use the same tracks.
    """
    if tracks is None or not len(tracks.pixels):
        return tracks

    videos = (dataset.get_left_video(), dataset.get_right_video())
    image_count = 2 * len(tracks.initial_world_from_left)
    image_ids = 2 * tracks.frames + tracks.sides
    pixels = tracks.pixels.copy()

    @lru_cache(maxsize=24)
    def gray_image(image_id: int) -> NDArray[np.uint8]:
        frame, side = divmod(image_id, 2)
        return tracking_gray_frame(videos[side][frame], CameraSides[side], frame, gray_overrides)

    def refine_pairs(sources: IndexArray, targets: IndexArray, *, stereo: bool = False) -> None:
        if not len(targets):
            return
        pair_ids = image_ids[sources] * image_count + image_ids[targets]
        order = np.argsort(pair_ids)
        sorted_pairs = pair_ids[order]
        boundaries = np.flatnonzero(sorted_pairs[1:] != sorted_pairs[:-1]) + 1
        for group in np.split(order, boundaries):
            source_image, target_image = divmod(int(pair_ids[group[0]]), image_count)
            source_xy = pixels[sources[group]].astype(np.float32)
            target_ids = targets[group]
            target_xy = tracks.pixels[target_ids].astype(np.float32)
            corrected, keep = _align_patches(gray_image(source_image), gray_image(target_image), source_xy, target_xy)
            if stereo:
                # Check the rectified geometry without forcing the right point onto a scanline.
                keep &= np.abs(source_xy[:, 1] - corrected[:, 1]) <= _PATCH_MAX_STEREO_ROW_ERROR_PX
                keep &= source_xy[:, 0] > corrected[:, 0]
            pixels[target_ids[keep]] = corrected[keep]

    # Track construction guarantees at most one observation per landmark and image.
    keys = tracks.point_ids * image_count + image_ids
    by_key = np.argsort(keys)
    right = np.flatnonzero(tracks.sides == 1)
    left = by_key[np.searchsorted(keys, keys[right] - 1, sorter=by_key)]
    paired = keys[left] == keys[right] - 1
    stereo_sources, stereo_targets = left[paired], right[paired]

    by_track = np.lexsort((tracks.frames, tracks.point_ids, tracks.sides))
    temporal_sources = np.empty(len(pixels), dtype=np.intp)
    anchor = by_track[0]
    for observation in by_track:
        if (
            tracks.sides[observation] != tracks.sides[anchor]
            or tracks.point_ids[observation] != tracks.point_ids[anchor]
            or tracks.frames[observation] - tracks.frames[anchor] > _PATCH_MAX_FRAME_GAP
        ):
            anchor = observation
        temporal_sources[observation] = anchor
    use_temporal = temporal_sources != np.arange(len(pixels))
    use_temporal[stereo_targets] = False
    temporal_targets = np.flatnonzero(use_temporal)
    refine_pairs(temporal_sources[temporal_targets], temporal_targets)
    refine_pairs(stereo_sources, stereo_targets, stereo=True)
    return replace(tracks, pixels=pixels)


def _align_patches(
    source_image: NDArray[np.uint8], target_image: NDArray[np.uint8],
    source_xy: NDArray[np.float32], target_xy: NDArray[np.float32],
) -> tuple[NDArray[np.float32], NDArray[np.bool_]]:
    """Run small, bidirectional Lucas–Kanade updates from the SIFT coordinates."""
    margin = _PATCH_WIDTH_PX // 2 + 1
    source_limit = np.array(source_image.shape[::-1]) - margin
    target_limit = np.array(target_image.shape[::-1]) - margin
    inside = ((source_xy >= margin) & (source_xy < source_limit)).all(axis=1)
    inside &= ((target_xy >= margin) & (target_xy < target_limit)).all(axis=1)
    candidates = np.flatnonzero(inside)
    corrected = target_xy.copy()
    keep = np.zeros(len(target_xy), dtype=bool)
    if not len(candidates):
        return corrected, keep

    options = dict(
        winSize=(_PATCH_WIDTH_PX, _PATCH_WIDTH_PX), maxLevel=0,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 0.01),
        flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
    )
    source = source_xy[candidates]
    target = target_xy[candidates]
    forward, status, _ = cv2.calcOpticalFlowPyrLK(source_image, target_image, source, target.copy(), **options)
    valid = status.ravel().astype(bool) & (np.linalg.norm(forward - target, axis=1) <= _PATCH_MAX_SHIFT_PX)
    valid &= ((forward >= margin) & (forward < target_limit)).all(axis=1)
    candidates = candidates[valid]
    if not len(candidates):
        return corrected, keep

    source, forward = source[valid], forward[valid]
    backward, status, _ = cv2.calcOpticalFlowPyrLK(target_image, source_image, forward, source.copy(), **options)
    valid = status.ravel().astype(bool) & (np.linalg.norm(backward - source, axis=1) <= _PATCH_MAX_ROUND_TRIP_PX)
    keep[candidates[valid]] = True
    corrected[candidates[valid]] = forward[valid]
    return corrected, keep


def _stereo_transform(calibration: StereoCalibration) -> FloatArray:
    transform = calibration.left_from_right
    if transform is None or not np.isfinite(transform).all() or np.linalg.norm(transform[:3, 3]) == 0:
        raise ValueError("Bundle adjustment needs a calibrated stereo transform with a nonzero baseline.")
    return transform


def _stereo_projections(intrinsics: FloatArray, left_from_right: FloatArray) -> FloatArray:
    camera_from_left = np.stack((np.eye(4), np.linalg.inv(left_from_right)))
    return intrinsics @ camera_from_left[:, :3]


def _refine_stereo_model(
    corrections: FloatArray,
    nominal_intrinsics: FloatArray,
    nominal_left_from_right: FloatArray,
    baseline_tangent: FloatArray,
) -> tuple[FloatArray, FloatArray]:
    """Apply intrinsics and stereo corrections while preserving the baseline length."""
    intrinsics = nominal_intrinsics.copy()
    intrinsic_corrections = corrections[:8].reshape(2, 4)
    axes = np.arange(2)
    intrinsics[:, axes, axes] *= np.exp(_FOCAL_LOG_SCALE * intrinsic_corrections[:, :2])
    intrinsics[:, :2, 2] += _PRINCIPAL_POINT_SCALE_PX * intrinsic_corrections[:, 2:]
    left_from_right = nominal_left_from_right.copy()
    correction_rotation = Rotation.from_rotvec(_STEREO_ROTATION_SCALE_RAD * corrections[8:11])
    left_from_right[:3, :3] = correction_rotation.as_matrix() @ nominal_left_from_right[:3, :3]
    baseline = nominal_left_from_right[:3, 3]
    length = np.linalg.norm(baseline)
    direction = baseline / length + _BASELINE_DIRECTION_SCALE_RAD * (baseline_tangent @ corrections[11:])
    left_from_right[:3, 3] = length * direction / np.linalg.norm(direction)
    return intrinsics, left_from_right


def _observation_dependencies(
    tracks: BundleTracks, movable: IndexArray, pose_indices: IndexArray, refine_calibration: bool,
) -> sparse.csr_matrix:
    """Build the sparse Jacobian pattern for pixel and calibration residuals."""
    frames, sides, point_ids = tracks.frames, tracks.sides, tracks.point_ids
    observations = np.arange(len(frames), dtype=np.int32)
    adjustable = np.flatnonzero(pose_indices[frames] >= 0).astype(np.int32)
    pose_value_count = 6 * len(movable)
    geometry_value_count = pose_value_count + tracks.points.size
    rows = [np.repeat(observations, 3), np.repeat(adjustable, 6)]
    columns = [
        (pose_value_count + 3 * point_ids[:, None] + np.arange(3, dtype=np.int32)).ravel(),
        (6 * pose_indices[frames[adjustable], None] + np.arange(6, dtype=np.int32)).ravel(),
    ]
    value_count = geometry_value_count
    if refine_calibration:
        # Every pixel uses its camera's intrinsics. Right pixels also use the stereo transform.
        right_rows = observations[sides == 1]
        rows.extend((np.repeat(observations, 4), np.repeat(right_rows, 5)))
        columns.extend((
            (geometry_value_count + 4 * sides[:, None] + np.arange(4, dtype=np.int32)).ravel(),
            np.tile(geometry_value_count + np.arange(8, 13, dtype=np.int32), len(right_rows)),
        ))
        value_count += _CALIBRATION_PARAMETER_COUNT
    observation_rows = np.concatenate(rows)
    dependencies = sparse.coo_matrix(
        (np.ones(len(observation_rows), dtype=bool), (observation_rows, np.concatenate(columns))),
        shape=(len(frames), value_count),
    ).tocsr()
    pattern = dependencies[np.repeat(observations, 2)]
    if refine_calibration:
        prior_rows = np.arange(_CALIBRATION_PARAMETER_COUNT)
        prior_pattern = sparse.coo_matrix(
            (np.ones(len(prior_rows), dtype=bool), (prior_rows, geometry_value_count + prior_rows)),
            shape=(_CALIBRATION_PARAMETER_COUNT, value_count),
        )
        pattern = sparse.vstack((pattern, prior_pattern), format="csr")
    return pattern


def compare_bundle_adjustments(
    poses: RigTrajectory,
    calibration: StereoCalibration,
    tracks: BundleTracks | None,
) -> tuple[BundleAdjustment, BundleAdjustment]:
    """Fit the trajectory with fixed calibration, then jointly refine the fitted model."""
    nominal_intrinsics = np.stack((calibration.left.camera_matrix, calibration.right.camera_matrix))
    nominal_left_from_right = _stereo_transform(calibration)
    fallback = BundleAdjustment(
        poses.world_from_rig.copy(), nominal_intrinsics, nominal_left_from_right.copy(),
        np.empty(0, dtype=np.intp), np.nan, False,
    )
    if tracks is None:
        print("No verified tracks link different timestamps.")
        return fallback, fallback

    frame_point_pairs = np.unique(tracks.frames.astype(np.int64) * len(tracks.points) + tracks.point_ids)
    track_counts = np.bincount(frame_point_pairs // len(tracks.points), minlength=len(poses.timestamp_ms))
    movable = np.flatnonzero(track_counts[1:] >= 6) + 1
    if not len(movable):
        print("No pose connected to the origin has enough shared landmarks to refine.")
        return fallback, fallback

    fixed = _adjust_bundle(tracks, movable, fallback)
    refined = _adjust_bundle(tracks, movable, fixed, refine_calibration=True)
    return fixed, refined


def refine_bundle_with_imu(
    dataset: DatasetLoader,
    poses: RigTrajectory,
    tracks: BundleTracks | None,
    visual_bundle: BundleAdjustment,
    *,
    weight: float = 1.0,
) -> BundleAdjustment | None:
    """Refine a visual fit with consecutive-frame IMU factors and shared bias estimates."""
    if not np.isfinite(weight) or weight < 0:
        raise ValueError("IMU weight must be finite and nonnegative.")
    if weight == 0 or tracks is None or not len(visual_bundle.refined_frames):
        return None
    calibration = dataset.calibration
    left_from_imu = calibration.left_from_imu
    if left_from_imu is None or not np.isfinite(left_from_imu).all():
        print("No usable IMU-to-left-camera calibration.")
        return None
    if not np.array_equal(dataset.get_timestamps(), poses.timestamp_ms):
        raise ValueError("IMU bundle adjustment needs the dataset and pose timestamps to match.")

    # Form candidates in the full recording so a missing pose never joins nonadjacent frames.
    supported = np.zeros(len(poses.timestamp_ms), dtype=bool)
    supported[0] = True
    supported[visual_bundle.refined_frames] = True
    start_frames = np.flatnonzero(supported[:-1] & supported[1:])
    samples = dataset.get_imu()[["timestamp_ms", "ax", "ay", "az", "gx", "gy", "gz"]].to_numpy(dtype=float)
    intervals = preintegrate_imu(
        poses.timestamp_ms, samples, start_frames, frame_period_ms=1000 / calibration.fps,
    )
    if intervals is None:
        print("No consecutive bundle poses have a complete IMU interval.")
        return None
    frames, indices = np.unique(np.r_[intervals.start_frames, intervals.start_frames + 1], return_inverse=True)
    first, second = np.split(indices, 2)
    print(f"Using IMU factors for {len(first):,}/{len(start_frames):,} consecutive bundle-pose pairs.")
    imu = _BundleImu(intervals, left_from_imu, frames, first, second, weight)
    result = _adjust_bundle(tracks, visual_bundle.refined_frames, visual_bundle, imu=imu)
    return None if result is visual_bundle else result


def _adjust_bundle(
    tracks: BundleTracks,
    movable: IndexArray,
    previous: BundleAdjustment,
    *,
    refine_calibration: bool = False,
    imu: _BundleImu | None = None,
) -> BundleAdjustment:
    frames, sides, point_ids = tracks.frames, tracks.sides, tracks.point_ids
    nominal_intrinsics = previous.intrinsics
    nominal_left_from_right = previous.left_from_right
    supported = np.unique(frames)
    left_from_world = np.full_like(tracks.initial_world_from_left, np.nan)
    left_from_world[supported] = np.linalg.inv(previous.world_from_rig[supported])
    initial_poses = np.column_stack((
        Rotation.from_matrix(left_from_world[movable, :3, :3]).as_rotvec(),
        left_from_world[movable, :3, 3],
    ))
    initial_points = tracks.points if previous.landmarks is None else previous.landmarks
    initial_geometry = np.r_[initial_poses.ravel(), initial_points.ravel()]
    pose_value_count = 6 * len(movable)
    geometry_value_count = len(initial_geometry)
    correction_count = _CALIBRATION_PARAMETER_COUNT if refine_calibration else 0
    imu_offset = geometry_value_count + correction_count
    imu_state = imu.initial_state(left_from_world) if imu is not None else np.empty(0)
    initial = np.r_[initial_geometry, np.zeros(correction_count), imu_state]

    pose_indices = np.full(len(previous.world_from_rig), -1, dtype=np.int32)
    pose_indices[movable] = np.arange(len(movable), dtype=np.int32)
    jac_sparsity = _observation_dependencies(tracks, movable, pose_indices, refine_calibration)
    if imu is not None:
        padded = sparse.hstack((jac_sparsity, sparse.csr_matrix((jac_sparsity.shape[0], len(imu_state)))))
        jac_sparsity = sparse.vstack((padded, imu.dependencies(pose_indices, imu_offset)), format="csr")
    nominal_projections = _stereo_projections(nominal_intrinsics, nominal_left_from_right)
    if refine_calibration:
        baseline_tangent = null_space(nominal_left_from_right[None, :3, 3])

    def set_poses(parameters):
        pose = parameters[:pose_value_count].reshape(-1, 6)
        left_from_world[movable, :3, :3] = Rotation.from_rotvec(pose[:, :3]).as_matrix()
        left_from_world[movable, :3, 3] = pose[:, 3:]

    def residuals(parameters):
        set_poses(parameters)
        camera_projections = nominal_projections
        corrections = parameters[geometry_value_count:imu_offset]
        if refine_calibration:
            intrinsics, left_from_right = _refine_stereo_model(
                corrections, nominal_intrinsics, nominal_left_from_right, baseline_tangent
            )
            camera_projections = _stereo_projections(intrinsics, left_from_right)
        projections = camera_projections[None] @ left_from_world[:, None]
        xyz = parameters[pose_value_count:geometry_value_count].reshape(-1, 3)
        xy, _ = _project_points(xyz[point_ids], projections[frames, sides])
        pixels_and_calibration = np.r_[(xy - tracks.pixels).ravel(), corrections]
        if imu is None:
            return pixels_and_calibration
        return np.r_[pixels_and_calibration, imu.residuals(left_from_world, parameters[imu_offset:])]

    mode = "Refine calibration" if refine_calibration else "Fixed calibration"
    if imu is not None:
        mode = "IMU-assisted bundle adjustment"
    print(f"{mode} with {len(movable):,} rig poses, {len(tracks.points):,} landmarks, and {len(frames):,} observations.")
    limit = np.full(len(initial), np.inf)
    limit[geometry_value_count:imu_offset] = _CALIBRATION_LIMIT
    initial_residuals = residuals(initial)
    fit = least_squares(
        residuals, initial, jac_sparsity=jac_sparsity, x_scale="jac", bounds=(-limit, limit),
        loss="soft_l1", f_scale=_REPROJECTION_SCALE_PX,
        tr_options={"maxiter": 60 if imu is not None else 40},
        # Pose changes from the IMU may be small relative to the total pixel cost.
        ftol=5e-5 if imu is not None else 1e-3, max_nfev=40 if imu is not None else 60, verbose=1,
    )
    initial_cost = _REPROJECTION_SCALE_PX**2 * np.sum(
        np.hypot(1.0, initial_residuals / _REPROJECTION_SCALE_PX) - 1.0
    )
    if not np.isfinite(fit.x).all() or not np.isfinite(fit.cost) or fit.cost >= initial_cost:
        print("The adjustment did not reduce the objective. Using the input model.")
        return previous

    pixel_residual_count = 2 * len(frames)
    before = np.linalg.norm(initial_residuals[:pixel_residual_count]) / np.sqrt(len(frames))
    after = np.linalg.norm(fit.fun[:pixel_residual_count]) / np.sqrt(len(frames))
    print(f"Reprojection RMSE: {before:.3f} → {after:.3f} px.")
    intrinsics, left_from_right = nominal_intrinsics, nominal_left_from_right
    if refine_calibration:
        intrinsics, left_from_right = _refine_stereo_model(
            fit.x[geometry_value_count:imu_offset], nominal_intrinsics, nominal_left_from_right, baseline_tangent
        )

    set_poses(fit.x)
    world_from_left = previous.world_from_rig.copy()
    world_from_left[movable] = np.linalg.inv(left_from_world[movable])
    landmarks = fit.x[pose_value_count:geometry_value_count].reshape(-1, 3)
    estimate = imu.estimate(fit.x[imu_offset:]) if imu is not None else None
    return BundleAdjustment(
        world_from_left, intrinsics, left_from_right, movable, float(after), fit.success, landmarks, estimate,
    )
