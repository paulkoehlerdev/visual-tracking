"""Refine a stereo trajectory and its landmarks using shared pixel observations."""

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy import sparse
from scipy.linalg import null_space
from scipy.optimize import least_squares
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

if __package__:
    from scripts.dataset import StereoCalibration
    from scripts.sift_matching import MatchArchive
    from scripts.sift_pose import RigTrajectory, _triangulate_stereo
else:
    from dataset import StereoCalibration
    from sift_matching import MatchArchive
    from sift_pose import RigTrajectory, _triangulate_stereo


type FloatArray = NDArray[np.float64]
type IndexArray = NDArray[np.int32 | np.intp]

_LINK_ERROR_PX = 4.0
_TRACK_ERROR_PX = 6.0

# Scales for small corrections to the supplied rectified camera model.
_FOCAL_LOG_SCALE = 0.01
_PRINCIPAL_POINT_SCALE_PX = 2.0
_STEREO_ROTATION_SCALE_RAD = np.deg2rad(0.1)
_BASELINE_DIRECTION_SCALE_RAD = np.deg2rad(0.2)
_CALIBRATION_LIMIT = 3.0
_CALIBRATION_PARAMETER_COUNT = 13
_REPROJECTION_SCALE_PX = 2.0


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
class BundleAdjustment:
    """Left-camera poses and the effective stereo calibration used to fit them."""

    world_from_rig: FloatArray
    intrinsics: FloatArray
    left_from_right: FloatArray
    refined_frames: IndexArray
    reprojection_rmse_px: float
    converged: bool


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

    fixed, geometry = _adjust_bundle(tracks, movable, fallback)
    refined, _ = _adjust_bundle(tracks, movable, fixed, initial_geometry=geometry)
    return fixed, refined


def _adjust_bundle(
    tracks: BundleTracks,
    movable: IndexArray,
    previous: BundleAdjustment,
    *,
    initial_geometry: FloatArray | None = None,
) -> tuple[BundleAdjustment, FloatArray]:
    frames, sides, point_ids = tracks.frames, tracks.sides, tracks.point_ids
    nominal_intrinsics = previous.intrinsics
    nominal_left_from_right = previous.left_from_right
    supported = np.unique(frames)
    left_from_world = np.full_like(tracks.initial_world_from_left, np.nan)
    left_from_world[supported] = np.linalg.inv(tracks.initial_world_from_left[supported])
    refine_calibration = initial_geometry is not None
    if initial_geometry is None:
        initial_poses = np.column_stack((
            Rotation.from_matrix(left_from_world[movable, :3, :3]).as_rotvec(),
            left_from_world[movable, :3, 3],
        ))
        initial_geometry = np.r_[initial_poses.ravel(), tracks.points.ravel()]
    pose_value_count = 6 * len(movable)
    geometry_value_count = len(initial_geometry)
    correction_count = _CALIBRATION_PARAMETER_COUNT if refine_calibration else 0
    initial = np.r_[initial_geometry, np.zeros(correction_count)]

    pose_indices = np.full(len(previous.world_from_rig), -1, dtype=np.int32)
    pose_indices[movable] = np.arange(len(movable), dtype=np.int32)
    jac_sparsity = _observation_dependencies(tracks, movable, pose_indices, refine_calibration)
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
        corrections = parameters[geometry_value_count:]
        if refine_calibration:
            intrinsics, left_from_right = _refine_stereo_model(
                corrections, nominal_intrinsics, nominal_left_from_right, baseline_tangent
            )
            camera_projections = _stereo_projections(intrinsics, left_from_right)
        projections = camera_projections[None] @ left_from_world[:, None]
        xyz = parameters[pose_value_count:geometry_value_count].reshape(-1, 3)
        xy, _ = _project_points(xyz[point_ids], projections[frames, sides])
        return np.r_[(xy - tracks.pixels).ravel(), corrections]

    mode = "Refine calibration" if refine_calibration else "Fixed calibration"
    print(f"{mode} with {len(movable):,} rig poses, {len(tracks.points):,} landmarks, and {len(frames):,} observations.")
    limit = np.r_[np.full(geometry_value_count, np.inf), np.full(correction_count, _CALIBRATION_LIMIT)]
    initial_residuals = residuals(initial)
    fit = least_squares(
        residuals, initial, jac_sparsity=jac_sparsity, x_scale="jac", bounds=(-limit, limit),
        loss="soft_l1", f_scale=_REPROJECTION_SCALE_PX,
        tr_options={"maxiter": 40}, ftol=1e-3, max_nfev=60, verbose=1,
    )
    initial_cost = _REPROJECTION_SCALE_PX**2 * np.sum(
        np.hypot(1.0, initial_residuals / _REPROJECTION_SCALE_PX) - 1.0
    )
    if not np.isfinite(fit.x).all() or not np.isfinite(fit.cost) or fit.cost >= initial_cost:
        print("The adjustment did not reduce the reprojection objective. Using the input model.")
        return previous, initial_geometry

    pixel_residual_count = 2 * len(frames)
    before = np.linalg.norm(initial_residuals[:pixel_residual_count]) / np.sqrt(len(frames))
    after = np.linalg.norm(fit.fun[:pixel_residual_count]) / np.sqrt(len(frames))
    print(f"Reprojection RMSE: {before:.3f} → {after:.3f} px.")
    intrinsics, left_from_right = nominal_intrinsics, nominal_left_from_right
    if refine_calibration:
        intrinsics, left_from_right = _refine_stereo_model(
            fit.x[geometry_value_count:], nominal_intrinsics, nominal_left_from_right, baseline_tangent
        )

    set_poses(fit.x)
    world_from_left = previous.world_from_rig.copy()
    world_from_left[movable] = np.linalg.inv(left_from_world[movable])
    result = BundleAdjustment(world_from_left, intrinsics, left_from_right, movable, float(after), fit.success)
    return result, fit.x[:geometry_value_count]
