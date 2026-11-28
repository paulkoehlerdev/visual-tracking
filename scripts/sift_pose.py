"""Estimate one stereo rig trajectory from saved SIFT keypoints and matches."""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.optimize import least_squares

if __package__:
    from scripts.dataset import CameraSides, StereoCalibration
    from scripts.sift_matching import MatchArchive
else:
    from dataset import CameraSides, StereoCalibration
    from sift_matching import MatchArchive

type FloatArray = NDArray[np.float64]
type MatchIndices = NDArray[np.int32]
type StereoArrays = tuple[FloatArray, FloatArray]

_MIN_INLIERS = 8
_PNP_ERROR_PX = 3.0
_STEREO_ERROR_PX = 2.0
_MIN_PARALLAX_SINE = np.sin(np.deg2rad(0.2))
_REFERENCE_FRAME_INTERVAL = 10


@dataclass(frozen=True, slots=True)
class RigTrajectory:
    """One pose per stereo frame at the optical midpoint, relative to the first pose."""

    timestamp_ms: FloatArray
    world_from_rig: FloatArray
    inlier_count: NDArray[np.int32]

    @property
    def tracked(self) -> NDArray[np.bool_]:
        return np.isfinite(self.world_from_rig[:, 0, 3])


def estimate_camera_poses(
    features: Mapping[str, NDArray], matches: MatchArchive, calibration: StereoCalibration
) -> RigTrajectory:
    """Track a rectified stereo rig, leaving NaN poses when matches cannot support PnP."""
    timestamps = np.asarray(features["timestamp_ms"], dtype=np.float64)
    if timestamps.size == 0 or not np.array_equal(timestamps, matches["timestamp_ms"]):
        raise ValueError("Expected matching frame timestamps in the SIFT feature and match archives.")

    left_from_right = calibration.left_from_right
    if (
        left_from_right is None
        or not np.isfinite(left_from_right).all()
        or np.linalg.norm(left_from_right[:3, 3]) == 0
    ):
        raise ValueError("Pose estimation needs a calibrated stereo transform with a nonzero baseline.")
    intrinsics = (calibration.left.camera_matrix, calibration.right.camera_matrix)
    rig_from_camera = (np.eye(4), left_from_right)
    projections = (intrinsics[0] @ np.eye(4)[:3], intrinsics[1] @ np.linalg.inv(left_from_right)[:3])

    pixels = [
        np.split(np.asarray(features[f"{side}_keypoints"][:, :2], dtype=np.float64), features[f"{side}_offsets"][1:-1])
        for side in CameraSides
    ]
    image_cameras = matches["image_camera"]
    images_by_camera = [np.flatnonzero(image_cameras == side) for side in CameraSides]
    frames = np.arange(len(timestamps))
    if any(
        not np.array_equal(matches["image_frame_index"][images], frames)
        for images in images_by_camera
    ):
        raise ValueError("Expected one left and one right SIFT image per timestamp in frame order.")

    # The match writer stores lexicographically sorted image pairs with local keypoint indices.
    image_count = len(image_cameras)
    first_images, second_images = matches["image_pairs"].T.astype(np.int64)
    pair_ids = first_images * image_count + second_images
    offsets = matches["pair_offsets"]
    keypoint_indices = matches["keypoint_indices"]

    def pair_matches(first: int, second: int) -> MatchIndices:
        start, end = sorted((first, second))
        pair_id = start * image_count + end
        row = np.searchsorted(pair_ids, pair_id)
        if row == len(pair_ids) or pair_ids[row] != pair_id:
            return keypoint_indices[:0]
        indices = keypoint_indices[offsets[row]:offsets[row + 1]]
        return indices if first < second else indices[:, ::-1]

    def triangulate_frame(frame: int) -> StereoArrays:
        left_images, right_images = images_by_camera
        return _triangulate_stereo(
            pixels[0][frame], pixels[1][frame], pair_matches(left_images[frame], right_images[frame]),
            *projections, left_from_right[:3, 3],
        )

    def solve_toward_frame(
        source: int, target: int, source_points: StereoArrays,
    ) -> tuple[FloatArray, int] | None:
        observations = []
        for points, view_pixels, image_ids in zip(source_points, pixels, images_by_camera, strict=True):
            source_ids, target_ids = pair_matches(image_ids[source], image_ids[target]).T
            xyz, xy = points[source_ids], view_pixels[target][target_ids]
            valid = np.isfinite(xyz).all(axis=1) & np.isfinite(xy).all(axis=1)
            observations.append((xyz[valid], xy[valid]))
        return _solve_rig_pnp(observations, intrinsics, rig_from_camera, projections)

    world_from_left = np.full((len(timestamps), 4, 4), np.nan)
    world_from_left[0] = np.eye(4)
    inlier_count = np.zeros(len(timestamps), dtype=np.int32)

    reference = previous = 0
    reference_points = previous_points = triangulate_frame(0)
    for frame in range(1, len(timestamps)):
        target_points = triangulate_frame(frame)
        # Reuse a short-lived reference to limit drift. Fall back when it loses overlap.
        candidates = [(reference, reference_points)]
        if previous != reference:
            candidates.append((previous, previous_points))
        for source, source_points in candidates:
            solution = solve_toward_frame(source, frame, source_points)
            if solution is not None:
                target_from_source, inlier_count[frame] = solution
                source_from_target = np.linalg.inv(target_from_source)
            else:
                # The target stereo pair can supply depth when the reference view has too little.
                solution = solve_toward_frame(frame, source, target_points)
                if solution is None:
                    continue
                source_from_target, inlier_count[frame] = solution

            world_from_left[frame] = world_from_left[source] @ source_from_target
            if frame - reference >= _REFERENCE_FRAME_INTERVAL or source != reference:
                reference, reference_points = frame, target_points
            previous, previous_points = frame, target_points
            break

    # Shift each pose to the midpoint and place the world origin at its initial position.
    world_from_rig = world_from_left.copy()
    world_from_rig[:, :3, 3] += (world_from_left[:, :3, :3] - np.eye(3)) @ calibration.midpoint_in_left
    return RigTrajectory(timestamps, world_from_rig, inlier_count)


def _triangulate_stereo(
    left_pixels: FloatArray,
    right_pixels: FloatArray,
    stereo_matches: MatchIndices,
    left_projection: FloatArray,
    right_projection: FloatArray,
    right_center: FloatArray,
) -> StereoArrays:
    """Index the same rig-frame 3D points by the original keypoints in each image."""
    by_left_keypoint = np.full((len(left_pixels), 3), np.nan)
    by_right_keypoint = np.full((len(right_pixels), 3), np.nan)
    if not len(stereo_matches):
        return by_left_keypoint, by_right_keypoint

    left_ids, right_ids = stereo_matches.T
    left = left_pixels[left_ids]
    right = right_pixels[right_ids]
    homogeneous = cv2.triangulatePoints(left_projection, right_projection, left.T, right.T).T
    finite = np.isfinite(homogeneous).all(axis=1) & (np.abs(homogeneous[:, 3]) > 1e-12)
    points = homogeneous[finite] / homogeneous[finite, 3:4]
    left_projected = points @ left_projection.T
    right_projected = points @ right_projection.T
    in_front = (left_projected[:, 2] > 0) & (right_projected[:, 2] > 0)
    rows = np.flatnonzero(finite)[in_front]
    left_projected = left_projected[in_front]
    right_projected = right_projected[in_front]
    left_error = np.linalg.norm(left_projected[:, :2] / left_projected[:, 2:3] - left[rows], axis=1)
    right_error = np.linalg.norm(right_projected[:, :2] / right_projected[:, 2:3] - right[rows], axis=1)

    left_rays = points[in_front, :3]
    right_rays = left_rays - right_center
    ray_norms = np.linalg.norm(left_rays, axis=1) * np.linalg.norm(right_rays, axis=1)
    cross_norm = np.linalg.norm(np.cross(left_rays, right_rays), axis=1)
    keep = (
        (left_error <= _STEREO_ERROR_PX)
        & (right_error <= _STEREO_ERROR_PX)
        & (cross_norm >= _MIN_PARALLAX_SINE * ray_norms)
    )
    by_left_keypoint[left_ids[rows[keep]]] = left_rays[keep]
    by_right_keypoint[right_ids[rows[keep]]] = left_rays[keep]
    return by_left_keypoint, by_right_keypoint


def _solve_rig_pnp(
    observations: Sequence[tuple[FloatArray, FloatArray]],
    intrinsics: StereoArrays,
    rig_from_camera: StereoArrays,
    projections: StereoArrays,
) -> tuple[FloatArray, int] | None:
    """Seed from either view, then fit one transform to both cameras' inliers."""
    def support(pose: FloatArray) -> tuple[list[NDArray[np.bool_]], tuple[int, float]]:
        masks = []
        count, error = 0, 0.0
        for (points, pixels), projection in zip(observations, projections, strict=True):
            residual, depth = _reprojection_error(points, pixels, pose, projection)
            squared_error = np.sum(residual**2, axis=1)
            inliers = (depth > 0) & (squared_error <= _PNP_ERROR_PX**2)
            masks.append(inliers)
            count += int(inliers.sum())
            error += float(squared_error[inliers].sum())
        return masks, (count, -error)

    candidates = []
    for (points, pixels), matrix, extrinsic in zip(observations, intrinsics, rig_from_camera, strict=True):
        camera_from_source = _solve_pnp(points, pixels, matrix)
        if camera_from_source is not None:
            pose = extrinsic @ camera_from_source
            masks, score = support(pose)
            candidates.append((pose, masks, score))
    if not candidates:
        return None

    pose, masks, (count, _) = max(candidates, key=lambda candidate: candidate[2])
    if count < _MIN_INLIERS:
        return None
    inlier_views = [
        (points[mask], pixels[mask], projection)
        for (points, pixels), mask, projection in zip(observations, masks, projections, strict=True)
        if mask.any()
    ]
    if len(inlier_views) < 2:
        return pose, count

    def residuals(parameters: FloatArray) -> FloatArray:
        transform = _pose_matrix(parameters[:3], parameters[3:])
        return np.concatenate([
            _reprojection_error(points, pixels, transform, projection)[0].ravel()
            for points, pixels, projection in inlier_views
        ])

    initial = np.r_[cv2.Rodrigues(pose[:3, :3])[0].ravel(), pose[:3, 3]]
    fit = least_squares(residuals, initial, method="lm", max_nfev=30)
    if fit.success and np.isfinite(fit.x).all():
        refined = _pose_matrix(fit.x[:3], fit.x[3:])
        _, (refined_count, _) = support(refined)
        if refined_count >= _MIN_INLIERS:
            return refined, refined_count
    return pose, count


def _reprojection_error(
    points: FloatArray, pixels: FloatArray, pose: FloatArray, projection: FloatArray,
) -> tuple[FloatArray, FloatArray]:
    camera_from_source = projection @ pose
    projected = points @ camera_from_source[:, :3].T + camera_from_source[:, 3]
    depth = projected[:, 2]
    return projected[:, :2] / np.maximum(depth[:, None], 1e-8) - pixels, depth


def _solve_pnp(points: FloatArray, pixels: FloatArray, intrinsics: FloatArray) -> FloatArray | None:
    if len(points) < _MIN_INLIERS:
        return None

    success, rotation, translation, inliers = cv2.solvePnPRansac(
        points, pixels, intrinsics, None, iterationsCount=200, reprojectionError=_PNP_ERROR_PX,
        confidence=0.999, flags=cv2.SOLVEPNP_EPNP,
    )
    if not success or inliers is None or len(inliers) < max(_MIN_INLIERS, 0.25 * len(points)):
        return None

    inliers = inliers.ravel()
    rotation, translation = cv2.solvePnPRefineLM(
        points[inliers], pixels[inliers], intrinsics, None, rotation, translation,
    )
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        return None

    return _pose_matrix(rotation, translation)


def _pose_matrix(rotation: FloatArray, translation: FloatArray) -> FloatArray:
    camera_from_points = np.eye(4)
    camera_from_points[:3, :3] = cv2.Rodrigues(rotation)[0]
    camera_from_points[:3, 3] = translation.ravel()
    return camera_from_points
