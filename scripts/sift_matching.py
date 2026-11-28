"""Match SIFT descriptors between images in a stereo recording using FLANN."""

import argparse
import os
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor
from typing import Literal, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray

if __package__:
    from scripts.dataset import CameraSides
    from scripts.sift_features import feature_path, write_feature_output
else:
    from dataset import CameraSides
    from sift_features import feature_path, write_feature_output

_FLANN_INDEX_PARAMS = {"algorithm": 1, "trees": 4}  # FLANN_INDEX_KDTREE
_FLANN_SEARCH_PARAMS = {"checks": 32}
_LOCAL_WINDOW_FRAMES = 15
_KEYFRAME_STRIDE_FRAMES = 10

type Pairing = Literal["exhaustive", "keyframes"]


class MatchArchive(TypedDict):
    timestamp_ms: NDArray[np.float64]
    image_camera: NDArray[np.str_]
    image_frame_index: NDArray[np.int32]
    image_pairs: NDArray[np.int32]
    pair_offsets: NDArray[np.int64]
    keypoint_indices: NDArray[np.int32]
    distances: NDArray[np.float32]


def match_sift_features(
    features: Mapping[str, NDArray],
    *,
    pairing: Pairing = "exhaustive",
    ratio: float = 0.8,
    on_progress: Callable[[int, int], None] | None = None,
) -> MatchArchive:
    """Match selected image pairs with a reciprocal two-neighbor ratio test.

    Image IDs alternate left and right at each timestamp. Each attempted pair
    has a row in image_pairs, including pairs with zero matches.
    Keypoint indices are local to the corresponding image in each pair column.
    """
    if not 0 < ratio < 1:
        raise ValueError("The Lowe ratio threshold must be between 0 and 1.")
    timestamps = np.asarray(features["timestamp_ms"], dtype=np.float64)
    if timestamps.ndim != 1 or not timestamps.size:
        raise ValueError("Expected at least one frame timestamp in the SIFT archive.")
    targets_by_image = _match_targets(len(timestamps), pairing)

    camera_descriptors = []
    for camera in CameraSides:
        offsets = features[f"{camera}_offsets"]
        descriptors = np.ascontiguousarray(features[f"{camera}_descriptors"], dtype=np.float32)
        if descriptors.ndim != 2 or descriptors.shape[1] != 128:
            raise ValueError(f"Expected 128-dimensional SIFT descriptors for the {camera} camera.")
        if (
            offsets.shape != (len(timestamps) + 1,)
            or offsets.dtype.kind not in "iu"
            or offsets[0] != 0
            or offsets[-1] != len(descriptors)
            or np.any(offsets[1:] < offsets[:-1])
        ):
            raise ValueError(f"Invalid descriptor offsets for the {camera} camera.")
        camera_descriptors.append([
            descriptors[start:stop] for start, stop in zip(offsets[:-1], offsets[1:], strict=True)
        ])

    images = [image for stereo_frame in zip(*camera_descriptors, strict=True) for image in stereo_frame]
    flann_indices = [
        cv2.flann_Index(descriptors, _FLANN_INDEX_PARAMS) if len(descriptors) >= 2 else None
        for descriptors in images
    ]
    # FLANN returns squared L2 distances, so square the ratio before comparing them.
    ratio_squared = ratio**2
    pair_count = sum(map(len, targets_by_image))
    image_pairs = np.empty((pair_count, 2), dtype=np.int32)

    def match_row(first: int) -> tuple[NDArray[np.int32], NDArray[np.int32], NDArray[np.float32]]:
        targets = targets_by_image[first]
        counts = np.empty(len(targets), dtype=np.int32)
        keypoint_batches = []
        distance_batches = []
        for offset, second in enumerate(targets):
            keypoints, distances = _match_pair(
                images[first], images[second], flann_indices[first], flann_indices[second], ratio_squared
            )
            counts[offset] = len(keypoints)
            keypoint_batches.append(keypoints)
            distance_batches.append(distances)
        return counts, np.concatenate(keypoint_batches), np.concatenate(distance_batches)

    pair_offsets = np.empty(pair_count + 1, dtype=np.int64)
    pair_offsets[0] = 0
    completed = 0
    keypoints_by_row = []
    distances_by_row = []
    if on_progress is not None:
        on_progress(completed, pair_count)
    # Dispatch one task per first image to avoid queuing a future for every pair.
    workers = min(8, os.process_cpu_count() or 1)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        rows = pool.map(match_row, range(len(targets_by_image)))
        for first, (counts, keypoints, distances) in enumerate(rows):
            completed_before_row = completed
            completed += len(counts)
            image_pairs[completed_before_row:completed, 0] = first
            image_pairs[completed_before_row:completed, 1] = targets_by_image[first]
            pair_offsets[completed_before_row + 1:completed + 1] = counts
            keypoints_by_row.append(keypoints)
            distances_by_row.append(distances)
            if on_progress is not None:
                on_progress(completed, pair_count)

    np.cumsum(pair_offsets, out=pair_offsets)
    return {
        "timestamp_ms": timestamps,
        "image_camera": np.tile(CameraSides, len(timestamps)),
        "image_frame_index": np.repeat(np.arange(len(timestamps), dtype=np.int32), len(CameraSides)),
        "image_pairs": image_pairs,
        "pair_offsets": pair_offsets,
        "keypoint_indices": np.concatenate(keypoints_by_row),
        "distances": np.concatenate(distances_by_row),
    }


def _match_targets(frame_count: int, pairing: Pairing) -> list[Sequence[int]]:
    """List later target images for each source image in archive order."""
    cameras_per_frame = len(CameraSides)
    image_count = frame_count * cameras_per_frame
    if pairing == "exhaustive":
        return [range(first + 1, image_count) for first in range(image_count - 1)]
    if pairing != "keyframes":
        raise ValueError(f"Unknown matching strategy {pairing!r}.")

    keyframes = range(CameraSides.index("left"), image_count, cameras_per_frame * _KEYFRAME_STRIDE_FRAMES)
    targets_by_image: list[Sequence[int]] = []
    for first in range(image_count - 1):
        frame = first // cameras_per_frame
        local_stop = cameras_per_frame * min(frame_count, frame + _LOCAL_WINDOW_FRAMES + 1)
        local_targets = range(first + 1, local_stop)
        if first in keyframes:
            # Earlier keyframes and those inside the local window already have a pair.
            distant_targets = (second for second in keyframes if second >= local_stop)
            targets_by_image.append([*local_targets, *distant_targets])
        else:
            targets_by_image.append(local_targets)
    return targets_by_image


def _match_pair(
    query: NDArray[np.float32],
    train: NDArray[np.float32],
    query_index: cv2.flann_Index | None,
    train_index: cv2.flann_Index | None,
    ratio_squared: float,
) -> tuple[NDArray[np.int32], NDArray[np.float32]]:
    if query_index is None or train_index is None:
        return np.empty((0, 2), dtype=np.int32), np.empty(0, dtype=np.float32)

    neighbors, squared_distances = train_index.knnSearch(query, 2, params=_FLANN_SEARCH_PARAMS)
    query_ids = np.flatnonzero(squared_distances[:, 0] < ratio_squared * squared_distances[:, 1])
    if not query_ids.size:
        return np.empty((0, 2), dtype=np.int32), np.empty(0, dtype=np.float32)

    # Only search in reverse for neighbors that passed the forward ratio test.
    train_ids = neighbors[query_ids, 0]
    reverse, reverse_distances = query_index.knnSearch(train[train_ids], 2, params=_FLANN_SEARCH_PARAMS)
    mutual = (
        (reverse[:, 0] == query_ids)
        & (reverse_distances[:, 0] < ratio_squared * reverse_distances[:, 1])
    )
    keep = query_ids[mutual]
    keypoints = np.column_stack((keep, train_ids[mutual])).astype(np.int32)
    return keypoints, np.sqrt(squared_distances[keep, 0])


def match_feature_archive(sequence_name: str, *, pairing: Pairing = "exhaustive") -> MatchArchive:
    """Match a saved SIFT archive and publish the resulting match archive."""
    source = feature_path(sequence_name, "archive")
    if not source.is_file():
        raise FileNotFoundError(f"Missing {source}. Run SIFT extraction for {sequence_name} first.")

    last_percent = -10

    def report_progress(completed: int, total: int) -> None:
        nonlocal last_percent
        percent = completed * 100 // total
        if percent >= last_percent + 10 or completed == total:
            print(f"{sequence_name}: processed {completed:,}/{total:,} image pairs ({percent}%)", flush=True)
            last_percent = percent

    with np.load(source, allow_pickle=False) as features:
        matches = match_sift_features(features, pairing=pairing, on_progress=report_progress)
    artifact = "keyframe_matches" if pairing == "keyframes" else "matches"
    with write_feature_output(sequence_name, artifact) as path:
        np.savez_compressed(path, allow_pickle=False, **matches)
    return matches


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=int, help="sequence scene number, for example 1 for seq01")
    args = parser.parse_args()
    sequence = f"seq{args.scene:02d}"
    try:
        matches = match_feature_archive(sequence)
    except FileNotFoundError as error:
        parser.exit(1, f"{error}\n")
    path = feature_path(sequence, "matches", relative=True)
    print(f"Saved {len(matches['keypoint_indices']):,} correspondences to {path}")


if __name__ == "__main__":
    main()
