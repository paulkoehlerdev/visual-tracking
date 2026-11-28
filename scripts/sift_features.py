"""Extract stereo SIFT features and render their image coordinates as a video."""

import os
from collections.abc import Generator
from contextlib import contextmanager
from os.path import relpath
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal

import cv2
import numpy as np
import pandas as pd
from numpy.typing import NDArray

if __package__:
    from scripts.dataset import CameraSide, CameraSides, DatasetLoader
else:
    from dataset import CameraSide, CameraSides, DatasetLoader

cv2.setNumThreads(os.cpu_count() or 1)

type FeatureArchive = dict[
    str, NDArray[np.float32 | np.float64 | np.int32 | np.int64 | np.uint8]
]
type FeatureArtifact = Literal["archive", "matches", "keyframe_matches", "overlay", "pose_plot"]


_FEATURES_DIR = Path(__file__).resolve().parents[1] / "data" / "features"
_FEATURE_SUFFIXES: dict[FeatureArtifact, str] = {
    "archive": "_sift.npz",
    "matches": "_sift_matches.npz",
    "keyframe_matches": "_sift_keyframe_matches.npz",
    "overlay": "_sift_overlay.mp4",
    "pose_plot": "_sift_poses.png",
}


def feature_path(sequence_name: str, artifact: FeatureArtifact, *, relative: bool = False) -> Path:
    """Locate a feature output for a sequence such as seq01."""
    path = _FEATURES_DIR / f"{sequence_name}{_FEATURE_SUFFIXES[artifact]}"
    return Path(relpath(path)) if relative else path


@contextmanager
def write_feature_output(sequence_name: str, artifact: FeatureArtifact) -> Generator[Path]:
    """Stage an output beside its destination and publish it after a successful write."""
    path = feature_path(sequence_name, artifact)
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".sift-", dir=path.parent) as directory:
        staged_file = Path(directory) / path.name
        yield staged_file
        staged_file.replace(path)


def extract_sift_features(dataset: DatasetLoader) -> FeatureArchive:
    """Extract OpenCV's default SIFT features in original image coordinates."""
    timestamps = dataset.get_timestamps()
    if not np.isfinite(timestamps).all() or not np.all(np.diff(timestamps) > 0):
        raise ValueError("Expected strictly increasing frame timestamps.")

    sift = cv2.SIFT.create()
    features: FeatureArchive = {"timestamp_ms": timestamps}
    videos = (dataset.get_left_video(), dataset.get_right_video())
    for camera, video in zip(CameraSides, videos, strict=True):
        image_size = dataset.calibration.camera(camera).image_size
        arrays = _extract_camera(video, camera, image_size, sift)
        features.update({f"{camera}_{key}": values for key, values in arrays.items()})
    return features


def _extract_camera(
    video: NDArray[np.uint8], camera: CameraSide, image_size: tuple[int, int], sift: cv2.SIFT
) -> FeatureArchive:
    width, height = image_size
    if video.shape[1:3] != (height, width):
        raise ValueError(f"{camera} video dimensions differ from calibration.")

    keypoint_batches: list[NDArray[np.float32]] = []
    descriptor_batches: list[NDArray[np.float32]] = []
    for frame in video:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        keypoints, descriptors = sift.detectAndCompute(gray, None)
        keypoint_batches.append(
            np.asarray(
                [(*kp.pt, kp.size, kp.angle, kp.response) for kp in keypoints],
                dtype=np.float32,
            ).reshape(-1, 5)
        )
        if descriptors is None:
            descriptors = np.empty((0, sift.descriptorSize()), dtype=np.float32)
        descriptor_batches.append(np.asarray(descriptors, dtype=np.float32))

    counts = [len(keypoints) for keypoints in keypoint_batches]
    return {
        "image_size_wh": np.array(image_size, dtype=np.int32),
        "offsets": np.r_[0, np.cumsum(counts, dtype=np.int64)],
        "keypoints": np.concatenate(keypoint_batches),
        "descriptors": np.concatenate(descriptor_batches),
    }


def feature_summary(features: FeatureArchive) -> pd.DataFrame:
    """Report per-camera coverage from the feature offsets."""
    rows = []
    for camera in CameraSides:
        counts = np.diff(features[f"{camera}_offsets"])
        rows.append({
            "camera": camera,
            "frames": len(counts),
            "features": counts.sum(),
            "median per frame": np.median(counts),
            "frames without features": np.count_nonzero(counts == 0),
        })
    return pd.DataFrame(rows).set_index("camera")


def save_feature_archive(sequence_name: str, features: FeatureArchive) -> None:
    """Save the image measurements for a sequence."""
    with write_feature_output(sequence_name, "archive") as path:
        np.savez_compressed(path, allow_pickle=False, **features)


def write_feature_overlay(dataset: DatasetLoader) -> None:
    """Render full-color stereo frames with keypoints from the saved archive."""
    with np.load(feature_path(dataset.sequence_name, "archive"), allow_pickle=False) as archive:
        if not np.array_equal(archive["timestamp_ms"], dataset.get_timestamps()):
            raise ValueError("The feature archive timestamps differ from the sequence.")
        offsets = {camera: archive[f"{camera}_offsets"] for camera in CameraSides}
        coordinates = {
            camera: np.rint(archive[f"{camera}_keypoints"][:, :2]).astype(np.int32)
            for camera in CameraSides
        }
        widths, heights = zip(*(archive[f"{camera}_image_size_wh"] for camera in CameraSides))

    if heights[0] != heights[1]:
        raise ValueError("The side-by-side preview requires equal frame heights.")

    videos = (dataset.get_left_video(), dataset.get_right_video())
    for camera, video, width, height in zip(CameraSides, videos, widths, heights, strict=True):
        if video.shape[1:3] != (height, width):
            raise ValueError(f"{camera} video dimensions differ from the feature archive.")

    size = (int(sum(widths)), int(heights[0]))
    left_width = int(widths[0])
    fps = dataset.calibration.fps
    with write_feature_output(dataset.sequence_name, "overlay") as path:
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter.fourcc(*"avc1"), fps, size)
        try:
            if not writer.isOpened():
                raise OSError("OpenCV could not open an H.264 MP4 video writer.")

            for frame_index, images in enumerate(zip(*videos, strict=True)):
                overlay = np.hstack(images)
                halves = (overlay[:, :left_width], overlay[:, left_width:])
                for camera, image in zip(CameraSides, halves, strict=True):
                    start, stop = offsets[camera][frame_index:frame_index + 2]
                    for x, y in coordinates[camera][start:stop]:
                        cv2.circle(image, (int(x), int(y)), 2, (0, 220, 255), -1, cv2.LINE_AA)
                writer.write(overlay)
        finally:
            writer.release()
