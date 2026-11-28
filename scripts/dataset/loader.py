"""Read stereo sequences and their accompanying sensor data."""

import json
from collections.abc import Generator
from contextlib import closing
from functools import cached_property
from pathlib import Path
from typing import cast

import cv2
import numpy as np
import pandas as pd
from numpy.typing import NDArray

from .calibration import CalibrationData, StereoCalibration

_DATA_DIR = Path(__file__).resolve().parents[2] / "data"


class DatasetLoader:
    """Load a sequence by scene number or by directory.

    Both videos are decoded into memory when the sequence is loaded.
    Getters return the stored objects directly.
    """

    def __init__(self, sequence_dir: str | Path | int) -> None:
        if isinstance(sequence_dir, int):
            sequence_dir = _DATA_DIR / "dataset_extracted" / f"seq{sequence_dir:02d}"
            if not sequence_dir.is_dir():
                raise FileNotFoundError(
                    f"Scene directory {sequence_dir} is missing. Check the scene number or run make setup."
                )
        else:
            sequence_dir = Path(sequence_dir)
        self._sequence_dir = sequence_dir
        with (sequence_dir / "calibration.json").open(encoding="utf-8") as file:
            self._calibration = cast(CalibrationData, json.load(file))

        timestamps_path = sequence_dir / "timestamps.csv"
        self._timestamps = pd.read_csv(timestamps_path)["timestamp_ms"].to_numpy(
            dtype=np.float64, copy=True
        )
        if self._timestamps.size == 0:
            raise ValueError(f"No frame timestamps in {timestamps_path}")

        self._imu = pd.read_csv(sequence_dir / "imu.csv")
        try:
            self._trajectory = np.loadtxt(sequence_dir / "trajectory.txt", ndmin=2)
        except FileNotFoundError:
            self._trajectory = None

        self._left_video = _load_video(sequence_dir / "left.mp4", self._timestamps.size)
        self._right_video = _load_video(sequence_dir / "right.mp4", self._timestamps.size)

    @property
    def sequence_name(self) -> str:
        """Return the sequence directory name, such as seq01."""
        return self._sequence_dir.name

    @cached_property
    def calibration(self) -> StereoCalibration:
        """Return parsed camera intrinsics and extrinsic transforms."""
        return StereoCalibration.from_data(self._calibration)

    def get_calibration(self) -> CalibrationData:
        """Return the original calibration fields from JSON."""
        return self._calibration

    def get_left_video(self) -> NDArray[np.uint8]:
        """Return left frames as uint8 BGR in (frames, height, width, channels) order."""
        return self._left_video

    def get_right_video(self) -> NDArray[np.uint8]:
        """Return right frames as uint8 BGR in (frames, height, width, channels) order."""
        return self._right_video

    def get_timestamps(self) -> NDArray[np.float64]:
        """Return a 1D array of frame timestamps in milliseconds for both cameras."""
        return self._timestamps

    def get_trajectory(self) -> NDArray[np.float64] | None:
        """Return left-camera pose rows (timestamp_ms, tx, ty, tz, qx, qy, qz, qw), or None."""
        return self._trajectory

    def get_imu(self) -> pd.DataFrame:
        """Return the IMU samples with columns timestamp_ms, ax, ay, az, gx, gy, gz."""
        return self._imu


def _load_video(path: Path, frame_count: int) -> NDArray[np.uint8]:
    with closing(_iter_video(path, frame_count)) as video:
        first_frame = next(video)
        # Allocate once to avoid keeping a second copy of the decoded video.
        frames = np.empty((frame_count, *first_frame.shape), dtype=np.uint8)
        frames[0] = first_frame
        for index, frame in enumerate(video, start=1):
            frames[index] = frame
    return frames


def _iter_video(path: Path, frame_count: int) -> Generator[NDArray[np.uint8]]:
    if not path.is_file():
        raise FileNotFoundError(f"Missing video file {path}")

    capture = cv2.VideoCapture(str(path))
    try:
        if not capture.isOpened():
            raise ValueError(f"Could not open video {path}")

        for index in range(frame_count):
            success, frame = capture.read()
            if not success:
                if index == 0:
                    raise ValueError(f"Could not decode the first frame of {path}")
                raise ValueError(
                    f"Frame count mismatch for {path} (decoded {index}, expected {frame_count})"
                )
            yield cast(NDArray[np.uint8], frame)

        if capture.grab():
            raise ValueError(f"Frame count mismatch for {path} (expected {frame_count}, found more)")
    finally:
        capture.release()
