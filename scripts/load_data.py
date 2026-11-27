"""Load a stereo sequence and its sensor data into memory."""

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pandas as pd
from numpy.typing import NDArray


class DatasetLoader:
    """Load a sequence directory such as data/dataset_extracted/seq01.

    By default both videos stay in memory. Pass load_videos=False for sensor data only.
    Getters return the stored objects directly.
    """

    def __init__(self, sequence_dir: str | Path, *, load_videos: bool = True) -> None:
        sequence_dir = Path(sequence_dir)
        with (sequence_dir / "calibration.json").open(encoding="utf-8") as file:
            self._calibration = json.load(file)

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

        self._left_video: NDArray[np.uint8] | None = None
        self._right_video: NDArray[np.uint8] | None = None
        if load_videos:
            self._left_video = _load_video(sequence_dir / "left.mp4", self._timestamps.size)
            self._right_video = _load_video(sequence_dir / "right.mp4", self._timestamps.size)

    def get_calibration(self) -> dict[str, Any]:
        """Return the camera and IMU calibration as a dictionary."""
        return self._calibration

    def get_left_video(self) -> NDArray[np.uint8]:
        """Return left frames as uint8 BGR in (frames, height, width, channels) order."""
        if self._left_video is None:
            raise ValueError("Left video was skipped with load_videos=False")
        return self._left_video

    def get_right_video(self) -> NDArray[np.uint8]:
        """Return right frames as uint8 BGR in (frames, height, width, channels) order."""
        if self._right_video is None:
            raise ValueError("Right video was skipped with load_videos=False")
        return self._right_video

    def get_timestamps(self) -> NDArray[np.float64]:
        """Return a 1D array of frame timestamps in milliseconds for both cameras."""
        return self._timestamps

    def get_trajectory(self) -> NDArray[np.float64] | None:
        """Return pose rows (timestamp_ms, tx, ty, tz, qx, qy, qz, qw), or None."""
        return self._trajectory

    def get_imu(self) -> pd.DataFrame:
        """Return the IMU samples with columns timestamp_ms, ax, ay, az, gx, gy, gz."""
        return self._imu


def _load_video(path: Path, frame_count: int) -> NDArray[np.uint8]:
    if not path.is_file():
        raise FileNotFoundError(f"Missing video file {path}")

    capture = cv2.VideoCapture(str(path))
    try:
        if not capture.isOpened():
            raise ValueError(f"Could not open video {path}")

        success, first_frame = capture.read()
        if not success:
            raise ValueError(f"Could not decode the first frame of {path}")

        # Allocate once to avoid keeping a second copy of the decoded video.
        frames = np.empty((frame_count, *first_frame.shape), dtype=np.uint8)
        frames[0] = first_frame
        for index in range(1, frame_count):
            success, frame = capture.read()
            if not success:
                raise ValueError(
                    f"Frame count mismatch for {path} (decoded {index}, expected {frame_count})"
                )
            frames[index] = frame

        if capture.grab():
            raise ValueError(f"Frame count mismatch for {path} (expected {frame_count}, found more)")
        return frames
    finally:
        capture.release()
