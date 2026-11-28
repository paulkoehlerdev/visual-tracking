"""Typed calibration for the rectified stereo recordings."""

from dataclasses import dataclass
from typing import Literal, NotRequired, Self, TypedDict

import numpy as np
from numpy.typing import NDArray

type CameraSide = Literal["left", "right"]

CameraSides: tuple[CameraSide, CameraSide] = ("left", "right")

class CameraCalibrationData(TypedDict):
    width: int
    height: int
    fx: NotRequired[float]
    fy: NotRequired[float]
    cx: NotRequired[float]
    cy: NotRequired[float]
    distortion: NotRequired[list[float]]


class StereoTransformData(TypedDict):
    translation_m: list[float]
    rotation_matrix_3x3_rowmajor: list[float]
    note: NotRequired[str]


class ImuTransformData(TypedDict):
    matrix_4x4_rowmajor: list[float]
    note: NotRequired[str]


class CalibrationData(TypedDict):
    left: CameraCalibrationData
    right: CameraCalibrationData
    fps: float
    baseline_m: NotRequired[float]
    stereo_transform: NotRequired[StereoTransformData]
    imu_to_left_camera: NotRequired[ImuTransformData]
    camera_model: NotRequired[str]
    serial_number: NotRequired[int]
    sdk_version: NotRequired[str]
    images: NotRequired[str]
    distortion_order: NotRequired[str]
    imu_units: NotRequired[dict[str, str]]


@dataclass(frozen=True, slots=True, eq=False)
class CameraCalibration:
    width: int
    height: int
    fx: float | None
    fy: float | None
    cx: float | None
    cy: float | None
    distortion: NDArray[np.float64]

    @classmethod
    def from_data(cls, data: CameraCalibrationData) -> Self:
        distortion = np.array(data.get("distortion", []), dtype=np.float64)
        distortion.setflags(write=False)
        return cls(
            width=data["width"],
            height=data["height"],
            fx=data.get("fx"),
            fy=data.get("fy"),
            cx=data.get("cx"),
            cy=data.get("cy"),
            distortion=distortion,
        )

    @property
    def image_size(self) -> tuple[int, int]:
        """Return (width, height) in pixels, in OpenCV order."""
        return self.width, self.height

    @property
    def camera_matrix(self) -> NDArray[np.float64]:
        """Return the 3×3 pinhole intrinsic matrix in pixel coordinates."""
        fx, fy, cx, cy = self.fx, self.fy, self.cx, self.cy
        if fx is None or fy is None or cx is None or cy is None:
            raise ValueError("The camera calibration needs fx, fy, cx, and cy.")
        return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)


@dataclass(frozen=True, slots=True, eq=False)
class StereoCalibration:
    left: CameraCalibration
    right: CameraCalibration
    fps: float
    baseline_m: float | None
    left_from_right: NDArray[np.float64] | None
    left_from_imu: NDArray[np.float64] | None

    @classmethod
    def from_data(cls, data: CalibrationData) -> Self:
        """Parse optional 4×4 transforms mapping the right camera or IMU into the left camera."""
        stereo = data.get("stereo_transform")
        left_from_right = None
        if stereo is not None:
            left_from_right = np.eye(4, dtype=np.float64)
            left_from_right[:3, :3] = np.array(stereo["rotation_matrix_3x3_rowmajor"]).reshape(3, 3)
            left_from_right[:3, 3] = stereo["translation_m"]
            left_from_right.setflags(write=False)

        imu = data.get("imu_to_left_camera")
        left_from_imu = None
        if imu is not None:
            left_from_imu = np.array(imu["matrix_4x4_rowmajor"], dtype=np.float64).reshape(4, 4)
            left_from_imu.setflags(write=False)

        return cls(
            left=CameraCalibration.from_data(data["left"]),
            right=CameraCalibration.from_data(data["right"]),
            fps=float(data["fps"]),
            baseline_m=data.get("baseline_m"),
            left_from_right=left_from_right,
            left_from_imu=left_from_imu,
        )

    def camera(self, side: CameraSide) -> CameraCalibration:
        """Return the intrinsics for the named camera."""
        return {"left": self.left, "right": self.right}[side]

    @property
    def midpoint_in_left(self) -> NDArray[np.float64]:
        """Return the point halfway between the optical centers in left-camera coordinates."""
        if self.left_from_right is None:
            raise ValueError("The optical midpoint needs a calibrated stereo transform.")
        return self.left_from_right[:3, 3] / 2
