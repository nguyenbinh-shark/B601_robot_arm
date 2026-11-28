"""Dual RealSense (D405 wrist + D435i overhead) camera configuration for B601-RS."""

from dataclasses import asdict, dataclass
from enum import StrEnum
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .model import ROOT

DEFAULT_CAMERA_CONFIG_PATH = ROOT / "configs" / "b601_rs_cameras.json"


class CameraRole(StrEnum):
    WRIST = "wrist_camera"
    OVERHEAD = "overhead_camera"


class MountType(StrEnum):
    EYE_IN_HAND = "eye_in_hand"
    EYE_TO_HAND = "eye_to_hand"


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    coeffs: tuple[float, ...]
    depth_scale_m: float
    source: str = "unverified_default"


@dataclass(frozen=True)
class CameraExtrinsics:
    parent_frame: str
    child_frame: str
    translation_m: tuple[float, ...]
    quaternion_xyzw: tuple[float, ...]
    verified: bool = False
    translation_rmse_mm: float | None = None
    rotation_rmse_deg: float | None = None

    def to_matrix(self) -> np.ndarray:
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = Rotation.from_quat(np.asarray(self.quaternion_xyzw, dtype=np.float64)).as_matrix()
        mat[:3, 3] = np.asarray(self.translation_m, dtype=np.float64)
        return mat

    @classmethod
    def from_matrix(
        cls,
        parent_frame: str,
        child_frame: str,
        matrix: np.ndarray,
        *,
        verified: bool = False,
        translation_rmse_mm: float | None = None,
        rotation_rmse_deg: float | None = None,
    ) -> "CameraExtrinsics":
        arr = np.asarray(matrix, dtype=np.float64)
        if arr.shape != (4, 4) or not np.isfinite(arr).all():
            raise ValueError("expected finite 4x4 homogeneous transform matrix")
        quat = Rotation.from_matrix(arr[:3, :3]).as_quat()
        quat /= np.linalg.norm(quat)
        return cls(
            parent_frame=parent_frame,
            child_frame=child_frame,
            translation_m=tuple(float(v) for v in arr[:3, 3]),
            quaternion_xyzw=tuple(float(v) for v in quat),
            verified=verified,
            translation_rmse_mm=translation_rmse_mm,
            rotation_rmse_deg=rotation_rmse_deg,
        )


@dataclass(frozen=True)
class SingleCameraConfig:
    role: CameraRole
    model: str
    serial: str
    mount_type: MountType
    width: int
    height: int
    fps: int
    depth_min_m: float
    depth_max_m: float
    intrinsics: CameraIntrinsics
    extrinsics: CameraExtrinsics


@dataclass(frozen=True)
class DualCameraConfig:
    robot_model: str
    wrist: SingleCameraConfig
    overhead: SingleCameraConfig
    max_inter_camera_skew_s: float = 0.040
    max_can_sync_skew_s: float = 0.015


def _default_intrinsics(width: int, height: int, depth_scale_m: float) -> CameraIntrinsics:
    return CameraIntrinsics(
        width=width,
        height=height,
        fx=600.0,
        fy=600.0,
        cx=(width - 1) * 0.5,
        cy=(height - 1) * 0.5,
        coeffs=(0.0, 0.0, 0.0, 0.0, 0.0),
        depth_scale_m=depth_scale_m,
        source="unverified_default",
    )


def default_dual_realsense_config() -> DualCameraConfig:
    """Create uncalibrated default configuration for D405 (wrist) + D435i (overhead)."""
    wrist = SingleCameraConfig(
        role=CameraRole.WRIST,
        model="D405",
        serial="",
        mount_type=MountType.EYE_IN_HAND,
        width=640,
        height=480,
        fps=30,
        depth_min_m=0.07,
        depth_max_m=0.50,
        intrinsics=_default_intrinsics(640, 480, 0.0001),
        extrinsics=CameraExtrinsics(
            parent_frame="gripper_end",
            child_frame="wrist_camera_optical_frame",
            translation_m=(0.0, 0.0, 0.0),
            quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            verified=False,
        ),
    )
    overhead = SingleCameraConfig(
        role=CameraRole.OVERHEAD,
        model="D435i",
        serial="",
        mount_type=MountType.EYE_TO_HAND,
        width=640,
        height=480,
        fps=30,
        depth_min_m=0.25,
        depth_max_m=3.00,
        intrinsics=_default_intrinsics(640, 480, 0.001),
        extrinsics=CameraExtrinsics(
            parent_frame="base_link",
            child_frame="overhead_camera_optical_frame",
            translation_m=(0.0, 0.0, 0.0),
            quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            verified=False,
        ),
    )
    cfg = DualCameraConfig(robot_model="B601-RS", wrist=wrist, overhead=overhead)
    validate_camera_config(cfg)
    return cfg


def _validate_single(cam: SingleCameraConfig) -> None:
    if cam.width <= 0 or cam.height <= 0 or cam.fps <= 0:
        raise ValueError(f"invalid stream settings for {cam.role}")
    if not (0.0 < cam.depth_min_m < cam.depth_max_m):
        raise ValueError(f"invalid depth range for {cam.role}: [{cam.depth_min_m}, {cam.depth_max_m}]")
    intr = cam.intrinsics
    if intr.width <= 0 or intr.height <= 0 or intr.fx <= 0.0 or intr.fy <= 0.0 or intr.depth_scale_m <= 0.0:
        raise ValueError(f"invalid intrinsics for {cam.role}")
    if len(intr.coeffs) != 5 or any(not np.isfinite(c) for c in intr.coeffs):
        raise ValueError(f"expected 5 finite distortion coeffs for {cam.role}")
    ext = cam.extrinsics
    if len(ext.translation_m) != 3 or any(not np.isfinite(v) for v in ext.translation_m):
        raise ValueError(f"invalid extrinsics translation for {cam.role}")
    q = np.asarray(ext.quaternion_xyzw, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(float(np.linalg.norm(q)) - 1.0) > 1e-3:
        raise ValueError(f"extrinsics quaternion must be unit-length xyzw for {cam.role}")


def validate_camera_config(config: DualCameraConfig) -> None:
    if config.robot_model != "B601-RS":
        raise ValueError(f"expected B601-RS camera config, got {config.robot_model}")
    if config.wrist.role != CameraRole.WRIST or config.wrist.mount_type != MountType.EYE_IN_HAND:
        raise ValueError("wrist camera must have role wrist_camera and eye_in_hand mount")
    if config.overhead.role != CameraRole.OVERHEAD or config.overhead.mount_type != MountType.EYE_TO_HAND:
        raise ValueError("overhead camera must have role overhead_camera and eye_to_hand mount")
    if config.wrist.serial and config.overhead.serial and config.wrist.serial == config.overhead.serial:
        raise ValueError("wrist and overhead cameras cannot share the same serial number")
    if config.max_inter_camera_skew_s <= 0.0 or config.max_can_sync_skew_s <= 0.0:
        raise ValueError("sync skew thresholds must be positive")
    _validate_single(config.wrist)
    _validate_single(config.overhead)


def _single_to_dict(cam: SingleCameraConfig) -> dict:
    data = asdict(cam)
    data["role"] = cam.role.value
    data["mount_type"] = cam.mount_type.value
    return data


def _single_from_dict(raw: dict) -> SingleCameraConfig:
    intr = dict(raw["intrinsics"])
    intr["coeffs"] = tuple(float(v) for v in intr["coeffs"])
    ext = dict(raw["extrinsics"])
    ext["translation_m"] = tuple(float(v) for v in ext["translation_m"])
    ext["quaternion_xyzw"] = tuple(float(v) for v in ext["quaternion_xyzw"])
    return SingleCameraConfig(
        role=CameraRole(raw["role"]),
        model=str(raw["model"]),
        serial=str(raw["serial"]),
        mount_type=MountType(raw["mount_type"]),
        width=int(raw["width"]),
        height=int(raw["height"]),
        fps=int(raw["fps"]),
        depth_min_m=float(raw["depth_min_m"]),
        depth_max_m=float(raw["depth_max_m"]),
        intrinsics=CameraIntrinsics(**intr),
        extrinsics=CameraExtrinsics(**ext),
    )


def save_camera_config(config: DualCameraConfig, path: Path = DEFAULT_CAMERA_CONFIG_PATH) -> Path:
    validate_camera_config(config)
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "robot_model": config.robot_model,
        "wrist": _single_to_dict(config.wrist),
        "overhead": _single_to_dict(config.overhead),
        "max_inter_camera_skew_s": config.max_inter_camera_skew_s,
        "max_can_sync_skew_s": config.max_can_sync_skew_s,
    }
    target.write_text(json.dumps(payload, indent=2) + "\n")
    return target


def load_camera_config(path: Path = DEFAULT_CAMERA_CONFIG_PATH) -> DualCameraConfig:
    raw = json.loads(Path(path).read_text())
    cfg = DualCameraConfig(
        robot_model=str(raw["robot_model"]),
        wrist=_single_from_dict(raw["wrist"]),
        overhead=_single_from_dict(raw["overhead"]),
        max_inter_camera_skew_s=float(raw["max_inter_camera_skew_s"]),
        max_can_sync_skew_s=float(raw["max_can_sync_skew_s"]),
    )
    validate_camera_config(cfg)
    return cfg
