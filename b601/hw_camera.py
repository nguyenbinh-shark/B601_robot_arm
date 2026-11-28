"""Dual RealSense RGB-D hardware wrapper, mock camera, point cloud, and timestamp sync."""

from collections import deque
import ctypes
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

from .camera_config import CameraExtrinsics, CameraIntrinsics, CameraRole, SingleCameraConfig
from .model import ROOT

DEFAULT_REALSENSE_LIB = ROOT / "artifacts" / "libb601_realsense.so"


class _B601RsDeviceInfo(ctypes.Structure):
    _fields_ = [
        ("serial", ctypes.c_char * 64),
        ("name", ctypes.c_char * 128),
        ("product_line", ctypes.c_char * 64),
        ("firmware", ctypes.c_char * 64),
        ("usb_type", ctypes.c_char * 32),
    ]


class _B601RsIntrinsics(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_int),
        ("height", ctypes.c_int),
        ("fx", ctypes.c_double),
        ("fy", ctypes.c_double),
        ("cx", ctypes.c_double),
        ("cy", ctypes.c_double),
        ("coeffs", ctypes.c_double * 5),
        ("depth_scale_m", ctypes.c_double),
    ]


@dataclass(frozen=True)
class RsDeviceInfo:
    serial: str
    name: str
    product_line: str
    firmware: str
    usb_type: str
    inferred_model: str
    usb_warning: bool


@dataclass(frozen=True)
class RgbdFrame:
    role: CameraRole
    host_timestamp_s: float
    hw_timestamp_ms: float
    rgb: np.ndarray
    depth_m: np.ndarray
    intrinsics: CameraIntrinsics


def infer_realsense_model(name: str) -> str:
    upper = name.upper()
    if "D405" in upper:
        return "D405"
    if "D435I" in upper:
        return "D435i"
    if "D435" in upper:
        return "D435"
    return "unknown"


class NativeRealSense:
    """ctypes wrapper around native/realsense_bridge.cpp (librealsense2 2.56)."""

    def __init__(self, library_path: Path = DEFAULT_REALSENSE_LIB):
        resolved = Path(library_path).resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"RealSense bridge library not found: {resolved}")
        self.library = ctypes.CDLL(str(resolved))

        u8_arr = np.ctypeslib.ndpointer(dtype=np.uint8, flags="C_CONTIGUOUS")
        f32_arr = np.ctypeslib.ndpointer(dtype=np.float32, flags="C_CONTIGUOUS")

        self._list = self.library.b601_rs_list_devices
        self._list.argtypes = (ctypes.POINTER(_B601RsDeviceInfo), ctypes.c_int, ctypes.c_char_p, ctypes.c_int)
        self._list.restype = ctypes.c_int

        self._open = self.library.b601_rs_open
        self._open.argtypes = (
            ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ctypes.POINTER(_B601RsIntrinsics), ctypes.c_char_p, ctypes.c_int,
        )
        self._open.restype = ctypes.c_void_p

        self._grab = self.library.b601_rs_grab
        self._grab.argtypes = (
            ctypes.c_void_p, ctypes.c_int, u8_arr, f32_arr,
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
            ctypes.c_char_p, ctypes.c_int,
        )
        self._grab.restype = ctypes.c_int

        self._close = self.library.b601_rs_close
        self._close.argtypes = (ctypes.c_void_p,)
        self._close.restype = None

    def list_devices(self, max_devices: int = 8) -> list[RsDeviceInfo]:
        buf = (_B601RsDeviceInfo * max_devices)()
        err = ctypes.create_string_buffer(256)
        count = self._list(buf, max_devices, err, len(err))
        if count < 0:
            raise RuntimeError(f"librealsense query_devices failed: {err.value.decode('utf-8', 'replace')}")
        out = []
        for idx in range(min(count, max_devices)):
            entry = buf[idx]
            name = entry.name.decode("utf-8", "replace")
            usb = entry.usb_type.decode("utf-8", "replace")
            usb_warning = bool(usb) and not usb.startswith("3.")
            out.append(RsDeviceInfo(
                serial=entry.serial.decode("utf-8", "replace"),
                name=name,
                product_line=entry.product_line.decode("utf-8", "replace"),
                firmware=entry.firmware.decode("utf-8", "replace"),
                usb_type=usb,
                inferred_model=infer_realsense_model(name),
                usb_warning=usb_warning,
            ))
        return out

    def open_stream(self, serial: str, width: int, height: int, fps: int):
        intr = _B601RsIntrinsics()
        err = ctypes.create_string_buffer(256)
        serial_bytes = serial.encode("utf-8") if serial else b""
        handle = self._open(serial_bytes, int(width), int(height), int(fps), ctypes.byref(intr), err, len(err))
        if not handle:
            raise RuntimeError(f"failed to open RealSense '{serial}': {err.value.decode('utf-8', 'replace')}")
        parsed = CameraIntrinsics(
            width=int(intr.width),
            height=int(intr.height),
            fx=float(intr.fx),
            fy=float(intr.fy),
            cx=float(intr.cx),
            cy=float(intr.cy),
            coeffs=tuple(float(intr.coeffs[i]) for i in range(5)),
            depth_scale_m=float(intr.depth_scale_m),
            source="factory_device",
        )
        return ctypes.c_void_p(handle), parsed

    def grab_frame(self, handle, width: int, height: int, timeout_ms: int = 1000):
        rgb = np.empty((height, width, 3), dtype=np.uint8)
        depth_m = np.empty((height, width), dtype=np.float32)
        hw_ts = ctypes.c_double()
        host_ts = ctypes.c_double()
        err = ctypes.create_string_buffer(256)
        rc = self._grab(
            handle, int(timeout_ms), rgb, depth_m,
            ctypes.byref(hw_ts), ctypes.byref(host_ts), err, len(err),
        )
        if rc != 0:
            raise RuntimeError(f"RealSense grab failed: {err.value.decode('utf-8', 'replace')}")
        return float(host_ts.value), float(hw_ts.value), rgb, depth_m

    def close_stream(self, handle) -> None:
        if handle:
            self._close(handle)


def apply_depth_range(depth_m: np.ndarray, min_m: float, max_m: float) -> np.ndarray:
    """Mask out non-finite or out-of-range depth values with NaN."""
    arr = np.asarray(depth_m, dtype=np.float32).copy()
    invalid = (~np.isfinite(arr)) | (arr < float(min_m)) | (arr > float(max_m))
    arr[invalid] = np.nan
    return arr


class RealSenseCamera:
    """Context-managed live RealSense RGB-D stream bound to one SingleCameraConfig."""

    def __init__(self, cam_cfg: SingleCameraConfig, bridge: NativeRealSense | None = None):
        self.config = cam_cfg
        self.bridge = NativeRealSense() if bridge is None else bridge
        self._handle = None
        self.intrinsics = cam_cfg.intrinsics

    def open(self) -> None:
        if self._handle is not None:
            return
        self._handle, self.intrinsics = self.bridge.open_stream(
            self.config.serial, self.config.width, self.config.height, self.config.fps,
        )

    def grab(self, timeout_ms: int = 1000) -> RgbdFrame:
        if self._handle is None:
            raise RuntimeError("camera stream is not open")
        host_ts, hw_ts, rgb, depth_raw = self.bridge.grab_frame(
            self._handle, self.intrinsics.width, self.intrinsics.height, timeout_ms=timeout_ms,
        )
        depth_clipped = apply_depth_range(depth_raw, self.config.depth_min_m, self.config.depth_max_m)
        return RgbdFrame(
            role=self.config.role,
            host_timestamp_s=host_ts,
            hw_timestamp_ms=hw_ts,
            rgb=rgb,
            depth_m=depth_clipped,
            intrinsics=self.intrinsics,
        )

    def close(self) -> None:
        if self._handle is not None:
            self.bridge.close_stream(self._handle)
            self._handle = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *_exc):
        self.close()


class MockRgbdCamera:
    """Offline mock RGB-D camera matching RealSenseCamera interface for tests."""

    def __init__(self, cam_cfg: SingleCameraConfig, frames: Iterable[RgbdFrame] = ()):
        self.config = cam_cfg
        self.intrinsics = cam_cfg.intrinsics
        self._queue = deque(frames)
        self.opened = False

    def open(self) -> None:
        self.opened = True

    def grab(self, timeout_ms: int = 1000) -> RgbdFrame:
        if not self.opened:
            raise RuntimeError("mock camera is not open")
        if not self._queue:
            raise TimeoutError("no more mock frames")
        frame = self._queue.popleft()
        return RgbdFrame(
            role=self.config.role,
            host_timestamp_s=frame.host_timestamp_s,
            hw_timestamp_ms=frame.hw_timestamp_ms,
            rgb=frame.rgb,
            depth_m=apply_depth_range(frame.depth_m, self.config.depth_min_m, self.config.depth_max_m),
            intrinsics=frame.intrinsics,
        )

    def close(self) -> None:
        self.opened = False

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *_exc):
        self.close()


def depth_to_pointcloud(
    rgb: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    extrinsics: CameraExtrinsics | None = None,
    stride: int = 1,
) -> tuple[np.ndarray, np.ndarray]:
    """Back-project aligned RGB-D into 3D points in optical or parent frame."""
    if stride < 1:
        raise ValueError("stride must be >= 1")
    d = np.asarray(depth_m, dtype=np.float32)[::stride, ::stride]
    c = np.asarray(rgb, dtype=np.uint8)[::stride, ::stride]
    v_idx, u_idx = np.nonzero(np.isfinite(d) & (d > 0.0))
    if len(v_idx) == 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.uint8)
    u = u_idx.astype(np.float64) * stride
    v = v_idx.astype(np.float64) * stride
    z = d[v_idx, u_idx].astype(np.float64)
    x = (u - intrinsics.cx) * z / intrinsics.fx
    y = (v - intrinsics.cy) * z / intrinsics.fy
    pts = np.column_stack((x, y, z))
    if extrinsics is not None:
        mat = extrinsics.to_matrix()
        pts = pts @ mat[:3, :3].T + mat[:3, 3]
    return pts.astype(np.float32), c[v_idx, u_idx]


def match_timestamp_stream(
    query_timestamps: Iterable[float],
    reference_timestamps: Iterable[float],
    max_skew_s: float,
) -> tuple[list[tuple[int, int, float]], list[int]]:
    """Match each query timestamp to nearest reference timestamp within max_skew_s."""
    refs = np.asarray(list(reference_timestamps), dtype=np.float64)
    queries = np.asarray(list(query_timestamps), dtype=np.float64)
    if len(refs) == 0:
        return [], list(range(len(queries)))
    if not np.all(np.diff(refs) >= 0.0):
        raise ValueError("reference timestamps must be non-decreasing")

    matched: list[tuple[int, int, float]] = []
    unmatched: list[int] = []
    for q_idx, qt in enumerate(queries):
        pos = int(np.searchsorted(refs, qt))
        candidates = []
        if pos > 0:
            candidates.append(pos - 1)
        if pos < len(refs):
            candidates.append(pos)
        best_idx = min(candidates, key=lambda r_idx: abs(qt - refs[r_idx]))
        skew = float(qt - refs[best_idx])
        if abs(skew) <= max_skew_s:
            matched.append((q_idx, best_idx, skew))
        else:
            unmatched.append(q_idx)
    return matched, unmatched
