"""Hardware-agnostic 3D RGB-D perception in base_link frame (Pinocchio FK + RANSAC + HSV/PCA)."""

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from .camera_config import CameraExtrinsics
from .hand_eye import forward_kinematics_gripper
from .hw_camera import RgbdFrame, depth_to_pointcloud


@dataclass(frozen=True)
class ColorObjectSpec:
    name: str
    hue_ranges: tuple[tuple[float, float], ...]
    min_saturation: float = 0.42
    min_value: float = 0.20
    max_value: float = 1.0


DEFAULT_OBJECT_SPECS = (
    ColorObjectSpec("red", ((0.0, 0.06), (0.93, 1.0)), min_saturation=0.40, min_value=0.20),
    ColorObjectSpec("blue", ((0.49, 0.73),), min_saturation=0.32, min_value=0.18),
    ColorObjectSpec("yellow", ((0.08, 0.19),), min_saturation=0.40, min_value=0.25),
    ColorObjectSpec("green", ((0.22, 0.46),), min_saturation=0.35, min_value=0.20),
)


@dataclass(frozen=True)
class DetectedObject:
    label: str
    centroid_m: np.ndarray
    top_z_m: float
    table_z_m: float
    yaw_rad: float
    bbox_size_m: np.ndarray
    point_count: int
    confidence: float


def _rgb_to_hsv(rgb_uint8: np.ndarray) -> np.ndarray:
    """Vectorized RGB [0..255] -> HSV ([0..1], [0..1], [0..1])."""
    rgb = np.asarray(rgb_uint8, dtype=np.float32) / 255.0
    r, g, b = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nz = delta > 1e-6
    mr = nz & (cmax == r)
    mg = nz & (cmax == g)
    mb = nz & (cmax == b)
    h[mr] = ((g[mr] - b[mr]) / delta[mr]) % 6.0
    h[mg] = ((b[mg] - r[mg]) / delta[mg]) + 2.0
    h[mb] = ((r[mb] - g[mb]) / delta[mb]) + 4.0
    h = (h / 6.0) % 1.0

    s = np.where(cmax > 1e-6, delta / np.maximum(cmax, 1e-6), 0.0)
    return np.column_stack((h, s, cmax))


def frame_to_base_pointcloud(
    frame: RgbdFrame,
    extrinsics: CameraExtrinsics,
    *,
    q_rad: Sequence[float] | None = None,
    stride: int = 1,
    pin_model=None,
    pin_data=None,
) -> tuple[np.ndarray, np.ndarray]:
    """Back-project RgbdFrame to base_link 3D points using camera extrinsics and Pinocchio FK."""
    pts_parent, colors = depth_to_pointcloud(
        frame.rgb, frame.depth_m, frame.intrinsics, extrinsics=extrinsics, stride=stride,
    )
    if len(pts_parent) == 0:
        return pts_parent, colors
    if extrinsics.parent_frame in ("base_link", "world"):
        return pts_parent, colors
    if extrinsics.parent_frame == "gripper_end":
        if q_rad is None:
            raise ValueError("q_rad is required to transform wrist camera points into base_link")
        t_bg = forward_kinematics_gripper(q_rad, model=pin_model, data=pin_data)
        pts_base = (pts_parent.astype(np.float64) @ t_bg[:3, :3].T + t_bg[:3, 3]).astype(np.float32)
        return pts_base, colors
    raise ValueError(f"unsupported extrinsics parent_frame: {extrinsics.parent_frame}")


def estimate_table_height(
    pts_base: np.ndarray,
    *,
    z_band: tuple[float, float] = (0.05, 0.16),
    seed: int = 601,
) -> float:
    """Estimate flat table height Z in base_link via histogram mode + RANSAC inlier median."""
    pts = np.asarray(pts_base, dtype=np.float64)
    in_band = pts[(pts[:, 2] >= z_band[0]) & (pts[:, 2] <= z_band[1]) & (pts[:, 0] >= 0.12) & (pts[:, 0] <= 0.68)]
    if len(in_band) < 30:
        return 0.100

    zs = in_band[:, 2]
    bins = np.arange(z_band[0], z_band[1] + 0.002, 0.002)
    hist, edges = np.histogram(zs, bins=bins)
    peak = int(np.argmax(hist))
    z_seed = 0.5 * (edges[peak] + edges[peak + 1])

    # Refine with lightweight RANSAC horizontal-plane consensus around the dominant mode.
    rng = np.random.default_rng(seed)
    best_inliers = zs[np.abs(zs - z_seed) <= 0.004]
    if len(zs) >= 50:
        for _ in range(25):
            cand = float(zs[int(rng.integers(0, len(zs)))])
            inl = zs[np.abs(zs - cand) <= 0.003]
            if len(inl) > len(best_inliers):
                best_inliers = inl
    return float(np.median(best_inliers)) if len(best_inliers) > 0 else float(z_seed)


def _match_color_mask(hsv: np.ndarray, spec: ColorObjectSpec) -> np.ndarray:
    hue_ok = np.zeros(len(hsv), dtype=bool)
    for lo, hi in spec.hue_ranges:
        hue_ok |= (hsv[:, 0] >= lo) & (hsv[:, 0] <= hi)
    return hue_ok & (hsv[:, 1] >= spec.min_saturation) & (hsv[:, 2] >= spec.min_value) & (hsv[:, 2] <= spec.max_value)


def _dominant_cluster(pts: np.ndarray, radius_m: float = 0.065) -> np.ndarray:
    """Keep points belonging to the densest spatial cluster (rejects distant reflections/outliers)."""
    if len(pts) <= 12:
        return pts
    med = np.median(pts[:, :2], axis=0)
    dists = np.linalg.norm(pts[:, :2] - med, axis=1)
    core = pts[dists <= radius_m]
    return core if len(core) >= 8 else pts


def detect_objects_rgbd(
    frame: RgbdFrame,
    extrinsics: CameraExtrinsics,
    *,
    q_rad: Sequence[float] | None = None,
    specs: Sequence[ColorObjectSpec] = DEFAULT_OBJECT_SPECS,
    table_z_m: float | None = None,
    max_height_m: float = 0.09,
    stride: int = 1,
    min_points: int = 20,
    pin_model=None,
    pin_data=None,
) -> list[DetectedObject]:
    """Detect and localize colored 3D objects resting on the task table from RGB-D only."""
    pts_base, colors = frame_to_base_pointcloud(
        frame, extrinsics, q_rad=q_rad, stride=stride, pin_model=pin_model, pin_data=pin_data,
    )
    if len(pts_base) == 0:
        return []

    ws_mask = (
        (pts_base[:, 0] >= 0.12) & (pts_base[:, 0] <= 0.68)
        & (pts_base[:, 1] >= -0.46) & (pts_base[:, 1] <= 0.46)
        & (pts_base[:, 2] >= 0.04) & (pts_base[:, 2] <= 0.35)
    )
    pts_ws = pts_base[ws_mask]
    cols_ws = colors[ws_mask]
    if len(pts_ws) < min_points:
        return []

    est_table_z = estimate_table_height(pts_ws) if table_z_m is None else float(table_z_m)
    above_mask = (pts_ws[:, 2] >= est_table_z + 0.008) & (pts_ws[:, 2] <= est_table_z + max_height_m)
    pts_obj = pts_ws[above_mask]
    cols_obj = cols_ws[above_mask]
    if len(pts_obj) < min_points:
        return []

    hsv = _rgb_to_hsv(cols_obj)
    detections: list[DetectedObject] = []
    for spec in specs:
        cmask = _match_color_mask(hsv, spec)
        if int(np.count_nonzero(cmask)) < min_points:
            continue
        cluster = _dominant_cluster(pts_obj[cmask].astype(np.float64))
        if len(cluster) < min_points:
            continue

        top_z = float(np.percentile(cluster[:, 2], 92))
        # Use top-face points to avoid perspective bias from vertical side faces.
        top_face = cluster[cluster[:, 2] >= top_z - 0.007]
        if len(top_face) < 8:
            top_face = cluster

        # Midpoint of trimmed [2%, 98%] top-face bounds accurately recovers rectangular/circular XY center.
        xy_lo = np.percentile(top_face[:, :2], 2, axis=0)
        xy_hi = np.percentile(top_face[:, :2], 98, axis=0)
        center_xy = 0.5 * (xy_lo + xy_hi)
        center_z = 0.5 * (est_table_z + top_z)
        centroid = np.array([float(center_xy[0]), float(center_xy[1]), float(center_z)], dtype=np.float64)

        # 2D PCA for planar yaw orientation.
        centered = top_face[:, :2] - np.mean(top_face[:, :2], axis=0)
        cov = np.cov(centered.T) if len(centered) >= 4 else np.eye(2)
        eigvals, eigvecs = np.linalg.eigh(cov)
        major = eigvecs[:, int(np.argmax(eigvals))]
        yaw = float(math.atan2(major[1], major[0]))

        extents = np.array([
            float(xy_hi[0] - xy_lo[0]),
            float(xy_hi[1] - xy_lo[1]),
            float(max(0.005, top_z - est_table_z)),
        ], dtype=np.float64)
        conf = float(min(1.0, len(cluster) / 250.0))
        detections.append(DetectedObject(
            label=spec.name,
            centroid_m=centroid,
            top_z_m=top_z,
            table_z_m=est_table_z,
            yaw_rad=yaw,
            bbox_size_m=extents,
            point_count=int(len(cluster)),
            confidence=conf,
        ))

    return detections


def refine_pose_with_wrist(
    overhead_det: DetectedObject,
    wrist_frame: RgbdFrame,
    wrist_ext: CameraExtrinsics,
    q_rad: Sequence[float],
    spec: ColorObjectSpec,
    *,
    pin_model=None,
    pin_data=None,
) -> DetectedObject:
    """Refine coarse overhead detection using close-range wrist D405 observation."""
    wrist_dets = detect_objects_rgbd(
        wrist_frame,
        wrist_ext,
        q_rad=q_rad,
        specs=(spec,),
        table_z_m=overhead_det.table_z_m,
        stride=1,
        min_points=15,
        pin_model=pin_model,
        pin_data=pin_data,
    )
    if not wrist_dets:
        return overhead_det
    best = min(wrist_dets, key=lambda d: float(np.linalg.norm(d.centroid_m[:2] - overhead_det.centroid_m[:2])))
    if np.linalg.norm(best.centroid_m[:2] - overhead_det.centroid_m[:2]) > 0.05:
        return overhead_det
    return best
