"""MuJoCo RGB-D camera rig producing RealSense-compatible RgbdFrame streams & Hand-Eye verification."""

import math
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .camera_config import CameraExtrinsics, CameraIntrinsics, CameraRole, MountType
from .hand_eye import CalibrationResult, calibrate_from_samples
from .hw_camera import RgbdFrame, apply_depth_range
from .model import HOME


@dataclass(frozen=True)
class CameraNoiseProfile:
    depth_noise_scale: float = 0.0
    dropout_prob: float = 0.0
    extrinsic_pos_err_m: float = 0.0
    extrinsic_rot_err_deg: float = 0.0
    timestamp_skew_s: float = 0.0


def _mj_camera_optical_matrix(model: mj.MjModel, cam_name: str) -> tuple[str, np.ndarray]:
    """Return (parent_body_name, 4x4 T_parent_optical) converting OpenGL (-Z/+Y) to ROS/RealSense (+Z/-Y)."""
    cam_id = model.camera(cam_name).id
    parent_id = int(model.cam_bodyid[cam_id])
    parent_name = model.body(parent_id).name
    if parent_name == "world":
        parent_name = "base_link"

    basis = np.empty(9, dtype=np.float64)
    mj.mju_quat2Mat(basis, model.cam_quat[cam_id])
    r_mj = basis.reshape(3, 3).copy()
    # OpenGL camera: +X right, +Y up, -Z forward. Optical frame: +X right, +Y down, +Z forward.
    r_opt = r_mj.copy()
    r_opt[:, 1:] *= -1.0

    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = r_opt
    mat[:3, 3] = np.asarray(model.cam_pos[cam_id], dtype=np.float64)
    return parent_name, mat


def mujoco_camera_intrinsics(model: mj.MjModel, cam_name: str, width: int = 640, height: int = 480) -> CameraIntrinsics:
    cam_id = model.camera(cam_name).id
    fovy = float(model.cam_fovy[cam_id])
    focal = float(height) / (2.0 * math.tan(math.radians(fovy) * 0.5))
    return CameraIntrinsics(
        width=int(width),
        height=int(height),
        fx=focal,
        fy=focal,
        cx=(width - 1) * 0.5,
        cy=(height - 1) * 0.5,
        coeffs=(0.0, 0.0, 0.0, 0.0, 0.0),
        depth_scale_m=0.0001 if "wrist" in cam_name else 0.001,
        source="mujoco_pinhole",
    )


def mujoco_camera_extrinsics(
    model: mj.MjModel,
    cam_name: str,
    child_frame: str,
    *,
    pos_err_m: np.ndarray | None = None,
    rot_err_rad: np.ndarray | None = None,
) -> CameraExtrinsics:
    parent_name, mat = _mj_camera_optical_matrix(model, cam_name)
    if pos_err_m is not None or rot_err_rad is not None:
        delta = np.eye(4, dtype=np.float64)
        if pos_err_m is not None:
            delta[:3, 3] = np.asarray(pos_err_m, dtype=np.float64)
        if rot_err_rad is not None:
            delta[:3, :3] = Rotation.from_rotvec(np.asarray(rot_err_rad, dtype=np.float64)).as_matrix()
        mat = mat @ delta
    return CameraExtrinsics.from_matrix(parent_name, child_frame, mat, verified=True)


class SimDualCameraRig:
    """Renders D435i (overhead) and D405 (wrist) from MuJoCo into RgbdFrame structs."""

    def __init__(
        self,
        model: mj.MjModel,
        *,
        width: int = 640,
        height: int = 480,
        noise: CameraNoiseProfile | None = None,
        seed: int = 601,
    ):
        self.model = model
        self.width = int(width)
        self.height = int(height)
        self.noise = CameraNoiseProfile() if noise is None else noise
        self._rng = np.random.default_rng(seed)
        self._renderer = mj.Renderer(self.model, height=self.height, width=self.width)

        self.intrinsics = {
            CameraRole.OVERHEAD: mujoco_camera_intrinsics(self.model, "overhead_rgb", width, height),
            CameraRole.WRIST: mujoco_camera_intrinsics(self.model, "wrist_rgb", width, height),
        }
        self.true_extrinsics = {
            CameraRole.OVERHEAD: mujoco_camera_extrinsics(self.model, "overhead_rgb", "overhead_camera_optical_frame"),
            CameraRole.WRIST: mujoco_camera_extrinsics(self.model, "wrist_rgb", "wrist_camera_optical_frame"),
        }
        self.extrinsics = {}
        for role, cam_name, child in (
            (CameraRole.OVERHEAD, "overhead_rgb", "overhead_camera_optical_frame"),
            (CameraRole.WRIST, "wrist_rgb", "wrist_camera_optical_frame"),
        ):
            if self.noise.extrinsic_pos_err_m > 0.0 or self.noise.extrinsic_rot_err_deg > 0.0:
                p_dir = self._rng.normal(size=3)
                p_dir /= max(float(np.linalg.norm(p_dir)), 1e-9)
                r_dir = self._rng.normal(size=3)
                r_dir /= max(float(np.linalg.norm(r_dir)), 1e-9)
                pos_err = p_dir * self.noise.extrinsic_pos_err_m
                rot_err = r_dir * math.radians(self.noise.extrinsic_rot_err_deg)
                self.extrinsics[role] = mujoco_camera_extrinsics(
                    self.model, cam_name, child, pos_err_m=pos_err, rot_err_rad=rot_err,
                )
            else:
                self.extrinsics[role] = self.true_extrinsics[role]

        self.depth_bounds = {
            CameraRole.WRIST: (0.07, 0.50),
            CameraRole.OVERHEAD: (0.25, 3.00),
        }

    def capture(self, data: mj.MjData, role: CameraRole, host_timestamp_s: float | None = None) -> RgbdFrame:
        cam_name = "overhead_rgb" if role == CameraRole.OVERHEAD else "wrist_rgb"
        self._renderer.update_scene(data, camera=cam_name)
        rgb = self._renderer.render().copy()
        self._renderer.enable_depth_rendering()
        depth_raw = self._renderer.render().astype(np.float32, copy=False).copy()
        self._renderer.disable_depth_rendering()

        min_m, max_m = self.depth_bounds[role]
        depth_m = apply_depth_range(depth_raw, min_m, max_m)

        if self.noise.depth_noise_scale > 0.0:
            valid = np.isfinite(depth_m)
            # RealSense D400 stereo depth error scales approximately quadratically with distance.
            sigma = self.noise.depth_noise_scale * (0.0012 * (depth_m[valid] ** 2) + 0.0003)
            depth_m[valid] += self._rng.normal(0.0, sigma).astype(np.float32)
            depth_m = apply_depth_range(depth_m, min_m, max_m)

        if self.noise.dropout_prob > 0.0:
            drop_mask = self._rng.random(depth_m.shape) < self.noise.dropout_prob
            depth_m[drop_mask] = np.nan

        ts = float(data.time) if host_timestamp_s is None else float(host_timestamp_s)
        if role == CameraRole.WRIST and self.noise.timestamp_skew_s != 0.0:
            ts += float(self.noise.timestamp_skew_s)

        return RgbdFrame(
            role=role,
            host_timestamp_s=ts,
            hw_timestamp_ms=ts * 1000.0,
            rgb=rgb,
            depth_m=depth_m,
            intrinsics=self.intrinsics[role],
        )

    def close(self) -> None:
        self._renderer.close()


def verify_hand_eye_in_mujoco(
    model: mj.MjModel,
    *,
    num_poses: int = 14,
    pos_noise_m: float = 0.0005,
    rot_noise_deg: float = 0.2,
    seed: int = 60113,
) -> dict:
    """Verify Hand-Eye solver (D405 eye-in-hand & D435i eye-to-hand) across MuJoCo poses."""
    data = mj.MjData(model)
    rng = np.random.default_rng(seed)

    _, t_gripper_wrist_true = _mj_camera_optical_matrix(model, "wrist_rgb")
    _, t_base_overhead_true = _mj_camera_optical_matrix(model, "overhead_rgb")

    t_world_board = np.eye(4, dtype=np.float64)
    t_world_board[:3, 3] = np.array([0.36, 0.02, 0.105])
    t_world_board[:3, :3] = Rotation.from_euler("xyz", [0.05, -0.04, 0.3]).as_matrix()

    wrist_samples = []
    overhead_samples = []
    for k in range(num_poses):
        q = HOME + np.array([
            0.35 * math.sin(0.5 * k),
            -0.20 + 0.18 * math.cos(0.4 * k),
            0.22 * math.sin(0.6 * k),
            0.40 * math.sin(0.7 * k + 0.3),
            0.35 * math.cos(0.5 * k),
            0.50 * math.sin(0.8 * k),
        ])
        data.qpos[:6] = q
        mj.mj_kinematics(model, data)
        gid = model.body("gripper_end").id
        t_bg = np.eye(4, dtype=np.float64)
        t_bg[:3, :3] = data.xmat[gid].reshape(3, 3)
        t_bg[:3, 3] = data.xpos[gid]

        def _noisy(mat):
            if pos_noise_m <= 0.0 and rot_noise_deg <= 0.0:
                return mat
            pert = np.eye(4, dtype=np.float64)
            pert[:3, 3] = rng.normal(0.0, pos_noise_m, size=3)
            pert[:3, :3] = Rotation.from_rotvec(rng.normal(0.0, math.radians(rot_noise_deg), size=3)).as_matrix()
            return mat @ pert

        t_wrist_board = np.linalg.inv(t_bg @ t_gripper_wrist_true) @ t_world_board
        t_overhead_gripper = np.linalg.inv(t_base_overhead_true) @ t_bg
        wrist_samples.append({"q": q.tolist(), "T_cam_target": _noisy(t_wrist_board)})
        overhead_samples.append({"q": q.tolist(), "T_cam_target": _noisy(t_overhead_gripper)})

    res_w, _ = calibrate_from_samples(wrist_samples, MountType.EYE_IN_HAND)
    res_o, _ = calibrate_from_samples(overhead_samples, MountType.EYE_TO_HAND)

    def _err_vs_true(res: CalibrationResult, true_mat: np.ndarray) -> dict:
        pos_err_mm = float(np.linalg.norm(res.transform_4x4[:3, 3] - true_mat[:3, 3]) * 1000.0)
        rot_err_deg = float(math.degrees(Rotation.from_matrix(true_mat[:3, :3].T @ res.transform_4x4[:3, :3]).magnitude()))
        return {
            "num_samples": res.num_samples,
            "fit_translation_rmse_mm": res.translation_rmse_mm,
            "fit_rotation_rmse_deg": res.rotation_rmse_deg,
            "vs_true_translation_err_mm": pos_err_mm,
            "vs_true_rotation_err_deg": rot_err_deg,
        }

    return {
        "eye_in_hand_wrist": _err_vs_true(res_w, t_gripper_wrist_true),
        "eye_to_hand_overhead": _err_vs_true(res_o, t_base_overhead_true),
    }
