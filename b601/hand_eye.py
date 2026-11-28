"""Hand-Eye calibration solver (eye-in-hand D405 and eye-to-hand D435i) using Pinocchio FK."""

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np
import pinocchio as pin
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .camera_config import CameraExtrinsics, MountType
from .pinocchio_dynamics import build_reduced_pinocchio_model


@dataclass(frozen=True)
class CalibrationResult:
    mount_type: MountType
    parent_frame: str
    child_frame: str
    transform_4x4: np.ndarray
    target_transform_4x4: np.ndarray
    translation_rmse_mm: float
    rotation_rmse_deg: float
    max_translation_err_mm: float
    max_rotation_err_deg: float
    num_samples: int


def forward_kinematics_gripper(q: Sequence[float], model: pin.Model | None = None,
                               data: pin.Data | None = None) -> np.ndarray:
    """Compute T_base_gripper_end(q) using the 6-DOF reduced B601-RS Pinocchio model."""
    if model is None:
        model = build_reduced_pinocchio_model(payload_kg=0.0)
    if data is None:
        data = model.createData()
    q_arr = np.asarray(q, dtype=np.float64)
    if q_arr.shape != (6,) or not np.isfinite(q_arr).all():
        raise ValueError("expected finite 6-element joint vector q")
    pin.framesForwardKinematics(model, data, q_arr)
    fid = model.getFrameId("gripper_end")
    placement = data.oMf[fid]
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = placement.rotation
    mat[:3, 3] = placement.translation
    return mat


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=np.float64)


def _se3_from_vec6(vec: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, 3] = vec[:3]
    mat[:3, :3] = Rotation.from_rotvec(vec[3:]).as_matrix()
    return mat


def _vec6_from_se3(mat: np.ndarray) -> np.ndarray:
    return np.r_[mat[:3, 3], Rotation.from_matrix(mat[:3, :3]).as_rotvec()]


def _tsai_lenz_init(a_list: list[np.ndarray], b_list: list[np.ndarray]) -> np.ndarray:
    """Closed-form Tsai-Lenz initializer for A_k * X = X * B_k."""
    rot_rows = []
    rot_rhs = []
    min_angle = math.radians(5.0)
    for a_mat, b_mat in zip(a_list, b_list, strict=True):
        ra = Rotation.from_matrix(a_mat[:3, :3]).as_rotvec()
        rb = Rotation.from_matrix(b_mat[:3, :3]).as_rotvec()
        ang_a = float(np.linalg.norm(ra))
        ang_b = float(np.linalg.norm(rb))
        if ang_a < min_angle or ang_b < min_angle:
            continue
        pa = 2.0 * math.sin(0.5 * ang_a) * (ra / ang_a)
        pb = 2.0 * math.sin(0.5 * ang_b) * (rb / ang_b)
        rot_rows.append(_skew(pa + pb))
        rot_rhs.append(pb - pa)

    if len(rot_rows) < 2:
        raise ValueError("insufficient rotational excitation across calibration poses (need >= 2 non-parallel motions >= 5 deg)")

    a_rot = np.vstack(rot_rows)
    b_rot = np.concatenate(rot_rhs)
    s, *_ = np.linalg.lstsq(a_rot, b_rot, rcond=None)
    s_sq = float(np.dot(s, s))
    rx = ((1.0 - s_sq) * np.eye(3) + 2.0 * np.outer(s, s) + 2.0 * _skew(s)) / (1.0 + s_sq)

    trans_rows = []
    trans_rhs = []
    for a_mat, b_mat in zip(a_list, b_list, strict=True):
        trans_rows.append(a_mat[:3, :3] - np.eye(3))
        trans_rhs.append(rx @ b_mat[:3, 3] - a_mat[:3, 3])
    tx, *_ = np.linalg.lstsq(np.vstack(trans_rows), np.concatenate(trans_rhs), rcond=None)

    x = np.eye(4, dtype=np.float64)
    x[:3, :3] = rx
    x[:3, 3] = tx
    return x


def _mean_se3(transforms: list[np.ndarray]) -> np.ndarray:
    mean_rot = Rotation.from_matrix(np.array([t[:3, :3] for t in transforms])).mean().as_matrix()
    mean_trans = np.mean([t[:3, 3] for t in transforms], axis=0)
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = mean_rot
    out[:3, 3] = mean_trans
    return out


def _solve_axb_joint(
    t_left_list: Sequence[np.ndarray],
    t_right_list: Sequence[np.ndarray],
    mount_type: MountType,
    parent_frame: str,
    child_frame: str,
) -> CalibrationResult:
    """Solve T_left_i * X * T_right_i = Y for both eye-in-hand and inverted eye-to-hand."""
    if len(t_left_list) != len(t_right_list) or len(t_left_list) < 5:
        raise ValueError("expected at least 5 paired transforms for hand-eye calibration")
    lefts = [np.asarray(m, dtype=np.float64) for m in t_left_list]
    rights = [np.asarray(m, dtype=np.float64) for m in t_right_list]

    a_rel = []
    b_rel = []
    n = len(lefts)
    for i in range(n):
        inv_li = np.linalg.inv(lefts[i])
        for j in range(i + 1, n):
            a_rel.append(inv_li @ lefts[j])
            b_rel.append(rights[i] @ np.linalg.inv(rights[j]))

    x0 = _tsai_lenz_init(a_rel, b_rel)
    y0 = _mean_se3([li @ x0 @ ri for li, ri in zip(lefts, rights, strict=True)])
    params0 = np.r_[_vec6_from_se3(x0), _vec6_from_se3(y0)]

    def residual(params: np.ndarray) -> np.ndarray:
        x_mat = _se3_from_vec6(params[:6])
        y_inv = np.linalg.inv(_se3_from_vec6(params[6:]))
        errs = []
        for li, ri in zip(lefts, rights, strict=True):
            delta = y_inv @ li @ x_mat @ ri
            errs.append(_vec6_from_se3(delta))
        return np.concatenate(errs)

    opt = least_squares(residual, params0, method="lm")
    x_opt = _se3_from_vec6(opt.x[:6])
    y_opt = _se3_from_vec6(opt.x[6:])

    trans_errs_mm = []
    rot_errs_deg = []
    for li, ri in zip(lefts, rights, strict=True):
        pred_y = li @ x_opt @ ri
        trans_errs_mm.append(float(np.linalg.norm(pred_y[:3, 3] - y_opt[:3, 3]) * 1000.0))
        d_rot = Rotation.from_matrix(y_opt[:3, :3].T @ pred_y[:3, :3]).magnitude()
        rot_errs_deg.append(float(math.degrees(d_rot)))

    return CalibrationResult(
        mount_type=mount_type,
        parent_frame=parent_frame,
        child_frame=child_frame,
        transform_4x4=x_opt,
        target_transform_4x4=y_opt,
        translation_rmse_mm=float(np.sqrt(np.mean(np.square(trans_errs_mm)))),
        rotation_rmse_deg=float(np.sqrt(np.mean(np.square(rot_errs_deg)))),
        max_translation_err_mm=float(np.max(trans_errs_mm)),
        max_rotation_err_deg=float(np.max(rot_errs_deg)),
        num_samples=n,
    )


def solve_eye_in_hand(
    t_base_gripper_list: Sequence[np.ndarray],
    t_cam_target_list: Sequence[np.ndarray],
    *,
    parent_frame: str = "gripper_end",
    child_frame: str = "wrist_camera_optical_frame",
) -> CalibrationResult:
    """Solve T_gripper_cam for a wrist-mounted camera (eye-in-hand)."""
    return _solve_axb_joint(
        t_base_gripper_list,
        t_cam_target_list,
        MountType.EYE_IN_HAND,
        parent_frame,
        child_frame,
    )


def solve_eye_to_hand(
    t_base_gripper_list: Sequence[np.ndarray],
    t_cam_target_list: Sequence[np.ndarray],
    *,
    parent_frame: str = "base_link",
    child_frame: str = "overhead_camera_optical_frame",
) -> CalibrationResult:
    """Solve T_base_cam for a fixed overhead camera (eye-to-hand)."""
    inv_base_gripper = [np.linalg.inv(np.asarray(t, dtype=np.float64)) for t in t_base_gripper_list]
    return _solve_axb_joint(
        inv_base_gripper,
        t_cam_target_list,
        MountType.EYE_TO_HAND,
        parent_frame,
        child_frame,
    )


def calibrate_from_samples(samples: Sequence[dict], mount_type: MountType) -> tuple[CalibrationResult, CameraExtrinsics]:
    """Run Pinocchio FK + Hand-Eye solver from [{'q': [6], 'T_cam_target': [[4x4]]}, ...]."""
    model = build_reduced_pinocchio_model(payload_kg=0.0)
    data = model.createData()
    t_bg = [forward_kinematics_gripper(item["q"], model=model, data=data) for item in samples]
    t_ct = [np.asarray(item["T_cam_target"], dtype=np.float64) for item in samples]

    if mount_type == MountType.EYE_IN_HAND:
        res = solve_eye_in_hand(t_bg, t_ct)
    elif mount_type == MountType.EYE_TO_HAND:
        res = solve_eye_to_hand(t_bg, t_ct)
    else:
        raise ValueError(f"unsupported mount type: {mount_type}")

    extrinsics = CameraExtrinsics.from_matrix(
        res.parent_frame,
        res.child_frame,
        res.transform_4x4,
        verified=True,
        translation_rmse_mm=res.translation_rmse_mm,
        rotation_rmse_deg=res.rotation_rmse_deg,
    )
    return res, extrinsics
