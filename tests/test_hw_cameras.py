from dataclasses import replace
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from b601.camera_config import (
    DEFAULT_CAMERA_CONFIG_PATH,
    CameraExtrinsics,
    CameraRole,
    MountType,
    default_dual_realsense_config,
    load_camera_config,
    save_camera_config,
    validate_camera_config,
)
from b601.hand_eye import (
    forward_kinematics_gripper,
    solve_eye_in_hand,
    solve_eye_to_hand,
)
from b601.hw_camera import (
    MockRgbdCamera,
    NativeRealSense,
    RgbdFrame,
    apply_depth_range,
    depth_to_pointcloud,
    match_timestamp_stream,
)
from b601.hw_camera_probe import (
    check_pointcloud_npz,
    discover_devices,
    run_calibrate_cli,
    save_rgbd_bundle,
)


def _se3(xyz, euler_deg):
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_euler("xyz", euler_deg, degrees=True).as_matrix()
    mat[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return mat


def _diverse_joint_poses():
    base = np.array([0.0, 1.05, 1.05, 0.0, 0.25, 0.0], dtype=np.float64)
    offsets = [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.45, -0.25, 0.20, 0.35, -0.30, 0.50],
        [-0.50, 0.20, -0.25, -0.45, 0.40, -0.60],
        [0.30, 0.35, -0.15, 0.60, 0.25, -0.35],
        [-0.35, -0.20, 0.30, -0.55, -0.35, 0.70],
        [0.70, 0.15, 0.10, -0.25, 0.50, 0.25],
        [-0.75, -0.10, 0.25, 0.50, -0.20, -0.80],
        [0.15, 0.40, -0.35, -0.70, 0.15, 0.90],
        [-0.20, -0.35, 0.45, 0.80, -0.45, -0.25],
        [0.60, -0.30, 0.15, 0.20, 0.60, -0.75],
        [-0.65, 0.30, -0.10, -0.30, -0.55, 0.45],
        [0.25, 0.10, 0.35, 0.45, 0.30, 1.10],
        [-0.40, 0.25, -0.20, 0.15, -0.60, -1.00],
        [0.50, -0.15, -0.30, -0.65, 0.35, 0.15],
    ]
    return [base + np.asarray(d, dtype=np.float64) for d in offsets]


def test_realsense_bridge_loads_and_lists():
    bridge = NativeRealSense()
    devices = bridge.list_devices()
    assert isinstance(devices, list)
    info = discover_devices(bridge)
    assert info["count"] == len(devices)


def test_dual_camera_config_roundtrip_and_validation(tmp_path):
    cfg = load_camera_config(DEFAULT_CAMERA_CONFIG_PATH)
    assert cfg.wrist.model == "D405"
    assert cfg.overhead.model == "D435i"
    assert cfg.wrist.extrinsics.verified is False
    assert cfg.overhead.extrinsics.verified is False

    saved = save_camera_config(cfg, tmp_path / "cams.json")
    assert load_camera_config(saved) == cfg

    bad_serial = replace(
        cfg,
        wrist=replace(cfg.wrist, serial="123456"),
        overhead=replace(cfg.overhead, serial="123456"),
    )
    with pytest.raises(ValueError):
        validate_camera_config(bad_serial)

    bad_depth = replace(cfg, wrist=replace(cfg.wrist, depth_min_m=0.8, depth_max_m=0.5))
    with pytest.raises(ValueError):
        validate_camera_config(bad_depth)

    bad_quat = replace(
        cfg,
        overhead=replace(cfg.overhead, extrinsics=replace(cfg.overhead.extrinsics, quaternion_xyzw=(1.0, 1.0, 0.0, 0.0))),
    )
    with pytest.raises(ValueError):
        validate_camera_config(bad_quat)


def test_mock_camera_clipping_pointcloud_and_sync():
    cfg = default_dual_realsense_config()
    h, w = cfg.wrist.height, cfg.wrist.width
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[120, 320] = (10, 220, 40)
    depth = np.full((h, w), np.nan, dtype=np.float32)
    depth[10, 10] = 0.03   # below D405 0.07 m min -> clipped
    depth[20, 20] = 0.90   # above D405 0.50 m max -> clipped
    depth[120, 320] = 0.25  # valid D405 sample

    clipped = apply_depth_range(depth, cfg.wrist.depth_min_m, cfg.wrist.depth_max_m)
    assert np.isnan(clipped[10, 10]) and np.isnan(clipped[20, 20])
    assert clipped[120, 320] == pytest.approx(0.25)

    frame = RgbdFrame(
        role=CameraRole.WRIST,
        host_timestamp_s=100.010,
        hw_timestamp_ms=10010.0,
        rgb=rgb,
        depth_m=depth,
        intrinsics=cfg.wrist.intrinsics,
    )
    with MockRgbdCamera(cfg.wrist, [frame]) as cam:
        got = cam.grab()
        assert np.count_nonzero(np.isfinite(got.depth_m)) == 1

    ext = CameraExtrinsics.from_matrix(
        "gripper_end", "wrist_camera_optical_frame", _se3([0.05, -0.02, 0.10], [0.0, 0.0, 90.0]), verified=True,
    )
    pts, cols = depth_to_pointcloud(got.rgb, got.depth_m, got.intrinsics, ext, stride=1)
    assert pts.shape == (1, 3)
    assert tuple(cols[0]) == (10, 220, 40)

    intr = got.intrinsics
    p_opt = np.array([(320 - intr.cx) * 0.25 / intr.fx, (120 - intr.cy) * 0.25 / intr.fy, 0.25, 1.0])
    expected_parent = (ext.to_matrix() @ p_opt)[:3]
    np.testing.assert_allclose(pts[0], expected_parent, atol=1e-6)

    # Sync check: within 15 ms CAN skew passes, 50 ms misses.
    matched, unmatched = match_timestamp_stream([1.010, 1.050], [1.000, 1.004, 1.008], max_skew_s=0.015)
    assert len(matched) == 1 and matched[0][:2] == (0, 2)
    assert unmatched == [1]


def test_hand_eye_calibration_eye_in_hand_and_eye_to_hand():
    poses = _diverse_joint_poses()
    t_bg = [forward_kinematics_gripper(q) for q in poses]

    gt_wrist = _se3([-0.045, 0.015, 0.065], [15.0, -25.0, 90.0])
    gt_board_world = _se3([0.42, -0.08, 0.05], [175.0, 5.0, -30.0])
    t_ct_wrist = [np.linalg.inv(gt_wrist) @ np.linalg.inv(bg) @ gt_board_world for bg in t_bg]

    res_in = solve_eye_in_hand(t_bg, t_ct_wrist)
    assert res_in.mount_type == MountType.EYE_IN_HAND
    assert np.linalg.norm(res_in.transform_4x4[:3, 3] - gt_wrist[:3, 3]) * 1000.0 < 1e-5
    assert np.rad2deg(Rotation.from_matrix(gt_wrist[:3, :3].T @ res_in.transform_4x4[:3, :3]).magnitude()) < 1e-5

    gt_overhead = _se3([0.55, 0.12, 0.85], [-155.0, 10.0, 85.0])
    gt_board_gripper = _se3([0.03, 0.0, 0.04], [0.0, 90.0, 0.0])
    t_ct_overhead = [np.linalg.inv(gt_overhead) @ bg @ gt_board_gripper for bg in t_bg]

    res_to = solve_eye_to_hand(t_bg, t_ct_overhead)
    assert res_to.mount_type == MountType.EYE_TO_HAND
    assert np.linalg.norm(res_to.transform_4x4[:3, 3] - gt_overhead[:3, 3]) * 1000.0 < 1e-5
    assert np.rad2deg(Rotation.from_matrix(gt_overhead[:3, :3].T @ res_to.transform_4x4[:3, :3]).magnitude()) < 1e-5

    # Noisy observation stress test (0.5 mm std translation, 0.2 deg std rotation).
    rng = np.random.default_rng(60177)
    noisy_ct = []
    for mat in t_ct_wrist:
        delta = np.eye(4, dtype=np.float64)
        delta[:3, 3] = rng.normal(0.0, 0.0005, size=3)
        delta[:3, :3] = Rotation.from_rotvec(rng.normal(0.0, np.deg2rad(0.2), size=3)).as_matrix()
        noisy_ct.append(mat @ delta)
    res_noisy = solve_eye_in_hand(t_bg, noisy_ct)
    assert np.linalg.norm(res_noisy.transform_4x4[:3, 3] - gt_wrist[:3, 3]) * 1000.0 < 2.0
    assert np.rad2deg(Rotation.from_matrix(gt_wrist[:3, :3].T @ res_noisy.transform_4x4[:3, :3]).magnitude()) < 0.5


def test_camera_probe_bundle_and_calibration_end_to_end(tmp_path):
    cfg = default_dual_realsense_config()
    cfg_path = save_camera_config(cfg, tmp_path / "cams.json")

    poses = _diverse_joint_poses()[:10]
    gt_overhead = _se3([0.50, -0.10, 0.78], [-150.0, 5.0, 90.0])
    gt_board_gripper = _se3([0.02, 0.01, 0.03], [10.0, 80.0, 0.0])
    samples = []
    for q in poses:
        bg = forward_kinematics_gripper(q)
        ct = np.linalg.inv(gt_overhead) @ bg @ gt_board_gripper
        samples.append({"q": q.tolist(), "T_cam_target": ct.tolist()})
    samples_path = tmp_path / "samples.json"
    samples_path.write_text(json.dumps(samples))

    cal = run_calibrate_cli(
        samples_path, CameraRole.OVERHEAD, cfg_path, write_config=True, out_path=tmp_path / "cal_report.json",
    )
    assert cal["translation_rmse_mm"] < 1e-5
    updated = load_camera_config(cfg_path)
    assert updated.overhead.extrinsics.verified is True
    assert updated.wrist.extrinsics.verified is False

    # Save mock dual RGB-D bundle and inspect pointcloud in parent frames.
    h, w = cfg.wrist.height, cfg.wrist.width
    w_frames = [
        RgbdFrame(CameraRole.WRIST, 10.0 + 0.033 * k, 1000.0 + 33.0 * k,
                  np.full((h, w, 3), 80, dtype=np.uint8), np.full((h, w), 0.25, dtype=np.float32), cfg.wrist.intrinsics)
        for k in range(3)
    ]
    o_frames = [
        RgbdFrame(CameraRole.OVERHEAD, 10.005 + 0.033 * k, 1005.0 + 33.0 * k,
                  np.full((h, w, 3), 160, dtype=np.uint8), np.full((h, w), 0.85, dtype=np.float32), cfg.overhead.intrinsics)
        for k in range(3)
    ]
    bundle = save_rgbd_bundle(tmp_path / "smoke", w_frames, o_frames, updated)
    assert bundle["inter_camera_sync"]["matched_pairs"] == 3
    pc = check_pointcloud_npz(tmp_path / "smoke.npz", cfg_path, stride=16)
    assert pc["wrist_camera"]["points"] > 0
    assert pc["overhead_camera"]["extrinsics_verified"] is True
