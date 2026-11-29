import inspect
import json

import mujoco as mj
import numpy as np

from b601 import perception
from b601.camera_config import CameraRole
from b601.grasp_sim import SCENE
from b601.model import HOME, ROOT
from b601.perception import DEFAULT_OBJECT_SPECS, detect_objects_rgbd, refine_pose_with_wrist
from b601.sim_cameras import CameraNoiseProfile, SimDualCameraRig, verify_hand_eye_in_mujoco


def test_perception_module_has_no_mujoco_cheat():
    src = inspect.getsource(perception)
    assert "mujoco" not in src
    assert "xpos" not in src


def test_overhead_and_wrist_rgbd_perception_accuracy():
    model = mj.MjModel.from_xml_path(str(SCENE))
    data = mj.MjData(model)
    # Park arm off-table so it does not occlude workspace objects during overhead D435i scan.
    q_observe = np.array([2.5, 1.05, 1.05, 0.0, 0.1, 0.0])
    data.qpos[:6] = q_observe
    mj.mj_forward(model, data)

    # 1) Noiseless overhead detection of unclipped blue & yellow objects (< 2.0 mm).
    # Note: red_cube at y=-0.30 in upstream rs_grasp_scene.xml sits right on the 48-deg VFOV edge (clipped).
    rig_clean = SimDualCameraRig(model, noise=CameraNoiseProfile())
    try:
        frame_ov = rig_clean.capture(data, CameraRole.OVERHEAD)
        dets = detect_objects_rgbd(frame_ov, rig_clean.extrinsics[CameraRole.OVERHEAD])
        by_label = {d.label: d for d in dets}
        assert {"red", "blue", "yellow"} <= set(by_label)

        ov_errors = {}
        for name, body in (("blue", "blue_block"), ("yellow", "yellow_cylinder")):
            true_pos = data.body(body).xpos.copy()
            err_mm = float(np.linalg.norm(by_label[name].centroid_m - true_pos) * 1000.0)
            ov_errors[name] = err_mm
            assert err_mm < 2.0, f"{name} overhead clean error {err_mm:.2f} mm"
        ov_errors["red_fov_edge_mm"] = float(np.linalg.norm(by_label["red"].centroid_m - data.body("red_cube").xpos) * 1000.0)
    finally:
        rig_clean.close()

    # 2) Realistic noisy D435i + close-range D405 wrist refinement (< 4 mm).
    rig_noisy = SimDualCameraRig(
        model,
        noise=CameraNoiseProfile(
            depth_noise_scale=1.0,
            dropout_prob=0.02,
            extrinsic_pos_err_m=0.001,
            extrinsic_rot_err_deg=0.2,
        ),
        seed=60113,
    )
    try:
        frame_ov_n = rig_noisy.capture(data, CameraRole.OVERHEAD)
        dets_n = detect_objects_rgbd(frame_ov_n, rig_noisy.extrinsics[CameraRole.OVERHEAD])
        blue_ov = next(d for d in dets_n if d.label == "blue")
        ov_noisy_err_mm = float(np.linalg.norm(blue_ov.centroid_m - data.body("blue_block").xpos) * 1000.0)
        assert ov_noisy_err_mm < 4.0

        # Open gripper and position wrist D405 over blue_block with clear view (~0.18 m).
        from b601.grasp_sim import GraspSimulation
        from b601.pick_place_study import SEED, solve
        sim_ik = GraspSimulation()
        q_pre = solve(sim_ik, data.body("blue_block").xpos + np.array([-0.03, 0.0, 0.14]), SEED)
        data.qpos[:6] = q_pre
        data.qpos[6:9] = 0.030
        mj.mj_forward(model, data)
        frame_wr = rig_noisy.capture(data, CameraRole.WRIST)
        blue_spec = next(s for s in DEFAULT_OBJECT_SPECS if s.name == "blue")
        refined = refine_pose_with_wrist(blue_ov, frame_wr, rig_noisy.extrinsics[CameraRole.WRIST], q_pre, blue_spec)
        wr_err_mm = float(np.linalg.norm(refined.centroid_m - data.body("blue_block").xpos) * 1000.0)
        assert wr_err_mm < 4.0

        # 3) 14-pose Hand-Eye calibration verification.
        he_clean = verify_hand_eye_in_mujoco(model, num_poses=14, pos_noise_m=0.0, rot_noise_deg=0.0)
        he_noisy = verify_hand_eye_in_mujoco(model, num_poses=14, pos_noise_m=0.0005, rot_noise_deg=0.2)
        assert he_clean["eye_in_hand_wrist"]["vs_true_translation_err_mm"] < 1.0
        assert he_clean["eye_to_hand_overhead"]["vs_true_translation_err_mm"] < 1.0
        assert he_noisy["eye_in_hand_wrist"]["vs_true_translation_err_mm"] < 2.5
        assert he_noisy["eye_to_hand_overhead"]["vs_true_translation_err_mm"] < 2.5

        out_dir = ROOT / "artifacts" / "real_tasks"
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "perception_audit.json").write_text(json.dumps({
            "clean_overhead_errors_mm": ov_errors,
            "noisy_blue_overhead_err_mm": ov_noisy_err_mm,
            "noisy_blue_wrist_refined_err_mm": wr_err_mm,
        }, indent=2) + "\n")
        (out_dir / "hand_eye_sim_check.json").write_text(json.dumps({
            "clean": he_clean,
            "noisy": he_noisy,
        }, indent=2) + "\n")
    finally:
        rig_noisy.close()
