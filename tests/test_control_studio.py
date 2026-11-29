from dataclasses import replace
import os
import time
import tkinter as tk

import numpy as np
import pytest

from b601.app_session import (
    HardwareSession,
    MuJoCoSimSession,
    SessionMode,
    render_depth_colormap,
)
from b601.desktop import Desktop
from b601.desktop_panels import CAMERA_LAYOUTS
from b601.grasp_sim import GraspSimulation
from b601.gripper_hw import (
    GripperHardwareConfig,
    motor_to_opening_m,
    opening_to_motor_command,
)
from b601.hw_config import BringupProfile, default_b601_rs_config, profile_limits


def test_grasp_sim_live_controller_switch_position_to_hac_de():
    sim = GraspSimulation(controller_mode="position")
    sim.target[0] += 0.08
    for _ in range(15):
        sim.step()
    sim.set_controller("hac_de")
    for _ in range(25):
        sim.step()
    assert sim.controller_mode == "hac_de"
    assert np.isfinite(sim.torque).all()
    assert sim.last_loop_us > 0.0


def test_gripper_hw_mapping_and_safety_blocks():
    hw = default_b601_rs_config()
    gcfg = GripperHardwareConfig(can_id=7, sign=-1, zero_offset_rad=0.4, verified=False)
    # Blocked when passive_only or unverified.
    with pytest.raises(PermissionError):
        opening_to_motor_command(0.015, hw, gcfg)

    hw_active = replace(hw, profile=BringupProfile.BENCH_SINGLE_AXIS,
                        safety=profile_limits(BringupProfile.BENCH_SINGLE_AXIS))
    with pytest.raises(PermissionError):
        opening_to_motor_command(0.015, hw_active, gcfg)

    hw_disabled = replace(hw_active, gripper_enabled=False)
    gcfg_ok = replace(gcfg, verified=True)
    with pytest.raises(PermissionError):
        opening_to_motor_command(0.015, hw_disabled, gcfg_ok)

    arb_id, payload = opening_to_motor_command(0.020, hw_active, gcfg_ok)
    assert len(payload) == 8 and arb_id > 0
    # Verify exact inverse kinematics of rack-and-pinion mapping.
    q_motor = -1.0 * (0.020 / gcfg_ok.pitch_radius_m) + gcfg_ok.zero_offset_rad
    opening, speed, force = motor_to_opening_m(q_motor, 0.0, -0.4, gcfg_ok)
    assert opening == pytest.approx(0.020, abs=1e-9)
    assert speed == 0.0
    assert force == pytest.approx(0.4 / gcfg_ok.pitch_radius_m, abs=1e-9)


def test_mujoco_session_rgb_depth_and_soft_stop():
    sess = MuJoCoSimSession(controller_mode="hac_de")
    try:
        sess.set_target(np.array([0.1, 1.0, 1.0, 0.0, 0.1, 0.0, 0.02]))
        samples = sess.step_ui(0.05)
        assert len(samples) >= 2
        rgb = sess.render_view("overview_3d", depth=False)
        depth_vis = sess.render_view("wrist", depth=True)
        assert rgb.shape == (480, 640, 3) and rgb.dtype == np.uint8
        assert depth_vis.shape == (480, 640, 3) and depth_vis.dtype == np.uint8
        sess.soft_stop()
        tel = sess.telemetry()
        assert tel.soft_stopped is True
        assert tel.running is False
    finally:
        sess.close()


def test_hardware_loopback_and_real_safety_gates():
    # Loopback session runs real CAN codec + Pinocchio + C++17 HAC DE in background thread.
    lb = HardwareSession(SessionMode.HW_LOOPBACK, controller_mode="hac_de")
    try:
        time.sleep(0.12)
        tel = lb.telemetry()
        assert tel.safety_profile == BringupProfile.PASSIVE_ONLY
        assert tel.can_tx_enabled is False
        assert all(j.online for j in tel.joint_health[:6])

        # Unlock requires operator_confirmed=True.
        ok, _ = lb.set_safety_profile(BringupProfile.BENCH_SINGLE_AXIS, operator_confirmed=False)
        assert ok is False
        ok, _ = lb.set_safety_profile(BringupProfile.BENCH_SINGLE_AXIS, operator_confirmed=True)
        assert ok is True
        assert lb.telemetry().can_tx_enabled is True

        lb.soft_stop()
        assert lb.telemetry().soft_stopped is True
        assert np.isfinite(lb.telemetry().shadow_torque).all()
    finally:
        lb.close()

    # Real hardware session starts cleanly in passive_only even when can0 is absent.
    real = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        tel = real.telemetry()
        assert tel.safety_profile == BringupProfile.PASSIVE_ONLY
        assert tel.can_tx_enabled is False
        ok, reason = real.can_unlock_profile(BringupProfile.BENCH_SINGLE_AXIS)
        assert ok is False and reason
    finally:
        real.close()


def test_depth_colormap_handles_nan_and_bounds():
    d = np.array([[np.nan, 0.05], [0.25, 0.50]], dtype=np.float32)
    vis = render_depth_colormap(d, min_m=0.07, max_m=0.50)
    assert vis.shape == (2, 2, 3) and vis.dtype == np.uint8
    assert tuple(vis[0, 0]) == (45, 55, 72)
    assert tuple(vis[0, 1]) == (45, 55, 72)


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_desktop_studio_gui_mode_switch_and_views():
    root = tk.Tk()
    root.withdraw()
    app = Desktop(root, initial_mode=SessionMode.MUJOCO_SIM)
    try:
        root.update()
        assert app.active_session.mode == SessionMode.MUJOCO_SIM

        # Render 2x2 grid and single camera view.
        app.camera_view.layout_var.set(CAMERA_LAYOUTS[0])
        app.paint()
        assert app.camera_view.preview is not None
        assert app.camera_view.preview.size == (644, 484)

        app.camera_view.layout_var.set(CAMERA_LAYOUTS[3])
        app.camera_view.depth_var.set(True)
        app.paint()
        assert app.camera_view.preview.size == (640, 480)

        # Hot-switch controller and runtime modes without recreating the window.
        app.switch_controller("hac_de")
        assert app.active_session.telemetry().controller_mode == "hac_de"

        app.switch_mode(SessionMode.HW_LOOPBACK)
        time.sleep(0.08)
        root.update()
        assert app.active_session.mode == SessionMode.HW_LOOPBACK
        assert app.active_session.telemetry().safety_profile == BringupProfile.PASSIVE_ONLY

        app.run_diagnostic_action("check_iface")
        app.run_diagnostic_action("discover_cameras")
        app.real_tasks.refresh_summary()
        assert app.real_tasks.winfo_exists()
        app.toggle_log_drawer(False)
        app.toggle_log_drawer(True)

        app.switch_mode(SessionMode.MUJOCO_SIM)
        root.update()
        assert app.active_session.mode == SessionMode.MUJOCO_SIM
    finally:
        app.close()
        root.update()
