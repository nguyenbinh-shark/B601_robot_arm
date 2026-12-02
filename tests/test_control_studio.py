from dataclasses import replace
import math
import os
import struct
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
from b601.axis_jog import HOLD_SPEED_LIMIT_RAD_S, JogController
from b601.can_transport import CanFrame, MockCanBus
from b601.desktop import Desktop
from b601.desktop_panels import CAMERA_LAYOUTS
from b601.desktop_plots import GRIPPER, JointPlots
from b601.grasp_sim import GraspSimulation
from b601.gripper_hw import (
    GripperHardwareConfig,
    motor_to_opening_m,
    opening_to_motor_command,
)
from b601.hw_config import BringupProfile, default_b601_rs_config, load_hw_config, profile_limits, save_hw_config
from b601.robstride_can import CommType, MotorMode, encode_extended_id
from b601.telemetry import Sample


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


def test_real_position_monitor_requires_no_motion_and_mirrors_both_fingers(monkeypatch, tmp_path):
    class EncoderBus(MockCanBus):
        def __init__(self, *_args, **_kwargs):
            super().__init__(read_only=True)
            self.requests = []

        def request_position(self, motor_id, host_id):
            self.requests.append((motor_id, host_id))

    monkeypatch.setattr("b601.app_session.SocketCanBus", EncoderBus)
    monkeypatch.setattr(HardwareSession, "_control_thread", lambda _session: None)
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda _session: None)
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(default_b601_rs_config(), cfg_path)
    session = HardwareSession(SessionMode.REAL_HARDWARE, hw_config_path=cfg_path,
                              position_monitor=True, axis_jog_enabled=True)
    try:
        ids = {joint.can_id: i for i, joint in enumerate(session.hw_config.joints)}
        host = session.hw_config.host_id
        session._step_position_monitor(0.0, ids)
        assert session._bus.requests == [(i, host) for i in range(1, 8)]

        def reply(motor_id, angle, *, index=0x7019, destination=host):
            arb_id = encode_extended_id(CommType.PARAM_READ, motor_id, destination)
            return CanFrame(0.1, arb_id, struct.pack("<H2xf", index, angle))

        session._bus.rx_queue.extend((
            reply(1, 0.25), reply(7, 0.5), reply(2, 0.3, index=0x701B),
            reply(3, 0.3, destination=host ^ 1), reply(4, float("nan")),
        ))
        session._step_position_monitor(0.1, ids)
        snapshot = session.telemetry()
        assert snapshot.position_monitor and not snapshot.can_tx_enabled
        assert [joint.can_id for joint in snapshot.joint_health if joint.online] == [1, 7]
        assert snapshot.q[0] == pytest.approx(0.25)
        sample, = session.step_ui(0.1)
        assert sample.q[0] == pytest.approx(0.25)
        assert np.isnan(sample.q[1:]).all() and np.isnan(sample.torque).all()
        assert sample.gripper[0] == pytest.approx(0.004)
        session.render_view("overview_3d")
        finger_q = session._twin.data.qpos[session._twin.positions[6:]]
        assert list(finger_q) == pytest.approx([0.004] * 3)
        ok, _ = session.set_safety_profile(BringupProfile.BENCH_SINGLE_AXIS, operator_confirmed=True)
        assert not ok and session._bus.read_only and not session._bus.tx_log
        ok, message = session.request_axis_jog(0, 1, operator_confirmed=True)
        assert not ok and "chưa xác minh" in message and not session._bus.tx_log
        selected = replace(session.hw_config.joints[0], verified=True)
        session.hw_config = replace(session.hw_config, joints=(selected, *session.hw_config.joints[1:]))
        assert session.axis_jog_state(0, JogController.CSP)[0]
        ok, message = session.request_axis_jog(0, 1, operator_confirmed=True, controller=JogController.HAC_DE)
        assert not ok and "cả sáu" in message and not session._bus.tx_log
        session._step_position_monitor(0.6, ids)
        assert not any(joint.online for joint in session.telemetry().joint_health)
    finally:
        session.close()


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_real_jog_toolbar_and_calibration_navigation(monkeypatch, tmp_path):
    class EncoderBus(MockCanBus):
        def request_position(self, motor_id, host_id):
            pass

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: EncoderBus(read_only=True))
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda self: None)
    cfg = default_b601_rs_config()
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(replace(cfg, joints=(replace(cfg.joints[0], verified=True), *cfg.joints[1:])), cfg_path)
    monkeypatch.setattr("b601.desktop.DEFAULT_CONFIG_PATH", cfg_path)
    root = tk.Tk()
    root.withdraw()
    app = Desktop(root, initial_mode=SessionMode.REAL_HARDWARE, real_jog=True)
    try:
        toolbar = app.top_bar
        def select(box, index):
            box.current(index)
            box.event_generate("<<ComboboxSelected>>")

        # Profile dropdown is hidden in REAL_HARDWARE; controller selector is single source of truth.
        assert not toolbar.profile_box.winfo_manager()
        assert toolbar.ctrl_box.instate(["readonly", "!disabled"])
        assert toolbar.hold_btn.instate(["disabled"])
        assert toolbar.soft_stop_btn.instate(["disabled"])
        assert len(app.joint_tabs.tabs()) == 2

        select(toolbar.ctrl_box, 1)
        assert app.active_session.telemetry().controller_mode == "hac_de"
        select(toolbar.ctrl_box, 0)
        assert app.active_session.telemetry().controller_mode == "position"

        # Before Enable, sliders & jog buttons are disabled; Enable button for J1 activates once online.
        assert app.scales[0].instate(["disabled"])
        assert app.row_jog_buttons[0][1].instate(["disabled"])
        app.open_joint_calibration(2)
        assert app.tabs.select() == str(app.hw_diag)
        assert app.hw_diag.edit_joint.get() == app.active_session.hw_config.joints[2].name
        assert app.active_session._bus.read_only and not app.active_session._bus.tx_log

        session = app.active_session
        with session._lock:
            session._last_rx_host_ts[0] = time.monotonic() - session._start_t
            session._online[0] = True
        app.update()
        # Still DISABLED -> slider & +/- stay locked until explicit Enable!
        assert app.motor_buttons[0].instate(["!disabled"])
        assert app.motor_buttons[1].instate(["disabled"])
        assert app.scales[0].instate(["disabled"])
        assert app.row_jog_buttons[0][1].instate(["disabled"])

        asks = []
        enable_calls = []
        jog_calls = []
        monkeypatch.setattr("b601.desktop.messagebox.askyesno", lambda title, msg, **kw: asks.append(msg) or True)
        monkeypatch.setattr(
            session, "enable_axis",
            lambda axis, *, operator_confirmed, controller=None: (
                enable_calls.append((axis, operator_confirmed, controller)) or (True, "ok")
            ),
        )
        monkeypatch.setattr(
            session, "request_axis_jog",
            lambda axis, direction, *, operator_confirmed, controller=JogController.CSP, step_deg=1.0, auto_enable=True: (
                jog_calls.append((axis, direction, operator_confirmed, controller, step_deg, auto_enable)) or (True, "ok")
            ),
        )
        app.motor_buttons[0].invoke()
        assert len(asks) == 1
        assert enable_calls == [(0, True, JogController.CSP)]

        # Once J1 is ENABLED in telemetry, slider & +/- open and send auto_enable=False jogs.
        with session._lock:
            session._held_axes = (0,)
            session._hold_controller_kind = JogController.CSP
            session._held_goals = {0: 0.0}
        app.update()
        assert app.scales[0].instate(["!disabled"])
        assert app.row_jog_buttons[0][1].instate(["!disabled"])
        app.joint_step_var.set("3.5")
        app.row_jog_buttons[0][1].invoke()
        assert jog_calls == [(0, 1, True, JogController.CSP, 3.5, False)]
        assert not app.setpoint_rows[0].winfo_manager()
        assert not app.camera_view.play_btn.winfo_manager()
        assert app.record_button.instate(["!disabled"])

        # Clear held state before switching back to MuJoCo simulation.
        with session._lock:
            session._held_axes = ()
            session._held_goals.clear()
        app.switch_mode(SessionMode.MUJOCO_SIM)
        assert app.setpoint_rows[0].winfo_manager() == "grid"
        assert app.camera_view.play_btn.winfo_manager() == "pack"
        app.joint_step_var.set("2.5")
        prev_j1 = app.sliders[0].get()
        app.row_jog_buttons[0][1].invoke()
        assert app.sliders[0].get() == pytest.approx(prev_j1 + 2.5)
        app.set_gripper_slider(3)
        app.apply_button.invoke()
        assert app.active_session.sim.target[6] == pytest.approx(.003)
    finally:
        app.close(force=True)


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


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_gripper_verification_and_set_zero_from_measured(monkeypatch, tmp_path):
    class EncoderBus(MockCanBus):
        def request_position(self, motor_id, host_id):
            pass

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: EncoderBus(read_only=True))
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda self: None)
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(default_b601_rs_config(), cfg_path)
    monkeypatch.setattr("b601.desktop.DEFAULT_CONFIG_PATH", cfg_path)

    root = tk.Tk()
    root.withdraw()
    app = Desktop(root, initial_mode=SessionMode.REAL_HARDWARE, real_jog=True)
    try:
        session = app.active_session
        with session._lock:
            session._online[6] = True
            session._gripper_m = 0.25 * session.gripper_cfg.pitch_radius_m
        app.hw_diag.update_telemetry(session.telemetry())
        items = app.hw_diag.tree.get_children()
        assert len(items) == 7
        app.hw_diag.tree.selection_set(items[6])
        app.hw_diag._on_tree_select()
        assert app.hw_diag.edit_joint.get() == "gripper"

        app.hw_diag.set_zero_from_measured()
        assert app.hw_diag.edit_zero.get() == "0.2500"
        app.hw_diag.edit_sign.set(-1)
        app.hw_diag.edit_verified.set(True)
        app.hw_diag.save_joint()

        reloaded = load_hw_config(cfg_path)
        assert reloaded.gripper.sign == -1
        assert reloaded.gripper.zero_offset_rad == pytest.approx(0.25)
        assert reloaded.gripper.verified is True
        assert session.gripper_cfg.verified is True
    finally:
        app.close()


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_joint_plots_encoder_layout_and_gripper_series():
    root = tk.Tk()
    root.geometry("900x520")
    root.withdraw()
    samples = []
    plots = JointPlots(root, lambda _src: samples, lambda: None)
    plots.pack(fill="both", expand=True)
    plots.encoder_monitor = True
    try:
        root.update()
        plots.draw()
        assert "Chưa có dữ liệu" in plots.empty_text.get_text()
        assert not plots.axes[1].get_visible() and not plots.axes[2].get_visible()
        assert plots.axes[0].get_subplotspec().rowspan == range(0, 3)

        for k in range(10):
            samples.append(Sample(
                0.1 * k,
                np.array([0.02 * k, 0.0, 0.0, 0.0, 0.0, 0.0]),
                np.full(6, np.nan),
                np.full(6, np.nan),
                np.full(6, np.nan),
                (0.001 * k, np.nan, np.nan, np.nan),
            ))
        plots.draw()
        assert plots.empty_text.get_text() == ""
        assert not plots.axes[1].get_visible()
        assert plots.axes[0].get_subplotspec().rowspan == range(0, 3)

        # Jog sample with velocity & torque restores 3-panel layout.
        samples.append(Sample(
            1.0,
            np.array([0.2, 0.0, 0.0, 0.0, 0.0, 0.0]),
            np.full(6, np.nan),
            np.array([0.1, np.nan, np.nan, np.nan, np.nan, np.nan]),
            np.array([0.5, np.nan, np.nan, np.nan, np.nan, np.nan]),
            (0.01, np.nan, np.nan, np.nan),
        ))
        plots.draw()
        assert plots.axes[1].get_visible() and plots.axes[2].get_visible()
        assert plots.axes[0].get_subplotspec().rowspan == range(0, 1)
        assert plots.lines[1][0].get_marker() == "o"

        plots.joint.set(GRIPPER)
        plots.draw()
        assert plots.axes[0].get_ylabel() == "Hành trình (mm)"
        assert list(plots.lines[0][0].get_ydata())[-1] == pytest.approx(10.0)
    finally:
        root.destroy()


def test_axis_jog_records_samples_for_plots(monkeypatch, tmp_path):
    from tests.test_axis_jog import FakeJoint

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=(replace(cfg.joints[0], verified=True), *cfg.joints[1:]))
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(cfg, cfg_path)
    fake_bus = FakeJoint(
        cfg.joints[0], cfg.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.0,
    )
    fake_bus.read_only = True

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: fake_bus)
    monkeypatch.setattr(HardwareSession, "_control_thread", lambda _session: None)
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda _session: None)

    session = HardwareSession(
        SessionMode.REAL_HARDWARE, hw_config_path=cfg_path, position_monitor=True, axis_jog_enabled=True,
    )
    try:
        with session._lock:
            session._last_rx_host_ts[0] = time.monotonic() - session._start_t
            session._online[0] = True
        ok, _ = session.request_axis_jog(0, 1, operator_confirmed=True, controller=JogController.CSP, step_deg=30.0)
        assert ok
        assert session._service_axis_jog() is True
        assert fake_bus.mode == MotorMode.RUN
        assert session.telemetry().held_axes == (0,)
        samples = session.step_ui(0.1)
        assert len(samples) >= 1
        assert any(np.isfinite(s.reference[0]) and np.isfinite(s.velocity[0]) and np.isfinite(s.torque[0]) for s in samples)
    finally:
        session.close()
    assert fake_bus.mode == MotorMode.RESET


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_axis_jog_tab_slider_sends_full_target_and_supports_multi_drag():
    from b601.desktop_panels import AxisJogTab

    root = tk.Tk()
    root.withdraw()
    targets = []
    tab = AxisJogTab(
        root,
        on_jog=lambda *_a: None,
        on_target=lambda axis, deg, ctrl: targets.append((axis, deg, ctrl)),
        on_stop=lambda: None,
        on_calibrate=lambda _axis: None,
    )
    tab.pack()
    try:
        tab.sync_slider(-160.0, 160.0, 10.0, True, online=True)
        assert str(tab.target_slider.cget("state")) == "normal"
        for deg in (50.0, 95.0, -30.0):
            tab._start_drag()
            tab.slider_var.set(deg)
            tab._release_slider()
        assert targets == [
            (0, 50.0, JogController.CSP),
            (0, 95.0, JogController.CSP),
            (0, -30.0, JogController.CSP),
        ]
    finally:
        root.destroy()


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_desktop_real_hold_freeze_and_release_controls(monkeypatch, tmp_path):
    class EncoderBus(MockCanBus):
        def request_position(self, motor_id, host_id):
            pass

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: EncoderBus(read_only=True))
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda self: None)
    cfg = default_b601_rs_config()
    cfg = replace(
        cfg,
        joints=(replace(cfg.joints[0], verified=True), *cfg.joints[1:]),
        gripper=replace(cfg.gripper, verified=True),
    )
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(cfg, cfg_path)
    monkeypatch.setattr("b601.desktop.DEFAULT_CONFIG_PATH", cfg_path)

    root = tk.Tk()
    root.withdraw()
    # Launch with default MUJOCO_SIM (no --real-jog) and switch to REAL_HARDWARE via UI!
    app = Desktop(root, initial_mode=SessionMode.MUJOCO_SIM)
    try:
        app.switch_mode(SessionMode.REAL_HARDWARE)
        session = app.active_session
        assert session.position_monitor and session.axis_jog_enabled
        with session._lock:
            now_rel = time.monotonic() - session._start_t
            session._last_rx_host_ts[0] = now_rel
            session._last_rx_host_ts[6] = now_rel
            session._online[0] = True
            session._online[6] = True
        app.update()

        target_calls = []
        grip_calls = []
        hold_calls = []
        disable_axis_calls = []
        disable_all_calls = []
        monkeypatch.setattr(
            session, "request_axis_target",
            lambda axis, deg, *, operator_confirmed, controller=JogController.CSP, auto_enable=True: (
                target_calls.append((axis, deg, operator_confirmed, controller, auto_enable)) or (True, "ok")
            ),
        )
        monkeypatch.setattr(
            session, "request_gripper_target",
            lambda opening_mm, *, operator_confirmed, auto_enable=False: (
                grip_calls.append((opening_mm, operator_confirmed, auto_enable)) or (True, "ok")
            ),
        )
        monkeypatch.setattr(session, "hold_motion", lambda: hold_calls.append(True) or (True, "ok"))
        monkeypatch.setattr(session, "disable_axis", lambda axis: disable_axis_calls.append(axis) or (True, "ok"))
        monkeypatch.setattr(session, "disable_all_axes", lambda: disable_all_calls.append(True) or (True, "ok"))

        # Simulate active hold state for J1 and Kẹp J7.
        with session._lock:
            session._held_axes = (0,)
            session._hold_controller_kind = JogController.CSP
            session._held_goals = {0: math.radians(-45.0)}
            session._gripper_held = True
            session._gripper_goal_m = 0.012
        app.update()

        # Multi-drag on J1 slider sends full targets with auto_enable=False.
        for deg in (25.0, 75.0, -45.0):
            app._start_row_drag(0)
            app.sliders[0].set(deg)
            app._release_row_slider(0)
        assert target_calls == [
            (0, 25.0, True, JogController.CSP, False),
            (0, 75.0, True, JogController.CSP, False),
            (0, -45.0, True, JogController.CSP, False),
        ]

        assert app.scales[0].instate(["!disabled"])
        assert app.scales[6].instate(["!disabled"])
        assert app.motor_buttons[0].cget("text") == "Disable"
        assert app.motor_buttons[6].cget("text") == "Disable"
        assert app.disable_all_btn.instate(["!disabled"])
        assert app.hold_motion_btn.instate(["!disabled"])
        assert app.real_home_btn.instate(["!disabled"])
        assert app.real_open_grip_btn.instate(["!disabled"])
        assert app.real_close_grip_btn.instate(["!disabled"])
        assert app.top_bar.hold_btn.instate(["!disabled"])
        assert app.top_bar.soft_stop_btn.instate(["!disabled"])
        assert app.top_bar.ctrl_box.instate(["disabled"])
        assert app.sliders[0].get() == pytest.approx(-45.0)
        assert app.sliders[6].get() == pytest.approx(12.0)

        # Open MoveIt while motors are ENABLED must warn and refuse.
        warns = []
        monkeypatch.setattr("b601.desktop.messagebox.showwarning", lambda title, msg, **kw: warns.append(title))
        app.open_ros()
        assert len(warns) == 1
        assert app.active_session.mode == SessionMode.REAL_HARDWARE

        app.real_open_grip_btn.invoke()
        app.real_close_grip_btn.invoke()
        assert grip_calls == [(25.0, True, False), (3.0, True, False)]

        app.top_bar.hold_btn.invoke()
        app.motor_buttons[0].invoke()
        app.top_bar.soft_stop_btn.invoke()
        assert len(hold_calls) == 1
        assert disable_axis_calls == [0]
        assert len(disable_all_calls) == 1
    finally:
        with app.active_session._lock:
            app.active_session._held_axes = ()
            app.active_session._gripper_held = False
            app.active_session._held_goals.clear()
        app.close(force=True)


def test_hardware_session_explicit_enable_disable_j7_and_recovery(monkeypatch, tmp_path):
    from b601.axis_jog import HOLD_GRIPPER_SPEED_LIMIT_RAD_S
    from b601.hw_config import JointHardwareConfig
    from tests.test_axis_jog import FakeJoint, FakeMultiBus

    cfg = default_b601_rs_config()
    cfg = replace(
        cfg,
        joints=tuple(replace(j, verified=True) for j in cfg.joints),
        gripper_enabled=True,
        gripper=replace(cfg.gripper, verified=True),
    )
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(cfg, cfg_path)

    drives = {
        j.can_id: FakeJoint(
            j, cfg.host_id,
            expected_speed=HOLD_SPEED_LIMIT_RAD_S,
            expected_torque=11.0 if i < 3 else 5.0,
            initial_q=(-0.02 if i == 1 else 0.0),
        )
        for i, j in enumerate(cfg.joints)
    }
    g_joint = JointHardwareConfig(
        name="gripper", can_id=7, motor_type="RS00", sign=1, zero_offset_rad=0.0,
        verified=True, lower_rad=0.0, upper_rad=0.025 / 0.008,
    )
    drives[7] = FakeJoint(
        g_joint, cfg.host_id, expected_speed=HOLD_GRIPPER_SPEED_LIMIT_RAD_S, expected_torque=1.2, initial_q=0.0,
    )
    multi = FakeMultiBus(drives)
    multi.read_only = True

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: multi)
    monkeypatch.setattr(HardwareSession, "_control_thread", lambda _session: None)
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda _session: None)

    session = HardwareSession(
        SessionMode.REAL_HARDWARE, hw_config_path=cfg_path, position_monitor=True, axis_jog_enabled=True,
    )
    try:
        # _build_hold_hac_loop tolerates slightly negative J2 rest angle (-0.02 rad).
        hac_loop = session._build_hold_hac_loop(session.hw_config)
        assert hac_loop.guard.low[1] < -0.02

        with session._lock:
            now_rel = time.monotonic() - session._start_t
            for idx in range(7):
                session._last_rx_host_ts[idx] = now_rel
                session._online[idx] = True

        # Target with auto_enable=False fails while DISABLED.
        ok, msg = session.request_axis_target(0, 10.0, operator_confirmed=True, auto_enable=False)
        assert not ok and "DISABLED" in msg

        # Explicit Enable J1 + Kẹp J7.
        assert session.enable_axis(0, operator_confirmed=True, controller=JogController.CSP)[0]
        assert session.enable_axis(6, operator_confirmed=True)[0]
        assert session._service_axis_jog() is True
        tel = session.telemetry()
        assert tel.held_axes == (0,)
        assert tel.gripper_held is True
        assert tel.can_tx_enabled is True

        # reload_hw_config refuses while motors are ENABLED.
        ok, msg = session.reload_hw_config()
        assert not ok and "Disable" in msg

        # Passive J2 frame arriving during J1 hold is still decoded via on_unmatched.
        arb_j2 = encode_extended_id(CommType.PARAM_READ, 2, cfg.host_id)
        multi.rx_queue.append(CanFrame(1.0, arb_j2, struct.pack("<H2xf", 0x7019, 0.15)))
        assert session._service_axis_jog() is True
        assert session.telemetry().q[1] == pytest.approx(0.15)

        # Move Kẹp J7 explicitly.
        assert session.request_gripper_target(20.0, operator_confirmed=True, auto_enable=False)[0]
        assert session._service_axis_jog() is True
        assert session.telemetry().gripper_goal_m == pytest.approx(0.020)

        # Disable all returns everything cleanly to RESET.
        assert session.disable_all_axes()[0]
        assert session._service_axis_jog() is True
        assert drives[1].mode == MotorMode.RESET and drives[7].mode == MotorMode.RESET
        assert not session.telemetry().held_axes and not session.telemetry().gripper_held

        # Test lockout recovery via clear_lockout_and_reconnect.
        with session._lock:
            session._jog_blocked = True
            session._jog_message = "Chưa xác nhận STOP"
            session._bus_error = "Chưa xác nhận STOP"
        ok, _ = session.clear_lockout_and_reconnect()
        assert ok is True
        assert not session.telemetry().jog_blocked

        # Test switching torque budget (11/5 Nm nominal <-> 36/14 Nm peak).
        from b601.hw_config import TorqueBudget
        assert session.telemetry().torque_budget == "nominal"
        ok, _ = session.set_torque_budget(TorqueBudget.PEAK)
        assert ok is True and session.telemetry().torque_budget == "peak"
        drives[1].expected_torque = 36.0
        assert session.enable_axis(0, operator_confirmed=True, controller=JogController.CSP)[0]
        assert session._service_axis_jog() is True
        assert session.telemetry().held_axes == (0,)
        ok, msg = session.set_torque_budget(TorqueBudget.NOMINAL)
        assert not ok and "Disable" in msg
        session.disable_all_axes()
        assert session._service_axis_jog() is True
        assert session.set_torque_budget(TorqueBudget.NOMINAL)[0]
    finally:
        session.close()


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="requires X11 DISPLAY for Tk widget test")
def test_desktop_torque_budget_and_diagnostics_limits_display(monkeypatch, tmp_path):
    class EncoderBus(MockCanBus):
        def request_position(self, motor_id, host_id):
            pass

    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: EncoderBus(read_only=True))
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda self: None)
    cfg = default_b601_rs_config()
    cfg = replace(
        cfg,
        joints=tuple(replace(j, verified=True) for j in cfg.joints),
        gripper=replace(cfg.gripper, verified=True, max_torque_nm=14.0),
    )
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(cfg, cfg_path)
    monkeypatch.setattr("b601.desktop.DEFAULT_CONFIG_PATH", cfg_path)

    root = tk.Tk()
    root.withdraw()
    app = Desktop(root, initial_mode=SessionMode.REAL_HARDWARE, real_jog=True)
    try:
        # Select Peak 36/14 Nm in torque_budget_box.
        app.torque_budget_box.current(1)
        app.torque_budget_box.event_generate("<<ComboboxSelected>>")
        assert app.active_session.telemetry().torque_budget == "peak"

        # Simulate J1 enabled with 12.5 Nm (> 11 Nm nominal) and check status & diagnostics table.
        session = app.active_session
        with session._lock:
            now_rel = time.monotonic() - session._start_t
            session._last_rx_host_ts[0] = now_rel
            session._online[0] = True
            session._held_axes = (0,)
            session._held_goals = {0: 0.0}
            session._tau_measured[0] = 12.5
            session._modes[0] = "RUN"
        app.update()
        assert app.torque_budget_box.instate(["disabled"])
        assert "/36 N·m" in app.row_status[0].cget("text")
        assert "VƯỢT NOMINAL" in app.row_status[0].cget("text")

        app.hw_diag.update_telemetry(session.telemetry())
        items = app.hw_diag.tree.get_children()
        j1_vals = app.hw_diag.tree.item(items[0], "values")
        j4_vals = app.hw_diag.tree.item(items[3], "values")
        j7_vals = app.hw_diag.tree.item(items[6], "values")
        assert j1_vals[7] == "11 / 36"
        assert j4_vals[7] == "5 / 14"
        assert j7_vals[7] == "5 / 14"
        assert "warn" in app.hw_diag.tree.item(items[0], "tags")

        # Active hold-fault warning while motor stays ENABLED shows GIỮ AN TOÀN + Disable button still enabled.
        with session._lock:
            session._held_axes = (2,)
            session._online[2] = True
            session._modes[2] = "RUN"
            session._axis_fault_reasons[2] = "J3 · Mất phản hồi CAN (5 nhịp) — đang tiếp tục gửi giữ"
        app.update()
        assert "ENABLED (GIỮ AN TOÀN)" in app.row_status[2].cget("text")
        assert "Mất phản hồi CAN" in app.row_status[2].cget("text")
        assert str(app.row_status[2].cget("foreground")) == "#b91c1c"
        assert app.motor_buttons[2].cget("text") == "Disable"

        # Simulate J3 externally dropping out of RUN -> red TỰ NGẮT reason persists and logs all messages.
        with session._lock:
            session._held_axes = ()
            session._axis_fault_reasons[2] = "J3 · Drive báo RESET, cần RUN"
            session._jog_message = "J3 · Drive báo RESET, cần RUN"
        app.update()
        assert "TỰ NGẮT: J3 · Drive báo RESET, cần RUN" == app.row_status[2].cget("text")
        assert str(app.row_status[2].cget("foreground")) == "#b91c1c"
        log_contents = app.log_drawer.text.get("1.0", "end")
        assert "Drive báo RESET, cần RUN" in log_contents
    finally:
        with app.active_session._lock:
            app.active_session._held_axes = ()
            app.active_session._held_goals.clear()
        app.close(force=True)


def test_hardware_session_records_and_clears_axis_fault_reason(monkeypatch, tmp_path):
    from tests.test_axis_jog import FakeJoint, FakeMultiBus

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    cfg_path = tmp_path / "bringup.json"
    save_hw_config(cfg, cfg_path)

    j3 = FakeJoint(
        cfg.joints[2], cfg.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, expected_current=14.3, initial_q=0.2,
    )
    multi = FakeMultiBus({3: j3})
    multi.read_only = True
    monkeypatch.setattr("b601.app_session.SocketCanBus", lambda *a, **kw: multi)
    monkeypatch.setattr(HardwareSession, "_control_thread", lambda _session: None)
    monkeypatch.setattr(HardwareSession, "_try_open_real_cameras", lambda _session: None)

    session = HardwareSession(
        SessionMode.REAL_HARDWARE, hw_config_path=cfg_path, position_monitor=True, axis_jog_enabled=True,
    )
    try:
        with session._lock:
            now_rel = time.monotonic() - session._start_t
            session._last_rx_host_ts[2] = now_rel
            session._online[2] = True
        assert session.enable_axis(2, operator_confirmed=True, controller=JogController.CSP)[0]
        assert session._service_axis_jog() is True
        assert session.telemetry().held_axes == (2,)

        # Simulate J3 dropping out of RUN (e.g. drive fault / undervoltage) -> auto-releases and stores reason.
        j3.mode = MotorMode.RESET
        time.sleep(0.015)
        assert session._service_axis_jog() is True
        tel = session.telemetry()
        assert tel.held_axes == ()
        assert "J3 ·" in tel.axis_fault_reasons[2]

        # Re-enabling J3 clears axis_fault_reasons[2].
        with session._lock:
            session._last_rx_host_ts[2] = time.monotonic() - session._start_t
            session._online[2] = True
        assert session.enable_axis(2, operator_confirmed=True, controller=JogController.CSP)[0]
        assert session._service_axis_jog() is True
        assert session.telemetry().axis_fault_reasons[2] == ""
        session.disable_all_axes()
        assert session._service_axis_jog() is True
    finally:
        session.close()
