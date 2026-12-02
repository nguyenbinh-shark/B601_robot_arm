"""B601-RS Control Studio: unified MuJoCo, Loopback CAN, and Real Hardware GUI."""

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np

from .app_session import HardwareSession, MuJoCoSimSession, SessionMode
from .axis_jog import HOLD_STEP_MAX_DEG, MIN_STEP_DEG, JogController
from .camera_config import DEFAULT_CAMERA_CONFIG_PATH, CameraRole
from .desktop_panels import (
    CAMERA_LAYOUTS,
    CONTROLLER_TO_LABEL,
    MODE_TO_LABEL,
    PROFILE_TO_LABEL,
    TORQUE_BUDGET_LABELS,
    TORQUE_BUDGET_TO_LABEL,
    CameraCalibrationTab,
    HardwareDiagnosticsTab,
    LogDrawer,
    MultiCameraView,
    RealTasksTab,
    TopModeBar,
)
from .desktop_plots import DEMO, LIVE, JointPlots
from .hw_camera_probe import check_pointcloud_npz, discover_devices, run_calibrate_cli
from .hw_config import (
    ALL_NOMINAL_TORQUE_NM,
    DEFAULT_CONFIG_PATH,
    BringupProfile,
    TorqueBudget,
    budget_gripper_cap,
    budget_torque_limits,
)
from .hw_probe import inspect_interfaces, run_rt_benchmark
from .interface import CONTROL_PERIOD
from .model import HOME, ROOT
from .sim_link import DesktopSession
from .telemetry import SAMPLE_STEPS, CsvRecording, Sample, read_trace

ROS_IMAGE = "b601-ros-sim:jazzy"
SHARED_ROS_CONTAINER = "b601-mujoco-shared"
OUTPUT = ROOT / "artifacts" / "desktop"
HARDWARE_OUTPUT = ROOT / "artifacts" / "hardware"
BACKENDS = {
    "Servo vị trí": "position",
    "HAC momen": "hac",
    "HAC thích nghi": "adaptive",
    "HAC tinh chỉnh": "hac-refined",
    "HAC tối ưu DE": "hac-optimized",
}
TRAJECTORIES = {"Chuyển đoạn khớp": "joint", "Đường thẳng TCP": "cartesian", "Bước mượt": "step"}


def ros_command(with_rviz=True, session=None, controller="hac_de"):
    command = [
        "docker", "run", "--rm", "--init", "--network", "none",
        "--name", SHARED_ROS_CONTAINER if session is not None else "b601-mujoco-ros",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "--env", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
        "--env", "ROS_LOG_DIR=/tmp/b601-ros-logs",
        "--env", "PYTHONDONTWRITEBYTECODE=1",
        "--env", f"B601_ROS_CONTROLLER={controller}",
    ]
    for directory in ("b601", "models", "ros2", "artifacts"):
        command += ["--volume", f"{ROOT / directory}:/work/{directory}:ro"]
    if session is not None:
        command += ["--volume", f"{session.directory}:/work/desktop-session:rw",
                    "--env", "B601_SIM_SESSION=/work/desktop-session"]
    if with_rviz:
        command += ["--env", "DISPLAY", "--env", "QT_X11_NO_MITSHM=1",
                    "--env", "LIBGL_ALWAYS_SOFTWARE=1",
                    "--volume", "/tmp/.X11-unix:/tmp/.X11-unix:ro"]
        xauth = Path(os.environ.get("XAUTHORITY", Path.home() / ".Xauthority"))
        if xauth.is_file():
            command += ["--volume", f"{xauth.resolve()}:/tmp/b601.Xauthority:ro",
                        "--env", "XAUTHORITY=/tmp/b601.Xauthority"]
    return [*command, ROS_IMAGE, "bash", "/work/ros2/start_sim.sh", "true" if with_rviz else "false"]


class Desktop:
    def __init__(self, window, initial_mode: SessionMode = SessionMode.MUJOCO_SIM, *,
                 monitor_real: bool = False, real_jog: bool = False):
        self.window = window
        self.readonly_monitor = bool(monitor_real and not real_jog)
        self.monitor_real = True
        self.real_jog = not self.readonly_monitor
        self._hw_safety_acknowledged = False
        self._last_jog_blocked = False
        self._last_worker_msg = ""
        window.title("B601-RS Control Studio · Mô phỏng & Robot thật")
        window.geometry("1280x840")
        window.minsize(940, 620)
        window.configure(background="#edf2f6")
        window.protocol("WM_DELETE_WINDOW", self.close)

        style = ttk.Style(window)
        style.theme_use("clam")
        style.configure("TFrame", background="#edf2f6")
        style.configure("TLabelframe", background="#edf2f6")
        style.configure("TLabelframe.Label", background="#edf2f6", foreground="#192e45", font=("DejaVu Sans", 9, "bold"))
        style.configure("TLabel", background="#edf2f6", foreground="#192e45", font=("DejaVu Sans", 9))
        style.configure("Title.TLabel", font=("DejaVu Sans", 16, "bold"))
        style.configure("Section.TLabel", font=("DejaVu Sans", 11, "bold"))
        style.configure("Badge.TLabel", background="#dbe7f0", foreground="#0f2940", padding=(8, 2),
                        font=("DejaVu Sans Mono", 9))
        style.configure("TButton", padding=(6, 4), font=("DejaVu Sans", 9))
        style.configure("Primary.TButton", background="#145a78", foreground="white")
        style.map("Primary.TButton", background=[("active", "#1b7591"), ("disabled", "#8498a6")],
                  foreground=[("disabled", "#e0e7eb")])
        style.configure("Enabled.TButton", background="#15803d", foreground="white", font=("DejaVu Sans", 8, "bold"))
        style.map("Enabled.TButton", background=[("active", "#16a34a"), ("disabled", "#86efac")],
                  foreground=[("disabled", "#f0fdf4")])
        style.configure("MotorOff.TButton", padding=(4, 2), font=("DejaVu Sans", 8))
        style.configure("Danger.TButton", background="#b91c1c", foreground="white", font=("DejaVu Sans", 9, "bold"))
        style.map("Danger.TButton", background=[("active", "#dc2626"), ("disabled", "#fca5a5")])

        self.active_session = MuJoCoSimSession(controller_mode="position")
        self.ros_session = None
        self.remote_epoch = None
        self.remote_busy = False
        self.job = None
        self.job_kind = None
        self.log_path = None
        self.stopping = False
        self.closing = False
        self.last_update = time.monotonic()
        self.last_paint = 0.0
        self.last_plot = 0.0
        self.last_diag = 0.0
        self.live_samples = deque(maxlen=round(15.0 / (CONTROL_PERIOD * SAMPLE_STEPS)) + 1)
        self.recording = None
        self.demo_trace = None
        self.demo_samples = []
        self.sliders = []
        self.tracking = []
        self.scales = []
        self.motor_buttons = []
        self.row_jog_buttons = []
        self.row_status = []
        self._row_scale_states = ["normal"] * 7
        self._row_jog_states = ["normal"] * 7
        self._motor_btn_cache: list[tuple[str, str, str] | None] = [None] * 7
        self._row_status_cache: list[tuple[str, str] | None] = [None] * 7
        self._real_ctrl_cache: tuple | None = None
        self._last_logged_text = ""
        self._dragging_row: int | None = None
        self.joint_step_var = tk.StringVar(value="1.0")
        self.gripper_step_var = tk.StringVar(value="2.0")
        self.job_status = tk.StringVar(value="Sẵn sàng")
        self.record_status = tk.StringVar(value="CSV · Phiên đang chọn")

        view = ttk.Frame(window, padding=(14, 10))
        view.pack(fill="both", expand=True)
        view.columnconfigure(0, weight=4, minsize=480)
        view.columnconfigure(1, weight=1, minsize=345)
        view.rowconfigure(1, weight=1)

        self.top_bar = TopModeBar(
            view,
            on_mode=self.switch_mode,
            on_controller=self.switch_controller,
            on_profile=self.switch_profile,
            on_soft_stop=self.on_top_stop,
            on_toggle_log=self.toggle_log_drawer,
            on_hold=self.hold_real_motion,
        )
        self.top_bar.grid(row=0, columnspan=2, sticky="ew")

        # Left multi-tab workspace
        self.tabs = ttk.Notebook(view)
        self.tabs.grid(row=1, column=0, sticky="nsew", padx=(0, 12))

        self.camera_view = MultiCameraView(
            self.tabs,
            on_toggle_play=self.toggle_running,
            on_reset=self.reset,
            on_layout_changed=self.paint,
        )
        self.tabs.add(self.camera_view, text="Camera & 3D")

        self.plots = JointPlots(self.tabs, self.plot_samples, self.export_demo)
        self.tabs.add(self.plots, text="Đồ thị")

        self.hw_diag = HardwareDiagnosticsTab(
            self.tabs,
            on_action=self.run_diagnostic_action,
            on_config_saved=self.on_hw_config_saved,
            config_path=DEFAULT_CONFIG_PATH,
            can_save=self._can_save_hw_config,
        )
        self.tabs.add(self.hw_diag, text="Chẩn đoán CAN & Khớp")

        self.cam_cal = CameraCalibrationTab(
            self.tabs,
            on_action=self.run_diagnostic_action,
            on_log=self.log_event,
        )
        self.tabs.add(self.cam_cal, text="Camera & Tay–Mắt")

        self.real_tasks = RealTasksTab(
            self.tabs,
            on_run=self.run_real_task,
            on_log=self.log_event,
        )
        self.tabs.add(self.real_tasks, text="Kịch bản Thực tế")
        self.tabs.bind("<<NotebookTabChanged>>", self.view_changed)

        # Right control dock (2 unified tabs: Điều khiển khớp & Demo/MoveIt)
        right = ttk.Notebook(view)
        right.grid(row=1, column=1, sticky="nsew")

        panel = ttk.Frame(right, padding=8)
        self.joint_panel = panel
        right.add(panel, text="Điều khiển khớp")
        self.joint_tabs = right
        panel.columnconfigure(2, weight=1)
        self.joint_title = ttk.Label(panel, text="Điểm đặt khớp & Nhích an toàn", style="Section.TLabel")
        self.joint_title.grid(row=0, columnspan=6, sticky="w")
        self.joint_subtitle = ttk.Label(panel, text="Góc (°) và hành trình mỗi ngón kẹp (mm)")
        self.joint_subtitle.grid(row=1, columnspan=6, sticky="w", pady=(0, 4))

        # Motor enable/disable control block (visible only in REAL_HARDWARE)
        self.motor_status_frame = ttk.LabelFrame(panel, text="Trạng thái động cơ (CAN)", padding=(6, 4))
        self.motor_status_frame.grid(row=2, columnspan=6, sticky="ew", pady=(0, 6))
        self.motor_summary_var = tk.StringVar(value="Tất cả động cơ: DISABLED")
        self.motor_summary_label = ttk.Label(
            self.motor_status_frame, textvariable=self.motor_summary_var, font=("DejaVu Sans", 9, "bold"),
        )
        self.motor_summary_label.pack(anchor="w", pady=(0, 4))
        motor_row1 = ttk.Frame(self.motor_status_frame)
        motor_row1.pack(fill="x", pady=(0, 3))
        self.enable_all_btn = ttk.Button(
            motor_row1, text="Enable tất cả (J1–J6)", style="Primary.TButton",
            command=self.enable_all_real_axes,
        )
        self.enable_all_btn.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.disable_all_btn = ttk.Button(
            motor_row1, text="Disable tất cả (STOP)", style="Danger.TButton",
            command=self.disable_all_real_axes,
        )
        self.disable_all_btn.pack(side="left", fill="x", expand=True)

        motor_row2 = ttk.Frame(self.motor_status_frame)
        motor_row2.pack(fill="x")
        self.hold_motion_btn = ttk.Button(
            motor_row2, text="Dừng (Esc)", command=self.hold_real_motion,
        )
        self.hold_motion_btn.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.reconnect_btn = ttk.Button(
            motor_row2, text="Xóa khóa / Kết nối lại", command=self.reconnect_real_can,
        )
        self.reconnect_btn.pack(side="left", fill="x", expand=True)

        budget_row = ttk.Frame(self.motor_status_frame)
        budget_row.pack(fill="x", pady=(4, 0))
        ttk.Label(budget_row, text="Giới hạn mô-men:", font=("DejaVu Sans", 8)).pack(side="left", padx=(0, 4))
        self.torque_budget_var = tk.StringVar(value=TORQUE_BUDGET_TO_LABEL[TorqueBudget.NOMINAL])
        self.torque_budget_box = ttk.Combobox(
            budget_row, textvariable=self.torque_budget_var, values=tuple(TORQUE_BUDGET_LABELS),
            state="readonly", width=23,
        )
        self.torque_budget_box.pack(side="left", fill="x", expand=True)
        self.torque_budget_box.bind("<<ComboboxSelected>>", lambda _e: self.switch_torque_budget())

        ttk.Label(
            self.motor_status_frame,
            text="Bật Enable từng khớp hoặc tất cả trước khi kéo thanh trượt / bấm ±.",
            font=("DejaVu Sans", 8), foreground="#475569", wraplength=315,
        ).pack(anchor="w", pady=(3, 0))
        self.motor_status_frame.grid_remove()

        step_bar = ttk.Frame(panel)
        step_bar.grid(row=3, columnspan=6, sticky="ew", pady=(0, 4))
        ttk.Label(step_bar, text="Bước (°):").pack(side="left")
        self.joint_step_entry = ttk.Entry(step_bar, textvariable=self.joint_step_var, width=5)
        self.joint_step_entry.pack(side="left", padx=(3, 8))
        ttk.Label(step_bar, text="Kẹp (mm):").pack(side="left")
        self.gripper_step_entry = ttk.Entry(step_bar, textvariable=self.gripper_step_var, width=5)
        self.gripper_step_entry.pack(side="left", padx=(3, 6))
        self.calib_shortcut_btn = ttk.Button(
            step_bar, text="Hiệu chuẩn", command=self.open_calibration_tab,
        )
        self.calib_shortcut_btn.pack(side="right")

        for i, (low, high) in enumerate(self.active_session.limits):
            row_base = 2 * i + 4
            scale = 180.0 / np.pi if i < 6 else 1000.0
            variable = tk.DoubleVar(value=0.0)
            text = tk.StringVar(value="0.0")
            self.sliders.append(variable)
            self.tracking.append(text)
            ttk.Label(panel, text=f"J{i + 1}" if i < 6 else "Kẹp", width=4).grid(row=row_base, column=0, sticky="w")
            m_btn = ttk.Button(
                panel, text="Enable", width=7, style="MotorOff.TButton",
                command=lambda idx=i: self.toggle_real_motor(idx),
            )
            m_btn.grid(row=row_base, column=1, padx=(0, 4))
            m_btn.grid_remove()
            self.motor_buttons.append(m_btn)

            slider = ttk.Scale(panel, from_=low * scale, to=high * scale, variable=variable,
                               command=lambda value, label=text: label.set(f"{float(value):.1f}"))
            slider.grid(row=row_base, column=2, sticky="ew", padx=4, pady=1)
            slider.bind("<ButtonPress-1>", lambda _e, idx=i: self._start_row_drag(idx))
            slider.bind("<ButtonRelease-1>", lambda _e, idx=i: self._release_row_slider(idx))
            self.scales.append(slider)
            reason = ttk.Label(panel, wraplength=280, font=("DejaVu Sans", 8), foreground="#475569")
            self.row_status.append(reason)
            ttk.Label(panel, width=6, textvariable=text, anchor="e").grid(row=row_base, column=3, sticky="e")
            buttons = []
            for column, (label, direction) in enumerate((("−", -1), ("+", 1)), 4):
                button = ttk.Button(panel, text=label, width=2,
                                    command=lambda idx=i, d=direction: self.jog_joint(idx, d))
                button.grid(row=row_base, column=column, padx=1)
                buttons.append(button)
            self.row_jog_buttons.append(buttons)

        action_row = ttk.Frame(panel)
        action_row.grid(row=18, columnspan=6, sticky="ew", pady=(8, 4))
        self.apply_button = ttk.Button(action_row, text="Áp dụng điểm đặt", style="Primary.TButton",
                                       command=self.apply_target)
        self.apply_button.pack(side="left", padx=(0, 6))
        ttk.Button(action_row, text="Đồng bộ = Góc đo", command=self.sync_sliders_to_measured).pack(side="left")

        preset_row = ttk.Frame(panel)
        self.setpoint_rows = (action_row, preset_row)
        preset_row.grid(row=19, columnspan=6, sticky="ew", pady=(2, 0))
        ttk.Button(preset_row, text="Về tư thế HOME", command=self.set_home_sliders).pack(side="left", padx=(0, 6))
        ttk.Button(preset_row, text="Mở kẹp 25 mm", command=lambda: self.set_gripper_slider(25.0)).pack(
            side="left", padx=(0, 6))
        ttk.Button(preset_row, text="Khép kẹp 3 mm", command=lambda: self.set_gripper_slider(3.0)).pack(side="left")

        self.real_quick_row = ttk.Frame(panel)
        self.real_quick_row.grid(row=20, columnspan=6, sticky="ew", pady=(6, 0))
        self.real_home_btn = ttk.Button(
            self.real_quick_row, text="Về HOME (khớp Enable)", state="disabled", command=self.move_enabled_to_home,
        )
        self.real_home_btn.pack(side="left", padx=(0, 4))
        self.real_open_grip_btn = ttk.Button(
            self.real_quick_row, text="Mở kẹp 25 mm", state="disabled",
            command=lambda: self.command_real_gripper(25.0),
        )
        self.real_open_grip_btn.pack(side="left", padx=(0, 4))
        self.real_close_grip_btn = ttk.Button(
            self.real_quick_row, text="Khép kẹp 3 mm", state="disabled",
            command=lambda: self.command_real_gripper(3.0),
        )
        self.real_close_grip_btn.pack(side="left")
        self.real_quick_row.grid_remove()

        window.bind("<Escape>", lambda _event: self.on_escape())

        jobs = ttk.Frame(right, padding=10)
        right.add(jobs, text="Demo & MoveIt")
        ttk.Label(jobs, text="Demo quỹ đạo (MuJoCo)", style="Section.TLabel").pack(anchor="w")
        self.backend = tk.StringVar(value="HAC tối ưu DE")
        self.trajectory = tk.StringVar(value="Đường thẳng TCP")
        self.demo_payload = tk.StringVar(value="0.0")
        for variable, choices in ((self.backend, BACKENDS), (self.trajectory, TRAJECTORIES)):
            ttk.Combobox(jobs, textvariable=variable, values=tuple(choices), state="readonly").pack(
                fill="x", pady=(4, 0))
        payload_row = ttk.Frame(jobs)
        payload_row.pack(fill="x", pady=(6, 0))
        ttk.Label(payload_row, text="Tải demo (kg, 0–5):").pack(side="left")
        ttk.Entry(payload_row, textvariable=self.demo_payload, width=6).pack(side="right")

        self.demo_button = ttk.Button(jobs, text="Chạy demo", style="Primary.TButton", command=self.demo)
        self.demo_button.pack(anchor="w", pady=(8, 12))

        ttk.Separator(jobs).pack(fill="x", pady=(0, 9))
        ttk.Label(jobs, text="MoveIt 2 và RViz2 (Docker)", style="Section.TLabel").pack(anchor="w")
        self.ros_button = ttk.Button(jobs, text="Mở MoveIt + RViz (MuJoCo)", style="Primary.TButton", command=self.open_ros)
        self.ros_button.pack(anchor="w", pady=(6, 5))
        job_buttons = ttk.Frame(jobs)
        job_buttons.pack(anchor="w")
        self.stop_button = ttk.Button(job_buttons, text="Dừng tiến trình", command=self.stop_job, state="disabled")
        self.stop_button.pack(side="left")
        ttk.Button(job_buttons, text="Mở log đầy đủ", command=self.show_log).pack(side="left", padx=(8, 0))
        ttk.Label(jobs, textvariable=self.job_status, wraplength=275).pack(anchor="w", pady=(6, 0))

        # Recording bar + collapsible LogDrawer
        recording_bar = ttk.Frame(view)
        recording_bar.grid(row=2, columnspan=2, sticky="ew", pady=(8, 0))
        self.record_button = ttk.Button(recording_bar, text="Ghi CSV", command=self.toggle_recording)
        self.record_button.pack(side="left")
        ttk.Label(recording_bar, textvariable=self.record_status, wraplength=720).pack(side="left", padx=(12, 0))

        self.log_drawer = LogDrawer(view)
        self.log_drawer.grid(row=3, columnspan=2, sticky="ew")
        self.real_tasks.refresh_summary()

        self.log_event(f"Khởi động B601-RS Control Studio · {MODE_TO_LABEL[initial_mode]}")
        if initial_mode != SessionMode.MUJOCO_SIM:
            self.switch_mode(initial_mode)
        else:
            self.reset()
        self.update()

    def log_event(self, text: str) -> None:
        self._last_logged_text = text
        self.log_drawer.append(text)
        if (
            isinstance(getattr(self, "active_session", None), HardwareSession)
            and self.active_session.mode == SessionMode.REAL_HARDWARE
            and not os.environ.get("PYTEST_CURRENT_TEST")
        ):
            try:
                HARDWARE_OUTPUT.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%Y-%m-%d %H:%M:%S")
                with (HARDWARE_OUTPUT / "control_studio.log").open("a", encoding="utf-8") as fh:
                    fh.write(f"[{stamp}] {text}\n")
            except OSError:
                pass

    def toggle_log_drawer(self, visible: bool) -> None:
        if visible:
            self.log_drawer.grid()
        else:
            self.log_drawer.grid_remove()

    def switch_mode(self, mode: SessionMode) -> None:
        if mode == self.active_session.mode:
            return
        cur_tel = self.active_session.telemetry()
        if cur_tel.mode == SessionMode.REAL_HARDWARE and (cur_tel.held_axes or cur_tel.gripper_held):
            self.top_bar.mode_var.set(MODE_TO_LABEL[cur_tel.mode])
            self.log_event("Hãy Disable tất cả động cơ trước khi chuyển chế độ")
            return
        if self.ros_session is not None:
            self.stop_job()
        self.stop_recording()
        prev_ctrl = cur_tel.controller_mode
        try:
            self.active_session.soft_stop()
        except Exception:
            pass
        self.active_session.close()

        self._hw_safety_acknowledged = False
        self._last_jog_blocked = False
        self._last_worker_msg = ""
        self._real_ctrl_cache = None
        self._motor_btn_cache = [None] * 7
        self._row_status_cache = [None] * 7

        if mode == SessionMode.MUJOCO_SIM:
            self.active_session = MuJoCoSimSession(controller_mode=prev_ctrl)
        else:
            self.active_session = HardwareSession(
                mode=mode,
                hw_config_path=DEFAULT_CONFIG_PATH,
                cam_config_path=DEFAULT_CAMERA_CONFIG_PATH,
                controller_mode=prev_ctrl,
                position_monitor=(mode == SessionMode.REAL_HARDWARE),
                axis_jog_enabled=(mode == SessionMode.REAL_HARDWARE and not self.readonly_monitor),
            )
        self.live_samples.clear()
        self.top_bar.mode_var.set(MODE_TO_LABEL[mode])
        self.top_bar.ctrl_var.set(CONTROLLER_TO_LABEL[self.active_session.telemetry().controller_mode])
        self.configure_position_monitor(mode == SessionMode.REAL_HARDWARE)
        self.sync_sliders_to_measured()
        self.paint()
        self.log_event(f"Đã chuyển sang chế độ: {MODE_TO_LABEL[mode]}")

    def configure_position_monitor(self, enabled: bool) -> None:
        self.plots.encoder_monitor = enabled
        if enabled:
            self.joint_title.configure(text="Điều khiển khớp & Trạng thái động cơ")
            self.joint_subtitle.configure(
                text="Chế độ chỉ đọc encoder CAN (--monitor-real)"
                if self.readonly_monitor
                else "Bật Enable để cấp lực giữ · Góc (°) & kẹp (mm)"
            )
            self.joint_tabs.tab(self.joint_panel, text="Khớp đo (Chỉ đọc)" if self.readonly_monitor else "Động cơ & Khớp")
            self.motor_status_frame.grid()
            self.real_quick_row.grid()
            for row in self.setpoint_rows:
                row.grid_remove()
            for m_btn in self.motor_buttons:
                m_btn.grid()
            for idx, (scale, reason) in enumerate(zip(self.scales, self.row_status, strict=True)):
                scale.configure(state="disabled")
                self._row_scale_states[idx] = "disabled"
                for btn in self.row_jog_buttons[idx]:
                    btn.grid()
                    btn.configure(state="disabled")
                self._row_jog_states[idx] = "disabled"
                reason.grid(row=2 * idx + 5, column=1, columnspan=5, sticky="w", padx=4, pady=(0, 2))
            self.joint_step_entry.configure(state="disabled" if self.readonly_monitor else "normal")
            self.gripper_step_entry.configure(state="disabled" if self.readonly_monitor else "normal")
            self.camera_view.set_monitor_layout(True)
            self.camera_view.layout_var.set(CAMERA_LAYOUTS[1])
        else:
            self.joint_title.configure(text="Điểm đặt khớp & Nhích an toàn")
            self.joint_subtitle.configure(text="Góc (°) và hành trình mỗi ngón kẹp (mm)")
            self.joint_tabs.tab(self.joint_panel, text="Điều khiển khớp")
            self.motor_status_frame.grid_remove()
            self.real_quick_row.grid_remove()
            for row in self.setpoint_rows:
                row.grid()
            for m_btn in self.motor_buttons:
                m_btn.grid_remove()
            for idx, (scale, reason) in enumerate(zip(self.scales, self.row_status, strict=True)):
                scale.configure(state="normal")
                self._row_scale_states[idx] = "normal"
                for btn in self.row_jog_buttons[idx]:
                    btn.grid()
                    btn.configure(state="normal")
                self._row_jog_states[idx] = "normal"
                reason.grid_remove()
            self.joint_step_entry.configure(state="normal")
            self.gripper_step_entry.configure(state="normal")
            self.apply_button.configure(state="normal")
            self.camera_view.set_monitor_layout(False)

    def _selected_jog_controller(self) -> JogController:
        ctrl_mode = self.active_session.telemetry().controller_mode
        return JogController.HAC_DE if ctrl_mode == "hac_de" else JogController.CSP

    def open_calibration_tab(self) -> None:
        self.tabs.select(self.hw_diag)

    def open_joint_calibration(self, axis: int) -> None:
        if 0 <= axis < 6:
            self.hw_diag.edit_joint.set(self.active_session.hw_config.joints[axis].name)
        else:
            self.hw_diag.edit_joint.set("gripper")
        self.hw_diag.load_selected_joint()
        self.tabs.select(self.hw_diag)

    def _can_save_hw_config(self) -> tuple[bool, str]:
        if isinstance(self.active_session, HardwareSession):
            tel = self.active_session.telemetry()
            if tel.held_axes or tel.gripper_held:
                return False, "Hãy Disable tất cả động cơ trước khi lưu cấu hình dấu/zero mới."
        return True, ""

    def _ensure_hw_safety_confirmed(self) -> bool:
        if self.readonly_monitor:
            self.log_event("Đang ở chế độ chỉ đọc (--monitor-real), không cho phép Enable động cơ")
            return False
        if not isinstance(self.active_session, HardwareSession):
            return False
        tel = self.active_session.telemetry()
        if self._hw_safety_acknowledged or tel.held_axes or tel.gripper_held:
            return True
        confirmed = messagebox.askyesno(
            "Xác nhận an toàn cấp lực robot thật",
            "Bạn sắp gửi lệnh ENABLE tới động cơ B601-RS.\n\n"
            "Vui lòng xác nhận tại chỗ:\n"
            "1. Đế robot đã bắt cứng xuống bàn và vùng quét trống.\n"
            "2. Có giá đỡ / đệm chống rơi tay máy.\n"
            "3. Nút dừng khẩn cấp E-stop nguồn 48 V ngay tầm tay.\n\n"
            "Động cơ sẽ giữ nguyên tại góc đo hiện tại cho tới khi bạn điều khiển hoặc Disable.",
            parent=self.window,
        )
        if confirmed:
            self._hw_safety_acknowledged = True
        return bool(confirmed)

    def _parse_step(self, var: tk.StringVar, *, min_val: float, max_val: float, unit: str) -> float | None:
        try:
            step = float(var.get().strip().replace(",", "."))
            if not np.isfinite(step) or not (min_val - 1e-9 <= step <= max_val + 1e-9):
                raise ValueError
            return step
        except ValueError:
            self.log_event(f"Bước không hợp lệ (cần {min_val:g}–{max_val:g} {unit})")
            return None

    def _start_row_drag(self, idx: int) -> None:
        if self.scales[idx].instate(["!disabled"]):
            self._dragging_row = idx

    def _release_row_slider(self, idx: int) -> None:
        if self._dragging_row != idx:
            return
        self._dragging_row = None
        if not (isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor):
            return
        if not self.active_session.axis_jog_enabled:
            return
        tel = self.active_session.telemetry()
        if idx < 6:
            if idx not in tel.held_axes:
                return
            target_deg = float(self.sliders[idx].get())
            self.request_real_target(idx, target_deg, self._selected_jog_controller())
        else:
            if not tel.gripper_held:
                return
            self.command_real_gripper(float(self.sliders[6].get()))

    def toggle_real_motor(self, idx: int) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        tel = self.active_session.telemetry()
        is_enabled = (idx in tel.held_axes) if idx < 6 else tel.gripper_held
        if is_enabled:
            _, message = self.active_session.disable_axis(idx)
            self.log_event(message)
            return
        if not self._ensure_hw_safety_confirmed():
            return
        _, message = self.active_session.enable_axis(
            idx, operator_confirmed=True, controller=self._selected_jog_controller(),
        )
        self.log_event(message)

    def enable_all_real_axes(self) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        if not self._ensure_hw_safety_confirmed():
            return
        _, message = self.active_session.enable_all_axes(
            operator_confirmed=True, controller=self._selected_jog_controller(),
        )
        self.log_event(message)

    def disable_all_real_axes(self) -> None:
        if isinstance(self.active_session, HardwareSession):
            _, message = self.active_session.disable_all_axes()
            self._hw_safety_acknowledged = False
            self.log_event(message)

    def hold_real_motion(self) -> None:
        if isinstance(self.active_session, HardwareSession):
            _, message = self.active_session.hold_motion()
            self.log_event(message)

    def reconnect_real_can(self) -> None:
        if isinstance(self.active_session, HardwareSession):
            ok, message = self.active_session.clear_lockout_and_reconnect()
            if ok:
                self._hw_safety_acknowledged = False
            self.log_event(message)

    def move_enabled_to_home(self) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        tel = self.active_session.telemetry()
        if not tel.held_axes:
            self.log_event("Chưa có khớp J1–J6 nào đang ENABLED để về HOME")
            return
        ctrl = self._selected_jog_controller()
        moved = []
        for ax in tel.held_axes:
            ok, msg = self.active_session.request_axis_target(
                ax, float(np.rad2deg(HOME[ax])), operator_confirmed=True, controller=ctrl, auto_enable=False,
            )
            if ok:
                moved.append(f"J{ax + 1}")
            else:
                self.log_event(msg)
        if moved:
            self.log_event(f"Đưa {', '.join(moved)} về tư thế HOME")

    def command_real_gripper(self, opening_mm: float) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        _, message = self.active_session.request_gripper_target(
            opening_mm, operator_confirmed=True, auto_enable=False,
        )
        self.log_event(message)

    def request_real_target(self, axis: int, target_deg: float, controller: JogController) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        ready, _, message = self.active_session.axis_jog_state(axis, controller)
        if not ready:
            self.log_event(message)
            return
        _, message = self.active_session.request_axis_target(
            axis, target_deg, operator_confirmed=True, controller=controller, auto_enable=False,
        )
        self.log_event(message)

    def request_real_jog(self, axis: int, direction: int, controller: JogController,
                         step_deg: float | None = None) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        if step_deg is None:
            step_deg = self._parse_step(self.joint_step_var, min_val=MIN_STEP_DEG, max_val=HOLD_STEP_MAX_DEG, unit="°")
            if step_deg is None:
                return
        ready, _, message = self.active_session.axis_jog_state(axis, controller)
        if not ready:
            self.log_event(message)
            return
        _, message = self.active_session.request_axis_jog(
            axis, direction, operator_confirmed=True, controller=controller, step_deg=step_deg, auto_enable=False,
        )
        self.log_event(message)

    def stop_real_jog(self) -> None:
        self.hold_real_motion()

    def release_real_axis(self, axis: int) -> None:
        if isinstance(self.active_session, HardwareSession):
            _, message = self.active_session.disable_axis(axis)
            self.log_event(message)

    def release_all_real_axes(self) -> None:
        self.disable_all_real_axes()

    def on_top_stop(self) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor:
            self.disable_all_real_axes()
        else:
            self.soft_stop()

    def on_escape(self) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor:
            tel = self.active_session.telemetry()
            if tel.held_axes or tel.gripper_held:
                self.hold_real_motion()
        else:
            self.soft_stop()

    def switch_controller(self, ctrl_mode: str) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor:
            tel = self.active_session.telemetry()
            if tel.held_axes:
                self.top_bar.ctrl_var.set(CONTROLLER_TO_LABEL[tel.controller_mode])
                self.log_event("Hãy Disable tất cả khớp J1–J6 trước khi đổi bộ điều khiển")
                return
        self.active_session.set_controller(ctrl_mode)
        self.log_event(f"Đã chuyển bộ điều khiển sang: {CONTROLLER_TO_LABEL[ctrl_mode]}")

    def switch_torque_budget(self) -> None:
        if not isinstance(self.active_session, HardwareSession):
            return
        budget = TORQUE_BUDGET_LABELS[self.torque_budget_var.get()]
        ok, msg = self.active_session.set_torque_budget(budget)
        if not ok:
            self.torque_budget_var.set(TORQUE_BUDGET_TO_LABEL[self.active_session.torque_budget])
        self.log_event(msg)
        if ok and budget == TorqueBudget.PEAK:
            self.log_event("Lưu ý: mức Peak (36/14 N·m) cấp dòng lớn, chú ý giá đỡ và nguồn 48 V nếu có rung động.")

    def switch_profile(self, profile: BringupProfile) -> None:
        if not isinstance(self.active_session, HardwareSession) or self.active_session.position_monitor:
            return
        if profile == BringupProfile.PASSIVE_ONLY:
            ok, msg = self.active_session.set_safety_profile(profile)
            self.log_event(msg)
            return
        ok, reason = self.active_session.can_unlock_profile(profile)
        if not ok:
            self.top_bar.profile_var.set(PROFILE_TO_LABEL[self.active_session.hw_config.profile])
            self.log_event(f"Từ chối mở khóa [{profile.value}]: {reason}")
            messagebox.showwarning("Khóa an toàn phần cứng", f"Chưa thể bật {profile.value}:\n{reason}",
                                   parent=self.window)
            return
        confirmed = messagebox.askyesno(
            "Xác nhận an toàn cấp lực phần cứng",
            f"Bạn sắp mở khóa profile '{profile.value}' cho {MODE_TO_LABEL[self.active_session.mode]}.\n\n"
            "Vui lòng xác nhận:\n"
            "1. Đế robot đã kẹp chặt xuống bàn và vùng làm việc trống.\n"
            "2. Nút dừng khẩn cấp E-stop nguồn 48 V ở ngay tầm tay.\n"
            "3. Có giá đỡ / đệm chống rơi tay máy.\n\n"
            "Điểm đặt sẽ tự động đồng bộ bằng góc đo hiện tại để tránh giật.",
            parent=self.window,
        )
        ok, msg = self.active_session.set_safety_profile(profile, operator_confirmed=confirmed)
        if not ok:
            self.top_bar.profile_var.set(PROFILE_TO_LABEL[self.active_session.hw_config.profile])
        else:
            self.sync_sliders_to_measured()
        self.log_event(msg)

    def on_hw_config_saved(self, msg: str) -> tuple[bool, str]:
        if isinstance(self.active_session, HardwareSession):
            ok, reload_msg = self.active_session.reload_hw_config()
            if not ok:
                self.log_event(reload_msg)
                return False, reload_msg
        self.log_event(msg)
        return True, msg

    def soft_stop(self) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor:
            self.hold_real_motion()
            return
        self.active_session.soft_stop()
        self.sync_sliders_to_measured()
        self.log_event("KÍCH HOẠT DỪNG GIẢM CHẤN (damped_hold / giữ tại vị trí hiện tại)")

    def sync_sliders_to_measured(self) -> None:
        vals = self.active_session.sync_target_to_measured()
        self._set_slider_values(vals)

    def set_home_sliders(self) -> None:
        cur_grip = self.sliders[6].get() / 1000.0
        self._set_slider_values(np.r_[HOME, cur_grip])

    def set_gripper_slider(self, mm: float) -> None:
        clamped = max(0.0, min(25.0, float(mm)))
        self.sliders[6].set(clamped)
        self.tracking[6].set(f"{clamped:.1f}")

    def jog_joint(self, idx: int, direction: int) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.position_monitor:
            if not self.active_session.axis_jog_enabled:
                return
            if idx < 6:
                self.request_real_jog(idx, int(direction), self._selected_jog_controller())
            else:
                step_mm = self._parse_step(self.gripper_step_var, min_val=0.1, max_val=25.0, unit="mm")
                if step_mm is None:
                    return
                _, message = self.active_session.request_gripper_jog(
                    int(direction), step_mm, operator_confirmed=True, auto_enable=False,
                )
                self.log_event(message)
            return
        if idx < 6:
            step = self._parse_step(self.joint_step_var, min_val=0.05, max_val=90.0, unit="°")
        else:
            step = self._parse_step(self.gripper_step_var, min_val=0.1, max_val=25.0, unit="mm")
        if step is None:
            return
        delta_unit = float(direction) * step
        low, high = self.active_session.limits[idx]
        scale = 180.0 / np.pi if idx < 6 else 1000.0
        nxt = float(np.clip(self.sliders[idx].get() + delta_unit, low * scale, high * scale))
        self.sliders[idx].set(nxt)
        self.tracking[idx].set(f"{nxt:.1f}")
        self.apply_target()

    def _set_slider_values(self, vals_rad_m: np.ndarray) -> None:
        for i, (variable, label) in enumerate(zip(self.sliders, self.tracking, strict=True)):
            val = float(vals_rad_m[i]) * (180.0 / np.pi if i < 6 else 1000.0)
            variable.set(val)
            label.set(f"{val:.1f}")

    def apply_target(self) -> None:
        values = np.array([variable.get() for variable in self.sliders], dtype=np.float64)
        values[:6] = np.deg2rad(values[:6])
        values[6] /= 1000.0
        if self.ros_session is not None:
            self.send_remote(type="target", values=values.tolist())
            return
        self.active_session.set_target(values)
        tel = self.active_session.telemetry()
        self.camera_view.play_btn.configure(text="Tạm dừng" if tel.running else "Chạy")

    def toggle_running(self) -> None:
        if self.ros_session is not None:
            self.send_remote(type="running", value=not self.active_session.telemetry().running)
            return
        cur = self.active_session.telemetry().running
        self.active_session.set_running(not cur)
        self.camera_view.play_btn.configure(text="Tạm dừng" if not cur else "Chạy")

    def reset(self) -> None:
        if self.ros_session is not None:
            self.send_remote(type="reset")
            return
        self.stop_recording()
        self.active_session.reset()
        self.live_samples.clear()
        if isinstance(self.active_session, MuJoCoSimSession):
            self.live_samples.append(self.active_session.sample())
        self.sync_sliders_to_measured()
        self.camera_view.play_btn.configure(text="Chạy")
        self.view_changed()

    def paint(self) -> None:
        self.camera_view.render_from_session(self.active_session)
        self.last_paint = time.monotonic()

    def view_changed(self, _event=None) -> None:
        selected = self.tabs.select()
        if selected == str(self.plots):
            self.plots.draw()
        elif selected == str(self.camera_view):
            self.paint()
        elif selected == str(self.hw_diag):
            self.hw_diag.update_telemetry(self.active_session.telemetry())

    def plot_samples(self, source: str):
        return self.demo_samples if source == DEMO else self.live_samples

    def run_diagnostic_action(self, action: str) -> None:
        if action == "check_iface":
            info = inspect_interfaces()
            self.log_event("Quét CAN & USB:\n" + json.dumps(info, indent=2, ensure_ascii=False))
            return
        if action == "discover_cameras":
            try:
                info = discover_devices()
                sug = info["suggested_serials"]
                self.cam_cal.apply_discovered_serials(sug["wrist_d405"], sug["overhead_d435i"])
                self.log_event("Quét RealSense D405/D435i:\n" + json.dumps(info, indent=2, ensure_ascii=False))
            except Exception as exc:
                self.log_event(f"Lỗi quét RealSense: {exc}")
            return
        if action == "rt_benchmark":
            self.log_event("Đang chạy Benchmark RT C++17 + Pinocchio (2.000 chu kỳ)...")

            def _worker():
                res = run_rt_benchmark(ticks=2000)
                HARDWARE_OUTPUT.mkdir(parents=True, exist_ok=True)
                out = HARDWARE_OUTPUT / "rt_benchmark.json"
                out.write_text(json.dumps(res, indent=2) + "\n")
                lat = res["latency_us"]
                msg = (f"Benchmark RT xong: p50={lat['p50']:.1f} µs, p99={lat['p99']:.1f} µs, "
                       f"max={lat['max']:.1f} µs (ngân sách 4000 µs) -> {out.name}")
                self.window.after(0, lambda: self.log_event(msg))

            threading.Thread(target=_worker, daemon=True).start()
            return
        if action == "passive_capture":
            out = HARDWARE_OUTPUT / f"passive-{time.strftime('%Y%m%d-%H%M%S')}.jsonl"
            self.start("hw-capture", [
                sys.executable, "-m", "b601.hw_probe", "passive-capture",
                "--duration", "10", "--out", str(out),
            ], f"Đang thu log CAN thụ động 10s -> {out.name}")
            return
        if action in ("sign_check", "shadow_replay"):
            cap = filedialog.askopenfilename(
                parent=self.window, title="Chọn tệp capture CAN (.jsonl)",
                initialdir=HARDWARE_OUTPUT if HARDWARE_OUTPUT.is_dir() else ROOT,
                filetypes=[("JSONL capture", "*.jsonl"), ("All", "*.*")],
            )
            if not cap:
                return
            subcmd = "sign-check" if action == "sign_check" else "shadow-replay"
            self.start(subcmd, [sys.executable, "-m", "b601.hw_probe", subcmd, "--capture", cap],
                       f"Đang chạy {subcmd} trên {Path(cap).name}")
            return
        if action == "capture_rgbd":
            out = HARDWARE_OUTPUT / f"camera-{time.strftime('%Y%m%d-%H%M%S')}"
            self.start("cam-capture", [
                sys.executable, "-m", "b601.hw_camera_probe", "capture-rgbd",
                "--frames", "15", "--out", str(out),
            ], f"Đang chụp gói RGB-D -> {out.name}")
            return
        if action == "pointcloud_check":
            npz = filedialog.askopenfilename(
                parent=self.window, title="Chọn tệp RGB-D (.npz)",
                initialdir=HARDWARE_OUTPUT if HARDWARE_OUTPUT.is_dir() else ROOT,
                filetypes=[("NPZ", "*.npz")],
            )
            if not npz:
                return
            try:
                res = check_pointcloud_npz(Path(npz), DEFAULT_CAMERA_CONFIG_PATH)
                self.log_event("Point Cloud 3D:\n" + json.dumps(res, indent=2, ensure_ascii=False))
            except Exception as exc:
                self.log_event(f"Lỗi Point Cloud: {exc}")
            return
        if action == "calibrate_hand_eye":
            samples = filedialog.askopenfilename(
                parent=self.window, title="Chọn tệp mẫu Hand-Eye (.json)",
                initialdir=HARDWARE_OUTPUT if HARDWARE_OUTPUT.is_dir() else ROOT,
                filetypes=[("JSON", "*.json")],
            )
            if not samples:
                return
            try:
                role = CameraRole(self.cam_cal.cal_role.get())
                res = run_calibrate_cli(Path(samples), role, DEFAULT_CAMERA_CONFIG_PATH, write_config=True)
                self.cam_cal.load_config()
                self.log_event(
                    f"Hiệu chuẩn {role.value} xong: RMSE={res['translation_rmse_mm']:.3f} mm / "
                    f"{res['rotation_rmse_deg']:.3f}° (đã lưu vào b601_rs_cameras.json)"
                )
            except Exception as exc:
                self.log_event(f"Lỗi hiệu chuẩn Tay–Mắt: {exc}")

    def csv_path(self, prefix: str) -> Path | None:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        name = filedialog.asksaveasfilename(
            parent=self.window, title="Lưu dữ liệu CSV", initialdir=OUTPUT,
            initialfile=f"{prefix}-{time.strftime('%Y%m%d-%H%M%S')}.csv",
            defaultextension=".csv", filetypes=[("CSV", "*.csv")],
        )
        return Path(name) if name else None

    def toggle_recording(self) -> None:
        if self.recording is not None:
            self.stop_recording()
            return
        path = self.csv_path("telemetry")
        if path is None:
            return
        try:
            self.recording = CsvRecording(path, include_gripper=True)
        except OSError as error:
            self.stop_recording(error)
            return
        self.record_button.configure(text="Dừng và lưu CSV")
        source = "encoder CAN" if self.active_session.telemetry().position_monitor else "50 Hz"
        self.record_status.set(f"Đang ghi · {path.name} · {source}")

    def stop_recording(self, error=None) -> None:
        recording, self.recording = self.recording, None
        if recording is not None:
            try:
                recording.close()
            except OSError as close_error:
                error = error or close_error
            self.record_status.set(f"Đã lưu {recording.rows} mẫu · {recording.path.name}")
        if error is not None:
            self.record_status.set(f"Lỗi ghi CSV · {error}")
        self.record_button.configure(text="Ghi CSV")

    def export_demo(self) -> None:
        if not self.demo_samples:
            return
        path = self.csv_path("demo")
        if path is None:
            return
        csv_file = CsvRecording(path, include_gripper=False)
        try:
            for sample in self.demo_samples:
                csv_file.append(sample)
        finally:
            csv_file.close()
        self.record_status.set(f"Đã xuất {len(self.demo_samples)} mẫu demo · {path.name}")

    def _record_samples(self, samples: list[Sample]) -> None:
        for sample in samples:
            self.live_samples.append(sample)
            while self.live_samples and sample.time - self.live_samples[0].time > 15.0:
                self.live_samples.popleft()
            if self.recording is not None:
                try:
                    self.recording.append(sample)
                except OSError as error:
                    self.stop_recording(error)

    def remote_controls(self, blocked: bool) -> None:
        state = ["disabled"] if blocked else ["!disabled"]
        for widget in (self.apply_button, self.camera_view.play_btn, self.camera_view.reset_btn, *self.scales):
            widget.state(state)

    def send_remote(self, **message) -> None:
        if self.ros_session is not None and self.ros_session.link is not None:
            try:
                self.ros_session.link.send(message)
            except OSError as error:
                self.log_event(f"Lỗi gửi lệnh đến ROS MuJoCo: {error}")

    def receive_remote(self) -> bool:
        if not isinstance(self.active_session, MuJoCoSimSession):
            return False
        changed = False
        try:
            for message in self.ros_session.receive():
                if message["type"] == "error":
                    self.job_status.set(message["text"])
                    continue
                epoch, busy = message["epoch"], message["busy"]
                first = self.remote_epoch is None
                reset = not first and epoch != self.remote_epoch
                prev_time = self.active_session.sim.data.time
                self.active_session.sim.restore(message["snapshot"])
                if reset:
                    self.stop_recording()
                    self.live_samples.clear()
                if message["sample"]:
                    self._record_samples([self.active_session.sample()])
                self.active_session.steps_since_sample = message["sample_phase"]
                if first or reset or busy != self.remote_busy:
                    self.remote_controls(busy)
                    self._set_slider_values(self.active_session.sim.target)
                self.remote_epoch, self.remote_busy = epoch, busy
                self.active_session.running = message["running"]
                self.active_session.busy = busy
                self.camera_view.play_btn.configure(text="Tạm dừng" if message["running"] else "Chạy")
                changed |= first or reset or prev_time != self.active_session.sim.data.time
            if self.ros_session.link is not None and self.ros_session.link.eof and not self.stopping:
                self.stop_job()
        except (OSError, ValueError) as error:
            self.log_event(f"Lỗi đồng bộ RViz: {error}")
            self.stop_job()
        return changed

    def update(self) -> None:
        now = time.monotonic()
        dt = now - self.last_update
        changed = False
        if self.ros_session is not None:
            changed = self.receive_remote()
        else:
            new_samples = self.active_session.step_ui(dt)
            if new_samples:
                self._record_samples(new_samples)
                changed = True
            elif isinstance(self.active_session, HardwareSession):
                changed = True

        tel = self.active_session.telemetry()
        jog_selected = tel.position_monitor and self.active_session.axis_jog_enabled
        self.top_bar.update_telemetry(tel, jog_available=self.real_jog, jog_selected=jog_selected)
        if tel.position_monitor:
            jog_controller = self._selected_jog_controller()
            held_axes, _hold_kind, held_goals = self.active_session.held_axes_info()
            any_enabled = bool(held_axes) or tel.gripper_held
            if tel.jog_blocked and not self._last_jog_blocked:
                self._hw_safety_acknowledged = False
                self.log_event(f"CẢNH BÁO KHÓA AN TOÀN: {tel.jog_message}")
            elif tel.jog_message and tel.jog_message != self._last_worker_msg and tel.jog_message != self._last_logged_text:
                self.log_event(tel.jog_message)
            self._last_jog_blocked = tel.jog_blocked
            self._last_worker_msg = tel.jog_message

            if tel.jog_blocked:
                summary_txt = "KHÓA AN TOÀN — kiểm tra E-stop & bấm Xóa khóa"
                summary_fg = "#b91c1c"
            elif any_enabled:
                parts = [f"{len(held_axes)}/6 khớp"] if held_axes else []
                if tel.gripper_held:
                    parts.append("Kẹp J7")
                summary_txt = f"Đang ENABLE: {' + '.join(parts)}"
                summary_fg = "#15803d"
            elif self.readonly_monitor:
                summary_txt = "Chế độ chỉ đọc encoder CAN"
                summary_fg = "#475569"
            else:
                summary_txt = "Tất cả động cơ: DISABLED (Chỉ đọc)"
                summary_fg = "#192e45"

            all_ready = (not self.readonly_monitor) and not tel.jog_blocked and all(
                self.active_session.axis_jog_state(i, jog_controller)[0] for i in range(6)
            )
            can_reconnect = (not self.readonly_monitor) and not any_enabled and (
                tel.jog_blocked or self.active_session._bus is None or self.active_session._bus_error is not None
            )
            budget = TorqueBudget(tel.torque_budget)
            arm_caps = budget_torque_limits(budget)
            grip_cap = budget_gripper_cap(budget, self.active_session.hw_config.gripper.max_torque_nm)
            budget_label = TORQUE_BUDGET_TO_LABEL[budget]
            if self.torque_budget_var.get() != budget_label:
                self.torque_budget_var.set(budget_label)

            real_cache = (
                summary_txt, summary_fg,
                "normal" if (all_ready and len(held_axes) < 6) else "disabled",
                "normal" if any_enabled else "disabled",
                "normal" if any_enabled else "disabled",
                "normal" if can_reconnect else "disabled",
                "normal" if held_axes else "disabled",
                "normal" if tel.gripper_held else "disabled",
                "disabled" if (self.readonly_monitor or any_enabled) else "readonly",
            )
            if self._real_ctrl_cache != real_cache:
                self._real_ctrl_cache = real_cache
                self.motor_summary_var.set(real_cache[0])
                self.motor_summary_label.configure(foreground=real_cache[1])
                self.enable_all_btn.configure(state=real_cache[2])
                self.disable_all_btn.configure(state=real_cache[3])
                self.hold_motion_btn.configure(state=real_cache[4])
                self.reconnect_btn.configure(state=real_cache[5])
                self.real_home_btn.configure(state=real_cache[6])
                self.real_open_grip_btn.configure(state=real_cache[7])
                self.real_close_grip_btn.configure(state=real_cache[7])
                self.torque_budget_box.configure(state=real_cache[8])

            for idx, (slider, text, health) in enumerate(zip(self.sliders, self.tracking, tel.joint_health, strict=True)):
                is_enabled = (idx in held_axes) if idx < 6 else tel.gripper_held
                if idx != self._dragging_row:
                    if idx < 6:
                        if idx in held_goals:
                            goal_val = float(np.rad2deg(held_goals[idx]))
                            slider.set(goal_val)
                            text.set(f"{goal_val:+.1f}°")
                        elif health.online:
                            val = float(np.rad2deg(health.q_rad))
                            slider.set(val)
                            text.set(f"{val:+.1f}°")
                        else:
                            text.set("—")
                    else:
                        if is_enabled and tel.gripper_goal_m is not None:
                            goal_mm = float(tel.gripper_goal_m * 1000.0)
                            slider.set(goal_mm)
                            text.set(f"{goal_mm:.1f}")
                        elif health.online:
                            val_mm = float(health.q_rad * 1000.0)
                            slider.set(val_mm)
                            text.set(f"{val_mm:.1f}")
                        else:
                            text.set("—")

                ready, _, reason = self.active_session.axis_jog_state(idx, jog_controller)
                btn_text = "Disable" if is_enabled else "Enable"
                btn_style = "Enabled.TButton" if is_enabled else "MotorOff.TButton"
                btn_state = "normal" if (is_enabled or (jog_selected and ready)) else "disabled"
                btn_cfg = (btn_text, btn_style, btn_state)
                if self._motor_btn_cache[idx] != btn_cfg:
                    self._motor_btn_cache[idx] = btn_cfg
                    self.motor_buttons[idx].configure(text=btn_text, style=btn_style, state=btn_state)

                desired_jog = "normal" if (jog_selected and is_enabled and ready) else "disabled"
                if self._row_jog_states[idx] != desired_jog:
                    self._row_jog_states[idx] = desired_jog
                    for button in self.row_jog_buttons[idx]:
                        button.configure(state=desired_jog)

                desired_scale = "normal" if (jog_selected and is_enabled and ready) else "disabled"
                if idx != self._dragging_row and self._row_scale_states[idx] != desired_scale:
                    self._row_scale_states[idx] = desired_scale
                    self.scales[idx].configure(state=desired_scale)

                fault_reason = tel.axis_fault_reasons[idx] if idx < len(tel.axis_fault_reasons) else ""
                if self.readonly_monitor:
                    status_txt = f"Chỉ đọc · Đo {np.rad2deg(health.q_rad):+.1f}°" if (idx < 6 and health.online) else (
                        f"Chỉ đọc · {health.q_rad * 1000.0:.1f} mm" if health.online else "OFFLINE"
                    )
                    status_fg = "#475569"
                elif is_enabled:
                    over_nom = " · VƯỢT NOMINAL" if abs(health.torque_nm) > ALL_NOMINAL_TORQUE_NM[idx] else ""
                    if fault_reason:
                        if idx < 6:
                            status_txt = (
                                f"ENABLED (GIỮ AN TOÀN) · Đo {np.rad2deg(health.q_rad):+.1f}° "
                                f"· ⚠ {fault_reason}"
                            )
                        else:
                            status_txt = (
                                f"ENABLED (GIỮ AN TOÀN) · Đo {health.q_rad * 1000.0:.1f} mm "
                                f"· ⚠ {fault_reason}"
                            )
                        status_fg = "#b91c1c"
                    else:
                        if idx < 6:
                            goal_d = float(np.rad2deg(held_goals.get(idx, health.q_rad)))
                            status_txt = (
                                f"ENABLED · Đo {np.rad2deg(health.q_rad):+.1f}° "
                                f"→ Đích {goal_d:+.1f}° · {health.torque_nm:+.2f}/{arm_caps[idx]:g} N·m · {health.temp_c:.0f}°C{over_nom}"
                            )
                        else:
                            goal_m = tel.gripper_goal_m if tel.gripper_goal_m is not None else health.q_rad
                            status_txt = (
                                f"ENABLED · Đo {health.q_rad * 1000.0:.1f} → Đích {goal_m * 1000.0:.1f} mm "
                                f"· {health.torque_nm:+.2f}/{grip_cap:g} N·m{over_nom}"
                            )
                        status_fg = "#9a3412" if over_nom else "#15803d"
                elif fault_reason:
                    status_txt = f"TỰ NGẮT: {fault_reason}"
                    status_fg = "#b91c1c"
                elif ready:
                    if idx < 6:
                        status_txt = f"DISABLED · Đo {np.rad2deg(health.q_rad):+.1f}° (bấm Enable để giữ & chạy)"
                    else:
                        status_txt = f"DISABLED · Đo {health.q_rad * 1000.0:.1f} mm (bấm Enable để chạy kẹp)"
                    status_fg = "#475569"
                else:
                    status_txt = reason
                    status_fg = "#9a3412"

                row_cfg = (status_txt, status_fg)
                if self._row_status_cache[idx] != row_cfg:
                    self._row_status_cache[idx] = row_cfg
                    self.row_status[idx].configure(text=status_txt, foreground=status_fg)

        selected = self.tabs.select()
        if selected == str(self.plots) and changed:
            if self.plots.source.get() == LIVE and now - self.last_plot >= 0.25:
                self.plots.draw()
                self.last_plot = now
        elif selected == str(self.camera_view) and (changed or now - self.last_paint >= 0.15):
            if now - self.last_paint >= 0.08:
                self.paint()
        elif selected == str(self.hw_diag) and now - self.last_diag >= 0.15:
            self.hw_diag.update_telemetry(tel)
            self.last_diag = now

        self.last_update = now
        self.poll_job()
        if self.closing and self.job is None:
            self.active_session.close()
            self.window.destroy()
        else:
            self.window.after(25, self.update)

    def start(self, kind: str, command: list[str], message: str) -> None:
        self.log_path = OUTPUT / f"{kind}-{time.time_ns()}.log"
        OUTPUT.mkdir(parents=True, exist_ok=True)
        try:
            with self.log_path.open("wb") as output:
                self.job = subprocess.Popen(command, cwd=ROOT, stdout=output,
                                            stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as error:
            self.job_status.set(f"Lỗi khởi động · {error}")
            self.log_event(f"Lỗi khởi động {kind}: {error}")
            return
        self.job_kind = kind
        self.job_status.set(message)
        self.log_event(message)
        self.demo_button.configure(state="disabled")
        self.ros_button.configure(state="disabled")
        self.stop_button.configure(state="normal")

    def demo(self) -> None:
        backend = BACKENDS[self.backend.get()]
        trajectory = TRAJECTORIES[self.trajectory.get()]
        self.demo_trace = OUTPUT / f"demo-{time.time_ns()}.npz"
        cmd = [sys.executable, "-m", "b601.demo", "--backend", backend,
               "--trajectory", trajectory, "--out", str(self.demo_trace)]
        if backend in ("adaptive", "hac-refined", "hac-optimized"):
            try:
                payload = float(self.demo_payload.get())
                cmd += ["--payload", f"{max(0.0, min(5.0, payload)):.2f}"]
            except ValueError:
                pass
        self.start("demo", cmd, f"Đang chạy demo [{backend}] ({trajectory})")

    def run_real_task(self, scenarios: str, controllers: str, perturb: bool) -> None:
        cmd = [
            sys.executable, "-m", "b601.task_runner",
            "--scenarios", scenarios,
            "--controllers", controllers,
            "--out", str(ROOT / "artifacts" / "real_tasks"),
        ]
        if not perturb:
            cmd.append("--no-perturb")
        self.start("real-tasks", cmd, f"Đang chạy kịch bản [{scenarios}] ({controllers})")

    def open_ros(self) -> None:
        if isinstance(self.active_session, HardwareSession) and self.active_session.mode == SessionMode.REAL_HARDWARE:
            tel = self.active_session.telemetry()
            if tel.held_axes or tel.gripper_held:
                messagebox.showwarning(
                    "Động cơ robot thật đang ENABLED",
                    "Hãy Disable tất cả động cơ robot thật trước khi mở MoveIt mô phỏng.",
                    parent=self.window,
                )
                return
        if not isinstance(self.active_session, MuJoCoSimSession):
            self.switch_mode(SessionMode.MUJOCO_SIM)
        if not shutil.which("docker"):
            self.job_status.set("Cần Docker để mở môi trường ROS 2 Jazzy")
            return
        image = subprocess.run(["docker", "image", "inspect", ROS_IMAGE], capture_output=True)
        if image.returncode:
            self.start("docker-build", ["docker", "build", "--quiet", "-t", ROS_IMAGE, "ros2"],
                       "Đang chuẩn bị ROS 2 Jazzy trong Docker")
            return
        if self.active_session.telemetry().controller_mode != "hac_de":
            self.active_session.set_controller("hac_de")
            self.top_bar.ctrl_var.set(CONTROLLER_TO_LABEL["hac_de"])
        self.ros_session = DesktopSession(
            dict(self.active_session.sim.snapshot(), sample_phase=self.active_session.steps_since_sample)
        )
        self.plots.source.set(LIVE)
        self.remote_controls(True)
        self.start("ros", ros_command(session=self.ros_session, controller="hac_de"),
                   "MuJoCo (HAC DE), MoveIt và RViz đang đồng bộ")
        if self.job is None:
            self.close_ros_session()

    def close_ros_session(self) -> None:
        if self.ros_session is not None:
            self.ros_session.close()
            self.ros_session = None
        self.remote_epoch = None
        self.remote_busy = False
        if isinstance(self.active_session, MuJoCoSimSession):
            self.active_session.running = False
            self.active_session.busy = False
        self.remote_controls(False)
        self.camera_view.play_btn.configure(text="Chạy")
        self.sync_sliders_to_measured()

    def poll_job(self) -> None:
        if self.job is None or self.job.poll() is None:
            return
        code, kind, stopped = self.job.returncode, self.job_kind, self.stopping
        self.job, self.job_kind, self.stopping = None, None, False
        self.ros_button.configure(state="normal")
        self.demo_button.configure(state="normal")
        self.stop_button.configure(state="disabled")
        if kind == "ros" and self.ros_session is not None:
            self.close_ros_session()
        if kind == "demo" and not stopped and self.demo_trace is not None and self.demo_trace.is_file():
            self.demo_samples = read_trace(self.demo_trace)
            if self.demo_samples:
                self.plots.select_demo()
                self.tabs.select(self.plots)
                self.plots.draw()
        if kind == "real-tasks" and not stopped:
            self.real_tasks.refresh_summary()
        if self.log_path is not None and self.log_path.is_file() and kind not in ("ros", "docker-build"):
            tail = self.log_path.read_text(encoding="utf-8", errors="replace")[-1200:].strip()
            if tail:
                self.log_event(f"[{kind} exit={code}]\n{tail}")
        if stopped:
            self.job_status.set("Đã dừng")
        elif code:
            self.job_status.set(f"{kind} kết thúc với mã lỗi {code}")
        elif kind == "docker-build" and not self.closing:
            self.open_ros()
        else:
            self.job_status.set(f"Hoàn tất {kind}")

    def stop_job(self) -> None:
        if self.job is None or self.job.poll() is not None or self.stopping:
            return
        self.stopping = True
        self.stop_button.configure(state="disabled")
        try:
            os.killpg(self.job.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

    def show_log(self) -> None:
        if self.log_path is None or not self.log_path.is_file():
            self.log_event("Chưa có tệp log tiến trình nền")
            return
        log_window = tk.Toplevel(self.window)
        log_window.title(self.log_path.name)
        field = tk.Text(log_window, width=105, height=27, font=("DejaVu Sans Mono", 10), wrap="word")
        field.pack(fill="both", expand=True, padx=12, pady=12)
        field.insert("end", self.log_path.read_text(encoding="utf-8", errors="replace")[-24000:])
        field.configure(state="disabled")

    def close(self, force: bool = False) -> None:
        if (
            not force
            and isinstance(self.active_session, HardwareSession)
            and self.active_session.mode == SessionMode.REAL_HARDWARE
        ):
            tel = self.active_session.telemetry()
            if tel.held_axes or tel.gripper_held:
                confirmed = messagebox.askyesno(
                    "Cảnh báo động cơ đang ENABLED",
                    "Có động cơ robot thật đang giữ lực (ENABLED).\n"
                    "Đóng cửa sổ sẽ gửi lệnh STOP và ngắt lực tất cả động cơ.\n\n"
                    "Hãy đỡ tay máy trước khi xác nhận. Bạn có chắc muốn thoát?",
                    parent=self.window,
                )
                if not confirmed:
                    return
        self.closing = True
        self.stop_recording()
        try:
            self.active_session.soft_stop()
        except Exception:
            pass
        self.stop_job()
        if self.job is None:
            self.active_session.close()
            self.window.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--monitor-real", action="store_true", help="mirror live CAN encoder positions without motion")
    modes.add_argument("--real-jog", action="store_true", help="open the supported bench joint jog controls")
    args = parser.parse_args()
    window = tk.Tk()
    mode = SessionMode.REAL_HARDWARE if args.monitor_real or args.real_jog else SessionMode.MUJOCO_SIM
    Desktop(window, initial_mode=mode, monitor_real=args.monitor_real, real_jog=args.real_jog)
    window.mainloop()


if __name__ == "__main__":
    main()
