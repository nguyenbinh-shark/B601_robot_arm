"""B601-RS Control Studio: unified MuJoCo, Loopback CAN, and Real Hardware GUI."""

from collections import deque
import json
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
from .camera_config import DEFAULT_CAMERA_CONFIG_PATH, CameraRole
from .desktop_panels import (
    CONTROLLER_TO_LABEL,
    MODE_TO_LABEL,
    PROFILE_TO_LABEL,
    CameraCalibrationTab,
    HardwareDiagnosticsTab,
    LogDrawer,
    MultiCameraView,
    RealTasksTab,
    TopModeBar,
)
from .desktop_plots import DEMO, LIVE, JointPlots
from .hw_camera_probe import check_pointcloud_npz, discover_devices, run_calibrate_cli
from .hw_config import DEFAULT_CONFIG_PATH, BringupProfile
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


def ros_command(with_rviz=True, session=None):
    command = [
        "docker", "run", "--rm", "--init", "--network", "none",
        "--name", SHARED_ROS_CONTAINER if session is not None else "b601-mujoco-ros",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "--env", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
        "--env", "ROS_LOG_DIR=/tmp/b601-ros-logs",
        "--env", "PYTHONDONTWRITEBYTECODE=1",
    ]
    for directory in ("b601", "models", "ros2"):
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
    def __init__(self, window, initial_mode: SessionMode = SessionMode.MUJOCO_SIM):
        self.window = window
        window.title("B601-RS Control Studio · Mô phỏng & Robot thật")
        window.geometry("1260x820")
        window.minsize(920, 620)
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
        style.configure("TButton", padding=(8, 5), font=("DejaVu Sans", 9))
        style.configure("Primary.TButton", background="#145a78", foreground="white")
        style.map("Primary.TButton", background=[("active", "#1b7591"), ("disabled", "#8498a6")],
                  foreground=[("disabled", "#e0e7eb")])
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
        self.job_status = tk.StringVar(value="Sẵn sàng")
        self.record_status = tk.StringVar(value="CSV · Phiên đang chọn")

        view = ttk.Frame(window, padding=(14, 10))
        view.pack(fill="both", expand=True)
        view.columnconfigure(0, weight=4, minsize=500)
        view.columnconfigure(1, weight=1, minsize=310)
        view.rowconfigure(1, weight=1)

        self.top_bar = TopModeBar(
            view,
            on_mode=self.switch_mode,
            on_controller=self.switch_controller,
            on_profile=self.switch_profile,
            on_soft_stop=self.soft_stop,
            on_toggle_log=self.toggle_log_drawer,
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

        # Right control dock
        right = ttk.Notebook(view)
        right.grid(row=1, column=1, sticky="nsew")

        panel = ttk.Frame(right, padding=10)
        right.add(panel, text="Điều khiển khớp")
        panel.columnconfigure(1, weight=1)
        ttk.Label(panel, text="Điểm đặt khớp & Nhích an toàn", style="Section.TLabel").grid(
            row=0, columnspan=5, sticky="w")
        ttk.Label(panel, text="Góc (°) và hành trình mỗi ngón kẹp (mm)").grid(
            row=1, columnspan=5, sticky="w", pady=(0, 6))

        for i, (low, high) in enumerate(self.active_session.limits):
            scale = 180.0 / np.pi if i < 6 else 1000.0
            variable = tk.DoubleVar(value=0.0)
            text = tk.StringVar(value="0.0")
            self.sliders.append(variable)
            self.tracking.append(text)
            ttk.Label(panel, text=f"J{i + 1}" if i < 6 else "Kẹp").grid(row=i + 2, column=0, sticky="w")
            slider = ttk.Scale(panel, from_=low * scale, to=high * scale, variable=variable,
                               command=lambda value, label=text: label.set(f"{float(value):.1f}"))
            slider.grid(row=i + 2, column=1, sticky="ew", padx=6, pady=3)
            self.scales.append(slider)
            ttk.Label(panel, width=6, textvariable=text).grid(row=i + 2, column=2, sticky="e")
            step_amt = 1.0 if i < 6 else 2.0
            ttk.Button(panel, text="-", width=2, command=lambda idx=i, d=-step_amt: self.jog_joint(idx, d)).grid(
                row=i + 2, column=3, padx=(4, 1))
            ttk.Button(panel, text="+", width=2, command=lambda idx=i, d=step_amt: self.jog_joint(idx, d)).grid(
                row=i + 2, column=4, padx=(1, 0))

        action_row = ttk.Frame(panel)
        action_row.grid(row=9, columnspan=5, sticky="ew", pady=(10, 4))
        self.apply_button = ttk.Button(action_row, text="Áp dụng điểm đặt", style="Primary.TButton",
                                       command=self.apply_target)
        self.apply_button.pack(side="left", padx=(0, 6))
        ttk.Button(action_row, text="Đồng bộ = Góc đo", command=self.sync_sliders_to_measured).pack(side="left")

        preset_row = ttk.Frame(panel)
        preset_row.grid(row=10, columnspan=5, sticky="ew", pady=(4, 0))
        ttk.Button(preset_row, text="Về tư thế HOME", command=self.set_home_sliders).pack(side="left", padx=(0, 6))
        ttk.Button(preset_row, text="Mở kẹp 25 mm", command=lambda: self.set_gripper_slider(25.0)).pack(
            side="left", padx=(0, 6))
        ttk.Button(preset_row, text="Khép kẹp 3 mm", command=lambda: self.set_gripper_slider(3.0)).pack(side="left")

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
        self.ros_button = ttk.Button(jobs, text="Mở MoveIt + RViz", style="Primary.TButton", command=self.open_ros)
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

        self.log_event("Khởi động B601-RS Control Studio · mặc định Mô phỏng MuJoCo")
        if initial_mode != SessionMode.MUJOCO_SIM:
            self.switch_mode(initial_mode)
        else:
            self.reset()
        self.update()

    def log_event(self, text: str) -> None:
        self.log_drawer.append(text)

    def toggle_log_drawer(self, visible: bool) -> None:
        if visible:
            self.log_drawer.grid()
        else:
            self.log_drawer.grid_remove()

    def switch_mode(self, mode: SessionMode) -> None:
        if mode == self.active_session.mode:
            return
        if self.ros_session is not None:
            self.stop_job()
        self.stop_recording()
        prev_ctrl = self.active_session.telemetry().controller_mode
        try:
            self.active_session.soft_stop()
        except Exception:
            pass
        self.active_session.close()

        if mode == SessionMode.MUJOCO_SIM:
            self.active_session = MuJoCoSimSession(controller_mode=prev_ctrl)
        else:
            self.active_session = HardwareSession(
                mode=mode,
                hw_config_path=DEFAULT_CONFIG_PATH,
                cam_config_path=DEFAULT_CAMERA_CONFIG_PATH,
                controller_mode=prev_ctrl,
            )
        self.live_samples.clear()
        self.top_bar.mode_var.set(MODE_TO_LABEL[mode])
        self.top_bar.ctrl_var.set(CONTROLLER_TO_LABEL[self.active_session.telemetry().controller_mode])
        self.sync_sliders_to_measured()
        self.paint()
        self.log_event(f"Đã chuyển sang chế độ: {MODE_TO_LABEL[mode]} (an toàn mặc định: Passive nếu là phần cứng)")

    def switch_controller(self, ctrl_mode: str) -> None:
        self.active_session.set_controller(ctrl_mode)
        self.log_event(f"Đã chuyển bộ điều khiển sang: {CONTROLLER_TO_LABEL[ctrl_mode]}")

    def switch_profile(self, profile: BringupProfile) -> None:
        if not isinstance(self.active_session, HardwareSession):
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

    def on_hw_config_saved(self, msg: str) -> None:
        if isinstance(self.active_session, HardwareSession):
            self.active_session.reload_hw_config()
        self.log_event(msg)

    def soft_stop(self) -> None:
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

    def jog_joint(self, idx: int, delta_unit: float) -> None:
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
        self.record_status.set(f"Đang ghi · {path.name} · 50 Hz")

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
        self.top_bar.update_telemetry(tel)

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
        self.ros_session = DesktopSession(
            dict(self.active_session.sim.snapshot(), sample_phase=self.active_session.steps_since_sample)
        )
        self.plots.source.set(LIVE)
        self.remote_controls(True)
        self.start("ros", ros_command(session=self.ros_session), "MuJoCo, MoveIt và RViz đang đồng bộ")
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

    def close(self) -> None:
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
    window = tk.Tk()
    Desktop(window)
    window.mainloop()


if __name__ == "__main__":
    main()
