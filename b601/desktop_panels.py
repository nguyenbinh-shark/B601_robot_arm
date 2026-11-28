"""Modular Tkinter UI panels for B601-RS Control Studio."""

from dataclasses import replace
import json
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, ttk

import numpy as np
from PIL import Image, ImageDraw, ImageTk

from .app_session import SessionMode, SessionTelemetry
from .camera_config import (
    DEFAULT_CAMERA_CONFIG_PATH,
    CameraRole,
    load_camera_config,
    save_camera_config,
)
from .hw_config import DEFAULT_CONFIG_PATH, BringupProfile, load_hw_config, save_hw_config
from .model import JOINTS

MODE_LABELS = {
    "Mô phỏng MuJoCo": SessionMode.MUJOCO_SIM,
    "Giả lập Phần cứng (Loopback)": SessionMode.HW_LOOPBACK,
    "Robot Thật (CANable)": SessionMode.REAL_HARDWARE,
}
MODE_TO_LABEL = {v: k for k, v in MODE_LABELS.items()}

CONTROLLER_LABELS = {
    "Servo vị trí": "position",
    "HAC DE C++17": "hac_de",
}
CONTROLLER_TO_LABEL = {v: k for k, v in CONTROLLER_LABELS.items()}

PROFILE_LABELS = {
    "Chỉ đọc (Passive)": BringupProfile.PASSIVE_ONLY,
    "Thử 1 trục": BringupProfile.BENCH_SINGLE_AXIS,
    "Giữ bù trọng lực": BringupProfile.GRAVITY_HOLD,
    "HAC năng lượng thấp": BringupProfile.LOW_ENERGY_HAC,
}
PROFILE_TO_LABEL = {v: k for k, v in PROFILE_LABELS.items()}

CAMERA_LAYOUTS = ("Xem ghép 2×2", "Toàn cảnh 3D", "Trên cao D435i", "Cổ tay D405")


class TopModeBar(ttk.Frame):
    """Header toolbar with mode, controller, safety profile, soft-stop, and telemetry badges."""

    def __init__(self, parent, *, on_mode, on_controller, on_profile, on_soft_stop, on_toggle_log):
        super().__init__(parent, padding=(0, 0, 0, 8))
        row1 = ttk.Frame(self)
        row1.pack(fill="x")

        ttk.Label(row1, text="B601-RS Control Studio", style="Title.TLabel").pack(side="left", padx=(0, 14))

        ttk.Label(row1, text="Chế độ:").pack(side="left", padx=(0, 4))
        self.mode_var = tk.StringVar(value=MODE_TO_LABEL[SessionMode.MUJOCO_SIM])
        self.mode_box = ttk.Combobox(row1, textvariable=self.mode_var, values=tuple(MODE_LABELS),
                                     state="readonly", width=25)
        self.mode_box.pack(side="left", padx=(0, 10))
        self.mode_box.bind("<<ComboboxSelected>>", lambda _e: on_mode(MODE_LABELS[self.mode_var.get()]))

        ttk.Label(row1, text="Điều khiển:").pack(side="left", padx=(0, 4))
        self.ctrl_var = tk.StringVar(value=CONTROLLER_TO_LABEL["position"])
        self.ctrl_box = ttk.Combobox(row1, textvariable=self.ctrl_var, values=tuple(CONTROLLER_LABELS),
                                     state="readonly", width=14)
        self.ctrl_box.pack(side="left", padx=(0, 10))
        self.ctrl_box.bind("<<ComboboxSelected>>", lambda _e: on_controller(CONTROLLER_LABELS[self.ctrl_var.get()]))

        ttk.Label(row1, text="An toàn HW:").pack(side="left", padx=(0, 4))
        self.profile_var = tk.StringVar(value=PROFILE_TO_LABEL[BringupProfile.PASSIVE_ONLY])
        self.profile_box = ttk.Combobox(row1, textvariable=self.profile_var, values=tuple(PROFILE_LABELS),
                                        state="readonly", width=18)
        self.profile_box.pack(side="left", padx=(0, 12))
        self.profile_box.bind("<<ComboboxSelected>>", lambda _e: on_profile(PROFILE_LABELS[self.profile_var.get()]))

        self.soft_stop_btn = ttk.Button(row1, text="DỪNG GIẢM CHẤN", style="Danger.TButton", command=on_soft_stop)
        self.soft_stop_btn.pack(side="right")

        row2 = ttk.Frame(self)
        row2.pack(fill="x", pady=(6, 0))
        self.status_var = tk.StringVar(value="Sẵn sàng")
        ttk.Label(row2, textvariable=self.status_var).pack(side="left")

        self.show_log_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(row2, text="Hiện Nhật ký", variable=self.show_log_var,
                        command=lambda: on_toggle_log(self.show_log_var.get())).pack(side="right", padx=(10, 0))

        self.badge_var = tk.StringVar(value="RT p99: -- µs · Tải: 0.00 kg · CAN: 0% · Nhiệt: -- °C")
        ttk.Label(row2, textvariable=self.badge_var, style="Badge.TLabel").pack(side="right")

    def update_telemetry(self, tel: SessionTelemetry) -> None:
        self.status_var.set(tel.status_text)
        tx_tag = "TX BẬT" if tel.can_tx_enabled else "CHỈ ĐỌC"
        self.badge_var.set(
            f"{tx_tag} · RT p99: {tel.loop_p99_us:.0f} µs · Tải: {tel.estimated_payload_kg:.2f} kg · "
            f"CAN: {tel.bus_load_pct:.1f}% · Nhiệt: {tel.max_temp_c:.1f} °C"
        )
        self.profile_var.set(PROFILE_TO_LABEL[tel.safety_profile])
        self.profile_box.configure(state="disabled" if tel.mode == SessionMode.MUJOCO_SIM else "readonly")


class MultiCameraView(ttk.Frame):
    """Resizable 2x2 or single-camera RGB / Depth canvas."""

    def __init__(self, parent, *, on_toggle_play, on_reset, on_layout_changed):
        super().__init__(parent, padding=6)
        self.layout_var = tk.StringVar(value=CAMERA_LAYOUTS[0])
        self.depth_var = tk.BooleanVar(value=False)
        self.preview: Image.Image | None = None
        self.photo = None

        self.canvas = tk.Canvas(self, width=1, height=1, highlightthickness=0, background="#1c2a38")
        self.image_id = self.canvas.create_image(0, 0)
        self.canvas.bind("<Configure>", self.resize_preview)
        self.canvas.pack(fill="both", expand=True)

        bar = ttk.Frame(self)
        bar.pack(fill="x", pady=(8, 0))
        self.play_btn = ttk.Button(bar, text="Chạy", style="Primary.TButton", command=on_toggle_play)
        self.play_btn.pack(side="left", padx=(0, 8))
        self.reset_btn = ttk.Button(bar, text="Đặt lại", command=on_reset)
        self.reset_btn.pack(side="left", padx=(0, 12))

        layout_box = ttk.Combobox(bar, textvariable=self.layout_var, values=CAMERA_LAYOUTS,
                                  width=16, state="readonly")
        layout_box.pack(side="left", padx=(0, 10))
        layout_box.bind("<<ComboboxSelected>>", lambda _e: on_layout_changed())

        ttk.Checkbutton(bar, text="Hiển thị Depth", variable=self.depth_var,
                        command=on_layout_changed).pack(side="left")

    @staticmethod
    def _stamp_tile(img: Image.Image, title: str) -> Image.Image:
        out = img.copy()
        draw = ImageDraw.Draw(out)
        draw.rectangle([(0, 0), (min(220, out.width), 22)], fill=(15, 23, 42))
        draw.text((8, 4), title, fill=(241, 245, 249))
        return out

    def render_from_session(self, session) -> None:
        layout = self.layout_var.get()
        show_depth = self.depth_var.get()
        if layout == CAMERA_LAYOUTS[0]:
            tw, th = 320, 240
            tiles = [
                ("Toàn cảnh 3D (Twin)", session.render_view("overview_3d", depth=False)),
                ("Cổ tay D405 (RGB)", session.render_view("wrist", depth=False)),
                ("Trên cao D435i (RGB)", session.render_view("overhead", depth=False)),
                ("Cổ tay D405 (Depth)", session.render_view("wrist", depth=True)),
            ]
            grid = Image.new("RGB", (tw * 2 + 4, th * 2 + 4), color=(20, 30, 42))
            positions = ((0, 0), (tw + 4, 0), (0, th + 4), (tw + 4, th + 4))
            for (title, arr), pos in zip(tiles, positions, strict=True):
                tile_img = Image.fromarray(arr).resize((tw, th), Image.Resampling.BILINEAR)
                grid.paste(self._stamp_tile(tile_img, title), pos)
            self.preview = grid
        else:
            key = {CAMERA_LAYOUTS[1]: "overview_3d", CAMERA_LAYOUTS[2]: "overhead", CAMERA_LAYOUTS[3]: "wrist"}[layout]
            arr = session.render_view(key, depth=show_depth and key != "overview_3d")
            self.preview = Image.fromarray(arr)
        self.resize_preview()

    def resize_preview(self, _event=None) -> None:
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if self.preview is None or min(width, height) < 2:
            return
        ratio = min(width / self.preview.width, height / self.preview.height)
        size = (max(1, round(self.preview.width * ratio)), max(1, round(self.preview.height * ratio)))
        self.photo = ImageTk.PhotoImage(self.preview.resize(size, Image.Resampling.BILINEAR), master=self.canvas)
        self.canvas.itemconfigure(self.image_id, image=self.photo)
        self.canvas.coords(self.image_id, width / 2, height / 2)


class HardwareDiagnosticsTab(ttk.Frame):
    """Live 7-axis CAN health table + 1-click hardware probes + sign/zero config editor."""

    def __init__(self, parent, *, on_action, on_config_saved):
        super().__init__(parent, padding=8)
        self.on_config_saved = on_config_saved

        toolbar = ttk.Frame(self)
        toolbar.pack(fill="x", pady=(0, 8))
        for label, key in (
            ("Quét CAN & USB", "check_iface"),
            ("Thu log thụ động (10s)", "passive_capture"),
            ("Kiểm tra dấu", "sign_check"),
            ("Shadow Replay...", "shadow_replay"),
            ("Benchmark RT", "rt_benchmark"),
        ):
            ttk.Button(toolbar, text=label, command=lambda k=key: on_action(k)).pack(side="left", padx=(0, 6))

        cols = ("joint", "id", "verified", "online", "q_deg", "dq_deg", "tau", "shadow", "temp", "faults")
        self.tree = ttk.Treeview(self, columns=cols, show="headings", height=8)
        headers = (
            ("joint", "Khớp", 68),
            ("id", "ID", 36),
            ("verified", "Xác minh", 68),
            ("online", "Trạng thái", 76),
            ("q_deg", "Góc (°)", 68),
            ("dq_deg", "Tốc độ (°/s)", 80),
            ("tau", "Mômen", 64),
            ("shadow", "Shadow", 64),
            ("temp", "Nhiệt (°C)", 70),
            ("faults", "Cờ lỗi", 120),
        )
        for key, title, width in headers:
            self.tree.heading(key, text=title)
            self.tree.column(key, width=width, anchor="center")
        self.tree.tag_configure("ok", background="#eef8f2")
        self.tree.tag_configure("warn", background="#fef3c7")
        self.tree.tag_configure("fault", background="#fee2e2")
        self.tree.pack(fill="both", expand=True)

        editor = ttk.LabelFrame(self, text="Chỉnh nhanh cấu hình CAN / Dấu / Zero (b601_rs_bringup.json)", padding=8)
        editor.pack(fill="x", pady=(8, 0))
        self.edit_joint = tk.StringVar(value=JOINTS[0])
        self.edit_sign = tk.IntVar(value=1)
        self.edit_zero = tk.StringVar(value="0.0")
        self.edit_verified = tk.BooleanVar(value=False)
        self.gripper_enabled_var = tk.BooleanVar(value=True)

        box = ttk.Combobox(editor, textvariable=self.edit_joint, values=JOINTS, state="readonly", width=8)
        box.pack(side="left", padx=(0, 8))
        box.bind("<<ComboboxSelected>>", lambda _e: self.load_selected_joint())
        ttk.Label(editor, text="Sign:").pack(side="left")
        ttk.Combobox(editor, textvariable=self.edit_sign, values=(-1, 1), state="readonly", width=4).pack(
            side="left", padx=(4, 8))
        ttk.Label(editor, text="Zero (rad):").pack(side="left")
        ttk.Entry(editor, textvariable=self.edit_zero, width=8).pack(side="left", padx=(4, 8))
        ttk.Checkbutton(editor, text="Đã xác minh", variable=self.edit_verified).pack(side="left", padx=(0, 10))
        ttk.Checkbutton(editor, text="Có kẹp ID 7", variable=self.gripper_enabled_var).pack(side="left", padx=(0, 10))
        ttk.Button(editor, text="Lưu cấu hình", style="Primary.TButton", command=self.save_joint).pack(side="right")
        self.load_selected_joint()

    def load_selected_joint(self) -> None:
        cfg = load_hw_config(DEFAULT_CONFIG_PATH)
        self.gripper_enabled_var.set(cfg.gripper_enabled)
        name = self.edit_joint.get()
        j = next(item for item in cfg.joints if item.name == name)
        self.edit_sign.set(j.sign)
        self.edit_zero.set(f"{j.zero_offset_rad:.5f}")
        self.edit_verified.set(j.verified)

    def save_joint(self) -> None:
        cfg = load_hw_config(DEFAULT_CONFIG_PATH)
        name = self.edit_joint.get()
        zero_val = float(self.edit_zero.get())
        sign_val = int(self.edit_sign.get())
        verified_val = bool(self.edit_verified.get())
        new_joints = tuple(
            replace(j, sign=sign_val, zero_offset_rad=zero_val, verified=verified_val) if j.name == name else j
            for j in cfg.joints
        )
        updated = replace(cfg, joints=new_joints, gripper_enabled=bool(self.gripper_enabled_var.get()))
        save_hw_config(updated, DEFAULT_CONFIG_PATH)
        self.on_config_saved(f"Đã lưu cấu hình {name}: sign={sign_val}, zero={zero_val:.4f}, verified={verified_val}")

    def update_telemetry(self, tel: SessionTelemetry) -> None:
        existing = self.tree.get_children()
        for idx, jh in enumerate(tel.joint_health):
            val_pos = f"{np.rad2deg(jh.q_rad):.1f}°" if idx < 6 else f"{jh.q_rad * 1000.0:.1f} mm"
            val_vel = f"{np.rad2deg(jh.dq_rad_s):.1f}" if idx < 6 else f"{jh.dq_rad_s * 1000.0:.1f}"
            row = (
                jh.name,
                jh.can_id,
                "OK" if jh.verified else "Chưa",
                jh.mode if jh.online else "OFFLINE",
                val_pos,
                val_vel,
                f"{jh.torque_nm:.2f}",
                f"{jh.shadow_torque_nm:.2f}",
                f"{jh.temp_c:.1f}",
                ", ".join(jh.faults) if jh.faults else "-",
            )
            tag = "fault" if jh.faults or jh.temp_c >= 60.0 else ("warn" if not jh.online or not jh.verified else "ok")
            if idx < len(existing):
                self.tree.item(existing[idx], values=row, tags=(tag,))
            else:
                self.tree.insert("", "end", values=row, tags=(tag,))


class CameraCalibrationTab(ttk.Frame):
    """Dual RealSense (D405 + D435i) serial configuration, RGB-D smoke capture, and Hand-Eye."""

    def __init__(self, parent, *, on_action, on_log):
        super().__init__(parent, padding=8)
        self.on_log = on_log

        actions = ttk.Frame(self)
        actions.pack(fill="x", pady=(0, 10))
        for label, key in (
            ("Quét D405 / D435i", "discover_cameras"),
            ("Chụp gói RGB-D", "capture_rgbd"),
            ("Kiểm tra Point Cloud...", "pointcloud_check"),
            ("Hiệu chuẩn Tay–Mắt...", "calibrate_hand_eye"),
        ):
            ttk.Button(actions, text=label, command=lambda k=key: on_action(k)).pack(side="left", padx=(0, 6))

        form = ttk.LabelFrame(self, text="Cấu hình 2 camera RealSense (configs/b601_rs_cameras.json)", padding=10)
        form.pack(fill="x")
        form.columnconfigure(1, weight=1)
        form.columnconfigure(3, weight=1)

        self.wrist_serial = tk.StringVar()
        self.overhead_serial = tk.StringVar()
        self.wrist_range = tk.StringVar()
        self.overhead_range = tk.StringVar()
        self.ext_status = tk.StringVar()

        ttk.Label(form, text="Serial D405 (cổ tay):").grid(row=0, column=0, sticky="w", pady=3)
        ttk.Entry(form, textvariable=self.wrist_serial).grid(row=0, column=1, sticky="ew", padx=(6, 14), pady=3)
        ttk.Label(form, text="Dải depth (m):").grid(row=0, column=2, sticky="w", pady=3)
        ttk.Entry(form, textvariable=self.wrist_range, width=12).grid(row=0, column=3, sticky="w", padx=6, pady=3)

        ttk.Label(form, text="Serial D435i (toàn cảnh):").grid(row=1, column=0, sticky="w", pady=3)
        ttk.Entry(form, textvariable=self.overhead_serial).grid(row=1, column=1, sticky="ew", padx=(6, 14), pady=3)
        ttk.Label(form, text="Dải depth (m):").grid(row=1, column=2, sticky="w", pady=3)
        ttk.Entry(form, textvariable=self.overhead_range, width=12).grid(row=1, column=3, sticky="w", padx=6, pady=3)

        ttk.Label(form, textvariable=self.ext_status).grid(row=2, column=0, columnspan=3, sticky="w", pady=(8, 0))
        ttk.Button(form, text="Lưu cấu hình Camera", style="Primary.TButton", command=self.save_config).grid(
            row=2, column=3, sticky="e", pady=(8, 0))

        self.cal_role = tk.StringVar(value=CameraRole.WRIST.value)
        cal_bar = ttk.Frame(self)
        cal_bar.pack(fill="x", pady=(10, 0))
        ttk.Label(cal_bar, text="Vai trò khi hiệu chuẩn Tay–Mắt:").pack(side="left")
        ttk.Combobox(cal_bar, textvariable=self.cal_role,
                     values=(CameraRole.WRIST.value, CameraRole.OVERHEAD.value),
                     state="readonly", width=18).pack(side="left", padx=8)
        self.load_config()

    def load_config(self) -> None:
        cfg = load_camera_config(DEFAULT_CAMERA_CONFIG_PATH)
        self.wrist_serial.set(cfg.wrist.serial)
        self.overhead_serial.set(cfg.overhead.serial)
        self.wrist_range.set(f"{cfg.wrist.depth_min_m},{cfg.wrist.depth_max_m}")
        self.overhead_range.set(f"{cfg.overhead.depth_min_m},{cfg.overhead.depth_max_m}")
        w_ok = "Đã hiệu chuẩn" if cfg.wrist.extrinsics.verified else "Chưa hiệu chuẩn"
        o_ok = "Đã hiệu chuẩn" if cfg.overhead.extrinsics.verified else "Chưa hiệu chuẩn"
        self.ext_status.set(f"Extrinsics · D405 (gripper_end): {w_ok} | D435i (base_link): {o_ok}")

    def apply_discovered_serials(self, wrist_serial: str, overhead_serial: str) -> None:
        if wrist_serial:
            self.wrist_serial.set(wrist_serial)
        if overhead_serial:
            self.overhead_serial.set(overhead_serial)

    def save_config(self) -> None:
        try:
            w_min, w_max = (float(x.strip()) for x in self.wrist_range.get().split(","))
            o_min, o_max = (float(x.strip()) for x in self.overhead_range.get().split(","))
            cfg = load_camera_config(DEFAULT_CAMERA_CONFIG_PATH)
            updated = replace(
                cfg,
                wrist=replace(cfg.wrist, serial=self.wrist_serial.get().strip(), depth_min_m=w_min, depth_max_m=w_max),
                overhead=replace(cfg.overhead, serial=self.overhead_serial.get().strip(), depth_min_m=o_min, depth_max_m=o_max),
            )
            save_camera_config(updated, DEFAULT_CAMERA_CONFIG_PATH)
            self.load_config()
            self.on_log("Đã lưu cấu hình 2 camera RealSense vào configs/b601_rs_cameras.json")
        except Exception as exc:
            self.on_log(f"Lỗi lưu cấu hình Camera: {exc}")


class LogDrawer(ttk.Frame):
    """Collapsible inline console for debug logs and JSON probe outputs."""

    def __init__(self, parent):
        super().__init__(parent, padding=(0, 6, 0, 0))
        header = ttk.Frame(self)
        header.pack(fill="x")
        ttk.Label(header, text="Nhật ký & Debug trực tiếp", style="Section.TLabel").pack(side="left")
        ttk.Button(header, text="Xóa", command=self.clear).pack(side="right")

        self.text = tk.Text(self, height=6, font=("DejaVu Sans Mono", 9), background="#0f172a",
                            foreground="#e2e8f0", insertbackground="#e2e8f0", wrap="word", state="disabled")
        self.text.pack(fill="both", expand=True, pady=(4, 0))

    def append(self, message: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.text.configure(state="normal")
        self.text.insert("end", f"[{stamp}] {message}\n")
        self.text.see("end")
        self.text.configure(state="disabled")

    def clear(self) -> None:
        self.text.configure(state="normal")
        self.text.delete("1.0", "end")
        self.text.configure(state="disabled")
