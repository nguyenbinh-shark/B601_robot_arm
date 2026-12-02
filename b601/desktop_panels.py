"""Modular Tkinter UI panels for B601-RS Control Studio."""

from dataclasses import replace
import json
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from PIL import Image, ImageDraw, ImageTk

from .app_session import SessionMode, SessionTelemetry
from .axis_jog import HOLD_STEP_MAX_DEG, MAX_STEP_DEG, MIN_STEP_DEG, JogController
from .camera_config import (
    DEFAULT_CAMERA_CONFIG_PATH,
    CameraRole,
    load_camera_config,
    save_camera_config,
)
from .hw_config import (
    ALL_NOMINAL_TORQUE_NM,
    ALL_PEAK_TORQUE_NM,
    DEFAULT_CONFIG_PATH,
    GRIPPER_PEAK_TORQUE_NM,
    BringupProfile,
    TorqueBudget,
    load_hw_config,
    save_hw_config,
)
from .model import JOINTS, ROOT

MODE_LABELS = {
    "Mô phỏng MuJoCo": SessionMode.MUJOCO_SIM,
    "Giả lập Phần cứng (Loopback)": SessionMode.HW_LOOPBACK,
    "Robot thật (SocketCAN)": SessionMode.REAL_HARDWARE,
}
MODE_TO_LABEL = {v: k for k, v in MODE_LABELS.items()}

CONTROLLER_LABELS = {
    "Servo vị trí (CSP)": "position",
    "HAC DE (mô-men)": "hac_de",
}
CONTROLLER_TO_LABEL = {v: k for k, v in CONTROLLER_LABELS.items()}

PROFILE_LABELS = {
    "Chỉ đọc (Passive)": BringupProfile.PASSIVE_ONLY,
    "Thử 1 trục": BringupProfile.BENCH_SINGLE_AXIS,
    "Giữ bù trọng lực": BringupProfile.GRAVITY_HOLD,
    "HAC năng lượng thấp": BringupProfile.LOW_ENERGY_HAC,
}
PROFILE_TO_LABEL = {v: k for k, v in PROFILE_LABELS.items()}

TORQUE_BUDGET_LABELS = {
    "Nominal (11 / 5 N·m)": TorqueBudget.NOMINAL,
    "Peak tối đa (36 / 14 N·m)": TorqueBudget.PEAK,
}
TORQUE_BUDGET_TO_LABEL = {v: k for k, v in TORQUE_BUDGET_LABELS.items()}

CAMERA_LAYOUTS = ("Xem ghép 2×2", "Toàn cảnh 3D", "Trên cao D435i", "Cổ tay D405")


class TopModeBar(ttk.Frame):
    """Header toolbar with mode, controller, safety profile, motor STOP/Hold, and telemetry badges."""

    def __init__(self, parent, *, on_mode, on_controller, on_profile, on_soft_stop, on_toggle_log, on_hold=None):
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

        self.soft_stop_btn = ttk.Button(row1, text="DỪNG GIẢM CHẤN", style="Danger.TButton", command=on_soft_stop)
        self.soft_stop_btn.pack(side="right")
        self.hold_btn = ttk.Button(
            row1,
            text="Dừng chuyển động (Esc)",
            command=on_hold if on_hold is not None else on_soft_stop,
            state="disabled",
        )

        controls = ttk.Frame(self)
        controls.pack(fill="x", pady=(4, 0))
        ttk.Label(controls, text="Bộ điều khiển:").pack(side="left", padx=(0, 4))
        self.ctrl_var = tk.StringVar(value=CONTROLLER_TO_LABEL["position"])
        self.ctrl_box = ttk.Combobox(controls, textvariable=self.ctrl_var, values=tuple(CONTROLLER_LABELS),
                                     state="readonly", width=18)
        self.ctrl_box.pack(side="left", padx=(0, 8))
        self.ctrl_box.bind("<<ComboboxSelected>>", lambda _e: on_controller(CONTROLLER_LABELS[self.ctrl_var.get()]))

        self.ctrl_note = ttk.Label(controls, text="", foreground="#9a3412", font=("DejaVu Sans", 8))
        self.ctrl_note.pack(side="left", padx=(0, 8))

        self.profile_label = ttk.Label(controls, text="An toàn HW:")
        self.profile_var = tk.StringVar(value=PROFILE_TO_LABEL[BringupProfile.PASSIVE_ONLY])
        self.profile_box = ttk.Combobox(controls, textvariable=self.profile_var, values=tuple(PROFILE_LABELS),
                                        state="readonly", width=18)
        self.profiles = PROFILE_LABELS
        self.profile_box.bind("<<ComboboxSelected>>", lambda _e: on_profile(self.profiles[self.profile_var.get()]))

        self.show_log_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(controls, text="Hiện Nhật ký", variable=self.show_log_var,
                        command=lambda: on_toggle_log(self.show_log_var.get())).pack(side="right", padx=(10, 0))

        self.badge_var = tk.StringVar(value="RT p99: -- µs · Tải: 0.00 kg · CAN: 0% · Nhiệt: -- °C")
        ttk.Label(controls, textvariable=self.badge_var, style="Badge.TLabel").pack(side="right")

        row2 = ttk.Frame(self)
        row2.pack(fill="x", pady=(6, 0))
        self.status_var = tk.StringVar(value="Sẵn sàng")
        ttk.Label(row2, textvariable=self.status_var).pack(side="left")

        self._last_mode: SessionMode | None = None
        self._last_ctrl_state = ""
        self._last_mode_state = ""
        self._last_hold_state = ""
        self._last_stop_cfg: tuple[str, str] | None = None

    def update_telemetry(self, tel: SessionTelemetry, *, jog_available=False, jog_selected=False) -> None:
        self.status_var.set(tel.status_text)
        if tel.mode != self._last_mode:
            self._last_mode = tel.mode
            if tel.mode == SessionMode.REAL_HARDWARE:
                self.profile_label.pack_forget()
                self.profile_box.pack_forget()
                self.hold_btn.pack(side="right", padx=(0, 8))
            elif tel.mode == SessionMode.HW_LOOPBACK:
                self.hold_btn.pack_forget()
                self.profile_label.pack(side="left", padx=(0, 4), before=self.ctrl_note)
                self.profile_box.pack(side="left", padx=(0, 12), before=self.ctrl_note)
            else:
                self.hold_btn.pack_forget()
                self.profile_label.pack_forget()
                self.profile_box.pack_forget()

        if tel.mode == SessionMode.REAL_HARDWARE:
            any_enabled = bool(tel.held_axes) or tel.gripper_held
            if tel.jog_blocked:
                self.badge_var.set("KHÓA AN TOÀN")
            elif any_enabled:
                parts = [f"{len(tel.held_axes)}/6 khớp"] if tel.held_axes else []
                if tel.gripper_held:
                    parts.append("Kẹp")
                self.badge_var.set(f"ENABLED: {' + '.join(parts)}")
            else:
                online_cnt = sum(1 for j in tel.joint_health if j.online)
                self.badge_var.set(f"DISABLED · {online_cnt}/{len(tel.joint_health)} encoder")

            hold_state = "normal" if any_enabled else "disabled"
            if self._last_hold_state != hold_state:
                self.hold_btn.configure(state=hold_state)
                self._last_hold_state = hold_state

            stop_cfg = ("STOP · DISABLE TẤT CẢ", "normal" if any_enabled else "disabled")
            if self._last_stop_cfg != stop_cfg:
                self.soft_stop_btn.configure(text=stop_cfg[0], state=stop_cfg[1])
                self._last_stop_cfg = stop_cfg

            ctrl_state = "disabled" if tel.held_axes else "readonly"
            if self._last_ctrl_state != ctrl_state:
                self.ctrl_box.configure(state=ctrl_state)
                self._last_ctrl_state = ctrl_state
            note_txt = "Disable J1–J6 để đổi bộ điều khiển" if tel.held_axes else ""
            if self.ctrl_note.cget("text") != note_txt:
                self.ctrl_note.configure(text=note_txt)

            mode_state = "disabled" if any_enabled else "readonly"
            if self._last_mode_state != mode_state:
                self.mode_box.configure(state=mode_state)
                self._last_mode_state = mode_state
        else:
            tx_tag = "TX BẬT" if tel.can_tx_enabled else "CHỈ ĐỌC"
            self.badge_var.set(
                f"{tx_tag} · RT p99: {tel.loop_p99_us:.0f} µs · Tải: {tel.estimated_payload_kg:.2f} kg · "
                f"CAN: {tel.bus_load_pct:.1f}% · Nhiệt: {tel.max_temp_c:.1f} °C"
            )
            if tel.mode == SessionMode.HW_LOOPBACK:
                self.profile_var.set(PROFILE_TO_LABEL[tel.safety_profile])
                self.profile_box.configure(state="readonly")
            stop_cfg = ("DỪNG GIẢM CHẤN", "normal")
            if self._last_stop_cfg != stop_cfg:
                self.soft_stop_btn.configure(text=stop_cfg[0], state=stop_cfg[1])
                self._last_stop_cfg = stop_cfg
            if self._last_ctrl_state != "readonly":
                self.ctrl_box.configure(state="readonly")
                self._last_ctrl_state = "readonly"
            if self.ctrl_note.cget("text") != "":
                self.ctrl_note.configure(text="")
            if self._last_mode_state != "readonly":
                self.mode_box.configure(state="readonly")
                self._last_mode_state = "readonly"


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
        self.layout_box = layout_box
        layout_box.bind("<<ComboboxSelected>>", lambda _e: on_layout_changed())

        ttk.Checkbutton(bar, text="Hiển thị Depth", variable=self.depth_var,
                        command=on_layout_changed).pack(side="left")

    def set_monitor_layout(self, enabled: bool) -> None:
        if enabled:
            self.play_btn.pack_forget()
            self.reset_btn.pack_forget()
        else:
            self.play_btn.configure(text="Chạy")
            self.play_btn.pack(side="left", before=self.layout_box, padx=(0, 8))
            self.reset_btn.pack(side="left", before=self.layout_box, padx=(0, 12))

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

    def __init__(self, parent, *, on_action, on_config_saved, config_path: Path | None = None, can_save=None):
        super().__init__(parent, padding=8)
        self.on_config_saved = on_config_saved
        self.can_save = can_save
        self.config_path = config_path
        self._last_tel: SessionTelemetry | None = None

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

        cols = ("joint", "id", "verified", "online", "q_deg", "dq_deg", "tau", "limit", "shadow", "temp", "faults")
        self.tree = ttk.Treeview(self, columns=cols, show="headings", height=7)
        headers = (
            ("joint", "Khớp", 64),
            ("id", "ID", 32),
            ("verified", "Xác minh", 64),
            ("online", "Trạng thái", 92),
            ("q_deg", "Góc (°)", 64),
            ("dq_deg", "Tốc độ (°/s)", 76),
            ("tau", "Mômen (N·m)", 78),
            ("limit", "Nom / Peak", 80),
            ("shadow", "Shadow", 62),
            ("temp", "Nhiệt (°C)", 66),
            ("faults", "Cờ lỗi", 110),
        )
        for key, title, width in headers:
            self.tree.heading(key, text=title)
            self.tree.column(key, width=width, anchor="center")
        self.tree.tag_configure("ok", background="#eef8f2")
        self.tree.tag_configure("warn", background="#fef3c7")
        self.tree.tag_configure("fault", background="#fee2e2")
        self.tree.bind("<<TreeviewSelect>>", self._on_tree_select)

        actions = ttk.Frame(self)
        actions.pack(side="bottom", fill="x", pady=(4, 0))
        editor = ttk.LabelFrame(self, text="Chỉnh nhanh cấu hình CAN / Dấu / Zero (b601_rs_bringup.json)", padding=8)
        editor.pack(side="bottom", fill="x", pady=(8, 0))
        self.tree.pack(fill="both", expand=True)

        self.edit_joint = tk.StringVar(value=JOINTS[0])
        self.edit_sign = tk.IntVar(value=1)
        self.edit_zero = tk.StringVar(value="0.0")
        self.edit_gripper_torque = tk.StringVar(value="1.2")
        self.edit_verified = tk.BooleanVar(value=False)
        self.gripper_enabled_var = tk.BooleanVar(value=True)

        box = ttk.Combobox(editor, textvariable=self.edit_joint, values=(*JOINTS, "gripper"),
                           state="readonly", width=9)
        box.pack(side="left", padx=(0, 8))
        box.bind("<<ComboboxSelected>>", lambda _e: self.load_selected_joint())
        ttk.Label(editor, text="Sign:").pack(side="left")
        ttk.Combobox(editor, textvariable=self.edit_sign, values=(-1, 1), state="readonly", width=4).pack(
            side="left", padx=(4, 8))
        ttk.Label(editor, text="Zero (rad):").pack(side="left")
        ttk.Entry(editor, textvariable=self.edit_zero, width=8).pack(side="left", padx=(4, 6))
        ttk.Button(editor, text="Đặt Zero = Góc đo", command=self.set_zero_from_measured).pack(
            side="left", padx=(0, 8))
        ttk.Label(editor, text="Max J7 (N·m):").pack(side="left")
        self.edit_gripper_torque_entry = ttk.Entry(editor, textvariable=self.edit_gripper_torque, width=5, state="disabled")
        self.edit_gripper_torque_entry.pack(side="left", padx=(4, 0))
        ttk.Checkbutton(actions, text="Đã xác minh dấu và zero", variable=self.edit_verified).pack(side="left", padx=(0, 10))
        ttk.Checkbutton(actions, text="Có kẹp ID 7", variable=self.gripper_enabled_var).pack(side="left", padx=(0, 10))
        ttk.Button(actions, text="Lưu cấu hình", style="Primary.TButton", command=self.save_joint).pack(side="left")
        self.load_selected_joint()

    def _on_tree_select(self, _event=None) -> None:
        selection = self.tree.selection()
        if not selection:
            return
        values = self.tree.item(selection[0], "values")
        if values and values[0] in (*JOINTS, "gripper") and values[0] != self.edit_joint.get():
            self.edit_joint.set(values[0])
            self.load_selected_joint()

    def _cfg_path(self) -> Path:
        return DEFAULT_CONFIG_PATH if self.config_path is None else self.config_path

    def load_selected_joint(self) -> None:
        cfg = load_hw_config(self._cfg_path())
        self.gripper_enabled_var.set(cfg.gripper_enabled)
        self.edit_gripper_torque.set(f"{cfg.gripper.max_torque_nm:g}")
        name = self.edit_joint.get()
        if name == "gripper":
            self.edit_sign.set(cfg.gripper.sign)
            self.edit_zero.set(str(cfg.gripper.zero_offset_rad))
            self.edit_verified.set(cfg.gripper.verified)
            self.edit_gripper_torque_entry.configure(state="normal")
            return
        self.edit_gripper_torque_entry.configure(state="disabled")
        j = next(item for item in cfg.joints if item.name == name)
        self.edit_sign.set(j.sign)
        self.edit_zero.set(str(j.zero_offset_rad))
        self.edit_verified.set(j.verified)

    def set_zero_from_measured(self) -> None:
        if self._last_tel is None:
            messagebox.showinfo("Chưa có dữ liệu", "Chưa nhận được dữ liệu đo từ khớp.", parent=self)
            return
        name = self.edit_joint.get()
        idx = 6 if name == "gripper" else JOINTS.index(name)
        if idx >= len(self._last_tel.joint_health):
            return
        jh = self._last_tel.joint_health[idx]
        if not jh.online or not np.isfinite(jh.q_rad):
            messagebox.showwarning("Khớp chưa online", f"{name} chưa có phản hồi encoder mới.", parent=self)
            return
        cfg = load_hw_config(self._cfg_path())
        if name == "gripper":
            raw = cfg.gripper.sign * (jh.q_rad / cfg.gripper.pitch_radius_m) + cfg.gripper.zero_offset_rad
        else:
            j = cfg.joints[idx]
            raw = j.sign * jh.q_rad + j.zero_offset_rad
        self.edit_zero.set(f"{raw:.4f}")

    def save_joint(self) -> None:
        if self._last_tel is not None and (self._last_tel.held_axes or self._last_tel.gripper_held):
            messagebox.showwarning(
                "Đang có động cơ ENABLED",
                "Hãy Disable tất cả động cơ trước khi lưu cấu hình dấu/zero mới.",
                parent=self,
            )
            return
        if self.can_save is not None:
            ok, reason = self.can_save()
            if not ok:
                messagebox.showwarning("Không thể lưu cấu hình", reason, parent=self)
                return
        cfg_path = self._cfg_path()
        cfg = load_hw_config(cfg_path)
        name = self.edit_joint.get()
        try:
            zero_val = float(self.edit_zero.get().strip().replace(",", "."))
            if not np.isfinite(zero_val):
                raise ValueError
        except ValueError:
            messagebox.showerror("Zero không hợp lệ", "Nhập góc zero bằng radian, ví dụ 0,015.", parent=self)
            return
        sign_val = int(self.edit_sign.get())
        verified_val = bool(self.edit_verified.get())
        if name == "gripper":
            try:
                max_tau = float(self.edit_gripper_torque.get().strip().replace(",", "."))
                if not np.isfinite(max_tau) or not (0.1 <= max_tau <= GRIPPER_PEAK_TORQUE_NM + 1e-9):
                    raise ValueError
            except ValueError:
                messagebox.showerror(
                    "Mômen J7 không hợp lệ",
                    f"Nhập giới hạn mô-men kẹp J7 trong khoảng 0,1–{GRIPPER_PEAK_TORQUE_NM:g} N·m.",
                    parent=self,
                )
                return
            updated = replace(
                cfg,
                gripper_enabled=bool(self.gripper_enabled_var.get()),
                gripper=replace(
                    cfg.gripper,
                    sign=sign_val,
                    zero_offset_rad=zero_val,
                    verified=verified_val,
                    max_torque_nm=max_tau,
                ),
            )
        else:
            new_joints = tuple(
                replace(j, sign=sign_val, zero_offset_rad=zero_val, verified=verified_val) if j.name == name else j
                for j in cfg.joints
            )
            updated = replace(cfg, joints=new_joints, gripper_enabled=bool(self.gripper_enabled_var.get()))
        save_hw_config(updated, cfg_path)
        res = self.on_config_saved(f"Đã lưu cấu hình {name}: sign={sign_val}, zero={zero_val:.4f}, verified={verified_val}")
        if isinstance(res, tuple) and not res[0]:
            messagebox.showwarning("Cảnh báo nạp cấu hình", res[1], parent=self)

    def update_telemetry(self, tel: SessionTelemetry) -> None:
        self._last_tel = tel
        existing = self.tree.get_children()
        for idx, jh in enumerate(tel.joint_health):
            val_pos = f"{np.rad2deg(jh.q_rad):.1f}°" if idx < 6 else f"{jh.q_rad * 1000.0:.1f} mm"
            val_vel = f"{np.rad2deg(jh.dq_rad_s):.1f}" if idx < 6 else f"{jh.dq_rad_s * 1000.0:.1f}"
            limit_str = f"{ALL_NOMINAL_TORQUE_NM[idx]:.0f} / {ALL_PEAK_TORQUE_NM[idx]:.0f}"
            readings = (val_vel, f"{jh.torque_nm:.2f}", limit_str, f"{jh.shadow_torque_nm:.2f}", f"{jh.temp_c:.1f}")
            if tel.position_monitor and jh.mode != "RUN":
                val_pos = val_pos if jh.online else "—"
                readings = ("—", "—", limit_str, "—", "—")
            if not jh.online:
                state_str = "OFFLINE"
            elif jh.faults:
                state_str = "LỖI"
            elif jh.mode == "RUN":
                state_str = "ENABLED (RUN)"
            elif tel.position_monitor or jh.mode in ("RESET", "ENCODER"):
                state_str = "DISABLED"
            else:
                state_str = jh.mode
            row = (
                jh.name,
                jh.can_id,
                "OK" if jh.verified else "Chưa",
                state_str,
                val_pos,
                *readings,
                ", ".join(jh.faults) if jh.faults else "-",
            )
            near_peak = jh.online and abs(jh.torque_nm) >= 0.95 * ALL_PEAK_TORQUE_NM[idx]
            above_nominal = jh.online and abs(jh.torque_nm) > ALL_NOMINAL_TORQUE_NM[idx]
            tag = (
                "fault" if (jh.faults or jh.temp_c >= 60.0 or near_peak)
                else ("warn" if (not jh.online or not jh.verified or above_nominal) else "ok")
            )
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


class RealTasksTab(ttk.Frame):
    """Run the existing T1–T8 simulations and show their saved summaries."""

    def __init__(self, parent, *, on_run, on_log):
        super().__init__(parent, padding=8)
        self.on_log = on_log
        toolbar = ttk.Frame(self)
        toolbar.pack(fill="x")
        scenario = tk.StringVar(value="all")
        controller = tk.StringVar(value="hac_de")
        perturb = tk.BooleanVar(value=True)
        ttk.Label(toolbar, text="Kịch bản MuJoCo").pack(side="left", padx=(0, 6))
        ttk.Combobox(toolbar, textvariable=scenario, values=("all", *(f"t{i}" for i in range(1, 9))),
                     state="readonly", width=6).pack(side="left", padx=(0, 6))
        ttk.Combobox(toolbar, textvariable=controller, values=("hac_de", "position", "position,hac_de"),
                     state="readonly", width=15).pack(side="left", padx=(0, 6))
        ttk.Checkbutton(toolbar, text="Nhiễu", variable=perturb).pack(side="left", padx=(0, 6))
        ttk.Button(toolbar, text="Chạy kịch bản",
                   command=lambda: on_run(scenario.get(), controller.get(), perturb.get())).pack(side="left")
        self.summary = tk.StringVar()
        ttk.Label(self, textvariable=self.summary, justify="left").pack(anchor="w", pady=12)

    def refresh_summary(self) -> None:
        directory = ROOT / "artifacts" / "real_tasks"
        lines = []
        for title, filename, fields in (
            ("T1–T7", "scenarios_t1_t7.json", ("total_runs", "passed_runs", "failed_runs")),
            ("T8", "domain_randomization.json", ("total_configs", "t1_pass_count", "t3_pass_count")),
        ):
            try:
                data = json.loads((directory / filename).read_text(encoding="utf-8"))
                data = data.get("summary", data)
                values = tuple(data[field] for field in fields)
            except FileNotFoundError:
                continue
            except (OSError, ValueError, TypeError, KeyError) as exc:
                self.on_log(f"Không đọc được tóm tắt {title} ({exc})")
                continue
            if title == "T1–T7":
                lines.append(f"{title} · {values[0]} lượt · đạt {values[1]} · chưa đạt {values[2]}")
            else:
                lines.append(f"{title} · {values[0]} cấu hình · T1 đạt {values[1]} · T3 đạt {values[2]}")
        self.summary.set("\n".join(lines) or "Chưa có kết quả mô phỏng")


class AxisJogTab(ttk.Frame):
    """Configurable step, full-range slider, and continuous hold controls."""

    CONTROLLERS = {"Servo vị trí (CSP)": JogController.CSP, "HAC DE (mô-men)": JogController.HAC_DE}

    def __init__(self, parent, *, on_jog, on_stop, on_calibrate, step_var: tk.StringVar | None = None,
                 on_target=None, on_release_axis=None, on_release_all=None):
        super().__init__(parent, padding=10)
        self._on_jog = on_jog
        self._on_target = on_target
        self._on_release_axis = on_release_axis
        self._on_release_all = on_release_all
        self.dragging = False
        self._measured_deg = 0.0
        self._measured_online = False
        self._slider_ready = False
        self._slider_bounds: tuple[float, float] | None = None
        self._slider_state: str = "disabled"

        ttk.Label(self, text="Điều khiển & giữ vị trí khớp thật", style="Section.TLabel").pack(anchor="w")
        self.axis_box = ttk.Combobox(self, values=tuple(f"J{i}" for i in range(1, 7)),
                                     state="readonly", width=8)
        self.axis_box.current(0)
        self.axis_box.pack(anchor="w", pady=(8, 4))
        self.encoder = tk.StringVar()
        ttk.Label(self, textvariable=self.encoder).pack(anchor="w", pady=(0, 2))
        self.calibrated = tk.StringVar()
        ttk.Label(self, textvariable=self.calibrated, wraplength=265, justify="left").pack(anchor="w", pady=(0, 6))
        self.controller_box = ttk.Combobox(self, values=tuple(self.CONTROLLERS), state="readonly", width=19)
        self.controller_box.current(0)
        self.controller_box.pack(anchor="w", pady=(0, 6))

        step_row = ttk.Frame(self)
        step_row.pack(fill="x", pady=(0, 4))
        ttk.Label(step_row, text="Bước (°):").pack(side="left")
        self.step_var = step_var if step_var is not None else tk.StringVar(value="1.0")
        self.step_entry = ttk.Entry(step_row, textvariable=self.step_var, width=6)
        self.step_entry.pack(side="left", padx=(4, 6))
        ttk.Label(step_row, text=f"({MIN_STEP_DEG:g}–{HOLD_STEP_MAX_DEG:g}°)").pack(side="left")

        slider_row = ttk.Frame(self)
        slider_row.pack(fill="x", pady=(2, 6))
        self.slider_var = tk.DoubleVar(value=0.0)
        self.slider_text = tk.StringVar(value="0.0°")
        self.target_slider = ttk.Scale(
            slider_row, from_=-180.0, to=180.0, variable=self.slider_var, state="disabled",
            command=lambda value: self.slider_text.set(f"{float(value):+.1f}°"),
        )
        self.target_slider.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.target_slider.bind("<ButtonPress-1>", self._start_drag)
        self.target_slider.bind("<ButtonRelease-1>", self._release_slider)
        ttk.Label(slider_row, textvariable=self.slider_text, width=7).pack(side="right")

        self.status = tk.StringVar()
        ttk.Label(self, textvariable=self.status, wraplength=265, justify="left").pack(anchor="w", pady=(2, 8))
        buttons = ttk.Frame(self)
        buttons.pack(anchor="w")
        self.move_buttons = []
        for label, direction in (("− Bước", -1), ("+ Bước", 1)):
            button = ttk.Button(buttons, text=label, state="disabled",
                                command=lambda d=direction: on_jog(self.axis_box.current(), d, self.controller()))
            button.pack(side="left", padx=(0, 6))
            self.move_buttons.append(button)
        self.stop_button = ttk.Button(
            buttons, text="Dừng giữ", state="disabled", command=on_stop,
        )
        self.stop_button.pack(side="left")

        release_row = ttk.Frame(self)
        release_row.pack(anchor="w", pady=(6, 0))
        self.release_axis_button = ttk.Button(
            release_row, text="Thả khớp", state="disabled",
            command=lambda: self._on_release_axis(self.axis_box.current()) if self._on_release_axis else None,
        )
        self.release_axis_button.pack(side="left", padx=(0, 6))
        self.release_all_button = ttk.Button(
            release_row, text="Thả tất cả (STOP)", style="Danger.TButton", state="disabled",
            command=lambda: self._on_release_all() if self._on_release_all else on_stop(),
        )
        self.release_all_button.pack(side="left")

        self.calibrate_button = ttk.Button(
            self, text="Hiệu chuẩn khớp đang chọn", command=lambda: on_calibrate(self.axis_box.current()),
        )
        self.calibrate_button.pack(anchor="w", pady=(10, 0))
        ttk.Label(
            self,
            text="Kéo thanh trượt tới góc đích (tối đa 14°/s) · Tự giữ vị trí sau khi chạy · Nhấn 'Thả khớp' khi đã có giá đỡ.",
            wraplength=265, justify="left",
        ).pack(anchor="w", pady=(10, 0))

    def _start_drag(self, _event=None) -> None:
        if self.target_slider.instate(["!disabled"]):
            self.dragging = True

    def _release_slider(self, _event=None) -> None:
        if not self.dragging:
            return
        self.dragging = False
        if not self._slider_ready or not self._measured_online:
            return
        target_deg = float(self.slider_var.get())
        if self._on_target is not None:
            self._on_target(self.axis_box.current(), target_deg, self.controller())
            return
        delta = target_deg - self._measured_deg
        step = min(abs(delta), MAX_STEP_DEG)
        if step < MIN_STEP_DEG:
            return
        self._on_jog(self.axis_box.current(), 1 if delta > 0 else -1, self.controller(), step)

    def sync_slider(self, low_deg: float, high_deg: float, display_deg: float,
                    enabled: bool, *, online: bool = True) -> None:
        self._measured_deg = display_deg
        self._measured_online = online
        self._slider_ready = enabled
        bounds = (low_deg, high_deg)
        if not self.dragging:
            if self._slider_bounds != bounds:
                self.target_slider.configure(from_=low_deg, to=high_deg)
                self._slider_bounds = bounds
            desired_state = "normal" if enabled else "disabled"
            if self._slider_state != desired_state:
                self.target_slider.configure(state=desired_state)
                self._slider_state = desired_state
            clamped = min(max(display_deg, low_deg), high_deg)
            self.slider_var.set(clamped)
            self.slider_text.set(f"{display_deg:+.1f}°" if online else "—")

    def update_controls(self, ready: bool, holding_any: bool, message: str, *, axis_held: bool = False) -> None:
        self.status.set(message)
        for button in self.move_buttons:
            button.configure(state="normal" if ready else "disabled")
        self.axis_box.configure(state="readonly")
        self.controller_box.configure(state="disabled" if holding_any else "readonly")
        self.step_entry.configure(state="normal" if (ready or not holding_any) else "disabled")
        self.stop_button.configure(state="normal" if holding_any else "disabled")
        self.release_axis_button.configure(state="normal" if axis_held else "disabled")
        self.release_all_button.configure(state="normal" if holding_any else "disabled")
        self.calibrate_button.configure(state="disabled" if holding_any else "normal")

    def controller(self) -> JogController:
        return self.CONTROLLERS[self.controller_box.get()]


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
