"""Live joint charts embedded in the B601 desktop window."""

import tkinter as tk
from tkinter import ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

LIVE = "Phiên trực tiếp"
DEMO = "Demo gần nhất"
GRIPPER = "Kẹp (J7)"
ALL = "Tất cả khớp"
JOINT_LABELS = tuple(f"J{i}" for i in range(1, 7))
COLORS = ("#176b86", "#b04a1d", "#20764e", "#7e4a99", "#a77507", "#3753bd")


def _apply_series(line, times, values):
    line.set_data(times, values)
    finite = int(np.count_nonzero(np.isfinite(values))) if len(times) else 0
    if 0 < finite <= 5:
        line.set_marker("o")
        line.set_markersize(4.0)
    else:
        line.set_marker("")
    return finite


class JointPlots(ttk.Frame):
    def __init__(self, parent, get_samples, export_demo):
        super().__init__(parent, padding=(8, 8))
        self.get_samples = get_samples
        self.encoder_monitor = False
        self.source = tk.StringVar(value=LIVE)
        self.joint = tk.StringVar(value=JOINT_LABELS[0])
        self.note = tk.StringVar()

        controls = ttk.Frame(self)
        controls.pack(fill="x", pady=(0, 5))
        self.source_box = ttk.Combobox(controls, values=(LIVE,), textvariable=self.source,
                                       state="readonly", width=17)
        self.source_box.pack(side="left", padx=(0, 6))
        selector = ttk.Combobox(controls, values=(*JOINT_LABELS, GRIPPER, ALL), textvariable=self.joint,
                                state="readonly", width=12)
        selector.pack(side="left")
        for box in (self.source_box, selector):
            box.bind("<<ComboboxSelected>>", lambda _event: self.draw())
        self.export_button = ttk.Button(controls, text="CSV demo", command=export_demo, state="disabled")
        self.export_button.pack(side="right")
        ttk.Label(self, textvariable=self.note).pack(anchor="w", pady=(0, 4))

        figure = Figure(figsize=(6, 4), facecolor="#f8fafc", layout="constrained")
        self._gs = figure.add_gridspec(3, 1)
        ax0 = figure.add_subplot(self._gs[0, 0])
        ax1 = figure.add_subplot(self._gs[1, 0], sharex=ax0)
        ax2 = figure.add_subplot(self._gs[2, 0], sharex=ax0)
        self.axes = np.array([ax0, ax1, ax2], dtype=object)
        self.lines = []
        for axis, label in zip(self.axes, ("Góc (°)", "Vận tốc (°/s)", "Mômen (N·m)"), strict=True):
            axis.set_facecolor("#ffffff")
            axis.grid(color="#e3e9ef", linewidth=.7)
            axis.tick_params(labelsize=8, colors="#30475b")
            axis.set_ylabel(label, fontsize=9, color="#192e45")
            axis.spines[["top", "right"]].set_visible(False)
            self.lines.append([
                axis.plot([], [], color=color, label=joint, linewidth=1.3)[0]
                for joint, color in zip(JOINT_LABELS, COLORS, strict=True)
            ])
        self.reference = self.axes[0].plot([], [], linestyle="--", color="#64748b",
                                           linewidth=1.15, label="Tham chiếu")[0]
        self.empty_text = self.axes[0].text(
            0.5, 0.5, "", transform=self.axes[0].transAxes,
            ha="center", va="center", color="#64748b", fontsize=9,
        )
        self.axes[-1].set_xlabel("Thời gian mô phỏng (s)", fontsize=9, color="#192e45")
        self.canvas = FigureCanvasTkAgg(figure, master=self)
        widget = self.canvas.get_tk_widget()
        widget.configure(width=1, height=1, highlightthickness=0)
        widget.bind("<Map>", lambda _event: self.after_idle(self.draw))
        widget.pack(fill="both", expand=True)
        self.legend_view = None

    def select_demo(self):
        self.source_box.configure(values=(LIVE, DEMO))
        self.source.set(DEMO)

    def draw(self):
        source = self.source.get()
        samples = list(self.get_samples(source))
        choice = self.joint.get()
        is_gripper = choice == GRIPPER
        selected = None if choice in (ALL, GRIPPER) else JOINT_LABELS.index(choice)
        self.export_button.configure(state="normal" if source == DEMO else "disabled")
        encoder = self.encoder_monitor and source == LIVE
        self.note.set("Góc đo encoder CAN · 15 giây gần nhất" if encoder else
                      "Toàn bộ lượt demo" if source == DEMO else "15 giây gần nhất (Phiên đang chọn)")

        times = np.array([sample.time for sample in samples], dtype=np.float64)
        if is_gripper:
            def _g_col(idx: int) -> np.ndarray:
                return np.array([
                    sample.gripper[idx] if len(sample.gripper) > idx else np.nan
                    for sample in samples
                ], dtype=np.float64)

            g_pos = _g_col(0) * 1000.0
            g_ref = _g_col(1) * 1000.0
            g_vel = _g_col(2) * 1000.0
            g_force = _g_col(3)
            has_kinematics = bool(np.isfinite(g_vel).any() or np.isfinite(g_force).any())
            has_ref = bool(np.isfinite(g_ref).any())
            ylabels = ("Hành trình (mm)", "Vận tốc (mm/s)", "Lực kẹp (N)")
        else:
            q_deg = np.rad2deg([sample.q for sample in samples]) if samples else np.empty((0, 6))
            dq_deg = np.rad2deg([sample.velocity for sample in samples]) if samples else np.empty((0, 6))
            tau_nm = np.array([sample.torque for sample in samples], dtype=np.float64) if samples else np.empty((0, 6))
            ref_deg = (
                np.rad2deg([sample.reference[selected] for sample in samples])
                if samples and selected is not None else np.empty(0)
            )
            has_kinematics = bool(np.isfinite(dq_deg).any() or np.isfinite(tau_nm).any()) if samples else False
            has_ref = bool(selected is not None and np.isfinite(ref_deg).any())
            ylabels = ("Góc (°)", "Vận tốc (°/s)", "Mômen (N·m)")

        single_panel = encoder and not has_kinematics
        if single_panel:
            self.axes[1].set_visible(False)
            self.axes[2].set_visible(False)
            self.axes[0].set_subplotspec(self._gs[:, 0])
            self.axes[0].set_xlabel("Thời gian CAN (s)", fontsize=9, color="#192e45")
            self.axes[0].tick_params(labelbottom=True)
        else:
            self.axes[1].set_visible(True)
            self.axes[2].set_visible(True)
            self.axes[0].set_subplotspec(self._gs[0, 0])
            self.axes[0].set_xlabel("")
            self.axes[0].tick_params(labelbottom=False)
            self.axes[-1].set_xlabel(
                "Thời gian CAN (s)" if encoder else "Thời gian mô phỏng (s)",
                fontsize=9, color="#192e45",
            )

        for axis, ylabel in zip(self.axes, ylabels, strict=True):
            axis.set_ylabel(ylabel, fontsize=9, color="#192e45")

        finite_pos = 0
        if is_gripper:
            series = (g_pos, g_vel, g_force)
            for lines, data in zip(self.lines, series, strict=True):
                for i, line in enumerate(lines):
                    visible = i == 0
                    line.set_visible(visible)
                    if visible:
                        count = _apply_series(line, times, data)
                        if lines is self.lines[0]:
                            finite_pos = count
            self.lines[0][0].set_label(GRIPPER)
            self.reference.set_visible(has_ref)
            if has_ref:
                _apply_series(self.reference, times, g_ref)
            else:
                self.reference.set_data([], [])
        else:
            self.lines[0][0].set_label(JOINT_LABELS[0])
            for lines, data in zip(self.lines, (q_deg, dq_deg, tau_nm), strict=True):
                for i, line in enumerate(lines):
                    visible = selected is None or selected == i
                    line.set_visible(visible)
                    if visible:
                        count = _apply_series(line, times, data[:, i] if len(times) else [])
                        if lines is self.lines[0]:
                            finite_pos += count
            self.reference.set_visible(has_ref)
            if has_ref:
                _apply_series(self.reference, times, ref_deg)
            else:
                self.reference.set_data([], [])

        if len(times) == 0:
            self.empty_text.set_text("Chưa có dữ liệu — bấm Chạy hoặc chờ khung CAN")
        elif finite_pos == 0:
            self.empty_text.set_text(f"Chưa có dữ liệu hợp lệ cho {choice}")
        else:
            self.empty_text.set_text("")

        legend_key = (choice, single_panel, has_ref)
        if self.legend_view != legend_key:
            if is_gripper:
                handles = [self.lines[0][0]]
            elif selected is None:
                handles = list(self.lines[0])
            else:
                handles = [self.lines[0][selected]]
            if has_ref:
                handles.append(self.reference)
            self.axes[0].legend(
                handles=handles, loc="upper right", fontsize=7,
                ncols=3 if (selected is None and not is_gripper) else 1,
            )
            self.legend_view = legend_key

        for axis in self.axes:
            if axis.get_visible():
                axis.relim(visible_only=True)
                axis.autoscale_view(scalex=False)
        low = float(times[0]) if len(times) else 0.0
        high = float(times[-1]) if len(times) else 1.0
        self.axes[0].set_xlim(low, max(high, low + 0.1))
        self.canvas.draw_idle()
