"""Live joint charts embedded in the B601 desktop window."""

import tkinter as tk
from tkinter import ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

LIVE = "Phiên trực tiếp"
DEMO = "Demo gần nhất"
ALL = "Tất cả khớp"
JOINT_LABELS = tuple(f"J{i}" for i in range(1, 7))
COLORS = ("#176b86", "#b04a1d", "#20764e", "#7e4a99", "#a77507", "#3753bd")


class JointPlots(ttk.Frame):
    def __init__(self, parent, get_samples, export_demo):
        super().__init__(parent, padding=(8, 8))
        self.get_samples = get_samples
        self.source = tk.StringVar(value=LIVE)
        self.joint = tk.StringVar(value=JOINT_LABELS[0])
        self.note = tk.StringVar()

        controls = ttk.Frame(self)
        controls.pack(fill="x", pady=(0, 5))
        self.source_box = ttk.Combobox(controls, values=(LIVE,), textvariable=self.source,
                                      state="readonly", width=17)
        self.source_box.pack(side="left", padx=(0, 6))
        selector = ttk.Combobox(controls, values=(*JOINT_LABELS, ALL), textvariable=self.joint,
                                state="readonly", width=12)
        selector.pack(side="left")
        for box in (self.source_box, selector):
            box.bind("<<ComboboxSelected>>", lambda _event: self.draw())
        self.export_button = ttk.Button(controls, text="CSV demo", command=export_demo, state="disabled")
        self.export_button.pack(side="right")
        ttk.Label(self, textvariable=self.note).pack(anchor="w", pady=(0, 4))

        figure = Figure(figsize=(6, 4), facecolor="#f8fafc", layout="constrained")
        self.axes = figure.subplots(3, sharex=True)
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
                                           linewidth=1.15, label="Góc tham chiếu")[0]
        self.axes[-1].set_xlabel("Thời gian mô phỏng (s)", fontsize=9, color="#192e45")
        self.canvas = FigureCanvasTkAgg(figure, master=self)
        widget = self.canvas.get_tk_widget()
        widget.configure(width=1, height=1, highlightthickness=0)
        widget.pack(fill="both", expand=True)
        self.legend_view = None

    def select_demo(self):
        self.source_box.configure(values=(LIVE, DEMO))
        self.source.set(DEMO)

    def draw(self):
        source = self.source.get()
        samples = self.get_samples(source)
        choice = self.joint.get()
        selected = None if choice == ALL else JOINT_LABELS.index(choice)
        self.export_button.configure(state="normal" if source == DEMO else "disabled")
        self.note.set("Toàn bộ lượt demo" if source == DEMO else "15 giây gần nhất (Phiên đang chọn)")
        times = np.array([sample.time for sample in samples])
        values = (
            np.rad2deg([sample.q for sample in samples]),
            np.rad2deg([sample.velocity for sample in samples]),
            np.array([sample.torque for sample in samples]),
        )
        for lines, data in zip(self.lines, values, strict=True):
            for i, line in enumerate(lines):
                visible = selected is None or selected == i
                line.set_visible(visible)
                if visible:
                    line.set_data(times, data[:, i] if len(times) else [])
        self.reference.set_visible(selected is not None)
        if selected is not None:
            self.reference.set_data(times, np.rad2deg([sample.reference[selected] for sample in samples]))
        if self.legend_view != choice:
            handles = self.lines[0] if selected is None else [self.lines[0][selected], self.reference]
            self.axes[0].legend(handles=handles, loc="upper right", fontsize=7, ncols=3 if selected is None else 1)
            self.legend_view = choice
        for axis in self.axes:
            axis.relim(visible_only=True)
            axis.autoscale_view(scalex=False)
        low = float(times[0]) if len(times) else 0.
        high = float(times[-1]) if len(times) else 1.
        self.axes[-1].set_xlim(low, max(high, low + .1))
        self.canvas.draw_idle()
