"""Plot both pick-and-place traces and replay them side by side in MuJoCo."""

import argparse
from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from .adaptive_run import digest, read, save
from .grasp_sim import STATE, GraspSimulation
from .hac_extended import locked_inputs
from .model import RATED
from .pick_place_study import OUT
from .render_hac_report import (AMBER, CYAN, FPS, H, HEADER, MUTED, PANEL, TEXT,
                                VIEW_H, VIEW_W, W, camera, decimal, encode, ffmpeg, font)

METHODS = ("position", "hac")
LABELS = ("Servo góc", "HAC DE")
KEYS = ("time", "state", "q", "reference", "block", "torque", "phase", "paired_contacts", "status")


def load():
    report = read(OUT / "pick_place.json")
    trace_path = OUT / "pick_place.npz"
    if (report["controller_lock"] != digest(locked_inputs())
            or report["plan_sha256"] != digest(read(OUT / "moveit_plans.json"))
            or report["traces_sha256"] != sha256(trace_path.read_bytes()).hexdigest()):
        raise ValueError("pick-and-place sources do not match the benchmark")
    with np.load(trace_path) as data:
        traces = [{key: data[f"{mode}/{key}"] for key in KEYS} for mode in METHODS]
    for key in ("time", "reference", "phase"):
        np.testing.assert_array_equal(traces[0][key], traces[1][key])
    for mode, tr in zip(METHODS, traces, strict=True):
        result = report["metrics"][mode]
        tr["height_mm"] = (tr["block"][:, 2] - result["start_z_m"]) * 1000.
        tr["rated"] = np.max(abs(tr["torque"]) / RATED, axis=1)
        error = 1000. * np.linalg.norm(tr["block"][-1, :2] - report["goal_xy"])
        np.testing.assert_allclose([tr["height_mm"].max(), tr["rated"].max(), error],
                                   [1000. * result["max_lift_m"], result["peak_rated_fraction"], result["placement_error_mm"]])
    return report, traces


def plot(report, traces):
    fig, axes = plt.subplots(2, 2, figsize=(11.4, 6.7), layout="constrained")
    height, torque, tracking, place = axes.flat
    ref = traces[0]
    edges = np.r_[0, 1 + np.flatnonzero(ref["phase"][1:] != ref["phase"][:-1]), len(ref["time"])]
    for lo, hi in zip(edges[:-1], edges[1:], strict=True):
        if ref["phase"][lo] == "MoveIt chuyển vật":
            for ax in (height, torque, tracking):
                ax.axvspan(ref["time"][lo], ref["time"][hi - 1], color="#dce9f3", alpha=.78, zorder=0)
    for tr, color, style, label, mode in zip(traces, ("#8c4906", "#116e83"), ("--", "-"), LABELS, METHODS, strict=True):
        t = tr["time"]
        height.plot(t, tr["height_mm"], color=color, ls=style, lw=1.55, label=label)
        torque.plot(t, 100. * tr["rated"], color=color, ls=style, lw=1.55, label=label)
        error = np.max(np.abs(np.rad2deg(tr["q"] - tr["reference"])), axis=1)
        tracking.plot(t, error, color=color, ls=style, lw=1.55, label=label)
        placement_error = report["metrics"][mode]["placement_error_mm"]
        bars = place.barh(label, placement_error, color=color, height=.5)
        place.bar_label(bars, labels=[f"{decimal(placement_error, 2)} mm"], padding=5)
    height.set(title="Độ nâng khối xanh", ylabel="Cao hơn vị trí ban đầu (mm)")
    torque.axhline(100., color="#63738a", lw=1., ls=":", label="Định mức")
    torque.set(title="Tỷ lệ sử dụng mômen định mức cao nhất", ylabel="Mômen/định mức (%)", ylim=(0, 108))
    tracking.set(title="Sai số bám góc lớn nhất trong sáu khớp", ylabel="Sai số tuyệt đối (°)")
    place.set(title="Sai lệch tâm khối so với tâm vùng đích", xlabel="Khoảng cách trong mặt phẳng XY (mm)")
    place.invert_yaxis()
    place.set_xlim(0., 1.36 * place.get_xlim()[1])
    for ax in (height, torque, tracking):
        ax.set(xlabel="Thời gian (s)", xlim=(0., ref["time"][-1]))
        ax.grid(alpha=.22)
    place.grid(axis="x", alpha=.22)
    height.legend(loc="upper left", fontsize=9)
    torque.legend(loc="upper right", fontsize=8.5)
    fig.suptitle("Gắp–đặt khối xanh 50 g trong MuJoCo", fontsize=15)
    fig.supxlabel("Vùng tô xanh đánh dấu đoạn chuyển vật do MoveIt lập kế hoạch.", fontsize=10)
    fig.savefig(OUT / "pick_place.png", dpi=185)
    plt.close(fig)


def video(report, traces, preview=False):
    sim = GraspSimulation()
    model, data = sim.model, sim.data
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    overview = camera((.29, .01, .22), 149., -23., 1.20)
    top = "overhead_rgb"
    title, label, small = font(29, True), font(20, True), font(17)
    path = OUT / "gap_dat_servo_va_hac.mp4"
    ref = traces[0]
    with mj.Renderer(model, height=VIEW_H, width=VIEW_W) as renderer:
        def render(i):
            canvas = Image.new("RGB", (W, H), HEADER)
            draw = ImageDraw.Draw(canvas)
            draw.text((20, 12), "Gắp–đặt khối xanh 50 g trong MuJoCo", fill=TEXT, font=title)
            draw.text((W - 20, 19), f"{decimal(ref['time'][i], 2)} s · {ref['phase'][i]}", fill=TEXT, font=label, anchor="ra")
            for x, tr, mode, name, color in zip((20, 760), traces, METHODS, LABELS, (AMBER, CYAN), strict=True):
                draw.rounded_rectangle((x, 57, x + VIEW_W, 90), 6, fill=PANEL)
                draw.text((x + 10, 59), name, fill=color, font=label)
                lift = tr["height_mm"][i]
                lift = 0. if abs(lift) < .05 else lift
                telemetry = f"Nâng {decimal(lift, 1)} mm   ·   Mômen/định mức {decimal(100. * tr['rated'][i], 1)}%"
                draw.text((x + VIEW_W - 11, 62), telemetry, fill=TEXT, font=small, anchor="ra")
                mj.mj_setState(model, data, tr["state"][i], STATE)
                mj.mj_forward(model, data)
                for y, view, name in ((92, overview, "Toàn cảnh"), (512, top, "Camera trên cao")):
                    renderer.update_scene(data, camera=view)
                    canvas.paste(Image.fromarray(renderer.render()), (x, y))
                    draw.rounded_rectangle((x + 10, y + 10, x + (117 if y == 92 else 172), y + 40), 5, fill=HEADER)
                    draw.text((x + 19, y + 13), name, fill=TEXT, font=small)
                if i >= len(ref["time"]) - 60:
                    error = report["metrics"][mode]["placement_error_mm"]
                    draw.rounded_rectangle((x + 474, 870, x + VIEW_W - 10, 907), 5, fill=HEADER)
                    draw.text((x + VIEW_W - 19, 877), f"Tâm khối lệch {decimal(error, 2)} mm", fill=color, font=small, anchor="ra")
            draw.text((20, 929), "Cùng quỹ đạo đặt · khối xanh di chuyển bằng tiếp xúc với hai ngón kẹp", fill=MUTED, font=small)
            draw.text((W - 20, 929), "Phát theo thời gian mô phỏng", fill=MUTED, font=small, anchor="ra")
            return canvas

        render(int(np.argmax(traces[1]["height_mm"]))).save(OUT / "gap_dat_frame.png")
        render(len(ref["time"]) - 1).save(OUT / "gap_dat_final.png")
        if preview:
            return
        wall = np.minimum(np.arange(round(ref["time"][-1] * FPS) + 1) / FPS, ref["time"][-1])
        indices = np.searchsorted(ref["time"], wall)
        encode(ffmpeg(), path, render, indices)
    save(OUT / "pick_place_video.json", dict(file=path.name, frames=len(indices), fps=FPS,
        traces_sha256=report["traces_sha256"], sha256=sha256(path.read_bytes()).hexdigest()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="render two stills and the plot")
    args = parser.parse_args()
    result, trace = load()
    plot(result, trace)
    video(result, trace, args.preview)
