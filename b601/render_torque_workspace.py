"""Record the rated-torque figure-eight from the validated feedback trace."""

from hashlib import sha256

import mujoco as mj
import numpy as np

from .adaptive_run import save
from .model import RATED
from .plot_torque_workspace import verified
from .render_hac_report import FPS, VIEW_H, VIEW_W, decimal, encode, ffmpeg, font, frame, visual_model
from .torque_workspace import OUT


def main():
    report = verified()
    with np.load(OUT / "figure_eight.npz") as archive:
        tr = {key: archive[key] for key in
              ("time", "q", "dq", "tcp", "target_tcp", "payload_kg", "estimated_kg", "applied_torque")}
    tr["error_mm"] = 1000. * np.linalg.norm(tr["tcp"] - tr["target_tcp"], axis=1)
    np.testing.assert_allclose(np.sqrt(np.mean(tr["error_mm"]**2)), report["figure_eight"]["tcp_rmse_mm"])
    moment = (abs(tr["applied_torque"]) / RATED).max(axis=1)
    model = visual_model()
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    state = mj.MjData(model)
    fonts = (font(19, True), font(16), font(24, True), font(31, True))
    path = OUT / "so_8_trong_ngan_sach_momen.mp4"
    with mj.Renderer(model, width=VIEW_W, height=VIEW_H) as renderer:
        def render(i):
            return frame(renderer, model, state, tr, i, "Số 8 trong ngân sách mômen · tải 0,75 kg",
                         None, fonts, wide=True, playback=1.,
                         detail=f"Mômen/định mức cao nhất lúc này {decimal(100. * moment[i], 1)}%")

        wall = np.minimum(np.arange(round(tr["time"][-1] * FPS) + 1) / FPS, tr["time"][-1])
        indices = np.searchsorted(tr["time"], wall)
        encode(ffmpeg(), path, render, indices)
        render(np.argmax(moment)).save(OUT / "so_8_frame.png")
    save(OUT / "video.json", dict(file=path.name, frames=len(indices), fps=FPS,
                                 sha256=sha256(path.read_bytes()).hexdigest()))


if __name__ == "__main__":
    main()
