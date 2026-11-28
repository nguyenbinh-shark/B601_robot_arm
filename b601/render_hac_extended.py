"""Record the three screened extended trajectories with boundary telemetry."""

from hashlib import sha256
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .adaptive_run import digest, read, save
from .hac_extended import CASES, OUT, locked_inputs
from .interface import TORQUE_LIMIT, TORQUE_RATE, CONTROL_PERIOD as DT
from .render_hac_report import FPS, H, VIEW_H, VIEW_W, W, decimal, encode, ffmpeg, font, frame, visual_model

CLIPS = (
    ("01_so_8_quyet_xa", "Số 8 không gian · quét xa · 0,75 kg"),
    ("02_quet_sat_bien_j1", "Quét nhiều đoạn sát biên J1 · 1,25 kg"),
    ("03_doi_tai_sat_bien_momen", "Đổi tải từ 2,5 lên 5 kg · gần biên mômen"),
)
PLAYBACK = 1.


def main():
    from . import hac_extended

    report = read(OUT / "benchmark.json")
    trace_path, folder = OUT / "traces.npz", OUT / "video"
    lock = locked_inputs()
    if (report["controller_lock"] != digest(lock)
            or report["source_sha256"] != sha256(Path(hac_extended.__file__).read_bytes()).hexdigest()
            or report["traces_sha256"] != sha256(trace_path.read_bytes()).hexdigest()):
        raise ValueError("extended benchmark inputs no longer match")
    folder.mkdir(exist_ok=True)
    model = visual_model()
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    model.vis.quality.offsamples = 2
    state = mj.MjData(model)
    fonts = (font(19, True), font(16), font(24, True), font(31, True))
    entries = []
    with np.load(trace_path) as archive, mj.Renderer(model, height=VIEW_H, width=VIEW_W) as renderer:
        for index, (case, (stem, title)) in enumerate(zip(CASES, CLIPS, strict=True)):
            name = case.name
            result = report["runs"][name]
            if result["issues"] or not result["motion"].get("load_change_pass", True):
                raise ValueError(f"extended run did not pass: {name}")
            tr = {field: archive[f"{name}/{field}"] for field in ("time", "q", "dq", "tcp", "target_tcp",
                  "estimated_kg", "payload_kg", "applied_torque")}
            tr["error_mm"] = 1000. * np.linalg.norm(tr["tcp"] - tr["target_tcp"], axis=1)
            np.testing.assert_allclose(np.sqrt(np.mean(tr["error_mm"]**2)), result["tcp_rmse_mm"])
            effort = np.abs(tr["applied_torque"])
            if np.any(effort > TORQUE_LIMIT + 1e-8) or np.any(
                    np.abs(np.diff(tr["applied_torque"], axis=0)) > DT * TORQUE_RATE + 1e-8):
                raise ValueError(f"actuator envelope violated: {name}")
            state.qpos[:] = tr["q"][0]
            mj.mj_kinematics(model, state)
            radius = np.linalg.norm(tr["tcp"][:, :2] - state.xanchor[0, :2], axis=1)
            margin = 2.8 - np.abs(tr["q"][:, 0])
            torque_fraction = (effort / TORQUE_LIMIT).max(axis=1)
            signals = (radius, -margin, torque_fraction)
            poster = int(np.argmax(signals[index]))

            def render(sample):
                if index == 0:
                    detail = f"Tầm ngang TCP {decimal(radius[sample], 3)} m"
                elif index == 1:
                    detail = f"J1 {decimal(tr['q'][sample, 0], 2)} rad · cách cận {decimal(margin[sample], 3)} rad"
                else:
                    detail = f"Mômen lớn nhất theo trần {decimal(100 * torque_fraction[sample], 1)}%"
                return frame(renderer, model, state, tr, sample, title,
                             case.switch_s, fonts, wide=index < 2, playback=PLAYBACK, detail=detail)

            last = tr["time"][-1]
            tick = np.minimum(np.arange(round(last / PLAYBACK * FPS) + 1) * PLAYBACK / FPS, last)
            indices = np.searchsorted(tr["time"], tick)
            target = folder / f"{stem}.mp4"
            encode(ffmpeg(), target, render, indices)
            render(poster).save(folder / f"{stem}.png")
            entries.append(dict(file=target.name, case=name, title=title, frames=len(indices),
                                time_s=float(last), tcp_rmse_mm=result["tcp_rmse_mm"],
                                sha256=sha256(target.read_bytes()).hexdigest()))
            print(target.name, len(indices), f"RMSE={result['tcp_rmse_mm']:.5f}mm", flush=True)
    playlist = folder / "playlist.txt"
    playlist.write_text("".join(f"file '{entry['file']}'\n" for entry in entries))
    movie = folder / "HAC_B601_RS_extended.mp4"
    subprocess.run([ffmpeg(), "-hide_banner", "-loglevel", "error", "-y", "-f", "concat", "-safe", "1",
                    "-i", str(playlist), "-c", "copy", "-movflags", "+faststart", str(movie)], check=True)
    save(folder / "manifest.json", dict(controller_lock=digest(lock), runs_sha256=digest(report),
         clips=entries, combined=movie.name, fps=FPS, width=W, height=H, playback=PLAYBACK,
         combined_sha256=sha256(movie.read_bytes()).hexdigest()))


if __name__ == "__main__":
    main()
