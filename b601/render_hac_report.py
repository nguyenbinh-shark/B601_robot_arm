"""Re-run locked HAC trials and record synchronized MuJoCo camera views."""

import argparse
from hashlib import sha256
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .adaptive_run import digest, read, save
from .adaptive_trials import prepare
from .hac_optimize import SPLITS, WORK_DIR as BENCHMARK_DIR, freeze
from .hac_refine import build_refined
from .model import ROOT, make_model, make_xml

OUT = ROOT / "artifacts/hac_report/video"
W, H = 1504, 960
VIEW_W, VIEW_H = 724, 408
FPS = 24
PLAYBACK = .66
HEADER = "#071624"
PANEL = "#11273a"
TEXT = "#edf5fb"
MUTED = "#aabdce"
CYAN = "#6ddce5"
AMBER = "#ffc27a"
GREEN = "#8fe1bb"
FONT_DIR = Path("/usr/share/fonts/truetype/noto")
CLIPS = (
    ("01_khop_5kg", "Quỹ đạo khớp nhiều đoạn · 5 kg", "segments"),
    ("02_cartesian_5kg", "Đường thẳng Cartesian · 5 kg", "cartesian"),
    ("03_buoc_muot_5kg", "Bước qua dốc mượt · 5 kg", "step"),
    ("04_doi_tai_2p5_den_5kg", "Đổi tải giữa lúc chạy · 2,5 lên 5 kg", "switch"),
)


def ffmpeg():
    path = shutil.which("ffmpeg")
    if path:
        return path
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def selected_trials():
    tests = SPLITS["test"]
    found = [next(case for case in tests if case.kind == kind and case.payload_kg == 5. and case.next_kg is None)
             for _, _, kind in CLIPS[:-1]]
    found.append(next(case for case in tests if case.payload_kg == 2.5 and case.next_kg == 5.))
    return prepare(tuple(found))


def visual_model():
    root = ET.fromstring(make_xml(5.))
    asset = root.find("asset")
    world = root.find("worldbody")
    ET.SubElement(asset, "texture", name="report_sky", type="skybox", builtin="gradient",
                  rgb1=".36 .45 .52", rgb2=".16 .23 .29", width="256", height="256")
    ET.SubElement(asset, "texture", name="report_grid", type="2d", builtin="checker",
                  rgb1=".28 .36 .40", rgb2=".33 .41 .45", width="256", height="256")
    ET.SubElement(asset, "material", name="report_floor", texture="report_grid",
                  texrepeat="4 4", reflectance="0", specular=".1")
    ET.SubElement(world, "geom", name="report_floor", type="plane", pos="0 0 -.018", size="2 2 .04",
                  material="report_floor", contype="0", conaffinity="0")
    ET.SubElement(world, "light", name="report_key", pos="-1 -.7 1.8", dir="1 .7 -1.5",
                  directional="true", diffuse=".42 .42 .42", ambient=".17 .17 .17", castshadow="false")
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = (.34, .34, .34)
    model.vis.headlight.diffuse[:] = (.56, .56, .56)
    return model


def camera(look, azimuth, elevation, distance):
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = look
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    return cam


def scene_sphere(scene, position, radius, rgba):
    geom = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_SPHERE, np.full(3, radius),
                   position, np.eye(3).ravel(), rgba)
    scene.ngeom += 1


def trail(scene, points, radius, rgba):
    for first, last in zip(points[:-1], points[1:], strict=True):
        if np.linalg.norm(last - first) <= 1e-7:
            continue
        geom = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                       np.eye(3).ravel(), rgba)
        mj.mjv_connector(geom, mj.mjtGeom.mjGEOM_CAPSULE, radius, first, last)
        scene.ngeom += 1


def font(size, bold=False):
    name = "NotoSans-Bold.ttf" if bold else "NotoSans-Regular.ttf"
    return ImageFont.truetype(str(FONT_DIR / name), size)


def decimal(value, places):
    return f"{value:.{places}f}".replace(".", ",")


def graph(draw, bounds, time, data, kend, ymax, color, guide=None, switch=None):
    x0, y0, x1, y1 = bounds

    def screen(xs, ys):
        x = x0 + xs / time[-1] * (x1 - x0)
        y = y1 - np.clip(ys / ymax, 0., 1.) * (y1 - y0)
        return np.column_stack((x, y))

    for frac in (0., .5, 1.):
        y = y1 - frac * (y1 - y0)
        draw.line((x0, y, x1, y), fill="#2a485d", width=1)
    if guide is not None:
        points = [tuple(p) for p in screen(time, guide)]
        draw.line(points, fill=AMBER, width=2)
    if switch is not None:
        x = x0 + switch / time[-1] * (x1 - x0)
        draw.line((x, y0, x, y1), fill="#ac91d2", width=2)
    end = kend + 1
    pts = [tuple(p) for p in screen(time[:end], data[:end])]
    if len(pts) > 1:
        draw.line(pts, fill=color, width=3)
    x, y = pts[-1]
    draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill=color)


def frame(renderer, model, state, tr, i, label, switch_time, fonts, *, wide=False,
          playback=PLAYBACK, detail=None):
    regular, small, heading, title = fonts
    canvas = Image.new("RGB", (W, H), HEADER)
    draw = ImageDraw.Draw(canvas)
    draw.text((20, 12), label, fill=TEXT, font=title)
    draw.text((23, 53), "B601-RS  /  HAC tối ưu DE  /  MuJoCo", fill=MUTED, font=small)
    if detail:
        draw.text((490, 52), detail, fill=CYAN, font=regular)
    draw.text((W - 20, 26), f"Thời gian mô phỏng  {decimal(tr['time'][i], 2)} s",
              fill=GREEN, font=heading, anchor="ra")

    state.qpos[:] = tr["q"][i]
    state.qvel[:] = tr["dq"][i]
    mj.mj_forward(model, state)
    tcp = tr["tcp"][i]
    tip = state.body("test_payload").xpos
    rig = [
        (20, 88, "01  Góc chéo toàn cảnh", camera([.04, 0., .37], 133., -22., 1.22)),
        (760, 88, "02  Góc ngang", camera([.02, 0., .39], 82., -8., 1.17)),
        (20, 512, "03  Cận TCP", camera(tcp + [.010, .004, -.025], 151., -25., .46)),
    ]
    if wide:
        rig[:2] = [
            (20, 88, "01  Góc chéo toàn cảnh", camera([.03, 0., .37], 128., -24., 2.03)),
            (760, 88, "02  Từ trên xuống", camera([.01, 0., .31], 90., -79., 2.14)),
        ]
    stride = max(1, len(tr["time"]) // 105)
    begin = max(0, i - 280)
    for x, y, name, cam in rig:
        renderer.update_scene(state, camera=cam)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
        trail(renderer.scene, tr["target_tcp"][::stride], .0014, (.26, .81, .89, .80))
        trail(renderer.scene, tr["tcp"][begin:i + 1:4], .0013, (1., .58, .25, .95))
        scene_sphere(renderer.scene, tcp, .010, (1., .60, .23, 1.))
        if tr["payload_kg"][i] > 0.:
            scene_sphere(renderer.scene, tip, .035, (1., .64, .20, .42))
        canvas.paste(Image.fromarray(renderer.render()), (x, y))
        draw.rounded_rectangle((x + 12, y + 10, x + 255, y + 44), 8, fill=HEADER)
        draw.text((x + 22, y + 15), name, fill=TEXT, font=regular)

    x, y = 760, 512
    draw.rounded_rectangle((x, y, x + VIEW_W - 1, y + VIEW_H - 1), 13, fill=PANEL)
    draw.text((x + 19, y + 12), "04  Tín hiệu mô phỏng", fill=TEXT, font=heading)
    time, mass, estimate, error = tr["time"], tr["payload_kg"], tr["estimated_kg"], tr["error_mm"]
    draw.text((x + 20, y + 55), f"Tải mô hình  {decimal(mass[i], 2)} kg", fill=AMBER, font=regular)
    draw.text((x + 294, y + 55), f"Ước lượng  {decimal(estimate[i], 2)} kg", fill=GREEN, font=regular)
    graph(draw, (x + 20, y + 101, x + 703, y + 187), time, estimate, i, 5.55, GREEN, mass, switch_time)
    draw.text((x + 20, y + 211), f"Sai số TCP  {decimal(error[i], 2)} mm", fill=CYAN, font=regular)
    graph(draw, (x + 20, y + 252, x + 703, y + 352), time, error, i, max(.2, np.max(error) * 1.07),
          CYAN, switch=switch_time)
    draw.text((x + 21, y + 364), "0 s", fill=MUTED, font=small)
    draw.text((x + 703, y + 364), f"{decimal(time[-1], 2)} s", fill=MUTED, font=small, anchor="ra")
    draw.text((21, 928), "Xanh lam: đường TCP đặt    •    Cam: TCP mô phỏng và vị trí tải minh họa",
              fill=MUTED, font=small)
    draw.text((W - 20, 928), f"Phát {decimal(playback, 2)}×  ·  Kẹp khóa trong mô hình",
              fill=MUTED, font=small, anchor="ra")
    return canvas


def encode(exe, path, render, indices):
    temp = path.with_name(path.stem + ".tmp.mp4")
    cmd = [exe, "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-video_size", f"{W}x{H}", "-framerate", str(FPS), "-i", "-", "-an",
           "-c:v", "libx264", "-preset", "veryfast", "-crf", "19", "-pix_fmt", "yuv420p",
           "-movflags", "+faststart", str(temp)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:
        for index in indices:
            ff.stdin.write(render(int(index)).tobytes())
        ff.stdin.close()
        if ff.wait():
            raise RuntimeError(f"encoder failed for {path}")
    temp.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="render one representative frame")
    args = parser.parse_args()
    lock = read(BENCHMARK_DIR / "locked.json")
    report = read(BENCHMARK_DIR / "benchmark.json")
    trace_path = BENCHMARK_DIR / "traces.npz"
    if (lock["run_sha256"] != freeze()[0] or digest(lock) != report["lock_sha256"]
            or sha256(trace_path.read_bytes()).hexdigest() != report["traces_sha256"]):
        raise ValueError("source benchmark and locked configuration disagree")
    OUT.mkdir(parents=True, exist_ok=True)
    model = visual_model()
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    model.vis.quality.offsamples = 2
    state = mj.MjData(model)
    unit = make_model(1.)
    trial_list = selected_trials()
    fonts = (font(19, True), font(16), font(24, True), font(31, True))
    videos, entries = [], []
    with np.load(trace_path) as archived, mj.Renderer(model, height=VIEW_H, width=VIEW_W) as renderer:
        for trial, (stem, label, _kind) in zip(trial_list, CLIPS, strict=True):
            case = trial.scenario
            controller = build_refined(lock["chosen"]["parameters"], lock["alpha_out"], unit)
            metrics, tr = trial.run(controller)
            saved = report["runs"][lock["chosen_method"]][case.name]
            prefix = f"{lock['chosen_method']}/{case.name}/"
            if metrics["issues"]:
                raise ValueError(f"rerun failed for {case.name}")
            np.testing.assert_allclose(metrics["tcp_rmse_mm"], saved["tcp_rmse_mm"], atol=1e-8)
            for key in ("time", "q", "tcp", "target_tcp", "estimated_kg", "payload_kg"):
                np.testing.assert_allclose(tr[key], archived[prefix + key], atol=1e-9)
            tr["error_mm"] = 1000. * np.linalg.norm(tr["tcp"] - tr["target_tcp"], axis=1)

            def render(index):
                return frame(renderer, model, state, tr, index, label, case.switch_s, fonts)

            representative = round((case.switch_s + .14 if case.switch_s else case.ready_s + case.seconds * .49)
                                   / (tr["time"][1] - tr["time"][0]))
            if args.preview:
                render(representative).save(OUT / "preview.png")
                return
            path = OUT / f"{stem}.mp4"
            last = tr["time"][-1]
            sample_times = np.minimum(np.arange(round(last / PLAYBACK * FPS) + 1) * PLAYBACK / FPS, last)
            indices = np.searchsorted(tr["time"], sample_times)
            encode(ffmpeg(), path, render, indices)
            render(representative).save(OUT / f"{stem}.png")
            videos.append(path)
            entries.append(dict(file=path.name, case=case.name, label=label, frames=len(indices),
                                simulated_s=float(last), tcp_rmse_mm=metrics["tcp_rmse_mm"],
                                switch_s=case.switch_s, sha256=sha256(path.read_bytes()).hexdigest()))
            print(f"{path.name}: {len(indices)} frames, RMSE {metrics['tcp_rmse_mm']:.6f} mm", flush=True)
    playlist = OUT / "playlist.txt"
    playlist.write_text("".join(f"file '{path.name}'\n" for path in videos))
    total = OUT / "HAC_B601_RS_multi_view.mp4"
    subprocess.run([ffmpeg(), "-hide_banner", "-loglevel", "error", "-y", "-f", "concat", "-safe", "1",
                    "-i", str(playlist), "-c", "copy", "-movflags", "+faststart", str(total)], check=True)
    save(OUT / "manifest.json", dict(benchmark_lock=report["lock_sha256"], clips=entries, playback=PLAYBACK,
                                     width=W, height=H, fps=FPS, combined=total.name,
                                     combined_sha256=sha256(total.read_bytes()).hexdigest()))


if __name__ == "__main__":
    main()
