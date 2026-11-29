"""Run HAC DE task trials and record the expanded layouts at simulation speed."""

import argparse
from collections.abc import Callable
from dataclasses import asdict, dataclass
from functools import partial
from hashlib import file_digest
import json
from pathlib import Path
import subprocess
import tempfile

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import real_scenarios as tasks, real_scenes as scenes
from .app_session import _make_overview_camera
from .grasp_sim import STATE
from .plant_perturbations import realistic_default_profile
from .render_real_tasks import _ffmpeg_exe

FPS = 25
WIDTH, HEIGHT = 1440, 810
FONT_DIR = Path("/usr/share/fonts/truetype/dejavu")
# Standby posture that clears the overhead view with the TCP close to the base.
REPORT_OBSERVE_Q = np.array([0.461, 0.5257, 1.3392, -1.1626, -0.0243, -0.0088])


@dataclass(frozen=True)
class Trial:
    tag: str
    title: str
    run: Callable[..., dict]
    model: Callable[..., mj.MjModel]


def _trials(profile):
    def heavy(mass):
        return partial(scenes.build_heavy_pick_model, mass_kg=mass, com_offset_m=profile.payload_com_offset_m)

    return (
        Trial("T1", "Phân loại ba vật bằng RGB-D",
              partial(tasks.run_t1_vision_sorting, observe_q=REPORT_OBSERVE_Q), scenes.build_sorting_model),
        Trial("T2", "Gắp và xếp chồng hai khối",
              partial(tasks.run_t2_precision_stacking, observe_q=REPORT_OBSERVE_Q), scenes.build_stacking_model),
        Trial("T3_1p5", "Gắp và chuyển tải lệch tâm 1,5 kg",
              partial(tasks.run_t3_heavy_payload, mass_kg=1.5), heavy(1.5)),
        Trial("T3_0p5", "Gắp và chuyển tải lệch tâm 0,5 kg",
              partial(tasks.run_t3_heavy_payload, mass_kg=0.5), heavy(0.5)),
        Trial("T4", "Gắp chốt và lắp vào ổ",
              partial(tasks.run_t4_peg_in_hole, observe_q=REPORT_OBSERVE_Q),
              partial(scenes.build_peg_in_hole_model, clearance_mm=3.0)),
        Trial("T5", "Lau bề mặt theo quỹ đạo số 8", tasks.run_t5_surface_wiping, scenes.build_wiping_model),
        Trial("T6", "Chuyển vật qua vách cao 18 cm", tasks.run_t6_obstacle_avoidance,
              partial(scenes.build_obstacle_model, wall_height_m=0.18)),
    )


def _run_trial(trial, profile, output, wide):
    name = trial.tag + ("_rong" if wide else "_goc")
    print(f"Run {name}", flush=True)
    result = trial.run(perturbation=profile, wide=wide, record_stride=5 if wide else 0)
    if trial.tag in ("T1", "T2", "T4"):
        result["observation_q_rad"] = REPORT_OBSERVE_Q.tolist()
    states = result.pop("_states", [])
    trace = result.pop("_trace", {})
    if states:
        times, state_vectors, masses, forces = zip(*states)
        np.savez_compressed(
            output / f"{name}.npz", replay_time_s=times, replay_state=state_vectors,
            replay_estimated_kg=masses, replay_table_force_n=forces, **trace,
        )
    (output / f"{name}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def _show_relevant_target(model, task):
    if task == "T1":
        return
    goals = {"T3": tasks.WIDE_HEAVY_TARGET_XY, "T6": tasks.WIDE_OBSTACLE_TARGET_XY}
    goal = goals.get(task)
    for color in ("red", "blue", "yellow"):
        for side in "nsew":
            geom = model.geom(f"{color}_zone_{side}")
            geom.matid[0] = -1
            if color == "blue" and goal is not None:
                geom.pos[:2] += np.asarray(goal) - scenes.BLUE_ZONE_XY
                geom.rgba[:] = (0.07, 0.48, 0.90, 0.85)
            else:
                geom.rgba[3] = 0.0


def _render(trial, profile, output, result):
    name = trial.tag + "_rong"
    model_args = {"wide": True} if not trial.tag.startswith("T3_") else {}
    model = trial.model(friction=profile.object_friction, perturbation=profile, **model_args)
    prefix = trial.tag.split("_")[0]
    _show_relevant_target(model, prefix)
    data = mj.MjData(model)
    model.vis.global_.offwidth = 960
    model.vis.global_.offheight = 720
    overview = _make_overview_camera()
    overview.distance = 1.39

    with np.load(output / f"{name}.npz") as recording:
        times = recording["replay_time_s"]
        state_vectors = recording["replay_state"]
        forces = recording["replay_table_force_n"]
        masses = recording["replay_estimated_kg"]
    clock_times = np.arange(0.0, result["duration_s"], 1.0 / FPS)
    indices = np.minimum(np.searchsorted(times, clock_times), len(times) - 1)
    video = output / f"{name}.mp4"
    next_video = output / f"{name}.tmp.mp4"
    title_font = ImageFont.truetype(str(FONT_DIR / "DejaVuSans-Bold.ttf"), 25)
    label_font = ImageFont.truetype(str(FONT_DIR / "DejaVuSans.ttf"), 18)
    number_font = ImageFont.truetype(str(FONT_DIR / "DejaVuSansMono.ttf"), 18)
    canvas = Image.new("RGB", (WIDTH, HEIGHT), "white")
    draw = ImageDraw.Draw(canvas)
    draw.text((22, 12), f"{prefix}  {trial.title}", font=title_font, fill="#182731")
    draw.text((22, 48), "B601-RS  ·  HAC DE  ·  MuJoCo", font=label_font, fill="#3c4e59")
    draw.line((20, 76, 1420, 76), fill="#bfc9ce", width=1)
    ffmpeg = _ffmpeg_exe()
    args = [ffmpeg, "-nostdin", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
            "-preset", "veryfast", "-crf", "21", "-threads", "3", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(next_video)]
    with mj.Renderer(model, height=720, width=960) as main, mj.Renderer(model, height=360, width=480) as small:
        with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
            try:
                for i in indices:
                    mj.mj_setState(model, data, state_vectors[i], STATE)
                    mj.mj_forward(model, data)
                    main.update_scene(data, camera=overview)
                    canvas.paste(Image.fromarray(main.render()), (0, 90))
                    for camera, top, label in (
                        ("overhead_rgb", 90, "D435i · Trên cao"),
                        ("wrist_rgb", 450, "D405 · Cổ tay"),
                    ):
                        small.update_scene(data, camera=camera)
                        canvas.paste(Image.fromarray(small.render()), (960, top))
                        draw.rectangle((960, top, 1439, top + 30), fill="#1c2730")
                        draw.text((972, top + 3), label, font=label_font, fill="white")
                    draw.rectangle((950, 12, 1420, 68), fill="white")
                    draw.text((962, 13), f"t = {times[i]:05.2f} s", font=number_font, fill="#182731")
                    signal = ""
                    if prefix == "T3":
                        signal = f"Tải ước lượng {masses[i]:.2f} kg"
                    if prefix == "T5":
                        signal = f"Lực pháp tuyến {forces[i]:.1f} N"
                    draw.text((962, 48), signal, font=label_font, fill="#3c4e59")
                    encoder.stdin.write(canvas.tobytes())
            finally:
                encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError(f"Video encoding failed for {name}")
    next_video.replace(video)
    return _verify_video(video, len(indices))


def _verify_video(path, expected_frames):
    args = [_ffmpeg_exe(), "-nostdin", "-v", "error", "-xerror", "-threads", "1", "-i", str(path),
            "-f", "null", "-", "-progress", "pipe:1"]
    progress = subprocess.run(args, capture_output=True, text=True, check=True).stdout
    frames = int([line[6:] for line in progress.splitlines() if line.startswith("frame=")][-1])
    if frames != expected_frames:
        raise ValueError(f"{path.name}: expected {expected_frames} frames, decoded {frames}")
    with path.open("rb") as stream:
        digest = file_digest(stream, "sha256").hexdigest()
    return {"file": path.name, "width": WIDTH, "height": HEIGHT, "fps": FPS,
            "frames": frames, "seconds": frames / FPS, "sha256": digest}


def combine_videos(output, clips):
    video = output / "B601_HAC_DE_quy_dao_mo_rong.mp4"
    with tempfile.NamedTemporaryFile(mode="w", dir=output, suffix=".txt", encoding="utf-8") as paths:
        paths.write("".join(f"file '{clip['file']}'\n" for clip in clips))
        paths.flush()
        subprocess.run([_ffmpeg_exe(), "-nostdin", "-v", "error", "-y", "-f", "concat",
                        "-safe", "1", "-i", paths.name, "-c", "copy", "-movflags", "+faststart",
                        str(video)], check=True)
    return _verify_video(video, sum(clip["frames"] for clip in clips))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--reuse", action="store_true", help="Render from existing JSON and NPZ trial recordings")
    args = parser.parse_args()
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    profile = realistic_default_profile(601)
    report = {"controller": "hac_de", "perturbation": asdict(profile), "trials": []}
    report_path = output / "task_trials.json"
    for trial in _trials(profile):
        row = {"task": trial.tag, "title": trial.title}
        for wide in (False, True):
            layout = "rong" if wide else "goc"
            if args.reuse:
                row[layout] = json.loads((output / f"{trial.tag}_{layout}.json").read_text())
            else:
                row[layout] = _run_trial(trial, profile, output, wide)
        if not row["rong"].get("error"):
            print(f"Render {trial.tag}: {row['rong'].get('duration_s', 0):.2f}s", flush=True)
            row["video"] = _render(trial, profile, output, row["rong"])
        report["trials"].append(row)
        report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    clips = [trial["video"] for trial in report["trials"] if "video" in trial]
    if clips:
        report["video"] = combine_videos(output, clips)
        report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
