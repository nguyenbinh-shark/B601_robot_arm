"""Render multi-view showcase video (overview 3D + D435i + D405 + telemetry HUD) for realistic tasks."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .app_session import _make_overview_camera
from .grasp_sim import STATE
from .model import ROOT
from .plant_perturbations import realistic_default_profile
from .real_scenarios import (
    run_t1_vision_sorting,
    run_t2_precision_stacking,
    run_t3_heavy_payload,
    run_t4_peg_in_hole,
    run_t5_surface_wiping,
    run_t6_obstacle_avoidance,
)
from .real_scenes import (
    build_heavy_pick_model,
    build_obstacle_model,
    build_peg_in_hole_model,
    build_sorting_model,
    build_stacking_model,
    build_wiping_model,
)

OUT = ROOT / "artifacts" / "real_tasks"
W, H = 1280, 560
FPS = 24
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
MONO_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"


def _ffmpeg_exe() -> str:
    found = shutil.which("ffmpeg")
    if found:
        return found
    tmp_bins = sorted(Path("/tmp/b601_video_deps/imageio_ffmpeg/binaries").glob("ffmpeg*"))
    if tmp_bins:
        return str(tmp_bins[0])
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def _load_font(path: str, size: int):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def _render_clip_frames(
    model: mj.MjModel,
    states: list,
    title: str,
    subtitle: str,
    *,
    max_frames: int = 96,
) -> list[bytes]:
    data = mj.MjData(model)
    overview_cam = _make_overview_camera()
    font_h = _load_font(FONT_PATH, 20)
    font_s = _load_font(MONO_PATH, 14)

    if len(states) > max_frames:
        indices = np.linspace(0, len(states) - 1, max_frames, dtype=int)
        chosen = [states[i] for i in indices]
    else:
        chosen = states

    frames_rgb: list[bytes] = []
    with mj.Renderer(model, height=480, width=640) as r_big, mj.Renderer(model, height=240, width=320) as r_sub:
        for t_s, state_vec, est_kg, tbl_f in chosen:
            mj.mj_setState(model, data, np.asarray(state_vec, dtype=np.float64), STATE)
            mj.mj_forward(model, data)

            r_big.update_scene(data, camera=overview_cam)
            img_ov = Image.fromarray(r_big.render())

            r_sub.update_scene(data, camera="overhead_rgb")
            img_d435 = Image.fromarray(r_sub.render())

            r_sub.update_scene(data, camera="wrist_rgb")
            img_d405 = Image.fromarray(r_sub.render())

            canvas = Image.new("RGB", (W, H), (15, 23, 42))
            canvas.paste(img_ov, (0, 80))
            canvas.paste(img_d435, (640, 80))
            canvas.paste(img_d405, (960, 80))
            # Right lower status panel (640 x 240)
            draw = ImageDraw.Draw(canvas)
            draw.rectangle([(640, 320), (1280, 560)], fill=(22, 33, 52))
            draw.text((20, 14), title, fill=(241, 245, 249), font=font_h)
            draw.text((20, 44), subtitle, fill=(148, 163, 184), font=font_s)
            draw.text((656, 86), "D435i Overhead RGB", fill=(56, 189, 248), font=font_s)
            draw.text((976, 86), "D405 Wrist RGB", fill=(52, 211, 153), font=font_s)
            draw.text((665, 345), f"Controller : HAC DE C++17 (250 Hz)", fill=(226, 232, 240), font=font_s)
            draw.text((665, 375), f"Sim Time   : {t_s:6.2f} s", fill=(226, 232, 240), font=font_s)
            draw.text((665, 405), f"Est Payload: {est_kg:6.3f} kg", fill=(250, 204, 21), font=font_s)
            draw.text((665, 435), f"Table Force: {tbl_f:6.2f} N", fill=(167, 243, 208), font=font_s)
            draw.text((665, 475), "Sim-to-Real Perturbations: ACTIVE (MuJoCo 4.0.1)", fill=(148, 163, 184), font=font_s)
            frames_rgb.append(canvas.tobytes())
    return frames_rgb


def render_showcase(out_dir: Path = OUT) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    pert = realistic_default_profile(601)
    stride = 12  # ~20.8 Hz raw -> subsampled to <=96 frames per clip

    clips_spec = [
        (
            "T1 · Vision-Guided Multi-Object Sorting (D435i + D405)",
            lambda: run_t1_vision_sorting("hac_de", seed=601, perturbation=pert, record_stride=stride),
            build_sorting_model(seed=601, friction=0.60, perturbation=pert),
        ),
        (
            "T2 · Precision Stacking (Blue Block onto Red Cube)",
            lambda: run_t2_precision_stacking("hac_de", seed=602, perturbation=pert, record_stride=stride),
            build_stacking_model(seed=602, friction=0.65, perturbation=pert),
        ),
        (
            "T3 · Heavy Payload 1.5 kg + Off-Center COM + Mass Observer",
            lambda: run_t3_heavy_payload("hac_de", mass_kg=1.5, gripper_force_limit=60.0, perturbation=pert, record_stride=stride),
            build_heavy_pick_model(mass_kg=1.5, com_offset_m=pert.payload_com_offset_m, friction=pert.object_friction or 0.70, perturbation=pert),
        ),
        (
            "T4 · Contact-Rich Peg-in-Hole (3 mm Clearance + contact_freeze)",
            lambda: run_t4_peg_in_hole("hac_de", clearance_mm=3.0, perturbation=pert, record_stride=stride),
            build_peg_in_hole_model(clearance_mm=3.0, friction=pert.object_friction or 0.45, perturbation=pert),
        ),
        (
            "T5 · Tabletop Figure-8 Wiping (contact_freeze)",
            lambda: run_t5_surface_wiping("hac_de", perturbation=pert, record_stride=stride),
            build_wiping_model(friction=pert.object_friction or 0.40, perturbation=pert),
        ),
        (
            "T6 · Obstacle Avoidance (18 cm Wall, RRT-Connect)",
            lambda: run_t6_obstacle_avoidance("hac_de", wall_height_m=0.18, perturbation=pert, record_stride=stride),
            build_obstacle_model(wall_height_m=0.18, friction=pert.object_friction or 0.60, perturbation=pert),
        ),
    ]

    all_frames: list[bytes] = []
    clip_stats = []
    for title, runner_fn, model in clips_spec:
        res = runner_fn()
        states = res.get("_states", [])
        subtitle = f"success={res.get('success')} | joint_rmse={res.get('joint_rmse_rad', 0.0):.4f} rad | peak_rated={res.get('peak_rated_fraction', 0.0)*100:.1f}%"
        frames = _render_clip_frames(model, states, title, subtitle, max_frames=72)
        all_frames.extend(frames)
        clip_stats.append({"title": title, "success": bool(res.get("success")), "frames": len(frames)})
        print(f"Rendered {title}: {len(frames)} frames", flush=True)

    mp4_path = out_dir / "real_tasks_showcase.mp4"
    exe = _ffmpeg_exe()
    cmd = [
        exe, "-hide_banner", "-loglevel", "error", "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
        "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(mp4_path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for raw in all_frames:
        proc.stdin.write(raw)
    proc.stdin.close()
    rc = proc.wait()
    if rc != 0:
        raise RuntimeError(f"ffmpeg exited with code {rc}")

    # Decode-verify every frame directly with ffmpeg rawvideo pipe.
    dec = subprocess.run(
        [exe, "-hide_banner", "-loglevel", "error", "-i", str(mp4_path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
        capture_output=True,
        check=True,
    )
    frame_bytes = W * H * 3
    decoded_count = len(dec.stdout) // frame_bytes

    verification = {
        "video_path": str(mp4_path),
        "width": W,
        "height": H,
        "fps": FPS,
        "expected_frames": len(all_frames),
        "decoded_frames": decoded_count,
        "frame_match": (len(dec.stdout) % frame_bytes == 0) and (decoded_count == len(all_frames)),
        "size_bytes": mp4_path.stat().st_size,
        "sha256": sha256(mp4_path.read_bytes()).hexdigest(),
        "clips": clip_stats,
    }
    (out_dir / "video_verification.json").write_text(json.dumps(verification, indent=2) + "\n")
    return verification


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args()
    ver = render_showcase(args.out)
    print(json.dumps(ver, indent=2))


if __name__ == "__main__":
    main()
