"""Dual RealSense (D405 + D435i) discovery, RGB-D capture, point cloud, and hand-eye CLI."""

import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .camera_config import (
    DEFAULT_CAMERA_CONFIG_PATH,
    CameraRole,
    DualCameraConfig,
    load_camera_config,
    save_camera_config,
)
from .hand_eye import calibrate_from_samples
from .hw_camera import (
    NativeRealSense,
    RealSenseCamera,
    RgbdFrame,
    depth_to_pointcloud,
    match_timestamp_stream,
)
from .model import ROOT

HARDWARE_ARTIFACTS = ROOT / "artifacts" / "hardware"


def discover_devices(bridge: NativeRealSense | None = None) -> dict:
    """Query connected Intel RealSense cameras without opening video streams."""
    client = NativeRealSense() if bridge is None else bridge
    devices = client.list_devices()
    wrist_candidates = [d.serial for d in devices if d.inferred_model == "D405"]
    overhead_candidates = [d.serial for d in devices if d.inferred_model in ("D435i", "D435")]
    return {
        "count": len(devices),
        "devices": [asdict(d) for d in devices],
        "suggested_serials": {
            "wrist_d405": wrist_candidates[0] if wrist_candidates else "",
            "overhead_d435i": overhead_candidates[0] if overhead_candidates else "",
        },
        "usb3_all_ok": all(not d.usb_warning for d in devices),
    }


def summarize_rgbd_capture(
    wrist_frames: list[RgbdFrame],
    overhead_frames: list[RgbdFrame],
    config: DualCameraConfig,
) -> dict:
    """Summarize RGB-D frame rates, valid depth coverage, and inter-camera skew."""
    summary = {"cameras": {}, "inter_camera_sync": None}
    for role_name, frames in (("wrist_camera", wrist_frames), ("overhead_camera", overhead_frames)):
        if not frames:
            continue
        ts = np.array([f.host_timestamp_s for f in frames], dtype=np.float64)
        hz = float(1.0 / np.median(np.diff(ts))) if len(ts) >= 2 else 0.0
        valid_fracs = []
        d_mins = []
        d_maxs = []
        for frame in frames:
            finite = frame.depth_m[np.isfinite(frame.depth_m)]
            valid_fracs.append(float(finite.size / frame.depth_m.size))
            if finite.size:
                d_mins.append(float(finite.min()))
                d_maxs.append(float(finite.max()))
        intr = frames[-1].intrinsics
        summary["cameras"][role_name] = {
            "frames": len(frames),
            "measured_hz": hz,
            "width": intr.width,
            "height": intr.height,
            "depth_scale_m": intr.depth_scale_m,
            "intrinsics_source": intr.source,
            "valid_depth_fraction_mean": float(np.mean(valid_fracs)),
            "depth_min_m": min(d_mins) if d_mins else None,
            "depth_max_m": max(d_maxs) if d_maxs else None,
        }
    if wrist_frames and overhead_frames:
        matched, unmatched = match_timestamp_stream(
            [f.host_timestamp_s for f in wrist_frames],
            [f.host_timestamp_s for f in overhead_frames],
            config.max_inter_camera_skew_s,
        )
        skews_ms = [abs(skew) * 1000.0 for _, _, skew in matched]
        summary["inter_camera_sync"] = {
            "matched_pairs": len(matched),
            "unmatched_wrist": len(unmatched),
            "max_skew_ms": max(skews_ms) if skews_ms else None,
            "mean_skew_ms": float(np.mean(skews_ms)) if skews_ms else None,
            "threshold_ms": config.max_inter_camera_skew_s * 1000.0,
        }
    return summary


def save_rgbd_bundle(
    out_prefix: Path,
    wrist_frames: list[RgbdFrame],
    overhead_frames: list[RgbdFrame],
    config: DualCameraConfig,
) -> dict:
    """Save synchronized RGB-D arrays, summary JSON, and visual preview PNG."""
    out_prefix = Path(out_prefix)
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    arrays = {}
    for prefix, frames in (("wrist", wrist_frames), ("overhead", overhead_frames)):
        if not frames:
            continue
        arrays[f"{prefix}_host_ts"] = np.array([f.host_timestamp_s for f in frames], dtype=np.float64)
        arrays[f"{prefix}_hw_ts_ms"] = np.array([f.hw_timestamp_ms for f in frames], dtype=np.float64)
        arrays[f"{prefix}_rgb"] = np.stack([f.rgb for f in frames], axis=0)
        arrays[f"{prefix}_depth_m"] = np.stack([f.depth_m for f in frames], axis=0)

    npz_path = out_prefix.with_suffix(".npz")
    np.savez_compressed(npz_path, **arrays)

    summary = summarize_rgbd_capture(wrist_frames, overhead_frames, config)
    summary["npz_path"] = str(npz_path)

    panels = [(label, frames[-1]) for label, frames in (("D405 Wrist", wrist_frames), ("D435i Overhead", overhead_frames)) if frames]
    if panels:
        fig, axes = plt.subplots(len(panels), 2, figsize=(10, 4 * len(panels)), squeeze=False)
        for row_idx, (title, frame) in enumerate(panels):
            axes[row_idx, 0].imshow(frame.rgb)
            axes[row_idx, 0].set_title(f"{title} RGB ({frame.rgb.shape[1]}x{frame.rgb.shape[0]})")
            axes[row_idx, 0].axis("off")
            im = axes[row_idx, 1].imshow(frame.depth_m, cmap="viridis")
            axes[row_idx, 1].set_title(f"{title} Depth (m)")
            axes[row_idx, 1].axis("off")
            fig.colorbar(im, ax=axes[row_idx, 1], fraction=0.046, pad=0.04)
        fig.tight_layout()
        png_path = out_prefix.with_suffix(".png")
        fig.savefig(png_path, dpi=120)
        plt.close(fig)
        summary["preview_png"] = str(png_path)

    summary_path = out_prefix.with_suffix(".summary.json")
    summary_path.write_text(json.dumps(summary, indent=2) + "\n")
    summary["summary_path"] = str(summary_path)
    return summary


def run_calibrate_cli(
    samples_path: Path,
    role: CameraRole,
    config_path: Path,
    *,
    write_config: bool = False,
    out_path: Path | None = None,
) -> dict:
    """Calibrate wrist or overhead extrinsics from a JSON samples file."""
    cfg = load_camera_config(config_path)
    cam_cfg = cfg.wrist if role == CameraRole.WRIST else cfg.overhead
    samples = json.loads(Path(samples_path).read_text())
    res, extrinsics = calibrate_from_samples(samples, cam_cfg.mount_type)

    updated_path = None
    if write_config:
        new_cam = replace(cam_cfg, extrinsics=extrinsics)
        new_cfg = replace(cfg, wrist=new_cam) if role == CameraRole.WRIST else replace(cfg, overhead=new_cam)
        updated_path = str(save_camera_config(new_cfg, config_path))

    report = {
        "role": role.value,
        "mount_type": res.mount_type.value,
        "parent_frame": res.parent_frame,
        "child_frame": res.child_frame,
        "num_samples": res.num_samples,
        "translation_rmse_mm": res.translation_rmse_mm,
        "rotation_rmse_deg": res.rotation_rmse_deg,
        "max_translation_err_mm": res.max_translation_err_mm,
        "max_rotation_err_deg": res.max_rotation_err_deg,
        "extrinsics": asdict(extrinsics),
        "updated_config_path": updated_path,
    }
    if out_path is not None:
        out_path = Path(out_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2) + "\n")
    return report


def check_pointcloud_npz(npz_path: Path, config_path: Path, stride: int = 4) -> dict:
    """Back-project the last frame of each camera stored in an NPZ capture."""
    cfg = load_camera_config(config_path)
    report = {}
    with np.load(npz_path) as data:
        for prefix, cam_cfg in (("wrist", cfg.wrist), ("overhead", cfg.overhead)):
            rgb_key, depth_key = f"{prefix}_rgb", f"{prefix}_depth_m"
            if rgb_key not in data or depth_key not in data:
                continue
            pts, _colors = depth_to_pointcloud(
                data[rgb_key][-1],
                data[depth_key][-1],
                cam_cfg.intrinsics,
                cam_cfg.extrinsics,
                stride=stride,
            )
            report[cam_cfg.role.value] = {
                "frame": cam_cfg.extrinsics.parent_frame,
                "extrinsics_verified": cam_cfg.extrinsics.verified,
                "points": int(len(pts)),
                "bbox_min_m": pts.min(axis=0).tolist() if len(pts) else None,
                "bbox_max_m": pts.max(axis=0).tolist() if len(pts) else None,
            }
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("discover", help="List connected RealSense D405/D435i cameras")

    p_cap = sub.add_parser("capture-rgbd", help="Grab aligned RGB-D frames from configured cameras")
    p_cap.add_argument("--config", type=Path, default=DEFAULT_CAMERA_CONFIG_PATH)
    p_cap.add_argument("--roles", default="wrist,overhead", help="Comma-separated: wrist,overhead")
    p_cap.add_argument("--frames", type=int, default=15)
    p_cap.add_argument("--out", type=Path, default=HARDWARE_ARTIFACTS / "camera_smoke")

    p_cal = sub.add_parser("calibrate-hand-eye", help="Solve eye-in-hand / eye-to-hand extrinsics")
    p_cal.add_argument("--samples", type=Path, required=True)
    p_cal.add_argument("--role", choices=(CameraRole.WRIST.value, CameraRole.OVERHEAD.value), required=True)
    p_cal.add_argument("--config", type=Path, default=DEFAULT_CAMERA_CONFIG_PATH)
    p_cal.add_argument("--write", action="store_true", help="Write calibrated extrinsics into config JSON")
    p_cal.add_argument("--out", type=Path)

    p_pc = sub.add_parser("pointcloud-check", help="Verify 3D back-projection on saved RGB-D NPZ")
    p_pc.add_argument("--npz", type=Path, required=True)
    p_pc.add_argument("--config", type=Path, default=DEFAULT_CAMERA_CONFIG_PATH)
    p_pc.add_argument("--stride", type=int, default=4)

    args = parser.parse_args()
    if args.command == "discover":
        print(json.dumps(discover_devices(), indent=2))
        return 0
    if args.command == "capture-rgbd":
        cfg = load_camera_config(args.config)
        roles = {item.strip() for item in args.roles.split(",") if item.strip()}
        bridge = NativeRealSense()
        wrist_frames: list[RgbdFrame] = []
        overhead_frames: list[RgbdFrame] = []
        w_cam = RealSenseCamera(cfg.wrist, bridge) if "wrist" in roles else None
        o_cam = RealSenseCamera(cfg.overhead, bridge) if "overhead" in roles else None
        try:
            if w_cam is not None:
                w_cam.open()
            if o_cam is not None:
                o_cam.open()
            for _ in range(args.frames):
                if w_cam is not None:
                    wrist_frames.append(w_cam.grab())
                if o_cam is not None:
                    overhead_frames.append(o_cam.grab())
        finally:
            if w_cam is not None:
                w_cam.close()
            if o_cam is not None:
                o_cam.close()
        res = save_rgbd_bundle(args.out, wrist_frames, overhead_frames, cfg)
        print(json.dumps(res, indent=2))
        return 0
    if args.command == "calibrate-hand-eye":
        res = run_calibrate_cli(
            args.samples, CameraRole(args.role), args.config, write_config=args.write, out_path=args.out,
        )
        print(json.dumps(res, indent=2))
        return 0
    if args.command == "pointcloud-check":
        res = check_pointcloud_npz(args.npz, args.config, stride=args.stride)
        print(json.dumps(res, indent=2))
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
