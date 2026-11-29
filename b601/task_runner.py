"""Unified CLI & benchmark runner for B601-RS realistic scenarios (T1-T7) and Domain Randomization (T8)."""

import argparse
import json
from pathlib import Path
import time

import numpy as np

from .model import ROOT
from .plant_perturbations import PerturbationProfile, realistic_default_profile, sample_random_profile
from .real_scenarios import (
    run_t1_vision_sorting,
    run_t2_precision_stacking,
    run_t3_heavy_payload,
    run_t4_peg_in_hole,
    run_t5_surface_wiping,
    run_t6_obstacle_avoidance,
    run_t7_hil_fault_drill,
)

DEFAULT_OUT = ROOT / "artifacts" / "real_tasks"


def run_scenarios_t1_t7(
    scenarios: tuple[str, ...],
    controllers: tuple[str, ...],
    out_dir: Path,
    *,
    realistic_perturbations: bool = True,
) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    pert = realistic_default_profile(601) if realistic_perturbations else None
    results = []

    for ctrl in controllers:
        if "t1" in scenarios:
            print(f"[T1] Vision sorting ({ctrl})...", flush=True)
            results.append(run_t1_vision_sorting(ctrl, seed=601, perturbation=pert))
        if "t2" in scenarios:
            print(f"[T2] Precision stacking ({ctrl})...", flush=True)
            results.append(run_t2_precision_stacking(ctrl, seed=602, perturbation=pert))
        if "t3" in scenarios:
            for mass_kg, cap_n in ((0.5, 60.0), (1.5, 60.0), (2.5, 60.0)):
                print(f"[T3] Heavy payload {mass_kg} kg ({ctrl}, cap {cap_n} N)...", flush=True)
                results.append(run_t3_heavy_payload(ctrl, mass_kg=mass_kg, gripper_force_limit=cap_n, perturbation=pert))
            if ctrl == "hac_de":
                # Baseline 8 N cap negative control at 1.5 kg (proves gripper force limit physics).
                print("[T3] Heavy 1.5 kg negative control (8 N baseline cap)...", flush=True)
                results.append(run_t3_heavy_payload(ctrl, mass_kg=1.5, gripper_force_limit=8.0, perturbation=pert))
        if "t4" in scenarios:
            print(f"[T4] Peg-in-hole ({ctrl})...", flush=True)
            results.append(run_t4_peg_in_hole(ctrl, clearance_mm=3.0, perturbation=pert))
        if "t5" in scenarios:
            print(f"[T5] Surface wiping ({ctrl})...", flush=True)
            results.append(run_t5_surface_wiping(ctrl, perturbation=pert))
        if "t6" in scenarios:
            print(f"[T6] Obstacle avoidance ({ctrl})...", flush=True)
            results.append(run_t6_obstacle_avoidance(ctrl, wall_height_m=0.18, perturbation=pert))
        if "t7" in scenarios:
            print(f"[T7] HIL CAN fault drill ({ctrl})...", flush=True)
            plot_path = (out_dir / "fault_recovery.png") if ctrl == "hac_de" else None
            results.append(run_t7_hil_fault_drill(ctrl, plot_path=plot_path))

    passed = sum(1 for r in results if r.get("success"))
    report = {
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "realistic_perturbations": realistic_perturbations,
        "summary": {
            "total_runs": len(results),
            "passed_runs": passed,
            "failed_runs": len(results) - passed,
        },
        "results": results,
    }
    (out_dir / "scenarios_t1_t7.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    return report


def run_domain_randomization_t8(
    out_dir: Path,
    *,
    num_cases: int = 20,
    controllers: tuple[str, ...] = ("hac_de",),
) -> dict:
    """T8: Monte Carlo & boundary sweep across friction, damping, mass, camera & CAN perturbations."""
    out_dir.mkdir(parents=True, exist_ok=True)
    # Build 20 deterministic cases: nominal + single-axis stress + random samples.
    configs: list[tuple[str, PerturbationProfile]] = [
        ("nominal_clean", PerturbationProfile(seed=800, object_friction=0.65)),
        ("coulomb_0.15", PerturbationProfile(seed=801, coulomb_friction_nm=(0.15,) * 6, object_friction=0.60)),
        ("coulomb_0.30", PerturbationProfile(seed=802, coulomb_friction_nm=(0.30,) * 6, object_friction=0.60)),
        ("coulomb_0.45", PerturbationProfile(seed=803, coulomb_friction_nm=(0.45,) * 6, object_friction=0.60)),
        ("mu_low_0.35", PerturbationProfile(seed=804, object_friction=0.35)),
        ("mu_med_0.50", PerturbationProfile(seed=805, object_friction=0.50)),
        ("cam_err_2mm_0.5deg", PerturbationProfile(seed=806, object_friction=0.60, camera_extrinsic_pos_err_m=0.002, camera_extrinsic_rot_err_deg=0.5)),
        ("cam_err_4mm_1.0deg", PerturbationProfile(seed=807, object_friction=0.60, camera_extrinsic_pos_err_m=0.004, camera_extrinsic_rot_err_deg=1.0)),
        ("jitter_1.5ms", PerturbationProfile(seed=808, object_friction=0.60, loop_jitter_ms=1.5)),
        ("damping_mass_mismatch", PerturbationProfile(seed=809, damping_scale=(0.65,) * 6, link_mass_scale=1.10, object_friction=0.60)),
    ]
    for i in range(max(0, num_cases - len(configs))):
        stress = 0.6 + 0.1 * (i % 6)
        configs.append((f"mc_{i:02d}_s{stress:.1f}", sample_random_profile(810 + i, stress_level=stress)))

    rows = []
    for ctrl in controllers:
        for label, prof in configs:
            print(f"[T8] {ctrl} | {label}...", flush=True)
            t1 = run_t1_vision_sorting(ctrl, seed=prof.seed, perturbation=prof)
            t3 = run_t3_heavy_payload(ctrl, mass_kg=1.0, gripper_force_limit=60.0, perturbation=prof)
            rows.append({
                "case": label,
                "controller": ctrl,
                "profile": prof.to_dict(),
                "t1_success": bool(t1["success"]),
                "t1_place_max_mm": float(max(v["placement_error_mm"] for v in t1["objects"].values())),
                "t1_peak_rated": float(t1["peak_rated_fraction"]),
                "t3_1kg_success": bool(t3["success"]),
                "t3_place_err_mm": float(t3["placement_error_mm"]),
                "t3_observer_carry_kg": float(t3["observer_carry_kg"]),
                "t3_peak_rated": float(t3["peak_rated_fraction"]),
            })

    # Plot Domain Randomization results.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    hac_rows = [r for r in rows if r["controller"] == "hac_de"] or rows
    labels = [r["case"] for r in hac_rows]
    t1_vals = [1.0 if r["t1_success"] else 0.0 for r in hac_rows]
    t3_vals = [1.0 if r["t3_1kg_success"] else 0.0 for r in hac_rows]
    mat = np.array([t1_vals, t3_vals])

    fig, ax = plt.subplots(figsize=(max(8.5, 0.48 * len(labels)), 3.2), dpi=140)
    ax.imshow(mat, aspect="auto", cmap="RdYlGn", vmin=0.0, vmax=1.0)
    ax.set_yticks([0, 1])
    ax.set_yticklabels(["T1 Vision Sort", "T3 Heavy 1.0 kg"])
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=42, ha="right", fontsize=7.5)
    for r_i in range(2):
        for c_i, row in enumerate(hac_rows):
            txt = "PASS" if mat[r_i, c_i] > 0.5 else "FAIL"
            ax.text(c_i, r_i, txt, ha="center", va="center", fontsize=6.5, fontweight="bold", color="#0f172a")
    ax.set_title("T8 Sim-to-Real Domain Randomization Envelope (HAC DE C++17)")
    fig.tight_layout()
    plot_path = out_dir / "domain_randomization.png"
    fig.savefig(plot_path)
    plt.close(fig)

    report = {
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "total_configs": len(configs),
        "t1_pass_count": sum(1 for r in hac_rows if r["t1_success"]),
        "t3_pass_count": sum(1 for r in hac_rows if r["t3_1kg_success"]),
        "plot": str(plot_path),
        "rows": rows,
    }
    (out_dir / "domain_randomization.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", default="all", help="Comma list from t1..t8 or 'all'")
    parser.add_argument("--controllers", default="position,hac_de")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--no-perturb", action="store_true")
    parser.add_argument("--t8-cases", type=int, default=20)
    args = parser.parse_args()

    raw = args.scenarios.lower().strip()
    if raw == "all":
        selected = ("t1", "t2", "t3", "t4", "t5", "t6", "t7", "t8")
    else:
        selected = tuple(s.strip() for s in raw.split(",") if s.strip())
    ctrls = tuple(c.strip() for c in args.controllers.split(",") if c.strip())

    t1_t7 = tuple(s for s in selected if s in ("t1", "t2", "t3", "t4", "t5", "t6", "t7"))
    if t1_t7:
        rep = run_scenarios_t1_t7(t1_t7, ctrls, args.out, realistic_perturbations=not args.no_perturb)
        print("T1-T7 summary:", json.dumps(rep["summary"], indent=2), flush=True)
    if "t8" in selected:
        rep8 = run_domain_randomization_t8(args.out, num_cases=args.t8_cases, controllers=("hac_de",))
        print("T8 summary:", json.dumps({k: rep8[k] for k in ("total_configs", "t1_pass_count", "t3_pass_count")}, indent=2), flush=True)


if __name__ == "__main__":
    main()
