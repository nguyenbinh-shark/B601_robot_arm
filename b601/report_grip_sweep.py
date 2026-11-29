"""Vary gripper effort and finger friction on the same T3 reference in MuJoCo."""

import argparse
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path

import numpy as np

from . import real_scenarios as scenarios, real_scenes as scenes
from .plant_perturbations import realistic_default_profile
from .report_task_video import Trial
from .report_tracking import _record, _score_payload

MASSES_KG = (2.0, 3.0, 4.0, 5.0)
CONDITIONS = ((60., 0.60), (120., 0.60), (60., 0.90), (120., 0.90))


def trials(profile):
    for mass in MASSES_KG:
        for force, friction in CONDITIONS:
            name = f"T3_{mass:g}kg_F{force:g}_mu{friction * 100:.0f}"
            yield mass, force, friction, Trial(
                name, f"Chuyển tải {mass:g} kg",
                partial(scenarios.run_t3_heavy_payload, mass_kg=mass, gripper_force_limit=force,
                        finger_sliding_friction=friction, fixed_reference=True),
                partial(scenes.build_heavy_pick_model, mass_kg=mass,
                        com_offset_m=profile.payload_com_offset_m, finger_sliding_friction=friction),
            )


def run(output: Path):
    output.mkdir(parents=True, exist_ok=True)
    profile = realistic_default_profile(601)
    results = []
    reference = None
    for mass, force, friction, trial in trials(profile):
        result = _record(trial, profile, output)
        _score_payload(trial, profile, output, result)
        result["finger_sliding_friction"] = friction
        result["gripper_position_gain_n_per_m"] = max(500., 50. * force)
        with np.load(output / result["recording"]) as trace:
            values = (trace["tracking_time_s"], trace["tracking_reference_xyz_m"])
            if reference is None:
                reference = values
            elif not all(np.array_equal(a, b) for a, b in zip(values, reference, strict=True)):
                raise ValueError(f"{trial.tag}: reference differs from the baseline")
        results.append(result)
        print(f"{trial.tag}: success={result['success']}, lift={result['lift_height_mm']:.2f} mm, "
              f"placement={result['placement_error_mm']:.2f} mm", flush=True)
    report = {
        "controller": "hac_de",
        "perturbation": asdict(profile),
        "reference_identical": True,
        "trial_count": len(results),
        "results": results,
    }
    (output/"grip_sweep.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    run(args.out)


if __name__ == "__main__":
    main()
