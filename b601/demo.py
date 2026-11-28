"""Run the shared upper-layer trajectory with a selectable simulation backend."""

import argparse
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from .evaluate import prepare
from .hac import NativeHac
from .model import ROOT, make_model
from .runtime import PositionServo
from .scenarios import TEST
from .tune import DEFAULT_LIBRARY, build, freeze


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("position", "hac", "adaptive", "hac-refined", "hac-optimized"),
                        default="position")
    parser.add_argument("--trajectory", choices=("joint", "cartesian", "step"), default="joint")
    parser.add_argument("--payload", type=float, help="simulated payload in kg for the load-compensated demos")
    parser.add_argument("--tuning", type=Path, default=ROOT / "artifacts/tuning.json")
    parser.add_argument("--native", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out", type=Path, help="optional output trace in NPZ format")
    args = parser.parse_args()
    load_demo = args.backend in ("adaptive", "hac-refined", "hac-optimized")
    if args.payload is not None and (not load_demo or not 0. <= args.payload <= 5.):
        parser.error("--payload takes a value in [0, 5] for load-compensated backends")
    if load_demo:
        from .adaptive_run import build as build_adaptive, checked_screen, digest, fingerprint, read, WORK_DIR
        from .adaptive_trials import TEST_CASES, prepare as prepare_adaptive

        unit = make_model(1.)
        if args.backend == "hac-optimized":
            from .hac_optimize import SPLITS, WORK_DIR as OPTIMIZED_DIR, freeze as optimize_freeze
            from .hac_refine import build_refined

            locked = read(OPTIMIZED_DIR / "locked.json")
            if locked["run_sha256"] != optimize_freeze()[0]:
                raise ValueError("optimized demo requires the frozen simulation configuration")
            cases = SPLITS["test"]
            backend = build_refined(locked["chosen"]["parameters"], locked["alpha_out"], unit)
        elif args.backend == "hac-refined":
            from .hac_refine import TEST as refined_tests, WORK_DIR as REFINED_DIR, build_refined, freeze as refine_freeze

            locked = read(REFINED_DIR / "locked.json")
            if locked["run_sha256"] != refine_freeze()[0]:
                raise ValueError("refined demo requires the frozen simulation configuration")
            cases = refined_tests
            backend = build_refined(locked["chosen"]["parameters"], locked["alpha_out"], unit)
        else:
            locked = read(WORK_DIR / "locked.json")
            if locked["run_hash"] != digest(dict(fixed=fingerprint(), screen=checked_screen())):
                raise ValueError("adaptive demo requires the frozen simulation configuration")
            cases = TEST_CASES
            backend = build_adaptive("adaptive", locked["rules"]["adaptive"], locked["alpha"], unit)
        kind = {"joint": "segments", "cartesian": "cartesian", "step": "step"}[args.trajectory]
        preset = next(item for item in cases
                      if item.kind == kind and item.payload_kg == 5. and item.next_kg is None)
        trial, = prepare_adaptive([replace(preset, name=f"{args.backend}_demo", payload_kg=args.payload or 0.)])
        if not trial.preflight()["accepted"]:
            raise ValueError("demo reference lacks the required torque reserve")
    elif args.backend == "hac":
        tuning = json.loads(args.tuning.read_text())
        if tuning["fixed"] != freeze():
            raise ValueError("model or control configuration changed after tuning")
        method = tuning["selected_hac"]
        params = tuning["families"][method]["selected"]["parameters"]
        backend = build(method, params, NativeHac(args.native))
    else:
        backend = PositionServo()
    if not load_demo:
        name = {"joint": "joint_segments", "cartesian": "cartesian_line", "step": "smooth_step"}[args.trajectory]
        scenario = next(item for item in TEST if item.name == name)
        trial, = prepare([scenario])
    metrics, trace = trial.run(backend)
    if args.out:
        np.savez_compressed(args.out, **trace)
    print(json.dumps(dict(backend=args.backend, **metrics), indent=2, allow_nan=False))
    return int(bool(metrics.get("issues")) or not metrics["complete"]
               or bool(metrics["unexpected_status_ticks"]) or bool(metrics["contact_ticks"])
               or metrics["actuator_bound_exceeded"])


if __name__ == "__main__":
    raise SystemExit(main())
