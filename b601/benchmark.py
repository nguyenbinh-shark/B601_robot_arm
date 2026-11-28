"""Held-out simulation benchmark with measured traces for every controller."""

import argparse
import hashlib
import json
import platform
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

from .evaluate import prepare, score
from .hac import NativeHac
from .model import ROOT
from .scenarios import TEST
from .tune import DEFAULT_LIBRARY, METHODS, build, freeze, write_json

LABELS = dict(hac_base="HAC gốc", hac_rules="HAC điều chỉnh luật", hac_semantics="HAC điều chỉnh ngữ nghĩa",
              hac_combined="HAC kết hợp", pd="PD momen", position="Servo vị trí")
NOMINAL_LIMITS = dict(joint_rmse_rad=.018, tcp_rmse_mm=18.)
PAYLOAD_LIMITS = dict(joint_rmse_rad=.045, tcp_rmse_mm=75.)


def issues(metric):
    limits = PAYLOAD_LIMITS if metric["scenario"]["payload_kg"] else NOMINAL_LIMITS
    failed = [metric_key for metric_key, limit in limits.items() if metric[metric_key] > limit]
    failed.extend(key for key in ("unexpected_status_ticks", "contact_ticks", "joint_limit_ticks",
                                  "velocity_limit_ticks", "actuator_bound_exceeded") if metric[key])
    if not metric["complete"]:
        failed.append("incomplete")
    if metric["step"] and metric["step"]["settled_after_ramp_s"] is None:
        failed.append("not_settled")
    return failed


def summary(results, times):
    nominal = [m for m in results.values() if not m["scenario"]["severe"]]
    each = lambda key: [m[key] for m in nominal]
    return dict(cases_passed=sum(not m["issues"] for m in nominal), cases_total=len(nominal),
                mean_score=float(np.mean(each("score"))),
                mean_joint_rmse_rad=float(np.mean(each("joint_rmse_rad"))),
                mean_tcp_rmse_mm=float(np.mean(each("tcp_rmse_mm"))),
                mean_torque_rate_rms_nm_s=float(np.mean(each("torque_rate_rms_nm_s"))),
                mean_above_rated_fraction=float(np.mean(each("above_rated_fraction"))),
                controller_us=dict(zip(("p50", "p95", "p99", "max"),
                                       np.percentile(times, [50, 95, 99, 100]).tolist(), strict=True)))


def plot(report, traces, destination):
    chosen = report["selected_hac"]
    displays = tuple(dict.fromkeys((chosen, "hac_base", "pd", "position")))
    colors = ["#13657c", "#ad5529", "#3f735b", "#635094"]
    cases = (("cartesian_line", "Đường thẳng TCP"), ("payload_0p8kg", "Tải giả định 0,8 kg"),
             ("delay_24ms", "Trễ lệnh 24 ms"))
    fig, axes = plt.subplots(2, 3, figsize=(12, 6), sharex="col")
    for column, (key, title) in enumerate(cases):
        for method, color in zip(displays, colors, strict=True):
            tr = traces[method][key]
            error = np.linalg.norm(tr["tcp"] - tr["target_tcp"], axis=1) * 1000.
            axes[0, column].plot(tr["time"], error, color=color, label=LABELS[method], lw=1.3)
            axes[1, column].plot(tr["time"], tr["applied_torque"][:, 1], color=color, lw=1.3)
        axes[0, column].set_title(title, loc="left")
        axes[1, column].set_xlabel("Thời gian mô phỏng (s)")
        for axis in axes[:, column]:
            axis.grid(alpha=.18)
            axis.spines[["right", "top"]].set_visible(False)
    axes[0, 0].set_ylabel("Sai số TCP (mm)")
    axes[1, 0].set_ylabel("Momen khớp J2 (N·m)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=4, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, .92))
    fig.savefig(destination, dpi=165, bbox_inches="tight")
    plt.close(fig)


def benchmark(tuning, native, destination):
    if tuning["fixed"] != freeze():
        raise ValueError("model or control configuration changed after tuning")
    trials = prepare(TEST)
    chosen = tuning["selected_hac"]
    results, traces, summaries = {}, {}, {}
    for method in METHODS:
        backend = build(method, tuning["families"][method]["selected"]["parameters"], native)
        results[method], traces[method] = {}, {}
        times = []
        for trial in trials:
            metric, trace = trial.run(backend)
            case = trial.scenario.name
            metric["issues"] = issues(metric)
            metric["score"] = score(metric)
            results[method][case], traces[method][case] = metric, trace
            if not trial.scenario.severe:
                times.append(trace["controller_us"])
        summaries[method] = summary(results[method], np.concatenate(times))
        row = summaries[method]
        print(f"{method}: {row['cases_passed']}/{row['cases_total']}, "
              f"RMSE joint {row['mean_joint_rmse_rad']:.6f} rad, TCP {row['mean_tcp_rmse_mm']:.3f} mm",
              flush=True)
    detected_stress_failure = all(
        bool(results[chosen][trial.scenario.name]["issues"]) for trial in trials if trial.scenario.severe)
    gate_passed = (summaries[chosen]["cases_passed"] == summaries[chosen]["cases_total"]
                   and detected_stress_failure)
    report = dict(selected_hac=chosen, software=dict(mujoco=mujoco.__version__, numpy=np.__version__,
                  python=platform.python_version(), platform=platform.platform()),
                  limits=dict(no_payload=NOMINAL_LIMITS, with_payload=PAYLOAD_LIMITS),
                  stress_failure_detected=detected_stress_failure, passed=gate_passed,
                  summaries=summaries, cases=results)
    destination.mkdir(exist_ok=True, parents=True)
    packed = {f"{method}/{case}/{key}": value
              for method, cases in traces.items() for case, trace in cases.items() for key, value in trace.items()}
    np.savez_compressed(destination / "benchmark_traces.npz", **packed)
    plot(report, traces, destination / "benchmark.png")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tuning", type=Path, default=ROOT / "artifacts/tuning.json")
    parser.add_argument("--native", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--outdir", type=Path, default=ROOT / "artifacts")
    args = parser.parse_args()
    payload = args.tuning.read_bytes()
    report = benchmark(json.loads(payload), NativeHac(args.native), args.outdir)
    report["tuning_sha256"] = hashlib.sha256(payload).hexdigest()
    write_json(args.outdir / "benchmark.json", report)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
