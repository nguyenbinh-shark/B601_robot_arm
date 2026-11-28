"""Render the locked comparison from the validated metrics and traces."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .adaptive_run import digest, read
from .adaptive_trials import TEST_CASES
from .artifact_paths import evidence_path
from .feedback_benchmark import LABELS, WORK_DIR

COLORS = {"pid": "#b75b45", "pid_observed": "#b75b45",
          "mamdani_nominal": "#5969a8", "mamdani_observed": "#5969a8",
          "hac_nominal": "#158064", "hac_observed": "#158064", "hac_scheduled": "#51a088"}
MATCHED = ("pid_observed", "mamdani_observed", "hac_observed", "hac_scheduled")


def main():
    report = read(WORK_DIR / "benchmark.json")
    trace_path = evidence_path(WORK_DIR / "traces.npz")
    checks = (report["config_sha256"] == digest(read(WORK_DIR / "locked.json")),
              report["traces_sha256"] == sha256(trace_path.read_bytes()).hexdigest())
    if not all(checks):
        raise ValueError("benchmark plot requires the validated configuration and traces")
    basic = ("pid", "mamdani_nominal", "hac_nominal")
    fig, (overall, per_mass) = plt.subplots(1, 2, figsize=(13.6, 5.2), layout="constrained",
                                           gridspec_kw={"width_ratios": [1., 1.1]})
    y = np.arange(len(basic + MATCHED))
    metrics = report["metrics"]
    for i, method in enumerate(basic + MATCHED):
        metric = metrics[method]
        value = metric["loaded_tcp_mm"]
        overall.barh(i, value, left=0, color=COLORS[method], height=.57, alpha=.48 if method in basic else .91)
        overall.annotate(f"{value:.2f} mm · {metric['passed']}/{metric['total']}",
                         (value, i), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8.5)
    overall.set_yticks(y, [LABELS[method] for method in basic + MATCHED])
    overall.invert_yaxis()
    overall.set_xscale("log")
    overall.set_xlim(max(.01, min(value["loaded_tcp_mm"] for value in metrics.values()) / 2),
                     max(value["loaded_tcp_mm"] for value in metrics.values()) * 6.5)
    overall.axhline(len(basic) - .5, color="#b9c0c8", lw=.8)
    overall.set(title="19 ca có tải · gồm các lần đổi tải", xlabel="TCP RMSE trung bình (mm, thang log)")
    overall.grid(axis="x", alpha=.22)
    masses = sorted({case.payload_kg for case in TEST_CASES if case.next_kg is None})
    for marker, method in zip(("o", "s", "^", "D"), MATCHED, strict=True):
        values = [np.mean([report["runs"][method][case.name]["tcp_rmse_mm"] for case in TEST_CASES
                           if case.next_kg is None and case.payload_kg == mass]) for mass in masses]
        per_mass.plot(masses, values, marker=marker, label=LABELS[method], color=COLORS[method], lw=1.7)
    per_mass.set_xticks(masses)
    per_mass.set(title="Tải cố định · cùng bù tải ước lượng", xlabel="Tải mô hình (kg)", ylabel="TCP RMSE (mm)")
    per_mass.legend(fontsize=8.5)
    per_mass.grid(alpha=.22)
    fig.suptitle("So sánh phản hồi HAC, PID và Mamdani trên B601-RS trong MuJoCo", fontsize=14)
    fig.savefig(WORK_DIR / "comparison.png", dpi=175)
    plt.close(fig)


if __name__ == "__main__":
    main()
