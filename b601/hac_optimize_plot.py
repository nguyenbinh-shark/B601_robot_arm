"""Check the optimization artifacts and plot convergence and independent RMSE."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .adaptive_run import digest, read
from .hac_optimize import BUDGET, METHODS, SPLITS, WORK_DIR, freeze

LABELS = {"reference": "HAC trước tối ưu", "coordinate": "Tìm kiếm tọa độ",
          "differential_evolution": "Differential Evolution", "pid": "PID + bù tải"}
COLORS = {"reference": "#6b7683", "coordinate": "#198067",
          "differential_evolution": "#426eb3", "pid": "#b26b4e"}


def verify(locked, report):
    checksum, _, _ = freeze()
    path = WORK_DIR / "traces.npz"
    if (locked["run_sha256"] != checksum or report["lock_sha256"] != digest(locked)
            or report["traces_sha256"] != sha256(path.read_bytes()).hexdigest()):
        raise ValueError("benchmark does not match its locked inputs")
    records = {name: read(WORK_DIR / f"{name}.json")["history"] for name in METHODS}
    for name, history in records.items():
        if (len(history) != BUDGET or len({digest(row["parameters"]) for row in history}) != BUDGET
                or any(set(row["cases"]) != {case.name for case in SPLITS["tune"]} for row in history)):
            raise ValueError(f"incomplete tuning evidence for {name}")
    with np.load(path) as traces:
        for name, rows in report["runs"].items():
            for case in SPLITS["test"]:
                key = f"{name}/{case.name}"
                error = traces[f"{key}/tcp"] - traces[f"{key}/target_tcp"]
                np.testing.assert_allclose(rows[case.name]["tcp_rmse_mm"],
                                           1000. * np.sqrt(np.mean(np.sum(error**2, axis=1))))
    return records


def main():
    config = read(WORK_DIR / "locked.json")
    report = read(WORK_DIR / "benchmark.json")
    runs = verify(config, report)
    fig, (tune, benchmark) = plt.subplots(1, 2, figsize=(11.2, 4.5), layout="constrained")
    for name, rows in runs.items():
        tune.step(np.arange(1, len(rows) + 1), np.minimum.accumulate([row["loss"] for row in rows]),
                  where="post", color=COLORS[name], label=LABELS[name], lw=2)
    tune.set(title="Hội tụ trên tập tuning", xlabel="Số ứng viên đã chạy", ylabel="Giá trị hàm mục tiêu")
    tune.legend(fontsize=9)
    tune.grid(alpha=.24)
    groups = list(LABELS)
    columns = (("loaded_tcp_mm", "19 ca có tải"), ("fixed5_tcp_mm", "3 ca cố định 5 kg"))
    for i, (field, title) in enumerate(columns):
        x = i + np.linspace(-.27, .27, 4)
        for index, method in enumerate(groups):
            value = report["summaries"][method][field]
            benchmark.bar(x[index], value, width=.16, color=COLORS[method],
                          label=LABELS[method] if i == 0 else None)
            benchmark.text(x[index], value + .025, f"{value:.2f}", ha="center", fontsize=8)
    benchmark.set_xticks([0., 1.], [entry[1] for entry in columns])
    benchmark.set(title="Kiểm thử độc lập", ylabel="TCP RMSE trung bình (mm)")
    benchmark.set_ylim(0., max(benchmark.get_ylim()[1] * 1.34, .2))
    benchmark.legend(fontsize=8, ncol=2, loc="upper left")
    benchmark.grid(axis="y", alpha=.24)
    fig.suptitle("Tối ưu nhãn luật và lượng hóa gia tử của HAC", fontsize=14)
    fig.savefig(WORK_DIR / "comparison.png", dpi=175)
    plt.close(fig)


if __name__ == "__main__":
    main()
