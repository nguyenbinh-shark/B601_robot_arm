"""Verify and plot the original HAC, revised HAC and PID comparison."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .adaptive_run import digest, read
from .artifact_paths import evidence_path
from .hac_refine import RefinedBank, TEST, WORK_DIR, first_candidates, freeze

METHODS = {
    "hac_old": ("HAC cũ", "#55788a", "--", "o"),
    "hac_refined": ("HAC tuning lại", "#15705a", "-", "s"),
    "pid": ("PID + bù tải", "#ab5d42", "-.", "^"),
}


def main():
    frozen, original, pid = freeze()
    locked = read(WORK_DIR / "locked.json")
    report = read(WORK_DIR / "benchmark.json")
    trace_path = evidence_path(WORK_DIR / "traces.npz")
    if (locked["run_sha256"] != frozen or digest(locked) != report["lock_sha256"]
            or sha256(trace_path.read_bytes()).hexdigest() != report["traces_sha256"]):
        raise ValueError("plot inputs do not match the benchmark")
    before = RefinedBank(first_candidates(original, pid)[0], locked["alpha_out"])
    after = RefinedBank(locked["chosen"]["parameters"], locked["alpha_out"])
    fig, axes = plt.subplots(1, 3, figsize=(13.4, 4.3), layout="constrained",
                             gridspec_kw={"width_ratios": [1., 1., 1.35]})
    angle = np.linspace(-.065, .065, 401)
    for joint, ax in zip((2, 3), axes[:2], strict=True):
        for bank, key in ((before, "hac_old"), (after, "hac_refined")):
            label, color, style, _ = METHODS[key]
            u = [bank.correction(np.full(6, e), np.zeros(6), 0.)[joint] for e in angle]
            ax.plot(angle * 1000., u, label=label, color=color, ls=style, lw=2.)
        ax.grid(alpha=.22)
        ax.set(title=f"J{joint + 1} · Sai số vận tốc bằng 0",
               xlabel="Sai số góc (mrad)", ylabel="Mômen phản hồi (N·m)")
    axes[0].legend(fontsize=9.)
    ax = axes[2]
    masses = sorted({case.payload_kg for case in TEST if case.next_kg is None})
    for mode, (label, color, style, marker) in METHODS.items():
        rows = report["runs"][mode]
        values = [np.mean([rows[case.name]["tcp_rmse_mm"] for case in TEST
                           if case.next_kg is None and case.payload_kg == mass]) for mass in masses]
        ax.plot(masses, values, marker=marker, label=label, color=color, ls=style, lw=2.)
    ax.set(title="Tập độc lập mới · tải cố định", xlabel="Tải mô hình (kg)", ylabel="TCP RMSE trung bình (mm)")
    ax.set_xticks(masses)
    ax.grid(alpha=.22)
    ax.legend(fontsize=9.)
    fig.suptitle("Tuning lượng hóa gia tử và luật HAC riêng cho từng khớp", fontsize=14)
    fig.savefig(WORK_DIR / "comparison.png", dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    main()
