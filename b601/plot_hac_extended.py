"""Plot the geometric reach, joint margin and heavy-load torque of the long trials."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .adaptive_run import digest, read
from .hac_extended import OUT, locked_inputs


def main():
    report = read(OUT / "benchmark.json")
    path = OUT / "traces.npz"
    if (report["controller_lock"] != digest(locked_inputs())
            or report["traces_sha256"] != sha256(path.read_bytes()).hexdigest()):
        raise ValueError("the plots require the locked extended traces")
    figure, axes = plt.subplots(1, 3, figsize=(13.4, 4.35), layout="constrained")
    with np.load(path) as tr:
        target = tr["spatial_eight_far/target_tcp"]
        actual = tr["spatial_eight_far/tcp"]
        axes[0].plot(target[:, 0], target[:, 1], "--", lw=1.2, color="#465872", label="Đặt")
        axes[0].plot(actual[:, 0], actual[:, 1], lw=1.35, color="#157e66", label="Mô phỏng")
        axes[0].scatter([0.], [0.], marker="+", color="#465872", label="Đế (gần tâm)")
        axes[0].set(title="Số 8 ở tầm xa", xlabel="X (m)", ylabel="Y (m)")
        axes[0].set_aspect("equal")
        axes[0].legend(fontsize=8, loc="best")

        time = tr["joint_limit_sweep/time"]
        j1 = np.rad2deg(tr["joint_limit_sweep/q"][:, 0])
        cap = np.rad2deg(2.8)
        axes[1].axhspan(cap - 7., cap, color="#f1ded4")
        axes[1].axhspan(-cap, -cap + 7., color="#f1ded4")
        axes[1].axhline(cap, lw=.8, ls="--", color="#935741")
        axes[1].axhline(-cap, lw=.8, ls="--", color="#935741")
        axes[1].plot(time, j1, lw=1.6, color="#157e66")
        axes[1].set(title="Quét sát hai cận J1", xlabel="Thời gian (s)", ylabel="Góc J1 (°)", ylim=(-175, 175))

        time = tr["torque_margin_switch/time"]
        tau = np.abs(tr["torque_margin_switch/applied_torque"][:, 3])
        event = report["runs"]["torque_margin_switch"]["scenario"]["switch_s"]
        axes[2].plot(time, tau, color="#157e66", lw=1.2, label="J4")
        axes[2].axhline(5., lw=.9, ls=":", color="#935741", label="Định mức")
        axes[2].axhline(8., lw=.9, ls="--", color="#465872", label="Trần mô phỏng")
        axes[2].axvline(event, lw=.9, ls="--", color="#8665a2", label="Đổi tải")
        axes[2].set(title="J4 khi tải tăng lên 5 kg", xlabel="Thời gian (s)", ylabel="|Mômen| (N·m)", ylim=(0., 8.7))
        axes[2].legend(fontsize=8, loc="lower right")
    for axis in axes:
        axis.grid(alpha=.23)
    figure.suptitle("Ba quỹ đạo dài và các biên được khảo sát trong MuJoCo", fontsize=14)
    figure.savefig(OUT / "boundaries.png", dpi=180)
    figure.savefig(OUT / "boundaries.pdf")
    plt.close(figure)


if __name__ == "__main__":
    main()
