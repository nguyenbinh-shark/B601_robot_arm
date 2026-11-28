"""Render sampled payload envelopes and the validated rated-torque trajectory."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .adaptive_run import digest, read
from .hac_extended import locked_inputs
from .model import RATED
from .torque_workspace import OUT


def verified():
    report = read(OUT / "benchmark.json")
    if report["controller_lock"] != digest(locked_inputs()) or any(
            sha256((OUT / name).read_bytes()).hexdigest() != signature
            for name, signature in report["sha256"].items()):
        raise ValueError("workspace or trajectory evidence changed")
    return report


def workspace_plot(report):
    with np.load(OUT / "workspace.npz") as arrays:
        best = arrays["bins"]
        radius, height = arrays["radius_edges"], arrays["height_edges"]
        fig, axes = plt.subplots(2, 2, figsize=(9.3, 7.1), layout="constrained", sharex=True, sharey=True)
        colors = plt.get_cmap("RdYlGn_r").resampled(18)
        for axis, mass, values, witness in zip(axes.flat, arrays["masses_kg"], best,
                                               report["workspace"]["witnesses"], strict=True):
            axis.set_facecolor("#e5e9ed")
            mesh = axis.pcolormesh(radius, height, values, cmap=colors, vmin=.15, vmax=1.6, shading="flat")
            yy, xx = np.nonzero(values <= 1.)
            axis.scatter((radius[xx] + radius[xx + 1]) * .5, (height[yy] + height[yy + 1]) * .5,
                         s=2.7, marker=".", color="#173648", alpha=.65)
            axis.scatter(witness["radius_m"], witness["height_m"], s=60, marker="*", facecolors="#164462",
                         edgecolors="white", linewidths=.75, zorder=5)
            text = str(mass).replace(".", ",")
            reach = f"{witness['radius_m']:.3f}".replace(".", ",")
            axis.set(title=f"{text} kg · mẫu xa nhất đạt {reach} m")
            axis.grid(alpha=.10)
        for axis in axes[-1]:
            axis.set_xlabel("Tầm ngang TCP từ J1 (m)")
        for axis in axes[:, 0]:
            axis.set_ylabel("Cao độ TCP (m)")
        fig.colorbar(mesh, ax=axes, label="Tỷ số mômen tĩnh/định mức nhỏ nhất trong ô",
                     shrink=.90, extend="max")
    fig.suptitle("Miền tải–tầm với lấy mẫu trong MuJoCo", fontsize=15)
    fig.supxlabel("Chấm nhỏ: có mẫu đạt   ·   Sao: mẫu đạt xa nhất   ·   Nền xám: thiếu mẫu", fontsize=10)
    fig.savefig(OUT / "workspace.png", dpi=185)
    plt.close(fig)


def path_plot(report):
    fg, axs = plt.subplots(1, 3, figsize=(13.2, 4.1), layout="constrained")
    with np.load(OUT / "figure_eight.npz") as d:
        for prefix, label, color in (("original_", "Đường cũ", "#ac5c41"), ("", "Đường theo định mức", "#127763")):
            tcp = d[prefix + "tcp"]
            axs[0].plot(tcp[:, 0], tcp[:, 1], lw=1.55, label=label, color=color)
            tau = np.abs(d[prefix + "applied_torque"])
            t = d[prefix + "time"]
            axs[1].plot(t, np.max(tau / RATED, axis=1), lw=1.35, label=label, color=color)
        axs[0].set(xlabel="X (m)", ylabel="Y (m)", title="Hình chiếu đường TCP")
        axs[0].set_aspect("equal")
        axs[1].axhline(1., color="#2c4b60", ls="--", lw=1., label="Định mức")
        axs[1].set(xlabel="Thời gian (s)", ylabel="Tỷ số mômen/định mức", title="Khớp có tỷ số cao nhất")
        axs[2].plot(d["time"], np.max(np.abs(d["reference_static_torque"]) / RATED, axis=1),
                    lw=1.3, color="#426c9f", label="Giữ tĩnh")
        axs[2].plot(d["time"], np.max(np.abs(d["reference_dynamic_torque"]) / RATED, axis=1),
                    lw=1.3, color="#127763", label="Động lực học nghịch")
        axs[2].axhline(1., color="#2c4b60", ls="--", lw=1.)
        axs[2].set(xlabel="Thời gian (s)", ylabel="Tỷ số mômen/định mức", title="Tĩnh và động trên đường mới")
    axs[1].legend(fontsize=8)
    axs[2].legend(fontsize=8)
    for ax in axs:
        ax.grid(alpha=.22)
    seconds = f"{report['figure_eight']['scenario']['seconds']:.1f}".replace(".", ",")
    fg.suptitle(f"Số 8 · tải 0,75 kg · đường mới {seconds} s chuyển động đặt", fontsize=14)
    fg.savefig(OUT / "figure_eight.png", dpi=185)
    plt.close(fg)


if __name__ == "__main__":
    results = verified()
    workspace_plot(results)
    path_plot(results)
