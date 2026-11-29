"""Generate vector figures of HAC DE (candidate 61) parameters, surfaces, and benchmark results."""

import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from b601.adaptive import knots
from b601.hac import (
    BASE_RULES,
    POSITION_DOMAIN,
    TERMS,
    TORQUE_DOMAIN,
    VELOCITY_DOMAIN,
    Hac,
)
from b601.hac_refine import RefinedBank, joint_knots

OUT_DIR = Path(__file__).resolve().parent / "figures"
LOCKED_PATH = ROOT / "artifacts" / "hac_optimize" / "locked.json"
BENCHMARK_PATH = ROOT / "artifacts" / "hac_optimize" / "benchmark.json"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8.5,
    "axes.titlesize": 9.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 8.5,
    "legend.fontsize": 7.5,
    "xtick.labelsize": 8.0,
    "ytick.labelsize": 8.0,
    "axes.edgecolor": "#4c5a67",
    "axes.linewidth": 0.7,
    "grid.color": "#d6dde4",
    "grid.linewidth": 0.6,
})

JOINT_COLORS = ["#1b4965", "#2d6a4f", "#d97706", "#c1121f", "#6d28d9", "#0f766e"]


def load_data():
    locked = json.loads(LOCKED_PATH.read_text(encoding="utf-8"))
    bench = json.loads(BENCHMARK_PATH.read_text(encoding="utf-8"))
    params = locked["chosen"]["parameters"]
    alpha_out = float(locked["alpha_out"])
    bank = RefinedBank(params, alpha_out)
    return locked, bench, params, alpha_out, bank


def make_sqm_knots(params, alpha_out):
    e_knots = joint_knots(params["alpha_e"])
    de_knots = joint_knots(params["alpha_de"])
    uniform_knots = knots(0.5, 7)
    out_knots = knots(alpha_out, 7)

    fig, axes = plt.subplots(
        2, 1, figsize=(9.4, 4.7), sharex=True,
        gridspec_kw={"height_ratios": [8, 7], "hspace": 0.24},
    )

    # Top panel: error axis + output + uniform reference
    ax = axes[0]
    rows_e = [("Đều (α = 0,50)", uniform_knots, "#64748b", 0.5)]
    rows_e.append((f"Đầu ra (α_out = {alpha_out:.4f})".replace(".", ","), out_knots, "#0f766e", alpha_out))
    for j in range(6):
        rows_e.append((f"J{j+1} (α_e = {params['alpha_e'][j]:.4f})".replace(".", ","),
                       e_knots[j], JOINT_COLORS[j], params["alpha_e"][j]))

    y_pos = np.arange(len(rows_e))[::-1]
    for y, (label, kvec, color, _) in zip(y_pos, rows_e):
        ax.hlines(y, -1.0, 1.0, color="#cbd5e1", lw=1.0, zorder=1)
        ax.scatter(kvec, np.full_like(kvec, y), s=28, color=color, edgecolors="white", lw=0.5, zorder=3)
    for k, term in enumerate(TERMS):
        ax.text(uniform_knots[k], y_pos[0] + 0.55, term, ha="center", va="bottom",
                fontsize=7.8, fontweight="bold", color="#334155")
    ax.axvline(0.0, color="#94a3b8", ls=":", lw=0.9)
    ax.set_yticks(y_pos)
    ax.set_yticklabels([r[0] for r in rows_e])
    ax.set_ylim(-0.6, len(rows_e) + 0.15)
    ax.set_title("Phân bố 7 nút SQM trên trục sai số vị trí (e) và đầu ra (u)")
    ax.grid(axis="x", alpha=0.55)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # Bottom panel: velocity-error axis + uniform reference
    ax = axes[1]
    rows_de = [("Đều (α = 0,50)", uniform_knots, "#64748b", 0.5)]
    for j in range(6):
        rows_de.append((f"J{j+1} (α_ė = {params['alpha_de'][j]:.4f})".replace(".", ","),
                        de_knots[j], JOINT_COLORS[j], params["alpha_de"][j]))

    y_pos = np.arange(len(rows_de))[::-1]
    for y, (label, kvec, color, _) in zip(y_pos, rows_de):
        ax.hlines(y, -1.0, 1.0, color="#cbd5e1", lw=1.0, zorder=1)
        ax.scatter(kvec, np.full_like(kvec, y), s=28, color=color, edgecolors="white", lw=0.5, zorder=3)
    ax.axvline(0.0, color="#94a3b8", ls=":", lw=0.9)
    ax.set_yticks(y_pos)
    ax.set_yticklabels([r[0] for r in rows_de])
    ax.set_ylim(-0.6, len(rows_de) - 0.35)
    ax.set_xlim(-1.06, 1.06)
    ax.set_xlabel("Tọa độ ngữ nghĩa chuẩn hóa trên [-1, 1]")
    ax.set_title("Phân bố 7 nút SQM trên trục sai số vận tốc (ė)")
    ax.grid(axis="x", alpha=0.55)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    fig.savefig(OUT_DIR / "fig_sqm_knots.pdf", bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def make_gains_domains(params, alpha_out, bank):
    slopes = bank.slopes()
    kp = np.asarray(slopes["kp_nm_rad"])
    kd = np.asarray(slopes["kd_nm_s_rad"])
    ae = np.asarray(params["alpha_e"])
    ade = np.asarray(params["alpha_de"])
    joints = [f"J{j+1}" for j in range(6)]
    x = np.arange(6)
    w = 0.34

    fig, axes = plt.subplots(2, 2, figsize=(9.6, 5.2), layout="constrained")

    # (a) alpha_e and alpha_de
    ax = axes[0, 0]
    w_a = 0.37
    b1 = ax.bar(x - w_a / 2, ae, width=w_a, color="#1b4965", label=r"$\alpha_{e,j}$")
    b2 = ax.bar(x + w_a / 2, ade, width=w_a, color="#d97706", label=r"$\alpha_{\dot{e},j}$")
    ax.axhline(0.5, color="#64748b", ls="--", lw=1.0, label="Đều (α = 0,50)")
    ax.axhline(alpha_out, color="#0f766e", ls=":", lw=1.2, label=f"α_out = {alpha_out:.4f}".replace(".", ","))
    for bar in list(b1) + list(b2):
        val = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, val + 0.016, f"{val:.2f}".replace(".", ","),
                ha="center", va="bottom", fontsize=6.4)
    ax.set_xticks(x, joints)
    ax.set_ylim(0, 1.06)
    ax.set_ylabel("Trọng số gia tử")
    ax.set_title("(a) Trọng số gia tử trục vào và đầu ra")
    ax.legend(ncol=2, loc="upper center", frameon=True, framealpha=0.92)
    ax.grid(axis="y", alpha=0.5)

    # (b) Physical domains VEL and TRQ
    ax = axes[0, 1]
    b1 = ax.bar(x - w / 2, TORQUE_DOMAIN, width=w, color="#2d6a4f", label="U_j (N·m)")
    b2 = ax.bar(x + w / 2, VELOCITY_DOMAIN, width=w, color="#457b9d", label="Ė_j (rad/s)")
    for bar in list(b1) + list(b2):
        val = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, val + 0.28, f"{val:.1f}".replace(".", ","),
                ha="center", va="bottom", fontsize=6.8)
    ax.set_xticks(x, joints)
    ax.set_ylim(0, 19.8)
    ax.set_ylabel("Biên độ nửa miền")
    ax.set_title("(b) Miền vật lý cố định (E_j = 0,16 rad mọi khớp)")
    ax.legend(loc="upper right", frameon=True, framealpha=0.9)
    ax.grid(axis="y", alpha=0.5)

    # (c) Local Kp^(0)
    ax = axes[1, 0]
    bars = ax.bar(x, kp, width=0.52, color="#c1121f", alpha=0.88)
    for bar in bars:
        val = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, val + 3.5, f"{val:.1f}".replace(".", ","),
                ha="center", va="bottom", fontsize=7.3)
    ax.set_xticks(x, joints)
    ax.set_ylim(0, 210)
    ax.set_ylabel("Độ cứng Kp^(0) (N·m/rad)")
    ax.set_title("(c) Độ dốc vị trí cục bộ quanh trung hòa")
    ax.grid(axis="y", alpha=0.5)

    # (d) Local Kd^(0)
    ax = axes[1, 1]
    bars = ax.bar(x, kd, width=0.52, color="#6d28d9", alpha=0.88)
    for bar in bars:
        val = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, val + 0.18, f"{val:.2f}".replace(".", ","),
                ha="center", va="bottom", fontsize=7.3)
    ax.set_xticks(x, joints)
    ax.set_ylim(0, 10.2)
    ax.set_ylabel("Tắt dần Kd^(0) (N·m·s/rad)")
    ax.set_title("(d) Độ dốc vận tốc cục bộ quanh trung hòa")
    ax.grid(axis="y", alpha=0.5)

    for ax in axes.flat:
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    fig.savefig(OUT_DIR / "fig_gains_domains.pdf", bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def make_surfaces_slices(params, alpha_out, bank):
    grid = np.linspace(-1.0, 1.0, 41)
    X, Y = np.meshgrid(grid, grid, indexing="ij")

    # Normalized surfaces
    planar = Hac(BASE_RULES, (0.5, 0.5, 0.5))
    Z_planar = planar.infer(X, Y)

    def eval_joint_norm(joint_idx):
        Z = np.zeros_like(X)
        e_vec = np.zeros(6)
        de_vec = np.zeros(6)
        for ix in range(X.shape[0]):
            for iy in range(X.shape[1]):
                e_vec[joint_idx] = X[ix, iy] * POSITION_DOMAIN[joint_idx]
                de_vec[joint_idx] = Y[ix, iy] * VELOCITY_DOMAIN[joint_idx]
                Z[ix, iy] = bank.correction(e_vec, de_vec, 0.0)[joint_idx] / TORQUE_DOMAIN[joint_idx]
        return Z

    Z_j3 = eval_joint_norm(2)
    Z_j4 = eval_joint_norm(3)
    out_knots = knots(alpha_out, 7)

    fig = plt.figure(figsize=(10.8, 6.7))
    outer = fig.add_gridspec(2, 1, height_ratios=[1.12, 1.0], hspace=0.35)
    top_gs = outer[0].subgridspec(1, 4, width_ratios=[1.0, 1.0, 1.0, 0.06], wspace=0.24)
    bot_gs = outer[1].subgridspec(1, 3, wspace=0.28)

    surf_specs = [
        (0, "(a) Planar HAC (α = 0,5, kiểu RX150)", Z_planar),
        (1, "(b) HAC DE — Khớp J3", Z_j3),
        (2, "(c) HAC DE — Khớp J4", Z_j4),
    ]
    last_surf = None
    for col, title, Z in surf_specs:
        ax = fig.add_subplot(top_gs[0, col], projection="3d")
        last_surf = ax.plot_surface(
            X, Y, Z, cmap="coolwarm", vmin=-1.0, vmax=1.0,
            rstride=2, cstride=2, linewidth=0.25, edgecolor="#334155", alpha=0.92,
        )
        ax.view_init(elev=25, azim=-132)
        ax.set_xlim(-1, 1)
        ax.set_ylim(-1, 1)
        ax.set_zlim(-1, 1)
        ax.set_xticks([-1, 0, 1])
        ax.set_yticks([-1, 0, 1])
        ax.set_zticks([-1, 0, 1])
        ax.set_xlabel("e / E", labelpad=2, fontsize=7.5)
        ax.set_ylabel("ė / Ė", labelpad=2, fontsize=7.5)
        ax.set_zlabel("u_s", labelpad=1, fontsize=7.5)
        ax.tick_params(labelsize=7.0, pad=1)
        ax.set_title(title, pad=6, fontsize=8.6)

    cax = fig.add_subplot(top_gs[0, 3])
    cbar = fig.colorbar(last_surf, cax=cax)
    cbar.set_ticks(out_knots)
    cbar.set_ticklabels([f"{t} ({v:+.2f})".replace(".", ",") for t, v in zip(TERMS, out_knots)])
    cbar.ax.tick_params(labelsize=6.8)
    cbar.set_label("Đầu ra chuẩn hóa u_s", fontsize=7.8)

    # Bottom left: tau(e, 0) for J1-J6
    ax_e = fig.add_subplot(bot_gs[0, 0])
    e_phys = np.linspace(-0.18, 0.18, 241)
    slopes = bank.slopes()
    legend_handles = []
    legend_labels = []
    for j in range(6):
        tau_e = np.array([
            bank.correction(
                np.array([val if k == j else 0.0 for k in range(6)]),
                np.zeros(6),
                0.0,
            )[j]
            for val in e_phys
        ])
        (line,) = ax_e.plot(e_phys, tau_e, color=JOINT_COLORS[j], lw=1.6, label=f"J{j+1}")
        legend_handles.append(line)
        legend_labels.append(f"J{j+1}")
    kp4 = slopes["kp_nm_rad"][3]
    e_lin = np.linspace(-0.04, 0.04, 50)
    (pd_e_line,) = ax_e.plot(e_lin, kp4 * e_lin, color="#c1121f", ls="--", lw=1.1)
    ax_e.axhline(0.0, color="#94a3b8", lw=0.7)
    ax_e.axvline(0.0, color="#94a3b8", lw=0.7)
    ax_e.axvline(-0.16, color="#cbd5e1", ls=":", lw=0.9)
    ax_e.axvline(0.16, color="#cbd5e1", ls=":", lw=0.9)
    ax_e.set_xlim(-0.18, 0.18)
    ax_e.set_ylim(-18.5, 18.5)
    ax_e.set_xlabel("Sai số góc e_j (rad)")
    ax_e.set_ylabel("Mômen phản hồi τ_HAC (N·m)")
    ax_e.set_title("(d) Lát cắt theo e (ė = 0)", fontsize=8.6)
    ax_e.grid(True, alpha=0.5)

    # Bottom middle: tau(0, de) for J1-J6
    ax_de = fig.add_subplot(bot_gs[0, 1])
    de_phys = np.linspace(-5.2, 5.2, 241)
    for j in range(6):
        tau_de = np.array([
            bank.correction(
                np.zeros(6),
                np.array([val if k == j else 0.0 for k in range(6)]),
                0.0,
            )[j]
            for val in de_phys
        ])
        ax_de.plot(de_phys, tau_de, color=JOINT_COLORS[j], lw=1.6)
    kd4 = slopes["kd_nm_s_rad"][3]
    de_lin = np.linspace(-4.0, 4.0, 50)
    ax_de.plot(de_lin, kd4 * de_lin, color="#c1121f", ls="--", lw=1.1)
    ax_de.axhline(0.0, color="#94a3b8", lw=0.7)
    ax_de.axvline(0.0, color="#94a3b8", lw=0.7)
    ax_de.set_xlim(-5.2, 5.2)
    ax_de.set_ylim(-18.5, 18.5)
    ax_de.set_xlabel("Sai số vận tốc ė_j (rad/s)")
    ax_de.set_title("(e) Lát cắt theo ė (e = 0)", fontsize=8.6)
    ax_de.grid(True, alpha=0.5)

    # Bottom right: output denormalization u_s -> tau_HAC
    ax_out = fig.add_subplot(bot_gs[0, 2])
    u_grid = np.linspace(-1.18, 1.18, 241)
    u_clip = np.clip(u_grid, -1.0, 1.0)
    for k_idx, term in enumerate(TERMS):
        ax_out.axvline(out_knots[k_idx], color="#e2e8f0", ls="-", lw=0.8, zorder=0)
        y_lbl = 20.2 if k_idx % 2 == 0 else 18.4
        ax_out.text(out_knots[k_idx], y_lbl, term, ha="center", va="center",
                    fontsize=6.2, fontweight="bold", color="#475569")
    for j in range(6):
        tau_out = TORQUE_DOMAIN[j] * u_clip
        ax_out.plot(u_grid, tau_out, color=JOINT_COLORS[j], lw=1.6, zorder=2)
        ax_out.scatter(out_knots, TORQUE_DOMAIN[j] * out_knots,
                       s=12, color=JOINT_COLORS[j], edgecolors="white", lw=0.4, zorder=3)
    ax_out.axhline(0.0, color="#94a3b8", lw=0.7)
    ax_out.axvline(0.0, color="#94a3b8", lw=0.7)
    ax_out.set_xlim(-1.18, 1.18)
    ax_out.set_ylim(-18.5, 21.8)
    ax_out.set_xlabel("Đầu ra chuẩn hóa u_s (α_out = 0,4184)")
    ax_out.set_title("(f) Giải chuẩn hóa đầu ra (u_s → τ_HAC)", fontsize=8.6)
    ax_out.grid(True, axis="y", alpha=0.5)

    for ax in (ax_e, ax_de, ax_out):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    legend_handles.append(pd_e_line)
    legend_labels.append("Tiếp tuyến PD cục bộ J4")
    fig.legend(
        legend_handles, legend_labels, loc="lower center", ncol=7,
        bbox_to_anchor=(0.5, -0.055), frameon=True, framealpha=0.95, fontsize=7.4,
    )

    fig.savefig(OUT_DIR / "fig_surfaces_slices.pdf", bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def make_benchmark_params(bench):
    summaries = bench["summaries"]
    runs_by_method = bench["runs"]
    order = [
        ("differential_evolution", "HAC DE (ứng viên 61)", "#0f766e"),
        ("coordinate", "HAC Tìm kiếm tọa độ", "#1b4965"),
        ("reference", "HAC Refined", "#64748b"),
        ("pid", "PID có bù tải", "#c1121f"),
    ]
    all22 = [
        float(np.mean([row["tcp_rmse_mm"] for name, row in runs_by_method[k].items() if name != "home_5kg"]))
        for k, _, _ in order
    ]
    loaded = [summaries[k]["loaded_tcp_mm"] for k, _, _ in order]
    fixed5 = [summaries[k]["fixed5_tcp_mm"] for k, _, _ in order]
    rates = [summaries[k]["torque_rate_rms_nm_s"] for k, _, _ in order]

    fig, axes = plt.subplots(1, 2, figsize=(9.8, 3.6), layout="constrained")

    # Left: RMSE bars across all 22 / 19 loaded / 3 fixed-5kg
    ax = axes[0]
    x = np.arange(len(order))
    w = 0.25
    b0 = ax.bar(x - w, all22, width=w, color="#1b4965", label="22 ca chung")
    b1 = ax.bar(x, loaded, width=w, color="#0f766e", label="19 ca có tải")
    b2 = ax.bar(x + w, fixed5, width=w, color="#d97706", label="3 ca cố định 5 kg")
    for bar in list(b0) + list(b1) + list(b2):
        val = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, val + 0.025, f"{val:.3f}".replace(".", ","),
                ha="center", va="bottom", fontsize=6.2, rotation=90)
    ax.set_xticks(x, ["HAC DE", "Tìm kiếm\ntọa độ", "HAC\nRefined", "PID\ncó bù tải"])
    ax.set_ylim(0, 2.15)
    ax.set_ylabel("TCP RMSE trung bình (mm)")
    ax.set_title("(a) Chỉ số TCP RMSE trên các nhóm ca độc lập")
    ax.legend(ncol=3, loc="upper left", fontsize=7.0, frameon=True, framealpha=0.92)
    ax.grid(axis="y", alpha=0.5)

    # Right: Trade-off scatter
    ax = axes[1]
    offsets = [(8, -6), (-8, 10), (8, -6), (-74, -22)]
    for (k, name, color), r, l, off in zip(order, rates, loaded, offsets):
        marker = "*" if k == "differential_evolution" else "o"
        size = 150 if k == "differential_evolution" else 65
        ax.scatter(r, l, s=size, color=color, marker=marker, edgecolors="white", lw=0.7, zorder=4)
        ax.annotate(
            f"{name}\n({r:.2f}; {l:.3f})".replace(".", ","),
            xy=(r, l), xytext=off, textcoords="offset points",
            fontsize=7.1, color=color, fontweight="bold" if k == "differential_evolution" else "normal",
        )
    ax.set_xlim(27.0, 32.3)
    ax.set_ylim(1.13, 1.33)
    ax.set_xlabel("RMS tốc độ đổi mômen 22 ca (N·m/s)")
    ax.set_ylabel("TCP RMSE 19 ca có tải (mm)")
    ax.set_title("(b) Đánh đổi độ bám TCP và độ mượt mômen")
    ax.grid(True, alpha=0.5)

    for ax in axes:
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    fig.savefig(OUT_DIR / "fig_benchmark_params.pdf", bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    _, bench, params, alpha_out, bank = load_data()
    make_sqm_knots(params, alpha_out)
    make_gains_domains(params, alpha_out, bank)
    make_surfaces_slices(params, alpha_out, bank)
    make_benchmark_params(bench)
    print("Generated 4 figures in", OUT_DIR)


if __name__ == "__main__":
    main()
