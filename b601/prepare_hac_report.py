"""Build the LaTeX tables and figures from locked, verified benchmark artifacts."""

from hashlib import sha256
from pathlib import Path
import shutil

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

from .adaptive_run import digest, read
from .hac import POSITION_DOMAIN, TERMS, TORQUE_DOMAIN, VELOCITY_DOMAIN
from .hac_optimize import SPLITS, WORK_DIR as BENCHMARK_DIR, freeze
from .hac_refine import RefinedBank
from .model import ROOT

ARTIFACTS = ROOT / "artifacts"
OUTPUT = ARTIFACTS / "hac_report"
SOURCE = OUTPUT / "latex"
FIGURES = SOURCE / "figures"
NAMES = {"reference": "HAC trước tối ưu", "coordinate": "HAC tìm kiếm tọa độ",
         "differential_evolution": "HAC Differential Evolution", "pid": "PID có bù tải"}
KINDS = {"segments": "Khớp nhiều đoạn", "cartesian": "Đường thẳng TCP", "step": "Bước qua dốc mượt"}


def decimal(x, n=3):
    return f"{x:.{n}f}".replace(".", ",")


def number(x, name, places=3):
    return r"\newcommand{\%s}{%s}" % (name, decimal(x, places))


def table(name, alignment, headers, rows):
    lines = [rf"\newcommand{{\{name}}}{{%", rf"\begin{{tabular}}{{{alignment}}}", r"\toprule",
             " & ".join(headers) + r"\\", r"\midrule"]
    lines.extend(" & ".join(map(str, row)) + r"\\" for row in rows)
    lines += [r"\bottomrule", r"\end{tabular}}"]
    return "\n".join(lines)


def rule_blocks(words):
    cn = ("First", "Second", "Third")
    result = []
    for group, seq in enumerate(cn):
        result.append(rf"\newcommand{{\Rules{seq}}}{{%")
        result.append(r"\begin{center}")
        for joint in (group * 2, group * 2 + 1):
            result += [r"\begin{minipage}[t]{.48\linewidth}", r"\centering\sffamily\small",
                       r"\setlength{\tabcolsep}{3.15pt}",
                       rf"{{\large\bfseries J{joint + 1}}}\par\smallskip",
                       r"\begin{tabular}{lrrrrrrr}", r"\toprule",
                       r"$e\backslash\dot e$ & " + " & ".join(TERMS) + r"\\",
                       r"\midrule"]
            for i, row in enumerate(words[joint]):
                displayed = [rf"\textbf{{{value}}}" if joint == 3 and (i, k) in ((3, 2), (3, 4))
                             else value for k, value in enumerate(row)]
                result.append(" & ".join((TERMS[i], *displayed)) + r"\\")
            result += [r"\bottomrule", r"\end{tabular}", r"\end{minipage}"]
            if joint % 2 == 0:
                result.append(r"\hfill")
        result += [r"\end{center}", "}"]
    return "\n".join(result)


def plot_switches(trace_path, rows, method):
    cases = [case for case in SPLITS["test"] if case.next_kg is not None]
    fig, axes = plt.subplots(2, len(cases), figsize=(12.0, 5.3), layout="constrained", sharex=True)
    with np.load(trace_path) as tr:
        for i, case in enumerate(cases):
            top, lower = axes[:, i]
            key = f"{method}/{case.name}/"
            t = tr[key + "time"] - case.switch_s
            m, est = tr[key + "payload_kg"], tr[key + "estimated_kg"]
            choose = (t >= -.30) & (t <= 1.55)
            dx = tr[key + "tcp"] - tr[key + "target_tcp"]
            error = 1000. * np.linalg.norm(dx, axis=1)
            top.fill_between(t[choose], m[choose] - .5, m[choose] + .5, step="post", color="#d0eadf")
            top.step(t[choose], m[choose], where="post", ls="--", color="#344c5a", label="Mô hình")
            top.plot(t[choose], est[choose], color="#107667", lw=1.7, label="Ước lượng")
            settle = rows[case.name]["estimator"]["settled_s"]
            top.scatter([settle], [est[np.argmin(abs(t - settle))]], s=17, c="#107667", zorder=5)
            lower.plot(t[choose], error[choose], color="#456bb4", lw=1.45)
            top.set(title=f"{decimal(case.payload_kg, 1)} → {decimal(case.next_kg, 1)} kg", ylim=(-.6, 5.7))
            lower.set(xlabel="Thời gian từ lúc đổi (s)", xlim=(-.30, 1.52))
            for ax in (top, lower):
                ax.axvline(0., color="#8190a5", lw=.8)
                ax.grid(alpha=.2)
    axes[0, 0].legend(loc="best", fontsize=8)
    axes[0, 0].set_ylabel("Khối lượng (kg)")
    axes[1, 0].set_ylabel("Sai số TCP (mm)")
    fig.savefig(FIGURES / "switches.pdf", metadata={"Title": "Bốn ca đổi tải của HAC tối ưu"})
    plt.close(fig)


def main():
    FIGURES.mkdir(parents=True, exist_ok=True)
    config = read(BENCHMARK_DIR / "locked.json")
    report = read(BENCHMARK_DIR / "benchmark.json")
    trace_path = BENCHMARK_DIR / "traces.npz"
    if (config["run_sha256"] != freeze()[0] or digest(config) != report["lock_sha256"]
            or sha256(trace_path.read_bytes()).hexdigest() != report["traces_sha256"]):
        raise ValueError("locked benchmark cannot be reproduced from the supplied artifacts")
    movie = read(OUTPUT / "video/manifest.json")
    if movie["benchmark_lock"] != report["lock_sha256"]:
        raise ValueError("video uses a different benchmark")
    shutil.copy2(BENCHMARK_DIR / "comparison.png", FIGURES / "optimization.png")
    with Image.open(OUTPUT / "video/01_khop_5kg.png") as im:
        im.crop((20, 88, 1484, 496)).save(FIGURES / "overview.jpg", quality=95, subsampling=0)
    with Image.open(OUTPUT / "video/04_doi_tai_2p5_den_5kg.png") as im:
        im.convert("RGB").save(FIGURES / "video_frame.jpg", quality=93, subsampling=0)

    final = config["chosen_method"]
    baseline = report["summaries"]["reference"]
    stats = report["summaries"][final]
    rows = report["runs"][final]
    commands = [
        number(stats["loaded_tcp_mm"], "FinalLoaded"),
        number(stats["fixed5_tcp_mm"], "FinalHeavy"),
        number(config["alpha_out"], "AlphaOutput", 4),
        rf"\newcommand{{\FinalPassed}}{{{stats['passed']}/{stats['count']}}}",
        rf"\newcommand{{\HomeContacts}}{{{rows['home_5kg']['contact_ticks']}}}",
    ]
    for field, token in (("loaded_tcp_mm", "ImproveLoaded"), ("fixed5_tcp_mm", "ImproveHeavy"),
                         ("torque_rate_rms_nm_s", "ImproveRate")):
        commands.append(number(100. * (1. - stats[field] / baseline[field]), token, 1))
    audit = read(ARTIFACTS / "model_audit.json")
    error = audit["error_max"]
    integration = audit["integration_max_abs_delta_rad_vs_0p5ms"]
    commands.append(table("AuditTable", "lr", ("Kiểm tra", "Sai khác tối đa"), (
        ("Vị trí TCP", decimal(1e9 * error["tcp_position_m"], 2) + " nm"),
        ("Hướng TCP", decimal(1e9 * error["tcp_orientation_rad"], 2) + " nrad"),
        ("Trọng lực", decimal(1e9 * error["gravity_nm"], 2) + r" nN\,m"),
        ("Phần tử ma trận khối lượng", r"\(\sci{2{,}96}{-9}\,\mathrm{kg\,m^2}\)"),
        ("Quỹ đạo tích phân 1 ms", decimal(1e3 * integration["0.001"]) + " mrad"),
        ("Quỹ đạo tích phân 2 ms", decimal(1e3 * integration["0.002"]) + " mrad"),
    )))
    cfg = config["chosen"]["parameters"]
    bank = RefinedBank(cfg, config["alpha_out"])
    commands.append(table("DomainTable", "lrrrrr",
                          ("Khớp", r"$E$ (rad)", r"$\dot E$ (rad/s)", r"$U$ (\nm)",
                           r"$\alpha_e$", r"$\alpha_{\dot e}$"),
                          [(f"J{i + 1}", decimal(POSITION_DOMAIN[i], 2), decimal(VELOCITY_DOMAIN[i], 2),
                            decimal(TORQUE_DOMAIN[i], 1), decimal(cfg["alpha_e"][i], 4),
                            decimal(cfg["alpha_de"][i], 4)) for i in range(6)]))
    slopes = bank.slopes()
    commands.append(table("SlopeTable", "lrr",
                          ("Khớp", r"$\partial u/\partial e$ (N\,m/rad)",
                           r"$\partial u/\partial\dot e$ (N\,m\,s/rad)"),
                          [(f"J{i + 1}", decimal(slopes["kp_nm_rad"][i], 2),
                            decimal(slopes["kd_nm_s_rad"][i], 3)) for i in range(6)]))
    feedback = read(ARTIFACTS / "feedback_compare/benchmark.json")["metrics"]
    methods = [("pid", "PID truyền thống"), ("pid_observed", "PID có bù tải"),
               ("mamdani_nominal", "Mamdani danh nghĩa"), ("mamdani_observed", "Mamdani có bù tải"),
               ("hac_nominal", "HAC sáu bảng danh nghĩa"), ("hac_observed", "HAC sáu bảng có bù tải"),
               ("hac_scheduled", "HAC 18 bảng có bù tải")]
    commands.append(table("FeedbackTable", "lrrr", ("Bộ điều khiển", "Ca đạt", "RMSE tải (mm)", "RMS slew (\nms)"),
                          [(label, f"{feedback[key]['passed']}/{feedback[key]['total']}",
                            decimal(feedback[key]["loaded_tcp_mm"]), decimal(feedback[key]["mean_rms_torque_rate_nm_s"], 2))
                           for key, label in methods]))
    commands.append(table("FinalTable", "lrrrr", ("Bộ điều khiển", "Ca đạt", "RMSE tải", "RMSE 5 kg", "RMS slew"),
                          [(NAMES[key], f"{s['passed']}/{s['count']}", decimal(s["loaded_tcp_mm"]) + " mm",
                            decimal(s["fixed5_tcp_mm"]) + " mm", decimal(s["torque_rate_rms_nm_s"], 2) + r" \nms")
                           for key in NAMES for s in [report["summaries"][key]]]))
    heavy = [case for case in SPLITS["test"] if case.payload_kg == 5. and case.next_kg is None]
    commands.append(table("HeavyTable", "lrrrr",
                          ("Quỹ đạo", "HAC trước tối ưu", "Tọa độ", "DE", "PID + bù tải"),
                          [(KINDS[case.kind], *(decimal(report["runs"][method][case.name]["tcp_rmse_mm"])
                                               for method in NAMES)) for case in heavy]))
    cartesian = next(case for case in heavy if case.kind == "cartesian")
    commands.append(number(rows[cartesian.name]["above_rated_seconds_each"][3], "FinalRated"))
    commands.append(table("SwitchTable", "lrrr", ("Tải (kg)", r"$\|\dot q\|$ lúc đổi (rad/s)",
                                                  "RMSE TCP (mm)", "Vào dải (s)"),
                          [(f"{decimal(case.payload_kg, 1)} " + r"\(\rightarrow\) " + decimal(case.next_kg, 1),
                            decimal(rows[case.name]["switch_measured_speed_rad_s"]),
                            decimal(rows[case.name]["tcp_rmse_mm"]),
                            decimal(rows[case.name]["estimator"]["settled_s"]))
                           for case in SPLITS["test"] if case.next_kg is not None]))
    commands.append(table("VideoTable", "lrr",
                          ("Ca ghi hình", "Thời gian mô phỏng (s)", "RMSE TCP (mm)"),
                          [(item["label"].replace("→", r"\(\rightarrow\)"),
                            decimal(item["simulated_s"], 2), decimal(item["tcp_rmse_mm"]))
                           for item in movie["clips"]]))
    commands.append(rule_blocks(config["words"]))
    (SOURCE / "generated.tex").write_text("\n\n".join(commands) + "\n")
    plot_switches(trace_path, rows, final)


if __name__ == "__main__":
    main()
