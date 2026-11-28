"""Check benchmark provenance and render adaptive linguistic surfaces and load steps."""

from hashlib import sha256

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
import numpy as np

from .adaptive import RuleBank
from .adaptive_run import (ALL_FAMILIES, FAMILIES, WORK_DIR, checked_screen, digest,
                           fingerprint, read, save)
from .adaptive_trials import (DT, NEGATIVE_CASE, SELECT_CASES, TEST_CASES, TUNE_CASES,
                              estimator_metrics)
from .artifact_paths import evidence_path
from .hac import POSITION_DOMAIN, TORQUE_DOMAIN, VELOCITY_DOMAIN
from .interface import TORQUE_LIMIT, TORQUE_RATE
from .model import RATED


def require(condition, message):
    if not condition:
        raise ValueError(message)


def audit_surface(bank, masses):
    epsilon = 1e-7
    for mass in (*masses, 1.25, 3.75):
        for axis, nodes in enumerate((bank.e, bank.de)):
            for node in nodes:
                for transverse in (-.82, -.31, .13, .69):
                    point = [np.full(6, node), np.full(6, transverse)]
                    if axis == 1:
                        point.reverse()
                    left, right = point.copy(), point.copy()
                    left[axis], right[axis] = point[axis] - epsilon, point[axis] + epsilon
                    low = bank.normalized(*left, mass)
                    high = bank.normalized(*right, mass)
                    require(np.all((high - low >= -1e-12) & (high - low < 1e-5)), "rule surface kink in value")
                    np.testing.assert_allclose(bank.normalized(*point, mass),
                                               -bank.normalized(*(-value for value in point), mass), atol=1e-12)
        np.testing.assert_allclose(bank.normalized(np.zeros(6), np.zeros(6), mass), 0., atol=1e-12)
    e = np.linspace(-.7, .7, 6)
    de = np.linspace(.5, -.5, 6)
    for mass in masses:
        np.testing.assert_allclose(bank.normalized(e, de, mass - epsilon),
                                   bank.normalized(e, de, mass + epsilon), atol=1e-6)


def audit(locked, report, traces, trace_path):
    screen = checked_screen()
    require(locked["run_hash"] == digest(dict(fixed=fingerprint(), screen=screen)), "stale lock")
    require(report["lock_sha256"] == digest(locked), "report disagrees with lock")
    require(report["traces_sha256"] == sha256(trace_path.read_bytes()).hexdigest(), "stale traces")
    cases = TEST_CASES + (NEGATIVE_CASE,)
    all_cases = TUNE_CASES + SELECT_CASES + cases
    require(len(set(item.seed for item in all_cases)) == len(all_cases), "split seed collision")
    require(len(set(item.start for item in all_cases)) == len(all_cases), "split pose collision")
    split_steps = {}
    for stage in locked["evaluations"]:
        size, budget = stage["size"], stage["budget_per_branch"]
        for family in FAMILIES:
            history = read(WORK_DIR / f"checkpoint_{size}_{family}.json")
            require(history["run_hash"] == locked["run_hash"], "stale checkpoint")
            require(len(history["history"]) >= budget, "partial tuning")
            records = history["history"][:budget]
            require(len({digest(record["rules"]) for record in records}) == budget, "duplicate candidate")
            for record in records:
                require(set(record["cases"]) == {item.name for item in TUNE_CASES}, "wrong tuning cases")
                RuleBank(record["rules"], locked["alpha"])
            selection = stage["families"][family]
            require(selection == history["selection_by_budget"][str(budget)], "selection disagrees with checkpoint")
            for entry in selection["shortlist"]:
                require(set(entry["cases"]) == {item.name for item in SELECT_CASES}, "wrong selection cases")
                require(entry["rules"] == records[entry["tuning_id"]]["rules"], "selection outside shortlist")
        split_steps[str(size)] = budget
    for family in FAMILIES:
        bank = RuleBank(locked["rules"][family], locked["alpha"])
        matrices = bank.rules.reshape(-1, locked["size"], locked["size"])
        require(len({matrix.tobytes() for matrix in matrices}) == len(matrices), "duplicate linguistic surfaces")
    audit_surface(RuleBank(locked["rules"]["adaptive"], locked["alpha"]), locked["anchors_kg"])
    for mode in ALL_FAMILIES:
        for case in cases:
            key = f"{mode}/{case.name}"
            trace = {name: traces[f"{key}/{name}"] for name in
                     ("time", "q", "target_q", "tcp", "target_tcp", "applied_torque",
                      "payload_kg", "estimated_kg", "contacts", "target_dq")}
            row = report["runs"][mode][case.name]
            tcp_error = trace["tcp"] - trace["target_tcp"]
            torque = trace["applied_torque"]
            rate = np.diff(torque, axis=0) / DT
            np.testing.assert_allclose(1000 * np.sqrt(np.mean(np.sum(tcp_error**2, axis=1))), row["tcp_rmse_mm"])
            np.testing.assert_allclose(np.sqrt(np.mean((trace["q"] - trace["target_q"])**2)), row["joint_rmse_rad"])
            np.testing.assert_allclose(np.sum(abs(torque) > RATED, axis=0) * DT, row["above_rated_seconds_each"])
            require(np.count_nonzero(trace["contacts"]) == row["contact_ticks"], f"contact mismatch {key}")
            require(not np.any(np.abs(torque) > TORQUE_LIMIT + 1e-8)
                    and not np.any(np.abs(rate) > TORQUE_RATE + 1e-7), f"actuation envelope {key}")
            current = trace["payload_kg"]
            event = 0 if case.switch_s is None else round(case.switch_s / DT)
            expected = np.full(len(current), case.payload_kg)
            if case.switch_s is not None:
                expected[event:] = case.next_kg
                require(np.linalg.norm(trace["target_dq"][event]) > .03, f"switch reference idle {key}")
            np.testing.assert_array_equal(current, expected)
            if "estimator" in row:
                estimate = trace["estimated_kg"]
                require(estimate[0] == 0. and np.all((0. <= estimate) & (estimate <= 5.)), f"observer range {key}")
                require(estimator_metrics(trace, event) == row["estimator"], f"settling mismatch {key}")
    save(WORK_DIR / "verification.json", dict(lock_sha256=report["lock_sha256"], histories=split_steps,
                                              test_cases=len(TEST_CASES), negative_cases=1,
                                              backends=len(ALL_FAMILIES), verified_traces=len(cases) * len(ALL_FAMILIES),
                                              rule_surface_checks=["order", "symmetry", "neutrality", "continuity"],
                                              benchmark_gate=report["comparison"]))


def surfaces(locked):
    bank = RuleBank(locked["rules"]["adaptive"], locked["alpha"])
    axis = np.linspace(-1., 1., 81)
    x, y = np.meshgrid(axis, axis)
    normalized = bank.surfaces
    cmap = plt.get_cmap("coolwarm")
    for joint in range(6):
        fig = plt.figure(figsize=(11, 3.7), layout="constrained")
        scale = TORQUE_DOMAIN[joint]
        color = Normalize(-scale, scale)
        for anchor, mass in enumerate(locked["anchors_kg"]):
            ax = fig.add_subplot(1, 3, anchor + 1, projection="3d")
            points = np.array([bank.normalized(np.full(6, e), np.full(6, de), mass)[joint]
                               for e, de in zip(x.ravel(), y.ravel(), strict=True)]).reshape(x.shape)
            ax.plot_surface(x * POSITION_DOMAIN[joint], y * VELOCITY_DOMAIN[joint], points * scale,
                            cmap=cmap, norm=color, rcount=49, ccount=49, edgecolor="none")
            xe, yde = np.meshgrid(bank.e * POSITION_DOMAIN[joint], bank.de * VELOCITY_DOMAIN[joint])
            ax.scatter(xe, yde, normalized[anchor, joint].T * scale, color="#172433", s=3, depthshade=False)
            ax.set(xlabel="e (rad)", ylabel="de (rad/s)", zlim=(-scale, scale),
                   title=f"{mass:g} kg")
            ax.view_init(elev=28, azim=-132)
        fig.suptitle(f"J{joint + 1} · Momen phản hồi HAC theo tải ước lượng (N·m)", fontsize=13)
        fig.colorbar(plt.cm.ScalarMappable(norm=color, cmap=cmap), ax=fig.axes, shrink=.68, label="N·m")
        fig.savefig(WORK_DIR / f"rule_surface_J{joint + 1}.png", dpi=170)
        plt.close(fig)
    terms = locked["terms"]
    lines = ["# Bảng luật HAC thích nghi", "",
             "Hàng là sai số góc e. Cột là sai số vận tốc de. Ô là nhãn momen phản hồi.",
             "Khối lượng là mốc của tải ước lượng. Các góc và momen lượng hóa tại ba trục nằm trong locked.json.", ""]
    for joint in range(6):
        for anchor, mass in enumerate(locked["anchors_kg"]):
            lines.extend((f"## J{joint + 1} · {mass:g} kg", "",
                          "| e / de | " + " | ".join(terms) + " |",
                          "|---" * (len(terms) + 1) + "|"))
            for term, row in zip(terms, locked["adaptive_words"][anchor][joint], strict=True):
                lines.append("| " + " | ".join((term, *row)) + " |")
            lines.append("")
    (WORK_DIR / "rules.md").write_text("\n".join(lines))


def steps(report, traces):
    selected = [case for case in TEST_CASES if case.switch_s is not None]
    fig, axes = plt.subplots(2, len(selected), figsize=(13.6, 6.1), layout="constrained", sharex=True)
    for col, case in enumerate(selected):
        key = f"adaptive/{case.name}"
        time = traces[f"{key}/time"] - case.switch_s
        window = (time >= -.42) & (time <= 2.05)
        actual = traces[f"{key}/payload_kg"]
        estimates = traces[f"{key}/estimated_kg"]
        top, bottom = axes[:, col]
        top.fill_between(time[window], actual[window] - .5, actual[window] + .5,
                         color="#bde2ca", alpha=.65, step="post", label="Dung sai ±0,5 kg")
        top.step(time[window], actual[window], where="post", color="#25303d", ls="--", label="Tải mô hình")
        top.plot(time[window], estimates[window], color="#087f5b", lw=2, label="Ước lượng")
        settle = report["runs"]["adaptive"][case.name]["estimator"]["settled_s"]
        if settle is not None:
            top.scatter([settle], [estimates[round((case.switch_s + settle) / DT)]], s=18, color="#087f5b", zorder=5)
        motion = "Đường thẳng TCP" if case.kind == "cartesian" else "Quỹ đạo khớp"
        top.set(title=f"{case.payload_kg:g} → {case.next_kg:g} kg · {motion}", ylim=(-.75, 5.75))
        for mode, label, color in (("adaptive", "HAC thích nghi", "#087f5b"),
                                   ("joint_observed", "HAC bù tải", "#527f9e")):
            path = f"{mode}/{case.name}"
            error = 1000. * np.linalg.norm(traces[f"{path}/tcp"] - traces[f"{path}/target_tcp"], axis=1)
            bottom.plot(time[window], error[window], label=label, color=color, lw=1.6)
        for ax in (top, bottom):
            ax.axvline(0., color="#738091", lw=.8)
            ax.grid(alpha=.18)
        bottom.set(xlabel="Thời gian từ lúc đổi tải (s)", xlim=(-.4, 2.05))
    axes[0, 0].set_ylabel("Khối lượng (kg)")
    axes[1, 0].set_ylabel("Sai số TCP (mm)")
    axes[0, 0].legend(loc="best", fontsize=8)
    axes[1, 0].legend(loc="best", fontsize=8)
    fig.suptitle("Đổi tải khi tay đang chuyển động · Tập kiểm thử độc lập", fontsize=14)
    fig.savefig(WORK_DIR / "load_changes.png", dpi=180)
    plt.close(fig)


def main():
    locked = read(WORK_DIR / "locked.json")
    report = read(WORK_DIR / "benchmark.json")
    trace_path = evidence_path(WORK_DIR / "benchmark_traces.npz")
    with np.load(trace_path) as traces:
        audit(locked, report, traces, trace_path)
        steps(report, traces)
    surfaces(locked)
    print(f"Verified {len(ALL_FAMILIES)} backends and {len(TEST_CASES) + 1} cases per backend.")


if __name__ == "__main__":
    main()
