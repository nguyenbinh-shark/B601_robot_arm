"""Tune PID and Mamdani, then benchmark their locked configurations against HAC."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import fcntl
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .adaptive import JointHac
from .adaptive_run import (BATCH, SHORTLIST, WORK_DIR as ADAPTIVE_DIR, build as build_hac,
                           checked_screen, digest, fingerprint, initial, mutate, read, save)
from .adaptive_trials import NEGATIVE_CASE, SELECT_CASES, TEST_CASES, TUNE_CASES, estimator_metrics, prepare
from .evaluate import score
from .feedback_compare import Mamdani, PID
from .interface import CONTROL_PERIOD as DT, TORQUE_LIMIT, TORQUE_RATE
from .model import ROOT, make_model

WORK_DIR = ROOT / "artifacts" / "feedback_compare"
SEED = 671528
BUDGET = 96
TUNED = ("pid", "pid_observed", "mamdani_nominal", "mamdani_observed")
HAC = {"hac_nominal": "joint_fixed", "hac_observed": "joint_observed", "hac_scheduled": "adaptive"}
LABELS = dict(pid="PID truyền thống", pid_observed="PID + bù tải",
              mamdani_nominal="Mamdani danh nghĩa", mamdani_observed="Mamdani + bù tải",
              hac_nominal="HAC danh nghĩa", hac_observed="HAC sáu bảng + bù tải",
              hac_scheduled="HAC 18 bảng + bù tải")
# Rows are proportional, integral, derivative coefficients in normalized units.
PID_RANGES = np.array([[.25, 4.], [.05, 18.], [.08, 2.5]])
PID_SEEDS = ((1.2, .5, .45), (2.15, .4, .5979), (1., 1.5, .8), (2.5, 4., .7),
             (2.5, 8., .9), (.65, .07, .3), (1.8, 2., 1.2), (3.3, 12., 1.5))
_TRIALS = {}
_UNIT = None


def provenance():
    hac = read(ADAPTIVE_DIR / "locked.json")
    if hac["run_hash"] != digest(dict(fixed=fingerprint(), screen=checked_screen())):
        raise ValueError("HAC benchmark provenance changed")
    files = ("feedback_benchmark.py", "feedback_compare.py")
    fixed = dict(hac_lock_sha256=digest(hac), seed=SEED, budget=BUDGET, shortlist=SHORTLIST,
                 pid_ranges=PID_RANGES.tolist(),
                 sha256={file: sha256(Path(__file__).with_name(file).read_bytes()).hexdigest()
                         for file in files})
    return fixed, hac


def controller(mode, parameters, unit):
    if mode in ("pid", "pid_observed"):
        return PID(mode, parameters, unit if mode == "pid_observed" else None)
    return JointHac(mode, Mamdani(parameters), unit if mode == "mamdani_observed" else None)


def candidate(mode, index, seed_rules, elites, used):
    if mode.startswith("pid") and index < len(PID_SEEDS):
        return np.repeat(np.asarray(PID_SEEDS[index])[:, None], 6, axis=1).tolist()
    if index == 0:
        return seed_rules.tolist()
    rng = np.random.default_rng([SEED, TUNED.index(mode), index])
    for _ in range(1000):
        parent = seed_rules
        if elites:
            ranked = np.arange(len(elites), 0., -1.)**2
            best = elites[rng.choice(len(elites), p=ranked / ranked.sum())]
            parent = np.asarray(best["parameters"])
        if mode.startswith("pid"):
            # Explore joint-specific changes around successful sets and shared gain directions.
            step = .24 if index < BUDGET // 2 else .13
            perturb = rng.normal(0., step, (3, 6))
            if rng.random() < .4:
                perturb = rng.normal(0., 1.4 * step, (3, 1))
            values = np.clip(parent * np.exp(perturb), PID_RANGES[:, :1], PID_RANGES[:, 1:])
        else:
            base = parent if rng.random() < .9 else seed_rules
            values = mutate(base, rng)
        if values is not None and digest(values.tolist()) not in used:
            return values.tolist()
    raise ValueError(f"unable to propose candidate {index} for {mode}")


def evaluate(task):
    split, mode, params = task
    cases = {}
    for trial in _TRIALS[split]:
        metrics, _ = trial.run(controller(mode, params, _UNIT))
        cases[trial.scenario.name] = dict(score=score(metrics), issues=metrics["issues"],
                                          tcp_rmse_mm=metrics["tcp_rmse_mm"])
    return dict(parameters=params, score=float(np.mean([item["score"] for item in cases.values()])), cases=cases)


def tune(workers):
    global _UNIT
    fixed, hac = provenance()
    path = WORK_DIR / "locked.json"
    if path.exists():
        if read(path)["fixed"] != fixed:
            raise ValueError("new code requires a fresh tuning run")
        print("PID and Mamdani configurations are already locked", flush=True)
        return
    _TRIALS["tune"], _TRIALS["select"] = prepare(TUNE_CASES), prepare(SELECT_CASES)
    _UNIT = make_model(payload=1.)
    seed = initial(np.asarray(hac["baseline"]["rules"]), "joint_fixed")
    selected = {}
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("fork")) as pool:
        for mode in TUNED:
            checkpoint = WORK_DIR / f"checkpoint_{mode}.json"
            state = read(checkpoint) if checkpoint.exists() else dict(fixed=fixed, history=[])
            if state["fixed"] != fixed:
                raise ValueError(f"stale tuning checkpoint for {mode}")
            history = state["history"]
            while len(history) < BUDGET:
                elites = sorted(history, key=lambda item: item["score"])[:SHORTLIST]
                used = {digest(item["parameters"]) for item in history}
                batch = []
                for index in range(len(history), min(len(history) + BATCH, BUDGET)):
                    params = candidate(mode, index, seed, elites, used)
                    used.add(digest(params))
                    batch.append(("tune", mode, params))
                for entry in pool.map(evaluate, batch):
                    entry["id"] = len(history)
                    history.append(entry)
                save(checkpoint, state)
                print(f"{mode}: {len(history)}/{BUDGET} best tuning {min(v['score'] for v in history):.6f}",
                      flush=True)
            if "selection" not in state:
                shortlist = sorted(history, key=lambda item: item["score"])[:SHORTLIST]
                results = pool.map(evaluate, [("select", mode, row["parameters"]) for row in shortlist])
                ranked = [dict(result, tuning_id=row["id"], tuning_score=row["score"])
                          for result, row in zip(results, shortlist, strict=True)]
                state["selection"] = sorted(ranked, key=lambda item: item["score"])
                save(checkpoint, state)
            selected[mode] = state["selection"][0]
            print(f"{mode}: selected {selected[mode]['score']:.6f}", flush=True)
    save(path, dict(fixed=fixed, selected=selected))


def summarize(rows):
    nominal = [rows[case.name] for case in TEST_CASES]
    loaded = [rows[case.name] for case in TEST_CASES if max(case.payload_kg, case.next_kg or 0.) > 0.]
    estimator = [rows[case.name]["estimator"] for case in TEST_CASES
                 if case.next_kg is not None and "estimator" in rows[case.name]]
    return dict(passed=sum(not row["issues"] for row in nominal), total=len(nominal),
                tcp_mm=float(np.mean([row["tcp_rmse_mm"] for row in nominal])),
                loaded_tcp_mm=float(np.mean([row["tcp_rmse_mm"] for row in loaded])),
                joint_mrad=float(1e3 * np.mean([row["joint_rmse_rad"] for row in nominal])),
                loaded_active_tcp_mm=float(np.mean([row["active_tcp_rmse_mm"] for row in loaded])),
                mean_rms_torque_rate_nm_s=float(np.mean([row["torque_rate_rms_nm_s"] for row in nominal])),
                mean_worst_torque_rated_s=float(np.mean([max(row["above_rated_seconds_each"]) for row in nominal])),
                peak_p99_us=max(row["controller_us"]["p99"] for row in nominal),
                switch_passed=sum(row["reaches_deadline"] for row in estimator) if estimator else None,
                worst_switch_s=max(row["settled_s"] for row in estimator)
                if estimator and all(row["settled_s"] is not None for row in estimator) else None)


def benchmark():
    fixed, hac = provenance()
    locked = read(WORK_DIR / "locked.json")
    if locked["fixed"] != fixed:
        raise ValueError("benchmark needs the locked PID and fuzzy configurations")
    for mode in TUNED:
        history = read(WORK_DIR / f"checkpoint_{mode}.json")
        if (len({digest(entry["parameters"]) for entry in history["history"]}) != BUDGET
                or len(history["history"]) != BUDGET or len(history["selection"]) != SHORTLIST
                or history["selection"][0] != locked["selected"][mode]):
            raise ValueError(f"incomplete search for {mode}")
    unit = make_model(payload=1.)
    trials = prepare(TEST_CASES + (NEGATIVE_CASE,))
    original = read(ADAPTIVE_DIR / "benchmark.json")["runs"]
    runs, traces = {}, {}
    for mode in (*TUNED, *HAC):
        rows = {}
        for trial in trials:
            case = trial.scenario
            backend = (build_hac(HAC[mode], hac["rules"][HAC[mode]], hac["alpha"], unit) if mode in HAC
                       else controller(mode, locked["selected"][mode]["parameters"], unit))
            m, tr = trial.run(backend)
            tau = tr["applied_torque"]
            error = tr["tcp"] - tr["target_tcp"]
            np.testing.assert_allclose(m["tcp_rmse_mm"], 1000 * np.sqrt(np.mean(np.sum(error**2, axis=1))))
            if np.any(abs(tau) > TORQUE_LIMIT + 1e-8) or np.any(abs(np.diff(tau, axis=0)) > DT * TORQUE_RATE + 1e-8):
                raise ValueError(f"actuation envelope violated: {mode}/{case.name}")
            if mode in HAC:
                np.testing.assert_allclose(m["tcp_rmse_mm"], original[HAC[mode]][case.name]["tcp_rmse_mm"], atol=1e-9)
            if "estimator" in m:
                event = 0 if case.switch_s is None else round(case.switch_s / DT)
                if estimator_metrics(tr, event) != m["estimator"]:
                    raise ValueError(f"estimator evidence mismatch: {mode}/{case.name}")
            rows[case.name] = m
            for signal, values in tr.items():
                traces[f"{mode}/{case.name}/{signal}"] = values
        runs[mode] = rows
        print(mode, summarize(rows), flush=True)
    trace_path = WORK_DIR / "traces.npz"
    temporary = trace_path.with_suffix(".tmp.npz")
    np.savez_compressed(temporary, **traces)
    temporary.replace(trace_path)
    save(WORK_DIR / "benchmark.json", dict(
        config_sha256=digest(locked), traces_sha256=sha256(trace_path.read_bytes()).hexdigest(),
        metrics={mode: summarize(rows) for mode, rows in runs.items()}, runs=runs))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("tune", "benchmark"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    with (WORK_DIR / ".run.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.stage == "tune":
            tune(args.workers)
        else:
            benchmark()


if __name__ == "__main__":
    main()
