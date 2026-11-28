"""Resume discrete rule tuning and benchmark the locked adaptive MuJoCo controller."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from hashlib import sha256
from itertools import product
import json
from multiprocessing import get_context
from pathlib import Path
import fcntl

import mujoco
import numpy as np

from .adaptive import (ANCHORS_KG, ESTIMATE_RATE_KG_S, ESTIMATE_TIME_CONSTANT,
                       MINIMUM_REGRESSOR, MINIMUM_TICKS, SIZES, WINDOW_TICKS,
                       JointHac, RuleBank, knots, labels, validate_bank)
from .adaptive_trials import (NEGATIVE_CASE, RESERVE, SELECT_CASES, TEST_CASES, TUNE_CASES,
                              prepare)
from .evaluate import score
from .hac import Hac
from .model import RATED, ROOT, make_model
from .tune import freeze

FAMILIES = ("shared", "joint_fixed", "joint_observed", "adaptive")
ALL_FAMILIES = ("current", *FAMILIES)
SHAPES = dict(shared=(1, 1), joint_fixed=(1, 6), joint_observed=(1, 6), adaptive=(3, 6))
OBSERVED = ("joint_observed", "adaptive")
BATCH = 8
ROUND_BUDGETS = (96, 192, 384)
SHORTLIST = 5
SEED = 671511
TARGET_REDUCTION = .15
WORK_DIR = ROOT / "artifacts" / "adaptive"
SPLITS = dict(tune=TUNE_CASES, select=SELECT_CASES, test=TEST_CASES, negative=(NEGATIVE_CASE,))
_TRIALS = {}
_UNIT = None
_ALPHA = None


def json_text(value, *, indent=None):
    return json.dumps(value, indent=indent, allow_nan=False, sort_keys=True)


def digest(value):
    return sha256(json_text(value).encode()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json_text(value, indent=2) + "\n")
    temp.replace(path)


def current():
    report = read(ROOT / "artifacts" / "tuning.json")
    return report["families"][report["selected_hac"]]["selected"]["parameters"]


def fingerprint():
    previous = freeze()
    for name in ("adaptive.py", "adaptive_trials.py", "adaptive_run.py"):
        previous["sha256"][f"b601/{name}"] = sha256((ROOT / "b601" / name).read_bytes()).hexdigest()
    previous["sha256"]["artifacts/tuning.json"] = sha256((ROOT / "artifacts/tuning.json").read_bytes()).hexdigest()
    return dict(fixed=previous, mujoco=mujoco.__version__, numpy=np.__version__, seed=SEED,
                masses_kg=ANCHORS_KG, rated_torque_nm=RATED.tolist(), budgets=ROUND_BUDGETS,
                estimator=dict(window_ticks=WINDOW_TICKS, minimum_ticks=MINIMUM_TICKS,
                               regressor_floor=MINIMUM_REGRESSOR, tau_s=ESTIMATE_TIME_CONSTANT,
                               rate_kg_s=ESTIMATE_RATE_KG_S, initial_kg=0.),
                splits={name: [asdict(case) for case in cases] for name, cases in SPLITS.items()})


def preflight():
    trials = iter(prepare(sum(SPLITS.values(), ())))
    screen = {}
    for split, cases in SPLITS.items():
        screen[split] = [dict(case=asdict(case), **next(trials).preflight()) for case in cases]
        rejected = [item["case"]["name"] for item in screen[split] if not item["accepted"]]
        print(f"preflight {split}: {len(cases)} cases, rejected={rejected}", flush=True)
    save(WORK_DIR / "preflight.json", dict(split_hash=digest(fingerprint()["splits"]),
                                          reserve=RESERVE, splits=screen))
    if any(item["accepted"] != (split != "negative") for split, cases in screen.items() for item in cases):
        raise RuntimeError("unexpected reference feasibility outcome")


def checked_screen():
    report = read(WORK_DIR / "preflight.json")
    if (report["split_hash"] != digest(fingerprint()["splits"])
            or any(item["accepted"] != (split != "negative")
                   for split, cases in report["splits"].items() for item in cases)):
        raise RuntimeError("rerun preflight before using new scenarios")
    return report


def lift(rules, alpha, size):
    if size == 7:
        return np.asarray(rules)
    small_e, small_de, small_out = [knots(value, 7) for value in alpha]
    e, de, out = [knots(value, size) for value in alpha]
    surface = small_out[np.asarray(rules) + 3]
    rows = np.array([np.interp(e, small_e, col) for col in surface.T]).T
    surface = np.array([np.interp(de, small_de, row) for row in rows])
    middle = size // 2
    result = abs(surface[..., None] - out).argmin(axis=-1) - middle
    for row, col in product(range(size), repeat=2):
        if row * size + col > middle * (size + 1):
            if row == middle or col == middle:
                result[row, col] = max(1, result[row, col])
            result[-row - 1, -col - 1] = -result[row, col]
    # A single old rank jump can span extra words on the refined lattice.
    # Average the lower and upper envelopes with the three-rank slope cap.
    grid = np.arange(size)
    lower = np.array([[np.min(result + 3 * (np.maximum(row - grid, 0)[:, None]
                                            + np.maximum(col - grid, 0)[None, :]))
                       for col in grid] for row in grid])
    balanced = (lower - lower[::-1, ::-1]) / 2
    result = np.trunc(balanced).astype(int)
    return validate_bank(result[None, None])[0, 0]


def change(table, row, col, delta):
    size = len(table)
    middle = size // 2
    value = table[row, col] + delta
    if (abs(value) > middle or row == col == size - 1
            or ((row == middle or col == middle) and value < 1)):
        return False
    leap = 2 if size == 7 else 3
    for r, c, sign in ((row, col, 1), (size - 1 - row, size - 1 - col, -1)):
        new = sign * value
        neighbors = ((r - 1, c, 1), (r + 1, c, -1), (r, c - 1, 1), (r, c + 1, -1))
        for nr, nc, direction in neighbors:
            if 0 <= nr < size and 0 <= nc < size and not 0 <= direction * (new - table[nr, nc]) <= leap:
                return False
    table[row, col], table[-row - 1, -col - 1] = value, -value
    return True


def initial(rules, mode):
    anchors, joints = SHAPES[mode]
    if joints == 1:
        return rules[None, None].copy()
    size = len(rules)
    variants = []
    for flat, direction in product(range(size**2 // 2 + 1, size**2), (-1, 1)):
        table = rules.copy()
        if change(table, *divmod(flat, size), direction):
            variants.append(table)
    order = np.random.default_rng(SEED + size).permutation(len(variants))
    return validate_bank(np.stack([variants[i] for i in order[:anchors * joints]])
                         .reshape(anchors, joints, size, size))


def mutate(parent, rng):
    size = parent.shape[-1]
    middle = size // 2
    anchors, joints = parent.shape[:2]
    mass = int(rng.integers(anchors))
    joint = int(rng.integers(joints))
    scope = rng.choice(("local", "joint", "mass", "bank"), p=(.47, .24, .18, .11))
    targets = list(product(range(anchors) if scope in ("joint", "bank") else (mass,),
                           range(joints) if scope in ("mass", "bank") else (joint,)))
    for attempt in range(80):
        flat = int(rng.integers(size**2 // 2 + 1, size**2))
        row, col = divmod(flat, size)
        if attempt < 40 and rng.random() > (1. / (1. + .6 * (abs(row - middle) + abs(col - middle)))):
            continue
        bank = parent.copy()
        delta = -1 if rng.integers(2) else 1
        changed = [change(bank[a, j], row, col, delta) for a, j in targets]
        if any(changed) and len({table.tobytes() for table in bank.reshape(-1, size, size)}) == anchors * joints:
            return bank
    return None


def build(mode, rules, alpha, unit):
    if mode == "current":
        return Hac(rules, alpha)
    return JointHac(mode, RuleBank(rules, alpha), unit if mode in OBSERVED else None)


def worker(task):
    split, mode, rules = task
    summary = {}
    for trial in _TRIALS[split]:
        metrics, _ = trial.run(build(mode, rules, _ALPHA, _UNIT))
        summary[trial.scenario.name] = dict(
            score=score(metrics), tcp_rmse_mm=metrics["tcp_rmse_mm"],
            issues=metrics["issues"], estimator=metrics.get("estimator"),
            switch_measured_speed_rad_s=metrics.get("switch_measured_speed_rad_s"),
        )
    return dict(rules=rules.tolist(), score=float(np.mean([case["score"] for case in summary.values()])),
                cases=summary)


def proposals(seed_bank, history, budget, size, mode):
    well_scored = sorted(history, key=lambda item: item["score"])[:SHORTLIST]
    candidates = {digest(item["rules"]) for item in history}
    next_batch = []
    for index in range(len(history), min(len(history) + BATCH, budget)):
        if index == 0:
            entry = seed_bank
        else:
            rng = np.random.default_rng([SEED, size, FAMILIES.index(mode), index])
            for _ in range(300):
                if well_scored and rng.random() < .88:
                    weights = np.arange(len(well_scored), 0., -1.)**2
                    elite = rng.choice(len(well_scored), p=weights / sum(weights))
                    parent = np.asarray(well_scored[elite]["rules"])
                else:
                    parent = seed_bank
                entry = mutate(parent, rng)
                if entry is not None and digest(entry.tolist()) not in candidates:
                    break
            else:
                # Diversify the seed with a reversible sequence of linguistic edits.
                entry = seed_bank
                for _ in range(500):
                    replacement = mutate(entry, rng)
                    if replacement is not None:
                        entry = replacement
                    if digest(entry.tolist()) not in candidates:
                        break
                else:
                    raise RuntimeError(f"{mode} search exhausted the reachable linguistic edits")
        candidates.add(digest(entry.tolist()))
        next_batch.append(entry)
    return next_batch


def family_search(pool, mode, size, budget, source, run_hash):
    path = WORK_DIR / f"checkpoint_{size}_{mode}.json"
    state = read(path) if path.exists() else dict(run_hash=run_hash, history=[], selection_by_budget={})
    if state["run_hash"] != run_hash:
        raise RuntimeError(f"checkpoint uses a different frozen configuration: {path}")
    history = state["history"]
    if str(budget) in state["selection_by_budget"]:
        return state["selection_by_budget"][str(budget)]
    seed_bank = initial(source, mode)
    while len(history) < budget:
        configs = proposals(seed_bank, history, budget, size, mode)
        for evaluated in pool.map(worker, [("tune", mode, bank) for bank in configs]):
            evaluated["id"] = len(history)
            history.append(evaluated)
        save(path, state)
        print(f"tuning {size} {mode}: {len(history)}/{budget}, best={min(e['score'] for e in history):.6f}",
              flush=True)
    shortlist = sorted(history[:budget], key=lambda item: item["score"])[:SHORTLIST]
    selection = list(pool.map(worker, [("select", mode, np.asarray(item["rules"])) for item in shortlist]))
    for ranked, item in zip(selection, shortlist, strict=True):
        ranked["tuning_id"], ranked["tuning_score"] = item["id"], item["score"]
    selection.sort(key=lambda item: item["score"])
    result = dict(winner=selection[0], shortlist=selection,
                  tuning_rel_improvement_last_quarter=(
                      1. - min(item["score"] for item in history[:budget])
                      / min(item["score"] for item in history[:budget * 3 // 4])))
    state["selection_by_budget"][str(budget)] = result
    save(path, state)
    print(f"selection {size} {mode}: {selection[0]['score']:.6f}", flush=True)
    return result


def comparison(adaptive, fixed, cases):
    loaded = [case for case in cases if max(case.payload_kg, case.next_kg or 0.) > 0.]
    avg = lambda result: float(np.mean([result[case.name]["tcp_rmse_mm"] for case in loaded]))
    traces = [adaptive[case.name] for case in cases if case.next_kg is not None]
    reduction = 1. - avg(adaptive) / avg(fixed)
    return dict(loaded_tcp_rmse_adaptive_mm=avg(adaptive), loaded_tcp_rmse_fixed_mm=avg(fixed),
                loaded_tcp_rmse_rel_reduction=reduction, reaches_rmse_target=reduction >= TARGET_REDUCTION,
                all_cases_pass=all(not adaptive[case.name]["issues"] for case in cases),
                switch_estimates_pass=all(item["estimator"]["reaches_deadline"] for item in traces),
                switch_measured_moving=all(item["switch_measured_speed_rad_s"] is not None
                                           and item["switch_measured_speed_rad_s"] > .03 for item in traces))


def tune(workers):
    global _UNIT, _ALPHA
    screen = checked_screen()
    fixed = fingerprint()
    run_hash = digest(dict(fixed=fixed, screen=screen))
    path = WORK_DIR / "locked.json"
    if path.exists():
        locked = read(path)
        if locked["run_hash"] != run_hash:
            raise RuntimeError("locked configuration comes from a different source or preflight")
        print("tuning already locked", flush=True)
        return
    _TRIALS["tune"] = prepare(TUNE_CASES)
    _TRIALS["select"] = prepare(SELECT_CASES)
    baseline = current()
    _ALPHA = baseline["alpha"]
    _UNIT = make_model(payload=1.)
    evaluations = []
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("fork")) as pool:
        for size in SIZES:
            source = lift(baseline["rules"], _ALPHA, size)
            for budget in ROUND_BUDGETS:
                results = {mode: family_search(pool, mode, size, budget, source, run_hash) for mode in FAMILIES}
                check = comparison(results["adaptive"]["winner"]["cases"],
                                   results["joint_fixed"]["winner"]["cases"], SELECT_CASES)
                evaluations.append(dict(size=size, budget_per_branch=budget, comparison=check, families=results))
                if all(check[key] for key in ("reaches_rmse_target", "all_cases_pass",
                                              "switch_estimates_pass", "switch_measured_moving")):
                    break
                # Use further equal-budget rounds only if search is still yielding improvements.
                if max(result["tuning_rel_improvement_last_quarter"] for result in results.values()) < .005:
                    break
            if all(check[key] for key in ("reaches_rmse_target", "all_cases_pass",
                                          "switch_estimates_pass", "switch_measured_moving")):
                break
    selected = min(evaluations, key=lambda run: (
        not all(run["comparison"][key] for key in ("reaches_rmse_target", "all_cases_pass",
                                                   "switch_estimates_pass", "switch_measured_moving")),
        not run["comparison"]["all_cases_pass"], run["size"]
        if run["comparison"]["all_cases_pass"] else np.inf, run["families"]["adaptive"]["winner"]["score"]))
    size = selected["size"]
    params = {mode: selected["families"][mode]["winner"]["rules"] for mode in FAMILIES}
    labels_array = np.asarray(labels(size))
    save(path, dict(run_hash=run_hash, fixed=fixed, screen_sha256=digest(screen), alpha=_ALPHA, size=size,
                    budget=selected["budget_per_branch"], selection=selected["comparison"], evaluations=evaluations,
                    rules=params, baseline=baseline, anchors_kg=ANCHORS_KG, terms=labels(size),
                    knots={name: knots(value, size).tolist() for name, value in zip(("e", "de", "u"), _ALPHA)},
                    adaptive_words=labels_array[np.asarray(params["adaptive"]) + size // 2].tolist()))
    print(f"locked {size}x{size}, {selected['budget_per_branch']} candidates per branch", flush=True)


def benchmark():
    screen = checked_screen()
    locked = read(WORK_DIR / "locked.json")
    if locked["run_hash"] != digest(dict(fixed=fingerprint(), screen=screen)):
        raise RuntimeError("benchmark requires the code, scenarios and model locked before the held-out run")
    trials = prepare(TEST_CASES + (NEGATIVE_CASE,))
    unit = make_model(payload=1.)
    runs, traces = {}, {}
    for mode in ALL_FAMILIES:
        params = locked["baseline"] if mode == "current" else dict(rules=locked["rules"][mode], alpha=locked["alpha"])
        runs[mode] = {}
        for trial in trials:
            metrics, trace = trial.run(build(mode, params["rules"], params["alpha"], unit))
            name = trial.scenario.name
            runs[mode][name] = metrics
            for key, values in trace.items():
                traces[f"{mode}/{name}/{key}"] = values
        print(f"benchmark {mode}: {sum(not runs[mode][c.name]['issues'] for c in TEST_CASES)}/{len(TEST_CASES)}",
              flush=True)
    comp = comparison(runs["adaptive"], runs["joint_fixed"], TEST_CASES)
    heavy = [case for case in TEST_CASES if case.payload_kg == 5. and case.next_kg is None]
    comp["fixed_5kg_pass"] = all(not runs["adaptive"][case.name]["issues"] for case in heavy)
    comp["home_5kg_rejected"] = not screen["splits"]["negative"][0]["accepted"]
    trace_path = WORK_DIR / "benchmark_traces.npz"
    temporary = trace_path.with_suffix(".tmp.npz")
    np.savez_compressed(temporary, **traces)
    temporary.replace(trace_path)
    save(WORK_DIR / "benchmark.json", dict(lock_sha256=digest(locked), traces_sha256=sha256(trace_path.read_bytes()).hexdigest(),
                                           comparison=comp, runs=runs))
    print(json_text(comp), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("preflight", "tune", "benchmark"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    with (WORK_DIR / ".run.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.stage == "preflight":
            preflight()
        elif args.stage == "tune":
            tune(args.workers)
        else:
            benchmark()


if __name__ == "__main__":
    main()
