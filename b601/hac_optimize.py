"""Compare coordinate search and differential evolution on the central HAC rules."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import fcntl
from hashlib import sha256
from itertools import product
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .adaptive_run import digest, read, save
from .adaptive_trials import KINDS, NEGATIVE_CASE, RESERVE, SWITCHES, motion, prepare
from .feedback_benchmark import controller as build_pid
from .hac import rule_words, validate_rules
from .hac_refine import (ALPHA_RANGE, WORK_DIR as REFINED_DIR, RefinedBank,
                         build_refined, freeze as freeze_refined)
from .model import ROOT, make_model

WORK_DIR = ROOT / "artifacts" / "hac_optimize"
SEED = 671608
BUDGET = 64
POPULATION = 16
SHORTLIST = 6
BATCH = 8
RATE_MARGIN = .10
METHODS = ("coordinate", "differential_evolution")
CELLS = ((4, 3), (3, 4), (4, 4), (4, 2))
_TRIALS = {}
_UNIT = None
_ALPHA_OUT = None


def make_cases(fixed, switch_pairs, start_idx, label):
    specs = [(*item, None) for item in fixed]
    specs.extend((KINDS[(i + 1) % 2], first, last) for i, (first, last) in enumerate(switch_pairs))
    cases = []
    for i, (kind, first, last) in enumerate(specs, start_idx):
        case = motion("test", kind, first, i, next_kg=last)
        if max(first, last or 0.) == 5.:
            case = replace(case, start=tuple(np.asarray(case.start) + [0., -.026, .033, 0., 0., 0.]))
        if i in (102, 120, 155, 157):
            # Inverse dynamics showed these starts left less than 15% reserve on J2.
            case = replace(case, start=tuple(np.asarray(case.start) + [0., .027, -.038, 0., 0., 0.]))
        cases.append(replace(case, name=case.name.replace("test_", label + "_", 1)))
    return tuple(cases)


SPLITS = {
    "tune": make_cases(tuple((k, 5.) for k in KINDS) +
                       (("segments", 3.75), ("cartesian", 1.75), ("step", 2.5)), SWITCHES[2:], 100, "opt_tune"),
    "select": make_cases(tuple((k, 5.) for k in KINDS) +
                         (("step", .75), ("segments", 1.75), ("segments", 2.5), ("cartesian", 3.75),
                          ("step", 4.5)), SWITCHES, 120, "opt_select"),
    "test": make_cases(tuple((kind, mass) for mass in (0., .75, 1.75, 2.5, 3.75, 5.) for kind in KINDS),
                       SWITCHES, 140, "opt_test"),
}


def freeze():
    version, _, pid = freeze_refined()
    baseline = read(REFINED_DIR / "locked.json")
    if baseline["run_sha256"] != version:
        raise ValueError("original HAC lock is stale")
    config = dict(source=sha256(Path(__file__).read_bytes()).hexdigest(), seed=SEED, budget=BUDGET,
                  baseline_sha256=digest(baseline), pid_sha256=digest(pid), rate_margin=RATE_MARGIN,
                  splits={name: [asdict(case) for case in items] for name, items in SPLITS.items()})
    return digest(config), baseline, pid


def preflight(run_hash):
    suite = {**SPLITS, "negative": (NEGATIVE_CASE,)}
    trials = iter(prepare(sum(suite.values(), ())))
    result = {split: {case.name: next(trials).preflight() for case in cases} for split, cases in suite.items()}
    save(WORK_DIR / "preflight.json", dict(run_sha256=run_hash, reserve=RESERVE, splits=result))
    errors = []
    for split, cases in result.items():
        rejected = [name for name, record in cases.items() if not record["accepted"]]
        print(f"{split}: {len(cases)} cases, rejected={rejected}", flush=True)
        if bool(rejected) != (split == "negative"):
            errors.extend(rejected)
    if errors or list(result["negative"].values())[0]["accepted"]:
        raise ValueError(f"trajectory feasibility screen did not pass: {errors}")


def central_tables(table):
    """Retain outer rules; enumerate valid edits within one rank of the four central pairs."""
    initial = tuple(table[r, c] for r, c in CELLS)
    options = {}
    for edits in product((-1, 0, 1), repeat=len(CELLS)):
        candidate = table.copy()
        for (r, c), rank, adjustment in zip(CELLS, initial, edits, strict=True):
            candidate[r, c] = rank + adjustment
            candidate[-r - 1, -c - 1] = -(rank + adjustment)
        try:
            options[edits] = validate_rules(candidate)
        except ValueError:
            continue
    ordered = sorted(options, key=lambda delta: (sum(abs(x) for x in delta), delta))
    return [options[key] for key in ordered]


class SearchSpace:
    def __init__(self, original, alpha_out):
        self.alpha_out = alpha_out
        anchors = np.asarray(original["alpha_e"] + original["alpha_de"])
        self.low = np.maximum(ALPHA_RANGE[0], .67 * anchors)
        self.high = np.minimum(ALPHA_RANGE[1], 1.38 * anchors)
        self.tables = [central_tables(table) for table in np.asarray(original["rules"])[0]]
        self.baseline = np.r_[(anchors - self.low) / (self.high - self.low), np.zeros(6)]

    def rank(self, joint, key):
        return min(int(len(self.tables[joint]) * key), len(self.tables[joint]) - 1)

    def encode_rank(self, joint, rank):
        return (rank + .5) / len(self.tables[joint])

    def parameters(self, x):
        x = np.clip(x, 0., 1.)
        alpha = self.low + x[:12] * (self.high - self.low)
        tables = [self.tables[joint][self.rank(joint, key)] for joint, key in enumerate(x[12:])]
        result = dict(rules=np.stack(tables)[None].tolist(), alpha_e=alpha[:6].tolist(), alpha_de=alpha[6:].tolist())
        RefinedBank(result, self.alpha_out)
        return result

    def neighbors(self, x, step):
        for axis in range(12):
            for direction in (-1., 1.):
                candidate = x.copy()
                candidate[axis] = np.clip(candidate[axis] + direction * step, 0., 1.)
                yield candidate
        for joint, table in enumerate(self.tables):
            for rank in range(len(table)):
                if rank != self.rank(joint, x[12 + joint]):
                    candidate = x.copy()
                    candidate[12 + joint] = self.encode_rank(joint, rank)
                    yield candidate


def summary(rows):
    fixed5 = [row for row in rows.values()
              if row["scenario"]["payload_kg"] == 5. and row["scenario"]["next_kg"] is None]
    loaded = [row for row in rows.values()
              if max(row["scenario"]["payload_kg"], row["scenario"]["next_kg"] or 0.) > 0.]
    switched = [row for row in rows.values() if row["scenario"]["next_kg"] is not None]
    return dict(passed=sum(not row["issues"] for row in rows.values()), count=len(rows),
                loaded_tcp_mm=float(np.mean([row["tcp_rmse_mm"] for row in loaded])),
                fixed5_tcp_mm=float(np.mean([row["tcp_rmse_mm"] for row in fixed5])),
                torque_rate_rms_nm_s=float(np.mean([row["torque_rate_rms_nm_s"] for row in rows.values()])),
                switches_passed=sum(row["estimator"]["reaches_deadline"] for row in switched),
                switch_count=len(switched),
                max_settle_s=max(row["estimator"]["settled_s"] for row in switched)
                if switched and all(row["estimator"]["settled_s"] is not None for row in switched) else None,
                max_rated_s=max(max(row["above_rated_seconds_each"]) for row in rows.values()))


def score(stats, ceiling):
    failures = stats["count"] - stats["passed"] + stats["switch_count"] - stats["switches_passed"]
    return (.62 * stats["loaded_tcp_mm"] + .38 * stats["fixed5_tcp_mm"]
            + .035 * max(0., stats["torque_rate_rms_nm_s"] - ceiling) + 30. * failures)


def evaluate(task):
    split, parameters = task
    cases = _TRIALS[split]
    rows = {trial.scenario.name: trial.run(build_refined(parameters, _ALPHA_OUT, _UNIT))[0] for trial in cases}
    return dict(stats=summary(rows), cases={name: {key: row[key] for key in
                ("tcp_rmse_mm", "torque_rate_rms_nm_s", "issues")} for name, row in rows.items()})


def load_checkpoint(path, run_hash):
    state = read(path) if path.exists() else dict(run_sha256=run_hash, history=[])
    if state["run_sha256"] != run_hash:
        raise ValueError(f"stale checkpoint {path}")
    return state


def coordinate_batch(space, history, count):
    if not history:
        directions = [candidate for candidate in space.neighbors(space.baseline, .18)
                      if np.any(candidate[12:] != space.baseline[12:])]
        rng = np.random.default_rng([SEED, 0])
        return [space.baseline, *(directions[i] for i in rng.permutation(len(directions))[:count - 1])]
    seen = {digest(row["parameters"]) for row in history}
    step = max(.045, .22 * (1. - len(history) / BUDGET))
    rng = np.random.default_rng([SEED, len(history)])
    chosen = []
    for parent in sorted(history, key=lambda row: row["loss"])[:6]:
        neighbors = list(space.neighbors(np.asarray(parent["vector"]), step))
        for i in rng.permutation(len(neighbors)):
            x = neighbors[i]
            identifier = digest(space.parameters(x))
            if identifier not in seen:
                chosen.append(x)
                seen.add(identifier)
                if len(chosen) == count:
                    return chosen
    raise ValueError("coordinate search exhausted feasible neighbors")


def de_batch(space, history):
    rng = np.random.default_rng([SEED, 1, len(history)])
    if not history:
        popped = [space.baseline]
        for index in range(1, POPULATION):
            x = space.baseline.copy()
            x[:12] += rng.normal(0., .17, 12)
            for joint in rng.choice(6, size=index % 3, replace=False):
                x[12 + joint] = space.encode_rank(joint, int(rng.integers(len(space.tables[joint]))))
            popped.append(np.clip(x, 0., 1.))
        return popped
    population = [min(history[slot::POPULATION], key=lambda row: row["loss"])
                  for slot in range(POPULATION)]
    vectors = np.asarray([row["vector"] for row in population])
    trials = []
    seen = {digest(row["parameters"]) for row in history}
    for i, parent in enumerate(vectors):
        for _ in range(80):
            a, b, c = rng.choice(np.delete(np.arange(POPULATION), i), 3, replace=False)
            proposal = np.clip(vectors[a] + .65 * (vectors[b] - vectors[c]), 0., 1.)
            swap = rng.random(18) < .66
            swap[rng.integers(18)] = True
            x = np.where(swap, proposal, parent)
            key = digest(space.parameters(x))
            if key not in seen:
                seen.add(key)
                trials.append(x)
                break
        else:
            raise ValueError("differential evolution stalled")
    return trials


def rank_selection(row, baseline, ceiling):
    current = row["stats"]
    return (current["count"] - current["passed"] + current["switch_count"] - current["switches_passed"],
            current["torque_rate_rms_nm_s"] > ceiling,
            int(current["loaded_tcp_mm"] > baseline["loaded_tcp_mm"])
            + int(current["fixed5_tcp_mm"] > baseline["fixed5_tcp_mm"]),
            score(current, ceiling))


def tune(run_hash, baseline, workers):
    global _UNIT, _ALPHA_OUT
    if read(WORK_DIR / "preflight.json")["run_sha256"] != run_hash:
        raise ValueError("repeat screening after modifying a scenario")
    path = WORK_DIR / "locked.json"
    if path.exists():
        if read(path)["run_sha256"] != run_hash:
            raise ValueError("stale optimization lock")
        return
    cases = prepare(SPLITS["tune"] + SPLITS["select"])
    count = len(SPLITS["tune"])
    _TRIALS.update(tune=cases[:count], select=cases[count:])
    _UNIT, _ALPHA_OUT = make_model(1.), baseline["alpha_out"]
    current = baseline["chosen"]["parameters"]
    space = SearchSpace(current, _ALPHA_OUT)
    options = {}
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("fork")) as pool:
        for method in METHODS:
            checkpoint = WORK_DIR / f"{method}.json"
            state = load_checkpoint(checkpoint, run_hash)
            history = state["history"]
            while len(history) < BUDGET:
                xs = coordinate_batch(space, history, BATCH) if method == "coordinate" else de_batch(space, history)
                parameters = [space.parameters(x) for x in xs]
                results = list(pool.map(evaluate, [("tune", params) for params in parameters]))
                baseline_stats = (history[0] if history else results[0])["stats"]
                ceiling = (1. + RATE_MARGIN) * baseline_stats["torque_rate_rms_nm_s"]
                for x, params, result in zip(xs, parameters, results, strict=True):
                    history.append(dict(result, candidate_id=len(history), vector=x.tolist(), parameters=params,
                                        loss=score(result["stats"], ceiling)))
                save(checkpoint, state)
                print(method, f"{len(history)}/{BUDGET}", f"best score {min(x['loss'] for x in history):.5f}",
                      flush=True)
            if "selection" not in state:
                shortlist = sorted(history[1:], key=lambda row: row["loss"])[:SHORTLIST]
                candidates = [history[0], *shortlist]
                results = list(pool.map(evaluate, [("select", row["parameters"]) for row in candidates]))
                state["selection"] = [dict(result, parameters=row["parameters"], candidate_id=row["candidate_id"])
                                      for row, result in zip(candidates, results, strict=True)]
                save(checkpoint, state)
            base = state["selection"][0]["stats"]
            selection_ceiling = (1. + RATE_MARGIN) * base["torque_rate_rms_nm_s"]
            options[method] = min(state["selection"], key=lambda row: rank_selection(row, base, selection_ceiling))
            print("selection", method, options[method]["stats"], flush=True)
    method, chosen = min(options.items(), key=lambda item: rank_selection(item[1], base, selection_ceiling))
    save(path, dict(run_sha256=run_hash, selection_baseline=base, selection_ceiling=selection_ceiling,
                    chosen_method=method, chosen=chosen, options=options, alpha_out=_ALPHA_OUT,
                    words=[rule_words(table) for table in chosen["parameters"]["rules"][0]]))


def benchmark(run_hash, baseline, pid):
    lock = read(WORK_DIR / "locked.json")
    if lock["run_sha256"] != run_hash or read(WORK_DIR / "preflight.json")["run_sha256"] != run_hash:
        raise ValueError("benchmark requires matching screened scenarios and locked parameters")
    unit = make_model(1.)
    trials = prepare(SPLITS["test"] + (NEGATIVE_CASE,))
    backends = {"reference": baseline["chosen"]["parameters"],
                **{mode: row["parameters"] for mode, row in lock["options"].items()}}
    rows, traces = {}, {}
    cache = {}
    for mode in (*backends, "pid"):
        signature = digest(backends[mode]) if mode in backends else "pid"
        if signature not in cache:
            records, signals = {}, {}
            for trial in trials:
                controller = (build_refined(backends[mode], lock["alpha_out"], unit) if mode in backends else
                              build_pid("pid_observed", pid["selected"]["pid_observed"]["parameters"], unit))
                row, trace = trial.run(controller)
                name = trial.scenario.name
                error = np.linalg.norm(trace["tcp"] - trace["target_tcp"], axis=1)
                np.testing.assert_allclose(row["tcp_rmse_mm"], 1000. * np.sqrt(np.mean(error**2)))
                if row["actuator_bound_exceeded"]:
                    raise ValueError(f"actuator envelope violation: {mode}/{name}")
                records[name], signals[name] = row, trace
            cache[signature] = (records, signals)
        rows[mode], values = cache[signature]
        for name, trace in values.items():
            traces.update({f"{mode}/{name}/{signal}": data for signal, data in trace.items()})
    groups = {mode: summary({name: row for name, row in values.items() if name != NEGATIVE_CASE.name})
              for mode, values in rows.items()}
    temp, path = WORK_DIR / "traces.tmp.npz", WORK_DIR / "traces.npz"
    np.savez_compressed(temp, **traces)
    temp.replace(path)
    save(WORK_DIR / "benchmark.json", dict(lock_sha256=digest(lock), summaries=groups, runs=rows,
                                          traces_sha256=sha256(path.read_bytes()).hexdigest()))
    for name, result in groups.items():
        print(name, result, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("preflight", "tune", "benchmark"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    WORK_DIR.mkdir(exist_ok=True)
    with (WORK_DIR / ".run.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run_hash, baseline, pid = freeze()
        if args.stage == "preflight":
            preflight(run_hash)
        elif args.stage == "tune":
            tune(run_hash, baseline, args.workers)
        else:
            benchmark(run_hash, baseline, pid)


if __name__ == "__main__":
    main()
