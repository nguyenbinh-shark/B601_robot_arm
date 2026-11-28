"""Retune the six joint HAC surfaces around the observed tracking region."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import fcntl
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .adaptive import JOINT_INDEX, JointHac, knots, validate_bank
from .adaptive_run import (BATCH, WORK_DIR as ADAPTIVE_DIR, build as build_hac,
                           checked_screen, digest, fingerprint, mutate, read, save)
from .adaptive_trials import (KINDS, NEGATIVE_CASE, RESERVE, SELECT_CASES, SWITCHES,
                              TUNE_CASES, motion, prepare)
from .feedback_benchmark import WORK_DIR as COMPARE_DIR, controller as comparison_controller
from .hac import POSITION_DOMAIN, TORQUE_DOMAIN, VELOCITY_DOMAIN, rule_words
from .interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE
from .model import ROOT, make_model

WORK_DIR = ROOT / "artifacts" / "hac_refine"
SEED = 671554
BUDGET = 96
SHORTLIST = 10
ALPHA_RANGE = (.15, .75)
RATE_MARGIN = .16
TEST = tuple(motion("test", kind, mass, 50 + 3 * i + j)
             for i, mass in enumerate((0., .75, 1.75, 2.5, 3.75, 5.))
             for j, kind in enumerate(KINDS))
TEST += tuple(motion("test", KINDS[i % 2], first, 68 + i, next_kg=last)
              for i, (first, last) in enumerate(SWITCHES))
_TUNE_TRIALS = ()
_SELECT_TRIALS = ()
_UNIT = None
_ALPHA_OUT = None


def joint_knots(alpha):
    """Signed SQM for MIN,VN,N,W,P,VP,MAX on independently quantified axes."""
    alpha = np.asarray(alpha)
    if alpha.shape != (6,) or not np.all((alpha >= ALPHA_RANGE[0]) & (alpha <= ALPHA_RANGE[1])):
        raise ValueError("expected six bounded hedge weights")
    very = alpha * (2. - alpha)
    ones = np.ones(6)
    return np.column_stack((-ones, -very, -alpha, np.zeros(6), alpha, very, ones))


def coordinates(samples, grid):
    samples = np.clip(samples, -1., 1.)
    index = np.clip(np.count_nonzero(samples[:, None] >= grid, axis=1) - 1, 0, 5)
    lower = grid[JOINT_INDEX, index]
    return index, (samples - lower) / (grid[JOINT_INDEX, index + 1] - lower)


class RefinedBank:
    def __init__(self, parameters, alpha_out):
        bank = validate_bank(parameters["rules"])
        if bank.shape != (1, 6, 7, 7):
            raise ValueError("expected six distinct joint surfaces")
        self.rules = bank[0]
        if len({table.tobytes() for table in self.rules}) != 6:
            raise ValueError("expected six distinct joint surfaces")
        self.e = joint_knots(parameters["alpha_e"])
        self.de = joint_knots(parameters["alpha_de"])
        self.surface = knots(alpha_out, 7)[self.rules + 3]

    def correction(self, error, rate, payload):
        i, u = coordinates(error / POSITION_DOMAIN, self.e)
        j, v = coordinates(rate / VELOCITY_DOMAIN, self.de)
        a = (1. - u) * self.surface[JOINT_INDEX, i, j] + u * self.surface[JOINT_INDEX, i + 1, j]
        b = (1. - u) * self.surface[JOINT_INDEX, i, j + 1] + u * self.surface[JOINT_INDEX, i + 1, j + 1]
        return TORQUE_DOMAIN * ((1. - v) * a + v * b)

    def slopes(self):
        return dict(kp_nm_rad=(TORQUE_DOMAIN * self.surface[:, 4, 3]
                              / (POSITION_DOMAIN * self.e[:, 4])).tolist(),
                    kd_nm_s_rad=(TORQUE_DOMAIN * self.surface[:, 3, 4]
                                / (VELOCITY_DOMAIN * self.de[:, 4])).tolist())


def build_refined(parameters, alpha_out, unit):
    return JointHac("hac_refined", RefinedBank(parameters, alpha_out), unit)


def freeze():
    hac = read(ADAPTIVE_DIR / "locked.json")
    pid = read(COMPARE_DIR / "locked.json")
    if hac["run_hash"] != digest(dict(fixed=fingerprint(), screen=checked_screen())):
        raise ValueError("original HAC configuration no longer matches the model")
    fixed = dict(source_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                 hac_sha256=digest(hac), pid_sha256=digest(pid), seed=SEED,
                 budget=BUDGET, shortlist=SHORTLIST, alpha_range=ALPHA_RANGE,
                 test=[asdict(case) for case in TEST])
    return digest(fixed), hac, pid


def preflight():
    frozen, _, _ = freeze()
    trials = prepare(TEST + (NEGATIVE_CASE,))
    rows = {trial.scenario.name: trial.preflight() for trial in trials}
    save(WORK_DIR / "preflight.json", dict(run_sha256=frozen, reserve=RESERVE, cases=rows))
    if any(row["accepted"] == (name == NEGATIVE_CASE.name) for name, row in rows.items()):
        raise ValueError("independent tests do not have the required torque reserve")
    print(f"screened {len(TEST)} new cases and rejected HOME 5 kg", flush=True)
    return rows


def first_candidates(hac, pid):
    old = dict(rules=hac["rules"]["joint_observed"], alpha_e=[hac["alpha"][0]] * 6,
               alpha_de=[hac["alpha"][1]] * 6)
    bank = RefinedBank(old, hac["alpha"][2])
    p_norm, _, d_norm = np.asarray(pid["selected"]["pid_observed"]["parameters"])
    matched = (bank.surface[:, 4, 3] / p_norm, bank.surface[:, 3, 4] / d_norm)
    specified = [(old["alpha_e"], old["alpha_de"]), matched,
                 (matched[0] * .80, matched[1] * .92),
                 (matched[0] * .80, matched[1] * 1.55),
                 (matched[0] * .69, matched[1] * 1.70),
                 (matched[0] * .92, matched[1] * 1.60),
                 (np.array(old["alpha_e"]) * [1., .9, .67, .67, 1., .9], matched[1] * 1.48),
                 (matched[0] * .94, matched[1] * 1.28)]
    return [dict(rules=old["rules"], alpha_e=np.clip(e, *ALPHA_RANGE).tolist(),
                 alpha_de=np.clip(de, *ALPHA_RANGE).tolist()) for e, de in specified]


def rank_training(history):
    budget = (1. + RATE_MARGIN) * history[0]["stats"]["rate_rms_nm_s"]
    return sorted(history, key=lambda row: row["loss"]
                  + .10 * max(0., row["stats"]["rate_rms_nm_s"] - budget))


def propose(index, history, seeds, used):
    if index < len(seeds):
        return seeds[index]
    rng = np.random.default_rng([SEED, index])
    elite = rank_training(history)[:6]
    for _ in range(300):
        parent = rng.choice(elite)["parameters"] if rng.random() > .12 else rng.choice(seeds[1:])
        rules, e, de = np.asarray(parent["rules"]), np.array(parent["alpha_e"]), np.array(parent["alpha_de"])
        sigma = .20 if index < BUDGET * .65 else .10
        scope = rng.random()
        if scope < .35:
            replacement = mutate(rules, rng)
            if replacement is None:
                continue
            rules = replacement
        else:
            axes = rng.choice(2, size=1 if scope < .65 else 2, replace=False)
            for axis in axes:
                gains = (e, de)[axis]
                factors = rng.normal(0., sigma, size=6)
                if scope < .65:
                    factors[np.arange(6) != rng.choice(6, p=(.06, .21, .28, .29, .08, .08))] = 0.
                gains *= np.exp(factors)
        proposal = dict(rules=rules.tolist(), alpha_e=np.clip(e, *ALPHA_RANGE).tolist(),
                        alpha_de=np.clip(de, *ALPHA_RANGE).tolist())
        if digest(proposal) not in used:
            return proposal
    raise ValueError(f"cannot generate candidate {index}")


def aggregate(rows):
    values = list(rows.values())
    loaded = [value for value in values if max(value["scenario"]["payload_kg"],
                                               value["scenario"]["next_kg"] or 0.) > 0.]
    switches = [value for value in values if value["scenario"]["next_kg"] is not None]
    obj = dict(passed=sum(not value["issues"] for value in values), count=len(values),
               loaded_tcp_mm=float(np.mean([value["tcp_rmse_mm"] for value in loaded])),
               active_loaded_mm=float(np.mean([value["active_tcp_rmse_mm"] for value in loaded])),
               rate_rms_nm_s=float(np.mean([value["torque_rate_rms_nm_s"] for value in values])),
               mean_worst_rated_s=float(np.mean([max(value["above_rated_seconds_each"]) for value in values])),
               switches_pass=sum(value["estimator"]["reaches_deadline"] for value in switches),
               max_settle_s=max(value["estimator"]["settled_s"] for value in switches)
               if switches and all(value["estimator"]["settled_s"] is not None for value in switches) else None)
    return obj


def evaluate(task):
    split, parameters = task
    trials = _TUNE_TRIALS if split == "tune" else _SELECT_TRIALS
    rows = {trial.scenario.name: trial.run(build_refined(parameters, _ALPHA_OUT, _UNIT))[0] for trial in trials}
    stats = aggregate(rows)
    # A small cost for rate variation leaves backoff from very stiff feedback.
    loss = stats["loaded_tcp_mm"] + .020 * stats["rate_rms_nm_s"]
    loss += 20. * (stats["count"] - stats["passed"]) + 5. * (sum(
        trial.scenario.next_kg is not None for trial in trials) - stats["switches_pass"])
    return dict(parameters=parameters, stats=stats, loss=loss,
                cases={name: {key: row[key] for key in ("tcp_rmse_mm", "issues", "torque_rate_rms_nm_s")}
                       for name, row in rows.items()})


def tune(workers):
    global _TUNE_TRIALS, _SELECT_TRIALS, _UNIT, _ALPHA_OUT
    frozen, hac, pid = freeze()
    if read(WORK_DIR / "preflight.json")["run_sha256"] != frozen:
        raise ValueError("rerun screening before tuning")
    lock_path = WORK_DIR / "locked.json"
    if lock_path.exists():
        if read(lock_path)["run_sha256"] != frozen:
            raise ValueError("locked configuration no longer matches the study")
        return
    prepared = prepare(TUNE_CASES + SELECT_CASES)
    _TUNE_TRIALS, _SELECT_TRIALS = prepared[:len(TUNE_CASES)], prepared[len(TUNE_CASES):]
    _UNIT, _ALPHA_OUT = make_model(1.), hac["alpha"][2]
    seeds = first_candidates(hac, pid)
    path = WORK_DIR / "checkpoint.json"
    state = read(path) if path.exists() else dict(run_sha256=frozen, seed=SEED, history=[])
    if state["run_sha256"] != frozen:
        raise ValueError("stale checkpoint")
    history = state["history"]
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("fork")) as pool:
        while len(history) < BUDGET:
            used = {digest(row["parameters"]) for row in history}
            tasks = []
            for index in range(len(history), min(BUDGET, len(history) + BATCH)):
                params = propose(index, history, seeds, used)
                used.add(digest(params))
                tasks.append(("tune", params))
            for row in pool.map(evaluate, tasks):
                history.append(dict(row, id=len(history)))
            save(path, state)
            best = rank_training(history)[0]
            print(f"{len(history)}/{BUDGET} best candidate {best['id']}, "
                  f"RMSE {best['stats']['loaded_tcp_mm']:.5f} mm, "
                  f"rate {best['stats']['rate_rms_nm_s']:.5f} N·m/s", flush=True)
        shortlist = rank_training(history)[:SHORTLIST]
        shortlist = {row["id"]: row for row in (history[0], *shortlist)}
        entries = [dict(result, tuning_id=index) for result, index in zip(
            pool.map(evaluate, [("select", row["parameters"]) for row in shortlist.values()]),
            shortlist, strict=True)]
    old = next(row for row in entries if row["tuning_id"] == 0)
    # Keep the selected increase in RMS torque slew bounded relative to the incumbent.
    bound = (1. + RATE_MARGIN) * old["stats"]["rate_rms_nm_s"]
    eligible = [row for row in entries if row["stats"]["passed"] == len(SELECT_CASES)
                and row["stats"]["switches_pass"] == len(SWITCHES)
                and row["stats"]["rate_rms_nm_s"] <= bound]
    selected = min(eligible, key=lambda row: row["stats"]["loaded_tcp_mm"]) if eligible else old
    parameters = selected["parameters"]
    save(lock_path, dict(run_sha256=frozen, seed=SEED, chosen=selected, entries=entries, alpha_out=_ALPHA_OUT,
                         selection_rate_ceiling_nm_s=bound,
                         slopes=RefinedBank(parameters, _ALPHA_OUT).slopes(),
                         words=[rule_words(table) for table in parameters["rules"][0]]))
    print("selected", selected["tuning_id"], selected["stats"], flush=True)


def benchmark():
    frozen, hac, pid = freeze()
    lock, screen = read(WORK_DIR / "locked.json"), read(WORK_DIR / "preflight.json")
    if {lock["run_sha256"], screen["run_sha256"]} != {frozen}:
        raise ValueError("stale benchmark input")
    cases = prepare(TEST + (NEGATIVE_CASE,))
    unit = make_model(1.)
    modes = {
        "hac_old": lambda: build_hac("joint_observed", hac["rules"]["joint_observed"], hac["alpha"], unit),
        "hac_refined": lambda: build_refined(lock["chosen"]["parameters"], lock["alpha_out"], unit),
        "pid": lambda: comparison_controller("pid_observed", pid["selected"]["pid_observed"]["parameters"], unit),
    }
    results, traces = {}, {}
    for mode, build in modes.items():
        rows = {}
        for trial in cases:
            result, trace = trial.run(build())
            name = trial.scenario.name
            rows[name] = result
            if result["actuator_bound_exceeded"]:
                raise ValueError(f"actuator envelope violation {mode}/{name}")
            err = np.linalg.norm(trace["tcp"] - trace["target_tcp"], axis=1)
            np.testing.assert_allclose(result["tcp_rmse_mm"], 1000. * np.sqrt(np.mean(err**2)))
            for field, values in trace.items():
                traces[f"{mode}/{name}/{field}"] = values
        results[mode] = rows
    summaries = {mode: aggregate({case.name: rows[case.name] for case in TEST}) for mode, rows in results.items()}
    path = WORK_DIR / "traces.npz"
    temporary = path.with_suffix(".tmp.npz")
    np.savez_compressed(temporary, **traces)
    temporary.replace(path)
    save(WORK_DIR / "benchmark.json", dict(lock_sha256=digest(lock), runs=results, summary=summaries,
                                           traces_sha256=sha256(path.read_bytes()).hexdigest()))
    for mode, data in summaries.items():
        print(mode, data, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("preflight", "tune", "benchmark"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    WORK_DIR.mkdir(exist_ok=True)
    with (WORK_DIR / ".run.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.stage == "preflight":
            preflight()
        elif args.stage == "tune":
            tune(args.workers)
        else:
            benchmark()


if __name__ == "__main__":
    main()
