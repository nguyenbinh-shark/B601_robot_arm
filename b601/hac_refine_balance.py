"""Continue the frozen HAC search near the torque-rate ceiling."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import fcntl
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from . import hac_refine as study
from .adaptive_run import digest, read, save
from .hac import rule_words
from .model import make_model


def neighborhood(entries):
    parents = sorted((row for row in entries if row["tuning_id"] != 0),
                     key=lambda row: row["stats"]["loaded_tcp_mm"])
    # Cover both the most accurate entries and the entries closest to the ceiling.
    pool = {row["tuning_id"]: row for row in (
        *parents[:3], *sorted(parents, key=lambda row: row["stats"]["rate_rms_nm_s"])[:3])}
    variants = {}
    for index, row in pool.items():
        cfg = row["parameters"]
        for e_factor, de_factor in ((1., 1.07), (1.025, 1.12), (1., 1.20), (1.04, 1.25)):
            parameters = dict(rules=cfg["rules"],
                              alpha_e=np.clip(np.asarray(cfg["alpha_e"]) * e_factor, *study.ALPHA_RANGE).tolist(),
                              alpha_de=np.clip(np.asarray(cfg["alpha_de"]) * de_factor, *study.ALPHA_RANGE).tolist())
            variants[digest(parameters)] = dict(parent_id=index, parameters=parameters)
    return list(variants.values())


def run(workers):
    directory = study.WORK_DIR
    lock_path = directory / "locked.json"
    initial_path = directory / "selection_initial.json"
    if not initial_path.exists():
        save(initial_path, read(lock_path))
    old = read(initial_path)
    locked = read(lock_path)
    if "balance" in locked:
        return
    frozen, _, _ = study.freeze()
    if old["run_sha256"] != frozen or locked != old or (directory / "benchmark.json").exists():
        raise ValueError("balance requires the original selection before evaluating the independent split")
    options = neighborhood(old["entries"])
    signature = dict(base_sha256=digest(old), source_sha256=sha256(Path(__file__).read_bytes()).hexdigest())
    path = directory / "balance_checkpoint.json"
    state = read(path) if path.exists() else dict(fixed=signature, tuning=[], selection=[])
    if state["fixed"] != signature:
        raise ValueError("stale balance results")
    prepared = study.prepare(study.TUNE_CASES + study.SELECT_CASES)
    study._TUNE_TRIALS, study._SELECT_TRIALS = prepared[:len(study.TUNE_CASES)], prepared[len(study.TUNE_CASES):]
    study._UNIT, study._ALPHA_OUT = make_model(1.), old["alpha_out"]
    ceiling = old["selection_rate_ceiling_nm_s"]
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("fork")) as pool:
        for start in range(len(state["tuning"]), len(options), study.BATCH):
            batch = options[start:start + study.BATCH]
            for i, row in enumerate(pool.map(study.evaluate, [("tune", candidate["parameters"]) for candidate in batch])):
                state["tuning"].append(dict(row, parent_id=batch[i]["parent_id"], variant=start + i))
            save(path, state)
            print(f"balance tuning {len(state['tuning'])}/{len(options)}", flush=True)
        # Use the full small neighborhood for selection near the constrained optimum.
        remaining = state["tuning"][len(state["selection"]):]
        for start in range(0, len(remaining), study.BATCH):
            batch = remaining[start:start + study.BATCH]
            for row, candidate in zip(pool.map(study.evaluate, [("select", run["parameters"]) for run in batch]),
                                      batch, strict=True):
                state["selection"].append(dict(row, parent_id=candidate["parent_id"], variant=candidate["variant"]))
            save(path, state)
            print(f"balance selection {len(state['selection'])}/{len(options)}", flush=True)
    eligible = [row for row in old["entries"] + state["selection"]
                if row["stats"]["passed"] == len(study.SELECT_CASES)
                and row["stats"]["switches_pass"] == len(study.SWITCHES)
                and row["stats"]["rate_rms_nm_s"] <= ceiling]
    chosen = min(eligible, key=lambda row: row["stats"]["loaded_tcp_mm"])
    parameters = chosen["parameters"]
    save(lock_path, dict(old, chosen=chosen, balance=dict(signature, variants=len(options)),
                         slopes=study.RefinedBank(parameters, old["alpha_out"]).slopes(),
                         words=[rule_words(table) for table in parameters["rules"][0]]))
    print("balanced", chosen.get("variant", chosen.get("tuning_id")), chosen["stats"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    with (study.WORK_DIR / ".run.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run(args.workers)


if __name__ == "__main__":
    main()
