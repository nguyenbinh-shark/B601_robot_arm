"""Offline search using tuning and selection scenarios only."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import numpy as np

from .evaluate import prepare, score
from .hac import (ALPHA_MAX, ALPHA_MIN, BASE_ALPHA, BASE_RULES, Hac, NativeHac,
                  POSITION_DOMAIN, TERMS, TORQUE_DOMAIN, VELOCITY_DOMAIN, rule_words, validate_rules)
from .interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE
from .model import ROOT, source_fingerprints
from .runtime import PositionServo, TorquePD
from .scenarios import SELECT, TUNE

SEED = 6711027
BUDGET = 36
RULE_STAGE = 24
SHORTLIST = 5
DEFAULT_LIBRARY = ROOT / "artifacts/libb601_hac.so"
METHODS = ("hac_base", "hac_rules", "hac_semantics", "hac_combined", "pd", "position")
FROZEN_FILES = ("b601/evaluate.py", "b601/hac.py", "b601/interface.py", "b601/model.py",
                "b601/runtime.py", "b601/scenarios.py", "b601/sim.py", "b601/trajectory.py",
                "b601/tune.py", "native/hac.cpp")


def config(rules=BASE_RULES, alpha=BASE_ALPHA, gains=(1., 1.)):
    return dict(rules=np.asarray(rules).tolist(), alpha=list(alpha), gains=list(gains))


def build(method, params, native):
    if method == "position":
        return PositionServo(*params["gains"])
    if method == "pd":
        kp, kd = params["gains"]
        return TorquePD(kp * TORQUE_DOMAIN / POSITION_DOMAIN, kd * TORQUE_DOMAIN / VELOCITY_DOMAIN)
    if method not in METHODS:
        raise ValueError(f"unknown method {method}")
    return Hac(params["rules"], params["alpha"], native=native)


def freeze():
    return dict(source=source_fingerprints(), period_s=CONTROL_PERIOD,
                e_rad=POSITION_DOMAIN.tolist(), de_rad_s=VELOCITY_DOMAIN.tolist(),
                feedback_limit_nm=TORQUE_DOMAIN.tolist(), cap_nm=TORQUE_LIMIT.tolist(),
                slew_nm_s=TORQUE_RATE.tolist(),
                sha256={name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in FROZEN_FILES})


def evaluate(method, params, trials, native):
    backend = build(method, params, native)
    values = {trial.scenario.name: score(trial.run(backend)[0]) for trial in trials}
    return dict(parameters=params, score=float(np.mean(list(values.values()))), cases=values)


def neighbors(rules):
    for index in range(24):
        row, col = divmod(index, 7)
        for change in (-1, 1):
            proposal = rules.copy()
            proposal[row, col] += change
            proposal[6 - row, 6 - col] -= change
            try:
                yield validate_rules(proposal), 1. / (1. + abs(row - 3) + abs(col - 3))**2
            except ValueError:
                continue


def parameter_key(params):
    return (tuple(value for row in params["rules"] for value in row),
            tuple(params["alpha"]), tuple(params["gains"]))


def propose_rules(archive, seen, rng):
    for parent in rng.permutation(len(archive)):
        params = archive[parent]["parameters"]
        valid = []
        weights = []
        for proposal, weight in neighbors(np.array(params["rules"])):
            candidate = config(proposal, params["alpha"])
            if parameter_key(candidate) not in seen:
                valid.append(candidate)
                weights.append(weight)
        if valid:
            weights = np.array(weights)
            return valid[rng.choice(len(valid), p=weights / weights.sum())]
    raise RuntimeError("no available rule neighbor")


def propose_continuous(qualified, seen, rng, mode):
    for _ in range(512):
        parent = qualified[rng.integers(len(qualified))]["parameters"]
        if mode == "semantics":
            alpha = (rng.uniform(ALPHA_MIN, ALPHA_MAX, size=3) if rng.random() < .4
                     else np.clip(np.array(parent["alpha"]) + rng.normal(0, .065, 3), ALPHA_MIN, ALPHA_MAX))
            candidate = config(parent["rules"], alpha.round(4))
        else:
            gains = (rng.uniform([.65, .45], [2.15, 1.65]) if rng.random() < .45
                     else np.clip(np.array(parent["gains"]) * np.exp(rng.normal(0, .20, 2)),
                                  [.65, .45], [2.15, 1.65]))
            candidate = config(gains=gains.round(4))
        if parameter_key(candidate) not in seen:
            return candidate
    raise RuntimeError("no available continuous candidate")


def changed(params, method):
    rules, semantics, gains = parameter_key(params)
    base = parameter_key(config())
    return ((method == "hac_rules" and rules != base[0])
            or (method == "hac_semantics" and semantics != base[1])
            or (method == "hac_combined" and rules != base[0] and semantics != base[1])
            or (method in ("pd", "position") and gains != base[2]))


def search(method, tuning, selection, native):
    offsets = dict(hac_rules=0, hac_combined=0, hac_semantics=1, pd=2, position=3, hac_base=4)
    rng = np.random.default_rng(SEED + offsets[method])
    history = [evaluate(method, config(), tuning, native)]
    seen = {parameter_key(history[0]["parameters"])}
    if method == "hac_base":
        chosen = evaluate(method, config(), selection, native)
        return dict(history=history, shortlist=[chosen], selected=chosen)
    for i in range(1, BUDGET):
        ranked = sorted(history, key=lambda evaluation: evaluation["score"])
        rule_phase = method == "hac_rules" or (method == "hac_combined" and i < RULE_STAGE)
        if rule_phase:
            try:
                candidate = propose_rules(ranked[:6], seen, rng)
            except RuntimeError:
                candidate = propose_rules(ranked, seen, rng)
        else:
            if method == "hac_combined":
                ranked = [item for item in ranked
                          if parameter_key(item["parameters"])[0] != parameter_key(config())[0]]
            candidate = propose_continuous(ranked[:6], seen, rng,
                                           "semantics" if method.startswith("hac") else "gains")
        seen.add(parameter_key(candidate))
        entry = evaluate(method, candidate, tuning, native)
        entry["phase"] = "rules" if rule_phase else ("semantics" if method.startswith("hac") else "gains")
        history.append(entry)
    eligible = [item for item in history if changed(item["parameters"], method)]
    top = sorted(eligible, key=lambda evaluation: evaluation["score"])[:SHORTLIST]
    if len(top) != SHORTLIST:
        raise RuntimeError(f"incomplete candidate shortlist for {method}")
    reranked = []
    for item in top:
        comparison = evaluate(method, item["parameters"], selection, native)
        comparison["tuning_score"] = item["score"]
        reranked.append(comparison)
    reranked.sort(key=lambda evaluation: evaluation["score"])
    return dict(history=history, shortlist=reranked, selected=reranked[0])


def tune(native):
    tuning = prepare(TUNE)
    selection = prepare(SELECT, tuning[0].nominal)
    result = dict(seed=SEED, budget_per_tuned_family=BUDGET, combined_first_stage_including_base=RULE_STAGE,
                  shortlist_per_tuned_family=SHORTLIST, fixed=freeze(), terms=TERMS,
                  tuning_scenarios=[asdict(item) for item in TUNE],
                  selection_scenarios=[asdict(item) for item in SELECT], families={})
    for method in METHODS:
        entry = search(method, tuning, selection, native)
        if method.startswith("hac"):
            entry["selected_words"] = rule_words(entry["selected"]["parameters"]["rules"])
            entry["rule_changes"] = [
                dict(error=TERMS[row], rate_error=TERMS[col], old=TERMS[BASE_RULES[row, col] + 3],
                     new=entry["selected_words"][row][col])
                for row, col in np.argwhere(np.asarray(entry["selected"]["parameters"]["rules"]) != BASE_RULES)]
        result["families"][method] = entry
        print(f"{method}: {entry['selected']['score']:.6f} on selection", flush=True)
    # The deployment candidate follows the requested preference for direct rule tuning.
    result["selected_hac"] = min(("hac_rules", "hac_combined"),
                                 key=lambda method: result["families"][method]["selected"]["score"])
    return result


def write_json(destination, report):
    destination = Path(destination)
    staging = destination.with_suffix(destination.suffix + ".tmp")
    staging.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    staging.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out", type=Path, default=ROOT / "artifacts/tuning.json")
    args = parser.parse_args()
    result = tune(NativeHac(args.native))
    write_json(args.out, result)
    print(f"Preferred rule-tuned HAC: {result['selected_hac']}")


if __name__ == "__main__":
    main()
