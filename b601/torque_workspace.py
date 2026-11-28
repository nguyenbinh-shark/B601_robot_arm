"""Sample static payload reach and validate rated-torque figure-eight paths."""

from dataclasses import replace
from hashlib import sha256

import mujoco as mj
import numpy as np
from scipy.stats import qmc

from .adaptive_run import digest, read, save
from .adaptive_trials import LoadTrial, START
from .hac_extended import CASES, OUT as EXTENDED_DIR, boundary, locked_inputs
from .hac_refine import build_refined
from .interface import ACCELERATION, CONTROL_PERIOD as DT, TORQUE_LIMIT, TORQUE_RATE, VELOCITY
from .model import RATED, ROOT, make_model

OUT = ROOT / "artifacts" / "torque_workspace"
MASSES = np.array([.75, 1.25, 2.5, 5.])
RADIUS_EDGES = np.linspace(0., .8, 33)
HEIGHT_EDGES = np.linspace(.075, .875, 41)


def static_samples(nominal, unit):
    low, high = nominal.jnt_range.T
    rng = qmc.Sobol(d=5, scramble=True, seed=671810)
    global_sample = qmc.scale(rng.random_base2(15), low[1:] + .015, high[1:] - .015)
    rng = qmc.Sobol(d=5, scramble=True, seed=671811)
    # Densify the compact configurations where the 5 kg static budget is viable.
    margin = (.36, .44, .70, .42, 1.5)
    local_sample = qmc.scale(rng.random_base2(14), np.maximum(low[1:] + .015, START[1:] - margin),
                             np.minimum(high[1:] - .015, START[1:] + margin))
    candidates = np.vstack((global_sample, local_sample))
    history = np.empty((len(candidates), 8))
    gravity = np.empty((len(candidates), len(MASSES), 6))
    data, payload = mj.MjData(nominal), mj.MjData(unit)
    index, contacts, outside_height = 0, 0, 0
    for joints in candidates:
        q = np.r_[0., joints]
        data.qpos[:] = payload.qpos[:] = q
        mj.mj_fwdPosition(nominal, data)
        if data.ncon:
            contacts += 1
            continue
        tcp = data.site("tcp").xpos
        radius = np.linalg.norm(tcp[:2] - data.xanchor[0, :2])
        if not HEIGHT_EDGES[0] <= tcp[2] < HEIGHT_EDGES[-1] or radius >= RADIUS_EDGES[-1]:
            outside_height += 1
            continue
        mj.mj_fwdVelocity(nominal, data)
        mj.mj_fwdPosition(unit, payload)
        mj.mj_fwdVelocity(unit, payload)
        history[index] = np.r_[q, radius, tcp[2]]
        gravity[index] = data.qfrc_bias + MASSES[:, None] * (payload.qfrc_bias - data.qfrc_bias)
        index += 1
    return history[:index], gravity[:index], dict(sampled=len(candidates), rejected_contact=contacts,
                                                  rejected_region=outside_height, retained=index)


def sample_workspace(nominal, unit):
    history, gravity, meta = static_samples(nominal, unit)
    q = history[:, :6]
    radius, height = history[:, 6], history[:, 7]
    ratio = np.max(np.abs(gravity) / RATED, axis=2)
    row = np.searchsorted(HEIGHT_EDGES, height, side="right") - 1
    col = np.searchsorted(RADIUS_EDGES, radius, side="right") - 1
    best = np.full((len(MASSES), len(HEIGHT_EDGES) - 1, len(RADIUS_EDGES) - 1), np.inf)
    witness = []
    for i, mass in enumerate(MASSES):
        np.minimum.at(best[i], (row, col), ratio[:, i])
        okay = np.flatnonzero(ratio[:, i] <= 1.)
        if not len(okay):
            witness.append(dict(mass_kg=float(mass), feasible_samples=0))
            continue
        selected = okay[np.argmax(radius[okay])]
        witness.append(dict(mass_kg=float(mass), feasible_samples=len(okay), sample=int(selected),
                            radius_m=float(radius[selected]), height_m=float(height[selected]),
                            maximum_rated_fraction=float(ratio[selected, i]), q_rad=q[selected].tolist(),
                            gravity_nm=gravity[selected, i].tolist()))
    best[~np.isfinite(best)] = np.nan
    np.savez_compressed(OUT / "workspace.npz", q=q, radius=radius, height=height, ratio=ratio,
                        masses_kg=MASSES, radius_edges=RADIUS_EDGES, height_edges=HEIGHT_EDGES, bins=best)
    return dict(meta, witnesses=witness), q, radius, height, ratio[:, 0]


def candidate_poses(q, radius, height, ratio):
    """Sample the high-reach side at three gravity reserves and four heights."""
    selected = []
    for z0, z1 in ((.16, .31), (.31, .46), (.46, .60), (.60, .75)):
        for bound in (.72, .83, .93):
            pool = np.flatnonzero((height >= z0) & (height < z1) & (ratio <= bound))
            if len(pool):
                ordered = pool[np.argsort(-radius[pool], kind="stable")]
                chosen = ordered[0]
                selected.append(chosen)
                # The second orientation has a different wrist pitch, not just a neighboring q.
                alternatives = ordered[np.abs(q[ordered, 3] - q[chosen, 3]) >= .18]
                if len(alternatives):
                    selected.append(alternatives[0])
    return sorted(set(selected), key=lambda index: -radius[index])


def coarse_motion(case, nominal, plant):
    path = case.trajectory(nominal)
    data = mj.MjData(plant)
    peak, static, reach = 0., 0., 0.
    for t in np.linspace(0., path.duration, 481):
        ref = path.at(t)
        if (np.any(ref.q_d < plant.jnt_range[:, 0]) or np.any(ref.q_d > plant.jnt_range[:, 1])
                or np.any(abs(ref.dq_d) > VELOCITY) or np.any(abs(ref.ddq_d) > ACCELERATION)):
            raise ValueError("reference exceeds joint motion limits")
        data.qpos[:], data.qvel[:], data.qacc[:] = ref.q_d, ref.dq_d, ref.ddq_d
        mj.mj_inverse(plant, data)
        if data.ncon:
            raise ValueError("reference self-contact")
        peak = max(peak, np.max(abs(data.qfrc_inverse) / RATED))
        reach = max(reach, np.linalg.norm(path.target(t)[:2] - data.xanchor[0, :2]))
        data.qvel[:] = 0.
        mj.mj_forward(plant, data)
        static = max(static, np.max(abs(data.qfrc_bias) / RATED))
    return dict(reach_m=float(reach), static_rated_fraction=float(static), dynamic_rated_fraction=float(peak))


def exact_torques(trial):
    model = trial.plant
    d = mj.MjData(model)
    static = np.empty_like(trial.ideal_q)
    dynamic = np.empty_like(trial.ideal_q)
    for i, (q, dq, ddq) in enumerate(zip(trial.ideal_q, trial.ideal_dq, trial.ideal_ddq, strict=True)):
        d.qpos[:], d.qvel[:], d.qacc[:] = q, dq, ddq
        mj.mj_inverse(model, d)
        dynamic[i] = d.qfrc_inverse
        d.qvel[:] = 0.
        mj.mj_forward(model, d)
        static[i] = d.qfrc_bias
    return static, dynamic


def pilot(nominal, model, unit, lock, q, radius, height, ratio):
    old = CASES[0]
    selection = []
    for i in candidate_poses(q, radius, height, ratio):
        case = replace(old, name=f"eight_{i}", points=(tuple(q[i]),))
        row = dict(index=int(i), start_radius_m=float(radius[i]), start_height_m=float(height[i]),
                   q_rad=q[i].tolist())
        try:
            row.update(coarse_motion(case, nominal, model))
        except ValueError as exc:
            row["rejected"] = str(exc)
        selection.append(row)
    order = sorted((row for row in selection if row.get("static_rated_fraction", 2.) <= 1.),
                   key=lambda row: -row["reach_m"])
    winner = None
    for row in order:
        # Try the original timing first. Only adapt timing for dynamically limited geometry.
        wall = (old.seconds,) if row["dynamic_rated_fraction"] <= 1. else (old.seconds * 1.33, old.seconds * 1.65)
        for seconds in wall:
            case = replace(old, name="eight_rated", points=(tuple(row["q_rad"]),), seconds=seconds)
            try:
                trial = LoadTrial(nominal, {.75: model}, case)
            except ValueError as exc:
                row["rejected_exact"] = str(exc)
                continue
            static, dynamic = exact_torques(trial)
            if np.max(abs(dynamic) / RATED) > 1. or np.max(abs(np.diff(dynamic, axis=0)) / (DT * TORQUE_RATE)) > 1.:
                continue
            backend = build_refined(lock["chosen"]["parameters"], lock["alpha_out"], unit)
            metrics, trace = trial.run(backend)
            metrics["motion"] = boundary(trial, trace["tcp"], trace["q"])
            metrics["rated_fraction_max"] = float(np.max(abs(trace["applied_torque"]) / RATED))
            metrics["reference_static_rated_fraction"] = float(np.max(abs(static) / RATED))
            metrics["reference_dynamic_rated_fraction"] = float(np.max(abs(dynamic) / RATED))
            row.setdefault("closed_loop", []).append(metrics)
            if not metrics["issues"] and metrics["rated_fraction_max"] <= 1.:
                winner = metrics, trace, static, dynamic
                break
        if winner:
            break
    save(OUT / "search.json", selection)
    if winner is None:
        raise ValueError("no sampled figure-eight met the dynamic and closed-loop budget")
    metrics, trace, static, dynamic = winner
    with np.load(EXTENDED_DIR / "traces.npz") as previous:
        selected = dict(trace, reference_static_torque=static, reference_dynamic_torque=dynamic)
        for key in ("time", "q", "dq", "tcp", "target_tcp", "payload_kg", "estimated_kg", "applied_torque"):
            selected[f"original_{key}"] = previous[f"spatial_eight_far/{key}"]
    np.savez_compressed(OUT / "figure_eight.npz", **selected)
    return metrics


def main():
    OUT.mkdir(exist_ok=True)
    lock = locked_inputs()
    nominal, unit, plant = (make_model(mass) for mass in (0., 1., .75))
    workspace, q, radius, height, ratio = sample_workspace(nominal, unit)
    save(OUT / "workspace.json", workspace)
    print("workspace", workspace, flush=True)
    result = pilot(nominal, plant, unit, lock, q, radius, height, ratio)
    manifests = {name: sha256((OUT / name).read_bytes()).hexdigest()
                 for name in ("workspace.npz", "figure_eight.npz", "search.json")}
    save(OUT / "benchmark.json", dict(controller_lock=digest(lock), workspace=workspace, figure_eight=result,
                                    sha256=manifests))
    print("figure eight", result["motion"], result["rated_fraction_max"], result["tcp_rmse_mm"], flush=True)


if __name__ == "__main__":
    main()
