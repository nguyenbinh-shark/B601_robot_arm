"""Run matched position/HAC pick-and-place trials on the actuated-gripper scene."""

import argparse
from hashlib import sha256

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicHermiteSpline, make_interp_spline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .adaptive_run import digest, read, save
from .grasp_sim import GraspSimulation
from .hac_extended import locked_inputs
from .hac_refine import build_refined
from .interface import CONTROL_PERIOD as DT, Reference, TORQUE_RATE
from .model import RATED, ROOT, make_model
from .runtime import PositionServo
from .sim import arm_loop
from .trajectory import phase

OUT = ROOT / "artifacts" / "torque_workspace"
OPEN, CLOSED = .033, .003
TARGET = np.array([.49, 0.])
LIFT = .080
ROT = Rotation.from_euler("y", 35., degrees=True)
SEED = np.array([-.3059, 1.0149, .4845, -.1029, -.2492, -.1792])
GEOMS = ("task_table_geom", "red_cube_geom", "blue_block_geom", "yellow_cylinder_geom")


def solve(sim, position, seed):
    m = sim.model
    d = mj.MjData(m)
    low, high = sim.limits[:6].T

    def residual(q):
        d.qpos[:6] = q
        mj.mj_kinematics(m, d)
        site = d.site("tcp")
        return np.r_[site.xpos - position,
                     .15 * (ROT.inv() * Rotation.from_matrix(site.xmat.reshape(3, 3))).as_rotvec()]

    result = least_squares(residual, seed, bounds=(low + .002, high - .002), max_nfev=90,
                           gtol=1e-12, ftol=1e-12, xtol=1e-12)
    if np.linalg.norm(result.fun) > 2e-6:
        raise ValueError(f"grasp-scene IK failed: {position}")
    return result.x


def vertical(sim, start, stop, seed):
    points = []
    for p in np.linspace(start, stop, 17):
        seed = solve(sim, p, seed)
        points.append(seed.tolist())
    return points


def prepare_motion():
    sim = GraspSimulation()
    block = sim.data.body("blue_block").xpos.copy()
    offset = .019 * ROT.as_matrix()[:, 0]
    pick = np.r_[block[:2], .136] + offset
    place = np.r_[TARGET, .138] + offset
    pick_high = pick + [0., 0., LIFT]
    place_high = place + [0., 0., LIFT]
    down = vertical(sim, pick_high, pick, SEED)
    up = vertical(sim, place_high, place, down[0])
    start = np.array(down[0])
    start[0] += .39
    objects = []
    for name in GEOMS:
        g = sim.model.geom(name)
        is_cylinder = g.type[0] == mj.mjtGeom.mjGEOM_CYLINDER
        size = [2.*g.size[1], g.size[0]] if is_cylinder else (2.*g.size).tolist()
        objects.append(dict(id=name, cylinder=bool(is_cylinder), dimensions=size,
                            xyz=sim.data.geom_xpos[g.id].tolist()))
    data = dict(start=start.tolist(), pick=down, place=up, open_m=OPEN,
                objects=objects, attached_offset=ROT.inv().apply(block - pick).tolist(),
                attached_orientation=ROT.inv().as_quat().tolist(), goal_xy=TARGET.tolist())
    save(OUT / "grasp_request.json", data)
    return data


def make_segments(request, plans):
    def vertical_segment(points, seconds, jaw, name):
        q = make_interp_spline(np.linspace(0., 1., len(points)), points, k=3)
        return seconds, q, jaw, name

    def hold(q, seconds, jaw, name):
        return vertical_segment([q] * 4, seconds, jaw, name)

    def moveit(segment, jaw, name):
        route = plans[segment]
        t = np.asarray(route["time"])
        t = (t - t[0]) / (t[-1] - t[0])
        q = np.asarray(route["positions"])
        slopes = np.gradient(q, t, axis=0)
        curve = CubicHermiteSpline(t, q, slopes)
        return max(2.1, 1.2 * route["time"][-1]), curve, jaw, name

    down, place = request["pick"], request["place"]
    return (
        hold(request["start"], .6, OPEN, "Giữ đầu"),
        moveit("approach", OPEN, "MoveIt tới điểm trên vật"),
        vertical_segment(down, 1.45, OPEN, "Hạ kẹp"),
        hold(down[-1], .75, CLOSED, "Kẹp khối xanh"),
        vertical_segment(down[::-1], 1.65, CLOSED, "Nâng vật"),
        moveit("carry", CLOSED, "MoveIt chuyển vật"),
        vertical_segment(place, 1.6, CLOSED, "Đưa vào vùng đích"),
        hold(place[-1], .75, OPEN, "Nhả vật"),
        vertical_segment(place[::-1], 1.1, OPEN, "Rút kẹp"),
        hold(place[0], .75, OPEN, "Vật nằm yên"),
    )


def run(mode, segments, unit, nominal, lock, request):
    sim = GraspSimulation()
    m, d = sim.model, sim.data
    sim.reset(request["start"])
    d.qpos[6:9] = OPEN
    mj.mj_forward(m, d)
    backend = (PositionServo() if mode == "position" else
               build_refined(lock["chosen"]["parameters"], lock["alpha_out"], unit))
    loop = arm_loop(nominal, backend)
    blue = m.body("blue_block").id
    fingers = {m.body(name).id for name in ("gripper_left", "gripper_right")}
    robot = {m.body(name).id for name in ("base_link", "link1", "link2", "link3", "link4", "link5",
                                          "link6", "gripper_end", "gripper_left", "gripper_right", "gripper_coupler")}
    start_z = float(d.xpos[blue, 2])
    records = {key: [] for key in ("time", "state", "q", "reference", "block", "torque",
                                   "estimated_kg", "phase", "paired_contacts", "status")}
    unexpected = set()
    transport_height, static_max = [], 0.
    static_state = mj.MjData(m)
    for seconds, spline, jaw, label in segments:
        for tick in range(round(seconds / DT)):
            progress, speed, accel = phase(tick * DT, seconds)
            sample = Reference(d.time, spline(progress), spline(progress, 1) * speed,
                               spline(progress, 2) * speed**2 + spline(progress, 1) * accel)
            fb = loop.update(d.time, d.qpos[:6], d.qvel[:6], sample)
            d.ctrl[sim.motors[:6]] = fb.torque
            d.ctrl[sim.motors[6]] = np.clip(500. * (jaw - d.qpos[6]) - 4. * d.qvel[6], -8., 8.)
            mj.mj_step(m, d, nstep=sim.substeps)
            effort = d.qfrc_actuator[:6].copy()
            if hasattr(backend, "observer"):
                backend.observer.record_applied(effort)
            body_pairs = [set(m.geom_bodyid[[c.geom1, c.geom2]]) for c in d.contact]
            touching = {next(iter(pair - {blue})) for pair in body_pairs
                        if len(pair) == 2 and blue in pair and (pair & fingers)}
            for pair in body_pairs:
                if pair & robot and not (blue in pair and pair & fingers):
                    unexpected.add(tuple(sorted(m.body(i).name for i in pair)))
            if label == "MoveIt chuyển vật":
                transport_height.append(float(d.xpos[blue, 2]) - start_z)
            static_state.qpos[:6] = sample.q_d
            mj.mj_forward(m, static_state)
            static_max = max(static_max, float(np.max(abs(static_state.qfrc_bias[:6]) / RATED)))
            values = (d.time, sim.snapshot()["state"], d.qpos[:6].copy(), sample.q_d.copy(), d.xpos[blue].copy(),
                      effort, backend.observer.mass_kg if hasattr(backend, "observer") else 0.,
                      label, len(touching), str(fb.status))
            for key, value in zip(records, values, strict=True):
                records[key].append(value)
    tr = {key: np.asarray(value) for key, value in records.items()}
    final = tr["block"][-1]
    offset = final[:2] - TARGET
    oriented = d.xmat[blue].reshape(3, 3)
    half_extents = abs(oriented[:2]) @ m.geom("blue_block_geom").size
    inside = np.all(abs(offset) + half_extents <= .04)
    heights_okay = min(transport_height) >= .045
    settled = abs(final[2] - start_z) < .006
    plan_okay = bool(np.all(tr["status"] == "tracking"))
    paired_ticks = int(np.count_nonzero(tr["paired_contacts"] == 2))
    tau = np.abs(tr["torque"])
    peak = float(np.max(tau / RATED))
    rate_okay = bool(np.all(abs(np.diff(tr["torque"], axis=0)) <= TORQUE_RATE * DT + 1e-8))
    result = dict(success=bool(inside and heights_okay and settled and plan_okay and paired_ticks and not unexpected),
                  start_z_m=start_z, min_transport_height_m=float(min(transport_height)),
                  max_lift_m=float(max(tr["block"][:, 2]) - start_z),
                  placement_error_mm=float(np.linalg.norm(offset) * 1000.), block_in_zone=bool(inside),
                  final_block_xyz_m=final.tolist(), unexpected_contacts=sorted(unexpected),
                  statuses=sorted(set(tr["status"])), bilateral_contact_ticks=paired_ticks,
                  peak_rated_fraction=peak, rated_seconds_each=(np.sum(tau > RATED, axis=0) * DT).tolist(),
                  rated_budget_pass=bool(peak <= 1.), unladen_static_budget_fraction=static_max,
                  slew_pass=rate_okay, duration_s=float(tr["time"][-1]))
    return result, tr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "benchmark"))
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    if args.stage == "prepare":
        prepare_motion()
        return
    request = read(OUT / "grasp_request.json")
    plans = read(OUT / "moveit_plans.json")
    if (not plans["collision_scene_checked"] or plans["request"] != request
            or any(not value["success"] for value in plans["routes"].values())):
        raise ValueError("pick-and-place requires the validated MoveIt plans")
    segments = make_segments(request, plans["routes"])
    lock, unit, nominal = locked_inputs(), make_model(1.), make_model()
    states, metrics = {}, {}
    for mode in ("position", "hac"):
        result, trace = run(mode, segments, unit, nominal, lock, request)
        states.update({f"{mode}/{k}": v for k, v in trace.items()})
        metrics[mode] = result
        print(mode, result, flush=True)
    path = OUT / "pick_place.npz"
    np.savez_compressed(path, **states)
    save(OUT / "pick_place.json", dict(controller_lock=digest(lock), plan_sha256=digest(plans),
        traces_sha256=sha256(path.read_bytes()).hexdigest(), metrics=metrics, goal_xy=TARGET.tolist()))


if __name__ == "__main__":
    main()
