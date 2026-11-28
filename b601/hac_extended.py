"""Exercise the locked HAC on long paths near geometric and actuation limits."""

import argparse
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .adaptive_run import digest, read, save
from .adaptive_trials import ESTIMATE_DEADLINE_SECONDS, LoadCase, prepare
from .hac_optimize import WORK_DIR as OPTIMIZED_DIR, freeze
from .hac_refine import build_refined
from .interface import ACCELERATION, CONTROL_PERIOD as DT, Reference, TORQUE_LIMIT, VELOCITY
from .model import ROOT, make_model
from .trajectory import CartesianLine, IKError, JointPath, phase

OUT = ROOT / "artifacts" / "hac_extended"


class SpatialEight(CartesianLine):
    """An exact cylindrical figure-eight target and a sampled IK spline."""

    def __init__(self, model, initial, seconds, ready, shape):
        self.seconds, self.ready = seconds, ready
        self.duration = seconds + ready
        self.shape = shape
        self.origin, first_orientation = self.pose(model, mj.MjData(model), initial)
        self.azimuth = np.arctan2(self.origin[1], self.origin[0])
        self.radius = np.hypot(*self.origin[:2])
        self.orientation = Rotation.from_matrix(first_orientation)
        data = mj.MjData(model)
        low, high = model.jnt_range.T
        nodes = np.linspace(0., 1., 161)
        knots = [np.asarray(initial)]
        for s in nodes[1:]:
            position, desired_rotation = self.target_pose(s)

            def residual(q):
                p, R = self.pose(model, data, q)
                error = (desired_rotation.inv() * Rotation.from_matrix(R)).as_rotvec()
                return np.r_[p - position, .2 * error]

            solution = least_squares(residual, knots[-1], bounds=(low, high), max_nfev=90,
                                     gtol=1e-12, ftol=1e-12, xtol=1e-12)
            if np.linalg.norm(solution.fun) > 2e-6 or np.max(abs(solution.x - knots[-1])) > .20:
                raise IKError(f"figure-eight IK failed at s={s:.4f}")
            knots.append(solution.x)
        self.spline = make_interp_spline(nodes, knots, k=3)
        self.max_position_error = self.max_orientation_error = 0.
        for s in np.linspace(0., 1., 801):
            p, R = self.pose(model, data, self.spline(s))
            target, orientation = self.target_pose(s)
            self.max_position_error = max(self.max_position_error, np.linalg.norm(p - target))
            self.max_orientation_error = max(self.max_orientation_error,
                                             (orientation.inv() * Rotation.from_matrix(R)).magnitude())
        if self.max_position_error > 1e-4 or self.max_orientation_error > 1e-3:
            raise IKError("figure-eight interpolation exceeds the Cartesian tolerances")

    @staticmethod
    def pose(model, data, q):
        data.qpos[:] = q
        mj.mj_kinematics(model, data)
        tcp = data.site("tcp")
        return tcp.xpos.copy(), tcp.xmat.copy().reshape(3, 3)

    def target_pose(self, s):
        yaw_amplitude, reach_amplitude, height_amplitude = self.shape
        yaw = yaw_amplitude * np.sin(2. * np.pi * s)
        rho = self.radius + reach_amplitude * np.sin(4. * np.pi * s)
        angle = self.azimuth + yaw
        z = self.origin[2] + height_amplitude * np.sin(4. * np.pi * s + .4) - height_amplitude * np.sin(.4)
        return np.array([rho * np.cos(angle), rho * np.sin(angle), z]), Rotation.from_rotvec([0., 0., yaw]) * self.orientation

    def target(self, t):
        return self.target_pose(phase(t - self.ready, self.seconds)[0])[0]

    def at(self, t):
        s, ds, dds = phase(t - self.ready, self.seconds)
        return Reference(t, self.spline(s), self.spline(s, 1) * ds,
                         self.spline(s, 2) * ds**2 + self.spline(s, 1) * dds)


@dataclass(frozen=True)
class LongCase(LoadCase):
    points: tuple = ()
    legs: tuple = ()
    shape: tuple = ()

    def trajectory(self, model):
        if self.kind == "eight":
            return SpatialEight(model, self.points[0], self.seconds, self.ready_s, self.shape)
        return JointPath((self.points[0], *self.points), (self.ready_s, *self.legs))


BOUNDS_LEGS = (2.5, 2.2, 2.2, 2.8, 3.1, 2.0, 2.4)
LOAD_LEGS = (2.6, 2.4, 2.3, 2.6, 2.25, 2.5, 2.4)


def heavy_waypoints():
    points = np.array(((-.32, .327, 1.443, .013, -.006, -.466),
                       (-1.13, .364, 1.482, .15, .16, .25),
                       (-.52, .29, 1.545, -.08, -.12, -.95),
                       (.48, .397, 1.505, .085, .15, .62),
                       (1.31, .427, 1.401, -.13, -.18, -.60),
                       (.39, .375, 1.51, .15, .24, .99),
                       (-.75, .311, 1.533, -.05, -.16, -.71),
                       (-.31, .327, 1.443, .013, .04, -.466)))
    # Retain the yaw and wrist-turn travel while shortening the heavy-load pitch envelope.
    start = points[0, 1:5].copy()
    points[:, 1:5] = start + .36 * (points[:, 1:5] - start)
    return tuple(map(tuple, points))


CASES = (
    LongCase("spatial_eight_far", "eight", (), 18., 671701, payload_kg=.75,
             noise_rad=.0008, noise_rad_s=.014, delay_ms=16,
             points=((0., 2.054, 1.671, .46, .12, -.2),), shape=(.85, .042, .057)),
    LongCase("joint_limit_sweep", "segments", (), sum(BOUNDS_LEGS), 671702, payload_kg=1.25,
             noise_rad=.0008, noise_rad_s=.014, delay_ms=16, legs=BOUNDS_LEGS,
             points=((.14, 1.36, 1.22, .18, 0., -.30),
                     (-1.40, 1.50, 1.38, .24, -.12, .30),
                     (-2.66, 1.53, 1.51, .12, .16, 1.02),
                     (-1.37, 1.65, 1.48, -.26, .18, -.65),
                     (.67, 1.40, 1.19, .19, -.11, 1.40),
                     (2.68, 1.57, 1.45, -.24, .32, -1.00),
                     (1.63, 1.28, 1.13, .25, -.12, .80),
                     (.15, 1.40, 1.27, .15, .13, -.23))),
    LongCase("torque_margin_switch", "segments", (), sum(LOAD_LEGS), 671703, payload_kg=2.5,
             next_kg=5., switch_s=6.60, noise_rad=.0008, noise_rad_s=.014, delay_ms=16, legs=LOAD_LEGS,
             points=heavy_waypoints()),
)


def locked_inputs():
    lock = read(OPTIMIZED_DIR / "locked.json")
    score = read(OPTIMIZED_DIR / "benchmark.json")
    if lock["run_sha256"] != freeze()[0] or digest(lock) != score["lock_sha256"]:
        raise ValueError("extended study needs the verified DE controller")
    return lock


def boundary(trial, path, q):
    data = mj.MjData(trial.nominal)
    data.qpos[:] = q[0]
    mj.mj_kinematics(trial.nominal, data)
    q1_axis = data.xanchor[0, :2]
    radius = np.linalg.norm(path[:, :2] - q1_axis, axis=1)
    low, high = trial.nominal.jnt_range.T
    return dict(tcp_distance_m=float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))),
                tcp_extent_each_m=np.ptp(path, axis=0).tolist(),
                horizontal_reach_min_m=float(np.min(radius)), horizontal_reach_max_m=float(np.max(radius)),
                tcp_z_min_m=float(np.min(path[:, 2])),
                q_min_rad=q.min(axis=0).tolist(), q_max_rad=q.max(axis=0).tolist(),
                limit_margin_each_rad=np.minimum(np.min(q-low, axis=0), np.min(high-q, axis=0)).tolist())


def screened(trial):
    report = trial.preflight()
    report.update(boundary(trial, trial.ideal_tcp, trial.ideal_q))
    report["velocity_fraction"] = float(np.max(abs(trial.ideal_dq) / VELOCITY))
    report["acceleration_fraction"] = float(np.max(abs(trial.ideal_ddq) / ACCELERATION))
    return report


def analyze(trace, trial, row):
    info = boundary(trial, trace["tcp"], trace["q"])
    tau = trace["applied_torque"]
    peak = np.abs(tau) / TORQUE_LIMIT
    tick, joint = np.unravel_index(peak.argmax(), peak.shape)
    info.update(peak_torque_fraction=float(peak[tick, joint]), peak_torque_joint=int(joint + 1),
                peak_torque_at_s=float(trace["time"][tick]))
    if trial.switch_tick is not None:
        settle = row["estimator"]["settled_s"]
        info["load_change_pass"] = (settle is not None and settle <= ESTIMATE_DEADLINE_SECONDS
                                    and row.get("switch_measured_speed_rad_s", 0.) > .03)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("preflight", "benchmark"))
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    lock = locked_inputs()
    version = sha256(Path(__file__).read_bytes()).hexdigest()
    trials = prepare(CASES)
    screens = {trial.scenario.name: screened(trial) for trial in trials}
    save(OUT / "preflight.json", dict(source_sha256=version, screens=screens))
    for name, info in screens.items():
        print(name, "reference", info["accepted"], f"length={info['tcp_distance_m']:.3f} m",
              f"reach={info['horizontal_reach_max_m']:.3f} m",
              f"torque={info['peak_cap_fraction']:.3f}", flush=True)
    if args.stage == "preflight":
        return
    if any(not record["accepted"] for record in screens.values()):
        raise ValueError("a reference failed feasibility screening")
    unit = make_model(1.)
    runs, traces = {}, {}
    for trial in trials:
        controller = build_refined(lock["chosen"]["parameters"], lock["alpha_out"], unit)
        stats, trace = trial.run(controller)
        name = trial.scenario.name
        stats["motion"] = analyze(trace, trial, stats)
        difference = trace["tcp"] - trace["target_tcp"]
        np.testing.assert_allclose(stats["tcp_rmse_mm"], 1000. * np.sqrt(np.mean(np.sum(difference**2, axis=1))))
        runs[name] = stats
        traces.update({f"{name}/{key}": value for key, value in trace.items()})
        print(name, "HAC", stats["issues"], f"RMSE={stats['tcp_rmse_mm']:.3f} mm",
              f"actual tau={stats['motion']['peak_torque_fraction']:.3f}", flush=True)
    path, tmp = OUT / "traces.npz", OUT / "traces.tmp.npz"
    np.savez_compressed(tmp, **traces)
    tmp.replace(path)
    save(OUT / "benchmark.json", dict(source_sha256=version, controller_lock=digest(lock), screens=screens,
                                     runs=runs, traces_sha256=sha256(path.read_bytes()).hexdigest()))


if __name__ == "__main__":
    main()
