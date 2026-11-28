"""Run and score identical trials for all MuJoCo controller backends."""

from collections import Counter
from dataclasses import asdict
from time import perf_counter_ns

import mujoco as mj
import numpy as np

from .interface import (ACCELERATION, CONTROL_PERIOD as DT, TORQUE_LIMIT, TORQUE_RATE, VELOCITY)
from .model import RATED, TIMESTEP, make_model
from .runtime import Status
from .sim import arm_loop
from .trajectory import CartesianLine

HOLD_SECONDS = .75
PULSE_SECONDS = .08
SETTLE_BAND_RAD = .02
SETTLE_DWELL_S = .16


class Trial:
    def __init__(self, nominal, plant, scenario):
        self.nominal, self.plant, self.scenario = nominal, plant, scenario
        trajectory = scenario.trajectory(nominal)
        self.duration = trajectory.duration
        n = round((trajectory.duration + HOLD_SECONDS) / DT) + 1
        self.times = np.arange(n) * DT
        self.references = [trajectory.at(t) for t in self.times]
        self.ideal_q = np.stack([point.q_d for point in self.references])
        self.ideal_dq = np.stack([point.dq_d for point in self.references])
        self.ideal_ddq = np.stack([point.ddq_d for point in self.references])
        self.delay = round(scenario.delay_ms / (DT * 1000.))
        if self.delay * DT * 1000 != scenario.delay_ms:
            raise ValueError("delay must divide exactly into control periods")
        self.ideal_tcp = np.empty((n, 3))
        self.ideal_rot = np.empty((n, 9))
        state = mj.MjData(nominal)
        for i, (q, dq, ddq) in enumerate(zip(self.ideal_q, self.ideal_dq, self.ideal_ddq, strict=True)):
            if (np.any(q < nominal.jnt_range[:, 0]) or np.any(q > nominal.jnt_range[:, 1])
                    or np.any(np.abs(dq) > VELOCITY) or np.any(np.abs(ddq) > ACCELERATION)):
                raise ValueError(f"{scenario.name}: invalid reference at tick {i}")
            state.qpos[:] = q
            mj.mj_fwdPosition(nominal, state)
            if state.ncon:
                raise ValueError(f"{scenario.name}: reference self-contact at tick {i}")
            self.ideal_tcp[i] = (trajectory.target(self.times[i]) if isinstance(trajectory, CartesianLine)
                                 else state.site("tcp").xpos)
            self.ideal_rot[i] = state.site("tcp").xmat
        self.ik = ({"position_residual_m": float(trajectory.max_position_error),
                    "orientation_residual_rad": float(trajectory.max_orientation_error)}
                   if isinstance(trajectory, CartesianLine) else None)
        rng = np.random.default_rng(scenario.seed)
        self.noise_q = rng.normal(0., scenario.noise_rad, size=(n, 6))
        self.noise_dq = rng.normal(0., scenario.noise_rad_s, size=(n, 6))

    def run(self, backend):
        plant, scenario = self.plant, self.scenario
        data = mj.MjData(plant)
        loop = arm_loop(self.nominal, backend)
        data.qpos[:] = self.ideal_q[0]
        n = len(self.times)
        q, dq, torque, applied, requested, accepted_q = (np.empty((n, 6)) for _ in range(6))
        tcp = np.empty((n, 3))
        orientation = np.empty(n)
        elapsed = np.empty(n)
        command_age = np.full(n, np.nan)
        contacts = np.empty(n, dtype=int)
        capped, slewed = (np.empty((n, 6), dtype=bool) for _ in range(2))
        statuses = np.empty(n, dtype="U24")
        substeps = round(DT / TIMESTEP)
        site = data.site("tcp")
        completed = 0
        for i, t in enumerate(self.times):
            mj.mj_forward(plant, data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                break
            packet = self.references[i - self.delay] if i >= self.delay else None
            started = perf_counter_ns()
            feedback = loop.update(t, data.qpos + self.noise_q[i], data.qvel + self.noise_dq[i], packet)
            elapsed[i] = (perf_counter_ns() - started) / 1000.
            q[i], dq[i], tcp[i] = data.qpos, data.qvel, site.xpos
            orientation[i] = np.arccos(np.clip((site.xmat @ self.ideal_rot[i] - 1.) / 2., -1., 1.))
            requested[i], torque[i] = feedback.requested_torque, feedback.torque
            capped[i], slewed[i] = feedback.torque_limited, feedback.rate_limited
            accepted_q[i], statuses[i], contacts[i] = feedback.reference.q_d, feedback.status, data.ncon
            if feedback.status == Status.TRACKING:
                command_age[i] = t - feedback.reference.timestamp
            data.ctrl[:] = torque[i]
            data.qfrc_applied[:] = scenario.pulse_nm if .55 <= t < .55 + PULSE_SECONDS else 0.
            mj.mj_step(plant, data, nstep=substeps)
            applied[i] = data.qfrc_actuator
            completed = i + 1
            if any(data.warning[k].number for k in range(len(data.warning))):
                break
        trace = dict(time=self.times, q=q, dq=dq, target_q=self.ideal_q, target_dq=self.ideal_dq,
                     target_ddq=self.ideal_ddq, accepted_q=accepted_q, tcp=tcp,
                     target_tcp=self.ideal_tcp, orientation_error=orientation, torque=torque,
                     applied_torque=applied, requested_torque=requested, status=statuses,
                     torque_limited=capped, rate_limited=slewed, contacts=contacts,
                     controller_us=elapsed, command_age=command_age)
        trace = {key: value[:completed] for key, value in trace.items()}
        metrics = self.metrics(trace, completed == n and
                               not any(data.warning[k].number for k in range(len(data.warning))))
        return metrics, trace

    def metrics(self, tr, complete):
        if not len(tr["time"]):
            raise RuntimeError(f"{self.scenario.name}: no simulation samples")
        err = tr["q"] - tr["target_q"]
        tcp_mm = 1000. * np.linalg.norm(tr["tcp"] - tr["target_tcp"], axis=1)
        tau = tr["applied_torque"]
        rate = np.diff(tau, axis=0) / DT
        rate_max = np.max(np.abs(rate), axis=0) if len(rate) else np.zeros(6)
        unsafe = np.logical_or(tr["q"] < self.plant.jnt_range[:, 0] - .005,
                               tr["q"] > self.plant.jnt_range[:, 1] + .005)
        status = Counter(tr["status"])
        startup = sum(value == Status.STALE for value in tr["status"][:self.delay])
        faults = len(err) - status[Status.TRACKING] - startup
        step = self.step_metrics(tr) if self.scenario.kind == "step" else None
        return dict(scenario=asdict(self.scenario), ik=self.ik, complete=complete,
                    joint_rmse_rad=float(np.sqrt(np.mean(err**2))),
                    joint_rmse_each_rad=np.sqrt(np.mean(err**2, axis=0)).tolist(),
                    joint_peak_abs_rad=float(np.max(np.abs(err))),
                    tcp_rmse_mm=float(np.sqrt(np.mean(tcp_mm**2))), tcp_peak_mm=float(np.max(tcp_mm)),
                    tcp_orientation_rmse_rad=float(np.sqrt(np.mean(tr["orientation_error"]**2))),
                    torque_peak_each_nm=np.max(np.abs(tau), axis=0).tolist(),
                    torque_rate_peak_each_nm_s=rate_max.tolist(),
                    torque_rate_rms_nm_s=float(np.sqrt(np.mean(rate**2))) if len(rate) else 0.,
                    torque_total_variation_nm=np.sum(np.abs(np.diff(tau, axis=0)), axis=0).tolist(),
                    torque_limit_fraction=float(np.mean(tr["torque_limited"])),
                    torque_at_cap_fraction=float(np.mean(np.abs(tau) >= TORQUE_LIMIT - 1e-8)),
                    torque_rate_limit_fraction=float(np.mean(tr["rate_limited"])),
                    above_rated_fraction=float(np.mean(np.abs(tau) > RATED)),
                    above_rated_fraction_each=np.mean(np.abs(tau) > RATED, axis=0).tolist(),
                    controller_us=dict(zip(("p50", "p95", "p99", "max"),
                                           np.percentile(tr["controller_us"], [50, 95, 99, 100]).tolist(),
                                           strict=True)),
                    status_counts={str(key): value for key, value in status.items()},
                    unexpected_status_ticks=faults, contact_ticks=int(np.count_nonzero(tr["contacts"])),
                    joint_limit_ticks=int(np.count_nonzero(np.any(unsafe, axis=1))),
                    velocity_limit_ticks=int(np.count_nonzero(np.any(np.abs(tr["dq"]) > VELOCITY, axis=1))),
                    actuator_bound_exceeded=bool(np.any(np.abs(tau) > TORQUE_LIMIT + 1e-8)
                                                 or np.any(rate_max > TORQUE_RATE + 1e-7)),
                    command_age_max_ms=float(np.nanmax(tr["command_age"]) * 1000)
                    if np.isfinite(tr["command_age"]).any() else None, step=step)

    def step_metrics(self, tr):
        moving = np.abs(self.ideal_q[-1] - self.ideal_q[0]) > 1e-6
        delta = self.ideal_q[-1, moving] - self.ideal_q[0, moving]
        after = tr["time"] >= self.duration
        progress = (tr["q"][:, moving] - self.ideal_q[0, moving]) / delta
        overshoot = np.maximum(np.max(progress - 1., axis=0), 0.)
        settled = None
        times = tr["time"][after]
        if len(times) and times[-1] - self.duration >= SETTLE_DWELL_S:
            inside = np.max(np.abs(tr["q"][after] - self.ideal_q[-1]), axis=1) <= SETTLE_BAND_RAD
            stay_inside = np.logical_and.accumulate(inside[::-1])[::-1]
            indices = np.flatnonzero(stay_inside & (times[-1] - times >= SETTLE_DWELL_S))
            if len(indices):
                settled = float(times[indices[0]] - self.duration)
        return dict(overshoot_percent_each=(100. * overshoot).tolist(),
                    overshoot_max_percent=float(100. * max(overshoot)), settled_after_ramp_s=settled,
                    settled_band_rad=SETTLE_BAND_RAD, minimum_dwell_s=SETTLE_DWELL_S)


def prepare(scenarios, nominal=None):
    nominal = make_model() if nominal is None else nominal
    models = {0.: nominal}
    for scenario in scenarios:
        mass = scenario.payload_kg
        if mass not in models:
            models[mass] = make_model(payload=mass)
    return [Trial(nominal, models[item.payload_kg], item) for item in scenarios]


def score(metric):
    failures = sum(metric[key] for key in ("unexpected_status_ticks", "contact_ticks",
                                           "joint_limit_ticks", "velocity_limit_ticks"))
    return (metric["joint_rmse_rad"] / .035 + metric["tcp_rmse_mm"] / 30.
            + .12 * metric["torque_rate_rms_nm_s"] / 40.
            + 2. * metric["torque_limit_fraction"] + .20 * metric["above_rated_fraction"]
            + min(25., failures * .25) + 25. * (not metric["complete"] or metric["actuator_bound_exceeded"]))
