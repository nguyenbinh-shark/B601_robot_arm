"""Pre-registered adaptive-HAC cases, feasibility checks and shared arm-loop trials."""

from dataclasses import dataclass
from time import perf_counter_ns

import mujoco as mj
import numpy as np

from .evaluate import Trial
from .interface import CONTROL_PERIOD as DT, Reference, TORQUE_LIMIT, TORQUE_RATE
from .model import HOME, TIMESTEP, make_model
from .scenarios import Scenario
from .sim import arm_loop
from .trajectory import CartesianLine, JointPath

READY_SECONDS = .48
RESERVE = .15
ESTIMATE_TOLERANCE_KG = .5
ESTIMATE_DWELL_SECONDS = .25
ESTIMATE_DEADLINE_SECONDS = 2.
KINDS = ("segments", "cartesian", "step")
START = np.array([-.008, .327, 1.443, .013, -.006, -.466])
MOTIONS = {
    "segments": ((.18, .07, -.09, .07, .09, -.11), 3.6),
    "cartesian": ((.026, .025, -.023), 2.65),
    "step": ((-.11, -.075, .07, -.065, .06, .091), 1.15),
}


class ReadyLine(CartesianLine):
    def __init__(self, model, q0, offset, duration, ready):
        self.line = CartesianLine(model, q0, offset, duration)
        self.ready = ready
        self.duration = duration + ready
        self.max_position_error = self.line.max_position_error
        self.max_orientation_error = self.line.max_orientation_error

    def target(self, t):
        return self.line.target(t - self.ready)

    def at(self, t):
        sample = self.line.at(t - self.ready)
        return Reference(t, sample.q_d, sample.dq_d, sample.ddq_d)


@dataclass(frozen=True)
class LoadCase(Scenario):
    ready_s: float = READY_SECONDS
    switch_s: float | None = None
    next_kg: float | None = None

    def trajectory(self, model):
        q0 = HOME + self.start
        delta = np.asarray(self.delta)
        if self.kind == "cartesian":
            return ReadyLine(model, q0, delta, self.seconds, self.ready_s)
        if self.kind == "segments":
            return JointPath([q0, q0, q0 + delta, q0 - .45 * delta, q0],
                             [self.ready_s, .34 * self.seconds, .38 * self.seconds, .28 * self.seconds])
        return JointPath([q0, q0, q0 + delta], [self.ready_s, self.seconds])


def motion(split, kind, mass, index, *, next_kg=None):
    seed = {"tune": 671200, "select": 671300, "test": 671400}[split] + index
    rng = np.random.default_rng(seed)
    start = START + rng.uniform(-1., 1., 6) * [.23, .043, .075, .068, .052, .16]
    if (split, index) == ("test", 16):
        # The first sampled start pose already exhausted the 15% J4 reserve.
        start += (0., -.06, .04, 0., 0., 0.)
    delta, period = MOTIONS[kind]
    delta = np.asarray(delta) * rng.uniform(.73, 1.06, len(delta))
    delta[[0, -1]] *= rng.choice([-1, 1], size=2)
    if (split, index) == ("tune", 5):
        delta *= .72
    period *= rng.uniform(.93, 1.08)
    stressed = index % 3 == 1 or next_kg is not None
    name = f"{split}_{index:02d}_{kind}_{mass:g}kg"
    switch = None
    if next_kg is not None:
        name += f"_to_{next_kg:g}kg"
        switch = round((READY_SECONDS + period * (.18 if kind == "segments" else .42)) / DT) * DT
    return LoadCase(name, kind, tuple(delta), period, seed, start=tuple(start - HOME),
                    payload_kg=mass, noise_rad=.0008 if stressed else 0.,
                    noise_rad_s=.014 if stressed else 0., delay_ms=16 if stressed else 0,
                    switch_s=switch, next_kg=next_kg)


SWITCHES = ((0., 2.5), (2.5, 0.), (2.5, 5.), (5., 2.5))
TUNE_CASES = tuple(
    motion("tune", KINDS[i % 3], mass, i)
    for i, mass in enumerate((0., 1., 2.5, 4., 5.))
) + (motion("tune", "segments", 2.5, 5, next_kg=5.),
     motion("tune", "cartesian", 2.5, 6, next_kg=0.))
SELECT_CASES = tuple(
    motion("select", kind, mass, 3 * i + j)
    for i, mass in enumerate((.5, 1.5, 3.5, 4.5)) for j, kind in enumerate(KINDS)
) + tuple(motion("select", KINDS[i % 2], first, 12 + i, next_kg=last)
          for i, (first, last) in enumerate(SWITCHES))
TEST_CASES = tuple(
    motion("test", kind, mass, 3 * i + j)
    for i, mass in enumerate((0., .75, 1.75, 2.5, 3.75, 5.)) for j, kind in enumerate(KINDS)
) + tuple(motion("test", KINDS[(i + 1) % 2], first, 18 + i, next_kg=last)
          for i, (first, last) in enumerate(SWITCHES))
NEGATIVE_CASE = LoadCase("home_5kg", "step", (0.,) * 6, .5, 671499, payload_kg=5., severe=True)


class LoadTrial(Trial):
    def __init__(self, nominal, models, case):
        super().__init__(nominal, models[case.payload_kg], case)
        self.next_plant = models[case.next_kg] if case.next_kg is not None else None
        self.switch_tick = round(case.switch_s / DT) if case.switch_s is not None else None
        self.true_kg = np.full(len(self.times), case.payload_kg)
        if self.switch_tick is not None:
            self.true_kg[self.switch_tick:] = case.next_kg

    def preflight(self):
        cases = {self.scenario.payload_kg: self.plant}
        if self.next_plant is not None:
            cases[self.scenario.next_kg] = self.next_plant
        peaks, slews, profiles = {}, {}, {}
        for kg, model in cases.items():
            data = mj.MjData(model)
            tau = np.empty_like(self.ideal_q)
            for index, (q, dq, ddq) in enumerate(zip(
                    self.ideal_q, self.ideal_dq, self.ideal_ddq, strict=True)):
                data.qpos[:], data.qvel[:], data.qacc[:] = q, dq, ddq
                mj.mj_inverse(model, data)
                tau[index] = data.qfrc_inverse
            peaks[kg] = np.max(np.abs(tau), axis=0).tolist()
            slews[kg] = np.max(np.abs(np.diff(tau, axis=0)), axis=0).tolist()
            profiles[kg] = tau
        peak_fraction = float(max(np.max(value / TORQUE_LIMIT) for value in peaks.values()))
        slew_fraction = float(max(np.max(value / (DT * TORQUE_RATE)) for value in slews.values()))
        move = None
        jump = None
        if self.switch_tick is not None:
            move = float(np.linalg.norm(self.ideal_dq[self.switch_tick]))
            before, after = profiles.values()
            jump = (after[self.switch_tick] - before[self.switch_tick]).tolist()
        return dict(peak_each_nm=peaks, peak_cap_fraction=peak_fraction,
                    slew_cap_fraction=slew_fraction, accepted=bool(
                        peak_fraction <= 1. - RESERVE and slew_fraction <= 1.
                        and (move is None or move > .03)),
                    switch_reference_speed_rad_s=move, ideal_switch_torque_jump_nm=jump,
                    ik=self.ik)

    def step_metrics(self, trace):
        if np.all(self.ideal_q[-1] == self.ideal_q[0]):
            return None
        return super().step_metrics(trace)

    def run(self, backend):
        plant, case = self.plant, self.scenario
        data = mj.MjData(plant)
        data.qpos[:] = self.ideal_q[0]
        loop = arm_loop(self.nominal, backend)
        observer = getattr(backend, "observer", None)
        n = len(self.times)
        tr = {key: np.empty((n, 6)) for key in ("q", "dq", "torque", "applied_torque",
                                                "requested_torque", "accepted_q")}
        tr.update({key: np.empty((n, 6), dtype=bool) for key in ("torque_limited", "rate_limited")})
        tr.update({key: np.full(n, np.nan) for key in ("orientation_error", "controller_us",
                                                       "command_age", "estimated_kg", "raw_kg",
                                                       "regressor_norm")})
        tr.update(tcp=np.empty((n, 3)), status=np.empty(n, dtype="U24"), contacts=np.empty(n, dtype=int),
                  time=self.times, target_q=self.ideal_q, target_dq=self.ideal_dq,
                  target_ddq=self.ideal_ddq, target_tcp=self.ideal_tcp, payload_kg=self.true_kg)
        substeps = round(DT / TIMESTEP)
        completed, failed = 0, False
        site = data.site("tcp")
        for i, t in enumerate(self.times):
            if i == self.switch_tick:
                plant = self.next_plant
                new = mj.MjData(plant)
                new.qpos[:], new.qvel[:], new.time = data.qpos, data.qvel, data.time
                new.qacc_warmstart[:], new.ctrl[:] = data.qacc_warmstart, data.ctrl
                data, site = new, new.site("tcp")
            mj.mj_forward(plant, data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                break
            packet = self.references[i - self.delay] if i >= self.delay else None
            started = perf_counter_ns()
            feedback = loop.update(t, data.qpos + self.noise_q[i], data.qvel + self.noise_dq[i], packet)
            tr["controller_us"][i] = (perf_counter_ns() - started) / 1000.
            tr["q"][i], tr["dq"][i], tr["tcp"][i] = data.qpos, data.qvel, site.xpos
            tr["orientation_error"][i] = np.arccos(np.clip((site.xmat @ self.ideal_rot[i] - 1.) / 2., -1., 1.))
            tr["requested_torque"][i], tr["torque"][i] = feedback.requested_torque, feedback.torque
            tr["torque_limited"][i], tr["rate_limited"][i] = feedback.torque_limited, feedback.rate_limited
            tr["accepted_q"][i], tr["status"][i], tr["contacts"][i] = feedback.reference.q_d, feedback.status, data.ncon
            if feedback.status == "tracking":
                tr["command_age"][i] = t - feedback.reference.timestamp
            if observer is not None:
                tr["estimated_kg"][i] = observer.mass_kg
                tr["raw_kg"][i] = observer.raw_kg
                tr["regressor_norm"][i] = observer.regressor_norm
            data.ctrl[:] = feedback.torque
            mj.mj_step(plant, data, nstep=substeps)
            tr["applied_torque"][i] = data.qfrc_actuator
            if observer is not None:
                # Actuation is direct unit gearing with one constant torque over all four substeps.
                observer.record_applied(data.qfrc_actuator)
            completed = i + 1
            failed = any(warning.number for warning in data.warning)
            if failed:
                break
        tr = {key: value[:completed] for key, value in tr.items()}
        result = self.metrics(tr, completed == n and not failed)
        active = tr["time"] >= case.ready_s
        if np.any(active):
            tcp_error = tr["tcp"][active] - tr["target_tcp"][active]
            result["active_tcp_rmse_mm"] = float(1000. * np.sqrt(np.mean(np.sum(tcp_error**2, axis=1))))
        else:
            result["active_tcp_rmse_mm"] = None
        result["above_rated_seconds_each"] = [round(fraction * completed * DT, 6)
                                              for fraction in result["above_rated_fraction_each"]]
        result["issues"] = issues(result)
        if self.switch_tick is not None and completed > self.switch_tick:
            result["switch_measured_speed_rad_s"] = float(np.linalg.norm(tr["dq"][self.switch_tick]))
        if observer is not None:
            event = 0 if self.switch_tick is None else self.switch_tick
            result["estimator"] = estimator_metrics(tr, event)
        return result, tr


def issues(metrics):
    limits = dict(tcp_rmse_mm=30., tcp_peak_mm=120., joint_peak_abs_rad=.3)
    found = [key for key, value in limits.items() if metrics[key] > value]
    found.extend(key for key in ("unexpected_status_ticks", "contact_ticks", "joint_limit_ticks",
                                "velocity_limit_ticks", "actuator_bound_exceeded") if metrics[key])
    if not metrics["complete"]:
        found.append("simulation_incomplete")
    return found


def estimator_metrics(trace, event):
    error = trace["estimated_kg"] - trace["payload_kg"]
    after = error[event:]
    dwell = round(ESTIMATE_DWELL_SECONDS / DT)
    settled = None
    if len(after) >= dwell:
        outside = np.abs(after) > ESTIMATE_TOLERANCE_KG
        # Require the tolerance to hold for the remaining record, with a minimum dwell.
        inside = np.flatnonzero(~np.logical_or.accumulate(outside[::-1])[::-1])
        if len(inside) and inside[0] + dwell <= len(after):
            settled = float(inside[0] * DT)
    tail = after[-dwell:] if len(after) else error[-dwell:]
    return dict(settled_s=settled, reaches_deadline=settled is not None and settled <= ESTIMATE_DEADLINE_SECONDS,
                final_error_kg=float(error[-1]), tail_rmse_kg=float(np.sqrt(np.mean(tail**2))),
                overall_rmse_kg=float(np.sqrt(np.mean(error**2))))


def prepare(cases):
    nominal = make_model()
    masses = {kg for case in cases for kg in (case.payload_kg, case.next_kg) if kg is not None}
    models = {kg: make_model(payload=kg) for kg in masses if kg}
    models[0.] = nominal
    return [LoadTrial(nominal, models, case) for case in cases]
