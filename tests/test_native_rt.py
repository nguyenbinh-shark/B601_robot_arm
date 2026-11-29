import json
import time

import numpy as np
import pytest

from b601.adaptive import PayloadObserver
from b601.hac_refine import build_refined
from b601.interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE, Reference
from b601.model import make_model
from b601.native_rt import LOCKED_DE_PATH, NativePayloadObserver, NativeRtCore, load_locked_hac_de
from b601.pinocchio_dynamics import SIM_DAMPING, PinocchioDynamics, make_pinocchio_pair
from b601.runtime import ArmLoop, Status
from b601.sim import MuJoCoDynamics


def test_native_hac_de_matches_python_locked():
    locked = json.loads(LOCKED_DE_PATH.read_text())
    py_hac = build_refined(locked["chosen"]["parameters"], locked["alpha_out"], unit=None)
    cpp_hac, _ = load_locked_hac_de(unit_dynamics=None)

    rng = np.random.default_rng(6012026)
    max_diff = 0.0
    for _ in range(1000):
        e = rng.uniform(-0.3, 0.3, size=6)
        de = rng.uniform(-6.0, 6.0, size=6)
        py_val = py_hac.bank.correction(e, de, 0.0)
        cpp_val = cpp_hac.correction(e, de)
        max_diff = max(max_diff, float(np.max(np.abs(py_val - cpp_val))))
    assert max_diff < 1e-12


def test_native_observer_matches_python_step_by_step():
    damping = SIM_DAMPING
    py_obs = PayloadObserver(damping)
    cpp_obs = NativePayloadObserver(damping)

    nominal, unit = make_pinocchio_pair(damping=damping)
    rng = np.random.default_rng(60199)
    q = np.array([0.0, 1.05, 1.05, 0.0, 0.1, 0.0])
    dq = np.zeros(6)

    for step in range(45):
        true_payload = 0.0 if step < 15 else 3.5
        q = q + 0.002 * np.sin(0.2 * step + np.arange(6))
        dq = 0.4 * np.cos(0.15 * step + np.arange(6))
        des_dq = dq + 0.01
        m0, b0 = nominal.terms(q, dq, des_dq)
        m1, b1 = unit.terms(q, dq, des_dq)
        inc_m, inc_b = m1 - m0, b1 - b0
        est_b = b0 - damping * des_dq

        py_m = py_obs.update(dq, m0, est_b, inc_m, inc_b)
        cpp_m = cpp_obs.update(dq, m0, est_b, inc_m, inc_b)
        assert abs(py_m - cpp_m) < 1e-12
        assert abs(py_obs.regressor_norm - cpp_obs.regressor_norm) < 1e-12
        if np.isnan(py_obs.raw_kg):
            assert np.isnan(cpp_obs.raw_kg)
        else:
            assert abs(py_obs.raw_kg - cpp_obs.raw_kg) < 1e-12

        # Realistic synthetic applied torque matching true_payload impulse.
        ddq_sim = 0.8 * np.sin(0.3 * step + np.arange(6))
        applied = (b0 + true_payload * inc_b) + (m0 + true_payload * inc_m) @ ddq_sim
        applied += rng.normal(0.0, 0.02, size=6)
        py_obs.record_applied(applied)
        cpp_obs.record_applied(applied)

    assert cpp_obs.mass_kg > 1.0


def test_native_clamp_torque_and_nonfinite_guard():
    core = NativeRtCore()
    prev = np.array([0.0, 5.0, -5.0, 2.0, -2.0, 0.0])
    req = np.array([25.0, 15.0, -25.0, 1.0, -10.0, 0.2])
    out, tlim, rlim = core.clamp_torque(req, prev, TORQUE_LIMIT, TORQUE_RATE, CONTROL_PERIOD)

    expected_mag = np.clip(req, -TORQUE_LIMIT, TORQUE_LIMIT)
    expected = np.clip(expected_mag, prev - TORQUE_RATE * CONTROL_PERIOD, prev + TORQUE_RATE * CONTROL_PERIOD)
    np.testing.assert_allclose(out, expected, atol=1e-14)
    np.testing.assert_array_equal(tlim, req != expected_mag)
    np.testing.assert_array_equal(rlim, expected != expected_mag)

    with pytest.raises(ValueError):
        core.clamp_torque(np.array([np.nan, 0, 0, 0, 0, 0]), prev, TORQUE_LIMIT, TORQUE_RATE, CONTROL_PERIOD)


def test_pinocchio_matches_mujoco_0kg_and_1kg():
    pin0, pin1 = make_pinocchio_pair(damping=SIM_DAMPING)
    mj0 = MuJoCoDynamics(make_model(0.0))
    mj1 = MuJoCoDynamics(make_model(1.0))

    assert isinstance(pin0, PinocchioDynamics)
    rng = np.random.default_rng(601200)
    max_m0 = max_b0 = max_m1 = max_b1 = 0.0
    for _ in range(200):
        q = rng.uniform(*pin0.bounds.T)
        dq = rng.uniform(-1.5, 1.5, size=6)
        des_dq = rng.uniform(-1.5, 1.5, size=6)
        m_mj0, b_mj0 = mj0.terms(q, dq, des_dq)
        m_p0, b_p0 = pin0.terms(q, dq, des_dq)
        m_mj1, b_mj1 = mj1.terms(q, dq, des_dq)
        m_p1, b_p1 = pin1.terms(q, dq, des_dq)
        max_m0 = max(max_m0, float(np.max(np.abs(m_mj0 - m_p0))))
        max_b0 = max(max_b0, float(np.max(np.abs(b_mj0 - b_p0))))
        max_m1 = max(max_m1, float(np.max(np.abs(m_mj1 - m_p1))))
        max_b1 = max(max_b1, float(np.max(np.abs(b_mj1 - b_p1))))

    assert max_m0 < 1e-6
    assert max_b0 < 1e-6
    assert max_m1 < 1e-6
    assert max_b1 < 1e-6


def test_rt_loop_latency_under_budget():
    nominal, unit = make_pinocchio_pair(damping=None)
    assert np.all(nominal.damping == 0.0)
    backend, _ = load_locked_hac_de(unit_dynamics=unit, damping=nominal.damping)
    loop = ArmLoop(nominal.bounds, nominal, backend)

    q0 = np.array([0.0, 1.05, 1.05, 0.0, 0.1, 0.0])
    amp = np.full(6, 0.08)
    lat_us = []
    for k in range(2000):
        t = (k + 1) * CONTROL_PERIOD
        qd = q0 + amp * np.sin(1.5 * t)
        dqd = amp * 1.5 * np.cos(1.5 * t)
        ddqd = -amp * (1.5**2) * np.sin(1.5 * t)
        ref = Reference(t, qd, dqd, ddqd)
        t0 = time.perf_counter_ns()
        fb = loop.update(t, qd, dqd, ref, state_timestamp=t)
        backend.observer.record_applied(fb.torque)
        lat_us.append((time.perf_counter_ns() - t0) * 1e-3)
        assert fb.status == Status.TRACKING
        assert np.isfinite(fb.torque).all()

    p99 = float(np.percentile(lat_us, 99))
    assert p99 < 2000.0


def test_native_observer_variable_dt_and_contact_freeze():
    damping = SIM_DAMPING
    obs_ref = NativePayloadObserver(damping)
    obs_var = NativePayloadObserver(damping)
    nominal, unit = make_pinocchio_pair(damping=damping)

    q = np.array([0.0, 1.05, 1.05, 0.0, 0.1, 0.0])
    rng = np.random.default_rng(60112)
    # 1) Exact parity when dt=0.004 and freeze=False.
    for step in range(40):
        true_payload = 0.0 if step < 12 else 2.2
        q = q + 0.002 * np.sin(0.2 * step + np.arange(6))
        dq = 0.4 * np.cos(0.15 * step + np.arange(6))
        des_dq = dq + 0.01
        m0, b0 = nominal.terms(q, dq, des_dq)
        m1, b1 = unit.terms(q, dq, des_dq)
        inc_m, inc_b = m1 - m0, b1 - b0
        est_b = b0 - damping * des_dq
        m_ref = obs_ref.update(dq, m0, est_b, inc_m, inc_b)
        m_var = obs_var.update(dq, m0, est_b, inc_m, inc_b, dt=CONTROL_PERIOD, freeze=False)
        assert abs(m_ref - m_var) < 1e-12
        ddq_sim = 0.7 * np.sin(0.3 * step + np.arange(6))
        applied = (b0 + true_payload * inc_b) + (m0 + true_payload * inc_m) @ ddq_sim
        obs_ref.record_applied(applied)
        obs_var.record_applied(applied)

    # 2) Contact-freeze prevents 8 N external force from corrupting payload estimate (< 0.05 kg drift).
    obs_frozen = NativePayloadObserver(damping)
    obs_unfrozen = NativePayloadObserver(damping)
    prev_dq = np.zeros(6)
    max_frozen = 0.0
    max_unfrozen = 0.0
    for step in range(50):
        in_contact = 15 <= step < 40
        freeze_tick = 15 <= step <= 40
        dt = float(rng.uniform(0.0032, 0.0052))
        q = q + 0.0015 * np.cos(0.2 * step + np.arange(6))
        dq = 0.25 * np.sin(0.2 * step + np.arange(6))
        ddq = (dq - prev_dq) / dt if step > 0 else np.zeros(6)
        prev_dq = dq.copy()
        m0, b0 = nominal.terms(q, dq, dq)
        m1, b1 = unit.terms(q, dq, dq)
        inc_m, inc_b = m1 - m0, b1 - b0
        est_b = b0 - damping * dq
        obs_frozen.update(dq, m0, est_b, inc_m, inc_b, dt=dt, freeze=freeze_tick)
        obs_unfrozen.update(dq, m0, est_b, inc_m, inc_b, dt=dt, freeze=False)
        max_frozen = max(max_frozen, abs(obs_frozen.mass_kg))
        max_unfrozen = max(max_unfrozen, obs_unfrozen.mass_kg)
        contact_tau = (0.8 * inc_b) if in_contact else np.zeros(6)
        applied = b0 + m0 @ ddq + contact_tau
        obs_frozen.record_applied(applied)
        obs_unfrozen.record_applied(applied)

    assert max_frozen < 0.05
    assert max_unfrozen > 0.30
