from dataclasses import replace
import math

import numpy as np
import pytest

from b601.axis_jog import HOLD_SPEED_LIMIT_RAD_S, JogController
from b601.hw_config import default_b601_rs_config
from b601.robstride_can import CommType, MotorMode, decode_extended_id
from b601.real_trajectory import RealTrajectoryExecutor
from tests.test_axis_jog import FakeJoint, FakeMultiBus


def _rig(start=(0.0, 0.3, 0.3, 0.0, 0.0, 0.0)):
    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    drives = {
        j.can_id: FakeJoint(j, cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S,
                            expected_torque=11.0 if i < 3 else 5.0, initial_q=start[i])
        for i, j in enumerate(cfg.joints)
    }
    return cfg, drives, FakeMultiBus(drives)


def test_real_executor_runs_moveit_trajectory_and_keeps_holding():
    cfg, drives, bus = _rig()
    ex = RealTrajectoryExecutor(bus, cfg, JogController.CSP)
    now = 0.0
    q0 = ex.read_passive()
    assert all(d.mode == MotorMode.RESET for d in drives.values())  # no enable before a goal
    ex.start_hold(now)
    assert ex.holding and all(d.mode == MotorMode.RUN for d in drives.values())
    goal = q0.copy()
    goal[0] += 0.3
    goal[2] += 0.2
    ex.begin([2.0], [goal], now)
    status = "running"
    while status == "running" and now < 10.0:
        now += 0.02
        status = ex.step(now)
    assert status == "succeeded", ex.message
    np.testing.assert_allclose(ex.q, goal, atol=0.02)
    for _ in range(20):
        now += 0.02
        assert ex.step(now) == "idle"
    assert all(d.mode == MotorMode.RUN for d in drives.values())  # still holding
    ex.release()
    assert all(d.mode == MotorMode.RESET for d in drives.values())
    for d in drives.values():
        kinds = [decode_extended_id(f.arbitration_id)[0] for f in d.tx_log]
        assert kinds.count(CommType.ENABLE) == 1 and kinds.count(CommType.STOP) == 1


def test_real_executor_rejects_unsafe_trajectories():
    cfg, _drives, bus = _rig()
    ex = RealTrajectoryExecutor(bus, cfg, JogController.CSP)
    q0 = ex.read_passive()
    fast = q0.copy()
    fast[0] += 1.0
    with pytest.raises(ValueError, match="tốc độ"):
        ex.accept([0.5], [fast])
    out = q0.copy()
    out[1] = -0.5
    with pytest.raises(ValueError, match="giới hạn"):
        ex.accept([5.0], [out])
    far = q0.copy()
    far[0] += 0.2
    with pytest.raises(ValueError, match="lệch"):
        ex.accept([0.0, 2.0], [far, far])


def test_real_executor_requires_verified_joints():
    cfg = default_b601_rs_config()
    with pytest.raises(PermissionError):
        RealTrajectoryExecutor(FakeMultiBus({}), cfg, JogController.CSP)
    assert math.isfinite(0.0)
