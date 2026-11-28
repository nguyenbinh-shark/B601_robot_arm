import numpy as np
import pytest

from b601.evaluate import Trial
from b601.hac import Hac
from b601.interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE, Reference
from b601.model import HOME, make_model
from b601.runtime import (ArmLoop, DynamicsError, PositionServo, StateSampleError, Status)
from b601.scenarios import Scenario
from b601.sim import arm_loop
from b601.trajectory import CartesianLine, IKError, JointPath

ZERO = np.zeros(6)
JOINT = Scenario("upper_joint", "segments", (.10, .09, .10, -.10, .08, -.11), 2.2, 60001)
POSE = Scenario("upper_pose", "cartesian", (.023, .02, .022), 1.4, 60002)


@pytest.fixture(scope="module")
def model():
    return make_model()


@pytest.fixture(params=[PositionServo, Hac], ids=["position", "hac"])
def backend(request):
    return request.param()


@pytest.mark.parametrize("scenario", [JOINT, POSE], ids=["joint", "cartesian"])
def test_upper_layer_end_to_end(model, backend, scenario):
    metrics, trace = Trial(model, model, scenario).run(backend)
    assert metrics["complete"] and metrics["contact_ticks"] == 0
    assert metrics["unexpected_status_ticks"] == 0 and not metrics["actuator_bound_exceeded"]
    assert metrics["joint_rmse_rad"] < .01 and metrics["tcp_rmse_mm"] < 8.
    assert np.all(np.diff(trace["time"]) > 0)
    np.testing.assert_allclose(trace["applied_torque"], trace["torque"], atol=1e-10)


def test_segment_boundaries_and_failed_ik(model):
    path = JointPath([HOME, HOME + .1, HOME - .1], [1., 1.])
    boundary = path.at(1.)
    np.testing.assert_allclose(boundary.q_d, HOME + .1)
    np.testing.assert_array_equal(boundary.dq_d, ZERO)
    np.testing.assert_array_equal(boundary.ddq_d, ZERO)
    for t in (1. - 1e-6, 1. + 1e-6):
        assert np.max(np.abs(path.at(t).q_d - boundary.q_d)) < 1e-12
        assert np.max(np.abs(path.at(t).ddq_d)) < 2e-5
    with pytest.raises(IKError, match="IK failed"):
        CartesianLine(model, HOME, [2., 2., 2.], 2.)


def test_drop_invalid_and_resume(model, backend):
    loop = arm_loop(model, backend)
    opening = Reference(0., HOME.copy(), ZERO.copy(), ZERO.copy())
    f = loop.update(0., HOME, ZERO, opening)
    assert f.backend == backend.name and f.status == Status.TRACKING
    f.reference.q_d[0] = 100.
    opening.q_d[0] = 100.
    for i in range(1, 21):
        f = loop.update(i * CONTROL_PERIOD, HOME, ZERO)
        assert f.status == Status.TRACKING
        np.testing.assert_array_equal(f.reference.q_d, HOME)
    f = loop.update(.084, HOME, ZERO)
    assert f.status == Status.STALE
    np.testing.assert_array_equal(f.reference.q_d, HOME)
    for i, packet in enumerate((Reference(0., HOME, ZERO, ZERO),
                                Reference(.093, HOME, ZERO, ZERO),
                                Reference(.096, HOME + .04, ZERO, ZERO),
                                Reference(.1, HOME, ZERO, ZERO)), 22):
        f = loop.update(i * CONTROL_PERIOD, HOME, ZERO, packet)
        assert f.status == (Status.STALE, Status.INVALID, Status.INVALID, Status.TRACKING)[i - 22]
    np.testing.assert_array_equal(f.error, ZERO)


@pytest.mark.parametrize("field,value", [("q_d", [30.] * 6), ("dq_d", [3.] * 6),
                                         ("ddq_d", [11.] * 6), ("q_d", [np.nan] * 6),
                                         ("q_d", ["invalid"] * 6), ("q_d", [0.] * 5)])
def test_invalid_motion_fields(model, field, value):
    loop = arm_loop(model, PositionServo())
    packet = dict(timestamp=0., q_d=HOME, dq_d=ZERO, ddq_d=ZERO)
    packet[field] = value
    assert loop.update(0., HOME, ZERO, Reference(**packet)).status == Status.INVALID


class DummyDynamics:
    def __init__(self, valid=True):
        self.valid = valid

    def terms(self, q, dq, desired_dq):
        return np.eye(6), np.zeros(6) if self.valid else np.full(6, np.nan)


class DemandingBackend:
    name = "replay"

    def torque(self, ref, q, dq, mass, bias):
        return q[0] * np.full(6, 10000.)


def test_hal_state_replay_and_limits(model):
    loop = ArmLoop(model.jnt_range, DummyDynamics(), DemandingBackend())
    for i in range(25):
        t = i * CONTROL_PERIOD
        q = HOME + [.01, 0., 0., 0., 0., 0.]
        f = loop.update(t, q, ZERO, Reference(t, q, ZERO, ZERO))
        assert f.status == Status.TRACKING and f.torque_limited.all()
        if i == 0:
            np.testing.assert_allclose(f.torque, CONTROL_PERIOD * TORQUE_RATE)
        elif i == 24:
            np.testing.assert_array_equal(f.torque, TORQUE_LIMIT)
    for timestamp in (.085, .096, .119, np.nan):
        with pytest.raises(StateSampleError):
            loop.update(.116, q, ZERO, state_timestamp=timestamp)
    with pytest.raises(StateSampleError):
        loop.update(.096, q, ZERO)
    with pytest.raises(StateSampleError):
        loop.update(.116, np.full(6, np.nan), ZERO)
    # Reversing a saturated demand must still observe the slew limit after a gap.
    f = loop.update(.116, HOME - [.01, 0., 0., 0., 0., 0.], ZERO)
    np.testing.assert_allclose(f.torque, TORQUE_LIMIT - CONTROL_PERIOD * TORQUE_RATE)
    with pytest.raises(DynamicsError):
        ArmLoop(model.jnt_range, DummyDynamics(False), PositionServo()).update(0., q, ZERO)
