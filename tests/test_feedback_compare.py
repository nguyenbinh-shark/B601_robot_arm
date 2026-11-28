import numpy as np
import pytest

from b601.feedback_compare import CENTERS, STEP, Mamdani, PID, centroid
from b601.hac import BASE_RULES
from b601.interface import Reference


def test_mamdani_min_max_centroid_matches_quadrature():
    rng = np.random.default_rng(671528)
    tables = np.tile(BASE_RULES, (1, 6, 1, 1))
    fuzzy = Mamdani(tables)
    e = rng.uniform(-1.2, 1.2, size=6)
    de = rng.uniform(-1.2, 1.2, size=6)
    grid = np.linspace(-1., 1., 6001)
    membership = lambda x: np.maximum(1. - abs(x[..., None] - CENTERS) / STEP, 0.)
    fire = np.minimum(membership(np.clip(e, -1., 1.))[:, :, None],
                      membership(np.clip(de, -1., 1.))[:, None, :])
    output = membership(grid).T[(BASE_RULES + 3).ravel()]
    aggregation = np.max(np.minimum(fire.reshape(6, 49, 1), output), axis=1)
    expected = np.trapezoid(grid * aggregation, grid, axis=1) / np.trapezoid(aggregation, grid, axis=1)
    np.testing.assert_allclose(fuzzy.normalized(e, de), expected, atol=2e-7)
    np.testing.assert_allclose(fuzzy.normalized(-e, -de), -expected, atol=2e-7)
    np.testing.assert_allclose(fuzzy.normalized(np.zeros(6), np.zeros(6)), 0., atol=1e-12)
    assert centroid(np.eye(7)[-1]) == pytest.approx(8. / 9.)


def test_pid_integrates_and_blocks_further_windup_at_saturation():
    pid = PID("pid", np.ones((3, 6)))
    zero = np.zeros(6)
    mass = np.eye(6)
    small = Reference(0., np.full(6, .001), zero, zero)
    before = pid.torque(small, zero, zero, mass, zero)
    after = pid.torque(small, zero, zero, mass, zero)
    assert np.all(after > before)
    saved = pid.integral_torque.copy()
    far = Reference(0., np.ones(6), zero, zero)
    for _ in range(30):
        pid.torque(far, zero, zero, mass, zero)
    np.testing.assert_array_equal(saved, pid.integral_torque)
    assert PID("pid", np.ones((3, 6))).torque(Reference(0., zero, zero, zero),
                                            zero, zero, mass, np.ones(6)).tolist() == [0.] * 6
