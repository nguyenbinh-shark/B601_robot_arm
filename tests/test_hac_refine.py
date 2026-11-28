import numpy as np
import pytest

from b601.adaptive import RuleBank
from b601.adaptive_run import WORK_DIR as ADAPTIVE_DIR, read
from b601.feedback_benchmark import WORK_DIR as COMPARE_DIR
from b601.hac import POSITION_DOMAIN, TORQUE_DOMAIN, VELOCITY_DOMAIN
from b601.hac_refine import RefinedBank, first_candidates, joint_knots


def test_old_semantics_reproduce_frozen_hac_feedback():
    hac = read(ADAPTIVE_DIR / "locked.json")
    pid = read(COMPARE_DIR / "locked.json")
    old = RuleBank(hac["rules"]["joint_observed"], hac["alpha"])
    refined = RefinedBank(first_candidates(hac, pid)[0], hac["alpha"][2])
    rng = np.random.default_rng(671554)
    for x, y in zip(rng.uniform(-1.3, 1.3, (100, 6)), rng.uniform(-1.3, 1.3, (100, 6)), strict=True):
        np.testing.assert_allclose(refined.correction(x * POSITION_DOMAIN, y * VELOCITY_DOMAIN, 1.),
                                   old.correction(x * POSITION_DOMAIN, y * VELOCITY_DOMAIN, 1.), atol=1e-13)


def test_refined_semantics_at_nodes_and_across_neutral():
    hac = read(ADAPTIVE_DIR / "locked.json")
    pid = read(COMPARE_DIR / "locked.json")
    bank = RefinedBank(first_candidates(hac, pid)[2], hac["alpha"][2])
    for row in range(7):
        for col in range(7):
            e = bank.e[:, row] * POSITION_DOMAIN
            de = bank.de[:, col] * VELOCITY_DOMAIN
            actual = bank.correction(e, de, 0.)
            np.testing.assert_allclose(actual, bank.surface[:, row, col] * TORQUE_DOMAIN, atol=1e-13)
            np.testing.assert_allclose(actual, -bank.correction(-e, -de, 5.), atol=1e-13)
    zero = np.zeros(6)
    np.testing.assert_array_equal(bank.correction(zero, zero, 0.), zero)
    np.testing.assert_allclose(bank.correction(zero + 1e-7, zero, 0.) / 1e-7, bank.slopes()["kp_nm_rad"])
    np.testing.assert_allclose(bank.correction(zero, zero + 1e-7, 0.) / 1e-7, bank.slopes()["kd_nm_s_rad"])
    with pytest.raises(ValueError):
        joint_knots([.05] * 6)
