import numpy as np
import pytest

from b601.adaptive import PayloadObserver, RuleBank, knots, labels, validate_bank
from b601.adaptive_run import current, initial, lift, mutate
from b601.hac import BASE_RULES, Hac, semantic_knots
from b601.model import make_model
from b601.sim import MuJoCoDynamics


@pytest.mark.parametrize("alpha", [.35, .5, .65])
def test_extended_sqms_keep_original_nodes(alpha):
    for size in (7, 9, 11):
        nodes = knots(alpha, size)
        assert len(nodes) == len(labels(size)) == size
        assert np.all(np.diff(nodes) > 0.)
        np.testing.assert_array_equal(nodes, -nodes[::-1])
        for label, original in zip(labels(7), semantic_knots(alpha), strict=True):
            assert nodes[labels(size).index(label)] == pytest.approx(original)


def test_rule_interpolation_uses_estimated_payload_and_preserves_symmetry():
    alpha = (.5, .45, .55)
    original = Hac(BASE_RULES, alpha)
    tables = np.tile(BASE_RULES, (3, 6, 1, 1))
    tables[-1, 1, 4, 3], tables[-1, 1, 2, 3] = 2, -2
    bank = RuleBank(tables, alpha)
    e = np.full(6, semantic_knots(alpha[0])[4])
    de = np.zeros(6)
    low = bank.normalized(e, de, 2.5)
    high = bank.normalized(e, de, 5.)
    np.testing.assert_allclose(low, original.infer(e, de))
    assert high[1] > low[1]
    np.testing.assert_allclose(bank.normalized(e, de, 3.75), (low + high) / 2)
    np.testing.assert_allclose(bank.normalized(-e, -de, 3.75), -(low + high) / 2)
    np.testing.assert_array_equal(bank.normalized(de, de, 4.99), de)
    with pytest.raises(ValueError):
        tables[1, 1, 3, 3] = 1
        RuleBank(tables, alpha)


def test_linear_payload_model_and_unobservable_hold():
    zero, one, five = [MuJoCoDynamics(make_model(payload=value)) for value in (0., 1., 5.)]
    q = np.array([-.1, .32, 1.46, .07, -.03, -.53])
    dq = np.array([.12, -.10, .29, .22, .14, -.21])
    ddq = np.array([.26, -.32, .40, -.09, -.31, .13])
    m0, b0 = zero.terms(q, dq, dq)
    m1, b1 = one.terms(q, dq, dq)
    m5, b5 = five.terms(q, dq, dq)
    np.testing.assert_allclose(b0 + m0 @ ddq + 5. * (b1 - b0 + (m1 - m0) @ ddq),
                               b5 + m5 @ ddq, atol=2e-10)

    observer = PayloadObserver(zero.model.dof_damping)
    stopped = np.zeros(6)
    m0, b0 = zero.terms(q, stopped, stopped)
    m1, b1 = one.terms(q, stopped, stopped)
    for _ in range(250):
        observer.record_applied(b0 + 3.75 * (b1 - b0))
        observer.update(stopped, m0, b0, m1 - m0, b1 - b0)
    estimate = observer.mass_kg
    assert estimate == pytest.approx(3.75, abs=1e-5)
    for _ in range(32):
        observer.record_applied(b0)
        observer.update(stopped, m0, b0, m0 * 0., stopped)
    before = observer.mass_kg
    observer.record_applied(b0 + 3.)
    observer.update(stopped, m0, b0, m0 * 0., stopped)
    assert observer.regressor_norm == pytest.approx(0., abs=1e-12)
    assert observer.mass_kg == before


@pytest.mark.parametrize("size", [7, 9, 11])
def test_lift_and_mutate_distinct_valid_scheduled_tables(size):
    reference = current()
    bank = initial(lift(reference["rules"], reference["alpha"], size), "adaptive")
    rng = np.random.default_rng(671511)
    for _ in range(40):
        updated = mutate(bank, rng)
        assert updated is not None
        bank = validate_bank(updated)
        assert bank.shape == (3, 6, size, size)
        assert len({table.tobytes() for table in bank.reshape(18, size, size)}) == 18
