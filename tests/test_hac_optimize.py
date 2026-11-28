import numpy as np

from b601.adaptive_run import read
from b601.hac import validate_rules
from b601.hac_optimize import CELLS, POPULATION, SearchSpace, coordinate_batch, de_batch, freeze
from b601.hac_refine import RefinedBank, WORK_DIR


def test_central_catalog_keeps_every_outer_rule_and_constraint():
    baseline = read(WORK_DIR / "locked.json")
    original = baseline["chosen"]["parameters"]
    space = SearchSpace(original, baseline["alpha_out"])
    allowed = set(CELLS) | {(6 - r, 6 - c) for r, c in CELLS}
    for original_table, entries in zip(np.asarray(original["rules"])[0], space.tables, strict=True):
        assert len(entries) >= 2
        np.testing.assert_array_equal(entries[0], original_table)
        for table in entries:
            validate_rules(table)
            assert set(map(tuple, np.argwhere(table != original_table))) <= allowed
    bank = RefinedBank(space.parameters(space.baseline), baseline["alpha_out"])
    np.testing.assert_array_equal(bank.rules, original["rules"][0])


def test_optimizers_generate_deterministic_valid_batches():
    _, baseline, _ = freeze()
    space = SearchSpace(baseline["chosen"]["parameters"], baseline["alpha_out"])
    for create, n in ((coordinate_batch, 8), (de_batch, POPULATION)):
        build = lambda history: create(space, history, n) if n == 8 else create(space, history)
        initial = build([])
        saved = [dict(vector=x.tolist(), parameters=space.parameters(x), loss=float(i))
                 for i, x in enumerate(initial)]
        proposed = build(saved)
        np.testing.assert_array_equal(proposed, build(saved))
        assert len(proposed) == n
        for x in proposed:
            assert not np.any((x < 0.) | (x > 1.))
            RefinedBank(space.parameters(x), baseline["alpha_out"])
