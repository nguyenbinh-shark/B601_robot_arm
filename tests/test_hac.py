import subprocess

import numpy as np
import pytest

from b601.hac import (BASE_RULES, POSITION_DOMAIN, VELOCITY_DOMAIN, Hac, NativeHac,
                      semantic_knots)
from b601.model import ROOT


@pytest.fixture(scope="session")
def native(tmp_path_factory):
    library = tmp_path_factory.mktemp("native") / "hac.so"
    subprocess.run(["rtk", "g++", "-std=c++17", "-O3", "-Werror", "-Wall", "-Wextra",
                    "-fPIC", "-shared", str(ROOT / "native/hac.cpp"), "-o", str(library)], check=True)
    return NativeHac(library)


@pytest.mark.parametrize("alpha", [.35, .5, .65])
def test_quantification(alpha):
    knots = semantic_knots(alpha)
    beta = 1 - alpha
    fm_primary = .5
    vpos = .5 + alpha * fm_primary
    vvery = vpos + (1. - beta) * beta * fm_primary
    expected = 2. * np.array([0., 1. - vvery, 1. - vpos, .5, vpos, vvery, 1.]) - 1.
    np.testing.assert_allclose(knots, expected, atol=2e-16)
    assert np.all(np.diff(knots) > 0) and knots[3] == 0.


def test_rules_exact_at_every_node_and_continuous():
    hac = Hac(alpha=(.35, .64, .55))
    ex, dx = np.meshgrid(hac.e_knots, hac.de_knots, indexing="ij")
    np.testing.assert_array_equal(hac.infer(ex, dx), semantic_knots(.55)[BASE_RULES + 3])
    grid = np.linspace(-1.4, 1.4, 351)
    z = hac.infer(grid[:, None], grid[None, :])
    assert np.all(np.abs(z) <= 1. + 1e-15)
    assert np.min(np.diff(z, axis=0)) >= -1e-15
    assert np.min(np.diff(z, axis=1)) >= -1e-15
    np.testing.assert_allclose(z, -z[::-1, ::-1], atol=3e-15)
    assert hac.infer(0., 0.) == 0.
    for x in hac.e_knots:
        assert np.max(np.abs(hac.infer(x - 1e-8, grid) - hac.infer(x + 1e-8, grid))) < 5e-7
    for y in hac.de_knots:
        assert np.max(np.abs(hac.infer(grid, y - 1e-8) - hac.infer(grid, y + 1e-8))) < 5e-7


def test_invalid_table_and_semantics():
    for row, col in ((3, 3), (1, 3), (0, 0)):
        rules = BASE_RULES.copy()
        rules[row, col] += 1
        with pytest.raises(ValueError):
            Hac(rules)
    with pytest.raises(ValueError):
        Hac(BASE_RULES.astype(float))
    with pytest.raises(ValueError):
        Hac(alpha=(.34, .5, .5))


@pytest.mark.parametrize("alpha", [(.5, .5, .5), (.39, .54, .63)])
def test_native_inference_and_torque_parity(native, alpha):
    rules = BASE_RULES.copy()
    if alpha[0] != .5:
        rules[3, 4], rules[3, 2] = 2, -2
    python, cpp = Hac(rules, alpha), Hac(rules, alpha, native)
    rng = np.random.default_rng(601)
    nodes = np.array(np.meshgrid(python.e_knots, python.de_knots)).reshape(2, -1).T
    samples = np.vstack((rng.uniform(-2.5, 2.5, (10000, 2)), nodes))
    x, y = samples.T.copy()
    np.testing.assert_allclose(cpp.correction(x[:, None] * POSITION_DOMAIN, y[:, None] * VELOCITY_DOMAIN),
                               python.correction(x[:, None] * POSITION_DOMAIN, y[:, None] * VELOCITY_DOMAIN),
                               rtol=0., atol=2e-14)
