import numpy as np
import pytest

from b601.can_audit import FIELDS, MAX_CODE, bus_budget, quantize


def test_can_transport_budget():
    six = bus_budget(6)
    assert six["nominal_bits_per_frame"] == 131
    assert six["upper_bound_bits_per_frame"] == 160
    assert six["frames_per_s"] == 3000
    assert six["bus_fraction"] == [.393, .48]


@pytest.mark.parametrize("field", tuple(FIELDS))
def test_signal_quantization(field):
    limit = FIELDS[field]
    grid = np.linspace(-1., 1., 65537)[:, None] * limit
    code, value = quantize(grid, limit)
    assert np.all(code[0] == 0) and np.all(code[-1] == MAX_CODE)
    assert np.all(np.diff(code.astype(int), axis=0) >= 0)
    assert np.all(np.abs(value - grid) <= limit / MAX_CODE + 1e-12)
    with pytest.raises(ValueError):
        quantize(limit + .01, limit)
