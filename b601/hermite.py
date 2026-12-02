"""Pure-NumPy piecewise cubic Hermite spline (no SciPy dependency)."""

import numpy as np


class CubicHermiteSpline:
    """Piecewise cubic Hermite interpolator compatible with scalar evaluation and nu=0,1,2."""

    def __init__(self, x, y, dydx):
        self.x = np.asarray(x, dtype=np.float64)
        self.y = np.asarray(y, dtype=np.float64)
        self.dydx = np.asarray(dydx, dtype=np.float64)
        if self.x.ndim != 1 or len(self.x) < 2 or not np.isfinite(self.x).all() or np.any(np.diff(self.x) <= 0.0):
            raise ValueError("spline knots x must be 1-D strictly increasing finite values")
        if self.y.shape[0] != len(self.x) or self.dydx.shape != self.y.shape:
            raise ValueError("spline values and slopes must match knot length")

    def __call__(self, t: float, nu: int = 0) -> np.ndarray:
        if nu not in (0, 1, 2):
            raise ValueError(f"unsupported derivative order nu={nu}")
        t_clamped = float(min(max(float(t), float(self.x[0])), float(self.x[-1])))
        idx = min(max(int(np.searchsorted(self.x, t_clamped, side="right")) - 1, 0), len(self.x) - 2)
        h = float(self.x[idx + 1] - self.x[idx])
        s = (t_clamped - float(self.x[idx])) / h
        p0, p1 = self.y[idx], self.y[idx + 1]
        m0, m1 = self.dydx[idx], self.dydx[idx + 1]
        if nu == 0:
            s2 = s * s
            s3 = s2 * s
            h00 = 2.0 * s3 - 3.0 * s2 + 1.0
            h10 = s3 - 2.0 * s2 + s
            h01 = -2.0 * s3 + 3.0 * s2
            h11 = s3 - s2
            return h00 * p0 + h10 * (h * m0) + h01 * p1 + h11 * (h * m1)
        if nu == 1:
            s2 = s * s
            dh00 = 6.0 * s2 - 6.0 * s
            dh10 = 3.0 * s2 - 4.0 * s + 1.0
            dh01 = -6.0 * s2 + 6.0 * s
            dh11 = 3.0 * s2 - 2.0 * s
            return (dh00 * p0 + dh01 * p1) / h + dh10 * m0 + dh11 * m1
        d2h00 = 12.0 * s - 6.0
        d2h10 = 6.0 * s - 4.0
        d2h01 = -12.0 * s + 6.0
        d2h11 = 6.0 * s - 2.0
        return (d2h00 * p0 + d2h01 * p1) / (h * h) + (d2h10 * m0 + d2h11 * m1) / h
