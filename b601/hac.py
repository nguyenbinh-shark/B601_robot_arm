"""Linguistic HAC with hedge-algebra quantification and bilinear inference."""

import ctypes
from pathlib import Path

import numpy as np

TERMS = ("MIN", "VN", "N", "W", "P", "VP", "MAX")
BASE_RULE_WORDS = (
    ("MIN", "MIN", "MIN", "MIN", "VN", "N", "W"),
    ("MIN", "MIN", "MIN", "VN", "N", "W", "P"),
    ("MIN", "MIN", "VN", "N", "W", "P", "VP"),
    ("MIN", "VN", "N", "W", "P", "VP", "MAX"),
    ("VN", "N", "W", "P", "VP", "MAX", "MAX"),
    ("N", "W", "P", "VP", "MAX", "MAX", "MAX"),
    ("W", "P", "VP", "MAX", "MAX", "MAX", "MAX"),
)
BASE_RULES = np.array([[TERMS.index(word) - 3 for word in row] for row in BASE_RULE_WORDS])
BASE_ALPHA = (.5, .5, .5)
POSITION_DOMAIN = np.array([.16, .16, .16, .16, .16, .16])
VELOCITY_DOMAIN = np.array([1.35, 1.6, 2.9, 4.9, 3.2, 4.5])
TORQUE_DOMAIN = np.array([12., 17., 12., 6.5, 4.5, 3.5])
ALPHA_MIN, ALPHA_MAX = .35, .65


def semantic_knots(alpha):
    """Signed SQM of (0, Vc-, c-, W, c+, Vc+, 1)."""
    if not ALPHA_MIN <= alpha <= ALPHA_MAX:
        raise ValueError("semantic alpha outside the fixed search interval")
    # fm(c±)=0.5, mu(L)=alpha, mu(V)=beta, omega(Vc±)=beta.
    beta = 1. - alpha
    very = alpha + alpha * beta
    return np.array([-1., -very, -alpha, 0., alpha, very, 1.])


def validate_rules(rules):
    table = np.asarray(rules)
    if table.shape != (7, 7) or not np.issubdtype(table.dtype, np.integer):
        raise ValueError("expected a 7 x 7 integer linguistic rule table")
    if (np.any(table < -3) or np.any(table > 3) or np.any(table != -table[::-1, ::-1])
            or table[0, 0] != -3 or table[6, 6] != 3 or table[3, 3] != 0
            or any(np.any((delta < 0) | (delta > 2)) for delta in
                   (np.diff(table, axis=0), np.diff(table, axis=1)))
            or np.any(table[4:, 3] < 1) or np.any(table[3, 4:] < 1)):
        raise ValueError("rules must respect symmetry, order, neutral and axis signs")
    return table.copy()


def rule_words(rules):
    return [[TERMS[value + 3] for value in row] for row in rules]


def _coordinates(samples, knots):
    x = np.clip(samples, knots[0], knots[-1])
    i = np.clip(np.searchsorted(knots, x, side="right") - 1, 0, len(knots) - 2)
    return i, (x - knots[i]) / (knots[i + 1] - knots[i])


class Hac:
    name = "hac"

    def __init__(self, rules=BASE_RULES, alpha=BASE_ALPHA, native=None):
        self.rules = validate_rules(rules)
        self.e_knots, self.de_knots, output_knots = map(semantic_knots, alpha)
        self.surface = np.ascontiguousarray(output_knots[self.rules + 3])
        self.native = native

    def infer(self, error, rate_error):
        """Infer signed normalized feedback for arbitrary broadcastable samples."""
        i, u = _coordinates(error, self.e_knots)
        j, v = _coordinates(rate_error, self.de_knots)
        lower = (1. - u) * self.surface[i, j] + u * self.surface[i + 1, j]
        upper = (1. - u) * self.surface[i, j + 1] + u * self.surface[i + 1, j + 1]
        return (1. - v) * lower + v * upper

    def correction(self, error, rate_error):
        normalized_e = error / POSITION_DOMAIN
        normalized_de = rate_error / VELOCITY_DOMAIN
        if self.native is None:
            output = self.infer(normalized_e, normalized_de)
        else:
            output = self.native.infer(normalized_e, normalized_de, self.e_knots, self.de_knots, self.surface)
        return TORQUE_DOMAIN * output

    def torque(self, ref, q, dq, mass, bias):
        correction = self.correction(ref.q_d - q, ref.dq_d - dq)
        return bias + mass @ ref.ddq_d + correction


class NativeHac:
    def __init__(self, path):
        self.library = ctypes.CDLL(str(Path(path).resolve()))
        self.evaluate = self.library.b601_hac_infer
        array = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        self.evaluate.argtypes = (ctypes.c_size_t, array, array, array, array, array, array)
        self.evaluate.restype = None

    def infer(self, x, y, e_knots, de_knots, surface):
        x, y = np.broadcast_arrays(x, y)
        result = np.empty(x.shape)
        self.evaluate(x.size, np.ascontiguousarray(x), np.ascontiguousarray(y),
                      e_knots, de_knots, surface, result)
        return result
