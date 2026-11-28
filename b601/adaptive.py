"""Per-joint hedge-algebra rule banks and causal payload compensation."""

from collections import deque

import numpy as np

from .hac import (ALPHA_MAX, ALPHA_MIN, POSITION_DOMAIN, TERMS, TORQUE_DOMAIN,
                  VELOCITY_DOMAIN, _coordinates, validate_rules)
from .interface import CONTROL_PERIOD, TORQUE_LIMIT
from .sim import MuJoCoDynamics

ANCHORS_KG = (0., 2.5, 5.)
SIZES = (7, 9, 11)
JOINT_INDEX = np.arange(6)
WINDOW_TICKS = 32
MINIMUM_TICKS = 4
MINIMUM_REGRESSOR = .025  # norm of per-kg torque divided by per-axis torque caps
ESTIMATE_TIME_CONSTANT = .032
ESTIMATE_RATE_KG_S = 80.


def labels(size):
    if size not in SIZES:
        raise ValueError("unsupported linguistic resolution")
    if size == 7:
        return TERMS
    far = ("VVN",) if size == 11 else ()
    return ("MIN", *far, "VN", "N", "LN", "W", "LP", "P", "VP",
            *(("VVP",) if far else ()), "MAX")


def knots(alpha, size):
    """Signed SQM with the same L and V weights at every resolution."""
    if not ALPHA_MIN <= alpha <= ALPHA_MAX or size not in SIZES:
        raise ValueError("invalid hedge algebra")
    beta = 1. - alpha
    very = alpha * (1. + beta)
    positive = [alpha, very, 1.]
    if size >= 9:
        positive.insert(0, alpha**2)  # omega(Lc)=alpha, toward W
    if size == 11:
        positive.insert(-1, very + alpha * beta**2)
    return np.array([-value for value in reversed(positive)] + [0.] + positive)


def validate_bank(rules):
    array = np.asarray(rules)
    if (array.ndim != 4 or array.shape[:2] not in ((1, 1), (1, 6), (3, 6))
            or array.shape[2] not in SIZES or array.shape[2] != array.shape[3]
            or not np.issubdtype(array.dtype, np.integer)):
        raise ValueError("expected shared, per-joint or payload-scheduled linguistic tables")
    size = array.shape[-1]
    middle = size // 2
    if size == 7:
        for table in array.reshape(-1, size, size):
            validate_rules(table)
    elif (np.any(np.abs(array) > middle)
          or np.any(array != -array[..., ::-1, ::-1])
          or np.any(array[..., -1, -1] != middle)
          or np.any(array[..., middle, middle] != 0)
          or np.any(array[..., middle + 1:, middle] < 1)
          or np.any(array[..., middle, middle + 1:] < 1)
          or any(np.any((diff < 0) | (diff > 3))
                 for diff in (np.diff(array, axis=-2), np.diff(array, axis=-1)))):
        raise ValueError("invalid symmetry, order, axis signs or neighboring ranks")
    return array.copy()


class RuleBank:
    def __init__(self, rules, alpha):
        self.rules = validate_bank(rules)
        self.alpha = tuple(alpha)
        size = self.rules.shape[-1]
        self.e, self.de, output = (knots(value, size) for value in self.alpha)
        surfaces = output[self.rules + size // 2]
        self.surfaces = np.broadcast_to(surfaces, (surfaces.shape[0], 6, size, size))

    def normalized(self, e, de, payload_kg=0.):
        i, u = _coordinates(e, self.e)
        j, v = _coordinates(de, self.de)
        surfaces = self.surfaces
        if len(surfaces) > 1:
            position = float(np.clip(payload_kg, *ANCHORS_KG[::2])) / ANCHORS_KG[1]
            low = min(int(position), len(ANCHORS_KG) - 2)
            fraction = position - low
            surfaces = surfaces[low:low + 2]
        lower = (1. - u) * surfaces[:, JOINT_INDEX, i, j] + u * surfaces[:, JOINT_INDEX, i + 1, j]
        upper = (1. - u) * surfaces[:, JOINT_INDEX, i, j + 1] + u * surfaces[:, JOINT_INDEX, i + 1, j + 1]
        values = (1. - v) * lower + v * upper
        if len(values) == 1:
            return values[0]
        return values[0] + fraction * (values[1] - values[0])

    def correction(self, e, de, payload_kg):
        return TORQUE_DOMAIN * self.normalized(e / POSITION_DOMAIN, de / VELOCITY_DOMAIN, payload_kg)


class PayloadObserver:
    """Fit actuator impulse minus nominal impulse against a unit-load model."""

    def __init__(self, damping):
        self.damping = damping
        self.history = deque()
        self.sums = np.zeros((2, 6))
        self.previous = None
        self.applied = None
        self.mass_kg = 0.
        self.raw_kg = np.nan
        self.regressor_norm = 0.

    def record_applied(self, torque):
        # Mean actuator effort during the most recent completed control interval.
        self.applied = np.asarray(torque).copy()

    def update(self, dq, mass, bias, increment_mass, increment_bias):
        matrices = np.stack((mass, increment_mass))
        forces = np.stack((bias + self.damping * dq, increment_bias))
        previous = self.previous
        self.previous = (dq.copy(), matrices, forces)
        if previous is None or self.applied is None:
            return self.mass_kg

        old_dq, old_matrices, old_forces = previous
        impulses = (.5 * (old_matrices + matrices) @ (dq - old_dq)
                    + .5 * CONTROL_PERIOD * (old_forces + forces))
        sample = np.stack((CONTROL_PERIOD * self.applied - impulses[0], impulses[1]))
        self.applied = None
        self.history.append(sample)
        self.sums += sample
        if len(self.history) > WINDOW_TICKS:
            self.sums -= self.history.popleft()
        residual, feature = self.sums / (TORQUE_LIMIT * len(self.history) * CONTROL_PERIOD)
        self.regressor_norm = np.linalg.norm(feature)
        if len(self.history) >= MINIMUM_TICKS and self.regressor_norm >= MINIMUM_REGRESSOR:
            self.raw_kg = float(feature @ residual / (feature @ feature))
            target = np.clip(self.raw_kg, *ANCHORS_KG[::2])
            gain = -np.expm1(-CONTROL_PERIOD / ESTIMATE_TIME_CONSTANT)
            max_delta = CONTROL_PERIOD * ESTIMATE_RATE_KG_S
            self.mass_kg += float(np.clip(gain * (target - self.mass_kg), -max_delta, max_delta))
        else:
            self.raw_kg = np.nan
        return self.mass_kg


class JointHac:
    """Shared arm-loop backend with optional observed-load feedforward."""

    def __init__(self, name, bank, one_kg_model=None):
        self.name, self.bank = name, bank
        self.unit = None if one_kg_model is None else MuJoCoDynamics(one_kg_model)
        self.observer = None if self.unit is None else PayloadObserver(one_kg_model.dof_damping)

    def torque(self, ref, q, dq, mass, bias):
        estimated = 0.
        feedforward = bias + mass @ ref.ddq_d
        if self.observer is not None:
            unit_mass, unit_bias = self.unit.terms(q, dq, ref.dq_d)
            increment_mass, increment_bias = unit_mass - mass, unit_bias - bias
            estimator_bias = bias - self.observer.damping * ref.dq_d
            estimated = self.observer.update(dq, mass, estimator_bias, increment_mass, increment_bias)
            feedforward += estimated * (increment_bias + increment_mass @ ref.ddq_d)
        return feedforward + self.bank.correction(ref.q_d - q, ref.dq_d - dq, estimated)
