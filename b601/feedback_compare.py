"""PID and Mamdani feedback used in the matched MuJoCo comparison."""

import numpy as np

from .adaptive import JOINT_INDEX, JointHac, validate_bank
from .hac import POSITION_DOMAIN, TORQUE_DOMAIN, VELOCITY_DOMAIN
from .interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE

CENTERS = np.linspace(-1., 1., 7)
STEP = CENTERS[1] - CENTERS[0]
ACTUATOR_STEP = TORQUE_RATE * CONTROL_PERIOD


def centroid(heights):
    """Integrate the max envelope of clipped symmetric triangular sets."""
    left, right = heights[..., :-1], heights[..., 1:]
    area_left = left * (1. - .5 * left)
    area_right = right * (1. - .5 * right)
    overlap_height = np.minimum(np.minimum(left, right), .5)
    overlap = overlap_height * (1. - overlap_height)
    area = area_left + area_right - overlap
    # Local first moments on [0,1] for the descending left and ascending right sets.
    moment = (left * (.5 - .5 * left + left**2 / 6.)
              + area_right - right * (.5 - .5 * right + right**2 / 6.) - .5 * overlap)
    return (area @ CENTERS[:-1] + STEP * np.sum(moment, axis=-1)) / np.sum(area, axis=-1)


class Mamdani:
    """Six rule tables with triangular membership, min implication and max aggregation."""

    def __init__(self, rules):
        bank = validate_bank(rules)
        if bank.shape != (1, 6, 7, 7):
            raise ValueError("Mamdani expects one 7 × 7 rule table per joint")
        self.ranks = bank[0] + 3

    def normalized(self, error, rate):
        x = 3. * (np.clip(error, -1., 1.) + 1.)
        y = 3. * (np.clip(rate, -1., 1.) + 1.)
        i = np.minimum(x.astype(int), 5)
        j = np.minimum(y.astype(int), 5)
        u, v = x - i, y - j
        heights = np.zeros((6, 7))
        for row, col, strength in ((i, j, np.minimum(1. - u, 1. - v)),
                                   (i + 1, j, np.minimum(u, 1. - v)),
                                   (i, j + 1, np.minimum(1. - u, v)),
                                   (i + 1, j + 1, np.minimum(u, v))):
            rank = self.ranks[JOINT_INDEX, row, col]
            heights[JOINT_INDEX, rank] = np.maximum(heights[JOINT_INDEX, rank], strength)
        return centroid(heights)

    def correction(self, error, rate, payload):
        return TORQUE_DOMAIN * self.normalized(error / POSITION_DOMAIN, rate / VELOCITY_DOMAIN)


class ZeroCorrection:
    @staticmethod
    def correction(error, rate, payload):
        return 0.


class PID:
    """Conventional parallel joint PID with conditional-integration anti-windup."""

    def __init__(self, name, parameters, one_kg_model=None):
        self.name = name
        normalized = np.asarray(parameters)
        if normalized.shape != (3, 6) or not (np.isfinite(normalized).all() and np.all(normalized > 0.)):
            raise ValueError("expected finite positive PID gains")
        self.kp = normalized[0] * TORQUE_DOMAIN / POSITION_DOMAIN
        self.ki = normalized[1] * TORQUE_DOMAIN / POSITION_DOMAIN
        self.kd = normalized[2] * TORQUE_DOMAIN / VELOCITY_DOMAIN
        self.integral_torque = np.zeros(6)
        self.previous = None
        self.dynamics = (None if one_kg_model is None
                         else JointHac(name, ZeroCorrection(), one_kg_model))
        self.observer = None if self.dynamics is None else self.dynamics.observer

    def torque(self, ref, q, dq, mass, bias):
        error = ref.q_d - q
        feedforward = 0. if self.dynamics is None else self.dynamics.torque(ref, q, dq, mass, bias)
        nonintegral = feedforward + self.kp * error + self.kd * (ref.dq_d - dq)
        previous = np.clip(bias, -TORQUE_LIMIT, TORQUE_LIMIT) if self.previous is None else self.previous
        low = np.maximum(-TORQUE_LIMIT, previous - ACTUATOR_STEP)
        high = np.minimum(TORQUE_LIMIT, previous + ACTUATOR_STEP)
        delta = CONTROL_PERIOD * self.ki * error
        test = nonintegral + np.clip(self.integral_torque + delta, -TORQUE_LIMIT, TORQUE_LIMIT)
        blocked = ((test > high) & (delta > 0.)) | ((test < low) & (delta < 0.))
        self.integral_torque = np.clip(self.integral_torque + np.where(blocked, 0., delta),
                                       -TORQUE_LIMIT, TORQUE_LIMIT)
        requested = nonintegral + self.integral_torque
        self.previous = np.clip(requested, low, high)
        return requested
