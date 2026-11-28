"""Simulation control units shared by trajectory producers and control backends."""

from dataclasses import dataclass

import numpy as np

TORQUE_LIMIT = np.array([20., 20., 20., 8., 8., 8.])
TORQUE_RATE = np.array([500., 500., 500., 200., 200., 200.])
VELOCITY = np.full(6, 2.)
ACCELERATION = np.full(6, 10.)
CONTROL_PERIOD = .004


@dataclass(frozen=True)
class Reference:
    timestamp: float
    q_d: np.ndarray
    dq_d: np.ndarray
    ddq_d: np.ndarray
