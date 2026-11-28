"""Shared timestamped arm interface, actuation limiting and MuJoCo adapter."""

from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol

import numpy as np
from .interface import ACCELERATION, CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE, VELOCITY, Reference

WATCHDOG = .08
STATE_TIMEOUT = .012
RESUME_POSITION_RAD = .025
RESUME_VELOCITY_RAD_S = .25


class Status(StrEnum):
    TRACKING = "tracking"
    STALE = "stale"
    INVALID = "invalid_reference"
    STATE_FAULT = "state_fault"
    BACKEND_FAULT = "backend_fault"


@dataclass(frozen=True)
class Feedback:
    timestamp: float
    backend: str
    status: Status
    q: np.ndarray
    dq: np.ndarray
    error: np.ndarray
    reference: Reference
    requested_torque: np.ndarray
    torque: np.ndarray
    torque_limited: np.ndarray
    rate_limited: np.ndarray


class Backend(Protocol):
    name: str

    def torque(self, ref: Reference, q: np.ndarray, dq: np.ndarray,
               mass: np.ndarray, bias: np.ndarray) -> np.ndarray: ...


class NominalDynamics(Protocol):
    def terms(self, q: np.ndarray, dq: np.ndarray,
              desired_dq: np.ndarray) -> tuple[np.ndarray, np.ndarray]: ...


class StateSampleError(ValueError):
    """Measured state cannot be used for control."""


class DynamicsError(ValueError):
    """The nominal model cannot provide finite terms for this state."""


class PositionServo:
    name = "position"

    def __init__(self, kp_scale=1., kd_scale=1.):
        self.kp = kp_scale * np.array([55., 60., 45., 24., 18., 16.])
        self.kd = kd_scale * np.array([6., 7., 5., 2.5, 1.6, 1.2])

    def torque(self, ref, q, dq, mass, bias):
        return bias + self.kp * (ref.q_d - q) + self.kd * (ref.dq_d - dq)


class TorquePD:
    name = "pd"

    def __init__(self, kp, kd):
        self.kp, self.kd = np.asarray(kp), np.asarray(kd)

    def torque(self, ref, q, dq, mass, bias):
        return bias + mass @ ref.ddq_d + self.kp * (ref.q_d - q) + self.kd * (ref.dq_d - dq)


class CommandGuard:
    def __init__(self, bounds):
        self.low, self.high = bounds.T
        self.command = None
        self.hold = None

    def select(self, now, q, packet):
        if packet is not None:
            clean, check = self.validate(now, q, packet)
            if clean is not None:
                self.command = clean
                self.hold = None
                return self.command, check
        elif self.hold is None and self.command and now - self.command.timestamp <= WATCHDOG + 1e-9:
            return self.command, Status.TRACKING
        else:
            check = Status.STALE
        return self.hold_at(now, q), check

    def hold_at(self, now, q):
        if self.hold is None:
            self.hold = Reference(now, np.clip(q, self.low, self.high), np.zeros(6), np.zeros(6))
        return self.hold

    def validate(self, now, measured_q, packet):
        if not isinstance(packet, Reference):
            return None, Status.INVALID
        try:
            timestamp = float(packet.timestamp)
            q, dq, ddq = (np.asarray(value, dtype=float) for value in (packet.q_d, packet.dq_d, packet.ddq_d))
        except (ValueError, TypeError, OverflowError):
            return None, Status.INVALID
        if not np.isfinite(timestamp) or timestamp > now + 1e-9:
            return None, Status.INVALID
        if now - timestamp > WATCHDOG + 1e-9:
            return None, Status.STALE
        if self.command and timestamp <= self.command.timestamp:
            return None, Status.INVALID
        if any(value.shape != (6,) or not np.isfinite(value).all() for value in (q, dq, ddq)):
            return None, Status.INVALID
        if (np.any(q < self.low) or np.any(q > self.high) or np.any(np.abs(dq) > VELOCITY)
                or np.any(np.abs(ddq) > ACCELERATION)):
            return None, Status.INVALID
        if self.command is not None and self.hold is None:
            dt = timestamp - self.command.timestamp
            if (np.any(np.abs(q - self.command.q_d) > VELOCITY * dt + 1e-8)
                    or np.any(np.abs(dq - self.command.dq_d) > ACCELERATION * dt + 1e-8)):
                return None, Status.INVALID
        else:
            anchor = measured_q if self.hold is None else self.hold.q_d
            if (np.any(np.abs(q - anchor) > RESUME_POSITION_RAD)
                    or np.any(np.abs(dq) > RESUME_VELOCITY_RAD_S)):
                return None, Status.INVALID
        return Reference(timestamp, q.copy(), dq.copy(), ddq.copy()), Status.TRACKING


class ArmLoop:
    def __init__(self, bounds, dynamics: NominalDynamics, backend: Backend):
        self.dynamics = dynamics
        self.backend = backend
        self.guard = CommandGuard(bounds)
        self.previous_torque = None
        self.last_tick = None
        self.last_sample = None

    def update(self, now, q, dq, packet=None, *, state_timestamp=None):
        try:
            now = float(now)
            stamp = now if state_timestamp is None else float(state_timestamp)
        except (ValueError, TypeError, OverflowError) as exc:
            raise StateSampleError("invalid sample timestamp") from exc
        if not np.isfinite(now) or (self.last_tick is not None and now <= self.last_tick):
            raise StateSampleError("control clock must be finite and strictly increasing")
        if (not np.isfinite(stamp) or stamp > now + 1e-9 or now - stamp > STATE_TIMEOUT + 1e-9
                or (self.last_sample is not None and stamp <= self.last_sample)):
            raise StateSampleError("measured timestamp is future, old or replayed")
        try:
            q, dq = np.asarray(q, dtype=float), np.asarray(dq, dtype=float)
        except (ValueError, TypeError, OverflowError) as exc:
            raise StateSampleError("invalid measured state") from exc
        dt = CONTROL_PERIOD if self.last_tick is None else min(CONTROL_PERIOD, now - self.last_tick)
        if (q.shape != (6,) or dq.shape != (6,) or not np.isfinite(q).all()
                or not np.isfinite(dq).all()):
            raise StateSampleError("invalid measured state")
        self.last_tick, self.last_sample = now, stamp
        if (np.any(q < self.guard.low - .005) or np.any(q > self.guard.high + .005)
                or np.any(np.abs(dq) > VELOCITY)):
            ref, status = self.guard.hold_at(now, q), Status.STATE_FAULT
        else:
            ref, status = self.guard.select(now, q, packet)
        mass, bias = self.dynamics.terms(q, dq, ref.dq_d)
        if mass.shape != (6, 6) or bias.shape != (6,) or not np.isfinite(mass).all() or not np.isfinite(bias).all():
            raise DynamicsError("invalid mass matrix or bias")
        requested = np.asarray(self.backend.torque(ref, q, dq, mass, bias))
        if requested.shape != (6,) or not np.isfinite(requested).all():
            requested, status = bias - 2. * dq, Status.BACKEND_FAULT
        limited = np.clip(requested, -TORQUE_LIMIT, TORQUE_LIMIT)
        previous = self.previous_torque
        if previous is None:
            previous = np.clip(bias, -TORQUE_LIMIT, TORQUE_LIMIT)
        torque = np.clip(limited, previous - TORQUE_RATE * dt, previous + TORQUE_RATE * dt)
        self.previous_torque = torque.copy()
        snapshot = Reference(ref.timestamp, ref.q_d.copy(), ref.dq_d.copy(), ref.ddq_d.copy())
        return Feedback(now, self.backend.name, status, q.copy(), dq.copy(),
                        ref.q_d - q, snapshot, requested, torque, requested != limited, torque != limited)
