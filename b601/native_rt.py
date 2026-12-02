"""C++17 real-time HAC DE, payload observer, and actuation limiter wrapper."""

import ctypes
import hashlib
import json
from pathlib import Path

import numpy as np

from .adaptive import knots, validate_bank
from .hac import POSITION_DOMAIN, TORQUE_DOMAIN, VELOCITY_DOMAIN
from .model import ROOT

_ALPHA_RANGE = (0.15, 0.75)


def _joint_knots(alpha):
    alpha_arr = np.asarray(alpha, dtype=np.float64)
    if alpha_arr.shape != (6,) or not np.all((alpha_arr >= _ALPHA_RANGE[0]) & (alpha_arr <= _ALPHA_RANGE[1])):
        raise ValueError("expected six bounded hedge weights")
    very = alpha_arr * (2.0 - alpha_arr)
    ones = np.ones(6, dtype=np.float64)
    return np.column_stack((-ones, -very, -alpha_arr, np.zeros(6), alpha_arr, very, ones))

DEFAULT_LIBRARY = ROOT / "artifacts" / "libb601_hac_rt.so"
LOCKED_DE_PATH = ROOT / "artifacts" / "hac_optimize" / "locked.json"


class B601ObserverState(ctypes.Structure):
    _fields_ = [
        ("damping", ctypes.c_double * 6),
        ("prev_dq", ctypes.c_double * 6),
        ("prev_mass", ctypes.c_double * 36),
        ("prev_inc_mass", ctypes.c_double * 36),
        ("prev_forces", (ctypes.c_double * 6) * 2),
        ("applied", ctypes.c_double * 6),
        ("history", ((ctypes.c_double * 6) * 2) * 32),
        ("sums", (ctypes.c_double * 6) * 2),
        ("mass_kg", ctypes.c_double),
        ("raw_kg", ctypes.c_double),
        ("regressor_norm", ctypes.c_double),
        ("has_previous", ctypes.c_int),
        ("has_applied", ctypes.c_int),
        ("head", ctypes.c_int),
        ("count", ctypes.c_int),
        ("history_dt", ctypes.c_double * 32),
        ("total_dt", ctypes.c_double),
    ]


class NativeRtCore:
    """Thin ctypes binding to the compiled C++17 control kernels."""

    def __init__(self, library_path=DEFAULT_LIBRARY):
        resolved = Path(library_path).resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"native HAC library not found: {resolved}")
        self.library_path = resolved
        self.library = ctypes.CDLL(str(resolved))

        f64_1d = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        u8_1d = np.ctypeslib.ndpointer(dtype=np.uint8, flags="C_CONTIGUOUS")
        state_ptr = ctypes.POINTER(B601ObserverState)
        dbl_ptr = ctypes.POINTER(ctypes.c_double)

        self._hac_de_infer = self.library.b601_hac_de_infer
        self._hac_de_infer.argtypes = (f64_1d, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d)
        self._hac_de_infer.restype = None

        self._observer_reset = self.library.b601_observer_reset
        self._observer_reset.argtypes = (state_ptr, f64_1d)
        self._observer_reset.restype = None

        self._observer_record_applied = self.library.b601_observer_record_applied
        self._observer_record_applied.argtypes = (state_ptr, f64_1d)
        self._observer_record_applied.restype = None

        self._observer_update = self.library.b601_observer_update
        self._observer_update.argtypes = (state_ptr, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d, dbl_ptr, dbl_ptr)
        self._observer_update.restype = ctypes.c_double

        self._observer_update_dt = self.library.b601_observer_update_dt
        self._observer_update_dt.argtypes = (
            state_ptr, f64_1d, f64_1d, f64_1d, f64_1d, f64_1d,
            ctypes.c_double, ctypes.c_int, dbl_ptr, dbl_ptr,
        )
        self._observer_update_dt.restype = ctypes.c_double

        self._clamp_torque = self.library.b601_clamp_torque
        self._clamp_torque.argtypes = (
            f64_1d, f64_1d, f64_1d, f64_1d, ctypes.c_double, f64_1d, u8_1d, u8_1d,
        )
        self._clamp_torque.restype = ctypes.c_int

    def hac_de_infer(self, error, rate_error, e_knots, de_knots, surfaces,
                     pos_domain, vel_domain, torque_domain):
        out = np.empty(6, dtype=np.float64)
        self._hac_de_infer(
            np.ascontiguousarray(error, dtype=np.float64),
            np.ascontiguousarray(rate_error, dtype=np.float64),
            e_knots, de_knots, surfaces,
            pos_domain, vel_domain, torque_domain,
            out,
        )
        return out

    def clamp_torque(self, requested, previous, torque_limit, torque_rate, dt):
        out = np.empty(6, dtype=np.float64)
        tlim = np.empty(6, dtype=np.uint8)
        rlim = np.empty(6, dtype=np.uint8)
        rc = self._clamp_torque(
            np.ascontiguousarray(requested, dtype=np.float64),
            np.ascontiguousarray(previous, dtype=np.float64),
            np.ascontiguousarray(torque_limit, dtype=np.float64),
            np.ascontiguousarray(torque_rate, dtype=np.float64),
            float(dt),
            out,
            tlim,
            rlim,
        )
        if rc != 0:
            raise ValueError("non-finite torque clamp input")
        return out, tlim.astype(bool), rlim.astype(bool)


class NativePayloadObserver:
    """C++17 impulse-based payload observer matching PayloadObserver semantics."""

    def __init__(self, damping, core=None):
        self.core = NativeRtCore() if core is None else core
        self.damping = np.ascontiguousarray(damping, dtype=np.float64)
        if self.damping.shape != (6,):
            raise ValueError("expected 6-element damping vector")
        self._state = B601ObserverState()
        self.reset()

    def reset(self):
        self.core._observer_reset(ctypes.byref(self._state), self.damping)

    @property
    def mass_kg(self):
        return float(self._state.mass_kg)

    @property
    def raw_kg(self):
        return float(self._state.raw_kg)

    @property
    def regressor_norm(self):
        return float(self._state.regressor_norm)

    def record_applied(self, torque):
        arr = np.ascontiguousarray(torque, dtype=np.float64)
        if arr.shape != (6,):
            raise ValueError("expected 6-element applied torque")
        self.core._observer_record_applied(ctypes.byref(self._state), arr)

    def update(self, dq, mass, bias, increment_mass, increment_bias, *, dt=None, freeze=False):
        raw = ctypes.c_double()
        norm = ctypes.c_double()
        if dt is None and not freeze:
            return float(self.core._observer_update(
                ctypes.byref(self._state),
                np.ascontiguousarray(dq, dtype=np.float64),
                np.ascontiguousarray(mass, dtype=np.float64),
                np.ascontiguousarray(bias, dtype=np.float64),
                np.ascontiguousarray(increment_mass, dtype=np.float64),
                np.ascontiguousarray(increment_bias, dtype=np.float64),
                ctypes.byref(raw),
                ctypes.byref(norm),
            ))
        dt_val = 0.004 if dt is None else float(dt)
        return float(self.core._observer_update_dt(
            ctypes.byref(self._state),
            np.ascontiguousarray(dq, dtype=np.float64),
            np.ascontiguousarray(mass, dtype=np.float64),
            np.ascontiguousarray(bias, dtype=np.float64),
            np.ascontiguousarray(increment_mass, dtype=np.float64),
            np.ascontiguousarray(increment_bias, dtype=np.float64),
            dt_val,
            1 if freeze else 0,
            ctypes.byref(raw),
            ctypes.byref(norm),
        ))


class NativeRefinedHac:
    """C++17 real-time 6-joint HAC DE backend with optional Pinocchio/MuJoCo unit load."""

    def __init__(self, name, parameters, alpha_out, unit_dynamics=None, damping=None, core=None):
        self.name = name
        self.core = NativeRtCore() if core is None else core
        bank = validate_bank(parameters["rules"])
        if bank.shape != (1, 6, 7, 7):
            raise ValueError("expected six distinct joint surfaces")
        self.rules = bank[0]
        if len({table.tobytes() for table in self.rules}) != 6:
            raise ValueError("expected six distinct joint surfaces")
        self.e = np.ascontiguousarray(_joint_knots(parameters["alpha_e"]), dtype=np.float64)
        self.de = np.ascontiguousarray(_joint_knots(parameters["alpha_de"]), dtype=np.float64)
        self.surface = np.ascontiguousarray(knots(alpha_out, 7)[self.rules + 3], dtype=np.float64)
        self._pos_dom = np.ascontiguousarray(POSITION_DOMAIN, dtype=np.float64)
        self._vel_dom = np.ascontiguousarray(VELOCITY_DOMAIN, dtype=np.float64)
        self._tau_dom = np.ascontiguousarray(TORQUE_DOMAIN, dtype=np.float64)

        self.unit = unit_dynamics
        self.contact_freeze = False
        self.observer_dt_s = None
        if self.unit is None:
            self.observer = None
        else:
            if damping is None:
                damping = getattr(self.unit, "damping", np.zeros(6, dtype=np.float64))
            self.observer = NativePayloadObserver(damping, core=self.core)

    def set_contact_freeze(self, enabled: bool) -> None:
        self.contact_freeze = bool(enabled)

    def set_dt(self, dt_s: float | None) -> None:
        self.observer_dt_s = None if dt_s is None else float(dt_s)

    def correction(self, error, rate):
        return self.core.hac_de_infer(
            error, rate, self.e, self.de, self.surface,
            self._pos_dom, self._vel_dom, self._tau_dom,
        )

    def torque(self, ref, q, dq, mass, bias):
        feedforward = bias + mass @ ref.ddq_d
        if self.observer is not None:
            unit_mass, unit_bias = self.unit.terms(q, dq, ref.dq_d)
            increment_mass, increment_bias = unit_mass - mass, unit_bias - bias
            estimator_bias = bias - self.observer.damping * ref.dq_d
            estimated = self.observer.update(
                dq, mass, estimator_bias, increment_mass, increment_bias,
                dt=self.observer_dt_s, freeze=self.contact_freeze,
            )
            feedforward = feedforward + estimated * (increment_bias + increment_mass @ ref.ddq_d)
        return feedforward + self.correction(ref.q_d - q, ref.dq_d - dq)


def load_locked_hac_de(locked_path=LOCKED_DE_PATH, unit_dynamics=None, damping=None,
                       core=None, expected_sha256=None):
    """Load the locked DE HAC parameters without requiring MuJoCo."""
    path = Path(locked_path)
    raw_bytes = path.read_bytes()
    actual_sha = hashlib.sha256(raw_bytes).hexdigest()
    if expected_sha256 is not None and actual_sha != expected_sha256:
        raise ValueError(f"locked HAC SHA-256 mismatch: {actual_sha} != {expected_sha256}")
    locked = json.loads(raw_bytes.decode("utf-8"))
    return NativeRefinedHac(
        "hac_optimized_rt",
        locked["chosen"]["parameters"],
        locked["alpha_out"],
        unit_dynamics=unit_dynamics,
        damping=damping,
        core=core,
    ), actual_sha
