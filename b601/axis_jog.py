"""Bounded CSP/HAC DE step and continuous position holding for B601-RS joints."""

from dataclasses import dataclass, replace
from enum import StrEnum
import math
import struct
from threading import Event
import time
from typing import Callable

import numpy as np

from .can_transport import CanFrame, SocketCanBus
from .hw_config import (
    GRIPPER_PEAK_TORQUE_NM,
    PEAK_TORQUE_NM,
    BringupProfile,
    HardwareConfig,
    JointHardwareConfig,
    TorqueBudget,
    budget_gripper_cap,
    budget_torque_limits,
    profile_limits,
)
from .interface import CONTROL_PERIOD, Reference, VELOCITY
from .model import HOME
from .native_rt import load_locked_hac_de
from .robstride_can import (
    MOTOR_LIMITS,
    CommType,
    MotorFeedback,
    MotorMode,
    decode_extended_id,
    decode_feedback,
    encode_enable,
    encode_extended_id,
    encode_mit_command,
    encode_param_read,
    encode_stop,
    motor_to_urdf,
)
from .runtime import STATE_TIMEOUT, ArmLoop, Status

MIN_STEP_DEG = 0.1
MAX_STEP_DEG = 15.0
HOLD_STEP_MAX_DEG = 45.0
MIN_STEP_RAD = math.radians(MIN_STEP_DEG)
MAX_STEP_RAD = math.radians(MAX_STEP_DEG)
STEP_RAD = math.radians(1.0)
POSITION_MARGIN_RAD = math.radians(0.3)
SPEED_LIMIT_RAD_S = 0.10
MOTION_TIMEOUT_S = 1.5
POLL_INTERVAL_S = 0.02
REPLY_TIMEOUT_S = 0.045
WATCHDOG_UNITS = 4000  # RobStride: 20,000 units per second.
HAC_RAMP_S = 0.65

HOLD_SPEED_LIMIT_RAD_S = 0.35
HOLD_RAMP_SPEED_RAD_S = 0.25
HOLD_RAMP_ACC_RAD_S2 = 4.0
HOLD_CSP_INTERVAL_S = 0.010
HOLD_CSP_RAMP_ACC_RAD_S2 = 1.2
HOLD_HAC_RAMP_ACC_RAD_S2 = 1.2
HOLD_REST_MARGIN_RAD = 0.08
HOLD_MAX_SPEED_FAULT_RAD_S = 1.50
HOLD_FAULT_DEBOUNCE_SAMPLES = 3
HOLD_HAC_DRIVE_KD = (5.0, 7.0, 6.0, 1.8, 1.2, 0.8)
HOLD_HAC_CORR_SCALE = 0.38
HOLD_HAC_CORR_SCALES = (0.38, 0.38, 0.30, 0.25, 0.35, 0.25)
HOLD_HAC_DQ_LPF_TAU_S = 0.012
HOLD_HAC_TORQUE_RATE_NM_S = (180.0, 180.0, 180.0, 90.0, 90.0, 90.0)
HOLD_HAC_TX_GAP_S = 0.00015
HOLD_HAC_RX_TIMEOUT_S = 0.015
HOLD_CAN_MISS_WARN_SAMPLES = 5
HOLD_GRIPPER_SPEED_LIMIT_RAD_S = 0.8
HOLD_GRIPPER_RAMP_SPEED_RAD_S = 0.8

MODE = 0x7005
TORQUE_LIMIT = 0x700B
TARGET = 0x7016
SPEED_LIMIT = 0x7017
CURRENT_LIMIT = 0x7018
POSITION = 0x7019
VOLTAGE = 0x701C
WATCHDOG = 0x7028

# RobStride datasheet envelopes: (rated_torque_nm, rated_cur_a, peak_torque_nm, max_cur_a)
MOTOR_CURRENT_SPEC = {
    "RS06": (11.0, 14.3, 36.0, 50.0),
    "RS00": (5.0, 4.7, 14.0, 15.5),
}


def torque_to_current_limit_a(motor_type: str, torque_nm: float) -> float:
    """Convert target torque cap (N·m) to RobStride 0x7018 limit_cur (A)."""
    rated_tau, rated_cur, peak_tau, max_cur = MOTOR_CURRENT_SPEC[motor_type]
    tau = max(0.0, float(torque_nm))
    if tau <= rated_tau:
        raw = tau * (rated_cur / rated_tau)
    else:
        frac = min(1.0, (tau - rated_tau) / max(peak_tau - rated_tau, 1e-6))
        raw = rated_cur + frac * (max_cur - rated_cur)
    return round(min(max(raw, 0.5), max_cur), 2)


class JogLockout(RuntimeError):
    """A stop or restoration could not be confirmed on the drive."""


class _CanTimeoutError(RuntimeError):
    """No reply was received from the drive within the CAN timeout window."""


class _DriveResetError(RuntimeError):
    """Drive reported RESET/unexpected mode instead of RUN."""


class JogController(StrEnum):
    CSP = "csp"
    HAC_DE = "hac_de"


class HacAxisStep:
    """Apply nominal six-joint HAC DE with the other axes held by the fixture."""

    def __init__(self, loop: ArmLoop, pose: np.ndarray, cfg: HardwareConfig, axis: int):
        if any(not joint.verified for joint in cfg.joints):
            raise PermissionError("HAC DE cần dấu và zero đã xác minh của cả sáu khớp")
        self.loop, self.axis, self.joint = loop, axis, cfg.joints[axis]
        self.q = np.array(pose, dtype=np.float64, copy=True)
        self.dq = np.zeros(6)
        self.path = None
        self.previous_torque = 0.0
        self.torque_rate = profile_limits(BringupProfile.BENCH_SINGLE_AXIS).torque_rate_nm_s[axis]

    def prepare(self, initial: float, target: float, cap: float, duration: float = HAC_RAMP_S) -> None:
        from .trajectory import JointPath

        self.q[self.axis] = self.joint.sign * (initial - self.joint.zero_offset_rad)
        end = self.q.copy()
        end[self.axis] = self.joint.sign * (target - self.joint.zero_offset_rad)
        limits = self.loop.guard
        if (not np.isfinite(self.q).all() or np.any(self.q < limits.low) or np.any(self.q > limits.high)
                or np.any(end < limits.low) or np.any(end > limits.high)):
            raise RuntimeError("Tư thế encoder nằm ngoài miền mô hình HAC DE")
        mass, bias = self.loop.dynamics.terms(self.q, self.dq, self.dq)
        if not np.isfinite(mass).all() or not np.isfinite(bias).all() or abs(bias[self.axis]) >= cap:
            raise RuntimeError("Mô-men bù trọng lực vượt giới hạn lượt nhích HAC DE")
        self.path = JointPath((self.q, end), (duration,))

    def torque(self, elapsed: float, now: float, stamp: float, feedback: MotorFeedback, cap: float) -> float:
        if self.path is None:
            raise RuntimeError("Chưa khởi tạo tham chiếu cho HAC DE")
        self.q[self.axis], self.dq[self.axis], _ = motor_to_urdf(
            feedback.q_motor_rad, feedback.dq_motor_rad_s, feedback.torque_motor_nm, self.joint,
        )
        ref = replace(self.path.at(elapsed), timestamp=now)
        dt = CONTROL_PERIOD if self.loop.last_tick is None else min(CONTROL_PERIOD, now - self.loop.last_tick)
        result = self.loop.update(now, self.q, self.dq, ref, state_timestamp=stamp)
        if result.status != Status.TRACKING:
            raise RuntimeError(f"HAC DE dừng do {result.status.value}")
        effort = float(np.clip(result.requested_torque[self.axis], -cap, cap))
        delta = self.torque_rate * dt
        effort = min(max(effort, self.previous_torque - delta), self.previous_torque + delta)
        self.previous_torque = effort
        return self.joint.sign * effort


class _AxisCanChannel:
    """Shared RobStride extended-ID CAN parameter/feedback operations per joint."""

    def __init__(self, bus: SocketCanBus, cfg: HardwareConfig, limits,
                 on_unmatched: Callable[[CanFrame], None] | None = None):
        self.bus = bus
        self.cfg = cfg
        self.limits = limits
        self._on_unmatched = on_unmatched

    def _exchange_for(self, joint: JointHardwareConfig, command, response: CommType, *,
                      index: int | None = None, timeout: float = REPLY_TIMEOUT_S) -> tuple[CanFrame, int]:
        arb_id, payload = command
        kind, _, destination = decode_extended_id(arb_id)
        if destination != joint.can_id or kind not in (
            CommType.PARAM_READ, CommType.PARAM_WRITE, CommType.ENABLE, CommType.STOP, CommType.MIT_CONTROL,
        ):
            raise ValueError("Khung CAN nằm ngoài trục được chọn")
        self.bus.send(CanFrame(time.monotonic(), arb_id, payload))
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            frame = self._bus_recv(remaining)
            if frame is None:
                break
            if frame.is_error:
                raise RuntimeError(f"Lỗi CAN 0x{frame.arbitration_id:x}")
            if not frame.is_extended or len(frame.data) != 8:
                continue
            kind, source, host = decode_extended_id(frame.arbitration_id)
            if kind != response or source & 0xFF != joint.can_id or host != self.cfg.host_id:
                if self._on_unmatched is not None:
                    self._on_unmatched(frame)
                continue
            if index is not None and struct.unpack_from("<H", frame.data)[0] != index:
                if self._on_unmatched is not None:
                    self._on_unmatched(frame)
                continue
            return frame, source
        raise _CanTimeoutError(f"CAN ID {joint.can_id} không trả lời")

    def _bus_recv(self, timeout: float) -> CanFrame | None:
        return self.bus.recv(timeout=timeout)

    def _read_for(self, joint: JointHardwareConfig, index: int, fmt: str = "<f") -> int | float:
        command = encode_param_read(joint.can_id, index, self.cfg.host_id)
        frame, source = self._exchange_for(joint, command, CommType.PARAM_READ, index=index)
        value = struct.unpack_from(fmt, frame.data, 4)[0]
        if source >> 8 or not math.isfinite(value):
            raise RuntimeError(f"Không đọc được tham số 0x{index:04x}")
        return value

    def _feedback_for(self, joint: JointHardwareConfig, command, expected: MotorMode, *,
                      cleanup: bool = False, timeout: float = REPLY_TIMEOUT_S) -> MotorFeedback:
        frame, _ = self._exchange_for(joint, command, CommType.FEEDBACK, timeout=timeout)
        status = decode_feedback(frame.arbitration_id, frame.data, joint.motor_type, frame.timestamp)
        if status.mode != expected:
            raise _DriveResetError(f"Drive báo {status.mode.name}, cần {expected.name}")
        if not cleanup and (status.faults or status.temp_c >= self.limits.max_temp_c):
            raise RuntimeError(f"Drive báo lỗi hoặc quá nhiệt ({status.temp_c:.1f} °C, {status.faults})")
        return status

    def _write_raw_for(self, joint: JointHardwareConfig, index: int, fmt: str, value: int | float,
                       *, timeout: float = REPLY_TIMEOUT_S) -> MotorFeedback:
        payload = bytearray(8)
        struct.pack_into("<H", payload, 0, index)
        struct.pack_into(fmt, payload, 4, value)
        arb_id = encode_extended_id(CommType.PARAM_WRITE, self.cfg.host_id, joint.can_id)
        frame, _ = self._exchange_for(joint, (arb_id, bytes(payload)), CommType.FEEDBACK, timeout=timeout)
        return decode_feedback(frame.arbitration_id, frame.data, joint.motor_type, frame.timestamp)

    def _write_for(self, joint: JointHardwareConfig, index: int, fmt: str, value: int | float,
                   expected: MotorMode, *, cleanup: bool = False) -> MotorFeedback:
        payload = bytearray(8)
        struct.pack_into("<H", payload, 0, index)
        struct.pack_into(fmt, payload, 4, value)
        arb_id = encode_extended_id(CommType.PARAM_WRITE, self.cfg.host_id, joint.can_id)
        return self._feedback_for(joint, (arb_id, bytes(payload)), expected, cleanup=cleanup)

    def _verify_parameter_for(self, joint: JointHardwareConfig, index: int, fmt: str,
                              expected: int | float, tolerance: float = 1e-5) -> None:
        if not math.isclose(self._read_for(joint, index, fmt), expected, rel_tol=0, abs_tol=tolerance):
            raise RuntimeError(f"Drive không xác nhận tham số 0x{index:04x}")

    def _stop_and_restore_for(self, joint: JointHardwareConfig,
                              changed: list[tuple[int, str, int | float]],
                              enable_attempted: bool) -> None:
        if enable_attempted:
            for attempt in range(2):
                try:
                    self._feedback_for(joint, encode_stop(joint.can_id, self.cfg.host_id),
                                       MotorMode.RESET, cleanup=True)
                    break
                except (OSError, RuntimeError, ValueError) as exc:
                    if attempt == 1:
                        raise JogLockout("Chưa xác nhận STOP. Dùng E-stop tại chỗ") from exc
        errors = []
        for index, fmt, original in reversed(changed):
            try:
                self._write_for(joint, index, fmt, original, MotorMode.RESET, cleanup=True)
                self._verify_parameter_for(
                    joint, index, fmt, original, tolerance=1e-3 if index == CURRENT_LIMIT else 1e-5,
                )
            except (OSError, RuntimeError, ValueError):
                errors.append(f"0x{index:04x}")
        if errors:
            raise JogLockout(f"Chưa xác nhận khôi phục tham số {', '.join(errors)}")


class AxisJog(_AxisCanChannel):
    """Own reply matching and temporary settings for one axis transaction."""

    def __init__(self, bus: SocketCanBus, cfg: HardwareConfig, axis: int, cancel: Event):
        super().__init__(bus, cfg, profile_limits(BringupProfile.BENCH_SINGLE_AXIS))
        self.axis = axis
        self.joint = cfg.joints[axis]
        self.cancel = cancel
        self.changed: list[tuple[int, str, int | float]] = []
        self.enable_attempted = False

    def _exchange(self, command, response: CommType, *, index: int | None = None,
                  timeout: float = REPLY_TIMEOUT_S) -> tuple[CanFrame, int]:
        return self._exchange_for(self.joint, command, response, index=index, timeout=timeout)

    def _read(self, index: int, fmt: str = "<f") -> int | float:
        return self._read_for(self.joint, index, fmt)

    def _feedback(self, command, expected: MotorMode, *, cleanup: bool = False,
                  timeout: float = REPLY_TIMEOUT_S) -> MotorFeedback:
        return self._feedback_for(self.joint, command, expected, cleanup=cleanup, timeout=timeout)

    def _write(self, index: int, fmt: str, value: int | float, expected: MotorMode,
               *, cleanup: bool = False) -> MotorFeedback:
        return self._write_for(self.joint, index, fmt, value, expected, cleanup=cleanup)

    def _check_cancelled(self) -> None:
        if self.cancel.is_set():
            raise InterruptedError("Đã yêu cầu dừng nhích")

    def _verify_parameter(self, index: int, fmt: str, expected: int | float, tolerance: float = 1e-5) -> None:
        self._verify_parameter_for(self.joint, index, fmt, expected, tolerance=tolerance)

    def _restore(self) -> None:
        self._stop_and_restore_for(self.joint, self.changed, self.enable_attempted)

    def run(self, direction: int, on_feedback: Callable[[MotorFeedback], None], *,
            hac: HacAxisStep | None = None, step_rad: float = STEP_RAD) -> float:
        """Command a bounded single-axis step from a calibrated encoder sample, then disarm."""
        if not self.joint.verified or direction not in (-1, 1):
            raise PermissionError("Cần xác minh dấu và zero của trục trước khi nhích")
        if not math.isfinite(step_rad) or not (MIN_STEP_RAD - 1e-9 <= step_rad <= MAX_STEP_RAD + 1e-9):
            raise ValueError(f"Bước nhích phải nằm trong {MIN_STEP_DEG}–{MAX_STEP_DEG}°")
        self._check_cancelled()
        voltage = self._read(VOLTAGE)
        if not self.limits.min_bus_voltage_v <= voltage <= self.limits.max_bus_voltage_v:
            raise RuntimeError(f"Nguồn tại drive {voltage:.1f} V nằm ngoài miền thử")
        initial = float(self._read(POSITION))
        start = self.joint.sign * (initial - self.joint.zero_offset_rad)
        target_urdf = start + direction * step_rad
        low = self.joint.lower_rad + POSITION_MARGIN_RAD
        high = self.joint.upper_rad - POSITION_MARGIN_RAD
        target = initial + self.joint.sign * direction * step_rad
        position_limit = MOTOR_LIMITS[self.joint.motor_type]["q"]
        if not (low <= min(start, target_urdf) <= max(start, target_urdf) <= high
                and max(abs(initial), abs(target)) < position_limit):
            raise RuntimeError("Vị trí hoặc bước nhích nằm sát giới hạn khớp")

        old_torque = self._read(TORQUE_LIMIT)
        old_speed = self._read(SPEED_LIMIT) if hac is None else None
        old_watchdog = self._read(WATCHDOG, "<I")
        old_mode = self._read(MODE, "<B")
        if old_torque <= 0 or (old_speed is not None and old_speed <= 0) or old_mode not in (0, 5):
            raise RuntimeError("Cấu hình drive hiện tại không phù hợp cho lượt nhích")
        torque = min(old_torque, self.limits.torque_limit_nm[self.axis])
        speed = SPEED_LIMIT_RAD_S if old_speed is None else min(old_speed, SPEED_LIMIT_RAD_S)
        watchdog = min(old_watchdog, WATCHDOG_UNITS) if old_watchdog else WATCHDOG_UNITS
        if watchdog < 2000:
            raise RuntimeError("Watchdog hiện tại ngắn hơn nhịp giao tiếp của chế độ nhích")
        hac_ramp = max(HAC_RAMP_S, step_rad / 0.08)
        if hac is not None:
            hac.prepare(initial, target, torque, duration=hac_ramp)

        self._check_cancelled()
        reset = self._write(TORQUE_LIMIT, "<f", old_torque, MotorMode.RESET)
        if abs(reset.q_motor_rad - initial) > 0.01 or abs(reset.dq_motor_rad_s) > 0.12:
            raise RuntimeError("Drive chưa đứng yên tại góc đo ban đầu")
        settings = (
            (WATCHDOG, "<I", old_watchdog, watchdog),
            (TORQUE_LIMIT, "<f", old_torque, torque),
            (MODE, "<B", old_mode, 5 if hac is None else 0),
        )
        if old_speed is not None:
            settings += ((SPEED_LIMIT, "<f", old_speed, speed),)
        try:
            for index, fmt, original, value in settings:
                self._check_cancelled()
                if original != value:
                    self.changed.append((index, fmt, original))
                    self._write(index, fmt, value, MotorMode.RESET)
                self._verify_parameter(index, fmt, value)
            if hac is None:
                self._write(TARGET, "<f", initial, MotorMode.RESET)
                self._verify_parameter(TARGET, "<f", initial, tolerance=0.003)
            else:
                self.enable_attempted = True
                self._feedback(self._mit_torque(0.0), MotorMode.RESET)
            self._check_cancelled()
            self.enable_attempted = True
            enabled = self._feedback(encode_enable(self.joint.can_id, self.cfg.host_id), MotorMode.RUN)
            stamp = time.monotonic()
            if abs(enabled.q_motor_rad - initial) > 0.008 or abs(enabled.dq_motor_rad_s) > 0.15:
                raise RuntimeError("Phát hiện lệch vị trí lúc Enable")
            for index, fmt, _original, value in settings:
                self._verify_parameter(index, fmt, value)
            if hac is not None:
                timeout = max(MOTION_TIMEOUT_S, hac_ramp + 1.0)
                return self._move_hac(hac, initial, target, torque, enabled, stamp, on_feedback,
                                      ramp_s=hac_ramp, timeout=timeout)
            self._verify_parameter(TARGET, "<f", initial, tolerance=0.003)
            timeout = max(MOTION_TIMEOUT_S, step_rad / (0.7 * speed) + 1.2)
            return self._move_csp(initial, target, speed, torque, on_feedback, timeout=timeout)
        finally:
            self._restore()

    def _mit_torque(self, effort: float) -> tuple[int, bytes]:
        return encode_mit_command(self.joint.can_id, self.joint.motor_type, effort, kp=0.0, kd=0.0)

    def _check_motion(self, initial: float, target: float, cap: float, sample: MotorFeedback) -> None:
        q = self.joint.sign * (sample.q_motor_rad - self.joint.zero_offset_rad)
        lower, upper = sorted((initial, target))
        if (not lower - POSITION_MARGIN_RAD <= sample.q_motor_rad <= upper + POSITION_MARGIN_RAD
                or not self.joint.lower_rad <= q <= self.joint.upper_rad
                or abs(sample.dq_motor_rad_s) > 0.25
                or abs(sample.torque_motor_nm) > min(self.limits.torque_limit_nm[self.axis], cap * 1.1)):
            raise RuntimeError("Phản hồi vượt giới hạn nhích")

    def _move_csp(self, initial: float, target: float, speed: float, torque: float,
                  on_feedback: Callable[[MotorFeedback], None], *, timeout: float = MOTION_TIMEOUT_S) -> float:
        start_time = time.monotonic()
        raw_direction = math.copysign(1.0, target - initial)
        while (elapsed := time.monotonic() - start_time) < timeout:
            self._check_cancelled()
            reference = initial + raw_direction * min(abs(target - initial), 0.7 * speed * elapsed)
            sample = self._write(TARGET, "<f", reference, MotorMode.RUN)
            self._check_motion(initial, target, torque, sample)
            on_feedback(sample)
            if elapsed > abs(target - initial) / (0.7 * speed) and abs(sample.q_motor_rad - target) <= 0.003:
                return self.joint.sign * (sample.q_motor_rad - initial)
            self.cancel.wait(POLL_INTERVAL_S)
        raise RuntimeError("Chưa đạt điểm đặt trong thời hạn thử")

    def _move_hac(self, hac: HacAxisStep, initial: float, target: float, cap: float,
                  feedback: MotorFeedback, stamp: float, on_feedback: Callable[[MotorFeedback], None],
                  *, ramp_s: float = HAC_RAMP_S, timeout: float = MOTION_TIMEOUT_S) -> float:
        start_time = time.monotonic()
        next_tick = start_time
        while (now := time.monotonic()) - start_time < timeout:
            self._check_cancelled()
            elapsed = now - start_time
            effort = hac.torque(elapsed, now, stamp, feedback, cap)
            self._check_cancelled()
            feedback = self._feedback(self._mit_torque(effort), MotorMode.RUN, timeout=STATE_TIMEOUT)
            stamp = time.monotonic()
            self._check_motion(initial, target, cap, feedback)
            on_feedback(feedback)
            if elapsed >= ramp_s and abs(feedback.q_motor_rad - target) < 0.003 and abs(feedback.dq_motor_rad_s) < 0.06:
                return self.joint.sign * (feedback.q_motor_rad - initial)
            next_tick = max(next_tick + CONTROL_PERIOD, stamp)
            self.cancel.wait(max(0.0, next_tick - time.monotonic()))
        raise RuntimeError("HAC DE chưa đạt điểm đặt trong thời hạn thử")


@dataclass
class _HeldAxisState:
    axis: int
    joint: JointHardwareConfig
    changed: list[tuple[int, str, int | float]]
    torque_cap: float
    speed_limit: float
    ref_motor: float
    goal_motor: float
    ref_urdf: float
    dq_ref_urdf: float
    goal_urdf: float
    last_q_urdf: float
    last_dq_urdf: float
    last_feedback_ts: float
    last_step_t: float
    previous_torque: float = 0.0
    enable_attempted: bool = True
    soft_fault_streak: int = 0
    filtered_dq_urdf: float = 0.0
    missed_replies: int = 0
    fault_hold: bool = False
    fault_reason: str = ""


class AxisHoldController(_AxisCanChannel):
    """Enable, smoothly ramp to slider/step targets, and continuously hold B601-RS axes."""

    def __init__(self, bus: SocketCanBus, cfg: HardwareConfig, controller: JogController, *,
                 hac_loop_factory: Callable[[HardwareConfig], ArmLoop] | None = None,
                 on_unmatched: Callable[[CanFrame], None] | None = None,
                 torque_budget: TorqueBudget = TorqueBudget.NOMINAL):
        super().__init__(bus, cfg, profile_limits(BringupProfile.GRAVITY_HOLD), on_unmatched=on_unmatched)
        self.controller = controller
        self.torque_budget = torque_budget
        self._arm_torque_caps = budget_torque_limits(torque_budget)
        self._hac_loop_factory = hac_loop_factory
        self._hac_loop: ArmLoop | None = None
        self._hac_passive_q: np.ndarray | None = None
        self._hac_last_t: float | None = None
        self._held: dict[int, _HeldAxisState] = {}
        self._gripper_state: _HeldAxisState | None = None
        self._external_faults: dict[int, str] = {}
        self._deferred_restores: dict[int, tuple[JointHardwareConfig, list[tuple[int, str, int | float]]]] = {}

    @property
    def held_axes(self) -> tuple[int, ...]:
        return tuple(sorted(self._held))

    @property
    def gripper_held(self) -> bool:
        return self._gripper_state is not None

    @property
    def gripper_goal_m(self) -> float | None:
        if self._gripper_state is None:
            return None
        return float(self._gripper_state.goal_urdf * self.cfg.gripper.pitch_radius_m)

    @property
    def any_enabled(self) -> bool:
        return bool(self._held) or self._gripper_state is not None

    def axis_warnings(self) -> dict[int, str]:
        """Return active hold-fault warning strings per currently enabled slot (0..5, 6)."""
        warnings = {axis: state.fault_reason for axis, state in self._held.items() if state.fault_reason}
        if self._gripper_state is not None and self._gripper_state.fault_reason:
            warnings[6] = self._gripper_state.fault_reason
        return warnings

    def consume_external_faults(self) -> dict[int, str]:
        """Return and clear fault reasons for axes whose drive externally dropped out of RUN."""
        out = dict(self._external_faults)
        self._external_faults.clear()
        return out

    def clear_fault_warnings(self) -> None:
        """Clear latched hold-fault warnings so operator commands can resume motion."""
        for state in self._held.values():
            state.fault_hold = False
            state.fault_reason = ""
            state.soft_fault_streak = 0
        if self._gripper_state is not None:
            self._gripper_state.fault_hold = False
            self._gripper_state.fault_reason = ""
            self._gripper_state.soft_fault_streak = 0

    def _latch_fault_hold(self, state: _HeldAxisState, reason: str) -> None:
        """Stop motion safely while keeping the motor ENABLED (never auto-send STOP)."""
        self.freeze_all()
        state.fault_hold = True
        state.fault_reason = reason

    def _flush_deferred_restores_if_idle(self) -> None:
        if self._held or self._gripper_state is not None or not self._deferred_restores:
            return
        for axis, (joint, changed) in list(self._deferred_restores.items()):
            self._deferred_restores.pop(axis, None)
            try:
                self._stop_and_restore_for(joint, changed, enable_attempted=False)
            except JogLockout:
                pass

    def _handle_external_reset(self, axis: int, state: _HeldAxisState, reason: str) -> None:
        """Handle a drive that already dropped out of RUN on its own (no STOP sent)."""
        self.freeze_all()
        if axis == 6:
            self._gripper_state = None
        else:
            self._held.pop(axis, None)
        self._external_faults[axis] = reason
        if state.changed:
            self._deferred_restores[axis] = (state.joint, state.changed)
        self._flush_deferred_restores_if_idle()

    def _drain_pending_rx(self) -> None:
        """Drain any stale CAN RX frames before a batch TX so RX queues stay clear."""
        by_id = {state.joint.can_id: state for state in self._held.values()}
        for _ in range(32):
            try:
                frame = self._bus_recv(0.0)
            except Exception:
                break
            if frame is None:
                break
            if frame.is_error or not frame.is_extended or len(frame.data) != 8:
                continue
            kind, source, host = decode_extended_id(frame.arbitration_id)
            src_id = source & 0xFF
            if kind == CommType.FEEDBACK and host == self.cfg.host_id and src_id in by_id:
                st = by_id[src_id]
                fb = decode_feedback(frame.arbitration_id, frame.data, st.joint.motor_type, frame.timestamp)
                q_u, dq_u, _ = motor_to_urdf(fb.q_motor_rad, fb.dq_motor_rad_s, fb.torque_motor_nm, st.joint)
                st.last_q_urdf = q_u
                st.last_dq_urdf = dq_u
            elif self._on_unmatched is not None:
                self._on_unmatched(frame)

    def goals_urdf(self) -> dict[int, float]:
        return {axis: state.goal_urdf for axis, state in self._held.items()}

    def _gripper_joint_cfg(self) -> JointHardwareConfig:
        g = self.cfg.gripper
        return JointHardwareConfig(
            name="gripper",
            can_id=g.can_id,
            motor_type=g.motor_type,
            sign=g.sign,
            zero_offset_rad=g.zero_offset_rad,
            verified=g.verified,
            lower_rad=0.0,
            upper_rad=float(g.max_opening_per_finger_m / g.pitch_radius_m),
        )

    def _ensure_hac_loop(self) -> ArmLoop:
        if self._hac_loop is None:
            if self._hac_loop_factory is not None:
                self._hac_loop = self._hac_loop_factory(self.cfg)
            else:
                try:
                    from .pinocchio_dynamics import make_pinocchio_pair
                    nominal, _ = make_pinocchio_pair()
                    nominal_bounds = nominal.bounds
                except ImportError:
                    from .model import make_model
                    from .sim import MuJoCoDynamics
                    hw_model = make_model(payload=0.0)
                    hw_model.dof_damping[:] = 0.0
                    nominal = MuJoCoDynamics(hw_model)
                    nominal_bounds = hw_model.jnt_range
                backend, _ = load_locked_hac_de()
                bounds = nominal_bounds.copy()
                bounds[:, 0] = np.maximum(bounds[:, 0], [j.lower_rad for j in self.cfg.joints]) - HOLD_REST_MARGIN_RAD
                bounds[:, 1] = np.minimum(bounds[:, 1], [j.upper_rad for j in self.cfg.joints]) + HOLD_REST_MARGIN_RAD
                self._hac_loop = ArmLoop(bounds, nominal, backend)
        return self._hac_loop

    def _check_hold_feedback(self, state: _HeldAxisState, sample: MotorFeedback) -> tuple[float, float]:
        q_urdf, dq_urdf, _ = motor_to_urdf(
            sample.q_motor_rad, sample.dq_motor_rad_s, sample.torque_motor_nm, state.joint,
        )
        low = state.joint.lower_rad - HOLD_REST_MARGIN_RAD
        high = state.joint.upper_rad + HOLD_REST_MARGIN_RAD
        if not (low <= q_urdf <= high):
            raise RuntimeError(f"Phản hồi vượt giới hạn an toàn (góc {q_urdf:+.3f} ngoài [{low:.3f}, {high:.3f}] rad)")
        speed_fault = max(HOLD_MAX_SPEED_FAULT_RAD_S, state.speed_limit * 1.5 + 0.25)
        motor_peak = PEAK_TORQUE_NM[state.axis] if state.axis < 6 else GRIPPER_PEAK_TORQUE_NM
        tau_limit = min(motor_peak * 1.15 + 0.5, state.torque_cap * 1.15 + 0.5)
        soft_reason = None
        if abs(sample.dq_motor_rad_s) > speed_fault:
            soft_reason = (
                f"Phản hồi vượt giới hạn an toàn (tốc độ {sample.dq_motor_rad_s:+.2f} > {speed_fault:.2f} rad/s)"
            )
        elif abs(sample.torque_motor_nm) > tau_limit:
            soft_reason = (
                f"Phản hồi vượt giới hạn an toàn (mômen {sample.torque_motor_nm:+.2f} > {tau_limit:.2f} N·m)"
            )
        if soft_reason is not None:
            state.soft_fault_streak += 1
            if state.soft_fault_streak >= HOLD_FAULT_DEBOUNCE_SAMPLES:
                raise RuntimeError(f"{soft_reason} [{state.soft_fault_streak} mẫu liên tiếp]")
        else:
            state.soft_fault_streak = 0
        return q_urdf, dq_urdf

    def _arm_drive(
        self,
        axis: int,
        joint: JointHardwareConfig,
        controller: JogController,
        torque_cap_limit: float,
        speed_limit_cap: float,
        *,
        now: float | None = None,
        gravity_seed_fn: Callable[[float, float], float] | None = None,
    ) -> tuple[_HeldAxisState, MotorFeedback]:
        """Verify parameters, configure drive mode/limits, send ENABLE, and return armed state."""
        voltage = self._read_for(joint, VOLTAGE)
        if not self.limits.min_bus_voltage_v <= voltage <= self.limits.max_bus_voltage_v:
            raise RuntimeError(f"Nguồn tại drive {voltage:.1f} V nằm ngoài miền thử")
        initial = float(self._read_for(joint, POSITION))
        start_urdf = joint.sign * (initial - joint.zero_offset_rad)
        pos_limit = MOTOR_LIMITS[joint.motor_type]["q"]
        if (not (joint.lower_rad - HOLD_REST_MARGIN_RAD <= start_urdf <= joint.upper_rad + HOLD_REST_MARGIN_RAD)
                or abs(initial) >= pos_limit):
            raise RuntimeError("Vị trí hiện tại nằm ngoài giới hạn an toàn khớp")

        old_torque = float(self._read_for(joint, TORQUE_LIMIT))
        old_cur = float(self._read_for(joint, CURRENT_LIMIT))
        old_speed = self._read_for(joint, SPEED_LIMIT) if controller == JogController.CSP else None
        old_watchdog = self._read_for(joint, WATCHDOG, "<I")
        old_mode = self._read_for(joint, MODE, "<B")
        if old_torque <= 0 or old_cur <= 0 or (old_speed is not None and old_speed <= 0) or old_mode not in (0, 5):
            raise RuntimeError("Cấu hình drive hiện tại không phù hợp để bật động cơ")
        torque = min(float(torque_cap_limit), float(MOTOR_LIMITS[joint.motor_type]["tau"]))
        cur_limit = torque_to_current_limit_a(joint.motor_type, torque)
        speed = speed_limit_cap if old_speed is None else min(float(old_speed), speed_limit_cap)
        watchdog = min(int(old_watchdog), WATCHDOG_UNITS) if old_watchdog else WATCHDOG_UNITS
        if watchdog < 2000:
            raise RuntimeError("Watchdog hiện tại ngắn hơn nhịp giao tiếp")

        init_torque = gravity_seed_fn(start_urdf, torque) if gravity_seed_fn is not None else 0.0

        reset = self._write_for(joint, TORQUE_LIMIT, "<f", old_torque, MotorMode.RESET)
        if abs(reset.q_motor_rad - initial) > 0.015 or abs(reset.dq_motor_rad_s) > 0.20:
            raise RuntimeError("Drive chưa đứng yên tại góc đo ban đầu")

        settings: tuple[tuple[int, str, int | float, int | float], ...] = (
            (WATCHDOG, "<I", old_watchdog, watchdog),
            (TORQUE_LIMIT, "<f", old_torque, torque),
            (CURRENT_LIMIT, "<f", old_cur, cur_limit),
            (MODE, "<B", old_mode, 5 if controller == JogController.CSP else 0),
        )
        if old_speed is not None:
            settings += ((SPEED_LIMIT, "<f", old_speed, speed),)

        changed: list[tuple[int, str, int | float]] = []
        enable_attempted = False
        try:
            for index, fmt, original, value in settings:
                tol = 1e-3 if index == CURRENT_LIMIT else 1e-5
                if not math.isclose(original, value, rel_tol=0, abs_tol=tol):
                    changed.append((index, fmt, original))
                    self._write_for(joint, index, fmt, value, MotorMode.RESET)
                self._verify_parameter_for(joint, index, fmt, value, tolerance=tol)
            if controller == JogController.CSP:
                self._write_for(joint, TARGET, "<f", initial, MotorMode.RESET)
                self._verify_parameter_for(joint, TARGET, "<f", initial, tolerance=0.003)
            else:
                enable_attempted = True
                zero_mit = encode_mit_command(joint.can_id, joint.motor_type, 0.0, kp=0.0, kd=0.0)
                self._feedback_for(joint, zero_mit, MotorMode.RESET)

            enable_attempted = True
            enabled = self._feedback_for(joint, encode_enable(joint.can_id, self.cfg.host_id), MotorMode.RUN)
            stamp = time.monotonic() if now is None else float(now)
            if abs(enabled.q_motor_rad - initial) > 0.015 or abs(enabled.dq_motor_rad_s) > 0.25:
                raise RuntimeError("Phát hiện lệch vị trí lúc Enable")
            for index, fmt, _original, value in settings:
                tol = 1e-3 if index == CURRENT_LIMIT else 1e-5
                self._verify_parameter_for(joint, index, fmt, value, tolerance=tol)
            if controller == JogController.CSP:
                self._verify_parameter_for(joint, TARGET, "<f", initial, tolerance=0.003)
        except Exception:
            self._stop_and_restore_for(joint, changed, enable_attempted)
            raise

        q_urdf, dq_urdf, _ = motor_to_urdf(
            enabled.q_motor_rad, enabled.dq_motor_rad_s, enabled.torque_motor_nm, joint,
        )
        ref_urdf = start_urdf
        ref_motor = initial if controller == JogController.CSP else (joint.sign * ref_urdf + joint.zero_offset_rad)
        clamped_goal = float(min(max(start_urdf, joint.lower_rad), joint.upper_rad))
        goal_motor = joint.sign * clamped_goal + joint.zero_offset_rad
        state = _HeldAxisState(
            axis=axis,
            joint=joint,
            changed=changed,
            torque_cap=torque,
            speed_limit=speed,
            ref_motor=ref_motor,
            goal_motor=goal_motor,
            ref_urdf=ref_urdf,
            dq_ref_urdf=0.0,
            goal_urdf=clamped_goal,
            last_q_urdf=q_urdf,
            last_dq_urdf=dq_urdf,
            last_feedback_ts=stamp,
            last_step_t=stamp,
            previous_torque=init_torque,
            enable_attempted=True,
            filtered_dq_urdf=dq_urdf,
        )
        return state, enabled

    def enable_axis(self, axis: int, pose_urdf: np.ndarray,
                    on_feedback: Callable[[int, MotorFeedback, float], None],
                    *, now: float | None = None) -> float:
        """Explicitly enable a single arm joint and hold it at its measured angle."""
        if not 0 <= axis < 6:
            raise ValueError("Chỉ hỗ trợ bật động cơ cho J1–J6")
        existing = self._held.get(axis)
        if existing is not None:
            existing.fault_hold = False
            existing.fault_reason = ""
            existing.soft_fault_streak = 0
            return existing.goal_urdf

        joint = self.cfg.joints[axis]
        if not joint.verified:
            raise PermissionError("Cần xác minh dấu và zero của trục trước khi Enable")
        if self.controller == JogController.HAC_DE and any(not j.verified for j in self.cfg.joints):
            raise PermissionError("HAC DE cần dấu và zero đã xác minh của cả sáu khớp")

        def _gravity_seed(start_urdf: float, torque_cap: float) -> float:
            if self.controller != JogController.HAC_DE:
                return 0.0
            loop = self._ensure_hac_loop()
            q_check = np.clip(np.asarray(pose_urdf, dtype=np.float64), loop.guard.low, loop.guard.high)
            q_check[axis] = float(np.clip(start_urdf, loop.guard.low[axis], loop.guard.high[axis]))
            zeros = np.zeros(6)
            mass, bias = loop.dynamics.terms(q_check, zeros, zeros)
            if not np.isfinite(mass).all() or not np.isfinite(bias).all() or abs(bias[axis]) >= torque_cap:
                raise RuntimeError("Mô-men bù trọng lực vượt giới hạn an toàn của khớp")
            return float(np.clip(bias[axis], -torque_cap, torque_cap))

        state, enabled = self._arm_drive(
            axis,
            joint,
            self.controller,
            float(self._arm_torque_caps[axis]),
            HOLD_SPEED_LIMIT_RAD_S,
            now=now,
            gravity_seed_fn=_gravity_seed if self.controller == JogController.HAC_DE else None,
        )
        prev_restore = self._deferred_restores.pop(axis, None)
        if prev_restore is not None and prev_restore[1]:
            orig_map = {idx: (idx, fmt, orig) for idx, fmt, orig in prev_restore[1]}
            for idx, fmt, orig in state.changed:
                orig_map.setdefault(idx, (idx, fmt, orig))
            state.changed = list(orig_map.values())
        self._held[axis] = state
        if self.controller == JogController.HAC_DE and self._hac_loop is not None:
            # Allow seamless addition of another active axis without CommandGuard jump fault.
            self._hac_loop.guard.command = None
            self._hac_loop.guard.hold = None
        on_feedback(axis, enabled, state.ref_urdf)
        return state.goal_urdf

    def set_goal(self, axis: int, target_urdf: float, pose_urdf: np.ndarray,
                 on_feedback: Callable[[int, MotorFeedback, float], None],
                 *, now: float | None = None, auto_enable: bool = True) -> float:
        if not 0 <= axis < 6:
            raise ValueError("Chỉ hỗ trợ giữ vị trí cho J1–J6")
        if not math.isfinite(target_urdf):
            raise ValueError("Góc đích không hợp lệ")
        joint = self.cfg.joints[axis]
        clamped_target = float(min(max(target_urdf, joint.lower_rad), joint.upper_rad))
        goal_motor = joint.sign * clamped_target + joint.zero_offset_rad
        pos_limit = MOTOR_LIMITS[joint.motor_type]["q"]
        if abs(goal_motor) >= pos_limit:
            raise RuntimeError("Góc đích nằm ngoài giới hạn an toàn khớp")

        existing = self._held.get(axis)
        if existing is None:
            if not auto_enable:
                raise RuntimeError(f"J{axis + 1} đang DISABLED — hãy bấm Enable trước khi điều khiển")
            self.enable_axis(axis, pose_urdf, on_feedback, now=now)
            existing = self._held[axis]

        existing.fault_hold = False
        existing.fault_reason = ""
        existing.soft_fault_streak = 0
        existing.goal_urdf = clamped_target
        existing.goal_motor = goal_motor
        return existing.goal_urdf

    def enable_gripper(self, on_feedback: Callable[[MotorFeedback, float], None] | None = None,
                       *, now: float | None = None) -> float:
        """Explicitly enable gripper ID 7 in CSP mode and hold its current opening."""
        if not self.cfg.gripper_enabled:
            raise PermissionError("Kẹp J7 đang bị tắt trong cấu hình phần cứng")
        if not self.cfg.gripper.verified:
            raise PermissionError("Kẹp J7 chưa xác minh dấu và zero")
        if self._gripper_state is not None:
            self._gripper_state.fault_hold = False
            self._gripper_state.fault_reason = ""
            self._gripper_state.soft_fault_streak = 0
            return float(self._gripper_state.goal_urdf * self.cfg.gripper.pitch_radius_m)

        g_joint = self._gripper_joint_cfg()
        state, enabled = self._arm_drive(
            6,
            g_joint,
            JogController.CSP,
            budget_gripper_cap(self.torque_budget, float(self.cfg.gripper.max_torque_nm)),
            HOLD_GRIPPER_SPEED_LIMIT_RAD_S,
            now=now,
        )
        prev_restore = self._deferred_restores.pop(6, None)
        if prev_restore is not None and prev_restore[1]:
            orig_map = {idx: (idx, fmt, orig) for idx, fmt, orig in prev_restore[1]}
            for idx, fmt, orig in state.changed:
                orig_map.setdefault(idx, (idx, fmt, orig))
            state.changed = list(orig_map.values())
        self._gripper_state = state
        opening_m = float(state.ref_urdf * self.cfg.gripper.pitch_radius_m)
        if on_feedback is not None:
            on_feedback(enabled, opening_m)
        return opening_m

    def set_gripper_goal_m(self, opening_m: float,
                           on_feedback: Callable[[MotorFeedback, float], None] | None = None,
                           *, now: float | None = None, auto_enable: bool = False) -> float:
        """Command per-finger opening (m) for gripper ID 7."""
        if not math.isfinite(opening_m):
            raise ValueError("Hành trình kẹp đích không hợp lệ")
        g = self.cfg.gripper
        clamped_m = float(min(max(opening_m, 0.0), g.max_opening_per_finger_m))
        target_urdf = clamped_m / g.pitch_radius_m
        goal_motor = g.sign * target_urdf + g.zero_offset_rad
        if self._gripper_state is None:
            if not auto_enable:
                raise RuntimeError("Kẹp (J7) đang DISABLED — hãy bấm Enable trước khi điều khiển")
            self.enable_gripper(on_feedback, now=now)
        assert self._gripper_state is not None
        self._gripper_state.fault_hold = False
        self._gripper_state.fault_reason = ""
        self._gripper_state.soft_fault_streak = 0
        self._gripper_state.goal_urdf = target_urdf
        self._gripper_state.goal_motor = goal_motor
        return clamped_m

    def disable_gripper(self) -> bool:
        """Send STOP and restore parameters for gripper ID 7."""
        self._deferred_restores.pop(6, None)
        state = self._gripper_state
        if state is None:
            self._flush_deferred_restores_if_idle()
            return False
        self._gripper_state = None
        self._stop_and_restore_for(state.joint, state.changed, state.enable_attempted)
        self._flush_deferred_restores_if_idle()
        return True

    def step(self, now: float, pose_urdf: np.ndarray,
             on_feedback: Callable[[int, MotorFeedback, float], None],
             *, on_gripper_feedback: Callable[[MotorFeedback, float], None] | None = None) -> None:
        if self._held:
            if self.controller == JogController.CSP:
                self._step_csp(now, on_feedback)
            else:
                self._step_hac(now, pose_urdf, on_feedback)
        if self._gripper_state is not None:
            self._step_gripper_csp(now, on_gripper_feedback)

    def _inspect_and_update_feedback(self, axis: int, state: _HeldAxisState, sample: MotorFeedback,
                                     tick_now: float, *, use_lpf: bool) -> None:
        label = "Kẹp (J7)" if axis == 6 else f"J{axis + 1}"
        q_urdf, dq_urdf, _ = motor_to_urdf(
            sample.q_motor_rad, sample.dq_motor_rad_s, sample.torque_motor_nm, state.joint,
        )
        fault_msg: str | None = None
        if sample.faults or sample.temp_c >= self.limits.max_temp_c:
            fault_msg = f"Drive báo lỗi hoặc quá nhiệt ({sample.temp_c:.1f} °C, {sample.faults})"
        else:
            try:
                q_urdf, dq_urdf = self._check_hold_feedback(state, sample)
            except Exception as exc:
                fault_msg = str(exc)
        if fault_msg is not None:
            self._latch_fault_hold(state, f"{label} · {fault_msg}")
        if use_lpf:
            dt_fb = max(1e-4, min(0.05, tick_now - state.last_feedback_ts))
            alpha = dt_fb / (HOLD_HAC_DQ_LPF_TAU_S + dt_fb)
            state.filtered_dq_urdf += alpha * (dq_urdf - state.filtered_dq_urdf)
        state.last_q_urdf = q_urdf
        state.last_dq_urdf = dq_urdf
        state.last_feedback_ts = tick_now

    def _step_gripper_csp(self, now: float,
                          on_gripper_feedback: Callable[[MotorFeedback, float], None] | None) -> None:
        state = self._gripper_state
        if state is None:
            return
        dt = now - state.last_step_t
        if dt < POLL_INTERVAL_S - 1e-4:
            return
        if not state.fault_hold:
            diff = state.goal_motor - state.ref_motor
            if diff != 0.0:
                max_step = HOLD_GRIPPER_RAMP_SPEED_RAD_S * min(max(dt, 1e-4), 0.1)
                state.ref_motor += math.copysign(min(abs(diff), max_step), diff)
            state.ref_urdf = state.joint.sign * (state.ref_motor - state.joint.zero_offset_rad)
        state.last_step_t = now
        try:
            sample = self._write_raw_for(state.joint, TARGET, "<f", state.ref_motor)
        except _CanTimeoutError:
            state.missed_replies += 1
            if state.missed_replies >= HOLD_CAN_MISS_WARN_SAMPLES:
                self.freeze_all()
                state.fault_reason = (
                    f"Kẹp (J7) · Mất phản hồi CAN ({state.missed_replies} nhịp) — đang tiếp tục gửi giữ"
                )
            return
        except Exception as exc:
            self._latch_fault_hold(state, f"Kẹp (J7) · {exc}")
            return

        if sample.mode != MotorMode.RUN:
            self._handle_external_reset(6, state, f"Kẹp (J7) · Drive báo {sample.mode.name}, cần RUN")
            return
        state.missed_replies = 0
        if not state.fault_hold:
            state.fault_reason = ""
        self._inspect_and_update_feedback(6, state, sample, now, use_lpf=False)
        if on_gripper_feedback is not None:
            on_gripper_feedback(sample, state.ref_urdf * self.cfg.gripper.pitch_radius_m)

    def _step_csp(self, now: float, on_feedback: Callable[[int, MotorFeedback, float], None]) -> None:
        for axis, state in list(self._held.items()):
            dt = now - state.last_step_t
            if dt < HOLD_CSP_INTERVAL_S - 1e-4:
                continue
            dt_clamped = min(max(dt, 1e-4), 0.1)
            err = state.goal_urdf - state.ref_urdf
            if err != 0.0 and not state.fault_hold:
                v_stop = math.copysign(math.sqrt(2.0 * HOLD_CSP_RAMP_ACC_RAD_S2 * abs(err)), err)
                v_goal = max(-HOLD_RAMP_SPEED_RAD_S, min(HOLD_RAMP_SPEED_RAD_S, v_stop))
                dv_max = HOLD_CSP_RAMP_ACC_RAD_S2 * dt_clamped
                dq_old = state.dq_ref_urdf
                state.dq_ref_urdf = max(dq_old - dv_max, min(dq_old + dv_max, v_goal))
                step_q = 0.5 * (dq_old + state.dq_ref_urdf) * dt_clamped
                if abs(step_q) >= abs(err):
                    state.ref_urdf = state.goal_urdf
                    if abs(state.dq_ref_urdf) <= dv_max:
                        state.dq_ref_urdf = 0.0
                else:
                    state.ref_urdf += step_q
            else:
                state.dq_ref_urdf = 0.0
            state.ref_motor = state.joint.sign * state.ref_urdf + state.joint.zero_offset_rad
            state.last_step_t = now
            try:
                sample = self._write_raw_for(state.joint, TARGET, "<f", state.ref_motor)
            except _CanTimeoutError:
                state.missed_replies += 1
                if state.missed_replies >= HOLD_CAN_MISS_WARN_SAMPLES:
                    self.freeze_all()
                    state.fault_reason = (
                        f"J{axis + 1} · Mất phản hồi CAN ({state.missed_replies} nhịp) — đang tiếp tục gửi giữ"
                    )
                continue
            except Exception as exc:
                self._latch_fault_hold(state, f"J{axis + 1} · {exc}")
                continue

            if sample.mode != MotorMode.RUN:
                self._handle_external_reset(axis, state, f"J{axis + 1} · Drive báo {sample.mode.name}, cần RUN")
                continue
            state.missed_replies = 0
            if not state.fault_hold:
                state.fault_reason = ""
            self._inspect_and_update_feedback(axis, state, sample, now, use_lpf=False)
            on_feedback(axis, sample, state.ref_urdf)

    def _step_hac(self, now: float, pose_urdf: np.ndarray,
                  on_feedback: Callable[[int, MotorFeedback, float], None]) -> None:
        self._drain_pending_rx()
        loop = self._ensure_hac_loop()
        tick_now = now
        if loop.last_tick is not None and tick_now <= loop.last_tick:
            tick_now = loop.last_tick + CONTROL_PERIOD
        low, high = loop.guard.low, loop.guard.high
        pose_arr = np.asarray(pose_urdf, dtype=np.float64)
        if self._hac_passive_q is None:
            self._hac_passive_q = np.clip(pose_arr, low, high)

        q_full = np.zeros(6, dtype=np.float64)
        dq_full = np.zeros(6, dtype=np.float64)
        q_ref = np.zeros(6, dtype=np.float64)
        dq_ref = np.zeros(6, dtype=np.float64)
        ddq_ref = np.zeros(6, dtype=np.float64)

        for i in range(6):
            state = self._held.get(i)
            if state is not None:
                dt_i = min(max(tick_now - state.last_step_t, 1e-4), 0.05)
                err = state.goal_urdf - state.ref_urdf
                v_stop = math.copysign(math.sqrt(2.0 * HOLD_HAC_RAMP_ACC_RAD_S2 * abs(err)), err) if err != 0.0 else 0.0
                v_goal = max(-HOLD_RAMP_SPEED_RAD_S, min(HOLD_RAMP_SPEED_RAD_S, v_stop))
                dv_max = HOLD_HAC_RAMP_ACC_RAD_S2 * dt_i
                dq_old = state.dq_ref_urdf
                state.dq_ref_urdf = max(dq_old - dv_max, min(dq_old + dv_max, v_goal))
                step_q = 0.5 * (dq_old + state.dq_ref_urdf) * dt_i
                if abs(step_q) >= abs(err):
                    state.ref_urdf = state.goal_urdf
                    if abs(state.dq_ref_urdf) <= dv_max:
                        state.dq_ref_urdf = 0.0
                else:
                    state.ref_urdf += step_q
                state.ref_motor = state.joint.sign * state.ref_urdf + state.joint.zero_offset_rad
                ddq_ref[i] = max(-9.5, min(9.5, (state.dq_ref_urdf - dq_old) / dt_i))
                state.last_step_t = tick_now
                q_full[i] = float(np.clip(state.last_q_urdf, low[i], high[i]))
                dq_full[i] = state.filtered_dq_urdf
                q_ref[i] = state.ref_urdf
                dq_ref[i] = state.dq_ref_urdf
            else:
                dt_p = CONTROL_PERIOD if self._hac_last_t is None else min(max(tick_now - self._hac_last_t, 1e-4), 0.05)
                target_p = float(np.clip(pose_arr[i], low[i], high[i]))
                max_dp = min(float(VELOCITY[i]), 0.5) * dt_p
                diff_p = target_p - float(self._hac_passive_q[i])
                if diff_p != 0.0:
                    self._hac_passive_q[i] += math.copysign(min(abs(diff_p), max_dp), diff_p)
                val_p = float(self._hac_passive_q[i])
                q_full[i] = val_p
                q_ref[i] = val_p

        ref = Reference(tick_now, q_ref, dq_ref, ddq_ref)
        mass, bias = loop.dynamics.terms(q_full, dq_full, dq_ref)
        result = loop.update(tick_now, q_full, dq_full, ref, state_timestamp=tick_now)
        self._hac_last_t = tick_now
        requested_torque = result.requested_torque
        if result.status != Status.TRACKING:
            loop.guard.command = None
            loop.guard.hold = None
            try:
                direct_tau = loop.backend.torque(ref, q_full, dq_full, mass, bias)
                requested_torque = direct_tau if np.isfinite(direct_tau).all() else bias
            except Exception:
                requested_torque = bias

        tx_batch: list[tuple[int, _HeldAxisState, tuple[int, bytes]]] = []
        pending: dict[int, tuple[int, _HeldAxisState]] = {}
        for axis, state in list(self._held.items()):
            dt_slew = max(1e-4, min(0.025, tick_now - state.last_feedback_ts))
            if state.fault_hold:
                raw_effort = float(bias[axis])
                dq_cmd_urdf = 0.0
            else:
                raw_effort = float(bias[axis] + HOLD_HAC_CORR_SCALES[axis] * (requested_torque[axis] - bias[axis]))
                dq_cmd_urdf = state.dq_ref_urdf
            effort = float(np.clip(raw_effort, -state.torque_cap, state.torque_cap))
            delta_tau = float(HOLD_HAC_TORQUE_RATE_NM_S[axis]) * dt_slew
            effort = min(max(effort, state.previous_torque - delta_tau), state.previous_torque + delta_tau)
            state.previous_torque = effort
            cmd = encode_mit_command(
                state.joint.can_id,
                state.joint.motor_type,
                state.joint.sign * effort,
                dq_rad_s=state.joint.sign * dq_cmd_urdf,
                kp=0.0,
                kd=HOLD_HAC_DRIVE_KD[axis],
            )
            arb_id, _ = cmd
            kind, _, destination = decode_extended_id(arb_id)
            if destination != state.joint.can_id or kind != CommType.MIT_CONTROL:
                self._latch_fault_hold(state, f"J{axis + 1} · Khung CAN nằm ngoài trục được chọn")
                continue
            tx_batch.append((axis, state, cmd))
            pending[state.joint.can_id] = (axis, state)

        # Pipelined batch TX -> RX across held axes, with small TX spacing on real SocketCAN.
        pace_tx = hasattr(self.bus, "_sock") and len(tx_batch) > 1
        send_failed: set[int] = set()
        for idx_tx, (axis, state, (arb_id, payload)) in enumerate(tx_batch):
            if idx_tx > 0 and pace_tx:
                time.sleep(HOLD_HAC_TX_GAP_S)
            try:
                self.bus.send(CanFrame(time.monotonic(), arb_id, payload))
            except Exception as exc:
                send_failed.add(axis)
                pending.pop(state.joint.can_id, None)
                self._latch_fault_hold(state, f"J{axis + 1} · Lỗi gửi CAN ({exc})")

        replies: dict[int, MotorFeedback] = {}
        deadline = time.monotonic() + HOLD_HAC_RX_TIMEOUT_S
        while pending and (remaining := deadline - time.monotonic()) > 0:
            try:
                frame = self._bus_recv(remaining)
            except Exception as exc:
                for _ax, st in list(pending.values()):
                    self._latch_fault_hold(st, f"J{st.axis + 1} · Lỗi nhận CAN ({exc})")
                break
            if frame is None:
                break
            if frame.is_error:
                for _ax, st in list(pending.values()):
                    self._latch_fault_hold(st, f"J{st.axis + 1} · Lỗi CAN 0x{frame.arbitration_id:x}")
                break
            if not frame.is_extended or len(frame.data) != 8:
                continue
            kind, source, host = decode_extended_id(frame.arbitration_id)
            src_id = source & 0xFF
            if kind != CommType.FEEDBACK or host != self.cfg.host_id or src_id not in pending:
                if self._on_unmatched is not None:
                    self._on_unmatched(frame)
                continue
            ax_match, st_match = pending.pop(src_id)
            replies[ax_match] = decode_feedback(
                frame.arbitration_id, frame.data, st_match.joint.motor_type, frame.timestamp,
            )

        for axis, state, _cmd in tx_batch:
            if axis in send_failed:
                continue
            sample = replies.get(axis)
            if sample is None:
                state.missed_replies += 1
                if state.missed_replies >= HOLD_CAN_MISS_WARN_SAMPLES:
                    self.freeze_all()
                    state.fault_reason = (
                        f"J{axis + 1} · Mất phản hồi CAN ({state.missed_replies} nhịp) — đang tiếp tục gửi giữ"
                    )
                continue
            if sample.mode != MotorMode.RUN:
                self._handle_external_reset(axis, state, f"J{axis + 1} · Drive báo {sample.mode.name}, cần RUN")
                continue
            state.missed_replies = 0
            if not state.fault_hold:
                state.fault_reason = ""
            self._inspect_and_update_feedback(axis, state, sample, tick_now, use_lpf=True)
            on_feedback(axis, sample, state.ref_urdf)

    def freeze_all(self) -> None:
        for state in self._held.values():
            if self.controller == JogController.HAC_DE and abs(state.dq_ref_urdf) > 1e-4:
                stop_dist = (state.dq_ref_urdf * state.dq_ref_urdf) / (2.0 * HOLD_HAC_RAMP_ACC_RAD_S2)
                stop_q = state.ref_urdf + math.copysign(stop_dist, state.dq_ref_urdf)
                clamped_ref = float(min(max(stop_q, state.joint.lower_rad), state.joint.upper_rad))
                state.goal_urdf = clamped_ref
                state.goal_motor = state.joint.sign * clamped_ref + state.joint.zero_offset_rad
            else:
                clamped_ref = float(min(max(state.ref_urdf, state.joint.lower_rad), state.joint.upper_rad))
                state.goal_urdf = clamped_ref
                state.goal_motor = state.joint.sign * clamped_ref + state.joint.zero_offset_rad
                state.dq_ref_urdf = 0.0
        if self._gripper_state is not None:
            gstate = self._gripper_state
            clamped_ref = float(min(max(gstate.ref_urdf, gstate.joint.lower_rad), gstate.joint.upper_rad))
            gstate.goal_urdf = clamped_ref
            gstate.goal_motor = gstate.joint.sign * clamped_ref + gstate.joint.zero_offset_rad
            gstate.dq_ref_urdf = 0.0

    def hold_here(self) -> None:
        self.freeze_all()
        self.clear_fault_warnings()

    def release_axis(self, axis: int) -> bool:
        if axis == 6:
            return self.disable_gripper()
        self._deferred_restores.pop(axis, None)
        state = self._held.pop(axis, None)
        if state is None:
            self._flush_deferred_restores_if_idle()
            return False
        self._stop_and_restore_for(state.joint, state.changed, state.enable_attempted)
        if not self._held:
            self._hac_loop = None
            self._hac_passive_q = None
            self._hac_last_t = None
        self._flush_deferred_restores_if_idle()
        return True

    def release_all(self) -> None:
        lockouts = []
        for axis in list(self._held):
            try:
                self.release_axis(axis)
            except JogLockout as exc:
                lockouts.append(str(exc))
        try:
            self.disable_gripper()
        except JogLockout as exc:
            lockouts.append(str(exc))
        self._flush_deferred_restores_if_idle()
        self._hac_loop = None
        self._hac_passive_q = None
        self._hac_last_t = None
        if lockouts:
            raise JogLockout("; ".join(lockouts))

    disable_axis = release_axis
    disable_all = release_all
