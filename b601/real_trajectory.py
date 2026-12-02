"""Execute MoveIt joint trajectories on the real B601-RS arm over CAN (no ROS dependency).

Wraps AxisHoldController: all six joints are enabled at their measured angle, spline
references are streamed as hold goals (the controller still applies its own ramp/velocity,
torque, temperature and range guards) and every joint keeps holding after the motion.
"""

import math
import time

import numpy as np

from .axis_jog import POSITION, AxisHoldController, JogController
from .hermite import CubicHermiteSpline
from .hw_config import HardwareConfig
from .interface import VELOCITY

MAX_TRACK_ERROR_RAD = 0.15
FINAL_TOLERANCE_RAD = 0.02
SETTLE_TIMEOUT_S = 3.0
MAX_TRAJ_SPEED_RAD_S = 0.6


class RealTrajectoryExecutor:
    def __init__(self, bus, cfg: HardwareConfig, controller: JogController = JogController.CSP,
                 hac_loop_factory=None):
        unverified = [j.name for j in cfg.joints if not j.verified]
        if unverified:
            raise PermissionError(f"Chưa xác minh dấu/zero: {', '.join(unverified)}")
        self.cfg = cfg
        self.ctrl = AxisHoldController(bus, cfg, controller, hac_loop_factory=hac_loop_factory)
        self.q = np.zeros(6)
        self.dq = np.zeros(6)
        self.tau = np.zeros(6)
        self.ref = np.zeros(6)
        self.plan = None  # (start_time, times, points, spline)
        self.peak_error = 0.0
        self.message = ""

    @property
    def holding(self) -> bool:
        return len(self.ctrl.held_axes) == 6

    def _mirror(self, axis, feedback, ref_urdf):
        joint = self.cfg.joints[axis]
        self.q[axis] = joint.sign * (feedback.q_motor_rad - joint.zero_offset_rad)
        self.dq[axis] = joint.sign * feedback.dq_motor_rad_s
        self.tau[axis] = joint.sign * feedback.torque_motor_nm
        self.ref[axis] = ref_urdf

    def read_passive(self) -> np.ndarray:
        """Read encoder angles without enabling any drive."""
        for i, joint in enumerate(self.cfg.joints):
            raw = float(self.ctrl._read_for(joint, POSITION))
            self.q[i] = joint.sign * (raw - joint.zero_offset_rad)
        return self.q.copy()

    def start_hold(self, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        pose = self.read_passive()
        try:
            for axis in range(6):
                if axis not in self.ctrl.held_axes:
                    self.ctrl.set_goal(axis, float(pose[axis]), pose, self._mirror, now=now)
        except Exception:
            self.ctrl.release_all()
            raise

    def accept(self, times, points) -> tuple[np.ndarray, np.ndarray]:
        times = np.asarray(times, dtype=np.float64)
        points = np.asarray(points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 6 or len(times) != len(points) or len(times) < 1:
            raise ValueError("Quỹ đạo phải có đủ 6 khớp")
        if not np.isfinite(times).all() or not np.isfinite(points).all() or np.any(np.diff(times) <= 0):
            raise ValueError("Thời gian quỹ đạo phải tăng dần và hữu hạn")
        low = np.array([j.lower_rad for j in self.cfg.joints])
        high = np.array([j.upper_rad for j in self.cfg.joints])
        if np.any(points < low - 1e-6) or np.any(points > high + 1e-6):
            raise ValueError("Quỹ đạo nằm ngoài giới hạn khớp robot thật")
        start = self.q
        if times[0] > 0:
            times = np.r_[0.0, times]
            points = np.vstack((start, points))
        elif np.max(np.abs(points[0] - start)) > 0.05:
            raise ValueError("Điểm đầu quỹ đạo lệch góc đo > 0,05 rad")
        if len(times) >= 2:
            speeds = np.diff(points, axis=0) / np.diff(times)[:, None]
            cap = np.minimum(VELOCITY, MAX_TRAJ_SPEED_RAD_S)
            if np.any(np.abs(speeds) > cap + 1e-6):
                raise ValueError(f"Quỹ đạo vượt tốc độ {MAX_TRAJ_SPEED_RAD_S} rad/s cho robot thật")
        return times, points

    def begin(self, times, points, now: float | None = None) -> None:
        if not self.holding:
            raise RuntimeError("Chưa giữ đủ 6 khớp")
        times, points = self.accept(times, points)
        now = time.monotonic() if now is None else now
        spline = None
        if len(times) >= 2:
            slopes = np.gradient(points, times, axis=0)
            slopes[0] = slopes[-1] = 0.0
            spline = CubicHermiteSpline(times, points, slopes)
        self.plan = (now, times, points, spline)
        self.peak_error = 0.0

    def cancel(self) -> None:
        self.plan = None
        self.ctrl.freeze_all()

    def step(self, now: float | None = None) -> str:
        """Advance one control tick. Returns 'idle', 'running', 'succeeded' or 'aborted'."""
        now = time.monotonic() if now is None else now
        if not self.ctrl.held_axes:
            return "idle"
        status = "idle"
        if self.plan is not None:
            start, times, points, spline = self.plan
            elapsed = now - start
            target = points[-1] if (spline is None or elapsed >= times[-1]) else spline(elapsed)
            for axis in range(6):
                self.ctrl.set_goal(axis, float(target[axis]), self.q, self._mirror)
            status = "running"
        self.ctrl.step(now, self.q, self._mirror)
        if self.plan is not None:
            start, times, points, _ = self.plan
            err = float(np.max(np.abs(self.ref - self.q)))
            self.peak_error = max(self.peak_error, err)
            if err > MAX_TRACK_ERROR_RAD:
                self.cancel()
                self.message = f"Sai số bám {err:.3f} rad vượt {MAX_TRACK_ERROR_RAD} rad — đã dừng, vẫn giữ vị trí"
                return "aborted"
            final = float(np.max(np.abs(self.q - points[-1])))
            elapsed = now - start
            if elapsed >= times[-1] and final <= FINAL_TOLERANCE_RAD:
                self.plan = None
                self.message = f"Hoàn tất: sai số cuối {final:.4f} rad, sai số bám đỉnh {self.peak_error:.4f} rad"
                return "succeeded"
            if elapsed > times[-1] + SETTLE_TIMEOUT_S:
                self.cancel()
                self.message = f"Không vào dung sai sau {SETTLE_TIMEOUT_S}s (sai số {final:.3f} rad)"
                return "aborted"
        return status

    def release(self) -> None:
        self.plan = None
        self.ctrl.release_all()


def trajectory_speed_ok(times, points) -> bool:
    times = np.asarray(times, dtype=np.float64)
    points = np.asarray(points, dtype=np.float64)
    if len(times) < 2:
        return True
    return bool(np.all(np.abs(np.diff(points, axis=0) / np.diff(times)[:, None]) <= MAX_TRAJ_SPEED_RAD_S + 1e-6))


__all__ = ["RealTrajectoryExecutor", "trajectory_speed_ok", "MAX_TRAJ_SPEED_RAD_S", "math"]
