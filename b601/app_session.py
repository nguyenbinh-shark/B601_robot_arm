"""Unified runtime session layer for MuJoCo, Hardware Loopback, and Real B601-RS."""

from collections import deque
from contextlib import nullcontext
from dataclasses import dataclass, replace
from enum import StrEnum
import math
from pathlib import Path
import struct
import threading
import time
from typing import Protocol

import mujoco as mj
import numpy as np

from .axis_jog import (
    HOLD_REST_MARGIN_RAD,
    HOLD_STEP_MAX_DEG,
    MAX_STEP_DEG,
    MIN_STEP_DEG,
    AxisHoldController,
    AxisJog,
    HacAxisStep,
    JogController,
    JogLockout,
)
from .camera_config import DEFAULT_CAMERA_CONFIG_PATH, DualCameraConfig, load_camera_config
from .can_transport import CanFrame, SocketCanBus
from .grasp_sim import GraspSimulation
from .gripper_hw import GripperHardwareConfig, motor_to_opening_m, opening_to_motor_command
from .hw_camera import NativeRealSense, RealSenseCamera, apply_depth_range
from .hw_config import (
    DEFAULT_CONFIG_PATH,
    BringupProfile,
    HardwareConfig,
    TorqueBudget,
    load_hw_config,
    profile_limits,
)
from .interface import CONTROL_PERIOD, Reference
from .model import HOME, JOINTS
from .native_rt import load_locked_hac_de
from .pinocchio_dynamics import SIM_DAMPING, make_pinocchio_pair
from .robstride_can import (
    MAX_CODE,
    MOTOR_LIMITS,
    CommType,
    MotorMode,
    decode_extended_id,
    decode_feedback,
    encode_enable,
    encode_extended_id,
    encode_stop,
    motor_to_urdf,
    urdf_to_motor_command,
)
from .runtime import ArmLoop, PositionServo
from .telemetry import SAMPLE_STEPS, Sample
from .virtual_can_plant import VirtualCanBus, VirtualCanPlant

POSITION_POLL_S = 0.10
POSITION_STALE_S = 0.40


class SessionMode(StrEnum):
    MUJOCO_SIM = "mujoco_sim"
    HW_LOOPBACK = "hw_loopback"
    REAL_HARDWARE = "real_hardware"


@dataclass(frozen=True)
class JointHealth:
    name: str
    can_id: int
    motor_type: str
    verified: bool
    online: bool
    q_rad: float
    dq_rad_s: float
    torque_nm: float
    shadow_torque_nm: float
    temp_c: float
    mode: str
    faults: tuple[str, ...]
    max_gap_ms: float


@dataclass(frozen=True)
class SessionTelemetry:
    time_s: float
    mode: SessionMode
    controller_mode: str
    safety_profile: BringupProfile
    running: bool
    busy: bool
    soft_stopped: bool
    can_tx_enabled: bool
    status_text: str
    q: np.ndarray
    dq: np.ndarray
    q_ref: np.ndarray
    torque: np.ndarray
    shadow_torque: np.ndarray
    gripper_m: float
    gripper_target_m: float
    estimated_payload_kg: float
    loop_p99_us: float
    bus_load_pct: float
    max_temp_c: float
    joint_health: tuple[JointHealth, ...]
    cameras_live: dict[str, bool]
    position_monitor: bool = False
    axis_jog_active: bool = False
    held_axes: tuple[int, ...] = ()
    gripper_held: bool = False
    gripper_goal_m: float | None = None
    jog_blocked: bool = False
    jog_message: str = ""
    hold_controller: str | None = None
    torque_budget: str = "nominal"
    axis_fault_reasons: tuple[str, ...] = ("",) * 7


class ArmSession(Protocol):
    mode: SessionMode
    limits: np.ndarray

    def set_controller(self, mode: str) -> None: ...
    def set_running(self, running: bool) -> None: ...
    def set_target(self, values_7: np.ndarray) -> None: ...
    def sync_target_to_measured(self) -> np.ndarray: ...
    def soft_stop(self) -> None: ...
    def reset(self) -> None: ...
    def step_ui(self, dt: float) -> list[Sample]: ...
    def telemetry(self) -> SessionTelemetry: ...
    def render_view(self, view: str, *, depth: bool = False) -> np.ndarray: ...
    def close(self) -> None: ...


# Lightweight 5-stop Viridis-like LUT for fast real-time depth visualization in Tkinter.
_DEPTH_LUT_STOPS = np.array([
    [68, 1, 84],
    [59, 82, 139],
    [33, 145, 140],
    [94, 201, 98],
    [253, 231, 37],
], dtype=np.float32)


def render_depth_colormap(depth_m: np.ndarray, min_m: float = 0.07, max_m: float = 1.50) -> np.ndarray:
    """Convert float32 depth (m) with NaN mask into an RGB uint8 preview image."""
    arr = np.asarray(depth_m, dtype=np.float32)
    h, w = arr.shape
    out = np.full((h, w, 3), (45, 55, 72), dtype=np.uint8)
    valid = np.isfinite(arr) & (arr >= min_m) & (arr <= max_m)
    if not np.any(valid):
        return out
    norm = np.clip((arr[valid] - min_m) / max(max_m - min_m, 1e-6), 0.0, 1.0)
    scaled = norm * (len(_DEPTH_LUT_STOPS) - 1)
    idx = np.clip(scaled.astype(np.int32), 0, len(_DEPTH_LUT_STOPS) - 2)
    frac = (scaled - idx)[:, None]
    colors = (1.0 - frac) * _DEPTH_LUT_STOPS[idx] + frac * _DEPTH_LUT_STOPS[idx + 1]
    out[valid] = np.clip(colors, 0, 255).astype(np.uint8)
    return out


def _make_overview_camera() -> mj.MjvCamera:
    cam = mj.MjvCamera()
    cam.lookat[:] = (0.31, -0.035, 0.22)
    cam.distance = 1.24
    cam.azimuth = 129
    cam.elevation = -30
    return cam


class MuJoCoSimSession:
    """Local MuJoCo grasp simulation with live Position / C++17 HAC DE switching."""

    mode = SessionMode.MUJOCO_SIM

    def __init__(self, controller_mode: str = "position"):
        self.sim = GraspSimulation(controller_mode=controller_mode)
        self.limits = self.sim.limits.copy()
        self.renderer = mj.Renderer(self.sim.model, width=640, height=480)
        self.overview_cam = _make_overview_camera()
        self.running = False
        self.busy = False
        self.soft_stopped = False
        self.accumulator = 0.0
        self.steps_since_sample = 0
        self._lat_window: deque[float] = deque(maxlen=250)
        self.status_text = "Mô phỏng MuJoCo · Tạm dừng"

    def set_controller(self, mode: str) -> None:
        self.sim.set_controller(mode)
        self.status_text = f"Mô phỏng MuJoCo · Bộ điều khiển {'HAC DE C++17' if mode == 'hac_de' else 'Servo vị trí'}"

    def set_running(self, running: bool) -> None:
        self.running = bool(running)
        if self.running:
            self.soft_stopped = False
        self.status_text = "Mô phỏng MuJoCo · Đang chạy" if self.running else "Mô phỏng MuJoCo · Tạm dừng"

    def set_target(self, values_7: np.ndarray) -> None:
        vals = np.asarray(values_7, dtype=np.float64)
        self.sim.target[:] = np.clip(vals, *self.sim.limits.T)
        self.soft_stopped = False
        if not self.running:
            self.set_running(True)

    def sync_target_to_measured(self) -> np.ndarray:
        q7 = self.sim.data.qpos[self.sim.positions[:7]].copy()
        self.sim.target[:] = np.clip(q7, *self.sim.limits.T)
        self.sim.reference[:] = self.sim.target[:6]
        return self.sim.target.copy()

    def soft_stop(self) -> None:
        self.sync_target_to_measured()
        self.running = False
        self.soft_stopped = True
        self.status_text = "Mô phỏng MuJoCo · Đã dừng mềm (giữ vị trí hiện tại)"

    def reset(self) -> None:
        self.running = False
        self.soft_stopped = False
        self.accumulator = 0.0
        self.steps_since_sample = 0
        self._lat_window.clear()
        self.sim.reset()
        self.status_text = "Mô phỏng MuJoCo · Đã đặt lại trạng thái đầu"

    def step_ui(self, dt: float) -> list[Sample]:
        samples: list[Sample] = []
        if not self.running:
            return samples
        self.accumulator += min(max(dt, 0.0), 0.075)
        while self.accumulator >= CONTROL_PERIOD:
            self.sim.step()
            self._lat_window.append(self.sim.last_loop_us)
            self.accumulator -= CONTROL_PERIOD
            self.steps_since_sample += 1
            if self.steps_since_sample >= SAMPLE_STEPS:
                self.steps_since_sample = 0
                samples.append(Sample.from_sim(self.sim))
        return samples

    def sample(self) -> Sample:
        return Sample.from_sim(self.sim)

    def telemetry(self) -> SessionTelemetry:
        p, v = self.sim.positions, self.sim.velocities
        q = self.sim.data.qpos[p[:6]].copy()
        dq = self.sim.data.qvel[v[:6]].copy()
        tau = self.sim.data.qfrc_actuator[v[:6]].copy()
        health = []
        for idx, name in enumerate(JOINTS):
            health.append(JointHealth(
                name=name,
                can_id=idx + 1,
                motor_type="RS06" if idx < 3 else "RS00",
                verified=True,
                online=True,
                q_rad=float(q[idx]),
                dq_rad_s=float(dq[idx]),
                torque_nm=float(tau[idx]),
                shadow_torque_nm=float(tau[idx]),
                temp_c=28.0,
                mode="SIM",
                faults=(),
                max_gap_ms=4.0,
            ))
        health.append(JointHealth(
            name="gripper",
            can_id=7,
            motor_type="RS00",
            verified=True,
            online=True,
            q_rad=float(self.sim.data.qpos[p[6]]),
            dq_rad_s=float(self.sim.data.qvel[v[6]]),
            torque_nm=float(self.sim.data.qfrc_actuator[v[6]]),
            shadow_torque_nm=float(self.sim.data.qfrc_actuator[v[6]]),
            temp_c=28.0,
            mode="SIM",
            faults=(),
            max_gap_ms=4.0,
        ))
        p99 = float(np.percentile(self._lat_window, 99)) if self._lat_window else 0.0
        return SessionTelemetry(
            time_s=float(self.sim.data.time),
            mode=self.mode,
            controller_mode=self.sim.controller_mode,
            safety_profile=BringupProfile.LOW_ENERGY_HAC,
            running=self.running,
            busy=self.busy,
            soft_stopped=self.soft_stopped,
            can_tx_enabled=False,
            status_text=self.status_text,
            q=q,
            dq=dq,
            q_ref=self.sim.reference.copy(),
            torque=tau,
            shadow_torque=tau,
            gripper_m=float(self.sim.data.qpos[p[6]]),
            gripper_target_m=float(self.sim.target[6]),
            estimated_payload_kg=float(self.sim.estimated_payload_kg),
            loop_p99_us=p99,
            bus_load_pct=0.0,
            max_temp_c=28.0,
            joint_health=tuple(health),
            cameras_live={"overview_3d": True, "overhead": True, "wrist": True},
        )

    def render_view(self, view: str, *, depth: bool = False) -> np.ndarray:
        camera = {"overview_3d": self.overview_cam, "overhead": "overhead_rgb", "wrist": "wrist_rgb"}[view]
        self.renderer.update_scene(self.sim.data, camera=camera)
        if depth:
            self.renderer.enable_depth_rendering()
            raw = self.renderer.render().astype(np.float32, copy=False)
            self.renderer.disable_depth_rendering()
            min_m, max_m = (0.07, 0.50) if view == "wrist" else (0.20, 2.00)
            return render_depth_colormap(raw, min_m=min_m, max_m=max_m)
        return self.renderer.render().copy()

    def close(self) -> None:
        self.running = False
        self.renderer.close()


def _encode_loopback_feedback(motor_id: int, motor_type: str, q: float, dq: float, tau: float,
                              temp_c: float, timestamp: float, fault_mask: int = 0) -> CanFrame:
    lim = MOTOR_LIMITS[motor_type]
    data2 = (int(MotorMode.RUN) << 14) | (fault_mask << 8) | motor_id
    arb_id = encode_extended_id(CommType.FEEDBACK, data2, 0xFD)
    q_u16 = max(0, min(MAX_CODE, round((q + lim["q"]) * MAX_CODE / (2.0 * lim["q"]))))
    dq_u16 = max(0, min(MAX_CODE, round((dq + lim["dq"]) * MAX_CODE / (2.0 * lim["dq"]))))
    tau_u16 = max(0, min(MAX_CODE, round((tau + lim["tau"]) * MAX_CODE / (2.0 * lim["tau"]))))
    payload = struct.pack(">HHHH", q_u16, dq_u16, tau_u16, round(temp_c * 10.0))
    return CanFrame(timestamp=timestamp, arbitration_id=arb_id, data=payload, is_extended=True)


class HardwareSession:
    """Unified 250 Hz Hardware / Loopback session with CANable + RealSense + 3D Digital Twin."""

    def __init__(
        self,
        mode: SessionMode,
        hw_config_path: Path = DEFAULT_CONFIG_PATH,
        cam_config_path: Path = DEFAULT_CAMERA_CONFIG_PATH,
        controller_mode: str = "hac_de",
        *,
        position_monitor: bool = False,
        axis_jog_enabled: bool = False,
    ):
        if mode not in (SessionMode.HW_LOOPBACK, SessionMode.REAL_HARDWARE):
            raise ValueError(f"HardwareSession requires HW_LOOPBACK or REAL_HARDWARE, got {mode}")
        self.mode = mode
        self.position_monitor = position_monitor and mode == SessionMode.REAL_HARDWARE
        self.axis_jog_enabled = axis_jog_enabled and self.position_monitor
        self._jog_cancel = threading.Event()
        self._jog_request: tuple[HardwareConfig, int, int, JogController, np.ndarray, float] | None = None
        self._hold_commands: deque[tuple] = deque()
        self._hold_ctrl: AxisHoldController | None = None
        self._held_axes: tuple[int, ...] = ()
        self._gripper_held: bool = False
        self._gripper_goal_m: float | None = None
        self._hold_controller_kind: JogController | None = None
        self._held_goals: dict[int, float] = {}
        self._passive_poll_cursor = 0
        self._last_hold_poll_t = -1.0
        self._last_hold_sample_t = -1.0
        self._jog_busy = False
        self._jog_blocked = False
        self._jog_message = ""
        self._axis_fault_reasons: list[str] = [""] * 7
        self._next_position_poll = 0.0
        self._encoder_cycle = np.full(7, np.nan)
        self.hw_config_path = Path(hw_config_path)
        self.cam_config_path = Path(cam_config_path)
        self.hw_config: HardwareConfig = load_hw_config(self.hw_config_path)
        self.cam_config: DualCameraConfig = load_camera_config(self.cam_config_path)
        # Always force PASSIVE_ONLY on startup for hardware safety!
        self.hw_config = replace(
            self.hw_config,
            profile=BringupProfile.PASSIVE_ONLY,
            safety=profile_limits(BringupProfile.PASSIVE_ONLY),
        )
        self.gripper_cfg = GripperHardwareConfig.from_bringup(self.hw_config.gripper)

        # Digital Twin (read-only MuJoCo mirror) + Loopback plant when in HW_LOOPBACK mode.
        self._twin = GraspSimulation(controller_mode="position")
        self._twin.reset(HOME)
        self.limits = self._twin.limits.copy()
        self.renderer = mj.Renderer(self._twin.model, width=640, height=480)
        self.overview_cam = _make_overview_camera()

        # MuJoCo-independent Pinocchio + C++17 HAC DE core.
        damping = SIM_DAMPING if mode == SessionMode.HW_LOOPBACK else None
        self._nominal, self._unit = make_pinocchio_pair(damping=damping)
        self._hac_backend, self.locked_hac_sha = load_locked_hac_de(unit_dynamics=self._unit, damping=damping)
        self._jog_hac = load_locked_hac_de(core=self._hac_backend.core)[0] if self.position_monitor else None
        self._pos_backend = PositionServo()
        self.controller_mode = controller_mode if controller_mode in ("position", "hac_de") else "hac_de"
        self._loop = ArmLoop(
            self._nominal.bounds,
            self._nominal,
            self._hac_backend if self.controller_mode == "hac_de" else self._pos_backend,
        )

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._bus = None
        self._bus_error: str | None = None
        self.virtual_plant: VirtualCanPlant | None = None
        self._running = True
        self._soft_stopped = False
        self._fault_reason: str | None = None
        self._last_error: str | None = None
        self._start_t = time.monotonic()
        self._last_time = 0.0

        self._q = HOME.copy()
        self._dq = np.zeros(6, dtype=np.float64)
        self._q_ref = HOME.copy()
        self._dq_ref = np.zeros(6, dtype=np.float64)
        self._last_ref_t: float | None = None
        self._target = np.r_[HOME, 0.0]
        self._tau_measured = np.zeros(6, dtype=np.float64)
        self._tau_shadow = np.zeros(6, dtype=np.float64)
        self._tau_prev_cmd = np.zeros(6, dtype=np.float64)
        self._gripper_m = 0.0
        self._gripper_dq = 0.0
        self._gripper_tau = 0.0
        self._gripper_motor_tau_nm = 0.0
        self.torque_budget: TorqueBudget = TorqueBudget.NOMINAL
        self._temps = np.full(7, 30.0, dtype=np.float64)
        self._modes = ["OFFLINE"] * 7
        self._faults: list[tuple[str, ...]] = [() for _ in range(7)]
        self._online = [False] * 7
        self._last_rx_ts: list[float | None] = [None] * 7
        self._last_rx_host_ts: list[float | None] = [None] * 7
        self._max_gap_ms = np.zeros(7, dtype=np.float64)
        self._lat_window: deque[float] = deque(maxlen=250)
        self._sample_queue: deque[Sample] = deque(maxlen=200)
        self._steps_since_sample = 0
        self._frames_in_window = 0
        self._bus_load_pct = 0.0

        # Optional live RealSense cameras (only opened in REAL_HARDWARE mode if serials/devices exist).
        self._rs_cams: dict[str, RealSenseCamera] = {}
        self._latest_cam_rgb: dict[str, np.ndarray] = {}
        self._latest_cam_depth: dict[str, np.ndarray] = {}
        self._cam_thread: threading.Thread | None = None

        self._open_transport()
        if self.mode == SessionMode.REAL_HARDWARE:
            self._try_open_real_cameras()

        self._worker = threading.Thread(target=self._control_thread, name=f"b601-{mode.value}", daemon=True)
        self._worker.start()

    def _open_transport(self) -> None:
        if self.mode == SessionMode.HW_LOOPBACK:
            self.virtual_plant = VirtualCanPlant(self.hw_config, self.gripper_cfg, twin=self._twin)
            self._bus = VirtualCanBus(self.virtual_plant, read_only=True)
            self._bus_error = None
            return
        try:
            self._bus = SocketCanBus(self.hw_config.interface, read_only=True, timeout=0.002)
            self._bus_error = None
        except OSError as exc:
            self._bus = None
            self._bus_error = f"Chưa mở được {self.hw_config.interface} ({exc})"

    def _try_open_real_cameras(self) -> None:
        try:
            bridge = NativeRealSense()
            devices = bridge.list_devices()
        except Exception:
            return
        if not devices:
            return
        by_serial = {d.serial: d for d in devices}
        for key, cam_cfg in (("wrist", self.cam_config.wrist), ("overhead", self.cam_config.overhead)):
            chosen_serial = cam_cfg.serial
            if not chosen_serial:
                match = next((d.serial for d in devices if d.inferred_model == cam_cfg.model), "")
                chosen_serial = match
            if chosen_serial and chosen_serial in by_serial:
                try:
                    cam = RealSenseCamera(replace(cam_cfg, serial=chosen_serial), bridge=bridge)
                    cam.open()
                    self._rs_cams[key] = cam
                except Exception:
                    continue
        if self._rs_cams:
            self._cam_thread = threading.Thread(target=self._camera_loop, name="b601-realsense", daemon=True)
            self._cam_thread.start()

    def _camera_loop(self) -> None:
        while not self._stop_event.is_set():
            for key, cam in list(self._rs_cams.items()):
                try:
                    frame = cam.grab(timeout_ms=250)
                except Exception:
                    continue
                with self._lock:
                    self._latest_cam_rgb[key] = frame.rgb
                    self._latest_cam_depth[key] = frame.depth_m
            time.sleep(0.01)

    def reload_hw_config(self) -> tuple[bool, str]:
        fresh = load_hw_config(self.hw_config_path)
        with self._lock:
            if self._jog_busy or self._held_axes or self._gripper_held or self._hold_commands:
                return False, "Hãy Disable tất cả động cơ trước khi áp dụng cấu hình mới"
            # Preserve active profile if still passive, otherwise reset to PASSIVE_ONLY on reload.
            self.hw_config = replace(
                fresh,
                profile=BringupProfile.PASSIVE_ONLY,
                safety=profile_limits(BringupProfile.PASSIVE_ONLY),
            )
            self.gripper_cfg = GripperHardwareConfig.from_bringup(self.hw_config.gripper)
            if self.position_monitor:
                self._last_rx_host_ts[:] = [None] * 7
                self._online[:] = [False] * 7
                self._encoder_cycle.fill(np.nan)
            if self.virtual_plant is not None:
                self.virtual_plant.update_config(self.hw_config, self.gripper_cfg)
            return True, "Đã nạp lại cấu hình phần cứng mới"

    def _effective_tx_configs(self) -> tuple[HardwareConfig, GripperHardwareConfig]:
        if self.mode == SessionMode.HW_LOOPBACK:
            # In loopback simulation only, allow TX frame encoding even when disk config is unverified.
            verified_joints = tuple(replace(j, verified=True) for j in self.hw_config.joints)
            g_cfg = replace(self.gripper_cfg, verified=True)
            hw_cfg = replace(self.hw_config, joints=verified_joints, gripper=replace(self.hw_config.gripper, verified=True))
            return hw_cfg, g_cfg
        return self.hw_config, self.gripper_cfg

    def _send_enable_frames(self) -> None:
        if self._bus is None or self._bus.read_only:
            return
        t_rel = time.monotonic() - self._start_t
        for j in self.hw_config.joints:
            arb_id, payload = encode_enable(j.can_id, self.hw_config.host_id)
            self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))
        if self.hw_config.gripper_enabled and (self.gripper_cfg.verified or self.mode == SessionMode.HW_LOOPBACK):
            arb_id, payload = encode_enable(self.gripper_cfg.can_id, self.hw_config.host_id)
            self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))

    def _send_stop_frames(self) -> None:
        if self._bus is None or self._bus.read_only:
            return
        t_rel = time.monotonic() - self._start_t
        for j in self.hw_config.joints:
            arb_id, payload = encode_stop(j.can_id, self.hw_config.host_id)
            self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))
        if self.hw_config.gripper_enabled and (self.gripper_cfg.verified or self.mode == SessionMode.HW_LOOPBACK):
            arb_id, payload = encode_stop(self.gripper_cfg.can_id, self.hw_config.host_id)
            self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))

    def can_unlock_profile(self, target_profile: BringupProfile) -> tuple[bool, str]:
        if target_profile == BringupProfile.PASSIVE_ONLY:
            return True, "Chế độ chỉ đọc luôn được phép"
        if self.position_monitor:
            return False, "Chế độ quan sát chỉ đọc góc encoder"
        if self.mode == SessionMode.REAL_HARDWARE and target_profile == BringupProfile.BENCH_SINGLE_AXIS:
            return False, "Dùng thẻ Nhích khớp thật để chọn riêng một khớp"
        with self._lock:
            if self.mode == SessionMode.REAL_HARDWARE and self._bus is None:
                return False, f"Chưa kết nối được giao diện CAN {self.hw_config.interface}"
            offline = [self.hw_config.joints[i].name for i in range(6) if not self._online[i]]
            if offline:
                return False, f"Thiếu phản hồi CAN từ: {', '.join(offline)}"
            unverified = [j.name for j in self.hw_config.joints if not j.verified]
            if unverified and self.mode == SessionMode.REAL_HARDWARE:
                return False, f"Chưa xác minh chiều dấu/zero: {', '.join(unverified)}"
            faulty = [self.hw_config.joints[i].name for i in range(6) if self._faults[i]]
            if faulty:
                return False, f"Đang có cờ lỗi motor tại: {', '.join(faulty)}"
            hot = [self.hw_config.joints[i].name for i in range(6) if self._temps[i] >= self.hw_config.safety.max_temp_c]
            if hot:
                return False, f"Quá nhiệt tại: {', '.join(hot)}"
        return True, "Đủ điều kiện mở khóa nấc an toàn"

    def set_safety_profile(self, target_profile: BringupProfile, *, operator_confirmed: bool = False) -> tuple[bool, str]:
        if self.position_monitor:
            return self.can_unlock_profile(target_profile)
        if target_profile == BringupProfile.PASSIVE_ONLY:
            with self._lock:
                self._send_stop_frames()
                self.hw_config = replace(
                    self.hw_config,
                    profile=BringupProfile.PASSIVE_ONLY,
                    safety=profile_limits(BringupProfile.PASSIVE_ONLY),
                )
                self._fault_reason = None
                if self._bus is not None:
                    self._bus.read_only = True
            return True, "Đã chuyển về chế độ Chỉ đọc (Passive Only)"

        if not operator_confirmed:
            return False, "Cần xác nhận hộp thoại an toàn trước khi mở khóa cấp lực"
        ok, reason = self.can_unlock_profile(target_profile)
        if not ok:
            return False, reason
        with self._lock:
            limits = profile_limits(target_profile)
            self.hw_config = replace(
                self.hw_config,
                profile=target_profile,
                safety=limits,
            )
            # Sync target to current measured position and seed previous torque with static gravity.
            self._target[:6] = self._q.copy()
            self._q_ref[:] = self._q.copy()
            self._dq_ref[:] = 0.0
            self._last_ref_t = None
            hold_cap = np.asarray(limits.damped_hold_torque_limit_nm, dtype=np.float64)
            self._tau_prev_cmd = np.clip(self._nominal.gravity(self._q), -hold_cap, hold_cap)
            self._soft_stopped = False
            self._fault_reason = None
            if self._bus is not None:
                self._bus.read_only = False
                self._send_enable_frames()
        return True, f"Đã mở khóa profile {target_profile.value} (đã đồng bộ điểm đặt = góc đo)"

    def set_controller(self, mode: str) -> None:
        if mode not in ("position", "hac_de"):
            raise ValueError(f"unsupported controller mode: {mode}")
        with self._lock:
            self.controller_mode = mode
            backend = self._hac_backend if mode == "hac_de" else self._pos_backend
            if mode == "hac_de" and self._hac_backend.observer is not None:
                self._hac_backend.observer.reset()
            self._loop = ArmLoop(self._nominal.bounds, self._nominal, backend)

    def set_torque_budget(self, budget: TorqueBudget) -> tuple[bool, str]:
        with self._lock:
            if self._held_axes or self._gripper_held or self._hold_ctrl is not None or self._hold_commands:
                return False, "Hãy Disable tất cả động cơ trước khi đổi giới hạn mô-men"
            self.torque_budget = TorqueBudget(budget)
        label = "Peak tối đa (36 / 14 N·m)" if self.torque_budget == TorqueBudget.PEAK else "Nominal (11 / 5 N·m)"
        return True, f"Đã chọn giới hạn mô-men: {label}"

    def set_running(self, running: bool) -> None:
        with self._lock:
            self._running = bool(running)
            if self._running:
                self._soft_stopped = False

    def set_target(self, values_7: np.ndarray) -> None:
        vals = np.clip(np.asarray(values_7, dtype=np.float64), *self.limits.T)
        with self._lock:
            self._target[:] = vals
            self._soft_stopped = False

    def sync_target_to_measured(self) -> np.ndarray:
        with self._lock:
            self._target[:6] = self._q.copy()
            self._target[6] = self._gripper_m
            self._q_ref[:] = self._q.copy()
            self._dq_ref[:] = 0.0
            return self._target.copy()

    def soft_stop(self) -> None:
        """Engage damped_hold immediately without blind torque cut."""
        if self.position_monitor:
            self.cancel_axis_jog()
            return
        with self._lock:
            self._soft_stopped = True
            self._target[:6] = self._q.copy()
            self._q_ref[:] = self._q.copy()
            self._dq_ref[:] = 0.0

    def reset(self) -> None:
        with self._lock:
            self._soft_stopped = False
            self._fault_reason = None
            self._dq_ref[:] = 0.0
            self._last_ref_t = None
            if self.mode == SessionMode.HW_LOOPBACK:
                self._twin.reset(HOME)
                self._q[:] = HOME
                self._dq[:] = 0.0
                self._target[:] = np.r_[HOME, 0.0]
                self._q_ref[:] = HOME
                self._tau_measured[:] = self._nominal.gravity(HOME)
                self._tau_prev_cmd[:] = self._tau_measured
                self._last_rx_ts = [None] * 7
                self._last_rx_host_ts = [None] * 7
                if self.virtual_plant is not None:
                    self.virtual_plant._delay_queue.clear()
                    self.virtual_plant._cmd_torque_urdf[:] = 0.0
                if self._hac_backend.observer is not None:
                    self._hac_backend.observer.reset()
            else:
                self._target[:6] = self._q.copy()
                self._q_ref[:] = self._q.copy()

    def _compute_damped_hold(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        grav = self._nominal.gravity(q)
        kd = np.asarray(self.hw_config.safety.damped_hold_kd, dtype=np.float64)
        tau = grav - kd * dq
        cap = np.asarray(self.hw_config.safety.damped_hold_torque_limit_nm, dtype=np.float64)
        if np.all(cap == 0.0):
            return grav - kd * dq
        return np.clip(tau, -cap, cap)

    def _control_thread(self) -> None:
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            if now < next_tick:
                time.sleep(min(0.001, next_tick - now))
                continue
            next_tick += CONTROL_PERIOD
            if next_tick < now - 0.02:
                next_tick = now + CONTROL_PERIOD

            t_rel = now - self._start_t
            with self._lock:
                id_to_idx = {j.can_id: idx for idx, j in enumerate(self.hw_config.joints)}
            try:
                if self.mode == SessionMode.HW_LOOPBACK:
                    self._step_loopback(t_rel)
                elif self.position_monitor:
                    if not self._service_axis_hold(t_rel, id_to_idx):
                        self._step_position_monitor(t_rel, id_to_idx)
                else:
                    self._step_real_hardware(t_rel, id_to_idx)
            except Exception as exc:
                with self._lock:
                    self._last_error = f"{type(exc).__name__}: {exc}"
                    self._fault_reason = "control_exception"
                    self._soft_stopped = True

    def _jog_readiness_locked(self, axis: int, controller: JogController) -> tuple[bool, str]:
        if not self.axis_jog_enabled or not 0 <= axis < 6:
            return False, "Mở chế độ điều khiển để thao tác J1–J6"
        if self._jog_blocked:
            return False, self._jog_message
        if self._held_axes and self._hold_controller_kind is not None and controller != self._hold_controller_kind:
            return False, "Disable J1–J6 để đổi bộ điều khiển"
        joint = self.hw_config.joints[axis]
        if not joint.verified:
            return False, f"J{axis + 1} chưa xác minh dấu và zero"
        if self._bus_error:
            return False, self._bus_error
        if self._faults[axis]:
            return False, f"J{axis + 1} có lỗi: {', '.join(self._faults[axis])}"
        if self._temps[axis] >= self.hw_config.safety.max_temp_c:
            return False, f"J{axis + 1} quá nhiệt ({self._temps[axis]:.1f}°C)"
        axes = range(6) if controller == JogController.HAC_DE else (axis,)
        if controller == JogController.HAC_DE and any(not self.hw_config.joints[i].verified for i in axes):
            return False, "HAC DE cần dấu và zero đã xác minh của cả sáu khớp"
        now = time.monotonic() - self._start_t
        held_set = set(self._held_axes)
        for i in axes:
            if i in held_set:
                continue
            stamp = self._last_rx_host_ts[i]
            if self._bus is None or stamp is None or now - stamp > POSITION_STALE_S:
                return False, f"J{i + 1} chưa có encoder mới"
        if axis in held_set:
            goal_deg = math.degrees(self._held_goals.get(axis, self._q[axis]))
            return True, f"ENABLED · đích {goal_deg:+.1f}°"
        return True, f"DISABLED · sẵn sàng Enable"

    def _gripper_readiness_locked(self) -> tuple[bool, str]:
        if not self.axis_jog_enabled:
            return False, "Đang ở chế độ chỉ đọc"
        if self._jog_blocked:
            return False, self._jog_message
        if not self.hw_config.gripper_enabled:
            return False, "Kẹp J7 đang tắt trong cấu hình"
        if not self.gripper_cfg.verified:
            return False, "Kẹp J7 chưa xác minh dấu và zero"
        if self._bus_error:
            return False, self._bus_error
        if self._faults[6]:
            return False, f"Kẹp J7 có lỗi: {', '.join(self._faults[6])}"
        if self._temps[6] >= self.hw_config.safety.max_temp_c:
            return False, f"Kẹp J7 quá nhiệt ({self._temps[6]:.1f}°C)"
        if not self._gripper_held:
            now = time.monotonic() - self._start_t
            stamp = self._last_rx_host_ts[6]
            if self._bus is None or stamp is None or now - stamp > POSITION_STALE_S:
                return False, "Kẹp J7 chưa có encoder mới"
            return True, "DISABLED · sẵn sàng Enable"
        goal_mm = (self._gripper_goal_m if self._gripper_goal_m is not None else self._gripper_m) * 1000.0
        return True, f"ENABLED · đích {goal_mm:.1f} mm"

    def axis_jog_state(self, axis: int, controller: JogController = JogController.CSP) -> tuple[bool, bool, str]:
        with self._lock:
            if axis == 6:
                ready, message = self._gripper_readiness_locked()
            else:
                ready, message = self._jog_readiness_locked(axis, controller)
            holding_any = bool(self._held_axes) or self._gripper_held or bool(self._hold_commands)
            return ready, holding_any, message

    def held_axes_info(self) -> tuple[tuple[int, ...], JogController | None, dict[int, float]]:
        with self._lock:
            return self._held_axes, self._hold_controller_kind, dict(self._held_goals)

    def select_axis_jog(self, enabled: bool) -> bool:
        """Toggle the bench hold workflow; disabling cleanly releases any held axes."""
        with self._lock:
            if self._jog_hac is None or self._jog_blocked:
                return False
            if not enabled and (self._held_axes or self._gripper_held or self._hold_ctrl is not None):
                self._hold_commands.append(("release_all",))
            self.axis_jog_enabled = enabled
            return True

    def _enqueue_hold_target_locked(self, axis: int, target_rad: float, controller: JogController,
                                    label: str, *, auto_enable: bool = True) -> tuple[bool, str]:
        if axis in self._held_axes:
            self._held_goals[axis] = target_rad
        self._jog_cancel.clear()
        if self._hold_commands and self._hold_commands[-1][:2] == ("target", axis):
            self._hold_commands.pop()
        self._hold_commands.append(("target", axis, target_rad, controller, auto_enable))
        self._jog_message = f"{label} · J{axis + 1} → {math.degrees(target_rad):+.1f}°"
        return True, self._jog_message

    def enable_axis(self, axis: int, *, operator_confirmed: bool,
                    controller: JogController | None = None) -> tuple[bool, str]:
        if not operator_confirmed:
            return False, "Cần xác nhận an toàn trước khi Enable động cơ"
        if axis == 6:
            with self._lock:
                ready, message = self._gripper_readiness_locked()
                if not ready:
                    return False, message
                if self._gripper_held:
                    return True, message
                self._jog_cancel.clear()
                self._axis_fault_reasons[6] = ""
                self._hold_commands.append(("enable_gripper",))
                self._jog_message = "Đang Enable Kẹp J7 (CSP)..."
                return True, self._jog_message
        if not 0 <= axis < 6:
            return False, "Trục không hợp lệ"
        with self._lock:
            if controller is None:
                controller = self._hold_controller_kind or (
                    JogController.HAC_DE if self.controller_mode == "hac_de" else JogController.CSP
                )
            if controller not in (JogController.CSP, JogController.HAC_DE):
                return False, "Bộ điều khiển không hợp lệ"
            ready, message = self._jog_readiness_locked(axis, controller)
            if not ready:
                return False, message
            if axis in self._held_axes:
                return True, message
            self._jog_cancel.clear()
            self._axis_fault_reasons[axis] = ""
            if not any(c[:2] == ("enable", axis) for c in self._hold_commands):
                self._hold_commands.append(("enable", axis, controller))
            label = "HAC DE" if controller == JogController.HAC_DE else "CSP"
            self._jog_message = f"Đang Enable J{axis + 1} ({label})..."
            return True, self._jog_message

    def enable_all_axes(self, *, operator_confirmed: bool,
                        controller: JogController | None = None) -> tuple[bool, str]:
        if not operator_confirmed:
            return False, "Cần xác nhận an toàn trước khi Enable tất cả khớp"
        with self._lock:
            if controller is None:
                controller = self._hold_controller_kind or (
                    JogController.HAC_DE if self.controller_mode == "hac_de" else JogController.CSP
                )
            if controller not in (JogController.CSP, JogController.HAC_DE):
                return False, "Bộ điều khiển không hợp lệ"
            for i in range(6):
                ready, message = self._jog_readiness_locked(i, controller)
                if not ready:
                    return False, message
            self._jog_cancel.clear()
            for i in range(6):
                self._axis_fault_reasons[i] = ""
            self._hold_commands.append(("enable_all", controller))
            label = "HAC DE" if controller == JogController.HAC_DE else "CSP"
            self._jog_message = f"Đang Enable cả 6 khớp J1–J6 ({label})..."
            return True, self._jog_message

    def disable_axis(self, axis: int) -> tuple[bool, str]:
        with self._lock:
            if axis == 6:
                if self._gripper_held or self._hold_ctrl is not None or self._hold_commands:
                    self._hold_commands.append(("disable_gripper",))
                    return True, "Đang Disable (STOP) Kẹp J7..."
                return False, "Kẹp J7 đang DISABLED"
            if axis in self._held_axes or self._hold_ctrl is not None or self._hold_commands:
                self._hold_commands.append(("release_axis", int(axis)))
                return True, f"Đang Disable (STOP) J{axis + 1}..."
            return False, f"J{axis + 1} đang DISABLED"

    def disable_all_axes(self) -> tuple[bool, str]:
        self.release_all_axes()
        return True, "Đang STOP · Disable tất cả động cơ"

    def hold_motion(self) -> tuple[bool, str]:
        self.freeze_held_axes()
        return True, "Đã dừng chuyển động — giữ nguyên trạng thái ENABLED"

    def request_axis_target(self, axis: int, target_deg: float, *, operator_confirmed: bool,
                            controller: JogController = JogController.CSP,
                            auto_enable: bool = True) -> tuple[bool, str]:
        if controller not in (JogController.CSP, JogController.HAC_DE):
            return False, "Bộ điều khiển không hợp lệ"
        if not math.isfinite(target_deg):
            return False, "Góc đích không hợp lệ"
        with self._lock:
            ready, message = self._jog_readiness_locked(axis, controller)
            if not ready:
                return False, message
            if not operator_confirmed:
                return False, "Cần xác nhận điều kiện giá đỡ"
            if not auto_enable and axis not in self._held_axes:
                return False, f"J{axis + 1} đang DISABLED — hãy bấm Enable trước khi điều khiển"
            joint = self.hw_config.joints[axis]
            target_rad = float(min(max(math.radians(target_deg), joint.lower_rad), joint.upper_rad))
            label = "HAC DE" if controller == JogController.HAC_DE else "Servo CSP"
            return self._enqueue_hold_target_locked(axis, target_rad, controller, label, auto_enable=auto_enable)

    def request_axis_jog(self, axis: int, direction: int, *, operator_confirmed: bool,
                         controller: JogController = JogController.CSP,
                         step_deg: float = 1.0, auto_enable: bool = True) -> tuple[bool, str]:
        if controller not in (JogController.CSP, JogController.HAC_DE):
            return False, "Bộ điều khiển nhích không hợp lệ"
        if not math.isfinite(step_deg) or not (MIN_STEP_DEG - 1e-9 <= step_deg <= HOLD_STEP_MAX_DEG + 1e-9):
            return False, f"Bước nhích phải trong khoảng {MIN_STEP_DEG}–{HOLD_STEP_MAX_DEG:g}°"
        with self._lock:
            ready, message = self._jog_readiness_locked(axis, controller)
            if not ready:
                return False, message
            if not operator_confirmed or direction not in (-1, 1):
                return False, "Cần xác nhận điều kiện giá đỡ và chọn chiều nhích"
            if not auto_enable and axis not in self._held_axes:
                return False, f"J{axis + 1} đang DISABLED — hãy bấm Enable trước khi điều khiển"
            joint = self.hw_config.joints[axis]
            base_rad = self._held_goals[axis] if axis in self._held_goals else float(self._q[axis])
            target_rad = float(min(max(base_rad + direction * math.radians(step_deg), joint.lower_rad), joint.upper_rad))
            label = "HAC DE" if controller == JogController.HAC_DE else "Servo CSP"
            return self._enqueue_hold_target_locked(axis, target_rad, controller, label, auto_enable=auto_enable)

    def request_gripper_target(self, opening_mm: float, *, operator_confirmed: bool,
                               auto_enable: bool = False) -> tuple[bool, str]:
        if not math.isfinite(opening_mm):
            return False, "Hành trình kẹp đích không hợp lệ"
        with self._lock:
            ready, message = self._gripper_readiness_locked()
            if not ready:
                return False, message
            if not operator_confirmed:
                return False, "Cần xác nhận an toàn trước khi điều khiển Kẹp J7"
            if not auto_enable and not self._gripper_held:
                return False, "Kẹp J7 đang DISABLED — hãy bấm Enable trước khi điều khiển"
            max_mm = self.gripper_cfg.max_opening_per_finger_m * 1000.0
            clamped_mm = float(min(max(opening_mm, 0.0), max_mm))
            opening_m = clamped_mm / 1000.0
            if self._gripper_held:
                self._gripper_goal_m = opening_m
            self._jog_cancel.clear()
            if self._hold_commands and self._hold_commands[-1][0] == "gripper_target":
                self._hold_commands.pop()
            self._hold_commands.append(("gripper_target", opening_m, auto_enable))
            self._jog_message = f"Kẹp J7 → {clamped_mm:.1f} mm"
            return True, self._jog_message

    def request_gripper_jog(self, direction: int, step_mm: float = 2.0, *, operator_confirmed: bool,
                            auto_enable: bool = False) -> tuple[bool, str]:
        if direction not in (-1, 1) or not math.isfinite(step_mm) or not (0.1 - 1e-9 <= step_mm <= 25.0 + 1e-9):
            return False, "Bước kẹp phải trong khoảng 0.1–25 mm"
        with self._lock:
            base_m = self._gripper_goal_m if (self._gripper_held and self._gripper_goal_m is not None) else self._gripper_m
        return self.request_gripper_target(
            base_m * 1000.0 + direction * step_mm,
            operator_confirmed=operator_confirmed,
            auto_enable=auto_enable,
        )

    def clear_lockout_and_reconnect(self) -> tuple[bool, str]:
        with self._lock:
            if self._held_axes or self._gripper_held or self._hold_ctrl is not None:
                return False, "Hãy Disable tất cả động cơ trước khi xóa khóa"
            self._jog_blocked = False
            self._bus_error = None
            self._jog_message = ""
            self._fault_reason = None
            self._axis_fault_reasons[:] = [""] * 7
            need_open = self._bus is None
        if need_open:
            self._open_transport()
        with self._lock:
            if self._bus_error:
                return False, self._bus_error
        return True, "Đã xóa khóa an toàn và sẵn sàng kết nối CAN"

    def freeze_held_axes(self) -> None:
        with self._lock:
            self._jog_cancel.set()
            if self._held_axes or self._gripper_held or self._hold_ctrl is not None or self._hold_commands:
                self._hold_commands.append(("freeze",))

    def release_axis(self, axis: int) -> None:
        self.disable_axis(axis)

    def release_all_axes(self) -> None:
        with self._lock:
            if self._held_axes or self._gripper_held or self._hold_ctrl is not None or self._hold_commands:
                self._hold_commands.append(("release_all",))

    def cancel_axis_jog(self) -> None:
        self.freeze_held_axes()

    def _service_axis_jog(self) -> bool:
        with self._lock:
            id_to_idx = {j.can_id: idx for idx, j in enumerate(self.hw_config.joints)}
        return self._service_axis_hold(time.monotonic() - self._start_t, id_to_idx)

    def _build_hold_hac_loop(self, cfg: HardwareConfig) -> ArmLoop:
        bounds = self._nominal.bounds.copy()
        bounds[:, 0] = np.maximum(bounds[:, 0], [j.lower_rad for j in cfg.joints]) - HOLD_REST_MARGIN_RAD
        bounds[:, 1] = np.minimum(bounds[:, 1], [j.upper_rad for j in cfg.joints]) + HOLD_REST_MARGIN_RAD
        return ArmLoop(bounds, self._nominal, self._jog_hac)

    def _handle_passive_frame(self, frame: CanFrame, t_rel: float, slots: dict[int, int],
                              cfg: HardwareConfig, gripper: GripperHardwareConfig) -> int | None:
        if frame.is_error or not frame.is_extended or len(frame.data) != 8:
            return None
        comm, source, host = decode_extended_id(frame.arbitration_id)
        index, angle = struct.unpack("<H2xf", frame.data)
        if not (comm == CommType.PARAM_READ and source in slots and host == cfg.host_id
                and index == 0x7019 and math.isfinite(angle)):
            return None
        idx = slots[source]
        with self._lock:
            if idx < 6:
                joint = cfg.joints[idx]
                self._q[idx] = joint.sign * (angle - joint.zero_offset_rad)
                is_held = idx in self._held_axes
                val = self._q[idx]
            else:
                self._gripper_m = gripper.sign * (angle - gripper.zero_offset_rad) * gripper.pitch_radius_m
                is_held = self._gripper_held
                val = self._gripper_m
            self._last_rx_host_ts[idx] = t_rel
            if not is_held:
                self._modes[idx] = "RESET"
                self._online[idx] = True
            self._encoder_cycle[idx] = val
        return idx

    def _drain_encoder_positions(self, t_rel: float, slots: dict[int, int],
                                 cfg: HardwareConfig, gripper: GripperHardwareConfig) -> dict[int, int]:
        seen: dict[int, int] = {}
        if self._bus is None:
            return seen
        for _ in range(64):
            frame = self._bus.recv(timeout=0.0)
            if frame is None:
                break
            idx = self._handle_passive_frame(frame, t_rel, slots, cfg, gripper)
            if idx is not None:
                seen[idx] = 1
        return seen

    def _service_axis_hold(self, t_rel: float, id_to_idx: dict[int, int]) -> bool:
        with self._lock:
            if self._jog_blocked:
                return True
            if not self._hold_commands and self._hold_ctrl is None:
                return False
            commands = list(self._hold_commands)
            self._hold_commands.clear()
            cfg = self.hw_config
            gripper = self.gripper_cfg
            pose_snapshot = self._q.copy()
            bus = self._bus
            ctrl = self._hold_ctrl
            prev_held = self._held_axes
            prev_gripper_held = self._gripper_held
            default_ctrl = JogController.HAC_DE if self.controller_mode == "hac_de" else JogController.CSP
            slots = dict(id_to_idx)
            if cfg.gripper_enabled:
                slots[cfg.gripper_can_id] = 6

        def mirror(axis: int, feedback, ref_urdf: float) -> None:
            joint = cfg.joints[axis]
            q, dq, torque = motor_to_urdf(
                feedback.q_motor_rad, feedback.dq_motor_rad_s, feedback.torque_motor_nm, joint,
            )
            now_rel = time.monotonic() - self._start_t
            with self._lock:
                self._q[axis], self._dq[axis], self._tau_measured[axis] = q, dq, torque
                self._q_ref[axis] = ref_urdf
                self._last_rx_host_ts[axis] = now_rel
                self._online[axis] = True
                self._temps[axis] = feedback.temp_c
                self._modes[axis] = feedback.mode.name
                self._faults[axis] = feedback.faults

        def mirror_gripper(feedback, opening_m: float) -> None:
            g_pos, g_spd, g_force = motor_to_opening_m(
                feedback.q_motor_rad, feedback.dq_motor_rad_s, feedback.torque_motor_nm, gripper,
            )
            now_rel = time.monotonic() - self._start_t
            with self._lock:
                self._gripper_m, self._gripper_dq, self._gripper_tau = g_pos, g_spd, g_force
                self._gripper_motor_tau_nm = float(gripper.sign * feedback.torque_motor_nm)
                self._target[6] = opening_m
                self._last_rx_host_ts[6] = now_rel
                self._online[6] = True
                self._temps[6] = feedback.temp_c
                self._modes[6] = feedback.mode.name
                self._faults[6] = feedback.faults

        def make_ctrl(controller: JogController) -> AxisHoldController:
            return AxisHoldController(
                bus,
                cfg,
                controller,
                hac_loop_factory=self._build_hold_hac_loop,
                on_unmatched=lambda f: self._handle_passive_frame(
                    f, time.monotonic() - self._start_t, slots, cfg, gripper,
                ),
                torque_budget=self.torque_budget,
            )

        blocked = False
        message: str | None = None
        fault_message: str | None = None
        current_axis: int | None = None
        released_axes: set[int] = set()
        active_warnings: dict[int, str] = {}
        external_faults: dict[int, str] = {}
        try:
            if bus is None:
                raise RuntimeError("Mất giao diện CAN")
            bus.read_only = False
            self._drain_encoder_positions(t_rel, slots, cfg, gripper)

            for cmd in commands:
                op = cmd[0]
                if op == "release_all":
                    released_axes.update(range(7))
                    if ctrl is not None:
                        ctrl.release_all()
                        with self._lock:
                            for ax in prev_held:
                                self._modes[ax] = "RESET"
                            if prev_gripper_held:
                                self._modes[6] = "RESET"
                        ctrl = None
                    message = "Đã STOP · Disable tất cả động cơ"
                elif op == "release_axis":
                    ax = int(cmd[1])
                    released_axes.add(ax)
                    if ctrl is not None and ctrl.release_axis(ax):
                        with self._lock:
                            self._modes[ax] = "RESET"
                        if not ctrl.any_enabled:
                            ctrl = None
                        message = f"Đã Disable (STOP) J{ax + 1}"
                elif op == "disable_gripper":
                    released_axes.add(6)
                    if ctrl is not None and ctrl.disable_gripper():
                        with self._lock:
                            self._modes[6] = "RESET"
                        if not ctrl.any_enabled:
                            ctrl = None
                        message = "Đã Disable (STOP) Kẹp J7"
                elif op == "freeze":
                    if ctrl is not None:
                        ctrl.hold_here()
                        message = "Đã dừng chuyển động — giữ nguyên trạng thái ENABLED"
                elif op == "enable":
                    _, ax, controller = cmd
                    current_axis = int(ax)
                    if ctrl is None:
                        ctrl = make_ctrl(controller)
                    elif ctrl.controller != controller:
                        if not ctrl.held_axes:
                            ctrl.controller = controller
                        else:
                            raise RuntimeError("Disable J1–J6 trước khi đổi bộ điều khiển")
                    goal = ctrl.enable_axis(ax, pose_snapshot, mirror)
                    with self._lock:
                        self._axis_fault_reasons[int(ax)] = ""
                    current_axis = None
                    label = "HAC DE" if controller == JogController.HAC_DE else "CSP"
                    message = f"ENABLED J{ax + 1} ({label}) tại {math.degrees(goal):+.1f}°"
                elif op == "enable_all":
                    _, controller = cmd
                    if ctrl is None:
                        ctrl = make_ctrl(controller)
                    elif ctrl.controller != controller:
                        if not ctrl.held_axes:
                            ctrl.controller = controller
                        else:
                            raise RuntimeError("Disable J1–J6 trước khi đổi bộ điều khiển")
                    for ax in range(6):
                        current_axis = ax
                        ctrl.enable_axis(ax, pose_snapshot, mirror)
                        with self._lock:
                            self._axis_fault_reasons[ax] = ""
                    current_axis = None
                    label = "HAC DE" if controller == JogController.HAC_DE else "CSP"
                    message = f"ENABLED cả 6 khớp J1–J6 ({label})"
                elif op == "enable_gripper":
                    current_axis = 6
                    if ctrl is None:
                        ctrl = make_ctrl(default_ctrl)
                    opening_m = ctrl.enable_gripper(mirror_gripper)
                    with self._lock:
                        self._axis_fault_reasons[6] = ""
                    current_axis = None
                    message = f"ENABLED Kẹp J7 (CSP) tại {opening_m * 1000.0:.1f} mm"
                elif op == "gripper_target":
                    current_axis = 6
                    _, opening_m, auto_enable = cmd
                    if ctrl is None:
                        if not auto_enable:
                            raise RuntimeError("Kẹp (J7) đang DISABLED — hãy bấm Enable trước khi điều khiển")
                        ctrl = make_ctrl(default_ctrl)
                    goal_m = ctrl.set_gripper_goal_m(opening_m, mirror_gripper, auto_enable=auto_enable)
                    current_axis = None
                    message = f"Kẹp J7 · Đích {goal_m * 1000.0:.1f} mm"
                elif op == "target":
                    ax = int(cmd[1])
                    current_axis = ax
                    target_rad = float(cmd[2])
                    controller = cmd[3]
                    auto_enable = bool(cmd[4]) if len(cmd) > 4 else True
                    if ctrl is None:
                        if not auto_enable:
                            raise RuntimeError(f"J{ax + 1} đang DISABLED — hãy bấm Enable trước khi điều khiển")
                        ctrl = make_ctrl(controller)
                    elif ctrl.controller != controller:
                        if not ctrl.held_axes:
                            ctrl.controller = controller
                        else:
                            raise RuntimeError("Disable J1–J6 trước khi đổi bộ điều khiển")
                    goal = ctrl.set_goal(ax, target_rad, pose_snapshot, mirror, auto_enable=auto_enable)
                    current_axis = None
                    label = "HAC DE" if controller == JogController.HAC_DE else "Servo CSP"
                    message = f"{label} · J{ax + 1} → {math.degrees(goal):+.1f}°"

            if ctrl is not None and ctrl.any_enabled:
                with self._lock:
                    pose_snapshot = self._q.copy()
                try:
                    ctrl.step(time.monotonic(), pose_snapshot, mirror, on_gripper_feedback=mirror_gripper)
                except JogLockout as exc:
                    blocked = True
                    ctrl = None
                    message = str(exc)
                    fault_message = message
                except (OSError, ValueError, RuntimeError, PermissionError) as exc:
                    message = str(exc)
                    fault_message = message

                if ctrl is not None:
                    active_warnings = ctrl.axis_warnings()
                    external_faults = ctrl.consume_external_faults()
                    if external_faults and fault_message is None:
                        first_reason = next(iter(external_faults.values()))
                        fault_message = first_reason
                        message = first_reason
                    elif active_warnings and message is None:
                        first_warn = next(iter(active_warnings.values()))
                        message = first_warn

                now_rel = time.monotonic() - self._start_t
                if (not blocked) and now_rel - self._last_hold_poll_t >= 0.015 and hasattr(bus, "request_position"):
                    self._last_hold_poll_t = now_rel
                    held_slots = (set(ctrl.held_axes) | ({6} if ctrl.gripper_held else set())) if ctrl is not None else set()
                    passive_ids = [(mid, slot) for mid, slot in slots.items() if slot not in held_slots]
                    if passive_ids:
                        mid, _ = passive_ids[self._passive_poll_cursor % len(passive_ids)]
                        self._passive_poll_cursor += 1
                        bus.request_position(mid, cfg.host_id)
                if now_rel - self._last_hold_sample_t >= 0.02 - 1e-6:
                    self._last_hold_sample_t = now_rel
                    held_set = set(ctrl.held_axes) if ctrl is not None else set()
                    g_held = ctrl.gripper_held if ctrl is not None else False
                    g_goal = ctrl.gripper_goal_m if ctrl is not None else None
                    with self._lock:
                        self._online = [
                            True if (i in held_set if i < 6 else g_held)
                            else (stamp is not None and now_rel - stamp <= POSITION_STALE_S)
                            for i, stamp in enumerate(self._last_rx_host_ts)
                        ]
                        self._last_time = now_rel
                        q_row = np.array([self._q[i] if self._online[i] else np.nan for i in range(6)], dtype=np.float64)
                        q_ref_row = np.array([self._q_ref[i] if i in held_set else np.nan for i in range(6)], dtype=np.float64)
                        dq_row = np.array([self._dq[i] if i in held_set else np.nan for i in range(6)], dtype=np.float64)
                        tau_row = np.array([self._tau_measured[i] if i in held_set else np.nan for i in range(6)], dtype=np.float64)
                        g_val = self._gripper_m if self._online[6] else np.nan
                        g_ref = float(g_goal) if (g_held and g_goal is not None) else np.nan
                        g_dq = self._gripper_dq if g_held else np.nan
                        g_tau = self._gripper_tau if g_held else np.nan
                        self._sample_queue.append(Sample(
                            now_rel, q_row, q_ref_row, dq_row, tau_row,
                            (g_val, g_ref, g_dq, g_tau),
                        ))
        except JogLockout as exc:
            blocked = True
            ctrl = None
            message = str(exc)
            fault_message = message
        except (OSError, ValueError, RuntimeError, PermissionError) as exc:
            message = str(exc)
            fault_message = message
        except Exception as exc:
            blocked = True
            ctrl = None
            message = f"Lỗi khi giữ vị trí ({type(exc).__name__}). Kiểm tra E-stop và drive"
            fault_message = message

        held_axes = ctrl.held_axes if ctrl is not None else ()
        gripper_held = ctrl.gripper_held if ctrl is not None else False
        if not held_axes and not gripper_held:
            ctrl = None
            if bus is not None:
                bus.read_only = True
        with self._lock:
            self._hold_ctrl = ctrl
            self._held_axes = held_axes
            self._gripper_held = gripper_held
            self._gripper_goal_m = ctrl.gripper_goal_m if ctrl is not None else None
            self._held_goals = ctrl.goals_urdf() if ctrl is not None else {}
            self._hold_controller_kind = ctrl.controller if (ctrl is not None and held_axes) else None
            for ax in released_axes:
                self._axis_fault_reasons[ax] = ""
            held_slots_now = set(held_axes) | ({6} if gripper_held else set())
            for ax in held_slots_now:
                self._axis_fault_reasons[ax] = active_warnings.get(ax, "")
            for ax, ext_reason in external_faults.items():
                self._axis_fault_reasons[ax] = ext_reason
            if fault_message:
                matched_axis = None
                if fault_message.startswith("Kẹp (J7) · "):
                    matched_axis = 6
                else:
                    for i in range(6):
                        if fault_message.startswith(f"J{i + 1} · "):
                            matched_axis = i
                            break
                if matched_axis is not None:
                    self._axis_fault_reasons[matched_axis] = fault_message
                elif current_axis is not None:
                    self._axis_fault_reasons[current_axis] = fault_message
                else:
                    for ax in prev_held:
                        if ax not in held_axes and ax not in released_axes:
                            self._axis_fault_reasons[ax] = fault_message
                    if prev_gripper_held and not gripper_held and 6 not in released_axes:
                        self._axis_fault_reasons[6] = fault_message
            for ax in prev_held:
                if ax not in held_axes:
                    self._dq[ax] = 0.0
                    self._tau_measured[ax] = 0.0
                    if self._modes[ax] != "RESET":
                        self._modes[ax] = "RESET"
            if prev_gripper_held and not gripper_held:
                self._gripper_dq = 0.0
                self._gripper_tau = 0.0
                self._gripper_motor_tau_nm = 0.0
                if self._modes[6] != "RESET":
                    self._modes[6] = "RESET"
            self._jog_busy = bool(held_axes) or gripper_held
            self._jog_blocked = blocked
            if message is not None:
                self._jog_message = message
            if blocked:
                self._online[:] = [False] * 7
                self._bus_error = message
        return True

    def _mirror_joint_positions(self) -> None:
        positions = self._twin.positions
        self._twin.data.qpos[positions[:6]] = np.clip(self._q, *self.limits[:6].T)
        self._twin.data.qpos[positions[6:]] = np.clip(self._gripper_m, *self.limits[6])
        mj.mj_forward(self._twin.model, self._twin.data)

    def _step_position_monitor(self, t_rel: float, id_to_idx: dict[int, int]) -> None:
        if self._bus is None:
            return
        with self._lock:
            cfg = self.hw_config
            gripper = self.gripper_cfg
        slots = dict(id_to_idx)
        if cfg.gripper_enabled:
            slots[cfg.gripper_can_id] = 6

        self._drain_encoder_positions(t_rel, slots, cfg, gripper)

        with self._lock:
            self._online = [
                stamp is not None and t_rel - stamp <= POSITION_STALE_S
                for stamp in self._last_rx_host_ts
            ]
            self._last_time = t_rel
            if t_rel >= self._next_position_poll:
                if np.isfinite(self._encoder_cycle).any() and t_rel - self._next_position_poll <= POSITION_STALE_S:
                    q_sample = np.array([
                        self._encoder_cycle[i] if np.isfinite(self._encoder_cycle[i])
                        else (self._q[i] if self._online[i] else np.nan)
                        for i in range(6)
                    ], dtype=np.float64)
                    g_sample = (
                        self._encoder_cycle[6] if np.isfinite(self._encoder_cycle[6])
                        else (self._gripper_m if self._online[6] else np.nan)
                    )
                    unavailable = np.full(6, np.nan)
                    self._sample_queue.append(Sample(
                        t_rel, q_sample, unavailable, unavailable, unavailable,
                        (g_sample, np.nan, np.nan, np.nan),
                    ))
                self._encoder_cycle.fill(np.nan)

        if t_rel >= self._next_position_poll:
            self._next_position_poll = t_rel + POSITION_POLL_S
            try:
                for motor_id in slots:
                    self._bus.request_position(motor_id, cfg.host_id)
            except OSError as exc:
                with self._lock:
                    self._bus_error = f"{cfg.interface} · lỗi truy vấn góc ({exc})"
            else:
                with self._lock:
                    self._bus_error = None

    def _step_loopback(self, t_rel: float) -> None:
        if self.virtual_plant is None or self._bus is None:
            return
        with self._lock:
            id_to_idx = {j.can_id: idx for idx, j in enumerate(self.hw_config.joints)}
            rx_frames = self.virtual_plant.step_and_produce_rx(
                t_rel,
                running=self._running,
                passive_gravity_support=(self.hw_config.profile == BringupProfile.PASSIVE_ONLY),
            )
            self._bus.push_rx(rx_frames)
        self._step_real_hardware(t_rel, id_to_idx)

    def _step_real_hardware(self, t_rel: float, id_to_idx: dict[int, int]) -> None:
        if self._bus is None:
            return
        # Drain all available SocketCAN / VirtualCanBus frames non-blockingly.
        rx_count = 0
        while rx_count < 64:
            frame = self._bus.recv(timeout=0.0)
            if frame is None:
                break
            rx_count += 1
            if frame.is_error or not frame.is_extended:
                continue
            comm, data2, _target = decode_extended_id(frame.arbitration_id)
            if comm != CommType.FEEDBACK:
                continue
            mid = data2 & 0xFF
            with self._lock:
                if mid in id_to_idx:
                    idx = id_to_idx[mid]
                    jcfg = self.hw_config.joints[idx]
                    try:
                        fb = decode_feedback(frame.arbitration_id, frame.data, jcfg.motor_type, frame.timestamp)
                    except ValueError:
                        continue
                    if self._last_rx_ts[idx] is not None and fb.timestamp < self._last_rx_ts[idx] - 1e-6:
                        continue
                    qu, dqu, tauu = motor_to_urdf(fb.q_motor_rad, fb.dq_motor_rad_s, fb.torque_motor_nm, jcfg)
                    if self._last_rx_ts[idx] is not None:
                        self._max_gap_ms[idx] = max(self._max_gap_ms[idx], (fb.timestamp - self._last_rx_ts[idx]) * 1000.0)
                    self._last_rx_ts[idx] = fb.timestamp
                    self._last_rx_host_ts[idx] = t_rel
                    self._q[idx], self._dq[idx], self._tau_measured[idx] = qu, dqu, tauu
                    self._temps[idx] = fb.temp_c
                    self._modes[idx] = fb.mode.name
                    self._faults[idx] = fb.faults
                    self._online[idx] = True
                elif self.hw_config.gripper_enabled and mid == self.hw_config.gripper_can_id:
                    try:
                        fb = decode_feedback(frame.arbitration_id, frame.data, "RS00", frame.timestamp)
                    except ValueError:
                        continue
                    self._gripper_m, self._gripper_dq, self._gripper_tau = motor_to_opening_m(
                        fb.q_motor_rad, fb.dq_motor_rad_s, fb.torque_motor_nm, self.gripper_cfg,
                    )
                    self._gripper_motor_tau_nm = float(self.gripper_cfg.sign * fb.torque_motor_nm)
                    self._temps[6] = fb.temp_c
                    self._modes[6] = fb.mode.name
                    self._faults[6] = fb.faults
                    self._last_rx_ts[6] = fb.timestamp
                    self._last_rx_host_ts[6] = t_rel
                    self._online[6] = True

        with self._lock:
            timeout_s = float(self.hw_config.safety.state_timeout_s)
            stale_joints = []
            for idx in range(6):
                last_h = self._last_rx_host_ts[idx]
                if last_h is None or (t_rel - last_h) > timeout_s + 1e-9:
                    if self._online[idx]:
                        self._online[idx] = False
                    if last_h is not None:
                        stale_joints.append(self.hw_config.joints[idx].name)
                        if "can_timeout" not in self._faults[idx]:
                            self._faults[idx] = (*self._faults[idx], "can_timeout")
            if self.hw_config.gripper_enabled and self._last_rx_host_ts[6] is not None:
                if (t_rel - self._last_rx_host_ts[6]) > max(timeout_s * 2.0, 0.030):
                    self._online[6] = False

            if stale_joints and self.hw_config.profile != BringupProfile.PASSIVE_ONLY:
                self._soft_stopped = True
                self._fault_reason = f"CAN timeout ({', '.join(stale_joints)})"

            self._frames_in_window += rx_count
            if not all(ts is not None for ts in self._last_rx_host_ts[:6]):
                self._bus_load_pct = min(100.0, (rx_count / CONTROL_PERIOD) * 145.0 / self.hw_config.bitrate * 100.0)
                return

            t0 = time.perf_counter_ns()
            tx_count = 0
            oldest_rx = min(float(ts) for ts in self._last_rx_host_ts[:6])
            watchdog_tripped = (t_rel - oldest_rx) > timeout_s + 1e-9

            if self.hw_config.profile == BringupProfile.PASSIVE_ONLY:
                self._q_ref[:] = self._q
                self._dq_ref[:] = 0.0
                self._target[:6] = self._q
                self._last_ref_t = t_rel
                if not watchdog_tripped:
                    stamp = oldest_rx
                    if self._loop.last_sample is not None and stamp <= self._loop.last_sample:
                        stamp = min(t_rel, self._loop.last_sample + 1e-6)
                    ref = Reference(t_rel, self._q.copy(), np.zeros(6), np.zeros(6))
                    ctrl_fb = self._loop.update(t_rel, self._q, self._dq, ref, state_timestamp=stamp)
                    self._tau_shadow = ctrl_fb.torque.copy()
                    if self.controller_mode == "hac_de" and self._hac_backend.observer is not None:
                        self._hac_backend.observer.record_applied(self._tau_measured)
            else:
                # Active hardware / HIL bring-up profile (TX gated & fault-protected).
                if any(self._faults[i] for i in range(6)) or np.any(self._temps[:6] >= self.hw_config.safety.max_temp_c):
                    self._soft_stopped = True
                    if self._fault_reason is None:
                        self._fault_reason = "motor_fault_or_overtemp"

                if self._soft_stopped or watchdog_tripped or not all(self._online[:6]):
                    self._soft_stopped = True
                    self._dq_ref[:] = 0.0
                    self._last_ref_t = t_rel
                    raw_hold = self._compute_damped_hold(self._q, self._dq)
                    hold_slew = np.maximum(
                        np.asarray(self.hw_config.safety.torque_rate_nm_s, dtype=np.float64),
                        np.array([150.0, 150.0, 150.0, 75.0, 75.0, 75.0]),
                    ) * CONTROL_PERIOD
                    cmd_tau = np.clip(raw_hold, self._tau_prev_cmd - hold_slew, self._tau_prev_cmd + hold_slew)
                    is_hold = True
                else:
                    vel_cap = np.asarray(self.hw_config.safety.velocity_limit_rad_s, dtype=np.float64)
                    dt_ref = CONTROL_PERIOD if self._last_ref_t is None else max(1e-4, t_rel - self._last_ref_t)
                    prev_cmd_ts = self._loop.guard.command.timestamp if self._loop.guard.command is not None else self._last_ref_t
                    dt_cmd = dt_ref if prev_cmd_ts is None else max(1e-4, t_rel - prev_cmd_ts)
                    acc_cap = 8.0
                    err = self._target[:6] - self._q_ref
                    v_stop = np.sign(err) * np.sqrt(2.0 * acc_cap * np.abs(err))
                    v_goal = np.clip(v_stop, -vel_cap, vel_cap)
                    dv_max = acc_cap * min(dt_ref, dt_cmd)
                    dq_old = self._dq_ref.copy()
                    self._dq_ref = np.clip(v_goal, dq_old - dv_max, dq_old + dv_max)
                    step_q = 0.5 * (dq_old + self._dq_ref) * min(dt_ref, dt_cmd)
                    # Prevent overshoot past target.
                    step_q = np.where(np.abs(step_q) > np.abs(err), err, step_q)
                    self._q_ref = np.clip(self._q_ref + step_q, *self.limits[:6].T)
                    if np.max(np.abs(self._target[:6] - self._q_ref)) < 1e-4 and np.max(np.abs(self._dq_ref)) <= dv_max:
                        self._dq_ref[:] = 0.0
                    ddq_ref = (self._dq_ref - dq_old) / max(dt_ref, 1e-4)
                    self._last_ref_t = t_rel
                    ref = Reference(t_rel, self._q_ref.copy(), self._dq_ref.copy(), np.clip(ddq_ref, -9.5, 9.5))
                    stamp = oldest_rx
                    if self._loop.last_sample is not None and stamp <= self._loop.last_sample:
                        stamp = min(t_rel, self._loop.last_sample + 1e-6)
                    ctrl_fb = self._loop.update(t_rel, self._q, self._dq, ref, state_timestamp=stamp)
                    cap = np.asarray(self.hw_config.safety.torque_limit_nm, dtype=np.float64)
                    slew = np.asarray(self.hw_config.safety.torque_rate_nm_s, dtype=np.float64) * CONTROL_PERIOD
                    cmd_tau = np.clip(np.clip(ctrl_fb.torque, -cap, cap),
                                      self._tau_prev_cmd - slew, self._tau_prev_cmd + slew)
                    is_hold = False

                self._tau_shadow = cmd_tau.copy()
                self._tau_prev_cmd = cmd_tau.copy()
                tx_hw_cfg, tx_gripper_cfg = self._effective_tx_configs()
                for idx in range(6):
                    arb_id, payload = urdf_to_motor_command(
                        idx, tx_hw_cfg, float(cmd_tau[idx]), is_damped_hold=is_hold,
                    )
                    self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))
                    tx_count += 1
                if self.hw_config.gripper_enabled and tx_gripper_cfg.verified:
                    g_arb, g_pay = opening_to_motor_command(float(self._target[6]), tx_hw_cfg, tx_gripper_cfg)
                    self._bus.send(CanFrame(timestamp=t_rel, arbitration_id=g_arb, data=g_pay, is_extended=True))
                    tx_count += 1
                if self.controller_mode == "hac_de" and self._hac_backend.observer is not None:
                    self._hac_backend.observer.record_applied(cmd_tau)

            self._bus_load_pct = min(100.0, ((rx_count + tx_count) / CONTROL_PERIOD) * 145.0 / self.hw_config.bitrate * 100.0)

            # Mirror measured joint angles onto the 3D Digital Twin (in REAL_HARDWARE mode).
            if self.mode == SessionMode.REAL_HARDWARE:
                self._mirror_joint_positions()
            self._last_time = t_rel
            self._lat_window.append((time.perf_counter_ns() - t0) * 1e-3)
            self._steps_since_sample += 1
            if self._steps_since_sample >= SAMPLE_STEPS:
                self._steps_since_sample = 0
                self._sample_queue.append(Sample(
                    t_rel, self._q.copy(), self._q_ref.copy(), self._dq.copy(),
                    self._tau_shadow.copy(), (self._gripper_m, float(self._target[6]), self._gripper_dq, self._gripper_tau),
                ))

    def step_ui(self, dt: float) -> list[Sample]:
        with self._lock:
            out = list(self._sample_queue)
            self._sample_queue.clear()
            return out

    def telemetry(self) -> SessionTelemetry:
        with self._lock:
            health = []
            for idx, j in enumerate(self.hw_config.joints):
                health.append(JointHealth(
                    name=j.name,
                    can_id=j.can_id,
                    motor_type=j.motor_type,
                    verified=j.verified,
                    online=self._online[idx],
                    q_rad=float(self._q[idx]),
                    dq_rad_s=float(self._dq[idx]),
                    torque_nm=float(self._tau_measured[idx]),
                    shadow_torque_nm=float(self._tau_shadow[idx]),
                    temp_c=float(self._temps[idx]),
                    mode=self._modes[idx],
                    faults=self._faults[idx],
                    max_gap_ms=float(self._max_gap_ms[idx]),
                ))
            health.append(JointHealth(
                name="gripper",
                can_id=self.hw_config.gripper_can_id,
                motor_type="RS00",
                verified=self.gripper_cfg.verified,
                online=self._online[6],
                q_rad=float(self._gripper_m),
                dq_rad_s=float(self._gripper_dq),
                torque_nm=float(self._gripper_motor_tau_nm),
                shadow_torque_nm=float(self._gripper_motor_tau_nm),
                temp_c=float(self._temps[6]),
                mode=self._modes[6] if self.hw_config.gripper_enabled else "DISABLED",
                faults=self._faults[6],
                max_gap_ms=float(self._max_gap_ms[6]),
            ))
            p99 = float(np.percentile(self._lat_window, 99)) if self._lat_window else 0.0
            est_kg = float(self._hac_backend.observer.mass_kg) if (
                self.controller_mode == "hac_de" and self._hac_backend.observer is not None
            ) else 0.0
            if self._bus_error:
                status = self._bus_error
            elif self._jog_blocked and self._jog_message:
                status = f"KHÓA AN TOÀN · {self._jog_message}"
            elif self._held_axes or self._gripper_held:
                expected = 6 + int(self.hw_config.gripper_enabled)
                parts = [f"J{i + 1}" for i in self._held_axes]
                if self._gripper_held:
                    parts.append("Kẹp")
                held_label = ", ".join(parts)
                ctrl_label = (
                    "HAC DE" if self._hold_controller_kind == JogController.HAC_DE
                    else ("CSP" if self._held_axes else "CSP Kẹp")
                )
                status = f"{self.hw_config.interface} · ENABLED: {held_label} ({ctrl_label}) · {sum(self._online)}/{expected} encoder"
            elif self.position_monitor:
                expected = 6 + int(self.hw_config.gripper_enabled)
                status = f"{self.hw_config.interface} · Tất cả DISABLED (chỉ đọc) · {sum(self._online)}/{expected} encoder"
            elif self._soft_stopped:
                status = f"{self.mode.value} · DỪNG GIẢM CHẤN (damped_hold)"
            elif self.hw_config.profile == BringupProfile.PASSIVE_ONLY:
                prefix = "Giả lập CAN Loopback" if self.mode == SessionMode.HW_LOOPBACK else "Robot thật CANable"
                status = f"{prefix} · Chỉ đọc (Passive / Shadow Mode)"
            else:
                prefix = "Giả lập CAN Loopback" if self.mode == SessionMode.HW_LOOPBACK else "Robot thật CANable"
                status = f"{prefix} · Đang kích hoạt [{self.hw_config.profile.value}]"
            return SessionTelemetry(
                time_s=self._last_time,
                mode=self.mode,
                controller_mode=self.controller_mode,
                safety_profile=self.hw_config.profile,
                running=self._running,
                busy=False,
                soft_stopped=self._soft_stopped,
                can_tx_enabled=(
                    self.hw_config.profile != BringupProfile.PASSIVE_ONLY
                    or bool(self._held_axes)
                    or self._gripper_held
                    or self._jog_busy
                ),
                status_text=status,
                q=self._q.copy(),
                dq=self._dq.copy(),
                q_ref=self._q_ref.copy(),
                torque=self._tau_measured.copy() if self.mode == SessionMode.REAL_HARDWARE else self._tau_shadow.copy(),
                shadow_torque=self._tau_shadow.copy(),
                gripper_m=float(self._gripper_m),
                gripper_target_m=float(self._target[6]),
                estimated_payload_kg=est_kg,
                loop_p99_us=p99,
                bus_load_pct=float(self._bus_load_pct),
                max_temp_c=float(np.max(self._temps[:6])),
                joint_health=tuple(health),
                cameras_live={
                    "overview_3d": True,
                    "overhead": "overhead" in self._rs_cams or self.mode == SessionMode.HW_LOOPBACK,
                    "wrist": "wrist" in self._rs_cams or self.mode == SessionMode.HW_LOOPBACK,
                },
                position_monitor=self.position_monitor,
                axis_jog_active=bool(self._held_axes) or self._gripper_held or self._jog_busy,
                held_axes=self._held_axes,
                gripper_held=self._gripper_held,
                gripper_goal_m=self._gripper_goal_m,
                jog_blocked=self._jog_blocked,
                jog_message=self._jog_message,
                hold_controller=(
                    self._hold_controller_kind.value
                    if self._hold_controller_kind is not None
                    else None
                ),
                torque_budget=self.torque_budget.value,
                axis_fault_reasons=tuple(self._axis_fault_reasons),
            )

    def render_view(self, view: str, *, depth: bool = False) -> np.ndarray:
        if view in ("wrist", "overhead") and self.mode == SessionMode.REAL_HARDWARE:
            with self._lock:
                if depth and view in self._latest_cam_depth:
                    cfg = self.cam_config.wrist if view == "wrist" else self.cam_config.overhead
                    return render_depth_colormap(self._latest_cam_depth[view], cfg.depth_min_m, cfg.depth_max_m)
                if not depth and view in self._latest_cam_rgb:
                    return self._latest_cam_rgb[view].copy()
        # The monitor's render data is owned by the UI thread. Do not hold the transport lock during EGL.
        if self.position_monitor:
            with self._lock:
                self._mirror_joint_positions()
        with (nullcontext() if self.position_monitor else self._lock):
            camera = {"overview_3d": self.overview_cam, "overhead": "overhead_rgb", "wrist": "wrist_rgb"}[view]
            self.renderer.update_scene(self._twin.data, camera=camera)
            if depth:
                self.renderer.enable_depth_rendering()
                raw = self.renderer.render().astype(np.float32, copy=False)
                self.renderer.disable_depth_rendering()
                min_m, max_m = (0.07, 0.50) if view == "wrist" else (0.25, 2.50)
                return render_depth_colormap(apply_depth_range(raw, min_m, max_m), min_m=min_m, max_m=max_m)
            return self.renderer.render().copy()

    def close(self) -> None:
        self.cancel_axis_jog()
        self._stop_event.set()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0 if self.axis_jog_enabled else 1.0)
        if self._cam_thread is not None and self._cam_thread.is_alive():
            self._cam_thread.join(timeout=1.0)
        with self._lock:
            if self._hold_ctrl is not None and self._hold_ctrl.any_enabled:
                if self._bus is not None:
                    self._bus.read_only = False
                try:
                    self._hold_ctrl.release_all()
                except Exception:
                    pass
                self._hold_ctrl = None
                self._held_axes = ()
                self._gripper_held = False
                self._gripper_goal_m = None
                if self._bus is not None:
                    self._bus.read_only = True
            if self.hw_config.profile != BringupProfile.PASSIVE_ONLY:
                try:
                    self._send_stop_frames()
                except Exception:
                    pass
                if self._bus is not None:
                    self._bus.read_only = True
        for cam in self._rs_cams.values():
            cam.close()
        self._rs_cams.clear()
        if self._bus is not None:
            self._bus.close()
            self._bus = None
        self.renderer.close()
