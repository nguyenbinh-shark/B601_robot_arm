"""Virtual 7-motor RobStride CAN 2.0 HIL plant & MockCanBus adapter for MuJoCo."""

from collections import deque
from dataclasses import dataclass, field
import struct

import mujoco as mj
import numpy as np

from .can_transport import CanFrame
from .grasp_sim import GraspSimulation
from .gripper_hw import GripperHardwareConfig
from .hw_config import HardwareConfig
from .pinocchio_dynamics import PinocchioDynamics, build_reduced_pinocchio_model
from .robstride_can import (
    MAX_CODE,
    MOTOR_LIMITS,
    CommType,
    MotorMode,
    decode_extended_id,
    encode_extended_id,
)


@dataclass
class FaultInjectionConfig:
    delay_ticks: int = 0
    drop_prob: float = 0.0
    drop_motor_ids: tuple[int, ...] = ()
    injected_faults: dict[int, int] = field(default_factory=dict)
    injected_temps_c: dict[int, float] = field(default_factory=dict)
    seed: int = 601


def _u16_to_float(code: int, lower: float, upper: float) -> float:
    return lower + (float(code) / MAX_CODE) * (upper - lower)


def _float_to_u16(val: float, lower: float, upper: float) -> int:
    clamped = max(lower, min(upper, float(val)))
    return max(0, min(MAX_CODE, round((clamped - lower) * MAX_CODE / (upper - lower))))


class VirtualCanPlant:
    """Simulates 7 RobStride motors (ID 1-6 arm + ID 7 gripper) over 29-bit CAN 2.0 frames."""

    def __init__(
        self,
        hw_config: HardwareConfig,
        gripper_cfg: GripperHardwareConfig | None = None,
        twin: GraspSimulation | None = None,
        faults: FaultInjectionConfig | None = None,
    ):
        self.hw_config = hw_config
        self.gripper_cfg = (
            GripperHardwareConfig.from_bringup(hw_config.gripper)
            if gripper_cfg is None else gripper_cfg
        )
        self.twin = GraspSimulation(controller_mode="position") if twin is None else twin
        self.faults = FaultInjectionConfig() if faults is None else faults
        self._rng = np.random.default_rng(self.faults.seed)
        self._nominal = PinocchioDynamics(build_reduced_pinocchio_model(payload_kg=0.0))

        self.motor_modes: dict[int, MotorMode] = {j.can_id: MotorMode.RESET for j in hw_config.joints}
        self.motor_modes[self.gripper_cfg.can_id] = MotorMode.RESET
        self._id_to_idx = {j.can_id: idx for idx, j in enumerate(hw_config.joints)}

        self.temps_c = np.full(7, 30.0, dtype=np.float64)
        self._cmd_torque_urdf = np.zeros(6, dtype=np.float64)
        self._cmd_q_urdf = np.zeros(6, dtype=np.float64)
        self._cmd_dq_urdf = np.zeros(6, dtype=np.float64)
        self._cmd_kp = np.zeros(6, dtype=np.float64)
        self._cmd_kd = np.zeros(6, dtype=np.float64)

        self._gripper_target_m = float(self.twin.data.qpos[self.twin.positions[6]])
        self._gripper_ff_force_n = 0.0
        self._gripper_kp = 500.0
        self._gripper_kd = 4.0

        self._delay_queue: deque[np.ndarray] = deque()
        self.rx_frames_emitted = 0
        self.tx_frames_received = 0
        self.tx_ignored_reset = 0

    def update_config(self, hw_config: HardwareConfig, gripper_cfg: GripperHardwareConfig | None = None) -> None:
        self.hw_config = hw_config
        self._id_to_idx = {j.can_id: idx for idx, j in enumerate(hw_config.joints)}
        if gripper_cfg is not None:
            self.gripper_cfg = gripper_cfg

    def reset_modes(self) -> None:
        for cid in list(self.motor_modes):
            self.motor_modes[cid] = MotorMode.RESET
        self._delay_queue.clear()

    def process_tx_frame(self, frame: CanFrame) -> None:
        if not frame.is_extended or frame.is_error or len(frame.data) != 8:
            return
        self.tx_frames_received += 1
        comm, data2, target_id = decode_extended_id(frame.arbitration_id)

        if comm == CommType.ENABLE:
            if target_id in self.motor_modes:
                self.motor_modes[target_id] = MotorMode.RUN
            return
        if comm == CommType.STOP:
            if target_id in self.motor_modes:
                self.motor_modes[target_id] = MotorMode.RESET
            return
        if comm != CommType.MIT_CONTROL:
            return

        if self.motor_modes.get(target_id, MotorMode.RESET) != MotorMode.RUN:
            self.tx_ignored_reset += 1
            return

        if target_id in self._id_to_idx:
            idx = self._id_to_idx[target_id]
            jcfg = self.hw_config.joints[idx]
            lim = MOTOR_LIMITS[jcfg.motor_type]
            tau_motor = _u16_to_float(data2, -lim["tau"], lim["tau"])
            q_u16, dq_u16, kp_u16, kd_u16 = struct.unpack(">HHHH", frame.data)
            q_motor = _u16_to_float(q_u16, -lim["q"], lim["q"])
            dq_motor = _u16_to_float(dq_u16, -lim["dq"], lim["dq"])
            kp = _u16_to_float(kp_u16, 0.0, lim["kp"])
            kd = _u16_to_float(kd_u16, 0.0, lim["kd"])

            sign = float(jcfg.sign)
            self._cmd_torque_urdf[idx] = sign * tau_motor
            self._cmd_q_urdf[idx] = sign * (q_motor - jcfg.zero_offset_rad)
            self._cmd_dq_urdf[idx] = sign * dq_motor
            self._cmd_kp[idx] = kp
            self._cmd_kd[idx] = kd
        elif target_id == self.gripper_cfg.can_id and self.hw_config.gripper_enabled:
            lim = MOTOR_LIMITS[self.gripper_cfg.motor_type]
            tau_motor = _u16_to_float(data2, -lim["tau"], lim["tau"])
            q_u16, _dq_u16, kp_u16, kd_u16 = struct.unpack(">HHHH", frame.data)
            q_motor = _u16_to_float(q_u16, -lim["q"], lim["q"])
            kp_rot = _u16_to_float(kp_u16, 0.0, lim["kp"])
            kd_rot = _u16_to_float(kd_u16, 0.0, lim["kd"])
            sign = float(self.gripper_cfg.sign)
            r = self.gripper_cfg.pitch_radius_m
            opening = sign * (q_motor - self.gripper_cfg.zero_offset_rad) * r
            self._gripper_target_m = float(max(0.0, min(self.gripper_cfg.max_opening_per_finger_m, opening)))
            self._gripper_ff_force_n = sign * tau_motor / r
            # Convert rotational MIT gains to linear jaw gains using pitch radius^2 if non-zero.
            self._gripper_kp = max(500.0, kp_rot * 40.0) if kp_rot > 0.0 else 500.0
            self._gripper_kd = max(4.0, kd_rot * 10.0) if kd_rot > 0.0 else 4.0

    def step_and_produce_rx(
        self,
        t_rel: float,
        *,
        running: bool = True,
        passive_gravity_support: bool = True,
    ) -> list[CanFrame]:
        p, v = self.twin.positions, self.twin.velocities
        sim_q = self.twin.data.qpos[p[:6]].copy()
        sim_dq = self.twin.data.qvel[v[:6]].copy()

        # Compute per-joint applied torque based on motor RUN vs RESET mode.
        target_arm_tau = np.zeros(6, dtype=np.float64)
        passive_tau = (
            self._nominal.gravity(sim_q) - np.array([2.0, 2.0, 1.5, 0.6, 0.4, 0.3]) * sim_dq
            if passive_gravity_support else np.zeros(6, dtype=np.float64)
        )
        for idx, jcfg in enumerate(self.hw_config.joints):
            if self.motor_modes.get(jcfg.can_id) == MotorMode.RUN:
                mit_tau = (
                    self._cmd_torque_urdf[idx]
                    + self._cmd_kp[idx] * (self._cmd_q_urdf[idx] - sim_q[idx])
                    + self._cmd_kd[idx] * (self._cmd_dq_urdf[idx] - sim_dq[idx])
                )
                target_arm_tau[idx] = mit_tau
            else:
                target_arm_tau[idx] = passive_tau[idx]

        # Apply configurable CAN transport delay on motor torque.
        self._delay_queue.append(target_arm_tau.copy())
        while len(self._delay_queue) > self.faults.delay_ticks + 1:
            self._delay_queue.popleft()
        applied_arm_tau = self._delay_queue[0]

        self.twin.data.ctrl[self.twin.motors[:6]] = applied_arm_tau
        g_q = float(self.twin.data.qpos[p[6]])
        g_dq = float(self.twin.data.qvel[v[6]])
        if self.motor_modes.get(self.gripper_cfg.can_id) == MotorMode.RUN:
            g_force = self._gripper_ff_force_n + self._gripper_kp * (self._gripper_target_m - g_q) - self._gripper_kd * g_dq
        else:
            g_force = -4.0 * g_dq
        cap = self.twin.gripper_force_limit
        self.twin.data.ctrl[self.twin.motors[6]] = float(np.clip(g_force, -cap, cap))

        if running:
            mj.mj_step(self.twin.model, self.twin.data, nstep=self.twin.substeps)

        # Read post-step state & update simple thermal model.
        post_q = self.twin.data.qpos[p[:6]].copy()
        post_dq = self.twin.data.qvel[v[:6]].copy()
        post_tau = self.twin.data.qfrc_actuator[v[:6]].copy()
        for idx in range(6):
            ambient = 30.0 + 0.04 * (post_tau[idx] ** 2)
            self.temps_c[idx] += 0.01 * (ambient - self.temps_c[idx])
        self.temps_c[6] = 30.0 + 0.5 * abs(float(self.twin.data.qfrc_actuator[v[6]]))

        frames: list[CanFrame] = []
        for idx, jcfg in enumerate(self.hw_config.joints):
            cid = jcfg.can_id
            if cid in self.faults.drop_motor_ids:
                continue
            if self.faults.drop_prob > 0.0 and float(self._rng.random()) < self.faults.drop_prob:
                continue
            lim = MOTOR_LIMITS[jcfg.motor_type]
            sign = float(jcfg.sign)
            q_motor = sign * float(post_q[idx]) + jcfg.zero_offset_rad
            dq_motor = sign * float(post_dq[idx])
            tau_motor = sign * float(post_tau[idx])
            temp_c = float(self.faults.injected_temps_c.get(cid, self.temps_c[idx]))
            fault_mask = int(self.faults.injected_faults.get(cid, 0))
            mode = self.motor_modes.get(cid, MotorMode.RESET)
            data2 = (int(mode) << 14) | ((fault_mask & 0x3F) << 8) | cid
            arb_id = encode_extended_id(CommType.FEEDBACK, data2, self.hw_config.host_id)
            payload = struct.pack(
                ">HHHH",
                _float_to_u16(q_motor, -lim["q"], lim["q"]),
                _float_to_u16(dq_motor, -lim["dq"], lim["dq"]),
                _float_to_u16(tau_motor, -lim["tau"], lim["tau"]),
                max(0, min(MAX_CODE, round(temp_c * 10.0))),
            )
            frames.append(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))

        if self.hw_config.gripper_enabled:
            gid = self.gripper_cfg.can_id
            if gid not in self.faults.drop_motor_ids and (
                self.faults.drop_prob <= 0.0 or float(self._rng.random()) >= self.faults.drop_prob
            ):
                lim = MOTOR_LIMITS[self.gripper_cfg.motor_type]
                sign = float(self.gripper_cfg.sign)
                r = self.gripper_cfg.pitch_radius_m
                g_pos = float(self.twin.data.qpos[p[6]])
                g_vel = float(self.twin.data.qvel[v[6]])
                g_frc = float(self.twin.data.qfrc_actuator[v[6]])
                q_motor = sign * (g_pos / r) + self.gripper_cfg.zero_offset_rad
                dq_motor = sign * (g_vel / r)
                tau_motor = sign * (g_frc * r)
                temp_c = float(self.faults.injected_temps_c.get(gid, self.temps_c[6]))
                fault_mask = int(self.faults.injected_faults.get(gid, 0))
                mode = self.motor_modes.get(gid, MotorMode.RESET)
                data2 = (int(mode) << 14) | ((fault_mask & 0x3F) << 8) | gid
                arb_id = encode_extended_id(CommType.FEEDBACK, data2, self.hw_config.host_id)
                payload = struct.pack(
                    ">HHHH",
                    _float_to_u16(q_motor, -lim["q"], lim["q"]),
                    _float_to_u16(dq_motor, -lim["dq"], lim["dq"]),
                    _float_to_u16(tau_motor, -lim["tau"], lim["tau"]),
                    max(0, min(MAX_CODE, round(temp_c * 10.0))),
                )
                frames.append(CanFrame(timestamp=t_rel, arbitration_id=arb_id, data=payload, is_extended=True))

        self.rx_frames_emitted += len(frames)
        return frames


class VirtualCanBus:
    """In-memory CAN bus bound to VirtualCanPlant with identical read_only TX guard."""

    def __init__(self, plant: VirtualCanPlant, *, read_only: bool = True):
        self.plant = plant
        self.read_only = bool(read_only)
        self.rx_queue: deque[CanFrame] = deque()
        self.tx_log: list[CanFrame] = []
        self.closed = False

    def recv(self, timeout: float | None = None) -> CanFrame | None:
        _ = timeout
        if self.closed:
            raise RuntimeError("bus is closed")
        if not self.rx_queue:
            return None
        return self.rx_queue.popleft()

    def send(self, frame: CanFrame) -> None:
        if self.closed:
            raise RuntimeError("bus is closed")
        if self.read_only:
            raise PermissionError("CAN bus is opened in read-only mode; transmission blocked")
        self.tx_log.append(frame)
        self.plant.process_tx_frame(frame)

    def push_rx(self, frames: list[CanFrame]) -> None:
        self.rx_queue.extend(frames)

    def close(self) -> None:
        self.closed = True
