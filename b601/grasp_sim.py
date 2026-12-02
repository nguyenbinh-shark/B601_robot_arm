"""B601-RS grasp scene with selectable PositionServo or C++17 HAC DE controller."""

import time
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE, Reference
from .model import JOINTS, MJCF, URDF, make_model
from .native_rt import load_locked_hac_de
from .runtime import ArmLoop, PositionServo
from .sim import MuJoCoDynamics

SCENE = MJCF.with_name("rs_grasp_scene.xml")
STATE = mj.mjtState.mjSTATE_INTEGRATION


class _MuJoCoNominalDynamics:
    """Fallback 6-DOF nominal dynamics using MuJoCo when Pinocchio is unavailable."""

    def __init__(self, payload_kg: float = 0.0):
        model = make_model(payload=payload_kg)
        self._dyn = MuJoCoDynamics(model)
        self.bounds = model.jnt_range.copy()
        self.damping = model.dof_damping.copy()

    def terms(self, q, dq, desired_dq):
        mass, bias = self._dyn.terms(q, dq, desired_dq)
        return mass.copy(), bias.copy()


class GraspSimulation:
    def __init__(
        self,
        controller_mode: str = "position",
        *,
        model: mj.MjModel | None = None,
        use_arm_loop: bool = False,
        gripper_force_limit: float = 8.0,
    ):
        self.model = mj.MjModel.from_xml_path(str(SCENE)) if model is None else model
        self.data = mj.MjData(self.model)
        self.use_arm_loop = bool(use_arm_loop)
        self.gripper_force_limit = float(gripper_force_limit)
        joint_names = (*JOINTS, "joint7", "joint_left", "joint_right")
        joints = [self.model.joint(name) for name in joint_names]
        self.positions = [int(j.qposadr[0]) for j in joints]
        self.velocities = [int(j.dofadr[0]) for j in joints]
        self.motors = [self.model.actuator(f"{name}_motor").id for name in joint_names[:7]]
        self.limits = np.array([joint.range for joint in joints[:7]])
        urdf = ET.parse(URDF)
        for (low_high, name) in zip(self.limits[:6], JOINTS, strict=True):
            limit = urdf.find(f"joint[@name='{name}']/limit")
            low_high[0] = max(low_high[0], float(limit.get("lower")))
            low_high[1] = min(low_high[1], float(limit.get("upper")))
        self.model.jnt_range[[joint.id for joint in joints[:6]]] = self.limits[:6]
        self.servo = PositionServo()
        self.controller_mode = "position"
        self._hac_nominal = None
        self._hac_backend = None
        self._arm_loop = None
        self.last_status = "tracking"
        self.estimated_payload_kg = 0.0
        self.last_loop_us = 0.0
        self.substeps = round(CONTROL_PERIOD / self.model.opt.timestep)
        self.state_size = mj.mj_stateSize(self.model, STATE)
        self.reset()
        if controller_mode != "position":
            self.set_controller(controller_mode)

    def _ensure_nominal(self) -> None:
        if self._hac_nominal is None:
            try:
                from .pinocchio_dynamics import SIM_DAMPING, make_pinocchio_pair
            except ImportError:
                nominal = _MuJoCoNominalDynamics(payload_kg=0.0)
                unit = _MuJoCoNominalDynamics(payload_kg=1.0)
            else:
                nominal, unit = make_pinocchio_pair(damping=SIM_DAMPING)
            self._hac_nominal = nominal
            self._hac_unit = unit

    def set_controller(self, mode: str) -> None:
        if mode not in ("position", "hac_de"):
            raise ValueError(f"unsupported simulation controller mode: {mode}")
        if mode == "hac_de" and self._hac_backend is None:
            self._ensure_nominal()
            backend, _sha = load_locked_hac_de(unit_dynamics=self._hac_unit, damping=self._hac_nominal.damping)
            self._hac_backend = backend
        if mode == "hac_de" and self._hac_backend.observer is not None:
            self._hac_backend.observer.reset()
        self.controller_mode = mode
        self.estimated_payload_kg = 0.0
        if self.use_arm_loop:
            self._ensure_nominal()
            backend = self._hac_backend if mode == "hac_de" else self.servo
            self._arm_loop = ArmLoop(self._hac_nominal.bounds, self._hac_nominal, backend)

    def reset(self, arm_position=None):
        mj.mj_resetData(self.model, self.data)
        if arm_position is not None:
            self.data.qpos[self.positions[:6]] = arm_position
        mj.mj_forward(self.model, self.data)
        self.target = self.data.qpos[self.positions[:7]].copy()
        self.reference = self.target[:6].copy()
        self.reference_vel = np.zeros(6)
        self.torque = self.data.qfrc_bias[self.velocities[:6]].copy()
        self.estimated_payload_kg = 0.0
        self.last_status = "tracking"
        if self._hac_backend is not None and self._hac_backend.observer is not None:
            self._hac_backend.observer.reset()
        if self.use_arm_loop:
            self._ensure_nominal()
            backend = self._hac_backend if self.controller_mode == "hac_de" else self.servo
            self._arm_loop = ArmLoop(self._hac_nominal.bounds, self._hac_nominal, backend)

    def snapshot(self):
        state = np.empty(self.state_size)
        mj.mj_getState(self.model, self.data, state, STATE)
        return dict(state=state.tolist(), target=self.target.tolist(),
                    reference=self.reference.tolist(), torque=self.torque.tolist())

    def restore(self, snapshot):
        values = [np.asarray(snapshot[key], dtype=float) for key in ("state", "target", "reference", "torque")]
        for value, width in zip(values, (self.state_size, 7, 6, 6), strict=True):
            if value.shape != (width,) or not np.isfinite(value).all():
                raise ValueError("invalid simulation snapshot")
        state, self.target, self.reference, self.torque = values
        mj.mj_setState(self.model, self.data, state, STATE)
        mj.mj_forward(self.model, self.data)

    def step(self, velocity=None, acceleration=None):
        t0 = time.perf_counter_ns()
        arm_velocities = self.velocities[:6]
        target = self.target[:6]
        if velocity is None:
            acc_cap = 8.0
            err = target - self.reference
            v_stop = np.sign(err) * np.sqrt(2.0 * acc_cap * np.abs(err))
            v_goal = np.clip(v_stop, -0.6, 0.6)
            dv_max = acc_cap * CONTROL_PERIOD
            dq_old = self.reference_vel.copy()
            self.reference_vel = np.clip(v_goal, dq_old - dv_max, dq_old + dv_max)
            step_q = 0.5 * (dq_old + self.reference_vel) * CONTROL_PERIOD
            step_q = np.where(np.abs(step_q) > np.abs(err), err, step_q)
            self.reference += step_q
            if np.max(np.abs(target - self.reference)) < 1e-4 and np.max(np.abs(self.reference_vel)) <= dv_max:
                self.reference_vel[:] = 0.0
            velocity = self.reference_vel
            if acceleration is None:
                acceleration = np.clip((self.reference_vel - dq_old) / CONTROL_PERIOD, -9.5, 9.5)
        else:
            self.reference = target.copy()
            self.reference_vel = np.asarray(velocity, dtype=np.float64).copy()
        ddq_d = np.zeros(6) if acceleration is None else np.asarray(acceleration, dtype=np.float64)
        q = self.data.qpos[self.positions[:6]]
        dq = self.data.qvel[arm_velocities]
        ref = Reference(self.data.time, self.reference, velocity, ddq_d)
        if self._arm_loop is not None:
            fb = self._arm_loop.update(self.data.time, q, dq, ref, state_timestamp=self.data.time)
            self.torque = fb.torque.copy()
            self.last_status = str(fb.status)
            if self.controller_mode == "hac_de" and self._hac_backend is not None and self._hac_backend.observer is not None:
                self.estimated_payload_kg = float(self._hac_backend.observer.mass_kg)
                self._hac_backend.observer.record_applied(self.torque)
            else:
                self.estimated_payload_kg = 0.0
        else:
            if self.controller_mode == "hac_de" and self._hac_backend is not None:
                mass, bias = self._hac_nominal.terms(q, dq, ref.dq_d)
                arm_torque = self._hac_backend.torque(ref, q, dq, mass, bias)
                if self._hac_backend.observer is not None:
                    self.estimated_payload_kg = float(self._hac_backend.observer.mass_kg)
            else:
                arm_torque = self.servo.torque(ref, q, dq, None, self.data.qfrc_bias[arm_velocities])
                self.estimated_payload_kg = 0.0
            slew = TORQUE_RATE * CONTROL_PERIOD
            self.torque = np.clip(np.clip(arm_torque, self.torque - slew, self.torque + slew),
                                  -TORQUE_LIMIT, TORQUE_LIMIT)
            if self.controller_mode == "hac_de" and self._hac_backend is not None and self._hac_backend.observer is not None:
                self._hac_backend.observer.record_applied(self.torque)
        self.data.ctrl[self.motors[:6]] = self.torque
        gripper_error = self.target[6] - self.data.qpos[self.positions[6]]
        gripper_velocity = self.data.qvel[self.velocities[6]]
        cap = self.gripper_force_limit
        kp_grip = max(500.0, 50.0 * cap)
        kd_grip = max(4.0, 0.008 * kp_grip)
        self.data.ctrl[self.motors[6]] = np.clip(kp_grip * gripper_error - kd_grip * gripper_velocity, -cap, cap)
        self.last_loop_us = (time.perf_counter_ns() - t0) * 1e-3
        mj.mj_step(self.model, self.data, nstep=self.substeps)
