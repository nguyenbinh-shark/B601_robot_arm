"""Position-controlled B601-RS grasp scene for simulation frontends."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .interface import CONTROL_PERIOD, TORQUE_LIMIT, TORQUE_RATE, Reference
from .model import JOINTS, MJCF, URDF
from .runtime import PositionServo

SCENE = MJCF.with_name("rs_grasp_scene.xml")
STATE = mj.mjtState.mjSTATE_INTEGRATION


class GraspSimulation:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(SCENE))
        self.data = mj.MjData(self.model)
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
        self.substeps = round(CONTROL_PERIOD / self.model.opt.timestep)
        self.state_size = mj.mj_stateSize(self.model, STATE)
        self.reset()

    def reset(self, arm_position=None):
        mj.mj_resetData(self.model, self.data)
        if arm_position is not None:
            self.data.qpos[self.positions[:6]] = arm_position
        mj.mj_forward(self.model, self.data)
        self.target = self.data.qpos[self.positions[:7]].copy()
        self.reference = self.target[:6].copy()
        self.torque = self.data.qfrc_bias[self.velocities[:6]].copy()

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

    def step(self, velocity=None):
        arm_velocities = self.velocities[:6]
        target = self.target[:6]
        if velocity is None:
            delta = np.clip(target - self.reference, -.6 * CONTROL_PERIOD, .6 * CONTROL_PERIOD)
            self.reference += delta
            velocity = delta / CONTROL_PERIOD
        else:
            self.reference = target.copy()
        ref = Reference(self.data.time, self.reference, velocity, np.zeros(6))
        arm_torque = self.servo.torque(ref, self.data.qpos[self.positions[:6]],
                                      self.data.qvel[arm_velocities], None,
                                      self.data.qfrc_bias[arm_velocities])
        slew = TORQUE_RATE * CONTROL_PERIOD
        self.torque = np.clip(np.clip(arm_torque, self.torque - slew, self.torque + slew),
                              -TORQUE_LIMIT, TORQUE_LIMIT)
        self.data.ctrl[self.motors[:6]] = self.torque
        gripper_error = self.target[6] - self.data.qpos[self.positions[6]]
        gripper_velocity = self.data.qvel[self.velocities[6]]
        self.data.ctrl[self.motors[6]] = np.clip(500. * gripper_error - 4. * gripper_velocity, -8., 8.)
        mj.mj_step(self.model, self.data, nstep=self.substeps)
