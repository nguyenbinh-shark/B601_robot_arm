"""MuJoCo adapter for the arm loop."""

import mujoco as mj
import numpy as np

from .runtime import ArmLoop


class MuJoCoDynamics:
    def __init__(self, model):
        self.model = model
        self.data = mj.MjData(model)
        self.mass = np.empty((6, 6))

    def terms(self, q, dq, desired_dq):
        self.data.qpos[:] = q
        self.data.qvel[:] = dq
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)
        mj.mj_fullM(self.model, self.data, self.mass)
        # Compensate viscous drag along the desired motion. Cancelling measured
        # velocity damping at the sampled control rate destabilized the wrist.
        return self.mass, self.data.qfrc_bias + self.model.dof_damping * desired_dq


def arm_loop(nominal, backend):
    return ArmLoop(nominal.jnt_range, MuJoCoDynamics(nominal), backend)
