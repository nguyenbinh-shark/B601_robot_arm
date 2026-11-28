"""MuJoCo-independent Pinocchio rigid-body dynamics for B601-RS."""

from pathlib import Path

import numpy as np
import pinocchio as pin

from .model import JOINTS, URDF

# Assumed MJCF viscous damping used in simulation benchmarks only.
# Hardware damping defaults to zero until identified from real robot logs.
SIM_DAMPING = np.array([0.5, 0.5, 0.5, 0.5, 0.5, 2.0], dtype=np.float64)


def build_reduced_pinocchio_model(urdf_path: Path = URDF, payload_kg: float = 0.0) -> pin.Model:
    """Build the 6-DOF B601-RS Pinocchio model with gripper joints locked."""
    if not np.isfinite(payload_kg) or payload_kg < 0.0:
        raise ValueError("invalid payload mass")
    full = pin.buildModelFromUrdf(str(urdf_path))
    lock_ids = [full.getJointId(name) for name in ("gripper_joint1", "gripper_joint2")]
    reduced = pin.buildReducedModel(full, lock_ids, pin.neutral(full))
    if reduced.nq != 6 or reduced.nv != 6:
        raise ValueError(f"expected 6-DOF reduced model, got nq={reduced.nq}, nv={reduced.nv}")
    for index, name in enumerate(JOINTS):
        if reduced.names[index + 1] != name:
            raise ValueError(f"unexpected Pinocchio joint order at {index}: {reduced.names[index + 1]}")
    if payload_kg > 0.0:
        fid = reduced.getFrameId("gripper_end")
        frame = reduced.frames[fid]
        inertia = pin.Inertia(
            float(payload_kg),
            np.zeros(3),
            np.eye(3) * (0.4 * float(payload_kg) * 0.035**2),
        )
        placement = frame.placement * pin.SE3(np.eye(3), np.array([-0.06, 0.0, 0.0]))
        reduced.appendBodyToJoint(frame.parentJoint, inertia, placement)
    return reduced


class PinocchioDynamics:
    """NominalDynamics implementation backed by Pinocchio CRBA and RNEA."""

    def __init__(self, model: pin.Model, damping=None):
        self.model = model
        self.data = model.createData()
        self.damping = np.zeros(6, dtype=np.float64) if damping is None else np.asarray(damping, dtype=np.float64)
        if self.damping.shape != (6,) or not np.isfinite(self.damping).all():
            raise ValueError("expected finite 6-element damping vector")
        self.bounds = np.column_stack((
            np.asarray(model.lowerPositionLimit, dtype=np.float64),
            np.asarray(model.upperPositionLimit, dtype=np.float64),
        ))

    def terms(self, q, dq, desired_dq):
        q_arr = np.asarray(q, dtype=np.float64)
        dq_arr = np.asarray(dq, dtype=np.float64)
        des_arr = np.asarray(desired_dq, dtype=np.float64)
        mass = pin.crba(self.model, self.data, q_arr)
        # pin.crba populates only the upper triangle of data.M.
        mass = np.triu(mass) + np.triu(mass, 1).T
        bias = pin.nonLinearEffects(self.model, self.data, q_arr, dq_arr) + self.damping * des_arr
        return mass, bias

    def gravity(self, q):
        return pin.computeGeneralizedGravity(self.model, self.data, np.asarray(q, dtype=np.float64)).copy()


def make_pinocchio_pair(urdf_path: Path = URDF, damping=None):
    """Return (nominal_dynamics, unit_1kg_payload_dynamics) without touching MuJoCo."""
    nominal_model = build_reduced_pinocchio_model(urdf_path, payload_kg=0.0)
    unit_model = build_reduced_pinocchio_model(urdf_path, payload_kg=1.0)
    return PinocchioDynamics(nominal_model, damping=damping), PinocchioDynamics(unit_model, damping=damping)
