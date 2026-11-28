"""Cross-engine model checks and actuator/integration evidence."""

import argparse
import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

from .interface import CONTROL_PERIOD, TORQUE_LIMIT
from .model import (HOME, JOINTS, MJCF, RATED, ROOT, URDF,
                    make_model, source_fingerprints)


def audit():
    model = make_model()
    data = mj.MjData(model)
    pmodel = pin.buildModelFromUrdf(str(URDF))
    pdata = pmodel.createData()
    idx = [pmodel.joints[pmodel.getJointId(name)].idx_q for name in JOINTS]
    qpin = pin.neutral(pmodel)
    frame = pmodel.getFrameId("gripper_end")
    urdf = ET.parse(URDF).getroot()
    mjcf = ET.parse(MJCF).getroot()
    comparisons = []
    urdf_axes = []
    for name, bounds in zip(JOINTS, model.jnt_range, strict=True):
        uj = urdf.find(f"joint[@name='{name}']")
        src_joint = mjcf.find(f".//joint[@name='{name}']")
        src_motor = mjcf.find(f"actuator/motor[@joint='{name}']")
        body = model.body(model.jnt_bodyid[model.joint(name).id])
        ul = uj.find("limit").attrib
        urdf_axes.append(np.fromstring(uj.find("axis").get("xyz"), sep=" "))
        comparisons.append(dict(joint=name, motor="RS06" if name in JOINTS[:3] else "RS00",
                                urdf_limits=ul, source_mjcf_limits=src_joint.attrib,
                                source_mjcf_motor=src_motor.attrib, simulation_range=bounds.tolist(),
                                mass_kg=float(body.mass[0]), mass_center_m=body.ipos.tolist(),
                                principal_inertia_kg_m2=body.inertia.tolist()))
    rng = np.random.default_rng(601)
    maxima = np.zeros(5)
    for q in np.vstack((HOME, rng.uniform(*model.jnt_range.T, size=(199, 6)))):
        data.qpos[:] = q
        data.qvel[:] = 0.
        mj.mj_forward(model, data)
        qpin[idx] = q
        pin.framesForwardKinematics(pmodel, pdata, qpin)
        tcp = pdata.oMf[frame]
        pos = np.linalg.norm(data.site("tcp").xpos - tcp.translation)
        rot = Rotation.from_matrix(data.site("tcp").xmat.reshape(3, 3).T @ tcp.rotation).magnitude()
        gravity = np.max(np.abs(data.qfrc_bias - pin.computeGeneralizedGravity(pmodel, pdata, qpin)[idx]))
        pin.crba(pmodel, pdata, qpin)
        mass = np.empty((6, 6))
        mj.mj_fullM(model, data, mass)
        inertia = np.max(np.abs(mass - pdata.M[np.ix_(idx, idx)]))
        axis = max(np.linalg.norm(data.xaxis[i] - pdata.oMi[pmodel.getJointId(name)].rotation
                                  @ urdf_axes[i])
                   for i, name in enumerate(JOINTS))
        maxima = np.maximum(maxima, [pos, rot, gravity, inertia, axis])
    cols = ("tcp_position_m", "tcp_orientation_rad", "gravity_nm", "mass_matrix_kg_m2", "world_axis")
    thresholds = np.array([5e-5, 5e-5, .003, .001, 5e-5])
    torque = np.array([1., -2., 3., -4., 5., -6.])
    data.qpos[:] = HOME
    data.ctrl[:] = torque
    mj.mj_forward(model, data)
    transmission_error = np.max(np.abs(data.qfrc_actuator - torque))
    data.ctrl[:] = 2 * TORQUE_LIMIT
    mj.mj_forward(model, data)
    saturation_error = np.max(np.abs(data.qfrc_actuator - TORQUE_LIMIT))

    traces = {}
    integration_contacts = {}
    for dt in (.002, .001, .0005):
        plant = make_model(timestep=dt)
        state = mj.MjData(plant)
        nominal = mj.MjData(plant)
        state.qpos[:] = HOME
        damping = np.array([4., 4., 3., 1.5, 1., .5])
        gain = np.array([26., 26., 19., 10., 8., 6.])
        trace = []
        peak_contacts = 0
        for k in range(500):
            nominal.qpos[:] = state.qpos
            mj.mj_forward(plant, nominal)
            qd = HOME + .14 * np.sin(2 * np.pi * (k * CONTROL_PERIOD) / 2) * np.array([1, -1, 1, 1, -1, 1])
            state.ctrl[:] = np.clip(nominal.qfrc_bias + gain * (qd - state.qpos)
                                   - damping * state.qvel, -TORQUE_LIMIT, TORQUE_LIMIT)
            mj.mj_step(plant, state, nstep=round(CONTROL_PERIOD / dt))
            trace.append(state.qpos.copy())
            peak_contacts = max(peak_contacts, state.ncon)
        traces[dt] = np.array(trace)
        integration_contacts[str(dt)] = peak_contacts
    errors = {str(dt): float(np.max(np.abs(trace - traces[.0005])))
              for dt, trace in traces.items() if dt != .0005}
    passed = bool(np.all(maxima < thresholds) and transmission_error < 1e-12
                  and saturation_error < 1e-12 and errors["0.001"] < .003
                  and errors["0.002"] < .006 and not any(integration_contacts.values()))
    return dict(source=source_fingerprints(), mujoco=mj.__version__, pinocchio=pin.__version__,
                seed=601, samples=200, source_and_compiled_joints=comparisons,
                error_max=dict(zip(cols, maxima.tolist(), strict=True)),
                thresholds=dict(zip(cols, thresholds.tolist(), strict=True)),
                transmission_error_nm=float(transmission_error),
                actuator_saturation_error_nm=float(saturation_error),
                rated_torque_nm=RATED.tolist(), simulation_cap_nm=TORQUE_LIMIT.tolist(),
                integration_max_abs_delta_rad_vs_0p5ms=errors, integration_contacts=integration_contacts,
                integration_threshold_rad={"0.001": .003, "0.002": .006}, passed=passed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=ROOT / "artifacts/model_audit.json")
    args = parser.parse_args()
    report = audit()
    with open(args.out, "w") as result:
        json.dump(report, result, indent=2, allow_nan=False)
        result.write("\n")
    print({key: value for key, value in report.items() if key not in ("source_and_compiled_joints",)})
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
