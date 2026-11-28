"""Six-axis fixed-base plant built from the pinned Seeed RS description."""

import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .interface import TORQUE_LIMIT

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / "models/upstream"
SOURCE = UPSTREAM / "Rebot_Arm_description/RS"
URDF = SOURCE / "urdf/ReBot_Arm_RS.urdf"
MJCF = SOURCE / "mjcf/rs_arm.xml"
JOINTS = tuple(f"joint{i}" for i in range(1, 7))
RATED = np.array([11., 11., 11., 5., 5., 5.])
TIMESTEP = .001
HOME = np.array([0., 1.05, 1.05, 0., .1, 0.])


def make_xml(payload=0., timestep=TIMESTEP):
    if not np.isfinite(payload) or payload < 0 or not np.isfinite(timestep) or timestep <= 0:
        raise ValueError("invalid payload or timestep")
    root = ET.parse(MJCF).getroot()
    root.find("compiler").set("meshdir", str(SOURCE / "meshes"))
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.attrib.update(timestep=str(timestep), integrator="implicitfast", gravity="0 0 -9.81")
    urdf = ET.parse(URDF).getroot()
    # The gripper is rigid at source zero opening. Preserve both finger masses and meshes.
    gripper = root.find(".//body[@name='gripper_end']")
    gripper.remove(gripper.find("body[@name='gripper_coupler']"))
    for name in ("gripper_left", "gripper_right"):
        body = gripper.find(f"body[@name='{name}']")
        body.remove(body.find("joint"))
    root.remove(root.find("equality"))
    # The fixed base welds to world and its joint-seat mesh overlaps link1.
    # Suppress that mechanical interface only; retain other self-collision pairs.
    ET.SubElement(root.find("contact"), "exclude", body1="base_link", body2="link1")
    actuator = root.find("actuator")
    actuator.remove(actuator.find("motor[@name='joint7_motor']"))
    for name, cap in zip(JOINTS, TORQUE_LIMIT, strict=True):
        joint = root.find(f".//joint[@name='{name}']")
        urdf_limit = urdf.find(f"joint[@name='{name}']/limit")
        low, high = map(float, joint.get("range").split())
        low = max(low, float(urdf_limit.get("lower")))
        high = min(high, float(urdf_limit.get("upper")))
        joint.set("range", f"{low} {high}")
        motor = actuator.find(f"motor[@joint='{name}']")
        source_low, source_high = map(float, motor.get("ctrlrange").split())
        if not low < high or cap > min(-source_low, source_high, float(urdf_limit.get("effort"))):
            raise ValueError(f"limits inconsistent for {name}")
        motor.attrib.update(ctrllimited="true", ctrlrange=f"{-cap} {cap}",
                            forcelimited="true", forcerange=f"{-cap} {cap}")
    if payload:
        # Attached homogeneous sphere, COM 6 cm along the distal -X TCP axis.
        body = ET.SubElement(gripper, "body", name="test_payload", pos="-0.06 0 0")
        inertia = .4 * payload * .035**2
        ET.SubElement(body, "inertial", pos="0 0 0", mass=str(payload),
                      diaginertia=f"{inertia} {inertia} {inertia}")
    return ET.tostring(root, encoding="unicode")


def make_model(payload=0., timestep=TIMESTEP):
    model = mujoco.MjModel.from_xml_string(make_xml(payload, timestep))
    if model.nq != 6 or model.nv != 6 or model.nu != 6:
        raise ValueError("expected six scalar arm joints and six actuators")
    for index, name in enumerate(JOINTS):
        joint = model.joint(name)
        actuator = model.actuator(f"{name}_motor")
        if not (joint.id == index == actuator.id == model.actuator_trnid[index, 0]
                and model.jnt_type[index] == mujoco.mjtJoint.mjJNT_HINGE
                and model.actuator_gear[index, 0] == 1):
            raise ValueError(f"unexpected transmission for {name}")
    return model


def source_fingerprints():
    return {"revision": (UPSTREAM / "REVISION").read_text().strip(),
            **{path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in (URDF, MJCF)}}
