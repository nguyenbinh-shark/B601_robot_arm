"""Dynamic MuJoCo task scene builders for realistic B601-RS manipulation scenarios."""

import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .model import MJCF, ROOT
from .plant_perturbations import PerturbationProfile, apply_perturbations_to_model

GRASP_SCENE_XML = MJCF.with_name("rs_grasp_scene.xml")
ARM_XML = MJCF.resolve()
MESH_DIR = (MJCF.parent.parent / "meshes").resolve()

RED_ZONE_XY = np.array([0.49, -0.16])
BLUE_ZONE_XY = np.array([0.49, 0.00])
YELLOW_ZONE_XY = np.array([0.49, 0.16])
WIDE_SORTING_XY = ((0.26, 0.18), (0.24, -0.21), (0.33, -0.14))
WIDE_SORTING_ZONES_XY = np.array([[0.48, -0.21], [0.48, 0.09], [0.46, 0.24]])
WIDE_STACK_RED_XY = (0.43, -0.15)
WIDE_STACK_BLUE_XY = (0.25, 0.18)
PEG_PICK_XY = (0.30, 0.08)
PEG_SOCKET_XY = (0.42, -0.04)
WIDE_PEG_PICK_XY = (0.29, 0.16)
WIDE_PEG_SOCKET_XY = (0.43, -0.15)
OBSTACLE_PICK_XY = (0.35, 0.13)
WIDE_OBSTACLE_PICK_XY = (0.32, 0.23)


def _base_scene_root(friction: float = 0.60) -> ET.Element:
    root = ET.parse(GRASP_SCENE_XML).getroot()
    inc = root.find("include")
    if inc is not None:
        inc.set("file", str(ARM_XML))
    comp = root.find("compiler")
    if comp is not None:
        comp.set("meshdir", str(MESH_DIR))
    # Set realistic table and default object/finger friction instead of upstream 3.5.
    for gname in ("red_cube_geom", "blue_block_geom", "yellow_cylinder_geom"):
        geom = root.find(f".//geom[@name='{gname}']")
        if geom is not None:
            geom.set("friction", f"{friction:.3f} {0.04 * friction:.4f} {0.005 * friction:.5f}")
    # Also ensure finger collision pads use realistic friction consistent with object friction.
    return root


def _set_body_pose(
    root: ET.Element,
    body_name: str,
    pos: tuple[float, float, float] | np.ndarray,
    yaw_rad: float = 0.0,
    *,
    mass_kg: float | None = None,
    friction: float | None = None,
    com_offset: tuple[float, float, float] | None = None,
) -> None:
    body = root.find(f".//body[@name='{body_name}']")
    if body is None:
        raise ValueError(f"missing body {body_name} in scene")
    body.set("pos", f"{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}")
    quat_xyzw = Rotation.from_euler("z", float(yaw_rad)).as_quat()
    # MuJoCo quaternion format is w x y z.
    body.set("quat", f"{quat_xyzw[3]:.6f} {quat_xyzw[0]:.6f} {quat_xyzw[1]:.6f} {quat_xyzw[2]:.6f}")
    geom = body.find("geom")
    if geom is not None:
        if mass_kg is not None:
            geom.set("mass", f"{mass_kg:.5f}")
        if friction is not None:
            geom.set("friction", f"{friction:.3f} {0.04 * friction:.4f} {0.005 * friction:.5f}")
    if com_offset is not None and mass_kg is not None:
        # Remove geom mass and place explicit inertial element with offset COM.
        if geom is not None and "mass" in geom.attrib:
            del geom.attrib["mass"]
        inert = body.find("inertial")
        if inert is None:
            inert = ET.SubElement(body, "inertial")
        inertia = 0.4 * float(mass_kg) * (0.024 ** 2)
        inert.set("pos", f"{com_offset[0]:.5f} {com_offset[1]:.5f} {com_offset[2]:.5f}")
        inert.set("mass", f"{mass_kg:.5f}")
        inert.set("diaginertia", f"{inertia:.6f} {inertia:.6f} {inertia:.6f}")


def _compile_scene(root: ET.Element, friction: float, perturbation: PerturbationProfile | None) -> mj.MjModel:
    xml_str = ET.tostring(root, encoding="unicode")
    model = mj.MjModel.from_xml_string(xml_str)
    # Set finger tip pad friction to realistic value as well.
    for gid in range(model.ngeom):
        gname = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, gid) or ""
        if "gripper_left_" in gname or "gripper_right_" in gname:
            model.geom_friction[gid] = [friction, 0.04 * friction, 0.005 * friction]
    if perturbation is not None:
        apply_perturbations_to_model(model, perturbation)
    return model


def build_sorting_model(
    seed: int = 601,
    *,
    friction: float = 0.60,
    perturbation: PerturbationProfile | None = None,
    wide: bool = False,
) -> mj.MjModel:
    """T1: 3 objects randomized inside unclipped D435i FOV with realistic friction."""
    root = _base_scene_root(friction=friction)
    rng = np.random.default_rng(seed)
    # Sample 3 well-separated XY centers in x=[0.24, 0.36], y=[-0.21, 0.14].
    placed = []
    specs = [("red_cube", 0.1225), ("blue_block", 0.1190), ("yellow_cylinder", 0.1260)]
    if wide:
        normal_zones = np.array([RED_ZONE_XY, BLUE_ZONE_XY, YELLOW_ZONE_XY])
        for (name, z0), color, pick_xy, shift in zip(
            specs, ("red", "blue", "yellow"), WIDE_SORTING_XY, WIDE_SORTING_ZONES_XY - normal_zones,
        ):
            _set_body_pose(root, name, (*pick_xy, z0), yaw_rad=float(rng.uniform(-0.20, 0.20)), friction=friction)
            for side in "nsew":
                geom = root.find(f".//geom[@name='{color}_zone_{side}']")
                pos = np.fromstring(geom.attrib["pos"], sep=" ")
                pos[:2] += shift
                geom.set("pos", " ".join(f"{coordinate:.5f}" for coordinate in pos))
        return _compile_scene(root, friction, perturbation)
    for name, z0 in specs:
        for _ in range(200):
            xy = np.array([rng.uniform(0.24, 0.36), rng.uniform(-0.21, 0.14)])
            if all(np.linalg.norm(xy - prev) >= 0.095 for prev in placed):
                placed.append(xy)
                yaw = float(rng.uniform(-0.35, 0.35))
                _set_body_pose(root, name, (xy[0], xy[1], z0), yaw_rad=yaw, friction=friction)
                break
        else:
            raise RuntimeError(f"failed to sample separated pose for {name}")
    return _compile_scene(root, friction, perturbation)


def build_stacking_model(
    seed: int = 602,
    *,
    friction: float = 0.65,
    perturbation: PerturbationProfile | None = None,
    wide: bool = False,
) -> mj.MjModel:
    """T2: Precision stacking (blue_block atop red_cube)."""
    root = _base_scene_root(friction=friction)
    rng = np.random.default_rng(seed)
    red_xy = np.array([0.41 + rng.uniform(-0.015, 0.015), -0.04 + rng.uniform(-0.02, 0.02)])
    blue_xy = np.array([0.30 + rng.uniform(-0.015, 0.015), 0.08 + rng.uniform(-0.02, 0.02)])
    if wide:
        red_xy, blue_xy = WIDE_STACK_RED_XY, WIDE_STACK_BLUE_XY
    _set_body_pose(root, "red_cube", (red_xy[0], red_xy[1], 0.1225), yaw_rad=0.0, friction=friction)
    _set_body_pose(root, "blue_block", (blue_xy[0], blue_xy[1], 0.1190), yaw_rad=float(rng.uniform(-0.2, 0.2)), friction=friction)
    # Move yellow cylinder outside main workspace to avoid accidental bumps.
    _set_body_pose(root, "yellow_cylinder", (0.20, 0.34, 0.1260), yaw_rad=0.0, friction=friction)
    return _compile_scene(root, friction, perturbation)


def build_heavy_pick_model(
    mass_kg: float = 1.5,
    *,
    com_offset_m: tuple[float, float, float] = (0.012, -0.008, 0.0),
    friction: float = 0.70,
    perturbation: PerturbationProfile | None = None,
    finger_sliding_friction: float | None = None,
) -> mj.MjModel:
    """T3: Heavy graspable payload with shifted COM inside torque-feasible workspace."""
    root = _base_scene_root(friction=friction)
    # Park unused objects clear of pick/place zones.
    _set_body_pose(root, "red_cube", (0.20, -0.34, 0.1225), friction=friction)
    _set_body_pose(root, "yellow_cylinder", (0.20, 0.34, 0.1260), friction=friction)
    _set_body_pose(
        root,
        "blue_block",
        (0.30, 0.06, 0.1190),
        yaw_rad=0.0,
        mass_kg=float(mass_kg),
        friction=friction,
        com_offset=com_offset_m,
    )
    model = _compile_scene(root, friction, perturbation)
    if finger_sliding_friction is not None:
        for gid in range(model.ngeom):
            name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, gid) or ""
            if name.startswith(("gripper_left_", "gripper_right_")):
                model.geom_friction[gid, 0] = finger_sliding_friction
    return model


def build_peg_in_hole_model(
    clearance_mm: float = 2.5,
    *,
    friction: float = 0.45,
    perturbation: PerturbationProfile | None = None,
    wide: bool = False,
) -> mj.MjModel:
    """T4: Graspable green peg + 4-wall orange socket with specified radial clearance."""
    root = _base_scene_root(friction=friction)
    _set_body_pose(root, "red_cube", (0.20, -0.34, 0.1225), friction=friction)
    _set_body_pose(root, "blue_block", (0.20, 0.34, 0.1190), friction=friction)
    _set_body_pose(root, "yellow_cylinder", (0.20, 0.25, 0.1260), friction=friction)

    wb = root.find("worldbody")
    asset = root.find("asset")
    ET.SubElement(asset, "material", name="rs_green", rgba="0.10 0.72 0.28 1")
    ET.SubElement(asset, "material", name="rs_orange", rgba="0.96 0.42 0.06 1")

    # Cylindrical peg (radius 13 mm, height 56 mm -> half-height 28 mm, center Z = 0.128 m).
    peg_r = 0.013
    peg_hh = 0.028
    pick_x, pick_y = WIDE_PEG_PICK_XY if wide else PEG_PICK_XY
    peg = ET.SubElement(wb, "body", name="peg_body", pos=f"{pick_x} {pick_y} {0.100 + peg_hh:.5f}")
    ET.SubElement(peg, "freejoint", name="peg_freejoint")
    ET.SubElement(
        peg, "geom", name="peg_geom", type="cylinder", size=f"{peg_r:.4f} {peg_hh:.4f}",
        material="rs_green", mass="0.085",
        friction=f"{friction:.3f} {0.03 * friction:.4f} {0.004 * friction:.5f}",
        solref="0.002 1", solimp="0.99 0.995 0.0005",
    )

    # Fixed 4-wall square socket centered at (0.42, -0.04) on the 0.10 m tabletop.
    cx, cy = WIDE_PEG_SOCKET_XY if wide else PEG_SOCKET_XY
    inner_half = peg_r + (float(clearance_mm) * 0.001)
    wall_t = 0.014
    wall_h = 0.028
    wall_z = 0.100 + wall_h * 0.5
    off = inner_half + wall_t * 0.5
    span = inner_half + wall_t
    socket = ET.SubElement(wb, "body", name="peg_socket", pos="0 0 0")
    walls = [
        ("socket_n", cx, cy + off, span, wall_t * 0.5),
        ("socket_s", cx, cy - off, span, wall_t * 0.5),
        ("socket_e", cx + off, cy, wall_t * 0.5, inner_half),
        ("socket_w", cx - off, cy, wall_t * 0.5, inner_half),
    ]
    for wname, wx, wy, sx, sy in walls:
        ET.SubElement(
            socket, "geom", name=wname, type="box",
            pos=f"{wx:.5f} {wy:.5f} {wall_z:.5f}",
            size=f"{sx:.5f} {sy:.5f} {wall_h * 0.5:.5f}",
            material="rs_orange",
            friction=f"{friction:.3f} 0.01 0.002",
            solref="0.003 1", solimp="0.98 0.995 0.0005",
        )
    return _compile_scene(root, friction, perturbation)


def build_wiping_model(
    *,
    friction: float = 0.40,
    perturbation: PerturbationProfile | None = None,
    wide: bool = False,
) -> mj.MjModel:
    """T5: Clean tabletop wiping strip with sliding friction and soft contact compliance."""
    root = _base_scene_root(friction=friction)
    _set_body_pose(root, "red_cube", (0.19, -0.35, 0.1225), friction=friction)
    _set_body_pose(root, "blue_block", (0.19, 0.35, 0.1190), friction=friction)
    _set_body_pose(root, "yellow_cylinder", (0.19, 0.27, 0.1260), friction=friction)

    # Set softer table contact compliance (solref 0.012 1) so 2-3 mm penetration produces ~3-10 N contact force.
    table = root.find(".//geom[@name='task_table_geom']")
    if table is not None:
        table.set("friction", f"{friction:.3f} 0.01 0.001")
        table.set("solref", "0.012 1.0")
        table.set("solimp", "0.90 0.95 0.001")

    wb = root.find("worldbody")
    asset = root.find("asset")
    ET.SubElement(asset, "material", name="rs_wipe_strip", rgba="0.15 0.78 0.72 0.7")
    ET.SubElement(
        wb, "geom", name="wipe_strip_marker", type="box",
        pos="0.38 0.00 0.1008", size="0.07 0.12 0.0008" if wide else "0.06 0.08 0.0008",
        material="rs_wipe_strip", contype="0", conaffinity="0",
    )
    return _compile_scene(root, friction, perturbation)


def build_obstacle_model(
    wall_height_m: float = 0.18,
    *,
    friction: float = 0.60,
    perturbation: PerturbationProfile | None = None,
    wide: bool = False,
) -> mj.MjModel:
    """T6: Pick-and-place across an 18 cm central divider wall."""
    root = _base_scene_root(friction=friction)
    _set_body_pose(root, "red_cube", (0.19, -0.35, 0.1225), friction=friction)
    _set_body_pose(root, "yellow_cylinder", (0.19, 0.35, 0.1260), friction=friction)
    pick_xy = WIDE_OBSTACLE_PICK_XY if wide else OBSTACLE_PICK_XY
    _set_body_pose(root, "blue_block", (*pick_xy, 0.1190), yaw_rad=0.0, friction=friction)

    wb = root.find("worldbody")
    asset = root.find("asset")
    ET.SubElement(asset, "material", name="rs_wall", rgba="0.22 0.25 0.30 1")
    half_h = 0.5 * float(wall_height_m)
    wall = ET.SubElement(wb, "body", name="obstacle_wall", pos=f"0.37 -0.01 {0.100 + half_h:.5f}")
    ET.SubElement(
        wall, "geom", name="obstacle_wall_geom", type="box",
        size=f"0.14 0.012 {half_h:.5f}", material="rs_wall",
        friction="0.8 0.02 0.002", solref="0.003 1", solimp="0.98 0.995 0.0005",
    )
    return _compile_scene(root, friction, perturbation)
