"""End-to-end realistic manipulation scenarios (T1-T7) with closed-loop RGB-D vision & Virtual CAN HIL."""

from dataclasses import dataclass, replace
import math
from pathlib import Path
import tempfile
import time

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicHermiteSpline, make_interp_spline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .app_session import HardwareSession, SessionMode
from .camera_config import CameraRole
from .grasp_sim import GraspSimulation
from .hw_config import DEFAULT_CONFIG_PATH, BringupProfile, load_hw_config, save_hw_config
from .interface import CONTROL_PERIOD as DT, TORQUE_RATE, Reference
from .model import HOME, JOINTS, RATED, make_model
from .perception import (
    DEFAULT_OBJECT_SPECS,
    ColorObjectSpec,
    DetectedObject,
    detect_objects_rgbd,
    refine_pose_with_wrist,
)
from .plant_perturbations import PerturbationProfile
from .real_scenes import (
    BLUE_ZONE_XY,
    OBSTACLE_PICK_XY,
    PEG_SOCKET_XY,
    RED_ZONE_XY,
    WIDE_OBSTACLE_PICK_XY,
    WIDE_PEG_SOCKET_XY,
    WIDE_SORTING_ZONES_XY,
    YELLOW_ZONE_XY,
    build_heavy_pick_model,
    build_obstacle_model,
    build_peg_in_hole_model,
    build_sorting_model,
    build_stacking_model,
    build_wiping_model,
)
from .sim_cameras import CameraNoiseProfile, SimDualCameraRig
from .trajectory import phase
from .virtual_can_plant import FaultInjectionConfig

Q_OBSERVE = np.array([2.5, 1.05, 1.05, 0.0, 0.1, 0.0], dtype=np.float64)
DEFAULT_SEED = np.array([-0.3059, 1.0149, 0.4845, -0.1029, -0.2492, -0.1792], dtype=np.float64)
ROBOT_BODIES = {
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6",
    "gripper_end", "gripper_left", "gripper_right", "gripper_coupler",
}
OPEN_JAW_M = 0.033
CLOSED_JAW_M = 0.000
WIDE_HEAVY_TARGET_XY = (0.36, -0.23)
WIDE_OBSTACLE_TARGET_XY = (0.46, -0.25)


def _safe_spline_duration(spline: CubicHermiteSpline, min_s: float = 1.0) -> float:
    """Guarantee |dq_d| <= 1.60 rad/s and |ddq_d| <= 7.50 rad/s^2 across [0, 1]."""
    us = np.linspace(0.0, 1.0, 201)
    max_v = float(np.max(np.abs(spline(us, 1))))
    max_a = float(np.max(np.abs(spline(us, 2))))
    t_vel = (1.875 * max_v) / 1.60 if max_v > 0.0 else 0.0
    t_acc = math.sqrt((max_a * (1.875 ** 2) + max_v * 5.774) / 7.50) if (max_a > 0.0 or max_v > 0.0) else 0.0
    return max(float(min_s), t_vel, t_acc)


def _safe_move_duration(q_a: np.ndarray, q_b: np.ndarray, min_s: float = 1.0, max_joint_speed: float = 0.72) -> float:
    """Compute CommandGuard-safe quintic duration (peak vel = 1.875 * dq / T < 2.0 rad/s)."""
    dq_max = float(np.max(np.abs(np.asarray(q_b) - np.asarray(q_a))))
    return max(float(min_s), dq_max / max(max_joint_speed, 0.1) + 0.45)


def radial_rotation(xy: np.ndarray, pitch_deg: float = 35.0, yaw_offset: float = 0.0) -> Rotation:
    yaw = float(math.atan2(float(xy[1]), float(xy[0]))) + float(yaw_offset)
    return Rotation.from_euler("z", yaw) * Rotation.from_euler("y", float(pitch_deg), degrees=True)


def grasp_tcp_for_object(center_xyz: np.ndarray, rot: Rotation, grasp_z_override: float | None = None) -> np.ndarray:
    """Apply the 19 mm gripper_end->finger-pad offset along local +X of ROT."""
    z_target = float(center_xyz[2] + 0.017) if grasp_z_override is None else float(grasp_z_override)
    base = np.array([float(center_xyz[0]), float(center_xyz[1]), z_target], dtype=np.float64)
    return base + 0.019 * rot.as_matrix()[:, 0]


def solve_ik(
    model: mj.MjModel,
    target_pos: np.ndarray,
    rot: Rotation,
    seed: np.ndarray | None = None,
    *,
    tol: float = 1e-4,
) -> np.ndarray:
    data = mj.MjData(model)
    low = np.array([model.jnt_range[model.joint(n).id, 0] for n in JOINTS]) + 0.004
    high = np.array([model.jnt_range[model.joint(n).id, 1] for n in JOINTS]) - 0.004
    yaw = float(math.atan2(float(target_pos[1]), float(target_pos[0])))
    radial_seed = np.clip(np.array([-yaw, 1.0, 0.7, -0.1, -0.2, 0.0]), low, high)

    candidates = [s for s in (seed, radial_seed, DEFAULT_SEED, HOME) if s is not None]

    def residual(q):
        data.qpos[:6] = q
        mj.mj_kinematics(model, data)
        site = data.site("tcp")
        return np.r_[site.xpos - target_pos,
                     0.15 * (rot.inv() * Rotation.from_matrix(site.xmat.reshape(3, 3))).as_rotvec()]

    best_q = None
    best_err = math.inf
    for cand in candidates:
        x0 = np.clip(np.asarray(cand, dtype=np.float64), low, high)
        res = least_squares(residual, x0, bounds=(low, high), max_nfev=120, gtol=1e-10, ftol=1e-10, xtol=1e-10)
        err = float(np.linalg.norm(res.fun[:3]))
        if err < best_err:
            best_err = err
            best_q = res.x.copy()
        if best_err < tol:
            return best_q
    if best_err > 0.004:
        raise ValueError(f"IK failed for {target_pos.tolist()}: err={best_err * 1000.0:.2f} mm")
    return best_q


def make_cartesian_spline(
    model: mj.MjModel,
    start_pos: np.ndarray,
    stop_pos: np.ndarray,
    rot: Rotation,
    seed: np.ndarray,
    *,
    n_pts: int = 13,
) -> tuple[CubicHermiteSpline, np.ndarray]:
    points = []
    cur = seed
    for pos in np.linspace(start_pos, stop_pos, n_pts):
        cur = solve_ik(model, pos, rot, cur)
        points.append(cur)
    pts = np.asarray(points, dtype=np.float64)
    ts = np.linspace(0.0, 1.0, len(pts))
    slopes = np.gradient(pts, ts, axis=0)
    slopes[0] = 0.0
    slopes[-1] = 0.0
    return CubicHermiteSpline(ts, pts, slopes), pts[-1]


def make_joint_spline(waypoints: list[np.ndarray] | np.ndarray) -> CubicHermiteSpline:
    pts = np.asarray(waypoints, dtype=np.float64)
    if len(pts) == 2:
        pts = np.vstack((pts[0], 0.5 * (pts[0] + pts[1]), pts[1]))
    ts = np.linspace(0.0, 1.0, len(pts))
    slopes = np.gradient(pts, ts, axis=0)
    slopes[0] = 0.0
    slopes[-1] = 0.0
    return CubicHermiteSpline(ts, pts, slopes)


def _is_q_collision_free(
    model: mj.MjModel,
    data: mj.MjData,
    q: np.ndarray,
    forbidden_geoms: set[int],
    robot_geoms: set[int],
) -> bool:
    data.qpos[:6] = q
    mj.mj_forward(model, data)
    for c in data.contact[:data.ncon]:
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in robot_geoms and g2 in forbidden_geoms) or (g2 in robot_geoms and g1 in forbidden_geoms):
            return False
        if g1 in robot_geoms and g2 in robot_geoms:
            return False
    return True


def _segment_free(
    model: mj.MjModel,
    data: mj.MjData,
    q_a: np.ndarray,
    q_b: np.ndarray,
    forbidden_geoms: set[int],
    robot_geoms: set[int],
    steps: int = 18,
) -> bool:
    for alpha in np.linspace(0.0, 1.0, steps):
        if not _is_q_collision_free(model, data, (1.0 - alpha) * q_a + alpha * q_b, forbidden_geoms, robot_geoms):
            return False
    return True


def plan_collision_free_spline(
    model: mj.MjModel,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    *,
    obstacle_names: tuple[str, ...] = ("obstacle_wall_geom", "task_table_geom"),
    seed: int = 601,
) -> CubicHermiteSpline:
    """Plan a collision-free joint spline using direct check -> elevated via -> seeded RRT-Connect."""
    data = mj.MjData(model)
    robot_ids = {model.body(b).id for b in ROBOT_BODIES}
    robot_geoms = {gid for gid in range(model.ngeom) if int(model.geom_bodyid[gid]) in robot_ids}
    forbidden_geoms = set()
    for name in obstacle_names:
        try:
            forbidden_geoms.add(model.geom(name).id)
        except KeyError:
            pass

    if _segment_free(model, data, q_start, q_goal, forbidden_geoms, robot_geoms):
        return make_joint_spline([q_start, q_goal])

    # Try elevated radial arch via-points (fast, smooth over-wall trajectory).
    q_mid_hi = 0.5 * (q_start + q_goal)
    for j2, j3 in ((1.45, 0.35), (1.60, 0.25), (1.35, 0.45)):
        via1 = q_start.copy()
        via1[1], via1[2] = j2, j3
        via2 = q_goal.copy()
        via2[1], via2[2] = j2, j3
        mid = q_mid_hi.copy()
        mid[1], mid[2] = j2, j3
        if (_segment_free(model, data, q_start, via1, forbidden_geoms, robot_geoms)
                and _segment_free(model, data, via1, mid, forbidden_geoms, robot_geoms)
                and _segment_free(model, data, mid, via2, forbidden_geoms, robot_geoms)
                and _segment_free(model, data, via2, q_goal, forbidden_geoms, robot_geoms)):
            return make_joint_spline([q_start, via1, mid, via2, q_goal])

    # Seeded RRT-Connect fallback in 6D joint space.
    low = np.array([model.jnt_range[model.joint(n).id, 0] for n in JOINTS]) + 0.01
    high = np.array([model.jnt_range[model.joint(n).id, 1] for n in JOINTS]) - 0.01
    rng = np.random.default_rng(seed)
    tree_a = [(q_start.copy(), -1)]
    tree_b = [(q_goal.copy(), -1)]
    swapped = False
    step_size = 0.22

    def _nearest(tree, target):
        dists = [float(np.linalg.norm(node - target)) for node, _ in tree]
        return int(np.argmin(dists))

    for it in range(400):
        q_rand = (q_start if swapped else q_goal) if (it % 7 == 0) else rng.uniform(low, high)
        idx_a = _nearest(tree_a, q_rand)
        q_near = tree_a[idx_a][0]
        diff = q_rand - q_near
        dist = float(np.linalg.norm(diff))
        q_new = q_rand if dist <= step_size else q_near + (step_size / dist) * diff
        if not _segment_free(model, data, q_near, q_new, forbidden_geoms, robot_geoms, steps=8):
            tree_a, tree_b = tree_b, tree_a
            swapped = not swapped
            continue
        tree_a.append((q_new, idx_a))
        new_idx_a = len(tree_a) - 1

        idx_b = _nearest(tree_b, q_new)
        q_b = tree_b[idx_b][0]
        if _segment_free(model, data, q_b, q_new, forbidden_geoms, robot_geoms, steps=12):
            path_a, path_b = [], []
            cur = new_idx_a
            while cur != -1:
                path_a.append(tree_a[cur][0])
                cur = tree_a[cur][1]
            cur = idx_b
            while cur != -1:
                path_b.append(tree_b[cur][0])
                cur = tree_b[cur][1]
            raw_path = path_a[::-1] + path_b
            if swapped:
                raw_path = raw_path[::-1]
            # Shortcut smoothing.
            smoothed = [raw_path[0]]
            i = 0
            while i < len(raw_path) - 1:
                j = len(raw_path) - 1
                while j > i + 1:
                    if _segment_free(model, data, raw_path[i], raw_path[j], forbidden_geoms, robot_geoms, steps=12):
                        break
                    j -= 1
                smoothed.append(raw_path[j])
                i = j
            return make_joint_spline(smoothed)
        tree_a, tree_b = tree_b, tree_a
        swapped = not swapped

    # Fallback elevated spline if RRT budget exceeded.
    return make_joint_spline([q_start, np.array([q_start[0], 1.5, 0.3, 0.0, 0.0, 0.0]),
                              np.array([q_goal[0], 1.5, 0.3, 0.0, 0.0, 0.0]), q_goal])


@dataclass
class TraceLog:
    times: list[float]
    q: list[np.ndarray]
    q_ref: list[np.ndarray]
    torque: list[np.ndarray]
    est_kg: list[float]
    tcp_xyz: list[np.ndarray]
    table_force_n: list[float]
    unexpected_contacts: set[tuple[str, str]]
    slew_violations: int = 0
    prev_tau: np.ndarray | None = None
    states: list | None = None
    state_stride: int = 0
    initial_q: np.ndarray | None = None

    @classmethod
    def create(cls, state_stride: int = 0) -> "TraceLog":
        return cls([], [], [], [], [], [], [], set(), 0, None, [] if state_stride > 0 else None, state_stride)


def _execute_spline(
    sim: GraspSimulation,
    spline: CubicHermiteSpline,
    duration_s: float,
    jaw_m: float,
    log: TraceLog,
    *,
    allowed_contact_bodies: set[str] = (),
    forbidden_contact_bodies: set[str] = (),
    contact_freeze: bool = False,
    perturbation: PerturbationProfile | None = None,
    rng: np.random.Generator | None = None,
    tcp_dither_amp: float = 0.0,
) -> None:
    m, d = sim.model, sim.data
    robot_ids = {m.body(b).id for b in ROBOT_BODIES}
    table_id = m.body("task_table").id
    tcp_id = m.site("tcp").id
    n_ticks = max(1, round(duration_s / DT))
    delay_q = []
    if log.states is not None and log.initial_q is None:
        log.initial_q = d.qpos[sim.positions[:6]].copy()

    if sim._hac_backend is not None:
        sim._hac_backend.set_contact_freeze(bool(contact_freeze))

    for tick in range(n_ticks):
        u, du, ddu = phase(tick * DT, duration_s)
        q_d = spline(u)
        if tcp_dither_amp > 0.0:
            q_d = q_d.copy()
            q_d[0] += tcp_dither_amp * math.sin(2.0 * math.pi * 2.5 * tick * DT)
            q_d[3] += 0.5 * tcp_dither_amp * math.cos(2.0 * math.pi * 2.5 * tick * DT)
        dq_d = spline(u, 1) * du
        ddq_d = spline(u, 2) * (du ** 2) + spline(u, 1) * ddu
        sim.target[:6] = np.clip(q_d, *sim.limits[:6].T)
        sim.target[6] = float(np.clip(jaw_m, *sim.limits[6]))

        # Optional sensor noise / jitter perturbation.
        if perturbation is not None and rng is not None and perturbation.loop_jitter_ms > 0.0 and sim._hac_backend is not None:
            dt_jit = max(0.0025, DT + float(rng.uniform(-perturbation.loop_jitter_ms, perturbation.loop_jitter_ms)) * 1e-3)
            sim._hac_backend.set_dt(dt_jit)
        elif sim._hac_backend is not None:
            sim._hac_backend.set_dt(None)

        sim.step(velocity=dq_d, acceleration=ddq_d)
        tau = sim.torque.copy()
        if log.prev_tau is not None:
            if np.any(np.abs(tau - log.prev_tau) > TORQUE_RATE * DT + 1e-6):
                log.slew_violations += 1
        log.prev_tau = tau

        # Inspect contacts & table normal force.
        table_f = 0.0
        cf = np.zeros(6, dtype=np.float64)
        for ci in range(d.ncon):
            c = d.contact[ci]
            b1 = m.body(int(m.geom_bodyid[c.geom1])).name
            b2 = m.body(int(m.geom_bodyid[c.geom2])).name
            pair = {b1, b2}
            if int(m.geom_bodyid[c.geom1]) == table_id or int(m.geom_bodyid[c.geom2]) == table_id:
                if (int(m.geom_bodyid[c.geom1]) in robot_ids) or (int(m.geom_bodyid[c.geom2]) in robot_ids):
                    mj.mj_contactForce(m, d, ci, cf)
                    table_f += abs(float(cf[0]))
            if pair & ROBOT_BODIES:
                other = pair - ROBOT_BODIES
                if not other:
                    log.unexpected_contacts.add(tuple(sorted(pair)))
                else:
                    other_name = next(iter(other))
                    if other_name in forbidden_contact_bodies or (other_name not in allowed_contact_bodies):
                        log.unexpected_contacts.add(tuple(sorted(pair)))

        log.times.append(float(d.time))
        log.q.append(d.qpos[sim.positions[:6]].copy())
        log.q_ref.append(q_d.copy())
        log.torque.append(tau)
        log.est_kg.append(float(sim.estimated_payload_kg))
        log.tcp_xyz.append(d.site_xpos[tcp_id].copy())
        log.table_force_n.append(table_f)
        if log.states is not None and log.state_stride > 0 and (len(log.times) % log.state_stride == 0):
            log.states.append((float(d.time), sim.snapshot()["state"], float(sim.estimated_payload_kg), float(table_f)))
        _ = delay_q

    if sim._hac_backend is not None and contact_freeze:
        # Hold freeze 1 extra tick boundary so exit-contact residual impulse does not leak.
        sim._hac_backend.set_contact_freeze(False)


def _move_to(
    sim: GraspSimulation,
    q_goal: np.ndarray,
    duration_s: float,
    jaw_m: float,
    log: TraceLog,
    *,
    start_q: np.ndarray | None = None,
    **kwargs,
) -> None:
    q_cur = sim.data.qpos[sim.positions[:6]].copy() if start_q is None else start_q
    safe_dur = _safe_move_duration(q_cur, q_goal, min_s=duration_s)
    spline = make_joint_spline([q_cur, q_goal])
    _execute_spline(sim, spline, safe_dur, jaw_m, log, **kwargs)


def _hold_pose(
    sim: GraspSimulation,
    q_hold: np.ndarray,
    duration_s: float,
    jaw_m: float,
    log: TraceLog,
    **kwargs,
) -> None:
    spline = make_joint_spline([q_hold, q_hold, q_hold])
    _execute_spline(sim, spline, duration_s, jaw_m, log, **kwargs)


def _summarize_log(log: TraceLog, start_t: float = 0.0) -> dict:
    tau_arr = np.abs(np.asarray(log.torque, dtype=np.float64)) if log.torque else np.zeros((1, 6))
    q_arr = np.asarray(log.q, dtype=np.float64)
    qref_arr = np.asarray(log.q_ref, dtype=np.float64)
    tcp = np.asarray(log.tcp_xyz, dtype=np.float64)
    return {
        "duration_s": float(log.times[-1] - start_t) if log.times else 0.0,
        "joint_rmse_rad": float(np.sqrt(np.mean(np.square(q_arr - qref_arr)))) if len(q_arr) else 0.0,
        "peak_rated_fraction": float(np.max(tau_arr / RATED)),
        "rated_exceed_seconds_max_joint": float(np.max(np.sum(tau_arr > RATED, axis=0) * DT)),
        "slew_violations": int(log.slew_violations),
        "unexpected_contacts": sorted(log.unexpected_contacts),
        "tcp_distance_m": float(np.linalg.norm(np.diff(tcp, axis=0), axis=1).sum()) if len(tcp) else 0.0,
        "tcp_xy_span_m": np.ptp(tcp[:, :2], axis=0).tolist() if len(tcp) else [0.0, 0.0],
    }


def _attach_recording(result: dict, log: TraceLog, sim: GraspSimulation) -> dict:
    if log.states is not None and log.times:
        time_s = np.asarray(log.times)
        # Pair each command with the measured position at the start of the same tick.
        measured_q = np.vstack((log.initial_q, np.asarray(log.q)[:-1]))
        reference_q = np.clip(log.q_ref, *sim.limits[:6].T)
        state = mj.MjData(sim.model)
        site = state.site("tcp")
        measured_xyz = np.empty((len(time_s), 3))
        reference_xyz = np.empty_like(measured_xyz)
        for positions, xyz in ((measured_q, measured_xyz), (reference_q, reference_xyz)):
            for q, point in zip(positions, xyz, strict=True):
                state.qpos[sim.positions[:6]] = q
                mj.mj_kinematics(sim.model, state)
                point[:] = site.xpos
        result["_states"] = log.states
        result["_trace"] = {
            "time_s": time_s,
            "tcp_xyz_m": np.asarray(log.tcp_xyz),
            "tracking_time_s": np.r_[0.0, time_s[:-1]],
            "tracking_measured_xyz_m": measured_xyz,
            "tracking_reference_xyz_m": reference_xyz,
            "tracking_error_mm": 1000.0 * np.linalg.norm(measured_xyz - reference_xyz, axis=1),
            "torque_nm": np.asarray(log.torque),
            "estimated_payload_kg": np.asarray(log.est_kg),
            "table_force_n": np.asarray(log.table_force_n),
        }
    return result


def _vision_detect_all(
    sim: GraspSimulation,
    rig: SimDualCameraRig,
    log: TraceLog,
    specs: tuple[ColorObjectSpec, ...],
    *,
    allowed: set[str],
    skip_move: bool = False,
) -> dict[str, DetectedObject]:
    if not skip_move:
        _move_to(sim, Q_OBSERVE, 1.4, OPEN_JAW_M, log, allowed_contact_bodies=allowed)
    frame = rig.capture(sim.data, CameraRole.OVERHEAD)
    dets = detect_objects_rgbd(frame, rig.extrinsics[CameraRole.OVERHEAD], specs=specs)
    return {d.label: d for d in dets}


def _vision_pick_and_place(
    sim: GraspSimulation,
    rig: SimDualCameraRig | None,
    log: TraceLog,
    coarse_pos: np.ndarray,
    spec: ColorObjectSpec | None,
    place_xy: np.ndarray,
    place_z: float,
    *,
    allowed: set[str],
    pitch_deg: float = 35.0,
    lift_m: float = 0.085,
    use_wrist_refine: bool = True,
    obstacle_avoid: bool = False,
    grasp_z_override: float | None = None,
    release_open: bool = True,
    carry_freeze: bool = False,
    perturbation: PerturbationProfile | None = None,
    rng: np.random.Generator | None = None,
) -> dict:
    m = sim.model
    rot_pick = radial_rotation(coarse_pos[:2], pitch_deg=pitch_deg)
    pre_pos = grasp_tcp_for_object(coarse_pos, rot_pick, grasp_z_override) + np.array([0.0, 0.0, lift_m])
    q_pre = solve_ik(m, pre_pos, rot_pick)
    if obstacle_avoid:
        q_cur = sim.data.qpos[sim.positions[:6]].copy()
        sp = plan_collision_free_spline(m, q_cur, q_pre)
        dur = _safe_spline_duration(sp, min_s=2.4)
        _execute_spline(sim, sp, dur, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    else:
        _move_to(sim, q_pre, 1.3, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)

    refined_pos = coarse_pos.copy()
    wrist_err_before_after = None
    if rig is not None and spec is not None and use_wrist_refine:
        # Step back slightly along radial -X so D405 has a clear unobstructed close-up view.
        rad_dir = np.array([math.cos(math.atan2(coarse_pos[1], coarse_pos[0])),
                            math.sin(math.atan2(coarse_pos[1], coarse_pos[0])), 0.0])
        view_pos = coarse_pos + np.array([0.0, 0.0, 0.145]) - 0.03 * rad_dir
        q_view = solve_ik(m, view_pos, rot_pick, q_pre)
        _move_to(sim, q_view, 0.8, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
        wr_frame = rig.capture(sim.data, CameraRole.WRIST)
        coarse_det = DetectedObject(spec.name, coarse_pos, float(coarse_pos[2] + 0.019), 0.10, 0.0, np.zeros(3), 100, 1.0)
        refined = refine_pose_with_wrist(
            coarse_det, wr_frame, rig.extrinsics[CameraRole.WRIST], sim.data.qpos[sim.positions[:6]], spec,
        )
        refined_pos = refined.centroid_m.copy()
        wrist_err_before_after = float(np.linalg.norm(refined_pos[:2] - coarse_pos[:2]) * 1000.0)

    rot_pick = radial_rotation(refined_pos[:2], pitch_deg=pitch_deg)
    pick_tcp = grasp_tcp_for_object(refined_pos, rot_pick, grasp_z_override)
    pick_high = pick_tcp + np.array([0.0, 0.0, lift_m])
    q_pick_high = solve_ik(m, pick_high, rot_pick, q_pre)
    _move_to(sim, q_pick_high, 0.7, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    sp_down, q_pick = make_cartesian_spline(m, pick_high, pick_tcp, rot_pick, q_pick_high)
    _execute_spline(sim, sp_down, 1.0, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    _hold_pose(sim, q_pick, 0.55, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)
    jaw_after_close = float(sim.data.qpos[sim.positions[6]])

    sp_up, q_lifted = make_cartesian_spline(m, pick_tcp, pick_high, rot_pick, q_pick)
    _execute_spline(sim, sp_up, 1.1, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=carry_freeze, perturbation=perturbation, rng=rng)

    rot_place = radial_rotation(place_xy, pitch_deg=pitch_deg)
    place_tcp = grasp_tcp_for_object(np.r_[place_xy, place_z], rot_place, grasp_z_override=place_z + 0.017)
    place_high = place_tcp + np.array([0.0, 0.0, lift_m])
    q_place_high = solve_ik(m, place_high, rot_place, q_lifted)
    if obstacle_avoid:
        sp_carry = plan_collision_free_spline(m, q_lifted, q_place_high)
        dur_c = _safe_spline_duration(sp_carry, min_s=2.8)
        _execute_spline(sim, sp_carry, dur_c, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=carry_freeze, perturbation=perturbation, rng=rng)
    else:
        _move_to(sim, q_place_high, 1.4, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=carry_freeze, perturbation=perturbation, rng=rng)

    sp_place, q_place = make_cartesian_spline(m, place_high, place_tcp, rot_place, q_place_high)
    _execute_spline(sim, sp_place, 1.0, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)
    if release_open:
        _hold_pose(sim, q_place, 0.50, OPEN_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)
        sp_ret, q_ret = make_cartesian_spline(m, place_tcp, place_high, rot_place, q_place)
        _execute_spline(sim, sp_ret, 0.9, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    else:
        q_ret = q_place
    return {
        "jaw_after_close_m": jaw_after_close,
        "wrist_refine_shift_mm": wrist_err_before_after,
        "q_end": q_ret,
        "refined_pos": refined_pos.tolist(),
    }


def run_t1_vision_sorting(
    controller_mode: str = "hac_de",
    *,
    seed: int = 601,
    perturbation: PerturbationProfile | None = None,
    gripper_force_limit: float = 30.0,
    record_stride: int = 0,
    wide: bool = False,
    observe_q: np.ndarray | None = None,
) -> dict:
    """T1: Closed-loop D435i+D405 RGB-D multi-object sorting (red, blue, yellow) with zero xpos cheat."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.60
    model = build_sorting_model(seed=seed, friction=friction, perturbation=perturbation, wide=wide)
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=gripper_force_limit)
    sim.reset(Q_OBSERVE if observe_q is None else observe_q)
    sim.data.qpos[sim.positions[6:9]] = OPEN_JAW_M
    mj.mj_forward(sim.model, sim.data)

    noise = CameraNoiseProfile(
        depth_noise_scale=perturbation.depth_noise_scale if perturbation else 0.8,
        dropout_prob=0.015,
        extrinsic_pos_err_m=perturbation.camera_extrinsic_pos_err_m if perturbation else 0.001,
        extrinsic_rot_err_deg=perturbation.camera_extrinsic_rot_err_deg if perturbation else 0.2,
    )
    rig = SimDualCameraRig(model, noise=noise, seed=seed)
    rng = np.random.default_rng(seed)
    log = TraceLog.create(record_stride)
    allowed = {"red_cube", "blue_block", "yellow_cylinder"}
    specs_by_label = {s.name: s for s in DEFAULT_OBJECT_SPECS}
    zones = WIDE_SORTING_ZONES_XY if wide else (RED_ZONE_XY, BLUE_ZONE_XY, YELLOW_ZONE_XY)
    targets = list(zip(("red", "blue", "yellow"), ("red_cube", "blue_block", "yellow_cylinder"), zones,
                       (0.1235, 0.1200, 0.1270)))
    try:
        dets = _vision_detect_all(sim, rig, log, tuple(specs_by_label[t[0]] for t in targets), allowed=allowed, skip_move=True)
        per_obj = {}
        for label, body_name, zone_xy, place_z in targets:
            if label not in dets:
                per_obj[label] = {"detected": False, "in_zone": False, "placement_error_mm": 999.0}
                continue
            true_init = sim.data.body(body_name).xpos.copy()
            det_err_mm = float(np.linalg.norm(dets[label].centroid_m - true_init) * 1000.0)
            info = _vision_pick_and_place(
                sim, rig, log, dets[label].centroid_m, specs_by_label[label], zone_xy, place_z,
                allowed=allowed, perturbation=perturbation, rng=rng,
            )
            final_xy = sim.data.body(body_name).xpos[:2].copy()
            place_err_mm = float(np.linalg.norm(final_xy - zone_xy) * 1000.0)
            in_zone = bool(np.all(np.abs(final_xy - zone_xy) <= 0.042))
            per_obj[label] = {
                "detected": True,
                "overhead_err_mm": det_err_mm,
                "wrist_refine_shift_mm": info["wrist_refine_shift_mm"],
                "placement_error_mm": place_err_mm,
                "transfer_xy_m": float(np.linalg.norm(zone_xy - true_init[:2])),
                "in_zone": in_zone,
            }
        metrics = _summarize_log(log)
        all_ok = all(v["in_zone"] for v in per_obj.values()) and not metrics["unexpected_contacts"]
        out = {
            "scenario": "T1_vision_sorting",
            "controller": controller_mode,
            "seed": seed,
            "success": bool(all_ok),
            "objects": per_obj,
            **metrics,
        }
        return _attach_recording(out, log, sim)
    finally:
        rig.close()


def run_t2_precision_stacking(
    controller_mode: str = "hac_de",
    *,
    seed: int = 602,
    perturbation: PerturbationProfile | None = None,
    gripper_force_limit: float = 30.0,
    record_stride: int = 0,
    wide: bool = False,
    observe_q: np.ndarray | None = None,
) -> dict:
    """T2: Vision-guided stacking of blue_block onto red_cube with 1.5 s stability settle check."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.65
    model = build_stacking_model(seed=seed, friction=friction, perturbation=perturbation, wide=wide)
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=gripper_force_limit)
    sim.reset(Q_OBSERVE if observe_q is None else observe_q)
    sim.data.qpos[sim.positions[6:9]] = OPEN_JAW_M
    mj.mj_forward(sim.model, sim.data)

    rig = SimDualCameraRig(model, noise=CameraNoiseProfile(depth_noise_scale=0.6, dropout_prob=0.01), seed=seed)
    log = TraceLog.create(record_stride)
    allowed = {"red_cube", "blue_block"}
    specs = tuple(s for s in DEFAULT_OBJECT_SPECS if s.name in ("red", "blue"))
    try:
        dets = _vision_detect_all(sim, rig, log, specs, allowed=allowed, skip_move=True)
        if "red" not in dets or "blue" not in dets:
            return {"scenario": "T2_precision_stacking", "controller": controller_mode, "success": False, "error": "vision missed"}
        red_det = dets["red"]
        blue_det = dets["blue"]
        transfer_xy_m = float(np.linalg.norm(sim.data.body("red_cube").xpos[:2] - sim.data.body("blue_block").xpos[:2]))
        # Target center Z for blue_block (half_h=0.019) atop red_cube (top_z ~ 0.145) + 2 mm gentle drop margin.
        stack_center_z = red_det.top_z_m + 0.021
        _vision_pick_and_place(
            sim, rig, log, blue_det.centroid_m, specs[1], red_det.centroid_m[:2], stack_center_z,
            allowed=allowed, lift_m=0.095,
        )
        # Hold arm clear for 1.5 s to confirm tower remains standing.
        _hold_pose(sim, sim.data.qpos[sim.positions[:6]].copy(), 1.5, OPEN_JAW_M, log, allowed_contact_bodies=allowed)
        red_pos = sim.data.body("red_cube").xpos.copy()
        blue_pos = sim.data.body("blue_block").xpos.copy()
        xy_err_mm = float(np.linalg.norm(blue_pos[:2] - red_pos[:2]) * 1000.0)
        z_diff_mm = float((blue_pos[2] - red_pos[2]) * 1000.0)  # ideal ~ 22.5 + 19.0 = 41.5 mm
        tower_standing = abs(z_diff_mm - 41.5) < 5.0 and xy_err_mm < 8.0
        metrics = _summarize_log(log)
        out = {
            "scenario": "T2_precision_stacking",
            "controller": controller_mode,
            "seed": seed,
            "success": bool(tower_standing and not metrics["unexpected_contacts"]),
            "stack_xy_error_mm": xy_err_mm,
            "stack_z_diff_mm": z_diff_mm,
            "tower_standing": bool(tower_standing),
            "transfer_xy_m": transfer_xy_m,
            **metrics,
        }
        return _attach_recording(out, log, sim)
    finally:
        rig.close()


def run_t3_heavy_payload(
    controller_mode: str = "hac_de",
    *,
    mass_kg: float = 1.5,
    com_offset_m: tuple[float, float, float] = (0.012, -0.008, 0.0),
    gripper_force_limit: float = 60.0,
    perturbation: PerturbationProfile | None = None,
    record_stride: int = 0,
    wide: bool = False,
    fixed_reference: bool = False,
    finger_sliding_friction: float | None = None,
) -> dict:
    """T3: Heavy payload pick-carry-place testing online mass observer & gripper hold force."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.70
    com = perturbation.payload_com_offset_m if perturbation else com_offset_m
    model = build_heavy_pick_model(
        mass_kg=mass_kg, com_offset_m=com, friction=friction, perturbation=perturbation,
        finger_sliding_friction=finger_sliding_friction,
    )
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=gripper_force_limit)
    rot_pick = radial_rotation(np.array([0.30, 0.06]), pitch_deg=35.0)
    q_start = solve_ik(model, grasp_tcp_for_object(np.array([0.30, 0.06, 0.119]), rot_pick) + np.array([0.0, 0.0, 0.09]), rot_pick)
    sim.reset(q_start)
    sim.data.qpos[sim.positions[6:9]] = OPEN_JAW_M
    mj.mj_forward(sim.model, sim.data)

    log = TraceLog.create(record_stride)
    allowed = {"blue_block"}
    rng = np.random.default_rng(603)
    target_xy = np.array(WIDE_HEAVY_TARGET_XY if wide else (0.36, -0.10))
    block_init = sim.data.body("blue_block").xpos.copy()

    pre_est_kg = float(sim.estimated_payload_kg)
    # Descend, grasp, lift, carry slowly to allow observer convergence, place & release.
    pick_tcp = grasp_tcp_for_object(block_init, rot_pick)
    pick_high = pick_tcp + np.array([0.0, 0.0, 0.09])
    sp_down, q_pick = make_cartesian_spline(model, pick_high, pick_tcp, rot_pick, q_start)
    _execute_spline(sim, sp_down, 1.0, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    _hold_pose(sim, q_pick, 0.55, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)

    lift_start_s = float(sim.data.time)
    sp_up, q_lifted = make_cartesian_spline(model, pick_tcp, pick_high, rot_pick, q_pick)
    _execute_spline(sim, sp_up, 1.2, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=False, perturbation=perturbation, rng=rng)
    lift_height_mm = float((sim.data.body("blue_block").xpos[2] - block_init[2]) * 1000.0)

    rot_place = radial_rotation(target_xy, pitch_deg=35.0)
    place_tcp = grasp_tcp_for_object(np.r_[target_xy, 0.120], rot_place, grasp_z_override=0.137)
    place_high = place_tcp + np.array([0.0, 0.0, 0.09])
    q_place_high = solve_ik(model, place_high, rot_place, q_lifted)
    _move_to(
        sim, q_place_high, 1.8, CLOSED_JAW_M, log,
        start_q=q_lifted if fixed_reference else None, allowed_contact_bodies=allowed,
        contact_freeze=False, perturbation=perturbation, rng=rng,
    )
    carry_est_kg = float(sim.estimated_payload_kg)
    carry_max_est_kg = float(max(log.est_kg[-150:])) if len(log.est_kg) >= 150 else carry_est_kg

    sp_place, q_place = make_cartesian_spline(model, place_high, place_tcp, rot_place, q_place_high)
    _execute_spline(sim, sp_place, 1.1, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)
    release_start_s = float(sim.data.time)
    _hold_pose(sim, q_place, 0.50, OPEN_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True, perturbation=perturbation, rng=rng)
    sp_ret, q_ret = make_cartesian_spline(model, place_tcp, place_high, rot_place, q_place)
    _execute_spline(sim, sp_ret, 1.0, OPEN_JAW_M, log, allowed_contact_bodies=allowed, perturbation=perturbation, rng=rng)
    _move_to(
        sim, q_start, 1.2, OPEN_JAW_M, log,
        start_q=q_ret if fixed_reference else None, allowed_contact_bodies=allowed,
        perturbation=perturbation, rng=rng,
    )
    post_est_kg = float(sim.estimated_payload_kg)

    final_block = sim.data.body("blue_block").xpos.copy()
    place_err_mm = float(np.linalg.norm(final_block[:2] - target_xy) * 1000.0)
    slipped_or_dropped = lift_height_mm < 50.0 or abs(final_block[2] - block_init[2]) > 0.015
    metrics = _summarize_log(log)
    success = (not slipped_or_dropped) and place_err_mm < 15.0 and not metrics["unexpected_contacts"]
    out = {
        "scenario": f"T3_heavy_{mass_kg:.1f}kg_cap{int(gripper_force_limit)}N",
        "controller": controller_mode,
        "mass_kg": mass_kg,
        "gripper_force_limit_n": gripper_force_limit,
        "success": bool(success),
        "slipped_or_dropped": bool(slipped_or_dropped),
        "lift_height_mm": lift_height_mm,
        "placement_error_mm": place_err_mm,
        "transfer_xy_m": float(np.linalg.norm(target_xy - block_init[:2])),
        "lift_to_release_window_s": [lift_start_s, release_start_s],
        "payload_start_z_m": float(block_init[2]),
        "observer_pre_lift_kg": pre_est_kg,
        "observer_carry_kg": carry_est_kg,
        "observer_carry_peak_kg": carry_max_est_kg,
        "observer_post_release_kg": post_est_kg,
        **metrics,
    }
    return _attach_recording(out, log, sim)


def run_t4_peg_in_hole(
    controller_mode: str = "hac_de",
    *,
    clearance_mm: float = 3.0,
    perturbation: PerturbationProfile | None = None,
    record_stride: int = 0,
    wide: bool = False,
    observe_q: np.ndarray | None = None,
) -> dict:
    """T4: Contact-rich Peg-in-Hole using D405 alignment, spiral dither & observer contact_freeze."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.45
    model = build_peg_in_hole_model(clearance_mm=clearance_mm, friction=friction, perturbation=perturbation, wide=wide)
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=30.0)
    sim.reset(Q_OBSERVE if observe_q is None else observe_q)
    sim.data.qpos[sim.positions[6:9]] = OPEN_JAW_M
    mj.mj_forward(sim.model, sim.data)

    rig = SimDualCameraRig(model, noise=CameraNoiseProfile(depth_noise_scale=0.5, dropout_prob=0.01), seed=604)
    log = TraceLog.create(record_stride)
    allowed = {"peg_body", "peg_socket", "task_table"}
    peg_spec = ColorObjectSpec("green", ((0.22, 0.46),), min_saturation=0.35, min_value=0.20)
    socket_spec = ColorObjectSpec("orange", ((0.03, 0.11),), min_saturation=0.50, min_value=0.30)
    try:
        dets = _vision_detect_all(sim, rig, log, (peg_spec, socket_spec), allowed=allowed, skip_move=True)
        if "green" not in dets or "orange" not in dets:
            return {"scenario": "T4_peg_in_hole", "controller": controller_mode, "success": False, "error": "vision missed"}
        peg_pos = dets["green"].centroid_m
        socket_xy = dets["orange"].centroid_m[:2]
        true_socket_xy = np.array(WIDE_PEG_SOCKET_XY if wide else PEG_SOCKET_XY)
        transfer_xy_m = float(np.linalg.norm(true_socket_xy - sim.data.body("peg_body").xpos[:2]))

        # Pick peg at upper half (z=0.140) so fingers clear the 28 mm socket walls during insertion.
        rot_pick = radial_rotation(peg_pos[:2], pitch_deg=35.0)
        peg_high = grasp_tcp_for_object(peg_pos, rot_pick, grasp_z_override=0.145) + np.array([0.0, 0.0, 0.085])
        q_high = solve_ik(model, peg_high, rot_pick)
        _move_to(sim, q_high, 1.3, OPEN_JAW_M, log, allowed_contact_bodies=allowed)

        peg_pick = grasp_tcp_for_object(peg_pos, rot_pick, grasp_z_override=0.145)
        sp_down, q_pick = make_cartesian_spline(model, peg_high, peg_pick, rot_pick, q_high)
        _execute_spline(sim, sp_down, 1.0, OPEN_JAW_M, log, allowed_contact_bodies=allowed)
        _hold_pose(sim, q_pick, 0.55, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True)
        sp_up, q_lifted = make_cartesian_spline(model, peg_pick, peg_high, rot_pick, q_pick)
        _execute_spline(sim, sp_up, 1.0, CLOSED_JAW_M, log, allowed_contact_bodies=allowed)

        # Move above socket, freeze observer during contact-rich insertion with micro-dither.
        rot_ins = radial_rotation(socket_xy, pitch_deg=35.0)
        sock_high = grasp_tcp_for_object(np.r_[socket_xy, 0.145], rot_ins, grasp_z_override=0.145) + np.array([0.0, 0.0, 0.085])
        sock_seat = grasp_tcp_for_object(np.r_[socket_xy, 0.145], rot_ins, grasp_z_override=0.145)
        q_sock_high = solve_ik(model, sock_high, rot_ins, q_lifted)
        _move_to(sim, q_sock_high, 1.4, CLOSED_JAW_M, log, allowed_contact_bodies=allowed)
        obs_before_insert = float(sim.estimated_payload_kg)

        sp_ins, q_seat = make_cartesian_spline(model, sock_high, sock_seat, rot_ins, q_sock_high)
        _execute_spline(
            sim, sp_ins, 1.6, CLOSED_JAW_M, log,
            allowed_contact_bodies=allowed, contact_freeze=True, tcp_dither_amp=0.0025,
        )
        obs_after_insert = float(sim.estimated_payload_kg)
        _hold_pose(sim, q_seat, 0.50, OPEN_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True)
        sp_ret, _ = make_cartesian_spline(model, sock_seat, sock_high, rot_ins, q_seat)
        _execute_spline(sim, sp_ret, 0.9, OPEN_JAW_M, log, allowed_contact_bodies=allowed)

        final_peg = sim.data.body("peg_body").xpos.copy()
        radial_err_mm = float(np.linalg.norm(final_peg[:2] - true_socket_xy) * 1000.0)
        seated = final_peg[2] <= 0.132 and radial_err_mm <= (clearance_mm + 4.0)
        obs_drift = abs(obs_after_insert - obs_before_insert)
        metrics = _summarize_log(log)
        out = {
            "scenario": "T4_peg_in_hole",
            "controller": controller_mode,
            "clearance_mm": clearance_mm,
            "success": bool(seated and obs_drift < 0.05 and not metrics["unexpected_contacts"]),
            "seated": bool(seated),
            "peg_final_xyz_m": final_peg.tolist(),
            "socket_radial_err_mm": radial_err_mm,
            "transfer_xy_m": transfer_xy_m,
            "observer_drift_during_contact_kg": float(obs_drift),
            **metrics,
        }
        return _attach_recording(out, log, sim)
    finally:
        rig.close()


def run_t5_surface_wiping(
    controller_mode: str = "hac_de",
    *,
    perturbation: PerturbationProfile | None = None,
    record_stride: int = 0,
    wide: bool = False,
) -> dict:
    """T5: Continuous tabletop surface wiping maintaining normal contact force with contact_freeze."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.40
    model = build_wiping_model(friction=friction, perturbation=perturbation, wide=wide)
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=30.0)
    rot_wipe = radial_rotation(np.array([0.38, 0.0]), pitch_deg=35.0)
    # Closed fingers touch table around tcp z ~ 0.118 m; target z = 0.114 m presses ~2-4 mm against soft table.
    # Closed fingers touch table around grasp_z=0.111 m; grasp_z=0.0975 m maintains ~5-13 N normal force.
    contact_gz = 0.0975
    start_xy = np.array([0.38, 0.0])
    start_above = grasp_tcp_for_object(np.r_[start_xy, 0.165], rot_wipe, grasp_z_override=0.165)
    q_above = solve_ik(model, start_above, rot_wipe)
    sim.reset(q_above)
    sim.data.qpos[sim.positions[6:9]] = CLOSED_JAW_M
    mj.mj_forward(sim.model, sim.data)

    log = TraceLog.create(record_stride)
    allowed = {"task_table"}
    contact_start = grasp_tcp_for_object(np.r_[start_xy, contact_gz], rot_wipe, grasp_z_override=contact_gz)
    sp_down, q_contact = make_cartesian_spline(model, start_above, contact_start, rot_wipe, q_above)
    _execute_spline(sim, sp_down, 1.2, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True)
    obs_pre = float(sim.estimated_payload_kg)

    # Widen the two figure-eight axes while keeping the same contact height.
    amp_x, amp_y = (0.050, 0.095) if wide else (0.030, 0.055)
    q_pts = [q_contact]
    cur_q = q_contact
    for s in np.linspace(0.0, 1.0, 41)[1:]:
        ang = 2.0 * math.pi * s
        xy = np.array([0.38 + amp_x * math.sin(ang), amp_y * math.sin(2.0 * ang)])
        r = radial_rotation(xy, pitch_deg=35.0)
        p_tcp = grasp_tcp_for_object(np.r_[xy, contact_gz], r, grasp_z_override=contact_gz)
        cur_q = solve_ik(model, p_tcp, r, cur_q)
        q_pts.append(cur_q)

    wipe_spline = make_joint_spline(q_pts)
    wipe_dur = _safe_spline_duration(wipe_spline, min_s=5.5)
    start_idx = len(log.times)
    _execute_spline(sim, wipe_spline, wipe_dur, CLOSED_JAW_M, log, allowed_contact_bodies=allowed, contact_freeze=True)
    end_idx = len(log.times)
    obs_post = float(sim.estimated_payload_kg)

    # Retract clear of table.
    end_tcp = grasp_tcp_for_object(np.r_[start_xy, 0.165], rot_wipe, grasp_z_override=0.165)
    sp_up, _ = make_cartesian_spline(model, contact_start, end_tcp, rot_wipe, q_pts[-1])
    _execute_spline(sim, sp_up, 1.0, CLOSED_JAW_M, log, allowed_contact_bodies=allowed)

    wipe_forces = np.asarray(log.table_force_n[start_idx:end_idx], dtype=np.float64)
    wipe_tcp = np.asarray(log.tcp_xyz[start_idx:end_idx])
    in_contact_frac = float(np.mean(wipe_forces >= 1.0)) if len(wipe_forces) else 0.0
    mean_force_n = float(np.mean(wipe_forces)) if len(wipe_forces) else 0.0
    max_force_n = float(np.max(wipe_forces)) if len(wipe_forces) else 0.0
    obs_drift = abs(obs_post - obs_pre)
    metrics = _summarize_log(log)
    success = in_contact_frac >= 0.85 and 1.5 <= mean_force_n <= 15.0 and max_force_n <= 25.0 and obs_drift < 0.05
    out = {
        "scenario": "T5_surface_wiping",
        "controller": controller_mode,
        "success": bool(success and not metrics["unexpected_contacts"]),
        "contact_coverage_fraction": in_contact_frac,
        "wipe_tcp_xy_span_m": np.ptp(wipe_tcp[:, :2], axis=0).tolist(),
        "wipe_window_s": [log.times[start_idx], log.times[end_idx - 1]],
        "mean_normal_force_n": mean_force_n,
        "max_normal_force_n": max_force_n,
        "observer_drift_during_wiping_kg": float(obs_drift),
        **metrics,
    }
    return _attach_recording(out, log, sim)


def run_t6_obstacle_avoidance(
    controller_mode: str = "hac_de",
    *,
    wall_height_m: float = 0.18,
    perturbation: PerturbationProfile | None = None,
    record_stride: int = 0,
    wide: bool = False,
) -> dict:
    """T6: Pick-and-place across an 18 cm central divider wall using collision-free planner."""
    friction = perturbation.object_friction if (perturbation and perturbation.object_friction) else 0.60
    model = build_obstacle_model(wall_height_m=wall_height_m, friction=friction, perturbation=perturbation, wide=wide)
    sim = GraspSimulation(controller_mode=controller_mode, model=model, use_arm_loop=True, gripper_force_limit=30.0)
    pick_xy = WIDE_OBSTACLE_PICK_XY if wide else OBSTACLE_PICK_XY
    rot_start = radial_rotation(np.array(pick_xy), pitch_deg=35.0)
    q_start = solve_ik(model, grasp_tcp_for_object(np.array([*pick_xy, 0.119]), rot_start) + np.array([0.0, 0.0, 0.085]), rot_start)
    sim.reset(q_start)
    sim.data.qpos[sim.positions[6:9]] = OPEN_JAW_M
    mj.mj_forward(sim.model, sim.data)

    log = TraceLog.create(record_stride)
    allowed = {"blue_block"}
    block_init = sim.data.body("blue_block").xpos.copy()
    place_xy = np.array(WIDE_OBSTACLE_TARGET_XY if wide else (0.36, -0.15))

    _vision_pick_and_place(
        sim, None, log, block_init, None, place_xy, 0.120,
        allowed=allowed, lift_m=0.095, use_wrist_refine=False, obstacle_avoid=True,
    )
    final_xy = sim.data.body("blue_block").xpos[:2].copy()
    place_err_mm = float(np.linalg.norm(final_xy - place_xy) * 1000.0)
    metrics = _summarize_log(log)
    wall_hits = [p for p in metrics["unexpected_contacts"] if "obstacle_wall" in p]
    out = {
        "scenario": "T6_obstacle_avoidance",
        "controller": controller_mode,
        "wall_height_m": wall_height_m,
        "success": bool(place_err_mm < 15.0 and not wall_hits and not metrics["unexpected_contacts"]),
        "placement_error_mm": place_err_mm,
        "transfer_xy_m": float(np.linalg.norm(place_xy - block_init[:2])),
        "wall_collisions": len(wall_hits),
        **metrics,
    }
    return _attach_recording(out, log, sim)


def run_t7_hil_fault_drill(
    controller_mode: str = "hac_de",
    *,
    plot_path: Path | None = None,
) -> dict:
    """T7: VirtualCanPlant HIL fault drills (T7a CAN drop, T7b overtemp, T7c external impulse, T7d lifecycle)."""
    base = load_hw_config(DEFAULT_CONFIG_PATH)
    signs = [-1, 1, -1, 1, -1, 1]
    offsets = [0.18, -0.15, 0.12, -0.10, 0.16, -0.08]
    joints = tuple(replace(j, sign=signs[i], zero_offset_rad=offsets[i], verified=True) for i, j in enumerate(base.joints))
    cfg = replace(base, joints=joints, gripper=replace(base.gripper, sign=-1, zero_offset_rad=0.12, verified=True))

    with tempfile.TemporaryDirectory() as tmp:
        cfg_path = save_hw_config(cfg, Path(tmp) / "hil.json")
        # T7a: CAN RX drop on J3 mid-motion + T7d full lifecycle.
        sess = HardwareSession(SessionMode.HW_LOOPBACK, hw_config_path=cfg_path, controller_mode=controller_mode)
        times, q_j3, soft_flags, mode_hist = [], [], [], []
        try:
            time.sleep(0.08)
            ok, msg = sess.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
            assert ok, msg
            target_q = HOME + np.array([0.14, -0.08, 0.08, 0.0, 0.0, 0.0])
            sess.set_target(np.r_[target_q, 0.018])
            t_start = time.monotonic()
            for _ in range(18):
                time.sleep(0.015)
                tel = sess.telemetry()
                times.append(time.monotonic() - t_start)
                q_j3.append(float(tel.q[2]))
                soft_flags.append(1 if tel.soft_stopped else 0)
                mode_hist.append(tel.joint_health[2].mode)

            # Inject J3 CAN outage and measure time to soft_stopped.
            t_drop = time.monotonic()
            sess.virtual_plant.faults = FaultInjectionConfig(drop_motor_ids=(3,))
            detect_ms = None
            for _ in range(25):
                time.sleep(0.004)
                tel = sess.telemetry()
                times.append(time.monotonic() - t_start)
                q_j3.append(float(tel.q[2]))
                soft_flags.append(1 if tel.soft_stopped else 0)
                mode_hist.append(tel.joint_health[2].mode)
                if detect_ms is None and tel.soft_stopped:
                    detect_ms = (time.monotonic() - t_drop) * 1000.0
            tel_after_drop = sess.telemetry()
            t7a_ok = bool(tel_after_drop.soft_stopped and not tel_after_drop.joint_health[2].online and detect_ms is not None and detect_ms < 50.0)

            # Reconnect CAN for J3 before sending STOP and verifying all 7 motors return to RESET.
            sess.virtual_plant.faults = FaultInjectionConfig()
            time.sleep(0.03)
            sess.set_safety_profile(BringupProfile.PASSIVE_ONLY)
            time.sleep(0.05)
            tel_passive = sess.telemetry()
            t7d_ok = all(j.mode == "RESET" for j in tel_passive.joint_health) and sess.virtual_plant.tx_frames_received > 50
        finally:
            sess.close()

        # T7b: Overtemp fault bit injection on J4.
        sess_b = HardwareSession(SessionMode.HW_LOOPBACK, hw_config_path=cfg_path, controller_mode=controller_mode)
        try:
            time.sleep(0.08)
            sess_b.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
            sess_b.set_target(np.r_[HOME + np.array([0.10, 0.0, 0.0, 0.0, 0.0, 0.0]), 0.015])
            time.sleep(0.12)
            t_inj = time.monotonic()
            sess_b.virtual_plant.faults = FaultInjectionConfig(injected_faults={4: 1 << 2}, injected_temps_c={4: 74.0})
            ot_ms = None
            for _ in range(20):
                time.sleep(0.004)
                tel_b = sess_b.telemetry()
                if tel_b.soft_stopped:
                    ot_ms = (time.monotonic() - t_inj) * 1000.0
                    break
            t7b_ok = bool(tel_b.soft_stopped and "overtemp" in tel_b.joint_health[3].faults and ot_ms is not None and ot_ms < 40.0)
        finally:
            sess_b.close()

        # T7c: External push / velocity disturbance during motion followed by operator soft-stop & damped settle.
        sess_c = HardwareSession(SessionMode.HW_LOOPBACK, hw_config_path=cfg_path, controller_mode=controller_mode)
        try:
            time.sleep(0.08)
            sess_c.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
            sess_c.set_target(np.r_[HOME + np.array([0.08, -0.05, 0.05, 0.0, 0.0, 0.0]), 0.016])
            time.sleep(0.15)
            with sess_c._lock:
                sess_c._twin.data.qvel[sess_c._twin.velocities[:6]] += np.array([0.35, -0.25, 0.25, 0.15, 0.0, 0.0])
            time.sleep(0.08)
            sess_c.soft_stop()
            time.sleep(0.12)
            tel_c = sess_c.telemetry()
            t7c_ok = bool(tel_c.soft_stopped and float(np.max(np.abs(tel_c.dq))) < 0.15 and np.isfinite(tel_c.shadow_torque).all())
        finally:
            sess_c.close()

    if plot_path is not None and times:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.5, 4.8), sharex=True, dpi=140)
        ax1.plot(times, q_j3, label="J3 URDF pos (rad)", lw=2.0, color="#0284c7")
        ax1.set_ylabel("J3 angle (rad)")
        ax1.set_title("T7 HIL CAN Fault Drill (sign=[-1,1,-1,1,-1,1], 16-bit CAN + J3 Outage)")
        ax1.grid(True, alpha=0.3)
        ax1.legend(fontsize=8)
        ax2.step(times, soft_flags, where="post", label="damped_hold latched", lw=2.0, color="#dc2626")
        ax2.set_ylabel("damped_hold")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylim(-0.1, 1.2)
        ax2.grid(True, alpha=0.3)
        ax2.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(plot_path)
        plt.close(fig)

    return {
        "scenario": "T7_hil_fault_drill",
        "controller": controller_mode,
        "success": bool(t7a_ok and t7b_ok and t7c_ok and t7d_ok),
        "T7a_can_drop_detect_ms": detect_ms,
        "T7a_pass": t7a_ok,
        "T7b_overtemp_detect_ms": ot_ms,
        "T7b_pass": t7b_ok,
        "T7c_disturbance_damped_settle_pass": t7c_ok,
        "T7d_lifecycle_enable_run_stop_pass": t7d_ok,
    }
