"""Red-team vulnerability audit for B601-RS hardware safety, CAN, loopback, gripper, and observer."""

import argparse
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import threading
import time

import mujoco as mj
import numpy as np

from .app_session import HardwareSession, SessionMode, _encode_loopback_feedback
from .can_transport import MockCanBus
from .grasp_sim import GraspSimulation
from .gripper_hw import GripperHardwareConfig, opening_to_motor_command
from .hw_config import (
    DEFAULT_CONFIG_PATH,
    BringupProfile,
    load_hw_config,
    profile_limits,
    save_hw_config,
)
from .interface import CONTROL_PERIOD, Reference
from .model import HOME, ROOT, make_model
from .native_rt import load_locked_hac_de
from .pick_place_study import OPEN as PICK_PLACE_OPEN_M
from .pinocchio_dynamics import SIM_DAMPING, make_pinocchio_pair
from .robstride_can import MAX_CODE, MOTOR_LIMITS, CommType, decode_extended_id


def _verified_active_config(base_cfg, profile: BringupProfile):
    joints = tuple(replace(j, verified=True) for j in base_cfg.joints)
    extra = {}
    if hasattr(base_cfg, "gripper"):
        extra["gripper"] = replace(base_cfg.gripper, verified=True)
    return replace(base_cfg, joints=joints, profile=profile, safety=profile_limits(profile), **extra)


def _pause_worker(sess: HardwareSession) -> None:
    sess._stop_event.set()
    if sess._worker.is_alive():
        sess._worker.join(timeout=1.0)


def check_p0_1_can_watchdog_bypass() -> dict:
    """P0-1: Dropping CAN feedback from one joint must trigger timeout & damped_hold within 20 ms."""
    sess = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        bus = MockCanBus(read_only=False)
        sess._bus = bus
        sess._bus_error = None
        sess.hw_config = _verified_active_config(sess.hw_config, BringupProfile.GRAVITY_HOLD)
        if hasattr(sess, "gripper_cfg"):
            sess.gripper_cfg = replace(sess.gripper_cfg, verified=True)
        id_to_idx = {j.can_id: idx for idx, j in enumerate(sess.hw_config.joints)}

        # Feed 10 healthy 4 ms ticks (0.000 .. 0.036 s).
        for k in range(10):
            t = k * CONTROL_PERIOD
            for i, j in enumerate(sess.hw_config.joints):
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            sess._step_real_hardware(t, id_to_idx)

        # Cut joint3 (CAN ID 3) frames for 15 ticks (60 ms).
        detect_ms = None
        for k in range(10, 25):
            t = k * CONTROL_PERIOD
            for i, j in enumerate(sess.hw_config.joints):
                if i == 2:
                    continue
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            try:
                sess._step_real_hardware(t, id_to_idx)
            except Exception:
                pass
            if detect_ms is None and (not sess._online[2] or sess._soft_stopped):
                detect_ms = (k - 9) * CONTROL_PERIOD * 1000.0

        j3_still_online = bool(sess._online[2])
        soft_stopped = bool(sess._soft_stopped)
        vulnerable = j3_still_online or not soft_stopped or (detect_ms is None or detect_ms > 24.0)
        return {
            "id": "P0-1_can_watchdog_bypass",
            "severity": "P0",
            "reproduced_vulnerable": bool(vulnerable),
            "metrics": {
                "j3_online_after_60ms_drop": j3_still_online,
                "soft_stopped_triggered": soft_stopped,
                "detect_latency_ms": detect_ms,
                "tx_frames_emitted_during_outage": len(bus.tx_log),
            },
            "details": "CAN feedback drop on J3 for 60 ms should clear online flag and latch damped_hold within 20 ms.",
        }
    finally:
        sess.close()


def check_p0_2_gripper_tx_missing() -> dict:
    """P0-2: Active control must encode/transmit gripper ID 7 MIT frames and persist gripper config."""
    raw_disk = json.loads(DEFAULT_CONFIG_PATH.read_text())
    gripper_persisted = "gripper" in raw_disk
    sess = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        bus = MockCanBus(read_only=False)
        sess._bus = bus
        sess._bus_error = None
        sess.hw_config = _verified_active_config(sess.hw_config, BringupProfile.GRAVITY_HOLD)
        sess.gripper_cfg = replace(sess.gripper_cfg, verified=True)
        sess.set_target(np.r_[HOME, 0.020])
        id_to_idx = {j.can_id: idx for idx, j in enumerate(sess.hw_config.joints)}

        for k in range(3):
            t = k * CONTROL_PERIOD
            for i, j in enumerate(sess.hw_config.joints):
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            if sess.hw_config.gripper_enabled:
                g_motor = 0.010 / sess.gripper_cfg.pitch_radius_m
                bus.rx_queue.append(_encode_loopback_feedback(sess.hw_config.gripper_can_id, "RS00", g_motor, 0.0, 0.0, 31.0, t))
            sess._step_real_hardware(t, id_to_idx)

        id7_tx = [
            f for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.MIT_CONTROL
            and decode_extended_id(f.arbitration_id)[2] == sess.hw_config.gripper_can_id
        ]
        vulnerable = (len(id7_tx) == 0) or (not gripper_persisted)
        return {
            "id": "P0-2_gripper_tx_missing",
            "severity": "P0",
            "reproduced_vulnerable": bool(vulnerable),
            "metrics": {
                "gripper_mit_tx_frames": len(id7_tx),
                "total_tx_frames": len(bus.tx_log),
                "gripper_config_persisted_in_json": gripper_persisted,
            },
            "details": "Motor ID 7 gripper must receive MIT frames when active+verified and persist config in b601_rs_bringup.json.",
        }
    finally:
        sess.close()


def check_p0_3_enable_stop_and_thread_guard() -> dict:
    """P0-3: Unlock/lock must emit ENABLE/STOP, seed _tau_prev_cmd at gravity, and guard _control_thread."""
    sess = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        bus = MockCanBus(read_only=False)
        sess._bus = bus
        sess._bus_error = None
        sess.hw_config = replace(
            sess.hw_config,
            joints=tuple(replace(j, verified=True) for j in sess.hw_config.joints),
            **({"gripper": replace(sess.hw_config.gripper, verified=True)} if hasattr(sess.hw_config, "gripper") else {}),
        )
        sess.gripper_cfg = replace(sess.gripper_cfg, verified=True)
        sess._online = [True] * 7
        sess._q[:] = HOME
        sess._q_ref[:] = HOME
        sess._target[:6] = HOME

        ok, _ = sess.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
        enable_ids = [
            decode_extended_id(f.arbitration_id)[2]
            for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.ENABLE
        ]
        prev_cmd_norm_at_unlock = float(np.linalg.norm(sess._tau_prev_cmd))
        grav_norm = float(np.linalg.norm(sess._nominal.gravity(HOME)))

        bus.tx_log.clear()
        sess.set_safety_profile(BringupProfile.PASSIVE_ONLY)
        stop_ids = [
            decode_extended_id(f.arbitration_id)[2]
            for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.STOP
        ]

        # Test thread exception resilience.
        sess._stop_event.clear()
        calls = {"n": 0}

        def _boom(_t, _idx):
            calls["n"] += 1
            if calls["n"] == 1:
                raise RuntimeError("injected control fault")
            sess._stop_event.set()

        sess._step_real_hardware = _boom
        t = threading.Thread(target=sess._control_thread, daemon=True)
        t.start()
        time.sleep(0.03)
        thread_survived = calls["n"] >= 2
        sess._stop_event.set()
        t.join(timeout=1.0)

        vulnerable = (
            (not ok)
            or len(enable_ids) < 6
            or len(stop_ids) < 6
            or prev_cmd_norm_at_unlock < 0.5 * grav_norm
            or not thread_survived
        )
        return {
            "id": "P0-3_enable_stop_and_thread_guard",
            "severity": "P0",
            "reproduced_vulnerable": bool(vulnerable),
            "metrics": {
                "unlock_ok": bool(ok),
                "enable_frames_sent_ids": enable_ids,
                "stop_frames_sent_ids": stop_ids,
                "tau_prev_cmd_norm_at_unlock": prev_cmd_norm_at_unlock,
                "expected_gravity_norm_nm": grav_norm,
                "control_thread_survived_exception": bool(thread_survived),
            },
            "details": "Profile unlock/lock must emit ENABLE/STOP, initialize _tau_prev_cmd at gravity, and survive exceptions.",
        }
    finally:
        sess.close()


def check_p0_4_low_energy_damped_hold_drop() -> dict:
    """P0-4: LOW_ENERGY_HAC damped_hold must not clip static gravity holding torque below gravity(q)."""
    sess = HardwareSession(SessionMode.HW_LOOPBACK, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        sess.hw_config = _verified_active_config(sess.hw_config, BringupProfile.LOW_ENERGY_HAC)
        # Extended reachable workspace pose where J2 static gravity exceeds 5.5 N*m.
        q_ext = np.array([0.0, 0.25, 0.25, 0.0, 0.0, 0.0], dtype=np.float64)
        grav = sess._nominal.gravity(q_ext)
        hold_tau = sess._compute_damped_hold(q_ext, np.zeros(6))
        shortfall = np.maximum(0.0, np.abs(grav) - np.abs(hold_tau))
        max_shortfall = float(np.max(shortfall))
        return {
            "id": "P0-4_low_energy_damped_hold_drop",
            "severity": "P0",
            "reproduced_vulnerable": bool(max_shortfall > 0.1),
            "metrics": {
                "pose_rad": q_ext.tolist(),
                "gravity_nm": np.round(grav, 4).tolist(),
                "damped_hold_nm": np.round(hold_tau, 4).tolist(),
                "max_gravity_shortfall_nm": max_shortfall,
            },
            "details": "Under LOW_ENERGY_HAC, damped_hold must support static gravity without dropping the arm.",
        }
    finally:
        sess.close()


def check_p0_5_loopback_sign_zero_and_tx_bypass() -> dict:
    """P0-5: HW_LOOPBACK must apply joint sign/zero_offset_rad and route TX MIT frames via CAN bus."""
    cfg = load_hw_config(DEFAULT_CONFIG_PATH)
    signs = [-1, 1, -1, 1, -1, 1]
    offsets = [0.25, -0.20, 0.15, -0.10, 0.18, -0.12]
    joints = tuple(
        replace(j, sign=signs[i], zero_offset_rad=offsets[i], verified=True)
        for i, j in enumerate(cfg.joints)
    )
    custom = replace(cfg, joints=joints)
    with tempfile.TemporaryDirectory() as tmp:
        cfg_path = Path(tmp) / "loopback_test.json"
        save_hw_config(custom, cfg_path)
        sess = HardwareSession(SessionMode.HW_LOOPBACK, hw_config_path=cfg_path, controller_mode="hac_de")
        try:
            time.sleep(0.08)
            tel_passive = sess.telemetry()
            q_err_rad = float(np.max(np.abs(tel_passive.q - HOME)))
            ok, _ = sess.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
            time.sleep(0.08)
            tx_count = len(getattr(sess._bus, "tx_log", [])) if sess._bus is not None else 0
            has_virtual_plant = hasattr(sess, "virtual_plant")
            vulnerable = (q_err_rad > 0.05) or (tx_count == 0) or (not has_virtual_plant) or (not ok)
            return {
                "id": "P0-5_loopback_sign_zero_and_tx_bypass",
                "severity": "P0",
                "reproduced_vulnerable": bool(vulnerable),
                "metrics": {
                    "max_q_error_with_sign_offset_rad": q_err_rad,
                    "tx_frames_logged_on_bus": tx_count,
                    "has_virtual_can_plant": has_virtual_plant,
                    "unlock_ok": bool(ok),
                },
                "details": "HW_LOOPBACK must enforce sign/zero_offset_rad on both motor TX and RX and log real CAN frames.",
            }
        finally:
            sess.close()


def check_p1_1_gripper_stroke_and_friction() -> dict:
    """P1-1: Document 25 vs 33 mm gripper stroke mismatch and slip under realistic friction mu=0.35 with 8 N cap."""
    hw = _verified_active_config(load_hw_config(DEFAULT_CONFIG_PATH), BringupProfile.GRAVITY_HOLD)
    gcfg = GripperHardwareConfig(can_id=7, verified=True)
    arb_id, payload = opening_to_motor_command(PICK_PLACE_OPEN_M, hw, gcfg)
    _ = arb_id
    import struct
    q_u16 = struct.unpack(">HHHH", payload)[0]
    lim = MOTOR_LIMITS["RS00"]
    q_motor = -lim["q"] + (q_u16 / MAX_CODE) * (2.0 * lim["q"])
    commanded_opening_m = q_motor * gcfg.pitch_radius_m
    stroke_clipped_mm = (PICK_PLACE_OPEN_M - commanded_opening_m) * 1000.0

    # Test lifting a 0.5 kg block at realistic friction=0.35 under 8 N gripper force cap.
    scene_path = ROOT / "models/upstream/Rebot_Arm_description/RS/mjcf/rs_grasp_scene.xml"
    xml_text = scene_path.read_text()
    # Replace blue_block friction 3.5 -> 0.35 and mass 0.050 -> 0.500 and meshdir absolute.
    meshdir = str((scene_path.parent.parent / "meshes").resolve())
    xml_text = xml_text.replace('meshdir="../meshes"', f'meshdir="{meshdir}"')
    xml_text = xml_text.replace('file="rs_arm.xml"', f'file="{(scene_path.parent / "rs_arm.xml").resolve()}"')
    xml_text = xml_text.replace(
        'mass="0.050" friction="3.5 0.08 0.01"',
        'mass="0.500" friction="0.35 0.02 0.005"',
    )
    model = mj.MjModel.from_xml_string(xml_text)
    sim = GraspSimulation(controller_mode="hac_de")
    sim.model = model
    sim.data = mj.MjData(model)
    # Position right over blue block and close with +/-8 N cap, then lift.
    from .pick_place_study import ROT, SEED, solve
    sim.reset()
    block_xy = sim.data.body("blue_block").xpos[:2].copy()
    pick = np.r_[block_xy, 0.136] + 0.019 * ROT.as_matrix()[:, 0]
    q_pick = solve(sim, pick, SEED)
    q_lift = solve(sim, pick + np.array([0.0, 0.0, 0.08]), q_pick)

    sim.reset(q_pick)
    sim.data.qpos[sim.positions[6:9]] = 0.028
    mj.mj_forward(sim.model, sim.data)
    sim.target[:6] = q_pick
    sim.reference[:] = q_pick
    sim.target[6] = 0.003
    for _ in range(150):
        sim.step()
    z_before = float(sim.data.body("blue_block").xpos[2])
    sim.target[:6] = q_lift
    for _ in range(250):
        sim.step()
    z_after = float(sim.data.body("blue_block").xpos[2])
    lifted_mm = (z_after - z_before) * 1000.0
    slipped = lifted_mm < 40.0

    return {
        "id": "P1-1_gripper_stroke_and_friction",
        "severity": "P1",
        "reproduced_vulnerable": bool(stroke_clipped_mm > 1.0 or slipped),
        "metrics": {
            "pick_place_open_mm": PICK_PLACE_OPEN_M * 1000.0,
            "hw_commanded_open_mm": float(commanded_opening_m * 1000.0),
            "stroke_clipped_mm": float(stroke_clipped_mm),
            "0_5kg_mu_0_35_8N_lift_mm": float(lifted_mm),
            "slipped_under_8N_cap": bool(slipped),
        },
        "details": "Demonstrates 25 vs 33 mm gripper cap mismatch and 0.5 kg slip under realistic mu=0.35 with 8 N cap.",
    }


def check_p1_2_observer_contact_and_friction() -> dict:
    """P1-2: External contact wrench and unmodeled Coulomb friction induce phantom mass in ungated observer."""
    nominal, unit = make_pinocchio_pair(damping=SIM_DAMPING)
    backend, _ = load_locked_hac_de(unit_dynamics=unit, damping=nominal.damping)
    model = make_model(0.0)
    data = mj.MjData(model)
    data.qpos[:6] = HOME
    mj.mj_forward(model, data)

    # 1) External 8 N downward contact wrench at TCP on 0 kg arm (ungated default update).
    backend.observer.reset()
    tcp_id = model.site("tcp").id
    jacp = np.zeros((3, 6))
    prev_tau = nominal.gravity(HOME)
    max_contact_mass_kg = 0.0
    for k in range(70):
        t = k * CONTROL_PERIOD
        q_d = HOME + np.array([0.0, 0.08 * np.sin(2.0 * t), 0.08 * np.sin(2.0 * t), 0.0, 0.0, 0.0])
        dq_d = np.array([0.0, 0.16 * np.cos(2.0 * t), 0.16 * np.cos(2.0 * t), 0.0, 0.0, 0.0])
        ref = Reference(t, q_d, dq_d, np.zeros(6))
        q = data.qpos[:6].copy()
        dq = data.qvel[:6].copy()
        mass, bias = nominal.terms(q, dq, ref.dq_d)
        tau = backend.torque(ref, q, dq, mass, bias)
        tau = np.clip(tau, [-20, -20, -20, -8, -8, -8], [20, 20, 20, 8, 8, 8])
        data.ctrl[:6] = tau
        if 20 <= k < 55:
            mj.mj_jacSite(model, data, jacp, None, tcp_id)
            data.qfrc_applied[:6] = jacp.T @ np.array([0.0, 0.0, -8.0])
        else:
            data.qfrc_applied[:6] = 0.0
        mj.mj_step(model, data, nstep=4)
        backend.observer.record_applied(tau)
        max_contact_mass_kg = max(max_contact_mass_kg, float(backend.observer.mass_kg))
        _ = prev_tau

    # 2) Unmodeled Coulomb joint friction 0.35 N*m on 0 kg arm.
    backend.observer.reset()
    mj.mj_resetData(model, data)
    data.qpos[:6] = HOME
    mj.mj_forward(model, data)
    model.dof_frictionloss[:6] = 0.35
    max_friction_mass_kg = 0.0
    for k in range(70):
        t = k * CONTROL_PERIOD
        q_d = HOME + np.array([0.0, 0.12 * np.sin(2.5 * t), 0.12 * np.sin(2.5 * t), 0.0, 0.0, 0.0])
        dq_d = np.array([0.0, 0.30 * np.cos(2.5 * t), 0.30 * np.cos(2.5 * t), 0.0, 0.0, 0.0])
        ref = Reference(t, q_d, dq_d, np.zeros(6))
        q = data.qpos[:6].copy()
        dq = data.qvel[:6].copy()
        mass, bias = nominal.terms(q, dq, ref.dq_d)
        tau = np.clip(backend.torque(ref, q, dq, mass, bias), [-20, -20, -20, -8, -8, -8], [20, 20, 20, 8, 8, 8])
        data.ctrl[:6] = tau
        mj.mj_step(model, data, nstep=4)
        backend.observer.record_applied(tau)
        max_friction_mass_kg = max(max_friction_mass_kg, float(backend.observer.mass_kg))

    return {
        "id": "P1-2_observer_contact_and_friction",
        "severity": "P1",
        "reproduced_vulnerable": bool(max_contact_mass_kg > 0.3 or max_friction_mass_kg > 0.2),
        "metrics": {
            "phantom_mass_under_8N_contact_kg": float(max_contact_mass_kg),
            "phantom_mass_under_0_35Nm_coulomb_kg": float(max_friction_mass_kg),
        },
        "details": "Ungated PayloadObserver mistakes external contact force and unmodeled Coulomb friction for payload mass.",
    }


def run_all_checks() -> dict:
    checks = [
        check_p0_1_can_watchdog_bypass(),
        check_p0_2_gripper_tx_missing(),
        check_p0_3_enable_stop_and_thread_guard(),
        check_p0_4_low_energy_damped_hold_drop(),
        check_p0_5_loopback_sign_zero_and_tx_bypass(),
        check_p1_1_gripper_stroke_and_friction(),
        check_p1_2_observer_contact_and_friction(),
    ]
    p0_vulnerable = [c["id"] for c in checks if c["severity"] == "P0" and c["reproduced_vulnerable"]]
    p1_vulnerable = [c["id"] for c in checks if c["severity"] == "P1" and c["reproduced_vulnerable"]]
    return {
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "summary": {
            "total_checks": len(checks),
            "p0_vulnerable_count": len(p0_vulnerable),
            "p1_vulnerable_count": len(p1_vulnerable),
            "p0_vulnerable_ids": p0_vulnerable,
            "p1_vulnerable_ids": p1_vulnerable,
        },
        "checks": checks,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "artifacts" / "real_tasks" / "baseline_vulnerabilities.json")
    args = parser.parse_args()
    report = run_all_checks()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(report["summary"], indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
