"""Sim-to-Real physical perturbation profiles for MuJoCo models, sensors, and cameras."""

from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from .model import JOINTS


@dataclass(frozen=True)
class PerturbationProfile:
    seed: int = 601
    coulomb_friction_nm: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    damping_scale: tuple[float, ...] = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    rotor_armature: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    link_mass_scale: float = 1.0
    object_friction: float | None = None
    payload_com_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sensor_q_noise_rad: float = 0.0
    sensor_dq_noise_rad_s: float = 0.0
    can_delay_ticks: int = 0
    loop_jitter_ms: float = 0.0
    camera_extrinsic_pos_err_m: float = 0.0
    camera_extrinsic_rot_err_deg: float = 0.0
    depth_noise_scale: float = 1.0

    def to_dict(self) -> dict:
        return asdict(self)


def realistic_default_profile(seed: int = 601) -> PerturbationProfile:
    """Representative realistic hardware mismatch profile for Sim-to-Real evaluation."""
    return PerturbationProfile(
        seed=seed,
        coulomb_friction_nm=(0.12, 0.15, 0.12, 0.06, 0.05, 0.04),
        damping_scale=(1.15, 0.85, 1.10, 0.90, 1.15, 0.85),
        rotor_armature=(0.008, 0.008, 0.008, 0.003, 0.003, 0.003),
        link_mass_scale=1.04,
        object_friction=0.60,
        payload_com_offset_m=(0.015, -0.010, 0.0),
        sensor_q_noise_rad=0.0004,
        sensor_dq_noise_rad_s=0.008,
        can_delay_ticks=1,
        loop_jitter_ms=0.8,
        camera_extrinsic_pos_err_m=0.0015,
        camera_extrinsic_rot_err_deg=0.35,
        depth_noise_scale=1.0,
    )


def sample_random_profile(seed: int, *, stress_level: float = 1.0) -> PerturbationProfile:
    """Sample a reproducible Domain Randomization profile scaled by stress_level."""
    rng = np.random.default_rng(seed)
    s = float(stress_level)
    coulomb = tuple(float(v) for v in rng.uniform(0.04 * s, 0.30 * s, size=6))
    damp = tuple(float(v) for v in rng.uniform(max(0.4, 1.0 - 0.35 * s), 1.0 + 0.35 * s, size=6))
    armature = tuple(float(v) for v in np.r_[rng.uniform(0.003, 0.012 * s, 3), rng.uniform(0.001, 0.005 * s, 3)])
    mass_scale = float(rng.uniform(max(0.85, 1.0 - 0.08 * s), 1.0 + 0.08 * s))
    mu = float(rng.uniform(max(0.35, 0.70 - 0.30 * s), 0.85))
    com_off = tuple(float(v) for v in rng.uniform(-0.025 * s, 0.025 * s, size=3))
    return PerturbationProfile(
        seed=seed,
        coulomb_friction_nm=coulomb,
        damping_scale=damp,
        rotor_armature=armature,
        link_mass_scale=mass_scale,
        object_friction=mu,
        payload_com_offset_m=com_off,
        sensor_q_noise_rad=float(rng.uniform(0.0002, 0.0010 * s)),
        sensor_dq_noise_rad_s=float(rng.uniform(0.003, 0.018 * s)),
        can_delay_ticks=int(rng.integers(0, max(1, round(2 * s) + 1))),
        loop_jitter_ms=float(rng.uniform(0.2, 1.4 * s)),
        camera_extrinsic_pos_err_m=float(rng.uniform(0.0005, 0.0025 * s)),
        camera_extrinsic_rot_err_deg=float(rng.uniform(0.1, 0.6 * s)),
        depth_noise_scale=float(rng.uniform(0.5, 1.5 * s)),
    )


def apply_perturbations_to_model(model: mj.MjModel, profile: PerturbationProfile) -> mj.MjModel:
    """Apply physical perturbations (friction, damping, armature, mass, object mu) in-place on MjModel."""
    for idx, name in enumerate(JOINTS):
        j = model.joint(name)
        dof = int(j.dofadr[0])
        model.dof_frictionloss[dof] = float(profile.coulomb_friction_nm[idx])
        model.dof_damping[dof] *= float(profile.damping_scale[idx])
        model.dof_armature[dof] = float(profile.rotor_armature[idx])

    if abs(profile.link_mass_scale - 1.0) > 1e-9:
        for bname in ("link1", "link2", "link3", "link4", "link5", "link6", "gripper_end"):
            try:
                bid = model.body(bname).id
            except KeyError:
                continue
            model.body_mass[bid] *= float(profile.link_mass_scale)
            model.body_inertia[bid] *= float(profile.link_mass_scale)

    if profile.object_friction is not None:
        mu = float(profile.object_friction)
        for gid in range(model.ngeom):
            gname = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, gid) or ""
            if any(tok in gname for tok in ("cube", "block", "cylinder", "peg", "heavy", "wipe", "gripper_left", "gripper_right")):
                model.geom_friction[gid, 0] = mu
                model.geom_friction[gid, 1] = min(0.05, 0.05 * mu)
                model.geom_friction[gid, 2] = min(0.005, 0.005 * mu)

    mj.mj_setConst(model, mj.MjData(model))
    return model


def run_observer_contact_benchmark(out_dir: str | Path) -> dict:
    """Benchmark C++17 observer contact-freeze & variable-dt jitter resilience vs ungated baseline."""
    import json
    from pathlib import Path
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .interface import CONTROL_PERIOD, Reference
    from .model import HOME, make_model
    from .native_rt import load_locked_hac_de
    from .pinocchio_dynamics import SIM_DAMPING, make_pinocchio_pair

    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    nominal, unit = make_pinocchio_pair(damping=SIM_DAMPING)

    def _simulate(freeze_during_contact: bool, coulomb_nm: float = 0.0, jitter: bool = False) -> dict:
        backend, _ = load_locked_hac_de(unit_dynamics=unit, damping=nominal.damping)
        model = make_model(0.0)
        if coulomb_nm > 0.0:
            model.dof_frictionloss[:6] = coulomb_nm
        data = mj.MjData(model)
        data.qpos[:6] = HOME
        mj.mj_forward(model, data)
        tcp_id = model.site("tcp").id
        jacp = np.zeros((3, 6))
        rng = np.random.default_rng(60112)
        times, est_kg, contact_flag = [], [], []
        t_sim = 0.0
        for k in range(100):
            dt = float(rng.uniform(0.0032, 0.0052)) if jitter else CONTROL_PERIOD
            substeps = max(1, round(dt / model.opt.timestep))
            dt_actual = substeps * model.opt.timestep
            t_sim += dt_actual
            in_contact = 25 <= k < 65
            backend.set_contact_freeze(bool(freeze_during_contact and in_contact))
            backend.set_dt(dt_actual if jitter else None)

            q_d = HOME + np.array([0.0, 0.08 * np.sin(2.0 * t_sim), 0.08 * np.sin(2.0 * t_sim), 0.0, 0.0, 0.0])
            dq_d = np.array([0.0, 0.16 * np.cos(2.0 * t_sim), 0.16 * np.cos(2.0 * t_sim), 0.0, 0.0, 0.0])
            ref = Reference(t_sim, q_d, dq_d, np.zeros(6))
            q, dq = data.qpos[:6].copy(), data.qvel[:6].copy()
            mass, bias = nominal.terms(q, dq, ref.dq_d)
            tau = np.clip(backend.torque(ref, q, dq, mass, bias), [-20, -20, -20, -8, -8, -8], [20, 20, 20, 8, 8, 8])
            data.ctrl[:6] = tau
            if in_contact:
                mj.mj_jacSite(model, data, jacp, None, tcp_id)
                data.qfrc_applied[:6] = jacp.T @ np.array([0.0, 0.0, -8.0])
            else:
                data.qfrc_applied[:6] = 0.0
            mj.mj_step(model, data, nstep=substeps)
            backend.observer.record_applied(tau)
            times.append(t_sim)
            est_kg.append(float(backend.observer.mass_kg))
            contact_flag.append(1 if in_contact else 0)
        return {"time_s": times, "estimated_kg": est_kg, "contact": contact_flag}

    ungated = _simulate(False, coulomb_nm=0.0, jitter=False)
    gated = _simulate(True, coulomb_nm=0.0, jitter=True)
    coulomb_only = _simulate(True, coulomb_nm=0.35, jitter=True)

    fig, ax = plt.subplots(figsize=(7.5, 4.0), dpi=140)
    ax.axvspan(ungated["time_s"][25], ungated["time_s"][64], color="#fde68a", alpha=0.45, label="8 N TCP contact phase")
    ax.plot(ungated["time_s"], ungated["estimated_kg"], label="Ungated observer (baseline)", lw=2.0, color="#dc2626")
    ax.plot(gated["time_s"], gated["estimated_kg"], label="Gated + variable-dt (jitter)", lw=2.0, color="#0284c7")
    ax.plot(coulomb_only["time_s"], coulomb_only["estimated_kg"], label="Gated + 0.35 N·m Coulomb + jitter", lw=1.6, ls="--", color="#059669")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Estimated payload (kg)")
    ax.set_title("PayloadObserver Resilience Under 8 N TCP Contact & Timing Jitter")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    plot_path = out_path / "contact_observer.png"
    fig.savefig(plot_path)
    plt.close(fig)

    summary = {
        "ungated_max_phantom_kg": float(max(ungated["estimated_kg"])),
        "gated_jitter_max_phantom_kg": float(max(gated["estimated_kg"])),
        "gated_coulomb_jitter_max_phantom_kg": float(max(coulomb_only["estimated_kg"])),
        "plot": str(plot_path),
    }
    json_path = out_path / "observer_contact_jitter.json"
    json_path.write_text(json.dumps(summary, indent=2) + "\n")
    return summary


if __name__ == "__main__":
    import argparse
    import json
    parser = argparse.ArgumentParser(description="Run observer contact/jitter benchmark")
    parser.add_argument("--out", default="artifacts/real_tasks")
    args = parser.parse_args()
    print(json.dumps(run_observer_contact_benchmark(args.out), indent=2))
