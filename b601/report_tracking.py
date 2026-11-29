"""Record tracking error for the expanded tasks and a fixed reference payload sweep."""

import argparse
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from . import real_scenarios as scenarios, real_scenes as scenes
from .grasp_sim import STATE
from .interface import CONTROL_PERIOD, TORQUE_LIMIT
from .plant_perturbations import realistic_default_profile
from .report_task_video import Trial, _run_trial, _trials

MASSES_KG = (0.5, 1.0, 2.0, 3.0, 4.0, 5.0)
GRIPPER_LIMIT_N = 60.0
MIN_HELD_HEIGHT_M = 0.020


def _record(trial, profile, output):
    result = _run_trial(trial, profile, output, wide=True)
    stem = f"{trial.tag}_rong"
    with np.load(output / f"{stem}.npz") as trace:
        error = trace["tracking_error_mm"]
    result.update(
        trial=trial.tag,
        recording=f"{stem}.npz",
        position_rmse_mm=float(np.sqrt(np.mean(error**2))),
        position_peak_error_mm=float(np.max(error)),
        tracking_samples=len(error),
    )
    return result


def _score_payload(trial, profile, output, result):
    trace_path = output / result["recording"]
    start, stop = result["lift_to_release_window_s"]
    with np.load(trace_path) as trace:
        time = trace["tracking_time_s"]
        error = trace["tracking_error_mm"]
        phase = (time >= start) & (time < stop)
        phase_error = error[phase]
        phase_torque = np.abs(trace["torque_nm"][phase])
        cumulative_rmse = np.sqrt(np.cumsum(phase_error**2) / np.arange(1, len(phase_error) + 1))
        snapshots = trace["replay_time_s"]
        in_window = (snapshots >= start) & (snapshots < stop)
        replay_time = snapshots[in_window]
        replay_state = trace["replay_state"][in_window]

    sample_indices = np.rint(replay_time / CONTROL_PERIOD).astype(int)
    if not np.allclose(time[sample_indices], replay_time, rtol=0., atol=1e-8):
        raise ValueError(f"{trial.tag}: replay samples do not align with tracking samples")
    sampled_error = error[sample_indices]
    model = trial.model(friction=profile.object_friction, perturbation=profile)
    data = mj.MjData(model)
    block = model.body("blue_block").id
    gripper_actuator = model.actuator("joint7_motor").id
    fingers = {model.body("gripper_left").id, model.body("gripper_right").id}
    height = np.empty(len(replay_time))
    contact = np.empty(len(replay_time), dtype=bool)
    gripper_command_n = np.empty(len(replay_time))
    for i, state in enumerate(replay_state):
        mj.mj_setState(model, data, state, STATE)
        mj.mj_fwdPosition(model, data)
        height[i] = data.xpos[block, 2] - result["payload_start_z_m"]
        gripper_command_n[i] = abs(data.ctrl[gripper_actuator])
        touching = set()
        for c in data.contact:
            bodies = set(model.geom_bodyid[[c.geom1, c.geom2]])
            if block in bodies:
                touching.update(bodies & fingers)
        contact[i] = touching == fingers

    held = contact & (height >= MIN_HELD_HEIGHT_M)
    output_name = f"{trace_path.stem}_loaded.npz"
    np.savez_compressed(
        output / output_name, phase_time_s=time[phase] - start, phase_error_mm=phase_error,
        cumulative_rmse_mm=cumulative_rmse, replay_time_s=replay_time, payload_lift_m=height,
        bilateral_contact=contact, held=held, sampled_error_mm=sampled_error,
        gripper_command_n=gripper_command_n, phase_arm_torque_nm=phase_torque,
    )
    result.update(
        loaded_recording=output_name,
        lift_to_release_rmse_mm=float(cumulative_rmse[-1]),
        lift_to_release_samples=len(phase_error),
        held_sample_period_s=float(np.median(np.diff(replay_time))),
        held_samples=int(held.sum()),
        held_rmse_mm=float(np.sqrt(np.mean(sampled_error[held]**2))) if held.any() else None,
        peak_gripper_command_n=float(gripper_command_n.max()),
        peak_arm_torque_nm=phase_torque.max(axis=0).tolist(),
        arm_torque_cap_samples=np.sum(np.isclose(phase_torque, TORQUE_LIMIT, rtol=0, atol=1e-6), axis=0).tolist(),
    )


def run(output: Path, *, payloads_only=False):
    output.mkdir(parents=True, exist_ok=True)
    tasks_dir = output / "tasks"
    payload_dir = output / "payloads"
    payload_dir.mkdir(exist_ok=True)
    profile = realistic_default_profile(601)
    tasks = []
    if not payloads_only:
        tasks_dir.mkdir(exist_ok=True)
        tasks = [_record(trial, profile, tasks_dir) for trial in _trials(profile)]
    payloads = []
    common_position = None
    common_time = None
    for mass in MASSES_KG:
        tag = f"T3_{mass:g}kg".replace(".", "p")
        trial = Trial(
            tag, f"Chuyển tải {mass:g} kg",
            partial(scenarios.run_t3_heavy_payload, mass_kg=mass, gripper_force_limit=GRIPPER_LIMIT_N,
                    fixed_reference=True),
            partial(scenes.build_heavy_pick_model, mass_kg=mass, com_offset_m=profile.payload_com_offset_m),
        )
        result = _record(trial, profile, payload_dir)
        with np.load(payload_dir / result["recording"]) as trace:
            position = trace["tracking_reference_xyz_m"]
            time = trace["tracking_time_s"]
            if common_position is None:
                common_position, common_time = position, time
            elif not np.array_equal(position, common_position) or not np.array_equal(time, common_time):
                raise ValueError(f"{mass:g} kg did not use the common reference")
        _score_payload(trial, profile, payload_dir, result)
        payloads.append(result)

    report = {
        "controller": "hac_de",
        "perturbation": asdict(profile),
        "payload_reference_identical": True,
        "payload_gripper_force_limit_n": GRIPPER_LIMIT_N,
        "held_min_height_m": MIN_HELD_HEIGHT_M,
        "held_requires_bilateral_contact": True,
        "tasks": tasks,
        "payloads": payloads,
    }
    (output / "tracking_summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--payloads-only", action="store_true")
    args = parser.parse_args()
    run(args.out, payloads_only=args.payloads_only)


if __name__ == "__main__":
    main()
