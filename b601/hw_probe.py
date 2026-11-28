"""Passive CAN probe, sign verification, shadow replay, and RT latency CLI."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

import numpy as np

from .can_audit import bus_budget
from .can_transport import CanFrame, MockCanBus, SocketCanBus, iter_capture_frames, write_capture_frame
from .hw_config import DEFAULT_CONFIG_PATH, HardwareConfig, load_hw_config
from .interface import CONTROL_PERIOD, Reference
from .model import JOINTS, RATED, ROOT
from .native_rt import load_locked_hac_de
from .pinocchio_dynamics import SIM_DAMPING, make_pinocchio_pair
from .runtime import ArmLoop, StateSampleError, Status
from .robstride_can import CommType, decode_extended_id, decode_feedback, motor_to_urdf

HARDWARE_ARTIFACTS = ROOT / "artifacts" / "hardware"
ARPHRD_CAN = 280


def inspect_interfaces() -> dict:
    """Inspect Linux netdev CAN interfaces and USB serial ports for CANable."""
    can_ifaces = []
    net_root = Path("/sys/class/net")
    if net_root.is_dir():
        for entry in sorted(net_root.iterdir()):
            type_file = entry / "type"
            if not type_file.is_file():
                continue
            try:
                if int(type_file.read_text().strip()) == ARPHRD_CAN:
                    oper = (entry / "operstate").read_text().strip() if (entry / "operstate").is_file() else "unknown"
                    can_ifaces.append({"name": entry.name, "operstate": oper})
            except ValueError:
                continue
    serial_devs = sorted(
        str(p) for dev_dir in (Path("/dev"),)
        for pattern in ("ttyACM*", "ttyUSB*")
        for p in dev_dir.glob(pattern)
    )
    return {
        "can_interfaces": can_ifaces,
        "usb_serial_devices": serial_devs,
        "bringup_commands": {
            "candlelight_gs_usb": [
                "sudo ip link set can0 down || true",
                "sudo ip link set can0 up type can bitrate 1000000",
                "ip -details -o link show type can",
            ],
            "slcan_firmware": [
                "sudo slcand -o -c -s8 /dev/ttyACM0 can0",
                "sudo ip link set can0 up",
                "ip -details -o link show type can",
            ],
        },
    }


def analyze_capture(frames, config: HardwareConfig) -> dict:
    """Analyze passive CAN frames without sending any traffic."""
    id_to_joint = {j.can_id: (idx, j) for idx, j in enumerate(config.joints)}
    total_frames = 0
    error_frames = 0
    comm_hist: Counter[str] = Counter()
    seen_ids: set[int] = set()
    decode_errors: list[str] = []
    per_joint_stats = {
        j.name: {
            "can_id": j.can_id,
            "motor_type": j.motor_type,
            "count": 0,
            "max_gap_s": 0.0,
            "min_q_rad": math.inf,
            "max_q_rad": -math.inf,
            "min_temp_c": math.inf,
            "max_temp_c": -math.inf,
            "faults_seen": set(),
            "modes_seen": set(),
            "last_ts": None,
        }
        for j in config.joints
    }
    first_ts = None
    last_ts = None

    for frame in frames:
        total_frames += 1
        if first_ts is None:
            first_ts = frame.timestamp
        last_ts = frame.timestamp
        if frame.is_error:
            error_frames += 1
            continue
        if not frame.is_extended:
            comm_hist["standard_frame"] += 1
            seen_ids.add(frame.arbitration_id)
            continue
        comm_type, data2, target_id = decode_extended_id(frame.arbitration_id)
        try:
            comm_name = CommType(comm_type).name
        except ValueError:
            comm_name = f"UNKNOWN_{comm_type}"
        comm_hist[comm_name] += 1

        if comm_type == CommType.FEEDBACK:
            motor_id = data2 & 0xFF
            seen_ids.add(motor_id)
            if motor_id in id_to_joint:
                _idx, jcfg = id_to_joint[motor_id]
                try:
                    fb = decode_feedback(frame.arbitration_id, frame.data, jcfg.motor_type, frame.timestamp)
                except ValueError as exc:
                    decode_errors.append(f"{jcfg.name}: {exc}")
                    continue
                st = per_joint_stats[jcfg.name]
                if st["last_ts"] is not None:
                    st["max_gap_s"] = max(st["max_gap_s"], fb.timestamp - st["last_ts"])
                st["last_ts"] = fb.timestamp
                st["count"] += 1
                st["min_q_rad"] = min(st["min_q_rad"], fb.q_motor_rad)
                st["max_q_rad"] = max(st["max_q_rad"], fb.q_motor_rad)
                st["min_temp_c"] = min(st["min_temp_c"], fb.temp_c)
                st["max_temp_c"] = max(st["max_temp_c"], fb.temp_c)
                st["faults_seen"].update(fb.faults)
                st["modes_seen"].add(fb.mode.name)
        else:
            seen_ids.add(target_id)

    duration_s = (last_ts - first_ts) if (first_ts is not None and last_ts is not None and last_ts > first_ts) else 0.0
    fps = (total_frames / duration_s) if duration_s > 0.0 else 0.0
    # 131 nominal bits and 160 worst-case bit-stuffed bits per 8-byte extended CAN frame.
    bus_load_pct = [100.0 * fps * bits / config.bitrate for bits in (131, 160)]

    joints_summary = {}
    missing_joints = []
    faulty_joints = []
    overtemp_joints = []
    for j in config.joints:
        st = per_joint_stats[j.name]
        if st["count"] == 0:
            missing_joints.append(j.name)
            joints_summary[j.name] = {"can_id": j.can_id, "count": 0}
            continue
        faults_list = sorted(st["faults_seen"])
        if faults_list:
            faulty_joints.append(j.name)
        if st["max_temp_c"] > config.safety.max_temp_c:
            overtemp_joints.append(j.name)
        joints_summary[j.name] = {
            "can_id": st["can_id"],
            "motor_type": st["motor_type"],
            "count": st["count"],
            "hz": (st["count"] / duration_s) if duration_s > 0.0 else 0.0,
            "max_gap_s": st["max_gap_s"],
            "q_motor_span_rad": [st["min_q_rad"], st["max_q_rad"]],
            "temp_c_span": [st["min_temp_c"], st["max_temp_c"]],
            "faults_seen": faults_list,
            "modes_seen": sorted(st["modes_seen"]),
        }

    return {
        "total_frames": total_frames,
        "error_frames": error_frames,
        "duration_s": duration_s,
        "frames_per_s": fps,
        "estimated_bus_load_pct": bus_load_pct,
        "theoretical_6_motor_budget_pct": [f * 100.0 for f in bus_budget(6)["bus_fraction"]],
        "seen_ids": sorted(seen_ids),
        "comm_types": dict(comm_hist),
        "missing_joints": missing_joints,
        "faulty_joints": faulty_joints,
        "overtemp_joints": overtemp_joints,
        "decode_errors": decode_errors,
        "joints": joints_summary,
        "passed": (
            total_frames > 0
            and error_frames == 0
            and not missing_joints
            and not faulty_joints
            and not overtemp_joints
            and not decode_errors
        ),
    }


def analyze_sign_check(frames, config: HardwareConfig) -> dict:
    """Summarize per-joint motor motion range for manual URDF sign/zero verification."""
    id_to_joint = {j.can_id: j for j in config.joints}
    samples = {j.name: [] for j in config.joints}
    for frame in frames:
        if frame.is_error or not frame.is_extended:
            continue
        comm_type, data2, _target = decode_extended_id(frame.arbitration_id)
        if comm_type != CommType.FEEDBACK:
            continue
        motor_id = data2 & 0xFF
        if motor_id in id_to_joint:
            jcfg = id_to_joint[motor_id]
            fb = decode_feedback(frame.arbitration_id, frame.data, jcfg.motor_type, frame.timestamp)
            samples[jcfg.name].append(fb.q_motor_rad)

    report = {}
    for j in config.joints:
        vals = samples[j.name]
        if not vals:
            report[j.name] = {"can_id": j.can_id, "samples": 0, "moved": False}
            continue
        q0 = vals[0]
        q_min = min(vals)
        q_max = max(vals)
        delta_net = vals[-1] - q0
        span = q_max - q_min
        report[j.name] = {
            "can_id": j.can_id,
            "samples": len(vals),
            "start_rad": q0,
            "end_rad": vals[-1],
            "min_rad": q_min,
            "max_rad": q_max,
            "span_rad": span,
            "span_deg": math.degrees(span),
            "net_delta_rad": delta_net,
            "moved": span > 0.05,
            "configured_sign": j.sign,
            "configured_zero_offset_rad": j.zero_offset_rad,
            "verified": j.verified,
        }
    return {
        "joints": report,
        "all_seen": all(entry["samples"] > 0 for entry in report.values()),
        "moved_count": sum(1 for entry in report.values() if entry.get("moved", False)),
    }


def run_shadow_replay(frames, config: HardwareConfig) -> dict:
    """Replay captured CAN feedback through Pinocchio + C++ HAC DE with TX completely disabled."""
    nominal, unit = make_pinocchio_pair(damping=None)
    backend, locked_sha = load_locked_hac_de(unit_dynamics=unit, damping=nominal.damping)
    loop = ArmLoop(nominal.bounds, nominal, backend)

    id_to_idx = {j.can_id: idx for idx, j in enumerate(config.joints)}
    latest_q = [0.0] * 6
    latest_dq = [0.0] * 6
    latest_ts = [None] * 6
    seen_mask = 0
    tick_updated = 0

    ticks = 0
    state_faults = 0
    motor_fault_events = 0
    overtemp_events = 0
    status_counts: Counter[str] = Counter()
    latencies_us: list[float] = []
    max_abs_tau = np.zeros(6, dtype=np.float64)
    max_rated_ratio = np.zeros(6, dtype=np.float64)
    hold_ref = None
    last_step_ts = None

    for frame in frames:
        if frame.is_error or not frame.is_extended:
            continue
        comm_type, data2, _target = decode_extended_id(frame.arbitration_id)
        if comm_type != CommType.FEEDBACK:
            continue
        motor_id = data2 & 0xFF
        if motor_id not in id_to_idx:
            continue
        idx = id_to_idx[motor_id]
        jcfg = config.joints[idx]
        fb = decode_feedback(frame.arbitration_id, frame.data, jcfg.motor_type, frame.timestamp)
        if fb.faults:
            motor_fault_events += 1
        if fb.temp_c > config.safety.max_temp_c:
            overtemp_events += 1

        q_u, dq_u, _tau_u = motor_to_urdf(fb.q_motor_rad, fb.dq_motor_rad_s, fb.torque_motor_nm, jcfg)
        latest_q[idx] = q_u
        latest_dq[idx] = dq_u
        latest_ts[idx] = fb.timestamp
        seen_mask |= 1 << idx
        tick_updated |= 1 << idx

        if seen_mask != 0b111111:
            continue
        if tick_updated != 0b111111 and (last_step_ts is None or fb.timestamp - last_step_ts < CONTROL_PERIOD - 1e-6):
            continue

        tick_updated = 0
        now = float(fb.timestamp)
        last_step_ts = now
        state_ts = float(min(t for t in latest_ts if t is not None))
        q_vec = np.asarray(latest_q, dtype=np.float64)
        dq_vec = np.asarray(latest_dq, dtype=np.float64)
        if hold_ref is None:
            hold_ref = Reference(now, q_vec.copy(), np.zeros(6), np.zeros(6))
        else:
            hold_ref = Reference(now, hold_ref.q_d, np.zeros(6), np.zeros(6))

        t0 = time.perf_counter_ns()
        try:
            ctrl_fb = loop.update(now, q_vec, dq_vec, hold_ref, state_timestamp=state_ts)
        except StateSampleError:
            state_faults += 1
            continue
        elapsed_us = (time.perf_counter_ns() - t0) * 1e-3
        latencies_us.append(elapsed_us)

        if backend.observer is not None:
            backend.observer.record_applied(ctrl_fb.torque)
        ticks += 1
        status_counts[str(ctrl_fb.status)] += 1
        abs_tau = np.abs(ctrl_fb.torque)
        max_abs_tau = np.maximum(max_abs_tau, abs_tau)
        max_rated_ratio = np.maximum(max_rated_ratio, abs_tau / RATED)

    lat_arr = np.asarray(latencies_us, dtype=np.float64)
    return {
        "shadow_mode_tx_blocked": True,
        "locked_hac_sha256": locked_sha,
        "ticks": ticks,
        "state_faults": state_faults,
        "motor_fault_events": motor_fault_events,
        "overtemp_events": overtemp_events,
        "status_counts": dict(status_counts),
        "max_abs_torque_nm": max_abs_tau.tolist(),
        "max_rated_torque_ratio": max_rated_ratio.tolist(),
        "estimated_payload_kg": float(backend.observer.mass_kg) if backend.observer is not None else 0.0,
        "latency_us": {
            "p50": float(np.percentile(lat_arr, 50)) if len(lat_arr) else 0.0,
            "p95": float(np.percentile(lat_arr, 95)) if len(lat_arr) else 0.0,
            "p99": float(np.percentile(lat_arr, 99)) if len(lat_arr) else 0.0,
            "max": float(np.max(lat_arr)) if len(lat_arr) else 0.0,
            "budget_us": CONTROL_PERIOD * 1e6,
        },
        "passed": ticks > 0 and state_faults == 0 and motor_fault_events == 0 and overtemp_events == 0,
    }


def run_rt_benchmark(ticks: int = 2000) -> dict:
    """Benchmark C++17 HAC DE + PinocchioDynamics loop offline against 4 ms deadline."""
    nominal, unit = make_pinocchio_pair(damping=SIM_DAMPING)
    backend, locked_sha = load_locked_hac_de(unit_dynamics=unit, damping=nominal.damping)
    loop = ArmLoop(nominal.bounds, nominal, backend)

    q0 = np.array([0.0, 1.05, 1.05, 0.0, 0.1, 0.0], dtype=np.float64)
    amp = np.array([0.15, 0.12, 0.12, 0.10, 0.10, 0.15], dtype=np.float64)
    freq = 2.0 * math.pi / 4.0

    latencies_us = np.empty(ticks, dtype=np.float64)
    status_counts: Counter[str] = Counter()
    max_tau = np.zeros(6, dtype=np.float64)
    for k in range(ticks):
        t = (k + 1) * CONTROL_PERIOD
        qd = q0 + amp * math.sin(freq * t)
        dqd = amp * freq * math.cos(freq * t)
        ddqd = -amp * (freq**2) * math.sin(freq * t)
        q = qd + 0.002 * math.sin(1.7 * t)
        dq = dqd + 0.01 * math.cos(1.7 * t)
        ref = Reference(t, qd, dqd, ddqd)

        t0 = time.perf_counter_ns()
        fb = loop.update(t, q, dq, ref, state_timestamp=t)
        if backend.observer is not None:
            backend.observer.record_applied(fb.torque)
        latencies_us[k] = (time.perf_counter_ns() - t0) * 1e-3

        status_counts[str(fb.status)] += 1
        max_tau = np.maximum(max_tau, np.abs(fb.torque))

    p50, p95, p99 = (float(np.percentile(latencies_us, p)) for p in (50, 95, 99))
    max_us = float(np.max(latencies_us))
    return {
        "ticks": ticks,
        "control_period_us": CONTROL_PERIOD * 1e6,
        "locked_hac_sha256": locked_sha,
        "latency_us": {
            "p50": p50,
            "p95": p95,
            "p99": p99,
            "max": max_us,
            "mean": float(np.mean(latencies_us)),
        },
        "status_counts": dict(status_counts),
        "max_abs_torque_nm": max_tau.tolist(),
        "within_2ms_p99": p99 < 2000.0,
        "within_4ms_p99": p99 < 4000.0,
    }


def capture_from_bus(bus, out_path: Path, duration_s: float, config: HardwareConfig) -> dict:
    """Record passive CAN frames from a bus (SocketCanBus or MockCanBus) to JSONL."""
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    frames: list[CanFrame] = []
    deadline = time.monotonic() + float(duration_s)
    with out_path.open("w", encoding="utf-8") as stream:
        while time.monotonic() < deadline:
            frame = bus.recv(timeout=0.05)
            if frame is None:
                if isinstance(bus, MockCanBus) and not bus.rx_queue:
                    break
                continue
            write_capture_frame(stream, frame)
            frames.append(frame)
    summary = analyze_capture(frames, config)
    summary_path = out_path.with_suffix(".summary.json")
    summary_path.write_text(json.dumps(summary, indent=2) + "\n")
    return {"capture_path": str(out_path), "summary_path": str(summary_path), **summary}


def _write_optional(path: Path | None, payload: dict) -> None:
    if path is not None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + "\n")
    print(json.dumps(payload, indent=2))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("check-iface", help="Inspect SocketCAN and USB-serial devices")

    p_cap = sub.add_parser("passive-capture", help="Read-only CAN capture and bus audit")
    p_cap.add_argument("--iface", default="can0")
    p_cap.add_argument("--duration", type=float, default=15.0)
    p_cap.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    p_cap.add_argument("--out", type=Path, default=HARDWARE_ARTIFACTS / "passive_capture.jsonl")

    p_sign = sub.add_parser("sign-check", help="Inspect manual joint motion signs from capture")
    p_sign.add_argument("--capture", type=Path, required=True)
    p_sign.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    p_sign.add_argument("--out", type=Path)

    p_shadow = sub.add_parser("shadow-replay", help="Run Pinocchio + C++ HAC DE in read-only shadow mode")
    p_shadow.add_argument("--capture", type=Path, required=True)
    p_shadow.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    p_shadow.add_argument("--out", type=Path, default=HARDWARE_ARTIFACTS / "shadow_replay.json")

    p_rt = sub.add_parser("rt-benchmark", help="Offline RT latency benchmark for C++ HAC DE + Pinocchio")
    p_rt.add_argument("--ticks", type=int, default=2000)
    p_rt.add_argument("--out", type=Path, default=HARDWARE_ARTIFACTS / "rt_benchmark.json")

    args = parser.parse_args()
    if args.command == "check-iface":
        _write_optional(None, inspect_interfaces())
        return 0
    if args.command == "passive-capture":
        cfg = load_hw_config(args.config)
        with SocketCanBus(args.iface, read_only=True) as bus:
            res = capture_from_bus(bus, args.out, args.duration, cfg)
        print(json.dumps(res, indent=2))
        return 0 if res["passed"] else 1
    if args.command == "sign-check":
        cfg = load_hw_config(args.config)
        res = analyze_sign_check(iter_capture_frames(args.capture), cfg)
        _write_optional(args.out, res)
        return 0 if res["all_seen"] else 1
    if args.command == "shadow-replay":
        cfg = load_hw_config(args.config)
        res = run_shadow_replay(iter_capture_frames(args.capture), cfg)
        _write_optional(args.out, res)
        return 0 if res["passed"] else 1
    if args.command == "rt-benchmark":
        res = run_rt_benchmark(args.ticks)
        _write_optional(args.out, res)
        return 0 if res["within_4ms_p99"] else 1
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
