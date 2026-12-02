from dataclasses import replace
import struct

import pytest

from b601.can_transport import CanFrame, MockCanBus, SocketCanBus, iter_capture_frames, write_capture_frame
from b601.hw_config import default_b601_rs_config, load_hw_config, save_hw_config
from b601.hw_probe import (
    analyze_capture,
    analyze_sign_check,
    capture_from_bus,
    inspect_interfaces,
    run_rt_benchmark,
    run_shadow_replay,
)
from b601.robstride_can import MAX_CODE, MOTOR_LIMITS, CommType, MotorMode, encode_extended_id


def _make_feedback_frame(timestamp, motor_id, motor_type, q, dq=0.0, tau=0.0, temp_c=35.0, fault_mask=0):
    lim = MOTOR_LIMITS[motor_type]
    data2 = (int(MotorMode.RUN) << 14) | (fault_mask << 8) | motor_id
    arb_id = encode_extended_id(CommType.FEEDBACK, data2, 0xFD)
    q_u16 = round((q + lim["q"]) * MAX_CODE / (2.0 * lim["q"]))
    dq_u16 = round((dq + lim["dq"]) * MAX_CODE / (2.0 * lim["dq"]))
    tau_u16 = round((tau + lim["tau"]) * MAX_CODE / (2.0 * lim["tau"]))
    payload = struct.pack(">HHHH", q_u16, dq_u16, tau_u16, round(temp_c * 10.0))
    return CanFrame(timestamp=timestamp, arbitration_id=arb_id, data=payload, is_extended=True)


def test_readonly_can_bus_blocks_tx():
    frame = _make_feedback_frame(1.0, 1, "RS06", 0.0)
    with MockCanBus([frame], read_only=True) as bus:
        got = bus.recv()
        assert got == frame
        with pytest.raises(PermissionError):
            bus.send(frame)

    raw = frame.to_raw_bytes()
    rebuilt = CanFrame.from_raw_bytes(raw, frame.timestamp)
    assert rebuilt == frame
    assert "SocketCanBus" in repr(SocketCanBus)


def test_hw_config_roundtrip(tmp_path):
    cfg = default_b601_rs_config()
    path = save_hw_config(cfg, tmp_path / "hw.json")
    loaded = load_hw_config(path)
    assert loaded == cfg


def test_passive_capture_and_fault_detection(tmp_path):
    cfg = default_b601_rs_config()
    frames = []
    for k in range(20):
        t = 10.0 + k * 0.004
        for idx, j in enumerate(cfg.joints):
            q = 0.2 * idx + (0.3 * (k / 19.0) if idx == 0 else 0.0)
            faults = 0b000100 if (k == 5 and idx == 2) else 0  # overtemp bit on joint3
            temp = 72.0 if (k == 5 and idx == 2) else 34.0
            frames.append(_make_feedback_frame(t + idx * 0.0002, j.can_id, j.motor_type, q, temp_c=temp, fault_mask=faults))
    frames.append(CanFrame(timestamp=10.1, arbitration_id=0x04, data=b"\x00" * 8, is_extended=False, is_error=True))

    cap_path = tmp_path / "cap.jsonl"
    with MockCanBus(frames, read_only=True) as bus:
        summary = capture_from_bus(bus, cap_path, duration_s=1.0, config=cfg)

    assert summary["error_frames"] == 1
    assert summary["faulty_joints"] == ["joint3"]
    assert summary["overtemp_joints"] == ["joint3"]
    assert summary["passed"] is False

    # Clean capture without error/overtemp passes passive check and sign-check.
    clean_frames = [f for f in frames if not f.is_error]
    clean_frames = [
        _make_feedback_frame(f.timestamp, j.can_id, j.motor_type, 0.3 if j.can_id == 1 else 0.0)
        if idx == 5 * 6 + 2 else f
        for idx, f in enumerate(clean_frames)
    ]
    clean_path = tmp_path / "clean.jsonl"
    with clean_path.open("w", encoding="utf-8") as handle:
        for f in clean_frames:
            write_capture_frame(handle, f)

    clean_summary = analyze_capture(iter_capture_frames(clean_path), cfg)
    assert clean_summary["passed"] is True
    assert clean_summary["missing_joints"] == []

    sign_res = analyze_sign_check(iter_capture_frames(clean_path), cfg)
    assert sign_res["all_seen"] is True
    assert sign_res["joints"]["joint1"]["moved"] is True
    assert sign_res["joints"]["joint1"]["span_rad"] == pytest.approx(0.3, abs=0.01)


def test_shadow_replay_and_stale_handling():
    cfg = default_b601_rs_config()
    verified_cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    q_home = (0.0, 1.05, 1.05, 0.0, 0.1, 0.0)

    frames = []
    for k in range(30):
        t = 100.0 + k * 0.004
        for idx, j in enumerate(verified_cfg.joints):
            frames.append(_make_feedback_frame(t + idx * 0.0001, j.can_id, j.motor_type, q_home[idx]))

    res = run_shadow_replay(frames, verified_cfg)
    assert res["shadow_mode_tx_blocked"] is True
    assert res["ticks"] == 30
    assert res["state_faults"] == 0
    assert res["passed"] is True
    assert res["latency_us"]["p99"] < 2000.0

    # Inject an out-of-order timestamp; shadow replay must catch StateSampleError cleanly.
    bad_frames = list(frames)
    bad_frames.append(_make_feedback_frame(99.0, 1, "RS06", 0.0))
    for idx in range(1, 6):
        bad_frames.append(_make_feedback_frame(100.20 + idx * 0.0001, idx + 1, verified_cfg.joints[idx].motor_type, q_home[idx]))
    bad_res = run_shadow_replay(bad_frames, verified_cfg)
    assert bad_res["state_faults"] >= 1
    assert bad_res["passed"] is False


def test_check_iface_and_rt_benchmark_smoke():
    info = inspect_interfaces()
    assert "can_interfaces" in info and "bringup_commands" in info
    rt = run_rt_benchmark(ticks=200)
    assert rt["ticks"] == 200
    assert rt["within_4ms_p99"] is True


def test_hardware_torque_limits_nominal_and_peak_validation():
    from b601.hw_config import (
        ALL_NOMINAL_TORQUE_NM,
        ALL_PEAK_TORQUE_NM,
        GRIPPER_NOMINAL_TORQUE_NM,
        GRIPPER_PEAK_TORQUE_NM,
        NOMINAL_TORQUE_NM,
        PEAK_TORQUE_NM,
        TorqueBudget,
        budget_gripper_cap,
        budget_torque_limits,
        validate_hw_config,
    )

    assert NOMINAL_TORQUE_NM == (11.0, 11.0, 11.0, 5.0, 5.0, 5.0)
    assert PEAK_TORQUE_NM == (36.0, 36.0, 36.0, 14.0, 14.0, 14.0)
    assert GRIPPER_NOMINAL_TORQUE_NM == 5.0
    assert GRIPPER_PEAK_TORQUE_NM == 14.0
    assert ALL_NOMINAL_TORQUE_NM == (11.0, 11.0, 11.0, 5.0, 5.0, 5.0, 5.0)
    assert ALL_PEAK_TORQUE_NM == (36.0, 36.0, 36.0, 14.0, 14.0, 14.0, 14.0)
    assert budget_torque_limits(TorqueBudget.NOMINAL) == NOMINAL_TORQUE_NM
    assert budget_torque_limits(TorqueBudget.PEAK) == PEAK_TORQUE_NM
    assert budget_gripper_cap(TorqueBudget.NOMINAL, 14.0) == 5.0
    assert budget_gripper_cap(TorqueBudget.PEAK, 14.0) == 14.0

    cfg = default_b601_rs_config()
    bad_j1 = replace(cfg, safety=replace(cfg.safety, torque_limit_nm=(37.0, 11.0, 11.0, 5.0, 5.0, 5.0)))
    with pytest.raises(ValueError, match="peak"):
        validate_hw_config(bad_j1)
    bad_j4 = replace(cfg, safety=replace(cfg.safety, damped_hold_torque_limit_nm=(11.0, 11.0, 11.0, 15.0, 5.0, 5.0)))
    with pytest.raises(ValueError, match="peak"):
        validate_hw_config(bad_j4)
    bad_g = replace(cfg, gripper=replace(cfg.gripper, max_torque_nm=15.0))
    with pytest.raises(ValueError, match="gripper"):
        validate_hw_config(bad_g)
