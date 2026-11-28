from dataclasses import replace
import math
import struct

import pytest

from b601.hw_config import BringupProfile, default_b601_rs_config, profile_limits
from b601.robstride_can import (
    MAX_CODE,
    MOTOR_LIMITS,
    CommType,
    MotorMode,
    decode_extended_id,
    decode_feedback,
    encode_enable,
    encode_extended_id,
    encode_get_id,
    encode_mit_command,
    encode_param_read,
    encode_stop,
    motor_to_urdf,
    urdf_to_motor_command,
)


@pytest.mark.parametrize("motor_type", ("RS06", "RS00"))
def test_mit_command_roundtrip_and_half_lsb(motor_type):
    lim = MOTOR_LIMITS[motor_type]
    samples = [
        (-lim["tau"], -lim["q"], -lim["dq"], 0.0, 0.0),
        (0.0, 0.0, 0.0, lim["kp"] * 0.5, lim["kd"] * 0.5),
        (lim["tau"], lim["q"], lim["dq"], lim["kp"], lim["kd"]),
        (2.75, -1.234, 4.56, 120.0, 2.5),
    ]
    for tau, q, dq, kp, kd in samples:
        arb_id, payload = encode_mit_command(3, motor_type, tau, q, dq, kp, kd)
        comm, data2, target = decode_extended_id(arb_id)
        assert comm == CommType.MIT_CONTROL
        assert target == 3
        rebuilt_tau = -lim["tau"] + (data2 / MAX_CODE) * (2.0 * lim["tau"])
        assert abs(rebuilt_tau - tau) <= (lim["tau"] / MAX_CODE) + 1e-12

        q_u16, dq_u16, kp_u16, kd_u16 = struct.unpack(">HHHH", payload)
        rebuilt_q = -lim["q"] + (q_u16 / MAX_CODE) * (2.0 * lim["q"])
        rebuilt_dq = -lim["dq"] + (dq_u16 / MAX_CODE) * (2.0 * lim["dq"])
        rebuilt_kp = (kp_u16 / MAX_CODE) * lim["kp"]
        rebuilt_kd = (kd_u16 / MAX_CODE) * lim["kd"]
        assert abs(rebuilt_q - q) <= (lim["q"] / MAX_CODE) + 1e-12
        assert abs(rebuilt_dq - dq) <= (lim["dq"] / MAX_CODE) + 1e-12
        assert abs(rebuilt_kp - kp) <= (0.5 * lim["kp"] / MAX_CODE) + 1e-12
        assert abs(rebuilt_kd - kd) <= (0.5 * lim["kd"] / MAX_CODE) + 1e-12


def test_feedback_decode_faults_modes_and_temperature():
    lim = MOTOR_LIMITS["RS06"]
    fault_mask = 0b101011  # undervoltage, driver_fault, magnetic_encoder, uncalibrated
    mode = MotorMode.RUN
    motor_id = 2
    host_id = 0xFD
    data2 = (int(mode) << 14) | (fault_mask << 8) | motor_id
    arb_id = encode_extended_id(CommType.FEEDBACK, data2, host_id)
    q_u16 = round((1.25 + lim["q"]) * MAX_CODE / (2.0 * lim["q"]))
    dq_u16 = round((-3.5 + lim["dq"]) * MAX_CODE / (2.0 * lim["dq"]))
    tau_u16 = round((7.5 + lim["tau"]) * MAX_CODE / (2.0 * lim["tau"]))
    temp_u16 = 438  # 43.8 C
    payload = struct.pack(">HHHH", q_u16, dq_u16, tau_u16, temp_u16)

    fb = decode_feedback(arb_id, payload, "RS06", timestamp=12.345)
    assert fb.timestamp == 12.345
    assert fb.motor_id == 2
    assert fb.host_id == 0xFD
    assert fb.mode == MotorMode.RUN
    assert fb.fault_mask == fault_mask
    assert fb.faults == ("undervoltage", "driver_fault", "magnetic_encoder", "uncalibrated")
    assert abs(fb.q_motor_rad - 1.25) < 0.001
    assert abs(fb.dq_motor_rad_s - (-3.5)) < 0.002
    assert abs(fb.torque_motor_nm - 7.5) < 0.002
    assert fb.temp_c == pytest.approx(43.8)


def test_service_frames_and_bounds_errors():
    eid, edata = encode_enable(4, 0xFD)
    assert decode_extended_id(eid) == (CommType.ENABLE, 0xFD, 4)
    assert edata == b"\x00" * 8

    sid, sdata = encode_stop(4, 0xFD, clear_fault=True)
    assert decode_extended_id(sid) == (CommType.STOP, 0xFD, 4)
    assert sdata[0] == 1

    gid, _ = encode_get_id(1, 0xFD)
    assert decode_extended_id(gid) == (CommType.GET_ID, 0xFD, 1)

    pid, pdata = encode_param_read(5, 0x7005, 0xFD)
    assert decode_extended_id(pid) == (CommType.PARAM_READ, 0xFD, 5)
    assert struct.unpack("<H", pdata[:2])[0] == 0x7005

    with pytest.raises(ValueError):
        encode_mit_command(1, "RS00", 15.0)
    with pytest.raises(ValueError):
        encode_mit_command(1, "RS06", math.nan)


def test_urdf_motor_mapping_and_safety_blocks():
    cfg = default_b601_rs_config()
    # Default config is passive_only and unverified -> must block TX encoding.
    with pytest.raises(PermissionError):
        urdf_to_motor_command(0, cfg, 0.5)

    active_unverified = replace(
        cfg,
        profile=BringupProfile.BENCH_SINGLE_AXIS,
        safety=profile_limits(BringupProfile.BENCH_SINGLE_AXIS),
    )
    with pytest.raises(PermissionError):
        urdf_to_motor_command(0, active_unverified, 0.5)

    verified_joints = tuple(replace(j, verified=True, sign=-1 if i == 1 else 1, zero_offset_rad=0.25 if i == 1 else 0.0)
                            for i, j in enumerate(active_unverified.joints))
    active_verified = replace(active_unverified, joints=verified_joints)

    arb_id, payload = urdf_to_motor_command(1, active_verified, torque_urdf=2.0, q_urdf=1.0, dq_urdf=0.2, kp=10.0, kd=1.0)
    comm, data2, target = decode_extended_id(arb_id)
    assert comm == CommType.MIT_CONTROL and target == 2
    lim = MOTOR_LIMITS["RS06"]
    tau_motor = -lim["tau"] + (data2 / MAX_CODE) * (2.0 * lim["tau"])
    q_u16, dq_u16, _, _ = struct.unpack(">HHHH", payload)
    q_motor = -lim["q"] + (q_u16 / MAX_CODE) * (2.0 * lim["q"])
    dq_motor = -lim["dq"] + (dq_u16 / MAX_CODE) * (2.0 * lim["dq"])
    q_back, dq_back, tau_back = motor_to_urdf(q_motor, dq_motor, tau_motor, active_verified.joints[1])
    assert abs(q_back - 1.0) < 0.001
    assert abs(dq_back - 0.2) < 0.002
    assert abs(tau_back - 2.0) < 0.002

    # Torque above bring-up cap (3.0 N*m for bench_single_axis) must be rejected.
    with pytest.raises(ValueError):
        urdf_to_motor_command(1, active_verified, torque_urdf=4.0)
