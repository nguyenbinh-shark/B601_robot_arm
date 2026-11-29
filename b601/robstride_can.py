"""RobStride RS06/RS00 CAN 2.0 extended 29-bit protocol codec and safety guards."""

from dataclasses import dataclass
from enum import IntEnum
import math
import struct

from .hw_config import BringupProfile, HardwareConfig, JointHardwareConfig

MAX_CODE = 65535

# Symmetric and gain bounds from RobStride RS00 / RS06 CAN 2.0 user manuals (rev 9dcbce6d).
MOTOR_LIMITS = {
    "RS06": {"q": 4.0 * math.pi, "dq": 50.0, "tau": 36.0, "kp": 5000.0, "kd": 100.0},
    "RS00": {"q": 4.0 * math.pi, "dq": 33.0, "tau": 14.0, "kp": 500.0, "kd": 5.0},
}

FAULT_BITS = (
    (0, "undervoltage"),
    (1, "driver_fault"),
    (2, "overtemp"),
    (3, "magnetic_encoder"),
    (4, "hall_encoding"),
    (5, "uncalibrated"),
)


class CommType(IntEnum):
    GET_ID = 0
    MIT_CONTROL = 1
    FEEDBACK = 2
    ENABLE = 3
    STOP = 4
    SET_ZERO = 6
    PARAM_READ = 17
    PARAM_WRITE = 18


class MotorMode(IntEnum):
    RESET = 0
    CALIBRATION = 1
    RUN = 2


@dataclass(frozen=True)
class MotorFeedback:
    timestamp: float
    motor_id: int
    host_id: int
    mode: MotorMode
    fault_mask: int
    faults: tuple[str, ...]
    q_motor_rad: float
    dq_motor_rad_s: float
    torque_motor_nm: float
    temp_c: float
    raw_id: int
    raw_data: bytes


def _float_to_uint16(value: float, lower: float, upper: float) -> int:
    if not math.isfinite(value) or value < lower or value > upper:
        raise ValueError(f"signal {value} outside protocol range [{lower}, {upper}]")
    scaled = (value - lower) * (MAX_CODE / (upper - lower))
    return max(0, min(MAX_CODE, round(scaled)))


def _uint16_to_float(code: int, lower: float, upper: float) -> float:
    if not 0 <= code <= MAX_CODE:
        raise ValueError(f"uint16 code out of range: {code}")
    return lower + (float(code) / MAX_CODE) * (upper - lower)


def encode_extended_id(comm_type: int, data2: int, target_id: int) -> int:
    if not (0 <= comm_type <= 0x1F and 0 <= data2 <= 0xFFFF and 0 <= target_id <= 0xFF):
        raise ValueError("CAN 29-bit ID field out of range")
    return ((comm_type & 0x1F) << 24) | ((data2 & 0xFFFF) << 8) | (target_id & 0xFF)


def decode_extended_id(can_id: int) -> tuple[int, int, int]:
    masked = can_id & 0x1FFFFFFF
    comm_type = (masked >> 24) & 0x1F
    data2 = (masked >> 8) & 0xFFFF
    target_id = masked & 0xFF
    return comm_type, data2, target_id


def decode_faults(fault_mask: int) -> tuple[str, ...]:
    return tuple(label for bit, label in FAULT_BITS if fault_mask & (1 << bit))


def decode_feedback(can_id: int, data: bytes, motor_type: str, timestamp: float = 0.0) -> MotorFeedback:
    if motor_type not in MOTOR_LIMITS:
        raise ValueError(f"unsupported motor type: {motor_type}")
    if len(data) != 8:
        raise ValueError(f"expected 8-byte CAN payload, got {len(data)}")
    comm_type, data2, host_id = decode_extended_id(can_id)
    if comm_type != CommType.FEEDBACK:
        raise ValueError(f"expected FEEDBACK comm_type=2, got {comm_type}")
    motor_id = data2 & 0xFF
    fault_mask = (data2 >> 8) & 0x3F
    mode_code = (data2 >> 14) & 0x03
    if mode_code not in (0, 1, 2):
        raise ValueError(f"unknown motor mode code: {mode_code}")
    q_u16, dq_u16, tau_u16, temp_u16 = struct.unpack(">HHHH", data)
    limits = MOTOR_LIMITS[motor_type]
    return MotorFeedback(
        timestamp=float(timestamp),
        motor_id=motor_id,
        host_id=host_id,
        mode=MotorMode(mode_code),
        fault_mask=fault_mask,
        faults=decode_faults(fault_mask),
        q_motor_rad=_uint16_to_float(q_u16, -limits["q"], limits["q"]),
        dq_motor_rad_s=_uint16_to_float(dq_u16, -limits["dq"], limits["dq"]),
        torque_motor_nm=_uint16_to_float(tau_u16, -limits["tau"], limits["tau"]),
        temp_c=float(temp_u16) * 0.1,
        raw_id=can_id & 0x1FFFFFFF,
        raw_data=bytes(data),
    )


def encode_mit_command(motor_id: int, motor_type: str, torque_nm: float,
                       q_rad: float = 0.0, dq_rad_s: float = 0.0,
                       kp: float = 0.0, kd: float = 0.0) -> tuple[int, bytes]:
    if motor_type not in MOTOR_LIMITS:
        raise ValueError(f"unsupported motor type: {motor_type}")
    limits = MOTOR_LIMITS[motor_type]
    tau_u16 = _float_to_uint16(torque_nm, -limits["tau"], limits["tau"])
    q_u16 = _float_to_uint16(q_rad, -limits["q"], limits["q"])
    dq_u16 = _float_to_uint16(dq_rad_s, -limits["dq"], limits["dq"])
    kp_u16 = _float_to_uint16(kp, 0.0, limits["kp"])
    kd_u16 = _float_to_uint16(kd, 0.0, limits["kd"])
    arb_id = encode_extended_id(CommType.MIT_CONTROL, tau_u16, motor_id)
    payload = struct.pack(">HHHH", q_u16, dq_u16, kp_u16, kd_u16)
    return arb_id, payload


def encode_get_id(motor_id: int, host_id: int = 0xFD) -> tuple[int, bytes]:
    return encode_extended_id(CommType.GET_ID, host_id, motor_id), b"\x00" * 8


def encode_enable(motor_id: int, host_id: int = 0xFD) -> tuple[int, bytes]:
    return encode_extended_id(CommType.ENABLE, host_id, motor_id), b"\x00" * 8


def encode_stop(motor_id: int, host_id: int = 0xFD, clear_fault: bool = False) -> tuple[int, bytes]:
    data = bytes([1 if clear_fault else 0]) + b"\x00" * 7
    return encode_extended_id(CommType.STOP, host_id, motor_id), data


def encode_param_read(motor_id: int, index: int, host_id: int = 0xFD) -> tuple[int, bytes]:
    if not 0 <= index <= 0xFFFF:
        raise ValueError("parameter index out of uint16 range")
    data = struct.pack("<H", index) + b"\x00" * 6
    return encode_extended_id(CommType.PARAM_READ, host_id, motor_id), data


def motor_to_urdf(q_motor: float, dq_motor: float, tau_motor: float,
                  joint_cfg: JointHardwareConfig) -> tuple[float, float, float]:
    """Convert raw motor coordinates into URDF joint space."""
    sign = float(joint_cfg.sign)
    q_urdf = sign * (float(q_motor) - joint_cfg.zero_offset_rad)
    dq_urdf = sign * float(dq_motor)
    tau_urdf = sign * float(tau_motor)
    return q_urdf, dq_urdf, tau_urdf


def urdf_to_motor_command(joint_index: int, config: HardwareConfig, torque_urdf: float,
                          q_urdf: float = 0.0, dq_urdf: float = 0.0,
                          kp: float = 0.0, kd: float = 0.0,
                          *, is_damped_hold: bool = False) -> tuple[int, bytes]:
    """Convert URDF torque/setpoint to an encoded MIT frame after safety gate checks."""
    if config.profile == BringupProfile.PASSIVE_ONLY:
        raise PermissionError("transmission blocked: hardware profile is passive_only")
    joint_cfg = config.joints[joint_index]
    if not joint_cfg.verified:
        raise PermissionError(f"transmission blocked: {joint_cfg.name} sign/zero is unverified")
    for name, val in (("torque_urdf", torque_urdf), ("q_urdf", q_urdf), ("dq_urdf", dq_urdf), ("kp", kp), ("kd", kd)):
        if not math.isfinite(val):
            raise ValueError(f"non-finite command field {name}={val}")

    tau_cap = (
        config.safety.damped_hold_torque_limit_nm[joint_index]
        if is_damped_hold else config.safety.torque_limit_nm[joint_index]
    )
    vel_cap = config.safety.velocity_limit_rad_s[joint_index]
    if abs(torque_urdf) > tau_cap + 1e-12:
        raise ValueError(f"{joint_cfg.name} torque {torque_urdf} exceeds bring-up cap {tau_cap}")
    if abs(dq_urdf) > vel_cap + 1e-12:
        raise ValueError(f"{joint_cfg.name} velocity {dq_urdf} exceeds bring-up cap {vel_cap}")
    if kp != 0.0 and not (joint_cfg.lower_rad <= q_urdf <= joint_cfg.upper_rad):
        raise ValueError(f"{joint_cfg.name} position {q_urdf} outside URDF range")

    sign = float(joint_cfg.sign)
    q_motor = sign * float(q_urdf) + joint_cfg.zero_offset_rad
    dq_motor = sign * float(dq_urdf)
    tau_motor = sign * float(torque_urdf)
    return encode_mit_command(joint_cfg.can_id, joint_cfg.motor_type, tau_motor, q_motor, dq_motor, kp, kd)
