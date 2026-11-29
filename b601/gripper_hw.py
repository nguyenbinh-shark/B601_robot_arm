"""Rack-and-pinion gripper mapping, safety clamping, and grasp/slip state detection for Motor ID 7 (RS00)."""

from dataclasses import dataclass
from enum import StrEnum
import math

from .hw_config import BringupProfile, GripperBringupConfig, HardwareConfig
from .robstride_can import encode_mit_command

# Seeed B601-RS BOM: Module 1 gear, 16 teeth -> pitch radius = 8.0 mm = 0.008 m.
PINION_PITCH_RADIUS_M = 0.008
MIN_OPENING_PER_FINGER_M = 0.0
MAX_OPENING_PER_FINGER_M = 0.025
SAFE_GRIPPER_TORQUE_NM = 1.2


class GraspState(StrEnum):
    OPEN = "open"
    CLOSING = "closing"
    HOLDING_OBJECT = "holding_object"
    CLOSED_EMPTY = "closed_empty"
    SLIP_DETECTED = "slip_detected"


@dataclass(frozen=True)
class GripperHardwareConfig:
    can_id: int = 7
    motor_type: str = "RS00"
    sign: int = 1
    zero_offset_rad: float = 0.0
    pitch_radius_m: float = PINION_PITCH_RADIUS_M
    max_torque_nm: float = SAFE_GRIPPER_TORQUE_NM
    verified: bool = False
    max_opening_per_finger_m: float = MAX_OPENING_PER_FINGER_M

    @classmethod
    def from_bringup(cls, cfg: GripperBringupConfig) -> "GripperHardwareConfig":
        return cls(
            can_id=cfg.can_id,
            motor_type=cfg.motor_type,
            sign=cfg.sign,
            zero_offset_rad=cfg.zero_offset_rad,
            pitch_radius_m=cfg.pitch_radius_m,
            max_torque_nm=cfg.max_torque_nm,
            verified=cfg.verified,
            max_opening_per_finger_m=cfg.max_opening_per_finger_m,
        )


def classify_grasp_state(
    opening_m: float,
    target_m: float,
    speed_m_s: float,
    force_n: float,
    *,
    prev_opening_m: float | None = None,
    min_object_opening_m: float = 0.006,
    min_hold_force_n: float = 1.5,
) -> GraspState:
    """Classify gripper grasp/slip state from opening, target, velocity, and pinch force."""
    if target_m > opening_m + 0.003 and target_m > 0.012:
        return GraspState.OPEN
    if prev_opening_m is not None and abs(force_n) >= min_hold_force_n and (prev_opening_m - opening_m) > 0.0015 and opening_m < min_object_opening_m:
        return GraspState.SLIP_DETECTED
    if abs(speed_m_s) > 0.015 and abs(target_m - opening_m) > 0.003:
        return GraspState.CLOSING
    if opening_m >= min_object_opening_m and abs(force_n) >= min_hold_force_n and opening_m > target_m + 0.002:
        return GraspState.HOLDING_OBJECT
    if opening_m < min_object_opening_m and target_m <= min_object_opening_m:
        return GraspState.CLOSED_EMPTY
    return GraspState.OPEN


def motor_to_opening_m(q_motor_rad: float, dq_motor_rad_s: float, tau_motor_nm: float,
                       cfg: GripperHardwareConfig) -> tuple[float, float, float]:
    """Convert motor ID 7 angle/speed/torque to per-finger opening (m), speed (m/s), force (N)."""
    sign = float(cfg.sign)
    q_eff = sign * (float(q_motor_rad) - cfg.zero_offset_rad)
    opening_m = q_eff * cfg.pitch_radius_m
    speed_m_s = sign * float(dq_motor_rad_s) * cfg.pitch_radius_m
    force_n = (sign * float(tau_motor_nm)) / cfg.pitch_radius_m
    return opening_m, speed_m_s, force_n


def opening_to_motor_command(
    opening_per_finger_m: float,
    hw_config: HardwareConfig,
    gripper_cfg: GripperHardwareConfig,
    *,
    kp: float = 12.0,
    kd: float = 0.4,
    feedforward_torque_nm: float = 0.0,
) -> tuple[int, bytes]:
    """Encode a safe MIT command for gripper motor ID 7 after checking hardware gates."""
    if not hw_config.gripper_enabled:
        raise PermissionError("gripper motor ID 7 is disabled in hardware config")
    if hw_config.profile == BringupProfile.PASSIVE_ONLY:
        raise PermissionError("transmission blocked: hardware profile is passive_only")
    if not gripper_cfg.verified:
        raise PermissionError("transmission blocked: gripper ID 7 sign/zero is unverified")
    if not all(math.isfinite(v) for v in (opening_per_finger_m, kp, kd, feedforward_torque_nm)):
        raise ValueError("non-finite gripper command")

    max_open = float(getattr(gripper_cfg, "max_opening_per_finger_m", MAX_OPENING_PER_FINGER_M))
    clamped_opening = max(MIN_OPENING_PER_FINGER_M, min(max_open, float(opening_per_finger_m)))
    clamped_tau = max(-gripper_cfg.max_torque_nm, min(gripper_cfg.max_torque_nm, float(feedforward_torque_nm)))
    sign = float(gripper_cfg.sign)
    q_motor = sign * (clamped_opening / gripper_cfg.pitch_radius_m) + gripper_cfg.zero_offset_rad
    tau_motor = sign * clamped_tau
    return encode_mit_command(gripper_cfg.can_id, gripper_cfg.motor_type, tau_motor, q_motor, 0.0, kp, kd)
