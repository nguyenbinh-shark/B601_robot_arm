"""Hardware bring-up safety configuration for B601-RS + CANable."""

from dataclasses import asdict, dataclass
from enum import StrEnum
import json
from pathlib import Path

import numpy as np

from .model import JOINTS, RATED, ROOT

DEFAULT_CONFIG_PATH = ROOT / "configs" / "b601_rs_bringup.json"
NOMINAL_TORQUE_NM = (11.0, 11.0, 11.0, 5.0, 5.0, 5.0)
PEAK_TORQUE_NM = (36.0, 36.0, 36.0, 14.0, 14.0, 14.0)
GRIPPER_NOMINAL_TORQUE_NM = 5.0
GRIPPER_PEAK_TORQUE_NM = 14.0
ALL_NOMINAL_TORQUE_NM = (*NOMINAL_TORQUE_NM, GRIPPER_NOMINAL_TORQUE_NM)
ALL_PEAK_TORQUE_NM = (*PEAK_TORQUE_NM, GRIPPER_PEAK_TORQUE_NM)

URDF_LIMITS = np.array([
    [-2.8, 2.8],
    [0.0, 3.14],
    [0.0, 3.14],
    [-1.57, 1.57],
    [-1.57, 1.57],
    [-3.14, 3.14],
], dtype=np.float64)


class TorqueBudget(StrEnum):
    NOMINAL = "nominal"
    PEAK = "peak"


def budget_torque_limits(budget: TorqueBudget) -> tuple[float, ...]:
    """Return J1-J6 hardware torque caps (N·m) for nominal (11/5) or peak (36/14)."""
    return PEAK_TORQUE_NM if budget == TorqueBudget.PEAK else NOMINAL_TORQUE_NM


def budget_gripper_cap(budget: TorqueBudget, configured_max_nm: float) -> float:
    """Return J7 gripper torque cap (N·m) bounded by nominal (5) or peak (14) and config."""
    cap = GRIPPER_PEAK_TORQUE_NM if budget == TorqueBudget.PEAK else GRIPPER_NOMINAL_TORQUE_NM
    return float(min(max(configured_max_nm, 0.0), cap))


class BringupProfile(StrEnum):
    PASSIVE_ONLY = "passive_only"
    BENCH_SINGLE_AXIS = "bench_single_axis"
    GRAVITY_HOLD = "gravity_hold"
    LOW_ENERGY_HAC = "low_energy_hac"


class FaultPolicy(StrEnum):
    # Do not treat blind torque=0 as safe for a 6-DOF backdrivable QDD arm.
    DAMPED_HOLD = "damped_hold"
    CONTROLLED_DECEL = "controlled_decel"


@dataclass(frozen=True)
class JointHardwareConfig:
    name: str
    can_id: int
    motor_type: str
    sign: int
    zero_offset_rad: float
    verified: bool
    lower_rad: float
    upper_rad: float


@dataclass(frozen=True)
class GripperBringupConfig:
    can_id: int = 7
    motor_type: str = "RS00"
    sign: int = 1
    zero_offset_rad: float = 0.0
    pitch_radius_m: float = 0.008
    max_opening_per_finger_m: float = 0.025
    max_torque_nm: float = 1.2
    verified: bool = False


@dataclass(frozen=True)
class SafetyLimits:
    torque_limit_nm: tuple[float, ...]
    torque_rate_nm_s: tuple[float, ...]
    velocity_limit_rad_s: tuple[float, ...]
    max_temp_c: float
    min_bus_voltage_v: float
    max_bus_voltage_v: float
    damped_hold_kd: tuple[float, ...]
    state_timeout_s: float
    command_watchdog_s: float
    fault_policy: FaultPolicy
    damped_hold_torque_limit_nm: tuple[float, ...] = tuple(float(v) for v in RATED)


@dataclass(frozen=True)
class HardwareConfig:
    robot_model: str
    adapter: str
    interface: str
    bitrate: int
    host_id: int
    gripper_can_id: int
    profile: BringupProfile
    joints: tuple[JointHardwareConfig, ...]
    safety: SafetyLimits
    gripper_enabled: bool = True
    gripper: GripperBringupConfig = GripperBringupConfig()


def profile_limits(profile: BringupProfile) -> SafetyLimits:
    """Return conservative hardware bring-up limits for the selected stage."""
    rated = RATED.astype(float)
    if profile == BringupProfile.PASSIVE_ONLY:
        torque = tuple(0.0 for _ in range(6))
        rate = tuple(0.0 for _ in range(6))
        vel = tuple(0.0 for _ in range(6))
    elif profile == BringupProfile.BENCH_SINGLE_AXIS:
        torque = (3.0, 3.0, 3.0, 1.5, 1.5, 1.5)
        rate = (80.0, 80.0, 80.0, 40.0, 40.0, 40.0)
        vel = (0.3, 0.3, 0.3, 0.3, 0.3, 0.3)
    elif profile == BringupProfile.GRAVITY_HOLD:
        torque = tuple(float(v) for v in rated)
        rate = (120.0, 120.0, 120.0, 60.0, 60.0, 60.0)
        vel = (0.4, 0.4, 0.4, 0.4, 0.4, 0.4)
    elif profile == BringupProfile.LOW_ENERGY_HAC:
        torque = tuple(float(0.5 * v) for v in rated)
        rate = (150.0, 150.0, 150.0, 75.0, 75.0, 75.0)
        vel = (0.5, 0.5, 0.5, 0.5, 0.5, 0.5)
    else:
        raise ValueError(f"unsupported bring-up profile: {profile}")

    return SafetyLimits(
        torque_limit_nm=torque,
        torque_rate_nm_s=rate,
        velocity_limit_rad_s=vel,
        max_temp_c=65.0,
        min_bus_voltage_v=42.0,
        max_bus_voltage_v=54.0,
        damped_hold_kd=(2.5, 2.5, 2.0, 0.8, 0.6, 0.4),
        state_timeout_s=0.012,
        command_watchdog_s=0.080,
        fault_policy=FaultPolicy.DAMPED_HOLD,
        damped_hold_torque_limit_nm=tuple(float(v) for v in rated),
    )


def default_b601_rs_config(interface: str = "can0", profile: BringupProfile = BringupProfile.PASSIVE_ONLY) -> HardwareConfig:
    """Create the default unverified passive-only B601-RS + CANable config."""
    joints = tuple(
        JointHardwareConfig(
            name=name,
            can_id=idx + 1,
            motor_type="RS06" if idx < 3 else "RS00",
            sign=1,
            zero_offset_rad=0.0,
            verified=False,
            lower_rad=float(URDF_LIMITS[idx, 0]),
            upper_rad=float(URDF_LIMITS[idx, 1]),
        )
        for idx, name in enumerate(JOINTS)
    )
    cfg = HardwareConfig(
        robot_model="B601-RS",
        adapter="CANable",
        interface=interface,
        bitrate=1_000_000,
        host_id=0xFD,
        gripper_can_id=7,
        profile=profile,
        joints=joints,
        safety=profile_limits(profile),
    )
    validate_hw_config(cfg)
    return cfg


def validate_hw_config(config: HardwareConfig) -> None:
    if config.robot_model != "B601-RS":
        raise ValueError(f"expected B601-RS hardware config, got {config.robot_model}")
    if config.bitrate not in (500_000, 1_000_000):
        raise ValueError(f"unsupported CAN bitrate: {config.bitrate}")
    if not 0 <= config.host_id <= 0xFF:
        raise ValueError("host_id must be a single byte")
    if len(config.joints) != 6:
        raise ValueError("expected exactly 6 arm joints")
    ids = [j.can_id for j in config.joints]
    if len(set(ids)) != 6 or any(cid < 1 or cid > 127 or cid == config.gripper_can_id for cid in ids):
        raise ValueError("joint CAN IDs must be distinct and separate from gripper_can_id")
    for idx, joint in enumerate(config.joints):
        if joint.name != JOINTS[idx]:
            raise ValueError(f"unexpected joint order at {idx}: {joint.name}")
        if joint.motor_type not in ("RS06", "RS00"):
            raise ValueError(f"unsupported motor type: {joint.motor_type}")
        if joint.sign not in (-1, 1):
            raise ValueError(f"joint sign must be +1 or -1, got {joint.sign}")
        if not np.isfinite(joint.zero_offset_rad) or not joint.lower_rad < joint.upper_rad:
            raise ValueError(f"invalid limits or zero_offset for {joint.name}")
    s = config.safety
    for seq in (
        s.torque_limit_nm,
        s.torque_rate_nm_s,
        s.velocity_limit_rad_s,
        s.damped_hold_kd,
        s.damped_hold_torque_limit_nm,
    ):
        if len(seq) != 6 or any((not np.isfinite(v)) or v < 0.0 for v in seq):
            raise ValueError("safety vector limits must be 6 non-negative finite floats")
    for idx in range(6):
        if s.torque_limit_nm[idx] > PEAK_TORQUE_NM[idx] + 1e-9:
            raise ValueError(f"torque_limit_nm[{idx}] exceeds hardware peak {PEAK_TORQUE_NM[idx]} N·m")
        if s.damped_hold_torque_limit_nm[idx] > PEAK_TORQUE_NM[idx] + 1e-9:
            raise ValueError(f"damped_hold_torque_limit_nm[{idx}] exceeds hardware peak {PEAK_TORQUE_NM[idx]} N·m")
    if s.max_temp_c <= 20.0 or not (0.0 < s.min_bus_voltage_v < s.max_bus_voltage_v):
        raise ValueError("invalid thermal or voltage limits")
    if s.state_timeout_s <= 0.0 or s.command_watchdog_s <= 0.0:
        raise ValueError("timeouts must be positive")
    g = config.gripper
    if g.can_id != config.gripper_can_id or not 1 <= g.can_id <= 127:
        raise ValueError("gripper.can_id must match gripper_can_id in 1..127")
    if g.sign not in (-1, 1):
        raise ValueError(f"gripper sign must be +1 or -1, got {g.sign}")
    if (not np.isfinite(g.zero_offset_rad) or g.pitch_radius_m <= 0.0 or g.max_opening_per_finger_m <= 0.0
            or g.max_torque_nm < 0.0 or g.max_torque_nm > GRIPPER_PEAK_TORQUE_NM + 1e-9):
        raise ValueError("invalid gripper parameters")


def save_hw_config(config: HardwareConfig, path: Path = DEFAULT_CONFIG_PATH) -> Path:
    validate_hw_config(config)
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(config)
    payload["profile"] = config.profile.value
    payload["safety"]["fault_policy"] = config.safety.fault_policy.value
    target.write_text(json.dumps(payload, indent=2) + "\n")
    return target


def load_hw_config(path: Path = DEFAULT_CONFIG_PATH) -> HardwareConfig:
    raw = json.loads(Path(path).read_text())
    joints = tuple(JointHardwareConfig(**item) for item in raw["joints"])
    safety_raw = dict(raw["safety"])
    safety_raw["fault_policy"] = FaultPolicy(safety_raw["fault_policy"])
    for key in ("torque_limit_nm", "torque_rate_nm_s", "velocity_limit_rad_s", "damped_hold_kd"):
        safety_raw[key] = tuple(float(v) for v in safety_raw[key])
    if "damped_hold_torque_limit_nm" in safety_raw:
        safety_raw["damped_hold_torque_limit_nm"] = tuple(float(v) for v in safety_raw["damped_hold_torque_limit_nm"])
    gripper_can_id = int(raw["gripper_can_id"])
    gripper_raw = dict(raw["gripper"]) if "gripper" in raw else {"can_id": gripper_can_id}
    gripper = GripperBringupConfig(**gripper_raw)
    cfg = HardwareConfig(
        robot_model=raw["robot_model"],
        adapter=raw["adapter"],
        interface=raw["interface"],
        bitrate=int(raw["bitrate"]),
        host_id=int(raw["host_id"]),
        gripper_can_id=gripper_can_id,
        profile=BringupProfile(raw["profile"]),
        joints=joints,
        safety=SafetyLimits(**safety_raw),
        gripper_enabled=bool(raw.get("gripper_enabled", True)),
        gripper=gripper,
    )
    validate_hw_config(cfg)
    return cfg
