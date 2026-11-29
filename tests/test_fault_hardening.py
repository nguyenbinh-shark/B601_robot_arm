from dataclasses import replace

import numpy as np
import pytest

from b601.app_session import HardwareSession, SessionMode, _encode_loopback_feedback
from b601.can_transport import MockCanBus
from b601.grasp_sim import GraspSimulation
from b601.gripper_hw import (
    GraspState,
    GripperHardwareConfig,
    classify_grasp_state,
    opening_to_motor_command,
)
from b601.hw_config import (
    DEFAULT_CONFIG_PATH,
    BringupProfile,
    GripperBringupConfig,
    default_b601_rs_config,
    load_hw_config,
    profile_limits,
)
from b601.interface import CONTROL_PERIOD
from b601.model import HOME, RATED
from b601.robstride_can import CommType, decode_extended_id


def _pause_worker(sess: HardwareSession) -> None:
    sess._stop_event.set()
    if sess._worker.is_alive():
        sess._worker.join(timeout=1.0)


def test_disk_safety_defaults_remain_passive_and_unverified():
    cfg = load_hw_config(DEFAULT_CONFIG_PATH)
    assert cfg.profile == BringupProfile.PASSIVE_ONLY
    assert all(not j.verified for j in cfg.joints)
    assert cfg.gripper.verified is False
    assert cfg.gripper.can_id == 7


def test_p0_1_can_watchdog_trips_on_single_joint_drop():
    sess = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        bus = MockCanBus(read_only=False)
        sess._bus = bus
        sess.hw_config = replace(
            sess.hw_config,
            joints=tuple(replace(j, verified=True) for j in sess.hw_config.joints),
            gripper=replace(sess.hw_config.gripper, verified=True),
            profile=BringupProfile.GRAVITY_HOLD,
            safety=profile_limits(BringupProfile.GRAVITY_HOLD),
        )
        sess.gripper_cfg = replace(sess.gripper_cfg, verified=True)
        id_to_idx = {j.can_id: idx for idx, j in enumerate(sess.hw_config.joints)}

        for k in range(5):
            t = k * CONTROL_PERIOD
            for i, j in enumerate(sess.hw_config.joints):
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            sess._step_real_hardware(t, id_to_idx)
        assert all(sess._online[:6])
        assert sess._soft_stopped is False

        # Drop joint3 for 5 ticks (20 ms > 12 ms state_timeout_s).
        for k in range(5, 10):
            t = k * CONTROL_PERIOD
            for i, j in enumerate(sess.hw_config.joints):
                if i == 2:
                    continue
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            sess._step_real_hardware(t, id_to_idx)

        assert sess._online[2] is False
        assert sess._soft_stopped is True
        assert "can_timeout" in sess._faults[2]
    finally:
        sess.close()


def test_p0_2_and_p0_3_gripper_tx_enable_stop_and_gravity_seed():
    sess = HardwareSession(SessionMode.REAL_HARDWARE, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        bus = MockCanBus(read_only=False)
        sess._bus = bus
        sess.hw_config = replace(
            sess.hw_config,
            joints=tuple(replace(j, verified=True) for j in sess.hw_config.joints),
            gripper=replace(sess.hw_config.gripper, verified=True),
        )
        sess.gripper_cfg = replace(sess.gripper_cfg, verified=True)
        sess._online = [True] * 7
        sess._q[:] = HOME
        sess._last_rx_host_ts = [0.0] * 7

        ok, _ = sess.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
        assert ok is True
        enable_targets = {
            decode_extended_id(f.arbitration_id)[2]
            for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.ENABLE
        }
        assert enable_targets == {1, 2, 3, 4, 5, 6, 7}
        np.testing.assert_allclose(sess._tau_prev_cmd, sess._nominal.gravity(HOME), atol=1e-6)

        bus.tx_log.clear()
        sess.set_target(np.r_[HOME, 0.018])
        id_to_idx = {j.can_id: idx for idx, j in enumerate(sess.hw_config.joints)}
        for k in range(2):
            t = 0.004 * (k + 1)
            for i, j in enumerate(sess.hw_config.joints):
                bus.rx_queue.append(_encode_loopback_feedback(j.can_id, j.motor_type, float(HOME[i]), 0.0, 0.0, 32.0, t))
            bus.rx_queue.append(_encode_loopback_feedback(7, "RS00", 0.01 / 0.008, 0.0, 0.0, 31.0, t))
            sess._step_real_hardware(t, id_to_idx)

        mit_targets = [
            decode_extended_id(f.arbitration_id)[2]
            for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.MIT_CONTROL
        ]
        assert 7 in mit_targets

        bus.tx_log.clear()
        sess.set_safety_profile(BringupProfile.PASSIVE_ONLY)
        stop_targets = {
            decode_extended_id(f.arbitration_id)[2]
            for f in bus.tx_log
            if decode_extended_id(f.arbitration_id)[0] == CommType.STOP
        }
        assert stop_targets == {1, 2, 3, 4, 5, 6, 7}
    finally:
        sess.close()


def test_p0_4_low_energy_damped_hold_supports_static_gravity():
    sess = HardwareSession(SessionMode.HW_LOOPBACK, controller_mode="hac_de")
    try:
        _pause_worker(sess)
        sess.hw_config = replace(
            sess.hw_config,
            profile=BringupProfile.LOW_ENERGY_HAC,
            safety=profile_limits(BringupProfile.LOW_ENERGY_HAC),
        )
        q_ext = np.array([0.0, 0.25, 0.25, 0.0, 0.0, 0.0])
        grav = sess._nominal.gravity(q_ext)
        hold = sess._compute_damped_hold(q_ext, np.zeros(6))
        np.testing.assert_allclose(hold, np.clip(grav, -RATED, RATED), atol=1e-9)
    finally:
        sess.close()


def test_gripper_configurable_stroke_and_grasp_state_classifier():
    hw = replace(
        default_b601_rs_config(profile=BringupProfile.GRAVITY_HOLD),
        gripper=GripperBringupConfig(max_opening_per_finger_m=0.035, verified=True),
    )
    gcfg = GripperHardwareConfig.from_bringup(hw.gripper)
    arb, pay = opening_to_motor_command(0.033, hw, gcfg)
    assert arb > 0 and len(pay) == 8

    assert classify_grasp_state(0.019, 0.003, 0.0, 6.0) == GraspState.HOLDING_OBJECT
    assert classify_grasp_state(0.003, 0.003, 0.0, 0.2) == GraspState.CLOSED_EMPTY
    assert classify_grasp_state(0.004, 0.003, -0.005, 5.0, prev_opening_m=0.015) == GraspState.SLIP_DETECTED


def test_grasp_simulation_with_arm_loop_and_ddq():
    sim = GraspSimulation(controller_mode="hac_de", use_arm_loop=True, gripper_force_limit=24.0)
    sim.target[:6] = HOME + np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])
    for _ in range(25):
        sim.step()
        assert sim.last_status == "tracking"
    assert abs(sim.data.qpos[0] - (HOME[0] + 0.05)) < 0.04
    assert np.isfinite(sim.torque).all()
    # Passing an instantaneous 0.10 rad jump with zero velocity must be caught by CommandGuard.
    sim.target[0] += 0.10
    sim.step(velocity=np.zeros(6), acceleration=np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert sim.last_status == "invalid_reference"
