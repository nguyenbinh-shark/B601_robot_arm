from dataclasses import replace
import time

import numpy as np

from b601.app_session import HardwareSession, SessionMode
from b601.hw_config import DEFAULT_CONFIG_PATH, BringupProfile, load_hw_config, save_hw_config
from b601.model import HOME
from b601.robstride_can import MotorMode
from b601.virtual_can_plant import FaultInjectionConfig, VirtualCanPlant


def test_virtual_can_plant_sign_zero_and_modes(tmp_path):
    base = load_hw_config(DEFAULT_CONFIG_PATH)
    signs = [-1, 1, -1, 1, -1, 1]
    offsets = [0.25, -0.18, 0.14, -0.12, 0.20, -0.09]
    joints = tuple(
        replace(j, sign=signs[i], zero_offset_rad=offsets[i], verified=True)
        for i, j in enumerate(base.joints)
    )
    cfg = replace(base, joints=joints, gripper=replace(base.gripper, sign=-1, zero_offset_rad=0.15, verified=True))
    cfg_path = save_hw_config(cfg, tmp_path / "loopback_signed.json")

    sess = HardwareSession(SessionMode.HW_LOOPBACK, hw_config_path=cfg_path, controller_mode="hac_de")
    try:
        time.sleep(0.08)
        tel0 = sess.telemetry()
        assert all(j.online for j in tel0.joint_health)
        assert all(j.mode == "RESET" for j in tel0.joint_health)
        np.testing.assert_allclose(tel0.q, HOME, atol=0.01)

        ok, msg = sess.set_safety_profile(BringupProfile.GRAVITY_HOLD, operator_confirmed=True)
        assert ok is True, msg
        target_q = HOME + np.array([0.12, -0.06, 0.06, 0.0, 0.0, 0.0])
        sess.set_target(np.r_[target_q, 0.018])
        time.sleep(0.45)

        tel1 = sess.telemetry()
        assert all(j.mode == "RUN" for j in tel1.joint_health)
        assert float(np.max(np.abs(tel1.q - target_q))) < 0.04
        assert abs(tel1.gripper_m - 0.018) < 0.003
        assert sess.virtual_plant.tx_frames_received > 20

        # Inject overtemp fault on J4 -> session must immediately latch soft_stopped (damped_hold).
        sess.virtual_plant.faults = FaultInjectionConfig(injected_faults={4: 1 << 2}, injected_temps_c={4: 74.0})
        time.sleep(0.06)
        tel2 = sess.telemetry()
        assert tel2.soft_stopped is True
        assert "overtemp" in tel2.joint_health[3].faults

        sess.set_safety_profile(BringupProfile.PASSIVE_ONLY)
        time.sleep(0.04)
        tel3 = sess.telemetry()
        assert all(j.mode == "RESET" for j in tel3.joint_health)
    finally:
        sess.close()


def test_virtual_can_plant_ignores_mit_when_reset():
    cfg = load_hw_config(DEFAULT_CONFIG_PATH)
    plant = VirtualCanPlant(cfg)
    assert all(mode == MotorMode.RESET for mode in plant.motor_modes.values())
    frames = plant.step_and_produce_rx(0.004, running=True)
    assert len(frames) == 7
