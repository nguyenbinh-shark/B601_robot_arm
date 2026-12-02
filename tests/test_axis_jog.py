from dataclasses import replace
import struct
from threading import Event
import math

import numpy as np
import pytest

from b601.app_session import _encode_loopback_feedback
from b601.axis_jog import (
    CURRENT_LIMIT, HOLD_RAMP_SPEED_RAD_S, HOLD_SPEED_LIMIT_RAD_S, MAX_STEP_DEG, MIN_STEP_DEG, MODE, POSITION,
    SPEED_LIMIT, STEP_RAD, TARGET, TORQUE_LIMIT, VOLTAGE, WATCHDOG, AxisHoldController, AxisJog, HacAxisStep,
    JogController, JogLockout, torque_to_current_limit_a,
)
from b601.can_transport import CanFrame, MockCanBus
from b601.hw_config import default_b601_rs_config
from b601.model import HOME
from b601.native_rt import load_locked_hac_de
from b601.pinocchio_dynamics import make_pinocchio_pair
from b601.robstride_can import MOTOR_LIMITS, CommType, MotorMode, decode_extended_id, encode_extended_id
from b601.runtime import ArmLoop


class FakeJoint(MockCanBus):
    def __init__(self, joint, host, *, lose_stop=False, csp=True,
                 expected_speed: float = 0.1, expected_torque: float = 3.0, initial_q: float | None = None,
                 allow_kd: bool = False, expected_current: float | None = None):
        super().__init__(read_only=False)
        self.joint, self.host = joint, host
        self.mode = MotorMode.RESET
        self.q = (joint.zero_offset_rad - 0.3) if initial_q is None else initial_q
        self.position_at_start = self.q
        self.lose_stop = lose_stop
        self.csp = csp
        self.expected_speed = expected_speed
        self.expected_torque = expected_torque
        self.expected_current = expected_current
        self.allow_kd = allow_kd
        self.motor_torques = []
        self.last_kd = 0.0
        self.params = {
            MODE: bytes(4), WATCHDOG: bytes(4),
            VOLTAGE: struct.pack("<f", 48.0), TORQUE_LIMIT: struct.pack("<f", 36.0),
            SPEED_LIMIT: struct.pack("<f", 1.0), CURRENT_LIMIT: struct.pack("<f", 3.6),
        }
        self.original = self.params.copy()

    def send(self, frame):
        super().send(frame)
        kind, _, dest = decode_extended_id(frame.arbitration_id)
        assert dest == self.joint.can_id
        index = struct.unpack_from("<H", frame.data)[0]
        if kind == CommType.PARAM_READ:
            value = struct.pack("<f", self.q) if index == POSITION else self.params[index]
            arb_id = encode_extended_id(kind, self.joint.can_id, self.host)
            answer = CanFrame(frame.timestamp, arb_id, frame.data[:4] + value)
        else:
            if kind == CommType.PARAM_WRITE:
                self.params[index] = frame.data[4:]
                if index == TARGET and self.mode == MotorMode.RUN:
                    self.q = struct.unpack_from("<f", frame.data, 4)[0]
            elif kind == CommType.ENABLE:
                assert self.params[MODE][0] == (5 if self.csp else 0)
                assert self.params[WATCHDOG] == struct.pack("<I", 4000)
                if self.csp:
                    assert struct.unpack("<f", self.params[SPEED_LIMIT])[0] == pytest.approx(self.expected_speed)
                assert self.params[TORQUE_LIMIT] == struct.pack("<f", self.expected_torque)
                if self.expected_current is not None:
                    assert struct.unpack("<f", self.params[CURRENT_LIMIT])[0] == pytest.approx(
                        self.expected_current, abs=1e-3,
                    )
                self.mode = MotorMode.RUN
            elif kind == CommType.MIT_CONTROL:
                assert not self.csp
                kp_u16, kd_u16 = struct.unpack_from(">HH", frame.data, 4)
                assert kp_u16 == 0
                if self.allow_kd and self.mode == MotorMode.RUN:
                    self.last_kd = kd_u16 * MOTOR_LIMITS[self.joint.motor_type]["kd"] / 65535.0
                else:
                    assert kd_u16 == 0
                _, raw_effort, _ = decode_extended_id(frame.arbitration_id)
                limit = MOTOR_LIMITS[self.joint.motor_type]["tau"]
                effort = (2 * raw_effort / 65535 - 1) * limit
                if self.mode == MotorMode.RUN:
                    self.motor_torques.append(effort)
                else:
                    assert abs(effort) < 0.001
            elif kind == CommType.STOP:
                if self.lose_stop:
                    return
                self.mode = MotorMode.RESET
            feedback = _encode_loopback_feedback(
                self.joint.can_id, self.joint.motor_type, self.q, 0.0,
                self.motor_torques[-1] if (not self.csp and self.motor_torques) else 0.0,
                29.0, frame.timestamp,
            )
            status = (int(self.mode) << 14) | self.joint.can_id
            arb_id = encode_extended_id(CommType.FEEDBACK, status, self.host)
            answer = replace(feedback, arbitration_id=arb_id)
        self.rx_queue.append(answer)


class FakeMultiBus(MockCanBus):
    def __init__(self, joints: dict[int, FakeJoint]):
        super().__init__(read_only=False)
        self.joints = joints

    def send(self, frame):
        super().send(frame)
        _, _, dest = decode_extended_id(frame.arbitration_id)
        drive = self.joints[dest]
        drive.send(frame)
        while drive.rx_queue:
            self.rx_queue.append(drive.rx_queue.popleft())


@pytest.fixture
def commissioned():
    cfg = default_b601_rs_config()
    calibrated = replace(cfg.joints[0], sign=-1, zero_offset_rad=0.2, verified=True)
    return replace(cfg, joints=(calibrated, *cfg.joints[1:]))


def test_jog_single_selected_id_and_restores_drive(commissioned):
    bus = FakeJoint(commissioned.joints[0], commissioned.host_id)
    delta = AxisJog(bus, commissioned, 0, Event()).run(+1, lambda _: None)
    assert delta == pytest.approx(STEP_RAD, abs=0.0005)
    assert bus.q == pytest.approx(bus.position_at_start - STEP_RAD)
    assert bus.mode == MotorMode.RESET
    assert all(bus.params[key] == value for key, value in bus.original.items())
    kinds = [decode_extended_id(frame.arbitration_id)[0] for frame in bus.tx_log]
    assert kinds.count(CommType.ENABLE) == kinds.count(CommType.STOP) == 1


def test_unverified_axis_cannot_send_any_frames():
    cfg = default_b601_rs_config()
    bus = MockCanBus(read_only=False)
    with pytest.raises(PermissionError):
        AxisJog(bus, cfg, 0, Event()).run(+1, lambda _: None)
    assert not bus.tx_log


def test_cancel_during_motion_stops_before_restoring(commissioned):
    bus = FakeJoint(commissioned.joints[0], commissioned.host_id)
    cancel = Event()
    with pytest.raises(InterruptedError):
        AxisJog(bus, commissioned, 0, cancel).run(+1, lambda _: cancel.set())
    assert bus.mode == MotorMode.RESET
    assert bus.params[WATCHDOG] == bytes(4)


def test_missing_stop_keeps_drive_watchdog_and_latches(commissioned):
    bus = FakeJoint(commissioned.joints[0], commissioned.host_id, lose_stop=True)
    cancel = Event()
    with pytest.raises(JogLockout, match="Chưa xác nhận STOP"):
        AxisJog(bus, commissioned, 0, cancel).run(+1, lambda _: cancel.set())
    assert bus.params[WATCHDOG] == struct.pack("<I", 4000)
    assert [decode_extended_id(f.arbitration_id)[0] for f in bus.tx_log[-2:]] == [CommType.STOP] * 2


def test_native_hac_jog_emits_only_selected_axis_torque_and_stops(commissioned):
    cfg = replace(commissioned, joints=tuple(replace(j, verified=True) for j in commissioned.joints))
    bus = FakeJoint(cfg.joints[0], cfg.host_id, csp=False)
    cancel = Event()
    nominal, _ = make_pinocchio_pair()
    backend, _ = load_locked_hac_de()
    step = HacAxisStep(ArmLoop(nominal.bounds, nominal, backend), HOME, cfg, 0)

    def cancel_after_torque(_sample):
        if max(map(abs, bus.motor_torques)) > 0.01:
            cancel.set()

    with pytest.raises(InterruptedError):
        AxisJog(bus, cfg, 0, cancel).run(+1, cancel_after_torque, hac=step)
    assert min(bus.motor_torques) < -0.01  # The output sign follows the inverted encoder convention.
    assert max(map(abs, bus.motor_torques)) <= 3.001
    assert bus.mode == MotorMode.RESET
    assert all(bus.params[key] == value for key, value in bus.original.items())


def test_custom_step_size_and_bounds(commissioned):
    bus = FakeJoint(commissioned.joints[0], commissioned.host_id)
    custom_rad = math.radians(5.0)
    delta = AxisJog(bus, commissioned, 0, Event()).run(+1, lambda _: None, step_rad=custom_rad)
    assert delta == pytest.approx(custom_rad, abs=0.001)
    assert bus.q == pytest.approx(bus.position_at_start - custom_rad)
    assert bus.mode == MotorMode.RESET

    with pytest.raises(ValueError):
        AxisJog(bus, commissioned, 0, Event()).run(+1, lambda _: None, step_rad=math.radians(MIN_STEP_DEG - 0.05))
    with pytest.raises(ValueError):
        AxisJog(bus, commissioned, 0, Event()).run(+1, lambda _: None, step_rad=math.radians(MAX_STEP_DEG + 1.0))


def test_axis_hold_continuous_csp_tracks_multiple_targets_and_holds(commissioned):
    bus = FakeJoint(
        commissioned.joints[0], commissioned.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.2,
    )
    ctrl = AxisHoldController(bus, commissioned, JogController.CSP)
    pose = HOME.copy()
    pose[0] = 0.0
    now = 100.0
    samples = []

    def step_for(seconds: float):
        nonlocal now
        steps = int(round(seconds / 0.025))
        for _ in range(steps):
            now += 0.025
            ctrl.step(now, pose, lambda ax, fb, ref: samples.append((ax, fb.mode, ref)))

    # Move across 3 consecutive full-range slider targets (+40 deg, +80 deg, -20 deg) without stopping.
    for deg in (40.0, 80.0, -20.0):
        goal = math.radians(deg)
        assert ctrl.set_goal(0, goal, pose, lambda *_a: None, now=now) == pytest.approx(goal)
        step_for(7.5)
        assert bus.mode == MotorMode.RUN
        assert ctrl.held_axes == (0,)
        assert -(bus.q - 0.2) == pytest.approx(goal, abs=0.005)

    # Freeze pauses further motion while continuing to hold position.
    ctrl.set_goal(0, math.radians(60.0), pose, lambda *_a: None, now=now)
    step_for(0.25)
    ctrl.freeze_all()
    frozen_q = bus.q
    step_for(0.25)
    assert bus.q == pytest.approx(frozen_q, abs=1e-4)
    assert bus.mode == MotorMode.RUN

    kinds = [decode_extended_id(f.arbitration_id)[0] for f in bus.tx_log]
    assert kinds.count(CommType.ENABLE) == 1
    assert kinds.count(CommType.STOP) == 0

    ctrl.release_all()
    assert bus.mode == MotorMode.RESET
    assert not ctrl.held_axes
    assert all(bus.params[k] == v for k, v in bus.original.items())


def test_axis_hold_multi_axis_and_slight_negative_start():
    cfg = default_b601_rs_config()
    joints = tuple(replace(j, verified=True) for j in cfg.joints)
    cfg = replace(cfg, joints=joints)
    j1 = FakeJoint(cfg.joints[0], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.0)
    # J2 starts slightly sagging at -0.7 deg below lower_rad=0.0 and must still move cleanly to +30 deg.
    j2 = FakeJoint(
        cfg.joints[1], cfg.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=math.radians(-0.7),
    )
    bus = FakeMultiBus({1: j1, 2: j2})
    ctrl = AxisHoldController(bus, cfg, JogController.CSP)
    pose = np.zeros(6)
    now = 10.0
    ctrl.set_goal(0, math.radians(25.0), pose, lambda *_a: None, now=now)
    ctrl.set_goal(1, math.radians(30.0), pose, lambda *_a: None, now=now)
    for _ in range(160):
        now += 0.025
        ctrl.step(now, pose, lambda *_a: None)
    assert j1.mode == MotorMode.RUN and j1.q == pytest.approx(math.radians(25.0), abs=0.005)
    assert j2.mode == MotorMode.RUN and j2.q == pytest.approx(math.radians(30.0), abs=0.005)

    assert ctrl.release_axis(0) is True
    assert j1.mode == MotorMode.RESET
    assert j2.mode == MotorMode.RUN
    assert ctrl.held_axes == (1,)

    ctrl.release_all()
    assert j2.mode == MotorMode.RESET
    assert not ctrl.held_axes


def test_axis_hold_hac_de_handles_gravity_loaded_j3():
    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    # J3 holds ~7 Nm against gravity at pose=[0, 0, 0.25, 0, 0, 0], previously rejected by 3.0 Nm cap.
    j3 = FakeJoint(cfg.joints[2], cfg.host_id, csp=False, expected_torque=11.0, initial_q=0.25, allow_kd=True)
    ctrl = AxisHoldController(j3, cfg, JogController.HAC_DE)
    pose = np.array([0.0, 0.0, 0.25, 0.0, 0.0, 0.0])
    ctrl.set_goal(2, 0.35, pose, lambda *_a: None)
    now = 50.0
    for _ in range(40):
        now += 0.004
        ctrl.step(now, pose, lambda *_a: None)
    assert j3.mode == MotorMode.RUN
    assert j3.last_kd > 2.5
    assert max(abs(t) for t in j3.motor_torques) > 3.5
    ctrl.release_all()
    assert j3.mode == MotorMode.RESET


def test_axis_hold_missing_stop_latches_lockout(commissioned):
    bus = FakeJoint(
        commissioned.joints[0], commissioned.host_id,
        lose_stop=True, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.2,
    )
    ctrl = AxisHoldController(bus, commissioned, JogController.CSP)
    ctrl.set_goal(0, 0.1, np.zeros(6), lambda *_a: None)
    with pytest.raises(JogLockout, match="Chưa xác nhận STOP"):
        ctrl.release_all()
    assert bus.params[WATCHDOG] == struct.pack("<I", 4000)


def test_axis_hold_hac_de_tolerates_slight_negative_rest_on_j2():
    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    j2 = FakeJoint(cfg.joints[1], cfg.host_id, csp=False, expected_torque=11.0, initial_q=-0.02, allow_kd=True)
    ctrl = AxisHoldController(j2, cfg, JogController.HAC_DE)
    pose = np.array([0.0, -0.02, -0.004, 0.0, 0.0, 0.0])
    ctrl.set_goal(1, 0.0, pose, lambda *_a: None)
    now = 60.0
    for _ in range(10):
        now += 0.004
        ctrl.step(now, pose, lambda *_a: None)
    assert j2.mode == MotorMode.RUN
    ctrl.release_all()
    assert j2.mode == MotorMode.RESET


def test_axis_hold_explicit_enable_and_auto_enable_false(commissioned):
    bus = FakeJoint(
        commissioned.joints[0], commissioned.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.2,
    )
    ctrl = AxisHoldController(bus, commissioned, JogController.CSP)
    pose = HOME.copy()
    with pytest.raises(RuntimeError, match="DISABLED"):
        ctrl.set_goal(0, 0.3, pose, lambda *_a: None, auto_enable=False)
    assert bus.mode == MotorMode.RESET
    goal = ctrl.enable_axis(0, pose, lambda *_a: None)
    assert bus.mode == MotorMode.RUN
    assert goal == pytest.approx(0.0, abs=1e-6)
    ctrl.set_goal(0, 0.4, pose, lambda *_a: None, auto_enable=False)
    assert ctrl.goals_urdf()[0] == pytest.approx(0.4)
    ctrl.disable_all()
    assert bus.mode == MotorMode.RESET


def test_axis_hold_hac_de_seeds_previous_torque_with_gravity():
    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    j3 = FakeJoint(cfg.joints[2], cfg.host_id, csp=False, expected_torque=11.0, initial_q=0.25, allow_kd=True)
    ctrl = AxisHoldController(j3, cfg, JogController.HAC_DE)
    pose = np.array([0.0, 0.0, 0.25, 0.0, 0.0, 0.0])
    ctrl.enable_axis(2, pose, lambda *_a: None)
    assert ctrl._held[2].previous_torque > 3.5
    ctrl.step(50.0, pose, lambda *_a: None)
    assert j3.motor_torques[0] > 3.5
    ctrl.disable_all()
    assert j3.mode == MotorMode.RESET


def test_axis_hold_on_unmatched_forwards_passive_encoder_frames(commissioned):
    bus = FakeJoint(
        commissioned.joints[0], commissioned.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.2,
    )
    unmatched = []
    ctrl = AxisHoldController(bus, commissioned, JogController.CSP, on_unmatched=unmatched.append)
    passive_arb = encode_extended_id(CommType.PARAM_READ, commissioned.joints[1].can_id, commissioned.host_id)
    passive_frame = CanFrame(1.0, passive_arb, struct.pack("<H2xf", POSITION, 0.42))
    bus.rx_queue.append(passive_frame)
    ctrl.enable_axis(0, HOME.copy(), lambda *_a: None)
    assert len(unmatched) == 1
    assert unmatched[0].arbitration_id == passive_arb
    ctrl.disable_all()


def test_axis_hold_gripper_enable_move_and_disable():
    from b601.axis_jog import HOLD_GRIPPER_SPEED_LIMIT_RAD_S
    from b601.hw_config import GripperBringupConfig, JointHardwareConfig

    cfg = default_b601_rs_config()
    cfg = replace(
        cfg,
        joints=tuple(replace(j, verified=True) for j in cfg.joints),
        gripper_enabled=True,
        gripper=GripperBringupConfig(verified=True, max_torque_nm=1.2, max_opening_per_finger_m=0.025),
    )
    g_joint = JointHardwareConfig(
        name="gripper", can_id=7, motor_type="RS00", sign=1, zero_offset_rad=0.0,
        verified=True, lower_rad=0.0, upper_rad=0.025 / 0.008,
    )
    j1 = FakeJoint(cfg.joints[0], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.0)
    j7 = FakeJoint(g_joint, cfg.host_id, expected_speed=HOLD_GRIPPER_SPEED_LIMIT_RAD_S, expected_torque=1.2, initial_q=0.0)
    bus = FakeMultiBus({1: j1, 7: j7})
    ctrl = AxisHoldController(bus, cfg, JogController.CSP)
    with pytest.raises(RuntimeError, match="DISABLED"):
        ctrl.set_gripper_goal_m(0.02, auto_enable=False)
    opening_m = ctrl.enable_gripper(now=10.0)
    assert opening_m == pytest.approx(0.0)
    assert ctrl.gripper_held is True and j7.mode == MotorMode.RUN
    ctrl.set_gripper_goal_m(0.020, auto_enable=False)
    now = 10.0
    for _ in range(200):
        now += 0.025
        ctrl.step(now, HOME.copy(), lambda *_a: None)
    assert j7.q * 0.008 == pytest.approx(0.020, abs=0.001)
    assert ctrl.disable_gripper() is True
    assert ctrl.gripper_held is False and j7.mode == MotorMode.RESET
    ctrl.disable_all()


def test_axis_hold_nominal_and_peak_torque_budgets():
    from b601.axis_jog import HOLD_GRIPPER_SPEED_LIMIT_RAD_S
    from b601.hw_config import GripperBringupConfig, JointHardwareConfig, TorqueBudget

    cfg = default_b601_rs_config()
    cfg = replace(
        cfg,
        joints=tuple(replace(j, verified=True) for j in cfg.joints),
        gripper_enabled=True,
        gripper=GripperBringupConfig(verified=True, max_torque_nm=14.0, max_opening_per_finger_m=0.025),
    )
    g_joint = JointHardwareConfig(
        name="gripper", can_id=7, motor_type="RS00", sign=1, zero_offset_rad=0.0,
        verified=True, lower_rad=0.0, upper_rad=0.025 / 0.008,
    )
    j1_nom = FakeJoint(cfg.joints[0], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.0)
    j4_nom = FakeJoint(cfg.joints[3], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=5.0, initial_q=0.0)
    j7_nom = FakeJoint(g_joint, cfg.host_id, expected_speed=HOLD_GRIPPER_SPEED_LIMIT_RAD_S, expected_torque=5.0, initial_q=0.0)
    ctrl_nom = AxisHoldController(FakeMultiBus({1: j1_nom, 4: j4_nom, 7: j7_nom}), cfg, JogController.CSP, torque_budget=TorqueBudget.NOMINAL)
    ctrl_nom.enable_axis(0, HOME.copy(), lambda *_a: None)
    ctrl_nom.enable_axis(3, HOME.copy(), lambda *_a: None)
    ctrl_nom.enable_gripper()
    ctrl_nom.disable_all()

    j1_pk = FakeJoint(cfg.joints[0], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=36.0, initial_q=0.0)
    j4_pk = FakeJoint(cfg.joints[3], cfg.host_id, expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=14.0, initial_q=0.0)
    j7_pk = FakeJoint(g_joint, cfg.host_id, expected_speed=HOLD_GRIPPER_SPEED_LIMIT_RAD_S, expected_torque=14.0, initial_q=0.0)
    ctrl_pk = AxisHoldController(FakeMultiBus({1: j1_pk, 4: j4_pk, 7: j7_pk}), cfg, JogController.CSP, torque_budget=TorqueBudget.PEAK)
    ctrl_pk.enable_axis(0, HOME.copy(), lambda *_a: None)
    ctrl_pk.enable_axis(3, HOME.copy(), lambda *_a: None)
    ctrl_pk.enable_gripper()
    ctrl_pk.disable_all()


def test_axis_hold_raises_current_and_torque_above_low_firmware_defaults():
    from b601.hw_config import TorqueBudget

    assert torque_to_current_limit_a("RS06", 11.0) == pytest.approx(14.3)
    assert torque_to_current_limit_a("RS06", 36.0) == pytest.approx(50.0)
    assert torque_to_current_limit_a("RS00", 5.0) == pytest.approx(4.7)
    assert torque_to_current_limit_a("RS00", 14.0) == pytest.approx(15.5)

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))

    # J3 starts with firmware limit_cur = 3.6 A (the exact ~2.6 Nm bottleneck).
    j3 = FakeJoint(
        cfg.joints[2], cfg.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, expected_current=14.3, initial_q=0.2,
    )
    # J4 starts with firmware limit_torque = 4.0 Nm and limit_cur = 2.4 A.
    j4 = FakeJoint(
        cfg.joints[3], cfg.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=5.0, expected_current=4.7, initial_q=0.0,
    )
    j4.params[TORQUE_LIMIT] = struct.pack("<f", 4.0)
    j4.params[CURRENT_LIMIT] = struct.pack("<f", 2.4)
    j4.original = j4.params.copy()

    ctrl_nom = AxisHoldController(FakeMultiBus({3: j3, 4: j4}), cfg, JogController.CSP, torque_budget=TorqueBudget.NOMINAL)
    ctrl_nom.enable_axis(2, HOME.copy(), lambda *_a: None)
    ctrl_nom.enable_axis(3, HOME.copy(), lambda *_a: None)
    ctrl_nom.disable_all()
    assert all(j3.params[k] == v for k, v in j3.original.items())
    assert all(j4.params[k] == v for k, v in j4.original.items())

    j3.expected_torque, j3.expected_current = 36.0, 50.0
    j4.expected_torque, j4.expected_current = 14.0, 15.5
    ctrl_pk = AxisHoldController(FakeMultiBus({3: j3, 4: j4}), cfg, JogController.CSP, torque_budget=TorqueBudget.PEAK)
    ctrl_pk.enable_axis(2, HOME.copy(), lambda *_a: None)
    ctrl_pk.enable_axis(3, HOME.copy(), lambda *_a: None)
    ctrl_pk.disable_all()
    assert all(j3.params[k] == v for k, v in j3.original.items())
    assert all(j4.params[k] == v for k, v in j4.original.items())


def test_axis_hold_csp_smooth_ramp_and_speed_debounce(commissioned):
    from b601.axis_jog import HOLD_CSP_INTERVAL_S, HOLD_FAULT_DEBOUNCE_SAMPLES
    from b601.robstride_can import MotorFeedback

    bus = FakeJoint(
        commissioned.joints[0], commissioned.host_id,
        expected_speed=HOLD_SPEED_LIMIT_RAD_S, expected_torque=11.0, initial_q=0.2,
    )
    ctrl = AxisHoldController(bus, commissioned, JogController.CSP)
    pose = HOME.copy()
    now = 10.0
    ctrl.enable_axis(0, pose, lambda *_a: None, now=now)
    ctrl.set_goal(0, math.radians(30.0), pose, lambda *_a: None, now=now)

    # First 10 ms tick uses trapezoidal ramp (smooth acceleration, much smaller than 0.25 * 0.01 = 0.0025 rad).
    refs = []
    now += HOLD_CSP_INTERVAL_S
    ctrl.step(now, pose, lambda _ax, _fb, ref: refs.append(ref))
    assert 0.0 < refs[0] < 0.0002

    # Continue stepping until target is reached cleanly.
    for _ in range(300):
        now += HOLD_CSP_INTERVAL_S
        ctrl.step(now, pose, lambda _ax, _fb, ref: refs.append(ref))
    assert -(bus.q - 0.2) == pytest.approx(math.radians(30.0), abs=0.002)

    # Speed debounce: 2 transient spikes > 1.5 rad/s do NOT fault; a normal sample resets the streak.
    state = ctrl._held[0]
    def _sample(dq_motor: float) -> MotorFeedback:
        return MotorFeedback(
            timestamp=now, motor_id=1, host_id=commissioned.host_id, mode=MotorMode.RUN,
            fault_mask=0, faults=(), q_motor_rad=bus.q, dq_motor_rad_s=dq_motor,
            torque_motor_nm=0.0, temp_c=32.0, raw_id=0, raw_data=b"\x00" * 8,
        )

    for _ in range(HOLD_FAULT_DEBOUNCE_SAMPLES - 1):
        ctrl._check_hold_feedback(state, _sample(1.8))
    ctrl._check_hold_feedback(state, _sample(0.05))
    assert state.soft_fault_streak == 0

    # 3 consecutive over-speed samples trigger fault.
    for _ in range(HOLD_FAULT_DEBOUNCE_SAMPLES - 1):
        ctrl._check_hold_feedback(state, _sample(1.8))
    with pytest.raises(RuntimeError, match="3 mẫu liên tiếp"):
        ctrl._check_hold_feedback(state, _sample(1.8))
    ctrl.disable_all()


def test_axis_hold_hac_de_batch_tx_rx_and_freeze_no_invalid_ref():
    from b601.axis_jog import HOLD_HAC_DRIVE_KD

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    q0 = HOME.copy()
    drives = {
        j.can_id: FakeJoint(
            j, cfg.host_id, csp=False,
            expected_torque=11.0 if i < 3 else 5.0,
            initial_q=float(q0[i]),
            allow_kd=True,
        )
        for i, j in enumerate(cfg.joints)
    }
    bus = FakeMultiBus(drives)
    ctrl = AxisHoldController(bus, cfg, JogController.HAC_DE)
    now = 10.0
    for i in range(6):
        ctrl.enable_axis(i, q0, lambda *_a: None, now=now)
    assert ctrl.held_axes == (0, 1, 2, 3, 4, 5)

    # Move J2 & J3 and record per-step TX burst count.
    ctrl.set_goal(1, float(q0[1] + 0.15), q0, lambda *_a: None, now=now)
    ctrl.set_goal(2, float(q0[2] + 0.15), q0, lambda *_a: None, now=now)
    tx_before = len(bus.tx_log)
    now += 0.004
    ctrl.step(now, q0, lambda *_a: None)
    step_frames = bus.tx_log[tx_before:]
    assert len(step_frames) == 6
    assert all(decode_extended_id(f.arbitration_id)[0] == CommType.MIT_CONTROL for f in step_frames)
    for i, j in enumerate(cfg.joints):
        assert drives[j.can_id].last_kd == pytest.approx(HOLD_HAC_DRIVE_KD[i], abs=0.05)

    # Accelerate mid-motion then freeze_all(): must not trigger invalid_reference on following ticks.
    for _ in range(30):
        now += 0.004
        ctrl.step(now, q0, lambda *_a: None)
    ctrl.freeze_all()
    for _ in range(25):
        now += 0.004
        ctrl.step(now, q0, lambda *_a: None)
    assert all(d.mode == MotorMode.RUN for d in drives.values())
    ctrl.disable_all()
    assert all(d.mode == MotorMode.RESET for d in drives.values())


def test_axis_hold_hac_de_mujoco_delayed_j2_j3_no_oscillation():
    import mujoco as mj
    from b601.axis_jog import CURRENT_LIMIT
    from b601.model import make_model

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    model = make_model(payload=0.0)
    model.dof_damping[:6] = 0.0
    data = mj.MjData(model)
    q0 = np.array([0.0, 0.10, 0.10, 0.0, 0.0, 0.0], dtype=np.float64)
    data.qpos[:6] = q0
    data.qvel[:6] = 0.0
    mj.mj_forward(model, data)

    class _MuJoCoBus(MockCanBus):
        def __init__(self):
            super().__init__(read_only=False)
            self.modes = {j.can_id: MotorMode.RESET for j in cfg.joints}
            self.params = {
                j.can_id: {
                    MODE: bytes(4), WATCHDOG: bytes(4),
                    VOLTAGE: struct.pack("<f", 48.0),
                    TORQUE_LIMIT: struct.pack("<f", 36.0 if i < 3 else 14.0),
                    CURRENT_LIMIT: struct.pack("<f", 14.3 if i < 3 else 4.7),
                }
                for i, j in enumerate(cfg.joints)
            }
            self.mit_effort = np.zeros(6)
            self.mit_dq_ref = np.zeros(6)
            self.mit_kd = np.zeros(6)
            self.caps = np.array([11.0, 11.0, 11.0, 5.0, 5.0, 5.0])

        def send(self, frame):
            super().send(frame)
            kind, data2, dest = decode_extended_id(frame.arbitration_id)
            idx = dest - 1
            j = cfg.joints[idx]
            if kind == CommType.PARAM_READ:
                param_idx = struct.unpack_from("<H", frame.data)[0]
                val = struct.pack("<f", float(data.qpos[idx])) if param_idx == POSITION else self.params[dest][param_idx]
                arb = encode_extended_id(kind, dest, cfg.host_id)
                self.rx_queue.append(CanFrame(frame.timestamp, arb, frame.data[:4] + val))
                return
            if kind == CommType.PARAM_WRITE:
                param_idx = struct.unpack_from("<H", frame.data)[0]
                self.params[dest][param_idx] = frame.data[4:]
            elif kind == CommType.ENABLE:
                self.modes[dest] = MotorMode.RUN
            elif kind == CommType.STOP:
                self.modes[dest] = MotorMode.RESET
            elif kind == CommType.MIT_CONTROL and self.modes[dest] == MotorMode.RUN:
                lim = MOTOR_LIMITS[j.motor_type]
                self.mit_effort[idx] = (2.0 * data2 / 65535.0 - 1.0) * lim["tau"]
                _q_u16, dq_u16, _kp_u16, kd_u16 = struct.unpack(">HHHH", frame.data)
                self.mit_dq_ref[idx] = (2.0 * dq_u16 / 65535.0 - 1.0) * lim["dq"]
                self.mit_kd[idx] = (kd_u16 / 65535.0) * lim["kd"]
            fb = _encode_loopback_feedback(
                dest, j.motor_type, float(data.qpos[idx]), float(data.qvel[idx]),
                float(self.mit_effort[idx]) if self.modes[dest] == MotorMode.RUN else 0.0,
                31.0, frame.timestamp,
            )
            status = (int(self.modes[dest]) << 14) | dest
            self.rx_queue.append(replace(fb, arbitration_id=encode_extended_id(CommType.FEEDBACK, status, cfg.host_id)))

    bus = _MuJoCoBus()
    ctrl = AxisHoldController(bus, cfg, JogController.HAC_DE)
    now = 1.0
    for i in range(6):
        ctrl.enable_axis(i, q0, lambda *_a: None, now=now)
    ctrl.set_goal(1, float(q0[1] + 0.12), q0, lambda *_a: None, now=now)
    ctrl.set_goal(2, float(q0[2] + 0.12), q0, lambda *_a: None, now=now)

    loop_dt = 0.012
    substeps = round(loop_dt / model.opt.timestep)
    max_dq = np.zeros(6)
    tail_dq_j2, tail_dq_j3 = [], []
    steps = int(2.0 / loop_dt)
    for k in range(steps):
        now += loop_dt
        ctrl.step(now, data.qpos[:6].copy(), lambda *_a: None)
        for _ in range(substeps):
            tau_act = np.clip(
                bus.mit_effort + bus.mit_kd * (bus.mit_dq_ref - data.qvel[:6]),
                -bus.caps, bus.caps,
            )
            data.ctrl[:6] = tau_act
            mj.mj_step(model, data)
            max_dq = np.maximum(max_dq, np.abs(data.qvel[:6]))
        if k >= steps // 2:
            tail_dq_j2.append(float(data.qvel[1]))
            tail_dq_j3.append(float(data.qvel[2]))

    assert float(np.max(max_dq)) < 0.60
    assert float(np.sqrt(np.mean(np.square(tail_dq_j2)))) < 0.04
    assert float(np.sqrt(np.mean(np.square(tail_dq_j3)))) < 0.04
    assert data.qpos[1] == pytest.approx(q0[1] + 0.12, abs=0.015)
    assert data.qpos[2] == pytest.approx(q0[2] + 0.12, abs=0.015)
    ctrl.disable_all()


def test_axis_hold_never_sends_stop_on_can_timeout_or_soft_fault():
    from b601.axis_jog import HOLD_CAN_MISS_WARN_SAMPLES, HOLD_FAULT_DEBOUNCE_SAMPLES

    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    pose = HOME.copy()

    class _FlakyJoint(FakeJoint):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.drop_mit_reply = False
            self.dq_override = 0.0
            self.last_dq_cmd = 0.0

        def send(self, frame):
            kind, _, _ = decode_extended_id(frame.arbitration_id)
            if kind == CommType.MIT_CONTROL and self.mode == MotorMode.RUN:
                _q_u16, dq_u16, _kp_u16, _kd_u16 = struct.unpack(">HHHH", frame.data)
                lim_dq = MOTOR_LIMITS[self.joint.motor_type]["dq"]
                self.last_dq_cmd = (2.0 * dq_u16 / 65535.0 - 1.0) * lim_dq
            super().send(frame)
            if kind == CommType.MIT_CONTROL and self.mode == MotorMode.RUN:
                if self.drop_mit_reply:
                    self.rx_queue.pop()
                elif self.dq_override != 0.0:
                    self.rx_queue.pop()
                    fb = _encode_loopback_feedback(
                        self.joint.can_id, self.joint.motor_type, self.q, self.dq_override,
                        self.motor_torques[-1] if self.motor_torques else 0.0, 31.0, frame.timestamp,
                    )
                    status = (int(self.mode) << 14) | self.joint.can_id
                    self.rx_queue.append(replace(fb, arbitration_id=encode_extended_id(CommType.FEEDBACK, status, self.host)))

    j2 = _FlakyJoint(cfg.joints[1], cfg.host_id, csp=False, expected_torque=11.0, initial_q=float(pose[1]), allow_kd=True)
    j3 = _FlakyJoint(cfg.joints[2], cfg.host_id, csp=False, expected_torque=11.0, initial_q=0.25, allow_kd=True)
    j4 = _FlakyJoint(cfg.joints[3], cfg.host_id, csp=False, expected_torque=5.0, initial_q=float(pose[3]), allow_kd=True)
    bus = FakeMultiBus({2: j2, 3: j3, 4: j4})
    ctrl = AxisHoldController(bus, cfg, JogController.HAC_DE)

    now = 10.0
    for ax in (1, 2, 3):
        ctrl.enable_axis(ax, pose, lambda *_a: None, now=now)

    # Drop J4 CAN replies for 6 consecutive steps: NEVER send STOP, keep all 3 axes RUN, warn at 5th miss, clear on recovery.
    j4.drop_mit_reply = True
    for step_idx in range(HOLD_CAN_MISS_WARN_SAMPLES + 1):
        now += 0.004
        ctrl.step(now, pose, lambda *_a: None)
        if step_idx + 1 < HOLD_CAN_MISS_WARN_SAMPLES:
            assert 3 not in ctrl.axis_warnings()
        else:
            assert 3 in ctrl.axis_warnings()
    assert ctrl.held_axes == (1, 2, 3)
    assert all(d.mode == MotorMode.RUN for d in (j2, j3, j4))
    assert all(decode_extended_id(f.arbitration_id)[0] != CommType.STOP for f in bus.tx_log)

    j4.drop_mit_reply = False
    now += 0.004
    ctrl.step(now, pose, lambda *_a: None)
    assert 3 not in ctrl.axis_warnings()

    # Trigger 3 consecutive overspeed samples on J3 while commanding motion: latch fault_hold (keep RUN, NEVER send STOP).
    ctrl.set_goal(2, 0.40, pose, lambda *_a: None, now=now)
    j3.dq_override = 2.0
    for _ in range(HOLD_FAULT_DEBOUNCE_SAMPLES):
        now += 0.004
        ctrl.step(now, pose, lambda *_a: None)
    assert 2 in ctrl.axis_warnings()
    assert ctrl.held_axes == (1, 2, 3)
    assert j3.mode == MotorMode.RUN
    assert all(decode_extended_id(f.arbitration_id)[0] != CommType.STOP for f in bus.tx_log)

    # Next tick sends gravity hold + dq_cmd=0 without dropping J3.
    j3.dq_override = 0.0
    now += 0.004
    ctrl.step(now, pose, lambda *_a: None)
    assert j3.last_dq_cmd == pytest.approx(0.0, abs=0.01)
    assert abs(j3.motor_torques[-1]) > 3.5

    # Explicit disable_all sends the only STOP frames.
    ctrl.disable_all()
    assert all(d.mode == MotorMode.RESET for d in (j2, j3, j4))


def test_axis_hold_hac_de_recovers_from_gravity_sag_without_invalid_ref_lockout():
    cfg = default_b601_rs_config()
    cfg = replace(cfg, joints=tuple(replace(j, verified=True) for j in cfg.joints))
    j3 = FakeJoint(cfg.joints[2], cfg.host_id, csp=False, expected_torque=11.0, initial_q=0.25, allow_kd=True)
    ctrl = AxisHoldController(j3, cfg, JogController.HAC_DE)
    pose = np.array([0.0, 0.0, 0.25, 0.0, 0.0, 0.0])
    now = 20.0
    ctrl.enable_axis(2, pose, lambda *_a: None, now=now)

    # Simulate 0.05 rad (> RESUME_POSITION_RAD 0.025 rad) steady-state gravity sag + reset guard.
    ctrl._held[2].ref_urdf = 0.30
    ctrl._held[2].goal_urdf = 0.30
    loop = ctrl._ensure_hac_loop()
    loop.guard.command = None
    loop.guard.hold = None

    tx_before = len(j3.tx_log)
    for _ in range(10):
        now += 0.004
        ctrl.step(now, pose, lambda *_a: None)
    mit_sent = [f for f in j3.tx_log[tx_before:] if decode_extended_id(f.arbitration_id)[0] == CommType.MIT_CONTROL]
    assert len(mit_sent) == 10
    assert j3.mode == MotorMode.RUN
    ctrl.disable_all()
