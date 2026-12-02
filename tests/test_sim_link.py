import builtins
import sys

import numpy as np

from b601.desktop import ros_command
from b601.grasp_sim import GraspSimulation
from b601.hermite import CubicHermiteSpline
from b601.sim_link import DesktopSession, SimLink


def test_simulation_snapshot_and_command_round_trip():
    plant, viewer = GraspSimulation(), GraspSimulation()
    plant.target[[0, 6]] = [.15, .02]
    for _ in range(100):
        plant.step()
    blue = int(plant.model.joint("blue_block_freejoint").qposadr[0])
    plant.data.qpos[blue] += .01
    session = DesktopSession(plant.snapshot())
    publisher = SimLink.connect(session.directory)
    try:
        publisher.send({"type": "state", "snapshot": plant.snapshot()})
        message, = session.receive()
        viewer.restore(message["snapshot"])
        assert viewer.data.time == plant.data.time
        np.testing.assert_array_equal(viewer.data.qpos, plant.data.qpos)
        np.testing.assert_array_equal(viewer.data.qvel, plant.data.qvel)
        np.testing.assert_array_equal(viewer.data.qfrc_actuator, plant.data.qfrc_actuator)
        np.testing.assert_array_equal(viewer.target, plant.target)
        np.testing.assert_array_equal(viewer.reference, plant.reference)
        commands = [{"type": "target", "values": [0.] * 7}, {"type": "running", "value": False}]
        for command in commands:
            session.link.send(command)
        assert publisher.receive() == commands
        publisher.close()
        assert session.receive() == []
        assert session.link.eof
    finally:
        publisher.close()
        session.close()
    assert not session.directory.exists()


def test_cubic_hermite_spline_matches_derivatives():
    times = np.array([0.0, 0.6, 1.5])
    points = np.array([[0.0, 1.0], [0.5, 0.2], [0.8, 0.9]])
    slopes = np.array([[0.0, 0.0], [0.4, 0.3], [0.0, 0.0]])
    spline = CubicHermiteSpline(times, points, slopes)
    np.testing.assert_allclose(spline(0.0), points[0])
    np.testing.assert_allclose(spline(1.5), points[-1])
    np.testing.assert_allclose(spline(0.0, 1), slopes[0], atol=1e-12)
    np.testing.assert_allclose(spline(1.5, 1), slopes[-1], atol=1e-12)

    np.testing.assert_allclose(spline(0.6), points[1])
    np.testing.assert_allclose(spline(0.6, 1), slopes[1], atol=1e-12)
    eps = 1e-6
    for t in (0.25, 0.95, 1.1):
        fd_v = (spline(t + eps) - spline(t - eps)) / (2.0 * eps)
        fd_a = (spline(t + eps, 1) - spline(t - eps, 1)) / (2.0 * eps)
        np.testing.assert_allclose(spline(t, 1), fd_v, atol=1e-6)
        np.testing.assert_allclose(spline(t, 2), fd_a, atol=1e-5)


def test_grasp_sim_hac_de_works_without_pinocchio(monkeypatch):
    real_import = builtins.__import__

    def no_pinocchio(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "pinocchio_dynamics" or (level > 0 and globals and globals.get("__package__") == "b601" and name == "pinocchio_dynamics"):
            raise ImportError("simulated missing pinocchio")
        return real_import(name, globals, locals, fromlist, level)

    monkeypatch.setattr(builtins, "__import__", no_pinocchio)
    sim = GraspSimulation(controller_mode="hac_de")
    sim.target[0] += 0.1
    for _ in range(20):
        sim.step()
    assert sim.controller_mode == "hac_de"
    assert type(sim._hac_nominal).__name__ == "_MuJoCoNominalDynamics"
    assert np.isfinite(sim.torque).all()


def test_ros_command_defaults_to_hac_de_and_mounts_artifacts():
    cmd = ros_command(with_rviz=False)
    assert "B601_ROS_CONTROLLER=hac_de" in cmd
    assert any(arg.endswith(":/work/artifacts:ro") for arg in cmd)
