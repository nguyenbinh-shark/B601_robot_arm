import numpy as np

from b601.grasp_sim import GraspSimulation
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
