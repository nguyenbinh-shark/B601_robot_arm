"""Samples and CSV serialization for B601 simulation telemetry."""

import csv
from dataclasses import dataclass

import numpy as np

from .model import JOINTS

SAMPLE_STEPS = 5
ARM_FIELDS = tuple(
    f"{joint}_{quantity}"
    for quantity in ("q_rad", "q_ref_rad", "dq_rad_s", "tau_nm")
    for joint in JOINTS
)
GRIPPER_FIELDS = ("gripper_opening_per_finger_m", "gripper_target_per_finger_m",
                  "gripper_velocity_m_s", "gripper_actuator_force_n")


@dataclass(frozen=True)
class Sample:
    time: float
    q: np.ndarray
    reference: np.ndarray
    velocity: np.ndarray
    torque: np.ndarray
    gripper: tuple = ()

    @classmethod
    def from_sim(cls, sim):
        data = sim.data
        p, v = sim.positions, sim.velocities
        return cls(
            data.time, data.qpos[p[:6]], sim.reference.copy(),
            data.qvel[v[:6]], data.qfrc_actuator[v[:6]],
            (data.qpos[p[6]], sim.target[6], data.qvel[v[6]], data.qfrc_actuator[v[6]]),
        )

    def row(self):
        return (self.time, *self.q, *self.reference, *self.velocity, *self.torque, *self.gripper)


def read_trace(path):
    with np.load(path, allow_pickle=False) as trace:
        columns = [trace[name] for name in ("time", "q", "accepted_q", "dq", "applied_torque")]
        return [Sample(*row) for row in zip(*columns, strict=True)]


class CsvRecording:
    def __init__(self, path, include_gripper):
        self.path = path
        self.rows = 0
        self.stream = path.open("w", encoding="utf-8", newline="")
        self.writer = csv.writer(self.stream)
        try:
            fields = GRIPPER_FIELDS if include_gripper else ()
            self.writer.writerow(("time_s", *ARM_FIELDS, *fields))
        except OSError:
            self.stream.close()
            raise

    def append(self, sample):
        self.writer.writerow(sample.row())
        self.rows += 1
        if self.rows % 50 == 0:
            self.stream.flush()

    def close(self):
        self.stream.close()
