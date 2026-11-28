"""Frozen tuning, selection and held-out MuJoCo scenarios."""

from dataclasses import dataclass

import numpy as np

from .model import HOME
from .trajectory import CartesianLine, JointPath


@dataclass(frozen=True)
class Scenario:
    name: str
    kind: str
    delta: tuple
    seconds: float
    seed: int
    start: tuple = (0., 0., 0., 0., 0., 0.)
    payload_kg: float = 0.
    noise_rad: float = 0.
    noise_rad_s: float = 0.
    delay_ms: int = 0
    pulse_nm: tuple = (0., 0., 0., 0., 0., 0.)
    severe: bool = False

    def trajectory(self, model):
        q0 = HOME + self.start
        delta = np.asarray(self.delta)
        if self.kind == "cartesian":
            return CartesianLine(model, q0, delta, self.seconds)
        if self.kind == "segments":
            return JointPath([q0, q0 + delta, q0 - .45 * delta, q0],
                             np.array([.34, .38, .28]) * self.seconds)
        return JointPath([q0, q0 + delta], [self.seconds])


TUNE = (
    Scenario("tune_segments", "segments", (.24, .17, .16, -.19, .21, -.16), 3., 60101),
    Scenario("tune_cartesian", "cartesian", (.035, .025, .025), 1.4, 60102,
             payload_kg=.35, noise_rad=.0007, noise_rad_s=.012),
    Scenario("tune_step", "step", (-.21, -.14, -.11, .18, -.19, .17), .42, 60103,
             delay_ms=12, pulse_nm=(0., -1.8, 1.6, 0., .35, 0.)),
)
SELECT = (
    Scenario("select_segments", "segments", (-.22, -.17, -.15, .25, .18, -.2), 2.8, 60201,
             start=(.13, .12, -.1, .09, -.06, .13)),
    Scenario("select_cartesian", "cartesian", (-.04, .02, .020), 1.35, 60202, payload_kg=.55,
             start=(0., -.12, .12, -.05, 0., 0.), delay_ms=8),
    Scenario("select_step", "step", (.26, .13, .15, -.2, .18, .21), .45, 60203,
             noise_rad=.001, noise_rad_s=.022, delay_ms=12),
)
PILOT = (
    Scenario("joint_segments", "segments", (.27, .22, .20, -.27, .24, .26), 2.9, 60301,
             start=(-.11, .1, -.1, .04, .05, -.16)),
    Scenario("cartesian_line", "cartesian", (0., .05, -.035), 1.4, 60302),
    Scenario("smooth_step", "step", (-.26, -.19, -.17, .23, -.29, -.3), .46, 60303),
    Scenario("measurement_noise", "segments", (-.24, -.15, -.18, .25, -.16, -.18), 2.9,
             60304, noise_rad=.0013, noise_rad_s=.028),
    Scenario("payload_0p8kg", "cartesian", (.042, -.022, .016), 1.5, 60305, payload_kg=.8,
             start=(.1, .13, -.07, .03, -.07, .1)),
    Scenario("delay_24ms", "step", (.25, .15, .14, -.21, .26, .24), .44, 60306, delay_ms=24),
    Scenario("torque_pulse", "segments", (.23, .2, .18, .23, -.23, -.19), 2.9, 60307,
             pulse_nm=(0., -2.5, 2., 0., .4, 0.)),
    Scenario("combined", "cartesian", (-.032, -.033, .031), 1.35, 60308, payload_kg=.65,
             noise_rad=.001, noise_rad_s=.022, delay_ms=16, pulse_nm=(0., 1.6, -1.8, 0., -.4, 0.)),
    Scenario("overload_6kg", "cartesian", (.03, .04, .02), 1.45, 60309,
             payload_kg=6., delay_ms=24, severe=True),
)

TEST = (
    Scenario("joint_segments", "segments", (.23, .19, .21, -.26, .19, .23), 2.75, 60401,
             start=(-.15, .07, -.09, .08, .01, -.13)),
    Scenario("cartesian_line", "cartesian", (.015, -.046, .023), 1.37, 60402),
    Scenario("smooth_step", "step", (-.24, -.12, -.16, .18, -.20, -.25), .48, 60403,
             start=(.06, .10, -.08, .0, .02, .03)),
    Scenario("measurement_noise", "segments", (-.25, -.17, -.16, .23, -.19, -.17), 2.74,
             60404, noise_rad=.0015, noise_rad_s=.030),
    Scenario("payload_0p8kg", "cartesian", (.038, -.032, .019), 1.53, 60405, payload_kg=.8,
             start=(.15, .16, -.09, .0, -.03, .13)),
    Scenario("delay_24ms", "step", (.24, .16, .11, -.24, .24, .19), .47, 60406, delay_ms=24),
    Scenario("torque_pulse", "segments", (.25, .18, .15, .21, -.21, -.21), 2.81, 60407,
             pulse_nm=(.3, -2.7, 1.9, .1, .45, 0.)),
    Scenario("combined", "cartesian", (-.033, -.035, .034), 1.46, 60408, payload_kg=.7,
             noise_rad=.0012, noise_rad_s=.021, delay_ms=16, pulse_nm=(0., 1.7, -1.9, 0., -.35, 0.)),
    Scenario("overload_6kg", "cartesian", (.023, .047, .018), 1.52, 60409,
             payload_kg=6., delay_ms=20, severe=True),
)
