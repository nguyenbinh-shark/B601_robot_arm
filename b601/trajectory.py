"""Time-parameterized joint and Cartesian references for both controllers."""

import mujoco as mj
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .interface import ACCELERATION, VELOCITY, Reference


def phase(elapsed, duration):
    x = np.clip(elapsed / duration, 0., 1.)
    return (x**3 * (10. + x * (-15. + 6. * x)),
            30. * x**2 * (x - 1.)**2 / duration,
            60. * x * (x - 1.) * (2. * x - 1.) / duration**2)


class JointPath:
    def __init__(self, waypoints, durations):
        self.waypoints = np.asarray(waypoints, dtype=float)
        self.durations = np.asarray(durations, dtype=float)
        if (self.waypoints.shape != (len(self.durations) + 1, 6) or not len(self.durations)
                or not np.isfinite(self.waypoints).all() or not np.isfinite(self.durations).all()
                or np.any(self.durations <= 0)):
            raise ValueError("invalid joint trajectory")
        self.ends = np.cumsum(self.durations)
        self.duration = self.ends[-1]

    def at(self, t):
        segment = min(np.searchsorted(self.ends, t, side="right"), len(self.ends) - 1)
        elapsed = t - (self.ends[segment - 1] if segment else 0.)
        s, ds, dds = phase(elapsed, self.durations[segment])
        start = self.waypoints[segment]
        delta = self.waypoints[segment + 1] - start
        return Reference(t, start + s * delta, ds * delta, dds * delta)


class IKError(ValueError):
    pass


class CartesianLine:
    """Translate the TCP on a line with fixed orientation and locked gripper."""

    def __init__(self, model, q0, offset, duration):
        q0, offset = np.asarray(q0), np.asarray(offset)
        if (q0.shape != (6,) or offset.shape != (3,) or not np.isfinite(q0).all()
                or not np.isfinite(offset).all() or not np.isfinite(duration) or duration <= 0):
            raise IKError("invalid Cartesian line")
        low, high = model.jnt_range.T
        if np.any(q0 < low) or np.any(q0 > high):
            raise IKError("IK seed outside joint ranges")
        self.duration = duration
        self.offset = offset.copy()
        data = mj.MjData(model)
        site = data.site("tcp")

        def pose(q):
            data.qpos[:] = q
            mj.mj_kinematics(model, data)
            return site.xpos.copy(), site.xmat.copy().reshape(3, 3)

        self.origin, orientation = pose(q0)
        nodes = np.linspace(0., 1., 31)
        waypoints = [q0.copy()]
        for s in nodes[1:]:
            target = self.origin + s * self.offset

            def residual(q):
                pos, rot = pose(q)
                angle = Rotation.from_matrix(orientation.T @ rot).as_rotvec()
                return np.concatenate((pos - target, .2 * angle))

            result = least_squares(residual, waypoints[-1], bounds=(low, high),
                                   max_nfev=120, gtol=1e-12, ftol=1e-12, xtol=1e-12)
            if np.linalg.norm(residual(result.x)) > 2e-6 or np.max(np.abs(result.x - waypoints[-1])) > .20:
                raise IKError(f"IK failed at line fraction {s:.3f}")
            waypoints.append(result.x)
        self.spline = make_interp_spline(nodes, waypoints, k=3)
        self.max_position_error = 0.
        self.max_orientation_error = 0.
        for t in np.linspace(0., duration, 201):
            ref = self.at(t)
            pos, rot = pose(ref.q_d)
            angle = Rotation.from_matrix(orientation.T @ rot).magnitude()
            self.max_position_error = max(self.max_position_error,
                                          np.linalg.norm(pos - self.target(t)))
            self.max_orientation_error = max(self.max_orientation_error, angle)
            if (np.any(ref.q_d < low) or np.any(ref.q_d > high) or np.any(np.abs(ref.dq_d) > VELOCITY)
                    or np.any(np.abs(ref.ddq_d) > ACCELERATION)):
                raise IKError("Cartesian line exceeds joint motion limits")
            mj.mj_forward(model, data)
            if data.ncon:
                raise IKError(f"Cartesian line self-contact at t={t:.3f}")
        if self.max_position_error > 1e-4 or self.max_orientation_error > 1e-3:
            raise IKError("Cartesian interpolation tolerance exceeded")

    def target(self, t):
        return self.origin + phase(t, self.duration)[0] * self.offset

    def at(self, t):
        s, ds, dds = phase(t, self.duration)
        return Reference(t, self.spline(s), self.spline(s, 1) * ds,
                         self.spline(s, 2) * ds**2 + self.spline(s, 1) * dds)
