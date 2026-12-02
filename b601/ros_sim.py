"""Execute MoveIt joint trajectories on the B601-RS MuJoCo plant."""

import json
import os
from pathlib import Path

import mujoco as mj
import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from .grasp_sim import GraspSimulation
from .hermite import CubicHermiteSpline
from .interface import CONTROL_PERIOD, VELOCITY
from .model import JOINTS
from .ros_cameras import SceneCameras
from .ros_scene import SceneMarkers
from .sim_link import INITIAL_STATE, SimLink
from .telemetry import SAMPLE_STEPS


class SimulationNode(Node):
    def __init__(self):
        super().__init__("b601_mujoco", namespace="rebotarm")
        ctrl_mode = os.environ.get("B601_ROS_CONTROLLER", "hac_de")
        if ctrl_mode not in ("position", "hac_de"):
            ctrl_mode = "hac_de"
        self.sim = GraspSimulation(controller_mode=ctrl_mode)
        self.get_logger().info(f"B601-RS MoveIt controller: {self.sim.controller_mode}")
        low, high = self.sim.limits[:6].T
        # Keep manual setpoints just inside the bounds used by MoveIt.
        self.manual_low, self.manual_high = low + .002, high - .002
        self.link = None
        self.running = True
        self.scene_epoch = 0
        self.sample_phase = 0
        if directory := os.environ.get("B601_SIM_SESSION"):
            path = Path(directory)
            initial = json.loads((path / INITIAL_STATE).read_text())
            self.sim.restore(initial)
            self.sample_phase = initial.get("sample_phase", 0)
            self.align_start()
            self.link = SimLink.connect(path)
        else:
            self.reset_plant()
        self.arm_busy = False
        self.gripper_busy = False
        self.arm = None
        self.gripper = None
        self._arm_peak_err = 0.0
        self._arm_peak_tau = 0.0
        self.ticks = 0
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.scene_markers = SceneMarkers(self, self.sim) if self.link is not None else None
        self.cameras = SceneCameras(self, self.sim) if self.link is not None else None
        self.arm_server = ActionServer(
            self, FollowJointTrajectory, "follow_joint_trajectory", self.execute_arm,
            goal_callback=self.accept_arm, cancel_callback=self.accept_cancel,
        )
        self.gripper_server = ActionServer(
            self, GripperCommand, "gripper/command", self.execute_gripper,
            goal_callback=self.accept_gripper, cancel_callback=self.accept_cancel,
        )
        self.create_timer(CONTROL_PERIOD, self.step)
        if self.link is not None:
            self.send_state()

    def reset_plant(self):
        home = self.sim.model.qpos0[self.sim.positions[:6]]
        self.sim.reset(np.clip(home, self.manual_low, self.manual_high))

    def align_start(self):
        p, v = self.sim.positions[:6], self.sim.velocities[:6]
        positions = self.sim.data.qpos[p]
        clipped = np.clip(positions, self.manual_low, self.manual_high)
        self.sim.data.qpos[p] = clipped
        self.sim.data.qvel[np.asarray(v)[positions != clipped]] = 0.
        self.sim.target[:6] = np.clip(self.sim.target[:6], self.manual_low, self.manual_high)
        self.sim.reference = np.clip(self.sim.reference, self.manual_low, self.manual_high)
        mj.mj_forward(self.sim.model, self.sim.data)

    def send_state(self, sample=False):
        self.link.send(dict(type="state", epoch=self.scene_epoch, running=self.running,
                            busy=self.arm_busy or self.gripper_busy, snapshot=self.sim.snapshot(),
                            sample=sample, sample_phase=self.sample_phase))

    def desktop_commands(self):
        for message in self.link.receive():
            action = message["type"]
            if self.arm_busy or self.gripper_busy:
                self.link.send(dict(type="error", text="MoveIt đang thực thi · chờ quỹ đạo kết thúc"))
                continue
            if action == "target":
                target = np.asarray(message["values"], dtype=float)
                if target.shape != (7,) or not np.isfinite(target).all():
                    self.link.send(dict(type="error", text="Điểm đặt khớp hoặc kẹp không hợp lệ"))
                    continue
                self.sim.target[:6] = np.clip(target[:6], self.manual_low, self.manual_high)
                self.sim.target[6] = np.clip(target[6], *self.sim.limits[6])
                self.running = True
            elif action == "running":
                self.running = message["value"] is True
            elif action == "reset":
                self.reset_plant()
                self.running = False
                self.scene_epoch += 1
                self.sample_phase = 0
                self.send_state(sample=True)
        if self.link.eof:
            raise ConnectionError("desktop disconnected from simulation")
        self.link.flush()

    @staticmethod
    def accept_cancel(_request):
        return CancelResponse.ACCEPT

    def trajectory(self, goal):
        msg = goal.trajectory
        if len(msg.joint_names) != 6 or set(msg.joint_names) != set(JOINTS) or not msg.points:
            raise ValueError("expected a nonempty trajectory for all six arm joints")
        order = [msg.joint_names.index(name) for name in JOINTS]
        times = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in msg.points])
        if times[0] < 0 or (np.diff(times) <= 0).any():
            raise ValueError("trajectory times must increase")
        points = np.array([p.positions for p in msg.points])
        if points.shape != (len(times), 6) or not np.isfinite(points).all():
            raise ValueError("trajectory positions must be finite joint vectors")
        points = points[:, order]
        low, high = self.sim.limits[:6].T
        if np.any(points < low - 1e-8) or np.any(points > high + 1e-8):
            raise ValueError("trajectory outside the model's joint limits")
        q = self.sim.data.qpos[self.sim.positions[:6]]
        if times[0] > 0:
            times = np.r_[0., times]
            points = np.vstack((np.clip(q, low, high), points))
        elif np.max(np.abs(q - points[0])) > .05:
            raise ValueError("trajectory start differs from measured position")
        points = np.clip(points, low, high)
        speeds = np.diff(points, axis=0) / np.diff(times)[:, None]
        if np.any(np.abs(speeds) > VELOCITY + 1e-8):
            raise ValueError("trajectory exceeds simulation velocity limits")
        return times, points, speeds

    def accept_arm(self, goal):
        if self.arm_busy:
            return GoalResponse.REJECT
        try:
            self.trajectory(goal)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return GoalResponse.REJECT
        self.arm_busy = True
        return GoalResponse.ACCEPT

    async def execute_arm(self, goal):
        try:
            times, points, speeds = self.trajectory(goal.request)
        except ValueError as error:
            goal.abort()
            self.arm_busy = False
            return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.INVALID_GOAL,
                                                error_string=str(error))
        future = Future(executor=self.executor)
        spline = None
        if len(times) >= 2:
            slopes = np.gradient(points, times, axis=0)
            slopes[0] = 0.0
            slopes[-1] = 0.0
            spline = CubicHermiteSpline(times, points, slopes)
        self.arm = goal, future, self.sim.data.time, times, points, speeds, spline
        self._arm_peak_err = 0.0
        self._arm_peak_tau = 0.0
        self.running = True
        return await future

    def accept_gripper(self, goal):
        low, high = self.sim.limits[6]
        if self.gripper_busy or not low <= goal.command.position <= high:
            return GoalResponse.REJECT
        self.gripper_busy = True
        return GoalResponse.ACCEPT

    async def execute_gripper(self, goal):
        future = Future(executor=self.executor)
        self.sim.target[6] = goal.request.command.position
        self.gripper = goal, future, self.sim.data.time
        self.running = True
        return await future

    def arm_velocity(self):
        if self.arm is None:
            return None, None
        _, _, start, times, points, speeds, spline = self.arm
        elapsed = self.sim.data.time - start
        if elapsed >= times[-1]:
            self.sim.target[:6] = points[-1]
            return np.zeros(6), np.zeros(6)
        if spline is not None:
            self.sim.target[:6] = spline(elapsed)
            return spline(elapsed, 1), spline(elapsed, 2)
        segment = max(0, np.searchsorted(times, elapsed, side="right") - 1)
        self.sim.target[:6] = points[segment] + (elapsed - times[segment]) * speeds[segment]
        return speeds[segment], np.zeros(6)

    def step(self):
        if self.link is not None:
            self.desktop_commands()
        sample = False
        if self.running:
            vel, acc = self.arm_velocity()
            self.sim.step(vel, acc)
            if self.arm is not None:
                q_cur = self.sim.data.qpos[self.sim.positions[:6]]
                self._arm_peak_err = max(self._arm_peak_err, float(np.max(np.abs(self.sim.reference - q_cur))))
                self._arm_peak_tau = max(self._arm_peak_tau, float(np.max(np.abs(self.sim.torque))))
            self.sample_phase = (self.sample_phase + 1) % SAMPLE_STEPS
            sample = self.sample_phase == 0
        if self.arm is not None:
            self.finish_arm()
        if self.gripper is not None:
            self.finish_gripper()
        self.ticks += 1
        if sample or (not self.running and self.ticks % SAMPLE_STEPS == 0):
            velocities = self.sim.velocities[:6] + self.sim.velocities[7:]
            header = Header(stamp=self.get_clock().now().to_msg(), frame_id="base_link")
            self.publisher.publish(JointState(
                header=header,
                name=[*JOINTS, "gripper_joint1", "gripper_joint2"],
                position=self.sim.data.qpos[self.sim.positions[:6] + self.sim.positions[7:]].tolist(),
                velocity=self.sim.data.qvel[velocities].tolist(),
            ))
            if self.link is not None:
                self.send_state(sample=sample)
        if self.scene_markers is not None and self.ticks % (SAMPLE_STEPS * 5) == 0:
            self.scene_markers.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id="base_link"))

    def finish_arm(self):
        goal, future, start, times, points, _, _ = self.arm
        elapsed = self.sim.data.time - start
        q = self.sim.data.qpos[self.sim.positions[:6]]
        error = float(np.max(np.abs(q - points[-1])))
        result = FollowJointTrajectory.Result()
        if goal.is_cancel_requested:
            self.sim.target[:6] = self.sim.reference = np.clip(q, *self.sim.limits[:6].T)
            goal.canceled()
        elif elapsed >= times[-1] and error <= .02:
            self.get_logger().info(
                f"MoveIt [{self.sim.controller_mode}] done: final_err={error:.4f} rad, "
                f"peak_track_err={self._arm_peak_err:.4f} rad, peak_tau={self._arm_peak_tau:.2f} Nm"
            )
            goal.succeed()
        elif elapsed > times[-1] + 1.:
            result.error_code = result.GOAL_TOLERANCE_VIOLATED
            result.error_string = f"final joint error {error:.3f} rad"
            goal.abort()
        else:
            return
        self.arm = None
        self.arm_busy = False
        self._arm_peak_err = 0.0
        self._arm_peak_tau = 0.0
        future.set_result(result)

    def finish_gripper(self):
        goal, future, start = self.gripper
        position = float(self.sim.data.qpos[self.sim.positions[6]])
        effort = float(self.sim.data.ctrl[self.sim.motors[6]])
        reached = abs(position - float(self.sim.target[6])) < .001
        stalled = self.sim.data.time > start + 1.5 and not reached
        if goal.is_cancel_requested:
            self.sim.target[6] = np.clip(position, *self.sim.limits[6])
            goal.canceled()
        elif reached:
            goal.succeed()
        elif stalled:
            goal.abort()
        else:
            return
        self.gripper = None
        self.gripper_busy = False
        future.set_result(GripperCommand.Result(position=position, effort=effort,
                                                stalled=stalled, reached_goal=reached))


def main():
    rclpy.init()
    node = SimulationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ConnectionError as error:
        node.get_logger().warning(str(error))
    finally:
        if node.cameras is not None:
            node.cameras.close()
        if node.link is not None:
            node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
