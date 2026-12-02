"""ROS 2 bridge: MoveIt FollowJointTrajectory -> real B601-RS over SocketCAN.

Safety gates: requires B601_REAL_CONFIRM=1 (operator confirms base clamped, support
fixture and 48 V E-stop within reach) and all six joints verified in the bring-up config.
Drives stay disabled until the first accepted trajectory; afterwards all six joints hold.
On shutdown every joint is stopped and its drive parameters restored.
"""

import os
from pathlib import Path
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from .axis_jog import JogController
from .can_transport import SocketCanBus
from .hw_config import load_hw_config
from .interface import CONTROL_PERIOD
from .model import JOINTS
from .real_trajectory import RealTrajectoryExecutor

CONFIG = Path(os.environ.get("B601_HW_CONFIG", "/work/configs/b601_rs_bringup.json"))


class RealRobotNode(Node):
    def __init__(self):
        super().__init__("b601_real", namespace="rebotarm")
        if os.environ.get("B601_REAL_CONFIRM") != "1":
            raise PermissionError("Đặt B601_REAL_CONFIRM=1 sau khi xác nhận giá đỡ và E-stop tại chỗ")
        cfg = load_hw_config(CONFIG)
        controller = JogController.HAC_DE if os.environ.get("B601_ROS_CONTROLLER", "hac_de") == "hac_de" \
            else JogController.CSP
        self.bus = SocketCanBus(cfg.interface, read_only=False, timeout=0.05)
        self.exec = RealTrajectoryExecutor(self.bus, cfg, controller)
        self._low = np.array([j.lower_rad for j in cfg.joints], dtype=np.float64)
        self._high = np.array([j.upper_rad for j in cfg.joints], dtype=np.float64)
        self.lock = threading.Lock()
        self.goal = None
        self.done = threading.Event()
        self.result_status = ""
        q = self.exec.read_passive()
        self.get_logger().info(
            f"B601-RS REAL ({cfg.interface}) controller={controller.value} q0={np.round(q, 3).tolist()}"
        )
        group = ReentrantCallbackGroup()
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        ActionServer(self, FollowJointTrajectory, "follow_joint_trajectory", self.execute,
                     goal_callback=self.accept, cancel_callback=lambda _r: CancelResponse.ACCEPT,
                     callback_group=group)
        ActionServer(self, GripperCommand, "gripper/command", self.gripper,
                     goal_callback=lambda _g: GoalResponse.REJECT, callback_group=group)
        self.period_s = CONTROL_PERIOD if controller == JogController.HAC_DE else 0.02
        self.pub_div = 5 if controller == JogController.HAC_DE else 1
        self.ticks = 0
        self.create_timer(self.period_s, self.tick, callback_group=group)
        self.last_passive = 0.0

    def accept(self, goal):
        msg = goal.trajectory
        if len(msg.joint_names) != 6 or set(msg.joint_names) != set(JOINTS) or not msg.points:
            return GoalResponse.REJECT
        with self.lock:
            if self.goal is not None:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        msg = handle.request.trajectory
        order = [msg.joint_names.index(n) for n in JOINTS]
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in msg.points]
        points = np.array([p.positions for p in msg.points])[:, order]
        result = FollowJointTrajectory.Result()
        try:
            with self.lock:
                if not self.exec.holding:
                    self.exec.start_hold()
                    self.get_logger().info("Đã bật và giữ 6 khớp tại góc đo")
                self.exec.begin(times, points)
                self.goal = handle
                self.done.clear()
        except Exception as exc:
            self.get_logger().error(f"Từ chối quỹ đạo: {exc}")
            handle.abort()
            result.error_code = result.INVALID_GOAL
            result.error_string = str(exc)
            return result
        while not self.done.wait(0.05):
            if handle.is_cancel_requested:
                with self.lock:
                    self.exec.cancel()
                    self.goal = None
                handle.canceled()
                return result
        status = self.result_status
        self.get_logger().info(f"[{status}] {self.exec.message}")
        if status == "succeeded":
            handle.succeed()
        else:
            result.error_code = result.GOAL_TOLERANCE_VIOLATED
            result.error_string = self.exec.message
            handle.abort()
        return result

    def gripper(self, handle):
        handle.abort()
        return GripperCommand.Result()

    def tick(self):
        with self.lock:
            try:
                if self.exec.ctrl.held_axes:
                    status = self.exec.step()
                elif time.monotonic() - self.last_passive > 0.1:
                    self.exec.read_passive()
                    self.last_passive = time.monotonic()
                    status = "idle"
                else:
                    status = "idle"
            except Exception as exc:
                self.get_logger().error(f"Lỗi CAN/giữ vị trí: {exc}")
                status = "aborted"
                self.exec.message = str(exc)
            if self.goal is not None and status in ("succeeded", "aborted"):
                self.result_status = status
                self.goal = None
                self.done.set()
            raw_q = self.exec.q
            near_bounds = (raw_q >= self._low - 0.05) & (raw_q <= self._high + 0.05)
            q = np.where(near_bounds, np.clip(raw_q, self._low, self._high), raw_q).tolist()
            self.ticks += 1
            should_pub = (self.ticks % self.pub_div) == 0
        if should_pub:
            self.pub.publish(JointState(
                header=Header(stamp=self.get_clock().now().to_msg(), frame_id="base_link"),
                name=[*JOINTS, "gripper_joint1", "gripper_joint2"], position=[*q, 0.0, 0.0],
            ))

    def shutdown(self):
        with self.lock:
            try:
                self.exec.release()
                self.get_logger().info("Đã STOP và khôi phục tham số 6 khớp")
            finally:
                self.bus.close()


def main():
    rclpy.init()
    node = RealRobotNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
