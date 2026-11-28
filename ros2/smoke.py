"""Exercise the running simulation container through the same action as RViz."""

import json
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState


def check(node):
    joints = [f"joint{i}" for i in range(1, 7)]
    current = {}
    subscription = node.create_subscription(
        JointState, "/rebotarm/joint_states",
        lambda msg: current.update(zip(msg.name, msg.position, strict=True)), 10,
    )

    def spin_until(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not predicate():
            raise TimeoutError("timed out waiting for simulation response")

    def exchange(client, goal):
        assert client.wait_for_server(timeout_sec=15.)
        request = client.send_goal_async(goal)
        spin_until(request.done, 10.)
        assert request.result().accepted
        outcome = request.result().get_result_async()
        spin_until(outcome.done, 18.)
        result = outcome.result()
        assert result.status == GoalStatus.STATUS_SUCCEEDED, result
        return result.result

    spin_until(lambda: all(name in current for name in joints), 5.)
    start = [current[name] for name in joints]
    target = [start[0] + (.12 if start[0] < 0 else -.12), *start[1:]]
    goal = MoveGroup.Goal()
    goal.request.group_name = "arm"
    goal.request.num_planning_attempts = 2
    goal.request.allowed_planning_time = 4.
    goal.request.max_velocity_scaling_factor = .2
    goal.request.max_acceleration_scaling_factor = .2
    goal.request.start_state.is_diff = True
    goal.planning_options.plan_only = False
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=q, tolerance_above=.002,
                        tolerance_below=.002, weight=1.)
        for name, q in zip(joints, target, strict=True)
    ])]
    result = exchange(ActionClient(node, MoveGroup, "/move_action"), goal)
    assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_code
    spin_until(lambda: abs(current["joint1"] - target[0]) < .02, 3.)
    arm_end = current["joint1"]

    gripper = GripperCommand.Goal()
    gripper.command.position = .025
    fingers = ("gripper_joint1", "gripper_joint2")
    result = exchange(ActionClient(node, GripperCommand, "/rebotarm/gripper/command"), gripper)
    assert result.reached_goal
    spin_until(lambda: all(abs(current[name] - .025) < .001 for name in fingers), 3.)
    node.destroy_subscription(subscription)
    return dict(joint1_start_rad=start[0], joint1_target_rad=target[0], joint1_measured_rad=arm_end,
                finger_target_m=.025, finger_measured_m=[current[name] for name in fingers])


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("b601_e2e_check")
    try:
        print(json.dumps(check(node), indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()
