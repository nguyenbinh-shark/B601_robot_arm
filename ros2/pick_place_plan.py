"""Plan two arm segments with MoveIt and real planning-scene collision objects."""

import json
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningScene, PlanningSceneComponents, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

NAMES = [f"joint{i}" for i in range(1, 7)]
TIP = "gripper_tcp"
BLUE = "blue_block_geom"


def state(q, jaw):
    return RobotState(joint_state=JointState(name=[*NAMES, "gripper_joint1", "gripper_joint2"],
                                             position=[*q, jaw, jaw]), is_diff=True)


def collision(spec, frame="base_link"):
    primitive = SolidPrimitive(type=SolidPrimitive.CYLINDER if spec["cylinder"] else SolidPrimitive.BOX,
                               dimensions=spec["dimensions"])
    origin = Pose()
    origin.position.x, origin.position.y, origin.position.z = spec["xyz"]
    pose = Pose()
    pose.orientation.w = 1.
    origin.orientation.x, origin.orientation.y, origin.orientation.z, origin.orientation.w = spec.get(
        "orientation", (0., 0., 0., 1.))
    return CollisionObject(header=Header(frame_id=frame), id=spec["id"], pose=pose,
                           primitives=[primitive], primitive_poses=[origin], operation=CollisionObject.ADD)


class Planner:
    def __init__(self, node):
        self.node = node
        self.apply = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.valid = node.create_client(GetStateValidity, "/check_state_validity")
        self.fk = node.create_client(GetPositionFK, "/compute_fk")
        self.move = ActionClient(node, MoveGroup, "/move_action")

    def wait(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=24.)
        if not future.done():
            raise TimeoutError("MoveIt did not reply")
        return future.result()

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10.):
            raise TimeoutError("MoveIt service not available")
        return self.wait(client.call_async(request))

    def update(self, objects=(), attach=()):
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = objects
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = attach
        if not self.call(self.apply, ApplyPlanningScene.Request(scene=scene)).success:
            raise ValueError("MoveIt rejected planning scene")

    def get_scene(self):
        selection = PlanningSceneComponents()
        selection.components = (selection.WORLD_OBJECT_NAMES | selection.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.call(self.get, GetPlanningScene.Request(components=selection)).scene
        return dict(world=sorted(obj.id for obj in scene.world.collision_objects),
                    attached=sorted(obj.object.id for obj in scene.robot_state.attached_collision_objects))

    def validity(self, q, jaw, attach=()):
        robot = state(q, jaw)
        robot.attached_collision_objects = attach
        result = self.call(self.valid, GetStateValidity.Request(robot_state=robot, group_name="arm"))
        records = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in result.contacts})
        return dict(valid=result.valid, contacts=records)

    def tip_pose(self, q, jaw):
        result = self.call(self.fk, GetPositionFK.Request(header=Header(frame_id="base_link"),
                          fk_link_names=[TIP], robot_state=state(q, jaw)))
        if result.error_code.val != MoveItErrorCodes.SUCCESS or len(result.pose_stamped) != 1:
            raise ValueError("MoveIt TCP FK failed")
        pose = result.pose_stamped[0].pose
        p, r = pose.position, pose.orientation
        return [p.x, p.y, p.z], [r.x, r.y, r.z, r.w]

    def route(self, a, b, jaw, attachment=()):
        if not self.move.wait_for_server(timeout_sec=12.):
            raise TimeoutError("MoveIt planning action is unavailable")
        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.start_state = state(a, jaw)
        goal.request.start_state.attached_collision_objects = attachment
        goal.request.num_planning_attempts = 4
        goal.request.allowed_planning_time = 5.
        goal.request.max_velocity_scaling_factor = .30
        goal.request.max_acceleration_scaling_factor = .35
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=position, tolerance_above=.0003,
                            tolerance_below=.0003, weight=1.)
            for joint, position in zip(NAMES, b, strict=True)])]
        goal.planning_options.plan_only = True
        handle = self.wait(self.move.send_goal_async(goal))
        if not handle.accepted:
            raise ValueError("MoveIt rejected the plan-only action")
        result = self.wait(handle.get_result_async()).result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise ValueError(f"MoveIt plan error {result.error_code.val}")
        route = result.planned_trajectory.joint_trajectory
        order = [route.joint_names.index(name) for name in NAMES]
        positions = [[point.positions[i] for i in order] for point in route.points]
        times = [p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in route.points]
        if len(positions) < 2 or max(abs(x - y) for x, y in zip(positions[-1], b)) > .001:
            raise ValueError("MoveIt returned a partial plan")
        # Anchor exactly to the verified phase endpoints inside the planner goal tolerance.
        positions[0], positions[-1] = a, b
        return dict(success=True, positions=positions, time=times, planning_time_s=result.planning_time)


def execute(node, request):
    planner = Planner(node)
    specs = request["objects"]
    start, pick, place, jaw = request["start"], request["pick"], request["place"], request["open_m"]
    removal = CollisionObject(header=Header(frame_id="base_link"), id=BLUE, operation=CollisionObject.REMOVE)
    if BLUE in planner.get_scene()["attached"]:
        planner.update(attach=[AttachedCollisionObject(link_name=TIP, object=removal)])
    planner.update(objects=[collision(spec) for spec in specs])
    approach_scene = planner.get_scene()
    if {spec["id"] for spec in specs} - set(approach_scene["world"]):
        raise ValueError("missing tabletop collision objects")
    initial = planner.validity(start, jaw)
    position, _ = planner.tip_pose(start, jaw)
    probe = dict(id="validation_box", cylinder=False, xyz=position, dimensions=[.20] * 3)
    planner.update(objects=[collision(probe)])
    blocked = planner.validity(start, jaw)
    planner.update(objects=[CollisionObject(header=Header(frame_id="base_link"), id="validation_box",
                                              operation=CollisionObject.REMOVE)])
    if not initial["valid"] or blocked["valid"] or not any("validation_box" in pair for pair in blocked["contacts"]):
        raise ValueError(f"planning scene validity check failed: {initial}, {blocked}")
    approach = planner.route(start, pick[0], jaw)
    blue = next(spec for spec in specs if spec["id"] == BLUE)
    fk, orientation = planner.tip_pose(pick[-1], .016)
    q = np.asarray(orientation)
    xyz = q[:3]
    delta = np.asarray(blue["xyz"]) - fk
    local = delta - 2. * q[3] * np.cross(xyz, delta) + 2. * np.cross(xyz, np.cross(xyz, delta))
    pose = dict(blue, xyz=local.tolist(), orientation=[*(-xyz).tolist(), float(q[3])])
    attached = AttachedCollisionObject(link_name=TIP, object=collision(pose, TIP),
                                      touch_links=[TIP, "gripper_end", "gripper_left", "gripper_right"])
    planner.update(attach=[attached])
    carrying_scene = planner.get_scene()
    if BLUE not in carrying_scene["attached"] or BLUE in carrying_scene["world"]:
        raise ValueError(f"MoveIt did not attach the block: {carrying_scene}")
    carry = planner.route(pick[0], place[0], .016, [attached])
    return dict(request=request, collision_scene_checked=True, scene_approach=approach_scene,
                scene_carry=carrying_scene, start_validity=initial, blocked_validity=blocked,
                grasp_tcp_moveit_xyz=fk, routes=dict(approach=approach, carry=carry))


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("b601_pick_place_study")
    try:
        result = execute(node, json.loads(Path(sys.argv[1]).read_text()))
        print(json.dumps(result, indent=2, allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()
