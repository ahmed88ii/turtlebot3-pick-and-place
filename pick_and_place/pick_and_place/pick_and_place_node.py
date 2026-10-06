#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from control_msgs.action import GripperCommand
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Pose, Twist
from linkattacher_msgs.srv import AttachLink, DetachLink

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath

from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener


FALLBACK_BASE_WORLD_X = -2.000
FALLBACK_BASE_WORLD_Y = -0.500
FALLBACK_BASE_WORLD_YAW = 0.0


ARM_BASE_JOINT_NAME = "joint1"


ARM_BASE_YAW = {
    "middle_15cm": 0.0,
    "right_20cm": -math.pi / 2.0,
    "left_30cm": math.pi / 2.0,
}

TABLE_PITCH = {
    "middle_15cm": math.radians(0.0),
    "right_20cm": math.radians(0.0),
    "left_30cm": math.pi / 2.0,
}


BOX_SIZE_X = 0.04
BOX_SIZE_Y = 0.04
BOX_SIZE_Z = 0.04
BOX_HALF_Z = BOX_SIZE_Z / 2.0


MAX_Z = 0.38

HIGH_CENTER_X = 0.08
HIGH_CENTER_Y = 0.00
HIGH_CENTER_Z = 0.36

TARGET_HIGH_Z = 0.36

SAFE_ABOVE_OFFSET = 0.10

PICK_Z_OFFSET = 0.010

# Final setting: release/drop 1.5 cm above table surface.
PLACE_Z_OFFSET = 0.015


TABLE_COLLISION_XY_PADDING = 0.025
TABLE_COLLISION_Z_PADDING = 0.00


GRIPPER_OPEN = 0.019
GRIPPER_SOFT_CLOSED = 0.001


WORLD_TABLES = {
    "middle_15cm": {
        "gazebo_model": "table_middle_15cm",
        "world_x": -1.760,
        "world_y": -0.500,
        "world_z_center": 0.075,
        "size_x": 0.20,
        "size_y": 0.16,
        "size_z": 0.15,
    },
    "right_20cm": {
        "gazebo_model": "table_right_20cm",
        "world_x": -2.100,
        "world_y": -0.790,
        "world_z_center": 0.100,
        "size_x": 0.18,
        "size_y": 0.16,
        "size_z": 0.20,
    },
    "left_30cm": {
        "gazebo_model": "table_left_30cm",
        "world_x": -2.100,
        "world_y": -0.230,
        "world_z_center": 0.150,
        "size_x": 0.18,
        "size_y": 0.16,
        "size_z": 0.30,
    },
}


BOX_WORLD_TARGETS = {
    "middle_15cm": {
        "world_x": -1.825,
        "world_y": -0.500,
    },
    "right_20cm": {
        "world_x": -2.040,
        "world_y": -0.740,
    },
    "left_30cm": {
        "world_x": -2.045,
        "world_y": -0.292,
    },
}


ROBOT_MODEL = "turtlebot3_manipulation_system"
ROBOT_GRIPPER_LINK = "link5"

BOX_MODEL = "pick_box"
BOX_LINK = "link"


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_rpy(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    pose = Pose()
    pose.orientation.w = cr * cp * cy + sr * sp * sy
    pose.orientation.x = sr * cp * cy - cr * sp * sy
    pose.orientation.y = cr * sp * cy + sr * cp * sy
    pose.orientation.z = cr * cp * sy - sr * sp * cy
    return pose.orientation


def make_pose(x, y, z):
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation.w = 1.0
    return pose


def table_height(table_name):
    return WORLD_TABLES[table_name]["size_z"]


def box_center_z(table_name):
    return table_height(table_name) + BOX_HALF_Z


def grasp_z(table_name):
    return min(box_center_z(table_name) + PICK_Z_OFFSET, MAX_Z)


def place_z(table_name):
    # Default release/drop: 1.5 cm above table.
    # Middle final placing needs slightly higher release: 1.7 cm.
    if table_name == "middle_15cm":
        return min(box_center_z(table_name) + 0.017, MAX_Z)
    return min(box_center_z(table_name) + PLACE_Z_OFFSET, MAX_Z)


def safe_z(table_name):
    return min(box_center_z(table_name) + SAFE_ABOVE_OFFSET, MAX_Z)


def target_high_z(table_name):
    if table_name == "left_30cm":
        return MAX_Z
    return min(TARGET_HIGH_Z, MAX_Z)


class PickAndPlace(Node):
    def __init__(self):
        super().__init__("pick_and_place")

        self.robot_world_x = FALLBACK_BASE_WORLD_X
        self.robot_world_y = FALLBACK_BASE_WORLD_Y
        self.robot_world_yaw = FALLBACK_BASE_WORLD_YAW

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_trajectory_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
        )
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/gripper_controller/gripper_cmd",
        )

        self.attach_client = self.create_client(AttachLink, "/ATTACHLINK")
        self.detach_client = self.create_client(DetachLink, "/DETACHLINK")
        self.apply_planning_scene_client = self.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene",
        )
        self.cartesian_path_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )
        self.get_entity_state_client = self.create_client(
            GetEntityState,
            "/gazebo/get_entity_state",
        )

        # Keep TurtleBot wheels stopped.
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.zero_cmd_timer = self.create_timer(0.10, self.publish_zero_cmd_vel)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info("Waiting for MoveGroup action server /move_action...")
        self.move_group_client.wait_for_server()

        self.get_logger().info("Waiting for ExecuteTrajectory action server /execute_trajectory...")
        self.execute_trajectory_client.wait_for_server()

        self.get_logger().info("Waiting for gripper action server /gripper_controller/gripper_cmd...")
        self.gripper_client.wait_for_server()

        self.get_logger().info("Waiting for Gazebo attach service /ATTACHLINK...")
        self.attach_client.wait_for_service()

        self.get_logger().info("Waiting for Gazebo detach service /DETACHLINK...")
        self.detach_client.wait_for_service()

        self.get_logger().info("Waiting for MoveIt planning scene service /apply_planning_scene...")
        self.apply_planning_scene_client.wait_for_service()

        self.get_logger().info("Waiting for MoveIt Cartesian path service /compute_cartesian_path...")
        self.cartesian_path_client.wait_for_service()

        self.get_logger().info("Waiting for Gazebo get entity state service /gazebo/get_entity_state...")
        if not self.get_entity_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("Could not find /gazebo/get_entity_state. Using fallback robot pose.")

        self.get_logger().info("All systems ready.")

    def publish_zero_cmd_vel(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        self.cmd_vel_pub.publish(msg)

    def get_table_orientation(self, table_name):
        yaw = ARM_BASE_YAW[table_name]
        pitch = TABLE_PITCH[table_name]

        self.get_logger().info(
            f"Orientation for {table_name}: "
            f"pitch={math.degrees(pitch):.1f} deg, "
            f"joint1/yaw={math.degrees(yaw):.1f} deg"
        )

        return quaternion_from_rpy(0.0, pitch, yaw)

    def get_current_ee_orientation(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "base_footprint",
                "end_effector_link",
                Time(),
                timeout=Duration(seconds=1.0),
            )
            return transform.transform.rotation
        except Exception as e:
            self.get_logger().warn(f"Could not read current EE orientation from TF: {e}")
            return self.get_table_orientation("middle_15cm")

    def update_robot_pose_from_gazebo(self):
        if not self.get_entity_state_client.service_is_ready():
            self.get_logger().warn("Gazebo entity state service not ready. Using fallback robot pose.")
            return False

        request = GetEntityState.Request()
        request.name = ROBOT_MODEL
        request.reference_frame = "world"

        future = self.get_entity_state_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:
            self.get_logger().warn("No response from Gazebo. Using fallback pose.")
            return False

        if not response.success:
            self.get_logger().warn(f"Gazebo could not find model '{ROBOT_MODEL}'. Using fallback pose.")
            return False

        pose = response.state.pose

        self.robot_world_x = pose.position.x
        self.robot_world_y = pose.position.y
        self.robot_world_yaw = yaw_from_quaternion(pose.orientation)

        self.get_logger().info(
            "Robot pose from Gazebo world: "
            f"x={self.robot_world_x:.3f}, "
            f"y={self.robot_world_y:.3f}, "
            f"yaw={self.robot_world_yaw:.3f}"
        )

        return True

    def world_to_base(self, world_x, world_y):
        dx = world_x - self.robot_world_x
        dy = world_y - self.robot_world_y

        c = math.cos(self.robot_world_yaw)
        s = math.sin(self.robot_world_yaw)

        x_base = c * dx + s * dy
        y_base = -s * dx + c * dy

        return x_base, y_base

    def table_center_base_xy(self, table_name):
        table = WORLD_TABLES[table_name]
        return self.world_to_base(table["world_x"], table["world_y"])

    def target_xy_for_table(self, table_name):
        target = BOX_WORLD_TARGETS[table_name]
        return self.world_to_base(target["world_x"], target["world_y"])

    def apply_planning_scene(self, collision_objects, label):
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.world.collision_objects.extend(collision_objects)

        request = ApplyPlanningScene.Request()
        request.scene = planning_scene

        future = self.apply_planning_scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:
            self.get_logger().error(f"No response from /apply_planning_scene while {label}")
            return False

        if not response.success:
            self.get_logger().error(f"MoveIt rejected planning scene update while {label}")
            return False

        return True

    def make_table_collision_object(self, table_name):
        table = WORLD_TABLES[table_name]

        collision_object = CollisionObject()
        collision_object.header.frame_id = "base_footprint"
        collision_object.id = table["gazebo_model"]
        collision_object.operation = CollisionObject.ADD

        x_base, y_base = self.table_center_base_xy(table_name)

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [
            float(table["size_x"] + TABLE_COLLISION_XY_PADDING),
            float(table["size_y"] + TABLE_COLLISION_XY_PADDING),
            float(table["size_z"] + TABLE_COLLISION_Z_PADDING),
        ]

        pose = make_pose(
            x=x_base,
            y=y_base,
            z=(table["size_z"] + TABLE_COLLISION_Z_PADDING) / 2.0,
        )

        collision_object.primitives.append(primitive)
        collision_object.primitive_poses.append(pose)

        return collision_object

    def add_collision_tables(self):
        self.get_logger().info("Updating robot pose from Gazebo...")
        self.update_robot_pose_from_gazebo()

        self.get_logger().info("Adding table collision objects to MoveIt...")

        objects = []

        for table_name in WORLD_TABLES:
            obj = self.make_table_collision_object(table_name)
            objects.append(obj)

            pose = obj.primitive_poses[0]
            dims = obj.primitives[0].dimensions

            self.get_logger().info(
                f"Table collision {obj.id}: "
                f"xyz=({pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}), "
                f"size=({dims[0]:.3f}, {dims[1]:.3f}, {dims[2]:.3f})"
            )

        if not self.apply_planning_scene(objects, "adding table collision objects"):
            return False

        time.sleep(0.8)
        self.get_logger().info("Tables are now known to MoveIt as collision objects.")
        return True

    def remove_box_collision(self, label="remove-box-collision"):
        collision_object = CollisionObject()
        collision_object.header.frame_id = "base_footprint"
        collision_object.id = "pick_box_collision"
        collision_object.operation = CollisionObject.REMOVE

        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.world.collision_objects.append(collision_object)

        request = ApplyPlanningScene.Request()
        request.scene = planning_scene

        future = self.apply_planning_scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is not None and response.success:
            self.get_logger().info(f"[{label}] Removed box collision from MoveIt")
        else:
            self.get_logger().warn(f"[{label}] Could not remove box collision or it did not exist")

        time.sleep(0.2)
        return True

    def add_box_collision_at_table(self, table_name):
        # This uses BOX_WORLD_TARGETS, so the collision follows the real placed box target.
        # For left_30cm, this is now x=-2.045, y=-0.275.
        x, y = self.target_xy_for_table(table_name)
        z = box_center_z(table_name)

        collision_object = CollisionObject()
        collision_object.header.frame_id = "base_footprint"
        collision_object.id = "pick_box_collision"
        collision_object.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [
            float(BOX_SIZE_X),
            float(BOX_SIZE_Y),
            float(BOX_SIZE_Z),
        ]

        pose = make_pose(x, y, z)

        collision_object.primitives.append(primitive)
        collision_object.primitive_poses.append(pose)

        self.get_logger().info(
            f"Adding box collision at {table_name}: "
            f"x={x:.3f}, y={y:.3f}, z={z:.3f}, "
            f"size=({BOX_SIZE_X:.3f}, {BOX_SIZE_Y:.3f}, {BOX_SIZE_Z:.3f})"
        )

        return self.apply_planning_scene(
            [collision_object],
            f"adding box collision at {table_name}",
        )

    def move_gripper(self, position, effort=10.0):
        action = "OPEN" if position >= 0.018 else "CLOSE/PARTIAL"

        self.get_logger().info(f"Gripper {action}: position={position:.3f}, effort={effort:.1f}")

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(effort)

        future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None:
            self.get_logger().error("Gripper goal failed: no goal handle")
            return False

        if not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        self.get_logger().info("Gripper command complete")
        return True

    def close_gripper_soft(self):
        self.get_logger().info("Soft closing gripper...")

        if not self.move_gripper(0.012, effort=1.0):
            return False
        time.sleep(0.5)

        if not self.move_gripper(0.006, effort=2.0):
            return False
        time.sleep(0.5)

        if not self.move_gripper(GRIPPER_SOFT_CLOSED, effort=3.0):
            return False
        time.sleep(0.7)

        return True

    def go_to_pose(self, x, y, z, label="pose"):
        self.get_logger().info(
            f"[{label}] target in base_footprint: x={x:.3f}, y={y:.3f}, z={z:.3f}"
        )

        goal = MoveGroup.Goal()

        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 80
        request.allowed_planning_time = 25.0
        request.max_velocity_scaling_factor = 0.12
        request.max_acceleration_scaling_factor = 0.12

        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "base_footprint"
        position_constraint.link_name = "end_effector_link"

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [0.030]

        bounding_volume = BoundingVolume()
        bounding_volume.primitives = [primitive]
        bounding_volume.primitive_poses = [make_pose(x, y, z)]

        position_constraint.constraint_region = bounding_volume
        position_constraint.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(position_constraint)

        request.goal_constraints.append(constraints)
        goal.request = request

        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None:
            self.get_logger().error(f"[{label}] FAILED: no goal handle")
            return False

        if not goal_handle.accepted:
            self.get_logger().error(f"[{label}] REJECTED")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val != 1:
            self.get_logger().error(f"[{label}] FAILED: MoveIt error_code={result.error_code.val}")
            return False

        self.get_logger().info(f"[{label}] SUCCESS")
        return True

    def go_to_table_high_pose(self, table_name, x, y, z, label):
        arm_yaw = ARM_BASE_YAW[table_name]
        orientation = self.get_table_orientation(table_name)

        self.get_logger().info(
            f"[{label}] target with ARM BASE joint1 yaw={math.degrees(arm_yaw):.1f} deg: "
            f"x={x:.3f}, y={y:.3f}, z={z:.3f}"
        )

        goal = MoveGroup.Goal()

        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 120
        request.allowed_planning_time = 35.0
        request.max_velocity_scaling_factor = 0.10
        request.max_acceleration_scaling_factor = 0.10

        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "base_footprint"
        position_constraint.link_name = "end_effector_link"

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [0.035]

        bounding_volume = BoundingVolume()
        bounding_volume.primitives = [primitive]
        bounding_volume.primitive_poses = [make_pose(x, y, z)]

        position_constraint.constraint_region = bounding_volume
        position_constraint.weight = 1.0

        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = "base_footprint"
        orientation_constraint.link_name = "end_effector_link"
        orientation_constraint.orientation = orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.20
        orientation_constraint.absolute_y_axis_tolerance = 0.20
        orientation_constraint.absolute_z_axis_tolerance = 0.35
        orientation_constraint.weight = 0.8

        joint_constraint = JointConstraint()
        joint_constraint.joint_name = ARM_BASE_JOINT_NAME
        joint_constraint.position = float(arm_yaw)
        joint_constraint.tolerance_above = 0.35
        joint_constraint.tolerance_below = 0.35
        joint_constraint.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(position_constraint)

        # Left placing was over-constrained before.
        # For left PLACE only, let MoveIt choose the wrist/elbow orientation.
        # Still keep joint1/base actuator fixed at 90 deg.
        if not (table_name == "left_30cm" and "place" in label):
            constraints.orientation_constraints.append(orientation_constraint)
        else:
            self.get_logger().info(
                "[left-place] Relaxing end-effector orientation to avoid IK failure"
            )

        constraints.joint_constraints.append(joint_constraint)


        request.goal_constraints.append(constraints)
        goal.request = request

        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None:
            self.get_logger().error(f"[{label}] FAILED: no goal handle")
            return False

        if not goal_handle.accepted:
            self.get_logger().error(f"[{label}] REJECTED")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val != 1:
            self.get_logger().error(f"[{label}] FAILED: MoveIt error_code={result.error_code.val}")
            return False

        self.get_logger().info(f"[{label}] SUCCESS")
        return True

    def go_to_high_center(self, label="high-center"):
        return self.go_to_pose(
            x=HIGH_CENTER_X,
            y=HIGH_CENTER_Y,
            z=HIGH_CENTER_Z,
            label=label,
        )

    def execute_cartesian_vertical_motion(self, table_name, x, y, z_start, z_end, label):
        self.get_logger().info(
            f"[{label}] CARTESIAN vertical motion: "
            f"x={x:.3f}, y={y:.3f}, z_start={z_start:.3f}, z_end={z_end:.3f}"
        )

        orientation = self.get_table_orientation(table_name)

        waypoints = []
        steps = 14

        for i in range(1, steps + 1):
            alpha = i / steps
            z = z_start + alpha * (z_end - z_start)

            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = float(z)
            pose.orientation = orientation

            waypoints.append(pose)

        request = GetCartesianPath.Request()
        request.header.frame_id = "base_footprint"
        request.group_name = "arm"
        request.link_name = "end_effector_link"
        request.waypoints = waypoints
        request.max_step = 0.003
        request.jump_threshold = 0.0
        request.avoid_collisions = True


        future = self.cartesian_path_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:
            self.get_logger().error(f"[{label}] Cartesian path failed: no response")
            return False

        self.get_logger().info(f"[{label}] Cartesian path fraction={response.fraction:.3f}")

        if response.fraction < 0.90:
            self.get_logger().error(f"[{label}] Cartesian path incomplete: fraction={response.fraction:.3f}")
            return False

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution

        future = self.execute_trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None:
            self.get_logger().error(f"[{label}] ExecuteTrajectory failed: no goal handle")
            return False

        if not goal_handle.accepted:
            self.get_logger().error(f"[{label}] ExecuteTrajectory rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val != 1:
            self.get_logger().error(f"[{label}] ExecuteTrajectory failed: error_code={result.error_code.val}")
            return False

        self.get_logger().info(f"[{label}] Cartesian vertical motion SUCCESS")
        return True

    def attach_box_gazebo(self):
        self.get_logger().info("Calling Gazebo /ATTACHLINK...")

        request = AttachLink.Request()
        request.model1_name = ROBOT_MODEL
        request.link1_name = ROBOT_GRIPPER_LINK
        request.model2_name = BOX_MODEL
        request.link2_name = BOX_LINK

        future = self.attach_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is not None and result.success:
            self.get_logger().info("Box attached to gripper in Gazebo")
            return True

        message = result.message if result is not None else "No response"
        self.get_logger().error(f"Attach failed: {message}")
        return False

    def detach_box_gazebo(self):
        self.get_logger().info("Calling Gazebo /DETACHLINK...")

        request = DetachLink.Request()
        request.model1_name = ROBOT_MODEL
        request.link1_name = ROBOT_GRIPPER_LINK
        request.model2_name = BOX_MODEL
        request.link2_name = BOX_LINK

        future = self.detach_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is not None and result.success:
            self.get_logger().info("Box detached in Gazebo")
            return True

        message = result.message if result is not None else "No response"
        self.get_logger().error(f"Detach failed: {message}")
        return False

    def pick_from_table(self, table_name):
        self.remove_box_collision(label=f"before-pick-{table_name}")

        x, y = self.target_xy_for_table(table_name)

        z_target_high = target_high_z(table_name)
        z_safe = safe_z(table_name)
        z_grasp = grasp_z(table_name)

        self.get_logger().info(f"========== PICK FROM {table_name} ==========")
        self.get_logger().info(
            f"Pick target: x={x:.3f}, y={y:.3f}, "
            f"z_target_high={z_target_high:.3f}, z_safe={z_safe:.3f}, z_grasp={z_grasp:.3f}"
        )

        if not self.move_gripper(GRIPPER_OPEN, effort=1.0):
            return False

        time.sleep(0.5)

        if not self.go_to_high_center(label=f"high-center-before-pick-{table_name}"):
            return False

        time.sleep(0.5)

        # Special case:
        # After placing on the left table, the arm is already above the left box.
        # Planning again to "high-above-pick-left_30cm" causes MoveIt IK failure.
        # So for LEFT PICK only, skip this extra high-pose plan.
        if table_name == "left_30cm":
            self.get_logger().info(
                "[left-pick] Skipping extra high-pose plan; using current pose above left box"
            )
        else:
            if not self.go_to_table_high_pose(
                table_name=table_name,
                x=x,
                y=y,
                z=z_target_high,
                label=f"arm-base-yaw-high-above-pick-{table_name}",
            ):
                return False

        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_target_high,
            z_end=z_safe,
            label=f"down-high-to-safe-pick-{table_name}",
        ):
            return False

        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_safe,
            z_end=z_grasp,
            label=f"down-safe-to-grasp-{table_name}",
        ):
            return False

        time.sleep(0.5)

        if not self.close_gripper_soft():
            return False

        time.sleep(0.3)

        if not self.attach_box_gazebo():
            return False

        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_grasp,
            z_end=z_safe,
            label=f"up-grasp-to-safe-{table_name}",
        ):
            return False

        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_safe,
            z_end=z_target_high,
            label=f"up-safe-to-high-pick-{table_name}",
        ):
            return False

        time.sleep(0.5)

        if not self.go_to_high_center(label=f"high-center-after-pick-{table_name}"):
            return False

        time.sleep(0.5)

        return True

    def place_on_table(self, table_name):
        x, y = self.target_xy_for_table(table_name)

        z_target_high = target_high_z(table_name)
        z_safe = safe_z(table_name)
        z_place = place_z(table_name)

        self.get_logger().info(f"========== PLACE ON {table_name} ==========")
        self.get_logger().info(
            f"Place target: x={x:.3f}, y={y:.3f}, "
            f"z_target_high={z_target_high:.3f}, z_safe={z_safe:.3f}, z_place={z_place:.3f}"
        )

        if not self.go_to_high_center(label=f"high-center-before-place-{table_name}"):
            return False

        time.sleep(0.5)

        if not self.go_to_table_high_pose(
            table_name=table_name,
            x=x,
            y=y,
            z=z_target_high,
            label=f"arm-base-yaw-high-above-place-{table_name}",
        ):
            return False

        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_target_high,
            z_end=z_safe,
            label=f"down-high-to-safe-place-{table_name}",
        ):
            return False

        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_safe,
            z_end=z_place,
            label=f"down-safe-to-place-{table_name}",
        ):
            return False

        # Release/drop 1.5 cm above the table.
        # Detach first, then open gripper.
        time.sleep(0.1)

        if not self.detach_box_gazebo():
            return False

        time.sleep(0.1)

        if not self.move_gripper(GRIPPER_OPEN, effort=1.0):
            return False

        time.sleep(0.15)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_place,
            z_end=z_safe,
            label=f"up-place-to-safe-{table_name}",
        ):
            return False

        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name=table_name,
            x=x,
            y=y,
            z_start=z_safe,
            z_end=z_target_high,
            label=f"up-safe-to-high-place-{table_name}",
        ):
            return False

        time.sleep(0.5)

        if not self.go_to_high_center(label=f"high-center-after-place-{table_name}"):
            return False

        time.sleep(0.5)

        if not self.add_box_collision_at_table(table_name):
            self.get_logger().warn(f"Could not add box collision after placing on {table_name}")

        return True

    def execute(self):
        if not self.add_collision_tables():
            self.get_logger().error("Stopping because MoveIt planning scene was not updated.")
            return

        self.get_logger().info("========== FINAL MULTI-TABLE PICK AND PLACE START ==========")

        if not self.go_to_high_center(label="initial-high-center"):
            self.get_logger().error("Failed to go to initial high center")
            return

        # 1) Pick from middle
        if not self.pick_from_table("middle_15cm"):
            self.get_logger().error("Failed to pick from middle table")
            return

        # 2) Place on right
        if not self.place_on_table("right_20cm"):
            self.get_logger().error("Failed to place on right table")
            return

        # 3) Pick from right
        if not self.pick_from_table("right_20cm"):
            self.get_logger().error("Failed to pick from right table")
            return

        # 4) Place on left
        if not self.place_on_table("left_30cm"):
            self.get_logger().error("Failed to place on left table")
            return

        # 5) Pick from left again
        if not self.pick_from_table("left_30cm"):
            self.get_logger().error("Failed to pick from left table, so cannot return to middle")
            return

        # 6) Place back on middle
        if not self.place_on_table("middle_15cm"):
            self.get_logger().error("Failed to place back on middle table")
            return

        self.go_to_high_center(label="final-high-center")

        self.get_logger().info("========== BOX RETURNED TO MIDDLE TABLE COMPLETE ==========")


def main(args=None):
    rclpy.init(args=args)

    node = PickAndPlace()

    try:
        node.execute()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
