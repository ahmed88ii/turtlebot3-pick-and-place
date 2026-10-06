#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose, Twist
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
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


BASE_FRAME = "base_footprint"
EEF_LINK = "end_effector_link"
ARM_GROUP = "arm"
ARM_BASE_JOINT_NAME = "joint1"

# -----------------------------------------------------------------------------
# REAL LAB COORDINATES
# -----------------------------------------------------------------------------
# These are NOT Gazebo world coordinates.
# They are coordinates measured from the robot base frame: base_footprint.
# x = forward from robot, y = left from robot, z = up from floor.
#
# In the lab, adjust this block after measuring the real table and box positions.
# -----------------------------------------------------------------------------

LAB_TABLES = {
    "middle_15cm": {
        "collision_id": "table_middle_15cm",
        "center_x": 0.240,
        "center_y": 0.000,
        "size_x": 0.20,
        "size_y": 0.16,
        "size_z": 0.15,
    },
    "right_20cm": {
        "collision_id": "table_right_20cm",
        "center_x": -0.100,
        "center_y": -0.290,
        "size_x": 0.18,
        "size_y": 0.16,
        "size_z": 0.20,
    },
    "left_30cm": {
        "collision_id": "table_left_30cm",
        "center_x": -0.100,
        "center_y": 0.270,
        "size_x": 0.18,
        "size_y": 0.16,
        "size_z": 0.30,
    },
}

# Box center positions on each table, measured in base_footprint.
LAB_BOX_TARGETS = {
    "middle_15cm": {"x": 0.175, "y": 0.000},
    "right_20cm": {"x": -0.040, "y": -0.240},
    "left_30cm": {"x": -0.045, "y": 0.208},
}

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
PLACE_Z_OFFSET = 0.015

TABLE_COLLISION_XY_PADDING = 0.025
TABLE_COLLISION_Z_PADDING = 0.000

GRIPPER_OPEN = 0.019
GRIPPER_SOFT_CLOSED = 0.001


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
    return LAB_TABLES[table_name]["size_z"]


def box_center_z(table_name):
    return table_height(table_name) + BOX_HALF_Z


def grasp_z(table_name):
    return min(box_center_z(table_name) + PICK_Z_OFFSET, MAX_Z)


def place_z(table_name):
    if table_name == "middle_15cm":
        return min(box_center_z(table_name) + 0.017, MAX_Z)
    return min(box_center_z(table_name) + PLACE_Z_OFFSET, MAX_Z)


def safe_z(table_name):
    return min(box_center_z(table_name) + SAFE_ABOVE_OFFSET, MAX_Z)


def target_high_z(table_name):
    if table_name == "left_30cm":
        return MAX_Z
    return min(TARGET_HIGH_Z, MAX_Z)


class RealRobotPickAndPlace(Node):
    def __init__(self):
        super().__init__("real_robot_pick_and_place")

        self.declare_parameter("dry_run", True)
        self.dry_run = bool(self.get_parameter("dry_run").value)

        if self.dry_run:
            self.get_logger().warn(
                "DRY RUN is ON. Arm motion will execute, but gripper commands are skipped. "
                "Use -p dry_run:=false only after checking coordinates."
            )
        else:
            self.get_logger().warn("REAL PICK MODE is ON. Keep the emergency stop ready.")

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_trajectory_client = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )

        self.gripper_client = None
        if not self.dry_run:
            self.gripper_client = ActionClient(
                self, GripperCommand, "/gripper_controller/gripper_cmd"
            )

        self.apply_planning_scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.cartesian_path_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )

        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.zero_cmd_timer = self.create_timer(0.10, self.publish_zero_cmd_vel)

        self.get_logger().info("Waiting for /move_action...")
        self.move_group_client.wait_for_server()

        self.get_logger().info("Waiting for /execute_trajectory...")
        self.execute_trajectory_client.wait_for_server()

        if not self.dry_run:
            self.get_logger().info("Waiting for /gripper_controller/gripper_cmd...")
            self.gripper_client.wait_for_server()

        self.get_logger().info("Waiting for /apply_planning_scene...")
        self.apply_planning_scene_client.wait_for_service()

        self.get_logger().info("Waiting for /compute_cartesian_path...")
        self.cartesian_path_client.wait_for_service()

        self.get_logger().info("Real robot node is ready.")

    def publish_zero_cmd_vel(self):
        self.cmd_vel_pub.publish(Twist())

    def get_table_orientation(self, table_name):
        return quaternion_from_rpy(
            0.0,
            TABLE_PITCH[table_name],
            ARM_BASE_YAW[table_name],
        )

    def table_center_base_xy(self, table_name):
        table = LAB_TABLES[table_name]
        return table["center_x"], table["center_y"]

    def target_xy_for_table(self, table_name):
        target = LAB_BOX_TARGETS[table_name]
        return target["x"], target["y"]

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
        table = LAB_TABLES[table_name]

        collision_object = CollisionObject()
        collision_object.header.frame_id = BASE_FRAME
        collision_object.id = table["collision_id"]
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
            x_base,
            y_base,
            (table["size_z"] + TABLE_COLLISION_Z_PADDING) / 2.0,
        )

        collision_object.primitives.append(primitive)
        collision_object.primitive_poses.append(pose)
        return collision_object

    def add_collision_tables(self):
        self.get_logger().info("Adding real table collision objects to MoveIt...")

        objects = []
        for table_name in LAB_TABLES:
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
        collision_object.header.frame_id = BASE_FRAME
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
        x, y = self.target_xy_for_table(table_name)
        z = box_center_z(table_name)

        collision_object = CollisionObject()
        collision_object.header.frame_id = BASE_FRAME
        collision_object.id = "pick_box_collision"
        collision_object.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [BOX_SIZE_X, BOX_SIZE_Y, BOX_SIZE_Z]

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
        if self.dry_run:
            self.get_logger().warn(
                f"DRY RUN: skipping gripper command position={position:.3f}, effort={effort:.1f}"
            )
            return True

        action = "OPEN" if position >= 0.018 else "CLOSE/PARTIAL"
        self.get_logger().info(
            f"Gripper {action}: position={position:.3f}, effort={effort:.1f}"
        )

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
            f"[{label}] target in {BASE_FRAME}: x={x:.3f}, y={y:.3f}, z={z:.3f}"
        )

        goal = MoveGroup.Goal()
        request = MotionPlanRequest()
        request.group_name = ARM_GROUP
        request.num_planning_attempts = 80
        request.allowed_planning_time = 25.0
        request.max_velocity_scaling_factor = 0.08
        request.max_acceleration_scaling_factor = 0.08

        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = BASE_FRAME
        position_constraint.link_name = EEF_LINK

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
            f"[{label}] target with joint1 yaw={math.degrees(arm_yaw):.1f} deg: "
            f"x={x:.3f}, y={y:.3f}, z={z:.3f}"
        )

        goal = MoveGroup.Goal()
        request = MotionPlanRequest()
        request.group_name = ARM_GROUP
        request.num_planning_attempts = 120
        request.allowed_planning_time = 35.0
        request.max_velocity_scaling_factor = 0.08
        request.max_acceleration_scaling_factor = 0.08

        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = BASE_FRAME
        position_constraint.link_name = EEF_LINK

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [0.035]

        bounding_volume = BoundingVolume()
        bounding_volume.primitives = [primitive]
        bounding_volume.primitive_poses = [make_pose(x, y, z)]

        position_constraint.constraint_region = bounding_volume
        position_constraint.weight = 1.0

        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = BASE_FRAME
        orientation_constraint.link_name = EEF_LINK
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
        constraints.joint_constraints.append(joint_constraint)

        if table_name == "left_30cm" and "place" in label:
            self.get_logger().info(
                "[left-place] Relaxing end-effector orientation to avoid IK failure"
            )
        else:
            constraints.orientation_constraints.append(orientation_constraint)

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
            HIGH_CENTER_X,
            HIGH_CENTER_Y,
            HIGH_CENTER_Z,
            label=label,
        )

    def execute_cartesian_vertical_motion(self, table_name, x, y, z_start, z_end, label):
        self.get_logger().info(
            f"[{label}] Cartesian vertical motion: "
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
        request.header.frame_id = BASE_FRAME
        request.group_name = ARM_GROUP
        request.link_name = EEF_LINK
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
            self.get_logger().error(
                f"[{label}] Cartesian path incomplete: fraction={response.fraction:.3f}"
            )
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
            self.get_logger().error(
                f"[{label}] ExecuteTrajectory failed: error_code={result.error_code.val}"
            )
            return False

        self.get_logger().info(f"[{label}] Cartesian vertical motion SUCCESS")
        return True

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

        if table_name == "left_30cm":
            self.get_logger().info(
                "[left-pick] Skipping extra high-pose plan; using current pose above left box"
            )
        else:
            if not self.go_to_table_high_pose(
                table_name,
                x,
                y,
                z_target_high,
                label=f"arm-base-yaw-high-above-pick-{table_name}",
            ):
                return False
        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_target_high,
            z_safe,
            label=f"down-high-to-safe-pick-{table_name}",
        ):
            return False
        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_safe,
            z_grasp,
            label=f"down-safe-to-grasp-{table_name}",
        ):
            return False
        time.sleep(0.5)

        if not self.close_gripper_soft():
            return False
        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_grasp,
            z_safe,
            label=f"up-grasp-to-safe-{table_name}",
        ):
            return False
        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_safe,
            z_target_high,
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
            table_name,
            x,
            y,
            z_target_high,
            label=f"arm-base-yaw-high-above-place-{table_name}",
        ):
            return False
        time.sleep(0.5)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_target_high,
            z_safe,
            label=f"down-high-to-safe-place-{table_name}",
        ):
            return False
        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_safe,
            z_place,
            label=f"down-safe-to-place-{table_name}",
        ):
            return False
        time.sleep(0.2)

        if not self.move_gripper(GRIPPER_OPEN, effort=1.0):
            return False
        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_place,
            z_safe,
            label=f"up-place-to-safe-{table_name}",
        ):
            return False
        time.sleep(0.3)

        if not self.execute_cartesian_vertical_motion(
            table_name,
            x,
            y,
            z_safe,
            z_target_high,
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

        self.get_logger().info("========== REAL ROBOT PICK AND PLACE START ==========")

        if not self.go_to_high_center(label="initial-high-center"):
            self.get_logger().error("Failed to go to initial high center")
            return

        if not self.pick_from_table("middle_15cm"):
            self.get_logger().error("Failed to pick from middle table")
            return

        if not self.place_on_table("right_20cm"):
            self.get_logger().error("Failed to place on right table")
            return

        if not self.pick_from_table("right_20cm"):
            self.get_logger().error("Failed to pick from right table")
            return

        if not self.place_on_table("left_30cm"):
            self.get_logger().error("Failed to place on left table")
            return

        if not self.pick_from_table("left_30cm"):
            self.get_logger().error("Failed to pick from left table, so cannot return to middle")
            return

        if not self.place_on_table("middle_15cm"):
            self.get_logger().error("Failed to place back on middle table")
            return

        self.go_to_high_center(label="final-high-center")
        self.get_logger().info("========== BOX RETURNED TO MIDDLE TABLE COMPLETE ==========")


def main(args=None):
    rclpy.init(args=args)
    node = RealRobotPickAndPlace()

    try:
        node.execute()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
