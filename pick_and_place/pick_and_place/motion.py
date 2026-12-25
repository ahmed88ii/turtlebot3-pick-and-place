"""MoveIt arm trajectories and gripper commands."""

import math
import time
import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import BoundingVolume, Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint, PositionConstraint
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from .settings import (
    ARM_BASE_JOINT_NAME,
    ARM_BASE_YAW,
    GRIPPER_SOFT_CLOSED,
    HIGH_CENTER_X,
    HIGH_CENTER_Y,
    HIGH_CENTER_Z,
)
from .geometry import make_pose
from .simulation import get_table_orientation


def move_gripper(node, position, effort=10.0):
    action = "OPEN" if position >= 0.018 else "CLOSE/PARTIAL"

    node.get_logger().info(f"Gripper {action}: position={position:.3f}, effort={effort:.1f}")

    goal = GripperCommand.Goal()
    goal.command.position = float(position)
    goal.command.max_effort = float(effort)

    future = node.gripper_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    goal_handle = future.result()

    if goal_handle is None:
        node.get_logger().error("Gripper goal failed: no goal handle")
        return False

    if not goal_handle.accepted:
        node.get_logger().error("Gripper goal rejected")
        return False

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    node.get_logger().info("Gripper command complete")
    return True


def close_gripper_soft(node):
    node.get_logger().info("Soft closing gripper...")

    if not move_gripper(node, 0.012, effort=1.0):
        return False
    time.sleep(0.5)

    if not move_gripper(node, 0.006, effort=2.0):
        return False
    time.sleep(0.5)

    if not move_gripper(node, GRIPPER_SOFT_CLOSED, effort=3.0):
        return False
    time.sleep(0.7)

    return True


def go_to_pose(node, x, y, z, label="pose"):
    node.get_logger().info(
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

    future = node.move_group_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    goal_handle = future.result()

    if goal_handle is None:
        node.get_logger().error(f"[{label}] FAILED: no goal handle")
        return False

    if not goal_handle.accepted:
        node.get_logger().error(f"[{label}] REJECTED")
        return False

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    result = result_future.result().result

    if result.error_code.val != 1:
        node.get_logger().error(f"[{label}] FAILED: MoveIt error_code={result.error_code.val}")
        return False

    node.get_logger().info(f"[{label}] SUCCESS")
    return True


def go_to_table_high_pose(node, table_name, x, y, z, label):
    arm_yaw = ARM_BASE_YAW[table_name]
    orientation = get_table_orientation(node, table_name)

    node.get_logger().info(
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
        node.get_logger().info(
            "[left-place] Relaxing end-effector orientation to avoid IK failure"
        )

    constraints.joint_constraints.append(joint_constraint)


    request.goal_constraints.append(constraints)
    goal.request = request

    future = node.move_group_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    goal_handle = future.result()

    if goal_handle is None:
        node.get_logger().error(f"[{label}] FAILED: no goal handle")
        return False

    if not goal_handle.accepted:
        node.get_logger().error(f"[{label}] REJECTED")
        return False

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    result = result_future.result().result

    if result.error_code.val != 1:
        node.get_logger().error(f"[{label}] FAILED: MoveIt error_code={result.error_code.val}")
        return False

    node.get_logger().info(f"[{label}] SUCCESS")
    return True


def go_to_high_center(node, label="high-center"):
    return go_to_pose(
        node,
        x=HIGH_CENTER_X,
        y=HIGH_CENTER_Y,
        z=HIGH_CENTER_Z,
        label=label,
    )


def execute_cartesian_vertical_motion(node, table_name, x, y, z_start, z_end, label):
    node.get_logger().info(
        f"[{label}] CARTESIAN vertical motion: "
        f"x={x:.3f}, y={y:.3f}, z_start={z_start:.3f}, z_end={z_end:.3f}"
    )

    orientation = get_table_orientation(node, table_name)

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


    future = node.cartesian_path_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    response = future.result()

    if response is None:
        node.get_logger().error(f"[{label}] Cartesian path failed: no response")
        return False

    node.get_logger().info(f"[{label}] Cartesian path fraction={response.fraction:.3f}")

    if response.fraction < 0.90:
        node.get_logger().error(f"[{label}] Cartesian path incomplete: fraction={response.fraction:.3f}")
        return False

    goal = ExecuteTrajectory.Goal()
    goal.trajectory = response.solution

    future = node.execute_trajectory_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    goal_handle = future.result()

    if goal_handle is None:
        node.get_logger().error(f"[{label}] ExecuteTrajectory failed: no goal handle")
        return False

    if not goal_handle.accepted:
        node.get_logger().error(f"[{label}] ExecuteTrajectory rejected")
        return False

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    result = result_future.result().result

    if result.error_code.val != 1:
        node.get_logger().error(f"[{label}] ExecuteTrajectory failed: error_code={result.error_code.val}")
        return False

    node.get_logger().info(f"[{label}] Cartesian vertical motion SUCCESS")
    return True
