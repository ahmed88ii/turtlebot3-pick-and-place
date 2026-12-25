"""Gazebo entity state, robot frames and simulated grasp attachment."""

import math
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from gazebo_msgs.srv import GetEntityState
from linkattacher_msgs.srv import AttachLink, DetachLink
from .settings import (
    ARM_BASE_YAW,
    BOX_LINK,
    BOX_MODEL,
    BOX_WORLD_TARGETS,
    ROBOT_GRIPPER_LINK,
    ROBOT_MODEL,
    TABLE_PITCH,
    WORLD_TABLES,
)
from .geometry import quaternion_from_rpy, yaw_from_quaternion


def get_table_orientation(node, table_name):
    yaw = ARM_BASE_YAW[table_name]
    pitch = TABLE_PITCH[table_name]

    node.get_logger().info(
        f"Orientation for {table_name}: "
        f"pitch={math.degrees(pitch):.1f} deg, "
        f"joint1/yaw={math.degrees(yaw):.1f} deg"
    )

    return quaternion_from_rpy(0.0, pitch, yaw)


def get_current_ee_orientation(node):
    try:
        transform = node.tf_buffer.lookup_transform(
            "base_footprint",
            "end_effector_link",
            Time(),
            timeout=Duration(seconds=1.0),
        )
        return transform.transform.rotation
    except Exception as e:
        node.get_logger().warn(f"Could not read current EE orientation from TF: {e}")
        return get_table_orientation(node, "middle_15cm")


def update_robot_pose_from_gazebo(node):
    if not node.get_entity_state_client.service_is_ready():
        node.get_logger().warn("Gazebo entity state service not ready. Using fallback robot pose.")
        return False

    request = GetEntityState.Request()
    request.name = ROBOT_MODEL
    request.reference_frame = "world"

    future = node.get_entity_state_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    response = future.result()

    if response is None:
        node.get_logger().warn("No response from Gazebo. Using fallback pose.")
        return False

    if not response.success:
        node.get_logger().warn(f"Gazebo could not find model '{ROBOT_MODEL}'. Using fallback pose.")
        return False

    pose = response.state.pose

    node.robot_world_x = pose.position.x
    node.robot_world_y = pose.position.y
    node.robot_world_yaw = yaw_from_quaternion(pose.orientation)

    node.get_logger().info(
        "Robot pose from Gazebo world: "
        f"x={node.robot_world_x:.3f}, "
        f"y={node.robot_world_y:.3f}, "
        f"yaw={node.robot_world_yaw:.3f}"
    )

    return True


def world_to_base(node, world_x, world_y):
    dx = world_x - node.robot_world_x
    dy = world_y - node.robot_world_y

    c = math.cos(node.robot_world_yaw)
    s = math.sin(node.robot_world_yaw)

    x_base = c * dx + s * dy
    y_base = -s * dx + c * dy

    return x_base, y_base


def table_center_base_xy(node, table_name):
    table = WORLD_TABLES[table_name]
    return world_to_base(node, table["world_x"], table["world_y"])


def target_xy_for_table(node, table_name):
    target = BOX_WORLD_TARGETS[table_name]
    return world_to_base(node, target["world_x"], target["world_y"])


def attach_box_gazebo(node):
    node.get_logger().info("Calling Gazebo /ATTACHLINK...")

    request = AttachLink.Request()
    request.model1_name = ROBOT_MODEL
    request.link1_name = ROBOT_GRIPPER_LINK
    request.model2_name = BOX_MODEL
    request.link2_name = BOX_LINK

    future = node.attach_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    result = future.result()

    if result is not None and result.success:
        node.get_logger().info("Box attached to gripper in Gazebo")
        return True

    message = result.message if result is not None else "No response"
    node.get_logger().error(f"Attach failed: {message}")
    return False


def detach_box_gazebo(node):
    node.get_logger().info("Calling Gazebo /DETACHLINK...")

    request = DetachLink.Request()
    request.model1_name = ROBOT_MODEL
    request.link1_name = ROBOT_GRIPPER_LINK
    request.model2_name = BOX_MODEL
    request.link2_name = BOX_LINK

    future = node.detach_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    result = future.result()

    if result is not None and result.success:
        node.get_logger().info("Box detached in Gazebo")
        return True

    message = result.message if result is not None else "No response"
    node.get_logger().error(f"Detach failed: {message}")
    return False
