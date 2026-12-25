"""Table and cube collision objects for MoveIt."""

import time
import rclpy
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from .settings import (
    BOX_SIZE_X,
    BOX_SIZE_Y,
    BOX_SIZE_Z,
    TABLE_COLLISION_XY_PADDING,
    TABLE_COLLISION_Z_PADDING,
    WORLD_TABLES,
)
from .geometry import box_center_z, make_pose
from .simulation import (
    table_center_base_xy,
    target_xy_for_table,
    update_robot_pose_from_gazebo,
)


def apply_planning_scene(node, collision_objects, label):
    planning_scene = PlanningScene()
    planning_scene.is_diff = True
    planning_scene.world.collision_objects.extend(collision_objects)

    request = ApplyPlanningScene.Request()
    request.scene = planning_scene

    future = node.apply_planning_scene_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    response = future.result()

    if response is None:
        node.get_logger().error(f"No response from /apply_planning_scene while {label}")
        return False

    if not response.success:
        node.get_logger().error(f"MoveIt rejected planning scene update while {label}")
        return False

    return True


def make_table_collision_object(node, table_name):
    table = WORLD_TABLES[table_name]

    collision_object = CollisionObject()
    collision_object.header.frame_id = "base_footprint"
    collision_object.id = table["gazebo_model"]
    collision_object.operation = CollisionObject.ADD

    x_base, y_base = table_center_base_xy(node, table_name)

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


def add_collision_tables(node):
    node.get_logger().info("Updating robot pose from Gazebo...")
    update_robot_pose_from_gazebo(node)

    node.get_logger().info("Adding table collision objects to MoveIt...")

    objects = []

    for table_name in WORLD_TABLES:
        obj = make_table_collision_object(node, table_name)
        objects.append(obj)

        pose = obj.primitive_poses[0]
        dims = obj.primitives[0].dimensions

        node.get_logger().info(
            f"Table collision {obj.id}: "
            f"xyz=({pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}), "
            f"size=({dims[0]:.3f}, {dims[1]:.3f}, {dims[2]:.3f})"
        )

    if not apply_planning_scene(node, objects, "adding table collision objects"):
        return False

    time.sleep(0.8)
    node.get_logger().info("Tables are now known to MoveIt as collision objects.")
    return True


def remove_box_collision(node, label="remove-box-collision"):
    collision_object = CollisionObject()
    collision_object.header.frame_id = "base_footprint"
    collision_object.id = "pick_box_collision"
    collision_object.operation = CollisionObject.REMOVE

    planning_scene = PlanningScene()
    planning_scene.is_diff = True
    planning_scene.world.collision_objects.append(collision_object)

    request = ApplyPlanningScene.Request()
    request.scene = planning_scene

    future = node.apply_planning_scene_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    response = future.result()

    if response is not None and response.success:
        node.get_logger().info(f"[{label}] Removed box collision from MoveIt")
    else:
        node.get_logger().warn(f"[{label}] Could not remove box collision or it did not exist")

    time.sleep(0.2)
    return True


def add_box_collision_at_table(node, table_name):
    # This uses BOX_WORLD_TARGETS, so the collision follows the real placed box target.
    # For left_30cm, this is now x=-2.045, y=-0.275.
    x, y = target_xy_for_table(node, table_name)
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

    node.get_logger().info(
        f"Adding box collision at {table_name}: "
        f"x={x:.3f}, y={y:.3f}, z={z:.3f}, "
        f"size=({BOX_SIZE_X:.3f}, {BOX_SIZE_Y:.3f}, {BOX_SIZE_Z:.3f})"
    )

    return apply_planning_scene(
        node,
        [collision_object],
        f"adding box collision at {table_name}",
    )
