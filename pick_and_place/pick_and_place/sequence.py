"""Run the three-table pick-and-place sequence."""

import time
from .settings import GRIPPER_OPEN
from .geometry import grasp_z, place_z, safe_z, target_high_z
from .simulation import attach_box_gazebo, detach_box_gazebo, target_xy_for_table
from .planning_scene import (
    add_box_collision_at_table,
    add_collision_tables,
    remove_box_collision,
)
from .motion import (
    close_gripper_soft,
    execute_cartesian_vertical_motion,
    go_to_high_center,
    go_to_table_high_pose,
    move_gripper,
)


def pick_from_table(node, table_name):
    remove_box_collision(node, label=f"before-pick-{table_name}")

    x, y = target_xy_for_table(node, table_name)

    z_target_high = target_high_z(table_name)
    z_safe = safe_z(table_name)
    z_grasp = grasp_z(table_name)

    node.get_logger().info(f"========== PICK FROM {table_name} ==========")
    node.get_logger().info(
        f"Pick target: x={x:.3f}, y={y:.3f}, "
        f"z_target_high={z_target_high:.3f}, z_safe={z_safe:.3f}, z_grasp={z_grasp:.3f}"
    )

    if not move_gripper(node, GRIPPER_OPEN, effort=1.0):
        return False

    time.sleep(0.5)

    if not go_to_high_center(node, label=f"high-center-before-pick-{table_name}"):
        return False

    time.sleep(0.5)

    # Special case:
    # After placing on the left table, the arm is already above the left box.
    # Planning again to "high-above-pick-left_30cm" causes MoveIt IK failure.
    # So for LEFT PICK only, skip this extra high-pose plan.
    if table_name == "left_30cm":
        node.get_logger().info(
            "[left-pick] Skipping extra high-pose plan; using current pose above left box"
        )
    else:
        if not go_to_table_high_pose(
            node,
            table_name=table_name,
            x=x,
            y=y,
            z=z_target_high,
            label=f"arm-base-yaw-high-above-pick-{table_name}",
        ):
            return False

    time.sleep(0.5)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_target_high,
        z_end=z_safe,
        label=f"down-high-to-safe-pick-{table_name}",
    ):
        return False

    time.sleep(0.3)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_safe,
        z_end=z_grasp,
        label=f"down-safe-to-grasp-{table_name}",
    ):
        return False

    time.sleep(0.5)

    if not close_gripper_soft(node):
        return False

    time.sleep(0.3)

    if not attach_box_gazebo(node):
        return False

    time.sleep(0.5)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_grasp,
        z_end=z_safe,
        label=f"up-grasp-to-safe-{table_name}",
    ):
        return False

    time.sleep(0.3)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_safe,
        z_end=z_target_high,
        label=f"up-safe-to-high-pick-{table_name}",
    ):
        return False

    time.sleep(0.5)

    if not go_to_high_center(node, label=f"high-center-after-pick-{table_name}"):
        return False

    time.sleep(0.5)

    return True


def place_on_table(node, table_name):
    x, y = target_xy_for_table(node, table_name)

    z_target_high = target_high_z(table_name)
    z_safe = safe_z(table_name)
    z_place = place_z(table_name)

    node.get_logger().info(f"========== PLACE ON {table_name} ==========")
    node.get_logger().info(
        f"Place target: x={x:.3f}, y={y:.3f}, "
        f"z_target_high={z_target_high:.3f}, z_safe={z_safe:.3f}, z_place={z_place:.3f}"
    )

    if not go_to_high_center(node, label=f"high-center-before-place-{table_name}"):
        return False

    time.sleep(0.5)

    if not go_to_table_high_pose(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z=z_target_high,
        label=f"arm-base-yaw-high-above-place-{table_name}",
    ):
        return False

    time.sleep(0.5)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_target_high,
        z_end=z_safe,
        label=f"down-high-to-safe-place-{table_name}",
    ):
        return False

    time.sleep(0.3)

    if not execute_cartesian_vertical_motion(
        node,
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

    if not detach_box_gazebo(node):
        return False

    time.sleep(0.1)

    if not move_gripper(node, GRIPPER_OPEN, effort=1.0):
        return False

    time.sleep(0.15)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_place,
        z_end=z_safe,
        label=f"up-place-to-safe-{table_name}",
    ):
        return False

    time.sleep(0.3)

    if not execute_cartesian_vertical_motion(
        node,
        table_name=table_name,
        x=x,
        y=y,
        z_start=z_safe,
        z_end=z_target_high,
        label=f"up-safe-to-high-place-{table_name}",
    ):
        return False

    time.sleep(0.5)

    if not go_to_high_center(node, label=f"high-center-after-place-{table_name}"):
        return False

    time.sleep(0.5)

    if not add_box_collision_at_table(node, table_name):
        node.get_logger().warn(f"Could not add box collision after placing on {table_name}")

    return True


def execute(node):
    if not add_collision_tables(node):
        node.get_logger().error("Stopping because MoveIt planning scene was not updated.")
        return

    node.get_logger().info("========== FINAL MULTI-TABLE PICK AND PLACE START ==========")

    if not go_to_high_center(node, label="initial-high-center"):
        node.get_logger().error("Failed to go to initial high center")
        return

    # 1) Pick from middle
    if not pick_from_table(node, "middle_15cm"):
        node.get_logger().error("Failed to pick from middle table")
        return

    # 2) Place on right
    if not place_on_table(node, "right_20cm"):
        node.get_logger().error("Failed to place on right table")
        return

    # 3) Pick from right
    if not pick_from_table(node, "right_20cm"):
        node.get_logger().error("Failed to pick from right table")
        return

    # 4) Place on left
    if not place_on_table(node, "left_30cm"):
        node.get_logger().error("Failed to place on left table")
        return

    # 5) Pick from left again
    if not pick_from_table(node, "left_30cm"):
        node.get_logger().error("Failed to pick from left table, so cannot return to middle")
        return

    # 6) Place back on middle
    if not place_on_table(node, "middle_15cm"):
        node.get_logger().error("Failed to place back on middle table")
        return

    go_to_high_center(node, label="final-high-center")

    node.get_logger().info("========== BOX RETURNED TO MIDDLE TABLE COMPLETE ==========")
