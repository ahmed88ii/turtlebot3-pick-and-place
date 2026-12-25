"""Pose and height calculations for the three-table sequence."""

import math
from geometry_msgs.msg import Pose
from .settings import (
    BOX_HALF_Z,
    MAX_Z,
    PICK_Z_OFFSET,
    PLACE_Z_OFFSET,
    SAFE_ABOVE_OFFSET,
    TARGET_HIGH_Z,
    WORLD_TABLES,
)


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
