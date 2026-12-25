"""Gazebo model names, table positions and motion settings."""

import math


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
