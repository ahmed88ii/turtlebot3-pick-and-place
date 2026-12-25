"""Start the three-table Gazebo world and its MoveIt planning server."""

import os

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('turtlebot3_manipulation_bringup')
    moveit = FindPackageShare('turtlebot3_manipulation_moveit_config')
    world = PathJoinSubstitution([FindPackageShare('pick_and_place'), 'worlds', 'three_tables.world'])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo client'),
        AppendEnvironmentVariable(
            'GAZEBO_MODEL_PATH', PathJoinSubstitution([bringup, 'worlds']),
            separator=os.pathsep,
        ),
        AppendEnvironmentVariable(
            'GAZEBO_PLUGIN_PATH',
            PathJoinSubstitution([FindPackagePrefix('ros2_linkattacher'), 'lib']),
            separator=os.pathsep,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, 'launch', 'gazebo.launch.py'])),
            launch_arguments={'world': world}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([moveit, 'launch', 'move_group.launch.py'])),
            launch_arguments={'use_sim': 'true'}.items(),
        ),
    ])
