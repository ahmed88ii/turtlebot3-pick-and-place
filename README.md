# TurtleBot3 Pick and Place

**Author: Ahmed Abdelkader**

A ROS 2 Python controller for a simulated TurtleBot3 Waffle Pi equipped with an OpenMANIPULATOR-X arm and two-finger gripper. A 40 mm cube is transferred between three tables while the mobile base remains stationary:

**Middle → Right → Left → Middle**

The project focuses on integrating motion planning, collision modelling, arm and gripper control, and simulated object attachment. The software environment documented in the case study is ROS 2 Humble, MoveIt 2, Gazebo Classic 11.10 and ros2_control.

## Simulation video

[![TurtleBot3 arm transferring a red cube between tables in Gazebo](docs/media/pick-and-place-poster.jpg)](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-pick-and-place/main/docs/media/pick-and-place-demo.mp4)

[Download the full pick-and-place demo (MP4)](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-pick-and-place/main/docs/media/pick-and-place-demo.mp4)

## Repository contents

- `pick_and_place/`: the original ROS 2 package, including its Python nodes, package manifest, setuptools configuration, resource marker and existing lint tests.
- `pick_and_place/pick_and_place/pick_and_place_node.py`: the simulation controller selected by the `pick_and_place` executable.
- `pick_and_place/pick_and_place/pick_and_place_node_lab.py`: a separate lab-oriented variant with coordinates to be measured and adapted. Its presence does not establish a successful hardware experiment, and it is not selected by the installed executable.
- [`docs/turtlebot3-manipulation-report.pdf`](docs/turtlebot3-manipulation-report.pdf): the original August 2026 project report, preserved without modification.

The Python source and package configuration are preserved from the original package. Build products, caches and editor backup files are excluded.

## Task and motion planning

The middle, right and left tables are 0.15 m, 0.20 m and 0.30 m high, respectively. The controller first adds their box-shaped collision volumes to the MoveIt planning scene. It obtains the robot's world pose from Gazebo when available and converts the fixed world targets into `base_footprint` coordinates. If that query is unavailable, it uses the configured fallback base pose.

Larger arm motions use MoveIt `MoveGroup` requests. The case study identifies OMPL/RRTConnect as the effective planner in the accompanying workspace configuration. The Python node does not explicitly choose a planner ID; the actual planner depends on the external MoveIt configuration. Table-specific goals constrain `joint1` toward 0, −π/2 and +π/2, with end-effector orientation constraints. The orientation constraint is relaxed for left-table placement to avoid over-constraining inverse kinematics.

Near each table, the controller requests collision-checked Cartesian paths with 14 vertical waypoints and a 3 mm maximum interpolation step. It accepts paths with a fraction of at least 0.90 and executes them through MoveIt's trajectory action. High-centre transfers and conservative velocity/acceleration scaling provide clearance between table operations.

Each pick opens the gripper, approaches the object, closes the fingers gradually, attaches the box in Gazebo, and lifts it. Each placement approaches the destination, detaches the box, opens the gripper and retreats. The configured release offset is 15 mm above the nominal box-centre height for the right and left tables, and 17 mm for the final middle placement. After placement, the box is added to MoveIt's world collision scene; it is removed before the next grasp. Gazebo attachment does not create a MoveIt `AttachedCollisionObject` for the carried box.

The top-level sequence performs three picks and three placements, returning the box to the middle table and requesting a final high-centre pose. The node publishes zero velocity on `/cmd_vel` every 0.10 s to keep the mobile base stationary. ROS action and service calls are asynchronous, but the controller waits for their results to coordinate the sequence.

## Dependencies and required simulation assets

Use the ROS 2 Humble environment associated with this project (normally Ubuntu 22.04 and Python 3.10), with:

- MoveIt 2 and its OMPL planning pipeline;
- Gazebo Classic and ROS integration, including `gazebo_ros` and `gazebo_ros2_control`;
- ros2_control and compatible arm/gripper controllers;
- `turtlebot3_manipulation_description`, `turtlebot3_manipulation_bringup` and `turtlebot3_manipulation_moveit_config`;
- IFRA ROS 2 LinkAttacher (`ros2_linkattacher` and `linkattacher_msgs`);
- the ROS interfaces imported by the node: `rclpy`, `control_msgs`, `gazebo_msgs`, `geometry_msgs`, `moveit_msgs`, `shape_msgs` and `tf2_ros`;
- setuptools, colcon and rosdep for building the Python package.

**This repository contains the custom application package, not a complete simulation workspace.** The following required assets are not bundled:

| Asset | Requirement |
| --- | --- |
| Custom Gazebo world | Three tables and the cube at the coordinates defined in `WORLD_TABLES` and `BOX_WORLD_TARGETS`; the local companion workspace uses `turtlebot3_world.model`. |
| Robot description and meshes | TurtleBot3 Waffle Pi with OpenMANIPULATOR-X, arm joints `joint1`–`joint4`, and compatible collision geometry. |
| MoveIt configuration | `arm` planning group, SRDF, kinematics, joint limits, OMPL settings and controller mappings. |
| Simulation bringup | Launch files, robot spawning and ros2_control controller configuration. |
| Gazebo plugins and models | State service plugin, IFRA LinkAttacher plugin and models referenced by the custom world, including `turtlebot3_world`, ground plane and sun. |

These companion assets exist separately in the development workspace and must be supplied to reproduce the task. A standard empty world or stock TurtleBot3 installation alone is insufficient. The repository does not pin their revisions.

The expected Gazebo identifiers are robot model `turtlebot3_manipulation_system`, gripper link `link5`, box model `pick_box`, and box link `link`. The TF tree must provide `base_footprint` and `end_effector_link`. Coordinates and model names are hard-coded in the original node rather than exposed as ROS parameters.

The original package manifest does not declare `shape_msgs` or `linkattacher_msgs`, although the simulation node imports them. Ensure both are available; `rosdep` alone cannot resolve this omission.

## Setup

Start with ROS 2 Humble and the compatible companion simulation packages and assets described above. In a separate workspace:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/turtlebot3_pick_ws/src
cd ~/turtlebot3_pick_ws/src
git clone https://github.com/ahmed88ii/turtlebot3-pick-and-place.git
cd ~/turtlebot3_pick_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select pick_and_place
source install/setup.bash
```

Source the companion workspace containing the manipulation packages and LinkAttacher before building or launching this package. If everything is in one workspace, build the companion packages as well. Check that `shape_msgs` and `linkattacher_msgs` can be imported in the sourced environment.

## Execution

The following launch names are taken from the local companion workspace. They require those external packages and the custom world; no launch files are provided by `pick_and_place` itself. In each terminal, source ROS 2, the companion workspace and the workspace containing this package.

Terminal 1 — simulation and controllers:

```bash
export TURTLEBOT3_MODEL=waffle_pi
ros2 launch turtlebot3_manipulation_bringup gazebo.launch.py
```

Terminal 2 — MoveIt planning and execution:

```bash
ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py use_sim:=true
```

Confirm the arm and gripper controllers are active and the required interfaces are available:

```bash
ros2 control list_controllers
ros2 action list -t
ros2 service list -t
ros2 run tf2_ros tf2_echo base_footprint end_effector_link
```

| Interface | Purpose |
| --- | --- |
| `/move_action` | Arm planning and execution |
| `/execute_trajectory` | Cartesian trajectory execution |
| `/gripper_controller/gripper_cmd` | Gripper position and effort |
| `/apply_planning_scene` | Table and placed-box collision updates |
| `/compute_cartesian_path` | Near-table Cartesian paths |
| `/ATTACHLINK`, `/DETACHLINK` | Simulated grasp and release |
| `/gazebo/get_entity_state` | Robot world pose; fallback is used if unavailable |

Terminal 3 — execute the sequence:

```bash
ros2 run pick_and_place pick_and_place
```

Restore the cube to its initial middle-table position before another run. The controller uses configured target positions rather than sensing the box's actual position. Required action and service servers must be running; the node waits for them at startup.

## Reported results and limits

The August 2026 case study, *Object Manipulation with TurtleBot3: A Case Study*, reports approximately ten major controller versions during development. Its final demonstrated simulation run completed the middle → right → left → middle sequence, comprising three picks and three placements, with no observed collision with the tables or placed box.

Those versions were development iterations, not repeated trials of one fixed controller. The report does not establish a statistical success rate, measured execution-time benchmark, experimental comparison with CHOMP, or successful deployment of this final sequence on physical hardware. CHOMP, repeated quantitative trials, perception-based object localization and modelling the carried box as an attached collision object are proposed future work.

The supplied lint tests are retained from the original package. They do not validate manipulation success. The reported simulation outcome is evidence from the case study, not a new reproduction performed for this publication.

## Attribution and licensing

The project report retains its academic acknowledgements and references. TurtleBot3 and OpenMANIPULATOR-X are ROBOTIS platforms; simulated attachment uses IFRA ROS 2 LinkAttacher. Existing test files retain Open Source Robotics Foundation copyright and Apache-2.0 notices.

The original package metadata contains an unfinished license declaration. No project-wide license has been assigned in this publication; the existing third-party notices remain applicable to their respective files.
