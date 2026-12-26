# TurtleBot3 Pick and Place

**Author: Ahmed Abdelkader**

A ROS 2 Python controller for a simulated TurtleBot3 Waffle Pi equipped with an OpenMANIPULATOR-X arm and two-finger gripper. A 40 mm cube is transferred between three tables while the mobile base remains stationary:

**Middle → Right → Left → Middle**

The project focuses on integrating motion planning, collision modelling, arm and gripper control, and simulated object attachment. The software environment documented in the case study is ROS 2 Humble, MoveIt 2, Gazebo Classic 11.10 and ros2_control.

## Simulation video

https://github.com/user-attachments/assets/cce16cb9-b804-4bc0-a987-925b54730484

[Download the full pick-and-place demo (MP4)](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-pick-and-place/main/docs/media/pick-and-place-demo.mp4)

## Repository contents

- `pick_and_place/launch/simulation.launch.py` starts the custom Gazebo world and MoveIt.
- `pick_and_place/worlds/three_tables.world` uses the original table layout and cube, with the solver changes described below.
- The Python package separates ROS setup, simulation interfaces, planning-scene updates, motion commands and the table sequence. The installed executable is still `pick_and_place`.
- `pick_and_place_node_lab.py` is a separate lab variant with coordinates that need on-site measurement.
- [Project report](docs/turtlebot3-manipulation-report.pdf).

## Task and motion planning

The middle, right and left tables are 0.15 m, 0.20 m and 0.30 m high, respectively. The controller first adds their box-shaped collision volumes to the MoveIt planning scene. It obtains the robot's world pose from Gazebo when available and converts the fixed world targets into `base_footprint` coordinates. If that query is unavailable, it uses the configured fallback base pose.

Larger arm motions use MoveIt `MoveGroup` requests. The case study identifies OMPL/RRTConnect as the effective planner in the accompanying workspace configuration. The Python node does not explicitly choose a planner ID; the actual planner depends on the external MoveIt configuration. Table-specific goals constrain `joint1` toward 0, −π/2 and +π/2, with end-effector orientation constraints. The orientation constraint is relaxed for left-table placement to avoid over-constraining inverse kinematics.

Near each table, the controller requests collision-checked Cartesian paths with 14 vertical waypoints and a 3 mm maximum interpolation step. It accepts paths with a fraction of at least 0.90 and executes them through MoveIt's trajectory action. High-centre transfers and conservative velocity/acceleration scaling provide clearance between table operations.

Each pick opens the gripper, approaches the object, closes the fingers gradually, attaches the box in Gazebo, and lifts it. Each placement approaches the destination, detaches the box, opens the gripper and retreats. The configured release offset is 15 mm above the nominal box-centre height for the right and left tables, and 17 mm for the final middle placement. After placement, the box is added to MoveIt's world collision scene; it is removed before the next grasp. Gazebo attachment does not create a MoveIt `AttachedCollisionObject` for the carried box.

The top-level sequence performs three picks and three placements, returning the box to the middle table and requesting a final high-centre pose. The node publishes zero velocity on `/cmd_vel` every 0.10 s to keep the mobile base stationary. ROS action and service calls are asynchronous, but the controller waits for their results to coordinate the sequence.

## Build and run

Use Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic, and a working ROS apt repository. The dependency manifest imports the ROBOTIS and IFRA source revisions recorded in the original workspace. The patches configure the original planning-group names, anchor the base during the tabletop simulation, and create a fixed joint for the simulated grasp.

```bash
sudo apt install git python3-colcon-common-extensions python3-rosdep python3-vcstool
source /opt/ros/humble/setup.bash
mkdir -p ~/turtlebot3_pick_ws/src
cd ~/turtlebot3_pick_ws
git clone https://github.com/ahmed88ii/turtlebot3-pick-and-place.git src/turtlebot3-pick-and-place
vcs import src < src/turtlebot3-pick-and-place/simulation.repos
git -C src/turtlebot3_manipulation apply ../turtlebot3-pick-and-place/config/robotis-ompl.patch
git -C src/turtlebot3_manipulation apply ../turtlebot3-pick-and-place/config/robotis-stationary-base.patch
git -C src/IFRA_LinkAttacher apply ../turtlebot3-pick-and-place/config/linkattacher-fixed-joint.patch
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble --skip-keys warehouse_ros_mongo -y
colcon build --symlink-install --packages-up-to pick_and_place
```

Run `sudo rosdep init` once first if rosdep has not been initialized on this machine.
The simulation runs without MoveIt's optional MongoDB warehouse. Its Humble apt package is unavailable.

Terminal 1 starts the robot, three tables, cube, and MoveIt:

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_pick_ws/install/setup.bash
ros2 launch pick_and_place simulation.launch.py
```

Pass `gui:=false` for a headless Gazebo server. In terminal 2, source the same workspace and run:

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_pick_ws/install/setup.bash
ros2 control list_controllers
ros2 run pick_and_place pick_and_place
```

Once the arm and gripper controllers are active, the node waits for the remaining MoveIt and Gazebo interfaces before starting. Restart the simulation before each new run to reset the cube and arm.

| Interface | Purpose |
| --- | --- |
| `/move_action` | Arm planning and execution |
| `/execute_trajectory` | Cartesian trajectory execution |
| `/gripper_controller/gripper_cmd` | Gripper position and effort |
| `/apply_planning_scene` | Table and placed-box collision updates |
| `/compute_cartesian_path` | Near-table Cartesian paths |
| `/ATTACHLINK`, `/DETACHLINK` | Simulated grasp and release |
| `/gazebo/get_entity_state` | Robot world pose; fallback is used if unavailable |

## Changes since the original demo

The video and the August 2026 report show the original simulation. The runnable setup in this repository has the following changes:

| Area | Current setup |
| --- | --- |
| Grasp attachment | The LinkAttacher patch creates a native Gazebo fixed joint from the gripper link to the cube. It replaces the original locked revolute joint. |
| Physics solver | The Gazebo Classic ODE world uses a successive over-relaxation factor of `1.0` instead of `1.4`, and constraint force mixing of `0.0001` instead of `0.00001`. |
| Base | A fixed joint anchors the mobile base to the world during the tabletop simulation. The arm and gripper are still actuated in Gazebo. |

The packaged launch uses pinned ROBOTIS and IFRA source revisions. It applies the planning-group names from the original lab workspace, resolves the simulator assets, and starts Gazebo and MoveIt. The Python controller was split into modules to make the sequence and its ROS interfaces easier to follow.

## Reported results and limits

The August 2026 case study, *Object Manipulation with TurtleBot3: A Case Study*, reports approximately ten major controller versions during development. Its final demonstrated simulation run completed the middle → right → left → middle sequence, comprising three picks and three placements, with no observed collision with the tables or placed box.

Those versions were development iterations, not repeated trials of one fixed controller. The report does not establish a statistical success rate, measured execution-time benchmark, experimental comparison with CHOMP, or successful deployment of this final sequence on physical hardware. CHOMP, repeated quantitative trials, perception-based object localization and modelling the carried box as an attached collision object are proposed future work.

The [Gazebo simulation workflow](https://github.com/ahmed88ii/turtlebot3-pick-and-place/actions/workflows/simulation.yml) runs the complete three-table sequence on the current code. Its separate run results document the status of the current simulation.

## Attribution and licensing

The project report retains its academic acknowledgements and references. TurtleBot3 and OpenMANIPULATOR-X are ROBOTIS platforms; simulated attachment uses IFRA ROS 2 LinkAttacher. Existing test files retain Open Source Robotics Foundation copyright and Apache-2.0 notices.

The application is published with all rights reserved. The Gazebo world is adapted from ROBOTIS's Apache-2.0 world and retains that license. See [third-party notices](THIRD_PARTY_NOTICES.md).
