# Third-party notices

`pick_and_place/worlds/three_tables.world` is adapted from the ROBOTIS TurtleBot3 Manipulation world. The lab version adds three tables, a cube, the Gazebo state and LinkAttacher plugins, and simulation settings. The ROBOTIS world is covered by the [Apache License 2.0](config/Apache-2.0.txt).

`config/robotis-ompl.patch` adapts the ROBOTIS MoveIt planning-group names to the groups in its TurtleBot3 SRDF. Upstream files retain their original terms.

The ROBOTIS TurtleBot3 Manipulation and IFRA ROS 2 LinkAttacher dependencies are fetched from their upstream repositories. See [simulation.repos](simulation.repos) for the sources and revisions.
