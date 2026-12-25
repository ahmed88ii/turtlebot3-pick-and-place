"""ROS 2 entry point for the TurtleBot3 simulation controller."""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import GripperCommand
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Twist
from linkattacher_msgs.srv import AttachLink, DetachLink
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from tf2_ros import Buffer, TransformListener
from .settings import FALLBACK_BASE_WORLD_X, FALLBACK_BASE_WORLD_Y, FALLBACK_BASE_WORLD_YAW
from .sequence import execute


class PickAndPlace(Node):
    def __init__(self):
        super().__init__("pick_and_place")

        self.robot_world_x = FALLBACK_BASE_WORLD_X
        self.robot_world_y = FALLBACK_BASE_WORLD_Y
        self.robot_world_yaw = FALLBACK_BASE_WORLD_YAW

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_trajectory_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
        )
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/gripper_controller/gripper_cmd",
        )

        self.attach_client = self.create_client(AttachLink, "/ATTACHLINK")
        self.detach_client = self.create_client(DetachLink, "/DETACHLINK")
        self.apply_planning_scene_client = self.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene",
        )
        self.cartesian_path_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )
        self.get_entity_state_client = self.create_client(
            GetEntityState,
            "/gazebo/get_entity_state",
        )

        # Keep TurtleBot wheels stopped.
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.zero_cmd_timer = self.create_timer(0.10, self.publish_zero_cmd_vel)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info("Waiting for MoveGroup action server /move_action...")
        self.move_group_client.wait_for_server()

        self.get_logger().info("Waiting for ExecuteTrajectory action server /execute_trajectory...")
        self.execute_trajectory_client.wait_for_server()

        self.get_logger().info("Waiting for gripper action server /gripper_controller/gripper_cmd...")
        self.gripper_client.wait_for_server()

        self.get_logger().info("Waiting for Gazebo attach service /ATTACHLINK...")
        self.attach_client.wait_for_service()

        self.get_logger().info("Waiting for Gazebo detach service /DETACHLINK...")
        self.detach_client.wait_for_service()

        self.get_logger().info("Waiting for MoveIt planning scene service /apply_planning_scene...")
        self.apply_planning_scene_client.wait_for_service()

        self.get_logger().info("Waiting for MoveIt Cartesian path service /compute_cartesian_path...")
        self.cartesian_path_client.wait_for_service()

        self.get_logger().info("Waiting for Gazebo get entity state service /gazebo/get_entity_state...")
        if not self.get_entity_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("Could not find /gazebo/get_entity_state. Using fallback robot pose.")

        self.get_logger().info("All systems ready.")

    def publish_zero_cmd_vel(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        self.cmd_vel_pub.publish(msg)

    def execute(self):
        return execute(self)


def main(args=None):
    rclpy.init(args=args)

    node = PickAndPlace()

    try:
        node.execute()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
