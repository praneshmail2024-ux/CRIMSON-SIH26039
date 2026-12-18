import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseArray, PoseStamped
import math

class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager_node')
        
        # 1. Action Client for Nav2 Continuous Motion
        self._action_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        
        # 2. Subscriber to get waypoints from the UI
        self.subscription = self.create_subscription(
            PoseArray,
            '/team007/waypoint_mission',
            self.mission_callback,
            10)
        
        self.get_logger().info("Mission Manager Engine Started. Waiting for UI waypoints...")

    def mission_callback(self, msg):
        self.get_logger().info(f"Received {len(msg.poses)} waypoints. Planning smooth path...")
        self.send_goal(msg.poses)

    def send_goal(self, poses):
        # Wait for Nav2 server to be ready
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("NavigateThroughPoses Action Server not available!")
            return

        goal_msg = NavigateThroughPoses.Goal()
        
        # Convert PoseArray to List of PoseStamped
        goal_poses = []
        for p in poses:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose = p
            goal_poses.append(ps)
        
        goal_msg.poses = goal_poses
        self._action_client.send_goal_async(goal_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    rclpy.shutdown()