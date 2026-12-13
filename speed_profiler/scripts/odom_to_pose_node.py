#!/usr/bin/env python3
"""
odom_to_pose_node.py
Subscribe to /ego_racecar/odom (nav_msgs/Odometry)
Publish to /current_pose (geometry_msgs/PoseStamped)
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


class OdomToPoseNode(Node):
    def __init__(self):
        super().__init__('odom_to_pose')
        
        self.sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )
        
        self.pub = self.create_publisher(
            PoseStamped,
            '/current_pose',
            10
        )
        
        self.get_logger().info("OdomToPoseNode started. Converting /ego_racecar/odom -> /current_pose")
    
    def odom_callback(self, odom_msg):
        pose_msg = PoseStamped()
        pose_msg.header = odom_msg.header
        pose_msg.pose = odom_msg.pose.pose
        self.pub.publish(pose_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
