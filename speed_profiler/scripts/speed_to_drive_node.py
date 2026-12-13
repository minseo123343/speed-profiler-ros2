#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import numpy as np
import math

class SpeedToDriveNode(Node):
    def __init__(self):
        super().__init__('speed_to_drive_node')
        
        # Parameters
        self.lookahead_distance = 1.5  # meters
        self.wheelbase = 0.33  # F1TENTH wheelbase
        
        # State
        self.current_pose = None
        self.global_path = None
        self.current_speed = 0.0
        
        # Subscribe to target speed
        self.speed_sub = self.create_subscription(
            Float64,
            '/target_speed',
            self.speed_callback,
            10
        )
        
        # Subscribe to global path with Transient Local QoS
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        qos_profile = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.path_sub = self.create_subscription(
            Path,
            '/global_path',
            self.path_callback,
            qos_profile
        )
        
        # Subscribe to current pose
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/car_state/pose_GT',
            self.pose_callback,
            10
        )
        
        # Publish drive commands
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )
        
        # Timer for control loop
        self.timer = self.create_timer(0.02, self.control_loop)  # 50Hz
        
        self.get_logger().info('SpeedToDriveNode started with Pure Pursuit control.')
    
    def speed_callback(self, msg):
        self.current_speed = msg.data
    
    def path_callback(self, msg):
        self.global_path = msg
        self.get_logger().info(f'Received global path with {len(msg.poses)} points', once=True)
    
    def pose_callback(self, msg):
        self.current_pose = msg
    
    def find_lookahead_point(self):
        """Find the lookahead point on the path"""
        if self.global_path is None or self.current_pose is None:
            return None
        
        # Current position
        x = self.current_pose.pose.position.x
        y = self.current_pose.pose.position.y
        
        # Find the point closest to lookahead distance
        min_dist_diff = float('inf')
        lookahead_point = None
        
        for pose in self.global_path.poses:
            px = pose.pose.position.x
            py = pose.pose.position.y
            dist = math.sqrt((px - x)**2 + (py - y)**2)
            
            dist_diff = abs(dist - self.lookahead_distance)
            if dist_diff < min_dist_diff and dist >= self.lookahead_distance * 0.5:
                min_dist_diff = dist_diff
                lookahead_point = (px, py)
        
        return lookahead_point
    
    def compute_steering_angle(self, lookahead_point):
        """Compute steering angle using Pure Pursuit"""
        if lookahead_point is None or self.current_pose is None:
            return 0.0
        
        # Current pose
        x = self.current_pose.pose.position.x
        y = self.current_pose.pose.position.y
        
        # Get yaw from quaternion
        q = self.current_pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        # Transform lookahead point to vehicle frame
        dx = lookahead_point[0] - x
        dy = lookahead_point[1] - y
        
        # Rotate to vehicle frame
        dx_veh = dx * math.cos(-yaw) - dy * math.sin(-yaw)
        dy_veh = dx * math.sin(-yaw) + dy * math.cos(-yaw)
        
        # Compute curvature
        ld = math.sqrt(dx_veh**2 + dy_veh**2)
        if ld < 0.1:
            return 0.0
        
        curvature = 2.0 * dy_veh / (ld * ld)
        
        # Compute steering angle
        steering_angle = math.atan(curvature * self.wheelbase)
        
        # Clamp steering angle
        max_steering = 0.4  # radians (~23 degrees)
        steering_angle = max(-max_steering, min(max_steering, steering_angle))
        
        return steering_angle
    
    def control_loop(self):
        """Main control loop"""
        self.get_logger().info(f'Control loop: pose={self.current_pose is not None}, path={self.global_path is not None}, speed={self.current_speed:.2f}', throttle_duration_sec=1.0)
        
        if self.current_pose is None or self.global_path is None:
            return
        
        # Find lookahead point
        lookahead_point = self.find_lookahead_point()
        
        # Compute steering
        steering_angle = self.compute_steering_angle(lookahead_point)
        
        # Create drive message
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = 'base_link'
        drive_msg.drive.speed = self.current_speed if self.current_speed > 0 else 0.5  # Default speed
        drive_msg.drive.steering_angle = steering_angle
        
        self.drive_pub.publish(drive_msg)
        self.get_logger().info(f'Published drive: speed={drive_msg.drive.speed:.2f}, steering={steering_angle:.3f}', throttle_duration_sec=1.0)

def main(args=None):
    rclpy.init(args=args)
    node = SpeedToDriveNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
