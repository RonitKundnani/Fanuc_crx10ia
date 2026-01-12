#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose, Twist
from dual_arm_cartesian_control.msg import DualArmCommand
import time
import math


class SimpleCartesianTest(Node):
    def __init__(self):
        super().__init__('simple_cartesian_test')
        
        # Publishers for dual-arm command
        self.dual_arm_command_pub = self.create_publisher(
            DualArmCommand, '/dual_arm_coordinator/command', 10)
        
        self.get_logger().info('Simple Cartesian Test Node Started')

    def create_pose(self, x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
        """Create a Pose message"""
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def test_independent_motion(self):
        """Test independent arm motion"""
        self.get_logger().info('=== Testing Independent Motion ===')
        
        # Create dual-arm command
        command = DualArmCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.coordination_mode = 0  # INDEPENDENT
        command.left_target_pose = self.create_pose(0.6, 0.3, 0.9)
        command.right_target_pose = self.create_pose(0.6, -0.3, 0.9)
        command.max_velocity = 0.5
        command.max_acceleration = 1.0
        command.use_velocity_control = False
        
        self.dual_arm_command_pub.publish(command)
        self.get_logger().info('Sent independent motion command')
        time.sleep(3.0)

    def test_mirrored_motion(self):
        """Test mirrored motion"""
        self.get_logger().info('=== Testing Mirrored Motion ===')
        
        # Create dual-arm command
        command = DualArmCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.coordination_mode = 3  # MIRRORED
        command.left_target_pose = self.create_pose(0.5, 0.4, 1.0)
        command.right_target_pose = self.create_pose(0.5, -0.4, 1.0)  # Will be ignored in mirrored mode
        command.max_velocity = 0.3
        command.max_acceleration = 0.8
        command.use_velocity_control = False
        
        self.dual_arm_command_pub.publish(command)
        self.get_logger().info('Sent mirrored motion command')
        time.sleep(3.0)

    def test_relative_motion(self):
        """Test relative motion"""
        self.get_logger().info('=== Testing Relative Motion ===')
        
        # Create dual-arm command
        command = DualArmCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.coordination_mode = 1  # RELATIVE
        command.left_target_pose = self.create_pose(0.7, 0.2, 0.8)
        command.right_target_pose = self.create_pose(0.7, -0.2, 0.8)
        command.max_velocity = 0.4
        command.max_acceleration = 1.0
        command.use_velocity_control = False
        
        self.dual_arm_command_pub.publish(command)
        self.get_logger().info('Sent relative motion command')
        time.sleep(3.0)

    def return_to_home(self):
        """Return both arms to home position"""
        self.get_logger().info('=== Returning to Home Position ===')
        
        command = DualArmCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.coordination_mode = 0  # INDEPENDENT
        command.left_target_pose = self.create_pose(0.5, 0.3, 0.8)
        command.right_target_pose = self.create_pose(0.5, -0.3, 0.8)
        command.max_velocity = 0.3
        command.max_acceleration = 0.5
        command.use_velocity_control = False
        
        self.dual_arm_command_pub.publish(command)
        self.get_logger().info('Returning to home position')
        time.sleep(4.0)

    def run_simple_test(self):
        """Run simple coordination tests"""
        self.get_logger().info('Starting Simple Cartesian Coordination Test')
        self.get_logger().info('=' * 50)
        
        # Wait for system to be ready
        self.get_logger().info('Waiting for system to be ready...')
        time.sleep(3.0)
        
        try:
            # Test 1: Independent motion
            self.test_independent_motion()
            
            # Test 2: Mirrored motion
            self.test_mirrored_motion()
            
            # Test 3: Relative motion
            self.test_relative_motion()
            
            # Return to home
            self.return_to_home()
            
            self.get_logger().info('=' * 50)
            self.get_logger().info('Simple Cartesian coordination test completed!')
            
        except Exception as e:
            self.get_logger().error(f'Test failed with error: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    
    test_node = SimpleCartesianTest()
    
    try:
        test_node.run_simple_test()
        
    except KeyboardInterrupt:
        test_node.get_logger().info('Test interrupted by user')
    
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()