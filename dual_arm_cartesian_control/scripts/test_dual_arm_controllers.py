#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import math


class DualArmControllerTest(Node):
    def __init__(self):
        super().__init__('dual_arm_controller_test')
        
        # Create action clients for both arms
        self.left_arm_client = ActionClient(
            self, FollowJointTrajectory, '/left_arm_controller/follow_joint_trajectory'
        )
        self.right_arm_client = ActionClient(
            self, FollowJointTrajectory, '/right_arm_controller/follow_joint_trajectory'
        )
        
        self.get_logger().info('Waiting for action servers...')
        self.left_arm_client.wait_for_server()
        self.right_arm_client.wait_for_server()
        self.get_logger().info('Action servers ready!')

    def create_trajectory(self, joint_names, positions_list, time_points):
        """Create a joint trajectory message"""
        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names
        
        for i, (positions, time_point) in enumerate(zip(positions_list, time_points)):
            point = JointTrajectoryPoint()
            point.positions = positions
            point.velocities = [0.0] * len(joint_names)
            point.time_from_start.sec = int(time_point)
            point.time_from_start.nanosec = int((time_point - int(time_point)) * 1e9)
            trajectory.points.append(point)
            
        return trajectory

    def test_left_arm_movement(self):
        """Test left arm with a simple movement"""
        self.get_logger().info('Testing left arm movement...')
        
        joint_names = [
            'left_arm_joint_1', 'left_arm_joint_2', 'left_arm_joint_3',
            'left_arm_joint_4', 'left_arm_joint_5', 'left_arm_joint_6'
        ]
        
        # Define waypoints: home -> raised -> home
        positions_list = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # Home position
            [0.5, -0.5, 0.5, 0.0, 0.5, 0.0],  # Raised position
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # Back to home
        ]
        time_points = [2.0, 4.0, 6.0]
        
        trajectory = self.create_trajectory(joint_names, positions_list, time_points)
        
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = trajectory
        
        future = self.left_arm_client.send_goal_async(goal_msg)
        return future

    def test_right_arm_movement(self):
        """Test right arm with a simple movement"""
        self.get_logger().info('Testing right arm movement...')
        
        joint_names = [
            'right_arm_joint_1', 'right_arm_joint_2', 'right_arm_joint_3',
            'right_arm_joint_4', 'right_arm_joint_5', 'right_arm_joint_6'
        ]
        
        # Define waypoints: home -> different raised position -> home
        positions_list = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],   # Home position
            [-0.5, -0.5, 0.5, 0.0, 0.5, 0.0], # Raised position (opposite direction)
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],   # Back to home
        ]
        time_points = [2.0, 4.0, 6.0]
        
        trajectory = self.create_trajectory(joint_names, positions_list, time_points)
        
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = trajectory
        
        future = self.right_arm_client.send_goal_async(goal_msg)
        return future

    def test_coordinated_movement(self):
        """Test both arms moving simultaneously"""
        self.get_logger().info('Testing coordinated movement...')
        
        # Send goals to both arms simultaneously
        left_future = self.test_left_arm_movement()
        right_future = self.test_right_arm_movement()
        
        return left_future, right_future


def main(args=None):
    rclpy.init(args=args)
    
    test_node = DualArmControllerTest()
    
    try:
        # Test individual arm movements
        test_node.get_logger().info('Starting dual arm controller test...')
        
        # Test coordinated movement
        left_future, right_future = test_node.test_coordinated_movement()
        
        # Wait for both arms to complete
        rclpy.spin_until_future_complete(test_node, left_future)
        rclpy.spin_until_future_complete(test_node, right_future)
        
        test_node.get_logger().info('Dual arm test completed!')
        
    except KeyboardInterrupt:
        test_node.get_logger().info('Test interrupted by user')
    
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()