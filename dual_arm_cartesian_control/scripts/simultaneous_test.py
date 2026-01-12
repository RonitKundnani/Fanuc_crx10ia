#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import threading
import time


class SimultaneousDualArmTest(Node):
    def __init__(self):
        super().__init__('simultaneous_dual_arm_test')
        
        # Action clients
        self.left_arm_client = ActionClient(
            self, FollowJointTrajectory, '/left_arm_controller/follow_joint_trajectory'
        )
        self.right_arm_client = ActionClient(
            self, FollowJointTrajectory, '/right_arm_controller/follow_joint_trajectory'
        )
        
        self.get_logger().info('Simultaneous Dual Arm Test Node Started')

    def create_wave_trajectory(self, joint_names, arm_prefix):
        """Create a wave-like trajectory"""
        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names
        
        # Define wave motion points
        points = []
        
        # Point 1: Start position
        point1 = JointTrajectoryPoint()
        point1.positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        point1.velocities = [0.0] * 6
        point1.time_from_start.sec = 0
        points.append(point1)
        
        # Point 2: Wave up
        point2 = JointTrajectoryPoint()
        if arm_prefix == 'left':
            point2.positions = [0.3, -0.5, 0.3, 0.0, 0.5, 0.2]
        else:  # right arm
            point2.positions = [-0.3, -0.5, 0.3, 0.0, 0.5, -0.2]
        point2.velocities = [0.0] * 6
        point2.time_from_start.sec = 2
        points.append(point2)
        
        # Point 3: Wave middle
        point3 = JointTrajectoryPoint()
        if arm_prefix == 'left':
            point3.positions = [0.6, -0.3, 0.1, 0.0, 0.3, 0.4]
        else:  # right arm
            point3.positions = [-0.6, -0.3, 0.1, 0.0, 0.3, -0.4]
        point3.velocities = [0.0] * 6
        point3.time_from_start.sec = 4
        points.append(point3)
        
        # Point 4: Wave down
        point4 = JointTrajectoryPoint()
        if arm_prefix == 'left':
            point4.positions = [0.2, -0.7, 0.5, 0.0, 0.1, 0.1]
        else:  # right arm
            point4.positions = [-0.2, -0.7, 0.5, 0.0, 0.1, -0.1]
        point4.velocities = [0.0] * 6
        point4.time_from_start.sec = 6
        points.append(point4)
        
        # Point 5: Return to start
        point5 = JointTrajectoryPoint()
        point5.positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        point5.velocities = [0.0] * 6
        point5.time_from_start.sec = 8
        points.append(point5)
        
        trajectory.points = points
        return trajectory

    def test_simultaneous_motion(self):
        """Test both arms moving simultaneously"""
        self.get_logger().info('=== TESTING SIMULTANEOUS DUAL ARM MOTION ===')
        
        # Wait for action servers
        self.get_logger().info('Waiting for action servers...')
        self.left_arm_client.wait_for_server()
        self.right_arm_client.wait_for_server()
        self.get_logger().info('Action servers ready!')
        
        # Create trajectories
        left_joint_names = [
            'left_arm_joint_1', 'left_arm_joint_2', 'left_arm_joint_3',
            'left_arm_joint_4', 'left_arm_joint_5', 'left_arm_joint_6'
        ]
        right_joint_names = [
            'right_arm_joint_1', 'right_arm_joint_2', 'right_arm_joint_3',
            'right_arm_joint_4', 'right_arm_joint_5', 'right_arm_joint_6'
        ]
        
        left_trajectory = self.create_wave_trajectory(left_joint_names, 'left')
        right_trajectory = self.create_wave_trajectory(right_joint_names, 'right')
        
        # Create goals
        left_goal = FollowJointTrajectory.Goal()
        left_goal.trajectory = left_trajectory
        
        right_goal = FollowJointTrajectory.Goal()
        right_goal.trajectory = right_trajectory
        
        # Send goals simultaneously
        self.get_logger().info('Sending simultaneous goals to both arms...')
        left_future = self.left_arm_client.send_goal_async(left_goal)
        right_future = self.right_arm_client.send_goal_async(right_goal)
        
        # Wait for both to complete
        self.get_logger().info('Executing synchronized wave motion...')
        rclpy.spin_until_future_complete(self, left_future)
        rclpy.spin_until_future_complete(self, right_future)
        
        # Get goal handles and wait for execution
        left_goal_handle = left_future.result()
        right_goal_handle = right_future.result()
        
        if left_goal_handle.accepted and right_goal_handle.accepted:
            self.get_logger().info('Both goals accepted! Executing...')
            
            # Wait for execution to complete
            left_result_future = left_goal_handle.get_result_async()
            right_result_future = right_goal_handle.get_result_async()
            
            rclpy.spin_until_future_complete(self, left_result_future)
            rclpy.spin_until_future_complete(self, right_result_future)
            
            self.get_logger().info('Simultaneous motion completed successfully!')
        else:
            self.get_logger().error('One or both goals were rejected')

    def run_test(self):
        """Run the simultaneous test"""
        try:
            self.test_simultaneous_motion()
        except Exception as e:
            self.get_logger().error(f'Test failed: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    
    test_node = SimultaneousDualArmTest()
    
    try:
        test_node.run_test()
    except KeyboardInterrupt:
        test_node.get_logger().info('Test interrupted by user')
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()