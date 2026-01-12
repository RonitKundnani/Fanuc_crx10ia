#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
import time


class ComprehensiveDualArmTest(Node):
    def __init__(self):
        super().__init__('comprehensive_dual_arm_test')
        
        # Action clients
        self.left_arm_client = ActionClient(
            self, FollowJointTrajectory, '/left_arm_controller/follow_joint_trajectory'
        )
        self.right_arm_client = ActionClient(
            self, FollowJointTrajectory, '/right_arm_controller/follow_joint_trajectory'
        )
        
        # Service clients
        self.list_controllers_client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )
        self.list_hardware_client = self.create_client(
            ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces'
        )
        
        # Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        
        self.latest_joint_state = None
        
        self.get_logger().info('Comprehensive Dual Arm Test Node Started')

    def joint_state_callback(self, msg):
        """Store latest joint state"""
        self.latest_joint_state = msg

    def test_services(self):
        """Test all available services"""
        self.get_logger().info('=== TESTING SERVICES ===')
        
        # Test list controllers
        if self.list_controllers_client.wait_for_service(timeout_sec=5.0):
            request = ListControllers.Request()
            future = self.list_controllers_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            
            if future.result() is not None:
                controllers = future.result().controller
                self.get_logger().info(f'Found {len(controllers)} controllers:')
                for controller in controllers:
                    self.get_logger().info(f'  - {controller.name}: {controller.state} ({controller.type})')
            else:
                self.get_logger().error('Failed to call list_controllers service')
        
        # Test list hardware interfaces
        if self.list_hardware_client.wait_for_service(timeout_sec=5.0):
            request = ListHardwareInterfaces.Request()
            future = self.list_hardware_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            
            if future.result() is not None:
                result = future.result()
                self.get_logger().info(f'Found {len(result.command_interfaces)} command interfaces')
                self.get_logger().info(f'Found {len(result.state_interfaces)} state interfaces')
            else:
                self.get_logger().error('Failed to call list_hardware_interfaces service')

    def test_topics(self):
        """Test topic subscriptions"""
        self.get_logger().info('=== TESTING TOPICS ===')
        
        # Wait for joint state message
        timeout = 5.0
        start_time = time.time()
        while self.latest_joint_state is None and (time.time() - start_time) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        
        if self.latest_joint_state:
            self.get_logger().info('Joint States received:')
            for i, name in enumerate(self.latest_joint_state.name):
                pos = self.latest_joint_state.position[i]
                vel = self.latest_joint_state.velocity[i]
                self.get_logger().info(f'  {name}: pos={pos:.3f}, vel={vel:.3f}')
        else:
            self.get_logger().error('No joint state messages received')

    def create_test_trajectory(self, joint_names, target_positions, duration=3.0):
        """Create a test trajectory"""
        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names
        
        # Start position (current)
        point1 = JointTrajectoryPoint()
        point1.positions = [0.0] * len(joint_names)
        point1.velocities = [0.0] * len(joint_names)
        point1.time_from_start.sec = 0
        point1.time_from_start.nanosec = 0
        
        # Target position
        point2 = JointTrajectoryPoint()
        point2.positions = target_positions
        point2.velocities = [0.0] * len(joint_names)
        point2.time_from_start.sec = int(duration)
        point2.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        
        # Return to start
        point3 = JointTrajectoryPoint()
        point3.positions = [0.0] * len(joint_names)
        point3.velocities = [0.0] * len(joint_names)
        point3.time_from_start.sec = int(duration * 2)
        point3.time_from_start.nanosec = int(((duration * 2) - int(duration * 2)) * 1e9)
        
        trajectory.points = [point1, point2, point3]
        return trajectory

    def test_actions(self):
        """Test action servers"""
        self.get_logger().info('=== TESTING ACTIONS ===')
        
        # Wait for action servers
        self.get_logger().info('Waiting for action servers...')
        self.left_arm_client.wait_for_server()
        self.right_arm_client.wait_for_server()
        self.get_logger().info('Action servers ready!')
        
        # Test left arm
        self.get_logger().info('Testing left arm action...')
        left_joint_names = [
            'left_arm_joint_1', 'left_arm_joint_2', 'left_arm_joint_3',
            'left_arm_joint_4', 'left_arm_joint_5', 'left_arm_joint_6'
        ]
        left_target = [0.3, -0.2, 0.1, 0.0, 0.2, 0.1]
        left_trajectory = self.create_test_trajectory(left_joint_names, left_target)
        
        left_goal = FollowJointTrajectory.Goal()
        left_goal.trajectory = left_trajectory
        
        left_future = self.left_arm_client.send_goal_async(left_goal)
        
        # Test right arm
        self.get_logger().info('Testing right arm action...')
        right_joint_names = [
            'right_arm_joint_1', 'right_arm_joint_2', 'right_arm_joint_3',
            'right_arm_joint_4', 'right_arm_joint_5', 'right_arm_joint_6'
        ]
        right_target = [-0.3, -0.2, 0.1, 0.0, 0.2, -0.1]
        right_trajectory = self.create_test_trajectory(right_joint_names, right_target)
        
        right_goal = FollowJointTrajectory.Goal()
        right_goal.trajectory = right_trajectory
        
        right_future = self.right_arm_client.send_goal_async(right_goal)
        
        # Wait for both to complete
        self.get_logger().info('Waiting for both arms to complete...')
        rclpy.spin_until_future_complete(self, left_future)
        rclpy.spin_until_future_complete(self, right_future)
        
        self.get_logger().info('Both arms completed their trajectories!')

    def run_comprehensive_test(self):
        """Run all tests"""
        self.get_logger().info('Starting Comprehensive Dual Arm Test')
        self.get_logger().info('=' * 50)
        
        try:
            # Test 1: Services
            self.test_services()
            time.sleep(1)
            
            # Test 2: Topics
            self.test_topics()
            time.sleep(1)
            
            # Test 3: Actions
            self.test_actions()
            
            self.get_logger().info('=' * 50)
            self.get_logger().info('Comprehensive test completed successfully!')
            
        except Exception as e:
            self.get_logger().error(f'Test failed with error: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    
    test_node = ComprehensiveDualArmTest()
    
    try:
        test_node.run_comprehensive_test()
        
        # Keep node alive for a bit to see final joint states
        time.sleep(2)
        test_node.test_topics()
        
    except KeyboardInterrupt:
        test_node.get_logger().info('Test interrupted by user')
    
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()