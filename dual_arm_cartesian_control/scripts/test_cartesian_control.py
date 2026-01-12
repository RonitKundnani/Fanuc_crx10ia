#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose, Twist
from dual_arm_cartesian_control.msg import DualArmCommand, DualArmStatus
from dual_arm_cartesian_control.srv import PlanCoordinatedMotion
from dual_arm_cartesian_control.action import CoordinatedCartesianMotion
import time
import math


class CartesianControlTest(Node):
    def __init__(self):
        super().__init__('cartesian_control_test')
        
        # Publishers for individual arm control
        self.left_pose_pub = self.create_publisher(
            PoseStamped, '/left_arm_cartesian_controller/pose_command', 10)
        self.right_pose_pub = self.create_publisher(
            PoseStamped, '/right_arm_cartesian_controller/pose_command', 10)
        self.left_velocity_pub = self.create_publisher(
            TwistStamped, '/left_arm_cartesian_controller/velocity_command', 10)
        self.right_velocity_pub = self.create_publisher(
            TwistStamped, '/right_arm_cartesian_controller/velocity_command', 10)
        
        # Publisher for coordinated control
        self.dual_arm_command_pub = self.create_publisher(
            DualArmCommand, '/dual_arm_coordinator/command', 10)
        
        # Subscribers
        self.left_pose_sub = self.create_subscription(
            PoseStamped, '/left_arm_cartesian_controller/current_pose', 
            self.left_pose_callback, 10)
        self.right_pose_sub = self.create_subscription(
            PoseStamped, '/right_arm_cartesian_controller/current_pose', 
            self.right_pose_callback, 10)
        self.status_sub = self.create_subscription(
            DualArmStatus, '/dual_arm_coordinator/status', 
            self.status_callback, 10)
        
        # Service client
        self.planning_client = self.create_client(
            PlanCoordinatedMotion, '/dual_arm_coordinator/plan_coordinated_motion')
        
        # Action client
        self.coordinated_action_client = ActionClient(
            self, CoordinatedCartesianMotion, '/dual_arm_coordinator/coordinated_motion')
        
        # State variables
        self.left_current_pose = None
        self.right_current_pose = None
        self.system_status = None
        
        self.get_logger().info('Cartesian Control Test Node Started')

    def left_pose_callback(self, msg):
        self.left_current_pose = msg.pose

    def right_pose_callback(self, msg):
        self.right_current_pose = msg.pose

    def status_callback(self, msg):
        self.system_status = msg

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

    def create_twist(self, vx, vy, vz, wx=0.0, wy=0.0, wz=0.0):
        """Create a Twist message"""
        twist = Twist()
        twist.linear.x = vx
        twist.linear.y = vy
        twist.linear.z = vz
        twist.angular.x = wx
        twist.angular.y = wy
        twist.angular.z = wz
        return twist

    def test_individual_pose_control(self):
        """Test individual arm pose control"""
        self.get_logger().info('=== Testing Individual Pose Control ===')
        
        # Create target poses
        left_target = PoseStamped()
        left_target.header.stamp = self.get_clock().now().to_msg()
        left_target.header.frame_id = 'base_platform'
        left_target.pose = self.create_pose(0.5, 0.3, 0.8)
        
        right_target = PoseStamped()
        right_target.header.stamp = self.get_clock().now().to_msg()
        right_target.header.frame_id = 'base_platform'
        right_target.pose = self.create_pose(0.5, -0.3, 0.8)
        
        # Send commands
        self.get_logger().info('Sending pose commands to both arms...')
        self.left_pose_pub.publish(left_target)
        self.right_pose_pub.publish(right_target)
        
        # Wait for motion to complete
        time.sleep(5.0)
        
        self.get_logger().info('Individual pose control test completed')

    def test_velocity_control(self):
        """Test velocity control"""
        self.get_logger().info('=== Testing Velocity Control ===')
        
        # Create circular motion
        duration = 10.0  # seconds
        radius = 0.1     # meters
        frequency = 0.2  # Hz
        
        start_time = time.time()
        
        while (time.time() - start_time) < duration:
            t = time.time() - start_time
            
            # Circular velocity for left arm
            left_velocity = TwistStamped()
            left_velocity.header.stamp = self.get_clock().now().to_msg()
            left_velocity.twist = self.create_twist(
                -radius * 2 * math.pi * frequency * math.sin(2 * math.pi * frequency * t),
                radius * 2 * math.pi * frequency * math.cos(2 * math.pi * frequency * t),
                0.0
            )
            
            # Opposite circular velocity for right arm
            right_velocity = TwistStamped()
            right_velocity.header.stamp = self.get_clock().now().to_msg()
            right_velocity.twist = self.create_twist(
                radius * 2 * math.pi * frequency * math.sin(2 * math.pi * frequency * t),
                radius * 2 * math.pi * frequency * math.cos(2 * math.pi * frequency * t),
                0.0
            )
            
            self.left_velocity_pub.publish(left_velocity)
            self.right_velocity_pub.publish(right_velocity)
            
            time.sleep(0.05)  # 20 Hz
        
        # Stop motion
        stop_velocity = TwistStamped()
        stop_velocity.header.stamp = self.get_clock().now().to_msg()
        stop_velocity.twist = self.create_twist(0.0, 0.0, 0.0)
        
        self.left_velocity_pub.publish(stop_velocity)
        self.right_velocity_pub.publish(stop_velocity)
        
        self.get_logger().info('Velocity control test completed')

    def test_coordinated_motion(self):
        """Test coordinated dual-arm motion"""
        self.get_logger().info('=== Testing Coordinated Motion ===')
        
        # Test different coordination modes
        modes = [
            (0, "INDEPENDENT"),
            (1, "RELATIVE"),
            (2, "COOPERATIVE"),
            (3, "MIRRORED")
        ]
        
        for mode_id, mode_name in modes:
            self.get_logger().info(f'Testing {mode_name} mode...')
            
            # Create dual-arm command
            command = DualArmCommand()
            command.coordination_mode = mode_id
            command.left_target_pose = self.create_pose(0.6, 0.2, 0.9)
            command.right_target_pose = self.create_pose(0.6, -0.2, 0.9)
            
            self.dual_arm_command_pub.publish(command)
            time.sleep(3.0)
            
            # Return to home position
            home_command = DualArmCommand()
            home_command.coordination_mode = mode_id
            home_command.left_target_pose = self.create_pose(0.5, 0.3, 0.8)
            home_command.right_target_pose = self.create_pose(0.5, -0.3, 0.8)
            
            self.dual_arm_command_pub.publish(home_command)
            time.sleep(3.0)
        
        self.get_logger().info('Coordinated motion test completed')

    def test_planning_service(self):
        """Test motion planning service"""
        self.get_logger().info('=== Testing Planning Service ===')
        
        if not self.planning_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Planning service not available')
            return
        
        # Create planning request
        request = PlanCoordinatedMotion.Request()
        request.left_target_pose = self.create_pose(0.7, 0.4, 1.0)
        request.right_target_pose = self.create_pose(0.7, -0.4, 1.0)
        request.duration = 5.0
        
        # Call service
        future = self.planning_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            response = future.result()
            if response.success:
                self.get_logger().info(f'Planning successful: {response.message}')
                self.get_logger().info(f'Trajectory length: {response.trajectory_length}')
            else:
                self.get_logger().error(f'Planning failed: {response.message}')
        else:
            self.get_logger().error('Planning service call failed')

    def test_coordinated_action(self):
        """Test coordinated motion action"""
        self.get_logger().info('=== Testing Coordinated Action ===')
        
        if not self.coordinated_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Coordinated action server not available')
            return
        
        # Create action goal
        goal = CoordinatedCartesianMotion.Goal()
        goal.coordination_mode = 1  # RELATIVE mode
        goal.command.coordination_mode = 1
        goal.command.left_target_pose = self.create_pose(0.4, 0.5, 1.1)
        goal.command.right_target_pose = self.create_pose(0.4, -0.5, 1.1)
        
        # Send goal
        self.get_logger().info('Sending coordinated action goal...')
        future = self.coordinated_action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Action goal rejected')
            return
        
        self.get_logger().info('Action goal accepted, waiting for result...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        
        result = result_future.result().result
        if result.success:
            self.get_logger().info('Coordinated action completed successfully')
        else:
            self.get_logger().error('Coordinated action failed')

    def print_current_status(self):
        """Print current system status"""
        self.get_logger().info('=== Current System Status ===')
        
        if self.left_current_pose:
            self.get_logger().info(f'Left arm pose: [{self.left_current_pose.position.x:.3f}, '
                                  f'{self.left_current_pose.position.y:.3f}, '
                                  f'{self.left_current_pose.position.z:.3f}]')
        
        if self.right_current_pose:
            self.get_logger().info(f'Right arm pose: [{self.right_current_pose.position.x:.3f}, '
                                  f'{self.right_current_pose.position.y:.3f}, '
                                  f'{self.right_current_pose.position.z:.3f}]')
        
        if self.system_status:
            mode_names = ["INDEPENDENT", "RELATIVE", "COOPERATIVE", "MIRRORED"]
            mode_name = mode_names[self.system_status.coordination_mode] if self.system_status.coordination_mode < len(mode_names) else "UNKNOWN"
            self.get_logger().info(f'Coordination mode: {mode_name}')

    def run_comprehensive_test(self):
        """Run all tests"""
        self.get_logger().info('Starting Comprehensive Cartesian Control Test')
        self.get_logger().info('=' * 60)
        
        # Wait for system to be ready
        self.get_logger().info('Waiting for system to be ready...')
        time.sleep(3.0)
        
        try:
            # Test 1: Individual pose control
            self.test_individual_pose_control()
            time.sleep(2.0)
            
            # Test 2: Velocity control
            self.test_velocity_control()
            time.sleep(2.0)
            
            # Test 3: Coordinated motion
            self.test_coordinated_motion()
            time.sleep(2.0)
            
            # Test 4: Planning service
            self.test_planning_service()
            time.sleep(2.0)
            
            # Test 5: Coordinated action
            self.test_coordinated_action()
            time.sleep(2.0)
            
            # Print final status
            self.print_current_status()
            
            self.get_logger().info('=' * 60)
            self.get_logger().info('Comprehensive Cartesian control test completed successfully!')
            
        except Exception as e:
            self.get_logger().error(f'Test failed with error: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    
    test_node = CartesianControlTest()
    
    try:
        test_node.run_comprehensive_test()
        
        # Keep node alive to see final status
        time.sleep(3)
        test_node.print_current_status()
        
    except KeyboardInterrupt:
        test_node.get_logger().info('Test interrupted by user')
    
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()