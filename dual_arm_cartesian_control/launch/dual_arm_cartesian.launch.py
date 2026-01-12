#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "controller_type",
            default_value="cartesian",
            description="Controller type: 'joint' or 'cartesian'",
        )
    )

    # Initialize Arguments
    start_rviz = LaunchConfiguration("start_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    controller_type = LaunchConfiguration("controller_type")

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("dual_arm_cartesian_control"), "urdf", "dual_arm_fanuc.urdf.xacro"]
            ),
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    # Controller configuration - choose between joint and Cartesian controllers
    cartesian_controllers = PathJoinSubstitution(
        [
            FindPackageShare("dual_arm_cartesian_control"),
            "config",
            "cartesian_controllers.yaml",
        ]
    )
    
    joint_controllers = PathJoinSubstitution(
        [
            FindPackageShare("dual_arm_cartesian_control"),
            "config",
            "dual_arm_controllers.yaml",
        ]
    )

    # Robot state publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    # ros2_control node with Cartesian controllers
    cartesian_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, cartesian_controllers, {"use_sim_time": use_sim_time}],
        output="both",
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        condition=IfCondition(LaunchConfiguration("controller_type", default="cartesian")),
    )

    # ros2_control node with joint controllers (fallback)
    joint_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, joint_controllers, {"use_sim_time": use_sim_time}],
        output="both",
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        condition=IfCondition(LaunchConfiguration("controller_type", default="joint")),
    )

    # Dual-arm coordinator node
    coordinator_node = Node(
        package="dual_arm_cartesian_control",
        executable="dual_arm_coordinator",
        name="dual_arm_coordinator",
        output="both",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"left_arm_namespace": "left_arm_cartesian_controller"},
            {"right_arm_namespace": "right_arm_cartesian_controller"},
            {"coordination_tolerance": 0.02},
            {"max_relative_velocity": 0.5},
            {"collision_threshold": 0.1},
        ],
    )

    # Spawn joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Spawn Cartesian controllers
    left_cartesian_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_arm_cartesian_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(LaunchConfiguration("controller_type", default="cartesian")),
    )

    right_cartesian_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_arm_cartesian_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(LaunchConfiguration("controller_type", default="cartesian")),
    )

    # Spawn joint controllers (fallback)
    left_joint_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_arm_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(LaunchConfiguration("controller_type", default="joint")),
    )

    right_joint_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_arm_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(LaunchConfiguration("controller_type", default="joint")),
    )

    # RViz
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("dual_arm_cartesian_control"), "config", "dual_arm_cartesian.rviz"]
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(start_rviz),
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # Delay controller spawning to allow ros2_control to start
    delayed_left_controller_spawner = TimerAction(
        period=2.0,
        actions=[left_cartesian_controller_spawner, left_joint_controller_spawner],
    )

    delayed_right_controller_spawner = TimerAction(
        period=3.0,
        actions=[right_cartesian_controller_spawner, right_joint_controller_spawner],
    )

    delayed_coordinator = TimerAction(
        period=4.0,
        actions=[coordinator_node],
    )

    nodes = [
        cartesian_control_node,
        joint_control_node,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        delayed_left_controller_spawner,
        delayed_right_controller_spawner,
        delayed_coordinator,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)