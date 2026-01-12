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

    # Initialize Arguments
    start_rviz = LaunchConfiguration("start_rviz")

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

    # Controller configuration - use joint controllers for now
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
        parameters=[robot_description],
    )

    # ros2_control node with joint controllers
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, joint_controllers],
        output="both",
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
    )

    # Dual-arm coordinator node
    coordinator_node = Node(
        package="dual_arm_cartesian_control",
        executable="dual_arm_coordinator",
        name="dual_arm_coordinator",
        output="both",
        parameters=[
            {"left_arm_namespace": "left_arm_controller"},
            {"right_arm_namespace": "right_arm_controller"},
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

    # Spawn joint controllers
    left_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_arm_controller", "--controller-manager", "/controller_manager"],
    )

    right_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_arm_controller", "--controller-manager", "/controller_manager"],
    )

    # RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(start_rviz),
    )

    # Delay controller spawning to allow ros2_control to start
    delayed_left_controller_spawner = TimerAction(
        period=2.0,
        actions=[left_controller_spawner],
    )

    delayed_right_controller_spawner = TimerAction(
        period=3.0,
        actions=[right_controller_spawner],
    )

    delayed_coordinator = TimerAction(
        period=4.0,
        actions=[coordinator_node],
    )

    nodes = [
        control_node,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        delayed_left_controller_spawner,
        delayed_right_controller_spawner,
        delayed_coordinator,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)