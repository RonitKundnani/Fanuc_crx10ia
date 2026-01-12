import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except Exception as e:
        print(f"Error loading {absolute_file_path}: {e}")
        return None


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation time",
        )
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    # Get package paths
    moveit_config_pkg = get_package_share_directory("fanuc_crx10ia_moveit_config")
    support_pkg = get_package_share_directory("fanuc_crx10ia_support")

    # Load URDF
    urdf_file = os.path.join(support_pkg, "urdf", "crx10ial.urdf")
    with open(urdf_file, "r") as f:
        robot_description_content = f.read()

    robot_description = {"robot_description": robot_description_content}

    # Load SRDF
    srdf_file = os.path.join(moveit_config_pkg, "config", "fanuc_crx10ia.srdf")
    with open(srdf_file, "r") as f:
        robot_description_semantic_content = f.read()

    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    # Load kinematics yaml
    kinematics_yaml = load_yaml("fanuc_crx10ia_moveit_config", "config/kinematics.yaml")
    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    # Load joint limits yaml
    joint_limits_yaml = load_yaml("fanuc_crx10ia_moveit_config", "config/joint_limits.yaml")
    robot_description_planning = {"robot_description_planning": joint_limits_yaml}

    # Load OMPL planning yaml
    ompl_planning_yaml = load_yaml("fanuc_crx10ia_moveit_config", "config/ompl_planning.yaml")

    # Load controllers yaml
    moveit_controllers_yaml = load_yaml("fanuc_crx10ia_moveit_config", "config/moveit_controllers.yaml")

    # ros2_controllers yaml path
    ros2_controllers_yaml = os.path.join(moveit_config_pkg, "config", "ros2_controllers.yaml")

    # RViz config
    rviz_config_file = os.path.join(moveit_config_pkg, "config", "moveit.rviz")

    # Planning configuration
    planning_pipelines_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl_planning_yaml,
    }

    # Trajectory execution config
    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    # Planning scene monitor config
    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    # ros2_control node
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2_controllers_yaml],
        output="screen",
    )

    # Joint State Broadcaster spawner
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        output="screen",
    )

    # Manipulator Controller spawner
    manipulator_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["manipulator_controller", "-c", "/controller_manager"],
        output="screen",
    )

    # Delay manipulator controller after joint state broadcaster
    delay_manipulator_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[manipulator_controller_spawner],
        )
    )

    # Move Group Node
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipelines_config,
            trajectory_execution,
            planning_scene_monitor_parameters,
            moveit_controllers_yaml,
            {"use_sim_time": use_sim_time},
        ],
    )

    # Delay move_group after controller is spawned
    delay_move_group = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[move_group_node],
        )
    )

    # RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines_config,
            {"use_sim_time": use_sim_time},
        ],
    )

    nodes = [
        robot_state_publisher_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        delay_manipulator_controller,
        delay_move_group,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
