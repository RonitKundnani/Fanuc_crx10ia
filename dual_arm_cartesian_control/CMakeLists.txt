cmake_minimum_required(VERSION 3.8)
project(dual_arm_cartesian_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(controller_manager REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(fanuc_crx10ia_support REQUIRED)
find_package(fanuc_crx10ia_moveit_config REQUIRED)

# Generate custom messages, services, and actions
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DualArmCommand.msg"
  "msg/DualArmStatus.msg"
  "srv/PlanCoordinatedMotion.srv"
  "action/CoordinatedCartesianMotion.action"
  DEPENDENCIES geometry_msgs std_msgs trajectory_msgs
)

# Include directories
include_directories(include)

# Build Jacobian solver library
add_library(jacobian_solver src/jacobian_solver.cpp)
target_include_directories(jacobian_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(jacobian_solver
  rclcpp
  geometry_msgs
  kdl_parser
  Eigen3
)

# Build Cartesian controller
add_library(cartesian_controller src/cartesian_controller.cpp)
target_include_directories(cartesian_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(cartesian_controller jacobian_solver)
ament_target_dependencies(cartesian_controller
  rclcpp
  rclcpp_action
  controller_interface
  hardware_interface
  realtime_tools
  geometry_msgs
  sensor_msgs
  control_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
)

# Build dual-arm coordinator executable
add_executable(dual_arm_coordinator src/dual_arm_coordinator_simple.cpp)
target_include_directories(dual_arm_coordinator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(dual_arm_coordinator
  rclcpp
  rclcpp_action
  geometry_msgs
  sensor_msgs
  tf2_ros
  tf2_geometry_msgs
)

# Link against generated interfaces
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(cartesian_controller "${cpp_typesupport_target}")
target_link_libraries(dual_arm_coordinator "${cpp_typesupport_target}")

# Create controller plugin
pluginlib_export_plugin_description_file(controller_interface cartesian_controller_plugin.xml)

# Install libraries and executables
install(TARGETS jacobian_solver cartesian_controller dual_arm_coordinator
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install directories
install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

# Install Python scripts as executables
install(PROGRAMS
  scripts/test_dual_arm_controllers.py
  scripts/comprehensive_test.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
