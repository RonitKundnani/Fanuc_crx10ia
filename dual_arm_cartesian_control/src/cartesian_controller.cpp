#include "dual_arm_cartesian_control/cartesian_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace dual_arm_cartesian_control
{

CartesianController::CartesianController()
  : controller_interface::ControllerInterface(),
    control_mode_(ControlMode::IDLE)
{
}

controller_interface::InterfaceConfiguration 
CartesianController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto& joint_name : joint_names_) {
    config.names.push_back(joint_name + "/position");
  }
  
  return config;
}

controller_interface::InterfaceConfiguration 
CartesianController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto& joint_name : joint_names_) {
    config.names.push_back(joint_name + "/position");
    config.names.push_back(joint_name + "/velocity");
  }
  
  return config;
}

controller_interface::CallbackReturn CartesianController::on_init()
{
  try {
    // Declare parameters
    get_node()->declare_parameter("arm_prefix", "");
    get_node()->declare_parameter("joint_names", std::vector<std::string>());
    get_node()->declare_parameter("base_link", "");
    get_node()->declare_parameter("tip_link", "");
    get_node()->declare_parameter("control_rate", 100.0);
    get_node()->declare_parameter("position_tolerance", 0.01);
    get_node()->declare_parameter("orientation_tolerance", 0.1);
    get_node()->declare_parameter("velocity_limit", 1.0);
    get_node()->declare_parameter("kp_position", 10.0);
    get_node()->declare_parameter("kp_orientation", 5.0);
    get_node()->declare_parameter("kd_position", 1.0);
    get_node()->declare_parameter("kd_orientation", 0.5);
    
    // Get parameters
    arm_prefix_ = get_node()->get_parameter("arm_prefix").as_string();
    joint_names_ = get_node()->get_parameter("joint_names").as_string_array();
    base_link_ = get_node()->get_parameter("base_link").as_string();
    tip_link_ = get_node()->get_parameter("tip_link").as_string();
    control_rate_ = get_node()->get_parameter("control_rate").as_double();
    position_tolerance_ = get_node()->get_parameter("position_tolerance").as_double();
    orientation_tolerance_ = get_node()->get_parameter("orientation_tolerance").as_double();
    velocity_limit_ = get_node()->get_parameter("velocity_limit").as_double();
    kp_position_ = get_node()->get_parameter("kp_position").as_double();
    kp_orientation_ = get_node()->get_parameter("kp_orientation").as_double();
    kd_position_ = get_node()->get_parameter("kd_position").as_double();
    kd_orientation_ = get_node()->get_parameter("kd_orientation").as_double();
    
    if (joint_names_.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(), "joint_names parameter is empty");
      return controller_interface::CallbackReturn::ERROR;
    }
    
    // Initialize state vectors
    current_joint_positions_.resize(joint_names_.size());
    current_joint_velocities_.resize(joint_names_.size());
    command_joint_positions_.resize(joint_names_.size());
    
    RCLCPP_INFO(get_node()->get_logger(), 
                "CartesianController initialized for arm: %s", arm_prefix_.c_str());
    
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  try {
    // Get robot description
    std::string robot_description;
    if (!get_node()->get_parameter("robot_description", robot_description)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter");
      return controller_interface::CallbackReturn::ERROR;
    }
    
    // Initialize Jacobian solver
    jacobian_solver_ = std::make_unique<JacobianSolver>(
      robot_description, base_link_, tip_link_);
    
    // Create publishers and subscribers
    pose_command_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/pose_command", 10,
      std::bind(&CartesianController::poseCommandCallback, this, std::placeholders::_1));
    
    velocity_command_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
      "~/velocity_command", 10,
      std::bind(&CartesianController::velocityCommandCallback, this, std::placeholders::_1));
    
    // Create publishers using the node interface
    auto pose_pub = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>("~/current_pose", 10);
    current_pose_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(pose_pub);
    
    auto joint_pub = get_node()->create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 10);
    joint_state_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(joint_pub);
    
    // Create action server
    action_server_ = rclcpp_action::create_server<CartesianMotionAction>(
      get_node(),
      "~/cartesian_motion",
      std::bind(&CartesianController::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&CartesianController::handleCancel, this, std::placeholders::_1),
      std::bind(&CartesianController::handleAccepted, this, std::placeholders::_1));
    
    RCLCPP_INFO(get_node()->get_logger(), "CartesianController configured successfully");
    
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during configure: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  // Initialize command interfaces with current positions
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto pos_value = state_interfaces_[i * 2].get_optional();
    if (pos_value.has_value()) {
      command_joint_positions_[i] = pos_value.value();
    } else {
      command_joint_positions_[i] = 0.0;
    }
  }
  
  control_mode_ = ControlMode::IDLE;
  
  RCLCPP_INFO(get_node()->get_logger(), "CartesianController activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianController::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  control_mode_ = ControlMode::IDLE;
  RCLCPP_INFO(get_node()->get_logger(), "CartesianController deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type CartesianController::update(
  const rclcpp::Time& time, const rclcpp::Duration& period)
{
  // Update current state
  if (!updateCurrentState()) {
    return controller_interface::return_type::ERROR;
  }
  
  // Execute control based on current mode
  switch (control_mode_) {
    case ControlMode::POSE_CONTROL:
      if (!computePoseControl(period)) {
        RCLCPP_WARN(get_node()->get_logger(), "Pose control computation failed");
      }
      break;
      
    case ControlMode::VELOCITY_CONTROL:
      if (!computeVelocityControl(period)) {
        RCLCPP_WARN(get_node()->get_logger(), "Velocity control computation failed");
      }
      break;
      
    case ControlMode::TRAJECTORY_FOLLOWING:
      // Handled by action server thread
      break;
      
    case ControlMode::IDLE:
    default:
      // Hold current position
      break;
  }
  
  // Apply commands to hardware interfaces
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    if (!command_interfaces_[i].set_value(command_joint_positions_[i])) {
      RCLCPP_WARN(get_node()->get_logger(), "Failed to set command for joint %zu", i);
    }
  }
  
  // Publish current state
  if (current_pose_publisher_->trylock()) {
    current_pose_publisher_->msg_.header.stamp = time;
    current_pose_publisher_->msg_.header.frame_id = base_link_;
    current_pose_publisher_->msg_.pose = current_pose_;
    current_pose_publisher_->unlockAndPublish();
  }
  
  if (joint_state_publisher_->trylock()) {
    joint_state_publisher_->msg_.header.stamp = time;
    joint_state_publisher_->msg_.name = joint_names_;
    joint_state_publisher_->msg_.position = current_joint_positions_;
    joint_state_publisher_->msg_.velocity = current_joint_velocities_;
    joint_state_publisher_->unlockAndPublish();
  }
  
  return controller_interface::return_type::OK;
}

bool CartesianController::updateCurrentState()
{
  // Read joint positions and velocities
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto pos_value = state_interfaces_[i * 2].get_optional();
    auto vel_value = state_interfaces_[i * 2 + 1].get_optional();
    
    if (pos_value.has_value() && vel_value.has_value()) {
      current_joint_positions_[i] = pos_value.value();
      current_joint_velocities_[i] = vel_value.value();
    } else {
      RCLCPP_WARN(get_node()->get_logger(), "Failed to read state for joint %zu", i);
      return false;
    }
  }
  
  // Compute current end-effector pose
  return jacobian_solver_->computeForwardKinematics(current_joint_positions_, current_pose_);
}

bool CartesianController::computePoseControl(const rclcpp::Duration& period)
{
  // Get latest pose command
  geometry_msgs::msg::PoseStamped* pose_command = pose_command_buffer_.readFromRT();
  if (pose_command) {
    target_pose_ = pose_command->pose;
  }
  
  // Check if goal is reached
  if (isGoalReached(target_pose_, current_pose_)) {
    control_mode_ = ControlMode::IDLE;
    return true;
  }
  
  // Compute pose error
  geometry_msgs::msg::Twist pose_error = computePoseError(target_pose_, current_pose_);
  
  // Apply PD control
  geometry_msgs::msg::Twist control_twist;
  control_twist.linear.x = kp_position_ * pose_error.linear.x;
  control_twist.linear.y = kp_position_ * pose_error.linear.y;
  control_twist.linear.z = kp_position_ * pose_error.linear.z;
  control_twist.angular.x = kp_orientation_ * pose_error.angular.x;
  control_twist.angular.y = kp_orientation_ * pose_error.angular.y;
  control_twist.angular.z = kp_orientation_ * pose_error.angular.z;
  
  // Convert to joint velocities
  std::vector<double> joint_velocities;
  if (!jacobian_solver_->computeInverseVelocity(current_joint_positions_, control_twist, joint_velocities)) {
    return false;
  }
  
  // Integrate to get joint positions
  double dt = period.seconds();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_joint_positions_[i] = current_joint_positions_[i] + joint_velocities[i] * dt;
  }
  
  return true;
}

bool CartesianController::computeVelocityControl(const rclcpp::Duration& period)
{
  // Get latest velocity command
  geometry_msgs::msg::TwistStamped* velocity_command = velocity_command_buffer_.readFromRT();
  if (!velocity_command) {
    return false;
  }
  
  target_velocity_ = velocity_command->twist;
  
  // Convert to joint velocities
  std::vector<double> joint_velocities;
  if (!jacobian_solver_->computeInverseVelocity(current_joint_positions_, target_velocity_, joint_velocities)) {
    return false;
  }
  
  // Integrate to get joint positions
  double dt = period.seconds();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_joint_positions_[i] = current_joint_positions_[i] + joint_velocities[i] * dt;
  }
  
  return true;
}

void CartesianController::poseCommandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  pose_command_buffer_.writeFromNonRT(*msg);
  control_mode_ = ControlMode::POSE_CONTROL;
}

void CartesianController::velocityCommandCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  velocity_command_buffer_.writeFromNonRT(*msg);
  control_mode_ = ControlMode::VELOCITY_CONTROL;
}

rclcpp_action::GoalResponse CartesianController::handleGoal(
  const rclcpp_action::GoalUUID& /*uuid*/,
  std::shared_ptr<const CartesianMotionAction::Goal> /*goal*/)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse CartesianController::handleCancel(
  const std::shared_ptr<GoalHandleCartesianMotion> /*goal_handle*/)
{
  control_mode_ = ControlMode::IDLE;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void CartesianController::handleAccepted(const std::shared_ptr<GoalHandleCartesianMotion> goal_handle)
{
  control_mode_ = ControlMode::TRAJECTORY_FOLLOWING;
  
  // Execute trajectory in separate thread
  std::thread{[this, goal_handle]() {
    executeTrajectory(goal_handle);
  }}.detach();
}

bool CartesianController::executeTrajectory(const std::shared_ptr<GoalHandleCartesianMotion> goal_handle)
{
  // Implementation for trajectory execution
  // This would involve interpolating between waypoints and executing them
  
  auto result = std::make_shared<CartesianMotionAction::Result>();
  result->success = true;
  goal_handle->succeed(result);
  
  control_mode_ = ControlMode::IDLE;
  return true;
}

bool CartesianController::isGoalReached(const geometry_msgs::msg::Pose& target, 
                                        const geometry_msgs::msg::Pose& current)
{
  // Check position tolerance
  double pos_error = sqrt(
    pow(target.position.x - current.position.x, 2) +
    pow(target.position.y - current.position.y, 2) +
    pow(target.position.z - current.position.z, 2));
  
  if (pos_error > position_tolerance_) {
    return false;
  }
  
  // Check orientation tolerance (simplified)
  tf2::Quaternion q_target, q_current;
  tf2::fromMsg(target.orientation, q_target);
  tf2::fromMsg(current.orientation, q_current);
  
  double angle_error = q_target.angleShortestPath(q_current);
  
  return angle_error <= orientation_tolerance_;
}

geometry_msgs::msg::Twist CartesianController::computePoseError(
  const geometry_msgs::msg::Pose& target, const geometry_msgs::msg::Pose& current)
{
  geometry_msgs::msg::Twist error;
  
  // Position error
  error.linear.x = target.position.x - current.position.x;
  error.linear.y = target.position.y - current.position.y;
  error.linear.z = target.position.z - current.position.z;
  
  // Orientation error (simplified)
  tf2::Quaternion q_target, q_current;
  tf2::fromMsg(target.orientation, q_target);
  tf2::fromMsg(current.orientation, q_current);
  
  tf2::Quaternion q_error = q_target * q_current.inverse();
  tf2::Vector3 axis = q_error.getAxis();
  double angle = q_error.getAngle();
  
  error.angular.x = axis.x() * angle;
  error.angular.y = axis.y() * angle;
  error.angular.z = axis.z() * angle;
  
  return error;
}

} // namespace dual_arm_cartesian_control

PLUGINLIB_EXPORT_CLASS(dual_arm_cartesian_control::CartesianController, 
                       controller_interface::ControllerInterface)