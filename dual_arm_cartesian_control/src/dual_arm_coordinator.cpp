#include "dual_arm_cartesian_control/dual_arm_coordinator.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace dual_arm_cartesian_control
{

DualArmCoordinator::DualArmCoordinator(const rclcpp::NodeOptions& options)
  : Node("dual_arm_coordinator", options),
    current_mode_(CoordinationMode::INDEPENDENT)
{
  // Declare parameters
  declare_parameter<std::string>("left_arm_namespace", "left_arm_cartesian_controller");
  declare_parameter<std::string>("right_arm_namespace", "right_arm_cartesian_controller");
  declare_parameter<double>("coordination_tolerance", 0.02);
  declare_parameter<double>("max_relative_velocity", 0.5);
  declare_parameter<double>("collision_threshold", 0.1);
  
  // Get parameters
  left_arm_namespace_ = get_parameter("left_arm_namespace").as_string();
  right_arm_namespace_ = get_parameter("right_arm_namespace").as_string();
  coordination_tolerance_ = get_parameter("coordination_tolerance").as_double();
  max_relative_velocity_ = get_parameter("max_relative_velocity").as_double();
  collision_threshold_ = get_parameter("collision_threshold").as_double();
  
  // Initialize TF2
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
  // Create publishers
  left_pose_command_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    left_arm_namespace_ + "/pose_command", 10);
  right_pose_command_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    right_arm_namespace_ + "/pose_command", 10);
  left_velocity_command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    left_arm_namespace_ + "/velocity_command", 10);
  right_velocity_command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    right_arm_namespace_ + "/velocity_command", 10);
  status_pub_ = create_publisher<dual_arm_cartesian_control::msg::DualArmStatus>(
    "~/status", 10);
  
  // Create subscribers
  left_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    left_arm_namespace_ + "/current_pose", 10,
    std::bind(&DualArmCoordinator::leftPoseCallback, this, std::placeholders::_1));
  right_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    right_arm_namespace_ + "/current_pose", 10,
    std::bind(&DualArmCoordinator::rightPoseCallback, this, std::placeholders::_1));
  joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    std::bind(&DualArmCoordinator::jointStatesCallback, this, std::placeholders::_1));
  command_sub_ = create_subscription<dual_arm_cartesian_control::msg::DualArmCommand>(
    "~/command", 10,
    std::bind(&DualArmCoordinator::commandCallback, this, std::placeholders::_1));
  
  // Create services
  planning_service_ = create_service<dual_arm_cartesian_control::srv::PlanCoordinatedMotion>(
    "~/plan_coordinated_motion",
    std::bind(&DualArmCoordinator::planCoordinatedMotion, this, 
              std::placeholders::_1, std::placeholders::_2));
  
  // Create action server
  action_server_ = rclcpp_action::create_server<CoordinatedMotionAction>(
    this,
    "~/coordinated_motion",
    std::bind(&DualArmCoordinator::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&DualArmCoordinator::handleCancel, this, std::placeholders::_1),
    std::bind(&DualArmCoordinator::handleAccepted, this, std::placeholders::_1));
  
  // Create timers
  coordination_timer_ = create_wall_timer(
    std::chrono::milliseconds(10),  // 100 Hz
    std::bind(&DualArmCoordinator::coordinationTimerCallback, this));
  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), // 10 Hz
    std::bind(&DualArmCoordinator::statusTimerCallback, this));
  
  RCLCPP_INFO(get_logger(), "DualArmCoordinator initialized");
}

void DualArmCoordinator::leftPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  left_arm_pose_ = msg->pose;
}

void DualArmCoordinator::rightPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  right_arm_pose_ = msg->pose;
}

void DualArmCoordinator::jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // Extract left and right arm joint states
  left_arm_joints_.name.clear();
  left_arm_joints_.position.clear();
  left_arm_joints_.velocity.clear();
  right_arm_joints_.name.clear();
  right_arm_joints_.position.clear();
  right_arm_joints_.velocity.clear();
  
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (msg->name[i].find("left_arm") != std::string::npos) {
      left_arm_joints_.name.push_back(msg->name[i]);
      left_arm_joints_.position.push_back(msg->position[i]);
      left_arm_joints_.velocity.push_back(msg->velocity[i]);
    } else if (msg->name[i].find("right_arm") != std::string::npos) {
      right_arm_joints_.name.push_back(msg->name[i]);
      right_arm_joints_.position.push_back(msg->position[i]);
      right_arm_joints_.velocity.push_back(msg->velocity[i]);
    }
  }
  
  left_arm_joints_.header = msg->header;
  right_arm_joints_.header = msg->header;
}

void DualArmCoordinator::commandCallback(const dual_arm_cartesian_control::msg::DualArmCommand::SharedPtr msg)
{
  // Execute command based on coordination mode
  switch (static_cast<CoordinationMode>(msg->coordination_mode)) {
    case CoordinationMode::INDEPENDENT:
      executeIndependentMotion(*msg);
      break;
    case CoordinationMode::RELATIVE:
      executeRelativeMotion(*msg);
      break;
    case CoordinationMode::COOPERATIVE:
      executeCooperativeMotion(*msg);
      break;
    case CoordinationMode::MIRRORED:
      executeMirroredMotion(*msg);
      break;
    default:
      RCLCPP_WARN(get_logger(), "Unknown coordination mode: %d", msg->coordination_mode);
      break;
  }
}

void DualArmCoordinator::planCoordinatedMotion(
  const std::shared_ptr<dual_arm_cartesian_control::srv::PlanCoordinatedMotion::Request> request,
  std::shared_ptr<dual_arm_cartesian_control::srv::PlanCoordinatedMotion::Response> response)
{
  // Check workspace constraints
  if (!checkWorkspaceConstraints(request->left_target_pose, request->right_target_pose)) {
    response->success = false;
    response->message = "Target poses violate workspace constraints";
    return;
  }
  
  // Generate synchronized trajectory
  auto trajectory = generateSynchronizedTrajectory(
    left_arm_pose_, request->left_target_pose,
    right_arm_pose_, request->right_target_pose,
    request->duration, 0.01);
  
  if (trajectory.empty()) {
    response->success = false;
    response->message = "Failed to generate trajectory";
    return;
  }
  
  response->success = true;
  response->message = "Trajectory planned successfully";
  response->trajectory_length = trajectory.size();
}

rclcpp_action::GoalResponse DualArmCoordinator::handleGoal(
  const rclcpp_action::GoalUUID& /*uuid*/,
  std::shared_ptr<const CoordinatedMotionAction::Goal> /*goal*/)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DualArmCoordinator::handleCancel(
  const std::shared_ptr<GoalHandleCoordinatedMotion> /*goal_handle*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void DualArmCoordinator::handleAccepted(const std::shared_ptr<GoalHandleCoordinatedMotion> goal_handle)
{
  // Execute coordinated motion in separate thread
  std::thread{[this, goal_handle]() {
    auto goal = goal_handle->get_goal();
    auto result = std::make_shared<CoordinatedMotionAction::Result>();
    
    // Set coordination mode
    current_mode_ = static_cast<CoordinationMode>(goal->coordination_mode);
    
    // Execute motion based on mode
    bool success = false;
    switch (current_mode_) {
      case CoordinationMode::INDEPENDENT:
        success = executeIndependentMotion(goal->command);
        break;
      case CoordinationMode::RELATIVE:
        success = executeRelativeMotion(goal->command);
        break;
      case CoordinationMode::COOPERATIVE:
        success = executeCooperativeMotion(goal->command);
        break;
      case CoordinationMode::MIRRORED:
        success = executeMirroredMotion(goal->command);
        break;
    }
    
    result->success = success;
    if (success) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(result);
    }
  }}.detach();
}

void DualArmCoordinator::coordinationTimerCallback()
{
  // Perform real-time coordination tasks
  if (current_mode_ == CoordinationMode::RELATIVE) {
    // Maintain relative pose between arms
    geometry_msgs::msg::Pose current_relative = computeRelativePose(left_arm_pose_, right_arm_pose_);
    double relative_error = computePoseDistance(current_relative, relative_pose_);
    
    if (relative_error > coordination_tolerance_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Relative pose error: %.3f m", relative_error);
    }
  }
  
  // Check for collisions
  if (checkCollisionBetweenArms()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "Potential collision detected between arms");
  }
}

void DualArmCoordinator::statusTimerCallback()
{
  // Publish system status
  auto status_msg = dual_arm_cartesian_control::msg::DualArmStatus();
  status_msg.header.stamp = now();
  status_msg.coordination_mode = static_cast<int>(current_mode_);
  status_msg.left_arm_pose = left_arm_pose_;
  status_msg.right_arm_pose = right_arm_pose_;
  status_msg.relative_pose = computeRelativePose(left_arm_pose_, right_arm_pose_);
  
  status_pub_->publish(status_msg);
}

bool DualArmCoordinator::executeIndependentMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command)
{
  // Send commands independently to each arm
  auto left_pose_msg = geometry_msgs::msg::PoseStamped();
  left_pose_msg.header.stamp = now();
  left_pose_msg.header.frame_id = "base_platform";
  left_pose_msg.pose = command.left_target_pose;
  
  auto right_pose_msg = geometry_msgs::msg::PoseStamped();
  right_pose_msg.header.stamp = now();
  right_pose_msg.header.frame_id = "base_platform";
  right_pose_msg.pose = command.right_target_pose;
  
  left_pose_command_pub_->publish(left_pose_msg);
  right_pose_command_pub_->publish(right_pose_msg);
  
  return true;
}

bool DualArmCoordinator::executeRelativeMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command)
{
  // Maintain relative pose while moving
  relative_pose_ = computeRelativePose(command.left_target_pose, command.right_target_pose);
  
  // Execute motion while maintaining relative pose
  return executeIndependentMotion(command);
}

bool DualArmCoordinator::executeCooperativeMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command)
{
  // Implement cooperative manipulation logic
  // This would involve coordinated motion for shared object manipulation
  
  return executeIndependentMotion(command);
}

bool DualArmCoordinator::executeMirroredMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command)
{
  // Mirror left arm motion to right arm
  auto left_pose_msg = geometry_msgs::msg::PoseStamped();
  left_pose_msg.header.stamp = now();
  left_pose_msg.header.frame_id = "base_platform";
  left_pose_msg.pose = command.left_target_pose;
  
  // Create mirrored pose for right arm
  auto right_pose_msg = geometry_msgs::msg::PoseStamped();
  right_pose_msg.header.stamp = now();
  right_pose_msg.header.frame_id = "base_platform";
  right_pose_msg.pose = command.left_target_pose;
  
  // Mirror Y coordinate (assuming symmetry about X-Z plane)
  right_pose_msg.pose.position.y = -command.left_target_pose.position.y;
  
  left_pose_command_pub_->publish(left_pose_msg);
  right_pose_command_pub_->publish(right_pose_msg);
  
  return true;
}

bool DualArmCoordinator::checkCollisionBetweenArms()
{
  // Simple distance-based collision check
  double distance = computePoseDistance(left_arm_pose_, right_arm_pose_);
  return distance < collision_threshold_;
}

bool DualArmCoordinator::checkWorkspaceConstraints(const geometry_msgs::msg::Pose& left_target,
                                                   const geometry_msgs::msg::Pose& right_target)
{
  // Check if poses are within reachable workspace
  // This is a simplified check - in practice, you'd use proper workspace analysis
  
  double left_reach = sqrt(pow(left_target.position.x, 2) + 
                          pow(left_target.position.y, 2) + 
                          pow(left_target.position.z, 2));
  double right_reach = sqrt(pow(right_target.position.x, 2) + 
                           pow(right_target.position.y, 2) + 
                           pow(right_target.position.z, 2));
  
  const double max_reach = 1.5; // meters (approximate for CRX-10iA)
  
  return (left_reach <= max_reach) && (right_reach <= max_reach);
}

bool DualArmCoordinator::checkVelocityLimits(const geometry_msgs::msg::Twist& left_velocity,
                                             const geometry_msgs::msg::Twist& right_velocity)
{
  double left_vel_mag = sqrt(pow(left_velocity.linear.x, 2) + 
                            pow(left_velocity.linear.y, 2) + 
                            pow(left_velocity.linear.z, 2));
  double right_vel_mag = sqrt(pow(right_velocity.linear.x, 2) + 
                             pow(right_velocity.linear.y, 2) + 
                             pow(right_velocity.linear.z, 2));
  
  return (left_vel_mag <= max_relative_velocity_) && (right_vel_mag <= max_relative_velocity_);
}

geometry_msgs::msg::Pose DualArmCoordinator::computeRelativePose(const geometry_msgs::msg::Pose& pose1,
                                                                 const geometry_msgs::msg::Pose& pose2)
{
  geometry_msgs::msg::Pose relative_pose;
  
  // Compute relative position
  relative_pose.position.x = pose2.position.x - pose1.position.x;
  relative_pose.position.y = pose2.position.y - pose1.position.y;
  relative_pose.position.z = pose2.position.z - pose1.position.z;
  
  // Compute relative orientation (simplified)
  tf2::Quaternion q1, q2;
  tf2::fromMsg(pose1.orientation, q1);
  tf2::fromMsg(pose2.orientation, q2);
  
  tf2::Quaternion q_relative = q2 * q1.inverse();
  relative_pose.orientation = tf2::toMsg(q_relative);
  
  return relative_pose;
}

geometry_msgs::msg::Pose DualArmCoordinator::applyRelativePose(const geometry_msgs::msg::Pose& base_pose,
                                                               const geometry_msgs::msg::Pose& relative_pose)
{
  geometry_msgs::msg::Pose result_pose;
  
  // Apply relative position
  result_pose.position.x = base_pose.position.x + relative_pose.position.x;
  result_pose.position.y = base_pose.position.y + relative_pose.position.y;
  result_pose.position.z = base_pose.position.z + relative_pose.position.z;
  
  // Apply relative orientation
  tf2::Quaternion q_base, q_relative;
  tf2::fromMsg(base_pose.orientation, q_base);
  tf2::fromMsg(relative_pose.orientation, q_relative);
  
  tf2::Quaternion q_result = q_base * q_relative;
  result_pose.orientation = tf2::toMsg(q_result);
  
  return result_pose;
}

double DualArmCoordinator::computePoseDistance(const geometry_msgs::msg::Pose& pose1,
                                               const geometry_msgs::msg::Pose& pose2)
{
  return sqrt(pow(pose1.position.x - pose2.position.x, 2) +
              pow(pose1.position.y - pose2.position.y, 2) +
              pow(pose1.position.z - pose2.position.z, 2));
}

std::vector<geometry_msgs::msg::Pose> DualArmCoordinator::generateSynchronizedTrajectory(
  const geometry_msgs::msg::Pose& left_start, const geometry_msgs::msg::Pose& left_goal,
  const geometry_msgs::msg::Pose& right_start, const geometry_msgs::msg::Pose& right_goal,
  double duration, double dt)
{
  std::vector<geometry_msgs::msg::Pose> trajectory;
  
  int num_points = static_cast<int>(duration / dt);
  
  for (int i = 0; i <= num_points; ++i) {
    double t = static_cast<double>(i) / num_points;
    
    // Linear interpolation for positions
    geometry_msgs::msg::Pose left_pose, right_pose;
    
    left_pose.position.x = left_start.position.x + t * (left_goal.position.x - left_start.position.x);
    left_pose.position.y = left_start.position.y + t * (left_goal.position.y - left_start.position.y);
    left_pose.position.z = left_start.position.z + t * (left_goal.position.z - left_start.position.z);
    
    right_pose.position.x = right_start.position.x + t * (right_goal.position.x - right_start.position.x);
    right_pose.position.y = right_start.position.y + t * (right_goal.position.y - right_start.position.y);
    right_pose.position.z = right_start.position.z + t * (right_goal.position.z - right_start.position.z);
    
    // SLERP for orientations
    tf2::Quaternion q_left_start, q_left_goal, q_right_start, q_right_goal;
    tf2::fromMsg(left_start.orientation, q_left_start);
    tf2::fromMsg(left_goal.orientation, q_left_goal);
    tf2::fromMsg(right_start.orientation, q_right_start);
    tf2::fromMsg(right_goal.orientation, q_right_goal);
    
    tf2::Quaternion q_left_interp = q_left_start.slerp(q_left_goal, t);
    tf2::Quaternion q_right_interp = q_right_start.slerp(q_right_goal, t);
    
    left_pose.orientation = tf2::toMsg(q_left_interp);
    right_pose.orientation = tf2::toMsg(q_right_interp);
    
    trajectory.push_back(left_pose);
    trajectory.push_back(right_pose);
  }
  
  return trajectory;
}

} // namespace dual_arm_cartesian_control