#pragma once

#include <memory>
#include <string>
#include <vector>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <dual_arm_cartesian_control/msg/dual_arm_command.hpp>
#include <dual_arm_cartesian_control/msg/dual_arm_status.hpp>
#include <dual_arm_cartesian_control/srv/plan_coordinated_motion.hpp>
#include <dual_arm_cartesian_control/action/coordinated_cartesian_motion.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

namespace dual_arm_cartesian_control
{

/**
 * @brief High-level coordinator for dual-arm synchronized motion
 */
class DualArmCoordinator : public rclcpp::Node
{
public:
  using CoordinatedMotionAction = dual_arm_cartesian_control::action::CoordinatedCartesianMotion;
  using GoalHandleCoordinatedMotion = rclcpp_action::ServerGoalHandle<CoordinatedMotionAction>;

  explicit DualArmCoordinator(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  // Coordination modes
  enum class CoordinationMode {
    INDEPENDENT,    // Arms move independently
    RELATIVE,       // Maintain relative pose between arms
    COOPERATIVE,    // Coordinated manipulation of shared object
    MIRRORED       // Mirror motion (one arm follows the other)
  };

  // Parameters
  std::string left_arm_namespace_;
  std::string right_arm_namespace_;
  double coordination_tolerance_;
  double max_relative_velocity_;
  double collision_threshold_;
  
  // State variables
  CoordinationMode current_mode_;
  geometry_msgs::msg::Pose left_arm_pose_;
  geometry_msgs::msg::Pose right_arm_pose_;
  geometry_msgs::msg::Pose relative_pose_;
  sensor_msgs::msg::JointState left_arm_joints_;
  sensor_msgs::msg::JointState right_arm_joints_;
  
  // Publishers and subscribers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_pose_command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_pose_command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr left_velocity_command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr right_velocity_command_pub_;
  rclcpp::Publisher<dual_arm_cartesian_control::msg::DualArmStatus>::SharedPtr status_pub_;
  
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr left_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr right_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  rclcpp::Subscription<dual_arm_cartesian_control::msg::DualArmCommand>::SharedPtr command_sub_;
  
  // Services
  rclcpp::Service<dual_arm_cartesian_control::srv::PlanCoordinatedMotion>::SharedPtr planning_service_;
  
  // Action server
  rclcpp_action::Server<CoordinatedMotionAction>::SharedPtr action_server_;
  
  // TF2
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  // Timers
  rclcpp::TimerBase::SharedPtr coordination_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  
  // Callback functions
  void leftPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void rightPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void commandCallback(const dual_arm_cartesian_control::msg::DualArmCommand::SharedPtr msg);
  
  // Service callbacks
  void planCoordinatedMotion(
    const std::shared_ptr<dual_arm_cartesian_control::srv::PlanCoordinatedMotion::Request> request,
    std::shared_ptr<dual_arm_cartesian_control::srv::PlanCoordinatedMotion::Response> response);
  
  // Action server callbacks
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const CoordinatedMotionAction::Goal> goal);
  
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleCoordinatedMotion> goal_handle);
  
  void handleAccepted(const std::shared_ptr<GoalHandleCoordinatedMotion> goal_handle);
  
  // Timer callbacks
  void coordinationTimerCallback();
  void statusTimerCallback();
  
  // Coordination functions
  bool executeIndependentMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command);
  bool executeRelativeMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command);
  bool executeCooperativeMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command);
  bool executeMirroredMotion(const dual_arm_cartesian_control::msg::DualArmCommand& command);
  
  // Safety and collision checking
  bool checkCollisionBetweenArms();
  bool checkWorkspaceConstraints(const geometry_msgs::msg::Pose& left_target,
                                 const geometry_msgs::msg::Pose& right_target);
  bool checkVelocityLimits(const geometry_msgs::msg::Twist& left_velocity,
                           const geometry_msgs::msg::Twist& right_velocity);
  
  // Utility functions
  geometry_msgs::msg::Pose computeRelativePose(const geometry_msgs::msg::Pose& pose1,
                                               const geometry_msgs::msg::Pose& pose2);
  geometry_msgs::msg::Pose applyRelativePose(const geometry_msgs::msg::Pose& base_pose,
                                             const geometry_msgs::msg::Pose& relative_pose);
  double computePoseDistance(const geometry_msgs::msg::Pose& pose1,
                             const geometry_msgs::msg::Pose& pose2);
  
  // Trajectory generation
  std::vector<geometry_msgs::msg::Pose> generateSynchronizedTrajectory(
    const geometry_msgs::msg::Pose& left_start, const geometry_msgs::msg::Pose& left_goal,
    const geometry_msgs::msg::Pose& right_start, const geometry_msgs::msg::Pose& right_goal,
    double duration, double dt);
};

} // namespace dual_arm_cartesian_control