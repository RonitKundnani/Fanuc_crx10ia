#pragma once

#include <memory>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <dual_arm_cartesian_control/action/coordinated_cartesian_motion.hpp>
#include "dual_arm_cartesian_control/jacobian_solver.hpp"

namespace dual_arm_cartesian_control
{

/**
 * @brief Custom Cartesian space controller for individual arms
 */
class CartesianController : public controller_interface::ControllerInterface
{
public:
  using CartesianMotionAction = dual_arm_cartesian_control::action::CoordinatedCartesianMotion;
  using GoalHandleCartesianMotion = rclcpp_action::ServerGoalHandle<CartesianMotionAction>;

  CartesianController();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

private:
  // Control modes
  enum class ControlMode {
    IDLE,
    POSE_CONTROL,
    VELOCITY_CONTROL,
    TRAJECTORY_FOLLOWING
  };

  // Parameters
  std::string arm_prefix_;
  std::vector<std::string> joint_names_;
  std::string base_link_;
  std::string tip_link_;
  double control_rate_;
  double position_tolerance_;
  double orientation_tolerance_;
  double velocity_limit_;
  
  // Control gains
  double kp_position_;
  double kp_orientation_;
  double kd_position_;
  double kd_orientation_;
  
  // State variables
  ControlMode control_mode_;
  std::vector<double> current_joint_positions_;
  std::vector<double> current_joint_velocities_;
  std::vector<double> command_joint_positions_;
  geometry_msgs::msg::Pose current_pose_;
  geometry_msgs::msg::Pose target_pose_;
  geometry_msgs::msg::Twist target_velocity_;
  
  // Jacobian solver
  std::unique_ptr<JacobianSolver> jacobian_solver_;
  
  // Publishers and subscribers
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_command_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_command_sub_;
  
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> 
    current_pose_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> 
    joint_state_publisher_;
  
  // Action server
  rclcpp_action::Server<CartesianMotionAction>::SharedPtr action_server_;
  
  // Realtime buffers
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PoseStamped> pose_command_buffer_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::TwistStamped> velocity_command_buffer_;
  
  // Callback functions
  void poseCommandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void velocityCommandCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  
  // Action server callbacks
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const CartesianMotionAction::Goal> goal);
  
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleCartesianMotion> goal_handle);
  
  void handleAccepted(const std::shared_ptr<GoalHandleCartesianMotion> goal_handle);
  
  // Control functions
  bool updateCurrentState();
  bool computePoseControl(const rclcpp::Duration& period);
  bool computeVelocityControl(const rclcpp::Duration& period);
  bool executeTrajectory(const std::shared_ptr<GoalHandleCartesianMotion> goal_handle);
  
  // Utility functions
  bool isGoalReached(const geometry_msgs::msg::Pose& target, 
                     const geometry_msgs::msg::Pose& current);
  geometry_msgs::msg::Twist computePoseError(const geometry_msgs::msg::Pose& target,
                                             const geometry_msgs::msg::Pose& current);
};

} // namespace dual_arm_cartesian_control