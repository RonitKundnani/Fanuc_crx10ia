#pragma once

#include <memory>
#include <vector>
#include <string>
#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>

namespace dual_arm_cartesian_control
{

/**
 * @brief Jacobian-based solver for forward/inverse kinematics and velocity control
 */
class JacobianSolver
{
public:
  /**
   * @brief Constructor
   * @param robot_description URDF string
   * @param base_link Base link name
   * @param tip_link End-effector link name
   */
  JacobianSolver(const std::string& robot_description, 
                 const std::string& base_link,
                 const std::string& tip_link);

  /**
   * @brief Compute forward kinematics
   * @param joint_positions Current joint positions
   * @param pose Output end-effector pose
   * @return Success flag
   */
  bool computeForwardKinematics(const std::vector<double>& joint_positions,
                                geometry_msgs::msg::Pose& pose);

  /**
   * @brief Compute inverse kinematics
   * @param target_pose Desired end-effector pose
   * @param seed_joints Initial joint configuration
   * @param solution_joints Output joint solution
   * @return Success flag
   */
  bool computeInverseKinematics(const geometry_msgs::msg::Pose& target_pose,
                                const std::vector<double>& seed_joints,
                                std::vector<double>& solution_joints);

  /**
   * @brief Compute Jacobian matrix
   * @param joint_positions Current joint positions
   * @param jacobian Output Jacobian matrix (6xN)
   * @return Success flag
   */
  bool computeJacobian(const std::vector<double>& joint_positions,
                       Eigen::MatrixXd& jacobian);

  /**
   * @brief Compute inverse velocity kinematics
   * @param joint_positions Current joint positions
   * @param cartesian_velocity Desired Cartesian velocity
   * @param joint_velocities Output joint velocities
   * @return Success flag
   */
  bool computeInverseVelocity(const std::vector<double>& joint_positions,
                              const geometry_msgs::msg::Twist& cartesian_velocity,
                              std::vector<double>& joint_velocities);

  /**
   * @brief Damped least squares solution for singularity handling
   * @param jacobian Current Jacobian matrix
   * @param cartesian_error Cartesian space error
   * @param damping_factor Damping parameter
   * @return Joint space correction
   */
  std::vector<double> dampedLeastSquares(const Eigen::MatrixXd& jacobian,
                                         const Eigen::VectorXd& cartesian_error,
                                         double damping_factor = 0.01);

  size_t getNumJoints() const { return num_joints_; }

private:
  std::string base_link_;
  std::string tip_link_;
  size_t num_joints_;
  
  KDL::Chain chain_;
  KDL::Jacobian jacobian_;
  KDL::JntArray joint_positions_;
  KDL::JntArray joint_velocities_;
  
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  std::unique_ptr<KDL::ChainIkSolverVel_pinv> ik_vel_solver_;
  std::unique_ptr<KDL::ChainIkSolverPos_NR> ik_pos_solver_;
};

} // namespace dual_arm_cartesian_control