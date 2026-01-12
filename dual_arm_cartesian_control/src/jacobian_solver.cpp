#include "dual_arm_cartesian_control/jacobian_solver.hpp"
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace dual_arm_cartesian_control
{

JacobianSolver::JacobianSolver(const std::string& robot_description, 
                               const std::string& base_link,
                               const std::string& tip_link)
  : base_link_(base_link), tip_link_(tip_link)
{
  // Parse URDF to KDL tree
  KDL::Tree kdl_tree;
  if (!kdl_parser::treeFromString(robot_description, kdl_tree)) {
    throw std::runtime_error("Failed to parse URDF to KDL tree");
  }
  
  // Extract chain from tree
  if (!kdl_tree.getChain(base_link, tip_link, chain_)) {
    throw std::runtime_error("Failed to extract chain from " + base_link + " to " + tip_link);
  }
  
  num_joints_ = chain_.getNrOfJoints();
  
  // Initialize solvers
  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  ik_vel_solver_ = std::make_unique<KDL::ChainIkSolverVel_pinv>(chain_);
  ik_pos_solver_ = std::make_unique<KDL::ChainIkSolverPos_NR>(
    chain_, *fk_solver_, *ik_vel_solver_, 100, 1e-6);
  
  // Initialize working variables
  jacobian_.resize(num_joints_);
  joint_positions_.resize(num_joints_);
  joint_velocities_.resize(num_joints_);
}

bool JacobianSolver::computeForwardKinematics(const std::vector<double>& joint_positions,
                                              geometry_msgs::msg::Pose& pose)
{
  if (joint_positions.size() != num_joints_) {
    return false;
  }
  
  // Convert to KDL format
  for (size_t i = 0; i < num_joints_; ++i) {
    joint_positions_(i) = joint_positions[i];
  }
  
  KDL::Frame frame;
  if (fk_solver_->JntToCart(joint_positions_, frame) < 0) {
    return false;
  }
  
  // Convert KDL frame to geometry_msgs::Pose
  pose.position.x = frame.p.x();
  pose.position.y = frame.p.y();
  pose.position.z = frame.p.z();
  
  double x, y, z, w;
  frame.M.GetQuaternion(x, y, z, w);
  pose.orientation.x = x;
  pose.orientation.y = y;
  pose.orientation.z = z;
  pose.orientation.w = w;
  
  return true;
}

bool JacobianSolver::computeInverseKinematics(const geometry_msgs::msg::Pose& target_pose,
                                              const std::vector<double>& seed_joints,
                                              std::vector<double>& solution_joints)
{
  if (seed_joints.size() != num_joints_) {
    return false;
  }
  
  // Convert seed to KDL format
  KDL::JntArray seed(num_joints_);
  for (size_t i = 0; i < num_joints_; ++i) {
    seed(i) = seed_joints[i];
  }
  
  // Convert target pose to KDL frame
  KDL::Frame target_frame;
  target_frame.p.x(target_pose.position.x);
  target_frame.p.y(target_pose.position.y);
  target_frame.p.z(target_pose.position.z);
  target_frame.M = KDL::Rotation::Quaternion(
    target_pose.orientation.x,
    target_pose.orientation.y,
    target_pose.orientation.z,
    target_pose.orientation.w);
  
  KDL::JntArray solution(num_joints_);
  if (ik_pos_solver_->CartToJnt(seed, target_frame, solution) < 0) {
    return false;
  }
  
  // Convert solution back
  solution_joints.resize(num_joints_);
  for (size_t i = 0; i < num_joints_; ++i) {
    solution_joints[i] = solution(i);
  }
  
  return true;
}

bool JacobianSolver::computeJacobian(const std::vector<double>& joint_positions,
                                     Eigen::MatrixXd& jacobian)
{
  if (joint_positions.size() != num_joints_) {
    return false;
  }
  
  // Convert to KDL format
  for (size_t i = 0; i < num_joints_; ++i) {
    joint_positions_(i) = joint_positions[i];
  }
  
  if (jac_solver_->JntToJac(joint_positions_, jacobian_) < 0) {
    return false;
  }
  
  // Convert KDL Jacobian to Eigen
  jacobian.resize(6, num_joints_);
  for (size_t i = 0; i < 6; ++i) {
    for (size_t j = 0; j < num_joints_; ++j) {
      jacobian(i, j) = jacobian_(i, j);
    }
  }
  
  return true;
}

bool JacobianSolver::computeInverseVelocity(const std::vector<double>& joint_positions,
                                            const geometry_msgs::msg::Twist& cartesian_velocity,
                                            std::vector<double>& joint_velocities)
{
  if (joint_positions.size() != num_joints_) {
    return false;
  }
  
  // Convert to KDL format
  for (size_t i = 0; i < num_joints_; ++i) {
    joint_positions_(i) = joint_positions[i];
  }
  
  KDL::Twist cartesian_twist;
  cartesian_twist.vel.x(cartesian_velocity.linear.x);
  cartesian_twist.vel.y(cartesian_velocity.linear.y);
  cartesian_twist.vel.z(cartesian_velocity.linear.z);
  cartesian_twist.rot.x(cartesian_velocity.angular.x);
  cartesian_twist.rot.y(cartesian_velocity.angular.y);
  cartesian_twist.rot.z(cartesian_velocity.angular.z);
  
  KDL::JntArray joint_vel_out(num_joints_);
  if (ik_vel_solver_->CartToJnt(joint_positions_, cartesian_twist, joint_vel_out) < 0) {
    return false;
  }
  
  // Convert back
  joint_velocities.resize(num_joints_);
  for (size_t i = 0; i < num_joints_; ++i) {
    joint_velocities[i] = joint_vel_out(i);
  }
  
  return true;
}

std::vector<double> JacobianSolver::dampedLeastSquares(const Eigen::MatrixXd& jacobian,
                                                       const Eigen::VectorXd& cartesian_error,
                                                       double damping_factor)
{
  Eigen::MatrixXd J_damped = jacobian.transpose() * 
    (jacobian * jacobian.transpose() + 
     damping_factor * damping_factor * Eigen::MatrixXd::Identity(6, 6)).inverse();
  
  Eigen::VectorXd joint_correction = J_damped * cartesian_error;
  
  std::vector<double> result(joint_correction.size());
  for (int i = 0; i < joint_correction.size(); ++i) {
    result[i] = joint_correction(i);
  }
  
  return result;
}

} // namespace dual_arm_cartesian_control