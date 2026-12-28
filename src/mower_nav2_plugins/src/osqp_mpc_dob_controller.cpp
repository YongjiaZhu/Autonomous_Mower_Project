#include "mower_nav2_plugins/osqp_mpc_dob_controller.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace mower_nav2_plugins {

void OsqpMpcDobController::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                     std::string name,
                                     std::shared_ptr<tf2_ros::Buffer>,
                                     std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) {
  node_ = parent;
  name_ = std::move(name);

  mower_core::MpcConfig cfg;
  if (auto n = node_.lock()) {
    n->declare_parameter(name_ + ".max_speed_mps", 0.85);
    n->declare_parameter(name_ + ".enable_dob", true);
    n->declare_parameter(name_ + ".control_dt_s", 0.05);
    base_max_speed_ = n->get_parameter(name_ + ".max_speed_mps").as_double();
    active_max_speed_ = base_max_speed_;
    control_dt_ = n->get_parameter(name_ + ".control_dt_s").as_double();
    cfg.max_speed = base_max_speed_;
    cfg.enable_disturbance_compensation = n->get_parameter(name_ + ".enable_dob").as_bool();
    RCLCPP_INFO(n->get_logger(), "Configured Nav2 controller plugin %s (Sparse ADMM QP-MPC + DOB)",
                name_.c_str());
  }
  mpc_ = std::make_unique<mower_core::OsqpMpcController>(cfg);
}

void OsqpMpcDobController::cleanup() { mpc_.reset(); }
void OsqpMpcDobController::activate() {}
void OsqpMpcDobController::deactivate() {}

void OsqpMpcDobController::setPlan(const nav_msgs::msg::Path& path) {
  if (!mpc_) return;
  std::vector<Eigen::Vector2d> pts;
  pts.reserve(path.poses.size());
  for (const auto& ps : path.poses) {
    pts.emplace_back(ps.pose.position.x, ps.pose.position.y);
  }
  mpc_->setPath(pts);
}

void OsqpMpcDobController::setSpeedLimit(const double& speed_limit, const bool& percentage) {
  if (percentage) {
    active_max_speed_ = std::clamp(base_max_speed_ * (speed_limit / 100.0), 0.15, base_max_speed_);
  } else {
    active_max_speed_ = std::clamp(speed_limit, 0.15, base_max_speed_);
  }
}

geometry_msgs::msg::TwistStamped OsqpMpcDobController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist&,
    nav2_core::GoalChecker*) {
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  if (auto n = node_.lock()) {
    cmd.header.stamp = n->now();
  }
  if (!mpc_) return cmd;

  const auto& q = pose.pose.orientation;
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const mower_core::Pose2D cur{pose.pose.position.x, pose.pose.position.y, std::atan2(siny, cosy)};

  const auto res = mpc_->compute(cur, control_dt_);
  cmd.twist.linear.x = std::min(res.v, active_max_speed_);
  cmd.twist.angular.z = res.omega;
  return cmd;
}

}  // namespace mower_nav2_plugins

PLUGINLIB_EXPORT_CLASS(mower_nav2_plugins::OsqpMpcDobController, nav2_core::Controller)
