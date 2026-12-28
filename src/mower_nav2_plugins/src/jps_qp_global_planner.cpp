#include "mower_nav2_plugins/jps_qp_global_planner.hpp"

#include <cmath>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace mower_nav2_plugins {

void JpsQpGlobalPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                   std::string name,
                                   std::shared_ptr<tf2_ros::Buffer> tf,
                                   std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  node_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  global_frame_ = costmap_ros_->getGlobalFrameID();

  if (auto n = node_.lock()) {
    n->declare_parameter(name_ + ".inflation_radius_m", 0.25);
    n->declare_parameter(name_ + ".enable_qp_smoothing", true);
    inflation_radius_m_ = n->get_parameter(name_ + ".inflation_radius_m").as_double();
    enable_qp_smoothing_ = n->get_parameter(name_ + ".enable_qp_smoothing").as_bool();
    RCLCPP_INFO(n->get_logger(), "Configured Nav2 plugin %s (JPS + QP Smoother)", name_.c_str());
  }
}

void JpsQpGlobalPlanner::cleanup() {}
void JpsQpGlobalPlanner::activate() {}
void JpsQpGlobalPlanner::deactivate() {}

nav_msgs::msg::Path JpsQpGlobalPlanner::createPlan(const geometry_msgs::msg::PoseStamped& start,
                                                   const geometry_msgs::msg::PoseStamped& goal) {
  nav_msgs::msg::Path out;
  out.header.frame_id = global_frame_;
  if (auto n = node_.lock()) {
    out.header.stamp = n->now();
  }

  nav2_costmap_2d::Costmap2D* cm = costmap_ros_->getCostmap();
  if (!cm) return out;

  const int w = static_cast<int>(cm->getSizeInCellsX());
  const int h = static_cast<int>(cm->getSizeInCellsY());
  const double res = cm->getResolution();
  std::vector<uint8_t> occ(static_cast<size_t>(w * h), 0);
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      const unsigned char cost = cm->getCost(static_cast<unsigned int>(c),
                                             static_cast<unsigned int>(r));
      occ[static_cast<size_t>(r * w + c)] = (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) ? 1 : 0;
    }
  }

  mower_core::GridMap gmap = mower_core::GridMap::fromOccupancyMatrix(
      w, h, res, Eigen::Vector2d(cm->getOriginX(), cm->getOriginY()), occ, inflation_radius_m_);

  const mower_core::Pose2D sp{start.pose.position.x, start.pose.position.y, 0.0};
  const mower_core::Pose2D gp{goal.pose.position.x, goal.pose.position.y, 0.0};

  auto res_plan = jps_.plan(gmap, sp, gp);
  if (!res_plan.success) {
    res_plan = fallback_astar_.plan(gmap, sp, gp);
  }
  if (!res_plan.success || res_plan.path.size() < 2) return out;

  std::vector<Eigen::Vector2d> pts = res_plan.path;
  if (enable_qp_smoothing_) {
    const auto opt = smoother_.smoothAndProfile(gmap, pts);
    if (opt.success && opt.collision_free) {
      pts = opt.smooth_path;
    }
  }

  out.poses.reserve(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = out.header;
    ps.pose.position.x = pts[i].x();
    ps.pose.position.y = pts[i].y();
    double yaw = 0.0;
    if (i + 1 < pts.size()) {
      yaw = std::atan2(pts[i + 1].y() - pts[i].y(), pts[i + 1].x() - pts[i].x());
    } else if (i > 0) {
      yaw = std::atan2(pts[i].y() - pts[i - 1].y(), pts[i].x() - pts[i - 1].x());
    }
    ps.pose.orientation.z = std::sin(0.5 * yaw);
    ps.pose.orientation.w = std::cos(0.5 * yaw);
    out.poses.push_back(ps);
  }
  return out;
}

}  // namespace mower_nav2_plugins

PLUGINLIB_EXPORT_CLASS(mower_nav2_plugins::JpsQpGlobalPlanner, nav2_core::GlobalPlanner)
