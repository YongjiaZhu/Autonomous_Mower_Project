#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mower_core/global_planners.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/trajectory_optimizer.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace mower_nav2_plugins {

class JpsQpGlobalPlanner : public nav2_core::GlobalPlanner {
 public:
  JpsQpGlobalPlanner() = default;
  ~JpsQpGlobalPlanner() override = default;

  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                 std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                 const geometry_msgs::msg::PoseStamped& goal) override;

 private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string global_frame_{"map"};
  double inflation_radius_m_{0.25};
  bool enable_qp_smoothing_{true};
  mower_core::JpsPlanner jps_;
  mower_core::ClassicAStarPlanner fallback_astar_;
  mower_core::QpPathSmoother smoother_;
};

}  // namespace mower_nav2_plugins
