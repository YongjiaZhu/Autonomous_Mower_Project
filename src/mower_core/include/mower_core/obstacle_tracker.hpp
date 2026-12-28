#pragma once

#include "mower_core/frenet_st_planner.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Dense>
#include <vector>

namespace mower_core {

struct LaserScan2D {
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.12};
  double range_max{10.0};
  std::vector<double> ranges;
};

struct ObstacleTrackerConfig {
  // Points within this ESDF clearance of static map obstacles are treated as static background
  double static_bg_clearance_m{0.26};
  double max_detect_range_m{6.50};
  // 2D Euclidean point-cloud clustering parameters
  double cluster_dist_m{0.30};
  int min_cluster_points{3};
  double max_cluster_radius_m{0.70};
  // Data association & track lifecycle
  double assoc_gate_m{0.80};
  double nis_gate_2d{13.82};  // chi^2_{0.999, dof=2}
  int min_hits_confirm{2};
  double max_coast_time_s{0.65};
  // 4D Constant-Velocity Kalman Filter [px, py, vx, vy] noise tuning
  double kf_q_pos{0.015};
  double kf_q_vel{0.65};
  double kf_r_pos{0.025};
  // Laser scanner lever-arm in base_link frame (415X laser_link is +0.100m ahead of base_link)
  double laser_lever_x_m{0.100};
  double laser_lever_y_m{0.0};
};

struct LidarCluster {
  Eigen::Vector2d centroid{0.0, 0.0};
  double radius{0.25};
  int num_points{0};
};

struct TrackedObstacle {
  int id{0};
  Eigen::Vector4d x{Eigen::Vector4d::Zero()};  // [px, py, vx, vy] in world frame
  Eigen::Matrix4d P{Eigen::Matrix4d::Identity()};
  double radius{0.28};
  int hits{0};
  double age_s{0.0};
  double time_since_update_s{0.0};
};

/**
 * Pure C++17 2D LiDAR Dynamic Obstacle Detector & Multi-Object Tracker (Zero ROS Dependency).
 * Pipeline:
 *   1. Polar-to-world projection with base_link -> laser_link lever-arm (+0.100m).
 *   2. O(1) ESDF static-map background subtraction (rejects walls, fences, flowerbeds, dock).
 *   3. 2D Euclidean point-cloud clustering with noise-cluster filtering.
 *   4. 4D Constant-Velocity Kalman Filter [x, y, vx, vy] prediction + Joseph-form update
 *      with Mahalanobis NIS gating and nearest-neighbor association.
 *   5. Outputs std::vector<DynamicObstacle> directly consumable by FrenetStPlanner.
 */
class LidarObstacleTracker {
 public:
  explicit LidarObstacleTracker(ObstacleTrackerConfig cfg = ObstacleTrackerConfig{})
      : cfg_(cfg) {}

  void reset() noexcept;

  std::vector<DynamicObstacle> update(const LaserScan2D& scan,
                                      const Pose2D& robot_pose,
                                      const GridMap& static_map,
                                      double dt);

  const std::vector<TrackedObstacle>& tracks() const noexcept { return tracks_; }
  const std::vector<LidarCluster>& lastClusters() const noexcept { return last_clusters_; }
  int lastForegroundPoints() const noexcept { return last_fg_points_; }
  double lastComputeMs() const noexcept { return last_compute_ms_; }

 private:
  std::vector<LidarCluster> extractDynamicClusters(const LaserScan2D& scan,
                                                   const Pose2D& robot_pose,
                                                   const GridMap& static_map);

  ObstacleTrackerConfig cfg_;
  std::vector<TrackedObstacle> tracks_;
  std::vector<LidarCluster> last_clusters_;
  int next_track_id_{1};
  int last_fg_points_{0};
  double last_compute_ms_{0.0};
};

}  // namespace mower_core
