#pragma once

#include "mower_core/grid_map.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <map>
#include <queue>
#include <utility>
#include <vector>

namespace mower_core {

struct DStarLiteResult {
  bool success{false};
  std::vector<Eigen::Vector2d> path;
  int updated_vertices{0};
  double compute_ms{0.0};
};

/**
 * Koenig & Likhachev D* Lite Incremental Global Replanner.
 * Searches backward from goal to start; incrementally repairs affected g/rhs states
 * when local LiDAR updates discover newly blocked cells.
 */
class DStarLitePlanner {
 public:
  DStarLitePlanner() = default;

  void initialize(const GridMap& map,
                  const Eigen::Vector2d& start_xy,
                  const Eigen::Vector2d& goal_xy);

  DStarLiteResult computeInitialPath();

  /**
   * Notify newly blocked world coordinates (e.g. dynamic obstacle from /scan),
   * update current robot pose, and incrementally repair shortest path.
   */
  DStarLiteResult updateObstaclesAndReplan(const Eigen::Vector2d& current_start_xy,
                                           const std::vector<Eigen::Vector2d>& newly_blocked_pts);

  bool isInitialized() const noexcept { return initialized_; }

 private:
  struct Key {
    double k1{0.0};
    double k2{0.0};
    bool operator<(const Key& o) const noexcept {
      if (std::abs(k1 - o.k1) > 1e-9) return k1 < o.k1;
      return k2 < o.k2;
    }
    bool operator>(const Key& o) const noexcept { return o < *this; }
  };

  struct QueueEntry {
    Key key;
    int id{0};
    uint32_t ticket{0};
    bool operator>(const QueueEntry& o) const noexcept { return key > o.key; }
  };

  int flat(int r, int c) const noexcept { return r * w_ + c; }
  double heuristic(int id_a, int id_b) const noexcept;
  Key calculateKey(int id) const noexcept;
  double edgeCost(int u, int v) const noexcept;
  void updateVertex(int u);
  int computeShortestPath(int max_steps = 350000);
  std::vector<Eigen::Vector2d> extractPath() const;

  bool initialized_{false};
  int w_{0};
  int h_{0};
  double res_{0.05};
  Eigen::Vector2d origin_{0.0, 0.0};

  int start_id_{-1};
  int last_key_start_id_{-1};
  int goal_id_{-1};
  double km_{0.0};

  std::vector<uint8_t> blocked_;
  std::vector<double> g_;
  std::vector<double> rhs_;
  std::vector<uint32_t> active_ticket_;
  std::vector<uint8_t> in_queue_;
  uint32_t ticket_counter_{1};
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open_;
};

struct DwaConfig {
  double max_speed{0.65};
  double min_speed{0.0};
  double max_omega{1.10};
  double max_accel{0.55};
  double max_decel{1.10};
  double max_angular_accel{2.20};
  double sim_horizon_s{1.75};
  double sim_dt{0.10};
  double reaction_delay_s{0.12};
  int v_samples{8};
  int omega_samples{15};
  double weight_path{2.6};
  double weight_heading{1.4};
  double weight_clearance{1.8};
  double weight_speed{1.1};
  double hard_margin_m{0.04};
};

struct DwaResult {
  bool feasible{false};
  double v{0.0};
  double omega{0.0};
  double min_clearance_m{0.0};
  double compute_ms{0.0};
  std::vector<Eigen::Vector2d> best_rollout;
};

/**
 * Dynamic Window Approach (DWA) with exact 610x450mm oriented rectangular footprint
 * and deterministic braking-distance safety filter.
 */
class DwaLocalPlanner {
 public:
  explicit DwaLocalPlanner(DwaConfig cfg = DwaConfig{}) : cfg_(cfg) {}

  DwaResult plan(const GridMap& map,
                 const Pose2D& pose,
                 const Twist2D& current_vel,
                 const RobotFootprint& footprint,
                 const Eigen::Vector2d& local_carrot,
                 double control_dt,
                 const std::vector<Eigen::Vector2d>& dynamic_scan_points = {}) const;

 private:
  DwaConfig cfg_;
};

}  // namespace mower_core
