#pragma once

#include "mower_core/grid_map.hpp"

#include <Eigen/Core>
#include <vector>

namespace mower_core {

struct AStarConfig {
  double heuristic_weight{1.0};
  double preferred_clearance_m{0.75};
  double clearance_penalty_weight{1.6};
  bool shortcut_smoothing{true};
  double resample_step_m{0.10};
};

struct PlanResult {
  bool success{false};
  std::vector<Eigen::Vector2d> path;
  int expanded_nodes{0};
  double length_m{0.0};
  double compute_ms{0.0};
};

class AStarPlanner {
 public:
  explicit AStarPlanner(AStarConfig cfg = AStarConfig{});

  PlanResult plan(const GridMap& map,
                  const Eigen::Vector2d& start_xy,
                  const Eigen::Vector2d& goal_xy);

  static std::vector<Eigen::Vector2d> resamplePolyline(
      const std::vector<Eigen::Vector2d>& pts, double step_m);

  static double polylineLength(const std::vector<Eigen::Vector2d>& pts) noexcept;

 private:
  AStarConfig cfg_;
  std::vector<double> g_score_;
  std::vector<int> parent_;
  std::vector<uint32_t> visited_gen_;
  uint32_t current_gen_{1};
};

}  // namespace mower_core
