#pragma once

#include "mower_core/grid_map.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <string>
#include <vector>

namespace mower_core {

struct GlobalPlanOutput {
  bool success{false};
  std::string planner_name;
  std::vector<Eigen::Vector2d> path;
  std::vector<Pose2D> poses;      // Populated with kinematic yaw by Hybrid A*, tangent yaw otherwise
  int expanded_nodes{0};
  int gear_reversals{0};
  double length_m{0.0};
  double total_turn_deg{0.0};
  double max_kappa{0.0};
  double min_clearance_m{0.0};
  double compute_ms{0.0};
};

class IGlobalPlanner {
 public:
  virtual ~IGlobalPlanner() = default;
  virtual std::string name() const = 0;
  virtual GlobalPlanOutput plan(const GridMap& map,
                                const Pose2D& start,
                                const Pose2D& goal) = 0;
};

struct GridPlannerOptions {
  bool use_clearance_penalty{true};
  double preferred_clearance_m{0.75};
  double clearance_penalty_weight{1.2};
  bool shortcut_smoothing{false};  // Keep false in raw search benchmark to measure true algorithm path
  double resample_step_m{0.10};
};

class DijkstraPlanner final : public IGlobalPlanner {
 public:
  explicit DijkstraPlanner(GridPlannerOptions opts = GridPlannerOptions{}) : opts_(opts) {}
  std::string name() const override { return "Dijkstra"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;

 private:
  GridPlannerOptions opts_;
};

class ClassicAStarPlanner final : public IGlobalPlanner {
 public:
  explicit ClassicAStarPlanner(GridPlannerOptions opts = GridPlannerOptions{}) : opts_(opts) {}
  std::string name() const override { return "A*"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;

 private:
  GridPlannerOptions opts_;
};

/**
 * Any-Angle Theta* planner with line-of-sight parent relaxation directly over the GridMap.
 */
class ThetaStarPlanner final : public IGlobalPlanner {
 public:
  explicit ThetaStarPlanner(GridPlannerOptions opts = GridPlannerOptions{}) : opts_(opts) {}
  std::string name() const override { return "Theta*"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;

 private:
  GridPlannerOptions opts_;
};

/**
 * Jump Point Search (JPS) with forced-neighbor pruning on 8-connected uniform-cost grids.
 * Dramatically reduces expanded nodes in open and structured corridor environments.
 */
class JpsPlanner final : public IGlobalPlanner {
 public:
  std::string name() const override { return "JPS"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;
};

struct RrtStarConfig {
  int max_iterations{2600};
  double step_size_m{0.55};
  double goal_bias{0.14};
  double goal_tolerance_m{0.32};
  double rewire_radius_m{1.35};
  unsigned int seed{42};
  bool shortcut_postprocess{true};
};

class RrtStarPlanner final : public IGlobalPlanner {
 public:
  explicit RrtStarPlanner(RrtStarConfig cfg = RrtStarConfig{}) : cfg_(cfg) {}
  std::string name() const override { return "RRT*"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;

 private:
  RrtStarConfig cfg_;
};

struct HybridAStarConfig {
  double min_turning_radius_m{0.85};
  double step_length_m{0.42};
  int heading_bins{36};               // 10 deg resolution
  double xy_bin_m{0.20};
  bool allow_reverse{true};
  double reverse_penalty{1.65};
  double gear_switch_penalty{2.20};
  double steer_change_penalty{0.22};
  double goal_pos_tol_m{0.42};
  double goal_yaw_tol_rad{0.42};      // ~24 deg
  int max_expansions{28000};
  RobotFootprint footprint{};
  double footprint_margin_m{0.02};
};

/**
 * Non-holonomic Hybrid A* planner searching in continuous SE(2) = (x, y, yaw)
 * with forward/reverse bicycle motion primitives, gear-switch penalty,
 * and oriented 610x450mm rectangular footprint collision checking.
 */
class HybridAStarPlanner final : public IGlobalPlanner {
 public:
  explicit HybridAStarPlanner(HybridAStarConfig cfg = HybridAStarConfig{}) : cfg_(cfg) {}
  std::string name() const override { return "Hybrid A*"; }
  GlobalPlanOutput plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) override;

 private:
  HybridAStarConfig cfg_;
};

void computePathQualityMetrics(const GridMap& map, GlobalPlanOutput& out) noexcept;

}  // namespace mower_core
