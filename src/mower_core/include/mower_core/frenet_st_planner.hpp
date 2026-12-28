#pragma once

#include "mower_core/grid_map.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <string>
#include <vector>

namespace mower_core {

struct DynamicObstacle {
  int id{0};
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.35};
};

struct FrenetRefPoint {
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double kappa{0.0};
};

class FrenetReferenceLine {
 public:
  FrenetReferenceLine() = default;
  explicit FrenetReferenceLine(const std::vector<Eigen::Vector2d>& path);

  bool empty() const noexcept { return pts_.size() < 2; }
  double totalLength() const noexcept { return pts_.empty() ? 0.0 : pts_.back().s; }

  FrenetRefPoint sampleAt(double s) const noexcept;
  void cartesianToFrenet(double x, double y, double& s_out, double& d_out) const noexcept;
  Eigen::Vector2d frenetToCartesian(double s, double d) const noexcept;

 private:
  std::vector<FrenetRefPoint> pts_;
};

struct StPoint {
  double t{0.0};
  double s{0.0};
  double v{0.0};
  double a{0.0};
};

struct StObstacleBox {
  int obs_id{0};
  double t_in{0.0};
  double t_out{0.0};
  double s_low{0.0};
  double s_high{0.0};
};

struct FrenetStConfig {
  double max_speed_mps{0.90};
  double cruise_speed_mps{0.75};
  double max_accel{0.85};
  double max_decel{1.25};
  double lateral_sample_min_m{-1.20};
  double lateral_sample_max_m{1.20};
  int lateral_samples{9};
  double horizon_s_m{4.50};
  double horizon_t_s{6.00};
  double st_dt{0.25};
  double st_ds{0.05};  // dv = 0.05 / 0.25 = 0.20 m/s resolution
  double robot_radius_m{0.35};
  double safety_margin_m{0.18};
  double w_lat_jerk{1.2};
  double w_lat_offset{2.2};
  double w_lat_clearance{3.0};
};

struct FrenetCandidate {
  double target_d{0.0};
  bool feasible{false};
  double cost{1e9};
  std::vector<Eigen::Vector2d> xy;
  std::vector<double> s_vals;
  std::vector<double> d_vals;
};

struct FrenetStResult {
  bool success{false};
  std::string decision{"CRUISE"};  // CRUISE / OVERTAKE_BYPASS / YIELD_FOLLOW / STOP_WAIT
  double selected_d_target{0.0};
  double min_static_clearance_m{0.0};
  double min_ttc_s{99.0};
  double recommended_v{0.0};
  double compute_ms{0.0};
  std::vector<Eigen::Vector2d> best_path;
  std::vector<FrenetCandidate> candidates;
  std::vector<StPoint> st_profile;
  std::vector<StObstacleBox> st_obstacles;
};

/**
 * Frenet Quintic Lateral Lattice + Constant-Velocity Dynamic Obstacle Prediction
 * + ST-Graph Dynamic Programming Speed Planner (Apollo/EM-Planner inspired).
 */
class FrenetStPlanner {
 public:
  explicit FrenetStPlanner(FrenetStConfig cfg = FrenetStConfig{}) : cfg_(cfg) {}

  FrenetStResult plan(const GridMap& map,
                      const FrenetReferenceLine& ref_line,
                      const Pose2D& ego_pose,
                      double ego_speed_mps,
                      const std::vector<DynamicObstacle>& dynamic_obstacles) const;

 private:
  FrenetStConfig cfg_;
};

}  // namespace mower_core
