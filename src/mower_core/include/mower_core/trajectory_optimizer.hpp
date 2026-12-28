#pragma once

#include "mower_core/grid_map.hpp"
#include "mower_core/qp_solver.hpp"

#include <Eigen/Core>
#include <vector>

namespace mower_core {

struct TrajectoryPoint {
  double x{0.0};
  double y{0.0};
  double s{0.0};
  double yaw{0.0};
  double kappa{0.0};
  double v{0.0};
  double a{0.0};
  double t{0.0};
};

struct QpSmootherConfig {
  double w_smooth{80.0};           // Second-difference FEM_POS_DEVIATION weight
  double w_length{2.0};            // First-difference length regularization weight
  double w_ref{1.0};               // Reference polyline adherence weight
  double resample_step_m{0.18};    // Uniform spacing along raw path
  double max_lateral_bound_m{0.35};
  double min_clearance_margin_m{0.38};  // Leave room for robot footprint around smoothed point
  int max_adaptive_rounds{3};
};

struct SpeedProfileConfig {
  double v_cruise{0.85};
  double v_start{0.0};
  double v_end{0.0};
  double max_accel{0.65};
  double max_decel{0.95};
  double max_lateral_accel{0.45};  // Enforces v <= sqrt(a_lat_max / |kappa|)
  double max_jerk{1.20};
};

struct TrajectoryOptResult {
  bool success{false};
  bool collision_free{false};
  std::vector<TrajectoryPoint> trajectory;
  std::vector<Eigen::Vector2d> smooth_path;
  double raw_length_m{0.0};
  double smooth_length_m{0.0};
  double raw_max_kappa{0.0};
  double smooth_max_kappa{0.0};
  double raw_kappa_sq_integral{0.0};
  double smooth_kappa_sq_integral{0.0};
  double min_clearance_m{0.0};
  double total_time_s{0.0};
  double mean_abs_jerk{0.0};
  double qp_ms{0.0};
  double speed_ms{0.0};
  int qp_iterations{0};
};

/**
 * Apollo FEM_POS_DEVIATION-inspired Sparse ADMM QP Path Smoother with
 * ESDF-derived Safe Corridor Box constraints + adaptive collision repair.
 */
class QpPathSmoother {
 public:
  explicit QpPathSmoother(QpSmootherConfig cfg = QpSmootherConfig{});

  TrajectoryOptResult smoothAndProfile(const GridMap& map,
                                       const std::vector<Eigen::Vector2d>& raw_path,
                                       const SpeedProfileConfig& speed_cfg = SpeedProfileConfig{});

  static std::vector<TrajectoryPoint> generateSpeedProfile(
      const std::vector<Eigen::Vector2d>& path,
      const SpeedProfileConfig& cfg);

  static void evaluateGeometryMetrics(const std::vector<Eigen::Vector2d>& pts,
                                      double& length_m,
                                      double& max_kappa,
                                      double& kappa_sq_integral) noexcept;

 private:
  QpSmootherConfig cfg_;
};

}  // namespace mower_core
