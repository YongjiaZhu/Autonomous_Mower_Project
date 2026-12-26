#pragma once

#include "mower_core/qp_solver.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <vector>

namespace mower_core {

struct PathReferencePoint {
  double s{0.0};
  double remaining{0.0};
  double dist_to_goal{0.0};
  double x_ref{0.0};
  double y_ref{0.0};
  double yaw_ref{0.0};
  double curvature{0.0};
  double v_ref{0.0};
  double omega_ff{0.0};
  double lateral_error{0.0};
  double along_error{0.0};
  double heading_error{0.0};
};

class ReferenceTrajectory {
 public:
  ReferenceTrajectory() = default;
  explicit ReferenceTrajectory(const std::vector<Eigen::Vector2d>& path);

  bool empty() const noexcept { return pts_.size() < 2; }
  double totalLength() const noexcept { return s_.empty() ? 0.0 : s_.back(); }

  Eigen::Vector2d positionAt(double s_query) const noexcept;
  double headingAt(double s_query, double window = 0.20) const noexcept;
  double curvatureAt(double s_query, double preview = 0.30) const noexcept;

  PathReferencePoint query(const Pose2D& pose,
                           double max_speed,
                           double min_progress_s = 0.0) const noexcept;

 private:
  std::vector<Eigen::Vector2d> pts_;
  std::vector<double> s_;
};

/**
 * Discrete Lumped Disturbance Observer (ESO/DOB) inspired by Ocean Engineering USV observer.
 * Estimates unmodeled lateral slip velocity d_y and yaw-rate disturbance d_omega.
 */
class LumpedDisturbanceObserver {
 public:
  explicit LumpedDisturbanceObserver(double bandwidth_hz = 2.5) : bw_(bandwidth_hz) {}

  void reset() noexcept {
    has_prev_ = false;
    d_lat_ = 0.0;
    d_omega_ = 0.0;
  }

  void update(const Pose2D& pose, const Twist2D& last_cmd, double dt) noexcept;

  double lateralSlipMps() const noexcept { return d_lat_; }
  double yawDisturbanceRadps() const noexcept { return d_omega_; }

 private:
  double bw_{2.5};
  bool has_prev_{false};
  Pose2D prev_pose_{};
  double d_lat_{0.0};
  double d_omega_{0.0};
};

struct PidConfig {
  double kp_lat{2.8};
  double ki_lat{0.06};
  double kd_lat{0.18};
  double kp_yaw{1.35};
  double integral_limit{0.35};
  double max_speed{0.90};
  double max_omega{1.40};
  double max_accel{0.75};
  double max_decel{1.10};
  double max_angular_accel{2.20};
  double goal_tolerance{0.08};
};

class AntiWindupPidController {
 public:
  explicit AntiWindupPidController(PidConfig cfg = PidConfig{});

  void setPath(const std::vector<Eigen::Vector2d>& path);
  void reset() noexcept;
  ControlCommand compute(const Pose2D& pose, double dt);

 private:
  PidConfig cfg_;
  ReferenceTrajectory ref_;
  double integral_ey_{0.0};
  double filtered_dey_{0.0};
  double prev_ey_{0.0};
  bool has_prev_{false};
  double progress_s_{0.0};
  Twist2D prev_cmd_{};
};

struct MpcConfig {
  int horizon_steps{15};
  double horizon_dt{0.05};
  double max_speed{0.90};
  double max_omega{1.40};
  double max_accel{0.75};
  double max_decel{1.10};
  double max_angular_accel{2.20};
  double goal_tolerance{0.08};
  double q_ex{3.5};
  double q_ey{45.0};
  double q_etheta{4.5};
  double r_v{2.0};
  double r_omega{0.25};
  double s_dv{2.5};
  double s_domega{0.35};
  bool enable_disturbance_compensation{true};
};

/**
 * Analytical LTV Error-State Sparse QP-MPC (OSQP ADMM backend) + DOB slip compensation.
 * Includes automatic large-angle point-turn alignment and Anti-Windup PID safety fallback.
 */
class OsqpMpcController {
 public:
  explicit OsqpMpcController(MpcConfig cfg = MpcConfig{});

  void setPath(const std::vector<Eigen::Vector2d>& path);
  void reset() noexcept;
  ControlCommand compute(const Pose2D& pose, double dt);

  const LumpedDisturbanceObserver& disturbanceObserver() const noexcept { return dob_; }

 private:
  MpcConfig cfg_;
  ReferenceTrajectory ref_;
  SparseAdmmQpSolver qp_;
  AntiWindupPidController fallback_pid_;
  LumpedDisturbanceObserver dob_;
  double progress_s_{0.0};
  Twist2D prev_cmd_{};
};

}  // namespace mower_core
