#pragma once

#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <Eigen/Dense>

namespace mower_core {

struct EkfConfig {
  double q_pos{1e-4};
  double q_yaw{4e-4};
  double q_vel{5e-1};
  double q_bias{1e-6};
  double r_odom_vel{8e-3};
  double r_rtk_pos{4e-4};       // 2 cm std in RTK Fixed mode
  double r_rtk_float_pos{9e-2}; // 30 cm std in degraded Float mode
  double nis_gate_2d{9.21};     // Chi-square 99% threshold for 2 DOF
  double nis_gate_1d{6.63};     // Chi-square 99% threshold for 1 DOF
};

/**
 * 5-State Nonlinear Extended Kalman Filter: x = [px, py, yaw, v, gyro_bias]^T
 * High-rate IMU gyro prediction + wheel odom speed update + RTK-GNSS position update.
 * Supports NIS Mahalanobis outlier rejection and natural covariance inflation during RTK loss.
 */
class EkfLocalizer2D {
 public:
  explicit EkfLocalizer2D(EkfConfig cfg = EkfConfig{});

  void reset(const Pose2D& init_pose, double init_bias = 0.0);

  void predictImu(double gyro_z_radps, double dt);
  bool updateWheelSpeed(double v_odom_mps);
  bool updateRtkPosition(const Eigen::Vector2d& xy_meas, bool float_degraded = false);

  Pose2D pose() const noexcept { return Pose2D{x_[0], x_[1], x_[2]}; }
  double speedMps() const noexcept { return x_[3]; }
  double gyroBiasRadps() const noexcept { return x_[4]; }

  double positionStdM() const noexcept {
    return std::sqrt(std::max(0.0, P_(0, 0) + P_(1, 1)));
  }
  double yawStdRad() const noexcept { return std::sqrt(std::max(0.0, P_(2, 2))); }
  int rejectedOutliers() const noexcept { return rejected_outliers_; }
  const Eigen::Matrix<double, 5, 5>& covariance() const noexcept { return P_; }

 private:
  EkfConfig cfg_;
  Eigen::Matrix<double, 5, 1> x_;
  Eigen::Matrix<double, 5, 5> P_;
  int rejected_outliers_{0};
  int consec_odom_rejects_{0};
  int consec_rtk_rejects_{0};
};

}  // namespace mower_core
