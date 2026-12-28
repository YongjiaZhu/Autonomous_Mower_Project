#include "mower_core/ekf_2d.hpp"

#include <cmath>

namespace mower_core {

EkfLocalizer2D::EkfLocalizer2D(EkfConfig cfg) : cfg_(cfg) {
  reset(Pose2D{0.0, 0.0, 0.0}, 0.0);
}

void EkfLocalizer2D::reset(const Pose2D& init_pose, double init_bias) {
  x_ << init_pose.x, init_pose.y, wrapAngle(init_pose.yaw), 0.0, init_bias;
  P_.setZero();
  P_(0, 0) = 1e-3;
  P_(1, 1) = 1e-3;
  P_(2, 2) = 2e-3;
  P_(3, 3) = 1e-2;
  P_(4, 4) = 1e-3;
  rejected_outliers_ = 0;
  consec_odom_rejects_ = 0;
  consec_rtk_rejects_ = 0;
}

void EkfLocalizer2D::predictImu(double gyro_z_radps, double dt) {
  if (dt <= 0.0 || dt > 0.5 || !std::isfinite(gyro_z_radps)) return;

  const double theta = x_[2];
  const double v = x_[3];
  const double bg = x_[4];
  const double omega = gyro_z_radps - bg;
  const double mid_theta = theta + 0.5 * omega * dt;

  // Nonlinear state propagation
  x_[0] += v * std::cos(mid_theta) * dt;
  x_[1] += v * std::sin(mid_theta) * dt;
  x_[2] = wrapAngle(theta + omega * dt);

  // Analytical Jacobian F = df/dx
  Eigen::Matrix<double, 5, 5> F = Eigen::Matrix<double, 5, 5>::Identity();
  F(0, 2) = -v * std::sin(mid_theta) * dt;
  F(0, 3) = std::cos(mid_theta) * dt;
  F(0, 4) = 0.5 * v * std::sin(mid_theta) * dt * dt;
  F(1, 2) = v * std::cos(mid_theta) * dt;
  F(1, 3) = std::sin(mid_theta) * dt;
  F(1, 4) = -0.5 * v * std::cos(mid_theta) * dt * dt;
  F(2, 4) = -dt;

  Eigen::Matrix<double, 5, 5> Q = Eigen::Matrix<double, 5, 5>::Zero();
  Q(0, 0) = cfg_.q_pos * dt;
  Q(1, 1) = cfg_.q_pos * dt;
  Q(2, 2) = cfg_.q_yaw * dt;
  Q(3, 3) = cfg_.q_vel * dt;
  Q(4, 4) = cfg_.q_bias * dt;

  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
}

bool EkfLocalizer2D::updateWheelSpeed(double v_odom_mps) {
  if (!std::isfinite(v_odom_mps)) return false;

  const double innov = v_odom_mps - x_[3];
  const double S = P_(3, 3) + cfg_.r_odom_vel;
  if (S <= 1e-12) return false;
  const double nis = (innov * innov) / S;
  if (nis > cfg_.nis_gate_1d && consec_odom_rejects_ < 2) {
    ++rejected_outliers_;
    ++consec_odom_rejects_;
    return false;
  }
  consec_odom_rejects_ = 0;

  const Eigen::Matrix<double, 5, 1> K = P_.col(3) / S;
  x_ += K * innov;
  x_[2] = wrapAngle(x_[2]);

  Eigen::Matrix<double, 5, 5> I_KH = Eigen::Matrix<double, 5, 5>::Identity();
  I_KH.col(3) -= K;
  // Joseph form preserves symmetry & positive definiteness
  P_ = I_KH * P_ * I_KH.transpose() + K * cfg_.r_odom_vel * K.transpose();
  return true;
}

bool EkfLocalizer2D::updateRtkPosition(const Eigen::Vector2d& xy_meas, bool float_degraded) {
  if (!xy_meas.allFinite()) return false;

  const Eigen::Vector2d innov(xy_meas.x() - x_[0], xy_meas.y() - x_[1]);
  const double r_var = float_degraded ? cfg_.r_rtk_float_pos : cfg_.r_rtk_pos;
  Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * r_var;
  const Eigen::Matrix2d S = P_.block<2, 2>(0, 0) + R;
  const Eigen::Matrix2d S_inv = S.inverse();

  const double nis = innov.transpose() * S_inv * innov;
  // Allow re-entry after long blackout or sustained divergence (avoids permanent filter lockout).
  if (nis > cfg_.nis_gate_2d && P_(0, 0) + P_(1, 1) < 0.25 && consec_rtk_rejects_ < 3) {
    ++rejected_outliers_;
    ++consec_rtk_rejects_;
    return false;
  }
  consec_rtk_rejects_ = 0;

  const Eigen::Matrix<double, 5, 2> K = P_.block<5, 2>(0, 0) * S_inv;
  x_ += K * innov;
  x_[2] = wrapAngle(x_[2]);

  Eigen::Matrix<double, 5, 5> I_KH = Eigen::Matrix<double, 5, 5>::Identity();
  I_KH.block<5, 2>(0, 0) -= K;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  return true;
}

}  // namespace mower_core
