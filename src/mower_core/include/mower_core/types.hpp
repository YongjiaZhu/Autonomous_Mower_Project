#pragma once

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <vector>

namespace mower_core {

constexpr double kPi = 3.14159265358979323846;

inline double wrapAngle(double angle_rad) noexcept {
  double a = std::fmod(angle_rad + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

template <typename T>
inline T clampVal(T v, T lo, T hi) noexcept {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Twist2D {
  double v{0.0};
  double omega{0.0};
};

/**
 * Exact Husqvarna 415X physical geometry relative to base_link (from mower_415x.urdf.xacro).
 * Accounts for rear-axle offset (-0.190 m) and forward LiDAR lever-arm (+0.100 m).
 */
struct RobotFootprint {
  double rear_x{-0.305};             // Rear bumper x in base_link [m]
  double front_x{0.305};             // Front bumper x in base_link [m]
  double half_width{0.225};          // Half chassis width (0.450 m / 2) [m]
  double drive_axle_x{-0.190};       // Differential drive axle offset [m]
  double laser_x{0.100};             // laser_link forward offset from base_link [m]
  double blade_width{0.220};         // Cutting disk diameter [m]
  double circumscribed_radius{0.380}; // sqrt(0.305^2 + 0.225^2) ≈ 0.379 m

  Pose2D laserPose(const Pose2D& base) const noexcept {
    const double c = std::cos(base.yaw);
    const double s = std::sin(base.yaw);
    return Pose2D{base.x + c * laser_x, base.y + s * laser_x, base.yaw};
  }

  std::array<Eigen::Vector2d, 4> cornersWorld(const Pose2D& base,
                                              double extra_margin = 0.0) const noexcept {
    const double rx = rear_x - extra_margin;
    const double fx = front_x + extra_margin;
    const double hw = half_width + extra_margin;
    const std::array<Eigen::Vector2d, 4> local = {
        Eigen::Vector2d(fx, hw),
        Eigen::Vector2d(fx, -hw),
        Eigen::Vector2d(rx, -hw),
        Eigen::Vector2d(rx, hw),
    };
    const double c = std::cos(base.yaw);
    const double s = std::sin(base.yaw);
    std::array<Eigen::Vector2d, 4> out;
    for (size_t i = 0; i < 4; ++i) {
      out[i].x() = base.x + c * local[i].x() - s * local[i].y();
      out[i].y() = base.y + s * local[i].x() + c * local[i].y();
    }
    return out;
  }
};

struct ControlCommand {
  double v{0.0};
  double omega{0.0};
  double cross_track_error{0.0};
  double heading_error{0.0};
  double remaining_length{0.0};
  double compute_ms{0.0};
  bool blade_enable{true};
  bool goal_reached{false};
  bool solver_ok{true};
};


/**
 * Exact planar lever-arm velocity compensation: v_base = v_meas - omega x r.
 * For a sensor/wheel frame offset r = (rx, ry) in base_link and yaw rate omega_z:
 *   v_base_x = v_meas_x + omega_z * ry
 *   v_base_y = v_meas_y - omega_z * rx
 */
inline Eigen::Vector2d compensateLeverArmVelocity(const Eigen::Vector2d& v_meas_body,
                                                  double omega_z_radps,
                                                  const Eigen::Vector2d& lever_arm_xy) noexcept {
  return Eigen::Vector2d(
      v_meas_body.x() + omega_z_radps * lever_arm_xy.y(),
      v_meas_body.y() - omega_z_radps * lever_arm_xy.x());
}

}  // namespace mower_core
