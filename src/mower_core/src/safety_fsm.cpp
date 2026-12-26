#include "mower_core/safety_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace mower_core {

SafetyDecision SafetySupervisor::evaluate(const SafetyInputs& in) {
  SafetyDecision out;

  // 1. Highest-priority hardware/tilt safety: tip-over / pickup tilt > 24 deg
  if (std::abs(in.roll_rad) > cfg_.max_tilt_rad || std::abs(in.pitch_rad) > cfg_.max_tilt_rad) {
    mode_ = MissionMode::kEmergencyStop;
    out.mode = mode_;
    out.blade_enable = false;
    out.override_motion = true;
    out.safe_override_cmd = Twist2D{0.0, 0.0};
    out.speed_scale = 0.0;
    out.reason = "IMU_TILT_EXCEEDED_BLADE_CUTOFF";
    return out;
  }

  // 2. Data freshness & control-loop watchdog checks
  const bool scan_stale = (in.now_s - in.last_scan_s) > cfg_.scan_timeout_s ||
                          !std::isfinite(in.min_front_scan_m);
  const bool odom_stale = (in.now_s - in.last_odom_s) > cfg_.odom_timeout_s;
  const bool ctrl_stale = (in.now_s - in.last_ctrl_s) > cfg_.control_watchdog_s;
  if (scan_stale || odom_stale || ctrl_stale || in.ekf_pos_std_m > cfg_.ekf_abort_std_m) {
    mode_ = MissionMode::kSafeHold;
    out.mode = mode_;
    out.blade_enable = false;
    out.override_motion = true;
    out.safe_override_cmd = Twist2D{0.0, 0.0};
    out.speed_scale = 0.0;
    out.reason = scan_stale ? "SCAN_STALE_OR_NAN"
                            : (odom_stale ? "ODOM_TIMEOUT"
                                          : (ctrl_stale ? "CONTROL_WATCHDOG_TIMEOUT"
                                                        : "EKF_UNCERTAINTY_ABORT"));
    return out;
  }

  // 3. Active recovery backup window (instead of crashing/aborting when front LiDAR < 0.24m!)
  if (in.min_front_scan_m < cfg_.laser_emergency_stop_m) {
    recovery_until_s_ = std::max(recovery_until_s_, in.now_s + 1.20);
  }
  if (in.now_s < recovery_until_s_) {
    mode_ = MissionMode::kRecoveryBackup;
    out.mode = mode_;
    out.blade_enable = false;  // Blade IMMEDIATELY disabled before reversing!
    out.override_motion = true;
    out.safe_override_cmd = Twist2D{-0.16, 0.35};
    out.speed_scale = 0.0;
    out.reason = "PROXIMITY_BLADE_CUTOFF_AND_BACKUP";
    return out;
  }

  // 4. Battery management hysteresis (auto-return < 20%, resume >= 95%)
  if (in.battery_pct <= cfg_.low_battery_enter_pct) {
    low_bat_latched_ = true;
  } else if (in.docked && in.battery_pct >= cfg_.recharged_exit_pct) {
    low_bat_latched_ = false;
  }

  if (low_bat_latched_) {
    mode_ = MissionMode::kLowBatteryReturn;
    out.mode = mode_;
    out.blade_enable = false;  // Save energy & stay safe while returning to dock
    out.speed_scale = (in.min_front_scan_m < cfg_.laser_avoid_enter_m) ? 0.55 : 0.90;
    out.reason = in.docked ? "CHARGING_AT_DOCK" : "LOW_BATTERY_AUTO_DOCKING";
    return out;
  }

  // 5. Hysteresis local obstacle avoidance vs RTK-degraded vs Normal mowing
  const bool was_avoid = (mode_ == MissionMode::kLocalAvoid);
  const double avoid_thresh = was_avoid ? cfg_.laser_avoid_exit_m : cfg_.laser_avoid_enter_m;
  if (in.min_front_scan_m < avoid_thresh) {
    mode_ = MissionMode::kLocalAvoid;
    out.mode = mode_;
    out.blade_enable = false;  // Pause blade near unexpected obstacle bypass
    out.speed_scale = 0.50;
    out.reason = "LOCAL_OBSTACLE_AVOIDANCE";
    return out;
  }

  if (in.ekf_pos_std_m > cfg_.ekf_degrade_std_m) {
    mode_ = MissionMode::kRtkDegraded;
    out.mode = mode_;
    out.blade_enable = in.leg_requires_blade;
    out.speed_scale = 0.60;  // Throttle speed under tree-canopy RTK outage
    out.reason = "RTK_OCLUSION_COVARIANCE_THROTTLE";
    return out;
  }

  mode_ = in.leg_requires_blade ? MissionMode::kNormalMow : MissionMode::kTransit;
  out.mode = mode_;
  out.blade_enable = in.leg_requires_blade;
  out.speed_scale = 1.0;
  out.reason = "NOMINAL";
  return out;
}

}  // namespace mower_core
