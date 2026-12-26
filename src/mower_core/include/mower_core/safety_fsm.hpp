#pragma once

#include "mower_core/types.hpp"

#include <string>

namespace mower_core {

enum class MissionMode {
  kIdle = 0,
  kNormalMow,
  kTransit,
  kLocalAvoid,
  kRtkDegraded,
  kLowBatteryReturn,
  kRecoveryBackup,
  kSafeHold,
  kEmergencyStop
};

inline const char* modeToString(MissionMode m) noexcept {
  switch (m) {
    case MissionMode::kIdle: return "IDLE";
    case MissionMode::kNormalMow: return "NORMAL_MOW";
    case MissionMode::kTransit: return "TRANSIT";
    case MissionMode::kLocalAvoid: return "LOCAL_AVOID";
    case MissionMode::kRtkDegraded: return "RTK_DEGRADED";
    case MissionMode::kLowBatteryReturn: return "LOW_BAT_RETURN";
    case MissionMode::kRecoveryBackup: return "RECOVERY_BACKUP";
    case MissionMode::kSafeHold: return "SAFE_HOLD";
    case MissionMode::kEmergencyStop: return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}

struct SafetyConfig {
  double scan_timeout_s{0.50};
  double odom_timeout_s{0.35};
  double control_watchdog_s{0.20};
  double laser_emergency_stop_m{0.24}; // Measured in forward-offset laser_link frame!
  double laser_avoid_enter_m{0.58};
  double laser_avoid_exit_m{0.72};     // Hysteresis prevents mode chattering
  double max_tilt_rad{0.42};           // ~24 deg roll/pitch tilt cuts blade immediately
  double ekf_degrade_std_m{0.18};
  double ekf_abort_std_m{0.85};
  double low_battery_enter_pct{20.0};
  double recharged_exit_pct{95.0};
};

struct SafetyInputs {
  double now_s{0.0};
  double last_scan_s{0.0};
  double last_odom_s{0.0};
  double last_ctrl_s{0.0};
  double min_front_scan_m{10.0};
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double ekf_pos_std_m{0.02};
  double battery_pct{100.0};
  bool leg_requires_blade{true};
  bool docked{false};
};

struct SafetyDecision {
  MissionMode mode{MissionMode::kNormalMow};
  double speed_scale{1.0};
  bool blade_enable{false};
  bool override_motion{false};
  Twist2D safe_override_cmd{};
  std::string reason{"OK"};
};

class SafetySupervisor {
 public:
  explicit SafetySupervisor(SafetyConfig cfg = SafetyConfig{}) : cfg_(cfg) {}

  SafetyDecision evaluate(const SafetyInputs& in);
  MissionMode mode() const noexcept { return mode_; }
  void reset() noexcept {
    mode_ = MissionMode::kNormalMow;
    recovery_until_s_ = -1.0;
    low_bat_latched_ = false;
  }

 private:
  SafetyConfig cfg_;
  MissionMode mode_{MissionMode::kNormalMow};
  double recovery_until_s_{-1.0};
  bool low_bat_latched_{false};
};

}  // namespace mower_core
