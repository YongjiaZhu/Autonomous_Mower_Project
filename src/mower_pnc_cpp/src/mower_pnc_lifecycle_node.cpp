#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "mower_core/astar.hpp"
#include "mower_core/controllers.hpp"
#include "mower_core/coverage.hpp"
#include "mower_core/ekf_2d.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/local_planners.hpp"
#include "mower_core/obstacle_tracker.hpp"
#include "mower_core/safety_fsm.hpp"
#include "mower_core/types.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace mower_pnc_cpp {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using namespace mower_core;

namespace {

void quatToRpy(double x, double y, double z, double w,
               double& roll, double& pitch, double& yaw) noexcept {
  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (w * y - z * x);
  pitch = (std::abs(sinp) >= 1.0) ? std::copysign(kPi * 0.5, sinp) : std::asin(sinp);

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

class MowerPncLifecycleNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit MowerPncLifecycleNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp_lifecycle::LifecycleNode("mower_pnc_node", options) {
    declare_parameter<std::string>("world_sdf_path", "");
    declare_parameter<std::string>("map_yaml_path", "");
    declare_parameter<bool>("unknown_as_obstacle", true);
    declare_parameter<double>("map_resolution_m", 0.05);
    declare_parameter<double>("inflation_radius_m", 0.45);
    declare_parameter<double>("max_speed_mps", 0.85);
    declare_parameter<double>("stripe_spacing_m", 0.21);
    declare_parameter<double>("control_rate_hz", 20.0);
    declare_parameter<bool>("enable_dob_compensation", true);
    declare_parameter<bool>("enable_tree_rtk_occlusion", true);
    declare_parameter<bool>("enable_laser_handover", true);
    declare_parameter<double>("imu_lever_arm_x_m", 0.05);
    declare_parameter<double>("imu_lever_arm_y_m", 0.0);
    declare_parameter<double>("blade_spin_radps", 35.0);
    declare_parameter<double>("tree_center_x", -2.40);
    declare_parameter<double>("tree_center_y", 2.15);
    declare_parameter<double>("tree_occlusion_radius_m", 1.15);
    declare_parameter<double>("dock_x", -3.20);
    declare_parameter<double>("dock_y", -3.10);
    declare_parameter<double>("battery_drain_pct_per_s", 0.06);
    declare_parameter<bool>("auto_activate", true);
    declare_parameter<std::string>("result_json_path", "");
    declare_parameter<double>("odom_origin_x", -2.8);
    declare_parameter<double>("odom_origin_y", -2.2);
    declare_parameter<double>("odom_origin_yaw", 0.0);
  }

  double monoNowS() const noexcept {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    const std::string map_yaml = get_parameter("map_yaml_path").as_string();
    const std::string sdf_path = get_parameter("world_sdf_path").as_string();
    const double res = get_parameter("map_resolution_m").as_double();
    const double infl = get_parameter("inflation_radius_m").as_double();
    const bool unk_occ = get_parameter("unknown_as_obstacle").as_bool();
    if (map_yaml.empty() && sdf_path.empty()) {
      RCLCPP_ERROR(get_logger(), "Both map_yaml_path and world_sdf_path are empty!");
      return CallbackReturn::FAILURE;
    }

    try {
      if (!map_yaml.empty()) {
        map_ = GridMap::fromRosMapYaml(map_yaml, infl, unk_occ);
        RCLCPP_INFO(get_logger(), "Loaded SLAM occupancy map from YAML: %s", map_yaml.c_str());
      } else {
        map_ = GridMap::fromSdfFile(sdf_path, res, infl);
        RCLCPP_INFO(get_logger(), "Loaded prior C-space from SDF: %s", sdf_path.c_str());
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Failed to load C-space map: %s", e.what());
      return CallbackReturn::FAILURE;
    }

    MpcConfig mcfg;
    mcfg.max_speed = get_parameter("max_speed_mps").as_double();
    mcfg.enable_disturbance_compensation = get_parameter("enable_dob_compensation").as_bool();
    mpc_ = std::make_unique<OsqpMpcController>(mcfg);

    DwaConfig dcfg;
    dcfg.max_speed = mcfg.max_speed * 0.70;
    dwa_ = std::make_unique<DwaLocalPlanner>(dcfg);

    ekf_ = std::make_unique<EkfLocalizer2D>();
    safety_ = std::make_unique<SafetySupervisor>();

    // Isolated CallbackGroups: real-time control loop CANNOT be starved by planning/fault tasks!
    sensor_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    control_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    aux_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    watchdog_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sensor_opts;
    sensor_opts.callback_group = sensor_cb_group_;
    rclcpp::SubscriptionOptions aux_opts;
    aux_opts.callback_group = aux_cb_group_;

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(),
        std::bind(&MowerPncLifecycleNode::onOdom, this, std::placeholders::_1), sensor_opts);
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", rclcpp::SensorDataQoS(),
        std::bind(&MowerPncLifecycleNode::onImu, this, std::placeholders::_1), sensor_opts);
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        std::bind(&MowerPncLifecycleNode::onScan, this, std::placeholders::_1), sensor_opts);

    // Fault-injection topic: blocks aux thread for N ms to prove CallbackGroup isolation!
    sub_stall_inject_ = create_subscription<std_msgs::msg::Int32>(
        "/mower/inject_slow_callback_ms", rclcpp::QoS(10),
        std::bind(&MowerPncLifecycleNode::onInjectSlowCallback, this, std::placeholders::_1),
        aux_opts);

    pub_cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::QoS(10));
    pub_blade_ = create_publisher<std_msgs::msg::Bool>("/mower/blade_enable", rclcpp::QoS(10));
    pub_blade_vel_ = create_publisher<std_msgs::msg::Float64>("/mower/blade_cmd_vel", rclcpp::QoS(10));

    // Laser localization handover subscribers (slam_toolbox /pose and nav2_amcl /amcl_pose)
    sub_slam_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/pose", rclcpp::QoS(10),
        std::bind(&MowerPncLifecycleNode::onLaserPose, this, std::placeholders::_1), sensor_opts);
    sub_amcl_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", rclcpp::QoS(10),
        std::bind(&MowerPncLifecycleNode::onLaserPose, this, std::placeholders::_1), sensor_opts);

    // message_filters ApproximateTime sync for /odom + /imu (omega x r lever-arm velocity compensation)
    mf_odom_.subscribe(this, "/odom", rmw_qos_profile_sensor_data);
    mf_imu_.subscribe(this, "/imu", rmw_qos_profile_sensor_data);
    sync_odom_imu_ = std::make_shared<OdomImuSync>(OdomImuPolicy(20), mf_odom_, mf_imu_);
    sync_odom_imu_->registerCallback(
        std::bind(&MowerPncLifecycleNode::onSyncedOdomImu, this, std::placeholders::_1, std::placeholders::_2));

    // BehaviorTree.CPP v3 Mission Executive
    bt_factory_.registerSimpleCondition("IsEmergencyStop", [this](BT::TreeNode&) {
      return bt_mode_ == MissionMode::kEmergencyStop ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    bt_factory_.registerSimpleAction("StopAndCutBlade", [this](BT::TreeNode&) {
      bt_branch_ = "EMERGENCY_STOP_CUT_BLADE"; return BT::NodeStatus::SUCCESS;
    });
    bt_factory_.registerSimpleCondition("IsLowBattery", [this](BT::TreeNode&) {
      return bt_mode_ == MissionMode::kLowBatteryReturn ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    bt_factory_.registerSimpleAction("ReturnToDock", [this](BT::TreeNode&) {
      bt_branch_ = "LOW_BATTERY_RETURN_DOCK"; return BT::NodeStatus::SUCCESS;
    });
    bt_factory_.registerSimpleCondition("IsObstacleClose", [this](BT::TreeNode&) {
      return (bt_mode_ == MissionMode::kLocalAvoid || bt_mode_ == MissionMode::kRecoveryBackup)
                 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    bt_factory_.registerSimpleAction("AvoidObstacleBladeOff", [this](BT::TreeNode&) {
      bt_branch_ = "LOCAL_AVOID_BLADE_OFF"; return BT::NodeStatus::SUCCESS;
    });
    bt_factory_.registerSimpleAction("ExecuteCoverageMow", [this](BT::TreeNode&) {
      bt_branch_ = "COVERAGE_MOW_QP_MPC"; return BT::NodeStatus::SUCCESS;
    });
    try {
      const std::string bt_xml = ament_index_cpp::get_package_share_directory("mower_pnc_cpp") + "/config/mower_mission_bt.xml";
      bt_tree_ = bt_factory_.createTreeFromFile(bt_xml);
      bt_ready_ = true;
      RCLCPP_INFO(get_logger(), "Loaded BehaviorTree.CPP v3 mission tree: %s", bt_xml.c_str());
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "BT.CPP XML load skipped: %s", e.what());
    }
    pub_telemetry_ =
        create_publisher<std_msgs::msg::String>("/mower/telemetry_json", rclcpp::QoS(10));
    pub_plan_path_ = create_publisher<nav_msgs::msg::Path>(
        "/mower/planned_path", rclcpp::QoS(1).transient_local());
    pub_actual_path_ = create_publisher<nav_msgs::msg::Path>("/mower/actual_path", rclcpp::QoS(5));
    pub_blade_marker_ =
        create_publisher<visualization_msgs::msg::Marker>("/mower/blade_marker", rclcpp::QoS(5));

    RCLCPP_INFO(get_logger(),
                "Configured MowerPncLifecycleNode: map %dx%d (res=%.2fm), free=%d, lawn=%d",
                map_.width(), map_.height(), map_.resolution(),
                map_.countFreeCells(), map_.countLawnCells());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    pub_cmd_vel_->on_activate();
    pub_blade_->on_activate();
    pub_blade_vel_->on_activate();
    pub_telemetry_->on_activate();
    pub_plan_path_->on_activate();
    pub_actual_path_->on_activate();
    pub_blade_marker_->on_activate();

    const double now = monoNowS();
    mission_start_mono_s_ = now;
    last_ctrl_mono_s_.store(now);
    active_.store(true);

    const double hz = std::max(5.0, get_parameter("control_rate_hz").as_double());
    const auto period = std::chrono::duration<double>(1.0 / hz);
    control_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&MowerPncLifecycleNode::onControlTick, this), control_cb_group_);

    // Independent 50 Hz hardware-interlock watchdog on separate callback group
    watchdog_timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&MowerPncLifecycleNode::onWatchdogTick, this), watchdog_cb_group_);

    RCLCPP_INFO(get_logger(), "Activated MowerPncLifecycleNode at %.1f Hz!", hz);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    active_.store(false);
    if (control_timer_) control_timer_->cancel();
    if (watchdog_timer_) watchdog_timer_->cancel();
    publishSafeStop();
    writeFinalReportIfConfigured();
    pub_cmd_vel_->on_deactivate();
    pub_blade_->on_deactivate();
    pub_blade_vel_->on_deactivate();
    pub_telemetry_->on_deactivate();
    pub_plan_path_->on_deactivate();
    pub_actual_path_->on_deactivate();
    pub_blade_marker_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    control_timer_.reset();
    watchdog_timer_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override {
    active_.store(false);
    publishSafeStop();
    writeFinalReportIfConfigured();
    return CallbackReturn::SUCCESS;
  }

  void flushFinalReport() {
    std::lock_guard<std::mutex> lk(state_mtx_);
    writeFinalReportIfConfigured();
  }

 private:
  void publishSafeStop() {
    if (pub_cmd_vel_ && pub_cmd_vel_->is_activated()) {
      pub_cmd_vel_->publish(geometry_msgs::msg::Twist{});
    }
    if (pub_blade_ && pub_blade_->is_activated()) {
      std_msgs::msg::Bool b;
      b.data = false;
      pub_blade_->publish(b);
      std_msgs::msg::Float64 bv;
      bv.data = b.data ? get_parameter("blade_spin_radps").as_double() : 0.0;
      if (pub_blade_vel_ && pub_blade_vel_->is_activated()) pub_blade_vel_->publish(bv);
    }
  }


  void onSyncedOdomImu(const nav_msgs::msg::Odometry::ConstSharedPtr& odom,
                       const sensor_msgs::msg::Imu::ConstSharedPtr& imu) {
    const Eigen::Vector2d v_meas(odom->twist.twist.linear.x, odom->twist.twist.linear.y);
    const Eigen::Vector2d lever(get_parameter("imu_lever_arm_x_m").as_double(),
                                get_parameter("imu_lever_arm_y_m").as_double());
    const Eigen::Vector2d v_comp = compensateLeverArmVelocity(v_meas, imu->angular_velocity.z, lever);
    last_lever_comp_vx_.store(v_comp.x());
    ++sync_pairs_;
  }

  void onLaserPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (!get_parameter("enable_laser_handover").as_bool()) return;
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!ekf_initialized_) return;
    const double tx = get_parameter("tree_center_x").as_double();
    const double ty = get_parameter("tree_center_y").as_double();
    const double tr = get_parameter("tree_occlusion_radius_m").as_double();
    const bool under_tree = std::hypot(raw_odom_pose_.x - tx, raw_odom_pose_.y - ty) < tr;
    // Hand over localization to slam_toolbox / AMCL whenever RTK is occluded or covariance inflates
    if (under_tree || ekf_->positionStdM() > 0.16) {
      if (ekf_->updateRtkPosition(
              Eigen::Vector2d(msg->pose.pose.position.x, msg->pose.pose.position.y), true)) {
        ++laser_handovers_;
      }
    }
  }

  void onInjectSlowCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    const int ms = std::clamp(msg->data, 1, 2000);
    RCLCPP_WARN(get_logger(),
                "[FAULT INJECTION] Stalling non-critical callback group for %d ms...", ms);
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    ++injected_stalls_;
    RCLCPP_INFO(get_logger(),
                "[FAULT INJECTION] Aux stall finished. Control deadline_missed=%d watchdog_trips=%d",
                deadline_missed_.load(), watchdog_trips_.load());
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double now = monoNowS();
    double r = 0, p = 0, y = 0;
    quatToRpy(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w,
              r, p, y);
    const double wz = msg->angular_velocity.z;
    if (!std::isfinite(wz)) return;

    std::lock_guard<std::mutex> lk(state_mtx_);
    roll_rad_ = r;
    pitch_rad_ = p;
    if (ekf_initialized_ && last_imu_mono_s_ > 0.0) {
      const double dt = std::clamp(now - last_imu_mono_s_, 0.001, 0.10);
      ekf_->predictImu(wz, dt);
    }
    last_imu_mono_s_ = now;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const double now = monoNowS();
    double r = 0, p = 0, yaw = 0;
    const auto& q = msg->pose.pose.orientation;
    quatToRpy(q.x, q.y, q.z, q.w, r, p, yaw);
    const double ox = get_parameter("odom_origin_x").as_double();
    const double oy = get_parameter("odom_origin_y").as_double();
    const double oyaw = get_parameter("odom_origin_yaw").as_double();
    const double c0 = std::cos(oyaw), s0 = std::sin(oyaw);
    const double rx = msg->pose.pose.position.x;
    const double ry = msg->pose.pose.position.y;
    const Pose2D raw_pose{ox + c0 * rx - s0 * ry, oy + s0 * rx + c0 * ry, wrapAngle(oyaw + yaw)};
    const double v_lin = msg->twist.twist.linear.x;
    if (!std::isfinite(raw_pose.x) || !std::isfinite(raw_pose.y)) return;

    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!ekf_initialized_) {
      ekf_->reset(raw_pose, 0.0);
      ekf_initialized_ = true;
      prev_truth_xy_ = Eigen::Vector2d(raw_pose.x, raw_pose.y);
      buildMissionPlanLocked(Eigen::Vector2d(raw_pose.x, raw_pose.y));
    } else {
      ekf_->updateWheelSpeed(v_lin);
      ++odom_count_;
      // 5 Hz simulated RTK-GNSS update (with automatic tree-canopy blackout!)
      const bool tree_occ_enabled = get_parameter("enable_tree_rtk_occlusion").as_bool();
      const double tx = get_parameter("tree_center_x").as_double();
      const double ty = get_parameter("tree_center_y").as_double();
      const double tr = get_parameter("tree_occlusion_radius_m").as_double();
      const bool under_tree =
          tree_occ_enabled && (std::hypot(raw_pose.x - tx, raw_pose.y - ty) < tr);
      if (!under_tree && (odom_count_ % 6 == 0)) {
        ekf_->updateRtkPosition(Eigen::Vector2d(raw_pose.x, raw_pose.y));
      }
      const Eigen::Vector2d cur_xy(raw_pose.x, raw_pose.y);
      driven_m_ += (cur_xy - prev_truth_xy_).norm();
      if (current_blade_on_ && tracker_initialized_) {
        coverage_tracker_.markSegment(prev_truth_xy_, cur_xy);
      }
      prev_truth_xy_ = cur_xy;
    }
    raw_odom_pose_ = raw_pose;
    last_odom_mono_s_ = now;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const double now = monoNowS();
    double min_front = 10.0;
    std::vector<Eigen::Vector2d> local_pts;

    Pose2D est_pose;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (!ekf_initialized_) {
        last_scan_mono_s_ = now;
        min_front_scan_m_ = 10.0;
        return;
      }
      est_pose = ekf_->pose();
    }

    const Pose2D laser_pose = footprint_.laserPose(est_pose);
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const float rng = msg->ranges[i];
      if (!std::isfinite(rng) || rng < msg->range_min || rng > msg->range_max) continue;
      const double ang = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      // Front +/- 38 deg sector for forward proximity protection
      if (std::abs(ang) <= 0.66) {
        min_front = std::min(min_front, static_cast<double>(rng));
      }
      if (rng < 2.2f && (i % 4 == 0)) {
        const double wa = laser_pose.yaw + ang;
        const Eigen::Vector2d wp(laser_pose.x + rng * std::cos(wa),
                                 laser_pose.y + rng * std::sin(wa));
        // Only register points that are NOT already known static walls (i.e. dynamic obstacles!)
        if (map_.clearanceWorld(wp) > 0.35f) {
          local_pts.push_back(wp);
        }
      }
    }

    // Feed full 2D LaserScan into pure C++17 LidarObstacleTracker (ESDF bg subtraction + clustering + 4D CV-KF)
    LaserScan2D scan2d;
    scan2d.angle_min = msg->angle_min;
    scan2d.angle_increment = msg->angle_increment;
    scan2d.range_min = msg->range_min;
    scan2d.range_max = msg->range_max;
    scan2d.ranges.assign(msg->ranges.begin(), msg->ranges.end());

    std::lock_guard<std::mutex> lk(state_mtx_);
    const double scan_dt = (last_scan_mono_s_ > 0.0) ? clampVal(now - last_scan_mono_s_, 0.02, 0.30) : 0.10;
    tracked_dynamic_obstacles_ = lidar_tracker_.update(scan2d, est_pose, map_, scan_dt);
    min_front_scan_m_ = min_front;
    dynamic_scan_pts_ = std::move(local_pts);
    last_scan_mono_s_ = now;
  }

  void buildMissionPlanLocked(const Eigen::Vector2d& start_xy) {
    CoverageConfig ccfg;
    ccfg.stripe_spacing_m = get_parameter("stripe_spacing_m").as_double();
    ccfg.include_perimeter_contour = true;
    ccfg.enable_two_opt_tsp = true;
    BcdCoveragePlanner planner(ccfg);

    Eigen::Vector2d safe_start = start_xy;
    if (!map_.isInflatedFreeWorld(safe_start)) {
      safe_start = Eigen::Vector2d(-2.8, -2.2);
    }

    coverage_plan_ = planner.plan(map_, safe_start);
    coverage_tracker_ = CoverageTracker(map_, safe_start, footprint_.blade_width);
    tracker_initialized_ = true;
    leg_idx_ = 0;
    mission_completed_ = !coverage_plan_.success;

    if (coverage_plan_.success && !coverage_plan_.legs.empty()) {
      mpc_->setPath(coverage_plan_.legs[0].waypoints);
      publishPlannedPathLocked();
      RCLCPP_INFO(get_logger(),
                  "Coverage plan ready: axis=%s, cells=%d, swaths=%d, total=%.1fm, planned=%.1f%% (%.1fms)",
                  coverage_plan_.selected_axis.c_str(), coverage_plan_.num_cells,
                  coverage_plan_.num_mow_swaths, coverage_plan_.total_length_m,
                  coverage_plan_.planned_coverage_pct, coverage_plan_.compute_ms);
    }
  }

  void publishPlannedPathLocked() {
    if (!pub_plan_path_ || !pub_plan_path_->is_activated()) return;
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "map";
    path_msg.header.stamp = now();
    for (const auto& leg : coverage_plan_.legs) {
      for (const auto& pt : leg.waypoints) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path_msg.header;
        ps.pose.position.x = pt.x();
        ps.pose.position.y = pt.y();
        ps.pose.orientation.w = 1.0;
        path_msg.poses.push_back(ps);
      }
    }
    pub_plan_path_->publish(path_msg);
  }

  void onWatchdogTick() {
    if (!active_.load()) return;
    const double age = monoNowS() - last_ctrl_mono_s_.load();
    if (age > 0.25) {
      ++watchdog_trips_;
      publishSafeStop();
    }
  }

  void onControlTick() {
    if (!active_.load()) return;
    const auto t_tick = std::chrono::steady_clock::now();
    const double now_s = monoNowS();
    const double prev_s = last_ctrl_mono_s_.exchange(now_s);
    const double dt = std::clamp(now_s - prev_s, 0.01, 0.25);
    const double target_dt = 1.0 / std::max(5.0, get_parameter("control_rate_hz").as_double());
    if (dt > target_dt * 1.8 && control_ticks_ > 5) {
      ++deadline_missed_;
    }
    ++control_ticks_;

    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!ekf_initialized_ || !coverage_plan_.success) {
      publishSafeStop();
      return;
    }

    if (mission_completed_) {
      current_blade_on_ = false;
      publishSafeStop();
      if (control_ticks_ % 20 == 0) {
        publishTelemetryLocked("COMPLETED");
        writeFinalReportIfConfigured();
      }
      return;
    }

    const Pose2D est_pose = ekf_->pose();
    const Eigen::Vector2d dock_xy(get_parameter("dock_x").as_double(),
                                  get_parameter("dock_y").as_double());
    const bool at_dock = (Eigen::Vector2d(est_pose.x, est_pose.y) - dock_xy).norm() < 0.35;

    // Simulate realistic battery discharge / dock fast-charging
    const double drain = get_parameter("battery_drain_pct_per_s").as_double();
    if (at_dock && safety_->mode() == MissionMode::kLowBatteryReturn) {
      battery_pct_ = std::min(100.0, battery_pct_ + 15.0 * dt);
    } else {
      battery_pct_ = std::max(5.0, battery_pct_ - drain * (current_blade_on_ ? 1.0 : 0.4) * dt);
    }

    const auto& cur_leg = coverage_plan_.legs[leg_idx_];
    SafetyInputs sin;
    sin.now_s = now_s;
    sin.last_scan_s = (last_scan_mono_s_ > 0.0) ? last_scan_mono_s_ : now_s;
    sin.last_odom_s = last_odom_mono_s_;
    sin.last_ctrl_s = now_s;
    sin.min_front_scan_m = dynamic_scan_pts_.empty() ? std::max(min_front_scan_m_, 0.65) : min_front_scan_m_;
    sin.roll_rad = roll_rad_;
    sin.pitch_rad = pitch_rad_;
    sin.ekf_pos_std_m = ekf_->positionStdM();
    sin.battery_pct = battery_pct_;
    sin.leg_requires_blade = cur_leg.blade_on;
    sin.docked = at_dock;

    const SafetyDecision sdec = safety_->evaluate(sin);
    bt_mode_ = sdec.mode;
    if (bt_ready_) bt_tree_.tickRoot();
    geometry_msgs::msg::Twist out_twist;
    current_blade_on_ = sdec.blade_enable;

    if (sdec.override_motion) {
      out_twist.linear.x = sdec.safe_override_cmd.v;
      out_twist.angular.z = sdec.safe_override_cmd.omega;
    } else if (sdec.mode == MissionMode::kLowBatteryReturn) {
      if (!returning_to_dock_) {
        resume_pose_ = Eigen::Vector2d(est_pose.x, est_pose.y);
        AStarPlanner astar;
        const auto dp = astar.plan(map_, resume_pose_, dock_xy);
        if (dp.success) {
          mpc_->setPath(dp.path);
          returning_to_dock_ = true;
        }
      }
      if (at_dock) {
        out_twist.linear.x = 0.0;
        out_twist.angular.z = 0.0;
      } else {
        const auto c = mpc_->compute(est_pose, dt);
        out_twist.linear.x = c.v * sdec.speed_scale;
        out_twist.angular.z = c.omega;
      }
    } else {
      if (returning_to_dock_) {
        // Recharged! Resume exact interrupted leg
        returning_to_dock_ = false;
        mpc_->setPath(coverage_plan_.legs[leg_idx_].waypoints);
      }

      if (sdec.mode == MissionMode::kLocalAvoid && !dynamic_scan_pts_.empty()) {
        const Eigen::Vector2d goal_pt = cur_leg.waypoints.back();
        const auto dwa_res = dwa_->plan(
            map_, est_pose, last_cmd_, footprint_, goal_pt, dt, dynamic_scan_pts_);
        if (dwa_res.feasible) {
          out_twist.linear.x = dwa_res.v;
          out_twist.angular.z = dwa_res.omega;
        } else {
          out_twist.linear.x = -0.12;
          out_twist.angular.z = 0.40;
        }
      } else {
        const ControlCommand c = mpc_->compute(est_pose, dt);
        mpc_times_ms_.push_back(c.compute_ms);
        if (mpc_times_ms_.size() > 2000) {
          mpc_times_ms_.erase(mpc_times_ms_.begin(), mpc_times_ms_.begin() + 500);
        }
        if (c.goal_reached) {
          ++leg_idx_;
          if (leg_idx_ >= coverage_plan_.legs.size()) {
            mission_completed_ = true;
            current_blade_on_ = false;
            out_twist = geometry_msgs::msg::Twist{};
            RCLCPP_INFO(get_logger(),
                        "MISSION COMPLETED! Actual coverage=%.2f%%, driven=%.1fm, elapsed=%.1fs",
                        coverage_tracker_.coveragePercent(), driven_m_,
                        now_s - mission_start_mono_s_);
            writeFinalReportIfConfigured();
          } else {
            mpc_->setPath(coverage_plan_.legs[leg_idx_].waypoints);
          }
        } else {
          out_twist.linear.x = c.v * sdec.speed_scale;
          out_twist.angular.z = c.omega;
        }
      }
    }

    last_cmd_ = Twist2D{out_twist.linear.x, out_twist.angular.z};
    pub_cmd_vel_->publish(out_twist);

    std_msgs::msg::Bool bmsg;
    bmsg.data = current_blade_on_;
    pub_blade_->publish(bmsg);

    const double tick_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_tick).count();
    loop_times_ms_.push_back(tick_ms);

    if (control_ticks_ % 10 == 0) {
      publishTelemetryLocked(modeToString(sdec.mode));
      publishVisualizationLocked(est_pose);
    }
  }

  void publishVisualizationLocked(const Pose2D& est_pose) {
    if (pub_actual_path_ && pub_actual_path_->is_activated()) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "map";
      ps.header.stamp = now();
      ps.pose.position.x = est_pose.x;
      ps.pose.position.y = est_pose.y;
      ps.pose.orientation.w = 1.0;
      actual_path_msg_.header = ps.header;
      actual_path_msg_.poses.push_back(ps);
      if (actual_path_msg_.poses.size() > 2500) {
        actual_path_msg_.poses.erase(actual_path_msg_.poses.begin(),
                                     actual_path_msg_.poses.begin() + 500);
      }
      pub_actual_path_->publish(actual_path_msg_);
    }

    if (pub_blade_marker_ && pub_blade_marker_->is_activated()) {
      visualization_msgs::msg::Marker mk;
      mk.header.frame_id = "base_link";
      mk.header.stamp = now();
      mk.ns = "blade_safety";
      mk.id = 1;
      mk.type = visualization_msgs::msg::Marker::CYLINDER;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.position.z = 0.06;
      mk.pose.orientation.w = 1.0;
      mk.scale.x = footprint_.blade_width;
      mk.scale.y = footprint_.blade_width;
      mk.scale.z = 0.02;
      mk.color.a = 0.80f;
      mk.color.r = current_blade_on_ ? 0.10f : 0.92f;
      mk.color.g = current_blade_on_ ? 0.85f : 0.15f;
      mk.color.b = 0.15f;
      pub_blade_marker_->publish(mk);
    }
  }

  void computeTimingStats(const std::vector<double>& v,
                          double& mean, double& p99, double& wcet) const {
    if (v.empty()) {
      mean = p99 = wcet = 0.0;
      return;
    }
    auto cp = v;
    std::sort(cp.begin(), cp.end());
    mean = std::accumulate(cp.begin(), cp.end(), 0.0) / static_cast<double>(cp.size());
    p99 = cp[static_cast<size_t>(0.99 * (cp.size() - 1))];
    wcet = cp.back();
  }

  void publishTelemetryLocked(const std::string& mode_str) {
    if (!pub_telemetry_ || !pub_telemetry_->is_activated()) return;
    double m_mean = 0, m_p99 = 0, m_wcet = 0;
    computeTimingStats(mpc_times_ms_, m_mean, m_p99, m_wcet);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "{\"mode\":\"" << mode_str << "\","
        << "\"blade_on\":" << (current_blade_on_ ? "true" : "false") << ","
        << "\"leg\":" << leg_idx_ << ","
        << "\"total_legs\":" << coverage_plan_.legs.size() << ","
        << "\"planned_cov_pct\":" << coverage_plan_.planned_coverage_pct << ","
        << "\"actual_cov_pct\":" << coverage_tracker_.coveragePercent() << ","
        << "\"driven_m\":" << driven_m_ << ","
        << "\"battery_pct\":" << battery_pct_ << ","
        << "\"ekf_std_m\":" << ekf_->positionStdM() << ","
        << "\"dob_slip_mps\":" << mpc_->disturbanceObserver().lateralSlipMps() << ","
        << "\"mpc_mean_ms\":" << m_mean << ","
        << "\"mpc_p99_ms\":" << m_p99 << ","
        << "\"mpc_wcet_ms\":" << m_wcet << ","
        << "\"deadline_missed\":" << deadline_missed_.load() << ","
        << "\"watchdog_trips\":" << watchdog_trips_.load() << ","
        << "\"injected_stalls\":" << injected_stalls_.load() << ","
        << "\"sync_pairs\":" << sync_pairs_.load() << ","
        << "\"laser_handovers\":" << laser_handovers_.load() << ","
        << "\"bt_branch\":\"" << bt_branch_ << "\"}";

    std_msgs::msg::String msg;
    msg.data = oss.str();
    pub_telemetry_->publish(msg);
  }

  void writeFinalReportIfConfigured() {
    const std::string out_path = get_parameter("result_json_path").as_string();
    if (out_path.empty() || !tracker_initialized_) return;
    double m_mean = 0, m_p99 = 0, m_wcet = 0;
    computeTimingStats(mpc_times_ms_, m_mean, m_p99, m_wcet);
    std::ofstream ofs(out_path);
    if (!ofs) return;
    ofs << std::fixed << std::setprecision(4)
        << "{\n"
        << "  \"completed\": " << (mission_completed_ ? "true" : "false") << ",\n"
        << "  \"leg_index\": " << leg_idx_ << ",\n"
        << "  \"total_legs\": " << coverage_plan_.legs.size() << ",\n"
        << "  \"planned_coverage_pct\": " << coverage_plan_.planned_coverage_pct << ",\n"
        << "  \"actual_coverage_pct\": " << coverage_tracker_.coveragePercent() << ",\n"
        << "  \"overlap_pct\": " << coverage_tracker_.overlapPercent() << ",\n"
        << "  \"driven_m\": " << driven_m_ << ",\n"
        << "  \"elapsed_s\": " << (monoNowS() - mission_start_mono_s_) << ",\n"
        << "  \"mpc_mean_ms\": " << m_mean << ",\n"
        << "  \"mpc_p99_ms\": " << m_p99 << ",\n"
        << "  \"mpc_wcet_ms\": " << m_wcet << ",\n"
        << "  \"deadline_missed\": " << deadline_missed_.load() << ",\n"
        << "  \"watchdog_trips\": " << watchdog_trips_.load() << ",\n"
        << "  \"injected_stalls\": " << injected_stalls_.load() << "\n"
        << "}\n";
  }

  GridMap map_;
  RobotFootprint footprint_;
  CoveragePlan coverage_plan_;
  CoverageTracker coverage_tracker_;
  bool tracker_initialized_{false};

  std::unique_ptr<OsqpMpcController> mpc_;
  std::unique_ptr<DwaLocalPlanner> dwa_;
  std::unique_ptr<EkfLocalizer2D> ekf_;
  std::unique_ptr<SafetySupervisor> safety_;

  std::mutex state_mtx_;
  bool ekf_initialized_{false};
  Pose2D raw_odom_pose_{};
  Eigen::Vector2d prev_truth_xy_{0.0, 0.0};
  Eigen::Vector2d resume_pose_{0.0, 0.0};
  double roll_rad_{0.0};
  double pitch_rad_{0.0};
  double min_front_scan_m_{10.0};
  std::vector<Eigen::Vector2d> dynamic_scan_pts_;
  LidarObstacleTracker lidar_tracker_;
  std::vector<DynamicObstacle> tracked_dynamic_obstacles_;
  double last_imu_mono_s_{0.0};
  double last_odom_mono_s_{0.0};
  double last_scan_mono_s_{0.0};
  double mission_start_mono_s_{0.0};
  uint64_t odom_count_{0};
  uint64_t control_ticks_{0};
  size_t leg_idx_{0};
  bool mission_completed_{false};
  bool returning_to_dock_{false};
  bool current_blade_on_{false};
  double battery_pct_{100.0};
  double driven_m_{0.0};
  Twist2D last_cmd_{};
  std::vector<double> mpc_times_ms_;
  std::vector<double> loop_times_ms_;
  nav_msgs::msg::Path actual_path_msg_;

  std::atomic<bool> active_{false};
  std::atomic<double> last_ctrl_mono_s_{0.0};
  std::atomic<int> deadline_missed_{0};
  std::atomic<int> watchdog_trips_{0};
  std::atomic<int> injected_stalls_{0};

  rclcpp::CallbackGroup::SharedPtr sensor_cb_group_;
  rclcpp::CallbackGroup::SharedPtr control_cb_group_;
  rclcpp::CallbackGroup::SharedPtr aux_cb_group_;
  rclcpp::CallbackGroup::SharedPtr watchdog_cb_group_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_stall_inject_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr pub_blade_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>::SharedPtr pub_blade_vel_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_slam_pose_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_amcl_pose_;

  using OdomImuPolicy = message_filters::sync_policies::ApproximateTime<nav_msgs::msg::Odometry, sensor_msgs::msg::Imu>;
  using OdomImuSync = message_filters::Synchronizer<OdomImuPolicy>;
  message_filters::Subscriber<nav_msgs::msg::Odometry, rclcpp_lifecycle::LifecycleNode> mf_odom_;
  message_filters::Subscriber<sensor_msgs::msg::Imu, rclcpp_lifecycle::LifecycleNode> mf_imu_;
  std::shared_ptr<OdomImuSync> sync_odom_imu_;

  BT::BehaviorTreeFactory bt_factory_;
  BT::Tree bt_tree_;
  bool bt_ready_{false};
  MissionMode bt_mode_{MissionMode::kNormalMow};
  std::string bt_branch_{"COVERAGE_MOW_QP_MPC"};
  std::atomic<int> sync_pairs_{0};
  std::atomic<int> laser_handovers_{0};
  std::atomic<double> last_lever_comp_vx_{0.0};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr pub_telemetry_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr pub_plan_path_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr pub_actual_path_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>::SharedPtr pub_blade_marker_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace mower_pnc_cpp

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mower_pnc_cpp::MowerPncLifecycleNode>();

  if (node->get_parameter("auto_activate").as_bool()) {
    node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
    }
  }

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node->get_node_base_interface());
  exec.spin();
  node->flushFinalReport();
  rclcpp::shutdown();
  return 0;
}
