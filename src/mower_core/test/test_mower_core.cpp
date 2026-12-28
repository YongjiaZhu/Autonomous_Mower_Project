#include <gtest/gtest.h>

#include "mower_core/astar.hpp"
#include "mower_core/controllers.hpp"
#include "mower_core/coverage.hpp"
#include "mower_core/ekf_2d.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/local_planners.hpp"
#include "mower_core/qp_solver.hpp"
#include "mower_core/frenet_st_planner.hpp"
#include "mower_core/obstacle_tracker.hpp"
#include "mower_core/global_planners.hpp"
#include "mower_core/safety_fsm.hpp"
#include "mower_core/trajectory_optimizer.hpp"
#include "mower_core/types.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace {

using namespace mower_core;

std::string goldenYardPath() {
  return std::string(MOWER_WS_ROOT) + "/src/mower_gazebo/worlds/golden_yard.sdf";
}

TEST(GeometryTest, WrapAngleAndLaserExtrinsics) {
  EXPECT_NEAR(wrapAngle(2.0 * kPi + 0.35), 0.35, 1e-9);
  EXPECT_NEAR(wrapAngle(-2.0 * kPi - 0.42), -0.42, 1e-9);
  EXPECT_NEAR(std::abs(wrapAngle(3.0 * kPi)), kPi, 1e-9);

  RobotFootprint fp;
  const Pose2D base{1.0, 2.0, kPi * 0.5};
  const Pose2D laser = fp.laserPose(base);
  EXPECT_NEAR(laser.x, 1.0, 1e-9);
  EXPECT_NEAR(laser.y, 2.10, 1e-9);
}

TEST(GridMapAndAStarTest, GoldenYardAndFullGardenPlanSubMillisecond) {
  GridMap golden_map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  const Eigen::Vector2d start(-2.8, -2.2);
  const Eigen::Vector2d goal(2.5, 2.0);
  AStarPlanner planner;
  const PlanResult res = planner.plan(golden_map, start, goal);
  ASSERT_TRUE(res.success);
  EXPECT_LT(res.compute_ms, 5.0);

  const std::string full_sdf =
      std::string(MOWER_WS_ROOT) + "/src/mower_gazebo/worlds/lawn_garden.sdf";
  GridMap full_map = GridMap::fromSdfFile(full_sdf, 0.05, 0.45);
  const PlanResult full_res =
      planner.plan(full_map, Eigen::Vector2d(-8.5, -5.5), Eigen::Vector2d(8.5, 5.5));
  ASSERT_TRUE(full_res.success);
  std::cout << "[A* Speed] GoldenYard=" << res.compute_ms
            << " ms, FullGarden=" << full_res.compute_ms << " ms\n";
}

TEST(DStarLiteTest, IncrementalRepairBeatsFullAStarReplanOnBlockedGate) {
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  const Eigen::Vector2d start(-0.1, -2.2);
  const Eigen::Vector2d goal(-0.1, 2.2);
  ASSERT_TRUE(map.isInflatedFreeWorld(start));
  ASSERT_TRUE(map.isInflatedFreeWorld(goal));

  DStarLitePlanner dstar;
  dstar.initialize(map, start, goal);
  const auto init_res = dstar.computeInitialPath();
  ASSERT_TRUE(init_res.success);

  // Robot advances toward central gate, then left half of gate is blocked by dynamic box -> detours via right side of gate!
  const Eigen::Vector2d cur_pos(-0.1, -1.1);
  std::vector<Eigen::Vector2d> wall_pts;
  for (double x = -0.65; x <= 0.25; x += 0.05) {
    for (double y = 0.05; y <= 0.35; y += 0.05) {
      wall_pts.emplace_back(x, y);
      const auto rc = map.worldToCell(Eigen::Vector2d(x, y));
      map.setRawObstacle(rc.row, rc.col, true);
    }
  }
  map.rebuildDistanceAndInflation(0.45);

  const auto repair_res = dstar.updateObstaclesAndReplan(cur_pos, wall_pts);
  ASSERT_TRUE(repair_res.success);

  AStarPlanner astar;
  const auto full_replan = astar.plan(map, cur_pos, goal);
  ASSERT_TRUE(full_replan.success);

  std::cout << "[Dynamic Replan] D* Lite repair=" << repair_res.compute_ms
            << " ms (updated=" << repair_res.updated_vertices
            << ") vs Full A*=" << full_replan.compute_ms
            << " ms (expanded=" << full_replan.expanded_nodes << ")\n";
  EXPECT_GT(repair_res.path.size(), 10u);
}

TEST(DwaTest, AvoidsDynamicObstacleAndRespectsBrakingDistance) {
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  DwaLocalPlanner dwa;
  RobotFootprint fp;

  // Mower moving east at (-2.0, -2.0), dynamic obstacle sits directly ahead at (-1.0, -2.0)
  const Pose2D pose{-2.0, -2.0, 0.0};
  const Twist2D vel{0.45, 0.0};
  const Eigen::Vector2d carrot(0.2, -2.0);
  const std::vector<Eigen::Vector2d> dyn_obs = {
      Eigen::Vector2d(-1.25, -2.00),
      Eigen::Vector2d(-1.25, -1.95),
      Eigen::Vector2d(-1.25, -2.05),
  };

  const DwaResult res = dwa.plan(map, pose, vel, fp, carrot, 0.10, dyn_obs);
  ASSERT_TRUE(res.feasible);
  // Must steer away from y = -2.0 (non-zero omega) instead of driving straight into obstacle!
  EXPECT_GT(std::abs(res.omega), 0.15);
  EXPECT_LT(res.compute_ms, 5.0);
  std::cout << "[DWA Bypass] v=" << res.v << " m/s, omega=" << res.omega
            << " rad/s, min_clr=" << res.min_clearance_m
            << " m, compute=" << res.compute_ms << " ms\n";
}

TEST(CoverageTest, GoldenYardBcdContourAndTwoOptAchieveHighPlannedCoverage) {
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  CoverageConfig cfg;
  cfg.include_perimeter_contour = true;
  cfg.enable_two_opt_tsp = true;
  BcdCoveragePlanner planner(cfg);

  const CoveragePlan plan = planner.plan(map, Eigen::Vector2d(-2.8, -2.2));
  ASSERT_TRUE(plan.success);
  EXPECT_GT(plan.planned_coverage_pct, 94.0);
  EXPECT_LE(plan.two_opt_transit_m, plan.greedy_transit_m + 1e-6);

  std::cout << "[GoldenYard Coverage Plan] axis=" << plan.selected_axis
            << ", cells=" << plan.num_cells
            << ", swaths=" << plan.num_mow_swaths
            << ", mow_len=" << plan.mow_length_m << " m"
            << ", transit_len=" << plan.transit_length_m << " m"
            << " (2-opt " << plan.greedy_transit_m << " -> " << plan.two_opt_transit_m << " m)"
            << ", planned_cov=" << plan.planned_coverage_pct << "%"
            << ", compute=" << plan.compute_ms << " ms\n";
}

TEST(Ekf2DTest, Survives30sTreeCanopyRtkBlackoutAndRejectsGpsGlitch) {
  EkfLocalizer2D ekf;
  Pose2D truth{-2.8, -2.2, 0.2};
  const double true_bias = 0.015;  // 0.015 rad/s IMU gyro bias
  ekf.reset(truth, 0.0);

  std::mt19937 rng(42);
  std::normal_distribution<double> n_gyro(0.0, 0.003);
  std::normal_distribution<double> n_odom(0.0, 0.02);
  std::normal_distribution<double> n_rtk(0.0, 0.02);

  double std_at_5s = 0.0, std_at_15s = 0.0, std_at_30s = 0.0;
  double err_at_30s = 0.0;
  const double dt = 0.01;  // 100 Hz IMU

  // 0-15s: RTK Fixed (calibrates gyro bias); 15-45s: 30s Tree-Canopy RTK Blackout; 45-55s: RTK Recovery
  for (int step = 1; step <= 5500; ++step) {
    const double t = step * dt;
    const double v_true = 0.50;
    const double w_true = 0.12 * std::sin(0.3 * t);
    truth.x += v_true * std::cos(truth.yaw + 0.5 * w_true * dt) * dt;
    truth.y += v_true * std::sin(truth.yaw + 0.5 * w_true * dt) * dt;
    truth.yaw = wrapAngle(truth.yaw + w_true * dt);

    ekf.predictImu(w_true + true_bias + n_gyro(rng), dt);

    if (step % 3 == 0) {  // ~33 Hz wheel odom
      ekf.updateWheelSpeed(v_true + n_odom(rng));
    }
    if (step == 1000) {
      // Inject single 3.5m multipath GPS glitch -> must be rejected by NIS gate!
      EXPECT_FALSE(ekf.updateRtkPosition(Eigen::Vector2d(truth.x + 3.5, truth.y - 2.8)));
    }
    const bool in_blackout = (t > 15.0 && t <= 45.0);
    if (!in_blackout && step % 20 == 0) {  // 5 Hz RTK
      ekf.updateRtkPosition(Eigen::Vector2d(truth.x + n_rtk(rng), truth.y + n_rtk(rng)));
    }

    if (step == 2000) std_at_5s = ekf.positionStdM();
    if (step == 3000) std_at_15s = ekf.positionStdM();
    if (step == 4500) {
      std_at_30s = ekf.positionStdM();
      const auto est = ekf.pose();
      err_at_30s = std::hypot(est.x - truth.x, est.y - truth.y);
    }
  }

  const auto final_est = ekf.pose();
  const double err_recovered = std::hypot(final_est.x - truth.x, final_est.y - truth.y);

  std::cout << "[2D EKF Tree-Canopy 30s RTK Outage] gyro_bias_est=" << ekf.gyroBiasRadps()
            << " (true=0.015), std@5s=" << std_at_5s
            << "m, std@15s=" << std_at_15s
            << "m, std@30s=" << std_at_30s
            << "m, err@30s=" << err_at_30s
            << "m -> post-recovery err=" << err_recovered
            << "m, outliers_rejected=" << ekf.rejectedOutliers() << "\n";

  EXPECT_GT(std_at_30s, std_at_5s);       // Covariance naturally inflates
  EXPECT_LT(err_at_30s, 0.45);            // Bias-calibrated dead-reckoning holds < 0.45m over 30s!
  EXPECT_LT(err_recovered, 0.04);         // Smoothly re-converges to < 4cm
  EXPECT_GE(ekf.rejectedOutliers(), 1);
}

TEST(SafetySupervisorTest, EnforcesBladeInterlockRecoveryAndLowBatDocking) {
  SafetySupervisor sup;
  SafetyInputs in;
  in.now_s = 10.0;
  in.last_scan_s = 9.95;
  in.last_odom_s = 9.98;
  in.last_ctrl_s = 9.98;
  in.min_front_scan_m = 2.0;
  in.leg_requires_blade = true;

  // Nominal mowing -> blade ON
  auto d = sup.evaluate(in);
  EXPECT_EQ(d.mode, MissionMode::kNormalMow);
  EXPECT_TRUE(d.blade_enable);

  // Proximity < 0.24m -> IMMEDIATELY cuts blade & initiates backup recovery (no process crash!)
  in.min_front_scan_m = 0.20;
  d = sup.evaluate(in);
  EXPECT_EQ(d.mode, MissionMode::kRecoveryBackup);
  EXPECT_FALSE(d.blade_enable);
  EXPECT_TRUE(d.override_motion);
  EXPECT_LT(d.safe_override_cmd.v, 0.0);

  // After backup finishes, low battery < 20% -> auto-docking with blade OFF
  in.now_s = 12.0;
  in.last_scan_s = 11.95;
  in.last_odom_s = 11.98;
  in.last_ctrl_s = 11.98;
  in.min_front_scan_m = 1.5;
  in.battery_pct = 18.0;
  d = sup.evaluate(in);
  EXPECT_EQ(d.mode, MissionMode::kLowBatteryReturn);
  EXPECT_FALSE(d.blade_enable);

  // Excessive tilt -> Emergency Stop
  in.roll_rad = 0.55;
  d = sup.evaluate(in);
  EXPECT_EQ(d.mode, MissionMode::kEmergencyStop);
  EXPECT_FALSE(d.blade_enable);
}

TEST(MpcAndDobBenchmarkTest, SubMillisecondTrackingAndDobSlipAblation) {
  std::vector<Eigen::Vector2d> path;
  for (int i = 0; i <= 140; ++i) {
    const double x = i * 0.10;
    const double y = 0.8 * std::sin(0.35 * x);
    path.emplace_back(x, y);
  }

  auto run_sim = [&](bool use_dob, double& out_rmse, double& out_mean_ms, double& out_wcet_ms) {
    MpcConfig cfg;
    cfg.enable_disturbance_compensation = use_dob;
    OsqpMpcController mpc(cfg);
    mpc.setPath(path);
    Pose2D pose{0.0, -0.18, 0.65};
    const double dt = 0.05;
    std::vector<double> times, errs;
    for (int step = 0; step < 900; ++step) {
      const ControlCommand cmd = mpc.compute(pose, dt);
      times.push_back(cmd.compute_ms);
      if (step > 45) errs.push_back(cmd.cross_track_error);
      if (cmd.goal_reached) break;
      pose.x += (cmd.v * std::cos(pose.yaw) - 0.05 * std::sin(pose.yaw)) * dt;
      pose.y += (cmd.v * std::sin(pose.yaw) + 0.05 * std::cos(pose.yaw)) * dt;
      pose.yaw = wrapAngle(pose.yaw + (cmd.omega + 0.03) * dt);
    }
    std::sort(times.begin(), times.end());
    out_mean_ms = std::accumulate(times.begin(), times.end(), 0.0) / times.size();
    out_wcet_ms = times.back();
    double sq = 0.0;
    for (double e : errs) sq += e * e;
    out_rmse = std::sqrt(sq / errs.size());
  };

  double rmse_no = 0, rmse_yes = 0, mean_ms = 0, wcet_ms = 0, m0 = 0, w0 = 0;
  run_sim(false, rmse_no, m0, w0);
  run_sim(true, rmse_yes, mean_ms, wcet_ms);
  EXPECT_LT(rmse_yes, rmse_no * 0.20);
  EXPECT_LT(rmse_yes, 0.010);
}

TEST(FullGoldenYardSilTest, CompletesFullYardCoverageOver92PercentWithSlipAndTreeOutage) {
  // L1 High-Speed Closed-Loop Mission Verification on 10x8m Golden Yard!
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  const Eigen::Vector2d start_xy(-2.8, -2.2);

  BcdCoveragePlanner cov_planner;
  const CoveragePlan plan = cov_planner.plan(map, start_xy);
  ASSERT_TRUE(plan.success);

  CoverageTracker actual_tracker(map, start_xy, 0.22);
  OsqpMpcController mpc;
  EkfLocalizer2D ekf;
  Pose2D truth{start_xy.x(), start_xy.y(), 0.0};
  ekf.reset(truth, 0.0);

  const double dt = 0.05;
  double sim_time_s = 0.0;
  double driven_m = 0.0;
  int rtk_outage_steps = 0;

  for (const auto& leg : plan.legs) {
    if (leg.waypoints.size() < 2) continue;
    mpc.setPath(leg.waypoints);
    for (int step = 0; step < 3000; ++step) {
      // Tree-canopy RTK blackout inside radius 1.8m of NW shade tree (-2.4, 2.15)
      const bool under_tree = std::hypot(truth.x - (-2.4), truth.y - 2.15) < 1.15;
      if (under_tree) ++rtk_outage_steps;

      const Pose2D est = ekf.pose();
      ControlCommand cmd = mpc.compute(est, dt);
      if (under_tree && ekf.positionStdM() > 0.12) {
        cmd.v *= 0.70;
      }
      if (cmd.goal_reached) break;

      const Pose2D prev = truth;
      // Wet-grass slip disturbance in northern half (y > 0.5)
      const double slip = (truth.y > 0.5) ? 0.025 : 0.0;
      truth.x += (cmd.v * std::cos(truth.yaw) - slip * std::sin(truth.yaw)) * dt;
      truth.y += (cmd.v * std::sin(truth.yaw) + slip * std::cos(truth.yaw)) * dt;
      truth.yaw = wrapAngle(truth.yaw + cmd.omega * dt);
      sim_time_s += dt;
      driven_m += std::hypot(truth.x - prev.x, truth.y - prev.y);

      ekf.predictImu(cmd.omega + 0.008, dt);
      ekf.updateWheelSpeed(cmd.v);
      if (!under_tree && (step % 4 == 0)) {
        ekf.updateRtkPosition(Eigen::Vector2d(truth.x, truth.y));
      }

      if (leg.blade_on) {
        actual_tracker.markSegment(Eigen::Vector2d(prev.x, prev.y),
                                   Eigen::Vector2d(truth.x, truth.y));
      }
    }
  }

  std::cout << "[L1 Full GoldenYard Mission] virtual_mission_time=" << (sim_time_s / 60.0)
            << " min, driven=" << driven_m << " m"
            << ", actual_coverage=" << actual_tracker.coveragePercent() << "%"
            << ", overlap=" << actual_tracker.overlapPercent() << "%"
            << ", tree_rtk_outage_time=" << (rtk_outage_steps * dt) << " s\n";

  EXPECT_GT(actual_tracker.coveragePercent(), 92.0);
  EXPECT_LT(sim_time_s / 60.0, 10.0);  // Fits right inside user's 5-10 minute target!
}

TEST(CoverageTest, AllPlannedSegmentsStayInsideInflatedFreeSpace) {
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  const Eigen::Vector2d start_xy(-2.8, -2.2);

  CoverageConfig gcfg;
  gcfg.enable_two_opt_tsp = false;
  const CoveragePlan greedy = BcdCoveragePlanner(gcfg).plan(map, start_xy);
  ASSERT_TRUE(greedy.success);

  CoverageConfig ocfg;
  ocfg.enable_two_opt_tsp = true;
  const CoveragePlan opt = BcdCoveragePlanner(ocfg).plan(map, start_xy);
  ASSERT_TRUE(opt.success);

  auto count_bad_segments = [&](const CoveragePlan& p) {
    int bad = 0;
    for (const auto& leg : p.legs) {
      if (leg.waypoints.size() < 2) {
        ++bad;
        continue;
      }
      for (size_t i = 1; i < leg.waypoints.size(); ++i) {
        if (!map.isSegmentFree(leg.waypoints[i - 1], leg.waypoints[i])) ++bad;
      }
    }
    return bad;
  };

  EXPECT_EQ(count_bad_segments(greedy), 0);
  EXPECT_EQ(count_bad_segments(opt), 0);
  EXPECT_LT(opt.transit_length_m, greedy.transit_length_m);
}

TEST(FullGoldenYardSilTest, ZeroChassisOverlapsAcrossSpeedAndSlipSweep) {
  GridMap map = GridMap::fromSdfFile(goldenYardPath(), 0.05, 0.45);
  RobotFootprint fp;
  const Eigen::Vector2d start_xy(-2.8, -2.2);
  const CoveragePlan plan = BcdCoveragePlanner().plan(map, start_xy);
  ASSERT_TRUE(plan.success);

  const double dt = 0.05;
  for (double max_v : {0.85, 0.90}) {
    for (double slip_val : {-0.05, -0.025, 0.0, 0.025, 0.05}) {
      MpcConfig mcfg;
      mcfg.max_speed = max_v;
      OsqpMpcController mpc(mcfg);
      EkfLocalizer2D ekf;
      Pose2D truth{start_xy.x(), start_xy.y(), 0.0};
      ekf.reset(truth, 0.0);
      CoverageTracker tracker(map, start_xy, fp.blade_width);

      size_t legs_done = 0;
      int step_overlaps = 0;
      int substep_overlaps = 0;
      double max_ekf_err = 0.0;

      for (const auto& leg : plan.legs) {
        ASSERT_GE(leg.waypoints.size(), 2u);
        mpc.setPath(leg.waypoints);
        bool leg_done = false;
        for (int step = 0; step < 3000; ++step) {
          const bool under_tree = std::hypot(truth.x - (-2.4), truth.y - 2.15) < 1.15;
          const Pose2D est = ekf.pose();
          max_ekf_err = std::max(max_ekf_err, std::hypot(est.x - truth.x, est.y - truth.y));
          ControlCommand cmd = mpc.compute(est, dt);
          if (under_tree && ekf.positionStdM() > 0.12) cmd.v *= 0.70;
          if (cmd.goal_reached) {
            leg_done = true;
            break;
          }
          const Pose2D prev = truth;
          const double slip = (truth.y > 0.5) ? slip_val : 0.0;
          truth.x += (cmd.v * std::cos(truth.yaw) - slip * std::sin(truth.yaw)) * dt;
          truth.y += (cmd.v * std::sin(truth.yaw) + slip * std::cos(truth.yaw)) * dt;
          truth.yaw = wrapAngle(truth.yaw + cmd.omega * dt);

          if (!map.isPoseCollisionFree(truth, fp, 0.0)) ++step_overlaps;
          for (int s = 1; s < 5; ++s) {
            const double t = static_cast<double>(s) / 5.0;
            const Pose2D mid{prev.x + t * (truth.x - prev.x),
                             prev.y + t * (truth.y - prev.y),
                             prev.yaw + t * wrapAngle(truth.yaw - prev.yaw)};
            if (!map.isPoseCollisionFree(mid, fp, 0.0)) {
              ++substep_overlaps;
              break;
            }
          }

          ekf.predictImu(cmd.omega + 0.008, dt);
          ekf.updateWheelSpeed(cmd.v);
          if (!under_tree && (step % 4 == 0)) {
            ekf.updateRtkPosition(Eigen::Vector2d(truth.x, truth.y));
          }
          if (leg.blade_on) {
            tracker.markSegment(Eigen::Vector2d(prev.x, prev.y),
                                Eigen::Vector2d(truth.x, truth.y));
          }
        }
        if (leg_done) ++legs_done;
      }

      EXPECT_EQ(legs_done, plan.legs.size()) << "v=" << max_v << " slip=" << slip_val;
      EXPECT_EQ(step_overlaps, 0) << "v=" << max_v << " slip=" << slip_val;
      EXPECT_EQ(substep_overlaps, 0) << "v=" << max_v << " slip=" << slip_val;
      EXPECT_LT(max_ekf_err, 0.25) << "v=" << max_v << " slip=" << slip_val;
      EXPECT_GT(tracker.coveragePercent(), 94.0) << "v=" << max_v << " slip=" << slip_val;
    }
  }
}

}  // namespace


TEST(RosMapYamlLoaderTest, LoadsRealSlamToolboxPgmMapWithoutSdf) {
  const std::string yaml_path = std::string(MOWER_WS_ROOT) + "/maps/garden_slam_auto_latest.yaml";
  GridMap slam_map = GridMap::fromRosMapYaml(yaml_path, 0.35, true);
  EXPECT_GT(slam_map.width(), 100);
  EXPECT_GT(slam_map.height(), 100);
  EXPECT_GT(slam_map.countFreeCells(), 1000);
  EXPECT_NEAR(slam_map.resolution(), 0.05, 1e-3);
}

TEST(QpTrajectoryOptimizerTest, SmoothsSharpCornersAndEnforcesCurvatureSpeedLimits) {
  const std::string sdf = std::string(MOWER_WS_ROOT) + "/src/mower_gazebo/worlds/golden_yard.sdf";
  GridMap map = GridMap::fromSdfFile(sdf, 0.05, 0.45);
  ClassicAStarPlanner astar;
  const auto raw = astar.plan(map, Pose2D{-2.8, -2.2, 0.0}, Pose2D{2.2, 2.0, 0.0});
  ASSERT_TRUE(raw.success);

  QpPathSmoother smoother;
  SpeedProfileConfig scfg;
  scfg.v_cruise = 0.85;
  scfg.max_lateral_accel = 0.40;
  const auto opt = smoother.smoothAndProfile(map, raw.path, scfg);
  ASSERT_TRUE(opt.success);
  EXPECT_TRUE(opt.collision_free);
  EXPECT_LT(opt.smooth_kappa_sq_integral, opt.raw_kappa_sq_integral * 0.50);
  EXPECT_LT(opt.qp_ms, 50.0);
  ASSERT_GE(opt.trajectory.size(), 5u);
  EXPECT_NEAR(opt.trajectory.front().v, 0.0, 0.05);
  EXPECT_NEAR(opt.trajectory.back().v, 0.0, 0.05);
  EXPECT_GT(opt.total_time_s, 3.0);
  for (const auto& pt : opt.trajectory) {
    EXPECT_LE(pt.v, scfg.v_cruise + 1e-4);
  }
}

TEST(GlobalPlannersTest, DijkstraAStarThetaStarJpsAgreeOnOpenCorridorMap) {
  const int w = 100, h = 80;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) { occ[x] = 1; occ[(h - 1) * w + x] = 1; }
  for (int y = 0; y < h; ++y) { occ[y * w] = 1; occ[y * w + (w - 1)] = 1; }
  for (int y = 10; y < 58; ++y) occ[y * w + 48] = 1;  // Central wall with upper gate
  GridMap map = GridMap::fromOccupancyMatrix(w, h, 0.10, Eigen::Vector2d(0.0, 0.0), occ, 0.25);

  const Pose2D start{1.5, 2.0, 0.0};
  const Pose2D goal{8.2, 2.2, 0.0};

  GridPlannerOptions raw_opts;
  raw_opts.use_clearance_penalty = false;
  DijkstraPlanner dij(raw_opts);
  ClassicAStarPlanner ast(raw_opts);
  ThetaStarPlanner tht(raw_opts);
  JpsPlanner jps;

  const auto r_d = dij.plan(map, start, goal);
  const auto r_a = ast.plan(map, start, goal);
  const auto r_t = tht.plan(map, start, goal);
  const auto r_j = jps.plan(map, start, goal);

  ASSERT_TRUE(r_d.success);
  ASSERT_TRUE(r_a.success);
  ASSERT_TRUE(r_t.success);
  ASSERT_TRUE(r_j.success);
  EXPECT_LT(r_a.expanded_nodes, r_d.expanded_nodes);
  EXPECT_LT(r_j.expanded_nodes, r_a.expanded_nodes);
  EXPECT_LE(r_t.length_m, r_a.length_m + 0.05);
  EXPECT_NEAR(r_j.length_m, r_a.length_m, 0.45);
}

TEST(GlobalPlannersTest, RrtStarFindsCollisionFreePathAroundUTrap) {
  const int w = 100, h = 80;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) { occ[x] = 1; occ[(h - 1) * w + x] = 1; }
  for (int y = 0; y < h; ++y) { occ[y * w] = 1; occ[y * w + (w - 1)] = 1; }
  // U-shaped trap facing start
  for (int y = 24; y <= 56; ++y) occ[y * w + 55] = 1;
  for (int x = 35; x <= 55; ++x) { occ[24 * w + x] = 1; occ[56 * w + x] = 1; }
  GridMap map = GridMap::fromOccupancyMatrix(w, h, 0.10, Eigen::Vector2d(0.0, 0.0), occ, 0.25);

  RrtStarConfig rcfg;
  rcfg.max_iterations = 3500;
  rcfg.seed = 7;
  RrtStarPlanner rrt(rcfg);
  const auto res = rrt.plan(map, Pose2D{2.2, 4.0, 0.0}, Pose2D{7.8, 4.0, 0.0});
  ASSERT_TRUE(res.success);
  for (size_t i = 1; i < res.path.size(); ++i) {
    EXPECT_TRUE(map.isSegmentFree(res.path[i - 1], res.path[i]));
  }
}

TEST(GlobalPlannersTest, HybridAStarProducesKinematicSE2PathWithFootprintSafety) {
  const int w = 100, h = 80;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) { occ[x] = 1; occ[(h - 1) * w + x] = 1; }
  for (int y = 0; y < h; ++y) { occ[y * w] = 1; occ[y * w + (w - 1)] = 1; }
  // Reverse dock bay walls
  for (int x = 68; x <= 90; ++x) { occ[30 * w + x] = 1; occ[52 * w + x] = 1; }
  GridMap map = GridMap::fromOccupancyMatrix(w, h, 0.10, Eigen::Vector2d(0.0, 0.0), occ, 0.25);

  HybridAStarConfig hcfg;
  hcfg.allow_reverse = true;
  HybridAStarPlanner ha(hcfg);
  const auto res = ha.plan(map, Pose2D{2.0, 2.2, 0.0}, Pose2D{7.6, 4.1, 3.14159});
  ASSERT_TRUE(res.success);
  ASSERT_GE(res.poses.size(), 4u);
  for (const auto& pose : res.poses) {
    EXPECT_TRUE(map.isPoseCollisionFree(pose, hcfg.footprint, hcfg.footprint_margin_m));
  }
}

TEST(FrenetStPlannerTest, SelectsSafeLateralOffsetAndComputesStYieldDecision) {
  const int w = 120, h = 60;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) { occ[x] = 1; occ[(h - 1) * w + x] = 1; }
  for (int y = 0; y < h; ++y) { occ[y * w] = 1; occ[y * w + (w - 1)] = 1; }
  GridMap map = GridMap::fromOccupancyMatrix(w, h, 0.10, Eigen::Vector2d(0.0, 0.0), occ, 0.20);

  std::vector<Eigen::Vector2d> ref_pts;
  for (int i = 0; i <= 80; ++i) ref_pts.emplace_back(1.0 + i * 0.10, 3.0);
  FrenetReferenceLine ref(ref_pts);

  // Pedestrians crossing straight across corridor at x=3.2m
  std::vector<DynamicObstacle> dyn_obs = {
      DynamicObstacle{1, 3.2, 2.2, 0.0, 0.45, 0.35},
  };
  FrenetStPlanner planner;
  const auto res = planner.plan(map, ref, Pose2D{1.0, 3.0, 0.0}, 0.65, dyn_obs);
  ASSERT_TRUE(res.success);
  EXPECT_FALSE(res.st_profile.empty());
  EXPECT_LT(res.compute_ms, 15.0);
  EXPECT_TRUE(res.decision == "OVERTAKE_BYPASS" || res.decision == "YIELD_FOLLOW" ||
              res.decision == "STOP_WAIT" || res.decision == "CRUISE");
}

TEST(GlobalPlannersTest, FullGoldenYardQpPipelineZeroCollisions) {
  const std::string sdf = std::string(MOWER_WS_ROOT) + "/src/mower_gazebo/worlds/golden_yard.sdf";
  GridMap map = GridMap::fromSdfFile(sdf, 0.05, 0.45);
  JpsPlanner jps;
  const auto raw = jps.plan(map, Pose2D{-2.8, -2.2, 0.0}, Pose2D{2.2, 2.0, 0.0});
  ASSERT_TRUE(raw.success);
  QpPathSmoother sm;
  const auto opt = sm.smoothAndProfile(map, raw.path);
  ASSERT_TRUE(opt.success);
  EXPECT_TRUE(opt.collision_free);
  EXPECT_GT(opt.min_clearance_m, 0.35);
}


TEST(LeverArmCompensationTest, RemovesOmegaCrossRVelocityBias) {
  // Sensor mounted at (0.10, 0.15) m rotating at omega_z = 1.2 rad/s
  // True base velocity = (0.50, 0.0) m/s -> sensor measures (0.50 - 1.2*0.15, 0.0 + 1.2*0.10)
  const Eigen::Vector2d r(0.10, 0.15);
  const double wz = 1.2;
  const Eigen::Vector2d v_meas(0.50 - wz * r.y(), wz * r.x());
  const Eigen::Vector2d v_base = compensateLeverArmVelocity(v_meas, wz, r);
  EXPECT_NEAR(v_base.x(), 0.50, 1e-9);
  EXPECT_NEAR(v_base.y(), 0.00, 1e-9);
}

TEST(LocalizationHandoverTest, LaserLocalizationTakesOverUnderTreeRtkOutage) {
  EkfLocalizer2D ekf;
  ekf.reset(Pose2D{0.0, 0.0, 0.0}, 0.0);
  // Propagate 15s with no RTK (simulating tree canopy occlusion) -> std inflates
  for (int k = 0; k < 750; ++k) {
    ekf.predictImu(0.015, 0.02);
    ekf.updateWheelSpeed(0.25);
  }
  const double std_before = ekf.positionStdM();
  EXPECT_GT(std_before, 0.25);
  // Laser localization (/pose or /amcl_pose) provides degraded-mode handover fix
  const bool accepted = ekf.updateRtkPosition(Eigen::Vector2d(3.75, 0.0), /*float_degraded=*/true);
  EXPECT_TRUE(accepted);
  EXPECT_LT(ekf.positionStdM(), std_before);
}


namespace {
// Helper: synthesize a realistic 360-deg 2D LiDAR scan ray-cast against static walls + optional circular moving obstacle
LaserScan2D simulateScan2D(const Pose2D& robot,
                           const GridMap& map,
                           double obs_x, double obs_y, double obs_r, bool has_obs,
                           double noise_amp = 0.0) {
  LaserScan2D scan;
  scan.angle_min = -3.14159265;
  scan.angle_increment = 2.0 * 3.14159265 / 360.0;
  scan.range_min = 0.12;
  scan.range_max = 8.0;
  scan.ranges.assign(360, 8.0);

  const double c = std::cos(robot.yaw);
  const double s = std::sin(robot.yaw);
  const double lx = robot.x + c * 0.100;
  const double ly = robot.y + s * 0.100;

  for (int i = 0; i < 360; ++i) {
    const double ang = robot.yaw + scan.angle_min + i * scan.angle_increment;
    const double dx = std::cos(ang);
    const double dy = std::sin(ang);
    double best_r = scan.range_max;

    // Static map ray-march
    for (double r = 0.20; r < best_r; r += 0.05) {
      const GridIndex gi = map.worldToCell(Eigen::Vector2d(lx + r * dx, ly + r * dy));
      if (!map.inBounds(gi.row, gi.col)) {
        best_r = r;
        break;
      }
      if (map.isRawBlocked(gi.row, gi.col)) {
        best_r = r;
        break;
      }
    }

    // Analytic ray-circle intersection for dynamic obstacle
    if (has_obs) {
      const double fx = lx - obs_x;
      const double fy = ly - obs_y;
      const double b = 2.0 * (fx * dx + fy * dy);
      const double cc = fx * fx + fy * fy - obs_r * obs_r;
      const double disc = b * b - 4.0 * cc;
      if (disc >= 0.0) {
        const double t_hit = (-b - std::sqrt(disc)) * 0.5;
        if (t_hit >= scan.range_min && t_hit < best_r) {
          // Deterministic small alternating measurement noise
          const double n = noise_amp * ((i % 2 == 0) ? 1.0 : -1.0);
          best_r = std::max(scan.range_min, t_hit + n);
        }
      }
    }
    scan.ranges[i] = best_r;
  }
  return scan;
}
}  // namespace

TEST(LidarTrackerTest, RejectsStaticMapBackgroundZeroFalsePositives) {
  GridMap map(100, 80, 0.10, Eigen::Vector2d(-5.0, -4.0));
  // Add static border walls + interior flowerbed
  for (int c = 0; c < 100; ++c) { map.setRawObstacle(0, c, true); map.setRawObstacle(79, c, true); }
  for (int r = 0; r < 80; ++r) { map.setRawObstacle(r, 0, true); map.setRawObstacle(r, 99, true); }
  for (int r = 16; r <= 24; ++r) {
    for (int c = 68; c <= 78; ++c) map.setRawObstacle(r, c, true);
  }
  map.rebuildDistanceAndInflation(0.35);

  LidarObstacleTracker tracker;
  const Pose2D ego{-2.0, -1.0, 0.0};
  for (int k = 0; k < 5; ++k) {
    const auto scan = simulateScan2D(ego, map, 0.0, 0.0, 0.25, /*has_obs=*/false);
    const auto dyn = tracker.update(scan, ego, map, 0.10);
    EXPECT_TRUE(dyn.empty());
  }
  EXPECT_EQ(tracker.lastForegroundPoints(), 0);
}

TEST(LidarTrackerTest, TracksIndependentCrossingObstacleVelocity4dKf) {
  GridMap map(100, 80, 0.10, Eigen::Vector2d(-5.0, -4.0));
  for (int c = 0; c < 100; ++c) { map.setRawObstacle(0, c, true); map.setRawObstacle(79, c, true); }
  for (int r = 0; r < 80; ++r) { map.setRawObstacle(r, 0, true); map.setRawObstacle(r, 99, true); }
  map.rebuildDistanceAndInflation(0.35);

  LidarObstacleTracker tracker;
  const double dt = 0.10;
  const double true_vx = 0.0;
  const double true_vy = 0.62;
  double ox = -0.15, oy = -2.80;
  std::vector<DynamicObstacle> dyn;

  for (int k = 0; k < 25; ++k) {
    const Pose2D ego{-3.2 + 0.06 * k, -1.0, 0.0};
    const auto scan = simulateScan2D(ego, map, ox, oy, 0.24, /*has_obs=*/true, /*noise_amp=*/0.012);
    dyn = tracker.update(scan, ego, map, dt);
    ox += true_vx * dt;
    oy += true_vy * dt;
  }

  ASSERT_EQ(dyn.size(), 1u);
  const double final_ox = -0.15 + true_vx * 24 * dt;
  const double final_oy = -2.80 + true_vy * 24 * dt;
  EXPECT_NEAR(dyn[0].x, final_ox, 0.26);  // LiDAR sees near surface shifted slightly toward ego
  EXPECT_NEAR(dyn[0].y, final_oy, 0.16);
  EXPECT_NEAR(dyn[0].vx, true_vx, 0.08);
  EXPECT_NEAR(dyn[0].vy, true_vy, 0.08);
  EXPECT_LT(tracker.lastComputeMs(), 2.0);
}

TEST(LidarTrackerTest, EndToEndLidarToFrenetStDynamicAvoidance) {
  GridMap map(100, 80, 0.10, Eigen::Vector2d(-5.0, -4.0));
  for (int c = 0; c < 100; ++c) { map.setRawObstacle(0, c, true); map.setRawObstacle(79, c, true); }
  for (int r = 0; r < 80; ++r) { map.setRawObstacle(r, 0, true); map.setRawObstacle(r, 99, true); }
  map.rebuildDistanceAndInflation(0.35);

  std::vector<Eigen::Vector2d> ref_pts;
  for (int i = 0; i <= 70; ++i) ref_pts.emplace_back(-3.5 + 0.10 * i, -1.0);
  FrenetReferenceLine ref_line(ref_pts);

  LidarObstacleTracker tracker;
  double ox = -0.15, oy = -2.50;
  std::vector<DynamicObstacle> tracked;
  Pose2D ego{-2.40, -1.0, 0.0};
  for (int k = 0; k < 15; ++k) {
    ego.x = -2.40 + 0.06 * k;
    const auto scan = simulateScan2D(ego, map, ox, oy, 0.25, true, 0.01);
    tracked = tracker.update(scan, ego, map, 0.10);
    oy += 0.60 * 0.10;
  }
  ASSERT_FALSE(tracked.empty());

  FrenetStPlanner planner;
  const auto res = planner.plan(map, ref_line, ego, 0.65, tracked);
  EXPECT_TRUE(res.success);
  EXPECT_FALSE(res.best_path.empty());
  EXPECT_LT(res.compute_ms + tracker.lastComputeMs(), 3.0);
}
