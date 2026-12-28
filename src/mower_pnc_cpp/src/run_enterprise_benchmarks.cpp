#include "mower_core/astar.hpp"
#include "mower_core/controllers.hpp"
#include "mower_core/coverage.hpp"
#include "mower_core/ekf_2d.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/local_planners.hpp"
#include "mower_core/safety_fsm.hpp"
#include "mower_core/types.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

using namespace mower_core;

namespace {

struct Stats {
  double mean{0}, p95{0}, p99{0}, wcet{0};
};

Stats summarize(std::vector<double> v) {
  Stats s;
  if (v.empty()) return s;
  std::sort(v.begin(), v.end());
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  s.p99 = v[static_cast<size_t>(0.99 * (v.size() - 1))];
  s.wcet = v.back();
  return s;
}

int countUnverifiedSegments(const GridMap& map, const CoveragePlan& plan) {
  int bad = 0;
  for (const auto& leg : plan.legs) {
    if (leg.waypoints.size() < 2) {
      ++bad;
      continue;
    }
    for (size_t i = 1; i < leg.waypoints.size(); ++i) {
      if (!map.isSegmentFree(leg.waypoints[i - 1], leg.waypoints[i])) ++bad;
    }
  }
  return bad;
}

struct MissionRow {
  std::string label;
  double max_v{0};
  double slip_mps{0};
  size_t legs_done{0};
  size_t total_legs{0};
  int step_overlaps{0};
  int substep_overlaps{0};
  double coverage_pct{0};
  double driven_m{0};
  double sim_s{0};
  double max_ekf_err_m{0};
  int rej_wheel{0};
  int rej_rtk{0};
  bool passed{false};
};

MissionRow runKinematicMission(const GridMap& map,
                               const RobotFootprint& fp,
                               const CoveragePlan& plan,
                               const Eigen::Vector2d& start_xy,
                               const std::string& label,
                               double max_v,
                               double slip_val) {
  MissionRow row;
  row.label = label;
  row.max_v = max_v;
  row.slip_mps = slip_val;
  row.total_legs = plan.legs.size();

  MpcConfig mcfg;
  mcfg.max_speed = max_v;
  OsqpMpcController mpc(mcfg);
  EkfLocalizer2D ekf;
  Pose2D truth{start_xy.x(), start_xy.y(), 0.0};
  ekf.reset(truth, 0.0);
  CoverageTracker tracker(map, start_xy, fp.blade_width);

  const double dt = 0.05;
  for (const auto& leg : plan.legs) {
    if (leg.waypoints.size() < 2) continue;
    mpc.setPath(leg.waypoints);
    bool leg_done = false;
    for (int step = 0; step < 3000; ++step) {
      const bool under_tree = std::hypot(truth.x - (-2.4), truth.y - 2.15) < 1.15;
      const Pose2D est = ekf.pose();
      row.max_ekf_err_m =
          std::max(row.max_ekf_err_m, std::hypot(est.x - truth.x, est.y - truth.y));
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
      row.sim_s += dt;
      row.driven_m += std::hypot(truth.x - prev.x, truth.y - prev.y);

      if (!map.isPoseCollisionFree(truth, fp, 0.0)) ++row.step_overlaps;
      for (int s = 1; s < 5; ++s) {
        const double t = static_cast<double>(s) / 5.0;
        const Pose2D mid{prev.x + t * (truth.x - prev.x),
                         prev.y + t * (truth.y - prev.y),
                         prev.yaw + t * wrapAngle(truth.yaw - prev.yaw)};
        if (!map.isPoseCollisionFree(mid, fp, 0.0)) {
          ++row.substep_overlaps;
          break;
        }
      }

      ekf.predictImu(cmd.omega + 0.008, dt);
      if (!ekf.updateWheelSpeed(cmd.v)) ++row.rej_wheel;
      if (!under_tree && (step % 4 == 0)) {
        if (!ekf.updateRtkPosition(Eigen::Vector2d(truth.x, truth.y))) ++row.rej_rtk;
      }
      if (leg.blade_on) {
        tracker.markSegment(Eigen::Vector2d(prev.x, prev.y),
                            Eigen::Vector2d(truth.x, truth.y));
      }
    }
    if (leg_done) ++row.legs_done;
  }

  row.coverage_pct = tracker.coveragePercent();
  row.passed = (row.legs_done == row.total_legs) &&
               (row.step_overlaps == 0) &&
               (row.substep_overlaps == 0);
  return row;
}

}  // namespace

int main() {
  const std::string ws = MOWER_WS_ROOT;
  const std::string golden_sdf = ws + "/src/mower_gazebo/worlds/golden_yard.sdf";
  const std::string full_sdf = ws + "/src/mower_gazebo/worlds/lawn_garden.sdf";
  const std::string out_dir = ws + "/docs/benchmarks";
  std::filesystem::create_directories(out_dir);

  GridMap golden_map = GridMap::fromSdfFile(golden_sdf, 0.05, 0.45);
  GridMap full_map = GridMap::fromSdfFile(full_sdf, 0.05, 0.45);
  RobotFootprint fp;
  const Eigen::Vector2d start_xy(-2.8, -2.2);

  // 1. Planning & Replanning Benchmarks
  AStarPlanner astar;
  const auto a_golden = astar.plan(golden_map, start_xy, Eigen::Vector2d(2.5, 2.0));
  const auto a_full = astar.plan(full_map, Eigen::Vector2d(-8.5, -5.5), Eigen::Vector2d(8.5, 5.5));

  GridMap dyn_map = golden_map;
  DStarLitePlanner dstar;
  dstar.initialize(dyn_map, Eigen::Vector2d(-0.1, -2.2), Eigen::Vector2d(-0.1, 2.2));
  dstar.computeInitialPath();
  std::vector<Eigen::Vector2d> wall;
  for (double x = -0.65; x <= 0.25; x += 0.05) {
    for (double y = 0.05; y <= 0.35; y += 0.05) {
      wall.emplace_back(x, y);
      const auto rc = dyn_map.worldToCell(Eigen::Vector2d(x, y));
      dyn_map.setRawObstacle(rc.row, rc.col, true);
    }
  }
  dyn_map.rebuildDistanceAndInflation(0.45);
  const auto dstar_rep = dstar.updateObstaclesAndReplan(Eigen::Vector2d(-0.1, -1.1), wall);
  const auto astar_rep = astar.plan(dyn_map, Eigen::Vector2d(-0.1, -1.1), Eigen::Vector2d(-0.1, 2.2));

  CoverageConfig greedy_cfg;
  greedy_cfg.enable_two_opt_tsp = false;
  const auto greedy_plan = BcdCoveragePlanner(greedy_cfg).plan(golden_map, start_xy);

  CoverageConfig opt_cfg;
  opt_cfg.enable_two_opt_tsp = true;
  const auto opt_plan = BcdCoveragePlanner(opt_cfg).plan(golden_map, start_xy);

  if (!greedy_plan.success || !opt_plan.success) {
    std::cerr << "Planning failed. No new report written.\n";
    return 1;
  }

  const int greedy_bad = countUnverifiedSegments(golden_map, greedy_plan);
  const int opt_bad = countUnverifiedSegments(golden_map, opt_plan);

  // 2. Controller & Disturbance Observer Ablation (S-curve + Wet-Grass Slip + 50ms Latency)
  std::vector<Eigen::Vector2d> spath;
  for (int i = 0; i <= 150; ++i) {
    const double x = i * 0.10;
    spath.emplace_back(x, 0.85 * std::sin(0.35 * x));
  }

  struct CtrlRow {
    std::string name;
    double rmse{0};
    double max_err{0};
    Stats timing;
  };
  std::vector<CtrlRow> ctrl_rows;

  {
    AntiWindupPidController pid;
    pid.setPath(spath);
    Pose2D p{0.0, -0.15, 0.55};
    std::deque<Twist2D> delay_q(1, Twist2D{});
    std::vector<double> errs, ts;
    for (int k = 0; k < 900; ++k) {
      const auto c = pid.compute(p, 0.05);
      ts.push_back(c.compute_ms);
      if (k > 45) errs.push_back(c.cross_track_error);
      if (c.goal_reached) break;
      delay_q.push_back(Twist2D{c.v, c.omega});
      const Twist2D act = delay_q.front();
      delay_q.pop_front();
      p.x += (act.v * std::cos(p.yaw) - 0.05 * std::sin(p.yaw)) * 0.05;
      p.y += (act.v * std::sin(p.yaw) + 0.05 * std::cos(p.yaw)) * 0.05;
      p.yaw = wrapAngle(p.yaw + (act.omega + 0.03) * 0.05);
    }
    double sq = 0, mx = 0;
    for (double e : errs) { sq += e * e; mx = std::max(mx, e); }
    ctrl_rows.push_back({"PID (Anti-Windup)", std::sqrt(sq / errs.size()), mx, summarize(ts)});
  }

  for (bool use_dob : {false, true}) {
    MpcConfig mcfg;
    mcfg.enable_disturbance_compensation = use_dob;
    OsqpMpcController mpc(mcfg);
    mpc.setPath(spath);
    Pose2D p{0.0, -0.15, 0.55};
    std::deque<Twist2D> delay_q(1, Twist2D{});
    std::vector<double> errs, ts;
    for (int k = 0; k < 900; ++k) {
      const auto c = mpc.compute(p, 0.05);
      ts.push_back(c.compute_ms);
      if (k > 45) errs.push_back(c.cross_track_error);
      if (c.goal_reached) break;
      delay_q.push_back(Twist2D{c.v, c.omega});
      const Twist2D act = delay_q.front();
      delay_q.pop_front();
      p.x += (act.v * std::cos(p.yaw) - 0.05 * std::sin(p.yaw)) * 0.05;
      p.y += (act.v * std::sin(p.yaw) + 0.05 * std::cos(p.yaw)) * 0.05;
      p.yaw = wrapAngle(p.yaw + (act.omega + 0.03) * 0.05);
    }
    double sq = 0, mx = 0;
    for (double e : errs) { sq += e * e; mx = std::max(mx, e); }
    ctrl_rows.push_back({use_dob ? "Sparse QP-MPC + DOB" : "Sparse QP-MPC (No DOB)",
                         std::sqrt(sq / errs.size()), mx, summarize(ts)});
  }

  // 3. Closed-Loop Kinematic SIL Sweep (measured overlaps, no hardcoded claims)
  std::vector<MissionRow> rows;
  for (double max_v : {0.85, 0.90}) {
    for (double slip_val : {-0.05, -0.025, 0.0, 0.025, 0.05}) {
      rows.push_back(runKinematicMission(golden_map, fp, opt_plan, start_xy, "Revised", max_v, slip_val));
    }
  }
  const int pass_cnt = static_cast<int>(std::count_if(
      rows.begin(), rows.end(), [](const MissionRow& r) { return r.passed; }));
  const double transit_delta_pct =
      100.0 * (greedy_plan.transit_length_m - opt_plan.transit_length_m) /
      std::max(1e-6, greedy_plan.transit_length_m);
  const double score_delta_pct =
      100.0 * (greedy_plan.greedy_transit_m - opt_plan.two_opt_transit_m) /
      std::max(1e-6, greedy_plan.greedy_transit_m);

  std::ofstream md(out_dir + "/ENTERPRISE_BENCHMARK_REPORT.md");
  md << std::fixed << std::setprecision(3)
     << "# 415X mower | C++17 software-in-the-loop experiments\n\n"
     << "Kinematic simulation on a static grid parsed from the SDF. "
     << "No Gazebo physics, live sensors, ROS safety supervisor or physical mower. "
     << "Timings are single-run measurements on the current host.\n\n"
     << "## 1. Planning\n\n"
     << "| Search | Time (ms) | Nodes / Vertices |\n"
     << "|---|---:|---:|\n"
     << "| A* full garden (24m x 20m @ 0.05m) | " << a_full.compute_ms << " | " << a_full.expanded_nodes << " |\n"
     << "| A* golden yard (10m x 8m @ 0.05m) | " << a_golden.compute_ms << " | " << a_golden.expanded_nodes << " |\n"
     << "| A* blocked gate | " << astar_rep.compute_ms << " | " << astar_rep.expanded_nodes << " |\n"
     << "| D* Lite blocked gate | " << dstar_rep.compute_ms << " | " << dstar_rep.updated_vertices << " |\n\n"
     << "Both route variants use the same corner repair and turn buffer ("
     << opt_cfg.turn_buffer_m << " m). The order score includes the +2.8 obstacle penalty. "
     << "Blade-off transfers sum planned transit polylines.\n\n"
     << "| Metric | Greedy | 2-opt | Change |\n"
     << "|---|---:|---:|---:|\n"
     << "| Order score (penalized) | " << greedy_plan.greedy_transit_m << " | " << opt_plan.two_opt_transit_m << " | -" << score_delta_pct << "% |\n"
     << "| Blade-off transfers (m) | " << greedy_plan.transit_length_m << " | " << opt_plan.transit_length_m << " | -" << transit_delta_pct << "% |\n"
     << "| Route length (m) | " << greedy_plan.total_length_m << " | " << opt_plan.total_length_m << " | " << (opt_plan.total_length_m - greedy_plan.total_length_m) << " m |\n"
     << "| Planned coverage (%) | " << greedy_plan.planned_coverage_pct << " | " << opt_plan.planned_coverage_pct << " | — |\n"
     << "| Unverified segments | " << greedy_bad << " | " << opt_bad << " | — |\n\n"
     << "## 2. S-curve tracking\n\n"
     << "Lateral slip 0.05 m/s, yaw disturbance 0.03 rad/s, 50 ms command delay.\n\n"
     << "| Controller | RMSE (m) | Max err (m) | Mean (ms) | P95 (ms) | P99 (ms) | WCET (ms) |\n"
     << "|---|---:|---:|---:|---:|---:|---:|\n";
  for (const auto& r : ctrl_rows) {
    md << "| " << r.name << " | " << r.rmse << " | " << r.max_err << " | "
       << r.timing.mean << " | " << r.timing.p95 << " | " << r.timing.p99 << " | " << r.timing.wcet << " |\n";
  }

  md << "\n## 3. Golden-yard closed-loop kinematic SIL sweep\n\n"
     << "Passed: **" << pass_cnt << "/" << rows.size() << "** runs "
     << "(zero-margin chassis overlap checked at each 0.05 s step and 5x interpolated sub-steps).\n\n"
     << std::setprecision(4)
     << "| Variant | Max v (m/s) | Slip (m/s) | Legs | Step overlaps | Sub-step overlaps | Coverage (%) | Driven (m) | Sim time (s) | Max EKF err (m) | Rej (wheel / RTK) | Result |\n"
     << "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n";
  for (const auto& r : rows) {
    md << "| " << r.label << " | " << r.max_v << " | " << r.slip_mps << " | "
       << r.legs_done << "/" << r.total_legs << " | " << r.step_overlaps << " | "
       << r.substep_overlaps << " | " << r.coverage_pct << " | " << r.driven_m << " | "
       << r.sim_s << " | " << r.max_ekf_err_m << " | " << r.rej_wheel << " / " << r.rej_rtk
       << " | " << (r.passed ? "Pass" : "Fail") << " |\n";
  }
  md.close();

  std::cout << "Benchmark report generated at: " << out_dir << "/ENTERPRISE_BENCHMARK_REPORT.md\n";
  std::ifstream ifs(out_dir + "/ENTERPRISE_BENCHMARK_REPORT.md");
  std::cout << ifs.rdbuf();
  return (pass_cnt == static_cast<int>(rows.size()) && greedy_bad == 0 && opt_bad == 0) ? 0 : 1;
}
