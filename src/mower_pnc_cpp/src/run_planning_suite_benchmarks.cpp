#include "mower_core/astar.hpp"
#include "mower_core/frenet_st_planner.hpp"
#include "mower_core/global_planners.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/local_planners.hpp"
#include "mower_core/trajectory_optimizer.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace mower_core;

namespace {

struct Scenario {
  std::string id;
  std::string title;
  GridMap map;
  Pose2D start;
  Pose2D goal;
};

void addBorder(std::vector<uint8_t>& occ, int w, int h) {
  for (int x = 0; x < w; ++x) {
    occ[x] = 1;
    occ[(h - 1) * w + x] = 1;
  }
  for (int y = 0; y < h; ++y) {
    occ[y * w] = 1;
    occ[y * w + (w - 1)] = 1;
  }
}

void addRect(std::vector<uint8_t>& occ, int w, int h, int x0, int x1, int y0, int y1) {
  for (int y = std::max(0, y0); y <= std::min(h - 1, y1); ++y) {
    for (int x = std::max(0, x0); x <= std::min(w - 1, x1); ++x) {
      occ[y * w + x] = 1;
    }
  }
}

std::vector<Scenario> buildScenarios(const std::string& ws) {
  std::vector<Scenario> out;
  const double res = 0.10;
  const double infl = 0.25;

  // S1: Open Field with Scattered Pillars (JPS shines!)
  {
    const int w = 140, h = 100;
    std::vector<uint8_t> occ(w * h, 0);
    addBorder(occ, w, h);
    addRect(occ, w, h, 38, 44, 30, 36);
    addRect(occ, w, h, 70, 76, 56, 62);
    addRect(occ, w, h, 96, 102, 26, 32);
    out.push_back({"S1_Open", "Open Field (14x10m)",
                   GridMap::fromOccupancyMatrix(w, h, res, Eigen::Vector2d(0, 0), occ, infl),
                   Pose2D{1.2, 1.8, 0.0}, Pose2D{12.6, 8.2, 0.0}});
  }

  // S2: U-Shaped Dead-End Trap (local minimum torture test)
  {
    const int w = 120, h = 90;
    std::vector<uint8_t> occ(w * h, 0);
    addBorder(occ, w, h);
    addRect(occ, w, h, 40, 70, 24, 26);
    addRect(occ, w, h, 40, 70, 64, 66);
    addRect(occ, w, h, 68, 70, 24, 66);
    out.push_back({"S2_UTrap", "U-Shape Dead-End Trap",
                   GridMap::fromOccupancyMatrix(w, h, res, Eigen::Vector2d(0, 0), occ, infl),
                   Pose2D{2.2, 4.5, 0.0}, Pose2D{9.8, 4.5, 0.0}});
  }

  // S3: Multi-Gate Maze / Narrow Corridors
  {
    const int w = 120, h = 90;
    std::vector<uint8_t> occ(w * h, 0);
    addBorder(occ, w, h);
    addRect(occ, w, h, 30, 32, 0, 62);
    addRect(occ, w, h, 60, 62, 26, 89);
    addRect(occ, w, h, 90, 92, 0, 58);
    out.push_back({"S3_Maze", "Multi-Gate Maze",
                   GridMap::fromOccupancyMatrix(w, h, res, Eigen::Vector2d(0, 0), occ, infl),
                   Pose2D{1.5, 1.5, 0.0}, Pose2D{10.6, 1.8, 0.0}});
  }

  // S4: Dense Pillar Forest (tests Theta* vs A* & RRT* quality)
  {
    const int w = 120, h = 90;
    std::vector<uint8_t> occ(w * h, 0);
    addBorder(occ, w, h);
    for (int px = 22; px <= 96; px += 18) {
      for (int py = 18; py <= 72; py += 18) {
        const int shift = ((px / 18) % 2) * 6;
        addRect(occ, w, h, px, px + 4, py + shift - 3, py + shift + 1);
      }
    }
    out.push_back({"S4_Forest", "Dense Obstacle Forest",
                   GridMap::fromOccupancyMatrix(w, h, res, Eigen::Vector2d(0, 0), occ, infl),
                   Pose2D{1.2, 1.4, 0.0}, Pose2D{10.8, 7.6, 0.0}});
  }

  // S5: Reverse Dock / Narrow Bay Turnaround (Hybrid A* showcase!)
  {
    const int w = 110, h = 80;
    std::vector<uint8_t> occ(w * h, 0);
    addBorder(occ, w, h);
    addRect(occ, w, h, 72, 98, 28, 30);
    addRect(occ, w, h, 72, 98, 52, 54);
    addRect(occ, w, h, 42, 46, 40, 79);
    out.push_back({"S5_DockBay", "Reverse Dock Bay (SE2)",
                   GridMap::fromOccupancyMatrix(w, h, res, Eigen::Vector2d(0, 0), occ, infl),
                   Pose2D{1.8, 2.2, 0.0}, Pose2D{8.4, 4.1, 3.14159}});
  }

  // S6: Real SLAM Toolbox Map (garden_both_latest.yaml — zero SDF ground truth!)
  const std::string slam_yaml = ws + "/maps/planning_reference/garden_both_latest.yaml";
  if (std::filesystem::exists(slam_yaml)) {
    GridMap sm = GridMap::fromRosMapYaml(slam_yaml, 0.30, true);
    // Pick two well-separated clean inflated-free points inside the lower-garden SLAM region
    std::vector<Eigen::Vector2d> free_pts;
    for (int r = 0; r < sm.height(); r += 10) {
      for (int c = 0; c < sm.width(); c += 10) {
        if (!sm.isInflatedBlocked(r, c)) {
          const Eigen::Vector2d wxy = sm.cellToWorld(r, c);
          if (wxy.x() > -11.0 && wxy.x() < 5.0 && wxy.y() > -9.0 && wxy.y() < 8.0) {
            if (sm.clearanceAt(r, c) > 0.65f) free_pts.push_back(wxy);
          }
        }
      }
    }
    ClassicAStarPlanner check;
    Pose2D ss{-8.0, -4.0, 0.0}, sg{2.0, 4.0, 0.0};
    bool found_pair = false;
    for (size_t i = 0; i < free_pts.size() && !found_pair; i += 2) {
      for (int j = static_cast<int>(free_pts.size()) - 1; j > static_cast<int>(i) && !found_pair; j -= 2) {
        const auto& a = free_pts[i];
        const auto& b = free_pts[static_cast<size_t>(j)];
        const double dist = (b - a).norm();
        if (dist < 6.0 || dist > 11.5) continue;
        if (check.plan(sm, Pose2D{a.x(), a.y(), 0.0}, Pose2D{b.x(), b.y(), 0.0}).success) {
          const double h = std::atan2(b.y() - a.y(), b.x() - a.x());
          ss = Pose2D{a.x(), a.y(), h};
          sg = Pose2D{b.x(), b.y(), h};
          found_pair = true;
        }
      }
    }
    out.push_back({"S6_SlamMap", "Real SLAM Toolbox Map",
                   std::move(sm), ss, sg});
  }

  return out;
}

void writePathCsv(const std::string& path,
                  const std::string& scenario,
                  const std::string& planner,
                  const std::vector<Eigen::Vector2d>& pts,
                  bool first) {
  std::ofstream f(path, first ? std::ios::trunc : std::ios::app);
  if (first) f << "scenario,planner,x,y\n";
  for (const auto& p : pts) f << scenario << "," << planner << "," << p.x() << "," << p.y() << "\n";
}

void writeMapCsv(const std::string& path, const GridMap& m) {
  std::ofstream f(path);
  f << "w,h,res,ox,oy\n" << m.width() << "," << m.height() << ","
    << m.resolution() << "," << m.origin().x() << "," << m.origin().y() << "\n";
  for (int r = 0; r < m.height(); ++r) {
    for (int c = 0; c < m.width(); ++c) {
      f << (m.isRawBlocked(r, c) ? 1 : 0) << (c + 1 == m.width() ? '\n' : ',');
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::string ws = MOWER_WS_ROOT;
  const std::string csv_dir = (argc > 1) ? argv[1] : (ws + "/docs/benchmarks");
  std::filesystem::create_directories(csv_dir);

  auto scenarios = buildScenarios(ws);

  GridPlannerOptions raw_opts;
  raw_opts.use_clearance_penalty = false;
  RrtStarConfig rcfg;
  rcfg.max_iterations = 3200;
  rcfg.seed = 42;
  HybridAStarConfig hcfg;
  hcfg.allow_reverse = true;

  std::vector<std::unique_ptr<IGlobalPlanner>> planners;
  planners.push_back(std::make_unique<DijkstraPlanner>(raw_opts));
  planners.push_back(std::make_unique<ClassicAStarPlanner>(raw_opts));
  planners.push_back(std::make_unique<ThetaStarPlanner>(raw_opts));
  planners.push_back(std::make_unique<JpsPlanner>());
  planners.push_back(std::make_unique<RrtStarPlanner>(rcfg));
  planners.push_back(std::make_unique<HybridAStarPlanner>(hcfg));

  std::ofstream fsum(csv_dir + "/planning_6x5_summary.csv");
  fsum << "scenario,planner,success,expanded,length_m,turn_sum_deg,max_kappa,min_clr_m,reversals,compute_ms\n";

  std::ofstream fmd(ws + "/docs/benchmarks/PLANNING_ALGORITHMS_REPORT.md");
  fmd << std::fixed << std::setprecision(3)
      << "# C++17 Full-Stack Path Planning & Trajectory Optimization Benchmark Report\n\n"
      << "## 1. Six C++17 Global Planners Across 5 Synthetic Scenarios + Real SLAM Toolbox Map\n\n"
      << "| Scenario | Planner | OK | Expanded | Length (m) | Turn Sum (°) | Max κ (1/m) | Reversals | Time (ms) |\n"
      << "|---|---|---:|---:|---:|---:|---:|---:|---:|\n";

  bool first_path = true;
  for (const auto& sc : scenarios) {
    writeMapCsv(csv_dir + "/map_" + sc.id + ".csv", sc.map);
    for (auto& pl : planners) {
      // Skip slow Hybrid A* on ultra-noisy raw SLAM grid if goal orientation not aligned
      const auto res = pl->plan(sc.map, sc.start, sc.goal);
      fsum << sc.id << "," << pl->name() << "," << (res.success ? 1 : 0) << ","
           << res.expanded_nodes << "," << res.length_m << "," << res.total_turn_deg << ","
           << res.max_kappa << "," << res.min_clearance_m << "," << res.gear_reversals << ","
           << res.compute_ms << "\n";
      fmd << "| " << sc.title << " | **" << pl->name() << "** | " << (res.success ? "YES" : "NO")
          << " | " << res.expanded_nodes << " | " << res.length_m << " | " << res.total_turn_deg
          << " | " << res.max_kappa << " | " << res.gear_reversals << " | **" << res.compute_ms << "** |\n";
      if (res.success) {
        writePathCsv(csv_dir + "/planner_paths.csv", sc.id, pl->name(), res.path, first_path);
        first_path = false;
      }
    }
  }

  // 2. Backend QP Corridor Smoothing + Curvature-Limited Speed Profile Ablation
  const auto& maze = scenarios[2];  // S3_Maze has crisp 90-degree corners!
  ClassicAStarPlanner astar(raw_opts);
  const auto raw_maze = astar.plan(maze.map, maze.start, maze.goal);
  QpSmootherConfig qopts;
  qopts.min_clearance_margin_m = 0.24;
  qopts.max_lateral_bound_m = 0.42;
  QpPathSmoother smoother(qopts);
  SpeedProfileConfig scfg;
  scfg.v_cruise = 0.85;
  scfg.max_lateral_accel = 0.42;
  const auto opt_maze = smoother.smoothAndProfile(maze.map, raw_maze.path, scfg);

  // Also test on real golden_yard SDF map
  const std::string golden_sdf = ws + "/src/mower_gazebo/worlds/golden_yard.sdf";
  GridMap golden = GridMap::fromSdfFile(golden_sdf, 0.05, 0.45);
  const auto raw_gy = astar.plan(golden, Pose2D{-2.8, -2.2, 0.0}, Pose2D{2.2, 2.0, 0.0});
  const auto opt_gy = smoother.smoothAndProfile(golden, raw_gy.path, scfg);

  std::ofstream fq(csv_dir + "/qp_smooth_compare.csv");
  fq << "kind,x,y,s,yaw,kappa,v,a,t\n";
  auto raw_traj = QpPathSmoother::generateSpeedProfile(
      AStarPlanner::resamplePolyline(raw_maze.path, 0.18), scfg);
  for (const auto& pt : raw_traj) {
    fq << "RAW_ASTAR," << pt.x << "," << pt.y << "," << pt.s << "," << pt.yaw << ","
       << pt.kappa << "," << pt.v << "," << pt.a << "," << pt.t << "\n";
  }
  for (const auto& pt : opt_maze.trajectory) {
    fq << "QP_SMOOTH," << pt.x << "," << pt.y << "," << pt.s << "," << pt.yaw << ","
       << pt.kappa << "," << pt.v << "," << pt.a << "," << pt.t << "\n";
  }

  fmd << "\n## 2. Backend Sparse ADMM QP Corridor Smoothing + Curvature-Limited Speed Profiling\n\n"
      << "| Scenario | Length Raw → QP (m) | Max κ Raw → QP (1/m) | ∫κ²ds Raw → QP | Smooth Gain | QP Solve (ms) | Total Time (s) | Collision-Free |\n"
      << "|---|---|---|---|---:|---:|---:|---:|\n"
      << "| Multi-Gate Maze | " << opt_maze.raw_length_m << " → " << opt_maze.smooth_length_m
      << " | " << opt_maze.raw_max_kappa << " → **" << opt_maze.smooth_max_kappa << "**"
      << " | " << opt_maze.raw_kappa_sq_integral << " → **" << opt_maze.smooth_kappa_sq_integral << "**"
      << " | **-" << (100.0 * (1.0 - opt_maze.smooth_kappa_sq_integral / std::max(1e-6, opt_maze.raw_kappa_sq_integral))) << "%**"
      << " | " << opt_maze.qp_ms << " | " << opt_maze.total_time_s << " | " << (opt_maze.collision_free ? "YES" : "NO") << " |\n"
      << "| Golden Yard (10×8m) | " << opt_gy.raw_length_m << " → " << opt_gy.smooth_length_m
      << " | " << opt_gy.raw_max_kappa << " → **" << opt_gy.smooth_max_kappa << "**"
      << " | " << opt_gy.raw_kappa_sq_integral << " → **" << opt_gy.smooth_kappa_sq_integral << "**"
      << " | **-" << (100.0 * (1.0 - opt_gy.smooth_kappa_sq_integral / std::max(1e-6, opt_gy.raw_kappa_sq_integral))) << "%**"
      << " | " << opt_gy.qp_ms << " | " << opt_gy.total_time_s << " | " << (opt_gy.collision_free ? "YES" : "NO") << " |\n";

  // 3. Frenet Quintic Lattice + CV Dynamic Obstacle Prediction + ST-Graph DP Speed Planning
  const int fw = 120, fh = 60;
  std::vector<uint8_t> focc(fw * fh, 0);
  addBorder(focc, fw, fh);
  addRect(focc, fw, fh, 46, 52, 27, 33);  // Static parked box ahead in center lane (x=4.6..5.2m)
  GridMap fmap = GridMap::fromOccupancyMatrix(fw, fh, 0.10, Eigen::Vector2d(0, 0), focc, 0.20);
  std::vector<Eigen::Vector2d> ref_pts;
  for (int i = 0; i <= 85; ++i) ref_pts.emplace_back(1.0 + i * 0.10, 3.0);
  FrenetReferenceLine ref_line(ref_pts);
  std::vector<DynamicObstacle> dyn_obs = {
      DynamicObstacle{1, 3.6, 1.75, -0.12, 0.58, 0.32},  // Moving pedestrian crossing the bypass lane!
  };
  FrenetStConfig fcfg;
  fcfg.lateral_sample_min_m = -1.40;
  fcfg.lateral_sample_max_m = 1.40;
  fcfg.lateral_samples = 11;
  fcfg.horizon_s_m = 4.60;
  FrenetStPlanner fplan(fcfg);
  const auto fres = fplan.plan(fmap, ref_line, Pose2D{1.0, 3.0, 0.0}, 0.70, dyn_obs);

  std::ofstream ff_c(csv_dir + "/frenet_candidates.csv");
  ff_c << "cand_id,feasible,cost,target_d,x,y\n";
  for (size_t i = 0; i < fres.candidates.size(); ++i) {
    for (const auto& pt : fres.candidates[i].xy) {
      ff_c << i << "," << (fres.candidates[i].feasible ? 1 : 0) << "," << fres.candidates[i].cost
           << "," << fres.candidates[i].target_d << "," << pt.x() << "," << pt.y() << "\n";
    }
  }
  std::ofstream ff_best(csv_dir + "/frenet_best.csv");
  ff_best << "x,y\n";
  for (const auto& pt : fres.best_path) ff_best << pt.x() << "," << pt.y() << "\n";
  std::ofstream ff_st(csv_dir + "/frenet_st.csv");
  ff_st << "t,s,v,a\n";
  for (const auto& pt : fres.st_profile) ff_st << pt.t << "," << pt.s << "," << pt.v << "," << pt.a << "\n";
  std::ofstream ff_ob(csv_dir + "/frenet_st_obs.csv");
  ff_ob << "obs_id,t_in,t_out,s_low,s_high\n";
  for (const auto& ob : fres.st_obstacles) {
    ff_ob << ob.obs_id << "," << ob.t_in << "," << ob.t_out << "," << ob.s_low << "," << ob.s_high << "\n";
  }
  writeMapCsv(csv_dir + "/map_Frenet.csv", fmap);

  fmd << "\n## 3. Frenet Quintic Lattice + CV Dynamic Prediction + ST-Graph DP Speed Planning\n\n"
      << "| Metric | Value |\n|---|---|\n"
      << "| Decision Mode | **`" << fres.decision << "`** |\n"
      << "| Selected Lateral Offset `d*` | `" << fres.selected_d_target << " m` |\n"
      << "| Min Static ESDF Clearance | `" << fres.min_static_clearance_m << " m` |\n"
      << "| Dynamic Crossing Min TTC | `" << fres.min_ttc_s << " s` |\n"
      << "| Recommended Initial Speed | `" << fres.recommended_v << " m/s` |\n"
      << "| Total Compute Time (Lattice + ST DP) | **`" << fres.compute_ms << " ms`** |\n";

  // 4. D* Lite vs Full A* Honest Boundary Analysis
  GridMap g_dyn = golden;
  AStarPlanner base_a;
  DStarLitePlanner dstar;
  dstar.initialize(g_dyn, Eigen::Vector2d(-0.1, -2.2), Eigen::Vector2d(-0.1, 2.2));
  dstar.computeInitialPath();
  std::vector<Eigen::Vector2d> changed;
  for (double x = -0.65; x <= 0.25; x += 0.05) {
    for (double y = 0.05; y <= 0.35; y += 0.05) {
      const auto rc = g_dyn.worldToCell(Eigen::Vector2d(x, y));
      g_dyn.setRawObstacle(rc.row, rc.col, true);
    }
  }
  g_dyn.rebuildDistanceAndInflation(0.45);
  for (int rr = 0; rr < g_dyn.height(); ++rr) {
    for (int cc = 0; cc < g_dyn.width(); ++cc) {
      if (g_dyn.isInflatedBlocked(rr, cc) && !golden.isInflatedBlocked(rr, cc)) {
        changed.push_back(g_dyn.cellToWorld(rr, cc));
      }
    }
  }
  const auto ds_rep = dstar.updateObstaclesAndReplan(Eigen::Vector2d(-0.1, -1.1), changed);
  const auto as_rep = base_a.plan(g_dyn, Eigen::Vector2d(-0.1, -1.1), Eigen::Vector2d(-0.1, 2.2));

  fmd << "\n## 4. Replanning Boundary Analysis (`D* Lite` Incremental Repair vs Full `A*`)\n\n"
      << "| Planner | Replan Time (ms) | Nodes / Vertices Touched | Engineering Takeaway |\n"
      << "|---|---:|---:|---|\n"
      << "| Full `A*` | `" << as_rep.compute_ms << "` | `" << as_rep.expanded_nodes << "` | Fast on tiny 10×8m maps with zero heap persistence overhead |\n"
      << "| **`D* Lite`** | **`" << ds_rep.compute_ms << "`** | `" << ds_rep.updated_vertices << "` | Local vertex repair avoids re-expanding unaffected global regions on large dynamic maps |\n";

  // 5. Real SLAM Toolbox Map Planning Check (Zero SDF Ground Truth!)
  const std::string slam_yaml = ws + "/maps/garden_both_latest.yaml";
  if (std::filesystem::exists(slam_yaml) && scenarios.size() >= 6) {
    const auto& s6 = scenarios[5];
    ClassicAStarPlanner a_slam(raw_opts);
    const auto r_slam = a_slam.plan(s6.map, s6.start, s6.goal);
    fmd << "\n## 5. Zero-SDF Real `slam_toolbox` Map Integration Check (`garden_both_latest.yaml`)\n\n"
        << "- Grid size: `" << s6.map.width() << " × " << s6.map.height() << "` (`" << s6.map.resolution() << " m/cell`), free cells: `" << s6.map.countFreeCells() << "`\n"
        << "- Auto-selected free endpoints: `(" << s6.start.x << ", " << s6.start.y << ") → (" << s6.goal.x << ", " << s6.goal.y << ")`\n"
        << "- `A*` over real SLAM map: `success=" << (r_slam.success ? "true" : "false")
        << "`, length `" << r_slam.length_m << " m`, time `" << r_slam.compute_ms << " ms`\n";
  }

  fmd.close();
  std::ifstream ifs(ws + "/docs/benchmarks/PLANNING_ALGORITHMS_REPORT.md");
  std::cout << ifs.rdbuf();
  return 0;
}
