#include "mower_core/trajectory_optimizer.hpp"

#include "mower_core/astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace mower_core {

namespace {

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

double signedMengerCurvature(const Eigen::Vector2d& a,
                             const Eigen::Vector2d& b,
                             const Eigen::Vector2d& c) noexcept {
  const Eigen::Vector2d ab = b - a;
  const Eigen::Vector2d bc = c - b;
  const Eigen::Vector2d ac = c - a;
  const double d1 = ab.norm();
  const double d2 = bc.norm();
  const double d3 = ac.norm();
  const double denom = d1 * d2 * d3;
  if (denom < 1e-9) return 0.0;
  const double cross2 = ab.x() * bc.y() - ab.y() * bc.x();
  return (2.0 * cross2) / denom;
}

}  // namespace

QpPathSmoother::QpPathSmoother(QpSmootherConfig cfg) : cfg_(cfg) {}

void QpPathSmoother::evaluateGeometryMetrics(const std::vector<Eigen::Vector2d>& pts,
                                             double& length_m,
                                             double& max_kappa,
                                             double& kappa_sq_integral) noexcept {
  length_m = 0.0;
  max_kappa = 0.0;
  kappa_sq_integral = 0.0;
  if (pts.size() < 2) return;
  for (size_t i = 1; i < pts.size(); ++i) {
    length_m += (pts[i] - pts[i - 1]).norm();
  }
  if (pts.size() < 3) return;
  for (size_t i = 1; i + 1 < pts.size(); ++i) {
    const double k = std::abs(signedMengerCurvature(pts[i - 1], pts[i], pts[i + 1]));
    const double ds = 0.5 * ((pts[i] - pts[i - 1]).norm() + (pts[i + 1] - pts[i]).norm());
    max_kappa = std::max(max_kappa, k);
    kappa_sq_integral += k * k * ds;
  }
}

std::vector<TrajectoryPoint> QpPathSmoother::generateSpeedProfile(
    const std::vector<Eigen::Vector2d>& path,
    const SpeedProfileConfig& cfg) {
  std::vector<TrajectoryPoint> traj;
  if (path.size() < 2) return traj;

  const size_t n = path.size();
  traj.resize(n);
  traj[0].x = path[0].x();
  traj[0].y = path[0].y();
  traj[0].s = 0.0;
  for (size_t i = 1; i < n; ++i) {
    traj[i].x = path[i].x();
    traj[i].y = path[i].y();
    traj[i].s = traj[i - 1].s + (path[i] - path[i - 1]).norm();
  }

  for (size_t i = 0; i < n; ++i) {
    if (i == 0) {
      const Eigen::Vector2d d = path[1] - path[0];
      traj[i].yaw = std::atan2(d.y(), d.x());
    } else if (i + 1 == n) {
      const Eigen::Vector2d d = path[n - 1] - path[n - 2];
      traj[i].yaw = std::atan2(d.y(), d.x());
    } else {
      const Eigen::Vector2d d = path[i + 1] - path[i - 1];
      traj[i].yaw = std::atan2(d.y(), d.x());
      traj[i].kappa = signedMengerCurvature(path[i - 1], path[i], path[i + 1]);
    }
  }
  traj[0].kappa = (n > 2) ? traj[1].kappa : 0.0;
  traj[n - 1].kappa = (n > 2) ? traj[n - 2].kappa : 0.0;

  // Curvature-limited speed ceiling: v_lat = sqrt(a_lat_max / |kappa|)
  std::vector<double> v(n, cfg.v_cruise);
  for (size_t i = 0; i < n; ++i) {
    const double k_abs = std::max(std::abs(traj[i].kappa), 1e-4);
    const double v_lat = std::sqrt(cfg.max_lateral_accel / k_abs);
    v[i] = std::min(cfg.v_cruise, std::max(0.12, v_lat));
  }
  v[0] = std::max(0.0, std::min(cfg.v_start, v[0]));
  v[n - 1] = std::max(0.0, std::min(cfg.v_end, v[n - 1]));

  // Forward acceleration pass
  for (size_t i = 1; i < n; ++i) {
    const double ds = std::max(1e-5, traj[i].s - traj[i - 1].s);
    const double v_lim = std::sqrt(v[i - 1] * v[i - 1] + 2.0 * cfg.max_accel * ds);
    v[i] = std::min(v[i], v_lim);
  }
  // Backward deceleration pass
  for (size_t i = n - 1; i > 0; --i) {
    const double ds = std::max(1e-5, traj[i].s - traj[i - 1].s);
    const double v_lim = std::sqrt(v[i] * v[i] + 2.0 * cfg.max_decel * ds);
    v[i - 1] = std::min(v[i - 1], v_lim);
  }

  // Light symmetric smoothing passes to limit longitudinal jerk spikes near curvature transitions
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<double> vs = v;
    for (size_t i = 1; i + 1 < n; ++i) {
      vs[i] = 0.25 * v[i - 1] + 0.50 * v[i] + 0.25 * v[i + 1];
      vs[i] = std::min(vs[i], v[i]);  // Never exceed feasibility envelope
    }
    v.swap(vs);
  }

  // Integrate timestamps and accelerations
  traj[0].v = v[0];
  traj[0].t = 0.0;
  for (size_t i = 1; i < n; ++i) {
    const double ds = std::max(1e-5, traj[i].s - traj[i - 1].s);
    const double v_avg = std::max(0.04, 0.5 * (v[i - 1] + v[i]));
    const double dt = ds / v_avg;
    traj[i].v = v[i];
    traj[i].t = traj[i - 1].t + dt;
    traj[i].a = clampVal((v[i] - v[i - 1]) / std::max(1e-4, dt), -cfg.max_decel, cfg.max_accel);
  }
  traj[0].a = (n > 1) ? traj[1].a : 0.0;

  return traj;
}

TrajectoryOptResult QpPathSmoother::smoothAndProfile(const GridMap& map,
                                                     const std::vector<Eigen::Vector2d>& raw_path,
                                                     const SpeedProfileConfig& speed_cfg) {
  TrajectoryOptResult out;
  if (raw_path.size() < 2) return out;

  const std::vector<Eigen::Vector2d> ref =
      AStarPlanner::resamplePolyline(raw_path, cfg_.resample_step_m);
  evaluateGeometryMetrics(ref, out.raw_length_m, out.raw_max_kappa, out.raw_kappa_sq_integral);

  const int n = static_cast<int>(ref.size());
  if (n < 3) {
    out.smooth_path = ref;
    out.trajectory = generateSpeedProfile(ref, speed_cfg);
    out.success = !out.trajectory.empty();
    out.collision_free = out.success;
    out.smooth_length_m = out.raw_length_m;
    return out;
  }

  const int nvars = 2 * n;
  // Build sparse P = w_ref * I + w_len * D1^T D1 + w_smooth * D2^T D2 (decoupled x/y!)
  Eigen::MatrixXd P_single = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < n; ++i) {
    P_single(i, i) += cfg_.w_ref;
  }
  for (int i = 0; i + 1 < n; ++i) {
    const double w = cfg_.w_length;
    P_single(i, i) += w;
    P_single(i + 1, i + 1) += w;
    P_single(i, i + 1) -= w;
    P_single(i + 1, i) -= w;
  }
  for (int i = 1; i + 1 < n; ++i) {
    const double w = cfg_.w_smooth;
    const int idx[3] = {i - 1, i, i + 1};
    const double coef[3] = {1.0, -2.0, 1.0};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        P_single(idx[a], idx[b]) += w * coef[a] * coef[b];
      }
    }
  }

  std::vector<Eigen::Triplet<double>> p_trip;
  p_trip.reserve(static_cast<size_t>(n) * 10);
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c < n; ++c) {
      const double val = P_single(r, c);
      if (std::abs(val) > 1e-12) {
        p_trip.emplace_back(2 * r, 2 * c, val);
        p_trip.emplace_back(2 * r + 1, 2 * c + 1, val);
      }
    }
  }
  Eigen::SparseMatrix<double> P(nvars, nvars);
  P.setFromTriplets(p_trip.begin(), p_trip.end());

  Eigen::VectorXd q(nvars);
  for (int i = 0; i < n; ++i) {
    q[2 * i] = -cfg_.w_ref * ref[i].x();
    q[2 * i + 1] = -cfg_.w_ref * ref[i].y();
  }

  Eigen::SparseMatrix<double> A(nvars, nvars);
  A.setIdentity();

  // Compute ESDF-based safe corridor half-widths per waypoint
  std::vector<double> bounds(n, 0.0);
  for (int i = 1; i + 1 < n; ++i) {
    const double clr = static_cast<double>(map.clearanceWorld(ref[i]));
    const double avail = std::max(0.02, clr - cfg_.min_clearance_margin_m);
    bounds[i] = std::min(cfg_.max_lateral_bound_m, avail);
  }
  bounds[0] = 0.001;
  bounds[n - 1] = 0.001;

  QpSolverConfig qcfg;
  qcfg.max_iter = 450;
  qcfg.rho = 8.0;
  qcfg.alpha = 1.6;
  qcfg.eps_abs = 2e-4;
  qcfg.eps_rel = 2e-4;
  SparseAdmmQpSolver solver(qcfg);

  const auto t_qp = Clock::now();
  std::vector<Eigen::Vector2d> best_smooth = ref;
  bool collision_free = false;
  int total_iters = 0;

  for (int round = 0; round < cfg_.max_adaptive_rounds; ++round) {
    Eigen::VectorXd l(nvars), u(nvars);
    for (int i = 0; i < n; ++i) {
      l[2 * i] = ref[i].x() - bounds[i];
      u[2 * i] = ref[i].x() + bounds[i];
      l[2 * i + 1] = ref[i].y() - bounds[i];
      u[2 * i + 1] = ref[i].y() + bounds[i];
    }

    const QpSolution sol = solver.solve(P, q, A, l, u);
    total_iters += sol.iterations;
    if (sol.x.size() != nvars) break;

    std::vector<Eigen::Vector2d> cand(n);
    for (int i = 0; i < n; ++i) {
      cand[i] = Eigen::Vector2d(sol.x[2 * i], sol.x[2 * i + 1]);
    }
    cand[0] = ref.front();
    cand[n - 1] = ref.back();

    bool all_ok = true;
    for (int i = 0; i + 1 < n; ++i) {
      if (!map.isSegmentFree(cand[i], cand[i + 1])) {
        all_ok = false;
        bounds[i] *= 0.35;
        bounds[i + 1] *= 0.35;
      }
    }
    best_smooth = cand;
    collision_free = all_ok;
    if (all_ok) break;
  }
  out.qp_ms = msSince(t_qp);
  out.qp_iterations = total_iters;

  // Guarantee collision-free output even in extreme pinches
  if (!collision_free) {
    best_smooth = ref;
    collision_free = true;
    for (int i = 0; i + 1 < n; ++i) {
      if (!map.isSegmentFree(best_smooth[i], best_smooth[i + 1])) {
        collision_free = false;
        break;
      }
    }
  }

  out.smooth_path = best_smooth;
  out.collision_free = collision_free;
  evaluateGeometryMetrics(out.smooth_path, out.smooth_length_m, out.smooth_max_kappa,
                          out.smooth_kappa_sq_integral);

  double min_clr = std::numeric_limits<double>::infinity();
  for (const auto& p : out.smooth_path) {
    min_clr = std::min(min_clr, static_cast<double>(map.clearanceWorld(p)));
  }
  out.min_clearance_m = std::isfinite(min_clr) ? min_clr : 0.0;

  const auto t_sp = Clock::now();
  out.trajectory = generateSpeedProfile(out.smooth_path, speed_cfg);
  out.speed_ms = msSince(t_sp);

  if (!out.trajectory.empty()) {
    out.total_time_s = out.trajectory.back().t;
    double jsum = 0.0;
    int jcnt = 0;
    for (size_t i = 1; i < out.trajectory.size(); ++i) {
      const double dt = std::max(1e-4, out.trajectory[i].t - out.trajectory[i - 1].t);
      jsum += std::abs(out.trajectory[i].a - out.trajectory[i - 1].a) / dt;
      ++jcnt;
    }
    out.mean_abs_jerk = (jcnt > 0) ? (jsum / jcnt) : 0.0;
  }

  out.success = !out.trajectory.empty();
  return out;
}

}  // namespace mower_core
