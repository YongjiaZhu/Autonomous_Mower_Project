#include "mower_core/frenet_st_planner.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace mower_core {

namespace {

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// Quintic polynomial connecting (d0, d0', d0'') at s=0 to (d1, 0, 0) at s=S
struct QuinticPoly {
  Eigen::Matrix<double, 6, 1> c{Eigen::Matrix<double, 6, 1>::Zero()};

  static QuinticPoly fit(double d0, double dd0, double ddd0, double d1, double S) {
    QuinticPoly p;
    p.c[0] = d0;
    p.c[1] = dd0;
    p.c[2] = 0.5 * ddd0;
    if (S < 1e-4) return p;

    const double S2 = S * S;
    const double S3 = S2 * S;
    const double S4 = S3 * S;
    const double S5 = S4 * S;

    Eigen::Matrix3d M;
    M << S3, S4, S5,
        3.0 * S2, 4.0 * S3, 5.0 * S4,
        6.0 * S, 12.0 * S2, 20.0 * S3;

    Eigen::Vector3d b;
    b << d1 - p.c[0] - p.c[1] * S - p.c[2] * S2,
        -p.c[1] - 2.0 * p.c[2] * S,
        -2.0 * p.c[2];

    const Eigen::Vector3d x = M.colPivHouseholderQr().solve(b);
    p.c[3] = x[0];
    p.c[4] = x[1];
    p.c[5] = x[2];
    return p;
  }

  double eval(double s) const noexcept {
    return ((((c[5] * s + c[4]) * s + c[3]) * s + c[2]) * s + c[1]) * s + c[0];
  }
  double evalD3(double s) const noexcept {
    return 60.0 * c[5] * s * s + 24.0 * c[4] * s + 6.0 * c[3];
  }
};

}  // namespace

FrenetReferenceLine::FrenetReferenceLine(const std::vector<Eigen::Vector2d>& path) {
  if (path.size() < 2) return;
  pts_.resize(path.size());
  pts_[0].s = 0.0;
  pts_[0].x = path[0].x();
  pts_[0].y = path[0].y();
  for (size_t i = 1; i < path.size(); ++i) {
    pts_[i].s = pts_[i - 1].s + (path[i] - path[i - 1]).norm();
    pts_[i].x = path[i].x();
    pts_[i].y = path[i].y();
  }
  for (size_t i = 0; i < pts_.size(); ++i) {
    const Eigen::Vector2d d =
        (i == 0) ? (path[1] - path[0])
                 : (i + 1 == pts_.size() ? (path.back() - path[path.size() - 2])
                                         : (path[i + 1] - path[i - 1]));
    pts_[i].yaw = std::atan2(d.y(), d.x());
    if (i > 0 && i + 1 < pts_.size()) {
      const Eigen::Vector2d ab = path[i] - path[i - 1];
      const Eigen::Vector2d bc = path[i + 1] - path[i];
      const double denom = ab.norm() * bc.norm() * (path[i + 1] - path[i - 1]).norm();
      if (denom > 1e-8) {
        pts_[i].kappa = 2.0 * (ab.x() * bc.y() - ab.y() * bc.x()) / denom;
      }
    }
  }
}

FrenetRefPoint FrenetReferenceLine::sampleAt(double s) const noexcept {
  if (pts_.empty()) return FrenetRefPoint{};
  if (s <= pts_.front().s) return pts_.front();
  if (s >= pts_.back().s) return pts_.back();

  auto it = std::lower_bound(
      pts_.begin(), pts_.end(), s,
      [](const FrenetRefPoint& a, double val) { return a.s < val; });
  if (it == pts_.begin()) return *it;
  const FrenetRefPoint& hi = *it;
  const FrenetRefPoint& lo = *(it - 1);
  const double den = std::max(1e-8, hi.s - lo.s);
  const double t = (s - lo.s) / den;

  FrenetRefPoint r;
  r.s = s;
  r.x = lo.x + t * (hi.x - lo.x);
  r.y = lo.y + t * (hi.y - lo.y);
  r.yaw = wrapAngle(lo.yaw + t * wrapAngle(hi.yaw - lo.yaw));
  r.kappa = lo.kappa + t * (hi.kappa - lo.kappa);
  return r;
}

void FrenetReferenceLine::cartesianToFrenet(double x, double y, double& s_out, double& d_out) const noexcept {
  s_out = 0.0;
  d_out = 0.0;
  if (pts_.size() < 2) return;

  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < pts_.size(); ++i) {
    const double vx = pts_[i + 1].x - pts_[i].x;
    const double vy = pts_[i + 1].y - pts_[i].y;
    const double len2 = vx * vx + vy * vy;
    if (len2 < 1e-10) continue;
    const double u = clampVal(((x - pts_[i].x) * vx + (y - pts_[i].y) * vy) / len2, 0.0, 1.0);
    const double px = pts_[i].x + u * vx;
    const double py = pts_[i].y + u * vy;
    const double dx = x - px;
    const double dy = y - py;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      s_out = pts_[i].s + u * std::sqrt(len2);
      const double cross = vx * dy - vy * dx;
      d_out = (cross >= 0.0 ? 1.0 : -1.0) * std::sqrt(d2);
    }
  }
}

Eigen::Vector2d FrenetReferenceLine::frenetToCartesian(double s, double d) const noexcept {
  const FrenetRefPoint rp = sampleAt(s);
  return Eigen::Vector2d(rp.x - d * std::sin(rp.yaw), rp.y + d * std::cos(rp.yaw));
}

FrenetStResult FrenetStPlanner::plan(const GridMap& map,
                                     const FrenetReferenceLine& ref_line,
                                     const Pose2D& ego_pose,
                                     double ego_speed_mps,
                                     const std::vector<DynamicObstacle>& dynamic_obstacles) const {
  const auto t0 = Clock::now();
  FrenetStResult out;
  if (ref_line.empty()) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  double s0 = 0.0, d0 = 0.0;
  ref_line.cartesianToFrenet(ego_pose.x, ego_pose.y, s0, d0);
  const FrenetRefPoint rp0 = ref_line.sampleAt(s0);
  const double d_theta = wrapAngle(ego_pose.yaw - rp0.yaw);
  const double dd0 = std::tan(clampVal(d_theta, -0.75, 0.75));
  const double s_horizon = std::min(cfg_.horizon_s_m, std::max(0.8, ref_line.totalLength() - s0));

  // 1. Frenet Quintic Lateral Lattice Sampling (static obstacle & smooth offset selection)
  const int n_lat = std::max(3, cfg_.lateral_samples);
  const int n_steps = std::max(8, static_cast<int>(std::ceil(s_horizon / 0.15)));
  int best_cand_idx = -1;
  double best_cost = std::numeric_limits<double>::infinity();

  for (int li = 0; li < n_lat; ++li) {
    const double alpha = (n_lat == 1) ? 0.5 : static_cast<double>(li) / static_cast<double>(n_lat - 1);
    const double d_target =
        cfg_.lateral_sample_min_m + alpha * (cfg_.lateral_sample_max_m - cfg_.lateral_sample_min_m);
    const QuinticPoly poly = QuinticPoly::fit(d0, dd0, 0.0, d_target, s_horizon);

    FrenetCandidate cand;
    cand.target_d = d_target;
    cand.feasible = true;
    double jerk_int = 0.0;
    double min_clr = std::numeric_limits<double>::infinity();

    for (int k = 0; k <= n_steps; ++k) {
      const double ds_rel = s_horizon * static_cast<double>(k) / static_cast<double>(n_steps);
      const double s = s0 + ds_rel;
      const double d = poly.eval(ds_rel);
      const Eigen::Vector2d xy = ref_line.frenetToCartesian(s, d);
      cand.xy.push_back(xy);
      cand.s_vals.push_back(s);
      cand.d_vals.push_back(d);

      const double clr = static_cast<double>(map.clearanceWorld(xy));
      min_clr = std::min(min_clr, clr);
      if (clr < cfg_.robot_radius_m) {
        cand.feasible = false;
      }
      const double d3 = poly.evalD3(ds_rel);
      jerk_int += d3 * d3 * (s_horizon / n_steps);
    }

    if (cand.feasible) {
      // Penalize instantaneous static overlap with slow/stationary obstacles and mild risk proximity
      double dyn_lat_pen = 0.0;
      for (const auto& obs : dynamic_obstacles) {
        double os = 0.0, od = 0.0;
        ref_line.cartesianToFrenet(obs.x, obs.y, os, od);
        const double dist_along = os - s0;
        if (dist_along > -0.3 && dist_along < s_horizon + 0.5) {
          const double d_at_obs = poly.eval(clampVal(dist_along, 0.0, s_horizon));
          const double gap = std::abs(d_at_obs - od) - (obs.radius + cfg_.robot_radius_m + 0.12);
          if (gap < 0.25) {
            dyn_lat_pen += (obs.vx * obs.vx + obs.vy * obs.vy < 0.04 ? 6.0 : 1.8) * (0.25 - gap);
          }
        }
      }
      const double clr_pen = (min_clr < 0.85) ? (0.85 - min_clr) : 0.0;
      cand.cost = cfg_.w_lat_jerk * jerk_int +
                  cfg_.w_lat_offset * d_target * d_target +
                  cfg_.w_lat_clearance * clr_pen +
                  dyn_lat_pen;
      if (cand.cost < best_cost) {
        best_cost = cand.cost;
        best_cand_idx = static_cast<int>(out.candidates.size());
        out.min_static_clearance_m = min_clr;
      }
    }
    out.candidates.push_back(std::move(cand));
  }

  if (best_cand_idx < 0) {
    out.decision = "STOP_WAIT";
    out.recommended_v = 0.0;
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  const FrenetCandidate& chosen = out.candidates[best_cand_idx];
  out.best_path = chosen.xy;
  out.selected_d_target = chosen.target_d;

  // 2. Build ST-Graph Occupied Regions via Constant-Velocity (CV) Dynamic Obstacle Prediction
  const int nT = std::max(4, static_cast<int>(std::ceil(cfg_.horizon_t_s / cfg_.st_dt)));
  const int nS = std::max(6, static_cast<int>(std::ceil(s_horizon / cfg_.st_ds)));
  const double inflate_r = cfg_.robot_radius_m + cfg_.safety_margin_m;

  std::vector<uint8_t> st_blocked(static_cast<size_t>((nT + 1) * (nS + 1)), 0);
  double min_ttc = 99.0;

  for (const auto& obs : dynamic_obstacles) {
    double t_in = 1e9, t_out = -1.0;
    double s_lo = 1e9, s_hi = -1.0;

    for (int it = 0; it <= nT; ++it) {
      const double t = it * cfg_.st_dt;
      const Eigen::Vector2d o_pred(obs.x + obs.vx * t, obs.y + obs.vy * t);
      for (int is = 0; is <= nS; ++is) {
        const double s_rel = is * cfg_.st_ds;
        const size_t pidx = std::min(
            chosen.xy.size() - 1,
            static_cast<size_t>(std::round((s_rel / std::max(1e-6, s_horizon)) * (chosen.xy.size() - 1))));
        const double dist = (o_pred - chosen.xy[pidx]).norm();
        if (dist <= obs.radius + inflate_r) {
          st_blocked[static_cast<size_t>(it * (nS + 1) + is)] = 1;
          t_in = std::min(t_in, t);
          t_out = std::max(t_out, t);
          s_lo = std::min(s_lo, s_rel);
          s_hi = std::max(s_hi, s_rel);
        }
      }
    }

    if (t_out >= 0.0) {
      out.st_obstacles.push_back(StObstacleBox{obs.id, t_in, t_out, s_lo, s_hi});
      min_ttc = std::min(min_ttc, t_in);
    }
  }
  out.min_ttc_s = min_ttc;

  // 3. ST-Graph Dynamic Programming Speed Optimization
  const double inf = 1e18;
  std::vector<double> dp(static_cast<size_t>((nT + 1) * (nS + 1)), inf);
  std::vector<int> par(static_cast<size_t>((nT + 1) * (nS + 1)), -1);
  dp[0] = 0.0;

  const double v_max = cfg_.max_speed_mps;
  const double v_ref = cfg_.cruise_speed_mps;

  for (int it = 0; it < nT; ++it) {
    for (int is = 0; is <= nS; ++is) {
      const double cur_cost = dp[static_cast<size_t>(it * (nS + 1) + is)];
      if (cur_cost >= inf * 0.5) continue;

      const double prev_v = (it == 0)
                                ? ego_speed_mps
                                : (((is - par[static_cast<size_t>(it * (nS + 1) + is)]) * cfg_.st_ds) / cfg_.st_dt);

      const int max_ds_step = std::min(nS - is, static_cast<int>(std::ceil((v_max * cfg_.st_dt) / cfg_.st_ds)));
      for (int ds_step = 0; ds_step <= max_ds_step; ++ds_step) {
        const int ns = is + ds_step;
        if (st_blocked[static_cast<size_t>((it + 1) * (nS + 1) + ns)]) continue;

        const double v = (ds_step * cfg_.st_ds) / cfg_.st_dt;
        const double accel = (v - prev_v) / cfg_.st_dt;
        if (accel > cfg_.max_accel + 0.15 || accel < -cfg_.max_decel - 0.15) continue;

        // Check intermediate grid occupancy along fast jump
        bool edge_ok = true;
        for (int mid = is + 1; mid < ns; ++mid) {
          if (st_blocked[static_cast<size_t>((it + 1) * (nS + 1) + mid)]) {
            edge_ok = false;
            break;
          }
        }
        if (!edge_ok) continue;

        // Safety buffer reward for keeping distance from ST obstacle cells
        double obs_pen = 0.0;
        if (ns + 1 <= nS && st_blocked[static_cast<size_t>((it + 1) * (nS + 1) + ns + 1)]) obs_pen += 1.5;
        if (ns >= 1 && st_blocked[static_cast<size_t>((it + 1) * (nS + 1) + ns - 1)]) obs_pen += 1.0;

        const double dv_cost = 2.8 * (v - v_ref) * (v - v_ref);
        const double acc_cost = 0.65 * accel * accel;
        const double cand_cost = cur_cost + (dv_cost + acc_cost + obs_pen) * cfg_.st_dt;

        const size_t nidx = static_cast<size_t>((it + 1) * (nS + 1) + ns);
        if (cand_cost < dp[nidx]) {
          dp[nidx] = cand_cost;
          par[nidx] = is;
        }
      }
    }
  }

  // Pick best reachable final state at t = T (preferring maximum safe progress)
  int best_s_end = -1;
  double best_end_cost = inf;
  for (int is = 0; is <= nS; ++is) {
    const double c = dp[static_cast<size_t>(nT * (nS + 1) + is)] + 0.8 * (s_horizon - is * cfg_.st_ds);
    if (c < best_end_cost) {
      best_end_cost = c;
      best_s_end = is;
    }
  }

  if (best_s_end < 0) {
    out.decision = "STOP_WAIT";
    out.recommended_v = 0.0;
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  // Backtrack ST profile
  std::vector<int> s_idx_seq(nT + 1, 0);
  int cur_s = best_s_end;
  for (int it = nT; it >= 0; --it) {
    s_idx_seq[it] = cur_s;
    if (it > 0) cur_s = par[static_cast<size_t>(it * (nS + 1) + cur_s)];
  }

  out.st_profile.resize(nT + 1);
  double min_prof_v = 1e9;
  for (int it = 0; it <= nT; ++it) {
    const double t = it * cfg_.st_dt;
    const double s = s_idx_seq[it] * cfg_.st_ds;
    const double v = (it == 0) ? ego_speed_mps : ((s_idx_seq[it] - s_idx_seq[it - 1]) * cfg_.st_ds / cfg_.st_dt);
    const double a = (it == 0) ? 0.0 : ((v - out.st_profile[it - 1].v) / cfg_.st_dt);
    out.st_profile[it] = StPoint{t, s, v, a};
    if (it >= 1 && it <= 8) min_prof_v = std::min(min_prof_v, v);
  }

  out.recommended_v = (out.st_profile.size() > 1) ? out.st_profile[1].v : 0.0;
  const double final_s = out.st_profile.back().s;

  if (!out.st_obstacles.empty()) {
    if (min_prof_v < 0.08) {
      out.decision = "STOP_WAIT";
    } else if (final_s < s_horizon * 0.78 || out.recommended_v < cfg_.cruise_speed_mps * 0.72) {
      out.decision = "YIELD_FOLLOW";
    } else {
      out.decision = "OVERTAKE_BYPASS";
    }
  } else if (std::abs(out.selected_d_target) > 0.25) {
    out.decision = "OVERTAKE_BYPASS";
  } else {
    out.decision = "CRUISE";
  }

  out.success = true;
  out.compute_ms = elapsedMs(t0);
  return out;
}

}  // namespace mower_core
