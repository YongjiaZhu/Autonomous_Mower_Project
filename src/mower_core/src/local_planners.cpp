#include "mower_core/local_planners.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace mower_core {

namespace {
constexpr double kInf = 1e12;
constexpr int kDr[8] = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr int kDc[8] = {0, 0, 1, -1, 1, -1, 1, -1};
}  // namespace

void DStarLitePlanner::initialize(const GridMap& map,
                                  const Eigen::Vector2d& start_xy,
                                  const Eigen::Vector2d& goal_xy) {
  w_ = map.width();
  h_ = map.height();
  res_ = map.resolution();
  origin_ = map.origin();
  const int n = w_ * h_;

  blocked_.assign(static_cast<size_t>(n), 0);
  for (int r = 0; r < h_; ++r) {
    for (int c = 0; c < w_; ++c) {
      blocked_[static_cast<size_t>(flat(r, c))] = map.isInflatedBlocked(r, c) ? 1 : 0;
    }
  }

  g_.assign(static_cast<size_t>(n), kInf);
  rhs_.assign(static_cast<size_t>(n), kInf);
  active_ticket_.assign(static_cast<size_t>(n), 0);
  in_queue_.assign(static_cast<size_t>(n), 0);
  open_ = decltype(open_)();
  ticket_counter_ = 1;
  km_ = 0.0;

  const auto s_rc = map.worldToCell(start_xy);
  const auto g_rc = map.worldToCell(goal_xy);
  start_id_ = flat(clampVal(s_rc.row, 0, h_ - 1), clampVal(s_rc.col, 0, w_ - 1));
  last_key_start_id_ = start_id_;
  goal_id_ = flat(clampVal(g_rc.row, 0, h_ - 1), clampVal(g_rc.col, 0, w_ - 1));

  rhs_[static_cast<size_t>(goal_id_)] = 0.0;
  const uint32_t tk = ++ticket_counter_;
  active_ticket_[static_cast<size_t>(goal_id_)] = tk;
  in_queue_[static_cast<size_t>(goal_id_)] = 1;
  open_.push(QueueEntry{calculateKey(goal_id_), goal_id_, tk});
  initialized_ = true;
}

double DStarLitePlanner::heuristic(int id_a, int id_b) const noexcept {
  const int ra = id_a / w_, ca = id_a % w_;
  const int rb = id_b / w_, cb = id_b % w_;
  const int dx = std::abs(ca - cb);
  const int dy = std::abs(ra - rb);
  return res_ * (static_cast<double>(std::max(dx, dy)) +
                 0.4142135623730951 * static_cast<double>(std::min(dx, dy)));
}

DStarLitePlanner::Key DStarLitePlanner::calculateKey(int id) const noexcept {
  const double m = std::min(g_[static_cast<size_t>(id)], rhs_[static_cast<size_t>(id)]);
  return Key{m + heuristic(start_id_, id) + km_, m};
}

double DStarLitePlanner::edgeCost(int u, int v) const noexcept {
  if (blocked_[static_cast<size_t>(u)] || blocked_[static_cast<size_t>(v)]) return kInf;
  const int ru = u / w_, cu = u % w_;
  const int rv = v / w_, cv = v % w_;
  const int dr = rv - ru, dc = cv - cu;
  if (dr != 0 && dc != 0) {
    if (blocked_[static_cast<size_t>(flat(ru + dr, cu))] ||
        blocked_[static_cast<size_t>(flat(ru, cu + dc))]) {
      return kInf;
    }
    return 1.4142135623730951 * res_;
  }
  return res_;
}

void DStarLitePlanner::updateVertex(int u) {
  const size_t idx = static_cast<size_t>(u);
  if (u != goal_id_) {
    double best = kInf;
    const int r = u / w_, c = u % w_;
    if (!blocked_[idx]) {
      for (int k = 0; k < 8; ++k) {
        const int nr = r + kDr[k], nc = c + kDc[k];
        if (nr < 0 || nr >= h_ || nc < 0 || nc >= w_) continue;
        const int succ = flat(nr, nc);
        const double c_uv = edgeCost(u, succ);
        if (c_uv < kInf * 0.5) {
          best = std::min(best, c_uv + g_[static_cast<size_t>(succ)]);
        }
      }
    }
    rhs_[idx] = std::min(kInf, best);
  }

  if (std::abs(g_[idx] - rhs_[idx]) > 1e-9) {
    const uint32_t tk = ++ticket_counter_;
    active_ticket_[idx] = tk;
    in_queue_[idx] = 1;
    open_.push(QueueEntry{calculateKey(u), u, tk});
  } else {
    in_queue_[idx] = 0;
    active_ticket_[idx] = 0;
  }
}

int DStarLitePlanner::computeShortestPath(int max_steps) {
  int steps = 0;
  while (!open_.empty() && steps < max_steps) {
    const QueueEntry top = open_.top();
    const size_t tidx = static_cast<size_t>(top.id);
    if (!in_queue_[tidx] || active_ticket_[tidx] != top.ticket) {
      open_.pop();
      continue;
    }

    const Key k_start = calculateKey(start_id_);
    const double g_s = g_[static_cast<size_t>(start_id_)];
    const double rhs_s = rhs_[static_cast<size_t>(start_id_)];
    if (!(top.key < k_start) && std::abs(rhs_s - g_s) <= 1e-9) {
      break;
    }

    open_.pop();
    ++steps;
    const Key k_new = calculateKey(top.id);
    if (top.key < k_new) {
      const uint32_t tk = ++ticket_counter_;
      active_ticket_[tidx] = tk;
      open_.push(QueueEntry{k_new, top.id, tk});
    } else if (g_[tidx] > rhs_[tidx]) {
      g_[tidx] = rhs_[tidx];
      in_queue_[tidx] = 0;
      const int r = top.id / w_, c = top.id % w_;
      for (int k = 0; k < 8; ++k) {
        const int nr = r + kDr[k], nc = c + kDc[k];
        if (nr >= 0 && nr < h_ && nc >= 0 && nc < w_) {
          updateVertex(flat(nr, nc));
        }
      }
    } else {
      g_[tidx] = kInf;
      in_queue_[tidx] = 0;
      updateVertex(top.id);
      const int r = top.id / w_, c = top.id % w_;
      for (int k = 0; k < 8; ++k) {
        const int nr = r + kDr[k], nc = c + kDc[k];
        if (nr >= 0 && nr < h_ && nc >= 0 && nc < w_) {
          updateVertex(flat(nr, nc));
        }
      }
    }
  }
  return steps;
}

std::vector<Eigen::Vector2d> DStarLitePlanner::extractPath() const {
  std::vector<Eigen::Vector2d> pts;
  if (!initialized_ || g_[static_cast<size_t>(start_id_)] >= kInf * 0.5) return pts;

  int cur = start_id_;
  const int max_len = w_ * h_;
  for (int step = 0; step < max_len; ++step) {
    const int r = cur / w_, c = cur % w_;
    pts.emplace_back(origin_.x() + (c + 0.5) * res_, origin_.y() + (r + 0.5) * res_);
    if (cur == goal_id_) return pts;

    int best_next = -1;
    double best_val = kInf;
    for (int k = 0; k < 8; ++k) {
      const int nr = r + kDr[k], nc = c + kDc[k];
      if (nr < 0 || nr >= h_ || nc < 0 || nc >= w_) continue;
      const int nxt = flat(nr, nc);
      const double val = edgeCost(cur, nxt) + g_[static_cast<size_t>(nxt)];
      if (val < best_val) {
        best_val = val;
        best_next = nxt;
      }
    }
    if (best_next < 0 || best_val >= kInf * 0.5) {
      pts.clear();
      return pts;
    }
    cur = best_next;
  }
  pts.clear();
  return pts;
}

DStarLiteResult DStarLitePlanner::computeInitialPath() {
  const auto t0 = std::chrono::steady_clock::now();
  DStarLiteResult res;
  if (!initialized_) return res;
  res.updated_vertices = computeShortestPath();
  res.path = extractPath();
  res.success = !res.path.empty();
  res.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return res;
}

DStarLiteResult DStarLitePlanner::updateObstaclesAndReplan(
    const Eigen::Vector2d& current_start_xy,
    const std::vector<Eigen::Vector2d>& newly_blocked_pts) {
  const auto t0 = std::chrono::steady_clock::now();
  DStarLiteResult res;
  if (!initialized_) return res;

  const int sc = clampVal(static_cast<int>(std::floor((current_start_xy.x() - origin_.x()) / res_)),
                          0, w_ - 1);
  const int sr = clampVal(static_cast<int>(std::floor((current_start_xy.y() - origin_.y()) / res_)),
                          0, h_ - 1);
  start_id_ = flat(sr, sc);
  km_ += heuristic(last_key_start_id_, start_id_);
  last_key_start_id_ = start_id_;

  std::vector<int> changed;
  for (const auto& p : newly_blocked_pts) {
    const int cc = static_cast<int>(std::floor((p.x() - origin_.x()) / res_));
    const int rr = static_cast<int>(std::floor((p.y() - origin_.y()) / res_));
    if (rr < 0 || rr >= h_ || cc < 0 || cc >= w_) continue;
    const int id = flat(rr, cc);
    if (id == start_id_ || id == goal_id_) continue;
    if (!blocked_[static_cast<size_t>(id)]) {
      blocked_[static_cast<size_t>(id)] = 1;
      changed.push_back(id);
    }
  }

  for (int id : changed) {
    updateVertex(id);
    const int r = id / w_, c = id % w_;
    for (int k = 0; k < 8; ++k) {
      const int nr = r + kDr[k], nc = c + kDc[k];
      if (nr >= 0 && nr < h_ && nc >= 0 && nc < w_) {
        updateVertex(flat(nr, nc));
      }
    }
  }

  res.updated_vertices = computeShortestPath();
  res.path = extractPath();
  res.success = !res.path.empty();
  res.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return res;
}

DwaResult DwaLocalPlanner::plan(const GridMap& map,
                                const Pose2D& pose,
                                const Twist2D& current_vel,
                                const RobotFootprint& footprint,
                                const Eigen::Vector2d& local_carrot,
                                double control_dt,
                                const std::vector<Eigen::Vector2d>& dynamic_scan_points) const {
  const auto t0 = std::chrono::steady_clock::now();
  DwaResult best;

  const double win_dt = std::max(0.45, control_dt);
  const double v_lo = std::max(cfg_.min_speed, current_vel.v - cfg_.max_decel * win_dt);
  const double v_hi = std::min(cfg_.max_speed, current_vel.v + cfg_.max_accel * win_dt);
  const double w_lo = std::max(-cfg_.max_omega, current_vel.omega - cfg_.max_angular_accel * win_dt);
  const double w_hi = std::min(cfg_.max_omega, current_vel.omega + cfg_.max_angular_accel * win_dt);

  const int nv = std::max(2, cfg_.v_samples);
  const int nw = std::max(3, cfg_.omega_samples);
  const int steps = std::max(3, static_cast<int>(std::round(cfg_.sim_horizon_s / cfg_.sim_dt)));

  double best_score = -1e18;
  std::vector<Eigen::Vector2d> rollout;
  rollout.reserve(static_cast<size_t>(steps));

  for (int iv = 0; iv < nv; ++iv) {
    const double v = v_lo + (v_hi - v_lo) * (static_cast<double>(iv) / static_cast<double>(nv - 1));
    // Deterministic braking distance + reaction margin
    const double d_stop = (v * v) / (2.0 * std::max(0.2, cfg_.max_decel)) + v * cfg_.reaction_delay_s;

    for (int iw = 0; iw < nw; ++iw) {
      const double w = w_lo + (w_hi - w_lo) * (static_cast<double>(iw) / static_cast<double>(nw - 1));
      Pose2D sim = pose;
      rollout.clear();
      bool collision = false;
      double min_clr = 10.0;

      for (int k = 0; k < steps; ++k) {
        sim.x += v * std::cos(sim.yaw + 0.5 * w * cfg_.sim_dt) * cfg_.sim_dt;
        sim.y += v * std::sin(sim.yaw + 0.5 * w * cfg_.sim_dt) * cfg_.sim_dt;
        sim.yaw = wrapAngle(sim.yaw + w * cfg_.sim_dt);
        rollout.emplace_back(sim.x, sim.y);

        if (!map.isPoseCollisionFree(sim, footprint, cfg_.hard_margin_m)) {
          collision = true;
          break;
        }
        double step_clr = static_cast<double>(map.clearanceWorld(Eigen::Vector2d(sim.x, sim.y))) -
                          footprint.circumscribed_radius;

        // Also check dynamic scan points against robot circumference + margin
        for (const auto& sp : dynamic_scan_points) {
          const double d_obs =
              std::hypot(sp.x() - sim.x, sp.y() - sim.y) - footprint.circumscribed_radius;
          if (d_obs <= cfg_.hard_margin_m) {
            collision = true;
            break;
          }
          step_clr = std::min(step_clr, d_obs);
        }
        if (collision) break;
        min_clr = std::min(min_clr, step_clr);
      }

      if (collision || min_clr < d_stop) continue;

      const Eigen::Vector2d end_pt(sim.x, sim.y);
      const double dist_carrot = (end_pt - local_carrot).norm();
      const double goal_heading = std::atan2(local_carrot.y() - sim.y, local_carrot.x() - sim.x);
      const double heading_align = kPi - std::abs(wrapAngle(goal_heading - sim.yaw));
      const double clr_capped = std::min(1.0, std::max(0.0, min_clr));

      const double score = -cfg_.weight_path * dist_carrot +
                           cfg_.weight_heading * (heading_align / kPi) +
                           cfg_.weight_clearance * clr_capped +
                           cfg_.weight_speed * (v / std::max(0.1, cfg_.max_speed));

      if (score > best_score) {
        best_score = score;
        best.feasible = true;
        best.v = v;
        best.omega = w;
        best.min_clearance_m = min_clr;
        best.best_rollout = rollout;
      }
    }
  }

  best.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return best;
}

}  // namespace mower_core
