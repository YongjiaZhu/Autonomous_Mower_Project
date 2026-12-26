#include "mower_core/astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace mower_core {

AStarPlanner::AStarPlanner(AStarConfig cfg) : cfg_(cfg) {}

double AStarPlanner::polylineLength(const std::vector<Eigen::Vector2d>& pts) noexcept {
  double total = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    total += (pts[i] - pts[i - 1]).norm();
  }
  return total;
}

std::vector<Eigen::Vector2d> AStarPlanner::resamplePolyline(
    const std::vector<Eigen::Vector2d>& pts, double step_m) {
  if (pts.size() < 2 || step_m <= 1e-4) return pts;
  std::vector<Eigen::Vector2d> out;
  out.reserve(static_cast<size_t>(polylineLength(pts) / step_m) + 4);
  out.push_back(pts.front());
  double carry = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    Eigen::Vector2d p0 = pts[i - 1];
    const Eigen::Vector2d p1 = pts[i];
    double seg = (p1 - p0).norm();
    if (seg < 1e-9) continue;
    const Eigen::Vector2d dir = (p1 - p0) / seg;
    double pos = step_m - carry;
    while (pos <= seg) {
      out.push_back(p0 + pos * dir);
      pos += step_m;
    }
    carry = seg - (pos - step_m);
  }
  if ((out.back() - pts.back()).norm() > 1e-4) {
    out.push_back(pts.back());
  }
  return out;
}

PlanResult AStarPlanner::plan(const GridMap& map,
                              const Eigen::Vector2d& start_xy,
                              const Eigen::Vector2d& goal_xy) {
  const auto t0 = std::chrono::steady_clock::now();
  PlanResult res;

  const int w = map.width();
  const int h = map.height();
  const int total = w * h;
  if (total <= 0) return res;

  const GridIndex s_rc = map.worldToCell(start_xy);
  const GridIndex g_rc = map.worldToCell(goal_xy);
  if (map.isInflatedBlocked(s_rc.row, s_rc.col) ||
      map.isInflatedBlocked(g_rc.row, g_rc.col)) {
    res.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return res;
  }

  if (static_cast<int>(g_score_.size()) != total) {
    g_score_.assign(static_cast<size_t>(total), std::numeric_limits<double>::infinity());
    parent_.assign(static_cast<size_t>(total), -1);
    visited_gen_.assign(static_cast<size_t>(total), 0);
    current_gen_ = 1;
  } else {
    ++current_gen_;
    if (current_gen_ == 0) {
      std::fill(visited_gen_.begin(), visited_gen_.end(), 0);
      current_gen_ = 1;
    }
  }

  auto flat = [w](int r, int c) { return r * w + c; };
  auto octile = [&](int r, int c) {
    const int dx = std::abs(c - g_rc.col);
    const int dy = std::abs(r - g_rc.row);
    constexpr double kDiagDiff = 1.4142135623730951 - 1.0;
    return map.resolution() *
           (static_cast<double>(std::max(dx, dy)) + kDiagDiff * static_cast<double>(std::min(dx, dy)));
  };

  struct OpenNode {
    double f;
    double g;
    int id;
    bool operator>(const OpenNode& o) const noexcept { return f > o.f; }
  };
  std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;

  const int start_id = flat(s_rc.row, s_rc.col);
  const int goal_id = flat(g_rc.row, g_rc.col);

  visited_gen_[static_cast<size_t>(start_id)] = current_gen_;
  g_score_[static_cast<size_t>(start_id)] = 0.0;
  parent_[static_cast<size_t>(start_id)] = -1;
  open.push(OpenNode{cfg_.heuristic_weight * octile(s_rc.row, s_rc.col), 0.0, start_id});

  constexpr int kDr[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  constexpr int kDc[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  constexpr double kStep[8] = {1.0, 1.0, 1.0, 1.0,
                               1.4142135623730951, 1.4142135623730951,
                               1.4142135623730951, 1.4142135623730951};

  bool found = false;
  while (!open.empty()) {
    const OpenNode cur = open.top();
    open.pop();

    if (cur.g > g_score_[static_cast<size_t>(cur.id)] + 1e-12) continue;
    ++res.expanded_nodes;

    if (cur.id == goal_id) {
      found = true;
      break;
    }

    const int r = cur.id / w;
    const int c = cur.id % w;
    for (int k = 0; k < 8; ++k) {
      const int nr = r + kDr[k];
      const int nc = c + kDc[k];
      if (map.isInflatedBlocked(nr, nc)) continue;
      // Strict corner-cut prevention on diagonal moves
      if (k >= 4) {
        if (map.isInflatedBlocked(r + kDr[k], c) || map.isInflatedBlocked(r, c + kDc[k])) {
          continue;
        }
      }

      const int nid = flat(nr, nc);
      const double clr = static_cast<double>(map.clearanceAt(nr, nc));
      double penalty = 1.0;
      if (clr < cfg_.preferred_clearance_m) {
        const double deficit = cfg_.preferred_clearance_m - clr;
        penalty += cfg_.clearance_penalty_weight * deficit * deficit;
      }
      const double ng = cur.g + kStep[k] * map.resolution() * penalty;

      const bool unseen = visited_gen_[static_cast<size_t>(nid)] != current_gen_;
      if (unseen || ng < g_score_[static_cast<size_t>(nid)]) {
        visited_gen_[static_cast<size_t>(nid)] = current_gen_;
        g_score_[static_cast<size_t>(nid)] = ng;
        parent_[static_cast<size_t>(nid)] = cur.id;
        open.push(OpenNode{ng + cfg_.heuristic_weight * octile(nr, nc), ng, nid});
      }
    }
  }

  if (!found) {
    res.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return res;
  }

  std::vector<Eigen::Vector2d> raw_pts;
  for (int p = goal_id; p != -1; p = parent_[static_cast<size_t>(p)]) {
    raw_pts.push_back(map.cellToWorld(p / w, p % w));
  }
  std::reverse(raw_pts.begin(), raw_pts.end());
  raw_pts.front() = start_xy;
  raw_pts.back() = goal_xy;

  if (cfg_.shortcut_smoothing && raw_pts.size() > 2) {
    std::vector<Eigen::Vector2d> smooth;
    smooth.push_back(raw_pts.front());
    size_t anchor = 0;
    while (anchor + 1 < raw_pts.size()) {
      size_t best = anchor + 1;
      // Bounded lookahead keeps clearances safe around corners
      const size_t limit = std::min(raw_pts.size() - 1, anchor + 35);
      for (size_t j = limit; j > anchor + 1; --j) {
        if ((raw_pts[j] - raw_pts[anchor]).norm() <= 2.2 &&
            map.isSegmentFree(raw_pts[anchor], raw_pts[j])) {
          best = j;
          break;
        }
      }
      smooth.push_back(raw_pts[best]);
      anchor = best;
    }
    raw_pts = std::move(smooth);
  }

  res.path = resamplePolyline(raw_pts, cfg_.resample_step_m);
  res.length_m = polylineLength(res.path);
  res.success = true;
  res.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return res;
}

}  // namespace mower_core
