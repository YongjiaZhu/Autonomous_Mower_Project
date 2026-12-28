#include "mower_core/global_planners.hpp"

#include "mower_core/astar.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <unordered_map>

namespace mower_core {

namespace {

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

constexpr std::array<int, 8> kDr = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr std::array<int, 8> kDc = {0, 0, 1, -1, 1, -1, 1, -1};
constexpr std::array<double, 8> kStepCost = {1.0, 1.0, 1.0, 1.0,
                                             1.4142135623730951, 1.4142135623730951,
                                             1.4142135623730951, 1.4142135623730951};

inline double octileHeuristic(int r, int c, int gr, int gc, double res) noexcept {
  const double dx = std::abs(r - gr);
  const double dy = std::abs(c - gc);
  const double mn = std::min(dx, dy);
  const double mx = std::max(dx, dy);
  return (1.4142135623730951 * mn + (mx - mn)) * res;
}

inline double euclidHeuristic(int r, int c, int gr, int gc, double res) noexcept {
  return std::hypot(static_cast<double>(r - gr), static_cast<double>(c - gc)) * res;
}

double edgeClearanceFactor(const GridMap& map, int r, int c, const GridPlannerOptions& opts) noexcept {
  if (!opts.use_clearance_penalty) return 1.0;
  const double clr = static_cast<double>(map.clearanceAt(r, c));
  if (clr >= opts.preferred_clearance_m) return 1.0;
  const double ratio = clampVal((opts.preferred_clearance_m - clr) / opts.preferred_clearance_m, 0.0, 1.0);
  return 1.0 + opts.clearance_penalty_weight * ratio * ratio;
}

GlobalPlanOutput runGridSearch(const GridMap& map,
                               const Pose2D& start,
                               const Pose2D& goal,
                               bool use_heuristic,
                               const std::string& label,
                               const GridPlannerOptions& opts) {
  const auto t0 = Clock::now();
  GlobalPlanOutput out;
  out.planner_name = label;

  const GridIndex sc = map.worldToCell(Eigen::Vector2d(start.x, start.y));
  const GridIndex gc = map.worldToCell(Eigen::Vector2d(goal.x, goal.y));
  if (!map.inBounds(sc.row, sc.col) || !map.inBounds(gc.row, gc.col) ||
      map.isInflatedBlocked(sc.row, sc.col) || map.isInflatedBlocked(gc.row, gc.col)) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  const int w = map.width();
  const int h = map.height();
  const int n = w * h;
  const double res = map.resolution();
  const int start_id = sc.row * w + sc.col;
  const int goal_id = gc.row * w + gc.col;

  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);

  struct Node {
    double f;
    double g;
    int id;
    bool operator>(const Node& o) const noexcept { return f > o.f; }
  };
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  g[start_id] = 0.0;
  parent[start_id] = start_id;
  pq.push(Node{use_heuristic ? octileHeuristic(sc.row, sc.col, gc.row, gc.col, res) : 0.0, 0.0, start_id});

  bool found = false;
  while (!pq.empty()) {
    const Node cur = pq.top();
    pq.pop();
    if (closed[cur.id]) continue;
    closed[cur.id] = 1;
    ++out.expanded_nodes;
    if (cur.id == goal_id) {
      found = true;
      break;
    }

    const int r = cur.id / w;
    const int c = cur.id % w;
    for (int k = 0; k < 8; ++k) {
      const int nr = r + kDr[k];
      const int nc = c + kDc[k];
      if (!map.inBounds(nr, nc) || map.isInflatedBlocked(nr, nc)) continue;
      // Prevent corner cutting on diagonal moves
      if (k >= 4) {
        if (map.isInflatedBlocked(r + kDr[k], c) || map.isInflatedBlocked(r, c + kDc[k])) continue;
      }
      const int nid = nr * w + nc;
      if (closed[nid]) continue;

      const double move_c = kStepCost[k] * res * edgeClearanceFactor(map, nr, nc, opts);
      const double ng = cur.g + move_c;
      if (ng + 1e-12 < g[nid]) {
        g[nid] = ng;
        parent[nid] = cur.id;
        const double hval = use_heuristic ? octileHeuristic(nr, nc, gc.row, gc.col, res) : 0.0;
        pq.push(Node{ng + hval, ng, nid});
      }
    }
  }

  if (found) {
    std::vector<Eigen::Vector2d> pts;
    int cur = goal_id;
    while (cur != start_id) {
      pts.push_back(map.cellToWorld(cur / w, cur % w));
      cur = parent[cur];
    }
    pts.push_back(Eigen::Vector2d(start.x, start.y));
    std::reverse(pts.begin(), pts.end());
    pts.back() = Eigen::Vector2d(goal.x, goal.y);
    out.path = std::move(pts);
    out.success = true;
  }

  out.compute_ms = elapsedMs(t0);
  computePathQualityMetrics(map, out);
  return out;
}

std::vector<Eigen::Vector2d> shortcutSmooth(const GridMap& map,
                                            const std::vector<Eigen::Vector2d>& raw) {
  if (raw.size() <= 2) return raw;
  std::vector<Eigen::Vector2d> out;
  out.push_back(raw.front());
  size_t i = 0;
  while (i + 1 < raw.size()) {
    size_t best = i + 1;
    for (size_t j = raw.size() - 1; j > i + 1; --j) {
      if (map.isSegmentFree(raw[i], raw[j])) {
        best = j;
        break;
      }
    }
    out.push_back(raw[best]);
    i = best;
  }
  return out;
}

inline int sgn(int v) noexcept { return (v > 0) - (v < 0); }

bool isFreeCell(const GridMap& map, int r, int c) noexcept {
  return map.inBounds(r, c) && !map.isInflatedBlocked(r, c);
}

bool jpsCanStep(const GridMap& map, int r, int c, int dr, int dc) noexcept {
  const int nr = r + dr;
  const int nc = c + dc;
  if (!isFreeCell(map, nr, nc)) return false;
  if (dr != 0 && dc != 0) {
    if (!isFreeCell(map, r + dr, c) || !isFreeCell(map, r, c + dc)) return false;
  }
  return true;
}

// Exact forced-neighbor JPS jump matching corner-cut-free (strict orthogonal flanking) semantics
bool jpsJump(const GridMap& map,
             int r,
             int c,
             int dr,
             int dc,
             int gr,
             int gc,
             int& jr,
             int& jc) noexcept {
  while (jpsCanStep(map, r, c, dr, dc)) {
    r += dr;
    c += dc;
    if (r == gr && c == gc) {
      jr = r;
      jc = c;
      return true;
    }

    if (dr != 0 && dc != 0) {
      // Diagonal move: sub-jumps along horizontal/vertical axes detect forced turning points
      int tr = 0, tc = 0;
      if (jpsJump(map, r, c, dr, 0, gr, gc, tr, tc) ||
          jpsJump(map, r, c, 0, dc, gr, gc, tr, tc)) {
        jr = r;
        jc = c;
        return true;
      }
      // Also stop if a flanking cell just cleared orthogonally behind us
      if ((!isFreeCell(map, r - dr, c) && isFreeCell(map, r, c + dc)) ||
          (!isFreeCell(map, r, c - dc) && isFreeCell(map, r + dr, c))) {
        jr = r;
        jc = c;
        return true;
      }
    } else if (dr != 0) {
      // Vertical move: under no-corner-cutting rules, turning around a wall happens orthogonally
      // as soon as the wall cell beside (r - dr, c) opens up at (r, c +/- 1)!
      if ((!isFreeCell(map, r - dr, c + 1) && isFreeCell(map, r, c + 1)) ||
          (!isFreeCell(map, r - dr, c - 1) && isFreeCell(map, r, c - 1))) {
        jr = r;
        jc = c;
        return true;
      }
    } else {
      // Horizontal move: orthogonal turn opens once (r +/- 1, c - dc) passes into free (r +/- 1, c)
      if ((!isFreeCell(map, r + 1, c - dc) && isFreeCell(map, r + 1, c)) ||
          (!isFreeCell(map, r - 1, c - dc) && isFreeCell(map, r - 1, c))) {
        jr = r;
        jc = c;
        return true;
      }
    }
  }
  return false;
}

std::vector<std::pair<int, int>> jpsPrunedDirs(const GridMap& map, int r, int c, int pr, int pc) {
  std::vector<std::pair<int, int>> dirs;
  if (pr < 0) {
    for (int k = 0; k < 8; ++k) dirs.emplace_back(kDr[k], kDc[k]);
    return dirs;
  }
  const int dr = sgn(r - pr);
  const int dc = sgn(c - pc);
  if (dr != 0 && dc != 0) {
    dirs.emplace_back(dr, dc);
    dirs.emplace_back(dr, 0);
    dirs.emplace_back(0, dc);
  } else if (dr != 0) {
    dirs.emplace_back(dr, 0);
    if (!isFreeCell(map, r - dr, c + 1) && isFreeCell(map, r, c + 1)) {
      dirs.emplace_back(0, 1);
      dirs.emplace_back(dr, 1);
    }
    if (!isFreeCell(map, r - dr, c - 1) && isFreeCell(map, r, c - 1)) {
      dirs.emplace_back(0, -1);
      dirs.emplace_back(dr, -1);
    }
  } else {
    dirs.emplace_back(0, dc);
    if (!isFreeCell(map, r + 1, c - dc) && isFreeCell(map, r + 1, c)) {
      dirs.emplace_back(1, 0);
      dirs.emplace_back(1, dc);
    }
    if (!isFreeCell(map, r - 1, c - dc) && isFreeCell(map, r - 1, c)) {
      dirs.emplace_back(-1, 0);
      dirs.emplace_back(-1, dc);
    }
  }
  return dirs;
}

}  // namespace

void computePathQualityMetrics(const GridMap& map, GlobalPlanOutput& out) noexcept {
  out.length_m = 0.0;
  out.total_turn_deg = 0.0;
  out.max_kappa = 0.0;
  out.min_clearance_m = 0.0;

  if (!out.success || out.path.size() < 2) return;

  double min_clr = std::numeric_limits<double>::infinity();
  for (const auto& p : out.path) {
    min_clr = std::min(min_clr, static_cast<double>(map.clearanceWorld(p)));
  }
  out.min_clearance_m = std::isfinite(min_clr) ? min_clr : 0.0;

  for (size_t i = 1; i < out.path.size(); ++i) {
    out.length_m += (out.path[i] - out.path[i - 1]).norm();
  }

  for (size_t i = 1; i + 1 < out.path.size(); ++i) {
    const Eigen::Vector2d u = out.path[i] - out.path[i - 1];
    const Eigen::Vector2d v = out.path[i + 1] - out.path[i];
    const double n1 = u.norm();
    const double n2 = v.norm();
    if (n1 < 1e-6 || n2 < 1e-6) continue;
    const double cs = clampVal(u.dot(v) / (n1 * n2), -1.0, 1.0);
    const double ang = std::acos(cs);
    out.total_turn_deg += ang * (180.0 / kPi);

    const double d3 = (out.path[i + 1] - out.path[i - 1]).norm();
    if (d3 > 1e-6) {
      const double cross2 = std::abs(u.x() * v.y() - u.y() * v.x());
      const double kap = (2.0 * cross2) / (n1 * n2 * d3);
      out.max_kappa = std::max(out.max_kappa, kap);
    }
  }

  if (out.poses.empty()) {
    out.poses.resize(out.path.size());
    for (size_t i = 0; i < out.path.size(); ++i) {
      double yaw = 0.0;
      if (i + 1 < out.path.size()) {
        const Eigen::Vector2d d = out.path[i + 1] - out.path[i];
        yaw = std::atan2(d.y(), d.x());
      } else {
        const Eigen::Vector2d d = out.path[i] - out.path[i - 1];
        yaw = std::atan2(d.y(), d.x());
      }
      out.poses[i] = Pose2D{out.path[i].x(), out.path[i].y(), yaw};
    }
  }
}

GlobalPlanOutput DijkstraPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  return runGridSearch(map, start, goal, false, name(), opts_);
}

GlobalPlanOutput ClassicAStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  return runGridSearch(map, start, goal, true, name(), opts_);
}

GlobalPlanOutput ThetaStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  const auto t0 = Clock::now();
  GlobalPlanOutput out;
  out.planner_name = name();

  const GridIndex sc = map.worldToCell(Eigen::Vector2d(start.x, start.y));
  const GridIndex gc = map.worldToCell(Eigen::Vector2d(goal.x, goal.y));
  if (!isFreeCell(map, sc.row, sc.col) || !isFreeCell(map, gc.row, gc.col)) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  const int w = map.width();
  const int h = map.height();
  const int n = w * h;
  const double res = map.resolution();
  const int start_id = sc.row * w + sc.col;
  const int goal_id = gc.row * w + gc.col;

  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);

  struct Node {
    double f;
    double g;
    int id;
    bool operator>(const Node& o) const noexcept { return f > o.f; }
  };
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  g[start_id] = 0.0;
  parent[start_id] = start_id;
  pq.push(Node{euclidHeuristic(sc.row, sc.col, gc.row, gc.col, res), 0.0, start_id});

  bool found = false;
  while (!pq.empty()) {
    const Node cur = pq.top();
    pq.pop();
    if (closed[cur.id]) continue;
    closed[cur.id] = 1;
    ++out.expanded_nodes;
    if (cur.id == goal_id) {
      found = true;
      break;
    }

    const int r = cur.id / w;
    const int c = cur.id % w;
    const int pid = parent[cur.id];
    const Eigen::Vector2d p_xy = map.cellToWorld(pid / w, pid % w);

    for (int k = 0; k < 8; ++k) {
      const int nr = r + kDr[k];
      const int nc = c + kDc[k];
      if (!isFreeCell(map, nr, nc)) continue;
      if (k >= 4 && (!isFreeCell(map, r + kDr[k], c) || !isFreeCell(map, r, c + kDc[k]))) continue;
      const int nid = nr * w + nc;
      if (closed[nid]) continue;

      const Eigen::Vector2d n_xy = map.cellToWorld(nr, nc);
      double ng = 0.0;
      int new_par = cur.id;

      // Any-angle line-of-sight relaxation from parent[cur] -> nbr
      if (pid != cur.id && map.isSegmentFree(p_xy, n_xy)) {
        ng = g[pid] + (n_xy - p_xy).norm();
        new_par = pid;
      } else {
        ng = cur.g + kStepCost[k] * res;
        new_par = cur.id;
      }

      if (ng + 1e-12 < g[nid]) {
        g[nid] = ng;
        parent[nid] = new_par;
        pq.push(Node{ng + euclidHeuristic(nr, nc, gc.row, gc.col, res), ng, nid});
      }
    }
  }

  if (found) {
    std::vector<Eigen::Vector2d> pts;
    int cur = goal_id;
    while (cur != start_id) {
      pts.push_back(map.cellToWorld(cur / w, cur % w));
      cur = parent[cur];
    }
    pts.push_back(Eigen::Vector2d(start.x, start.y));
    std::reverse(pts.begin(), pts.end());
    pts.back() = Eigen::Vector2d(goal.x, goal.y);
    out.path = std::move(pts);
    out.success = true;
  }

  out.compute_ms = elapsedMs(t0);
  computePathQualityMetrics(map, out);
  return out;
}

GlobalPlanOutput JpsPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  const auto t0 = Clock::now();
  GlobalPlanOutput out;
  out.planner_name = name();

  const GridIndex sc = map.worldToCell(Eigen::Vector2d(start.x, start.y));
  const GridIndex gc = map.worldToCell(Eigen::Vector2d(goal.x, goal.y));
  if (!isFreeCell(map, sc.row, sc.col) || !isFreeCell(map, gc.row, gc.col)) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  const int w = map.width();
  const int h = map.height();
  const int n = w * h;
  const double res = map.resolution();
  const int start_id = sc.row * w + sc.col;
  const int goal_id = gc.row * w + gc.col;

  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);

  struct Node {
    double f;
    double g;
    int id;
    bool operator>(const Node& o) const noexcept { return f > o.f; }
  };
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  g[start_id] = 0.0;
  parent[start_id] = start_id;
  pq.push(Node{octileHeuristic(sc.row, sc.col, gc.row, gc.col, res), 0.0, start_id});

  bool found = false;
  while (!pq.empty()) {
    const Node cur = pq.top();
    pq.pop();
    if (closed[cur.id]) continue;
    closed[cur.id] = 1;
    ++out.expanded_nodes;
    if (cur.id == goal_id) {
      found = true;
      break;
    }

    const int r = cur.id / w;
    const int c = cur.id % w;
    const int pr = (parent[cur.id] == cur.id) ? -1 : (parent[cur.id] / w);
    const int pc = (parent[cur.id] == cur.id) ? -1 : (parent[cur.id] % w);

    const auto dirs = jpsPrunedDirs(map, r, c, pr, pc);
    for (const auto& [dr, dc] : dirs) {
      int jr = 0, jc = 0;
      if (!jpsJump(map, r, c, dr, dc, gc.row, gc.col, jr, jc)) continue;
      const int nid = jr * w + jc;
      if (closed[nid]) continue;

      const double jump_dist = octileHeuristic(r, c, jr, jc, res);
      const double ng = cur.g + jump_dist;
      if (ng + 1e-12 < g[nid]) {
        g[nid] = ng;
        parent[nid] = cur.id;
        pq.push(Node{ng + octileHeuristic(jr, jc, gc.row, gc.col, res), ng, nid});
      }
    }
  }

  if (found) {
    std::vector<Eigen::Vector2d> pts;
    int cur = goal_id;
    while (cur != start_id) {
      pts.push_back(map.cellToWorld(cur / w, cur % w));
      cur = parent[cur];
    }
    pts.push_back(Eigen::Vector2d(start.x, start.y));
    std::reverse(pts.begin(), pts.end());
    pts.back() = Eigen::Vector2d(goal.x, goal.y);
    out.path = std::move(pts);
    out.success = true;
  }

  out.compute_ms = elapsedMs(t0);
  computePathQualityMetrics(map, out);
  return out;
}

GlobalPlanOutput RrtStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  const auto t0 = Clock::now();
  GlobalPlanOutput out;
  out.planner_name = name();

  const Eigen::Vector2d s_xy(start.x, start.y);
  const Eigen::Vector2d g_xy(goal.x, goal.y);
  if (!map.isInflatedFreeWorld(s_xy) || !map.isInflatedFreeWorld(g_xy)) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  struct RrtNode {
    Eigen::Vector2d xy;
    int parent{-1};
    double cost{0.0};
  };
  std::vector<RrtNode> tree;
  tree.reserve(static_cast<size_t>(cfg_.max_iterations) + 2);
  tree.push_back(RrtNode{s_xy, -1, 0.0});

  const double xmin = map.origin().x();
  const double ymin = map.origin().y();
  const double xmax = xmin + map.width() * map.resolution();
  const double ymax = ymin + map.height() * map.resolution();

  std::mt19937 rng(cfg_.seed);
  std::uniform_real_distribution<double> ux(xmin, xmax);
  std::uniform_real_distribution<double> uy(ymin, ymax);
  std::uniform_real_distribution<double> u01(0.0, 1.0);

  int best_goal_idx = -1;
  double best_goal_cost = std::numeric_limits<double>::infinity();

  for (int it = 0; it < cfg_.max_iterations; ++it) {
    const Eigen::Vector2d sample = (u01(rng) < cfg_.goal_bias) ? g_xy : Eigen::Vector2d(ux(rng), uy(rng));

    int nearest = 0;
    double nearest_d = (tree[0].xy - sample).norm();
    for (size_t i = 1; i < tree.size(); ++i) {
      const double d = (tree[i].xy - sample).norm();
      if (d < nearest_d) {
        nearest_d = d;
        nearest = static_cast<int>(i);
      }
    }

    Eigen::Vector2d new_xy = sample;
    if (nearest_d > cfg_.step_size_m) {
      new_xy = tree[nearest].xy + (sample - tree[nearest].xy) * (cfg_.step_size_m / nearest_d);
    }
    if (!map.isInflatedFreeWorld(new_xy) || !map.isSegmentFree(tree[nearest].xy, new_xy)) {
      continue;
    }

    // Choose lowest-cost parent within rewire radius
    int best_par = nearest;
    double best_cost = tree[nearest].cost + (new_xy - tree[nearest].xy).norm();
    std::vector<int> neighbors;
    for (size_t i = 0; i < tree.size(); ++i) {
      const double d = (tree[i].xy - new_xy).norm();
      if (d <= cfg_.rewire_radius_m) {
        neighbors.push_back(static_cast<int>(i));
        if (tree[i].cost + d < best_cost && map.isSegmentFree(tree[i].xy, new_xy)) {
          best_cost = tree[i].cost + d;
          best_par = static_cast<int>(i);
        }
      }
    }

    const int new_idx = static_cast<int>(tree.size());
    tree.push_back(RrtNode{new_xy, best_par, best_cost});
    ++out.expanded_nodes;

    // Rewire nearby nodes through new_idx if shorter
    for (int nb : neighbors) {
      const double d = (tree[nb].xy - new_xy).norm();
      if (best_cost + d + 1e-6 < tree[nb].cost && map.isSegmentFree(new_xy, tree[nb].xy)) {
        tree[nb].parent = new_idx;
        tree[nb].cost = best_cost + d;
      }
    }

    const double dg = (new_xy - g_xy).norm();
    if (dg <= cfg_.goal_tolerance_m && map.isSegmentFree(new_xy, g_xy)) {
      if (best_cost + dg < best_goal_cost) {
        best_goal_cost = best_cost + dg;
        best_goal_idx = new_idx;
      }
    }
  }

  if (best_goal_idx >= 0) {
    std::vector<Eigen::Vector2d> pts;
    pts.push_back(g_xy);
    int cur = best_goal_idx;
    while (cur >= 0) {
      pts.push_back(tree[cur].xy);
      cur = tree[cur].parent;
    }
    std::reverse(pts.begin(), pts.end());
    out.path = cfg_.shortcut_postprocess ? shortcutSmooth(map, pts) : pts;
    out.success = true;
  }

  out.compute_ms = elapsedMs(t0);
  computePathQualityMetrics(map, out);
  return out;
}

GlobalPlanOutput HybridAStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) {
  const auto t0 = Clock::now();
  GlobalPlanOutput out;
  out.planner_name = name();

  if (!map.isPoseCollisionFree(start, cfg_.footprint, cfg_.footprint_margin_m) ||
      !map.isPoseCollisionFree(goal, cfg_.footprint, cfg_.footprint_margin_m)) {
    out.compute_ms = elapsedMs(t0);
    return out;
  }

  // Precompute 2D obstacle-aware holonomic heuristic from goal via lightweight reverse Dijkstra
  const int w = map.width();
  const int h = map.height();
  const double res = map.resolution();
  const GridIndex gc = map.worldToCell(Eigen::Vector2d(goal.x, goal.y));
  std::vector<double> h2d(static_cast<size_t>(w * h), std::numeric_limits<double>::infinity());
  if (map.inBounds(gc.row, gc.col)) {
    struct HNode {
      double d;
      int id;
      bool operator>(const HNode& o) const noexcept { return d > o.d; }
    };
    std::priority_queue<HNode, std::vector<HNode>, std::greater<HNode>> hpq;
    const int gid = gc.row * w + gc.col;
    h2d[gid] = 0.0;
    hpq.push(HNode{0.0, gid});
    while (!hpq.empty()) {
      const HNode c = hpq.top();
      hpq.pop();
      if (c.d > h2d[c.id] + 1e-9) continue;
      const int r = c.id / w;
      const int col = c.id % w;
      for (int k = 0; k < 8; ++k) {
        const int nr = r + kDr[k];
        const int nc = col + kDc[k];
        if (!isFreeCell(map, nr, nc)) continue;
        const int nid = nr * w + nc;
        const double nd = c.d + kStepCost[k] * res;
        if (nd + 1e-9 < h2d[nid]) {
          h2d[nid] = nd;
          hpq.push(HNode{nd, nid});
        }
      }
    }
  }

  auto heuristic = [&](const Pose2D& p) -> double {
    const double d_euclid = std::hypot(p.x - goal.x, p.y - goal.y);
    const GridIndex rc = map.worldToCell(Eigen::Vector2d(p.x, p.y));
    double d_grid = d_euclid;
    if (map.inBounds(rc.row, rc.col)) {
      const double gv = h2d[rc.row * w + rc.col];
      if (std::isfinite(gv)) d_grid = std::max(d_euclid, gv);
    }
    const double yaw_pen = 0.15 * std::abs(wrapAngle(p.yaw - goal.yaw));
    return d_grid + yaw_pen;
  };

  auto stateKey = [&](const Pose2D& p) -> int64_t {
    const int bx = static_cast<int>(std::floor((p.x - map.origin().x()) / cfg_.xy_bin_m));
    const int by = static_cast<int>(std::floor((p.y - map.origin().y()) / cfg_.xy_bin_m));
    double ynorm = wrapAngle(p.yaw) + kPi;
    int bt = static_cast<int>(std::floor(ynorm / (2.0 * kPi) * cfg_.heading_bins)) % cfg_.heading_bins;
    if (bt < 0) bt += cfg_.heading_bins;
    return (static_cast<int64_t>(bx + 10000) << 28) |
           (static_cast<int64_t>(by + 10000) << 10) |
           static_cast<int64_t>(bt);
  };

  struct Primitive {
    double dir;    // +1 forward, -1 reverse
    double kappa;  // -1/R, 0, +1/R
  };
  const double kmax = 1.0 / std::max(0.25, cfg_.min_turning_radius_m);
  std::vector<Primitive> prims = {
      {1.0, -kmax}, {1.0, 0.0}, {1.0, kmax},
  };
  if (cfg_.allow_reverse) {
    prims.push_back({-1.0, -kmax});
    prims.push_back({-1.0, 0.0});
    prims.push_back({-1.0, kmax});
  }

  struct State {
    Pose2D pose;
    double g{0.0};
    int parent{-1};
    double dir{1.0};
    double kappa{0.0};
  };
  std::vector<State> pool;
  pool.reserve(static_cast<size_t>(cfg_.max_expansions));
  pool.push_back(State{start, 0.0, -1, 1.0, 0.0});

  struct QItem {
    double f;
    double g;
    int idx;
    bool operator>(const QItem& o) const noexcept { return f > o.f; }
  };
  std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
  std::unordered_map<int64_t, double> best_g;
  best_g.reserve(16384);
  best_g[stateKey(start)] = 0.0;
  pq.push(QItem{heuristic(start), 0.0, 0});

  int found_idx = -1;
  while (!pq.empty() && out.expanded_nodes < cfg_.max_expansions) {
    const QItem cur = pq.top();
    pq.pop();
    const State st = pool[cur.idx];
    const int64_t ck = stateKey(st.pose);
    auto it = best_g.find(ck);
    if (it != best_g.end() && cur.g > it->second + 1e-6) continue;
    ++out.expanded_nodes;

    const double dg = std::hypot(st.pose.x - goal.x, st.pose.y - goal.y);
    const double dyaw = std::abs(wrapAngle(st.pose.yaw - goal.yaw));
    if (dg <= cfg_.goal_pos_tol_m && dyaw <= cfg_.goal_yaw_tol_rad) {
      found_idx = cur.idx;
      break;
    }

    for (const auto& pr : prims) {
      const double ds = cfg_.step_length_m;
      const double dtheta = pr.dir * pr.kappa * ds;
      const double mid_yaw = st.pose.yaw + 0.5 * dtheta;
      Pose2D np{
          st.pose.x + pr.dir * ds * std::cos(mid_yaw),
          st.pose.y + pr.dir * ds * std::sin(mid_yaw),
          wrapAngle(st.pose.yaw + dtheta),
      };
      // Midpoint & endpoint rectangular footprint check
      Pose2D midp{
          st.pose.x + 0.5 * pr.dir * ds * std::cos(st.pose.yaw + 0.25 * dtheta),
          st.pose.y + 0.5 * pr.dir * ds * std::sin(st.pose.yaw + 0.25 * dtheta),
          wrapAngle(mid_yaw),
      };
      if (!map.isPoseCollisionFree(midp, cfg_.footprint, cfg_.footprint_margin_m) ||
          !map.isPoseCollisionFree(np, cfg_.footprint, cfg_.footprint_margin_m)) {
        continue;
      }

      double step_cost = ds * (pr.dir < 0.0 ? cfg_.reverse_penalty : 1.0);
      if (cur.idx > 0 && pr.dir != st.dir) step_cost += cfg_.gear_switch_penalty;
      step_cost += cfg_.steer_change_penalty * std::abs(pr.kappa - st.kappa);
      // Mild preference for extra ESDF clearance
      const double clr = static_cast<double>(map.clearanceWorld(Eigen::Vector2d(np.x, np.y)));
      if (clr < 0.70) step_cost += 0.25 * (0.70 - clr);

      const double ng = st.g + step_cost;
      const int64_t nk = stateKey(np);
      auto nit = best_g.find(nk);
      if (nit == best_g.end() || ng + 1e-6 < nit->second) {
        best_g[nk] = ng;
        const int nidx = static_cast<int>(pool.size());
        pool.push_back(State{np, ng, cur.idx, pr.dir, pr.kappa});
        pq.push(QItem{ng + heuristic(np), ng, nidx});
      }
    }
  }

  if (found_idx >= 0) {
    std::vector<Pose2D> poses;
    std::vector<Eigen::Vector2d> pts;
    std::vector<double> dirs;
    int cur = found_idx;
    while (cur >= 0) {
      poses.push_back(pool[cur].pose);
      pts.emplace_back(pool[cur].pose.x, pool[cur].pose.y);
      dirs.push_back(pool[cur].dir);
      cur = pool[cur].parent;
    }
    std::reverse(poses.begin(), poses.end());
    std::reverse(pts.begin(), pts.end());
    std::reverse(dirs.begin(), dirs.end());

    int rev = 0;
    for (size_t i = 2; i < dirs.size(); ++i) {
      if (dirs[i] != dirs[i - 1]) ++rev;
    }
    out.gear_reversals = rev;
    out.poses = std::move(poses);
    out.path = std::move(pts);
    out.success = true;
  }

  out.compute_ms = elapsedMs(t0);
  computePathQualityMetrics(map, out);
  return out;
}

}  // namespace mower_core
