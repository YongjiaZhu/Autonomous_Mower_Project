#include "mower_core/coverage.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>

namespace mower_core {

namespace {

std::vector<uint8_t> floodAccessibleLawn(const GridMap& map, const Eigen::Vector2d& seed) {
  const int w = map.width();
  const int h = map.height();
  std::vector<uint8_t> acc(static_cast<size_t>(w * h), 0);
  const auto s = map.worldToCell(seed);
  if (!map.inBounds(s.row, s.col) || map.isInflatedBlocked(s.row, s.col)) return acc;

  std::deque<GridIndex> q;
  q.push_back(s);
  std::vector<uint8_t> seen(static_cast<size_t>(w * h), 0);
  seen[static_cast<size_t>(s.row * w + s.col)] = 1;

  constexpr int kDr[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  constexpr int kDc[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  while (!q.empty()) {
    const auto cur = q.front();
    q.pop_front();
    const size_t idx = static_cast<size_t>(cur.row * w + cur.col);
    if (map.isLawn(cur.row, cur.col)) {
      acc[idx] = 1;
    }
    for (int k = 0; k < 8; ++k) {
      const int nr = cur.row + kDr[k];
      const int nc = cur.col + kDc[k];
      if (!map.inBounds(nr, nc) || map.isInflatedBlocked(nr, nc)) continue;
      if (k >= 4 && (map.isInflatedBlocked(cur.row + kDr[k], cur.col) ||
                     map.isInflatedBlocked(cur.row, cur.col + kDc[k]))) {
        continue;
      }
      const size_t nidx = static_cast<size_t>(nr * w + nc);
      if (!seen[nidx]) {
        seen[nidx] = 1;
        q.push_back(GridIndex{nr, nc});
      }
    }
  }
  return acc;
}

struct SwathSegment {
  int cell_id{0};
  int major_idx{0};
  Eigen::Vector2d p_a;
  Eigen::Vector2d p_b;
};

struct BcdCellBlock {
  int cell_id{0};
  std::vector<SwathSegment> swaths;
};

// Topological split/merge Boustrophedon Cellular Decomposition
std::vector<BcdCellBlock> runBcdAxis(const GridMap& map,
                                     const std::vector<uint8_t>& centers,
                                     bool horizontal,
                                     double stripe_spacing) {
  const int w = map.width();
  const int h = map.height();
  const int n_major = horizontal ? h : w;
  const int n_minor = horizontal ? w : h;

  struct ActiveRun {
    int cell_id;
    int lo;
    int hi;
  };
  struct RawCell {
    int id;
    std::map<int, std::pair<int, int>> major_to_span;
  };

  std::map<int, RawCell> cells;
  std::vector<ActiveRun> prev_runs;
  int next_cid = 1;

  for (int maj = 0; maj < n_major; ++maj) {
    std::vector<std::pair<int, int>> runs;
    int i = 0;
    while (i < n_minor) {
      const int r = horizontal ? maj : i;
      const int c = horizontal ? i : maj;
      if (!centers[static_cast<size_t>(r * w + c)]) {
        ++i;
        continue;
      }
      const int lo = i;
      while (i + 1 < n_minor) {
        const int nr = horizontal ? maj : (i + 1);
        const int nc = horizontal ? (i + 1) : maj;
        if (!centers[static_cast<size_t>(nr * w + nc)]) break;
        ++i;
      }
      if (i > lo) runs.emplace_back(lo, i);
      ++i;
    }

    std::vector<std::vector<int>> links(runs.size());
    std::vector<int> prev_deg(prev_runs.size(), 0);
    for (size_t ri = 0; ri < runs.size(); ++ri) {
      for (size_t pi = 0; pi < prev_runs.size(); ++pi) {
        if (runs[ri].first <= prev_runs[pi].hi && runs[ri].second >= prev_runs[pi].lo) {
          links[ri].push_back(static_cast<int>(pi));
          ++prev_deg[pi];
        }
      }
    }

    std::vector<ActiveRun> cur_runs;
    for (size_t ri = 0; ri < runs.size(); ++ri) {
      int cid = 0;
      if (links[ri].size() == 1 && prev_deg[static_cast<size_t>(links[ri][0])] == 1) {
        cid = prev_runs[static_cast<size_t>(links[ri][0])].cell_id;
      } else {
        cid = next_cid++;
        cells[cid] = RawCell{cid, {}};
      }
      cells[cid].major_to_span[maj] = runs[ri];
      cur_runs.push_back(ActiveRun{cid, runs[ri].first, runs[ri].second});
    }
    prev_runs = std::move(cur_runs);
  }

  const int step = std::max(1, static_cast<int>(std::round(stripe_spacing / map.resolution())));
  std::vector<BcdCellBlock> blocks;

  for (auto& kv : cells) {
    const auto& spans = kv.second.major_to_span;
    if (spans.empty()) continue;
    std::vector<int> majors;
    majors.reserve(spans.size());
    for (const auto& sp : spans) majors.push_back(sp.first);

    std::vector<int> chosen;
    for (int m = majors.front(); m <= majors.back(); m += step) {
      if (spans.count(m)) chosen.push_back(m);
    }
    if (chosen.empty() || chosen.back() != majors.back()) {
      chosen.push_back(majors.back());
    }

    BcdCellBlock blk;
    blk.cell_id = kv.first;
    for (int m : chosen) {
      const auto sp = spans.at(m);
      if (sp.second <= sp.first) continue;
      const Eigen::Vector2d pa =
          horizontal ? map.cellToWorld(m, sp.first) : map.cellToWorld(sp.first, m);
      const Eigen::Vector2d pb =
          horizontal ? map.cellToWorld(m, sp.second) : map.cellToWorld(sp.second, m);
      if ((pb - pa).norm() < map.resolution() * 0.9) continue;
      blk.swaths.push_back(SwathSegment{kv.first, m, pa, pb});
    }
    if (!blk.swaths.empty()) {
      blocks.push_back(std::move(blk));
    }
  }
  return blocks;
}

// Extract 1 outer boundary contour loop of accessible lawn cells (protects turf at headlands!)
std::vector<Eigen::Vector2d> buildPerimeterContour(const GridMap& map,
                                                   const std::vector<uint8_t>& centers,
                                                   const Eigen::Vector2d& start_xy) {
  const int w = map.width();
  const int h = map.height();
  std::vector<Eigen::Vector2d> boundary_pts;
  for (int r = 1; r + 1 < h; ++r) {
    for (int c = 1; c + 1 < w; ++c) {
      if (!centers[static_cast<size_t>(r * w + c)]) continue;
      bool is_edge = false;
      const int dr4[4] = {1, -1, 0, 0};
      const int dc4[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; ++k) {
        if (!centers[static_cast<size_t>((r + dr4[k]) * w + (c + dc4[k]))]) {
          is_edge = true;
          break;
        }
      }
      if (is_edge) boundary_pts.push_back(map.cellToWorld(r, c));
    }
  }
  if (boundary_pts.size() < 12) return {};

  // Subsample greedy nearest-neighbor perimeter walk around outer connected ring
  std::vector<uint8_t> used(boundary_pts.size(), 0);
  size_t cur = 0;
  double best_d = 1e18;
  for (size_t i = 0; i < boundary_pts.size(); ++i) {
    const double d = (boundary_pts[i] - start_xy).norm();
    if (d < best_d) {
      best_d = d;
      cur = i;
    }
  }

  std::vector<Eigen::Vector2d> ring;
  ring.push_back(boundary_pts[cur]);
  used[cur] = 1;
  const double max_step = map.resolution() * 3.2;

  size_t last_safe = cur;
  for (size_t step = 0; step < boundary_pts.size(); ++step) {
    size_t nxt = boundary_pts.size();
    double nd = 1e18;
    for (size_t i = 0; i < boundary_pts.size(); ++i) {
      if (used[i]) continue;
      const double d = (boundary_pts[i] - boundary_pts[cur]).norm();
      if (d <= max_step && d < nd) {
        nd = d;
        nxt = i;
      }
    }
    if (nxt == boundary_pts.size()) break;
    used[nxt] = 1;
    const auto& pt = boundary_pts[nxt];
    if (!map.isSegmentFree(ring.back(), pt)) {
      if (last_safe != cur && map.isSegmentFree(ring.back(), boundary_pts[last_safe])) {
        ring.push_back(boundary_pts[last_safe]);
      }
      if (map.isSegmentFree(ring.back(), pt)) {
        ring.push_back(pt);
      } else {
        AStarConfig lcfg;
        lcfg.resample_step_m = 0.0;
        lcfg.shortcut_smoothing = false;
        AStarPlanner link_planner(lcfg);
        const auto link = link_planner.plan(map, ring.back(), pt);
        if (link.success && link.path.size() >= 2) {
          for (size_t li = 1; li < link.path.size(); ++li) {
            ring.push_back(link.path[li]);
          }
        }
      }
    } else if ((pt - ring.back()).norm() >= 0.20) {
      ring.push_back(pt);
    }
    last_safe = nxt;
    cur = nxt;
  }
  if (ring.size() > 8 && (ring.front() - ring.back()).norm() <= 0.60 &&
      map.isSegmentFree(ring.back(), ring.front())) {
    ring.push_back(ring.front());
  }
  return ring.size() >= 8 ? ring : std::vector<Eigen::Vector2d>{};
}

// Nudge turn endpoints slightly inward along clearance gradient to absorb slip/overshoot.
Eigen::Vector2d insetTurn(const GridMap& map, const Eigen::Vector2d& p, double buffer) {
  if (buffer <= 0.0) return p;
  const float base_clr = map.clearanceWorld(p);
  const float target_clr = static_cast<float>(0.45 + buffer);
  if (base_clr >= target_clr) return p;

  const auto rc = map.worldToCell(p);
  Eigen::Vector2d best = p;
  float best_clr = base_clr;
  const int r_cells = std::max(1, static_cast<int>(std::ceil(buffer / map.resolution())));
  double best_dist = 1e18;
  for (int dr = -r_cells; dr <= r_cells; ++dr) {
    for (int dc = -r_cells; dc <= r_cells; ++dc) {
      const int nr = rc.row + dr;
      const int nc = rc.col + dc;
      if (!map.inBounds(nr, nc) || map.isInflatedBlocked(nr, nc)) continue;
      const Eigen::Vector2d cand = map.cellToWorld(nr, nc);
      const double d = (cand - p).norm();
      if (d > buffer + 1e-6) continue;
      const float c = map.clearanceAt(nr, nc);
      if (c >= target_clr) {
        if (d < best_dist - 1e-9) {
          best_dist = d;
          best_clr = c;
          best = cand;
        }
      } else if (best_dist > 1e17 && (c > best_clr + 1e-5f || (std::abs(c - best_clr) <= 1e-5f && d < best_dist))) {
        best_clr = c;
        best = cand;
      }
    }
  }
  return best;
}

// Downsampling may cut a corner. Restore missing grid vertices locally and buffer turns.
bool refineTurns(const GridMap& map, double buffer, CoveragePlan& plan) {
  AStarConfig cfg;
  cfg.resample_step_m = 0.0;
  cfg.shortcut_smoothing = false;
  AStarPlanner repair(cfg);
  plan.mow_length_m = 0.0;
  plan.transit_length_m = 0.0;
  for (auto& leg : plan.legs) {
    if (leg.waypoints.size() < 2) return false;
    const Eigen::Vector2d first = leg.waypoints.front();
    const Eigen::Vector2d last = leg.waypoints.back();
    std::vector<Eigen::Vector2d> checked;
    checked.reserve(leg.waypoints.size());
    for (size_t wi = 0; wi < leg.waypoints.size(); ++wi) {
      auto p = leg.waypoints[wi];
      const bool is_endpoint = (wi == 0 || wi + 1 == leg.waypoints.size());
      if (leg.kind != CoverageLeg::kContour &&
          std::min((p - first).norm(), (p - last).norm()) <= 0.25) {
        p = insetTurn(map, p, buffer);
      }
      if (!map.isInflatedFreeWorld(p)) {
        if (!is_endpoint) continue;
        p = insetTurn(map, p, std::max(buffer, map.resolution() * 2.0));
        if (!map.isInflatedFreeWorld(p)) return false;
      }
      if (!checked.empty() && !map.isSegmentFree(checked.back(), p)) {
        const auto link = repair.plan(map, checked.back(), p);
        if (!link.success || link.path.size() < 2) return false;
        for (size_t i = 1; i < link.path.size(); ++i) {
          checked.push_back(link.path[i]);
        }
      } else if (checked.empty() || (p - checked.back()).norm() > 1e-6) {
        checked.push_back(p);
      }
    }
    if (checked.size() < 2) return false;
    // Double-check every output segment stays inside inflated free space
    for (size_t i = 1; i < checked.size(); ++i) {
      if (!map.isSegmentFree(checked[i - 1], checked[i])) return false;
    }
    leg.waypoints = std::move(checked);
    leg.length_m = AStarPlanner::polylineLength(leg.waypoints);
    if (leg.blade_on) {
      plan.mow_length_m += leg.length_m;
    } else {
      plan.transit_length_m += leg.length_m;
    }
  }
  plan.total_length_m = plan.mow_length_m + plan.transit_length_m;
  return true;
}

}  // namespace

CoverageTracker::CoverageTracker(const GridMap& map,
                                 const Eigen::Vector2d& seed_start,
                                 double blade_width_m)
    : sub_res_(map.resolution() * 0.5),
      blade_radius_(blade_width_m * 0.5),
      origin_(map.origin()) {
  w_ = map.width() * 2;
  h_ = map.height() * 2;
  eligible_.assign(static_cast<size_t>(w_ * h_), 0);
  cut_count_.assign(static_cast<size_t>(w_ * h_), 0);

  // Serviceable denominator: grass reachable within blade_radius of some valid robot center
  const auto centers = floodAccessibleLawn(map, seed_start);
  const int rad_cells = static_cast<int>(std::ceil(blade_radius_ / sub_res_)) + 1;

  for (int r = 0; r < map.height(); ++r) {
    for (int c = 0; c < map.width(); ++c) {
      if (!centers[static_cast<size_t>(r * map.width() + c)]) continue;
      const Eigen::Vector2d center_xy = map.cellToWorld(r, c);
      const int sc = static_cast<int>(std::floor((center_xy.x() - origin_.x()) / sub_res_));
      const int sr = static_cast<int>(std::floor((center_xy.y() - origin_.y()) / sub_res_));
      for (int dr = -rad_cells; dr <= rad_cells; ++dr) {
        for (int dc = -rad_cells; dc <= rad_cells; ++dc) {
          const int rr = sr + dr;
          const int cc = sc + dc;
          if (rr < 0 || rr >= h_ || cc < 0 || cc >= w_) continue;
          const Eigen::Vector2d sub_xy(origin_.x() + (cc + 0.5) * sub_res_,
                                       origin_.y() + (rr + 0.5) * sub_res_);
          if ((sub_xy - center_xy).norm() <= blade_radius_ + 1e-6) {
            const auto m_rc = map.worldToCell(sub_xy);
            if (map.isLawn(m_rc.row, m_rc.col) && !map.isRawBlocked(m_rc.row, m_rc.col)) {
              eligible_[static_cast<size_t>(rr * w_ + cc)] = 1;
            }
          }
        }
      }
    }
  }
  for (auto e : eligible_) target_cells_ += (e != 0 ? 1 : 0);
}

void CoverageTracker::markDisk(const Eigen::Vector2d& center_xy) {
  const int sc = static_cast<int>(std::floor((center_xy.x() - origin_.x()) / sub_res_));
  const int sr = static_cast<int>(std::floor((center_xy.y() - origin_.y()) / sub_res_));
  const int rad = static_cast<int>(std::ceil(blade_radius_ / sub_res_));
  for (int dr = -rad; dr <= rad; ++dr) {
    for (int dc = -rad; dc <= rad; ++dc) {
      const int rr = sr + dr;
      const int cc = sc + dc;
      if (rr < 0 || rr >= h_ || cc < 0 || cc >= w_) continue;
      const Eigen::Vector2d p(origin_.x() + (cc + 0.5) * sub_res_,
                              origin_.y() + (rr + 0.5) * sub_res_);
      if ((p - center_xy).norm() <= blade_radius_) {
        const size_t idx = static_cast<size_t>(rr * w_ + cc);
        if (!eligible_[idx]) continue;
        if (cut_count_[idx] == 0) {
          ++covered_cells_;
        } else if (cut_count_[idx] == 1) {
          ++overlap_cells_;
        }
        ++cut_count_[idx];
      }
    }
  }
}

void CoverageTracker::markSegment(const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  const double len = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(len / (sub_res_ * 0.7))));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    markDisk(a + t * (b - a));
  }
}

CoveragePlan BcdCoveragePlanner::plan(const GridMap& map,
                                      const Eigen::Vector2d& start_xy) const {
  const auto t0 = std::chrono::steady_clock::now();
  CoveragePlan out;

  const auto centers = floodAccessibleLawn(map, start_xy);
  int center_cnt = 0;
  for (auto v : centers) center_cnt += (v != 0 ? 1 : 0);
  if (center_cnt == 0) return out;

  auto horiz_blocks = runBcdAxis(map, centers, true, cfg_.stripe_spacing_m);
  auto vert_blocks = runBcdAxis(map, centers, false, cfg_.stripe_spacing_m);

  auto count_swaths = [](const std::vector<BcdCellBlock>& blks) {
    int s = 0;
    for (const auto& b : blks) s += static_cast<int>(b.swaths.size());
    return s;
  };

  bool use_horiz = true;
  if (cfg_.sweep_axis == "vertical") {
    use_horiz = false;
  } else if (cfg_.sweep_axis == "horizontal") {
    use_horiz = true;
  } else {
    // Auto axis optimization: fewer swaths => fewer 180-deg U-turns & faster completion!
    use_horiz = (count_swaths(horiz_blocks) <= count_swaths(vert_blocks));
  }

  out.selected_axis = use_horiz ? "horizontal" : "vertical";
  std::vector<BcdCellBlock> blocks = use_horiz ? std::move(horiz_blocks) : std::move(vert_blocks);
  if (blocks.empty()) return out;
  out.num_cells = static_cast<int>(blocks.size());

  AStarConfig acfg;
  acfg.resample_step_m = 0.12;
  AStarPlanner astar(acfg);

  Eigen::Vector2d cursor = start_xy;

  // Optional outer perimeter contour mowing ring (commercial headland protection)
  if (cfg_.include_perimeter_contour) {
    const auto contour = buildPerimeterContour(map, centers, cursor);
    if (!contour.empty()) {
      if ((contour.front() - cursor).norm() > 0.15) {
        const auto tr = astar.plan(map, cursor, contour.front());
        if (tr.success && tr.path.size() >= 2) {
          out.legs.push_back(CoverageLeg{CoverageLeg::kTransit, 0, tr.path, tr.length_m, false});
          out.transit_length_m += tr.length_m;
          ++out.num_transits;
        } else {
          out.success = false;
          return out;
        }
      }
      const double clen = AStarPlanner::polylineLength(contour);
      out.legs.push_back(CoverageLeg{CoverageLeg::kContour, 0, contour, clen, true});
      out.mow_length_m += clen;
      cursor = contour.back();
    }
  }

  // Build oriented boustrophedon entry/exit endpoints per cell, then optimize cell order
  const int nb = static_cast<int>(blocks.size());
  std::vector<int> order(static_cast<size_t>(nb));
  std::vector<uint8_t> visited(static_cast<size_t>(nb), 0);
  Eigen::Vector2d sim_pos = cursor;
  double greedy_cost = 0.0;

  for (int step = 0; step < nb; ++step) {
    int best_i = -1;
    double best_d = 1e18;
    for (int i = 0; i < nb; ++i) {
      if (visited[static_cast<size_t>(i)]) continue;
      const Eigen::Vector2d c_mid =
          0.5 * (blocks[static_cast<size_t>(i)].swaths.front().p_a +
                 blocks[static_cast<size_t>(i)].swaths.back().p_b);
      double d = (c_mid - sim_pos).norm();
      if (!map.isSegmentFree(sim_pos, c_mid)) d += 2.8;
      if (d < best_d) {
        best_d = d;
        best_i = i;
      }
    }
    visited[static_cast<size_t>(best_i)] = 1;
    order[static_cast<size_t>(step)] = best_i;
    greedy_cost += best_d;
    sim_pos = 0.5 * (blocks[static_cast<size_t>(best_i)].swaths.front().p_a +
                     blocks[static_cast<size_t>(best_i)].swaths.back().p_b);
  }
  out.greedy_transit_m = greedy_cost;

  // 2-opt local search TSP refinement on cell visitation sequence
  auto seq_cost = [&](const std::vector<int>& seq) {
    Eigen::Vector2d p = cursor;
    double tot = 0.0;
    for (int idx : seq) {
      const Eigen::Vector2d mid =
          0.5 * (blocks[static_cast<size_t>(idx)].swaths.front().p_a +
                 blocks[static_cast<size_t>(idx)].swaths.back().p_b);
      double d = (mid - p).norm();
      if (!map.isSegmentFree(p, mid)) d += 2.8;
      tot += d;
      p = mid;
    }
    return tot;
  };

  if (cfg_.enable_two_opt_tsp && nb >= 4) {
    bool improved = true;
    int passes = 0;
    while (improved && passes < 20) {
      improved = false;
      ++passes;
      double cur_c = seq_cost(order);
      for (int i = 0; i + 2 < nb; ++i) {
        for (int j = i + 1; j < nb; ++j) {
          std::reverse(order.begin() + i, order.begin() + j + 1);
          const double new_c = seq_cost(order);
          if (new_c + 1e-4 < cur_c) {
            cur_c = new_c;
            improved = true;
          } else {
            std::reverse(order.begin() + i, order.begin() + j + 1);
          }
        }
      }
    }
  }
  out.two_opt_transit_m = seq_cost(order);

  // Stitch swaths & collision-checked A* transits
  for (int b_idx : order) {
    auto sws = blocks[static_cast<size_t>(b_idx)].swaths;
    // Choose forward/reverse stripe ordering & initial endpoint closest to cursor
    const double d_ff = (sws.front().p_a - cursor).norm();
    const double d_fb = (sws.front().p_b - cursor).norm();
    const double d_rf = (sws.back().p_a - cursor).norm();
    const double d_rb = (sws.back().p_b - cursor).norm();
    const double d_min = std::min({d_ff, d_fb, d_rf, d_rb});
    if (d_min == d_rf || d_min == d_rb) {
      std::reverse(sws.begin(), sws.end());
    }
    bool a_to_b = ((sws.front().p_a - cursor).norm() <= (sws.front().p_b - cursor).norm());

    for (const auto& sw : sws) {
      const Eigen::Vector2d entry = a_to_b ? sw.p_a : sw.p_b;
      const Eigen::Vector2d exit = a_to_b ? sw.p_b : sw.p_a;
      a_to_b = !a_to_b;

      if ((entry - cursor).norm() > 0.08) {
        if (map.isSegmentFree(cursor, entry) && (entry - cursor).norm() <= 0.65) {
          // Smooth short U-turn arc connecting adjacent swaths (blade stays ON on lawn!)
          const std::vector<Eigen::Vector2d> uturn =
              AStarPlanner::resamplePolyline({cursor, entry}, 0.10);
          const double ulen = (entry - cursor).norm();
          out.legs.push_back(CoverageLeg{CoverageLeg::kSwath, sw.cell_id, uturn, ulen, true});
          out.mow_length_m += ulen;
        } else {
          // Safe A* obstacle-avoiding transit with blade OFF
          const auto tr = astar.plan(map, cursor, entry);
          if (tr.success && tr.path.size() >= 2) {
            out.legs.push_back(
                CoverageLeg{CoverageLeg::kTransit, sw.cell_id, tr.path, tr.length_m, false});
            out.transit_length_m += tr.length_m;
            ++out.num_transits;
          } else {
            out.success = false;
            return out;
          }
        }
      }

      const std::vector<Eigen::Vector2d> stripe =
          AStarPlanner::resamplePolyline({entry, exit}, 0.12);
      const double slen = (exit - entry).norm();
      out.legs.push_back(CoverageLeg{CoverageLeg::kSwath, sw.cell_id, stripe, slen, true});
      out.mow_length_m += slen;
      ++out.num_mow_swaths;
      cursor = exit;
    }
  }

  if (!refineTurns(map, cfg_.turn_buffer_m, out)) {
    out.success = false;
    out.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return out;
  }

  CoverageTracker tracker(map, start_xy, cfg_.blade_width_m);
  for (const auto& leg : out.legs) {
    if (!leg.blade_on) continue;
    for (size_t i = 1; i < leg.waypoints.size(); ++i) {
      tracker.markSegment(leg.waypoints[i - 1], leg.waypoints[i]);
    }
  }

  out.total_length_m = out.mow_length_m + out.transit_length_m;
  out.planned_coverage_pct = tracker.coveragePercent();
  out.success = !out.legs.empty();
  out.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

}  // namespace mower_core
