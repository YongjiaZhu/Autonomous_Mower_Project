#pragma once

#include "mower_core/astar.hpp"
#include "mower_core/grid_map.hpp"
#include "mower_core/types.hpp"

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace mower_core {

struct CoverageLeg {
  enum Kind { kContour, kSwath, kTransit } kind{kSwath};
  int cell_id{0};
  std::vector<Eigen::Vector2d> waypoints;
  double length_m{0.0};
  bool blade_on{true};
};

struct CoveragePlan {
  bool success{false};
  std::string selected_axis{"horizontal"};
  int num_cells{0};
  int num_mow_swaths{0};
  int num_transits{0};
  double mow_length_m{0.0};
  double transit_length_m{0.0};
  double total_length_m{0.0};
  double greedy_transit_m{0.0};
  double two_opt_transit_m{0.0};
  double planned_coverage_pct{0.0};
  double compute_ms{0.0};
  std::vector<CoverageLeg> legs;
};

struct CoverageConfig {
  double blade_width_m{0.22};
  double stripe_spacing_m{0.21};   // ~13% overlap ensures zero missed strips on curves
  bool include_perimeter_contour{true};
  bool enable_two_opt_tsp{true};
  double turn_buffer_m{0.12};      // Extra clearance nudged at non-contour leg endpoints
  std::string sweep_axis{"auto"};  // "auto", "horizontal", or "vertical"
};

/**
 * Fine-grained virtual blade area accumulator (0.025m sub-grid) for exact coverage auditing.
 */
class CoverageTracker {
 public:
  CoverageTracker() = default;
  CoverageTracker(const GridMap& map, const Eigen::Vector2d& seed_start, double blade_width_m = 0.22);

  void markDisk(const Eigen::Vector2d& center_xy);
  void markSegment(const Eigen::Vector2d& a, const Eigen::Vector2d& b);

  double targetAreaM2() const noexcept { return target_cells_ * sub_res_ * sub_res_; }
  double coveredAreaM2() const noexcept { return covered_cells_ * sub_res_ * sub_res_; }
  double overlapAreaM2() const noexcept { return overlap_cells_ * sub_res_ * sub_res_; }
  double coveragePercent() const noexcept {
    return target_cells_ > 0 ? (100.0 * static_cast<double>(covered_cells_) / target_cells_) : 0.0;
  }
  double overlapPercent() const noexcept {
    return target_cells_ > 0 ? (100.0 * static_cast<double>(overlap_cells_) / target_cells_) : 0.0;
  }

 private:
  int w_{0};
  int h_{0};
  double sub_res_{0.025};
  double blade_radius_{0.11};
  Eigen::Vector2d origin_{0.0, 0.0};
  std::vector<uint8_t> eligible_;
  std::vector<uint16_t> cut_count_;
  int target_cells_{0};
  int covered_cells_{0};
  int overlap_cells_{0};
};

class BcdCoveragePlanner {
 public:
  explicit BcdCoveragePlanner(CoverageConfig cfg = CoverageConfig{}) : cfg_(cfg) {}

  CoveragePlan plan(const GridMap& map, const Eigen::Vector2d& start_xy) const;

 private:
  CoverageConfig cfg_;
};

}  // namespace mower_core
