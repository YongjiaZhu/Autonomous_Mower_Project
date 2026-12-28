#pragma once

#include "mower_core/types.hpp"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace mower_core {

struct GridIndex {
  int row{0};
  int col{0};
};

class GridMap {
 public:
  GridMap() = default;
  GridMap(int width, int height, double resolution, Eigen::Vector2d origin);

  static GridMap fromSdfFile(const std::string& sdf_path,
                             double resolution = 0.05,
                             double inflation_radius = 0.45,
                             double margin_bounds = 0.40);

  /**
   * Load a real ROS 2 map_server / slam_toolbox occupancy grid (.yaml + .pgm P2/P5).
   * Eliminates dependency on simulator ground-truth SDF files.
   */
  static GridMap fromRosMapYaml(const std::string& yaml_path,
                                double inflation_radius = 0.45,
                                bool unknown_as_obstacle = true);

  /**
   * Construct a GridMap directly from a row-major binary occupancy buffer (1 = blocked).
   */
  static GridMap fromOccupancyMatrix(int width,
                                     int height,
                                     double resolution,
                                     Eigen::Vector2d origin,
                                     const std::vector<uint8_t>& blocked,
                                     double inflation_radius = 0.45);

  int width() const noexcept { return width_; }
  int height() const noexcept { return height_; }
  double resolution() const noexcept { return resolution_; }
  const Eigen::Vector2d& origin() const noexcept { return origin_; }

  bool inBounds(int row, int col) const noexcept {
    return row >= 0 && row < height_ && col >= 0 && col < width_;
  }

  GridIndex worldToCell(const Eigen::Vector2d& xy) const noexcept;
  Eigen::Vector2d cellToWorld(int row, int col) const noexcept;

  bool isRawBlocked(int row, int col) const noexcept;
  bool isInflatedBlocked(int row, int col) const noexcept;
  bool isInflatedFreeWorld(const Eigen::Vector2d& xy) const noexcept;
  bool isLawn(int row, int col) const noexcept;
  float clearanceAt(int row, int col) const noexcept;
  float clearanceWorld(const Eigen::Vector2d& xy) const noexcept;

  void setRawObstacle(int row, int col, bool occupied = true);
  void setLawnCell(int row, int col, bool is_lawn = true);
  void addKeepoutBox(double xmin, double xmax, double ymin, double ymax);
  void rebuildDistanceAndInflation(double inflation_radius);

  bool isSegmentFree(const Eigen::Vector2d& a,
                     const Eigen::Vector2d& b,
                     double min_clearance = -1.0) const noexcept;

  /**
   * Two-tier collision check: O(1) circumscribed ESDF fast-accept in open grass,
   * exact oriented 610x450mm rectangular footprint check in narrow corridors.
   */
  bool isPoseCollisionFree(const Pose2D& pose,
                           const RobotFootprint& fp,
                           double extra_margin = 0.04) const noexcept;

  int countLawnCells() const noexcept;
  int countFreeCells() const noexcept;

 private:
  int idx(int row, int col) const noexcept { return row * width_ + col; }
  void computeExactEDT();

  int width_{0};
  int height_{0};
  double resolution_{0.05};
  double inflation_radius_{0.45};
  Eigen::Vector2d origin_{0.0, 0.0};

  std::vector<uint8_t> raw_blocked_;
  std::vector<uint8_t> keepout_;
  std::vector<uint8_t> inflated_blocked_;
  std::vector<uint8_t> lawn_mask_;
  std::vector<float> clearance_m_;
};

}  // namespace mower_core
