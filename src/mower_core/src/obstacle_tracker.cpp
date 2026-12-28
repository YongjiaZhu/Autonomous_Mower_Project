#include "mower_core/obstacle_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace mower_core {

namespace {
using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
}  // namespace

void LidarObstacleTracker::reset() noexcept {
  tracks_.clear();
  last_clusters_.clear();
  next_track_id_ = 1;
  last_fg_points_ = 0;
  last_compute_ms_ = 0.0;
}

std::vector<LidarCluster> LidarObstacleTracker::extractDynamicClusters(
    const LaserScan2D& scan,
    const Pose2D& robot_pose,
    const GridMap& static_map) {
  std::vector<Eigen::Vector2d> fg_pts;
  fg_pts.reserve(scan.ranges.size() / 4 + 8);

  const double c = std::cos(robot_pose.yaw);
  const double s = std::sin(robot_pose.yaw);

  // Laser sensor origin in world frame (accounting for +0.100m forward lever-arm)
  const double lx_w = robot_pose.x + c * cfg_.laser_lever_x_m - s * cfg_.laser_lever_y_m;
  const double ly_w = robot_pose.y + s * cfg_.laser_lever_x_m + c * cfg_.laser_lever_y_m;

  const double r_max = std::min(scan.range_max, cfg_.max_detect_range_m);

  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double rng = scan.ranges[i];
    if (!std::isfinite(rng) || rng < scan.range_min || rng > r_max) continue;

    const double beam_ang = robot_pose.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const Eigen::Vector2d pw(lx_w + rng * std::cos(beam_ang),
                             ly_w + rng * std::sin(beam_ang));

    // O(1) ESDF background subtraction: reject returns near known static obstacles / walls
    if (static_map.width() > 0 && static_map.height() > 0) {
      const float clr = static_map.clearanceWorld(pw);
      if (clr <= static_cast<float>(cfg_.static_bg_clearance_m)) continue;
    }
    fg_pts.push_back(pw);
  }

  last_fg_points_ = static_cast<int>(fg_pts.size());
  std::vector<LidarCluster> clusters;
  if (static_cast<int>(fg_pts.size()) < cfg_.min_cluster_points) return clusters;

  // 2D Euclidean connected-components clustering (BFS)
  const size_t N = fg_pts.size();
  const double d2_thresh = cfg_.cluster_dist_m * cfg_.cluster_dist_m;
  std::vector<uint8_t> visited(N, 0);
  std::queue<size_t> q;

  for (size_t i = 0; i < N; ++i) {
    if (visited[i]) continue;
    visited[i] = 1;
    q.push(i);
    std::vector<size_t> members;
    while (!q.empty()) {
      const size_t u = q.front();
      q.pop();
      members.push_back(u);
      for (size_t v = 0; v < N; ++v) {
        if (visited[v]) continue;
        if ((fg_pts[u] - fg_pts[v]).squaredNorm() <= d2_thresh) {
          visited[v] = 1;
          q.push(v);
        }
      }
    }

    if (static_cast<int>(members.size()) < cfg_.min_cluster_points) continue;

    Eigen::Vector2d sum(0.0, 0.0);
    for (size_t idx : members) sum += fg_pts[idx];
    const Eigen::Vector2d centroid = sum / static_cast<double>(members.size());

    double max_r = 0.0;
    for (size_t idx : members) {
      max_r = std::max(max_r, (fg_pts[idx] - centroid).norm());
    }
    if (max_r > cfg_.max_cluster_radius_m) continue;

    LidarCluster cl;
    cl.centroid = centroid;
    // Partial front-face LiDAR scan underestimates obstacle depth -> add conservative half-depth margin
    cl.radius = clampVal(max_r + 0.10, 0.20, 0.55);
    cl.num_points = static_cast<int>(members.size());
    clusters.push_back(cl);
  }

  return clusters;
}

std::vector<DynamicObstacle> LidarObstacleTracker::update(
    const LaserScan2D& scan,
    const Pose2D& robot_pose,
    const GridMap& static_map,
    double dt) {
  const auto t0 = Clock::now();
  const double safe_dt = clampVal(dt, 1e-3, 0.50);

  // 1. Predict all existing 4D CV-KF tracks: x = [px, py, vx, vy]^T
  Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
  F(0, 2) = safe_dt;
  F(1, 3) = safe_dt;

  Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
  Q(0, 0) = cfg_.kf_q_pos * safe_dt;
  Q(1, 1) = cfg_.kf_q_pos * safe_dt;
  Q(2, 2) = cfg_.kf_q_vel * safe_dt;
  Q(3, 3) = cfg_.kf_q_vel * safe_dt;

  for (auto& tr : tracks_) {
    tr.x = F * tr.x;
    tr.P = F * tr.P * F.transpose() + Q;
    tr.age_s += safe_dt;
    tr.time_since_update_s += safe_dt;
  }

  // 2. Extract dynamic foreground clusters via static-map ESDF background subtraction
  last_clusters_ = extractDynamicClusters(scan, robot_pose, static_map);

  // 3. Global-minimum-distance greedy association with Euclidean + Mahalanobis NIS gating
  Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * cfg_.kf_r_pos;

  struct PairCost {
    size_t tr_idx;
    size_t cl_idx;
    double dist;
  };
  std::vector<PairCost> pairs;
  pairs.reserve(tracks_.size() * last_clusters_.size());

  for (size_t ti = 0; ti < tracks_.size(); ++ti) {
    const Eigen::Matrix2d S = H * tracks_[ti].P * H.transpose() + R;
    const Eigen::Matrix2d S_inv = S.inverse();
    for (size_t ci = 0; ci < last_clusters_.size(); ++ci) {
      const Eigen::Vector2d innov = last_clusters_[ci].centroid - tracks_[ti].x.head<2>();
      const double euclid = innov.norm();
      if (euclid > cfg_.assoc_gate_m) continue;
      const double nis = innov.transpose() * S_inv * innov;
      if (nis > cfg_.nis_gate_2d) continue;
      pairs.push_back({ti, ci, euclid});
    }
  }
  std::sort(pairs.begin(), pairs.end(),
            [](const PairCost& a, const PairCost& b) { return a.dist < b.dist; });

  std::vector<uint8_t> tr_matched(tracks_.size(), 0);
  std::vector<uint8_t> cl_matched(last_clusters_.size(), 0);

  for (const auto& pc : pairs) {
    if (tr_matched[pc.tr_idx] || cl_matched[pc.cl_idx]) continue;
    tr_matched[pc.tr_idx] = 1;
    cl_matched[pc.cl_idx] = 1;

    auto& tr = tracks_[pc.tr_idx];
    const auto& cl = last_clusters_[pc.cl_idx];

    const Eigen::Vector2d innov = cl.centroid - H * tr.x;
    const Eigen::Matrix2d S = H * tr.P * H.transpose() + R;
    const Eigen::Matrix<double, 4, 2> K = tr.P * H.transpose() * S.inverse();

    tr.x = tr.x + K * innov;
    // Joseph stabilized covariance update preserves symmetry and PSD guarantee
    const Eigen::Matrix4d I_KH = Eigen::Matrix4d::Identity() - K * H;
    tr.P = I_KH * tr.P * I_KH.transpose() + K * R * K.transpose();
    tr.radius = 0.75 * tr.radius + 0.25 * cl.radius;
    tr.hits += 1;
    tr.time_since_update_s = 0.0;
  }

  // 4. Spawn new tentative tracks for unmatched clusters
  for (size_t ci = 0; ci < last_clusters_.size(); ++ci) {
    if (cl_matched[ci]) continue;
    TrackedObstacle tr;
    tr.id = next_track_id_++;
    tr.x << last_clusters_[ci].centroid.x(), last_clusters_[ci].centroid.y(), 0.0, 0.0;
    tr.P = Eigen::Matrix4d::Zero();
    tr.P(0, 0) = 0.05;
    tr.P(1, 1) = 0.05;
    tr.P(2, 2) = 1.50;  // Large initial velocity uncertainty enables fast 4D KF convergence
    tr.P(3, 3) = 1.50;
    tr.radius = last_clusters_[ci].radius;
    tr.hits = 1;
    tr.age_s = 0.0;
    tr.time_since_update_s = 0.0;
    tracks_.push_back(tr);
  }

  // 5. Prune stale coasting tracks
  tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(),
                     [&](const TrackedObstacle& tr) {
                       return tr.time_since_update_s > cfg_.max_coast_time_s;
                     }),
      tracks_.end());

  // 6. Export confirmed tracks directly as DynamicObstacle list for FrenetStPlanner
  std::vector<DynamicObstacle> out;
  out.reserve(tracks_.size());
  for (const auto& tr : tracks_) {
    if (tr.hits < cfg_.min_hits_confirm) continue;
    DynamicObstacle d;
    d.id = tr.id;
    d.x = tr.x[0];
    d.y = tr.x[1];
    d.vx = tr.x[2];
    d.vy = tr.x[3];
    d.radius = tr.radius;
    out.push_back(d);
  }

  last_compute_ms_ = elapsedMs(t0);
  return out;
}

}  // namespace mower_core
