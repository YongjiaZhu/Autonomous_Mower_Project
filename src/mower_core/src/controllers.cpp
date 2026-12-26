#include "mower_core/controllers.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace mower_core {

ReferenceTrajectory::ReferenceTrajectory(const std::vector<Eigen::Vector2d>& path) {
  pts_.clear();
  s_.clear();
  for (const auto& p : path) {
    if (pts_.empty() || (p - pts_.back()).norm() > 1e-6) {
      pts_.push_back(p);
    }
  }
  if (pts_.size() < 2) return;
  s_.resize(pts_.size(), 0.0);
  for (size_t i = 1; i < pts_.size(); ++i) {
    s_[i] = s_[i - 1] + (pts_[i] - pts_[i - 1]).norm();
  }
}

Eigen::Vector2d ReferenceTrajectory::positionAt(double s_query) const noexcept {
  if (pts_.empty()) return Eigen::Vector2d::Zero();
  if (s_query <= 0.0) return pts_.front();
  if (s_query >= s_.back()) return pts_.back();
  const auto it = std::upper_bound(s_.begin(), s_.end(), s_query);
  const size_t idx = static_cast<size_t>(std::max<std::ptrdiff_t>(1, it - s_.begin()));
  const double ds = std::max(1e-9, s_[idx] - s_[idx - 1]);
  const double t = (s_query - s_[idx - 1]) / ds;
  return pts_[idx - 1] + t * (pts_[idx] - pts_[idx - 1]);
}

double ReferenceTrajectory::headingAt(double s_query, double window) const noexcept {
  if (pts_.size() < 2) return 0.0;
  const double total = s_.back();
  const Eigen::Vector2d a = positionAt(std::max(0.0, s_query - window));
  const Eigen::Vector2d b = positionAt(std::min(total, s_query + window));
  if ((b - a).norm() < 1e-7) {
    const Eigen::Vector2d d = pts_.back() - pts_[pts_.size() - 2];
    return std::atan2(d.y(), d.x());
  }
  return std::atan2(b.y() - a.y(), b.x() - a.x());
}

double ReferenceTrajectory::curvatureAt(double s_query, double preview) const noexcept {
  const double h0 = headingAt(s_query);
  const double h1 = headingAt(std::min(totalLength(), s_query + preview));
  return clampVal(wrapAngle(h1 - h0) / std::max(0.10, preview), -3.0, 3.0);
}

PathReferencePoint ReferenceTrajectory::query(const Pose2D& pose,
                                              double max_speed,
                                              double min_progress_s) const noexcept {
  PathReferencePoint out;
  if (empty()) return out;

  const Eigen::Vector2d p(pose.x, pose.y);
  const double total = totalLength();
  const double search_min = std::max(0.0, min_progress_s - 0.50);
  const double search_max = std::min(total, min_progress_s + 2.50);

  double best_dist2 = 1e18;
  double best_s = min_progress_s;
  for (size_t i = 0; i + 1 < pts_.size(); ++i) {
    if (s_[i + 1] < search_min) continue;
    if (s_[i] > search_max && best_dist2 < 1e17) break;
    const Eigen::Vector2d a = pts_[i];
    const Eigen::Vector2d ab = pts_[i + 1] - a;
    const double ab2 = ab.squaredNorm();
    const double t = ab2 > 1e-12 ? clampVal((p - a).dot(ab) / ab2, 0.0, 1.0) : 0.0;
    const Eigen::Vector2d proj = a + t * ab;
    const double d2 = (p - proj).squaredNorm();
    if (d2 < best_dist2) {
      best_dist2 = d2;
      best_s = s_[i] + t * std::sqrt(ab2);
    }
  }

  out.s = best_s;
  out.remaining = std::max(0.0, total - best_s);
  out.dist_to_goal = (p - pts_.back()).norm();
  const Eigen::Vector2d ref_xy = positionAt(best_s);
  out.x_ref = ref_xy.x();
  out.y_ref = ref_xy.y();
  out.yaw_ref = headingAt(std::min(total, best_s + 0.12));
  out.curvature = curvatureAt(best_s, 0.30);

  const double v_curve = max_speed / (1.0 + 1.45 * std::abs(out.curvature));
  const double v_brake = std::sqrt(std::max(0.01, 2.0 * 0.65 * out.dist_to_goal));
  out.v_ref = clampVal(std::min(max_speed, std::min(v_curve, v_brake)), 0.08, max_speed);
  out.omega_ff = clampVal(out.v_ref * out.curvature, -1.2, 1.2);

  // Body-frame errors: e = R(-yaw) * (p_ref - p)
  const double dx = out.x_ref - pose.x;
  const double dy = out.y_ref - pose.y;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  out.along_error = c * dx + s * dy;
  out.lateral_error = -s * dx + c * dy;
  out.heading_error = wrapAngle(out.yaw_ref - pose.yaw);
  return out;
}

void LumpedDisturbanceObserver::update(const Pose2D& pose,
                                       const Twist2D& last_cmd,
                                       double dt) noexcept {
  if (dt < 1e-4 || dt > 0.5) return;
  if (!has_prev_) {
    prev_pose_ = pose;
    has_prev_ = true;
    return;
  }
  const double vx_world = (pose.x - prev_pose_.x) / dt;
  const double vy_world = (pose.y - prev_pose_.y) / dt;
  const double dyaw = wrapAngle(pose.yaw - prev_pose_.yaw);
  const double yaw_mid = wrapAngle(prev_pose_.yaw + 0.5 * dyaw);
  const double v_lat_meas = -std::sin(yaw_mid) * vx_world + std::cos(yaw_mid) * vy_world;
  const double omega_meas = dyaw / dt;

  const double alpha = clampVal(2.0 * kPi * bw_ * dt / (1.0 + 2.0 * kPi * bw_ * dt), 0.02, 0.5);
  d_lat_ = (1.0 - alpha) * d_lat_ + alpha * clampVal(v_lat_meas, -0.45, 0.45);
  d_omega_ = (1.0 - alpha) * d_omega_ + alpha * clampVal(omega_meas - last_cmd.omega, -0.8, 0.8);
  prev_pose_ = pose;
}

AntiWindupPidController::AntiWindupPidController(PidConfig cfg) : cfg_(cfg) {}

void AntiWindupPidController::setPath(const std::vector<Eigen::Vector2d>& path) {
  ref_ = ReferenceTrajectory(path);
  reset();
}

void AntiWindupPidController::reset() noexcept {
  integral_ey_ = 0.0;
  filtered_dey_ = 0.0;
  prev_ey_ = 0.0;
  has_prev_ = false;
  progress_s_ = 0.0;
  prev_cmd_ = Twist2D{};
}

ControlCommand AntiWindupPidController::compute(const Pose2D& pose, double dt) {
  const auto t0 = std::chrono::steady_clock::now();
  ControlCommand cmd;
  if (ref_.empty()) {
    cmd.goal_reached = true;
    cmd.blade_enable = false;
    return cmd;
  }

  dt = clampVal(dt, 0.01, 0.25);
  const auto r = ref_.query(pose, cfg_.max_speed, progress_s_);
  progress_s_ = std::max(progress_s_, r.s);

  cmd.cross_track_error = std::abs(r.lateral_error);
  cmd.heading_error = r.heading_error;
  cmd.remaining_length = std::max(0.0, ref_.totalLength() - progress_s_);

  if (r.dist_to_goal <= cfg_.goal_tolerance && cmd.remaining_length <= cfg_.goal_tolerance * 2.0) {
    prev_cmd_ = Twist2D{};
    cmd.goal_reached = true;
    cmd.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return cmd;
  }

  // Point-turn alignment when initial heading mismatch is huge
  const Eigen::Vector2d look = ref_.positionAt(std::min(ref_.totalLength(), progress_s_ + 0.55));
  const double alpha = wrapAngle(std::atan2(look.y() - pose.y, look.x() - pose.x) - pose.yaw);
  double v_des = r.v_ref;
  double w_des = 0.0;

  if (std::abs(alpha) > 0.85) {
    v_des = 0.0;
    w_des = clampVal(1.8 * alpha, -cfg_.max_omega, cfg_.max_omega);
    integral_ey_ *= 0.9;
  } else {
    const double raw_dey = has_prev_ ? (r.lateral_error - prev_ey_) / dt : 0.0;
    filtered_dey_ = 0.82 * filtered_dey_ + 0.18 * clampVal(raw_dey, -2.0, 2.0);
    prev_ey_ = r.lateral_error;
    has_prev_ = true;

    const double unsat_w = r.omega_ff + cfg_.kp_lat * r.lateral_error +
                           cfg_.kp_yaw * r.heading_error + cfg_.ki_lat * integral_ey_ +
                           cfg_.kd_lat * filtered_dey_;
    w_des = clampVal(unsat_w, -cfg_.max_omega, cfg_.max_omega);

    // Conditional + clamping anti-windup: freeze integration under actuator saturation
    const bool saturated = std::abs(unsat_w - w_des) > 1e-6;
    const bool helps_desaturate = (unsat_w * r.lateral_error) < 0.0;
    if ((!saturated || helps_desaturate) && std::abs(r.heading_error) < 0.45) {
      integral_ey_ =
          clampVal(integral_ey_ + r.lateral_error * dt, -cfg_.integral_limit, cfg_.integral_limit);
    }
    const double speed_scale =
        clampVal(1.0 - 0.60 * std::abs(r.heading_error) - 0.65 * std::abs(r.lateral_error), 0.25, 1.0);
    v_des = r.v_ref * speed_scale;
  }

  cmd.v = clampVal(v_des, prev_cmd_.v - cfg_.max_decel * dt, prev_cmd_.v + cfg_.max_accel * dt);
  cmd.v = clampVal(cmd.v, 0.0, cfg_.max_speed);
  cmd.omega = clampVal(w_des, prev_cmd_.omega - cfg_.max_angular_accel * dt,
                       prev_cmd_.omega + cfg_.max_angular_accel * dt);
  cmd.omega = clampVal(cmd.omega, -cfg_.max_omega, cfg_.max_omega);
  prev_cmd_ = Twist2D{cmd.v, cmd.omega};
  cmd.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return cmd;
}

OsqpMpcController::OsqpMpcController(MpcConfig cfg) : cfg_(cfg) {
  PidConfig pcfg;
  pcfg.max_speed = cfg_.max_speed;
  pcfg.max_omega = cfg_.max_omega;
  pcfg.max_accel = cfg_.max_accel;
  pcfg.max_decel = cfg_.max_decel;
  pcfg.max_angular_accel = cfg_.max_angular_accel;
  pcfg.goal_tolerance = cfg_.goal_tolerance;
  fallback_pid_ = AntiWindupPidController(pcfg);
}

void OsqpMpcController::setPath(const std::vector<Eigen::Vector2d>& path) {
  ref_ = ReferenceTrajectory(path);
  fallback_pid_.setPath(path);
  reset();
}

void OsqpMpcController::reset() noexcept {
  qp_.resetWarmStart();
  fallback_pid_.reset();
  dob_.reset();
  progress_s_ = 0.0;
  prev_cmd_ = Twist2D{};
}

ControlCommand OsqpMpcController::compute(const Pose2D& pose, double dt) {
  const auto t0 = std::chrono::steady_clock::now();
  ControlCommand cmd;
  if (ref_.empty()) {
    cmd.goal_reached = true;
    cmd.blade_enable = false;
    return cmd;
  }

  dt = clampVal(dt, 0.01, 0.25);
  dob_.update(pose, prev_cmd_, dt);

  const auto r0 = ref_.query(pose, cfg_.max_speed, progress_s_);
  progress_s_ = std::max(progress_s_, r0.s);
  cmd.cross_track_error = std::abs(r0.lateral_error);
  cmd.heading_error = r0.heading_error;
  cmd.remaining_length = std::max(0.0, ref_.totalLength() - progress_s_);

  if (r0.dist_to_goal <= cfg_.goal_tolerance && cmd.remaining_length <= cfg_.goal_tolerance * 2.0) {
    prev_cmd_ = Twist2D{};
    cmd.goal_reached = true;
    cmd.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return cmd;
  }

  // Point-turn alignment when initial heading mismatch > ~50 deg (e_y uncontrollable at v_r=0)
  const Eigen::Vector2d look = ref_.positionAt(std::min(ref_.totalLength(), progress_s_ + 0.55));
  const double alpha = wrapAngle(std::atan2(look.y() - pose.y, look.x() - pose.x) - pose.yaw);
  if (std::abs(alpha) > 0.85) {
    qp_.resetWarmStart();
    const double w_turn = clampVal(1.85 * alpha, -cfg_.max_omega, cfg_.max_omega);
    cmd.v = clampVal(0.0, prev_cmd_.v - cfg_.max_decel * dt, prev_cmd_.v + cfg_.max_accel * dt);
    cmd.omega = clampVal(w_turn, prev_cmd_.omega - cfg_.max_angular_accel * dt,
                         prev_cmd_.omega + cfg_.max_angular_accel * dt);
    prev_cmd_ = Twist2D{cmd.v, cmd.omega};
    cmd.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return cmd;
  }

  // Decision variables z = [du_0(2), ..., du_{N-1}(2), e_1(3), ..., e_N(3)]
  // where du_k = [v_k - v_ref_k, omega_k - omega_ref_k], e_k = [e_x, e_y, e_theta]_k
  const int N = cfg_.horizon_steps;
  const double h = cfg_.horizon_dt;
  const int n_u = 2 * N;
  const int n_x = 3 * N;
  const int n_vars = n_u + n_x;
  // Constraints: 3N dynamics equalities + 2N input bounds + 2N slew-rate bounds = 7N
  const int n_cons = 3 * N + 2 * N + 2 * (N - 1);

  std::vector<double> vr(static_cast<size_t>(N));
  std::vector<double> wr(static_cast<size_t>(N));
  double s_cursor = progress_s_;
  for (int k = 0; k < N; ++k) {
    s_cursor = std::min(ref_.totalLength(), s_cursor + std::max(0.10, r0.v_ref) * h);
    const double kap = ref_.curvatureAt(s_cursor, 0.30);
    const double dist_rem = std::max(0.0, ref_.totalLength() - s_cursor);
    const double vc = cfg_.max_speed / (1.0 + 1.45 * std::abs(kap));
    const double vb = std::sqrt(std::max(0.01, 2.0 * 0.65 * dist_rem));
    vr[static_cast<size_t>(k)] = clampVal(std::min(cfg_.max_speed, std::min(vc, vb)), 0.08, cfg_.max_speed);
    wr[static_cast<size_t>(k)] = clampVal(vr[static_cast<size_t>(k)] * kap, -cfg_.max_omega, cfg_.max_omega);
  }

  std::vector<Eigen::Triplet<double>> p_trip;
  p_trip.reserve(static_cast<size_t>(n_vars + 4 * N));
  Eigen::VectorXd q = Eigen::VectorXd::Zero(n_vars);

  const double d_lat_est = cfg_.enable_disturbance_compensation ? dob_.lateralSlipMps() : 0.0;
  // Cost: sum ((e_k - e_ref_k)^T Q (e_k - e_ref_k) + du_k^T R du_k + d_u^T S d_u)
  // Under lateral slip d_lat, zero steady-state cross-track error requires crab angle e_theta_ref = atan2(d_lat, v_r).
  for (int k = 0; k < N; ++k) {
    const int iu = 2 * k;
    const int ix = n_u + 3 * k;
    const double term_scale = (k == N - 1) ? 2.5 : 1.0;
    p_trip.emplace_back(ix + 0, ix + 0, 2.0 * cfg_.q_ex * term_scale);
    p_trip.emplace_back(ix + 1, ix + 1, 2.0 * cfg_.q_ey * term_scale);
    p_trip.emplace_back(ix + 2, ix + 2, 2.0 * cfg_.q_etheta * term_scale);
    const double e_theta_crab = std::atan2(d_lat_est, std::max(0.15, vr[static_cast<size_t>(k)]));
    q[ix + 2] += -2.0 * cfg_.q_etheta * term_scale * e_theta_crab;

    double diag_v = cfg_.r_v + cfg_.s_dv + (k + 1 < N ? cfg_.s_dv : 0.0);
    double diag_w = cfg_.r_omega + cfg_.s_domega + (k + 1 < N ? cfg_.s_domega : 0.0);
    p_trip.emplace_back(iu + 0, iu + 0, 2.0 * diag_v);
    p_trip.emplace_back(iu + 1, iu + 1, 2.0 * diag_w);

    if (k == 0) {
      const double dv0 = vr[0] - prev_cmd_.v;
      const double dw0 = wr[0] - prev_cmd_.omega;
      q[iu + 0] += 2.0 * cfg_.s_dv * dv0;
      q[iu + 1] += 2.0 * cfg_.s_domega * dw0;
    } else {
      const int iu_prev = 2 * (k - 1);
      p_trip.emplace_back(iu + 0, iu_prev + 0, -2.0 * cfg_.s_dv);
      p_trip.emplace_back(iu_prev + 0, iu + 0, -2.0 * cfg_.s_dv);
      p_trip.emplace_back(iu + 1, iu_prev + 1, -2.0 * cfg_.s_domega);
      p_trip.emplace_back(iu_prev + 1, iu + 1, -2.0 * cfg_.s_domega);

      const double dvr = vr[static_cast<size_t>(k)] - vr[static_cast<size_t>(k - 1)];
      const double dwr = wr[static_cast<size_t>(k)] - wr[static_cast<size_t>(k - 1)];
      q[iu + 0] += 2.0 * cfg_.s_dv * dvr;
      q[iu_prev + 0] -= 2.0 * cfg_.s_dv * dvr;
      q[iu + 1] += 2.0 * cfg_.s_domega * dwr;
      q[iu_prev + 1] -= 2.0 * cfg_.s_domega * dwr;
    }
  }

  std::vector<Eigen::Triplet<double>> a_trip;
  a_trip.reserve(static_cast<size_t>(20 * N));
  Eigen::VectorXd l = Eigen::VectorXd::Zero(n_cons);
  Eigen::VectorXd u = Eigen::VectorXd::Zero(n_cons);

  const Eigen::Vector3d e0(r0.along_error, r0.lateral_error, r0.heading_error);
  const double d_lat = cfg_.enable_disturbance_compensation ? dob_.lateralSlipMps() : 0.0;
  const double d_w = cfg_.enable_disturbance_compensation ? dob_.yawDisturbanceRadps() : 0.0;

  for (int k = 0; k < N; ++k) {
    const int row_dyn = 3 * k;
    const int iu = 2 * k;
    const int ix = n_u + 3 * k;
    const double vr_k = vr[static_cast<size_t>(k)];
    const double wr_k = wr[static_cast<size_t>(k)];

    // e_{k+1} - A_d * e_k - B_d * du_k = c_dist
    // A_d = [[1, wr*h, 0], [-wr*h, 1, vr*h], [0, 0, 1]], B_d = [[-h, 0], [0, 0], [0, -h]]
    a_trip.emplace_back(row_dyn + 0, ix + 0, 1.0);
    a_trip.emplace_back(row_dyn + 1, ix + 1, 1.0);
    a_trip.emplace_back(row_dyn + 2, ix + 2, 1.0);

    a_trip.emplace_back(row_dyn + 0, iu + 0, h);   // -(-h) * dv
    a_trip.emplace_back(row_dyn + 2, iu + 1, h);   // -(-h) * dw

    // Disturbance vector entering error kinematics: e_y_dot -= d_lat, e_theta_dot -= d_w
    Eigen::Vector3d rhs_dyn(0.0, -d_lat * h, -d_w * h);
    if (k == 0) {
      rhs_dyn.x() += e0.x() + wr_k * h * e0.y();
      rhs_dyn.y() += -wr_k * h * e0.x() + e0.y() + vr_k * h * e0.z();
      rhs_dyn.z() += e0.z();
    } else {
      const int ix_prev = n_u + 3 * (k - 1);
      a_trip.emplace_back(row_dyn + 0, ix_prev + 0, -1.0);
      a_trip.emplace_back(row_dyn + 0, ix_prev + 1, -wr_k * h);
      a_trip.emplace_back(row_dyn + 1, ix_prev + 0, wr_k * h);
      a_trip.emplace_back(row_dyn + 1, ix_prev + 1, -1.0);
      a_trip.emplace_back(row_dyn + 1, ix_prev + 2, -vr_k * h);
      a_trip.emplace_back(row_dyn + 2, ix_prev + 2, -1.0);
    }
    l.segment<3>(row_dyn) = rhs_dyn;
    u.segment<3>(row_dyn) = rhs_dyn;

    // Input box bounds (at k=0, directly intersect with slew-rate bounds to avoid collinear rows!)
    const int row_box = 3 * N + 2 * k;
    a_trip.emplace_back(row_box + 0, iu + 0, 1.0);
    a_trip.emplace_back(row_box + 1, iu + 1, 1.0);
    double lv = 0.0 - vr_k;
    double uv = cfg_.max_speed - vr_k;
    double lw = -cfg_.max_omega - wr_k;
    double uw = cfg_.max_omega - wr_k;
    if (k == 0) {
      const double step_dt = std::max(dt, h);
      lv = std::max(lv, (prev_cmd_.v - cfg_.max_decel * step_dt) - vr_k);
      uv = std::min(uv, (prev_cmd_.v + cfg_.max_accel * step_dt) - vr_k);
      if (lv > uv) { const double mid = 0.5 * (lv + uv); lv = mid; uv = mid; }
      lw = std::max(lw, (prev_cmd_.omega - cfg_.max_angular_accel * step_dt) - wr_k);
      uw = std::min(uw, (prev_cmd_.omega + cfg_.max_angular_accel * step_dt) - wr_k);
      if (lw > uw) { const double mid = 0.5 * (lw + uw); lw = mid; uw = mid; }
    }
    l[row_box + 0] = lv;
    u[row_box + 0] = uv;
    l[row_box + 1] = lw;
    u[row_box + 1] = uw;

    // Input slew-rate bounds for k >= 1
    if (k >= 1) {
      const int row_slew = 5 * N + 2 * (k - 1);
      const int iu_prev = 2 * (k - 1);
      a_trip.emplace_back(row_slew + 0, iu + 0, 1.0);
      a_trip.emplace_back(row_slew + 1, iu + 1, 1.0);
      a_trip.emplace_back(row_slew + 0, iu_prev + 0, -1.0);
      a_trip.emplace_back(row_slew + 1, iu_prev + 1, -1.0);
      const double dvr = vr_k - vr[static_cast<size_t>(k - 1)];
      const double dwr = wr_k - wr[static_cast<size_t>(k - 1)];
      l[row_slew + 0] = -cfg_.max_decel * h - dvr;
      u[row_slew + 0] = cfg_.max_accel * h - dvr;
      l[row_slew + 1] = -cfg_.max_angular_accel * h - dwr;
      u[row_slew + 1] = cfg_.max_angular_accel * h - dwr;
    }
  }

  Eigen::SparseMatrix<double> P(n_vars, n_vars);
  P.setFromTriplets(p_trip.begin(), p_trip.end());
  Eigen::SparseMatrix<double> A(n_cons, n_vars);
  A.setFromTriplets(a_trip.begin(), a_trip.end());

  QpSolution sol = qp_.solve(P, q, A, l, u);
  if (!sol.converged) {
    qp_.resetWarmStart();
    sol = qp_.solve(P, q, A, l, u);
  }
  if (!sol.converged || sol.x.size() != n_vars) {
    qp_.resetWarmStart();
    cmd = fallback_pid_.compute(pose, dt);
    cmd.solver_ok = false;
    prev_cmd_ = Twist2D{cmd.v, cmd.omega};
    cmd.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return cmd;
  }

  const double v_raw = vr[0] + sol.x[0];
  const double w_raw = wr[0] + sol.x[1];
  cmd.v = clampVal(v_raw, prev_cmd_.v - cfg_.max_decel * dt, prev_cmd_.v + cfg_.max_accel * dt);
  cmd.v = clampVal(cmd.v, 0.0, cfg_.max_speed);
  cmd.omega = clampVal(w_raw, prev_cmd_.omega - cfg_.max_angular_accel * dt,
                       prev_cmd_.omega + cfg_.max_angular_accel * dt);
  cmd.omega = clampVal(cmd.omega, -cfg_.max_omega, cfg_.max_omega);
  cmd.solver_ok = true;
  prev_cmd_ = Twist2D{cmd.v, cmd.omega};
  cmd.compute_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return cmd;
}

}  // namespace mower_core
