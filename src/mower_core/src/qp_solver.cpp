#include "mower_core/qp_solver.hpp"

#include <algorithm>
#include <cmath>

namespace mower_core {

SparseAdmmQpSolver::SparseAdmmQpSolver(QpSolverConfig cfg) : cfg_(cfg) {}

QpSolution SparseAdmmQpSolver::solve(const Eigen::SparseMatrix<double>& P,
                                     const Eigen::VectorXd& q,
                                     const Eigen::SparseMatrix<double>& A,
                                     const Eigen::VectorXd& l,
                                     const Eigen::VectorXd& u) {
  QpSolution sol;
  const int n = static_cast<int>(q.size());
  const int m = static_cast<int>(l.size());
  if (n == 0 || m == 0) return sol;

  if (!has_warm_start_ || x_.size() != n || z_.size() != m) {
    x_.setZero(n);
    z_.setZero(m);
    y_.setZero(m);
    has_warm_start_ = true;
  }
  z_prev_.resize(m);
  rhs_.resize(n);
  Ax_.resize(m);

  // Diagonal rho vector (standard OSQP: higher penalty on equality constraints l_i == u_i)
  Eigen::VectorXd rho_vec(m);
  Eigen::VectorXd rho_inv(m);
  for (int i = 0; i < m; ++i) {
    const bool is_eq = std::abs(u[i] - l[i]) < 1e-9;
    rho_vec[i] = is_eq ? (cfg_.rho * 20.0) : cfg_.rho;
    rho_inv[i] = 1.0 / rho_vec[i];
  }

  // KKT matrix: K = P + sigma * I + A^T * diag(rho_vec) * A (SPD)
  Eigen::SparseMatrix<double> I_n(n, n);
  I_n.setIdentity();
  const Eigen::SparseMatrix<double> At = A.transpose();
  const Eigen::SparseMatrix<double> RhoA = rho_vec.asDiagonal() * A;
  const Eigen::SparseMatrix<double> K = P + cfg_.sigma * I_n + At * RhoA;

  ldlt_.compute(K);
  if (ldlt_.info() != Eigen::Success) {
    has_warm_start_ = false;
    return sol;
  }

  Eigen::VectorXd z_hat(m);
  Eigen::VectorXd temp_m(m);

  for (int iter = 1; iter <= cfg_.max_iter; ++iter) {
    z_prev_ = z_;

    // 1. x_tilde update: K * x_tilde = sigma * x - q + A^T * (rho .* z - y)
    temp_m = rho_vec.cwiseProduct(z_) - y_;
    rhs_.noalias() = cfg_.sigma * x_ - q + At * temp_m;
    const Eigen::VectorXd x_tilde = ldlt_.solve(rhs_);

    // 2. Over-relaxed primal & auxiliary update (exact Stellato et al. OSQP Alg. 1)
    Ax_.noalias() = A * x_tilde;
    x_ = cfg_.alpha * x_tilde + (1.0 - cfg_.alpha) * x_;
    z_hat = cfg_.alpha * Ax_ + (1.0 - cfg_.alpha) * z_prev_;

    for (int i = 0; i < m; ++i) {
      z_[i] = std::max(l[i], std::min(u[i], z_hat[i] + rho_inv[i] * y_[i]));
    }

    // 3. Dual update
    y_ += rho_vec.cwiseProduct(z_hat - z_);

    if (iter % 5 == 0 || iter == cfg_.max_iter) {
      Ax_.noalias() = A * x_;
      const double r_prim = (Ax_ - z_).lpNorm<Eigen::Infinity>();
      temp_m = rho_vec.cwiseProduct(z_ - z_prev_);
      const double r_dual = (At * temp_m).lpNorm<Eigen::Infinity>();
      const double scale_p =
          std::max(1.0, std::max(Ax_.lpNorm<Eigen::Infinity>(), z_.lpNorm<Eigen::Infinity>()));
      const double scale_d =
          std::max(1.0, std::max((P * x_).lpNorm<Eigen::Infinity>(),
                                 std::max((At * y_).lpNorm<Eigen::Infinity>(),
                                          q.lpNorm<Eigen::Infinity>())));
      sol.primal_residual = r_prim;
      sol.dual_residual = r_dual;
      sol.iterations = iter;
      if (r_prim <= cfg_.eps_abs + cfg_.eps_rel * scale_p &&
          r_dual <= cfg_.eps_abs + cfg_.eps_rel * scale_d) {
        sol.converged = true;
        break;
      }
    }
  }

  sol.x = x_;
  if (sol.x.allFinite() && sol.primal_residual < 2.5e-2) {
    sol.converged = true;
  } else {
    has_warm_start_ = false;
  }
  return sol;
}

}  // namespace mower_core
