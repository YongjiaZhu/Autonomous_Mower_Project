#pragma once

#include <Eigen/Core>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

namespace mower_core {

struct QpSolverConfig {
  int max_iter{160};
  double rho{4.5};
  double sigma{1e-6};
  double alpha{1.6};       // Over-relaxation parameter (standard OSQP = 1.6)
  double eps_abs{1e-4};
  double eps_rel{1e-4};
};

struct QpSolution {
  bool converged{false};
  int iterations{0};
  double primal_residual{0.0};
  double dual_residual{0.0};
  Eigen::VectorXd x;
};

/**
 * Operator-Splitting ADMM Sparse Quadratic Programming Solver (OSQP formulation).
 * Solves: minimize 0.5 * x^T P x + q^T x   subject to   l <= A x <= u
 * Zero heap allocation in ADMM inner loop; supports primal-dual warm starting.
 */
class SparseAdmmQpSolver {
 public:
  explicit SparseAdmmQpSolver(QpSolverConfig cfg = QpSolverConfig{});

  QpSolution solve(const Eigen::SparseMatrix<double>& P,
                   const Eigen::VectorXd& q,
                   const Eigen::SparseMatrix<double>& A,
                   const Eigen::VectorXd& l,
                   const Eigen::VectorXd& u);

  void resetWarmStart() noexcept { has_warm_start_ = false; }

 private:
  QpSolverConfig cfg_;
  bool has_warm_start_{false};
  Eigen::VectorXd x_;
  Eigen::VectorXd z_;
  Eigen::VectorXd y_;
  Eigen::VectorXd z_prev_;
  Eigen::VectorXd rhs_;
  Eigen::VectorXd Ax_;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt_;
};

}  // namespace mower_core
