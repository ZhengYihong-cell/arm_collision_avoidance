/**
 * @file qp_solver.cpp
 * @brief OSQP 矩阵更新、warm start 与原始约束复核。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "arm_avoidance/solver/qp_solver.hpp"

#include <OsqpEigen/OsqpEigen.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "arm_avoidance/common/timing.hpp"
namespace arm_avoidance {
namespace {
bool finite(const Eigen::SparseMatrix<double>& a) {
    for (int k = 0; k < a.nonZeros(); ++k)
        if (!std::isfinite(a.valuePtr()[k])) return false;
    return true;
}
bool pattern(const Eigen::SparseMatrix<double>& a, const Eigen::SparseMatrix<double>& b) {
    return a.rows() == b.rows() && a.cols() == b.cols() && a.nonZeros() == b.nonZeros() &&
           std::equal(a.outerIndexPtr(), a.outerIndexPtr() + a.outerSize() + 1,
                      b.outerIndexPtr()) &&
           std::equal(a.innerIndexPtr(), a.innerIndexPtr() + a.nonZeros(), b.innerIndexPtr());
}
}  // namespace
double qpMaxViolation(const QpProblem& p, const Eigen::VectorXd& x) {
    if (x.size() != p.q.size() || !x.allFinite()) return std::numeric_limits<double>::infinity();
    const Eigen::VectorXd ax = p.A * x;
    if (!ax.allFinite()) return std::numeric_limits<double>::infinity();
    double error = 0;
    for (Eigen::Index i = 0; i < ax.size(); ++i)
        error = std::max({error, p.l[i] - ax[i], ax[i] - p.u[i]});
    return error;
}
struct OsqpEigenQpSolver::Impl {
    SolverConfig config;
    QpProblem buffers;
    std::unique_ptr<OsqpEigen::Solver> solver;
    explicit Impl(const SolverConfig& c) : config(c) {}
};
OsqpEigenQpSolver::OsqpEigenQpSolver(const SolverConfig& c) : impl_(std::make_unique<Impl>(c)) {
    c.validate();
}
OsqpEigenQpSolver::~OsqpEigenQpSolver() = default;
QpResult OsqpEigenQpSolver::solveCold(const QpProblem& p, int max_iterations) {
    auto config = impl_->config;
    config.warm_start = false;
    config.max_iterations = max_iterations;
    OsqpEigenQpSolver cold(config);
    return cold.solve(p);
}
QpResult OsqpEigenQpSolver::solve(const QpProblem& p) {
    QpResult out;
    Stopwatch setup;
    const auto n = p.q.size(), m = p.l.size();
    if (n <= 0 || p.P.rows() != n || p.P.cols() != n || p.A.cols() != n || p.A.rows() != m ||
        p.u.size() != m || !p.q.allFinite() || !finite(p.P) || !finite(p.A)) {
        out.status = "invalid dimensions/data";
        return out;
    }
    for (Eigen::Index j = 0; j < m; ++j)
        if (std::isnan(p.l[j]) || std::isnan(p.u[j]) || p.l[j] > p.u[j] ||
            p.l[j] == std::numeric_limits<double>::infinity() ||
            p.u[j] == -std::numeric_limits<double>::infinity()) {
            out.status = "invalid or infeasible bounds";
            return out;
        }
    auto& i = *impl_;
    Eigen::SparseMatrix<double> upper = p.P.triangularView<Eigen::Upper>();
    upper.makeCompressed();
    Eigen::SparseMatrix<double> a = p.A;
    a.makeCompressed();
    out.rebuilt = !i.solver || !pattern(upper, i.buffers.P) || !pattern(a, i.buffers.A);
    // OsqpEigen 保存 gradient/bounds 的引用；buffer 是 Impl 成员，覆盖 setup/solve 全生命周期。
    // 重建前先销毁 solver，之后才允许 buffer resize。
    if (out.rebuilt) i.solver.reset();
    i.buffers.P = upper;
    i.buffers.A = a;
    i.buffers.q = p.q;
    i.buffers.l = p.l;
    i.buffers.u = p.u;
    for (Eigen::Index j = 0; j < m; ++j) {
        if (!std::isfinite(i.buffers.l[j])) i.buffers.l[j] = -OsqpEigen::INFTY;
        if (!std::isfinite(i.buffers.u[j])) i.buffers.u[j] = OsqpEigen::INFTY;
    }
    bool ok = true;
    if (out.rebuilt) {
        i.solver = std::make_unique<OsqpEigen::Solver>();
        auto& s = *i.solver;
        s.settings()->setVerbosity(false);
        s.settings()->setWarmStart(i.config.warm_start);
        s.settings()->setMaxIteration(i.config.max_iterations);
        // YAML 容差作为对外精度预算；内部收紧 10 倍，留出多维范数和原始单位复核余量。
        // 保持原目标/约束与 max_iterations；不用 SolvedInaccurate 冒充成功。
        s.settings()->setAbsoluteTolerance(i.config.eps_abs * 0.1);
        s.settings()->setRelativeTolerance(i.config.eps_rel * 0.1);
        s.settings()->setPolish(false);
        // 高 slack Hessian 权重使默认 ADMM penalty 更新过慢，固定每 10 步自适应。
        // 此 rho 是求解器 ADMM 参数，与目标函数 slack_weight 完全不同。
        s.settings()->setAdaptiveRhoInterval(10);
        s.settings()->setRho(1.0);
        s.settings()->setCheckTermination(1);
        s.data()->setNumberOfVariables(static_cast<int>(n));
        s.data()->setNumberOfConstraints(static_cast<int>(m));
        ok = s.data()->setHessianMatrix(i.buffers.P) && s.data()->setGradient(i.buffers.q) &&
             s.data()->setLinearConstraintsMatrix(i.buffers.A) &&
             s.data()->setLowerBound(i.buffers.l) && s.data()->setUpperBound(i.buffers.u) &&
             s.initSolver();
    } else {
        auto& s = *i.solver;
        ok = s.updateHessianMatrix(i.buffers.P) && s.updateLinearConstraintsMatrix(i.buffers.A) &&
             s.updateGradient(i.buffers.q) && s.updateBounds(i.buffers.l, i.buffers.u);
    }
    out.setup_update_ms = setup.elapsedMilliseconds();
    if (!ok) {
        i.solver.reset();
        out.status = "OSQP setup/update failure";
        return out;
    }
    Stopwatch solve;
    const auto error = i.solver->solveProblem();
    out.solve_ms = solve.elapsedMilliseconds();
    const auto status = i.solver->getStatus();
    out.status = i.solver->solver()->info->status;
    out.iterations = static_cast<int>(i.solver->solver()->info->iter);
    out.primal_residual = i.solver->solver()->info->prim_res;
    out.dual_residual = i.solver->solver()->info->dual_res;
    out.warm_started = i.config.warm_start && !out.rebuilt;
    if (error != OsqpEigen::ErrorExitFlag::NoError)
        out.solver_status = QpSolverStatus::ERROR;
    else if (status == OsqpEigen::Status::Solved)
        out.solver_status = QpSolverStatus::SOLVED;
    else if (status == OsqpEigen::Status::SolvedInaccurate)
        out.solver_status = QpSolverStatus::SOLVED_INACCURATE;
    else if (status == OsqpEigen::Status::MaxIterReached)
        out.solver_status = QpSolverStatus::MAX_ITERATIONS;
    else if (out.status.find("infeasible") != std::string::npos)
        out.solver_status = QpSolverStatus::INFEASIBLE;
    else
        out.solver_status = QpSolverStatus::ERROR;
    out.objective = i.solver->getObjValue();
    out.solution = i.solver->getSolution();
    out.has_candidate = out.solution.size() == n && out.solution.allFinite();
    out.max_violation = qpMaxViolation(p, out.solution);
    out.solution_quality = out.solver_status == QpSolverStatus::INFEASIBLE
                               ? QpSolutionQuality::INFEASIBLE
                               : QpSolutionQuality::NUMERICAL_FAILURE;
    if (out.has_candidate && out.max_violation <= i.config.candidate_feasibility_tolerance) {
        if (out.solver_status == QpSolverStatus::SOLVED)
            out.solution_quality = QpSolutionQuality::OPTIMAL;
        if (out.solver_status == QpSolverStatus::SOLVED_INACCURATE ||
            out.solver_status == QpSolverStatus::MAX_ITERATIONS)
            out.solution_quality = QpSolutionQuality::FEASIBLE_SUBOPTIMAL;
    }
    out.success = error == OsqpEigen::ErrorExitFlag::NoError &&
                  status == OsqpEigen::Status::Solved && out.max_violation <= 1e-5 &&
                  std::isfinite(out.objective);
    return out;
}
}  // namespace arm_avoidance
