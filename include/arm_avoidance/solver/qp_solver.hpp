/**
 * @file qp_solver.hpp
 * @brief 不含机器人或碰撞语义的通用凸 QP 接口。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <memory>
#include <string>

#include "arm_avoidance/common/qp_diagnostics.hpp"
#include "arm_avoidance/config/safety_config.hpp"
namespace arm_avoidance {
/** @brief min .5*x^T*P*x + q^T*x, l<=A*x<=u；P 对称正半定，传完整或上三角。 */
struct QpProblem {
    Eigen::SparseMatrix<double> P, A;
    Eigen::VectorXd q, l, u;
};
/** @brief success 仅允许 OSQP Solved 且原始单位 primal residual<=1e-5。 */
struct QpResult {
    QpSolverStatus solver_status = QpSolverStatus::NO_SOLUTION;
    QpSolutionQuality solution_quality = QpSolutionQuality::NO_SOLUTION;
    bool has_candidate = false, warm_started = false;
    double primal_residual = std::numeric_limits<double>::infinity();
    double dual_residual = std::numeric_limits<double>::infinity();
    Eigen::VectorXd solution;
    bool success = false;
    std::string status;
    int iterations = 0;
    double objective = 0.0;
    double setup_update_ms = 0.0;
    double solve_ms = 0.0;
    double max_violation = 0.0;
    bool rebuilt = false;
};
/** @brief 通用求解后端；失败永不伪造有效解。 */
class QpSolver {
   public:
    /** @brief 允许经通用接口释放后端。 */
    virtual ~QpSolver() = default;
    /** @brief 同维度同模式优先更新，维度/稀疏模式变化重建。 */
    virtual QpResult solve(const QpProblem&) = 0;
    /** @brief 对同一问题冷启动一次；未实现的注入后端默认失败，不能暗中换后端。 */
    virtual QpResult solveCold(const QpProblem&, int) { return {}; }
};
/** @brief OsqpEigen 后端；独占 buffer 保证库所引用向量的生命周期。 */
class OsqpEigenQpSolver final : public QpSolver {
   public:
    /** @brief 固化设置；初始化不读取文件。 */
    explicit OsqpEigenQpSolver(const SolverConfig& = {});
    /** @brief 在缓冲区释放前销毁后端。 */
    ~OsqpEigenQpSolver() override;
    /** @copydoc QpSolver::solve */
    QpResult solve(const QpProblem&) override;
    /** @copydoc QpSolver::solveCold */
    QpResult solveCold(const QpProblem&, int max_iterations) override;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
/** @brief 原始单位不等式最大违反量；无效解返回 +inf。 */
double qpMaxViolation(const QpProblem&, const Eigen::VectorXd&);
}  // namespace arm_avoidance
